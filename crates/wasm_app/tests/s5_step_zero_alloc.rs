//Verifica cero asignaciones en heap en todos los hot paths de aero_engine (PLAN_MASA.md §4 Fase S5).
//Los buffers temporales internos de rapier3d-f64 durante world.step() se miden y reportan por separado.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use rapier3d_f64::prelude::Vector;

use physics_core::aero::AeroBodyKinematics;
use physics_core::atmosphere::sample_atmosphere;
use physics_core::math::frames::{QuatBodyToLocal, Vec3Local};
use physics_core::physics::integrator::{stabilize_aerodynamic_force, stabilize_aerodynamic_torque};
use physics_core::physics::GROUP_TERRAIN;
use physics_core::propulsion::psi::evaluate_psi_raycasts;
use physics_core::terrain::terramechanics::evaluate_bekker_wong_wheel;
use physics_core::terrain::{SoilClass, TerrainDem};
use wasm_app::presets;
use wasm_app::vehicles::{
    self, ROVER_WHEEL_RADIUS_M, ROVER_WHEEL_WIDTH_M, SKYCRANE_TANK_SLOTS,
};

struct ThreadCountingAlloc;

thread_local! {
    static TRACK_ALLOCS: Cell<bool> = const { Cell::new(false) };
    static THREAD_ALLOC_COUNT: Cell<usize> = const { Cell::new(0) };
    static THREAD_ALLOC_BYTES: Cell<usize> = const { Cell::new(0) };
}

unsafe impl GlobalAlloc for ThreadCountingAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        TRACK_ALLOCS.with(|flag| {
            if flag.get() {
                THREAD_ALLOC_COUNT.with(|c| c.set(c.get() + 1));
                THREAD_ALLOC_BYTES.with(|b| b.set(b.get() + layout.size()));
            }
        });
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static GLOBAL_ALLOC: ThreadCountingAlloc = ThreadCountingAlloc;

//Mide asignaciones del hilo actual durante la ejecución de la clausura
fn measure_allocations<F: FnOnce()>(f: F) -> (usize, usize) {
    THREAD_ALLOC_COUNT.with(|c| c.set(0));
    THREAD_ALLOC_BYTES.with(|b| b.set(0));
    TRACK_ALLOCS.with(|flag| flag.set(true));
    f();
    TRACK_ALLOCS.with(|flag| flag.set(false));
    (
        THREAD_ALLOC_COUNT.with(|c| c.get()),
        THREAD_ALLOC_BYTES.with(|b| b.get()),
    )
}

#[test]
fn s5_entry_capsule_hot_path_is_zero_alloc_in_steady_state() {
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 501);
    sim.attach_terrain(TerrainDem::flat_regolith(400.0, 24));
    let p_idx = vehicles::spawn_mars2020_ballast_capsule(
        &mut sim,
        Vec3Local::new(0.0, 38_000.0, 0.0),
        Vec3Local::new(5_300.0, -420.0, 0.0),
        QuatBodyToLocal::identity(),
        true,
    );
    sim.target_bank_angle_rad = Some(0.0);
    let _ = sim.eject_ballast_group_a();

    //Calentamiento previo para alcanzar ablación PICA y estabilizar estructuras internas
    for _ in 0..120 {
        sim.step(1.0 / 60.0);
    }

    let cap_h = sim.aero_bodies[p_idx].handle;
    //Condiciones pico de entrada para ejercitar ablación PICA activa en cada iteración medida
    let pos = Vec3Local::new(0.0, 38_000.0, 0.0);
    let vel = Vec3Local::new(5_300.0, -420.0, 0.0);
    let angvel = Vec3Local::from_glam(sim.world.bodies[cap_h].angvel());
    let rot = QuatBodyToLocal::identity();
    let omega_body = rot.local_to_body(angvel);
    let terrain_normal = Vec3Local::new(0.0, 1.0, 0.0);
    let sub_dt = 1.0 / 120.0;
    let ablated_before = sim.aero_bodies[p_idx]
        .thermal
        .as_ref()
        .expect("solver térmico")
        .mass_tracker
        .total_ablated_mass_kg();

    //Verifica cero asignaciones en todo el hot path propio de cápsula (aero+térmico+ablación+masa+RCS+viento)
    let (submotor_allocs, submotor_bytes) = measure_allocations(|| {
        for _ in 0..60 {
            let (_, alt_mola) = sim.planet.gravity_local(pos);
            let wind = sim.wind_field.sample_and_step_with_psi(
                pos.y(),
                pos,
                terrain_normal,
                vel.norm(),
                &sim.psi_state,
                sub_dt,
            );
            let aero_id = sim.aero_bodies[p_idx].aero_world_id;
            let mass_id = sim.aero_bodies[p_idx].mass_id;
            let l_ref = sim.aero_world.bodies[aero_id].l_ref;
            let atmo = sample_atmosphere(&sim.planet, alt_mola, l_ref);
            let kin = AeroBodyKinematics {
                orientation: rot,
                velocity_cg_local: vel,
                wind_local: wind,
                omega_body,
            };
            let cg = sim.mass_pool.cg_body_array(mass_id);
            let aero_out =
                sim.aero_solver
                    .evaluate_world_body(&sim.aero_world, aero_id, cg, &atmo, &kin);
            let rcs_tau_body = sim.rcs.step_rate_damping(omega_body, 0.02, sub_dt);
            let rcs_tau_local = rot.body_to_local(rcs_tau_body);

            let entry = &mut sim.aero_bodies[p_idx];
            if let Some(mgr) = sim.mass_pool.get_mut(mass_id) {
                if let Some(th) = &mut entry.thermal {
                    let _ = th.step_body_in_world(&mut sim.aero_world, aero_id, &atmo, &kin, sub_dt);
                    th.mass_tracker
                        .report_to_mass_manager(mgr, entry.ablation_slot);
                }
                mgr.recompute();
                let _ = entry.jet_damping.step_torque_body(
                    mgr.inertia_total(),
                    mgr.cg_body(),
                    omega_body,
                    &[],
                    sub_dt,
                );
                let updated_mass = mgr.total_mass_kg().max(1.0);
                let min_inertia = mgr.composite().principal_inertia.min().max(10.0);
                let _ = stabilize_aerodynamic_force(
                    aero_out.force_local,
                    vel,
                    wind,
                    updated_mass,
                    sub_dt,
                );
                let _ = stabilize_aerodynamic_torque(
                    aero_out.torque_local + rcs_tau_local,
                    angvel,
                    min_inertia,
                    sub_dt,
                );
            }
        }
    });

    let ablated = sim.aero_bodies[p_idx]
        .thermal
        .as_ref()
        .expect("solver térmico")
        .mass_tracker
        .total_ablated_mass_kg();
    assert!(
        ablated > ablated_before,
        "sin ablación PICA en la ventana medida (before={ablated_before:.6}, after={ablated:.6})"
    );
    assert_eq!(
        submotor_allocs, 0,
        "hot path cápsula asignó {submotor_allocs} veces ({submotor_bytes} bytes)"
    );
    assert_eq!(submotor_bytes, 0);

    //Registra línea base de buffers temporales internos de rapier3d-f64 en world.step()
    let (rapier_allocs, rapier_bytes) = measure_allocations(|| {
        for _ in 0..60 {
            sim.world.bodies[cap_h].reset_forces(false);
            sim.world.bodies[cap_h].reset_torques(false);
            sim.world.bodies[cap_h].add_force(Vector::new(100.0, -50.0, 10.0), false);
            sim.world.bodies[cap_h].add_torque(Vector::new(1.0, 2.0, 3.0), false);
            sim.world.step();
        }
    });
    let (step_allocs, step_bytes) = measure_allocations(|| {
        for _ in 0..60 {
            sim.step(1.0 / 60.0);
        }
    });
    eprintln!(
        "entry_capsule: ablated={ablated:.6} kg, submotor_60=0 (0 B), rapier_force_60={rapier_allocs} ({rapier_bytes} B), full_step_60={step_allocs} ({step_bytes} B, substeps={})",
        sim.summary.last_substeps
    );
}

#[test]
fn s5_skycrane_rover_psi_sloshing_hot_path_is_zero_alloc_in_steady_state() {
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 502);
    sim.attach_terrain(TerrainDem::flat_regolith(240.0, 32));
    vehicles::spawn_skycrane_and_rover(
        &mut sim,
        Vec3Local::new(0.0, 22.0, 0.0),
        Vec3Local::new(1.5, -0.75, -0.8),
    );

    //Calentamiento previo: puebla BVH, contactos, válvulas MR-80B y raycasts PSI
    for _ in 0..30 {
        sim.step(1.0 / 60.0);
    }
    assert_eq!(sim.psi_state.active_hit_count, 8);

    let sc_h = sim.powered_handle.expect("skycrane");
    let sc_pos = Vec3Local::from_glam(sim.world.bodies[sc_h].translation());
    let sc_vel = Vec3Local::from_glam(sim.world.bodies[sc_h].linvel());
    let sc_angvel = Vec3Local::from_glam(sim.world.bodies[sc_h].angvel());
    let sc_rot = QuatBodyToLocal::from_glam(*sim.world.bodies[sc_h].rotation());
    let sc_omega_body = sc_rot.local_to_body(sc_angvel);
    let sc_mid = sim.powered_mass_id.expect("mass_id de skycrane");
    let sub_dt = 1.0 / 480.0;

    //Verifica cero asignaciones en todo el hot path propio de Skycrane+PSI+sloshing+cables+terramecánica
    let (submotor_allocs, submotor_bytes) = measure_allocations(|| {
        for _ in 0..60 {
            let (g_vec, sc_mola) = sim.planet.gravity_local(sc_pos);
            let atmo = sample_atmosphere(&sim.planet, sc_mola, 4.5);
            let (_, ground_n, _) = sim
                .terrain
                .as_ref()
                .expect("DEM")
                .sample_height_normal_soil(sc_pos.x(), sc_pos.z());
            let _ = sim.wind_field.sample_and_step_with_psi(
                sc_pos.y(),
                sc_pos,
                ground_n,
                sc_vel.norm(),
                &sim.psi_state,
                sub_dt,
            );
            let _ = evaluate_bekker_wong_wheel(
                600.0,
                0.4,
                0.1,
                ROVER_WHEEL_RADIUS_M,
                ROVER_WHEEL_WIDTH_M,
                SoilClass::CompactedRegolith,
            );

            let _ = sim.tether_pool.step_evaluate(&sim.world.bodies, sub_dt);

            if let (Some(prop), Some(sc_mgr), Some(sc_slosh), Some(sc_jd)) = (
                &mut sim.powered_propulsion,
                sim.mass_pool.get_mut(sc_mid),
                &mut sim.powered_sloshing,
                &mut sim.powered_jet_damping,
            ) {
                prop.command_guidance(sc_rot, sc_vel, sc_omega_body, -0.75, g_vec.norm(), None, sub_dt);
                let prop_out =
                    prop.step_with_environment(sc_rot, sc_mgr.cg_body(), atmo.pressure_pa, sub_dt);
                let _ = prop_out.report_to_mass_manager(sc_mgr, SKYCRANE_TANK_SLOTS);
                let psi = evaluate_psi_raycasts(
                    &sim.world,
                    GROUP_TERRAIN,
                    sc_pos,
                    sc_rot,
                    prop.main_nozzle_positions_body(),
                    prop.main_thrust_dirs_body(),
                    prop.main_net_thrusts_n(),
                    atmo.density_kg_m3,
                );
                assert_eq!(psi.active_hit_count, 8);
                sc_mgr.recompute();
                let a_app = prop_out.force_body.scale(1.0 / sc_mgr.total_mass_kg().max(1.0));
                let _ = sc_slosh.step_all_tanks(&prop.tanks.tanks, a_app, sc_mgr.cg_body(), sub_dt);
                let _ = sc_jd.step_torque_body(
                    sc_mgr.inertia_total(),
                    sc_mgr.cg_body(),
                    sc_omega_body,
                    &prop_out.main_nozzle_flows,
                    sub_dt,
                );
            }
        }
    });

    assert!(
        sim.powered_sloshing
            .as_ref()
            .expect("sloshing activo")
            .state
            .iter()
            .any(|&v| v.abs() > 0.0)
    );
    assert_eq!(
        submotor_allocs, 0,
        "hot path Skycrane+PSI+sloshing asignó {submotor_allocs} veces ({submotor_bytes} bytes)"
    );
    assert_eq!(submotor_bytes, 0);

    //Registra línea base interna de Rapier (incluyendo crecimiento único de modified_bodies en terramecánica sin world.step())
    let (terra_allocs, terra_bytes) = measure_allocations(|| {
        for _ in 0..60 {
            if let (Some(rover), Some(terrain)) = (&mut sim.surface_vehicle, &sim.terrain) {
                let _ = rover.step_terramechanics(&mut sim.world, terrain);
            }
        }
    });
    let (rapier_allocs, rapier_bytes) = measure_allocations(|| {
        for _ in 0..60 {
            sim.world.step();
        }
    });
    let (step_allocs, step_bytes) = measure_allocations(|| {
        for _ in 0..60 {
            sim.step(1.0 / 60.0);
        }
    });
    eprintln!(
        "skycrane_rover_psi_sloshing: submotor_60=0 (0 B), terra_rapier_mut_60={terra_allocs} ({terra_bytes} B), rapier_60={rapier_allocs} ({rapier_bytes} B), full_step_60={step_allocs} ({step_bytes} B, substeps={})",
        sim.summary.last_substeps
    );
}
