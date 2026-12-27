//Batería de pruebas de la Fase M2 (V2 y V3): colisiones de cables/paracaídas Zero-Heap, conservación P/L y corte emergente.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use nalgebra::Matrix3;
use rapier3d_f64::prelude::*;

use physics_core::aero::damping::PitchDampingModel;
use physics_core::aero::mesh_soa::AeroMeshSoa;
use physics_core::aero::world::AeroBodyRegistration;
use physics_core::blueprint::{BlueprintError, VehicleBlueprint};
use physics_core::mass::steiner::SubMass;
use physics_core::mass::MassPropertiesManager;
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use physics_core::physics::collisions::{
    compound_ball_collider, compound_cuboid_collider, separable_rigid_body_builder,
    stage_mutual_groups, SeparationGuardPool, GROUP_DEBRIS, GROUP_STAGE_0, GROUP_STAGE_1,
};
use physics_core::physics::PhysicsSimulation;
use physics_core::propulsion::tethers::{
    TetherCollisionConfig, TetherPool, TetherSeverCause, TetherSpec,
};
use physics_core::terrain::TerrainDem;
use physics_core::thermal::materials::ThermalMaterial;
use wasm_app::{presets, vehicles};

struct CountingAlloc;

thread_local! {
    static TRACK: Cell<bool> = const { Cell::new(false) };
    static ALLOCS: Cell<usize> = const { Cell::new(0) };
    static BYTES: Cell<usize> = const { Cell::new(0) };
}

unsafe impl GlobalAlloc for CountingAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        TRACK.with(|flag| {
            if flag.get() {
                ALLOCS.with(|c| c.set(c.get() + 1));
                BYTES.with(|b| b.set(b.get() + layout.size()));
            }
        });
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static GLOBAL_ALLOC: CountingAlloc = CountingAlloc;

fn measure_allocs<F: FnOnce()>(f: F) -> (usize, usize) {
    ALLOCS.with(|c| c.set(0));
    BYTES.with(|b| b.set(0));
    TRACK.with(|t| t.set(true));
    f();
    TRACK.with(|t| t.set(false));
    (ALLOCS.with(|c| c.get()), BYTES.with(|b| b.get()))
}

fn attach_spherical_mass(world: &mut PhysicsWorld, handle: RigidBodyHandle, mass_kg: f64, r_m: f64) {
    let mut mgr = MassPropertiesManager::new();
    mgr.set_component(0, SubMass::solid_sphere(mass_kg, Vec3Body::zero(), r_m), true);
    mgr.recompute();
    mgr.init_sync_to_rapier(&mut world.bodies[handle], &world.colliders);
}

fn body_angular_momentum_about(body: &RigidBody, ref_point: Vec3Local) -> Vec3Local {
    let m = body.mass();
    let com = Vec3Local::from_glam(body.center_of_mass());
    let v = Vec3Local::from_glam(body.linvel());
    let w = Vec3Local::from_glam(body.angvel());
    let rot = QuatBodyToLocal::from_glam(*body.rotation());

    let mp = body.mass_properties();
    let i_loc_glam = mp.local_mprops.reconstruct_inertia_matrix();
    let cols = i_loc_glam.to_cols_array_2d();
    let i_loc = Matrix3::new(
        cols[0][0], cols[1][0], cols[2][0],
        cols[0][1], cols[1][1], cols[2][1],
        cols[0][2], cols[1][2], cols[2][2],
    );
    let r_mat = *rot.0.to_rotation_matrix().matrix();
    let i_world = r_mat * i_loc * r_mat.transpose();

    let l_spin = Vec3Local(i_world * w.0);
    let l_orb = (com - ref_point).cross(v.scale(m));
    l_spin + l_orb
}

fn system_momentum(
    world: &PhysicsWorld,
    handles: &[RigidBodyHandle],
    ref_point: Vec3Local,
) -> (Vec3Local, Vec3Local) {
    let mut p_sum = Vec3Local::zero();
    let mut l_sum = Vec3Local::zero();
    for &h in handles {
        let rb = &world.bodies[h];
        p_sum = p_sum + Vec3Local::from_glam(rb.linvel()).scale(rb.mass());
        l_sum = l_sum + body_angular_momentum_about(rb, ref_point);
    }
    (p_sum, l_sum)
}

//Prueba V2 (PLAN_Multi.md §4): bloque libre de 50 kg a 10 m/s impactando cuerda tensa en s = 0.35 en vacío
//Conservación de sum(p) y sum(L) < 1e-9 y 0 bytes en heap durante el contacto activo
#[test]
fn m2_v2_free_50kg_block_at_10mps_impacts_taut_tether_at_s035_conserves_p_and_l_zero_alloc() {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    let dt = 1.0 / 240.0;
    world.integration_parameters.dt = dt;
    world.integration_parameters.normalized_max_linear_velocity = f64::MAX;
    world.integration_parameters.num_solver_iterations = 1;

    //Anclas libres de 200 kg en (-5, 0, 0) y (+5, 0, 0) con cuerda de 10 m tensa (rest_len = 9.0 m)
    let (h_a, _) = world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(-5.0, 0.0, 0.0)),
            Vector::ZERO,
            Vector::ZERO,
        )
        .allow_fast_rotation(true),
        compound_ball_collider(0.35, stage_mutual_groups(GROUP_STAGE_0), 0.2, 0.1),
    );
    let (h_b, _) = world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(5.0, 0.0, 0.0)),
            Vector::ZERO,
            Vector::ZERO,
        )
        .allow_fast_rotation(true),
        compound_ball_collider(0.35, stage_mutual_groups(GROUP_STAGE_0), 0.2, 0.1),
    );
    attach_spherical_mass(&mut world, h_a, 200.0, 0.35);
    attach_spherical_mass(&mut world, h_b, 200.0, 0.35);

    //Bloque libre de 50 kg a 10 m/s impactando cerca de s = 0.35 (x = -1.5 m) con excentricidad en Z para torque real
    let block_half = Vector::new(0.45, 0.30, 0.45);
    let (h_c, _) = world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(-1.50, 0.36, 0.14)),
            Vector::new(0.5, -10.0, 0.0),
            Vector::ZERO,
        )
        .allow_fast_rotation(true),
        compound_cuboid_collider(block_half, stage_mutual_groups(GROUP_STAGE_1), 0.3, 0.1),
    );
    //Inercia esférica equivalente evita deriva giroscópica de Euler al medir conservación exacta en varios pasos
    attach_spherical_mass(&mut world, h_c, 50.0, 0.45);

    let mut tethers = TetherPool::new();
    let tid = tethers
        .add_tether(
            h_a,
            h_b,
            TetherSpec {
                anchor_a_body: Vec3Body::zero(),
                anchor_b_body: Vec3Body::zero(),
                rest_len: 9.0,
                max_len: 12.0,
                reel_rate: 0.0,
                stiffness: 15_000.0,
                damping: 200.0,
                max_tension_n: 500_000.0,
                pyro_group_mask: 1,
                ..TetherSpec::inactive()
            }
            .with_collision(TetherCollisionConfig {
                collision_enabled: true,
                sub_segments: 2,
                radius_m: 0.025,
                contact_stiffness_n_m: 45_000.0,
                contact_damping_n_s_m: 1_200.0,
                friction_coeff: 0.35,
                shear_break_force_n: 0.0,
                melt_temp_k: f64::INFINITY,
            }),
        )
        .unwrap();

    let guards = SeparationGuardPool::new();
    //Inicializa BVH antes de la medición
    world.detect_collisions(&guards, &());

    let ref_pt = Vec3Local::new(0.3, -0.7, 0.2);
    let handles = [h_a, h_b, h_c];
    let (p0, l0) = system_momentum(&world, &handles, ref_pt);

    let mut total_contacts = 0usize;
    let mut peak_contact_fn = 0.0_f64;
    let mut tether_allocs = 0usize;
    let mut tether_bytes = 0usize;

    for step_idx in 0..30 {
        for (_, b) in world.bodies.iter_mut() {
            b.reset_forces(false);
            b.reset_torques(false);
        }

        let mut step_out = physics_core::propulsion::tethers::TetherPoolStepOutput::zero();
        let (a, b) = measure_allocs(|| {
            step_out = tethers.step_and_apply_with_collisions(
                &mut world,
                &guards,
                None,
                (step_idx as f64) * dt,
                dt,
            );
        });
        tether_allocs += a;
        tether_bytes += b;

        total_contacts += step_out.contact_count;
        peak_contact_fn = peak_contact_fn.max(step_out.max_contact_force_n);
        world.step_with_events(&guards, &());
    }

    assert_eq!(
        tether_allocs, 0,
        "TetherPool::step_and_apply_with_collisions asignó {tether_allocs} veces ({tether_bytes} B)"
    );
    assert_eq!(tether_bytes, 0);
    assert!(total_contacts > 0, "no se detectó contacto entre el bloque y la cuerda");
    assert!(peak_contact_fn > 1_000.0, "fuerza de contacto insuficiente: {peak_contact_fn}");
    assert!(tethers.tethers[tid].active);

    //El bloque recibió desaceleración real y torque real (velocidad angular no nula)
    let vy_c = world.bodies[h_c].linvel().y;
    let w_c = world.bodies[h_c].angvel();
    assert!(
        vy_c > -9.2,
        "el bloque de 50 kg no desaceleró al impactar la cuerda: vy_c={vy_c:.3}"
    );
    assert!(
        w_c.length() > 1e-3,
        "el impacto excéntrico no indujo torque/rotación real en el bloque: w={w_c:?}"
    );

    //El ancla A (peso 1-s = 0.65) absorbe mayor impulso descendente que B (peso s = 0.35)
    let vy_a = world.bodies[h_a].linvel().y;
    let vy_b = world.bodies[h_b].linvel().y;
    assert!(
        vy_a < vy_b && vy_a < -0.05 && vy_b < -0.02,
        "distribución baricéntrica incorrecta en s=0.35: vy_a={vy_a:.4}, vy_b={vy_b:.4}"
    );

    let (p1, l1) = system_momentum(&world, &handles, ref_pt);
    let err_p = (p1 - p0).norm();
    let err_l = (l1 - l0).norm();
    assert!(
        err_p < 1e-9,
        "conservación de momento lineal violada (err={err_p:e} >= 1e-9)"
    );
    assert!(
        err_l < 1e-9,
        "conservación de momento angular violada (err={err_l:e} >= 1e-9)"
    );
}

//DoD M2: impacto en punto medio (s = 0.5, frontera de sub_segments = 2) con efecto polea 2*T*sin(theta/2) y conservación P/L
#[test]
fn m2_dod_midpoint_s05_impact_applies_pulley_deflection_torque_and_conserves_momentum() {
    let run_midpoint_case = |rest_len: f64| -> (f64, f64, f64, f64, f64) {
        let mut world = PhysicsWorld::new();
        world.gravity = Vector::ZERO;
        let dt = 1.0 / 240.0;
        world.integration_parameters.dt = dt;
        world.integration_parameters.normalized_max_linear_velocity = f64::MAX;
        world.integration_parameters.num_solver_iterations = 1;

        let (h_a, _) = world.insert(
            separable_rigid_body_builder(
                Pose::from_translation(Vector::new(-4.0, 0.0, 0.0)),
                Vector::ZERO,
                Vector::ZERO,
            )
            .allow_fast_rotation(true),
            compound_ball_collider(0.3, stage_mutual_groups(GROUP_STAGE_0), 0.2, 0.1),
        );
        let (h_b, _) = world.insert(
            separable_rigid_body_builder(
                Pose::from_translation(Vector::new(4.0, 0.0, 0.0)),
                Vector::ZERO,
                Vector::ZERO,
            )
            .allow_fast_rotation(true),
            compound_ball_collider(0.3, stage_mutual_groups(GROUP_STAGE_0), 0.2, 0.1),
        );
        attach_spherical_mass(&mut world, h_a, 300.0, 0.3);
        attach_spherical_mass(&mut world, h_b, 300.0, 0.3);

        //Bloque centrado en x = 0.0 (s = 0.5 exacto), desplazado en Z para inducir torque alrededor de X
        let half = Vector::new(0.4, 0.3, 0.4);
        let (h_c, _) = world.insert(
            separable_rigid_body_builder(
                Pose::from_translation(Vector::new(0.0, 0.31, 0.18)),
                Vector::new(1.2, -8.0, 0.0),
                Vector::ZERO,
            )
            .allow_fast_rotation(true),
            compound_cuboid_collider(half, stage_mutual_groups(GROUP_STAGE_1), 0.2, 0.1),
        );
        attach_spherical_mass(&mut world, h_c, 60.0, 0.4);

        let mut tethers = TetherPool::new();
        tethers
            .add_tether(
                h_a,
                h_b,
                TetherSpec {
                    anchor_a_body: Vec3Body::zero(),
                    anchor_b_body: Vec3Body::zero(),
                    rest_len,
                    max_len: 12.0,
                    reel_rate: 0.0,
                    stiffness: 60_000.0,
                    damping: 0.0,
                    max_tension_n: 500_000.0,
                    pyro_group_mask: 1,
                    ..TetherSpec::inactive()
                }
                .with_collision(TetherCollisionConfig {
                    collision_enabled: true,
                    sub_segments: 2,
                    radius_m: 0.025,
                    contact_stiffness_n_m: 30_000.0,
                    contact_damping_n_s_m: 800.0,
                    friction_coeff: 0.35,
                    shear_break_force_n: 0.0,
                    melt_temp_k: f64::INFINITY,
                }),
            )
            .unwrap();

        let guards = SeparationGuardPool::new();
        world.detect_collisions(&guards, &());
        let ref_pt = Vec3Local::zero();
        let handles = [h_a, h_b, h_c];
        let (p0, l0) = system_momentum(&world, &handles, ref_pt);

        let mut peak_fn = 0.0_f64;
        for step_idx in 0..8 {
            for (_, b) in world.bodies.iter_mut() {
                b.reset_forces(false);
                b.reset_torques(false);
            }
            let out = tethers.step_and_apply_with_collisions(
                &mut world,
                &guards,
                None,
                (step_idx as f64) * dt,
                dt,
            );
            //Verifica deduplicación en frontera s=0.5: a lo sumo 1 contacto por obstáculo
            assert!(out.contact_count <= 1);
            peak_fn = peak_fn.max(out.max_contact_force_n);
            world.step_with_events(&guards, &());
        }

        let (p1, l1) = system_momentum(&world, &handles, ref_pt);
        (
            peak_fn,
            world.bodies[h_c].linvel().y,
            world.bodies[h_c].angvel().length(),
            (p1 - p0).norm(),
            (l1 - l0).norm(),
        )
    };

    //Cuerda floja (rest_len=9.0 > L=8.0 -> T=0) vs cuerda tensa (rest_len=7.0 -> T=60,000 N)
    let (fn_slack, vy_slack, _, err_p_s, err_l_s) = run_midpoint_case(9.0);
    let (fn_taut, vy_taut, w_taut, err_p_t, err_l_t) = run_midpoint_case(7.0);

    assert!(fn_taut > fn_slack + 500.0, "efecto polea 2*T*sin(theta/2) no incrementó F_n: slack={fn_slack}, taut={fn_taut}");
    assert!(vy_taut > vy_slack, "cuerda tensa debe desacelerar más que cuerda floja");
    assert!(w_taut > 1e-3, "sin torque/velocidad angular en impacto en s=0.5");
    assert!(err_p_s < 1e-9 && err_l_s < 1e-9);
    assert!(err_p_t < 1e-9 && err_l_t < 1e-9);
}

//Prueba V3(a): impacto con F_n > F_shear_break corta la cuerda en el mismo sub-step, T -> 0 y emite evento con 0 B
#[test]
fn m2_v3a_shear_impact_severs_tether_same_substep_and_zero_alloc() {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    let dt = 1.0 / 240.0;
    world.integration_parameters.dt = dt;

    let (h_a, _) = world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(-4.0, 0.0, 0.0)),
            Vector::ZERO,
            Vector::ZERO,
        ),
        compound_ball_collider(0.3, stage_mutual_groups(GROUP_STAGE_0), 0.2, 0.1),
    );
    let (h_b, _) = world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(4.0, 0.0, 0.0)),
            Vector::ZERO,
            Vector::ZERO,
        ),
        compound_ball_collider(0.3, stage_mutual_groups(GROUP_STAGE_0), 0.2, 0.1),
    );
    attach_spherical_mass(&mut world, h_a, 200.0, 0.3);
    attach_spherical_mass(&mut world, h_b, 200.0, 0.3);

    //Proyectil de 80 kg a 25 m/s impactando en el centro de la cuerda tensa
    let (h_c, _) = world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(0.0, 0.28, 0.0)),
            Vector::new(0.0, -25.0, 0.0),
            Vector::ZERO,
        ),
        compound_cuboid_collider(
            Vector::new(0.35, 0.30, 0.35),
            stage_mutual_groups(GROUP_DEBRIS),
            0.2,
            0.1,
        ),
    );
    attach_spherical_mass(&mut world, h_c, 80.0, 0.35);

    let mut tethers = TetherPool::new();
    let tid = tethers
        .add_tether(
            h_a,
            h_b,
            TetherSpec {
                anchor_a_body: Vec3Body::zero(),
                anchor_b_body: Vec3Body::zero(),
                rest_len: 7.0,
                max_len: 10.0,
                reel_rate: 0.0,
                stiffness: 15_000.0,
                damping: 0.0,
                max_tension_n: 500_000.0,
                pyro_group_mask: 1,
                ..TetherSpec::inactive()
            }
            .with_collision(TetherCollisionConfig {
                collision_enabled: true,
                sub_segments: 2,
                radius_m: 0.025,
                contact_stiffness_n_m: 50_000.0,
                contact_damping_n_s_m: 1_500.0,
                friction_coeff: 0.35,
                shear_break_force_n: 20_000.0,
                melt_temp_k: f64::INFINITY,
            }),
        )
        .unwrap();

    let guards = SeparationGuardPool::new();
    world.detect_collisions(&guards, &());

    let mut out = physics_core::propulsion::tethers::TetherPoolStepOutput::zero();
    let (allocs, bytes) = measure_allocs(|| {
        out = tethers.step_and_apply_with_collisions(&mut world, &guards, None, 1.25, dt);
    });
    assert_eq!(allocs, 0, "corte por cizalla asignó {allocs} veces ({bytes} B)");
    assert_eq!(bytes, 0);

    //Corte inmediato en el mismo sub-step: severed == true, T == 0 y TetherSeveredEvent emitido
    assert!(tethers.tethers[tid].severed);
    assert!(!tethers.tethers[tid].active);
    assert_eq!(tethers.tethers[tid].sever_cause, TetherSeverCause::ShearImpact);
    assert_eq!(tethers.tethers[tid].last_tension_n, 0.0);
    assert_eq!(out.tensions_n[tid], 0.0);
    assert_eq!(out.total_tension_n, 0.0);
    assert_ne!(out.shear_severed_mask & (1 << tid), 0);

    let ev = tethers
        .severed_events
        .pop()
        .expect("debe emitir TetherSeveredEvent por cizalla");
    assert_eq!(ev.tether_id, tid as u16);
    assert_eq!(ev.cause, TetherSeverCause::ShearImpact);
    assert_eq!(ev.obstacle_body, Some(h_c));
    assert!(ev.load_n > 20_000.0);
    assert!((ev.sim_time_s - 1.25).abs() < 1e-12);
}

//Prueba V3(b): contacto con AeroBodySlice a T > melt_temp_k corta la cuerda en el mismo sub-step con 0 B
#[test]
fn m2_v3b_thermal_melt_against_hot_aero_body_slice_severs_tether_zero_alloc() {
    let mut sim = PhysicsSimulation::with_planet(presets::moon_vacuum(), 2001);
    sim.gravity_scale = 0.0;
    let dt = 1.0 / 240.0;

    let (h_a, _) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(-4.0, 200.0, 0.0)),
            Vector::ZERO,
            Vector::ZERO,
        ),
        compound_ball_collider(0.3, stage_mutual_groups(GROUP_STAGE_0), 0.2, 0.1),
    );
    let (h_b, _) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(4.0, 200.0, 0.0)),
            Vector::ZERO,
            Vector::ZERO,
        ),
        compound_ball_collider(0.3, stage_mutual_groups(GROUP_STAGE_0), 0.2, 0.1),
    );
    attach_spherical_mass(&mut sim.world, h_a, 200.0, 0.3);
    attach_spherical_mass(&mut sim.world, h_b, 200.0, 0.3);

    //Obstáculo registrado en AeroWorld con malla propia inicialmente fría (300 K < 520 K)
    let (h_hot, _) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(0.0, 200.28, 0.0)),
            Vector::ZERO,
            Vector::ZERO,
        ),
        compound_ball_collider(0.30, stage_mutual_groups(GROUP_DEBRIS), 0.2, 0.1),
    );
    attach_spherical_mass(&mut sim.world, h_hot, 40.0, 0.30);

    let cold_mesh = AeroMeshSoa::geodesic_sphere(0.30, 1, Vec3Body::zero(), 300.0);
    let mat_id = sim
        .aero_world
        .register_or_find_material(ThermalMaterial::default())
        .unwrap();
    let aero_id = sim
        .aero_world
        .register_body(AeroBodyRegistration {
            rb_handle: h_hot,
            mass_id: 0,
            mesh: &cold_mesh,
            r_nose: 0.30,
            damping: PitchDampingModel::zero(),
            default_material_id: mat_id,
            panel_material_ids: None,
            active_exposure: 0xFF,
        })
        .unwrap();

    let tid = sim
        .tether_pool
        .add_tether(
            h_a,
            h_b,
            TetherSpec {
                anchor_a_body: Vec3Body::zero(),
                anchor_b_body: Vec3Body::zero(),
                rest_len: 7.0,
                max_len: 10.0,
                reel_rate: 0.0,
                stiffness: 12_000.0,
                damping: 0.0,
                max_tension_n: 500_000.0,
                pyro_group_mask: 1,
                ..TetherSpec::inactive()
            }
            .with_collision(TetherCollisionConfig {
                collision_enabled: true,
                sub_segments: 2,
                radius_m: 0.025,
                contact_stiffness_n_m: 15_000.0,
                contact_damping_n_s_m: 300.0,
                friction_coeff: 0.35,
                shear_break_force_n: 500_000.0,
                melt_temp_k: 520.0,
            }),
        )
        .unwrap();

    sim.world.detect_collisions(&sim.separation_guards, &());

    //1. Control frío (300 K < 520 K): contacto físico sin fusión
    let cold_out = sim.tether_pool.step_and_apply_with_collisions(
        &mut sim.world,
        &sim.separation_guards,
        Some(&sim.aero_world),
        0.5,
        dt,
    );
    assert!(cold_out.contact_count == 1);
    assert!(!sim.tether_pool.tethers[tid].severed);
    assert!(sim.tether_pool.tethers[tid].active);
    assert!(cold_out.tensions_n[tid] > 10_000.0);

    //2. Calienta el AeroBodySlice a 1,250 K > 520 K: debe cortar por fusión térmica con 0 B en heap
    let slice = sim.aero_world.bodies[aero_id];
    let start = slice.panel_start as usize;
    let end = start + (slice.panel_count as usize);
    sim.aero_world.wall_temp[start..end].fill(1_250.0);

    let mut hot_out = physics_core::propulsion::tethers::TetherPoolStepOutput::zero();
    let (allocs, bytes) = measure_allocs(|| {
        hot_out = sim.tether_pool.step_and_apply_with_collisions(
            &mut sim.world,
            &sim.separation_guards,
            Some(&sim.aero_world),
            0.75,
            dt,
        );
    });
    assert_eq!(allocs, 0, "fusión térmica asignó {allocs} veces ({bytes} B)");
    assert_eq!(bytes, 0);

    assert!(sim.tether_pool.tethers[tid].severed);
    assert!(!sim.tether_pool.tethers[tid].active);
    assert_eq!(
        sim.tether_pool.tethers[tid].sever_cause,
        TetherSeverCause::ThermalMelt
    );
    assert_eq!(sim.tether_pool.tethers[tid].last_tension_n, 0.0);
    assert_eq!(hot_out.tensions_n[tid], 0.0);
    assert_ne!(hot_out.thermal_severed_mask & (1 << tid), 0);

    let ev = sim
        .tether_pool
        .severed_events
        .pop()
        .expect("debe emitir TetherSeveredEvent por fusión térmica");
    assert_eq!(ev.cause, TetherSeverCause::ThermalMelt);
    assert_eq!(ev.obstacle_body, Some(h_hot));
    assert!((ev.obstacle_temp_k - 1_250.0).abs() < 1e-9);
}

//Verifica colisión y corte emergente de la línea de suspensión del paracaídas desde mars2020.json
#[test]
fn m2_parachute_riser_from_blueprint_severs_when_contacted_by_hot_body() {
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 2002);
    let p_idx = vehicles::spawn_mars2020_ballast_capsule(
        &mut sim,
        Vec3Local::new(0.0, 10_000.0, 0.0),
        Vec3Local::new(350.0, -50.0, 0.0),
        QuatBodyToLocal::identity(),
        false,
    );
    let craft_h = sim.aero_bodies[p_idx].handle;
    let canopy_h = sim.deploy_parachute().expect("despliegue de paracaídas");

    //Avanza para que la campana se aleje de la cápsula y la guarda de separación se libere
    for _ in 0..30 {
        sim.step(1.0 / 60.0);
    }
    assert!(!sim.parachute.as_ref().unwrap().is_riser_severed());

    //Inserta un fragmento caliente (1,400 K > 520 K) intersectando el punto medio de la línea
    let p_craft = sim.world.bodies[craft_h].translation();
    let p_canopy = sim.world.bodies[canopy_h].translation();
    let mid = (p_craft + p_canopy) * 0.5;
    let v_craft = sim.world.bodies[craft_h].linvel();

    let (h_hot, _) = sim.world.insert(
        separable_rigid_body_builder(Pose::from_translation(mid), v_craft, Vector::ZERO),
        compound_ball_collider(1.2, stage_mutual_groups(GROUP_DEBRIS), 0.3, 0.1),
    );
    attach_spherical_mass(&mut sim.world, h_hot, 50.0, 1.2);
    let hot_mesh = AeroMeshSoa::geodesic_sphere(1.0, 1, Vec3Body::zero(), 1_400.0);
    let mat_id = sim
        .aero_world
        .register_or_find_material(ThermalMaterial::default())
        .unwrap();
    let _ = sim
        .aero_world
        .register_body(AeroBodyRegistration {
            rb_handle: h_hot,
            mass_id: 0,
            mesh: &hot_mesh,
            r_nose: 1.0,
            damping: PitchDampingModel::zero(),
            default_material_id: mat_id,
            panel_material_ids: None,
            active_exposure: 0xFF,
        })
        .unwrap();

    sim.step(1.0 / 60.0);

    assert!(
        sim.parachute.as_ref().unwrap().is_riser_severed(),
        "la línea de suspensión del paracaídas debió cortarse por fusión térmica"
    );
    assert_eq!(sim.summary.parachute_tension_n, 0.0);
    let ev = sim
        .tether_pool
        .severed_events
        .pop()
        .expect("debe emitirse TetherSeveredEvent para la línea del paracaídas");
    assert_eq!(ev.cause, TetherSeverCause::ThermalMelt);
    assert_eq!(ev.obstacle_body, Some(h_hot));
}

//Verifica colisión Zero-Heap de cable contra TerrainDem HeightField y carga/validación declarativa desde JSON
#[test]
fn m2_tether_heightfield_contact_zero_alloc_and_blueprint_json_validation() {
    let bp = vehicles::mars2020_blueprint();
    assert!(!bp.tethers.is_empty());
    let chute_spec = bp.build_parachute_deploy_spec().unwrap();
    assert!(chute_spec.riser_collision.collision_enabled);
    assert_eq!(chute_spec.riser_collision.sub_segments, 4);
    assert!((chute_spec.riser_collision.melt_temp_k - 520.0).abs() < 1e-9);

    let rover_spec = bp.build_suspended_vehicle_spec().unwrap();
    assert_eq!(rover_spec.tether_count, 3);
    for i in 0..3 {
        assert!(rover_spec.tethers[i].collision_enabled);
        assert_eq!(rover_spec.tethers[i].sub_segments, 2);
        assert!((rover_spec.tethers[i].shear_break_force_n - 40_000.0).abs() < 1e-9);
    }

    //Validación estricta rechaza sub_segments fuera de 1..=4
    let mut bad_bp = bp.clone();
    bad_bp.tethers[0].sub_segments = 5;
    let bad_json = bad_bp.to_json_pretty().unwrap();
    assert!(matches!(
        VehicleBlueprint::from_json(&bad_json),
        Err(BlueprintError::InvalidTetherLayout(_))
    ));

    //Cable rozando un HeightField plano (y = 0) recibe reacción ascendente sin asignar heap
    let mut sim = PhysicsSimulation::with_planet(presets::moon_vacuum(), 2003);
    sim.gravity_scale = 0.0;
    sim.attach_terrain(TerrainDem::flat_regolith(200.0, 24));
    let dt = 1.0 / 240.0;

    let (h_a, _) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(-2.0, 0.01, 0.0)),
            Vector::new(0.0, -2.0, 0.0),
            Vector::ZERO,
        ),
        compound_ball_collider(0.1, stage_mutual_groups(GROUP_STAGE_0), 0.2, 0.1),
    );
    let (h_b, _) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(2.0, 0.01, 0.0)),
            Vector::new(0.0, -2.0, 0.0),
            Vector::ZERO,
        ),
        compound_ball_collider(0.1, stage_mutual_groups(GROUP_STAGE_0), 0.2, 0.1),
    );
    attach_spherical_mass(&mut sim.world, h_a, 50.0, 0.1);
    attach_spherical_mass(&mut sim.world, h_b, 50.0, 0.1);

    let tid = sim
        .tether_pool
        .add_tether(
            h_a,
            h_b,
            TetherSpec {
                anchor_a_body: Vec3Body::zero(),
                anchor_b_body: Vec3Body::zero(),
                rest_len: 3.5,
                max_len: 6.0,
                reel_rate: 0.0,
                stiffness: 10_000.0,
                damping: 100.0,
                max_tension_n: 200_000.0,
                pyro_group_mask: 1,
                ..TetherSpec::inactive()
            }
            .with_collision(TetherCollisionConfig::enabled_defaults()),
        )
        .unwrap();

    sim.world.detect_collisions(&sim.separation_guards, &());
    //Prepara el estado de fuerzas del sub-step (como PhysicsSimulation::step) antes de medir el hot path
    for (_, b) in sim.world.bodies.iter_mut() {
        b.reset_forces(false);
        b.reset_torques(false);
    }

    let mut out = physics_core::propulsion::tethers::TetherPoolStepOutput::zero();
    let (allocs, bytes) = measure_allocs(|| {
        out = sim.tether_pool.step_and_apply_with_collisions(
            &mut sim.world,
            &sim.separation_guards,
            None,
            0.0,
            dt,
        );
    });
    assert_eq!(allocs, 0);
    assert_eq!(bytes, 0);
    assert_eq!(out.contact_count, 1);
    assert!(out.force_on_a_local[tid].y() > 0.0);
    assert!(out.force_on_b_local[tid].y() > 0.0);
}
