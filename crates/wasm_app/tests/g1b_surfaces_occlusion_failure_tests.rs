//Pruebas de la Subfase G1b: oclusión branchless, ControlSurface (Rodrigues) y ThermalFailureQueue (G2).

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use nalgebra::{UnitQuaternion, Vector3};
use rapier3d_f64::prelude::*;

use physics_core::aero::damping::PitchDampingModel;
use physics_core::aero::mesh_soa::AeroMeshSoa;
use physics_core::aero::surfaces::{rodrigues_rotate, update_control_surfaces};
use physics_core::aero::world::{AeroBodyRegistration, AeroWorld, MAX_AERO_BODIES};
use physics_core::aero::{AeroBodyKinematics, AeroForceOutput, AeroKernelMode, AeroSolver};
use physics_core::atmosphere::wind::WindField;
use physics_core::atmosphere::{sample_atmosphere, speed_of_sound_for_planet, AtmosphereSample};
use physics_core::config::DEFAULT_INITIAL_WALL_TEMP_K;
use physics_core::mass::steiner::SubMass;
use physics_core::mass::MassPropertiesManager;
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use physics_core::physics::{
    AeroBodySpawnConfig, PhysicsSimulation, GROUP_EJECTED_FRAGMENT, GROUP_PRIMARY_CRAFT,
    GROUP_TERRAIN,
};
use physics_core::thermal::failure::{ThermalFailureCause, MAX_THERMAL_EVENTS};
use physics_core::thermal::materials::ThermalMaterial;
use physics_core::thermal::ThermalSolver;
use wasm_app::presets::{self, JEZERO_LANDING_MOLA_ELEV_M};
use wasm_app::vehicles;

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

fn synthetic_atmo(density_kg_m3: f64, temp_k: f64, knudsen: f64, ref_len_m: f64) -> AtmosphereSample {
    let mars = presets::mars_jezero();
    let a = speed_of_sound_for_planet(&mars, temp_k);
    AtmosphereSample {
        altitude_datum_m: 30_000.0,
        temperature_k: temp_k,
        pressure_pa: density_kg_m3 * mars.r_spec * temp_k,
        density_kg_m3,
        speed_of_sound_m_s: a,
        dynamic_viscosity_pa_s: 1.0e-5,
        mean_free_path_m: knudsen * ref_len_m,
        knudsen,
        gravity_m_s2: 3.65,
    }
}

//Construye una placa rectangular plana (2 triángulos por cara -> 4 paneles) para probar flaps
fn make_flap_plate_triangles(
    x_hinge: f64,
    chord_m: f64,
    span_m: f64,
    z_offset: f64,
) -> Vec<[Vector3<f64>; 3]> {
    let x0 = x_hinge;
    let x1 = x_hinge - chord_m;
    let y0 = -0.5 * span_m;
    let y1 = 0.5 * span_m;
    let t = 0.04;
    let a = Vector3::new(x0, y0, z_offset + t);
    let b = Vector3::new(x1, y0, z_offset + t);
    let c = Vector3::new(x1, y1, z_offset + t);
    let d = Vector3::new(x0, y1, z_offset + t);
    let e = Vector3::new(x0, y0, z_offset - t);
    let f = Vector3::new(x1, y0, z_offset - t);
    let g = Vector3::new(x1, y1, z_offset - t);
    let h = Vector3::new(x0, y1, z_offset - t);
    //Cara +Z (2 triángulos) y cara -Z (2 triángulos) orientadas hacia afuera
    vec![[a, c, b], [a, d, c], [e, f, g], [e, g, h]]
}

//Prueba G2 (PLAN_SIMGEN.md §7): reentrada a M = 15 con panel de aluminio expuesto (sin PICA)
//emite ThermalFailureEvent emergente cuando wall_temp >= t_fail sin lógica hardcodeada
#[test]
fn g2_exposed_aluminum_panel_at_mach_15_emits_thermal_failure_event_without_scripts() {
    let mars = presets::mars_jezero();
    let mut sim = PhysicsSimulation::with_planet(mars.clone(), 0x6200_2026);
    sim.wind_field = WindField::with_turbulence_scale(0x6200_2026, presets::mars_jezero_wind_profile(), 0.0);
    sim.rcs.enabled = false;

    //Altitud ~22 km MOLA donde M = 15 genera flujo convectivo severo
    let h_mola = 22_000.0;
    let y_local = h_mola - JEZERO_LANDING_MOLA_ELEV_M;
    let atmo = sample_atmosphere(&mars, h_mola, 2.25);
    let speed_m15 = 15.0 * atmo.speed_of_sound_m_s;

    let aluminum = ThermalMaterial::non_ablating(900.0, 0.25, 933.0, 2_700.0, 0.005);
    let shield_mat = vehicles::mars2020_pica_thermal_material();

    let sphere = AeroMeshSoa::geodesic_sphere(1.125, 2, Vec3Body::zero(), DEFAULT_INITIAL_WALL_TEMP_K);
    let mut mass_mgr = MassPropertiesManager::new();
    mass_mgr.set_component(
        0,
        SubMass::with_diagonal_inertia(1_800.0, Vec3Body::zero(), 900.0, 900.0, 900.0),
        true,
    );
    let thermal = ThermalSolver::from_planet(
        &mars,
        vehicles::mars2020_pica(),
        1.125,
        1_800.0,
        100.0,
        vehicles::MARS2020_UHF_FREQ_HZ,
    );

    let body_idx = sim.spawn_aero_body(AeroBodySpawnConfig {
        pos_local: Vec3Local::new(0.0, y_local, 0.0),
        vel_local: Vec3Local::new(speed_m15, 0.0, 0.0),
        orientation: QuatBodyToLocal::identity(),
        mesh: sphere,
        r_nose_m: 1.125,
        damping: PitchDampingModel::zero(),
        thermal_material: shield_mat,
        thermal: Some(thermal),
        mass_manager: mass_mgr,
        ablation_slot: 0,
        collider_radius_m: 1.125,
        friction: 0.6,
        restitution: 0.1,
        collision_groups: InteractionGroups::new(
            GROUP_PRIMARY_CRAFT,
            GROUP_TERRAIN,
            InteractionTestMode::And,
        ),
        fragment_collision_groups: InteractionGroups::new(
            GROUP_EJECTED_FRAGMENT,
            GROUP_TERRAIN,
            InteractionTestMode::And,
        ),
    });

    //Registra aluminio y lo asigna a dos paneles frontales: uno expuesto (bit 0) y otro ocluido (bit 1)
    let id_alu = sim
        .aero_world
        .register_material(aluminum)
        .expect("slot libre para aluminio");
    let aero_id = sim.aero_bodies[body_idx].aero_world_id;
    let start = sim.aero_world.bodies[aero_id].panel_start as usize;
    let count = sim.aero_world.bodies[aero_id].panel_count as usize;

    //Selecciona los dos paneles con mayor orientación frontal (+X) hacia el flujo incidente
    let mut best_front = Vec::new();
    for local_i in 0..count {
        let nx = sim.aero_world.nx[start + local_i];
        if nx > 0.90 {
            best_front.push((nx, local_i));
        }
    }
    best_front.sort_by(|a, b| b.0.total_cmp(&a.0));
    assert!(best_front.len() >= 2);
    let exposed_local = best_front[0].1;
    let occluded_local = best_front[1].1;

    sim.aero_world.set_body_all_exposure_bits(aero_id, 1 << 0);
    sim.aero_world.set_body_active_exposure(aero_id, 1 << 0);
    sim.aero_world
        .set_body_panel_material(aero_id, exposed_local, id_alu);
    sim.aero_world
        .set_body_panel_material(aero_id, occluded_local, id_alu);
    sim.aero_world
        .set_body_panel_exposure_bit(aero_id, occluded_local, 1 << 1);

    assert!(sim.aero_world.thermal_failures.is_empty());

    //Avanza 3 segundos a M = 15: el panel de aluminio expuesto supera t_fail (933 K); el ocluido no
    for _ in 0..(3 * 60) {
        sim.step(1.0 / 60.0);
    }

    let mut found_exposed_failure = false;
    let mut found_occluded_failure = false;
    while let Some(ev) = sim.aero_world.thermal_failures.pop() {
        if ev.local_panel_index == exposed_local as u32 {
            assert_eq!(ev.body_id, aero_id as u16);
            assert_eq!(ev.material_id, id_alu);
            assert_eq!(ev.cause, ThermalFailureCause::OverTemperature);
            assert!(ev.wall_temp_k >= aluminum.t_fail);
            assert_eq!(ev.t_fail_k, aluminum.t_fail);
            found_exposed_failure = true;
        }
        if ev.local_panel_index == occluded_local as u32 {
            found_occluded_failure = true;
        }
    }

    assert!(
        found_exposed_failure,
        "el panel de aluminio expuesto a M=15 no emitió ThermalFailureEvent (T_w={:.1} K)",
        sim.aero_world.wall_temp[start + exposed_local]
    );
    assert!(
        !found_occluded_failure,
        "el panel de aluminio ocluido falló pese a estar cubierto por máscara de exposición"
    );
    assert!(
        sim.aero_world.wall_temp[start + occluded_local] < 300.0,
        "el panel ocluido absorbió calor aerodinámico espurio: {:.1} K",
        sim.aero_world.wall_temp[start + occluded_local]
    );

    //Expone dinámicamente la cara interior (bit 1) y verifica fallo térmico emergente del segundo panel
    sim.aero_world
        .set_body_active_exposure(aero_id, (1 << 0) | (1 << 1));
    for _ in 0..(3 * 60) {
        sim.step(1.0 / 60.0);
    }

    let mut found_newly_exposed = false;
    while let Some(ev) = sim.aero_world.thermal_failures.pop() {
        if ev.local_panel_index == occluded_local as u32 {
            assert_eq!(ev.material_id, id_alu);
            assert_eq!(ev.cause, ThermalFailureCause::OverTemperature);
            assert!(ev.wall_temp_k >= aluminum.t_fail);
            found_newly_exposed = true;
        }
    }
    assert!(
        found_newly_exposed,
        "al habilitar bit 1 de active_exposure el panel de aluminio interior debió fallar (T_w={:.1} K)",
        sim.aero_world.wall_temp[start + occluded_local]
    );
}

//Verifica disparo por perforación ablativa (ablation_depth >= thickness) y cota del ring-buffer (64)
#[test]
fn g1b_ablation_burnthrough_emits_failure_and_ring_buffer_caps_at_64() {
    let mars = presets::mars_jezero();
    let mut aero = AeroWorld::new_boxed();

    //Ablador muy delgado (0.3 mm) con t_fail muy alto (4000 K) para disparar burnthrough antes que fusión
    let thin_ablator = ThermalMaterial {
        c_th: 1_100.0,
        emissivity: 0.85,
        t_pyro: 1_300.0,
        q_star: 1.4e7,
        t_fail: 4_000.0,
        density: 270.0,
        thickness: 0.0003,
    };
    let mat_id = aero.register_material(thin_ablator).unwrap();

    let sphere = AeroMeshSoa::geodesic_sphere(1.0, 2, Vec3Body::zero(), DEFAULT_INITIAL_WALL_TEMP_K);
    let body_id = aero
        .register_body(AeroBodyRegistration {
            rb_handle: RigidBodyHandle::from_raw_parts(1, 0),
            mass_id: 0,
            mesh: &sphere,
            r_nose: 1.0,
            damping: PitchDampingModel::zero(),
            default_material_id: mat_id,
            panel_material_ids: None,
            active_exposure: 0xFF,
        })
        .unwrap();

    let mut thermal = ThermalSolver::from_planet(
        &mars,
        vehicles::mars2020_pica(),
        1.0,
        2_000.0,
        100.0,
        vehicles::MARS2020_UHF_FREQ_HZ,
    );
    let atmo = synthetic_atmo(3.0e-3, 185.0, 1e-4, 2.0);
    let kin = AeroBodyKinematics {
        orientation: QuatBodyToLocal::identity(),
        velocity_cg_local: Vec3Local::new(5_200.0, 0.0, 0.0),
        wind_local: Vec3Local::zero(),
        omega_body: Vec3Body::zero(),
    };

    for _ in 0..150 {
        let _ = thermal.step_body_in_world(&mut aero, body_id, &atmo, &kin, 0.1);
    }

    assert!(
        aero.thermal_failures.total_emitted() > MAX_THERMAL_EVENTS as u64,
        "se esperaban >64 paneles perforados para probar saturación del ring-buffer: {}",
        aero.thermal_failures.total_emitted()
    );
    assert_eq!(aero.thermal_failures.len(), MAX_THERMAL_EVENTS);
    assert_eq!(
        aero.thermal_failures.dropped_count(),
        aero.thermal_failures.total_emitted() - (MAX_THERMAL_EVENTS as u64)
    );

    let mut burnthrough_count = 0usize;
    while let Some(ev) = aero.thermal_failures.pop() {
        assert_eq!(ev.cause, ThermalFailureCause::AblationBurnthrough);
        assert!(ev.ablation_depth_m >= thin_ablator.thickness);
        assert!(ev.wall_temp_k < thin_ablator.t_fail);
        burnthrough_count += 1;
    }
    assert_eq!(burnthrough_count, MAX_THERMAL_EVENTS);
}

//DoD Subfase G1b: deflexión de flap tras 10,000 ticks con deriva geométrica < 1e-12 y torque emergente
#[test]
fn g1b_control_surface_rodrigues_10000_ticks_zero_drift_and_emergent_pitch_torque() {
    let mars = presets::mars_jezero();
    let solver = AeroSolver::from_planet(&mars);
    let mut aero = AeroWorld::new_boxed();

    //Cuerpo compuesto por esfera central (80 paneles) + placa de flap trasero (4 paneles)
    let sphere_base = AeroMeshSoa::geodesic_sphere(1.0, 1, Vec3Body::zero(), 260.0);
    let n_body_panels = sphere_base.panel_count();

    let hinge_pos = [-1.15, 0.0, 0.85];
    let flap_tris = make_flap_plate_triangles(hinge_pos[0], 0.75, 1.20, hinge_pos[2]);
    let mut all_tris = Vec::with_capacity(n_body_panels + flap_tris.len());

    //Reconstruye triángulos pequeños equivalentes al cuerpo base usando esfera + flap directamente
    let mut flap_mesh = AeroMeshSoa::from_triangles(&flap_tris, Vec3Body::zero(), 2.0, 2.0, 260.0);
    assert_eq!(flap_mesh.panel_count(), 4);

    //Registra cuerpo 0 (esfera + flap como un solo conjunto de paneles)
    let raw_sphere = AeroMeshSoa::geodesic_sphere(1.0, 1, Vec3Body::zero(), 260.0);
    for i in 0..raw_sphere.panel_count() {
        let c = Vector3::new(
            raw_sphere.centroids_x.as_slice()[i],
            raw_sphere.centroids_y.as_slice()[i],
            raw_sphere.centroids_z.as_slice()[i],
        );
        let n = Vector3::new(
            raw_sphere.normals_x.as_slice()[i],
            raw_sphere.normals_y.as_slice()[i],
            raw_sphere.normals_z.as_slice()[i],
        );
        let a = raw_sphere.areas.as_slice()[i];
        //Construye triángulo en el plano tangente con centroide c, normal n y área a exactos
        let ref_v = if n.x.abs() < 0.9 {
            Vector3::new(1.0, 0.0, 0.0)
        } else {
            Vector3::new(0.0, 1.0, 0.0)
        };
        let t1 = n.cross(&ref_v).normalize();
        let t2 = n.cross(&t1).normalize();
        let side = (4.0 * a / 3.0_f64.sqrt()).sqrt();
        let r = side / 3.0_f64.sqrt();
        let p0 = c + t1 * r;
        let p1 = c + (t1 * -0.5 + t2 * (0.5 * 3.0_f64.sqrt())) * r;
        let p2 = c + (t1 * -0.5 - t2 * (0.5 * 3.0_f64.sqrt())) * r;
        all_tris.push([p0, p1, p2]);
    }
    all_tris.extend_from_slice(&flap_tris);
    flap_mesh = AeroMeshSoa::from_triangles(&all_tris, Vec3Body::zero(), 3.14, 2.0, 260.0);
    assert_eq!(flap_mesh.panel_count(), n_body_panels + 4);

    let body_id = aero
        .register_body(AeroBodyRegistration {
            rb_handle: RigidBodyHandle::from_raw_parts(7, 0),
            mass_id: 0,
            mesh: &flap_mesh,
            r_nose: 1.0,
            damping: PitchDampingModel::zero(),
            default_material_id: 0,
            panel_material_ids: None,
            active_exposure: 0xFF,
        })
        .unwrap();

    //1. Prueba de deriva tras 10,000 ticks con eje arbitrario no alineado a los ejes cartesianos
    let arbitrary_axis = [0.3, 0.85, -0.43];
    let surf_id = aero
        .register_control_surface(
            body_id,
            n_body_panels as u32,
            4,
            hinge_pos,
            arbitrary_axis,
            -0.55,
            0.55,
        )
        .expect("superficie registrada");
    assert_eq!(surf_id, 0);

    let flap_start = aero.surfaces[surf_id].panel_start as usize;
    let flap_end = flap_start + (aero.surfaces[surf_id].panel_count as usize);

    for tick in 0..10_000 {
        let cmd = 0.70 * ((tick as f64) * 0.037).sin();
        update_control_surfaces(&mut aero, &[cmd]);
        //Verifica acotamiento estricto a [min_rad, max_rad]
        assert!(
            aero.surfaces[surf_id].current_rad >= -0.55 - 1e-15
                && aero.surfaces[surf_id].current_rad <= 0.55 + 1e-15
        );
    }

    //Comprueba retorno exacto a 0 rad tras 10,000 ticks (deriva geométrica < 1e-12)
    update_control_surfaces(&mut aero, &[0.0]);
    for i in flap_start..flap_end {
        let dc = ((aero.cx[i] - aero.base_cx[i]).powi(2)
            + (aero.cy[i] - aero.base_cy[i]).powi(2)
            + (aero.cz[i] - aero.base_cz[i]).powi(2))
        .sqrt();
        let dn = ((aero.nx[i] - aero.base_nx[i]).powi(2)
            + (aero.ny[i] - aero.base_ny[i]).powi(2)
            + (aero.nz[i] - aero.base_nz[i]).powi(2))
        .sqrt();
        assert!(dc < 1e-12, "deriva geométrica en centroide tras 10k ticks: {dc:e}");
        assert!(dn < 1e-12, "deriva geométrica en normal tras 10k ticks: {dn:e}");
    }

    //Comprueba exactitud contra Rodrigues analítico a +0.35 rad tras los 10,000 ticks
    let target_angle = 0.35_f64;
    update_control_surfaces(&mut aero, &[target_angle]);
    let u = aero.surfaces[surf_id].hinge_axis_body;
    let (sin_d, cos_d) = target_angle.sin_cos();
    for i in flap_start..flap_end {
        let rel = [
            aero.base_cx[i] - hinge_pos[0],
            aero.base_cy[i] - hinge_pos[1],
            aero.base_cz[i] - hinge_pos[2],
        ];
        let exp_rel = rodrigues_rotate(rel, u, sin_d, cos_d);
        let exp_c = [
            hinge_pos[0] + exp_rel[0],
            hinge_pos[1] + exp_rel[1],
            hinge_pos[2] + exp_rel[2],
        ];
        let exp_n = rodrigues_rotate([aero.base_nx[i], aero.base_ny[i], aero.base_nz[i]], u, sin_d, cos_d);
        let err_c = ((aero.cx[i] - exp_c[0]).powi(2)
            + (aero.cy[i] - exp_c[1]).powi(2)
            + (aero.cz[i] - exp_c[2]).powi(2))
        .sqrt();
        let err_n = ((aero.nx[i] - exp_n[0]).powi(2)
            + (aero.ny[i] - exp_n[1]).powi(2)
            + (aero.nz[i] - exp_n[2]).powi(2))
        .sqrt();
        let n_norm = (aero.nx[i].powi(2) + aero.ny[i].powi(2) + aero.nz[i].powi(2)).sqrt();
        assert!(err_c < 1e-12, "error en centroide a +0.35 rad: {err_c:e}");
        assert!(err_n < 1e-12, "error en normal a +0.35 rad: {err_n:e}");
        assert!((n_norm - 1.0).abs() < 1e-14, "normal no unitaria tras rotación: {n_norm}");
    }

    //Verifica que los paneles que NO pertenecen al flap permanecieron bit a bit idénticos a base_*
    let body_start = aero.bodies[body_id].panel_start as usize;
    for i in body_start..(body_start + n_body_panels) {
        assert_eq!(aero.cx[i].to_bits(), aero.base_cx[i].to_bits());
        assert_eq!(aero.cy[i].to_bits(), aero.base_cy[i].to_bits());
        assert_eq!(aero.cz[i].to_bits(), aero.base_cz[i].to_bits());
        assert_eq!(aero.nx[i].to_bits(), aero.base_nx[i].to_bits());
    }

    //2. Verifica torque aerodinámico emergente opuesto al deflectar flap alrededor de eje Y (+20° vs -20°)
    aero.surfaces[surf_id].hinge_axis_body = [0.0, 1.0, 0.0];
    let atmo = synthetic_atmo(0.006, 200.0, 1e-5, 2.0);
    let kin = AeroBodyKinematics {
        orientation: QuatBodyToLocal::identity(),
        velocity_cg_local: Vec3Local::new(1_200.0, 0.0, 0.0),
        wind_local: Vec3Local::zero(),
        omega_body: Vec3Body::zero(),
    };

    update_control_surfaces(&mut aero, &[0.0]);
    let out_zero = solver.evaluate_world_body(&aero, body_id, [0.0, 0.0, 0.0], &atmo, &kin);

    update_control_surfaces(&mut aero, &[20.0_f64.to_radians()]);
    let out_pos = solver.evaluate_world_body(&aero, body_id, [0.0, 0.0, 0.0], &atmo, &kin);

    update_control_surfaces(&mut aero, &[-20.0_f64.to_radians()]);
    let out_neg = solver.evaluate_world_body(&aero, body_id, [0.0, 0.0, 0.0], &atmo, &kin);

    let d_tau_pos = out_pos.torque_body.y() - out_zero.torque_body.y();
    let d_tau_neg = out_neg.torque_body.y() - out_zero.torque_body.y();
    assert!(
        d_tau_pos.abs() > 50.0 && d_tau_neg.abs() > 50.0,
        "deflexión del flap no generó torque de control significativo: pos={d_tau_pos:.2}, neg={d_tau_neg:.2}"
    );
    assert!(
        d_tau_pos * d_tau_neg < 0.0,
        "deflexiones opuestas (+20° vs -20°) deben generar torques de signo opuesto: pos={d_tau_pos:.2}, neg={d_tau_neg:.2}"
    );
}

//Verifica exactitud Escalar vs SIMD128 (< 1e-12) y linealidad con máscara de oclusión branchless por carril
#[test]
fn g1b_branchless_occlusion_mask_scalar_vs_simd128_exactness_and_superposition() {
    let mars = presets::mars_jezero();
    let solver = AeroSolver::from_planet(&mars);
    let mut aero = AeroWorld::new_boxed();

    let capsule = vehicles::mars2020_aeroshell_structural(420.0);
    let body_id = aero
        .register_body(AeroBodyRegistration {
            rb_handle: RigidBodyHandle::from_raw_parts(3, 0),
            mass_id: 0,
            mesh: &capsule,
            r_nose: 1.125,
            damping: PitchDampingModel::zero(),
            default_material_id: 0,
            panel_material_ids: None,
            active_exposure: 0xFF,
        })
        .unwrap();

    //Asigna bits distintos en carriles pares e impares (1 << (i % 4)) para verificar orden de carriles SIMD
    let count = aero.bodies[body_id].panel_count as usize;
    for local_i in 0..count {
        aero.set_body_panel_exposure_bit(body_id, local_i, 1u8 << (local_i % 4));
    }

    let atmo = synthetic_atmo(3.0e-5, 175.0, 0.25, 4.5);
    let kin = AeroBodyKinematics {
        orientation: QuatBodyToLocal(UnitQuaternion::from_euler_angles(0.45, -0.72, 1.08)),
        velocity_cg_local: Vec3Local::new(2_600.0, -380.0, -540.0),
        wind_local: Vec3Local::new(-10.0, 2.0, 5.0),
        omega_body: Vec3Body::new(0.12, -0.28, 0.19),
    };
    let cg = [-0.945, 0.0, -0.1378];

    //1. Equivalencia Escalar vs SIMD128 bajo múltiples máscaras asimétricas
    let masks: [u8; 6] = [0x00, 0x01, 0x02, 0x05, 0x0A, 0x0F];
    for mask in masks {
        aero.set_body_active_exposure(body_id, mask);
        let s = solver.evaluate_world_body_with_mode(&aero, body_id, cg, &atmo, &kin, AeroKernelMode::Scalar);
        let v = solver.evaluate_world_body_with_mode(&aero, body_id, cg, &atmo, &kin, AeroKernelMode::Simd);
        let df = (s.force_local - v.force_local).norm();
        let dt = (s.torque_local - v.torque_local).norm();
        assert!(
            df < 1e-12 && dt < 1e-12,
            "divergencia Escalar vs SIMD128 con máscara 0x{mask:02X}: dF={df:e}, dTau={dt:e}"
        );
        if mask == 0x00 {
            assert_eq!(v.force_local.norm(), 0.0);
            assert_eq!(v.torque_local.norm(), 0.0);
        } else {
            assert!(v.force_local.norm() > 0.0);
        }
    }

    //2. Superposición exacta sobre conjuntos disjuntos de paneles: (0x05 | 0x0A) == 0x0F
    aero.set_body_active_exposure(body_id, 0x05);
    let out_a = solver.evaluate_world_body(&aero, body_id, cg, &atmo, &kin);
    aero.set_body_active_exposure(body_id, 0x0A);
    let out_b = solver.evaluate_world_body(&aero, body_id, cg, &atmo, &kin);
    aero.set_body_active_exposure(body_id, 0x0F);
    let out_ab = solver.evaluate_world_body(&aero, body_id, cg, &atmo, &kin);

    assert!(((out_a.force_local + out_b.force_local) - out_ab.force_local).norm() < 1e-12);
    assert!(((out_a.torque_local + out_b.torque_local) - out_ab.torque_local).norm() < 1e-12);
}

//Verifica 0 bytes asignados en heap al combinar update_control_surfaces + oclusión SIMD128 + ThermalFailureQueue
#[test]
fn g1b_surfaces_occlusion_and_failure_queue_hot_path_is_zero_heap_alloc() {
    let mars = presets::mars_jezero();
    let solver = AeroSolver::from_planet(&mars);
    let mut phys = PhysicsWorld::new();
    phys.gravity = Vector::ZERO;
    let mut aero = AeroWorld::new_boxed();

    let alu = ThermalMaterial::non_ablating(900.0, 0.25, 933.0, 2_700.0, 0.005);
    let id_alu = aero.register_material(alu).unwrap();
    let mesh = AeroMeshSoa::geodesic_sphere(1.0, 2, Vec3Body::zero(), DEFAULT_INITIAL_WALL_TEMP_K);

    let (h, _) = phys.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(0.0, 25_000.0, 0.0))
            .linvel(Vector::new(4_500.0, -300.0, 0.0))
            .can_sleep(false),
        ColliderBuilder::ball(1.0).density(0.0),
    );
    let body_id = aero
        .register_body(AeroBodyRegistration {
            rb_handle: h,
            mass_id: 0,
            mesh: &mesh,
            r_nose: 1.0,
            damping: PitchDampingModel::zero(),
            default_material_id: id_alu,
            panel_material_ids: None,
            active_exposure: 0x05,
        })
        .unwrap();

    let count = aero.bodies[body_id].panel_count as usize;
    for local_i in 0..count {
        aero.set_body_panel_exposure_bit(body_id, local_i, 1u8 << (local_i % 4));
    }
    aero.register_control_surface(body_id, 0, 16, [-0.5, 0.0, 0.5], [0.0, 1.0, 0.0], -0.4, 0.4)
        .unwrap();

    let mut thermal = ThermalSolver::from_planet(
        &mars,
        vehicles::mars2020_pica(),
        1.0,
        2_000.0,
        100.0,
        vehicles::MARS2020_UHF_FREQ_HZ,
    );
    let atmo = synthetic_atmo(2.5e-3, 185.0, 1e-4, 2.0);
    let kin = AeroBodyKinematics {
        orientation: QuatBodyToLocal::identity(),
        velocity_cg_local: Vec3Local::new(4_500.0, -300.0, 0.0),
        wind_local: Vec3Local::zero(),
        omega_body: Vec3Body::zero(),
    };
    let cgs = [[0.0, 0.0, 0.0]];
    let mut out_forces = [AeroForceOutput::zero(); MAX_AERO_BODIES];
    let mut out_atmo = [None; MAX_AERO_BODIES];

    let (allocs, bytes) = measure_allocs(|| {
        for step in 0..100 {
            let cmd = 0.3 * ((step as f64) * 0.1).sin();
            update_control_surfaces(&mut aero, &[cmd]);
            solver.evaluate_world_into(
                &aero,
                &phys.bodies,
                &cgs,
                &mars,
                1.0,
                Vec3Local::zero(),
                AeroKernelMode::Simd,
                &mut out_forces,
                &mut out_atmo,
            );
            solver.step_world_forces(
                &aero,
                &mut phys.bodies,
                &cgs,
                &mars,
                1.0,
                Vec3Local::zero(),
                &mut out_forces,
            );
            let _ = thermal.step_body_in_world(&mut aero, body_id, &atmo, &kin, 0.05);
        }
    });

    assert!(
        aero.thermal_failures.total_emitted() > 0,
        "el hot path medido debió emitir eventos de fallo térmico"
    );
    assert_eq!(allocs, 0, "hot path G1b asignó {allocs} veces ({bytes} B)");
    assert_eq!(bytes, 0);
}
