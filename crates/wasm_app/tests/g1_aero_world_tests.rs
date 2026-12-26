//Pruebas unitarias e integración de la Subfase G1a: AeroWorld multi-cuerpo, C_mq por cuerpo y ThermalMaterial.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use nalgebra::{UnitQuaternion, Vector3};
use rapier3d_f64::prelude::*;

use physics_core::aero::damping::{eval_cmq_lut, PitchDampingModel, CMQ_LUT_LEN};
use physics_core::aero::mesh_soa::{AeroMeshSoa, SphereConeParams};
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

//Construye una malla cerrada con número de paneles NO múltiplo de 8 para probar alineación y relleno SIMD
fn make_non_multiple_of_8_closed_mesh(radius_m: f64) -> AeroMeshSoa {
    //Bipirámide de 7 caras por hemisferio -> 14 triángulos (14 % 8 = 6)
    const N_SIDES: usize = 7;
    let apex_pos = Vector3::new(radius_m, 0.0, 0.0);
    let apex_neg = Vector3::new(-radius_m * 0.8, 0.0, 0.0);
    let mut ring = Vec::with_capacity(N_SIDES);
    for k in 0..N_SIDES {
        let phi = (k as f64) * core::f64::consts::TAU / (N_SIDES as f64);
        ring.push(Vector3::new(0.0, radius_m * phi.cos(), radius_m * phi.sin()));
    }
    let mut tris = Vec::with_capacity(N_SIDES * 2);
    for k in 0..N_SIDES {
        let a = ring[k];
        let b = ring[(k + 1) % N_SIDES];
        let mut t1 = [apex_pos, a, b];
        let c1 = (t1[0] + t1[1] + t1[2]) / 3.0;
        if (t1[1] - t1[0]).cross(&(t1[2] - t1[0])).dot(&c1) < 0.0 {
            t1.swap(1, 2);
        }
        tris.push(t1);

        let mut t2 = [apex_neg, b, a];
        let c2 = (t2[0] + t2[1] + t2[2]) / 3.0;
        if (t2[1] - t2[0]).cross(&(t2[2] - t2[0])).dot(&c2) < 0.0 {
            t2.swap(1, 2);
        }
        tris.push(t2);
    }
    let ref_area = core::f64::consts::PI * radius_m * radius_m;
    AeroMeshSoa::from_triangles(&tris, Vec3Body::zero(), ref_area, 2.0 * radius_m, 260.0)
}

//Prueba G1 (PLAN_SIMGEN.md §7): separar escudo, backshell y rover a M = 1.5;
//los 3 cuerpos desaceleran y rotan simultáneamente según sus propias mallas, r_cg_body y C_mq(M)
#[test]
fn g1_three_separated_bodies_at_mach_1_5_decelerate_and_rotate_by_own_mesh_and_cg() {
    let mars = presets::mars_jezero();
    let mut sim = PhysicsSimulation::with_planet(mars.clone(), 0x61A0_2026);
    sim.wind_field = WindField::with_turbulence_scale(0x61A0_2026, presets::mars_jezero_wind_profile(), 0.0);
    sim.rcs.enabled = false;

    //Altitud donde M = 1.5 genera presión dinámica apreciable (~8.5 km MOLA)
    let h_mola = 8_500.0;
    let y_local = h_mola - JEZERO_LANDING_MOLA_ELEV_M;
    let atmo = sample_atmosphere(&mars, h_mola, 4.5);
    let speed_m15 = 1.5 * atmo.speed_of_sound_m_s;

    //Actitud común inicial con ligero ángulo de ataque (alpha = 12°) para excitar dinámica rotacional
    let pitch_rad = 12.0_f64.to_radians();
    let init_rot = QuatBodyToLocal(UnitQuaternion::from_euler_angles(0.0, pitch_rad, 0.0));
    let base_vel = Vec3Local::new(speed_m15, 0.0, 0.0);

    let spawn_groups = InteractionGroups::new(
        GROUP_PRIMARY_CRAFT,
        GROUP_TERRAIN,
        InteractionTestMode::And,
    );
    let frag_groups = InteractionGroups::new(
        GROUP_EJECTED_FRAGMENT,
        GROUP_TERRAIN,
        InteractionTestMode::And,
    );

    //Cuerpo 0: Backshell (cono-esfera 70°, z_cg negativo -> cabeceo en sentido A, C_mq propio activo)
    let backshell_mesh = vehicles::mars2020_aeroshell_structural(DEFAULT_INITIAL_WALL_TEMP_K);
    let mut backshell_mass = MassPropertiesManager::new();
    backshell_mass.set_component(
        0,
        SubMass::with_diagonal_inertia(520.0, Vec3Body::new(-1.15, 0.0, -0.14), 480.0, 390.0, 390.0),
        true,
    );
    let idx_backshell = sim.spawn_aero_body(AeroBodySpawnConfig {
        pos_local: Vec3Local::new(-6.0, y_local, 0.0),
        vel_local: base_vel + Vec3Local::new(-1.5, 0.0, 0.0),
        orientation: init_rot,
        mesh: backshell_mesh,
        r_nose_m: 1.125,
        damping: vehicles::mars2020_pitch_damping(),
        thermal_material: vehicles::mars2020_pica_thermal_material(),
        thermal: None,
        mass_manager: backshell_mass,
        ablation_slot: 0,
        collider_radius_m: 1.8,
        friction: 0.6,
        restitution: 0.1,
        collision_groups: spawn_groups,
        fragment_collision_groups: frag_groups,
    });

    //Cuerpo 1: Escudo térmico (cono-esfera plano ancho, z_cg positivo opuesto, has_cmq_lut = false)
    let shield_params = SphereConeParams::new(1.125, 4.5, 70.0, 0.95, 1.75);
    let shield_mesh = AeroMeshSoa::sphere_cone_structural(shield_params, DEFAULT_INITIAL_WALL_TEMP_K);
    let mut shield_mass = MassPropertiesManager::new();
    shield_mass.set_component(
        0,
        SubMass::with_diagonal_inertia(440.0, Vec3Body::new(-0.35, 0.0, 0.16), 560.0, 310.0, 310.0),
        true,
    );
    let idx_shield = sim.spawn_aero_body(AeroBodySpawnConfig {
        pos_local: Vec3Local::new(6.0, y_local, 0.0),
        vel_local: base_vel + Vec3Local::new(1.8, 0.0, 0.0),
        orientation: init_rot,
        mesh: shield_mesh,
        r_nose_m: 1.125,
        damping: PitchDampingModel::zero(),
        thermal_material: vehicles::mars2020_pica_thermal_material(),
        thermal: None,
        mass_manager: shield_mass,
        ablation_slot: 0,
        collider_radius_m: 1.2,
        friction: 0.6,
        restitution: 0.1,
        collision_groups: spawn_groups,
        fragment_collision_groups: frag_groups,
    });

    //Cuerpo 2: Rover compacto (esfera geodésica más pesada, y_cg desplazado -> guiñada en Z, C_mq constante)
    let rover_mesh = AeroMeshSoa::geodesic_sphere(1.05, 2, Vec3Body::zero(), DEFAULT_INITIAL_WALL_TEMP_K);
    let mut rover_mass = MassPropertiesManager::new();
    rover_mass.set_component(
        0,
        SubMass::with_diagonal_inertia(1_025.0, Vec3Body::new(-0.30, 0.22, 0.0), 420.0, 510.0, 460.0),
        true,
    );
    let idx_rover = sim.spawn_aero_body(AeroBodySpawnConfig {
        pos_local: Vec3Local::new(0.0, y_local, 8.0),
        vel_local: base_vel + Vec3Local::new(0.0, 0.0, 1.2),
        orientation: init_rot,
        mesh: rover_mesh,
        r_nose_m: 1.05,
        damping: PitchDampingModel::constant(-0.22),
        thermal_material: ThermalMaterial::non_ablating(900.0, 0.3, 933.0, 2_700.0, 0.008),
        thermal: None,
        mass_manager: rover_mass,
        ablation_slot: 0,
        collider_radius_m: 1.0,
        friction: 0.6,
        restitution: 0.1,
        collision_groups: spawn_groups,
        fragment_collision_groups: frag_groups,
    });

    assert_eq!(sim.aero_world.body_count, 3);
    assert!(sim.aero_world.bodies[idx_backshell].has_cmq_lut);
    assert!(!sim.aero_world.bodies[idx_shield].has_cmq_lut);
    assert!(sim.aero_world.bodies[idx_rover].has_cmq_lut);

    let h_back = sim.aero_bodies[idx_backshell].handle;
    let h_shield = sim.aero_bodies[idx_shield].handle;
    let h_rover = sim.aero_bodies[idx_rover].handle;

    let v0_back = sim.world.bodies[h_back].linvel().x;
    let v0_shield = sim.world.bodies[h_shield].linvel().x;
    let v0_rover = sim.world.bodies[h_rover].linvel().x;

    //Verifica que el torque inicial sobre cada cuerpo responde a su propio r_cg_body y malla
    sim.step(1.0 / 60.0);
    let tau_back_0 = sim.aero_bodies[idx_backshell].last_aero.torque_body;
    let tau_shield_0 = sim.aero_bodies[idx_shield].last_aero.torque_body;
    let tau_rover_0 = sim.aero_bodies[idx_rover].last_aero.torque_body;
    assert!(
        tau_back_0.y().abs() > 10.0 && tau_shield_0.y().abs() > 10.0,
        "torques de cabeceo nulos: back={tau_back_0:?}, shield={tau_shield_0:?}"
    );
    assert!(
        tau_back_0.y() * tau_shield_0.y() < 0.0,
        "backshell y escudo con z_cg opuestos deben experimentar signos de torque opuestos: back={}, shield={}",
        tau_back_0.y(),
        tau_shield_0.y()
    );
    assert!(
        tau_rover_0.z().abs() > 10.0,
        "rover con y_cg desplazado debe experimentar torque en Z propio: rover={tau_rover_0:?}"
    );

    //Simula 4 segundos de vuelo libre simultáneo de los 3 cuerpos separados
    for _ in 0..(4 * 60) {
        sim.step(1.0 / 60.0);
    }

    let vx_back = sim.world.bodies[h_back].linvel().x;
    let vx_shield = sim.world.bodies[h_shield].linvel().x;
    let vx_rover = sim.world.bodies[h_rover].linvel().x;
    let dv_back = v0_back - vx_back;
    let dv_shield = v0_shield - vx_shield;
    let dv_rover = v0_rover - vx_rover;

    //Los 3 cuerpos desaceleran físicamente por su propio arrastre aerodinámico
    assert!(dv_back > 15.0, "backshell no desaceleró suficiente: dv={dv_back:.2} m/s");
    assert!(dv_shield > 15.0, "escudo no desaceleró suficiente: dv={dv_shield:.2} m/s");
    assert!(dv_rover > 1.5, "rover no desaceleró suficiente: dv={dv_rover:.2} m/s");

    //El escudo y el backshell (mayor área/masa) frenan mucho más que el rover denso y compacto
    assert!(
        dv_shield > dv_rover * 3.0 && dv_back > dv_rover * 3.0,
        "desaceleraciones no reflejan coeficientes balísticos distintos: back={dv_back:.2}, shield={dv_shield:.2}, rover={dv_rover:.2}"
    );

    //Los 3 cuerpos alcanzan actitudes y velocidades angulares distintas según sus propias mallas y CG
    let w_back = Vec3Local::from_glam(sim.world.bodies[h_back].angvel());
    let w_shield = Vec3Local::from_glam(sim.world.bodies[h_shield].angvel());
    let w_rover = Vec3Local::from_glam(sim.world.bodies[h_rover].angvel());
    assert!(w_back.norm() > 0.05 && w_shield.norm() > 0.05 && w_rover.norm() > 0.05);
    assert!((w_back - w_shield).norm() > 0.1);
    assert!((w_back - w_rover).norm() > 0.1);
    assert!((w_shield - w_rover).norm() > 0.1);

    //Aislamiento de r_cg_body: alterar únicamente el CG del escudo solo modifica el torque del escudo
    let cg_before = [
        sim.mass_pool.cg_body_array(sim.aero_bodies[idx_backshell].mass_id),
        sim.mass_pool.cg_body_array(sim.aero_bodies[idx_shield].mass_id),
        sim.mass_pool.cg_body_array(sim.aero_bodies[idx_rover].mass_id),
    ];
    let mut cg_after = cg_before;
    cg_after[1][2] += 0.25;

    let mut f_before = [AeroForceOutput::zero(); MAX_AERO_BODIES];
    let mut f_after = [AeroForceOutput::zero(); MAX_AERO_BODIES];
    let mut atmo_a = [None; MAX_AERO_BODIES];
    let mut atmo_b = [None; MAX_AERO_BODIES];
    sim.aero_solver.evaluate_world_into(
        &sim.aero_world,
        &sim.world.bodies,
        &cg_before,
        &sim.planet,
        1.0,
        Vec3Local::zero(),
        AeroKernelMode::Simd,
        &mut f_before,
        &mut atmo_a,
    );
    sim.aero_solver.evaluate_world_into(
        &sim.aero_world,
        &sim.world.bodies,
        &cg_after,
        &sim.planet,
        1.0,
        Vec3Local::zero(),
        AeroKernelMode::Simd,
        &mut f_after,
        &mut atmo_b,
    );
    assert_eq!(f_before[0].torque_local, f_after[0].torque_local);
    assert_eq!(f_before[2].torque_local, f_after[2].torque_local);
    assert!(
        (f_before[1].torque_local - f_after[1].torque_local).norm() > 100.0,
        "desplazar r_cg_body del escudo no alteró su torque"
    );
}

//Verifica equivalencia Escalar vs SIMD128 (< 1e-12) y aplicación directa a body.rb_handle en AeroWorld
#[test]
fn g1_aero_world_scalar_vs_simd128_exactness_and_rapier_apply_across_three_bodies() {
    let mars = presets::mars_jezero();
    let solver = AeroSolver::from_planet(&mars);

    let build_world = || -> (PhysicsWorld, Box<AeroWorld>, [RigidBodyHandle; 3], [[f64; 3]; 3]) {
        let mut phys = PhysicsWorld::new();
        phys.gravity = Vector::ZERO;
        phys.integration_parameters.dt = 1.0 / 120.0;

        let mut aero = AeroWorld::new_boxed();
        let mesh0 = make_non_multiple_of_8_closed_mesh(1.3);
        let mesh1 = vehicles::mars2020_aeroshell_structural(520.0);
        let mesh2 = AeroMeshSoa::geodesic_sphere(1.1, 2, Vec3Body::zero(), 340.0);
        assert_ne!(mesh0.panel_count() % 8, 0);

        let configs = [
            (
                Vec3Local::new(0.0, 28_000.0, 0.0),
                Vec3Local::new(2_600.0, -310.0, 140.0),
                Vec3Local::new(0.25, -0.40, 0.18),
                QuatBodyToLocal(UnitQuaternion::from_euler_angles(0.41, -0.73, 1.12)),
                [-0.22, 0.11, -0.09],
                &mesh0,
                1.3,
                PitchDampingModel::constant(-0.14),
            ),
            (
                Vec3Local::new(50.0, 35_000.0, -25.0),
                Vec3Local::new(4_100.0, -520.0, -240.0),
                Vec3Local::new(-0.18, 0.33, -0.27),
                QuatBodyToLocal(UnitQuaternion::from_euler_angles(-0.62, 0.85, -0.34)),
                [-0.945, 0.0, -0.1378],
                &mesh1,
                1.125,
                vehicles::mars2020_pitch_damping(),
            ),
            (
                Vec3Local::new(-40.0, 52_000.0, 60.0),
                Vec3Local::new(3_200.0, -180.0, 490.0),
                Vec3Local::new(0.51, 0.19, -0.44),
                QuatBodyToLocal(UnitQuaternion::from_euler_angles(1.25, 0.32, -0.91)),
                [0.14, -0.18, 0.07],
                &mesh2,
                1.1,
                PitchDampingModel::zero(),
            ),
        ];

        let mut handles = [RigidBodyHandle::invalid(); 3];
        let mut cgs = [[0.0; 3]; 3];
        for (i, (pos, vel, angvel, rot, cg, mesh, r_nose, damp)) in configs.iter().enumerate() {
            let (h, _) = phys.insert(
                RigidBodyBuilder::dynamic()
                    .pose(Pose::from_parts(pos.to_glam(), rot.to_glam()))
                    .linvel(vel.to_glam())
                    .angvel(angvel.to_glam())
                    .can_sleep(false),
                ColliderBuilder::ball(1.0).density(0.0),
            );
            let mut mm = MassPropertiesManager::new();
            mm.set_component(
                0,
                SubMass::with_diagonal_inertia(
                    600.0 + (i as f64) * 350.0,
                    Vec3Body::new(cg[0], cg[1], cg[2]),
                    500.0,
                    520.0,
                    540.0,
                ),
                true,
            );
            mm.recompute();
            mm.init_sync_to_rapier(&mut phys.bodies[h], &phys.colliders);

            let body_id = aero
                .register_body(AeroBodyRegistration {
                    rb_handle: h,
                    mass_id: i as u16,
                    mesh,
                    r_nose: *r_nose,
                    damping: *damp,
                    default_material_id: 0,
                    panel_material_ids: None,
                    active_exposure: 0xFF,
                })
                .expect("registro válido");
            assert_eq!(body_id, i);
            handles[i] = h;
            cgs[i] = *cg;
        }
        (phys, aero, handles, cgs)
    };

    let (mut phys_scalar, aero_scalar, handles_scalar, cgs) = build_world();
    let (mut phys_simd, aero_simd, handles_simd, _) = build_world();
    let wind = Vec3Local::new(-14.0, 2.5, 9.0);

    let mut out_scalar = [AeroForceOutput::zero(); MAX_AERO_BODIES];
    let mut out_simd = [AeroForceOutput::zero(); MAX_AERO_BODIES];

    solver.step_world_forces_with_mode(
        &aero_scalar,
        &mut phys_scalar.bodies,
        &cgs,
        &mars,
        1.0,
        wind,
        AeroKernelMode::Scalar,
        &mut out_scalar,
    );
    solver.step_world_forces_with_mode(
        &aero_simd,
        &mut phys_simd.bodies,
        &cgs,
        &mars,
        1.0,
        wind,
        AeroKernelMode::Simd,
        &mut out_simd,
    );

    for i in 0..3 {
        let df = (out_scalar[i].force_local - out_simd[i].force_local).norm();
        let dt = (out_scalar[i].torque_local - out_simd[i].torque_local).norm();
        assert!(
            out_simd[i].force_local.norm() > 1.0,
            "fuerza nula en cuerpo {i}"
        );
        assert!(
            df < 1e-12 && dt < 1e-12,
            "divergencia Escalar vs SIMD128 en cuerpo {i}: dF={df:e}, dTau={dt:e}"
        );
    }

    //Avanza ambos mundos Rapier un paso para comprobar aplicación efectiva sobre cada body.rb_handle
    phys_scalar.step();
    phys_simd.step();
    for i in 0..3 {
        let v_s = Vec3Local::from_glam(phys_scalar.bodies[handles_scalar[i]].linvel());
        let v_v = Vec3Local::from_glam(phys_simd.bodies[handles_simd[i]].linvel());
        let w_s = Vec3Local::from_glam(phys_scalar.bodies[handles_scalar[i]].angvel());
        let w_v = Vec3Local::from_glam(phys_simd.bodies[handles_simd[i]].angvel());
        assert!((v_s - v_v).norm() < 1e-12, "divergencia en linvel del cuerpo {i}");
        assert!((w_s - w_v).norm() < 1e-12, "divergencia en angvel del cuerpo {i}");
    }

    //Verifica también equivalencia exacta en régimen molecular de transición (Kn = 0.25)
    let trans_atmo = synthetic_atmo(2.0e-6, 170.0, 0.25, 2.6);
    let kin = AeroBodyKinematics {
        orientation: QuatBodyToLocal(UnitQuaternion::from_euler_angles(0.5, -0.8, 1.3)),
        velocity_cg_local: Vec3Local::new(2_900.0, -400.0, -650.0),
        wind_local: wind,
        omega_body: Vec3Body::new(0.22, -0.35, 0.19),
    };
    for i in 0..3 {
        let s = solver.evaluate_world_body_with_mode(
            &aero_simd,
            i,
            cgs[i],
            &trans_atmo,
            &kin,
            AeroKernelMode::Scalar,
        );
        let v = solver.evaluate_world_body_with_mode(
            &aero_simd,
            i,
            cgs[i],
            &trans_atmo,
            &kin,
            AeroKernelMode::Simd,
        );
        assert!((s.force_local - v.force_local).norm() < 1e-12);
        assert!((s.torque_local - v.torque_local).norm() < 1e-12);
    }
}

//Verifica que body.cmq_lut solo se evalúa cuando body.has_cmq_lut == true
#[test]
fn g1_per_body_cmq_lut_evaluated_only_when_has_cmq_lut_is_true() {
    let mars = presets::mars_jezero();
    let solver = AeroSolver::from_planet(&mars);
    let mut aero = AeroWorld::new_boxed();

    let mesh = vehicles::mars2020_aeroshell_structural(300.0);
    let damp_model = vehicles::mars2020_pitch_damping();

    let id_off = aero
        .register_body(AeroBodyRegistration {
            rb_handle: RigidBodyHandle::from_raw_parts(1, 0),
            mass_id: 0,
            mesh: &mesh,
            r_nose: 1.125,
            damping: PitchDampingModel::zero(),
            default_material_id: 0,
            panel_material_ids: None,
            active_exposure: 0xFF,
        })
        .unwrap();
    //Contamina intencionalmente cmq_lut con valores enormes mientras has_cmq_lut permanece false
    aero.bodies[id_off].cmq_lut = [999.0; CMQ_LUT_LEN];
    assert!(!aero.bodies[id_off].has_cmq_lut);

    let id_on = aero
        .register_body(AeroBodyRegistration {
            rb_handle: RigidBodyHandle::from_raw_parts(2, 0),
            mass_id: 1,
            mesh: &mesh,
            r_nose: 1.125,
            damping: damp_model,
            default_material_id: 0,
            panel_material_ids: None,
            active_exposure: 0xFF,
        })
        .unwrap();
    assert!(aero.bodies[id_on].has_cmq_lut);

    let atmo = synthetic_atmo(0.004, 195.0, 1e-5, 4.5);
    let speed = 1.6 * atmo.speed_of_sound_m_s;
    let omega = Vec3Body::new(0.15, -0.45, 0.25);
    let kin = AeroBodyKinematics {
        orientation: QuatBodyToLocal::identity(),
        velocity_cg_local: Vec3Local::new(speed, 0.0, 0.0),
        wind_local: Vec3Local::zero(),
        omega_body: omega,
    };
    let cg = [-0.945, 0.0, 0.0];

    let out_off = solver.evaluate_world_body(&aero, id_off, cg, &atmo, &kin);
    let out_on = solver.evaluate_world_body(&aero, id_on, cg, &atmo, &kin);

    //Fuerza idéntica; diferencia de torque debe coincidir exactamente con la fórmula analítica de C_mq
    assert!((out_on.force_body - out_off.force_body).norm() < 1e-12);
    let body = aero.bodies[id_on];
    let cmq_expected = eval_cmq_lut(&body.cmq_lut, body.cmq_mach_max, out_on.mach);
    let coeff = out_on.dynamic_pressure_pa
        * body.a_ref
        * body.l_ref
        * (body.l_ref / (2.0 * speed.max(1.0)))
        * cmq_expected;
    let expected_diff = omega.scale(coeff);
    let actual_diff = out_on.torque_body - out_off.torque_body;
    assert!(expected_diff.norm() > 1.0);
    assert!(
        (actual_diff - expected_diff).norm() < 1e-12,
        "diferencia de amortiguamiento por cuerpo fuera de tolerancia: actual={actual_diff:?}, expected={expected_diff:?}"
    );
}

//Verifica que el solver SEB de thermal/mod.rs lee world.materials[world.material_id[i]] por panel
#[test]
fn g1_seb_thermal_solver_uses_per_panel_thermal_material_table() {
    let mars = presets::mars_jezero();
    let mut aero = AeroWorld::new_boxed();

    let ablator_mat = vehicles::mars2020_pica_thermal_material();
    let metal_mat = ThermalMaterial::non_ablating(900.0, 0.25, 933.0, 2_700.0, 0.005);

    let id_ablator = aero.register_material(ablator_mat).expect("material ablativo");
    let id_metal = aero.register_material(metal_mat).expect("material metálico");
    assert_ne!(id_ablator, id_metal);

    let sphere = AeroMeshSoa::geodesic_sphere(1.125, 2, Vec3Body::zero(), DEFAULT_INITIAL_WALL_TEMP_K);
    let body_id = aero
        .register_body(AeroBodyRegistration {
            rb_handle: RigidBodyHandle::from_raw_parts(10, 0),
            mass_id: 0,
            mesh: &sphere,
            r_nose: 1.125,
            damping: PitchDampingModel::zero(),
            default_material_id: id_ablator,
            panel_material_ids: None,
            active_exposure: 0xFF,
        })
        .unwrap();

    //Asigna material ablativo al hemisferio +Y y material metálico no ablativo al hemisferio simétrico -Y
    let start = aero.bodies[body_id].panel_start as usize;
    let count = aero.bodies[body_id].panel_count as usize;
    for local_i in 0..count {
        if aero.cy[start + local_i] < 0.0 {
            aero.set_body_panel_material(body_id, local_i, id_metal);
        }
    }

    let mut thermal = ThermalSolver::from_planet(
        &mars,
        vehicles::mars2020_pica(),
        1.125,
        2_000.0,
        100.0,
        vehicles::MARS2020_UHF_FREQ_HZ,
    );
    let atmo = synthetic_atmo(2.5e-3, 185.0, 1e-4, 2.25);
    let kin = AeroBodyKinematics {
        orientation: QuatBodyToLocal::identity(),
        velocity_cg_local: Vec3Local::new(5_000.0, 0.0, 0.0),
        wind_local: Vec3Local::zero(),
        omega_body: Vec3Body::zero(),
    };

    for _ in 0..120 {
        let _ = thermal.step_body_in_world(&mut aero, body_id, &atmo, &kin, 0.1);
    }

    let mut max_temp_ablator = 0.0_f64;
    let mut max_depth_ablator = 0.0_f64;
    let mut max_temp_metal = 0.0_f64;
    let mut max_depth_metal = 0.0_f64;

    for i in start..(start + count) {
        if aero.material_id[i] == id_ablator {
            max_temp_ablator = max_temp_ablator.max(aero.wall_temp[i]);
            max_depth_ablator = max_depth_ablator.max(aero.ablation_depth[i]);
        } else if aero.material_id[i] == id_metal {
            max_temp_metal = max_temp_metal.max(aero.wall_temp[i]);
            max_depth_metal = max_depth_metal.max(aero.ablation_depth[i]);
        }
    }

    assert!(
        max_temp_ablator > ablator_mat.t_pyro && max_depth_ablator > 0.0,
        "paneles ablativos no activaron pirólisis: T={max_temp_ablator:.1} K, depth={max_depth_ablator:e} m"
    );
    assert_eq!(
        max_depth_metal, 0.0,
        "material metálico no ablativo registró recesión espuria: {max_depth_metal:e} m"
    );
    assert!(
        max_temp_metal > max_temp_ablator + 300.0 && max_temp_metal > metal_mat.t_fail,
        "paneles metálicos (menor emisividad, sin ablación) deben superar a los ablativos y a t_fail: metal={max_temp_metal:.1} K, ablator={max_temp_ablator:.1} K"
    );
}

//Verifica 0 bytes asignados en heap en el hot path multi-cuerpo de AeroWorld (SIMD128 + SEB)
#[test]
fn g1_aero_world_multi_body_hot_path_is_zero_heap_alloc() {
    let mars = presets::mars_jezero();
    let solver = AeroSolver::from_planet(&mars);
    let mut phys = PhysicsWorld::new();
    phys.gravity = Vector::ZERO;
    let mut aero = AeroWorld::new_boxed();

    let mat_id = aero
        .register_material(vehicles::mars2020_pica_thermal_material())
        .unwrap();
    let meshes = [
        vehicles::mars2020_aeroshell_structural(240.0),
        make_non_multiple_of_8_closed_mesh(1.2),
        AeroMeshSoa::geodesic_sphere(1.0, 2, Vec3Body::zero(), 240.0),
    ];
    for (i, m) in meshes.iter().enumerate() {
        let (h, _) = phys.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new((i as f64) * 20.0, 32_000.0, 0.0))
                .linvel(Vector::new(4_200.0, -350.0, 0.0))
                .angvel(Vector::new(0.1, -0.2, 0.15))
                .can_sleep(false),
            ColliderBuilder::ball(1.0).density(0.0),
        );
        aero.register_body(AeroBodyRegistration {
            rb_handle: h,
            mass_id: i as u16,
            mesh: m,
            r_nose: 1.1,
            damping: if i == 0 {
                vehicles::mars2020_pitch_damping()
            } else {
                PitchDampingModel::zero()
            },
            default_material_id: mat_id,
            panel_material_ids: None,
            active_exposure: 0xFF,
        })
        .unwrap();
    }

    let mut thermal = ThermalSolver::from_planet(
        &mars,
        vehicles::mars2020_pica(),
        1.1,
        2_500.0,
        100.0,
        vehicles::MARS2020_UHF_FREQ_HZ,
    );
    let cgs = [[-0.94, 0.0, -0.13], [-0.2, 0.0, 0.1], [0.0, 0.05, 0.0]];
    let atmo = sample_atmosphere(&mars, 30_000.0, 4.5);
    let kin = AeroBodyKinematics {
        orientation: QuatBodyToLocal::identity(),
        velocity_cg_local: Vec3Local::new(4_200.0, -350.0, 0.0),
        wind_local: Vec3Local::zero(),
        omega_body: Vec3Body::new(0.1, -0.2, 0.15),
    };
    let mut out_forces = [AeroForceOutput::zero(); MAX_AERO_BODIES];
    let mut out_atmo = [None; MAX_AERO_BODIES];

    let (allocs, bytes) = measure_allocs(|| {
        for _ in 0..60 {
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
            for b in 0..aero.body_count {
                let _ = thermal.step_body_in_world(&mut aero, b, &atmo, &kin, 1.0 / 120.0);
            }
        }
    });

    assert_eq!(allocs, 0, "hot path AeroWorld asignó {allocs} veces ({bytes} B)");
    assert_eq!(bytes, 0);
}
