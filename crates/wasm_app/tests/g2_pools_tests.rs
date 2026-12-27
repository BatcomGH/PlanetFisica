//Batería de pruebas de la Subfase G2: MassPropertiesPool, PropulsionPool y TetherPool multi-cuerpo Zero-Alloc.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use nalgebra::{Matrix3, UnitQuaternion};
use rapier3d_f64::prelude::*;

use physics_core::config::STANDARD_GRAVITY_M_S2;
use physics_core::mass::jet_damping::{JetDampingTracker, NozzleMassFlow};
use physics_core::mass::pool::{MassPropertiesPool, MAX_MASS_BODIES};
use physics_core::mass::steiner::SubMass;
use physics_core::mass::MassPropertiesManager;
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use physics_core::physics::PhysicsSimulation;
use physics_core::planet::PlanetConfig;
use physics_core::propulsion::blowdown::PolytropicTank;
use physics_core::propulsion::pool::{
    EngineSpec, EngineValve, PropulsionPool, PropulsionPoolOutput, TankSpec, MAX_POOL_ENGINES,
};
use physics_core::propulsion::tethers::{TetherPool, TetherSeverCause, TetherSpec};
use wasm_app::presets;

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

    Vec3Local(i_world * w.0) + (com - ref_point).cross(v.scale(m))
}

//DoD G2: 2 etapas independientes queman propelente y actualizan CG/inercia en paralelo con 0 bytes en heap
#[test]
fn g2_two_independent_stages_burn_update_cg_inertia_in_parallel_zero_alloc() {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    let dt = 1.0 / 240.0;
    world.integration_parameters.dt = dt;
    world.integration_parameters.normalized_max_linear_velocity = f64::MAX;
    //Una iteración por paso evita deriva O(dt^2) de user_torque congelado entre sub-iteraciones en vacío
    world.integration_parameters.num_solver_iterations = 1;

    let (h_a, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(0.0, 1_000.0, 0.0))
            .can_sleep(false),
        ColliderBuilder::ball(1.2).density(0.0),
    );
    let (h_b, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(40.0, 1_000.0, 0.0))
            .can_sleep(false),
        ColliderBuilder::ball(1.0).density(0.0),
    );

    let mut mass_pool = MassPropertiesPool::new();

    //Etapa A: estructura 1200 kg + 2 tanques simétricos en +/-X (225 kg c/u -> x_CG inicial = 0.0)
    let mut mgr_a = MassPropertiesManager::new();
    mgr_a.set_component(
        0,
        SubMass::with_diagonal_inertia(1_200.0, Vec3Body::zero(), 620.0, 740.0, 680.0),
        true,
    );
    let tank_a0 = PolytropicTank::new(
        Vec3Body::new(0.85, 0.0, 0.0),
        0.45,
        0.48,
        2.4e6,
        225.0,
        1_020.0,
        1.42,
    );
    let tank_a1 = PolytropicTank::new(
        Vec3Body::new(-0.85, 0.0, 0.0),
        0.45,
        0.48,
        2.4e6,
        225.0,
        1_020.0,
        1.42,
    );
    mgr_a.set_component(
        1,
        SubMass::solid_sphere(tank_a0.fuel_mass_kg(), tank_a0.pos_body, tank_a0.radius_m),
        true,
    );
    mgr_a.set_component(
        2,
        SubMass::solid_sphere(tank_a1.fuel_mass_kg(), tank_a1.pos_body, tank_a1.radius_m),
        true,
    );
    mgr_a.recompute();
    let mass_a = mass_pool.register(h_a, mgr_a).expect("mass_a");
    assert!(mass_pool.init_sync_to_rapier(mass_a, &mut world.bodies, &world.colliders));

    //Etapa B: estructura 600 kg + 2 tanques simétricos en -Y (200 kg c/u) -> CG sube en +Y al quemar
    let mut mgr_b = MassPropertiesManager::new();
    mgr_b.set_component(
        0,
        SubMass::with_diagonal_inertia(600.0, Vec3Body::new(0.0, 0.4, 0.0), 310.0, 350.0, 310.0),
        true,
    );
    let tank_b0 = PolytropicTank::new(
        Vec3Body::new(0.0, -0.75, 0.65),
        0.40,
        0.32,
        3.0e6,
        200.0,
        1_100.0,
        1.35,
    );
    let tank_b1 = PolytropicTank::new(
        Vec3Body::new(0.0, -0.75, -0.65),
        0.40,
        0.32,
        3.0e6,
        200.0,
        1_100.0,
        1.35,
    );
    mgr_b.set_component(
        1,
        SubMass::solid_sphere(tank_b0.fuel_mass_kg(), tank_b0.pos_body, tank_b0.radius_m),
        true,
    );
    mgr_b.set_component(
        2,
        SubMass::solid_sphere(tank_b1.fuel_mass_kg(), tank_b1.pos_body, tank_b1.radius_m),
        true,
    );
    mgr_b.recompute();
    let mass_b = mass_pool.register(h_b, mgr_b).expect("mass_b");
    assert!(mass_pool.init_sync_to_rapier(mass_b, &mut world.bodies, &world.colliders));

    let mut prop_pool = PropulsionPool::new();
    let ta0 = prop_pool
        .register_tank(TankSpec {
            body_id: 0,
            mass_id: mass_a,
            submass_slot: 1,
            tank: tank_a0,
        })
        .unwrap();
    let ta1 = prop_pool
        .register_tank(TankSpec {
            body_id: 0,
            mass_id: mass_a,
            submass_slot: 2,
            tank: tank_a1,
        })
        .unwrap();
    let tb0 = prop_pool
        .register_tank(TankSpec {
            body_id: 1,
            mass_id: mass_b,
            submass_slot: 1,
            tank: tank_b0,
        })
        .unwrap();
    let tb1 = prop_pool
        .register_tank(TankSpec {
            body_id: 1,
            mass_id: mass_b,
            submass_slot: 2,
            tank: tank_b1,
        })
        .unwrap();

    //Motor principal de Etapa A (empuje en +X, colector A0+A1) + auxiliar solenoide alimentado solo por A0
    let eng_a_main = prop_pool
        .register_engine(EngineSpec {
            body_id: 0,
            mass_id: mass_a,
            rb_handle: h_a,
            tank_mask: (1 << ta0) | (1 << ta1),
            nozzle_pos_body: Vec3Body::new(-1.2, 0.0, 0.0),
            thrust_dir_body: Vec3Body::new(1.0, 0.0, 0.0),
            max_thrust_n: 18_000.0,
            min_active_thrust_n: 2_000.0,
            isp_s: 310.0,
            exit_area_m2: 0.05,
            valve: EngineValve::proportional(0.015),
            max_gimbal_rad: 0.0,
        })
        .unwrap();
    let eng_a_aux = prop_pool
        .register_engine(EngineSpec {
            body_id: 0,
            mass_id: mass_a,
            rb_handle: h_a,
            tank_mask: 1 << ta0,
            nozzle_pos_body: Vec3Body::new(0.85, 0.0, 0.0),
            thrust_dir_body: Vec3Body::new(1.0, 0.0, 0.0),
            max_thrust_n: 2_200.0,
            min_active_thrust_n: 0.0,
            isp_s: 230.0,
            exit_area_m2: 0.004,
            valve: EngineValve::solenoid(0.025),
            max_gimbal_rad: 0.0,
        })
        .unwrap();

    //Motor principal de Etapa B (empuje en +Y, colector B0+B1)
    let eng_b_main = prop_pool
        .register_engine(EngineSpec {
            body_id: 1,
            mass_id: mass_b,
            rb_handle: h_b,
            tank_mask: (1 << tb0) | (1 << tb1),
            nozzle_pos_body: Vec3Body::new(0.0, -1.4, 0.0),
            thrust_dir_body: Vec3Body::new(0.0, 1.0, 0.0),
            max_thrust_n: 9_600.0,
            min_active_thrust_n: 1_000.0,
            isp_s: 295.0,
            exit_area_m2: 0.03,
            valve: EngineValve::proportional(0.018),
            max_gimbal_rad: 0.0,
        })
        .unwrap();

    prop_pool.set_body_engines_enabled(0, true);
    prop_pool.set_body_engines_enabled(1, true);
    prop_pool.set_engine_throttle(eng_a_main, 0.85);
    prop_pool.set_engine_throttle(eng_a_aux, 1.0);
    prop_pool.set_engine_throttle(eng_b_main, 1.0);

    let cg_a_init = mass_pool.cg_body(mass_a);
    let cg_b_init = mass_pool.cg_body(mass_b);
    let mass_a_init = mass_pool.total_mass_kg(mass_a);
    let mass_b_init = mass_pool.total_mass_kg(mass_b);
    let iz_a_init = mass_pool.inertia_total(mass_a)[(2, 2)];
    let ix_b_init = mass_pool.inertia_total(mass_b)[(0, 0)];
    let p_a_init = prop_pool.manifold_pressure_pa((1 << ta0) | (1 << ta1));
    let p_b_init = prop_pool.manifold_pressure_pa((1 << tb0) | (1 << tb1));

    let mut jd_a = JetDampingTracker::new(mass_pool.inertia_total(mass_a));
    let mut jd_b = JetDampingTracker::new(mass_pool.inertia_total(mass_b));
    let mut out = PropulsionPoolOutput::zero();
    let mut nozzle_buf = [NozzleMassFlow::new(Vec3Body::zero(), 0.0); MAX_POOL_ENGINES];
    let p_amb = [0.0_f64; 2];

    //Medición estricta de 0 bytes en heap en 600 pasos paralelos del hot path propio
    let (allocs, bytes) = measure_allocs(|| {
        for _ in 0..600 {
            prop_pool.step_into(&mut mass_pool, &world.bodies, &p_amb, dt, &mut out);
            mass_pool.recompute_all();

            let na = out.collect_body_nozzle_flows(&prop_pool, 0, &mut nozzle_buf);
            let _ = jd_a.step_torque_body(
                mass_pool.inertia_total(mass_a),
                mass_pool.cg_body(mass_a),
                Vec3Body::new(0.0, 0.0, 0.2),
                &nozzle_buf[..na],
                dt,
            );
            let nb = out.collect_body_nozzle_flows(&prop_pool, 1, &mut nozzle_buf);
            let _ = jd_b.step_torque_body(
                mass_pool.inertia_total(mass_b),
                mass_pool.cg_body(mass_b),
                Vec3Body::new(0.15, 0.0, 0.0),
                &nozzle_buf[..nb],
                dt,
            );
        }
    });

    assert_eq!(allocs, 0, "hot path multi-etapa asignó {allocs} veces ({bytes} B)");
    assert_eq!(bytes, 0);

    //Sincroniza ambos cuerpos a Rapier y comprueba coherencia física independiente de cada etapa
    let synced = mass_pool.sync_all_to_rapier(&mut world.bodies, &world.colliders, false);
    assert_eq!(synced, 2);

    let mass_a_mid = mass_pool.total_mass_kg(mass_a);
    let mass_b_mid = mass_pool.total_mass_kg(mass_b);
    assert!(mass_a_mid < mass_a_init - 10.0);
    assert!(mass_b_mid < mass_b_init - 5.0);
    assert!((world.bodies[h_a].mass() - mass_a_mid).abs() < 1e-12);
    assert!((world.bodies[h_b].mass() - mass_b_mid).abs() < 1e-12);

    //El drenaje asimétrico de A0 desplaza el CG de Etapa A en -X; el drenaje inferior de B desplaza CG de B en +Y
    let cg_a_mid = mass_pool.cg_body(mass_a);
    let cg_b_mid = mass_pool.cg_body(mass_b);
    assert!(
        cg_a_mid.x() < cg_a_init.x() - 1e-3,
        "CG de Etapa A no se desplazó hacia -X: antes={}, después={}",
        cg_a_init.x(),
        cg_a_mid.x()
    );
    assert!(
        cg_b_mid.y() > cg_b_init.y() + 1e-3,
        "CG de Etapa B no subió hacia +Y: antes={}, después={}",
        cg_b_init.y(),
        cg_b_mid.y()
    );
    assert!(mass_pool.inertia_total(mass_a)[(2, 2)] < iz_a_init);
    assert!(mass_pool.inertia_total(mass_b)[(0, 0)] < ix_b_init);
    assert!(prop_pool.manifold_pressure_pa((1 << ta0) | (1 << ta1)) < p_a_init);
    assert!(prop_pool.manifold_pressure_pa((1 << tb0) | (1 << tb1)) < p_b_init);

    //Apagar Etapa A no afecta el empuje ni el consumo de Etapa B
    prop_pool.set_body_engines_enabled(0, false);
    for _ in 0..120 {
        world.bodies[h_a].reset_forces(false);
        world.bodies[h_b].reset_forces(false);
        prop_pool.step_and_apply(
            &mut mass_pool,
            &mut world.bodies,
            &world.colliders,
            &p_amb,
            dt,
            &mut out,
        );
        world.step();
    }
    assert!(out.bodies[0].total_net_thrust_n < 1e-3);
    assert!(out.bodies[1].total_net_thrust_n > 5_000.0);
    assert!(world.bodies[h_b].linvel().y > 4.0);
}

//Verifica Tsiolkovsky exacto (< 0.05%), contrapresión P_inf, pulso mínimo solenoide y cardán en PropulsionPool
#[test]
fn g2_propulsion_pool_tsiolkovsky_backpressure_solenoid_and_gimbal() {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    let dt = 1.0 / 960.0;
    world.integration_parameters.dt = dt;
    world.integration_parameters.normalized_max_linear_velocity = f64::MAX;

    let m_dry = 800.0;
    let m_fuel = 180.0;
    let isp_s = 305.0;
    let exit_area = 0.045;

    let (h, _) = world.insert(
        RigidBodyBuilder::dynamic().can_sleep(false),
        ColliderBuilder::ball(1.0).density(0.0),
    );
    let mut mass_pool = MassPropertiesPool::new();
    let mut mgr = MassPropertiesManager::new();
    mgr.set_component(0, SubMass::solid_sphere(m_dry, Vec3Body::zero(), 1.0), true);
    mgr.set_component(1, SubMass::solid_sphere(m_fuel, Vec3Body::zero(), 0.4), true);
    mgr.recompute();
    let mid = mass_pool.register(h, mgr).unwrap();
    mass_pool.init_sync_to_rapier(mid, &mut world.bodies, &world.colliders);

    let mut pool = PropulsionPool::new();
    let tid = pool
        .register_tank(TankSpec {
            body_id: 0,
            mass_id: mid,
            submass_slot: 1,
            tank: PolytropicTank::new(Vec3Body::zero(), 0.4, 0.30, 2.5e6, m_fuel, 1_000.0, 1.4),
        })
        .unwrap();
    let eid = pool
        .register_engine(EngineSpec {
            body_id: 0,
            mass_id: mid,
            rb_handle: h,
            tank_mask: 1 << tid,
            nozzle_pos_body: Vec3Body::new(0.0, -1.2, 0.0),
            thrust_dir_body: Vec3Body::new(0.0, 1.0, 0.0),
            max_thrust_n: 12_000.0,
            min_active_thrust_n: 1_200.0,
            isp_s,
            exit_area_m2: exit_area,
            valve: EngineValve::proportional(0.012),
            max_gimbal_rad: 0.12,
        })
        .unwrap();

    pool.set_engine_enabled(eid, true);
    pool.set_engine_throttle(eid, 1.0);

    let mut out = PropulsionPoolOutput::zero();
    let mut steps = 0usize;
    while pool.body_remaining_propellant_kg(0) > 0.0 {
        world.bodies[h].reset_forces(false);
        world.bodies[h].reset_torques(false);
        pool.step_and_apply(
            &mut mass_pool,
            &mut world.bodies,
            &world.colliders,
            &[0.0],
            dt,
            &mut out,
        );
        if pool.body_remaining_propellant_kg(0) == 0.0 {
            let _ = mass_pool.sync_to_rapier(mid, &mut world.bodies, &world.colliders, false);
        }
        world.step();
        steps += 1;
        assert!(steps < 500_000);
    }

    let dv_sim = world.bodies[h].linvel().y;
    let dv_exact = isp_s * STANDARD_GRAVITY_M_S2 * ((m_dry + m_fuel) / m_dry).ln();
    let rel_err = (dv_sim - dv_exact).abs() / dv_exact;
    assert!(
        rel_err < 5e-4,
        "error Tsiolkovsky en PropulsionPool >= 0.05%: sim={dv_sim:.4}, exact={dv_exact:.4}, err={:.4}%",
        rel_err * 100.0
    );

    //Contrapresión exacta P_inf * A_e y cardán de 2 ejes sobre tanque fresco
    let mut pool_vac = PropulsionPool::new();
    let t0 = pool_vac
        .register_tank(TankSpec {
            body_id: 0,
            mass_id: mid,
            submass_slot: 1,
            tank: PolytropicTank::new(Vec3Body::zero(), 0.4, 0.30, 2.5e6, 100.0, 1_000.0, 1.4),
        })
        .unwrap();
    let e0 = pool_vac
        .register_engine(EngineSpec {
            body_id: 0,
            mass_id: mid,
            rb_handle: h,
            tank_mask: 1 << t0,
            nozzle_pos_body: Vec3Body::new(0.0, -1.2, 0.0),
            thrust_dir_body: Vec3Body::new(0.0, 1.0, 0.0),
            max_thrust_n: 12_000.0,
            min_active_thrust_n: 1_200.0,
            isp_s,
            exit_area_m2: exit_area,
            valve: EngineValve::proportional(0.001),
            max_gimbal_rad: 0.12,
        })
        .unwrap();
    pool_vac.set_engine_enabled(e0, true);
    pool_vac.set_engine_throttle(e0, 0.8);
    pool_vac.set_engine_gimbal(e0, [0.08, -0.05]);

    let mut pool_atm = pool_vac.clone();
    let mut mp_a = mass_pool;
    let mut mp_b = mass_pool;
    let mut out_vac = PropulsionPoolOutput::zero();
    let mut out_atm = PropulsionPoolOutput::zero();
    let p_inf = 40_000.0;
    pool_vac.step_into(&mut mp_a, &world.bodies, &[0.0], 0.01, &mut out_vac);
    pool_atm.step_into(&mut mp_b, &world.bodies, &[p_inf], 0.01, &mut out_atm);

    let expected_loss = p_inf * exit_area * 0.8;
    assert!(
        ((out_vac.bodies[0].total_net_thrust_n - out_atm.bodies[0].total_net_thrust_n)
            - expected_loss)
            .abs()
            < 1e-6
    );
    assert!(out_vac.bodies[0].torque_body.norm() > 500.0);
}

//Verifica TetherPool: unilateralidad, conservación P/L, cabrestante, corte pirotécnico selectivo, sobrecarga y 0 B
#[test]
fn g2_tether_pool_unilateral_winch_selective_pyro_and_overtension_zero_alloc() {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    let dt = 1.0 / 240.0;
    world.integration_parameters.dt = dt;
    world.integration_parameters.normalized_max_linear_velocity = f64::MAX;
    //Una iteración por paso evita deriva O(dt^2) de user_torque congelado entre sub-iteraciones en vacío
    world.integration_parameters.num_solver_iterations = 1;

    let init_rot_a = QuatBodyToLocal(UnitQuaternion::from_euler_angles(0.1, -0.2, 0.15));
    let (ha, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .pose(Pose::from_parts(Vector::new(0.0, 12.0, 0.0), init_rot_a.to_glam()))
            .allow_fast_rotation(true)
            .can_sleep(false),
        ColliderBuilder::ball(0.5)
            .density(200.0)
            .collision_groups(InteractionGroups::none()),
    );
    let (hb, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(0.2, 6.0, -0.1))
            .allow_fast_rotation(true)
            .can_sleep(false),
        ColliderBuilder::ball(0.5)
            .density(150.0)
            .collision_groups(InteractionGroups::none()),
    );
    let (hc, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(20.0, 12.0, 0.0))
            .can_sleep(false),
        ColliderBuilder::ball(0.5)
            .density(150.0)
            .collision_groups(InteractionGroups::none()),
    );
    let (hd, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(20.0, 9.0, 0.0))
            .can_sleep(false),
        ColliderBuilder::ball(0.5)
            .density(150.0)
            .collision_groups(InteractionGroups::none()),
    );

    let mut tethers = TetherPool::new();
    //Grupo 1 (pyro_group_mask = 1 << 0): cable con cabrestante desenrollando de 4.0 m a 6.5 m
    let t_group1 = tethers
        .add_tether(
            ha,
            hb,
            TetherSpec {
                anchor_a_body: Vec3Body::new(0.25, -0.3, 0.15),
                anchor_b_body: Vec3Body::new(-0.1, 0.35, -0.1),
                rest_len: 4.0,
                max_len: 6.5,
                reel_rate: 1.0,
                stiffness: 8_000.0,
                damping: 350.0,
                max_tension_n: 80_000.0,
                pyro_group_mask: 1 << 0,
                ..TetherSpec::inactive()
            },
        )
        .unwrap();

    //Grupo 2 (pyro_group_mask = 1 << 1): cable recogiendo (reel_rate < 0) con límite de ruptura 4,500 N
    let t_group2 = tethers
        .add_tether(
            hc,
            hd,
            TetherSpec {
                anchor_a_body: Vec3Body::zero(),
                anchor_b_body: Vec3Body::zero(),
                rest_len: 3.5,
                max_len: 5.0,
                reel_rate: -0.5,
                stiffness: 15_000.0,
                damping: 100.0,
                max_tension_n: 4_500.0,
                pyro_group_mask: 1 << 1,
                ..TetherSpec::inactive()
            },
        )
        .unwrap();

    //1. Medición de 0 bytes en heap en 500 evaluaciones de TetherPool
    let mut bench_pool = tethers.clone();
    let (allocs, bytes) = measure_allocs(|| {
        for _ in 0..500 {
            let _ = bench_pool.step_evaluate(&world.bodies, dt);
        }
    });
    assert_eq!(allocs, 0);
    assert_eq!(bytes, 0);

    //2. Conservación exacta de momento lineal y angular bajo pares acción-reacción en vacío (Grupo 1)
    let ref_pt = Vec3Local::zero();
    let p0 = Vec3Local::from_glam(world.bodies[ha].linvel()).scale(world.bodies[ha].mass())
        + Vec3Local::from_glam(world.bodies[hb].linvel()).scale(world.bodies[hb].mass());
    let l0 = body_angular_momentum_about(&world.bodies[ha], ref_pt)
        + body_angular_momentum_about(&world.bodies[hb], ref_pt);

    let mut saw_group1_tension = false;
    for _ in 0..120 {
        for (_, b) in world.bodies.iter_mut() {
            b.reset_forces(false);
            b.reset_torques(false);
        }
        let step_out = tethers.step_and_apply(&mut world.bodies, dt);
        if step_out.tensions_n[t_group1] > 100.0 {
            saw_group1_tension = true;
            assert!((step_out.force_on_a_local[t_group1] + step_out.force_on_b_local[t_group1]).norm() < 1e-12);
            let net_tau = (step_out.anchor_a_local[t_group1] - ref_pt)
                .cross(step_out.force_on_a_local[t_group1])
                + (step_out.anchor_b_local[t_group1] - ref_pt)
                    .cross(step_out.force_on_b_local[t_group1]);
            assert!(net_tau.norm() < 1e-10, "par neto de cable no nulo: {}", net_tau.norm());
        }
        world.step();
    }
    assert!(saw_group1_tension);

    let p1 = Vec3Local::from_glam(world.bodies[ha].linvel()).scale(world.bodies[ha].mass())
        + Vec3Local::from_glam(world.bodies[hb].linvel()).scale(world.bodies[hb].mass());
    let l1 = body_angular_momentum_about(&world.bodies[ha], ref_pt)
        + body_angular_momentum_about(&world.bodies[hb], ref_pt);
    assert!((p1 - p0).norm() < 1e-10, "momento lineal no conservado: err={}", (p1 - p0).norm());
    assert!((l1 - l0).norm() < 1e-9, "momento angular no conservado: err={}", (l1 - l0).norm());

    //3. Corte pirotécnico selectivo del Grupo 1 deja al Grupo 2 intacto y recogiendo cable
    let cut_count = tethers.cut_pyro_mask(1 << 0);
    assert_eq!(cut_count, 1);
    assert!(!tethers.tethers[t_group1].active);
    assert_eq!(tethers.tethers[t_group1].sever_cause, TetherSeverCause::Pyrotechnic);
    assert!(tethers.tethers[t_group2].active);
    assert!(tethers.tethers[t_group2].rest_len < 3.5);

    //4. Sobrecarga física en el Grupo 2 provoca rotura emergente OverTension
    world.bodies[hd].set_translation(Vector::new(20.0, 5.0, 0.0), false);
    let snap_out = tethers.step_evaluate(&world.bodies, dt);
    assert_ne!(snap_out.over_tension_severed_mask & (1 << t_group2), 0);
    assert!(!tethers.tethers[t_group2].active);
    assert_eq!(tethers.tethers[t_group2].sever_cause, TetherSeverCause::OverTension);
    assert_eq!(tethers.active_count(), 0);
}

//Verifica capacidad fija (16 cuerpos), reutilización de slots, tabla de CGs y 0 bytes en MassPropertiesPool
#[test]
fn g2_mass_properties_pool_capacity_reuse_cg_table_and_zero_alloc() {
    let mut pool = MassPropertiesPool::new();
    for i in 0..MAX_MASS_BODIES {
        let mut mgr = MassPropertiesManager::new();
        mgr.set_component(
            0,
            SubMass::solid_sphere(100.0 + (i as f64) * 10.0, Vec3Body::new(i as f64 * 0.1, 0.0, 0.0), 0.3),
            true,
        );
        mgr.recompute();
        let id = pool
            .register(RigidBodyHandle::from_raw_parts(i as u32 + 1, 0), mgr)
            .expect("slot disponible");
        assert_eq!(id as usize, i);
    }
    assert!(pool
        .register(RigidBodyHandle::from_raw_parts(99, 0), MassPropertiesManager::new())
        .is_none());

    assert!(pool.unregister(3));
    assert!(pool.unregister(11));
    assert_eq!(pool.active_count(), MAX_MASS_BODIES - 2);
    assert_eq!(
        pool.register(RigidBodyHandle::from_raw_parts(100, 0), MassPropertiesManager::new()),
        Some(3)
    );
    assert_eq!(
        pool.register(RigidBodyHandle::from_raw_parts(101, 0), MassPropertiesManager::new()),
        Some(11)
    );

    let mut cg_table = [[0.0_f64; 3]; MAX_MASS_BODIES];
    let (allocs, bytes) = measure_allocs(|| {
        for _ in 0..500 {
            for id in 0..MAX_MASS_BODIES as u16 {
                let _ = pool.consume_mass(id, 0, 0.001);
            }
            pool.recompute_all();
            pool.fill_cg_table(&mut cg_table);
        }
    });
    assert_eq!(allocs, 0);
    assert_eq!(bytes, 0);
    assert!((cg_table[5][0] - 0.5).abs() < 1e-12);
}

//Integración end-to-end en PhysicsSimulation: 2 etapas en PropulsionPool + carga en TetherPool y determinismo bit-a-bit
#[test]
fn g2_physics_simulation_steps_two_propulsion_stages_and_tether_pool_deterministically() {
    let run_once = |planet: PlanetConfig| -> ([f64; 3], [f64; 3], [f64; 3], f64, f64) {
        let mut sim = PhysicsSimulation::with_planet(planet, 0x6200_BEEF);

        let (h_a, _) = sim.world.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(0.0, 2_000.0, 0.0))
                .can_sleep(false),
            ColliderBuilder::ball(1.0).density(0.0),
        );
        let (h_b, _) = sim.world.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(30.0, 2_000.0, 0.0))
                .can_sleep(false),
            ColliderBuilder::ball(1.0).density(0.0),
        );
        let (h_pay, _) = sim.world.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(30.0, 1_995.0, 0.0))
                .can_sleep(false),
            ColliderBuilder::ball(0.6).density(0.0),
        );

        let mut mgr_a = MassPropertiesManager::new();
        mgr_a.set_component(0, SubMass::solid_sphere(700.0, Vec3Body::zero(), 0.9), true);
        mgr_a.set_component(1, SubMass::solid_sphere(250.0, Vec3Body::new(0.0, 0.45, 0.0), 0.4), true);
        let mass_a = sim.register_mass_body(h_a, mgr_a).unwrap();

        let mut mgr_b = MassPropertiesManager::new();
        mgr_b.set_component(0, SubMass::solid_sphere(500.0, Vec3Body::zero(), 0.8), true);
        mgr_b.set_component(1, SubMass::solid_sphere(200.0, Vec3Body::new(0.0, -0.5, 0.0), 0.35), true);
        let mass_b = sim.register_mass_body(h_b, mgr_b).unwrap();

        let mut mgr_pay = MassPropertiesManager::new();
        mgr_pay.set_component(0, SubMass::solid_sphere(180.0, Vec3Body::zero(), 0.5), true);
        let _mass_pay = sim.register_mass_body(h_pay, mgr_pay).unwrap();

        let ta = sim
            .propulsion_pool
            .register_tank(TankSpec {
                body_id: 0,
                mass_id: mass_a,
                submass_slot: 1,
                tank: PolytropicTank::new(Vec3Body::new(0.0, 0.45, 0.0), 0.4, 0.40, 2.6e6, 250.0, 1_000.0, 1.4),
            })
            .unwrap();
        let tb = sim
            .propulsion_pool
            .register_tank(TankSpec {
                body_id: 1,
                mass_id: mass_b,
                submass_slot: 1,
                tank: PolytropicTank::new(Vec3Body::new(0.0, -0.5, 0.0), 0.35, 0.32, 2.8e6, 200.0, 1_000.0, 1.4),
            })
            .unwrap();

        let ea = sim
            .propulsion_pool
            .register_engine(EngineSpec {
                body_id: 0,
                mass_id: mass_a,
                rb_handle: h_a,
                tank_mask: 1 << ta,
                nozzle_pos_body: Vec3Body::new(0.0, -1.0, 0.0),
                thrust_dir_body: Vec3Body::new(0.0, 1.0, 0.0),
                max_thrust_n: 14_000.0,
                min_active_thrust_n: 1_000.0,
                isp_s: 300.0,
                exit_area_m2: 0.03,
                valve: EngineValve::proportional(0.015),
                max_gimbal_rad: 0.0,
            })
            .unwrap();
        let eb = sim
            .propulsion_pool
            .register_engine(EngineSpec {
                body_id: 1,
                mass_id: mass_b,
                rb_handle: h_b,
                tank_mask: 1 << tb,
                nozzle_pos_body: Vec3Body::new(0.0, -0.9, 0.0),
                thrust_dir_body: Vec3Body::new(0.0, 1.0, 0.0),
                max_thrust_n: 11_000.0,
                min_active_thrust_n: 1_000.0,
                isp_s: 290.0,
                exit_area_m2: 0.025,
                valve: EngineValve::proportional(0.015),
                max_gimbal_rad: 0.0,
            })
            .unwrap();

        sim.propulsion_pool.set_engine_enabled(ea, true);
        sim.propulsion_pool.set_engine_enabled(eb, true);
        sim.propulsion_pool.set_engine_throttle(ea, 0.9);
        sim.propulsion_pool.set_engine_throttle(eb, 1.0);

        let _ = sim.tether_pool.add_tether(
            h_b,
            h_pay,
            TetherSpec {
                anchor_a_body: Vec3Body::new(0.0, -0.4, 0.0),
                anchor_b_body: Vec3Body::new(0.0, 0.4, 0.0),
                rest_len: 4.2,
                max_len: 4.2,
                reel_rate: 0.0,
                stiffness: 40_000.0,
                damping: 2_500.0,
                max_tension_n: 60_000.0,
                pyro_group_mask: 1 << 2,
                ..TetherSpec::inactive()
            },
        );

        let mut peak_tether_t = 0.0_f64;
        for frame in 0..180 {
            sim.step(1.0 / 60.0);
            peak_tether_t = peak_tether_t.max(sim.summary.tether_tension_n);
            if frame == 120 {
                assert_eq!(sim.tether_pool.cut_pyro_mask(1 << 2), 1);
            }
        }

        let pa = sim.world.bodies[h_a].translation();
        let pb = sim.world.bodies[h_b].translation();
        let pp = sim.world.bodies[h_pay].translation();
        (
            [pa.x, pa.y, pa.z],
            [pb.x, pb.y, pb.z],
            [pp.x, pp.y, pp.z],
            peak_tether_t,
            sim.summary.fuel_remaining_kg,
        )
    };

    let (pa1, pb1, pp1, peak_t1, fuel1) = run_once(presets::mars_jezero());
    let (pa2, pb2, pp2, peak_t2, fuel2) = run_once(presets::mars_jezero());

    //Ambas etapas ascienden venciendo gravedad, remolcan la carga y queman combustible real
    assert!(pa1[1] > 2_030.0, "Etapa A no ascendió: y={}", pa1[1]);
    assert!(pb1[1] > 2_025.0, "Etapa B no ascendió: y={}", pb1[1]);
    assert!(pp1[1] > 2_010.0, "carga remolcada no fue elevada por TetherPool: y={}", pp1[1]);
    assert!(peak_t1 > 1_500.0, "tensión insuficiente en TetherPool: peak={peak_t1}");
    assert!(fuel1 < 430.0);

    //Determinismo bit a bit entre dos corridas independientes
    for i in 0..3 {
        assert_eq!(pa1[i].to_bits(), pa2[i].to_bits());
        assert_eq!(pb1[i].to_bits(), pb2[i].to_bits());
        assert_eq!(pp1[i].to_bits(), pp2[i].to_bits());
    }
    assert_eq!(peak_t1.to_bits(), peak_t2.to_bits());
    assert_eq!(fuel1.to_bits(), fuel2.to_bits());
}
