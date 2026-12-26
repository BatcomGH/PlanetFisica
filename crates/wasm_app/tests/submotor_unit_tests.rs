//Batería unitaria aislada del submotor de masa variable (PLAN_MASA.md §5: pruebas S1 y S2).

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};
use rapier3d_f64::prelude::*;

use physics_core::config::STANDARD_GRAVITY_M_S2 as EARTH_G0_M_S2;
use physics_core::mass::jet_damping::{JetDampingTracker, NozzleMassFlow};
use physics_core::mass::sloshing::{
    AbramsonSloshing, AbramsonTankParams, SloshAxisFrame, SLOSH_MAX_ANGLE_RAD,
};
use physics_core::mass::steiner::{
    diagonalize_inertia_tensor, ensure_right_handed_eigen_frame, SubMass,
    MIN_PRINCIPAL_INERTIA_KG_M2,
};
use physics_core::mass::{MassPropertiesManager, MASS_SYNC_DM_THRESHOLD_KG};
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use physics_core::propulsion::valves::{ProportionalValve, SolenoidPulseValve};
use physics_core::thermal::ablation::AblationMassTracker;
use wasm_app::vehicles::{
    self, DRCS_FEED_TANK_INDEX, DRCS_MIN_PULSE_WIDTH_S, MR80B_CANT_ANGLE_DEG, MR80B_ENGINE_COUNT,
    MR80B_EXIT_AREA_M2, MR80B_ISP_S, MR80B_VALVE_TAU_S,
};

//Asignador instrumentado por hilo para verificar 0 bytes en heap durante recomputación de Steiner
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

//Prueba S1 (PLAN_MASA.md §5): Teorema de Steiner exacto para masas puntuales y submasas 3D (< 1e-12)
#[test]
fn s1_steiner_exact_analytical_mass_cg_and_inertia_tensor() {
    let mut mgr = MassPropertiesManager::new();

    //Dos masas puntuales conocidas desplazadas del origen estructural:
    //m1 = 100 kg en (1.0, 2.0, -0.5), m2 = 300 kg en (-1.0, 0.0, 1.5)
    let m1 = 100.0;
    let r1 = Vec3Body::new(1.0, 2.0, -0.5);
    let m2 = 300.0;
    let r2 = Vec3Body::new(-1.0, 0.0, 1.5);

    mgr.set_component(0, SubMass::point_mass(m1, r1), true);
    mgr.set_component(1, SubMass::point_mass(m2, r2), true);
    //Submasa inactiva que debe ignorarse por completo gracias a active_mask
    mgr.set_component(2, SubMass::point_mass(9_999.0, Vec3Body::new(50.0, -20.0, 10.0)), false);

    let res = *mgr.recompute();

    let expected_m = m1 + m2;
    let expected_cg = Vector3::new(
        (m1 * r1.x() + m2 * r2.x()) / expected_m,
        (m1 * r1.y() + m2 * r2.y()) / expected_m,
        (m1 * r1.z() + m2 * r2.z()) / expected_m,
    );

    assert!((res.total_mass_kg - expected_m).abs() < 1e-12);
    assert!((res.cg_body.0 - expected_cg).norm() < 1e-12);

    //Solución analítica de Steiner: I = sum m_k (||d_k||^2 E_3 - d_k d_k^T)
    let d1 = r1.0 - expected_cg;
    let d2 = r2.0 - expected_cg;
    let eye = Matrix3::identity();
    let expected_i =
        (eye * d1.norm_squared() - d1 * d1.transpose()) * m1
            + (eye * d2.norm_squared() - d2 * d2.transpose()) * m2;

    let max_err = (res.inertia_total - expected_i).abs().max();
    assert!(
        max_err < 1e-12,
        "error en tensor de inercia de Steiner >= 1e-12: {max_err}"
    );

    //Verifica que la reconstrucción desde MassProperties de Rapier conserve el tensor exacto
    let rapier_mp = res.to_rapier_mass_properties();
    assert!((rapier_mp.mass() - expected_m).abs() < 1e-12);
    assert!((rapier_mp.local_com.x - expected_cg.x).abs() < 1e-12);
    assert!((rapier_mp.local_com.y - expected_cg.y).abs() < 1e-12);
    assert!((rapier_mp.local_com.z - expected_cg.z).abs() < 1e-12);

    //Añade tercera submasa con inercia propia no nula para comprobar suma I_k + Steiner
    let m3 = 150.0;
    let r3 = Vec3Body::new(0.4, -0.8, 0.25);
    let i3 = Matrix3::from_diagonal(&Vector3::new(12.5, 18.0, 24.5));
    mgr.set_component(2, SubMass::new(m3, r3, i3), true);
    let res3 = *mgr.recompute();

    let m_tot3 = m1 + m2 + m3;
    let cg3 = (r1.0 * m1 + r2.0 * m2 + r3.0 * m3) / m_tot3;
    let e1 = r1.0 - cg3;
    let e2 = r2.0 - cg3;
    let e3 = r3.0 - cg3;
    let expected_i3 = (eye * e1.norm_squared() - e1 * e1.transpose()) * m1
        + (eye * e2.norm_squared() - e2 * e2.transpose()) * m2
        + i3
        + (eye * e3.norm_squared() - e3 * e3.transpose()) * m3;

    let max_err3 = (res3.inertia_total - expected_i3).abs().max();
    assert!(max_err3 < 1e-12, "error en Steiner con I_local >= 1e-12: {max_err3}");
}

//Prueba S2 (PLAN_MASA.md §5): guardia de mano derecha SymmetricEigen en ejes rotados, degenerados y reflejados
#[test]
fn s2_symmetric_eigen_right_handed_guard_rotated_degenerate_and_reflected() {
    //1. Guardia directa sobre matrices reflejadas explícitas (det(Q) = -1)
    let rot_arb = UnitQuaternion::from_euler_angles(0.73_f64, -1.12_f64, 0.41_f64).to_rotation_matrix();
    let mut reflected = *rot_arb.matrix();
    reflected.column_mut(2).neg_mut();
    assert!((reflected.determinant() + 1.0).abs() < 1e-12);

    let (fixed_q, fixed_quat) = ensure_right_handed_eigen_frame(reflected);
    assert!((fixed_q.determinant() - 1.0).abs() < 1e-12);
    assert!((fixed_quat.norm() - 1.0).abs() < 1e-12);
    let q_as_mat = *fixed_quat.to_rotation_matrix().matrix();
    assert!((q_as_mat - fixed_q).abs().max() < 1e-12);

    //2. Barrido de tensores rotados y degenerados (Ixx == Iyy, Ixx == Iyy == Izz y ejes arbitrarios)
    let cases = [
        (
            Vector3::new(1_250.0, 2_890.0, 3_410.0),
            UnitQuaternion::from_euler_angles(0.62, -0.84, 1.37),
        ),
        //Caso degenerado axial (Ixx == Iyy != Izz, típico de cápsula axisimétrica)
        (
            Vector3::new(2_480.0, 2_480.0, 2_920.0),
            UnitQuaternion::from_euler_angles(-0.45, 0.91, -1.23),
        ),
        //Caso completamente degenerado esférico (Ixx == Iyy == Izz)
        (
            Vector3::new(1_500.0, 1_500.0, 1_500.0),
            UnitQuaternion::from_euler_angles(1.1, 0.3, -0.7),
        ),
        //Caso con eje principal invertido cerca de singularidad
        (
            Vector3::new(420.0, 910.0, 910.0),
            UnitQuaternion::from_euler_angles(core::f64::consts::FRAC_PI_2, 0.0, core::f64::consts::PI),
        ),
    ];

    for (diag_vals, orient) in cases {
        let r = *orient.to_rotation_matrix().matrix();
        let i_total = r * Matrix3::from_diagonal(&diag_vals) * r.transpose();

        let (principal, q_mat, frame) = diagonalize_inertia_tensor(i_total);

        //Determinante estrictamente +1.0 (sin reflexión) y matriz ortogonal
        assert!(
            (q_mat.determinant() - 1.0).abs() < 1e-12,
            "det(Q) inválido: {}",
            q_mat.determinant()
        );
        let ortho_err = (q_mat.transpose() * q_mat - Matrix3::identity()).abs().max();
        assert!(ortho_err < 1e-12, "Q no ortogonal: {ortho_err}");

        //Cuaternión válido y reconstrucción exacta R * I_diag * R^T == I_total
        assert!((frame.norm() - 1.0).abs() < 1e-12);
        let r_from_q = *Rotation3::from(frame).matrix();
        assert!((r_from_q.determinant() - 1.0).abs() < 1e-12);

        let reconstructed = r_from_q * Matrix3::from_diagonal(&principal) * r_from_q.transpose();
        let recon_err = (reconstructed - i_total).abs().max();
        assert!(
            recon_err < 1e-10,
            "error en reconstrucción R*I_diag*R^T: {recon_err}"
        );
    }

    //3. Clamp de momentos principales mínimos cuando la inercia es nula o negativa por ruido
    let (clamped, q_zero, frame_zero) = diagonalize_inertia_tensor(Matrix3::zeros());
    assert!((q_zero.determinant() - 1.0).abs() < 1e-12);
    assert!((frame_zero.norm() - 1.0).abs() < 1e-12);
    assert!(clamped.x >= MIN_PRINCIPAL_INERTIA_KG_M2);
    assert!(clamped.y >= MIN_PRINCIPAL_INERTIA_KG_M2);
    assert!(clamped.z >= MIN_PRINCIPAL_INERTIA_KG_M2);
}

//Verifica cero alocaciones en heap durante el ciclo estacionario de MassPropertiesManager (DoD Fase S0)
#[test]
fn s0_mass_properties_manager_executes_with_zero_heap_allocations() {
    let mut mgr = MassPropertiesManager::new();
    mgr.set_component(0, SubMass::solid_cuboid(1_070.0, Vec3Body::new(0.0, 0.0, 0.0), Vec3Body::new(1.2, 0.5, 1.2)), true);
    mgr.set_component(1, SubMass::solid_sphere(133.0, Vec3Body::new(0.9, 0.0, 0.0), 0.36), true);
    mgr.set_component(2, SubMass::solid_sphere(133.0, Vec3Body::new(-0.45, 0.0, 0.78), 0.36), true);
    mgr.set_component(3, SubMass::solid_sphere(134.0, Vec3Body::new(-0.45, 0.0, -0.78), 0.36), true);
    mgr.recompute();
    mgr.mark_synced();

    THREAD_ALLOC_COUNT.with(|c| c.set(0));
    THREAD_ALLOC_BYTES.with(|b| b.set(0));
    TRACK_ALLOCS.with(|f| f.set(true));

    let mut sync_count = 0usize;
    for step in 0..1_000 {
        mgr.consume_mass(1, 0.05);
        mgr.consume_mass(2, 0.05);
        mgr.consume_mass(3, 0.05);
        if step == 500 {
            mgr.set_active(1, false);
        }
        mgr.recompute();
        if mgr.needs_rapier_sync() {
            let _mp = mgr.rapier_mass_properties();
            mgr.mark_synced();
            sync_count += 1;
        }
    }

    TRACK_ALLOCS.with(|f| f.set(false));

    let alloc_count = THREAD_ALLOC_COUNT.with(|c| c.get());
    let alloc_bytes = THREAD_ALLOC_BYTES.with(|b| b.get());

    assert!(sync_count > 100);
    assert!(mgr.accumulated_dm_kg() < MASS_SYNC_DM_THRESHOLD_KG);
    assert_eq!(alloc_count, 0, "se detectaron {alloc_count} alocaciones en heap");
    assert_eq!(alloc_bytes, 0, "se asignaron {alloc_bytes} bytes en heap");
}

//Prueba S3 (PLAN_MASA.md §5): desplazar local_com 0.2 m en rotación libre (omega=(0,0,2)) sin salto en v(P) ni energía fantasma
#[test]
fn s3_cg_shift_while_rotating_preserves_chassis_point_velocity_and_momentum() {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    world.integration_parameters.dt = 1.0 / 240.0;

    let mut mgr = MassPropertiesManager::new();
    //Chasis principal + masa interna desplazable sumando 1,000 kg exactos con CG inicial en el origen
    mgr.set_component(
        0,
        SubMass::with_diagonal_inertia(800.0, Vec3Body::new(0.0, 0.0, 0.0), 400.0, 400.0, 600.0),
        true,
    );
    mgr.set_component(
        1,
        SubMass::point_mass(200.0, Vec3Body::new(0.0, 0.0, 0.0)),
        true,
    );
    mgr.recompute();

    let init_rot = QuatBodyToLocal(UnitQuaternion::from_euler_angles(0.25, -0.4, 0.6)).to_glam();
    let init_pos = Vector::new(10.0, -4.0, 2.5);
    let init_vel = Vector::new(5.0, -3.0, 2.0);
    let init_omega = Vector::new(0.0, 0.0, 2.0);

    let (handle, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .pose(Pose::from_parts(init_pos, init_rot))
            .linvel(init_vel)
            .angvel(init_omega)
            .can_sleep(false),
        ColliderBuilder::ball(1.0).density(0.0),
    );
    mgr.init_sync_to_rapier(&mut world.bodies[handle], &world.colliders);

    //Punto fijo arbitrario del chasis antes del desplazamiento del CG
    let p_body = Vector::new(1.3, -0.7, 0.4);
    let p_world_before = world.bodies[handle].position().transform_point(p_body);
    let v_point_before = world.bodies[handle].velocity_at_point(p_world_before);
    let old_cg_world = world.bodies[handle].center_of_mass();
    let old_linvel = Vec3Local::from_glam(world.bodies[handle].linvel());
    let omega_world = Vec3Local::from_glam(world.bodies[handle].angvel());
    let rot_q = QuatBodyToLocal::from_glam(*world.bodies[handle].rotation());

    //Desplaza la masa de 200 kg en +1.0 m en X_body -> el CG total se mueve exactamente +0.2 m en X_body
    mgr.set_component(1, SubMass::point_mass(200.0, Vec3Body::new(1.0, 0.0, 0.0)), true);
    mgr.recompute();
    let dr_cg_body = mgr.cg_body() - mgr.last_synced_cg_body();
    assert!((dr_cg_body.x() - 0.2).abs() < 1e-12);
    assert!(mgr.needs_rapier_sync());

    assert!(mgr.sync_to_rapier(&mut world.bodies[handle], &world.colliders, true));

    let new_cg_world = world.bodies[handle].center_of_mass();
    let dr_cg_world = Vec3Local::from_glam(new_cg_world - old_cg_world);
    let expected_dr_world = rot_q.body_to_local(dr_cg_body);
    assert!((dr_cg_world - expected_dr_world).norm() < 1e-12);

    //1. La velocidad del punto fijo del chasis NO sufre ningún salto (< 1e-12)
    let p_world_after = world.bodies[handle].position().transform_point(p_body);
    let v_point_after = world.bodies[handle].velocity_at_point(p_world_after);
    let v_point_err = (v_point_after - v_point_before).length();
    assert!(
        v_point_err < 1e-12,
        "salto de velocidad en punto fijo del chasis: {v_point_err:e} m/s"
    );

    //2. Conservación exacta del momento lineal evaluado en el nuevo CG (< 1e-12)
    let m_tot = mgr.total_mass_kg();
    let expected_linvel = old_linvel + omega_world.cross(expected_dr_world);
    let actual_linvel = Vec3Local::from_glam(world.bodies[handle].linvel());
    let momentum_err = ((actual_linvel - expected_linvel).scale(m_tot)).norm();
    assert!(
        momentum_err < 1e-12,
        "error de momento lineal tras mover CG: {momentum_err:e} N*s"
    );

    //3. Tras 120 pasos en vacío la velocidad del nuevo CG y la energía cinética total se conservan sin energía fantasma
    let v_cg_post_shift = world.bodies[handle].linvel();
    let ke_post_shift = world.bodies[handle].kinetic_energy();
    for _ in 0..120 {
        world.step();
    }
    assert!((world.bodies[handle].linvel() - v_cg_post_shift).length() < 1e-11);
    let ke_after_steps = world.bodies[handle].kinetic_energy();
    assert!(
        (ke_after_steps - ke_post_shift).abs() / ke_post_shift.max(1.0) < 1e-4,
        "deriva de energía cinética en vacío: antes={ke_post_shift}, después={ke_after_steps}"
    );
}

//Prueba S4 (PLAN_MASA.md §5): cilindro rotando con motor axial (m_dot = 2 kg/s) decae según solución analítica de masa variable
#[test]
fn s4_jet_damping_decays_angular_velocity_matching_variable_mass_analytical() {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    let dt = 1.0 / 480.0;
    world.integration_parameters.dt = dt;

    let m_dry = 400.0_f64;
    let i_dry_z = 480.0_f64;
    let m_prop_0 = 100.0_f64;
    let r_g = 0.8_f64;
    let l_noz = 2.5_f64;
    let m_dot = 2.0_f64;
    let burn_duration_s = 20.0_f64;
    let omega_0 = 3.0_f64;

    let mut mgr = MassPropertiesManager::new();
    mgr.set_component(
        0,
        SubMass::with_diagonal_inertia(m_dry, Vec3Body::zero(), 120.0, i_dry_z, i_dry_z),
        true,
    );
    //Propelente centrado en el CG con radio de giro r_g = 0.8 m (I_prop = m_prop * r_g^2)
    let i_prop_0 = m_prop_0 * r_g * r_g;
    mgr.set_component(
        1,
        SubMass::with_diagonal_inertia(m_prop_0, Vec3Body::zero(), 0.5 * i_prop_0, i_prop_0, i_prop_0),
        true,
    );
    mgr.recompute();

    let i_z0 = mgr.inertia_total()[(2, 2)];
    assert!((i_z0 - (i_dry_z + i_prop_0)).abs() < 1e-12);

    let (handle, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .angvel(Vector::new(0.0, 0.0, omega_0))
            .can_sleep(false),
        ColliderBuilder::ball(1.0).density(0.0),
    );
    mgr.init_sync_to_rapier(&mut world.bodies[handle], &world.colliders);

    let mut jet = JetDampingTracker::new(mgr.inertia_total());
    let nozzles = [NozzleMassFlow::new(Vec3Body::new(-l_noz, 0.0, 0.0), m_dot)];

    let total_steps = (burn_duration_s / dt).round() as usize;
    let mut prev_omega_z = omega_0;

    for _ in 0..total_steps {
        world.bodies[handle].reset_torques(false);

        mgr.consume_mass(1, m_dot * dt);
        mgr.recompute();

        let rot = QuatBodyToLocal::from_glam(*world.bodies[handle].rotation());
        let omega_world = Vec3Local::from_glam(world.bodies[handle].angvel());
        let omega_body = rot.local_to_body(omega_world);

        let tau_out = jet.step_torque_body(
            mgr.inertia_total(),
            mgr.cg_body(),
            omega_body,
            &nozzles,
            dt,
        );
        //El cambio continuo I_dot < 0 genera +|I_dot|*omega mientras el chorro genera -m_dot*L^2*omega
        assert!(tau_out.tau_i_dot_body.z() > 0.0);
        assert!(tau_out.tau_jet_body.z() < 0.0);
        assert!(tau_out.total_torque_body.z() < 0.0);

        if mgr.needs_rapier_sync() {
            mgr.sync_to_rapier(&mut world.bodies[handle], &world.colliders, false);
        }

        world.bodies[handle].add_torque(rot.body_to_local(tau_out.total_torque_body).to_glam(), false);
        world.step();

        let omega_z = world.bodies[handle].angvel().z;
        assert!(
            omega_z < prev_omega_z,
            "omega_z no decayó monótonamente: {omega_z} >= {prev_omega_z}"
        );
        prev_omega_z = omega_z;
    }

    //Solución analítica exacta de Thomson para cuerpo de masa variable:
    //omega(T) = omega_0 * (I_z(T) / I_z(0))^((L^2 - r_g^2) / r_g^2)
    let i_zf = i_z0 - m_dot * r_g * r_g * burn_duration_s;
    let exponent = (l_noz * l_noz - r_g * r_g) / (r_g * r_g);
    let omega_analytical = omega_0 * (i_zf / i_z0).powf(exponent);

    let rel_err = (prev_omega_z - omega_analytical).abs() / omega_analytical;
    assert!(
        rel_err < 2e-3,
        "omega final diverge de la solución analítica de jet damping: sim={prev_omega_z:.6}, exact={omega_analytical:.6}, err={:.4}%",
        rel_err * 100.0
    );

    //Verifica que una eyección discreta ponga I_dot = 0 (sin pico artificial dI/dt -> inf)
    mgr.set_active(1, false);
    mgr.recompute();
    jet.notify_discrete_event(mgr.inertia_total());
    let discrete_out = jet.step_torque_body(
        mgr.inertia_total(),
        mgr.cg_body(),
        Vec3Body::new(0.0, 0.0, prev_omega_z),
        &[],
        dt,
    );
    assert_eq!(discrete_out.i_dot, Matrix3::zeros());
    assert_eq!(discrete_out.tau_i_dot_body, Vec3Body::zero());
}

//Verifica que thermal/ablation.rs reporte dm_abl a MassPropertiesManager y sincronice Rapier a >= 0.25 kg
#[test]
fn s1_ablation_reports_to_mass_manager_and_syncs_at_unified_threshold() {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;

    let mut mgr = MassPropertiesManager::new();
    mgr.set_component(
        0,
        SubMass::with_diagonal_inertia(2_910.0, Vec3Body::new(-0.945, 0.0, 0.0), 2_360.0, 2_170.0, 2_170.0),
        true,
    );
    mgr.set_component(
        1,
        SubMass::with_diagonal_inertia(440.0, Vec3Body::new(-0.945, 0.0, 0.0), 560.0, 310.0, 310.0),
        true,
    );
    mgr.recompute();

    let (handle, _) = world.insert(
        RigidBodyBuilder::dynamic().can_sleep(false),
        ColliderBuilder::ball(1.85).density(0.0),
    );
    mgr.init_sync_to_rapier(&mut world.bodies[handle], &world.colliders);

    let mut tracker = AblationMassTracker::new(3_350.0, 120.0);
    tracker.record_mass_loss(0.15);
    assert!((tracker.report_to_mass_manager(&mut mgr, 1) - 0.15).abs() < 1e-12);
    mgr.recompute();
    assert!(!mgr.needs_rapier_sync());

    tracker.record_mass_loss(0.15);
    assert!((tracker.report_to_mass_manager(&mut mgr, 1) - 0.15).abs() < 1e-12);
    mgr.recompute();
    assert!(mgr.needs_rapier_sync());
    assert!(mgr.sync_to_rapier(&mut world.bodies[handle], &world.colliders, false));
    assert!((world.bodies[handle].mass() - 3_349.70).abs() < 1e-12);
}

//Prueba S5 (PLAN_MASA.md §5): ecuación de Tsiolkovsky quemando 200 kg de N2H4 (Isp=215 s, error < 0.05%) y contrapresión P_inf
#[test]
fn s5_tsiolkovsky_rocket_equation_and_atmospheric_backpressure() {
    let run_vacuum_burn = |cant_deg: f64| -> f64 {
        let mut world = PhysicsWorld::new();
        world.gravity = Vector::ZERO;
        let dt = 1.0 / 960.0;
        world.integration_parameters.dt = dt;
        world.integration_parameters.normalized_max_linear_velocity = f64::MAX;

        let dry_mass = 1_070.0;
        let fuel_mass = 200.0;
        let mut prop =
            vehicles::mars2020_propulsion_with_cant_and_propellant(cant_deg, dry_mass, fuel_mass);
        prop.set_engines_enabled(true);
        prop.set_throttle_commands(&[1.0; MR80B_ENGINE_COUNT]);

        let mut mgr = MassPropertiesManager::new();
        mgr.set_component(
            0,
            SubMass::with_diagonal_inertia(dry_mass, Vec3Body::zero(), 820.0, 940.0, 820.0),
            true,
        );
        for k in 0..3 {
            let t = &prop.tanks.tanks[k];
            mgr.set_component(1 + k, SubMass::solid_sphere(t.fuel_mass_kg(), t.pos_body, t.radius_m), true);
        }
        mgr.recompute();

        let (handle, _) = world.insert(
            RigidBodyBuilder::dynamic().can_sleep(false),
            ColliderBuilder::ball(1.0).density(0.0),
        );
        mgr.init_sync_to_rapier(&mut world.bodies[handle], &world.colliders);

        //Integra hasta agotar exactamente los 200 kg de hidracina en vacío (P_inf = 0)
        let mut guard_steps = 0usize;
        while prop.remaining_propellant_kg() > 0.0 {
            world.bodies[handle].reset_forces(false);
            world.bodies[handle].reset_torques(false);

            let rot = QuatBodyToLocal::from_glam(*world.bodies[handle].rotation());
            let out = prop.step_with_environment(rot, mgr.cg_body(), 0.0, dt);
            out.report_to_mass_manager(&mut mgr, [1, 2, 3]);
            mgr.recompute();
            //Sincroniza la masa instantánea hacia Rapier para integración exacta de F(t)/m(t)
            if mgr.needs_rapier_sync() || prop.remaining_propellant_kg() == 0.0 {
                mgr.sync_to_rapier(&mut world.bodies[handle], &world.colliders, false);
            }

            world.bodies[handle].add_force(out.force_local.to_glam(), false);
            world.bodies[handle].add_torque(out.torque_local.to_glam(), false);
            world.step();

            guard_steps += 1;
            assert!(guard_steps < 500_000, "el quemado excedió el tiempo máximo esperado");
        }

        //Al quedar vacíos los tanques, un paso adicional debe producir 0 N de empuje
        let after_empty = prop.step_with_environment(QuatBodyToLocal::identity(), mgr.cg_body(), 0.0, dt);
        assert_eq!(after_empty.total_net_thrust_n, 0.0);
        assert_eq!(prop.commanded_throttle, [0.0; MR80B_ENGINE_COUNT]);

        let v = world.bodies[handle].linvel();
        assert!(v.x.abs() < 1e-10 && v.z.abs() < 1e-10);
        v.y
    };

    let m0 = 1_270.0_f64;
    let mf = 1_070.0_f64;

    //1. Cohete axial puro (cant = 0°): Delta_v == Isp * g0 * ln(m0 / mf) con error < 0.05%
    let dv_axial = run_vacuum_burn(0.0);
    let dv_exact_axial = MR80B_ISP_S * EARTH_G0_M_S2 * (m0 / mf).ln();
    let err_axial = (dv_axial - dv_exact_axial).abs() / dv_exact_axial;
    assert!(
        err_axial < 5e-4,
        "error Tsiolkovsky axial >= 0.05%: sim={dv_axial:.4}, exact={dv_exact_axial:.4}, err={:.4}%",
        err_axial * 100.0
    );

    //2. Geometría Mars 2020 (cant = 22.5°): Delta_v == Isp * g0 * cos(22.5°) * ln(m0 / mf) con error < 0.05%
    let dv_canted = run_vacuum_burn(MR80B_CANT_ANGLE_DEG);
    let dv_exact_canted = dv_exact_axial * MR80B_CANT_ANGLE_DEG.to_radians().cos();
    let err_canted = (dv_canted - dv_exact_canted).abs() / dv_exact_canted;
    assert!(
        err_canted < 5e-4,
        "error Tsiolkovsky cant 22.5° >= 0.05%: sim={dv_canted:.4}, exact={dv_exact_canted:.4}, err={:.4}%",
        err_canted * 100.0
    );

    //3. Verificación exacta de pérdida por contrapresión atmosférica: T_net = max(0, T_vac - P_inf * A_e)
    let mut prop_vac = vehicles::mars2020_propulsion();
    prop_vac.set_engines_enabled(true);
    prop_vac.set_throttle_commands(&[0.8; MR80B_ENGINE_COUNT]);
    let mut prop_atm = prop_vac.clone();

    let out_vac = prop_vac.step_with_environment(QuatBodyToLocal::identity(), Vec3Body::zero(), 0.0, 0.01);
    let p_inf = 25_000.0;
    let out_atm = prop_atm.step_with_environment(QuatBodyToLocal::identity(), Vec3Body::zero(), p_inf, 0.01);
    let expected_loss = (MR80B_ENGINE_COUNT as f64) * p_inf * MR80B_EXIT_AREA_M2;
    assert!(((out_vac.total_net_thrust_n - out_atm.total_net_thrust_n) - expected_loss).abs() < 1e-8);

    //Contrapresión extrema (ej. cámara hiperbárica) acota T_net a 0.0 sin invertir empuje
    let out_clamped = prop_atm.step_with_environment(QuatBodyToLocal::identity(), Vec3Body::zero(), 5.0e6, 0.01);
    assert_eq!(out_clamped.total_net_thrust_n, 0.0);
}

//Prueba S6 (PLAN_MASA.md §5): retardo MR-80B (90% en ~50 ms), pulso mínimo DRCS (30 ms), blowdown y 0 alocaciones
#[test]
fn s6_mle_valve_lag_drcs_min_pulse_latch_and_polytropic_blowdown() {
    //1. Escalón 0 -> 100% en válvula MR-80B (tau_v = 22 ms -> alcanza 90% en ~50 ms)
    let mut mle_valve = ProportionalValve::new(MR80B_VALVE_TAU_S);
    let dt_ms = 0.001;
    let mut prev_u = 0.0;
    let mut t_90_s = None;
    for step in 1..=120 {
        let u = mle_valve.step(1.0, dt_ms);
        assert!(u > prev_u || (1.0 - u) < 1e-12);
        prev_u = u;
        if u >= 0.90 && t_90_s.is_none() {
            t_90_s = Some((step as f64) * dt_ms);
        }
    }
    let t90 = t_90_s.expect("la válvula MR-80B debe superar el 90%");
    assert!(
        (0.048..=0.053).contains(&t90),
        "tiempo al 90% del MR-80B fuera de ~50 ms: {:.1} ms",
        t90 * 1_000.0
    );

    //2. Pulso de comando de 5 ms en válvula DRCS -> sostiene apertura durante 30 ms exactos
    let mut drcs_valve = SolenoidPulseValve::new(DRCS_MIN_PULSE_WIDTH_S);
    let mut integrated_open_s = 0.0;
    for step in 0..60 {
        let t_now = (step as f64) * dt_ms;
        let cmd_on = t_now < 0.005;
        let duty = drcs_valve.step(cmd_on, dt_ms);
        if step < 30 {
            assert!((duty - 1.0).abs() < 1e-12, "DRCS cerró antes de 30 ms en step {step}");
        } else {
            assert_eq!(duty, 0.0, "DRCS permaneció abierta después de 30 ms en step {step}");
        }
        integrated_open_s += duty * dt_ms;
    }
    assert!((integrated_open_s - DRCS_MIN_PULSE_WIDTH_S).abs() < 1e-12);

    //Invarianza del impulso mínimo de 30 ms frente a pasos gruesos no divisibles (dt = 1/120 s)
    let mut drcs_coarse = SolenoidPulseValve::new(DRCS_MIN_PULSE_WIDTH_S);
    let dt_coarse = 1.0 / 120.0;
    let mut coarse_open_s = 0.0;
    for step in 0..10 {
        let duty = drcs_coarse.step(step == 0, dt_coarse);
        coarse_open_s += duty * dt_coarse;
    }
    assert!((coarse_open_s - DRCS_MIN_PULSE_WIDTH_S).abs() < 1e-12);

    //3. Caída monótona de P_tank y T_max por blowdown politrópico + consumo asimétrico del Tanque 1 + 0 bytes en heap
    let mut prop = vehicles::mars2020_propulsion();
    prop.set_engines_enabled(true);
    prop.set_aux_enabled(true);
    prop.set_throttle_commands(&[1.0; MR80B_ENGINE_COUNT]);
    prop.commanded_aux[0] = true;
    prop.commanded_aux[1] = true;

    let mut mgr = MassPropertiesManager::new();
    mgr.set_component(0, SubMass::with_diagonal_inertia(1_070.0, Vec3Body::zero(), 820.0, 940.0, 820.0), true);
    for k in 0..3 {
        let t = &prop.tanks.tanks[k];
        mgr.set_component(1 + k, SubMass::solid_sphere(t.fuel_mass_kg(), t.pos_body, t.radius_m), true);
    }
    mgr.recompute();

    let mut prev_p = prop.tanks.manifold_pressure_pa();
    let mut prev_tmax = prop.main_max_available_thrust_n();

    THREAD_ALLOC_COUNT.with(|c| c.set(0));
    THREAD_ALLOC_BYTES.with(|b| b.set(0));
    TRACK_ALLOCS.with(|f| f.set(true));

    for _ in 0..600 {
        let out = prop.step_with_environment(QuatBodyToLocal::identity(), mgr.cg_body(), 700.0, 1.0 / 240.0);
        out.report_to_mass_manager(&mut mgr, [1, 2, 3]);
        mgr.recompute();

        let p_now = prop.tanks.manifold_pressure_pa();
        let tmax_now = prop.main_max_available_thrust_n();
        assert!(p_now < prev_p, "P_tank no cayó con blowdown: {p_now} >= {prev_p}");
        assert!(tmax_now < prev_tmax, "T_max no cayó con P_tank: {tmax_now} >= {prev_tmax}");
        prev_p = p_now;
        prev_tmax = tmax_now;
    }

    TRACK_ALLOCS.with(|f| f.set(false));
    assert_eq!(THREAD_ALLOC_COUNT.with(|c| c.get()), 0);
    assert_eq!(THREAD_ALLOC_BYTES.with(|b| b.get()), 0);

    //El Tanque 1 (alimentación DRCS + MLE) tiene menos hidracina que los Tanques 2 y 3, desplazando el CG hacia -X
    let m_t1 = prop.tanks.tanks[DRCS_FEED_TANK_INDEX].fuel_mass_kg();
    let m_t2 = prop.tanks.tanks[1].fuel_mass_kg();
    let m_t3 = prop.tanks.tanks[2].fuel_mass_kg();
    assert!(m_t1 < m_t2 && (m_t2 - m_t3).abs() < 1e-12);
    assert!(mgr.cg_body().x() < -1e-4);
}

//Prueba S7 (PLAN_MASA.md §5): frecuencia natural omega_n = sqrt(g/l1), energía decreciente y clamp en sloshing al 50%
#[test]
fn s7_abramson_sloshing_natural_frequency_damping_and_zero_alloc() {
    let g_mars = 3.72_f64;
    let tank_radius_m = 0.36_f64;
    let liquid_mass_50pct = 66.67_f64;
    let params = AbramsonTankParams::for_spherical_tank(liquid_mass_50pct, 0.5, tank_radius_m);
    assert!(params.slosh_mass_m1_kg > 35.0 && params.slosh_mass_m1_kg < 50.0);
    assert!(params.damping_ratio_zeta > 0.02 && params.damping_ratio_zeta < 0.10);

    //Frecuencia natural teórica omega_n = sqrt(g / l1) y frecuencia amortiguada omega_d = omega_n * sqrt(1 - zeta^2)
    let omega_n = (g_mars / params.pendulum_length_l1_m).sqrt();
    assert!((params.natural_frequency_rad_s(g_mars) - omega_n).abs() < 1e-12);
    let omega_d = omega_n * (1.0 - params.damping_ratio_zeta * params.damping_ratio_zeta).sqrt();

    let mut slosh = AbramsonSloshing::new(SloshAxisFrame::ZUp);
    //Impulso lateral inicial en tanque 0 bajo aceleración aparente a_app = (0, 0, g_mars)
    slosh.apply_lateral_impulse(0, 0.22, 0.0, params.pendulum_length_l1_m);

    let a_app = Vec3Body::new(0.0, 0.0, g_mars);
    let dt = 1.0 / 1_000.0;

    let (_, mut prev_energy, _) = slosh.step_single_tank(0, params, a_app, 0.0);
    assert!(prev_energy > 0.0);

    let mut prev_th2 = slosh.tank_state(0).2;
    let mut zero_crossings_s = Vec::new();

    for step in 1..=5_000 {
        let t = (step as f64) * dt;
        let (force_body, energy, max_ang) = slosh.step_single_tank(0, params, a_app, dt);
        assert!(force_body.x().is_finite() && force_body.y().is_finite() && force_body.z() == 0.0);
        assert!(max_ang <= SLOSH_MAX_ANGLE_RAD);
        //La energía mecánica total del modo pendular amortiguado decae estrictamente
        assert!(
            energy <= prev_energy + 1e-12,
            "energía de sloshing creció en t={t:.3}s: {energy} > {prev_energy}"
        );
        prev_energy = energy;

        let th2 = slosh.tank_state(0).2;
        if prev_th2 > 0.0 && th2 <= 0.0 {
            //Interpolación lineal del cruce descendente por cero para medir el periodo con precisión
            let frac = prev_th2 / (prev_th2 - th2);
            zero_crossings_s.push(t - (1.0 - frac) * dt);
        }
        prev_th2 = th2;
    }

    assert!(zero_crossings_s.len() >= 3, "pocos ciclos observados: {}", zero_crossings_s.len());
    let measured_period = zero_crossings_s[2] - zero_crossings_s[1];
    let measured_omega = core::f64::consts::TAU / measured_period;
    let freq_err = (measured_omega - omega_d).abs() / omega_d;
    assert!(
        freq_err < 1e-3,
        "frecuencia de sloshing diverge de omega_d: sim={measured_omega:.5}, exact={omega_d:.5}, err={:.4}%",
        freq_err * 100.0
    );
    //Frecuencia natural sin amortiguamiento cercana a sqrt(g/l1) (zeta ~ 0.047 -> diferencia < 0.2%)
    assert!((measured_omega - omega_n).abs() / omega_n < 5e-3);

    //Verifica el clamp estricto |theta| <= 0.45 rad y cero alocaciones en heap sobre los 3 tanques
    let prop = vehicles::mars2020_propulsion();
    let mut slosh_3 = AbramsonSloshing::new(SloshAxisFrame::YUp);
    slosh_3.apply_lateral_impulse(0, 25.0, -25.0, 0.23);

    THREAD_ALLOC_COUNT.with(|c| c.set(0));
    THREAD_ALLOC_BYTES.with(|b| b.set(0));
    TRACK_ALLOCS.with(|f| f.set(true));

    for _ in 0..500 {
        let out = slosh_3.step_all_tanks(
            &prop.tanks.tanks,
            Vec3Body::new(2.0, g_mars, -1.5),
            Vec3Body::zero(),
            1.0 / 240.0,
        );
        assert!(out.max_angle_rad <= SLOSH_MAX_ANGLE_RAD);
    }

    TRACK_ALLOCS.with(|f| f.set(false));
    assert_eq!(THREAD_ALLOC_COUNT.with(|c| c.get()), 0);
    assert_eq!(THREAD_ALLOC_BYTES.with(|b| b.get()), 0);
}

//Verifica cero alocaciones en heap para los kernels acoplados de Fase S4 (aero con CG dinámico, paracaídas y PSI)
#[test]
fn s4_zero_heap_allocations_in_dynamic_cg_chute_and_psi() {
    use physics_core::aero::{AeroBodyKinematics, AeroSolver};
    use physics_core::atmosphere::sample_atmosphere;
    use physics_core::atmosphere::wind::WindField;
    use physics_core::physics::GROUP_TERRAIN;
    use physics_core::propulsion::psi::evaluate_psi_raycasts;
    use physics_core::terrain::TerrainDem;
    use wasm_app::presets;

    let mars = presets::mars_jezero();
    let solver = AeroSolver::from_planet_with_damping(&mars, vehicles::mars2020_pitch_damping());
    let mesh = vehicles::mars2020_aeroshell_structural(250.0);
    let atmo = sample_atmosphere(&mars, 18_000.0, 4.5);
    let kin = AeroBodyKinematics {
        orientation: QuatBodyToLocal::identity(),
        velocity_cg_local: Vec3Local::new(2_800.0, -320.0, 0.0),
        wind_local: Vec3Local::new(-5.0, 0.0, 2.0),
        omega_body: Vec3Body::new(0.05, -0.1, 0.02),
    };

    let mut chute = vehicles::mars2020_dgb_parachute();
    chute.deploy_mortar();
    let g_vec = Vec3Local::new(0.0, -3.720_76, 0.0);

    let mut world = PhysicsWorld::new();
    let dem = TerrainDem::flat_regolith(160.0, 24);
    let terrain_col = dem.build_heightfield_collider().collision_groups(InteractionGroups::new(
        GROUP_TERRAIN,
        Group::ALL,
        InteractionTestMode::And,
    ));
    world.insert(RigidBodyBuilder::fixed(), terrain_col);
    world.step();

    let prop = vehicles::mars2020_propulsion();
    let thrusts = [1_200.0_f64; 8];
    let mut wind = WindField::new(42, presets::mars_jezero_wind_profile());
    let mut psi_prev = evaluate_psi_raycasts(
        &world,
        GROUP_TERRAIN,
        Vec3Local::new(0.0, 15.0, 0.0),
        QuatBodyToLocal::identity(),
        prop.main_nozzle_positions_body(),
        prop.main_thrust_dirs_body(),
        &thrusts,
        0.015,
    );
    assert_eq!(psi_prev.active_hit_count, 8);

    THREAD_ALLOC_COUNT.with(|c| c.set(0));
    THREAD_ALLOC_BYTES.with(|b| b.set(0));
    TRACK_ALLOCS.with(|f| f.set(true));

    for i in 0..100 {
        let z_cg = -0.10 + (i as f64) * 0.001;
        let aero_out = solver.evaluate_with_cg(&mesh, [-1.94, 0.0, z_cg], &atmo, &kin);
        assert!(aero_out.force_body.x().is_finite());

        let w = wind.sample_and_step_with_psi(
            15.0,
            Vec3Local::new(4.0, 1.5, 0.0),
            Vec3Local::new(0.0, 1.0, 0.0),
            2.0,
            &psi_prev,
            1.0 / 120.0,
        );
        let c_out = chute.step_loads(
            Vec3Local::new(0.0, 10_000.0, 0.0),
            Vec3Local::new(0.0, -300.0, 0.0),
            Vec3Local::new(0.0, 10_046.0, 0.0),
            Vec3Local::new(0.0, -300.0, 0.0),
            w,
            g_vec,
            0.012,
            230.0,
            1.0 / 120.0,
        );
        assert!(c_out.added_mass_gravity_comp_local.y() >= 0.0);

        psi_prev = evaluate_psi_raycasts(
            &world,
            GROUP_TERRAIN,
            Vec3Local::new(0.0, 15.0, 0.0),
            QuatBodyToLocal::identity(),
            prop.main_nozzle_positions_body(),
            prop.main_thrust_dirs_body(),
            &thrusts,
            0.015,
        );
        assert_eq!(psi_prev.active_hit_count, 8);
    }

    TRACK_ALLOCS.with(|f| f.set(false));
    assert_eq!(THREAD_ALLOC_COUNT.with(|c| c.get()), 0);
    assert_eq!(THREAD_ALLOC_BYTES.with(|b| b.get()), 0);
}
