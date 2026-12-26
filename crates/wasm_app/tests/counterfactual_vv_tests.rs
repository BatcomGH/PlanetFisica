//Batería de pruebas contrafactuales e invariantes V&V del motor aerodinámico y submotor de masa variable.

use nalgebra::{Matrix3, Rotation3, UnitQuaternion};
use rapier3d_f64::prelude::*;

use physics_core::atmosphere::wind::WindField;
use physics_core::config::STANDARD_GRAVITY_M_S2 as EARTH_G0_M_S2;
use physics_core::mass::ejection::EjectionPool;
use physics_core::mass::jet_damping::JetDampingTracker;
use physics_core::mass::sloshing::{
    AbramsonSloshing, AbramsonTankParams, SloshAxisFrame, SLOSH_MAX_ANGLE_RAD,
};
use physics_core::mass::steiner::SubMass;
use physics_core::mass::MassPropertiesManager;
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use physics_core::physics::PhysicsSimulation;
use physics_core::terrain::TerrainDem;
use wasm_app::presets::{self, JEZERO_LANDING_MOLA_ELEV_M, JEZERO_LANDING_RADIUS_M};
use wasm_app::vehicles::{
    self, DRCS_THRUSTER_COUNT, MR80B_CANT_ANGLE_DEG, MR80B_ENGINE_COUNT, MR80B_ISP_S,
    MR80B_MAX_THRUST_N, RCS_ISP_S,
};

fn build_trimmed_entry_orientation(
    pos_local: Vec3Local,
    vel_local: Vec3Local,
    alpha_trim_deg: f64,
    bank_deg: f64,
) -> QuatBodyToLocal {
    let v_hat = vel_local.try_normalize().expect("velocidad inicial no nula");
    let r_up = Vec3Local::new(
        pos_local.x(),
        pos_local.y() + JEZERO_LANDING_RADIUS_M,
        pos_local.z(),
    )
    .try_normalize()
    .expect("radio planetario válido");

    let l0 = (r_up - v_hat.scale(r_up.dot(v_hat)))
        .try_normalize()
        .expect("vector sustentación vertical válido");
    let s0 = v_hat.cross(l0);

    let (sb, cb) = bank_deg.to_radians().sin_cos();
    let l_world = l0.scale(cb) + s0.scale(sb);
    let y_world = v_hat.cross(l_world);

    let (sa, ca) = alpha_trim_deg.to_radians().sin_cos();
    let v_body = Vec3Body::new(ca, 0.0, sa);
    let y_body = Vec3Body::new(0.0, 1.0, 0.0);
    let l_body = Vec3Body::new(sa, 0.0, -ca);

    let m_world = Matrix3::from_columns(&[v_hat.0, y_world.0, l_world.0]);
    let m_body = Matrix3::from_columns(&[v_body.0, y_body.0, l_body.0]);
    let rot_mat = m_world * m_body.transpose();
    let rot3 = Rotation3::from_matrix_unchecked(rot_mat);
    QuatBodyToLocal(UnitQuaternion::from_rotation_matrix(&rot3))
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

//Contrafactual 1: vacío (rho = 0) -> cero drag, cero plasma, impacto > 5,300 m/s
#[test]
fn cf1_vacuum_zero_density_has_zero_drag_zero_plasma_and_impacts_above_5300_ms() {
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 1001);
    sim.atmosphere_density_scale = 0.0;
    sim.rcs.enabled = false;
    sim.wind_field = WindField::with_turbulence_scale(1001, presets::mars_jezero_wind_profile(), 0.0);

    let h_mola_init = 128_220.0;
    let y_init = h_mola_init - JEZERO_LANDING_MOLA_ELEV_M;
    let pos_init = Vec3Local::new(0.0, y_init, 0.0);
    let speed_init = 5_333.6;
    let gamma_rad = (-16.18_f64).to_radians();
    let vel_init = Vec3Local::new(speed_init * gamma_rad.cos(), speed_init * gamma_rad.sin(), 0.0);
    let init_rot = build_trimmed_entry_orientation(pos_init, vel_init, -16.0, 108.0);

    let idx = vehicles::spawn_mars2020_entry_capsule(&mut sim, pos_init, vel_init, init_rot, true);
    let handle = sim.aero_bodies[idx].handle;

    let mut impact_speed_m_s = None;
    let mut max_aero_force_n = 0.0_f64;
    let mut max_heat_flux_w_m2 = 0.0_f64;
    let mut any_blackout = false;

    for _ in 0..(140 * 60) {
        sim.step(1.0 / 60.0);
        let aero = sim.aero_bodies[idx].last_aero;
        max_aero_force_n = max_aero_force_n.max(aero.force_local.norm());
        max_heat_flux_w_m2 = max_heat_flux_w_m2.max(sim.summary.stag_heat_flux_w_m2);
        any_blackout |= sim.summary.rf_blackout;

        //Detecta cruce con el radio medio de la superficie de Jezero (h_mola <= -2,569 m)
        let pos = Vec3Local::from_glam(sim.world.bodies[handle].translation());
        let (_, alt_mola) = presets::mars_jezero().gravity_local(pos);
        if alt_mola <= JEZERO_LANDING_MOLA_ELEV_M {
            impact_speed_m_s = Some(sim.world.bodies[handle].linvel().length());
            break;
        }
    }

    let v_imp = impact_speed_m_s.expect("la cápsula en vacío debe impactar la superficie");
    assert_eq!(max_aero_force_n, 0.0, "drag no nulo en vacío: {max_aero_force_n}");
    assert_eq!(max_heat_flux_w_m2, 0.0, "flujo térmico no nulo en vacío: {max_heat_flux_w_m2}");
    assert!(!any_blackout, "blackout RF espurio en vacío");
    assert_eq!(sim.summary.peak_g_load, 0.0, "carga G no nula en vacío");
    assert!(
        v_imp > 5_300.0,
        "velocidad de impacto en vacío <= 5,300 m/s: {v_imp:.2} m/s"
    );
    eprintln!(
        "CF1 vacuum: impact_speed={v_imp:.2} m/s, max_drag={max_aero_force_n:.1} N, max_q_heat={max_heat_flux_w_m2:.1} W/m^2, blackout={any_blackout}"
    );
}

//Contrafactual 2: sin combustible (fuel = 0 kg y fuel = 50 kg) -> apagado en seco y caída balística
#[test]
fn cf2_zero_and_low_fuel_cut_off_dry_and_fall_ballistically() {
    //Caso A: inicio con 0 kg de combustible -> empuje nulo desde el primer paso y caída libre pura
    let mut sim_zero = vehicles::new_mars2020_simulation(presets::mars_jezero(), 2001);
    sim_zero.wind_field = WindField::with_turbulence_scale(2001, presets::mars_jezero_wind_profile(), 0.0);
    vehicles::spawn_skycrane_and_rover_with_propellant(
        &mut sim_zero,
        Vec3Local::new(0.0, 1_500.0, 0.0),
        Vec3Local::new(0.0, -0.75, 0.0),
        0.0,
    );
    let sc_h = sim_zero.powered_handle.expect("skycrane creado");
    let rover = sim_zero.surface_vehicle.as_ref().expect("rover creado");
    let handles = [
        sc_h,
        rover.chassis_handle,
        rover.left_arm_handle,
        rover.right_arm_handle,
    ];

    let com_vy_and_pos = |s: &PhysicsSimulation| -> (f64, Vec3Local) {
        let mut m_tot = 0.0;
        let mut p_y = 0.0;
        let mut r_sum = Vec3Local::zero();
        for &h in &handles {
            let b = &s.world.bodies[h];
            let m = b.mass();
            m_tot += m;
            p_y += m * b.linvel().y;
            r_sum = r_sum + Vec3Local::from_glam(b.translation()).scale(m);
        }
        (p_y / m_tot, r_sum.scale(1.0 / m_tot))
    };

    let (vy0, p0) = com_vy_and_pos(&sim_zero);
    for _ in 0..60 {
        sim_zero.step(1.0 / 60.0);
        assert_eq!(sim_zero.summary.total_thrust_n, 0.0);
        let prop = sim_zero.powered_propulsion.as_ref().expect("propulsión");
        assert_eq!(prop.commanded_throttle, [0.0; MR80B_ENGINE_COUNT]);
        assert_eq!(*prop.main_net_thrusts_n(), [0.0; MR80B_ENGINE_COUNT]);
    }
    let (vy1, p1) = com_vy_and_pos(&sim_zero);
    let ay_meas = (vy1 - vy0) / sim_zero.summary.sim_time_s;
    let (g_mid, _) = presets::mars_jezero().gravity_local((p0 + p1).scale(0.5));
    assert!(
        (ay_meas - g_mid.y()).abs() < 0.005,
        "caída con fuel=0 diverge de g_Marte: ay={ay_meas:.5}, g={:.5}",
        g_mid.y()
    );

    //Caso B: inicio con 50 kg -> quema real hasta 0.0 kg, corte en seco y caída balística
    let mut sim_50 = vehicles::new_mars2020_simulation(presets::mars_jezero(), 2002);
    sim_50.wind_field = WindField::with_turbulence_scale(2002, presets::mars_jezero_wind_profile(), 0.0);
    vehicles::spawn_skycrane_and_rover_with_propellant(
        &mut sim_50,
        Vec3Local::new(0.0, 2_500.0, 0.0),
        Vec3Local::new(0.0, -0.75, 0.0),
        50.0,
    );
    let mut dry_time_s = None;
    for _ in 0..(30 * 60) {
        sim_50.step(1.0 / 60.0);
        if sim_50.summary.fuel_remaining_kg == 0.0 {
            dry_time_s = Some(sim_50.summary.sim_time_s);
            break;
        }
    }
    let t_dry = dry_time_s.expect("50 kg deben agotarse en menos de 30 s");
    sim_50.step(1.0 / 60.0);
    assert_eq!(sim_50.summary.total_thrust_n, 0.0);
    eprintln!("CF2 fuel=0/50: zero_fuel_ay={ay_meas:.5} m/s^2 (g={:.5}), fuel50_cutoff_t={t_dry:.2} s", g_mid.y());
}

//Contrafactual 3: fallo de 1 motor MLE durante Skycrane -> torque asimétrico e inclinación real
#[test]
fn cf3_single_mle_failure_during_skycrane_causes_asymmetric_torque_and_tilt() {
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 3001);
    sim.wind_field = WindField::with_turbulence_scale(3001, presets::mars_jezero_wind_profile(), 0.0);
    sim.attach_terrain(TerrainDem::flat_regolith(240.0, 32));
    vehicles::spawn_skycrane_and_rover(
        &mut sim,
        Vec3Local::new(0.0, 45.0, 0.0),
        Vec3Local::new(0.0, -0.75, 0.0),
    );
    for _ in 0..30 {
        sim.step(1.0 / 60.0);
    }

    sim.powered_propulsion
        .as_mut()
        .expect("propulsión")
        .set_main_operational(2, false);

    let sc_h = sim.powered_handle.expect("skycrane");
    let mut peak_tilt_deg = 0.0_f64;
    for _ in 0..90 {
        sim.step(1.0 / 60.0);
        let rot = QuatBodyToLocal::from_glam(*sim.world.bodies[sc_h].rotation());
        let up = rot.body_to_local(Vec3Body::new(0.0, 1.0, 0.0));
        peak_tilt_deg = peak_tilt_deg.max(up.y().clamp(-1.0, 1.0).acos().to_degrees());
    }

    let pos = Vec3Local::from_glam(sim.world.bodies[sc_h].translation());
    let horiz_drift = pos.x().hypot(pos.z());
    assert!(peak_tilt_deg > 0.5, "inclinación insuficiente ante fallo MLE #3: {peak_tilt_deg:.3}°");
    assert!(horiz_drift > 0.25, "deriva horizontal insuficiente ante fallo MLE #3: {horiz_drift:.3} m");
    eprintln!("CF3 engine-out MLE#3: peak_tilt={peak_tilt_deg:.2} deg, horiz_drift={horiz_drift:.2} m");
}

//Contrafactual 4: gravedad 3x -> saturación de los 8 MLEs e incapacidad de sostener -0.75 m/s
#[test]
fn cf4_triple_gravity_saturates_mles_and_cannot_sustain_075_ms() {
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 4001);
    sim.gravity_scale = 3.0;
    sim.wind_field = WindField::with_turbulence_scale(4001, presets::mars_jezero_wind_profile(), 0.0);
    sim.attach_terrain(TerrainDem::flat_regolith(400.0, 32));
    //Altitud suficiente para observar saturación sostenida sin chocar contra el suelo
    vehicles::spawn_skycrane_and_rover(
        &mut sim,
        Vec3Local::new(0.0, 600.0, 0.0),
        Vec3Local::new(0.0, -0.75, 0.0),
    );
    let sc_h = sim.powered_handle.expect("skycrane");

    let mut max_mean_throttle = 0.0_f64;
    for _ in 0..(4 * 60) {
        sim.step(1.0 / 60.0);
        let prop = sim.powered_propulsion.as_ref().expect("propulsión");
        max_mean_throttle = max_mean_throttle.max(prop.mean_commanded_throttle());
    }

    let prop = sim.powered_propulsion.as_ref().expect("propulsión");
    let final_vy = sim.world.bodies[sc_h].linvel().y;
    assert!(
        max_mean_throttle > 0.99,
        "los 8 MLEs no se saturaron bajo gravedad 3x: max_mean_u={max_mean_throttle:.4}"
    );
    assert!(
        prop.commanded_throttle.iter().all(|&u| u > 0.98),
        "no todos los MLEs alcanzaron saturación: {:?}",
        prop.commanded_throttle
    );
    assert!(
        final_vy < -3.5,
        "bajo gravedad 3x el vehículo no puede sostener -0.75 m/s: vy={final_vy:.3} m/s"
    );
    assert!(!sim.escape_burn_active, "touchdown espurio en caída bajo gravedad 3x");
    eprintln!(
        "CF4 3x gravity: max_mean_throttle={max_mean_throttle:.4}, final_vy={final_vy:.2} m/s, thrust={:.0} N (max_vert_theory={:.0} N)",
        sim.summary.total_thrust_n,
        8.0 * MR80B_MAX_THRUST_N * MR80B_CANT_ANGLE_DEG.to_radians().cos()
    );
}

//Contrafactual 5: convergencia de dt (1/120 s vs 1/240 s) -> convergente pero no idéntica analíticamente
#[test]
fn cf5_dt_convergence_120hz_vs_240hz_converges_without_analytical_identity() {
    let run_with_dt = |base_dt_s: f64| -> (Vec3Local, Vec3Local, f64, f64) {
        let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 5001);
        sim.set_base_dt_s(base_dt_s);
        //Desactiva ruido estocástico para aislar exclusivamente la convergencia temporal del integrador
        sim.wind_field = WindField::with_turbulence_scale(5001, presets::mars_jezero_wind_profile(), 0.0);

        let h_mola_init = 128_220.0;
        let y_init = h_mola_init - JEZERO_LANDING_MOLA_ELEV_M;
        let pos_init = Vec3Local::new(0.0, y_init, 0.0);
        let speed_init = 5_333.6;
        let gamma_rad = (-16.18_f64).to_radians();
        let vel_init = Vec3Local::new(speed_init * gamma_rad.cos(), speed_init * gamma_rad.sin(), 0.0);
        let init_rot = build_trimmed_entry_orientation(pos_init, vel_init, -16.0, 108.0);

        let idx = vehicles::spawn_mars2020_entry_capsule(&mut sim, pos_init, vel_init, init_rot, true);
        let h = sim.aero_bodies[idx].handle;
        sim.target_bank_angle_rad = Some(108.0_f64.to_radians());

        for _ in 0..(115 * 60) {
            if sim.summary.speed_m_s > 0.0 && sim.summary.speed_m_s < 2_800.0 {
                sim.target_bank_angle_rad = Some(25.0_f64.to_radians());
            }
            sim.step(1.0 / 60.0);
        }

        let pos = Vec3Local::from_glam(sim.world.bodies[h].translation());
        let vel = Vec3Local::from_glam(sim.world.bodies[h].linvel());
        (pos, vel, sim.summary.peak_g_load, sim.summary.peak_stagnation_pressure_pa)
    };

    let (pos_120, vel_120, g_120, p_120) = run_with_dt(1.0 / 120.0);
    let (pos_240, vel_240, g_240, p_240) = run_with_dt(1.0 / 240.0);

    let pos_diff_m = (pos_120 - pos_240).norm();
    let travel_m = pos_240.norm().max(1.0);
    let rel_pos_err = pos_diff_m / travel_m;
    let rel_vel_err = (vel_120 - vel_240).norm() / vel_240.norm().max(1.0);
    let rel_g_err = (g_120 - g_240).abs() / g_240.max(1.0);
    let rel_p_err = (p_120 - p_240).abs() / p_240.max(1.0);

    //Debe converger numéricamente (< 0.5%) sin ser bit-a-bit idéntica (prueba integración temporal real)
    assert!(pos_diff_m > 0.0, "1/120 s y 1/240 s produjeron posición idéntica (sospecha analítica)");
    assert_ne!(pos_120.x().to_bits(), pos_240.x().to_bits());
    assert!(rel_pos_err < 0.005, "divergencia de posición entre 120 Hz y 240 Hz: {rel_pos_err:.6}");
    assert!(rel_vel_err < 0.005, "divergencia de velocidad entre 120 Hz y 240 Hz: {rel_vel_err:.6}");
    assert!(rel_g_err < 0.005, "divergencia de pico g entre 120 Hz y 240 Hz: {rel_g_err:.6}");
    assert!(rel_p_err < 0.005, "divergencia de presión pico entre 120 Hz y 240 Hz: {rel_p_err:.6}");

    eprintln!(
        "CF5 dt convergence (1/120 vs 1/240): dPos={pos_diff_m:.3} m ({:.4}%), g120={g_120:.4} g vs g240={g_240:.4} g, q120={:.2} kPa vs q240={:.2} kPa",
        rel_pos_err * 100.0,
        p_120 * 1e-3,
        p_240 * 1e-3
    );
}

//Invariante del submotor: conservación de momento lineal y angular en vacío al desplazar CG con omega != 0
#[test]
fn invariant_linear_and_angular_momentum_conservation_in_vacuum_with_cg_shift() {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    world.integration_parameters.dt = 1.0 / 240.0;

    let mut mgr = MassPropertiesManager::new();
    mgr.set_component(
        0,
        SubMass::with_diagonal_inertia(900.0, Vec3Body::new(-0.5, 0.0, 0.0), 500.0, 620.0, 740.0),
        true,
    );
    mgr.set_component(
        1,
        SubMass::solid_sphere(150.0, Vec3Body::new(0.8, 0.3, -0.4), 0.2),
        true,
    );
    mgr.recompute();
    let mut jd = JetDampingTracker::new(mgr.inertia_total());

    let rot0 = QuatBodyToLocal(UnitQuaternion::from_euler_angles(0.4, -0.7, 0.5));
    let (parent_h, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .pose(Pose::from_parts(Vector::new(3.0, -2.0, 1.5), rot0.to_glam()))
            .linvel(Vector::new(12.0, -4.0, 7.0))
            .angvel(Vector::new(0.6, -1.2, 2.0))
            .can_sleep(false),
        ColliderBuilder::ball(1.0).density(0.0),
    );
    mgr.init_sync_to_rapier(&mut world.bodies[parent_h], &world.colliders);

    let mut pool = EjectionPool::new();
    pool.preallocate_in_world(&mut world, InteractionGroups::none());

    let ref_pt = Vec3Local::new(0.0, 0.0, 0.0);
    let p_initial = Vec3Local::from_glam(world.bodies[parent_h].linvel())
        .scale(world.bodies[parent_h].mass());
    let l_initial = body_angular_momentum_about(&world.bodies[parent_h], ref_pt);

    //Eyección sin impulso desplaza local_com mientras omega != 0 y conserva P y L combinados
    let outcome = pool
        .eject_submass(
            &mut world,
            parent_h,
            &mut mgr,
            Some(&mut jd),
            1,
            Vec3Body::zero(),
            false,
            false,
        )
        .expect("separación válida");
    let frag_h = outcome.fragment_handle;

    //Verifica conservación inmediata y sostenida tras 240 pasos de vuelo libre en vacío
    for _ in 0..=240 {
        let p_now = Vec3Local::from_glam(world.bodies[parent_h].linvel())
            .scale(world.bodies[parent_h].mass())
            + Vec3Local::from_glam(world.bodies[frag_h].linvel())
                .scale(world.bodies[frag_h].mass());
        let l_now = body_angular_momentum_about(&world.bodies[parent_h], ref_pt)
            + body_angular_momentum_about(&world.bodies[frag_h], ref_pt);

        assert!((p_now - p_initial).norm() < 1e-10, "momento lineal violado: {:?}", p_now - p_initial);
        assert!(
            (l_now - l_initial).norm() / l_initial.norm().max(1.0) < 1e-4,
            "momento angular violado: rel_err={:e}",
            (l_now - l_initial).norm() / l_initial.norm().max(1.0)
        );
        world.step();
    }
}

//Invariante del submotor: coherencia exacta m_dot == T_vac / (Isp * g0) y estabilidad de sloshing analítico
#[test]
fn invariant_mdot_thrust_coherence_and_analytical_sloshing_stability() {
    //1. Coherencia m_dot vs T_vac / (Isp * g0) en MLE (MR-80B) y DRCS (MR-107U)
    for &u in &[0.15_f64, 0.40, 0.75, 1.0] {
        for &p_inf in &[0.0_f64, 650.0, 5_000.0] {
            let mut prop = vehicles::mars2020_propulsion();
            prop.set_engines_enabled(true);
            prop.set_aux_enabled(true);
            prop.set_throttle_commands(&[u; MR80B_ENGINE_COUNT]);
            prop.commanded_aux = [true; DRCS_THRUSTER_COUNT];

            let dt = 1.0 / 240.0;
            //Abre las válvulas durante 10 pasos para evaluar estado transitorio y estacionario
            for _ in 0..10 {
                let out = prop.step_with_environment(
                    QuatBodyToLocal::identity(),
                    Vec3Body::zero(),
                    p_inf,
                    dt,
                );
                let sum_mle_mdot: f64 = out.main_nozzle_flows.iter().map(|n| n.mass_flow_kg_s).sum();
                let sum_drcs_mdot: f64 = out.aux_nozzle_flows.iter().map(|n| n.mass_flow_kg_s).sum();
                let total_burned: f64 = out.tank_mass_burned_kg.iter().sum();

                let expected_burned = (sum_mle_mdot + sum_drcs_mdot) * dt;
                assert!(
                    (total_burned - expected_burned).abs() < 1e-13,
                    "desajuste masa quemada vs sum(m_dot)*dt"
                );

                //Verifica con g0 terrestre (9.80665), nunca gravedad marciana
                let reconstructed_vac_thrust = sum_mle_mdot * (MR80B_ISP_S * EARTH_G0_M_S2)
                    + sum_drcs_mdot * (RCS_ISP_S * EARTH_G0_M_S2);
                assert!(
                    (reconstructed_vac_thrust - out.total_vac_thrust_n).abs()
                        / out.total_vac_thrust_n.max(1.0)
                        < 1e-12,
                    "incoherencia m_dot vs T_vac/(Isp*g0): rec={reconstructed_vac_thrust}, act={}",
                    out.total_vac_thrust_n
                );
            }
        }
    }

    //2. Estabilidad del integrador analítico de sloshing [f64; 12] bajo excitación severa y microgravedad
    let mut slosh = AbramsonSloshing::new(SloshAxisFrame::YUp);
    let params = AbramsonTankParams::for_spherical_tank(66.0, 0.5, 0.36);
    slosh.apply_lateral_impulse(0, 10.0, -8.0, params.pendulum_length_l1_m);

    for step in 0..10_000 {
        let t = (step as f64) * (1.0 / 240.0);
        //Alterna empuje fuerte con excitación armónica y microgravedad (a_app = 0)
        let a_app = if step < 4_000 {
            Vec3Body::new(4.0 * (3.5 * t).sin(), 6.5, -3.5 * (2.7 * t).cos())
        } else if step < 6_000 {
            Vec3Body::zero()
        } else {
            Vec3Body::new(0.0, 3.72, 0.0)
        };
        let (f, e, max_ang) = slosh.step_single_tank(0, params, a_app, 1.0 / 240.0);
        assert!(f.x().is_finite() && f.y().is_finite() && f.z().is_finite());
        assert!(e.is_finite() && e >= 0.0);
        assert!(max_ang <= SLOSH_MAX_ANGLE_RAD + 1e-15);
    }
}

//Verifica transiciones físicas de fase en AeroEngine (sin reloj) y reporta métricas reales I1/I2/I6/I7
#[test]
fn vv_report_key_metrics_and_physical_phase_transitions() {
    use std::time::Instant;
    use wasm_app::{
        AeroEngine, EDL_PHASE_HEATSHIELD_SEP, EDL_PHASE_PARACHUTE, TEL_EDL_PHASE,
    };

    //1. Métricas reales I1 + determinismo I6 bit-a-bit
    let run_i1 = || {
        let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 2021_0218);
        let pos_init = Vec3Local::new(0.0, 128_220.0 - JEZERO_LANDING_MOLA_ELEV_M, 0.0);
        let gamma_rad = (-16.18_f64).to_radians();
        let vel_init = Vec3Local::new(5_333.6 * gamma_rad.cos(), 5_333.6 * gamma_rad.sin(), 0.0);
        let init_rot = build_trimmed_entry_orientation(pos_init, vel_init, -16.0, 108.0);
        let idx = vehicles::spawn_mars2020_entry_capsule(&mut sim, pos_init, vel_init, init_rot, true);
        let h = sim.aero_bodies[idx].handle;
        sim.target_bank_angle_rad = Some(108.0_f64.to_radians());
        let mut peak_q_dyn = 0.0_f64;
        for _ in 0..(115 * 60) {
            if sim.summary.speed_m_s > 0.0 && sim.summary.speed_m_s < 2_800.0 {
                sim.target_bank_angle_rad = Some(25.0_f64.to_radians());
            }
            sim.step(1.0 / 60.0);
            peak_q_dyn = peak_q_dyn.max(sim.summary.dynamic_pressure_pa);
        }
        (
            sim.summary.peak_g_load,
            peak_q_dyn,
            sim.summary.peak_stagnation_pressure_pa,
            sim.world.bodies[h].translation(),
            *sim.world.bodies[h].rotation(),
        )
    };
    let (peak_g, peak_q_dyn, peak_p_stag, pos_a, rot_a) = run_i1();
    let (_, _, _, pos_b, rot_b) = run_i1();
    let det_pos_delta = (pos_a - pos_b).length();
    let det_rot_delta = ((rot_a.x - rot_b.x).abs())
        .max((rot_a.y - rot_b.y).abs())
        .max((rot_a.z - rot_b.z).abs())
        .max((rot_a.w - rot_b.w).abs());
    assert_eq!(det_pos_delta, 0.0);
    assert_eq!(det_rot_delta, 0.0);

    //2. Benchmark I7 exacto (3 cuerpos aero + paracaídas + viento + Rapier a 240 Hz)
    let mut bench_sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 777);
    bench_sim.set_min_substeps(2);
    let p1 = Vec3Local::new(0.0, 9_500.0, 0.0);
    let v1 = Vec3Local::new(140.0, -220.0, 15.0);
    let r1 = build_trimmed_entry_orientation(p1, v1, -12.0, 15.0);
    vehicles::spawn_mars2020_entry_capsule(&mut bench_sim, p1, v1, r1, true);
    bench_sim.deploy_parachute();
    bench_sim.jettison_secondary_aero();
    vehicles::spawn_mars2020_entry_capsule(
        &mut bench_sim,
        Vec3Local::new(-120.0, 9_850.0, 65.0),
        Vec3Local::new(155.0, -210.0, 10.0),
        r1,
        false,
    );
    for _ in 0..15 {
        bench_sim.step(1.0 / 60.0);
    }
    let t0 = Instant::now();
    for _ in 0..120 {
        bench_sim.step(1.0 / 60.0);
    }
    let i7_ms_per_frame = (t0.elapsed().as_secs_f64() * 1_000.0) / 120.0;
    assert!(i7_ms_per_frame < 2.5);

    //3. Verifica transiciones automáticas físicas en AeroEngine (Entry -> Parachute -> Heatshield Sep)
    let mut engine = AeroEngine::new();
    engine.reset_mars2020_entry(2021_0218);
    let mut saw_chute = false;
    let mut saw_hs_sep = false;
    for _ in 0..(280 * 10) {
        engine.step(0.1);
        let phase = engine.telemetry_slice()[TEL_EDL_PHASE];
        if (phase - EDL_PHASE_PARACHUTE).abs() < 0.1 {
            saw_chute = true;
        }
        if (phase - EDL_PHASE_HEATSHIELD_SEP).abs() < 0.1 {
            saw_hs_sep = true;
            break;
        }
    }
    assert!(saw_chute, "AeroEngine no transitó físicamente a PARACHUTE");
    assert!(saw_hs_sep, "AeroEngine no transitó físicamente a HEATSHIELD_SEP por Mach<0.8 y q<150 Pa");

    eprintln!(
        "VV_METRICS: I1 peak_g={peak_g:.4} g, peak_q_dyn={:.3} kPa, peak_p_stag={:.3} kPa | I6 det_pos_delta={det_pos_delta:.1}, det_rot_delta={det_rot_delta:.1} | I7 avg_frame={i7_ms_per_frame:.4} ms/frame (240 Hz)",
        peak_q_dyn * 1e-3,
        peak_p_stag * 1e-3
    );
}

