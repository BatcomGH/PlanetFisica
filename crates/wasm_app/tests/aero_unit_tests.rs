//Batería unitaria aislada del motor aerodinámico (pruebas A1, A2, A3, A4, A5 y A7 de PLAN.md §8).

use nalgebra::UnitQuaternion;

use physics_core::aero::mesh_soa::AeroMeshSoa;
use physics_core::aero::regimes::rayleigh_pitot_cp_max_exact;
use physics_core::aero::{AeroBodyKinematics, AeroKernelMode, AeroSolver};
use physics_core::atmosphere::dryden::{DrydenParams, DrydenTurbulence};
use physics_core::atmosphere::{
    sample_atmosphere, speed_of_sound_for_planet, AtmosphereSample,
};
use physics_core::config::DEFAULT_INITIAL_WALL_TEMP_K;
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use physics_core::thermal::{
    solve_seb_newton_raphson, sutton_graves_cold_wall_for_planet,
    sutton_graves_hot_wall_for_planet, ThermalSolver,
};
use wasm_app::presets::{
    self, JEZERO_TABLE_MAX_MOLA_M, MARS_CP_J_KG_K, MARS_GAMMA, MARS_SUTTON_GRAVES_K,
};
use wasm_app::vehicles::{
    self, MARS2020_CG_AXIAL_M, MARS2020_CG_RADIAL_TRIM_M, MARS2020_DIAMETER_M,
    MARS2020_ENTRY_MASS_KG, MARS2020_NOSE_RADIUS_M, MARS2020_UHF_FREQ_HZ,
};

fn new_mars_aero_solver() -> AeroSolver {
    AeroSolver::from_planet_with_damping(&presets::mars_jezero(), vehicles::mars2020_pitch_damping())
}

fn new_mars_thermal_solver() -> ThermalSolver {
    ThermalSolver::from_planet(
        &presets::mars_jezero(),
        vehicles::mars2020_pica(),
        MARS2020_NOSE_RADIUS_M,
        MARS2020_ENTRY_MASS_KG,
        120.0,
        MARS2020_UHF_FREQ_HZ,
    )
}

fn synthetic_atmosphere(density_kg_m3: f64, temp_k: f64, knudsen: f64) -> AtmosphereSample {
    let mars = presets::mars_jezero();
    let a = speed_of_sound_for_planet(&mars, temp_k);
    AtmosphereSample {
        altitude_datum_m: 40_000.0,
        temperature_k: temp_k,
        pressure_pa: density_kg_m3 * 191.84 * temp_k,
        density_kg_m3,
        speed_of_sound_m_s: a,
        dynamic_viscosity_pa_s: 1.0e-5,
        mean_free_path_m: knudsen * MARS2020_DIAMETER_M,
        knudsen,
        gravity_m_s2: 3.65,
    }
}

//Prueba A1 (PLAN.md §8): arrastre de esfera geodésica (>200 triángulos) en hipersónico continuo (M=20, Kn->0)
#[test]
fn a1_hypersonic_sphere_drag_converges_to_half_cp_max() {
    let solver = new_mars_aero_solver();
    let sphere = AeroMeshSoa::geodesic_sphere(1.0, 2, Vec3Body::zero(), DEFAULT_INITIAL_WALL_TEMP_K);
    assert!(sphere.panel_count() > 200);

    let atmo = synthetic_atmosphere(0.002, 180.0, 1e-5);
    let speed = 20.0 * atmo.speed_of_sound_m_s;
    let kin = AeroBodyKinematics {
        orientation: QuatBodyToLocal::identity(),
        velocity_cg_local: Vec3Local::new(speed, 0.0, 0.0),
        wind_local: Vec3Local::zero(),
        omega_body: Vec3Body::zero(),
    };

    let out = solver.evaluate(&sphere, &atmo, &kin);
    let drag = -out.force_local.x();
    let cd = drag / (out.dynamic_pressure_pa * sphere.ref_area_m2());

    let cp_max = rayleigh_pitot_cp_max_exact(20.0, MARS_GAMMA);
    let target_cd = 0.5 * cp_max;
    let rel_err_analytical = (cd - target_cd).abs() / target_cd;
    let rel_err_nominal = (cd - 0.92).abs() / 0.92;

    assert!(
        rel_err_analytical <= 0.02,
        "CD={cd:.5} fuera de +-2% respecto a 0.5*Cp_max={target_cd:.5}"
    );
    assert!(
        rel_err_nominal <= 0.02,
        "CD={cd:.5} fuera de 0.92 +- 2%"
    );
}

//Prueba A2 (PLAN.md §8): cono-esfera 70° con CG centrado a alpha=0° y omega=0 -> L=0 y ||tau|| < 1e-12 N*m
#[test]
fn a2_axisymmetric_capsule_zero_aoa_has_zero_lift_and_torque() {
    let solver = new_mars_aero_solver();
    let centered_cg = Vec3Body::new(MARS2020_CG_AXIAL_M, 0.0, 0.0);
    let capsule = vehicles::mars2020_aeroshell(centered_cg, DEFAULT_INITIAL_WALL_TEMP_K);

    let atmo = synthetic_atmosphere(0.001, 175.0, 1e-5);
    let speed = 15.0 * atmo.speed_of_sound_m_s;
    let kin = AeroBodyKinematics {
        orientation: QuatBodyToLocal::identity(),
        velocity_cg_local: Vec3Local::new(speed, 0.0, 0.0),
        wind_local: Vec3Local::zero(),
        omega_body: Vec3Body::zero(),
    };

    let out = solver.evaluate(&capsule, &atmo, &kin);
    let lift_y = out.force_body.y();
    let lift_z = out.force_body.z();
    let lift_mag = (lift_y * lift_y + lift_z * lift_z).sqrt();
    let torque_norm = out.torque_body.norm();

    assert!(lift_mag < 1e-11, "sustentación espuria a alpha=0: L={lift_mag:e} N");
    assert!(
        torque_norm < 1e-12,
        "torque no nulo con CG centrado: ||tau||={torque_norm:e} N*m"
    );
}

//Prueba A3 (PLAN.md §8): ángulo de trimado natural Mars 2020 (alpha_trim ≈ -16°, estable, L/D ≈ 0.24 +- 0.02)
#[test]
fn a3_mars2020_radial_cg_offset_trims_stably_near_minus_16_deg_with_ld_024() {
    let solver = new_mars_aero_solver();
    let trimmed_cg = Vec3Body::new(MARS2020_CG_AXIAL_M, 0.0, MARS2020_CG_RADIAL_TRIM_M);
    let capsule = vehicles::mars2020_aeroshell(trimmed_cg, DEFAULT_INITIAL_WALL_TEMP_K);

    let atmo = synthetic_atmosphere(0.0015, 180.0, 1e-5);
    let speed = 15.0 * atmo.speed_of_sound_m_s;

    let eval_at_alpha = |alpha_deg: f64| -> (f64, f64) {
        let a = alpha_deg.to_radians();
        let (sa, ca) = a.sin_cos();
        //Velocidad del vehículo en el plano de cabeceo X-Z del cuerpo
        let v_body = Vec3Local::new(speed * ca, 0.0, speed * sa);
        let kin = AeroBodyKinematics {
            orientation: QuatBodyToLocal::identity(),
            velocity_cg_local: v_body,
            wind_local: Vec3Local::zero(),
            omega_body: Vec3Body::zero(),
        };
        let out = solver.evaluate(&capsule, &atmo, &kin);
        let fx = out.force_body.x();
        let fz = out.force_body.z();
        let drag = -(fx * ca + fz * sa);
        let lift = fx * sa - fz * ca;
        (out.torque_body.y(), lift / drag)
    };

    //Busca el cruce de tau_y(alpha) = 0 por bisección entre -22° y -10°
    let (tau_low, _) = eval_at_alpha(-22.0);
    let (tau_high, _) = eval_at_alpha(-10.0);
    //Estabilidad estática: d(tau_y)/d(alpha) < 0 -> tau_y(-22°) > 0 y tau_y(-10°) < 0
    assert!(
        tau_low > 0.0 && tau_high < 0.0,
        "pendiente inestable o sin cruce: tau(-22°)={tau_low}, tau(-10°)={tau_high}"
    );

    let mut lo = -22.0_f64;
    let mut hi = -10.0_f64;
    for _ in 0..50 {
        let mid = 0.5 * (lo + hi);
        let (tau_mid, _) = eval_at_alpha(mid);
        if tau_mid > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let alpha_trim_deg = 0.5 * (lo + hi);
    let (tau_trim, ld_trim) = eval_at_alpha(alpha_trim_deg);

    //Verifica derivada restauradora negativa d(tau_y)/d(alpha) < 0 en el punto de equilibrio
    let (tau_minus, _) = eval_at_alpha(alpha_trim_deg - 0.25);
    let (tau_plus, _) = eval_at_alpha(alpha_trim_deg + 0.25);
    assert!(tau_minus > 0.0 && tau_plus < 0.0);
    assert!(tau_trim.abs() < 1e-6);

    assert!(
        (alpha_trim_deg - (-16.0)).abs() <= 1.5,
        "alpha_trim fuera de ~ -16°: {alpha_trim_deg:.3}°"
    );
    assert!(
        (ld_trim - 0.24).abs() <= 0.02,
        "L/D en trim fuera de 0.24 +- 0.02: L/D={ld_trim:.4} en alpha={alpha_trim_deg:.3}°"
    );
}

//Prueba A4 (PLAN.md §8): barrido logarítmico Kn en [1e-4, 1e2] a M=20 continuo, monótono y sin NaN
#[test]
fn a4_knudsen_bridging_sweep_is_continuous_and_monotonic() {
    let solver = new_mars_aero_solver();
    let trimmed_cg = Vec3Body::new(MARS2020_CG_AXIAL_M, 0.0, MARS2020_CG_RADIAL_TRIM_M);
    let capsule = vehicles::mars2020_aeroshell(trimmed_cg, 350.0);

    const SAMPLES: usize = 300;
    let mut cds = Vec::with_capacity(SAMPLES + 1);

    for i in 0..=SAMPLES {
        let log_kn = -4.0 + 6.0 * ((i as f64) / (SAMPLES as f64));
        let kn = 10.0_f64.powf(log_kn);
        let atmo = synthetic_atmosphere(1e-4, 160.0, kn);
        let speed = 20.0 * atmo.speed_of_sound_m_s;
        let kin = AeroBodyKinematics {
            orientation: QuatBodyToLocal::identity(),
            velocity_cg_local: Vec3Local::new(speed, 0.0, 0.0),
            wind_local: Vec3Local::zero(),
            omega_body: Vec3Body::zero(),
        };

        let out = solver.evaluate(&capsule, &atmo, &kin);
        assert!(out.force_local.x().is_finite());
        let drag = -out.force_local.x();
        let cd = drag / (out.dynamic_pressure_pa * capsule.ref_area_m2());
        assert!(cd.is_finite() && cd > 1.0);
        cds.push((kn, cd));
    }

    for w in cds.windows(2) {
        let (kn0, cd0) = w[0];
        let (kn1, cd1) = w[1];
        //Monótona creciente hacia el régimen molecular libre y sin saltos bruscos
        assert!(
            cd1 + 1e-13 >= cd0,
            "no monótona entre Kn={kn0:e} (CD={cd0}) y Kn={kn1:e} (CD={cd1})"
        );
        assert!(
            (cd1 - cd0).abs() < 0.02,
            "salto discontinuo en CD entre Kn={kn0:e} y Kn={kn1:e}: delta={}",
            (cd1 - cd0).abs()
        );
        //Estrictamente creciente dentro del intervalo abierto de transición (0.01 < Kn < 10)
        if kn0 > 0.012 && kn1 < 9.0 {
            assert!(cd1 > cd0, "CD no crece estrictamente en transición: Kn={kn0:e}");
        }
    }
}

//Prueba A5 (PLAN.md §8) + equivalencia Escalar vs SIMD (< 1e-12): invarianza rotacional 3D exacta
#[test]
fn a5_rotational_invariance_and_scalar_vs_simd_exactness() {
    let solver = new_mars_aero_solver();
    let trimmed_cg = Vec3Body::new(MARS2020_CG_AXIAL_M, 0.0, MARS2020_CG_RADIAL_TRIM_M);
    let capsule = vehicles::mars2020_aeroshell(trimmed_cg, 480.0);

    //Régimen de transición en alta atmósfera (Kn = 0.25 -> mezcla continuo, molecular libre, cortante y base drag)
    let atmo = synthetic_atmosphere(2.0e-6, 165.0, 0.25);
    let v_orig = Vec3Local::new(2850.0, -340.0, -760.0);
    let wind_orig = Vec3Local::new(-12.5, 1.8, 6.4);
    let omega_orig = Vec3Body::new(0.15, -0.42, 0.28);

    let kin_orig = AeroBodyKinematics {
        orientation: QuatBodyToLocal::identity(),
        velocity_cg_local: v_orig,
        wind_local: wind_orig,
        omega_body: omega_orig,
    };

    let out_scalar = solver.evaluate_with_mode(&capsule, &atmo, &kin_orig, AeroKernelMode::Scalar);
    let out_simd = solver.evaluate_with_mode(&capsule, &atmo, &kin_orig, AeroKernelMode::Simd);

    let diff_f = (out_scalar.force_local - out_simd.force_local).norm();
    let diff_t = (out_scalar.torque_local - out_simd.torque_local).norm();
    assert!(
        diff_f < 1e-12 && diff_t < 1e-12,
        "divergencia Escalar vs SIMD: dF={diff_f:e}, dTau={diff_t:e}"
    );

    //1. Rotar directamente la malla SoA, v_rel y omega en BODY por un cuaternión arbitrario q
    let q = QuatBodyToLocal(UnitQuaternion::from_euler_angles(0.73, -1.19, 2.04));
    let rotated_mesh = capsule.rotated_in_body(q);
    let kin_mesh_rot = AeroBodyKinematics {
        orientation: QuatBodyToLocal::identity(),
        velocity_cg_local: Vec3Local(q.0.transform_vector(&v_orig.0)),
        wind_local: Vec3Local(q.0.transform_vector(&wind_orig.0)),
        omega_body: Vec3Body(q.0.transform_vector(&omega_orig.0)),
    };

    let out_mesh_rot = solver.evaluate(&rotated_mesh, &atmo, &kin_mesh_rot);
    let expected_f = Vec3Local(q.0.transform_vector(&out_simd.force_local.0));
    let expected_t = Vec3Local(q.0.transform_vector(&out_simd.torque_local.0));

    let err_f_abs = (out_mesh_rot.force_local - expected_f).norm();
    let err_t_abs = (out_mesh_rot.torque_local - expected_t).norm();
    assert!(
        err_f_abs < 1e-12,
        "error de invarianza rotacional en fuerza: {err_f_abs:e} N"
    );
    assert!(
        err_t_abs < 1e-12,
        "error de invarianza rotacional en torque: {err_t_abs:e} N*m"
    );

    //2. Rotar mediante el cuaternión de actitud QuatBodyToLocal del vehículo
    let kin_pose_rot = AeroBodyKinematics {
        orientation: q,
        velocity_cg_local: Vec3Local(q.0.transform_vector(&v_orig.0)),
        wind_local: Vec3Local(q.0.transform_vector(&wind_orig.0)),
        omega_body: omega_orig,
    };
    let out_pose_rot = solver.evaluate(&capsule, &atmo, &kin_pose_rot);
    assert!((out_pose_rot.force_local - expected_f).norm() < 1e-12);
    assert!((out_pose_rot.torque_local - expected_t).norm() < 1e-12);

    //3. Equivalencia Escalar vs SIMD también bajo máxima presión dinámica hipersónica (> 400 kN)
    let peak_atmo = synthetic_atmosphere(0.008, 210.0, 1e-5);
    let peak_s = solver.evaluate_with_mode(&capsule, &peak_atmo, &kin_pose_rot, AeroKernelMode::Scalar);
    let peak_v = solver.evaluate_with_mode(&capsule, &peak_atmo, &kin_pose_rot, AeroKernelMode::Simd);
    assert!((peak_s.force_local - peak_v.force_local).norm() < 1e-12);
    assert!((peak_s.torque_local - peak_v.torque_local).norm() < 1e-12);
}

//Prueba A6 (PLAN.md §8): pico térmico Sutton-Graves (Rn=1.125 m, rho=1e-3 kg/m^3, V=5000 m/s en CO2 -> ~708-709 kW/m^2, error < 0.1%)
#[test]
fn a6_sutton_graves_peak_heat_flux_matches_analytical_within_0_1_percent() {
    let rho = 1.0e-3_f64;
    let r_n = MARS2020_NOSE_RADIUS_M;
    let v = 5_000.0_f64;
    let t_inf = 180.0;
    let t_wall = 220.0;

    let analytical_cold = MARS_SUTTON_GRAVES_K * (rho / r_n).sqrt() * v.powi(3);
    let computed_cold = sutton_graves_cold_wall_for_planet(MARS_SUTTON_GRAVES_K, rho, r_n, v);
    let err_cold = (computed_cold - analytical_cold).abs() / analytical_cold;
    assert!(err_cold < 1e-12);
    //Verifica magnitud SI esperada (~708-709 kW/m^2, nunca en W/cm^2)
    assert!((computed_cold - 708_500.0).abs() < 1_500.0);

    let h0 = MARS_CP_J_KG_K * t_inf + 0.5 * v * v;
    let hw = MARS_CP_J_KG_K * t_wall;
    let analytical_hot = analytical_cold * (1.0 - hw / h0);
    let computed_hot = sutton_graves_hot_wall_for_planet(
        MARS_SUTTON_GRAVES_K,
        MARS_CP_J_KG_K,
        rho,
        r_n,
        v,
        t_inf,
        t_wall,
    );
    assert!((computed_hot - analytical_hot).abs() / analytical_hot < 1e-12);

    //Verifica también a través del solver 3D completo sobre una esfera de radio Rn = 1.125 m (< 0.1% de error)
    let mut sphere = AeroMeshSoa::geodesic_sphere(r_n, 3, Vec3Body::zero(), t_wall);
    let mut thermal = new_mars_thermal_solver();
    let atmo = synthetic_atmosphere(rho, t_inf, 1e-4);
    let kin = AeroBodyKinematics {
        orientation: QuatBodyToLocal::identity(),
        velocity_cg_local: Vec3Local::new(v, 0.0, 0.0),
        wind_local: Vec3Local::zero(),
        omega_body: Vec3Body::zero(),
    };

    let step_out = thermal.step(&mut sphere, &atmo, &kin, 1.0 / 120.0);
    let mesh_rel_err = (step_out.stagnation_conv_flux_w_m2 - analytical_hot).abs() / analytical_hot;
    assert!(
        mesh_rel_err < 0.001,
        "error > 0.1% en flujo de estancamiento 3D: {mesh_rel_err:.6}"
    );
}

//DoD Fase 3 (PLAN.md §5): enfriamiento radiativo en vacío (T_w decae monótonamente hacia T_amb sin oscilar ni volverse negativo)
#[test]
fn radiative_cooling_in_vacuum_decays_monotonically_to_ambient_without_oscillation() {
    let pica = vehicles::mars2020_pica();
    let t_amb = 200.0;

    //Prueba paso fino (1/120 s), medio (0.25 s) y ultra-rígido (15 s, >30x el límite explícito a 2400 K)
    for &dt in &[1.0 / 120.0, 0.25, 15.0] {
        let mut t = 2_400.0;
        for _ in 0..400 {
            let (next_t, m_dot) = solve_seb_newton_raphson(t, t_amb, 0.0, dt, &pica);
            assert!(next_t.is_finite() && next_t > 0.0);
            assert!(next_t >= t_amb, "undershoot bajo T_amb en dt={dt}: {next_t}");
            assert!(next_t <= t, "oscilación creciente en enfriamiento en dt={dt}: {next_t} > {t}");
            if next_t <= pica.pyrolysis_temp_k {
                assert_eq!(m_dot, 0.0);
            }
            t = next_t;
        }
        if dt >= 10.0 {
            assert!((t - t_amb).abs() < 0.5, "no convergió hacia T_amb: T={t}");
        }
    }

    //Verifica también sobre la malla completa Mars 2020 en vacío (rho = 0)
    let mut capsule = vehicles::mars2020_aeroshell(
        Vec3Body::new(MARS2020_CG_AXIAL_M, 0.0, MARS2020_CG_RADIAL_TRIM_M),
        1_950.0,
    );
    let mut thermal = new_mars_thermal_solver();
    let vacuum_atmo = synthetic_atmosphere(0.0, t_amb, 1e12);
    let kin = AeroBodyKinematics {
        orientation: QuatBodyToLocal::identity(),
        velocity_cg_local: Vec3Local::new(5_000.0, 0.0, 0.0),
        wind_local: Vec3Local::zero(),
        omega_body: Vec3Body::zero(),
    };

    let mut prev_max = 1_950.0;
    for _ in 0..120 {
        let out = thermal.step(&mut capsule, &vacuum_atmo, &kin, 0.5);
        assert!(out.max_wall_temp_k <= prev_max && out.max_wall_temp_k >= t_amb);
        assert!(!out.plasma.rf_blackout);
        prev_max = out.max_wall_temp_k;
    }
}

//Verifica acoplamiento completo: calentamiento hipersónico -> pirólisis PICA -> pérdida de masa (>0.5 kg) + blackout RF
#[test]
fn hypersonic_heating_activates_pica_recession_inertia_flag_and_rf_blackout() {
    let mut capsule = vehicles::mars2020_aeroshell(
        Vec3Body::new(MARS2020_CG_AXIAL_M, 0.0, MARS2020_CG_RADIAL_TRIM_M),
        DEFAULT_INITIAL_WALL_TEMP_K,
    );
    let mut thermal = new_mars_thermal_solver();
    let peak_atmo = synthetic_atmosphere(2.5e-3, 185.0, 1e-4);
    let kin = AeroBodyKinematics {
        orientation: QuatBodyToLocal::identity(),
        velocity_cg_local: Vec3Local::new(5_200.0, 0.0, -900.0),
        wind_local: Vec3Local::zero(),
        omega_body: Vec3Body::zero(),
    };

    let mut last_out = None;
    for _ in 0..180 {
        last_out = Some(thermal.step(&mut capsule, &peak_atmo, &kin, 0.1));
    }
    let out = last_out.expect("ejecutado");

    assert!(out.max_wall_temp_k > 1_400.0);
    assert!(out.total_ablated_mass_kg > 0.5);
    assert!(out.needs_inertia_update);
    assert!(out.plasma.rf_blackout);
    assert!(out.plasma.shock_standoff_m > 0.14);

    let max_depth = capsule
        .ablation_depths
        .as_slice()
        .iter()
        .copied()
        .fold(0.0_f64, f64::max);
    assert!(max_depth > 0.0);
}

//Prueba A7 (PLAN.md §8): espectro y autocorrelación temporal del filtro Dryden durante 10,000 pasos a 100 Hz
#[test]
fn a7_dryden_turbulence_statistics_and_autocorrelation() {
    const STEPS: usize = 10_000;
    const DT_S: f64 = 0.01;
    const AIRSPEED_M_S: f64 = 120.0;

    let params = DrydenParams {
        length_scale_u_m: 40.0,
        length_scale_v_m: 40.0,
        length_scale_w_m: 30.0,
        sigma_u_m_s: 3.0,
        sigma_v_m_s: 2.4,
        sigma_w_m_s: 1.8,
    };

    let mut dryden = DrydenTurbulence::new(0x4D41_5253_2020);
    //Calentamiento breve del transitorio inicial
    for _ in 0..500 {
        dryden.step(AIRSPEED_M_S, DT_S, params);
    }

    let mut us = Vec::with_capacity(STEPS);
    let mut vs = Vec::with_capacity(STEPS);
    let mut ws = Vec::with_capacity(STEPS);

    for _ in 0..STEPS {
        let g = dryden.step(AIRSPEED_M_S, DT_S, params);
        assert!(g.x().is_finite() && g.y().is_finite() && g.z().is_finite());
        us.push(g.x());
        ws.push(g.y());
        vs.push(g.z());
    }

    let check_axis = |samples: &[f64], sigma_target: f64, label: &str| {
        let n = samples.len() as f64;
        let mean = samples.iter().sum::<f64>() / n;
        let var = samples.iter().map(|&x| (x - mean) * (x - mean)).sum::<f64>() / n;
        let target_var = sigma_target * sigma_target;

        //Autocorrelación en lag 1 y lag 5
        let mut cov1 = 0.0;
        let mut cov5 = 0.0;
        for i in 0..(samples.len() - 1) {
            cov1 += (samples[i] - mean) * (samples[i + 1] - mean);
        }
        for i in 0..(samples.len() - 5) {
            cov5 += (samples[i] - mean) * (samples[i + 5] - mean);
        }
        let acf1 = cov1 / ((samples.len() - 1) as f64 * var);
        let acf5 = cov5 / ((samples.len() - 5) as f64 * var);

        assert!(
            mean.abs() < 0.35 * sigma_target,
            "media fuera de rango en eje {label}: {mean}"
        );
        let rel_var_err = (var - target_var).abs() / target_var;
        assert!(
            rel_var_err < 0.20,
            "varianza alejada de sigma^2 en eje {label}: var={var}, target={target_var}"
        );
        assert!(acf1 > 0.85, "autocorrelación lag-1 demasiado baja en eje {label}: {acf1}");
        assert!(acf5 > 0.50, "autocorrelación lag-5 demasiado baja en eje {label}: {acf5}");
    };

    check_axis(&us, params.sigma_u_m_s, "u_g");
    check_axis(&vs, params.sigma_v_m_s, "v_g");
    check_axis(&ws, params.sigma_w_m_s, "w_g");
}

//Verificación de continuidad C0 exacta en la unión Jezero (+2,000 m MOLA) -> modelo analítico superior
#[test]
fn atmosphere_junction_at_2km_mola_is_c0_continuous() {
    let mars = presets::mars_jezero();
    let below = sample_atmosphere(&mars, JEZERO_TABLE_MAX_MOLA_M - 1e-4, MARS2020_DIAMETER_M);
    let exact = sample_atmosphere(&mars, JEZERO_TABLE_MAX_MOLA_M, MARS2020_DIAMETER_M);
    let above = sample_atmosphere(&mars, JEZERO_TABLE_MAX_MOLA_M + 1e-4, MARS2020_DIAMETER_M);

    assert!((below.temperature_k - exact.temperature_k).abs() < 1e-5);
    assert!((above.temperature_k - exact.temperature_k).abs() < 1e-5);
    assert!((below.pressure_pa - exact.pressure_pa).abs() < 1e-3);
    assert!((above.pressure_pa - exact.pressure_pa).abs() < 1e-3);
    assert!((below.density_kg_m3 - exact.density_kg_m3).abs() < 1e-7);
    assert!((above.density_kg_m3 - exact.density_kg_m3).abs() < 1e-7);
}
