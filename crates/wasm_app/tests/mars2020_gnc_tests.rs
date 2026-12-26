//Batería integral de validación de la computadora de vuelo autónoma Mars 2020 sobre el bus binario #[repr(C)].

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use fsw_missions::frames::{
    QuatBodyToLocal as FswQuat, Vec3Body as FswVec3Body, Vec3Local as FswVec3Local,
};
use fsw_missions::mars2020::entry_guidance::{
    range_trigger_distance_m, should_trigger_parachute, EntryGuidanceController,
};
use fsw_missions::mars2020::navigation::NavigationFilter;
use fsw_missions::mars2020::powered_descent::MleControlAllocator;
use fsw_missions::mars2020::{
    compute_mars2020_ei_initial_state, CommandBus, EdlState, Mars2020Gnc, SensorBus,
    MARS2020_EI_FPA_DEG, MARS2020_EI_GROUND_RANGE_M,
};
use physics_core::gnc::bus::{
    CONTACT_TETHERS_EXTENDED, PYRO_CH_JETTISON_AERO, PYRO_CH_SEPARATE_STAGE,
    RADAR_BEAM_COS_20,
};
use physics_core::gnc::{PlantSensorInput, SensorSuiteConfig, SensorSynthesizer};
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use wasm_app::presets::{self, MARS_G0_M_S2};
use wasm_app::vehicles::{
    self, build_mars2020_rom_from_dem, spawn_mars2020_autonomous_edl, MR80B_MAX_THRUST_N,
};

struct ThreadCountingAlloc;

thread_local! {
    static TRACK_ALLOCS: Cell<bool> = const { Cell::new(false) };
    static THREAD_ALLOC_COUNT: Cell<usize> = const { Cell::new(0) };
    static THREAD_ALLOC_BYTES: Cell<usize> = const { Cell::new(0) };
}

unsafe impl GlobalAlloc for ThreadCountingAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        TRACK_ALLOCS.with(|active| {
            if active.get() {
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

//Verifica propagación IMU, fusión de 6 haces radar TDS (20 Hz) y eliminación de deriva >1.5 km por LVS TRN (< 40 m)
#[test]
fn gnc_navigation_imu_tds_and_trn_eliminates_inertial_drift() {
    let true_init_pos = Vec3Local::new(180.0, 3_800.0, -95.0);
    let true_vel = Vec3Local::new(18.0, -72.0, -6.0);
    let true_rot = QuatBodyToLocal::identity();

    //Inyecta error inercial horizontal acumulado de ~1,650 m y vertical de 120 m antes de bloquear TDS/LVS
    let drifted_pos = FswVec3Local::new(
        true_init_pos.x() + 1_400.0,
        true_init_pos.y() + 120.0,
        true_init_pos.z() - 870.0,
    );
    let mut nav = NavigationFilter::mars2020(
        drifted_pos,
        FswVec3Local::new(true_vel.x() + 3.0, true_vel.y() - 4.0, true_vel.z() + 2.0),
        FswQuat::identity(),
    );
    nav.set_skycrane_frame_active();

    let mut synth =
        SensorSynthesizer::new(2020_01 ^ 0x5E45_0202_2020_u64, SensorSuiteConfig::standard(1.0));

    let dt = 1.0 / 120.0;
    let mut sim_t = 0.0_f64;
    let mut pos = true_init_pos;
    let tanks_kg = [133.3, 133.3, 133.4, 0.0, 0.0, 0.0, 0.0, 0.0];
    let tanks_pa = [2.80e6, 2.80e6, 2.80e6, 0.0, 0.0, 0.0, 0.0, 0.0];

    //Antes de soltar el escudo térmico, ni TDS ni LVS pueden entregar lecturas
    for _ in 0..120 {
        sim_t += dt;
        pos = pos + true_vel.scale(dt);
        let s = synth.sample(&PlantSensorInput {
            sim_time_s: sim_t,
            dt_s: dt,
            true_pos_local: pos,
            true_vel_local: true_vel,
            true_non_grav_accel_body: Vec3Body::new(0.0, MARS_G0_M_S2, 0.0),
            true_omega_body: Vec3Body::zero(),
            sensor_frame_rot: true_rot,
            true_alt_agl_m: pos.y(),
            ambient_pressure_pa: 610.0,
            tank_fuel_kg: tanks_kg,
            tank_pressure_pa: tanks_pa,
            secondary_aero_detached: false,
            pyro_fired_mask: 0,
            contact_sensor_mask: 0,
        });
        assert_eq!(s.radar_valid_mask, 0);
        assert_eq!(s.optical_valid, 0);
        nav.update(&s);
    }
    assert!(!nav.tds_locked && !nav.trn_locked);
    let pre_err = (nav.est_pos_local.x() - pos.x()).hypot(nav.est_pos_local.z() - pos.z());
    assert!(pre_err > 1_200.0, "deriva inicial debería persistir sin TRN: {pre_err:.1} m");

    //Tras eyección del escudo térmico bajo 4,200 m AGL, TDS (20 Hz) y LVS bloquean y colapsan el error
    for _ in 0..360 {
        sim_t += dt;
        pos = pos + true_vel.scale(dt);
        let s = synth.sample(&PlantSensorInput {
            sim_time_s: sim_t,
            dt_s: dt,
            true_pos_local: pos,
            true_vel_local: true_vel,
            true_non_grav_accel_body: Vec3Body::new(0.0, MARS_G0_M_S2, 0.0),
            true_omega_body: Vec3Body::zero(),
            sensor_frame_rot: true_rot,
            true_alt_agl_m: pos.y(),
            ambient_pressure_pa: 640.0,
            tank_fuel_kg: tanks_kg,
            tank_pressure_pa: tanks_pa,
            secondary_aero_detached: true,
            pyro_fired_mask: PYRO_CH_JETTISON_AERO,
            contact_sensor_mask: 0,
        });
        nav.update(&s);
    }

    assert!(nav.tds_locked && nav.tds_update_count >= 40);
    assert!(nav.trn_locked && nav.trn_update_count >= 3);

    let post_horiz_err = (nav.est_pos_local.x() - pos.x()).hypot(nav.est_pos_local.z() - pos.z());
    let post_alt_err = (nav.est_alt_agl_m - pos.y()).abs();
    let post_vel_err = (FswVec3Local::new(true_vel.x(), true_vel.y(), true_vel.z()) - nav.est_vel_local).norm();
    assert!(
        post_horiz_err < 40.0,
        "TRN LVS no redujo el error horizontal bajo 40 m: {post_horiz_err:.2} m"
    );
    assert!(
        post_alt_err < 3.5,
        "radar TDS no convergió altitud AGL: err={post_alt_err:.2} m"
    );
    assert!(
        post_vel_err < 0.6,
        "radar TDS no convergió velocidad Doppler: err={post_vel_err:.3} m/s"
    );
}

//Verifica que TRN Hazard Map + Safe Target Selection esquiva zonas de pendiente > 15° respetando presupuesto
#[test]
fn gnc_trn_safe_target_selection_avoids_steep_hazards_and_respects_fuel() {
    let dem = presets::jezero_terrain_dem();
    let mut map = build_mars2020_rom_from_dem(Some(&dem)).hazard_map;
    //Coloca un escarpe peligroso (pendiente > 15°) centrado justo en el blanco nominal (0, 0)
    map.mark_hazard_circle(0.0, 0.0, 210.0, 1.0);

    let sel = map.select_safe_target(0.0, 0.0, 0.0, 0.0, 2_500.0, [0.0, 0.0], 400.0, 2_495.0);
    assert!(sel.valid);
    assert!(
        sel.hazard_score < 0.35,
        "STS seleccionó una celda peligrosa: hazard={:.3}",
        sel.hazard_score
    );
    let dist_from_hazard = sel.target_x_m.hypot(sel.target_z_m);
    assert!(
        dist_from_hazard >= 200.0 && dist_from_hazard <= 600.0,
        "STS no desvió fuera del radio de peligro de 210 m: r={dist_from_hazard:.1} m"
    );
    assert!(sel.estimated_divert_fuel_kg > 150.0 && sel.estimated_divert_fuel_kg < 340.0);
}

//Verifica modulación de alabeo Apollo Final-Phase, Bank Reversals y curva Range Trigger
#[test]
fn gnc_entry_bank_modulation_bank_reversals_and_range_trigger() {
    let (pos_ei, vel_ei, _) =
        compute_mars2020_ei_initial_state(MARS2020_EI_GROUND_RANGE_M, MARS2020_EI_FPA_DEG);
    let mut ctrl = EntryGuidanceController::mars2020();

    //1. Si el objetivo está más lejos (rango corto -> requiere sustentación arriba), |sigma| disminuye
    let bank_long = ctrl.step_guidance(
        pos_ei,
        vel_ei,
        FswVec3Local::new(140_000.0, 0.0, 0.0),
        3_350.0,
        0.3,
    );
    //2. Si el objetivo está mucho más cerca (sobra energía -> sustentación abajo), |sigma| aumenta
    let mut ctrl_short = EntryGuidanceController::mars2020();
    let bank_short = ctrl_short.step_guidance(
        pos_ei,
        vel_ei,
        FswVec3Local::new(-140_000.0, 0.0, 0.0),
        3_350.0,
        0.3,
    );
    assert!(
        bank_long.abs() < bank_short.abs(),
        "modulación de alabeo invertida: |sigma_long|={:.1}°, |sigma_short|={:.1}°",
        bank_long.to_degrees().abs(),
        bank_short.to_degrees().abs()
    );

    //3. Bank Reversal: si el desvío lateral supera la banda muerta hacia la derecha, invierte signo
    let mut ctrl_rev = EntryGuidanceController::mars2020();
    ctrl_rev.bank_sign = 1.0;
    let vel_right = FswVec3Local::new(vel_ei.x() * 0.96, vel_ei.y(), vel_ei.z() + 750.0);
    let bank_after = ctrl_rev.step_guidance(
        pos_ei,
        vel_right,
        FswVec3Local::new(-80_000.0, 0.0, 0.0),
        3_350.0,
        0.3,
    );
    assert_eq!(ctrl_rev.reversal_count, 1);
    assert!(
        ctrl_rev.bank_sign < 0.0 && bank_after < -0.05,
        "el bank reversal no invirtió el signo hacia la izquierda: sign={}, bank={bank_after}",
        ctrl_rev.bank_sign
    );

    //4. Range Trigger nominal (V=420 m/s -> ~7.1 km con viento en contra en Jezero) y envolvente segura
    let r_420 = range_trigger_distance_m(420.0);
    assert!((r_420 - 7_090.0).abs() <= 1_000.0, "R_trigger(420) fuera de banda: {r_420:.1} m");
    assert!(!should_trigger_parachute(6_000.0, 560.0, 2.4, 600.0, 13_000.0));
    assert!(!should_trigger_parachute(6_000.0, 420.0, 1.8, 950.0, 12_000.0));
    assert!(should_trigger_parachute(6_800.0, 420.0, 1.8, 520.0, 11_500.0));
    assert!(should_trigger_parachute(25_000.0, 350.0, 1.5, 450.0, 11_000.0));
}

//Verifica exactitud de la pseudoinversa B+ precalculada para 8 MLE (0xFF) y 4 MLE (0x55)
#[test]
fn gnc_mle_control_allocation_pinv_8_and_4_engines() {
    let alloc = MleControlAllocator::mars2020();
    let f_cmd = 12_000.0;
    let tau_cmd = FswVec3Body::new(650.0, 0.0, -480.0);

    //Modo 8 MLE: reconstrucción exacta B * T == [F_cmd, tau_x, tau_z]
    let (thr8, t8) = alloc.allocate_throttles(f_cmd, tau_cmd, MR80B_MAX_THRUST_N, false);
    let t8_vec = nalgebra::SVector::<f64, 8>::from_row_slice(&t8);
    let w8 = alloc.b_matrix() * t8_vec;
    assert!((w8[0] - f_cmd).abs() < 1e-9);
    assert!((w8[1] - tau_cmd.x()).abs() < 1e-9);
    assert!((w8[2] - tau_cmd.z()).abs() < 1e-9);
    assert!(thr8.iter().all(|&u| u > 0.12 && u <= 1.0));

    //Modo 4 MLE (0x55): motores impares en 0.0 y reconstrucción exacta con los 4 motores simétricos
    let f_cmd4 = 8_200.0;
    let tau_cmd4 = FswVec3Body::new(-320.0, 0.0, 290.0);
    let (thr4, t4) = alloc.allocate_throttles(f_cmd4, tau_cmd4, MR80B_MAX_THRUST_N, true);
    for idx in [1, 3, 5, 7] {
        assert_eq!(thr4[idx], 0.0);
        assert_eq!(t4[idx], 0.0);
    }
    let t4_vec = nalgebra::SVector::<f64, 8>::from_row_slice(&t4);
    let w4 = alloc.b_matrix() * t4_vec;
    assert!((w4[0] - f_cmd4).abs() < 1e-9);
    assert!((w4[1] - tau_cmd4.x()).abs() < 1e-9);
    assert!((w4[2] - tau_cmd4.z()).abs() < 1e-9);
}

//Verifica estrictamente 0 bytes asignados en heap en Mars2020Fsw::step_fsw a través de todas las fases
#[test]
fn gnc_zero_heap_allocations_in_step_fsw() {
    let dem = presets::jezero_terrain_dem();
    let rom = build_mars2020_rom_from_dem(Some(&dem));
    let (pos_ei, vel_ei, rot_ei) =
        compute_mars2020_ei_initial_state(MARS2020_EI_GROUND_RANGE_M, MARS2020_EI_FPA_DEG);
    let mut gnc = Mars2020Gnc::new_at_ei(pos_ei, vel_ei, rot_ei, rom);
    let mut cmd = CommandBus::idle();

    let dt = 1.0 / 64.0;
    let mut sim_t = 0.0_f64;
    let mut sensor = SensorBus::zeroed();
    sensor.imu_accel_body = [-12.0, 0.1, -1.5];
    sensor.imu_gyro_body = [0.05, -0.02, 0.03];
    sensor.baro_pressure = 610.0;
    sensor.tank_fuel_kg[0] = 133.3;
    sensor.tank_fuel_kg[1] = 133.3;
    sensor.tank_fuel_kg[2] = 133.4;
    sensor.tank_pressure_pa[0] = 2.80e6;
    sensor.tank_pressure_pa[1] = 2.80e6;
    sensor.tank_pressure_pa[2] = 2.80e6;

    THREAD_ALLOC_COUNT.with(|c| c.set(0));
    THREAD_ALLOC_BYTES.with(|b| b.set(0));
    TRACK_ALLOCS.with(|f| f.set(true));

    //Ejecuta Entry Guidance (predictor 2D), TRN (escaneo 33x33), PDG E-Guidance (B+) y Skycrane
    for _ in 0..120 {
        sim_t += dt;
        sensor.sim_time = sim_t;
        gnc.step_fsw(&sensor, &mut cmd);
    }
    gnc.state = EdlState::RadarAndTrn;
    sensor.pyro_fired_mask = PYRO_CH_JETTISON_AERO;
    sensor.radar_valid_mask = 0x3F;
    sensor.radar_beams_range = [
        2_400.0,
        2_400.0 / RADAR_BEAM_COS_20,
        2_400.0 / RADAR_BEAM_COS_20,
        2_400.0 / RADAR_BEAM_COS_20,
        2_400.0 / RADAR_BEAM_COS_20,
        2_648.0,
    ];
    sensor.radar_beams_vel = [75.0, 74.6, 66.4, 68.8, 72.2, 70.1];
    sensor.optical_valid = 1;
    sensor.optical_pos_local = [120.0, 2_400.0, -80.0];
    for _ in 0..30 {
        sim_t += dt;
        sensor.sim_time = sim_t;
        gnc.step_fsw(&sensor, &mut cmd);
    }
    gnc.state = EdlState::PoweredApproach;
    sensor.pyro_fired_mask |= PYRO_CH_SEPARATE_STAGE;
    sensor.radar_beams_range = [
        1_200.0,
        1_200.0 / RADAR_BEAM_COS_20,
        1_200.0 / RADAR_BEAM_COS_20,
        1_200.0 / RADAR_BEAM_COS_20,
        1_200.0 / RADAR_BEAM_COS_20,
        1_324.0,
    ];
    for _ in 0..60 {
        sim_t += dt;
        sensor.sim_time = sim_t;
        gnc.step_fsw(&sensor, &mut cmd);
    }
    gnc.state = EdlState::SkycraneManeuver;
    sensor.contact_sensor_mask = CONTACT_TETHERS_EXTENDED;
    sensor.radar_beams_range = [12.0, 12.77, 12.77, 12.77, 12.77, 13.24];
    for _ in 0..60 {
        sim_t += dt;
        sensor.sim_time = sim_t;
        gnc.step_fsw(&sensor, &mut cmd);
    }

    TRACK_ALLOCS.with(|f| f.set(false));
    assert_eq!(THREAD_ALLOC_COUNT.with(|c| c.get()), 0);
    assert_eq!(THREAD_ALLOC_BYTES.with(|b| b.get()), 0);
}

//Prueba integral de extremo a extremo desde Entry Interface (~630 km) hasta Touchdown y Flyaway en Jezero
#[test]
fn mars2020_full_autonomous_edl_from_ei_630km_to_jezero_touchdown_and_flyaway() {
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 2021_0218);
    let mut dem = presets::jezero_terrain_dem();
    dem.extent_x_m = 12_000.0;
    dem.extent_z_m = 12_000.0;
    dem.grid_subdivs = 128;
    sim.attach_terrain(dem);

    let (_, mut gnc) =
        spawn_mars2020_autonomous_edl(&mut sim, 2021_0218, [1_200.0, -650.0], 1.0);

    let mut visited_mask: u16 = 0;
    let mut last_state_id: u8 = 0;
    let mut peak_g = 0.0_f64;
    let mut peak_wall_k = 0.0_f64;
    let mut flyaway_time_s = 0.0_f64;
    let mut rover_pos_at_td = Vec3Local::zero();
    let mut sc_pos_at_td = Vec3Local::zero();
    let mut peak_sc_climb_m = 0.0_f64;

    let dt_frame = 1.0 / 60.0;
    for _ in 0..(520 * 60) {
        sim.step_with_fsw(dt_frame, &mut gnc);

        let st = gnc.state;
        let st_id = st.as_u8();
        assert!(
            st_id >= last_state_id,
            "transición de estado regresiva prohibida: {} -> {}",
            last_state_id,
            st_id
        );
        if st_id != last_state_id {
            eprintln!(
                "[t={:6.2}s] STATE {:?} -> {:?} | altAGL={:8.1}m | V={:7.1}m/s | M={:5.2} | q={:6.1}Pa | R={:8.1}m | fuel={:5.1}kg",
                sim.summary.sim_time_s,
                last_state_id,
                st,
                sim.summary.altitude_agl_m,
                sim.summary.speed_m_s,
                sim.summary.mach,
                sim.summary.dynamic_pressure_pa,
                gnc.telemetry.range_to_target_m,
                sim.summary.fuel_remaining_kg,
            );
            if st == EdlState::TouchdownAndFlyaway {
                if let (Some(r), Some(sc_h)) = (&sim.surface_vehicle, sim.powered_handle) {
                    rover_pos_at_td = Vec3Local::from_glam(sim.world.bodies[r.chassis_handle].translation());
                    sc_pos_at_td = Vec3Local::from_glam(sim.world.bodies[sc_h].translation());
                }
            }
            last_state_id = st_id;
        }
        visited_mask |= 1u16 << st_id;

        if sim.summary.sensed_g_load > peak_g {
            peak_g = sim.summary.sensed_g_load;
        }
        if sim.summary.max_wall_temp_k > peak_wall_k {
            peak_wall_k = sim.summary.max_wall_temp_k;
        }

        if st == EdlState::TouchdownAndFlyaway {
            if let Some(sc_h) = sim.powered_handle {
                let sc_now = Vec3Local::from_glam(sim.world.bodies[sc_h].translation());
                peak_sc_climb_m = peak_sc_climb_m.max(sc_now.y() - sc_pos_at_td.y());
            }
            flyaway_time_s += dt_frame;
            if flyaway_time_s >= 15.0 {
                break;
            }
        }
    }

    let expected_all_11 = (1u16 << 11) - 1;
    assert_eq!(
        visited_mask, expected_all_11,
        "no se completaron los 11 estados EDL autónomos: visited_mask={visited_mask:#013b}, último={last_state_id}"
    );

    assert!(gnc.cbms_commanded && gnc.ebms_commanded && gnc.parachute_commanded);
    assert!(gnc.heatshield_commanded && gnc.backshell_sep_commanded && gnc.bridles_commanded);
    assert!(gnc.flyaway_cut_commanded);
    assert!(gnc.nav.tds_locked && gnc.nav.trn_locked);

    assert!(
        peak_g > 5.0 && peak_g < 22.0,
        "pico de desaceleración fuera de envolvente Mars 2020: {peak_g:.2} g"
    );
    assert!(
        peak_wall_k > 1_100.0,
        "calentamiento PICA insuficiente durante reingreso: {peak_wall_k:.1} K"
    );
    assert!(
        sim.summary.peak_parachute_tension_n > 20_000.0
            && sim.summary.peak_parachute_tension_n < 222_000.0,
        "carga pico del paracaídas fuera de rango seguro: {:.1} N",
        sim.summary.peak_parachute_tension_n
    );

    let rover = sim.surface_vehicle.as_ref().expect("rover desplegado en el terreno");
    let rov_pos = Vec3Local::from_glam(sim.world.bodies[rover.chassis_handle].translation());
    let rov_vel = Vec3Local::from_glam(sim.world.bodies[rover.chassis_handle].linvel());
    let rov_tilt_deg = rover.chassis_up_tilt_deg(&sim.world);
    let target_err_m = (rov_pos.x() - gnc.pdg.target_xz[0]).hypot(rov_pos.z() - gnc.pdg.target_xz[1]);
    let jezero_err_m = rov_pos.x().hypot(rov_pos.z());

    eprintln!(
        "TOUCHDOWN FINAL: rov=({:.1}, {:.2}, {:.1}) | target=({:.1}, {:.1}) | err_trn={:.2}m | err_jezero={:.1}m | tilt={:.2}° | peak_g={:.2}g | peak_T={:.0}K | peak_para={:.1}kN | rcs_fuel={:.2}kg | sc_fuel_rem={:.2}kg",
        rov_pos.x(),
        rov_pos.y(),
        rov_pos.z(),
        gnc.pdg.target_xz[0],
        gnc.pdg.target_xz[1],
        target_err_m,
        jezero_err_m,
        rov_tilt_deg,
        peak_g,
        peak_wall_k,
        sim.summary.peak_parachute_tension_n * 1e-3,
        sim.rcs.propellant_used_kg,
        sim.summary.fuel_remaining_kg,
    );

    assert!(
        rov_tilt_deg < 12.0,
        "el rover quedó inclinado excesivamente tras el aterrizaje: {rov_tilt_deg:.2}°"
    );
    assert!(
        rov_vel.norm() < 0.35,
        "el rover no quedó en reposo estable tras el corte: v={:.3} m/s",
        rov_vel.norm()
    );
    assert!(
        target_err_m < 20.0,
        "desvío respecto al blanco seguro TRN excesivo: {target_err_m:.2} m"
    );

    let sc_h = sim.powered_handle.expect("skycrane presente");
    let sc_final = Vec3Local::from_glam(sim.world.bodies[sc_h].translation());
    let sc_horiz_sep = (sc_final.x() - rover_pos_at_td.x()).hypot(sc_final.z() - rover_pos_at_td.z());
    assert!(
        sc_horiz_sep > 120.0 && peak_sc_climb_m > 15.0,
        "flyaway insuficiente del Skycrane: sep_h={sc_horiz_sep:.1} m, peak_climb={peak_sc_climb_m:.1} m"
    );
    assert_eq!(sim.summary.tether_tension_n, 0.0);
}

//Verifica determinismo bit-a-bit de la misión autónoma Mars 2020 con ruido de sensores IMU/TDS/LVS
#[test]
fn mars2020_autonomous_gnc_is_bit_deterministic() {
    let run_once = |seed: u64| {
        let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), seed);
        sim.attach_terrain(presets::jezero_terrain_dem());
        let (_, mut gnc) =
            spawn_mars2020_autonomous_edl(&mut sim, seed, [800.0, -450.0], 1.0);
        for _ in 0..(60 * 60) {
            sim.step_with_fsw(1.0 / 60.0, &mut gnc);
        }
        let h = sim.aero_bodies[sim.primary_index.unwrap()].handle;
        let p = sim.world.bodies[h].translation();
        let q = *sim.world.bodies[h].rotation();
        let v = sim.world.bodies[h].linvel();
        (p, q, v, gnc.state, gnc.entry.commanded_bank_rad, sim.rcs.propellant_used_kg)
    };

    let a = run_once(0x2020_0218);
    let b = run_once(0x2020_0218);
    assert_eq!(a.0.x.to_bits(), b.0.x.to_bits());
    assert_eq!(a.0.y.to_bits(), b.0.y.to_bits());
    assert_eq!(a.0.z.to_bits(), b.0.z.to_bits());
    assert_eq!(a.1.x.to_bits(), b.1.x.to_bits());
    assert_eq!(a.1.y.to_bits(), b.1.y.to_bits());
    assert_eq!(a.1.z.to_bits(), b.1.z.to_bits());
    assert_eq!(a.1.w.to_bits(), b.1.w.to_bits());
    assert_eq!(a.2.x.to_bits(), b.2.x.to_bits());
    assert_eq!(a.2.y.to_bits(), b.2.y.to_bits());
    assert_eq!(a.2.z.to_bits(), b.2.z.to_bits());
    assert_eq!(a.3, b.3);
    assert_eq!(a.4.to_bits(), b.4.to_bits());
    assert_eq!(a.5.to_bits(), b.5.to_bits());
}
