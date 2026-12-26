//Batería de pruebas de generalización G4 (cruzada de planeta), G5 (controlador PD externo Zero-Copy) y G7 (aislamiento ciego).

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::fs;
use std::mem::{align_of, offset_of, size_of};
use std::path::{Path, PathBuf};

use fsw_missions::frames::{QuatBodyToLocal as FswQuat, Vec3Local as FswVec3Local};
use fsw_missions::{EdlState, FswRom, Mars2020Fsw};
use physics_core::gnc::bus::{
    CommandBus, SensorBus, StepStatus, CB_F64_ENGINE_THROTTLE_0, COMMAND_BUS_BYTE_LEN,
    COMMAND_BUS_F64_LEN, COMMAND_BUS_U32_BYTE_OFFSET, COMMAND_BUS_U32_LEN, RADAR_BEAM_SIN_20,
    SB_F64_IMU_GYRO_X, SB_F64_IMU_GYRO_Z, SB_F64_RADAR_RANGE_0, SB_F64_RADAR_VEL_0,
    SB_F64_SIM_TIME, SB_F64_TANK_FUEL_0, SB_F64_TANK_PRESSURE_0, SB_U32_RADAR_VALID_MASK,
    SENSOR_BUS_BYTE_LEN, SENSOR_BUS_F64_LEN, SENSOR_BUS_U32_BYTE_OFFSET, SENSOR_BUS_U32_LEN,
};
use physics_core::gnc::{body_x_to_y_mount_quat, SensorSuiteConfig};
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use physics_core::physics::ContactForceSample;
use physics_core::terrain::TerrainDem;
use wasm_app::vehicles::{
    self, MR80B_CANT_ANGLE_DEG, MR80B_MAX_THRUST_N, MR80B_MIN_ACTIVE_THRUST_N, ROVER_TOTAL_MASS_KG,
    SKYCRANE_DRY_MASS_KG,
};
use wasm_app::{
    presets, AeroEngine, BuiltinFsw, FswExecutionMode, FSW_MODE_EXTERNAL_JS, TEL_ALTITUDE_AGL_M,
    TEL_TILT_DEG, TEL_VERT_SPEED_M_S,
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
fn g4_contract_sensor_bus_command_bus_and_step_status_abi_layout() {
    assert_eq!(size_of::<SensorBus>(), 328);
    assert_eq!(align_of::<SensorBus>(), 8);
    assert_eq!(offset_of!(SensorBus, sim_time), 0);
    assert_eq!(offset_of!(SensorBus, imu_accel_body), 8);
    assert_eq!(offset_of!(SensorBus, imu_gyro_body), 32);
    assert_eq!(offset_of!(SensorBus, radar_beams_range), 56);
    assert_eq!(offset_of!(SensorBus, radar_beams_vel), 104);
    assert_eq!(offset_of!(SensorBus, optical_pos_local), 152);
    assert_eq!(offset_of!(SensorBus, baro_pressure), 176);
    assert_eq!(offset_of!(SensorBus, tank_fuel_kg), 184);
    assert_eq!(offset_of!(SensorBus, tank_pressure_pa), 248);
    assert_eq!(offset_of!(SensorBus, radar_valid_mask), 312);
    assert_eq!(offset_of!(SensorBus, optical_valid), 316);
    assert_eq!(offset_of!(SensorBus, pyro_fired_mask), 320);
    assert_eq!(offset_of!(SensorBus, contact_sensor_mask), 324);

    assert_eq!(size_of::<CommandBus>(), 456);
    assert_eq!(align_of::<CommandBus>(), 8);
    assert_eq!(offset_of!(CommandBus, engine_throttle), 0);
    assert_eq!(offset_of!(CommandBus, engine_gimbal_rad), 128);
    assert_eq!(offset_of!(CommandBus, aero_surface_rad), 384);
    assert_eq!(offset_of!(CommandBus, rcs_pulse_mask), 448);
    assert_eq!(offset_of!(CommandBus, pyro_command_mask), 452);

    assert_eq!(size_of::<StepStatus>(), 4);
    assert_eq!(StepStatus::CompletedFrame as u32, 0);
    assert_eq!(StepStatus::NeedsFswTick as u32, 1);

    let mut engine = AeroEngine::new();
    assert_eq!((engine.sensor_bus_ptr() as usize) % 64, 0);
    assert_eq!((engine.command_bus_ptr() as usize) % 64, 0);
    assert_eq!(engine.sensor_bus_byte_len(), SENSOR_BUS_BYTE_LEN);
    assert_eq!(engine.sensor_bus_f64_len(), SENSOR_BUS_F64_LEN);
    assert_eq!(engine.sensor_bus_u32_byte_offset(), SENSOR_BUS_U32_BYTE_OFFSET);
    assert_eq!(engine.sensor_bus_u32_len(), SENSOR_BUS_U32_LEN);
    assert_eq!(engine.command_bus_byte_len(), COMMAND_BUS_BYTE_LEN);
    assert_eq!(engine.command_bus_f64_len(), COMMAND_BUS_F64_LEN);
    assert_eq!(engine.command_bus_u32_byte_offset(), COMMAND_BUS_U32_BYTE_OFFSET);
    assert_eq!(engine.command_bus_u32_len(), COMMAND_BUS_U32_LEN);
}

//Prueba G4 (parte Luna): Mars2020Fsw sin cambios en moon_vacuum nunca detecta atmósfera, no abre paracaídas y choca
#[test]
fn g4_mars2020_fsw_unchanged_on_moon_vacuum_never_deploys_parachute_and_crashes() {
    let mut sim = vehicles::new_mars2020_simulation(presets::moon_vacuum(), 2026_0401);
    assert!(!sim.planet.has_atmosphere);
    sim.attach_terrain(TerrainDem::flat_regolith(20_000.0, 64));

    //Descenso suborbital lunar desde 30 km AGL hacia (0, 0) a velocidad orbital lunar (~1,650 m/s)
    let init_pos = Vec3Local::new(-18_000.0, 30_000.0, 0.0);
    let init_vel = Vec3Local::new(820.0, -1_430.0, 0.0);
    let v_hat = init_vel.try_normalize().unwrap();
    let rot = QuatBodyToLocal(
        nalgebra::UnitQuaternion::rotation_between(&Vec3Body::new(1.0, 0.0, 0.0).0, &v_hat.0)
            .unwrap_or_else(nalgebra::UnitQuaternion::identity),
    );

    let p_idx = vehicles::spawn_mars2020_ballast_capsule(&mut sim, init_pos, init_vel, rot, true);
    let craft_h = sim.aero_bodies[p_idx].handle;
    let _ = sim.enable_body_critical_force_events(craft_h, 1_000.0);
    sim.enable_sensor_synthesizer(0x4D4F_4F4E, SensorSuiteConfig::standard(1.0));

    let fsw_rot = FswQuat::from_xyzw( {
        let q = rot.0.quaternion();
        [q.i, q.j, q.k, q.w]
    });
    let mut fsw = Mars2020Fsw::new_at_ei(
        FswVec3Local::new(init_pos.x(), init_pos.y(), init_pos.z()),
        FswVec3Local::new(init_vel.x(), init_vel.y(), init_vel.z()),
        fsw_rot,
        FswRom::mars2020_flat(),
    );

    let dt_tick = 1.0 / 120.0;
    let mut impacted = false;
    let mut max_impact_force_n = 0.0_f64;
    let mut min_agl_m = f64::INFINITY;
    let mut pre_impact_speed_m_s = 0.0_f64;
    let mut prev_vy = init_vel.y();

    for _ in 0..(35 * 120) {
        if sim.summary.altitude_agl_m > 25.0 {
            pre_impact_speed_m_s = sim.summary.speed_m_s;
        }
        sim.step_with_fsw(dt_tick, &mut fsw);
        min_agl_m = min_agl_m.min(sim.summary.altitude_agl_m);

        let mut samples = [ContactForceSample::empty(); 16];
        let n_events = sim.contact_force_collector().drain_into(&mut samples);
        for s in &samples[..n_events] {
            if s.total_force_magnitude_n > max_impact_force_n {
                max_impact_force_n = s.total_force_magnitude_n;
            }
        }
        let cur_vy = sim.world.bodies[craft_h].linvel().y;
        let abrupt_impact_delta_vy = cur_vy - prev_vy;
        prev_vy = cur_vy;

        if max_impact_force_n > 10_000.0
            || (sim.summary.altitude_agl_m < 20.0 && abrupt_impact_delta_vy > 800.0)
            || sim.summary.altitude_agl_m <= 2.5
        {
            impacted = true;
            break;
        }
    }

    assert!(
        !fsw.parachute_commanded && !sim.is_parachute_deployed(),
        "Mars2020Fsw no debe abrir el paracaídas en el vacío lunar"
    );
    assert_eq!(
        fsw.state,
        EdlState::ExoatmPrep,
        "sin arrastre atmosférico el FSW no debe salir de ExoatmPrep: {:?}",
        fsw.state
    );
    assert!(
        impacted && min_agl_m < 20.0,
        "la cápsula debía impactar contra el suelo lunar: impacted={impacted}, min_agl={min_agl_m:.2} m, F_max={max_impact_force_n:.0} N"
    );
    assert!(
        pre_impact_speed_m_s > 1_400.0,
        "velocidad pre-impacto en vacío lunar inesperadamente baja: {pre_impact_speed_m_s:.1} m/s"
    );
}

//Prueba G4 (parte Tierra): Mars2020Fsw sin cambios en earth_us76 satura los 8 motores MR-80B por g = 9.81 m/s^2
#[test]
fn g4_mars2020_fsw_unchanged_on_earth_us76_saturates_all_8_engines() {
    let mut sim = vehicles::new_mars2020_simulation(presets::earth_us76(), 2026_0402);
    assert!(sim.planet.has_atmosphere);
    sim.attach_terrain(TerrainDem::flat_regolith(20_000.0, 64));

    //Cápsula descendiendo a 2,250 m AGL con escudo ya eyectado (radar TDS activo hacia separación y PDG)
    let init_pos = Vec3Local::new(0.0, 2_250.0, 0.0);
    let init_vel = Vec3Local::new(0.0, -65.0, 0.0);
    let q_capsule = QuatBodyToLocal(body_x_to_y_mount_quat().0.inverse());

    let _ = vehicles::spawn_mars2020_ballast_capsule(&mut sim, init_pos, init_vel, q_capsule, false);
    let _ = sim.jettison_secondary_aero();
    sim.enable_sensor_synthesizer(0x4541_5254, SensorSuiteConfig::standard(0.0));

    let fsw_rot = FswQuat::from_xyzw({
        let q = q_capsule.0.quaternion();
        [q.i, q.j, q.k, q.w]
    });
    let mut fsw = Mars2020Fsw::new_at_ei(
        FswVec3Local::new(init_pos.x(), init_pos.y(), init_pos.z()),
        FswVec3Local::new(init_vel.x(), init_vel.y(), init_vel.z()),
        fsw_rot,
        FswRom::mars2020_flat(),
    );
    fsw.state = EdlState::RadarAndTrn;

    let mut engine = AeroEngine::new();
    engine.set_simulation_with_mode(sim, FswExecutionMode::Builtin(BuiltinFsw::Mars2020(fsw)));

    let dt_frame = 1.0 / 60.0;
    let mut saturated_8_frames = 0u32;
    let mut peak_mean_throttle = 0.0_f32;
    let mut min_vert_speed_m_s = 0.0_f64;

    for _ in 0..(60 * 60) {
        let status = engine.step_until_fsw_tick(dt_frame);
        assert_eq!(status, StepStatus::CompletedFrame.as_u32());

        let throttles = engine.commanded_throttle_slice();
        let mean_u = throttles.iter().copied().sum::<f32>() / (throttles.len() as f32);
        if mean_u > peak_mean_throttle {
            peak_mean_throttle = mean_u;
        }
        if throttles.iter().all(|&u| u >= 0.98) && mean_u >= 0.99 {
            saturated_8_frames += 1;
        }
        let vy = engine.telemetry_slice()[TEL_VERT_SPEED_M_S] as f64;
        if vy < min_vert_speed_m_s {
            min_vert_speed_m_s = vy;
        }
        if engine.telemetry_slice()[TEL_ALTITUDE_AGL_M] <= 1.5 {
            break;
        }
    }

    assert!(
        saturated_8_frames >= 60 && peak_mean_throttle >= 0.995,
        "en Tierra (g=9.81 m/s^2) Mars2020Fsw debe saturar los 8 motores al 100%: frames_saturados={saturated_8_frames}, peak_mean={peak_mean_throttle:.4}"
    );
    assert!(
        min_vert_speed_m_s < -40.0,
        "con g=9.81 m/s^2 y contrapresión terrestre los 8 MR-80B no pueden frenar la caída: min_vy={min_vert_speed_m_s:.1} m/s"
    );
}

//Estado escalar en stack de un controlador PD externo (equivalente 1:1 al controlador Zero-GC en TypeScript)
struct ExternalPdHoverController {
    target_alt_m: f64,
    prev_time_s: f64,
    has_prev_time: bool,
    est_roll_rad: f64,
    est_pitch_rad: f64,
    est_alt_m: f64,
    est_vx_m_s: f64,
    est_vy_m_s: f64,
    est_vz_m_s: f64,
    alt_integral_m_s: f64,
    nozzle_rx: [f64; 8],
    nozzle_rz: [f64; 8],
}

impl ExternalPdHoverController {
    fn new(target_alt_m: f64) -> Self {
        let mut nozzle_rx = [0.0_f64; 8];
        let mut nozzle_rz = [0.0_f64; 8];
        for pair in 0..4 {
            let base_az = core::f64::consts::FRAC_PI_4 + (pair as f64) * core::f64::consts::FRAC_PI_2;
            for sub in 0..2 {
                let idx = pair * 2 + sub;
                let az = base_az + if sub == 0 { -0.09 } else { 0.09 };
                nozzle_rx[idx] = 1.42 * az.cos();
                nozzle_rz[idx] = 1.42 * az.sin();
            }
        }
        Self {
            target_alt_m,
            prev_time_s: 0.0,
            has_prev_time: false,
            est_roll_rad: 0.0,
            est_pitch_rad: 0.0,
            est_alt_m: target_alt_m,
            est_vx_m_s: 0.0,
            est_vy_m_s: -0.75,
            est_vz_m_s: 0.0,
            alt_integral_m_s: 0.0,
            nozzle_rx,
            nozzle_rz,
        }
    }

    #[inline]
    fn step_views(
        &mut self,
        sensor_f64: &[f64],
        sensor_u32: &[u32],
        command_f64: &mut [f64],
        command_u32: &mut [u32],
    ) {
        let t = sensor_f64[SB_F64_SIM_TIME];
        let dt = if !self.has_prev_time {
            self.has_prev_time = true;
            self.prev_time_s = t;
            if t > 0.0 && t <= 0.1 { t } else { 1.0 / 120.0 }
        } else {
            let d = (t - self.prev_time_s).max(0.0);
            self.prev_time_s = t;
            d
        };

        let wx = sensor_f64[SB_F64_IMU_GYRO_X];
        let wz = sensor_f64[SB_F64_IMU_GYRO_Z];
        self.est_roll_rad += wx * dt;
        self.est_pitch_rad += wz * dt;

        let radar_mask = sensor_u32[SB_U32_RADAR_VALID_MASK];
        if (radar_mask & 0x1F) == 0x1F {
            let r0 = sensor_f64[SB_F64_RADAR_RANGE_0];
            let v0 = sensor_f64[SB_F64_RADAR_VEL_0];
            let v1 = sensor_f64[SB_F64_RADAR_VEL_0 + 1];
            let v2 = sensor_f64[SB_F64_RADAR_VEL_0 + 2];
            let v3 = sensor_f64[SB_F64_RADAR_VEL_0 + 3];
            let v4 = sensor_f64[SB_F64_RADAR_VEL_0 + 4];
            let cos_tilt = (self.est_roll_rad.cos() * self.est_pitch_rad.cos()).max(0.5);
            self.est_alt_m = r0 * cos_tilt;
            self.est_vy_m_s = -v0;
            let inv_2sin = 1.0 / (2.0 * RADAR_BEAM_SIN_20);
            self.est_vx_m_s = (v1 - v2) * inv_2sin;
            self.est_vz_m_s = (v3 - v4) * inv_2sin;
        }

        let mut fuel_kg = 0.0;
        let mut p_sum = 0.0;
        let mut p_cnt = 0.0;
        for k in 0..3 {
            let fk = sensor_f64[SB_F64_TANK_FUEL_0 + k];
            let pk = sensor_f64[SB_F64_TANK_PRESSURE_0 + k];
            if fk > 0.0 {
                fuel_kg += fk;
                if pk > 0.0 {
                    p_sum += (pk / 2.80e6).max(0.0).sqrt();
                    p_cnt += 1.0;
                }
            }
        }
        let blowdown_scale = if p_cnt > 0.0 { (p_sum / p_cnt).max(0.2) } else { 1.0 };
        let t_max_avail = MR80B_MAX_THRUST_N * blowdown_scale;
        let total_mass_est = SKYCRANE_DRY_MASS_KG + ROVER_TOTAL_MASS_KG + fuel_kg;

        let alt_err = self.target_alt_m - self.est_alt_m;
        self.alt_integral_m_s = (self.alt_integral_m_s + alt_err * dt).clamp(-2.5, 2.5);
        let ay_cmd = (3.4 * alt_err - 4.2 * self.est_vy_m_s + 0.85 * self.alt_integral_m_s)
            .clamp(-2.5, 4.5);

        let cant_cos = MR80B_CANT_ANGLE_DEG.to_radians().cos();
        let f_vert = (total_mass_est * (3.720_76 + ay_cmd)).max(8.0 * MR80B_MIN_ACTIVE_THRUST_N * cant_cos);
        let base_per_engine = f_vert / (8.0 * cant_cos);

        //Amortiguamiento lateral suave inclinando ligeramente la referencia de actitud
        let pitch_ref = (0.035 * self.est_vx_m_s).clamp(-0.08, 0.08);
        let roll_ref = (-0.035 * self.est_vz_m_s).clamp(-0.08, 0.08);

        let tau_x = -8_500.0 * (self.est_roll_rad - roll_ref) - 4_200.0 * wx;
        let tau_z = -8_500.0 * (self.est_pitch_rad - pitch_ref) - 4_200.0 * wz;

        let min_u = MR80B_MIN_ACTIVE_THRUST_N / t_max_avail.max(1.0);
        for i in 0..8 {
            //Brazo de palanca efectivo (r x d): m_x = -rz * cos(cant), m_z = rx * cos(cant)
            let mx = -self.nozzle_rz[i] * cant_cos;
            let mz = self.nozzle_rx[i] * cant_cos;
            let df = (mx * tau_x + mz * tau_z) * 0.22;
            let ti = (base_per_engine + df).clamp(MR80B_MIN_ACTIVE_THRUST_N, t_max_avail);
            command_f64[CB_F64_ENGINE_THROTTLE_0 + i] = (ti / t_max_avail).clamp(min_u, 1.0);
        }
        command_u32[0] = 0;
        command_u32[1] = 0;
    }
}

//Prueba G5: Controlador PD externo sobre vistas Zero-Copy mantiene hover estable con 0 B de overhead en el bus
#[test]
fn g5_external_pd_controller_maintains_stable_hover_over_zero_copy_bus() {
    let mut engine = AeroEngine::new();
    engine.reset_skycrane_landing(77);
    engine.enable_external_js_fsw(77, 0.15);
    assert_eq!(engine.fsw_mode(), FSW_MODE_EXTERNAL_JS);

    let mut pd = ExternalPdHoverController::new(18.0);
    let dt_frame = 1.0 / 60.0;

    //Calentamiento inicial de 1.0 s (60 frames) para estabilizar BVH, válvulas y cables
    for _ in 0..60 {
        let mut status = engine.step_until_fsw_tick(dt_frame);
        while status == StepStatus::NeedsFswTick.as_u32() {
            let s_f64 =
                unsafe { std::slice::from_raw_parts(engine.sensor_bus_ptr(), SENSOR_BUS_F64_LEN) };
            let s_u32 = unsafe {
                std::slice::from_raw_parts(
                    (engine.sensor_bus_ptr() as *const u8).add(SENSOR_BUS_U32_BYTE_OFFSET)
                        as *const u32,
                    SENSOR_BUS_U32_LEN,
                )
            };
            let c_ptr = engine.command_bus_ptr();
            let c_f64 = unsafe { std::slice::from_raw_parts_mut(c_ptr, COMMAND_BUS_F64_LEN) };
            let c_u32 = unsafe {
                std::slice::from_raw_parts_mut(
                    (c_ptr as *mut u8).add(COMMAND_BUS_U32_BYTE_OFFSET) as *mut u32,
                    COMMAND_BUS_U32_LEN,
                )
            };
            pd.step_views(s_f64, s_u32, c_f64, c_u32);
            status = engine.resume_after_fsw();
        }
    }

    //Verifica 0 B asignados por el controlador PD y la lectura/escritura de vistas Zero-Copy durante 600 ticks
    let (ctrl_allocs, ctrl_bytes) = measure_allocations(|| {
        for _ in 0..600 {
            let s_f64 =
                unsafe { std::slice::from_raw_parts(engine.sensor_bus_ptr(), SENSOR_BUS_F64_LEN) };
            let s_u32 = unsafe {
                std::slice::from_raw_parts(
                    (engine.sensor_bus_ptr() as *const u8).add(SENSOR_BUS_U32_BYTE_OFFSET)
                        as *const u32,
                    SENSOR_BUS_U32_LEN,
                )
            };
            let c_ptr = engine.command_bus_ptr();
            let c_f64 = unsafe { std::slice::from_raw_parts_mut(c_ptr, COMMAND_BUS_F64_LEN) };
            let c_u32 = unsafe {
                std::slice::from_raw_parts_mut(
                    (c_ptr as *mut u8).add(COMMAND_BUS_U32_BYTE_OFFSET) as *mut u32,
                    COMMAND_BUS_U32_LEN,
                )
            };
            pd.step_views(s_f64, s_u32, c_f64, c_u32);
        }
    });
    assert_eq!(ctrl_allocs, 0);
    assert_eq!(ctrl_bytes, 0);

    //Ejecuta 8 segundos adicionales de hover cerrado (480 frames a 60 Hz)
    let mut fsw_ticks_count = 0u32;
    for _ in 0..480 {
        let mut status = engine.step_until_fsw_tick(dt_frame);
        while status == StepStatus::NeedsFswTick.as_u32() {
            fsw_ticks_count += 1;
            let s_f64 =
                unsafe { std::slice::from_raw_parts(engine.sensor_bus_ptr(), SENSOR_BUS_F64_LEN) };
            let s_u32 = unsafe {
                std::slice::from_raw_parts(
                    (engine.sensor_bus_ptr() as *const u8).add(SENSOR_BUS_U32_BYTE_OFFSET)
                        as *const u32,
                    SENSOR_BUS_U32_LEN,
                )
            };
            let c_ptr = engine.command_bus_ptr();
            let c_f64 = unsafe { std::slice::from_raw_parts_mut(c_ptr, COMMAND_BUS_F64_LEN) };
            let c_u32 = unsafe {
                std::slice::from_raw_parts_mut(
                    (c_ptr as *mut u8).add(COMMAND_BUS_U32_BYTE_OFFSET) as *mut u32,
                    COMMAND_BUS_U32_LEN,
                )
            };
            pd.step_views(s_f64, s_u32, c_f64, c_u32);
            status = engine.resume_after_fsw();
        }
        assert_eq!(status, StepStatus::CompletedFrame.as_u32());
    }

    assert!(fsw_ticks_count >= 900);
    let tel = engine.telemetry_slice();
    let final_alt_m = tel[TEL_ALTITUDE_AGL_M] as f64;
    let final_vy_m_s = tel[TEL_VERT_SPEED_M_S] as f64;
    let final_tilt_deg = tel[TEL_TILT_DEG] as f64;

    assert!(
        (final_alt_m - 18.0).abs() < 0.65,
        "hover PD externo fuera de banda de altitud: alt={final_alt_m:.3} m"
    );
    assert!(
        final_vy_m_s.abs() < 0.25,
        "hover PD externo no estabilizó velocidad vertical: vy={final_vy_m_s:.3} m/s"
    );
    assert!(
        final_tilt_deg < 2.5,
        "hover PD externo perdió actitud vertical: tilt={final_tilt_deg:.3}°"
    );
}

fn collect_rs_files(dir: &Path, out: &mut Vec<PathBuf>) {
    let entries = fs::read_dir(dir).expect("directorio legible");
    for entry in entries {
        let p = entry.expect("entrada válida").path();
        if p.is_dir() {
            collect_rs_files(&p, out);
        } else if p.extension().is_some_and(|e| e == "rs") {
            out.push(p);
        }
    }
}

fn strip_line_comments(src: &str) -> String {
    let mut out = String::with_capacity(src.len());
    for line in src.lines() {
        let code = match line.find("//") {
            Some(idx) => &line[..idx],
            None => line,
        };
        out.push_str(code);
        out.push('\n');
    }
    out
}

//Prueba G7 (+ verificación G8 sobre physics_core/src/gnc): auditoría estática de aislamiento de fsw_missions
#[test]
fn g7_fsw_missions_static_dependency_and_zero_ground_truth_audit() {
    let workspace_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("raíz del workspace");

    let fsw_cargo_toml =
        fs::read_to_string(workspace_root.join("crates/fsw_missions/Cargo.toml"))
            .expect("Cargo.toml de fsw_missions");
    let cargo_lower = fsw_cargo_toml.to_lowercase();
    assert!(
        !cargo_lower.contains("rapier3d"),
        "fsw_missions/Cargo.toml tiene prohibido depender de rapier3d-f64"
    );
    assert!(
        !cargo_lower.contains("glamx"),
        "fsw_missions/Cargo.toml tiene prohibido depender de glamx"
    );

    let mut fsw_files = Vec::new();
    collect_rs_files(&workspace_root.join("crates/fsw_missions/src"), &mut fsw_files);
    assert!(!fsw_files.is_empty());

    let forbidden_tokens = [
        "PlanetConfig",
        "PlanetRawParams",
        "rapier3d",
        "RigidBodySet",
        "ColliderSet",
        "AeroWorld",
        "TerrainDem",
        "SensorSynthesizer",
        "true_pos",
        "true_vel",
        "physics_core::planet",
        "physics_core::physics",
        "physics_core::aero",
        "physics_core::thermal",
        "physics_core::atmosphere",
        "physics_core::mass",
        "physics_core::propulsion",
        "physics_core::terrain",
        "physics_core::math",
        "physics_core::config",
    ];

    for file in &fsw_files {
        let raw = fs::read_to_string(file).expect("archivo fuente legible");
        let code = strip_line_comments(&raw);
        for token in &forbidden_tokens {
            assert!(
                !code.contains(token),
                "importación o símbolo prohibido `{token}` detectado en {}",
                file.display()
            );
        }
    }

    //Verifica pureza absoluta (G8) en los nuevos módulos crate::gnc de physics_core
    let mut gnc_core_files = Vec::new();
    collect_rs_files(&workspace_root.join("crates/physics_core/src/gnc"), &mut gnc_core_files);
    let forbidden_domain = [
        "mars",
        "jezero",
        "perseverance",
        "skycrane",
        "pica",
        "mola",
        "mr80",
        "apollo",
        "earth",
        "moon",
        "titan",
        "3389500",
        "1.9027",
    ];
    for file in &gnc_core_files {
        let raw_lower = fs::read_to_string(file)
            .expect("archivo gnc legible")
            .to_lowercase();
        for word in &forbidden_domain {
            assert!(
                !raw_lower.contains(word),
                "fuga de dominio `{word}` en {}",
                file.display()
            );
        }
    }
}
