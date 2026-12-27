//Pruebas G6 (PLAN_SIMGEN.md §6-7): determinismo bit-a-bit multi-dispositivo (max_steps_per_frame = 1 vs 4) y cabeceras COOP/COEP.

use std::fs;
use std::path::Path;

use physics_core::gnc::bus::{StepStatus, SENSOR_BUS_RADAR_BEAMS};
use physics_core::physics::integrator::BASE_PHYSICS_DT_S;
use wasm_app::{AeroEngine, TEL_ALTITUDE_AGL_M, TEL_FUEL_REMAINING_KG, TEL_REL_SPEED_M_S};

const PLANET_MOON_JSON: &str = include_str!("../../../assets/planets/moon_vacuum.json");
const VEHICLE_LUNAR_VTVL_JSON: &str = include_str!("../../../assets/vehicles/lunar_vtvl.json");
const MISSION_LUNAR_VTVL_MOON_JSON: &str =
    include_str!("../../../assets/missions/lunar_vtvl_moon.json");

//Espejo exacto del acumulador de paso fijo de src/worker/sim_protocol.ts (Zero-Alloc)
struct FixedStepScheduler {
    accumulator_s: f64,
    max_steps_per_frame: u32,
}

impl FixedStepScheduler {
    fn new(max_steps_per_frame: u32) -> Self {
        Self {
            accumulator_s: 0.0,
            max_steps_per_frame: max_steps_per_frame.max(1),
        }
    }

    fn advance(&mut self, frame_dt_s: f64) -> u32 {
        self.accumulator_s += frame_dt_s.max(0.0);
        let mut steps = 0u32;
        while self.accumulator_s >= BASE_PHYSICS_DT_S - 1e-12 && steps < self.max_steps_per_frame {
            self.accumulator_s = (self.accumulator_s - BASE_PHYSICS_DT_S).max(0.0);
            steps += 1;
        }
        if steps >= self.max_steps_per_frame && self.accumulator_s >= BASE_PHYSICS_DT_S {
            self.accumulator_s = 0.0;
        }
        steps
    }
}

fn assert_engines_bit_exact(a: &AeroEngine, b: &AeroEngine, label: &str) {
    assert_eq!(
        a.sim_time_s().to_bits(),
        b.sim_time_s().to_bits(),
        "{label}: sim_time_s diverge"
    );
    assert_eq!(
        a.craft_world_x_f64() - b.craft_world_x_f64(),
        0.0,
        "{label}: craft_world_x diverge"
    );
    assert_eq!(
        a.craft_world_y_f64() - b.craft_world_y_f64(),
        0.0,
        "{label}: craft_world_y diverge"
    );
    assert_eq!(
        a.craft_world_z_f64() - b.craft_world_z_f64(),
        0.0,
        "{label}: craft_world_z diverge"
    );
    assert_eq!(
        a.craft_world_x_f64().to_bits(),
        b.craft_world_x_f64().to_bits(),
        "{label}: craft_world_x bits"
    );
    assert_eq!(
        a.craft_world_y_f64().to_bits(),
        b.craft_world_y_f64().to_bits(),
        "{label}: craft_world_y bits"
    );
    assert_eq!(
        a.craft_world_z_f64().to_bits(),
        b.craft_world_z_f64().to_bits(),
        "{label}: craft_world_z bits"
    );
    assert_eq!(
        a.origin_x_f64().to_bits(),
        b.origin_x_f64().to_bits(),
        "{label}: origin_x bits"
    );
    assert_eq!(
        a.origin_y_f64().to_bits(),
        b.origin_y_f64().to_bits(),
        "{label}: origin_y bits"
    );
    assert_eq!(
        a.origin_z_f64().to_bits(),
        b.origin_z_f64().to_bits(),
        "{label}: origin_z bits"
    );

    for (i, (&xa, &xb)) in a
        .transform_slice()
        .iter()
        .zip(b.transform_slice().iter())
        .enumerate()
    {
        assert_eq!(xa.to_bits(), xb.to_bits(), "{label}: transform[{i}] diverge");
    }
    for (i, (&ta, &tb)) in a
        .telemetry_slice()
        .iter()
        .zip(b.telemetry_slice().iter())
        .enumerate()
    {
        assert_eq!(ta.to_bits(), tb.to_bits(), "{label}: telemetry[{i}] diverge");
    }
    for (i, (&ha, &hb)) in a
        .thermal_slice()
        .iter()
        .zip(b.thermal_slice().iter())
        .enumerate()
    {
        assert_eq!(ha.to_bits(), hb.to_bits(), "{label}: thermal[{i}] diverge");
    }
    for (i, (&ua, &ub)) in a
        .commanded_throttle_slice()
        .iter()
        .zip(b.commanded_throttle_slice().iter())
        .enumerate()
    {
        assert_eq!(ua.to_bits(), ub.to_bits(), "{label}: throttle[{i}] diverge");
    }
    for (i, (&pa, &pb)) in a.psi_slice().iter().zip(b.psi_slice().iter()).enumerate() {
        assert_eq!(pa.to_bits(), pb.to_bits(), "{label}: psi[{i}] diverge");
    }
}

fn run_until_ticks_builtin(
    engine: &mut AeroEngine,
    max_steps_per_frame: u32,
    frame_dts: &[f64],
    target_ticks: u32,
) -> u32 {
    let mut sched = FixedStepScheduler::new(max_steps_per_frame);
    let mut done_ticks = 0u32;
    let mut frames = 0usize;

    while done_ticks < target_ticks {
        let dt = frame_dts[frames % frame_dts.len()];
        let mut steps = sched.advance(dt);
        assert!(
            steps <= max_steps_per_frame,
            "nunca debe exceder max_steps_per_frame"
        );
        if done_ticks + steps > target_ticks {
            steps = target_ticks - done_ticks;
        }
        for _ in 0..steps {
            engine.step(BASE_PHYSICS_DT_S);
        }
        done_ticks += steps;
        frames += 1;
    }
    frames as u32
}

#[test]
fn g6_mars2020_entry_is_bit_exact_between_max_steps_1_and_4() {
    const TARGET_TICKS: u32 = 360; //3.0 s exactos a 120 Hz
    let slow_device_dts = [1.0 / 15.0, 1.0 / 20.0, 1.0 / 12.0, 1.0 / 30.0];
    let fast_jitter_dts = [1.0 / 30.0, 1.0 / 60.0, 1.0 / 15.0, 1.0 / 24.0];

    let mut eng_max1 = AeroEngine::new();
    eng_max1.reset_mars2020_entry(2021_0218);
    let frames_1 = run_until_ticks_builtin(&mut eng_max1, 1, &slow_device_dts, TARGET_TICKS);

    let mut eng_max4 = AeroEngine::new();
    eng_max4.reset_mars2020_entry(2021_0218);
    let frames_4 = run_until_ticks_builtin(&mut eng_max4, 4, &fast_jitter_dts, TARGET_TICKS);

    assert_eq!(frames_1, TARGET_TICKS);
    assert!(frames_4 < frames_1);
    assert!(eng_max4.telemetry_slice()[TEL_REL_SPEED_M_S] > 5_000.0);
    assert_engines_bit_exact(&eng_max1, &eng_max4, "G6 Mars2020 Entry");
}

#[test]
fn g6_skycrane_powered_descent_is_bit_exact_between_max_steps_1_and_4() {
    const TARGET_TICKS: u32 = 240; //2.0 s exactos a 120 Hz
    let dts_a = [1.0 / 20.0, 1.0 / 15.0, 1.0 / 60.0];
    let dts_b = [1.0 / 15.0, 1.0 / 25.0, 1.0 / 30.0];

    let mut eng_max1 = AeroEngine::new();
    eng_max1.reset_skycrane_landing(42);
    run_until_ticks_builtin(&mut eng_max1, 1, &dts_a, TARGET_TICKS);

    let mut eng_max4 = AeroEngine::new();
    eng_max4.reset_skycrane_landing(42);
    run_until_ticks_builtin(&mut eng_max4, 4, &dts_b, TARGET_TICKS);

    assert!(eng_max4.telemetry_slice()[TEL_ALTITUDE_AGL_M] < 18.0);
    assert!(eng_max4.telemetry_slice()[TEL_FUEL_REMAINING_KG] < 400.0);
    assert_engines_bit_exact(&eng_max1, &eng_max4, "G6 Skycrane Powered");
}

#[test]
fn g6_lunar_vtvl_external_fsw_is_bit_exact_between_max_steps_1_and_4() {
    const TARGET_TICKS: u32 = 300; //2.5 s exactos a 120 Hz

    let run_vtvl = |max_steps: u32, dts: &[f64]| -> AeroEngine {
        let mut engine = AeroEngine::new();
        engine
            .load_mission_from_json(
                PLANET_MOON_JSON,
                VEHICLE_LUNAR_VTVL_JSON,
                MISSION_LUNAR_VTVL_MOON_JSON,
            )
            .expect("carga Lunar VTVL JSON");

        let mut sched = FixedStepScheduler::new(max_steps);
        let mut done_ticks = 0u32;
        let mut frame = 0usize;

        while done_ticks < TARGET_TICKS {
            let mut steps = sched.advance(dts[frame % dts.len()]);
            if done_ticks + steps > TARGET_TICKS {
                steps = TARGET_TICKS - done_ticks;
            }
            for _ in 0..steps {
                let mut status = engine.step_until_fsw_tick(BASE_PHYSICS_DT_S);
                while status == StepStatus::NeedsFswTick.as_u32() {
                    let sb = *engine.sensor_bus();
                    let mut sum_vy = 0.0;
                    let mut valid = 0u32;
                    for b in 0..SENSOR_BUS_RADAR_BEAMS {
                        if (sb.radar_valid_mask & (1u32 << b)) != 0 {
                            sum_vy += -sb.radar_beams_vel[b] / 0.939_692_620_785_908_4;
                            valid += 1;
                        }
                    }
                    let vy_est = if valid > 0 { sum_vy / (valid as f64) } else { 0.0 };
                    let throttle = (0.45 + 0.12 * (-1.5 - vy_est)).clamp(0.0, 1.0);
                    let cmd = engine.command_bus_mut();
                    cmd.engine_throttle = [0.0; 16];
                    cmd.engine_throttle[0] = throttle;
                    status = engine.resume_after_fsw();
                }
            }
            done_ticks += steps;
            frame += 1;
        }
        engine
    };

    let eng_1 = run_vtvl(1, &[1.0 / 12.0, 1.0 / 30.0]);
    let eng_4 = run_vtvl(4, &[1.0 / 15.0, 1.0 / 24.0, 1.0 / 60.0]);
    assert_engines_bit_exact(&eng_1, &eng_4, "G6 Lunar VTVL External FSW");
}

#[test]
fn g6_public_headers_enables_coop_and_coep_for_shared_array_buffer() {
    let headers_path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .expect("raíz del repositorio")
        .join("public")
        .join("_headers");
    let content = fs::read_to_string(&headers_path)
        .unwrap_or_else(|e| panic!("falta public/_headers en {}: {e}", headers_path.display()));
    assert!(
        content.contains("Cross-Origin-Opener-Policy: same-origin"),
        "public/_headers debe declarar Cross-Origin-Opener-Policy: same-origin"
    );
    assert!(
        content.contains("Cross-Origin-Embedder-Policy: require-corp"),
        "public/_headers debe declarar Cross-Origin-Embedder-Policy: require-corp"
    );
}
