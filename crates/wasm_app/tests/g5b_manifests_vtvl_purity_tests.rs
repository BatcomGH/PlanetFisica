//Pruebas G5b y G8: manifiestos JSON (schema_version: 1), 2º vehículo Lunar VTVL en Luna sin recompilar y pureza grep == 0.

use std::fs;
use std::path::Path;

use physics_core::blueprint::{
    BlueprintError, MissionManifest, PlanetBlueprint, VehicleBlueprint,
    MISSION_MANIFEST_SCHEMA_VERSION, PLANET_BLUEPRINT_SCHEMA_VERSION,
    VEHICLE_BLUEPRINT_SCHEMA_VERSION,
};
use physics_core::gnc::bus::{StepStatus, SENSOR_BUS_RADAR_BEAMS};
use physics_core::physics::collisions::{
    audit_dynamic_vehicle_colliders, validate_vehicle_collider,
};
use wasm_app::{
    AeroEngine, FSW_MODE_EXTERNAL_JS, TEL_ALTITUDE_AGL_M, TEL_FUEL_REMAINING_KG, TEL_GRAVITY_M_S2,
    TEL_TILT_DEG, TEL_TOTAL_THRUST_N, TEL_VERT_SPEED_M_S,
};

const PLANET_MARS_JSON: &str = include_str!("../../../assets/planets/mars_jezero.json");
const PLANET_EARTH_JSON: &str = include_str!("../../../assets/planets/earth_us76.json");
const PLANET_MOON_JSON: &str = include_str!("../../../assets/planets/moon_vacuum.json");
const PLANET_TITAN_JSON: &str = include_str!("../../../assets/planets/titan.json");

const VEHICLE_MARS2020_JSON: &str = include_str!("../../../assets/vehicles/mars2020.json");
const VEHICLE_LUNAR_VTVL_JSON: &str = include_str!("../../../assets/vehicles/lunar_vtvl.json");

const MISSION_MARS2020_JEZERO_JSON: &str =
    include_str!("../../../assets/missions/mars2020_jezero.json");
const MISSION_MARS2020_EARTH_JSON: &str =
    include_str!("../../../assets/missions/mars2020_on_earth.json");
const MISSION_MARS2020_MOON_JSON: &str =
    include_str!("../../../assets/missions/mars2020_on_moon.json");
const MISSION_LUNAR_VTVL_MOON_JSON: &str =
    include_str!("../../../assets/missions/lunar_vtvl_moon.json");

#[test]
fn g5b_all_planet_vehicle_and_mission_json_cartridges_validate_schema_v1() {
    let planets = [
        ("mars_jezero", PLANET_MARS_JSON, true),
        ("earth_us76", PLANET_EARTH_JSON, true),
        ("moon_vacuum", PLANET_MOON_JSON, false),
        ("titan", PLANET_TITAN_JSON, true),
    ];
    for (expected_id, json, expected_atmo) in planets {
        let bp = PlanetBlueprint::from_json(json)
            .unwrap_or_else(|e| panic!("planeta {expected_id} inválido: {e}"));
        assert_eq!(bp.schema_version, PLANET_BLUEPRINT_SCHEMA_VERSION);
        assert_eq!(bp.id, expected_id);
        let cfg = bp.to_planet_config().expect("conversión a PlanetConfig");
        assert_eq!(cfg.has_atmosphere, expected_atmo);
    }

    let mars_v = VehicleBlueprint::from_json(VEHICLE_MARS2020_JSON).expect("mars2020.json válido");
    assert_eq!(mars_v.schema_version, VEHICLE_BLUEPRINT_SCHEMA_VERSION);

    let lunar_v =
        VehicleBlueprint::from_json(VEHICLE_LUNAR_VTVL_JSON).expect("lunar_vtvl.json válido");
    assert_eq!(lunar_v.schema_version, VEHICLE_BLUEPRINT_SCHEMA_VERSION);
    assert_eq!(lunar_v.id, "lunar_vtvl");
    assert_eq!(lunar_v.stages.len(), 1);
    let stage = lunar_v.primary_stage().expect("etapa única VTVL");
    assert_eq!(stage.collider.primitives.len(), 5); //cuerpo central + 4 patas
    let col = stage
        .build_compound_collider(stage.default_terrain_interaction_groups())
        .expect("colisionador compuesto válido")
        .build();
    assert_eq!(col.density(), 0.0);
    assert_eq!(validate_vehicle_collider(&col), Ok(()));
    let powered = lunar_v.powered_stage_blueprint().expect("etapa propulsada");
    assert_eq!(powered.main_engines.len(), 1);
    assert_eq!(powered.tanks.len(), 1);

    let missions = [
        ("mars2020_jezero", "mars_jezero", "mars2020", MISSION_MARS2020_JEZERO_JSON),
        ("mars2020_on_earth", "earth_us76", "mars2020", MISSION_MARS2020_EARTH_JSON),
        ("mars2020_on_moon", "moon_vacuum", "mars2020", MISSION_MARS2020_MOON_JSON),
        ("lunar_vtvl_moon", "moon_vacuum", "lunar_vtvl", MISSION_LUNAR_VTVL_MOON_JSON),
    ];
    for (m_id, p_id, v_id, json) in missions {
        let m = MissionManifest::from_json(json)
            .unwrap_or_else(|e| panic!("manifiesto {m_id} inválido: {e}"));
        assert_eq!(m.schema_version, MISSION_MANIFEST_SCHEMA_VERSION);
        assert_eq!(m.id, m_id);
        assert_eq!(m.planet_id, p_id);
        assert_eq!(m.vehicle_id, v_id);
    }

    //Verifica rechazo estricto de schema_version != 1
    let bad_version = MISSION_LUNAR_VTVL_MOON_JSON.replace("\"schema_version\": 1", "\"schema_version\": 2");
    assert_eq!(
        MissionManifest::from_json(&bad_version).unwrap_err(),
        BlueprintError::UnsupportedSchemaVersion(2)
    );
}

#[test]
fn g5b_lunar_vtvl_1_engine_4_legs_lands_softly_on_moon_vacuum_from_json() {
    let mut engine = AeroEngine::new();
    engine
        .load_mission_from_json(
            PLANET_MOON_JSON,
            VEHICLE_LUNAR_VTVL_JSON,
            MISSION_LUNAR_VTVL_MOON_JSON,
        )
        .expect("carga JSON de misión Lunar VTVL sin recompilar Rust");

    assert_eq!(engine.fsw_mode(), FSW_MODE_EXTERNAL_JS);
    {
        let sim = engine.sim_ref().expect("simulación inicializada");
        assert!(!sim.planet.has_atmosphere);
        assert!(
            audit_dynamic_vehicle_colliders(&sim.world).is_ok(),
            "todos los colisionadores dinámicos del Lunar VTVL deben ser compuestos con density == 0.0"
        );
        let prop = sim.powered_propulsion.as_ref().expect("propulsión activa");
        //Únicamente el motor central 0 está activo (máscara 0b0000_0001)
        assert_eq!(prop.effective_main_mask(), 0b0000_0001);
    }

    let init_grav = engine.telemetry_slice()[TEL_GRAVITY_M_S2] as f64;
    assert!(
        (init_grav - 1.6249).abs() < 0.02,
        "gravedad lunar esperada ~1.625 m/s^2, obtenida {init_grav:.4}"
    );
    let init_fuel = engine.telemetry_slice()[TEL_FUEL_REMAINING_KG] as f64;
    assert!((init_fuel - 600.0).abs() < 1e-3);

    //Controlador vertical PD ciego leyendo exclusivamente SensorBus y mandando SOLO motor 0 en CommandBus
    let mut touched_down = false;
    let mut touchdown_vy_m_s = 0.0_f64;
    let mut engine_cutoff = false;
    let mut peak_thrust_n = 0.0_f64;
    let dt_frame = 1.0 / 60.0;

    for _ in 0..(60 * 45) {
        let mut status = engine.step_until_fsw_tick(dt_frame);
        while status == StepStatus::NeedsFswTick.as_u32() {
            let sb = *engine.sensor_bus();

            //Estima altitud y velocidad vertical exclusivamente desde haces de radar válidos en SensorBus
            let mut sum_h = 0.0;
            let mut sum_vy = 0.0;
            let mut valid = 0u32;
            for b in 0..SENSOR_BUS_RADAR_BEAMS {
                if (sb.radar_valid_mask & (1u32 << b)) != 0 {
                    sum_h += sb.radar_beams_range[b] * 0.939_692_620_785_908_4;
                    sum_vy += -sb.radar_beams_vel[b] / 0.939_692_620_785_908_4;
                    valid += 1;
                }
            }
            let alt_est = if valid > 0 {
                sum_h / (valid as f64)
            } else {
                0.0
            };
            let vy_est = if valid > 0 {
                sum_vy / (valid as f64)
            } else {
                0.0
            };

            let fuel_est = sb.tank_fuel_kg[0];
            let mass_est = 1_200.0 + fuel_est;
            //Apagado al tocar patas (centro del cuerpo a ~1.66 m del suelo)
            if alt_est <= 1.85 && vy_est > -1.2 {
                engine_cutoff = true;
            }

            let throttle = if engine_cutoff {
                0.0
            } else {
                //Perfil de descenso suave hacia -0.45 m/s en contacto
                let v_target = -((alt_est - 1.65).max(0.0) * 0.28).sqrt().clamp(0.45, 6.0);
                let a_cmd = 1.625 + 1.8 * (v_target - vy_est);
                let thrust_cmd = (mass_est * a_cmd).clamp(0.0, 8_500.0);
                (thrust_cmd / 8_500.0).clamp(0.0, 1.0)
            };

            let cb = engine.command_bus_mut();
            cb.engine_throttle = [0.0; 16];
            cb.engine_throttle[0] = throttle;
            cb.rcs_pulse_mask = 0;
            cb.pyro_command_mask = 0;

            status = engine.resume_after_fsw();
        }

        let tel = engine.telemetry_slice();
        let thrust = tel[TEL_TOTAL_THRUST_N] as f64;
        if thrust > peak_thrust_n {
            peak_thrust_n = thrust;
        }
        let alt = tel[TEL_ALTITUDE_AGL_M] as f64;
        let vy = tel[TEL_VERT_SPEED_M_S] as f64;

        if !touched_down && alt <= 1.75 {
            touched_down = true;
            touchdown_vy_m_s = vy;
        }
        if engine_cutoff && alt <= 1.72 && vy.abs() < 0.05 {
            break;
        }
    }

    let tel = engine.telemetry_slice();
    let final_alt = tel[TEL_ALTITUDE_AGL_M] as f64;
    let final_vy = tel[TEL_VERT_SPEED_M_S] as f64;
    let final_tilt = tel[TEL_TILT_DEG] as f64;
    let final_fuel = tel[TEL_FUEL_REMAINING_KG] as f64;

    assert!(touched_down, "el Lunar VTVL debe alcanzar la superficie lunar");
    assert!(
        peak_thrust_n > 2_000.0 && peak_thrust_n <= 8_600.0,
        "el único motor de 8.5 kN debe operar dentro de su envolvente: peak={peak_thrust_n:.1} N"
    );
    assert!(
        final_fuel < init_fuel - 2.0 && final_fuel > 400.0,
        "debe consumir propelente del tanque único: init={init_fuel:.1}, final={final_fuel:.1}"
    );
    assert!(
        touchdown_vy_m_s.abs() < 1.5,
        "contacto debe ser suave (< 1.5 m/s), obtenido vy={touchdown_vy_m_s:.3} m/s"
    );
    assert!(
        (1.45..=1.80).contains(&final_alt),
        "el aterrizador debe reposar sobre sus 4 patas (y≈1.66 m), alt={final_alt:.3} m"
    );
    assert!(
        final_vy.abs() < 0.15 && final_tilt < 2.0,
        "reposo estable vertical en 4 patas: vy={final_vy:.3} m/s, tilt={final_tilt:.3}°"
    );
}

fn collect_rs_files(dir: &Path, out: &mut Vec<std::path::PathBuf>) {
    let entries = fs::read_dir(dir).expect("lectura de directorio physics_core/src");
    for entry in entries {
        let path = entry.expect("entrada de directorio").path();
        if path.is_dir() {
            collect_rs_files(&path, out);
        } else if path.extension().and_then(|s| s.to_str()) == Some("rs") {
            out.push(path);
        }
    }
}

//Prueba G8: auditoría recursiva total sobre crates/physics_core/src/**/*.rs (0 coincidencias prohibidas)
#[test]
fn g8_physics_core_entire_source_tree_has_zero_domain_leakage() {
    let forbidden = [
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
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("physics_core")
        .join("src");
    let mut files = Vec::new();
    collect_rs_files(&root, &mut files);
    assert!(
        files.len() >= 25,
        "se esperaban >= 25 archivos .rs en physics_core/src, encontrados {}",
        files.len()
    );

    let mut violations = Vec::new();
    for path in files {
        let content = fs::read_to_string(&path).expect("lectura de archivo fuente");
        for (line_idx, line) in content.lines().enumerate() {
            let lower = line.to_ascii_lowercase();
            for token in forbidden {
                if lower.contains(token) {
                    violations.push(format!(
                        "{}:{} contiene '{}': {}",
                        path.display(),
                        line_idx + 1,
                        token,
                        line.trim()
                    ));
                }
            }
        }
    }

    assert!(
        violations.is_empty(),
        "fugas de dominio detectadas en physics_core/src:\n{}",
        violations.join("\n")
    );
}
