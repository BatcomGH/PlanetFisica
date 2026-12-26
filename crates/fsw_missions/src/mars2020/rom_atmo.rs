//Constantes y tabla atmosférica ROM precargadas en la computadora de vuelo Mars 2020 (aislada de PlanetConfig).

use core::f64::consts::PI;
use std::sync::OnceLock;

//Constantes planetarias asumidas en memoria ROM de vuelo antes del lanzamiento
pub const MARS_MU_ROM: f64 = 4.282_837e13;
pub const MARS_RADIUS_MEAN_ROM_M: f64 = 3_389_500.0;
pub const MARS_OMEGA_ROM_RAD_S: f64 = 7.088_218e-5;
pub const MARS_G0_ROM_M_S2: f64 = 3.720_76;
pub const STANDARD_G0_ROM_M_S2: f64 = 9.806_65;
pub const MARS_R_SPEC_ROM_J_KG_K: f64 = 191.84;
pub const MARS_GAMMA_ROM: f64 = 1.294;

pub const JEZERO_LAT_ROM_DEG: f64 = 18.4447;
pub const JEZERO_ELEV_ROM_M: f64 = -2_569.0;
pub const JEZERO_RADIUS_ROM_M: f64 = MARS_RADIUS_MEAN_ROM_M + JEZERO_ELEV_ROM_M;

//Parámetros nominales del vehículo Mars 2020 precargados en ROM de la computadora de vuelo
pub const MARS2020_DIAMETER_ROM_M: f64 = 4.5;
pub const MARS2020_REF_AREA_ROM_M2: f64 =
    PI * (MARS2020_DIAMETER_ROM_M * 0.5) * (MARS2020_DIAMETER_ROM_M * 0.5);
pub const MARS2020_ENTRY_MASS_ROM_KG: f64 = 3_350.0;
pub const HEATSHIELD_MASS_ROM_KG: f64 = 440.0;
pub const SKYCRANE_DRY_MASS_ROM_KG: f64 = 1_070.0;
pub const MR80B_ENGINE_COUNT_ROM: usize = 8;
pub const MR80B_MAX_THRUST_ROM_N: f64 = 3_310.0;
pub const MR80B_MIN_ACTIVE_THRUST_ROM_N: f64 = 400.0;
pub const MR80B_MIN_THROTTLE_ROM: f64 = MR80B_MIN_ACTIVE_THRUST_ROM_N / MR80B_MAX_THRUST_ROM_N;
pub const MR80B_CANT_ANGLE_ROM_DEG: f64 = 22.5;
pub const MR80B_ISP_ROM_S: f64 = 215.0;
pub const MARS2020_TANK_INITIAL_PRESSURE_ROM_PA: f64 = 2.80e6;
pub const BACKSHELL_RCS_MAX_ROLL_TORQUE_ROM_N_M: f64 = 1_260.0;
pub const BACKSHELL_RCS_MAX_PITCH_YAW_TORQUE_ROM_N_M: f64 = 2_520.0;

//Estima el empuje máximo disponible por motor MR-80B a partir de los transductores de presión de tanque
#[inline]
pub fn estimate_mr80b_max_avail_thrust_n(
    tank_fuel_kg: &[f64; 8],
    tank_pressure_pa: &[f64; 8],
) -> f64 {
    let mut sum_scale = 0.0;
    let mut active_with_pressure = 0usize;
    let mut any_fuel = false;
    let inv_p0 = 1.0 / MARS2020_TANK_INITIAL_PRESSURE_ROM_PA;

    for k in 0..8 {
        let fuel = tank_fuel_kg[k];
        if fuel.is_finite() && fuel > 0.0 {
            any_fuel = true;
            let p = tank_pressure_pa[k];
            if p.is_finite() && p > 0.0 {
                sum_scale += (p * inv_p0).max(0.0).sqrt();
                active_with_pressure += 1;
            }
        }
    }

    if !any_fuel {
        0.0
    } else if active_with_pressure > 0 {
        MR80B_MAX_THRUST_ROM_N * (sum_scale / (active_with_pressure as f64))
    } else {
        MR80B_MAX_THRUST_ROM_N
    }
}

const ROM_ATMO_LEN: usize = 512;
const ROM_H_MIN_M: f64 = -3_000.0;
const ROM_DH_M: f64 = 500.0;
const ROM_H_MAX_M: f64 = ROM_H_MIN_M + ((ROM_ATMO_LEN - 1) as f64) * ROM_DH_M;
const ROM_INV_DH: f64 = 1.0 / ROM_DH_M;

const TABLE_MIN_M: f64 = -2_500.0;
const TABLE_MAX_M: f64 = 2_000.0;
const TABLE_INV_STEP: f64 = 1.0 / 500.0;

const TABLE_TEMP_K: [f64; 10] = [
    235.30, 232.69, 230.09, 227.61, 225.43, 223.36, 221.42, 219.74, 218.52, 217.88,
];
const TABLE_PRESSURE_PA: [f64; 10] = [
    724.7, 695.1, 666.4, 638.5, 611.6, 585.6, 560.5, 536.2, 512.9, 490.5,
];
const TABLE_DENSITY_KG_M3: [f64; 10] = [
    0.01614, 0.01566, 0.01518, 0.01470, 0.01422, 0.01374, 0.01327, 0.01279, 0.01230, 0.01180,
];

const UPPER_LAPSE_LOW: f64 = 0.000_998;
const UPPER_LAPSE_HIGH: f64 = 0.002_22;
const UPPER_P_DECAY: f64 = 0.000_09;
const UPPER_KINK_M: f64 = 7_000.0;
const UPPER_T_2KM_K: f64 = 217.88;
const UPPER_P_2KM_PA: f64 = 490.5;
const UPPER_RHO_2KM: f64 = 0.01180;
const UPPER_T_7KM_K: f64 = UPPER_T_2KM_K - UPPER_LAPSE_LOW * (UPPER_KINK_M - TABLE_MAX_M);
const MIN_TEMP_K: f64 = 130.0;
const SUB_FLOOR_LAPSE: f64 = (232.69 - 235.30) / 500.0;
const SUB_FLOOR_P_DECAY: f64 = 0.000_083_4;

struct RomAtmoLut {
    temp_k: [f64; ROM_ATMO_LEN],
    rho_kg_m3: [f64; ROM_ATMO_LEN],
}

static ROM_ATMO: OnceLock<RomAtmoLut> = OnceLock::new();

fn eval_profile(alt_m: f64) -> (f64, f64) {
    if alt_m < TABLE_MIN_M {
        let dh = alt_m - TABLE_MIN_M;
        let t = (TABLE_TEMP_K[0] + SUB_FLOOR_LAPSE * dh).max(1.0);
        let p = TABLE_PRESSURE_PA[0] * (-SUB_FLOOR_P_DECAY * dh).exp();
        let rho = TABLE_DENSITY_KG_M3[0] * (p / TABLE_PRESSURE_PA[0]) * (TABLE_TEMP_K[0] / t);
        (t, rho)
    } else if alt_m <= TABLE_MAX_M {
        let f_idx = (alt_m - TABLE_MIN_M) * TABLE_INV_STEP;
        let i0 = (f_idx as usize).min(TABLE_TEMP_K.len() - 2);
        let i1 = i0 + 1;
        let frac = (f_idx - (i0 as f64)).clamp(0.0, 1.0);
        let t = TABLE_TEMP_K[i0] + (TABLE_TEMP_K[i1] - TABLE_TEMP_K[i0]) * frac;
        let rho = TABLE_DENSITY_KG_M3[i0]
            + (TABLE_DENSITY_KG_M3[i1] - TABLE_DENSITY_KG_M3[i0]) * frac;
        (t, rho)
    } else {
        let dh_2km = alt_m - TABLE_MAX_M;
        let raw_t = if alt_m <= UPPER_KINK_M {
            UPPER_T_2KM_K - UPPER_LAPSE_LOW * dh_2km
        } else {
            UPPER_T_7KM_K - UPPER_LAPSE_HIGH * (alt_m - UPPER_KINK_M)
        };
        let t = raw_t.max(MIN_TEMP_K);
        let p = UPPER_P_2KM_PA * (-UPPER_P_DECAY * dh_2km).exp();
        let ideal_rho_2km = UPPER_P_2KM_PA / (MARS_R_SPEC_ROM_J_KG_K * UPPER_T_2KM_K);
        let z_blend = 1.0 + ((UPPER_RHO_2KM / ideal_rho_2km) - 1.0) * (-dh_2km * 0.0005).exp();
        let rho = (p / (MARS_R_SPEC_ROM_J_KG_K * t)) * z_blend;
        (t, rho)
    }
}

fn rom_lut() -> &'static RomAtmoLut {
    ROM_ATMO.get_or_init(|| {
        let mut temp_k = [0.0_f64; ROM_ATMO_LEN];
        let mut rho_kg_m3 = [0.0_f64; ROM_ATMO_LEN];
        for i in 0..ROM_ATMO_LEN {
            let h = ROM_H_MIN_M + (i as f64) * ROM_DH_M;
            let (t, rho) = eval_profile(h);
            temp_k[i] = t;
            rho_kg_m3[i] = rho;
        }
        RomAtmoLut { temp_k, rho_kg_m3 }
    })
}

//Devuelve (densidad_kg_m3, velocidad_sonido_m_s) desde la tabla ROM de vuelo sin asignaciones
#[inline(always)]
pub fn sample_rom_density_and_sound_speed(altitude_m: f64) -> (f64, f64) {
    let lut = rom_lut();
    let (t, rho) = if altitude_m <= ROM_H_MIN_M {
        (lut.temp_k[0].max(1.0), lut.rho_kg_m3[0].max(0.0))
    } else if altitude_m >= ROM_H_MAX_M {
        let last = ROM_ATMO_LEN - 1;
        (lut.temp_k[last].max(1.0), lut.rho_kg_m3[last].max(0.0))
    } else {
        let f_idx = (altitude_m - ROM_H_MIN_M) * ROM_INV_DH;
        let i0 = (f_idx as usize).min(ROM_ATMO_LEN - 2);
        let i1 = i0 + 1;
        let frac = (f_idx - (i0 as f64)).clamp(0.0, 1.0);
        let t = lut.temp_k[i0] + (lut.temp_k[i1] - lut.temp_k[i0]) * frac;
        let rho = lut.rho_kg_m3[i0] + (lut.rho_kg_m3[i1] - lut.rho_kg_m3[i0]) * frac;
        (t.max(1.0), rho.max(0.0))
    };
    let sound_speed = (MARS_GAMMA_ROM * MARS_R_SPEC_ROM_J_KG_K * t).sqrt().max(1e-3);
    (rho, sound_speed)
}
