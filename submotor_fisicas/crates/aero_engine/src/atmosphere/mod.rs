//Modelo atmosférico marciano: perfil post-vuelo de Jezero (-2.5 a +2 km MOLA) + modelo analítico hasta 130 km.

pub mod dryden;
pub mod wind;

use core::f64::consts::PI;

use crate::config::{
    JEZERO_LANDING_MOLA_ELEV_M, MARS_GAMMA, MARS_MU, MARS_RADIUS_MEAN_M, MARS_R_SPEC_J_KG_K,
};

//Tabla post-vuelo NASA/AIAA sobre Cráter Jezero (marte_sup_mars2020.md §3, paso uniforme de 500 m)
pub const JEZERO_TABLE_MIN_MOLA_M: f64 = -2_500.0;
pub const JEZERO_TABLE_MAX_MOLA_M: f64 = 2_000.0;
pub const JEZERO_TABLE_STEP_M: f64 = 500.0;
pub const JEZERO_TABLE_INV_STEP: f64 = 1.0 / JEZERO_TABLE_STEP_M;

pub const JEZERO_TEMP_K: [f64; 10] = [
    235.30, 232.69, 230.09, 227.61, 225.43, 223.36, 221.42, 219.74, 218.52, 217.88,
];
pub const JEZERO_PRESSURE_PA: [f64; 10] = [
    724.7, 695.1, 666.4, 638.5, 611.6, 585.6, 560.5, 536.2, 512.9, 490.5,
];
pub const JEZERO_DENSITY_KG_M3: [f64; 10] = [
    0.01614, 0.01566, 0.01518, 0.01470, 0.01422, 0.01374, 0.01327, 0.01279, 0.01230, 0.01180,
];

//Constantes del modelo analítico superior (marte.md §2) ancladas con continuidad C0 en +2 km y +7 km MOLA
const UPPER_LAPSE_LOW_K_M: f64 = 0.000_998;
const UPPER_LAPSE_HIGH_K_M: f64 = 0.002_22;
const UPPER_PRESSURE_DECAY_1_M: f64 = 0.000_09;
const UPPER_KINK_MOLA_M: f64 = 7_000.0;
const UPPER_TEMP_AT_2KM_K: f64 = 217.88;
const UPPER_PRESSURE_AT_2KM_PA: f64 = 490.5;
const UPPER_DENSITY_AT_2KM_KG_M3: f64 = 0.01180;
const UPPER_TEMP_AT_7KM_K: f64 =
    UPPER_TEMP_AT_2KM_K - UPPER_LAPSE_LOW_K_M * (UPPER_KINK_MOLA_M - JEZERO_TABLE_MAX_MOLA_M);
const MARS_MIN_TEMP_K: f64 = 130.0;

//Continuación hidrostática suave bajo -2,500 m MOLA (p. ej. Octavia E. Butler en -2,569 m)
const SUB_FLOOR_LAPSE_K_M: f64 = (232.69 - 235.30) / 500.0;
const SUB_FLOOR_PRESSURE_DECAY_1_M: f64 = 0.000_083_4;

//Constantes de la ley de Sutherland para CO2 marciano (marte.md §2)
const SUTHERLAND_MU0_PA_S: f64 = 1.48e-5;
const SUTHERLAND_T0_K: f64 = 293.15;
const SUTHERLAND_S_K: f64 = 240.0;

const MIN_TEMP_GUARD_K: f64 = 1.0;
const MIN_SOUND_SPEED_GUARD_M_S: f64 = 1e-3;
const MIN_DENSITY_GUARD_KG_M3: f64 = 1e-18;
const MAX_KNUDSEN_CAP: f64 = 1e12;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AtmosphereSample {
    pub altitude_mola_m: f64,
    pub temperature_k: f64,
    pub pressure_pa: f64,
    pub density_kg_m3: f64,
    pub speed_of_sound_m_s: f64,
    pub dynamic_viscosity_pa_s: f64,
    pub mean_free_path_m: f64,
    pub knudsen: f64,
    pub gravity_m_s2: f64,
}

//Gravedad marciana variable con altitud sobre el radio medio MOLA: g(h) = mu / (R_mean + h)^2
#[inline]
pub fn gravity_mola(altitude_mola_m: f64) -> f64 {
    let r = (MARS_RADIUS_MEAN_M + altitude_mola_m).max(1.0);
    MARS_MU / (r * r)
}

//Velocidad del sonido local a(T) = sqrt(gamma * R_spec * T) con guardas explícitas
#[inline]
pub fn speed_of_sound(temperature_k: f64) -> f64 {
    let t = temperature_k.max(MIN_TEMP_GUARD_K);
    (MARS_GAMMA * MARS_R_SPEC_J_KG_K * t)
        .sqrt()
        .max(MIN_SOUND_SPEED_GUARD_M_S)
}

//Viscosidad dinámica mediante ley de Sutherland para CO2 marciano (Pa*s)
#[inline]
pub fn dynamic_viscosity_co2(temperature_k: f64) -> f64 {
    let t = temperature_k.max(MIN_TEMP_GUARD_K);
    let ratio = t / SUTHERLAND_T0_K;
    SUTHERLAND_MU0_PA_S * ratio * ratio.sqrt() * ((SUTHERLAND_T0_K + SUTHERLAND_S_K) / (t + SUTHERLAND_S_K))
}

//Recorrido libre medio molecular lambda (m) con guarda para vacío
#[inline]
pub fn mean_free_path(dynamic_viscosity_pa_s: f64, density_kg_m3: f64, temperature_k: f64) -> f64 {
    let rho = density_kg_m3.max(0.0);
    if rho <= MIN_DENSITY_GUARD_KG_M3 {
        return MAX_KNUDSEN_CAP;
    }
    let t = temperature_k.max(MIN_TEMP_GUARD_K);
    (dynamic_viscosity_pa_s / rho) * (PI / (2.0 * MARS_R_SPEC_J_KG_K * t)).sqrt()
}

//Número de Knudsen Kn = lambda / L_ref acotado para evitar NaN o Inf
#[inline]
pub fn knudsen_number(mean_free_path_m: f64, ref_length_m: f64) -> f64 {
    let l_ref = ref_length_m.max(1e-6);
    (mean_free_path_m / l_ref).min(MAX_KNUDSEN_CAP)
}

//Evalúa el perfil atmosférico marciano completo con continuidad C0 desde -3 km hasta 130+ km MOLA
#[inline]
pub fn sample_atmosphere_mola(altitude_mola_m: f64, ref_length_m: f64) -> AtmosphereSample {
    let (temp_k, pressure_pa, density_kg_m3) = if altitude_mola_m < JEZERO_TABLE_MIN_MOLA_M {
        let dh = altitude_mola_m - JEZERO_TABLE_MIN_MOLA_M;
        let t = (JEZERO_TEMP_K[0] + SUB_FLOOR_LAPSE_K_M * dh).max(MIN_TEMP_GUARD_K);
        let p = JEZERO_PRESSURE_PA[0] * (-SUB_FLOOR_PRESSURE_DECAY_1_M * dh).exp();
        let rho = JEZERO_DENSITY_KG_M3[0] * (p / JEZERO_PRESSURE_PA[0]) * (JEZERO_TEMP_K[0] / t);
        (t, p, rho)
    } else if altitude_mola_m <= JEZERO_TABLE_MAX_MOLA_M {
        let f_idx = (altitude_mola_m - JEZERO_TABLE_MIN_MOLA_M) * JEZERO_TABLE_INV_STEP;
        let i0 = (f_idx as usize).min(JEZERO_TEMP_K.len() - 2);
        let i1 = i0 + 1;
        let frac = (f_idx - (i0 as f64)).clamp(0.0, 1.0);

        let t = JEZERO_TEMP_K[i0] + (JEZERO_TEMP_K[i1] - JEZERO_TEMP_K[i0]) * frac;
        let p = JEZERO_PRESSURE_PA[i0] + (JEZERO_PRESSURE_PA[i1] - JEZERO_PRESSURE_PA[i0]) * frac;
        let rho = JEZERO_DENSITY_KG_M3[i0]
            + (JEZERO_DENSITY_KG_M3[i1] - JEZERO_DENSITY_KG_M3[i0]) * frac;
        (t, p, rho)
    } else {
        let dh_2km = altitude_mola_m - JEZERO_TABLE_MAX_MOLA_M;
        let raw_t = if altitude_mola_m <= UPPER_KINK_MOLA_M {
            UPPER_TEMP_AT_2KM_K - UPPER_LAPSE_LOW_K_M * dh_2km
        } else {
            UPPER_TEMP_AT_7KM_K - UPPER_LAPSE_HIGH_K_M * (altitude_mola_m - UPPER_KINK_MOLA_M)
        };
        let t = raw_t.max(MARS_MIN_TEMP_K);
        let p = UPPER_PRESSURE_AT_2KM_PA * (-UPPER_PRESSURE_DECAY_1_M * dh_2km).exp();

        //Ajuste suave del factor de compresibilidad en el empalme de +2 km para garantizar C0 exacto en rho
        let ideal_rho_2km = UPPER_PRESSURE_AT_2KM_PA / (MARS_R_SPEC_J_KG_K * UPPER_TEMP_AT_2KM_K);
        let z_blend = 1.0 + ((UPPER_DENSITY_AT_2KM_KG_M3 / ideal_rho_2km) - 1.0) * (-dh_2km * 0.0005).exp();
        let rho = (p / (MARS_R_SPEC_J_KG_K * t)) * z_blend;
        (t, p, rho)
    };

    let t_safe = temp_k.max(MIN_TEMP_GUARD_K);
    let p_safe = pressure_pa.max(0.0);
    let rho_safe = density_kg_m3.max(0.0);
    let a = speed_of_sound(t_safe);
    let mu_visc = dynamic_viscosity_co2(t_safe);
    let lambda = mean_free_path(mu_visc, rho_safe, t_safe);
    let kn = knudsen_number(lambda, ref_length_m);
    let g = gravity_mola(altitude_mola_m);

    AtmosphereSample {
        altitude_mola_m,
        temperature_k: t_safe,
        pressure_pa: p_safe,
        density_kg_m3: rho_safe,
        speed_of_sound_m_s: a,
        dynamic_viscosity_pa_s: mu_visc,
        mean_free_path_m: lambda,
        knudsen: kn,
        gravity_m_s2: g,
    }
}

//Evalúa la atmósfera usando altitud AGL sobre el sitio de aterrizaje Octavia E. Butler (-2,569 m MOLA)
#[inline]
pub fn sample_atmosphere_jezero_agl(altitude_agl_m: f64, ref_length_m: f64) -> AtmosphereSample {
    sample_atmosphere_mola(JEZERO_LANDING_MOLA_ELEV_M + altitude_agl_m, ref_length_m)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::MARS2020_DIAMETER_M;

    #[test]
    fn sweep_minus_3km_to_130km_is_finite_and_c0_continuous() {
        let step = 10.0;
        let mut h = -3_000.0;
        let mut prev = sample_atmosphere_mola(h, MARS2020_DIAMETER_M);

        while h <= 130_000.0 {
            let cur = sample_atmosphere_mola(h, MARS2020_DIAMETER_M);
            assert!(cur.temperature_k.is_finite() && cur.temperature_k >= MARS_MIN_TEMP_K);
            assert!(cur.pressure_pa.is_finite() && cur.pressure_pa > 0.0);
            assert!(cur.density_kg_m3.is_finite() && cur.density_kg_m3 > 0.0);
            assert!(cur.speed_of_sound_m_s.is_finite() && cur.speed_of_sound_m_s > 100.0);
            assert!(cur.dynamic_viscosity_pa_s.is_finite() && cur.dynamic_viscosity_pa_s > 0.0);
            assert!(cur.mean_free_path_m.is_finite() && cur.mean_free_path_m > 0.0);
            assert!(cur.knudsen.is_finite() && cur.knudsen > 0.0);
            assert!(cur.gravity_m_s2.is_finite() && cur.gravity_m_s2 > 3.0);

            if h > -3_000.0 {
                //Presión estrictamente decreciente con la altitud
                assert!(cur.pressure_pa <= prev.pressure_pa, "presión creció en h={h}");
                //Continuidad C0 en pasos de 10 m (incluyendo uniones en -2.5 km, +2 km y +7 km)
                let rel_dt = (cur.temperature_k - prev.temperature_k).abs() / prev.temperature_k;
                let rel_dp = (cur.pressure_pa - prev.pressure_pa).abs() / prev.pressure_pa;
                let rel_drho = (cur.density_kg_m3 - prev.density_kg_m3).abs() / prev.density_kg_m3;
                assert!(rel_dt < 0.005, "salto de temperatura en h={h}: {rel_dt}");
                assert!(rel_dp < 0.005, "salto de presión en h={h}: {rel_dp}");
                assert!(rel_drho < 0.005, "salto de densidad en h={h}: {rel_drho}");
            }

            prev = cur;
            h += step;
        }
    }

    #[test]
    fn matches_jezero_datum_and_upper_atmosphere_physics() {
        let datum = sample_atmosphere_mola(0.0, MARS2020_DIAMETER_M);
        assert!((datum.temperature_k - 223.36).abs() < 1e-12);
        assert!((datum.pressure_pa - 585.6).abs() < 1e-12);
        assert!((datum.density_kg_m3 - 0.01374).abs() < 1e-12);
        assert!((datum.gravity_m_s2 - 3.727_88).abs() < 0.01);

        let entry = sample_atmosphere_jezero_agl(125_000.0, MARS2020_DIAMETER_M);
        //A 125 km AGL la atmósfera entra en régimen de transición enrarecido (Kn > 0.01)
        assert!(entry.knudsen > 0.01 && entry.knudsen < 1.0);
        assert!(entry.gravity_m_s2 < datum.gravity_m_s2);
    }
}
