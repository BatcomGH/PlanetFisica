//Regímenes aerodinámicos: LUT Rayleigh-Pitot (Newtoniano modificado), flujo molecular libre, bridging de Wilmoth y base drag.

use core::f64::consts::PI;

use crate::config::{AERO_SIGMA_NORMAL, AERO_SIGMA_TANGENTIAL};
use crate::planet::{PlanetConfig, CP_MAX_LUT_LEN};

pub const CP_MAX_LUT_MACH_MIN: f64 = 1.05;
pub const CP_MAX_LUT_MACH_MAX: f64 = 30.0;
const LUT_MACH_MIN: f64 = CP_MAX_LUT_MACH_MIN;
const LUT_MACH_MAX: f64 = CP_MAX_LUT_MACH_MAX;
const LUT_INV_M2_MIN: f64 = 1.0 / (LUT_MACH_MAX * LUT_MACH_MAX);
const LUT_INV_M2_MAX: f64 = 1.0 / (LUT_MACH_MIN * LUT_MACH_MIN);
const LUT_SIZE: usize = 2048;
const LUT_U_STEP: f64 = (LUT_INV_M2_MAX - LUT_INV_M2_MIN) / ((LUT_SIZE - 1) as f64);
const LUT_INV_U_STEP: f64 = 1.0 / LUT_U_STEP;

//Límites de número de Knudsen para la función puente de Wilmoth
const LOG10_KN_CONT: f64 = -2.0;
const LOG10_KN_FM: f64 = 1.0;
const INV_LOG10_KN_SPAN: f64 = 1.0 / (LOG10_KN_FM - LOG10_KN_CONT);

//Evalúa la fórmula analítica exacta de Rayleigh-Pitot para M > 1.0 (evitando singularidades)
#[inline]
pub fn rayleigh_pitot_cp_max_exact(mach: f64, gamma: f64) -> f64 {
    let g = gamma.max(1.01);
    let m = mach.max(LUT_MACH_MIN);
    let m2 = m * m;

    let num1 = (g + 1.0) * (g + 1.0) * m2;
    let den1 = (4.0 * g * m2 - 2.0 * (g - 1.0)).max(1e-12);
    let term1 = (num1 / den1).powf(g / (g - 1.0));
    let term2 = (1.0 - g + 2.0 * g * m2) / (g + 1.0);

    (2.0 / (g * m2)) * (term1 * term2 - 1.0)
}

//Construye la LUT fija de 256 entradas de Cp_max(M) para el gamma específico de un planeta
pub fn build_cp_max_lut_256(gamma: f64) -> ([f64; CP_MAX_LUT_LEN], f64, f64, f64) {
    let g = gamma.max(1.01);
    let m_min = CP_MAX_LUT_MACH_MIN;
    let m_max = CP_MAX_LUT_MACH_MAX;
    let span = (m_max - m_min).max(1e-6);
    let inv_dmach = ((CP_MAX_LUT_LEN - 1) as f64) / span;
    let dmach = span / ((CP_MAX_LUT_LEN - 1) as f64);

    let mut table = [0.0_f64; CP_MAX_LUT_LEN];
    for i in 0..CP_MAX_LUT_LEN {
        let m = m_min + (i as f64) * dmach;
        table[i] = rayleigh_pitot_cp_max_exact(m, g);
    }

    let eps = 1e-5;
    let cp_plus = rayleigh_pitot_cp_max_exact(m_min + eps, g);
    let slope_at_min = (cp_plus - table[0]) / eps;
    (table, m_min, inv_dmach, slope_at_min)
}

//Evalúa Cp_max(M) en O(1) sobre la LUT fija de 256 entradas de PlanetConfig con empalme Hermite C1
#[inline(always)]
pub fn eval_cp_max_lut_256(
    table: &[f64; CP_MAX_LUT_LEN],
    mach_min: f64,
    inv_dmach: f64,
    slope_at_min: f64,
    gamma: f64,
    mach: f64,
) -> f64 {
    let m = mach.max(0.0);
    let m_min = mach_min.max(1.01);
    if m <= m_min {
        let t = m / m_min;
        let t2 = t * t;
        let t3 = t2 * t;
        let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
        let h01 = -2.0 * t3 + 3.0 * t2;
        let h11 = t3 - t2;
        return h00 * 1.0 + h01 * table[0] + h11 * (m_min * slope_at_min);
    }
    if inv_dmach <= 0.0 || m >= CP_MAX_LUT_MACH_MAX {
        return rayleigh_pitot_cp_max_exact(m, gamma);
    }

    let f_idx = (m - m_min) * inv_dmach;
    let i0 = (f_idx as usize).min(CP_MAX_LUT_LEN - 2);
    let frac = (f_idx - (i0 as f64)).clamp(0.0, 1.0);
    table[i0] + (table[i0 + 1] - table[i0]) * frac
}

//Tabla de búsqueda O(1) para Cp_max(M) con empalme Hermite C1 hacia el límite incompresible (Cp_max(0) = 1.0)
#[derive(Debug, Clone)]
pub struct RayleighPitotLut {
    gamma: f64,
    table: Box<[f64; LUT_SIZE]>,
    cp_at_min: f64,
    slope_at_min: f64,
}

impl RayleighPitotLut {
    pub fn from_planet(planet: &PlanetConfig) -> Self {
        Self::new(planet.gamma)
    }

    pub fn new(gamma: f64) -> Self {
        let g = gamma.max(1.01);
        let mut table = Box::new([0.0_f64; LUT_SIZE]);
        //Indexada uniformemente en u = 1 / M^2 (casi lineal en Rayleigh-Pitot, error < 1e-8 en todo el rango)
        for i in 0..LUT_SIZE {
            let u = LUT_INV_M2_MIN + (i as f64) * LUT_U_STEP;
            let m = (1.0 / u).sqrt();
            table[i] = rayleigh_pitot_cp_max_exact(m, g);
        }

        let cp_at_min = table[LUT_SIZE - 1];
        let eps = 1e-5;
        let cp_plus = rayleigh_pitot_cp_max_exact(LUT_MACH_MIN + eps, g);
        let slope_at_min = (cp_plus - cp_at_min) / eps;

        Self {
            gamma: g,
            table,
            cp_at_min,
            slope_at_min,
        }
    }

    #[inline]
    pub fn gamma(&self) -> f64 {
        self.gamma
    }

    //Evalúa Cp_max(M) en tiempo O(1) sin ramas costosas ni NaN para cualquier M >= 0
    #[inline]
    pub fn eval(&self, mach: f64) -> f64 {
        let m = mach.max(0.0);
        if m <= LUT_MACH_MIN {
            //Interpolación cúbica Hermite C1 entre (M=0, Cp=1, dCp/dM=0) y (M=1.05, Cp_min, dCp/dM)
            let t = m / LUT_MACH_MIN;
            let t2 = t * t;
            let t3 = t2 * t;
            let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
            let h01 = -2.0 * t3 + 3.0 * t2;
            let h11 = t3 - t2;
            return h00 * 1.0 + h01 * self.cp_at_min + h11 * (LUT_MACH_MIN * self.slope_at_min);
        }
        if m >= LUT_MACH_MAX {
            return rayleigh_pitot_cp_max_exact(m, self.gamma);
        }

        let u = 1.0 / (m * m);
        let f_idx = (u - LUT_INV_M2_MIN) * LUT_INV_U_STEP;
        let i0 = (f_idx as usize).min(LUT_SIZE - 2);
        let frac = f_idx - (i0 as f64);
        self.table[i0] + (self.table[i0 + 1] - self.table[i0]) * frac
    }
}

//Función puente de Wilmoth en escala log10(Kn): 0.0 en continuo (Kn <= 0.01), 1.0 en molecular libre (Kn >= 10)
#[inline]
pub fn wilmoth_bridging_weight(knudsen: f64) -> f64 {
    let kn_safe = knudsen.max(1e-12);
    let log_kn = kn_safe.log10();
    let u = ((log_kn - LOG10_KN_CONT) * INV_LOG10_KN_SPAN).clamp(0.0, 1.0);
    let s = (0.5 * PI * u).sin();
    s * s
}

//Coeficiente de succión en la base (sotavento, cos_theta <= 0) atenuado en régimen molecular libre
#[inline]
pub fn base_drag_cp(mach: f64, gamma: f64, bridging_weight: f64) -> f64 {
    let g_m2 = (gamma.max(1.01) * mach.max(0.0) * mach.max(0.0)).max(1e-6);
    let suction = (1.0 / g_m2).min(0.25);
    -suction * (1.0 - bridging_weight.clamp(0.0, 1.0))
}

//Coeficientes locales (Cp, Ctau) de un panel expuesto en flujo molecular libre normalizados por q_inf = 0.5 * rho * V^2
#[inline]
pub fn free_molecular_panel_coeffs(
    cos_theta: f64,
    sin_theta: f64,
    speed_ratio_s: f64,
    wall_temp_k: f64,
    ambient_temp_k: f64,
) -> (f64, f64) {
    let c = cos_theta.max(0.0);
    let s = speed_ratio_s.max(1e-6);
    let tw = wall_temp_k.max(1.0);
    let t_inf = ambient_temp_k.max(1.0);

    //El flujo de momento incidente es rho * V^2 = 2 * q_inf (Schaaf & Chambre -> CD_esfera -> ~2.08)
    let cp_fm = 2.0 * (2.0 - AERO_SIGMA_NORMAL) * c * c
        + (AERO_SIGMA_NORMAL / s) * (PI * tw / t_inf).sqrt() * c;
    let ctau_fm = 2.0 * AERO_SIGMA_TANGENTIAL * c * sin_theta.max(0.0);
    (cp_fm, ctau_fm)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rayleigh_pitot_lut_is_smooth_and_matches_exact_hypersonic_limit() {
        for gamma in [1.294, 1.40] {
            let lut = RayleighPitotLut::new(gamma);
            assert!((lut.eval(0.0) - 1.0).abs() < 1e-14);

            //Continuidad alrededor de M = 1.05
            let below = lut.eval(1.05 - 1e-6);
            let above = lut.eval(1.05 + 1e-6);
            assert!((above - below).abs() < 1e-5);

            //Precisión de la LUT frente a la fórmula analítica en M = 15 y M = 20
            for m in [1.5, 3.0, 10.0, 15.0, 20.0, 28.5, 35.0] {
                let exact = rayleigh_pitot_cp_max_exact(m, gamma);
                let approx = lut.eval(m);
                assert!((approx - exact).abs() < 1e-6, "error en LUT para gamma={gamma}, M={m}");
            }
        }
    }

    #[test]
    fn wilmoth_bridging_is_monotonic_between_0_and_1() {
        assert_eq!(wilmoth_bridging_weight(1e-4), 0.0);
        assert_eq!(wilmoth_bridging_weight(0.01), 0.0);
        assert!((wilmoth_bridging_weight(0.316_227_766) - 0.5).abs() < 1e-7);
        assert!((wilmoth_bridging_weight(10.0) - 1.0).abs() < 1e-15);
        assert!((wilmoth_bridging_weight(100.0) - 1.0).abs() < 1e-15);
    }
}
