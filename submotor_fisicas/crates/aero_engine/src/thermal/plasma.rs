//LUT 2D de ionización de Saha para CO2 disociado, distancia de onda de choque (Billig) y blackout RF.

use crate::config::{MARS2020_UHF_FREQ_HZ, MARS_CP_J_KG_K};

const BOLTZMANN_J_K: f64 = 1.380_649e-23;
const ELEMENTARY_CHARGE_C: f64 = 1.602_176_634e-19;
//Prefactor cuántico de Saha (2 * pi * m_e * k_B / h^2)^(3/2) en [m^-3 * K^(-3/2)]
const SAHA_THERMAL_PREFACTOR: f64 = 2.414_684e21;
//Potencial efectivo de primera ionización de mezcla CO2 disociada (C + O + CO, ~12.1 eV)
const CO2_EFFECTIVE_IONIZATION_EV: f64 = 12.1;

const LUT_T_MIN_K: f64 = 1_500.0;
const LUT_T_MAX_K: f64 = 14_000.0;
const LUT_T_STEPS: usize = 64;
const LUT_T_STEP_K: f64 = (LUT_T_MAX_K - LUT_T_MIN_K) / ((LUT_T_STEPS - 1) as f64);
const LUT_INV_T_STEP: f64 = 1.0 / LUT_T_STEP_K;

const LUT_LOG10_P_MIN: f64 = 0.0;
const LUT_LOG10_P_MAX: f64 = 6.0;
const LUT_P_STEPS: usize = 32;
const LUT_LOG10_P_STEP: f64 = (LUT_LOG10_P_MAX - LUT_LOG10_P_MIN) / ((LUT_P_STEPS - 1) as f64);
const LUT_INV_LOG10_P_STEP: f64 = 1.0 / LUT_LOG10_P_STEP;

const LUT_TOTAL_LEN: usize = LUT_T_STEPS * LUT_P_STEPS;
const MIN_LOG10_NE: f64 = 0.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlasmaState {
    pub shock_temp_k: f64,
    pub shock_pressure_pa: f64,
    pub shock_standoff_m: f64,
    pub electron_density_m3: f64,
    pub plasma_freq_hz: f64,
    pub rf_blackout: bool,
}

impl PlasmaState {
    #[inline]
    pub const fn cold(ambient_temp_k: f64, ambient_pressure_pa: f64) -> Self {
        Self {
            shock_temp_k: ambient_temp_k,
            shock_pressure_pa: ambient_pressure_pa,
            shock_standoff_m: 0.0,
            electron_density_m3: 0.0,
            plasma_freq_hz: 0.0,
            rf_blackout: false,
        }
    }
}

//Distancia de separación de la onda de choque frontal según correlación de Billig (PLAN.md §3.6)
#[inline]
pub fn billig_shock_standoff_m(nose_radius_m: f64, mach: f64) -> f64 {
    let r_n = nose_radius_m.max(1e-4);
    let m_clamped = mach.max(1.1);
    0.143 * r_n * (3.24 / (m_clamped * m_clamped)).exp()
}

//Frecuencia de plasma electrónico en Hz para densidad n_e en m^-3 (PLAN.md §3.6)
#[inline]
pub fn plasma_frequency_hz(electron_density_m3: f64) -> f64 {
    8.9787 * electron_density_m3.max(0.0).sqrt()
}

//Estima la temperatura de equilibrio post-choque en CO2 incorporando absorción endotérmica por disociación
#[inline]
pub fn estimate_co2_post_shock_temp_k(ambient_temp_k: f64, rel_speed_m_s: f64) -> f64 {
    let t_inf = ambient_temp_k.max(1.0);
    let v = rel_speed_m_s.max(0.0);
    let t_frozen = t_inf + (0.5 * v * v) / MARS_CP_J_KG_K;
    if t_frozen <= 2_200.0 {
        return t_frozen;
    }
    //Por encima de 2,200 K la disociación CO2 -> CO + O amortigua el crecimiento térmico (~6,600 K a 5.3 km/s)
    let excess = t_frozen - 2_200.0;
    2_200.0 + 5_800.0 * (1.0 - (-excess / 9_500.0).exp()) + 0.085 * excess
}

//Evalúa la densidad electrónica exacta de Saha en equilibrio para gas CO2 disociado [m^-3]
#[inline]
pub fn saha_electron_density_exact_m3(temp_k: f64, pressure_pa: f64) -> f64 {
    let t = temp_k.max(300.0);
    let p = pressure_pa.max(1e-4);
    if t < LUT_T_MIN_K {
        return 0.0;
    }

    let n_tot = (p / (BOLTZMANN_J_K * t)).max(1.0);
    let ion_energy_j = CO2_EFFECTIVE_IONIZATION_EV * ELEMENTARY_CHARGE_C;
    let exponent = (-ion_energy_j / (BOLTZMANN_J_K * t)).max(-700.0);
    let k_saha = 2.0 * SAHA_THERMAL_PREFACTOR * t * t.sqrt() * exponent.exp();

    //Forma libre de cancelación catastrófica para alpha^2 / (1 - alpha) = r
    let r = (k_saha / n_tot).max(0.0);
    if r <= 1e-60 {
        return 0.0;
    }
    let alpha = (2.0 * r) / (r + (r * r + 4.0 * r).sqrt());
    (alpha * n_tot).max(0.0)
}

//Tabla 2D precalculada O(1) de log10(n_e) indexada por (T_shock, log10(P_shock))
#[derive(Debug, Clone)]
pub struct SahaPlasmaLut {
    log10_ne_grid: Box<[f64; LUT_TOTAL_LEN]>,
    antenna_freq_hz: f64,
}

impl SahaPlasmaLut {
    pub fn new(antenna_freq_hz: f64) -> Self {
        let mut grid = Box::new([MIN_LOG10_NE; LUT_TOTAL_LEN]);
        for it in 0..LUT_T_STEPS {
            let t = LUT_T_MIN_K + (it as f64) * LUT_T_STEP_K;
            for ip in 0..LUT_P_STEPS {
                let log_p = LUT_LOG10_P_MIN + (ip as f64) * LUT_LOG10_P_STEP;
                let p = 10.0_f64.powf(log_p);
                let ne = saha_electron_density_exact_m3(t, p);
                grid[it * LUT_P_STEPS + ip] = if ne > 1.0 { ne.log10() } else { MIN_LOG10_NE };
            }
        }
        Self {
            log10_ne_grid: grid,
            antenna_freq_hz: antenna_freq_hz.max(1.0),
        }
    }

    pub fn mars2020_uhf() -> Self {
        Self::new(MARS2020_UHF_FREQ_HZ)
    }

    #[inline]
    pub fn antenna_freq_hz(&self) -> f64 {
        self.antenna_freq_hz
    }

    #[inline]
    pub fn set_antenna_freq_hz(&mut self, freq_hz: f64) {
        self.antenna_freq_hz = freq_hz.max(1.0);
    }

    //Interpolación bilineal O(1) sobre la malla precalculada de log10(n_e)
    #[inline]
    pub fn lookup_electron_density_m3(&self, shock_temp_k: f64, shock_pressure_pa: f64) -> f64 {
        if shock_temp_k <= LUT_T_MIN_K || shock_pressure_pa <= 0.0 {
            return 0.0;
        }
        let ft = ((shock_temp_k - LUT_T_MIN_K) * LUT_INV_T_STEP).clamp(0.0, (LUT_T_STEPS - 1) as f64);
        let log_p = shock_pressure_pa.max(1.0).log10();
        let fp = ((log_p - LUT_LOG10_P_MIN) * LUT_INV_LOG10_P_STEP).clamp(0.0, (LUT_P_STEPS - 1) as f64);

        let it0 = (ft as usize).min(LUT_T_STEPS - 2);
        let ip0 = (fp as usize).min(LUT_P_STEPS - 2);
        let dt = ft - (it0 as f64);
        let dp = fp - (ip0 as f64);

        let row0 = it0 * LUT_P_STEPS;
        let row1 = (it0 + 1) * LUT_P_STEPS;
        let v00 = self.log10_ne_grid[row0 + ip0];
        let v01 = self.log10_ne_grid[row0 + ip0 + 1];
        let v10 = self.log10_ne_grid[row1 + ip0];
        let v11 = self.log10_ne_grid[row1 + ip0 + 1];

        let v0 = v00 + (v01 - v00) * dp;
        let v1 = v10 + (v11 - v10) * dp;
        let log_ne = v0 + (v1 - v0) * dt;
        if log_ne <= MIN_LOG10_NE + 1e-6 {
            0.0
        } else {
            10.0_f64.powf(log_ne)
        }
    }

    //Evalúa el estado completo de la capa de choque y condición booleana de blackout RF
    #[inline]
    pub fn evaluate_state(
        &self,
        nose_radius_m: f64,
        ambient_temp_k: f64,
        ambient_pressure_pa: f64,
        dynamic_pressure_pa: f64,
        cp_max: f64,
        rel_speed_m_s: f64,
        mach: f64,
    ) -> PlasmaState {
        let p_amb = ambient_pressure_pa.max(0.0);
        let t_amb = ambient_temp_k.max(1.0);
        if mach <= 1.05 || dynamic_pressure_pa <= 1e-3 {
            return PlasmaState::cold(t_amb, p_amb);
        }

        let p_shock = p_amb + cp_max.max(0.0) * dynamic_pressure_pa;
        let t_shock = estimate_co2_post_shock_temp_k(t_amb, rel_speed_m_s);
        let standoff = billig_shock_standoff_m(nose_radius_m, mach);
        let ne = self.lookup_electron_density_m3(t_shock, p_shock);
        let fp = plasma_frequency_hz(ne);
        let blackout = fp >= self.antenna_freq_hz;

        PlasmaState {
            shock_temp_k: t_shock,
            shock_pressure_pa: p_shock,
            shock_standoff_m: standoff,
            electron_density_m3: ne,
            plasma_freq_hz: fp,
            rf_blackout: blackout,
        }
    }
}

impl Default for SahaPlasmaLut {
    fn default() -> Self {
        Self::mars2020_uhf()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::MARS2020_NOSE_RADIUS_M;

    #[test]
    fn triggers_rf_blackout_at_hypersonic_peak_and_clears_at_low_supersonic() {
        let lut = SahaPlasmaLut::mars2020_uhf();

        //Pico hipersónico Mars 2020 (~5,000 m/s, q ~ 15 kPa, M ~ 24)
        let peak = lut.evaluate_state(MARS2020_NOSE_RADIUS_M, 180.0, 40.0, 15_000.0, 1.87, 5_000.0, 24.0);
        assert!(peak.rf_blackout);
        assert!(peak.plasma_freq_hz > MARS2020_UHF_FREQ_HZ);
        assert!(peak.shock_standoff_m > 0.15 && peak.shock_standoff_m < 0.20);

        //Fase previa a despliegue de paracaídas (M = 1.8, V = 400 m/s) -> sin ionización ni blackout
        let deploy = lut.evaluate_state(MARS2020_NOSE_RADIUS_M, 215.0, 450.0, 650.0, 1.55, 400.0, 1.8);
        assert!(!deploy.rf_blackout);
        assert_eq!(deploy.electron_density_m3, 0.0);
    }
}
