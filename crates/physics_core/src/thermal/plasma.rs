//LUT 2D de ionización de Saha parametrizada por PlanetConfig, onda de choque (Billig) y blackout RF.

use crate::planet::{PlanetConfig, SAHA_P_LEN, SAHA_T_LEN};

const BOLTZMANN_J_K: f64 = 1.380_649e-23;
const ELEMENTARY_CHARGE_C: f64 = 1.602_176_634e-19;
//Prefactor cuántico de Saha (2 * pi * m_e * k_B / h^2)^(3/2) en [m^-3 * K^(-3/2)]
const SAHA_THERMAL_PREFACTOR: f64 = 2.414_684e21;

pub const SAHA_T_MIN_K: f64 = 1_500.0;
pub const SAHA_T_MAX_K: f64 = 14_000.0;
const SAHA_T_STEP_K: f64 = (SAHA_T_MAX_K - SAHA_T_MIN_K) / ((SAHA_T_LEN - 1) as f64);
const SAHA_INV_T_STEP: f64 = 1.0 / SAHA_T_STEP_K;

pub const SAHA_LOG10_P_MIN: f64 = 0.0;
pub const SAHA_LOG10_P_MAX: f64 = 6.0;
const SAHA_LOG10_P_STEP: f64 = (SAHA_LOG10_P_MAX - SAHA_LOG10_P_MIN) / ((SAHA_P_LEN - 1) as f64);
const SAHA_INV_LOG10_P_STEP: f64 = 1.0 / SAHA_LOG10_P_STEP;

const SAHA_TOTAL_LEN: usize = SAHA_T_LEN * SAHA_P_LEN;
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

//Distancia de separación de la onda de choque frontal según correlación de Billig
#[inline(always)]
pub fn billig_shock_standoff_m(nose_radius_m: f64, mach: f64) -> f64 {
    let r_n = nose_radius_m.max(1e-4);
    let m_clamped = mach.max(1.1);
    0.143 * r_n * (3.24 / (m_clamped * m_clamped)).exp()
}

//Frecuencia de plasma electrónico en Hz para densidad n_e en m^-3
#[inline(always)]
pub fn plasma_frequency_hz(electron_density_m3: f64) -> f64 {
    8.9787 * electron_density_m3.max(0.0).sqrt()
}

//Temperatura de equilibrio post-choque parametrizada por calor específico y disociación del gas
#[inline(always)]
pub fn estimate_post_shock_temp_k(
    ambient_temp_k: f64,
    rel_speed_m_s: f64,
    cp_j_kg_k: f64,
    dissoc_temp_k: f64,
    dissoc_amp_k: f64,
    dissoc_scale_k: f64,
    dissoc_slope: f64,
) -> f64 {
    let t_inf = ambient_temp_k.max(1.0);
    let v = rel_speed_m_s.max(0.0);
    let cp = cp_j_kg_k.max(1.0);
    let t_frozen = t_inf + (0.5 * v * v) / cp;
    if dissoc_temp_k <= 0.0 || t_frozen <= dissoc_temp_k {
        return t_frozen;
    }
    let excess = t_frozen - dissoc_temp_k;
    let scale = dissoc_scale_k.max(1.0);
    dissoc_temp_k + dissoc_amp_k * (1.0 - (-excess / scale).exp()) + dissoc_slope * excess
}

//Evalúa la densidad electrónica exacta de Saha en equilibrio para cualquier gas [m^-3]
#[inline]
pub fn saha_electron_density_for_gas_m3(
    temp_k: f64,
    pressure_pa: f64,
    ionization_energy_ev: f64,
) -> f64 {
    let t = temp_k.max(300.0);
    let p = pressure_pa.max(1e-4);
    if t < SAHA_T_MIN_K || ionization_energy_ev <= 0.0 {
        return 0.0;
    }

    let n_tot = (p / (BOLTZMANN_J_K * t)).max(1.0);
    let ion_energy_j = ionization_energy_ev * ELEMENTARY_CHARGE_C;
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

//Precalcula la LUT 2D de densidad electrónica n_e [m^-3] en la rejilla fija de PlanetConfig
pub fn build_planet_saha_ne_lut(ionization_energy_ev: f64) -> [f64; SAHA_TOTAL_LEN] {
    let mut grid = [0.0_f64; SAHA_TOTAL_LEN];
    if ionization_energy_ev <= 0.0 {
        return grid;
    }
    for it in 0..SAHA_T_LEN {
        let t = SAHA_T_MIN_K + (it as f64) * SAHA_T_STEP_K;
        for ip in 0..SAHA_P_LEN {
            let log_p = SAHA_LOG10_P_MIN + (ip as f64) * SAHA_LOG10_P_STEP;
            let p = 10.0_f64.powf(log_p);
            grid[it * SAHA_P_LEN + ip] =
                saha_electron_density_for_gas_m3(t, p, ionization_energy_ev);
        }
    }
    grid
}

//Interpola bilinealmente en escala log10(n_e) directamente sobre una LUT planetaria de n_e [m^-3]
#[inline]
pub fn lookup_saha_ne_from_grid(
    ne_grid: &[f64; SAHA_TOTAL_LEN],
    shock_temp_k: f64,
    shock_pressure_pa: f64,
) -> f64 {
    if shock_temp_k <= SAHA_T_MIN_K || shock_pressure_pa <= 0.0 {
        return 0.0;
    }
    let ft = ((shock_temp_k - SAHA_T_MIN_K) * SAHA_INV_T_STEP).clamp(0.0, (SAHA_T_LEN - 1) as f64);
    let log_p = shock_pressure_pa.max(1.0).log10();
    let fp = ((log_p - SAHA_LOG10_P_MIN) * SAHA_INV_LOG10_P_STEP)
        .clamp(0.0, (SAHA_P_LEN - 1) as f64);

    let it0 = (ft as usize).min(SAHA_T_LEN - 2);
    let ip0 = (fp as usize).min(SAHA_P_LEN - 2);
    let dt = ft - (it0 as f64);
    let dp = fp - (ip0 as f64);

    let row0 = it0 * SAHA_P_LEN;
    let row1 = (it0 + 1) * SAHA_P_LEN;
    let to_log = |ne: f64| if ne > 1.0 { ne.log10() } else { MIN_LOG10_NE };
    let v00 = to_log(ne_grid[row0 + ip0]);
    let v01 = to_log(ne_grid[row0 + ip0 + 1]);
    let v10 = to_log(ne_grid[row1 + ip0]);
    let v11 = to_log(ne_grid[row1 + ip0 + 1]);

    let v0 = v00 + (v01 - v00) * dp;
    let v1 = v10 + (v11 - v10) * dp;
    let log_ne = v0 + (v1 - v0) * dt;
    if log_ne <= MIN_LOG10_NE + 1e-6 {
        0.0
    } else {
        10.0_f64.powf(log_ne)
    }
}

//Tabla 2D precalculada O(1) de log10(n_e) en stack sin asignaciones de heap
#[derive(Debug, Clone)]
pub struct SahaPlasmaLut {
    log10_ne_grid: [f64; SAHA_TOTAL_LEN],
    antenna_freq_hz: f64,
    has_atmosphere: bool,
    cp_j_kg_k: f64,
    dissoc_temp_k: f64,
    dissoc_amp_k: f64,
    dissoc_scale_k: f64,
    dissoc_slope: f64,
}

impl SahaPlasmaLut {
    //Construye la caché log10(n_e) una sola vez al inicializar desde PlanetConfig
    pub fn from_planet(planet: &PlanetConfig, antenna_freq_hz: f64) -> Self {
        let mut grid = [MIN_LOG10_NE; SAHA_TOTAL_LEN];
        if planet.has_atmosphere {
            for i in 0..SAHA_TOTAL_LEN {
                let ne = planet.saha_ne_lut[i];
                grid[i] = if ne > 1.0 { ne.log10() } else { MIN_LOG10_NE };
            }
        }
        Self {
            log10_ne_grid: grid,
            antenna_freq_hz: antenna_freq_hz.max(1.0),
            has_atmosphere: planet.has_atmosphere,
            cp_j_kg_k: planet.cp_j_kg_k(),
            dissoc_temp_k: planet.post_shock_dissoc_temp_k,
            dissoc_amp_k: planet.post_shock_dissoc_amp_k,
            dissoc_scale_k: planet.post_shock_dissoc_scale_k,
            dissoc_slope: planet.post_shock_dissoc_slope,
        }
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
        if !self.has_atmosphere || shock_temp_k <= SAHA_T_MIN_K || shock_pressure_pa <= 0.0 {
            return 0.0;
        }
        let ft = ((shock_temp_k - SAHA_T_MIN_K) * SAHA_INV_T_STEP)
            .clamp(0.0, (SAHA_T_LEN - 1) as f64);
        let log_p = shock_pressure_pa.max(1.0).log10();
        let fp = ((log_p - SAHA_LOG10_P_MIN) * SAHA_INV_LOG10_P_STEP)
            .clamp(0.0, (SAHA_P_LEN - 1) as f64);

        let it0 = (ft as usize).min(SAHA_T_LEN - 2);
        let ip0 = (fp as usize).min(SAHA_P_LEN - 2);
        let dt = ft - (it0 as f64);
        let dp = fp - (ip0 as f64);

        let row0 = it0 * SAHA_P_LEN;
        let row1 = (it0 + 1) * SAHA_P_LEN;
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
        if !self.has_atmosphere || mach <= 1.05 || dynamic_pressure_pa <= 1e-3 {
            return PlasmaState::cold(t_amb, p_amb);
        }

        let p_shock = p_amb + cp_max.max(0.0) * dynamic_pressure_pa;
        let t_shock = estimate_post_shock_temp_k(
            t_amb,
            rel_speed_m_s,
            self.cp_j_kg_k,
            self.dissoc_temp_k,
            self.dissoc_amp_k,
            self.dissoc_scale_k,
            self.dissoc_slope,
        );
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atmosphere::wind::WindProfile;
    use crate::planet::{BekkerWongParams, PlanetRawParams, ATMO_LUT_LEN, TERRAIN_MATERIAL_COUNT};

    #[test]
    fn triggers_rf_blackout_at_hypersonic_peak_and_clears_at_low_supersonic() {
        let planet = PlanetConfig::from_raw(PlanetRawParams {
            mu: 4.0e13,
            r_eq: 3_400_000.0,
            r_mean: 3_400_000.0,
            landing_elev_m: 0.0,
            j2: 0.0,
            omega_vec_mcmf: [0.0, 0.0, 0.0],
            landing_lat_deg: 0.0,
            has_atmosphere: true,
            r_spec: 191.84,
            gamma: 1.294,
            k_sutton_graves: 1.9e-4,
            sutherland_mu0: 1.48e-5,
            sutherland_t0: 293.15,
            sutherland_s: 240.0,
            h_min: 0.0,
            dh: 500.0,
            lut_temp: [200.0; ATMO_LUT_LEN],
            lut_pressure: [500.0; ATMO_LUT_LEN],
            lut_rho: [0.013; ATMO_LUT_LEN],
            ionization_energy_ev: 12.1,
            shock_rad_coeff: 1.8e3,
            shock_rad_vel_threshold_m_s: 3_200.0,
            post_shock_dissoc_temp_k: 2_200.0,
            post_shock_dissoc_amp_k: 5_800.0,
            post_shock_dissoc_scale_k: 9_500.0,
            post_shock_dissoc_slope: 0.085,
            plasma_rgb: [1.0, 0.38, 0.18],
            wind_profile: WindProfile::calm(0.0),
            terrain_materials: [BekkerWongParams::rigid_rock(); TERRAIN_MATERIAL_COUNT],
        });
        let antenna_hz = 401.58e6;
        let nose_radius_m = 1.125;
        let lut = SahaPlasmaLut::from_planet(&planet, antenna_hz);

        //Pico hipersónico (~5,000 m/s, q ~ 15 kPa, M ~ 24)
        let peak = lut.evaluate_state(nose_radius_m, 180.0, 40.0, 15_000.0, 1.87, 5_000.0, 24.0);
        assert!(peak.rf_blackout);
        assert!(peak.plasma_freq_hz > antenna_hz);
        assert!(peak.shock_standoff_m > 0.15 && peak.shock_standoff_m < 0.20);

        //Fase subsónica/supersónica baja (M = 1.8, V = 400 m/s) sin ionización ni blackout
        let deploy = lut.evaluate_state(nose_radius_m, 215.0, 450.0, 650.0, 1.55, 400.0, 1.8);
        assert!(!deploy.rf_blackout);
        assert_eq!(deploy.electron_density_m3, 0.0);
    }
}
