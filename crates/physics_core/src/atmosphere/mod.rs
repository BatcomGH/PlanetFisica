//Modelo atmosférico universal guiado por PlanetConfig con indexación O(1) y bypass de vacío.

pub mod dryden;
pub mod wind;

use core::f64::consts::PI;

use crate::planet::PlanetConfig;

const MIN_TEMP_GUARD_K: f64 = 1.0;
const MIN_SOUND_SPEED_GUARD_M_S: f64 = 1e-3;
const MIN_DENSITY_GUARD_KG_M3: f64 = 1e-18;
const MAX_KNUDSEN_CAP: f64 = 1e12;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AtmosphereSample {
    pub altitude_datum_m: f64,
    pub temperature_k: f64,
    pub pressure_pa: f64,
    pub density_kg_m3: f64,
    pub speed_of_sound_m_s: f64,
    pub dynamic_viscosity_pa_s: f64,
    pub mean_free_path_m: f64,
    pub knudsen: f64,
    pub gravity_m_s2: f64,
}

//Velocidad del sonido local a(T) = sqrt(gamma * R_spec * T) para el gas del planeta
#[inline(always)]
pub fn speed_of_sound_for_planet(planet: &PlanetConfig, temperature_k: f64) -> f64 {
    if !planet.has_atmosphere {
        return MIN_SOUND_SPEED_GUARD_M_S;
    }
    let t = temperature_k.max(MIN_TEMP_GUARD_K);
    let g = planet.gamma.max(1.01);
    let r = planet.r_spec.max(1e-6);
    (g * r * t).sqrt().max(MIN_SOUND_SPEED_GUARD_M_S)
}

//Viscosidad dinámica mediante ley de Sutherland parametrizada por PlanetConfig (Pa*s)
#[inline(always)]
pub fn dynamic_viscosity_for_planet(planet: &PlanetConfig, temperature_k: f64) -> f64 {
    if !planet.has_atmosphere || planet.sutherland_mu0 <= 0.0 {
        return 0.0;
    }
    let t = temperature_k.max(MIN_TEMP_GUARD_K);
    let t0 = planet.sutherland_t0.max(MIN_TEMP_GUARD_K);
    let s = planet.sutherland_s.max(0.0);
    let ratio = t / t0;
    planet.sutherland_mu0 * ratio * ratio.sqrt() * ((t0 + s) / (t + s).max(1e-6))
}

//Recorrido libre medio molecular lambda (m) parametrizado por PlanetConfig con guarda para vacío
#[inline(always)]
pub fn mean_free_path_for_planet(
    planet: &PlanetConfig,
    dynamic_viscosity_pa_s: f64,
    density_kg_m3: f64,
    temperature_k: f64,
) -> f64 {
    let rho = density_kg_m3.max(0.0);
    if !planet.has_atmosphere || rho <= MIN_DENSITY_GUARD_KG_M3 || planet.r_spec <= 1e-6 {
        return MAX_KNUDSEN_CAP;
    }
    let t = temperature_k.max(MIN_TEMP_GUARD_K);
    (dynamic_viscosity_pa_s / rho) * (PI / (2.0 * planet.r_spec * t)).sqrt()
}

//Número de Knudsen Kn = lambda / L_ref acotado para evitar NaN o Inf
#[inline(always)]
pub fn knudsen_number(mean_free_path_m: f64, ref_length_m: f64) -> f64 {
    let l_ref = ref_length_m.max(1e-6);
    (mean_free_path_m / l_ref).min(MAX_KNUDSEN_CAP)
}

//Evalúa la atmósfera de cualquier PlanetConfig en O(1) con bypass inmediato en vacío
#[inline(always)]
pub fn sample_atmosphere(
    planet: &PlanetConfig,
    altitude_m: f64,
    ref_length_m: f64,
) -> AtmosphereSample {
    let g = planet.gravity_radial_mag(altitude_m);
    if !planet.has_atmosphere {
        return AtmosphereSample {
            altitude_datum_m: altitude_m,
            temperature_k: planet.lut_temp[0].max(MIN_TEMP_GUARD_K),
            pressure_pa: 0.0,
            density_kg_m3: 0.0,
            speed_of_sound_m_s: MIN_SOUND_SPEED_GUARD_M_S,
            dynamic_viscosity_pa_s: 0.0,
            mean_free_path_m: MAX_KNUDSEN_CAP,
            knudsen: MAX_KNUDSEN_CAP,
            gravity_m_s2: g,
        };
    }

    let (t_safe, p_safe, rho_safe) = planet.sample_atmo_lut_t_p_rho(altitude_m);
    let a = speed_of_sound_for_planet(planet, t_safe);
    let mu_visc = dynamic_viscosity_for_planet(planet, t_safe);
    let lambda = mean_free_path_for_planet(planet, mu_visc, rho_safe, t_safe);
    let kn = knudsen_number(lambda, ref_length_m);

    AtmosphereSample {
        altitude_datum_m: altitude_m,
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

//Evalúa la atmósfera de un planeta aplicando un factor físico de densidad/presión (0.0 => vacío)
#[inline(always)]
pub fn sample_atmosphere_scaled(
    planet: &PlanetConfig,
    altitude_m: f64,
    ref_length_m: f64,
    rho_scale: f64,
) -> AtmosphereSample {
    let mut atmo = sample_atmosphere(planet, altitude_m, ref_length_m);
    if !planet.has_atmosphere {
        return atmo;
    }
    let scale = rho_scale.max(0.0);
    if (scale - 1.0).abs() > 1e-15 {
        atmo.density_kg_m3 *= scale;
        atmo.pressure_pa *= scale;
        atmo.mean_free_path_m = mean_free_path_for_planet(
            planet,
            atmo.dynamic_viscosity_pa_s,
            atmo.density_kg_m3,
            atmo.temperature_k,
        );
        atmo.knudsen = knudsen_number(atmo.mean_free_path_m, ref_length_m);
    }
    atmo
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atmosphere::wind::WindProfile;
    use crate::planet::{BekkerWongParams, PlanetRawParams, ATMO_LUT_LEN, TERRAIN_MATERIAL_COUNT};

    fn synthetic_exponential_planet() -> PlanetConfig {
        let h_min = -2_000.0;
        let dh = 400.0;
        let r_spec = 210.0;
        let mut lut_t = [0.0; ATMO_LUT_LEN];
        let mut lut_p = [0.0; ATMO_LUT_LEN];
        let mut lut_rho = [0.0; ATMO_LUT_LEN];
        for i in 0..ATMO_LUT_LEN {
            let h = h_min + (i as f64) * dh;
            let t = (240.0 - 0.0012 * h.max(-2_000.0)).max(135.0);
            let p = 1_200.0 * (-h / 10_500.0).exp();
            lut_t[i] = t;
            lut_p[i] = p;
            lut_rho[i] = p / (r_spec * t);
        }
        PlanetConfig::from_raw(PlanetRawParams {
            mu: 4.0e13,
            r_eq: 3_400_000.0,
            r_mean: 3_400_000.0,
            landing_elev_m: 0.0,
            j2: 0.0,
            omega_vec_mcmf: [0.0, 0.0, 6.0e-5],
            landing_lat_deg: 10.0,
            has_atmosphere: true,
            r_spec,
            gamma: 1.32,
            k_sutton_graves: 1.85e-4,
            sutherland_mu0: 1.5e-5,
            sutherland_t0: 290.0,
            sutherland_s: 200.0,
            h_min,
            dh,
            lut_temp: lut_t,
            lut_pressure: lut_p,
            lut_rho,
            ionization_energy_ev: 13.0,
            shock_rad_coeff: 1.0e3,
            shock_rad_vel_threshold_m_s: 3_500.0,
            post_shock_dissoc_temp_k: 2_300.0,
            post_shock_dissoc_amp_k: 5_500.0,
            post_shock_dissoc_scale_k: 9_000.0,
            post_shock_dissoc_slope: 0.09,
            plasma_rgb: [1.0, 0.5, 0.3],
            wind_profile: WindProfile::calm(0.0),
            terrain_materials: [BekkerWongParams::rigid_rock(); TERRAIN_MATERIAL_COUNT],
        })
    }

    #[test]
    fn generic_atmosphere_sweep_is_finite_monotonic_and_supports_scaling() {
        let planet = synthetic_exponential_planet();
        let mut prev = sample_atmosphere(&planet, -2_000.0, 4.0);
        let mut h = -1_500.0;
        while h <= 120_000.0 {
            let cur = sample_atmosphere(&planet, h, 4.0);
            assert!(cur.temperature_k.is_finite() && cur.temperature_k >= 135.0);
            assert!(cur.pressure_pa.is_finite() && cur.pressure_pa > 0.0);
            assert!(cur.density_kg_m3.is_finite() && cur.density_kg_m3 > 0.0);
            assert!(cur.speed_of_sound_m_s.is_finite() && cur.speed_of_sound_m_s > 100.0);
            assert!(cur.knudsen.is_finite() && cur.knudsen > 0.0);
            assert!(cur.pressure_pa <= prev.pressure_pa);
            prev = cur;
            h += 500.0;
        }

        let vac = sample_atmosphere_scaled(&planet, 10_000.0, 4.0, 0.0);
        assert_eq!(vac.density_kg_m3, 0.0);
        assert_eq!(vac.pressure_pa, 0.0);
        assert_eq!(vac.mean_free_path_m, MAX_KNUDSEN_CAP);
        assert_eq!(vac.knudsen, MAX_KNUDSEN_CAP / 4.0);
    }
}
