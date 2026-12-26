//Campo de viento planetario genérico: cizalladura tabular, capa límite logarítmica, deflexión orográfica y PSI.

use core::f64::consts::PI;

use crate::atmosphere::dryden::{DrydenParams, DrydenTurbulence};
use crate::math::frames::Vec3Local;
use crate::propulsion::psi::PsiFieldState;

pub const WIND_TABLE_MAX_LEN: usize = 16;

//Capa límite logarítmica planetaria (z < 500 m AGL, kappa = 0.41)
const BOUNDARY_LAYER_HEIGHT_M: f64 = 500.0;
const VON_KARMAN_KAPPA: f64 = 0.41;
const DEFAULT_ROUGHNESS_Z0_M: f64 = 0.01;
const DEFAULT_UPPER_WIND_DECAY_SCALE_M: f64 = 5_500.0;
const OROGRAPHIC_DECAY_SCALE_M: f64 = 150.0;
const PSI_MAX_ALTITUDE_M: f64 = 25.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PsiSample {
    pub stagnation_pressure_pa: f64,
    pub radial_outflow_m_s: f64,
    pub dust_intensity: f64,
}

//Perfil tabular de cizalladura media del viento en stack (Zero-Heap en step())
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindProfile {
    pub len: usize,
    pub alt_min_m: f64,
    pub alt_max_m: f64,
    pub inv_step_m: f64,
    pub landing_elev_m: f64,
    pub east_m_s: [f64; WIND_TABLE_MAX_LEN],
    pub north_m_s: [f64; WIND_TABLE_MAX_LEN],
    pub upper_decay_scale_m: f64,
    pub roughness_z0_m: f64,
}

impl WindProfile {
    //Perfil de calma total (viento medio nulo en toda la columna atmosférica)
    #[inline]
    pub const fn calm(landing_elev_m: f64) -> Self {
        Self {
            len: 0,
            alt_min_m: 0.0,
            alt_max_m: 0.0,
            inv_step_m: 0.0,
            landing_elev_m,
            east_m_s: [0.0; WIND_TABLE_MAX_LEN],
            north_m_s: [0.0; WIND_TABLE_MAX_LEN],
            upper_decay_scale_m: DEFAULT_UPPER_WIND_DECAY_SCALE_M,
            roughness_z0_m: DEFAULT_ROUGHNESS_Z0_M,
        }
    }

    //Construye un perfil tabular uniforme desde cortes (east_m_s, north_m_s) en unidades SI
    pub fn from_table(
        alt_min_m: f64,
        step_m: f64,
        landing_elev_m: f64,
        east: &[f64],
        north: &[f64],
        upper_decay_scale_m: f64,
        roughness_z0_m: f64,
    ) -> Self {
        let count = east.len().min(north.len()).min(WIND_TABLE_MAX_LEN);
        let mut east_arr = [0.0_f64; WIND_TABLE_MAX_LEN];
        let mut north_arr = [0.0_f64; WIND_TABLE_MAX_LEN];
        for i in 0..count {
            east_arr[i] = east[i];
            north_arr[i] = north[i];
        }
        let step_safe = step_m.max(1e-6);
        let alt_max_m = if count > 1 {
            alt_min_m + ((count - 1) as f64) * step_safe
        } else {
            alt_min_m
        };
        Self {
            len: count,
            alt_min_m,
            alt_max_m,
            inv_step_m: 1.0 / step_safe,
            landing_elev_m,
            east_m_s: east_arr,
            north_m_s: north_arr,
            upper_decay_scale_m: upper_decay_scale_m.max(1.0),
            roughness_z0_m: roughness_z0_m.max(1e-4),
        }
    }

    //Evalúa la cizalladura zonal/meridional en marco LOCAL (+X=Este, +Y=Arriba, +Z=Sur)
    #[inline]
    pub fn sample_mean_shear(&self, altitude_datum_m: f64) -> Vec3Local {
        if self.len == 0 {
            return Vec3Local::zero();
        }
        let last = self.len - 1;
        let (wind_east, wind_north) = if last == 0 || altitude_datum_m <= self.alt_min_m {
            (self.east_m_s[0], self.north_m_s[0])
        } else if altitude_datum_m <= self.alt_max_m {
            let f_idx = (altitude_datum_m - self.alt_min_m) * self.inv_step_m;
            let i0 = (f_idx as usize).min(last - 1);
            let i1 = i0 + 1;
            let frac = (f_idx - (i0 as f64)).clamp(0.0, 1.0);
            let we = self.east_m_s[i0] + (self.east_m_s[i1] - self.east_m_s[i0]) * frac;
            let wn = self.north_m_s[i0] + (self.north_m_s[i1] - self.north_m_s[i0]) * frac;
            (we, wn)
        } else {
            let dh = altitude_datum_m - self.alt_max_m;
            let decay = (-dh / self.upper_decay_scale_m.max(1.0)).exp();
            (self.east_m_s[last] * decay, self.north_m_s[last] * decay)
        };

        //En el marco LOCAL (+X=Este, +Z=Sur), el viento hacia el Norte apunta hacia -Z
        Vec3Local::new(wind_east, 0.0, -wind_north)
    }
}

#[derive(Debug, Clone)]
pub struct WindField {
    profile: WindProfile,
    dryden: DrydenTurbulence,
    turbulence_scale: f64,
}

impl WindField {
    pub fn new(seed: u64, profile: WindProfile) -> Self {
        Self {
            profile,
            dryden: DrydenTurbulence::new(seed),
            turbulence_scale: 1.0,
        }
    }

    pub fn with_turbulence_scale(seed: u64, profile: WindProfile, turbulence_scale: f64) -> Self {
        Self {
            profile,
            dryden: DrydenTurbulence::new(seed),
            turbulence_scale: turbulence_scale.max(0.0),
        }
    }

    pub fn calm(seed: u64) -> Self {
        Self::with_turbulence_scale(seed, WindProfile::calm(0.0), 0.0)
    }

    #[inline]
    pub fn profile(&self) -> &WindProfile {
        &self.profile
    }

    #[inline]
    pub fn set_turbulence_scale(&mut self, scale: f64) {
        self.turbulence_scale = scale.max(0.0);
    }

    pub fn reset(&mut self, seed: u64) {
        self.dryden.reset(seed);
    }

    //Factor adimensional de capa límite logarítmica v(z) = (u* / kappa) * ln(max(z, z0) / z0)
    #[inline]
    pub fn boundary_layer_factor(altitude_agl_m: f64, roughness_z0_m: f64) -> f64 {
        if altitude_agl_m >= BOUNDARY_LAYER_HEIGHT_M {
            return 1.0;
        }
        let z0 = roughness_z0_m.max(1e-4);
        let z = altitude_agl_m.max(z0);
        let denom = (BOUNDARY_LAYER_HEIGHT_M / z0).ln().max(1e-6);
        let u_star_norm = VON_KARMAN_KAPPA / denom;
        ((u_star_norm / VON_KARMAN_KAPPA) * (z / z0).ln()).clamp(0.0, 1.0)
    }

    //Deflexión orográfica del viento sobre pendientes locales cerca del terreno
    #[inline]
    pub fn apply_orographic_deflection(
        wind_local: Vec3Local,
        terrain_normal: Vec3Local,
        altitude_agl_m: f64,
    ) -> Vec3Local {
        let Some(n) = terrain_normal.try_normalize() else {
            return wind_local;
        };
        let weight = (-altitude_agl_m.max(0.0) / OROGRAPHIC_DECAY_SCALE_M).exp();
        let normal_comp = wind_local.dot(n);
        wind_local - n.scale(normal_comp * weight)
    }

    //Evalúa la interacción chorro-superficie (PSI) de motores retropropulsivos cerca de la superficie
    #[inline]
    pub fn sample_plume_surface_interaction(
        total_thrust_n: f64,
        altitude_agl_m: f64,
        density_kg_m3: f64,
    ) -> PsiSample {
        if total_thrust_n <= 0.0 || altitude_agl_m >= PSI_MAX_ALTITUDE_M {
            return PsiSample {
                stagnation_pressure_pa: 0.0,
                radial_outflow_m_s: 0.0,
                dust_intensity: 0.0,
            };
        }
        let h_eff = altitude_agl_m.max(0.8);
        let p_stag = total_thrust_n / (2.0 * PI * h_eff * h_eff);
        let rho = density_kg_m3.max(1e-5);
        let radial_v = (2.0 * p_stag / rho).sqrt();
        let dust = ((p_stag - 15.0) / 350.0).clamp(0.0, 1.0);

        PsiSample {
            stagnation_pressure_pa: p_stag,
            radial_outflow_m_s: radial_v,
            dust_intensity: dust,
        }
    }

    //Avanza turbulencia Dryden y suma el campo de reflujo PSI leído del sub-step t-1
    #[inline]
    pub fn sample_and_step_with_psi(
        &mut self,
        altitude_agl_m: f64,
        query_pos_local: Vec3Local,
        terrain_normal: Vec3Local,
        airspeed_m_s: f64,
        prev_psi: &PsiFieldState,
        dt_s: f64,
    ) -> Vec3Local {
        let base_wind = self.sample_and_step(altitude_agl_m, terrain_normal, airspeed_m_s, dt_s);
        base_wind + prev_psi.sample_reflow_wind_at(query_pos_local)
    }

    //Avanza la turbulencia Dryden y devuelve el vector de viento total en marco LOCAL (m/s)
    #[inline]
    pub fn sample_and_step(
        &mut self,
        altitude_agl_m: f64,
        terrain_normal: Vec3Local,
        airspeed_m_s: f64,
        dt_s: f64,
    ) -> Vec3Local {
        let altitude_datum_m = self.profile.landing_elev_m + altitude_agl_m;
        let mean_shear = self.profile.sample_mean_shear(altitude_datum_m);
        let bl_scale = Self::boundary_layer_factor(altitude_agl_m, self.profile.roughness_z0_m);
        let mean_wind = mean_shear.scale(bl_scale);

        let deflected = Self::apply_orographic_deflection(mean_wind, terrain_normal, altitude_agl_m);

        let turb_atten = if altitude_datum_m > 15_000.0 {
            (-(altitude_datum_m - 15_000.0) / 10_000.0).exp()
        } else {
            1.0
        };
        let params = DrydenParams::for_altitude(altitude_agl_m, mean_shear.norm().max(2.0));
        let gust = self
            .dryden
            .step(airspeed_m_s, dt_s, params)
            .scale(self.turbulence_scale * turb_atten * bl_scale.sqrt());

        deflected + gust
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tabular_shear_interpolates_reverses_and_decays_above_table() {
        let profile = WindProfile::from_table(
            -1_000.0,
            1_000.0,
            -1_000.0,
            &[-6.0, 0.0, 4.0],
            &[2.0, 0.0, -3.0],
            5_000.0,
            0.01,
        );
        let low = profile.sample_mean_shear(-1_000.0);
        let mid = profile.sample_mean_shear(0.0);
        let high = profile.sample_mean_shear(1_000.0);
        let upper = profile.sample_mean_shear(6_000.0);

        assert!((low.x() + 6.0).abs() < 1e-12);
        assert!((low.z() + 2.0).abs() < 1e-12);
        assert!(mid.norm() < 1e-12);
        assert!((high.x() - 4.0).abs() < 1e-12);
        assert!((high.z() - 3.0).abs() < 1e-12);
        assert!(upper.x() > 0.0 && upper.x() < high.x());
    }

    #[test]
    fn boundary_layer_is_zero_at_roughness_and_continuous_at_500m() {
        let surface = WindField::boundary_layer_factor(0.0, DEFAULT_ROUGHNESS_Z0_M);
        let mid = WindField::boundary_layer_factor(20.0, DEFAULT_ROUGHNESS_Z0_M);
        let top = WindField::boundary_layer_factor(500.0, DEFAULT_ROUGHNESS_Z0_M);
        assert!(surface.abs() < 1e-12);
        assert!(mid > 0.5 && mid < 1.0);
        assert!((top - 1.0).abs() < 1e-12);
    }

    #[test]
    fn orographic_deflection_eliminates_penetration_at_surface() {
        let wind = Vec3Local::new(10.0, 0.0, 0.0);
        let slope_normal = Vec3Local::new(-0.5, 0.866_025_4, 0.0);
        let deflected = WindField::apply_orographic_deflection(wind, slope_normal, 0.0);
        assert!(deflected.dot(slope_normal).abs() < 1e-12);
        assert!(deflected.y() > 0.0);
    }
}
