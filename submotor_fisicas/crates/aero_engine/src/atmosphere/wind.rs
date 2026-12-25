//Campo de viento marciano: cizalladura post-vuelo Jezero, capa límite logarítmica, deflexión orográfica y PSI.

use core::f64::consts::PI;

use crate::atmosphere::dryden::{DrydenParams, DrydenTurbulence};
use crate::atmosphere::{
    JEZERO_TABLE_INV_STEP, JEZERO_TABLE_MAX_MOLA_M, JEZERO_TABLE_MIN_MOLA_M,
};
use crate::config::JEZERO_LANDING_MOLA_ELEV_M;
use crate::math::frames::Vec3Local;
use crate::propulsion::psi::PsiFieldState;

//Vientos post-vuelo reconstruidos sobre Cráter Jezero (marte_sup_mars2020.md §3, -2500 a +2000 m MOLA)
const JEZERO_WIND_EAST_M_S: [f64; 10] = [
    -5.94, -6.01, -5.94, -5.65, -4.99, -4.16, -2.86, -0.66, 1.76, 4.25,
];
const JEZERO_WIND_NORTH_M_S: [f64; 10] = [
    1.98, 1.85, 1.45, 1.02, 0.54, 0.04, -0.53, -1.26, -2.04, -2.95,
];

//Capa límite logarítmica planetaria (z < 500 m AGL, kappa = 0.41, z0 = 0.01 m para regolito)
const BOUNDARY_LAYER_HEIGHT_M: f64 = 500.0;
const VON_KARMAN_KAPPA: f64 = 0.41;
const REGOLITH_Z0_M: f64 = 0.01;
const UPPER_WIND_DECAY_SCALE_M: f64 = 5_500.0;
const OROGRAPHIC_DECAY_SCALE_M: f64 = 150.0;
const PSI_MAX_ALTITUDE_M: f64 = 25.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PsiSample {
    pub stagnation_pressure_pa: f64,
    pub radial_outflow_m_s: f64,
    pub dust_intensity: f64,
}

#[derive(Debug, Clone)]
pub struct MarsWindField {
    dryden: DrydenTurbulence,
    turbulence_scale: f64,
}

impl MarsWindField {
    pub fn new(seed: u64) -> Self {
        Self {
            dryden: DrydenTurbulence::new(seed),
            turbulence_scale: 1.0,
        }
    }

    pub fn with_turbulence_scale(seed: u64, turbulence_scale: f64) -> Self {
        Self {
            dryden: DrydenTurbulence::new(seed),
            turbulence_scale: turbulence_scale.max(0.0),
        }
    }

    pub fn reset(&mut self, seed: u64) {
        self.dryden.reset(seed);
    }

    //Perfil medio de cizalladura zonal/meridional en marco LOCAL (+X=Este, +Y=Arriba, +Z=Sur)
    #[inline]
    pub fn sample_mean_shear_mola(altitude_mola_m: f64) -> Vec3Local {
        let (wind_east, wind_north) = if altitude_mola_m <= JEZERO_TABLE_MIN_MOLA_M {
            (JEZERO_WIND_EAST_M_S[0], JEZERO_WIND_NORTH_M_S[0])
        } else if altitude_mola_m <= JEZERO_TABLE_MAX_MOLA_M {
            let f_idx = (altitude_mola_m - JEZERO_TABLE_MIN_MOLA_M) * JEZERO_TABLE_INV_STEP;
            let i0 = (f_idx as usize).min(JEZERO_WIND_EAST_M_S.len() - 2);
            let i1 = i0 + 1;
            let frac = (f_idx - (i0 as f64)).clamp(0.0, 1.0);
            let we = JEZERO_WIND_EAST_M_S[i0]
                + (JEZERO_WIND_EAST_M_S[i1] - JEZERO_WIND_EAST_M_S[i0]) * frac;
            let wn = JEZERO_WIND_NORTH_M_S[i0]
                + (JEZERO_WIND_NORTH_M_S[i1] - JEZERO_WIND_NORTH_M_S[i0]) * frac;
            (we, wn)
        } else {
            let dh = altitude_mola_m - JEZERO_TABLE_MAX_MOLA_M;
            let decay = (-dh / UPPER_WIND_DECAY_SCALE_M).exp();
            (
                JEZERO_WIND_EAST_M_S[JEZERO_WIND_EAST_M_S.len() - 1] * decay,
                JEZERO_WIND_NORTH_M_S[JEZERO_WIND_NORTH_M_S.len() - 1] * decay,
            )
        };

        //En el marco LOCAL (+X=Este, +Z=Sur), el viento hacia el Norte apunta hacia -Z
        Vec3Local::new(wind_east, 0.0, -wind_north)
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

    //Evalúa la interacción chorro-superficie (PSI) de motores retropropulsivos cerca del regolito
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
        //Umbral típico de levantamiento de regolito suelto en Marte (~20 Pa de presión de estancamiento)
        let dust = ((p_stag - 15.0) / 350.0).clamp(0.0, 1.0);

        PsiSample {
            stagnation_pressure_pa: p_stag,
            radial_outflow_m_s: radial_v,
            dust_intensity: dust,
        }
    }

    //Avanza turbulencia Dryden y suma el campo de reflujo PSI leído del sub-step t-1 (PLAN_MASA.md §1.1)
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
        let altitude_mola_m = JEZERO_LANDING_MOLA_ELEV_M + altitude_agl_m;
        let mean_shear = Self::sample_mean_shear_mola(altitude_mola_m);
        let bl_scale = Self::boundary_layer_factor(altitude_agl_m, REGOLITH_Z0_M);
        let mean_wind = mean_shear.scale(bl_scale);

        let deflected = Self::apply_orographic_deflection(mean_wind, terrain_normal, altitude_agl_m);

        let turb_atten = if altitude_mola_m > 15_000.0 {
            (-(altitude_mola_m - 15_000.0) / 10_000.0).exp()
        } else {
            1.0
        };
        let params = DrydenParams::for_mars_altitude(altitude_agl_m, mean_shear.norm().max(2.0));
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
    fn jezero_shear_reverses_zonal_direction_around_1km_mola() {
        let low = MarsWindField::sample_mean_shear_mola(-2_000.0);
        let high = MarsWindField::sample_mean_shear_mola(2_000.0);
        //Viento hacia el Oeste (< 0) cerca del suelo y hacia el Este (> 0) a +2 km MOLA
        assert!(low.x() < -5.0);
        assert!(high.x() > 4.0);
    }

    #[test]
    fn boundary_layer_is_zero_at_roughness_and_continuous_at_500m() {
        let surface = MarsWindField::boundary_layer_factor(0.0, REGOLITH_Z0_M);
        let mid = MarsWindField::boundary_layer_factor(20.0, REGOLITH_Z0_M);
        let top = MarsWindField::boundary_layer_factor(500.0, REGOLITH_Z0_M);
        assert!(surface.abs() < 1e-12);
        assert!(mid > 0.5 && mid < 1.0);
        assert!((top - 1.0).abs() < 1e-12);
    }

    #[test]
    fn orographic_deflection_eliminates_penetration_at_surface() {
        let wind = Vec3Local::new(10.0, 0.0, 0.0);
        let slope_normal = Vec3Local::new(-0.5, 0.866_025_4, 0.0);
        let deflected = MarsWindField::apply_orographic_deflection(wind, slope_normal, 0.0);
        assert!(deflected.dot(slope_normal).abs() < 1e-12);
        assert!(deflected.y() > 0.0);
    }
}
