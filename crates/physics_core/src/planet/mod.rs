//Contrato planetario universal (PlanetConfig), gravedad con armónico zonal J2 y parámetros Bekker-Wong.

use crate::aero::regimes::{build_cp_max_lut_256, eval_cp_max_lut_256};
use crate::atmosphere::wind::WindProfile;
use crate::math::frames::Vec3Local;
use crate::thermal::plasma::{build_planet_saha_ne_lut, lookup_saha_ne_from_grid};

pub const ATMO_LUT_LEN: usize = 512;
pub const CP_MAX_LUT_LEN: usize = 256;
pub const SAHA_T_LEN: usize = 64;
pub const SAHA_P_LEN: usize = 16;
pub const TERRAIN_MATERIAL_COUNT: usize = 8;

//Parámetros geotécnicos y de terramecánica Bekker-Wong / Mohr-Coulomb en unidades SI
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BekkerWongParams {
    pub static_friction: f64,
    pub dynamic_friction: f64,
    pub restitution: f64,
    pub kc_n_mn1: f64,
    pub kphi_n_mn2: f64,
    pub sinkage_exponent_n: f64,
    pub cohesion_pa: f64,
    pub friction_angle_rad: f64,
    pub shear_modulus_k_m: f64,
    pub is_deformable: bool,
}

impl BekkerWongParams {
    #[inline]
    pub const fn rigid_rock() -> Self {
        Self {
            static_friction: 0.80,
            dynamic_friction: 0.72,
            restitution: 0.25,
            kc_n_mn1: 1.0e8,
            kphi_n_mn2: 1.0e9,
            sinkage_exponent_n: 1.0,
            cohesion_pa: 45_000.0,
            friction_angle_rad: 0.645_771_823_237_901_9,
            shear_modulus_k_m: 0.004,
            is_deformable: false,
        }
    }
}

//Datos crudos de entrada para instanciar PlanetConfig sin acoplar presets dentro del núcleo físico
#[derive(Debug, Clone)]
pub struct PlanetRawParams {
    pub mu: f64,
    pub r_eq: f64,
    pub r_mean: f64,
    pub landing_elev_m: f64,
    pub j2: f64,
    pub omega_vec_mcmf: [f64; 3],
    pub landing_lat_deg: f64,
    pub has_atmosphere: bool,
    pub r_spec: f64,
    pub gamma: f64,
    pub k_sutton_graves: f64,
    pub sutherland_mu0: f64,
    pub sutherland_t0: f64,
    pub sutherland_s: f64,
    pub h_min: f64,
    pub dh: f64,
    pub lut_temp: [f64; ATMO_LUT_LEN],
    pub lut_pressure: [f64; ATMO_LUT_LEN],
    pub lut_rho: [f64; ATMO_LUT_LEN],
    pub ionization_energy_ev: f64,
    pub shock_rad_coeff: f64,
    pub shock_rad_vel_threshold_m_s: f64,
    pub post_shock_dissoc_temp_k: f64,
    pub post_shock_dissoc_amp_k: f64,
    pub post_shock_dissoc_scale_k: f64,
    pub post_shock_dissoc_slope: f64,
    pub plasma_rgb: [f32; 3],
    pub wind_profile: WindProfile,
    pub terrain_materials: [BekkerWongParams; TERRAIN_MATERIAL_COUNT],
}

//Configuración planetaria ortogonal con LUTs precalculadas para indexación O(1) sin heap en step()
#[derive(Debug, Clone)]
pub struct PlanetConfig {
    //Gravedad, radio de referencia y rotación planetaria
    pub mu: f64,
    pub r_eq: f64,
    pub r_mean: f64,
    pub landing_elev_m: f64,
    pub j2: f64,
    pub omega_vec_mcmf: [f64; 3],
    pub polar_axis_local: [f64; 3],

    //Química, transporte viscoso y rango de altitud atmosférica
    pub has_atmosphere: bool,
    pub r_spec: f64,
    pub gamma: f64,
    pub k_sutton_graves: f64,
    pub sutherland_mu0: f64,
    pub sutherland_t0: f64,
    pub sutherland_s: f64,
    pub h_min: f64,
    pub h_max: f64,
    pub inv_dh: f64,

    //LUTs atmosféricas y aerodinámicas precalculadas al cargar el planeta
    pub lut_temp: [f64; ATMO_LUT_LEN],
    pub lut_rho: [f64; ATMO_LUT_LEN],
    pub lut_pressure: [f64; ATMO_LUT_LEN],
    pub lut_cp_max: [f64; CP_MAX_LUT_LEN],
    pub cp_mach_min: f64,
    pub cp_inv_dmach: f64,
    pub cp_slope_at_min: f64,

    //Química de capa de choque, ionización Saha 2D y color espectral de plasma
    pub ionization_energy_ev: f64,
    pub shock_rad_coeff: f64,
    pub shock_rad_vel_threshold_m_s: f64,
    pub post_shock_dissoc_temp_k: f64,
    pub post_shock_dissoc_amp_k: f64,
    pub post_shock_dissoc_scale_k: f64,
    pub post_shock_dissoc_slope: f64,
    pub saha_ne_lut: [f64; SAHA_T_LEN * SAHA_P_LEN],
    pub plasma_rgb: [f32; 3],

    //Perfil medio de vientos y materiales terramecánicos indexados por material_id
    pub wind_profile: WindProfile,
    pub terrain_materials: [BekkerWongParams; TERRAIN_MATERIAL_COUNT],
}

impl PlanetConfig {
    //Construye un planeta completo a partir de parámetros crudos y recalcula sus LUTs derivadas
    pub fn from_raw(raw: PlanetRawParams) -> Self {
        let dh = raw.dh.max(1e-6);
        let h_max = raw.h_min + ((ATMO_LUT_LEN - 1) as f64) * dh;
        let inv_dh = 1.0 / dh;
        let (sin_lat, cos_lat) = raw.landing_lat_deg.to_radians().sin_cos();

        let mut cfg = Self {
            mu: raw.mu.max(0.0),
            r_eq: raw.r_eq.max(1.0),
            r_mean: raw.r_mean.max(1.0),
            landing_elev_m: raw.landing_elev_m,
            j2: raw.j2,
            omega_vec_mcmf: raw.omega_vec_mcmf,
            polar_axis_local: [0.0, sin_lat, -cos_lat],
            has_atmosphere: raw.has_atmosphere,
            r_spec: raw.r_spec.max(0.0),
            gamma: raw.gamma,
            k_sutton_graves: raw.k_sutton_graves.max(0.0),
            sutherland_mu0: raw.sutherland_mu0.max(0.0),
            sutherland_t0: raw.sutherland_t0.max(1.0),
            sutherland_s: raw.sutherland_s.max(0.0),
            h_min: raw.h_min,
            h_max,
            inv_dh,
            lut_temp: raw.lut_temp,
            lut_rho: raw.lut_rho,
            lut_pressure: raw.lut_pressure,
            lut_cp_max: [0.0; CP_MAX_LUT_LEN],
            cp_mach_min: 1.05,
            cp_inv_dmach: 0.0,
            cp_slope_at_min: 0.0,
            ionization_energy_ev: raw.ionization_energy_ev.max(0.0),
            shock_rad_coeff: raw.shock_rad_coeff.max(0.0),
            shock_rad_vel_threshold_m_s: raw.shock_rad_vel_threshold_m_s,
            post_shock_dissoc_temp_k: raw.post_shock_dissoc_temp_k.max(0.0),
            post_shock_dissoc_amp_k: raw.post_shock_dissoc_amp_k.max(0.0),
            post_shock_dissoc_scale_k: raw.post_shock_dissoc_scale_k.max(1.0),
            post_shock_dissoc_slope: raw.post_shock_dissoc_slope.max(0.0),
            saha_ne_lut: [0.0; SAHA_T_LEN * SAHA_P_LEN],
            plasma_rgb: raw.plasma_rgb,
            wind_profile: raw.wind_profile,
            terrain_materials: raw.terrain_materials,
        };
        cfg.rebuild_derived_luts();
        cfg
    }

    //Construye un cuerpo sin atmósfera (vacío estricto con bypass O(1) en aero y térmico)
    #[allow(clippy::too_many_arguments)]
    pub fn vacuum(
        mu: f64,
        r_eq: f64,
        r_mean: f64,
        landing_elev_m: f64,
        j2: f64,
        omega_z_rad_s: f64,
        landing_lat_deg: f64,
        surface_temp_k: f64,
        terrain_materials: [BekkerWongParams; TERRAIN_MATERIAL_COUNT],
    ) -> Self {
        let h_min = 0.0;
        let h_max = 100_000.0;
        let dh = (h_max - h_min) / ((ATMO_LUT_LEN - 1) as f64);
        let t_surf = surface_temp_k.max(1.0);
        Self::from_raw(PlanetRawParams {
            mu,
            r_eq,
            r_mean,
            landing_elev_m,
            j2,
            omega_vec_mcmf: [0.0, 0.0, omega_z_rad_s],
            landing_lat_deg,
            has_atmosphere: false,
            r_spec: 0.0,
            gamma: 1.40,
            k_sutton_graves: 0.0,
            sutherland_mu0: 0.0,
            sutherland_t0: 273.15,
            sutherland_s: 110.4,
            h_min,
            dh,
            lut_temp: [t_surf; ATMO_LUT_LEN],
            lut_pressure: [0.0; ATMO_LUT_LEN],
            lut_rho: [0.0; ATMO_LUT_LEN],
            ionization_energy_ev: 0.0,
            shock_rad_coeff: 0.0,
            shock_rad_vel_threshold_m_s: f64::INFINITY,
            post_shock_dissoc_temp_k: 0.0,
            post_shock_dissoc_amp_k: 0.0,
            post_shock_dissoc_scale_k: 1.0,
            post_shock_dissoc_slope: 0.0,
            plasma_rgb: [0.0, 0.0, 0.0],
            wind_profile: WindProfile::calm(landing_elev_m),
            terrain_materials,
        })
    }

    //Radio planetocéntrico del origen topocéntrico LOCAL (y = 0)
    #[inline(always)]
    pub fn landing_radius_m(&self) -> f64 {
        (self.r_mean + self.landing_elev_m).max(1.0)
    }

    //Calor específico a presión constante Cp = gamma * R_spec / (gamma - 1) con guarda de dominio
    #[inline(always)]
    pub fn cp_j_kg_k(&self) -> f64 {
        if !self.has_atmosphere {
            return 0.0;
        }
        let g = self.gamma.max(1.01);
        (g * self.r_spec.max(1e-6)) / (g - 1.0)
    }

    //Asigna el armónico zonal J2 devolviendo la configuración modificada
    #[inline]
    pub fn with_j2(mut self, j2: f64) -> Self {
        self.j2 = j2;
        self
    }

    //Configura la latitud del marco tangente LOCAL (+X=Este, +Y=Arriba, +Z=Sur) para proyectar J2
    #[inline]
    pub fn with_landing_latitude_deg(mut self, lat_deg: f64) -> Self {
        let (sin_lat, cos_lat) = lat_deg.to_radians().sin_cos();
        self.polar_axis_local = [0.0, sin_lat, -cos_lat];
        self
    }

    //Recalcula las LUTs derivadas de Cp_max(M) y Saha 2D a partir de gamma e ionization_energy_ev
    pub fn rebuild_derived_luts(&mut self) {
        if !self.has_atmosphere {
            self.lut_cp_max = [0.0; CP_MAX_LUT_LEN];
            self.cp_mach_min = 1.05;
            self.cp_inv_dmach = 0.0;
            self.cp_slope_at_min = 0.0;
            self.saha_ne_lut = [0.0; SAHA_T_LEN * SAHA_P_LEN];
            return;
        }
        let (lut_cp, m_min, inv_dm, slope_min) = build_cp_max_lut_256(self.gamma);
        self.lut_cp_max = lut_cp;
        self.cp_mach_min = m_min;
        self.cp_inv_dmach = inv_dm;
        self.cp_slope_at_min = slope_min;
        self.saha_ne_lut = build_planet_saha_ne_lut(self.ionization_energy_ev);
    }

    //Gravedad 3D exacta con armónico zonal J2 en marco planetocéntrico MCMF (eje polar +Z)
    #[inline(always)]
    pub fn gravity_mcmf(&self, r_mcmf: [f64; 3]) -> [f64; 3] {
        let rx = r_mcmf[0];
        let ry = r_mcmf[1];
        let rz = r_mcmf[2];
        let r_sq = (rx * rx + ry * ry + rz * rz).max(1.0);
        let r = r_sq.sqrt();
        let inv_r2 = 1.0 / r_sq;
        let inv_r3 = inv_r2 / r;
        let central = -self.mu * inv_r3;

        if self.j2 == 0.0 {
            return [rx * central, ry * central, rz * central];
        }

        let z2_over_r2 = (rz * rz) * inv_r2;
        let j2_coeff = -1.5 * self.j2 * self.mu * (self.r_eq * self.r_eq) * (inv_r3 * inv_r2);
        let xy_factor = 1.0 - 5.0 * z2_over_r2;
        let z_factor = 3.0 - 5.0 * z2_over_r2;

        [
            rx * central + j2_coeff * rx * xy_factor,
            ry * central + j2_coeff * ry * xy_factor,
            rz * central + j2_coeff * rz * z_factor,
        ]
    }

    //Gravedad 3D exacta (central + J2 invariante en el eje polar local) y altitud sobre datum r_mean
    #[inline(always)]
    pub fn gravity_local(&self, pos_local: Vec3Local) -> (Vec3Local, f64) {
        let r_landing = self.landing_radius_m();
        let r_vec = Vec3Local::new(pos_local.x(), pos_local.y() + r_landing, pos_local.z());
        let r_sq = r_vec.norm_squared().max(1.0);
        let r = r_sq.sqrt();
        let central_vec = r_vec.scale(-self.mu / (r_sq * r));
        let alt_datum = r - self.r_mean;

        if self.j2 == 0.0 {
            return (central_vec, alt_datum);
        }

        let px = self.polar_axis_local[0];
        let py = self.polar_axis_local[1];
        let pz = self.polar_axis_local[2];
        let z = r_vec.x() * px + r_vec.y() * py + r_vec.z() * pz;

        let inv_r2 = 1.0 / r_sq;
        let inv_r5 = inv_r2 * inv_r2 / r;
        let j2_coeff = -1.5 * self.j2 * self.mu * (self.r_eq * self.r_eq) * inv_r5;
        let radial_factor = 1.0 - 5.0 * (z * z) * inv_r2;
        let two_z = 2.0 * z;

        let j2_vec = Vec3Local::new(
            j2_coeff * (r_vec.x() * radial_factor + two_z * px),
            j2_coeff * (r_vec.y() * radial_factor + two_z * py),
            j2_coeff * (r_vec.z() * radial_factor + two_z * pz),
        );
        (central_vec + j2_vec, alt_datum)
    }

    //Magnitud gravitacional radial esférica g(h) = mu / (r_mean + h)^2 con guarda de radio mínimo
    #[inline(always)]
    pub fn gravity_radial_mag(&self, altitude_m: f64) -> f64 {
        let r = (self.r_mean + altitude_m).max(1.0);
        self.mu / (r * r)
    }

    //Evalúa Cp_max(M) en tiempo O(1) desde la LUT precalculada con el gamma del planeta
    #[inline(always)]
    pub fn eval_cp_max(&self, mach: f64) -> f64 {
        if !self.has_atmosphere {
            return 0.0;
        }
        eval_cp_max_lut_256(
            &self.lut_cp_max,
            self.cp_mach_min,
            self.cp_inv_dmach,
            self.cp_slope_at_min,
            self.gamma,
            mach,
        )
    }

    //Interpola temperatura, presión y densidad en O(1) sobre las LUTs atmosféricas del planeta
    #[inline(always)]
    pub fn sample_atmo_lut_t_p_rho(&self, altitude_m: f64) -> (f64, f64, f64) {
        if !self.has_atmosphere {
            return (self.lut_temp[0].max(1.0), 0.0, 0.0);
        }
        if altitude_m <= self.h_min {
            return (
                self.lut_temp[0].max(1.0),
                self.lut_pressure[0].max(0.0),
                self.lut_rho[0].max(0.0),
            );
        }
        if altitude_m >= self.h_max {
            let last = ATMO_LUT_LEN - 1;
            return (
                self.lut_temp[last].max(1.0),
                self.lut_pressure[last].max(0.0),
                self.lut_rho[last].max(0.0),
            );
        }

        let f_idx = (altitude_m - self.h_min) * self.inv_dh;
        let i0 = (f_idx as usize).min(ATMO_LUT_LEN - 2);
        let i1 = i0 + 1;
        let frac = (f_idx - (i0 as f64)).clamp(0.0, 1.0);

        let t = self.lut_temp[i0] + (self.lut_temp[i1] - self.lut_temp[i0]) * frac;
        let p = self.lut_pressure[i0] + (self.lut_pressure[i1] - self.lut_pressure[i0]) * frac;
        let rho = self.lut_rho[i0] + (self.lut_rho[i1] - self.lut_rho[i0]) * frac;
        (t.max(1.0), p.max(0.0), rho.max(0.0))
    }

    //Consulta la densidad electrónica n_e [m^-3] en la LUT 2D de Saha del planeta
    #[inline(always)]
    pub fn lookup_saha_ne_m3(&self, shock_temp_k: f64, shock_pressure_pa: f64) -> f64 {
        if !self.has_atmosphere {
            return 0.0;
        }
        lookup_saha_ne_from_grid(&self.saha_ne_lut, shock_temp_k, shock_pressure_pa)
    }

    //Devuelve los parámetros Bekker-Wong del material de superficie acotando material_id al rango válido
    #[inline(always)]
    pub fn terrain_material(&self, material_id: u8) -> BekkerWongParams {
        let idx = (material_id as usize).min(TERRAIN_MATERIAL_COUNT - 1);
        self.terrain_materials[idx]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn from_raw_and_vacuum_construct_valid_planet_luts_without_presets() {
        let vac = PlanetConfig::vacuum(
            5.0e12,
            1_700_000.0,
            1_700_000.0,
            0.0,
            2.0e-4,
            1.0e-6,
            0.0,
            240.0,
            [BekkerWongParams::rigid_rock(); TERRAIN_MATERIAL_COUNT],
        );
        assert!(!vac.has_atmosphere);
        assert_eq!(vac.eval_cp_max(15.0), 0.0);
        assert_eq!(vac.lookup_saha_ne_m3(6_000.0, 10_000.0), 0.0);
        let (t, p, rho) = vac.sample_atmo_lut_t_p_rho(5_000.0);
        assert_eq!((t, p, rho), (240.0, 0.0, 0.0));

        let mut lut_t = [250.0_f64; ATMO_LUT_LEN];
        let mut lut_p = [0.0_f64; ATMO_LUT_LEN];
        let mut lut_rho = [0.0_f64; ATMO_LUT_LEN];
        for i in 0..ATMO_LUT_LEN {
            let h = (i as f64) * 250.0;
            let p_i = 50_000.0 * (-h / 8_500.0).exp();
            lut_t[i] = (260.0 - 0.002 * h).max(140.0);
            lut_p[i] = p_i;
            lut_rho[i] = p_i / (250.0 * lut_t[i]);
        }
        let body = PlanetConfig::from_raw(PlanetRawParams {
            mu: 2.0e14,
            r_eq: 5_000_000.0,
            r_mean: 5_000_000.0,
            landing_elev_m: 0.0,
            j2: 1.0e-3,
            omega_vec_mcmf: [0.0, 0.0, 5.0e-5],
            landing_lat_deg: 20.0,
            has_atmosphere: true,
            r_spec: 250.0,
            gamma: 1.35,
            k_sutton_graves: 1.8e-4,
            sutherland_mu0: 1.6e-5,
            sutherland_t0: 273.15,
            sutherland_s: 120.0,
            h_min: 0.0,
            dh: 250.0,
            lut_temp: lut_t,
            lut_pressure: lut_p,
            lut_rho,
            ionization_energy_ev: 13.5,
            shock_rad_coeff: 500.0,
            shock_rad_vel_threshold_m_s: 4_500.0,
            post_shock_dissoc_temp_k: 2_400.0,
            post_shock_dissoc_amp_k: 6_000.0,
            post_shock_dissoc_scale_k: 10_000.0,
            post_shock_dissoc_slope: 0.09,
            plasma_rgb: [0.8, 0.7, 1.0],
            wind_profile: WindProfile::calm(0.0),
            terrain_materials: [BekkerWongParams::rigid_rock(); TERRAIN_MATERIAL_COUNT],
        });
        assert!(body.has_atmosphere);
        assert!(body.eval_cp_max(15.0) > 1.7);
        assert!(body.lookup_saha_ne_m3(7_000.0, 15_000.0) > 1e14);
    }
}
