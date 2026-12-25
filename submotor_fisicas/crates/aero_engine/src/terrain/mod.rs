//Modelo de terreno marciano (DEM / HeightField) y clasificación geotécnica de suelos (marte.md §4).

pub mod terramechanics;

use rapier3d_f64::parry::shape::HeightFieldFlags;
use rapier3d_f64::parry::utils::Array2;
use rapier3d_f64::prelude::{ColliderBuilder, Vector};

use crate::config::JEZERO_LANDING_RADIUS_M;
use crate::math::frames::Vec3Local;

//Parámetros topográficos exactos del corredor Mars 2020 en Jezero (sincronizados 1:1 con marsTerrain.ts)
const JEZERO_CENTER_X_M: f64 = 7_250.0;
const JEZERO_CENTER_Z_M: f64 = 3_827.0;
const JEZERO_RADIUS_M: f64 = 22_500.0;

//Cráteres secundarios reales y de referencia: [cx, cz, radio, profundidad, borde]
const LOCAL_CRATERS: [[f64; 5]; 9] = [
    [-3_150.0, -1_850.0, 450.0, 48.0, 12.0],
    [1_450.0, 1_200.0, 180.0, 19.0, 4.5],
    [-1_150.0, 920.0, 110.0, 11.0, 2.8],
    [410.0, -280.0, 32.0, 3.6, 0.9],
    [-210.0, -340.0, 24.0, 2.7, 0.7],
    [620.0, 390.0, 42.0, 4.4, 1.1],
    [-540.0, -190.0, 28.0, 3.1, 0.8],
    [86.0, -62.0, 14.0, 1.5, 0.35],
    [-74.0, 58.0, 12.0, 1.3, 0.3],
];

//Caída exacta por curvatura esférica de Marte (R = 3,386,931 m) en el marco tangente LOCAL
#[inline]
pub fn mars_curvature_drop(x: f64, z: f64) -> f64 {
    let r2 = x * x + z * z;
    let r_sq = JEZERO_LANDING_RADIUS_M * JEZERO_LANDING_RADIUS_M;
    if r2 >= r_sq * 0.25 {
        return -r2 / (2.0 * JEZERO_LANDING_RADIUS_M);
    }
    (r_sq - r2).sqrt() - JEZERO_LANDING_RADIUS_M
}

//Elevación topográfica bruta del corredor Mars 2020 (idéntica a sampleJezeroElevation en marsTerrain.ts)
#[inline]
pub fn sample_jezero_elevation_raw(x: f64, z: f64) -> f64 {
    let jx = x - JEZERO_CENTER_X_M;
    let jz = z - JEZERO_CENTER_Z_M;
    let j_dist = jx.hypot(jz);
    let j_angle = jz.atan2(jx);

    let mut h = 0.0;

    //1. Pared y borde elevado del Cráter Jezero (45 km de diámetro)
    if j_dist > 16_500.0 {
        let rim_t = ((j_dist - 16_500.0) / 5_600.0).min(1.0);
        let rim_climb = rim_t * rim_t * (3.0 - 2.0 * rim_t);
        let west_w = 0.68 + 0.36 * (-j_angle.cos()).max(0.0);
        let crest_u = (j_dist - JEZERO_RADIUS_M) / 3_600.0;
        let rim_crest = (-crest_u * crest_u).exp() * 280.0 * west_w;
        let ridge_var =
            1.0 + 0.14 * (j_angle * 5.0 + 0.6).sin() + 0.09 * (j_angle * 11.0 - 0.9).cos();
        let outer_decay = if j_dist > JEZERO_RADIUS_M {
            (-(j_dist - JEZERO_RADIUS_M) / 26_000.0).exp()
        } else {
            1.0
        };
        h += (rim_climb * 780.0 * west_w * outer_decay + rim_crest) * ridge_var;
    }

    //Valle Neretva Vallis cortando el borde occidental del cráter hacia el delta
    if x < -4_200.0 && x > -34_000.0 {
        let canyon_z = -3_200.0 + (x + 5_000.0) * 0.16 + (x * 0.00055).sin() * 950.0;
        let dz_c = z - canyon_z;
        let half_w = 1_550.0;
        if dz_c.abs() < half_w * 2.2 {
            let c_prof = (-(dz_c * dz_c) / (half_w * half_w)).exp();
            let len_mask = ((-x - 4_200.0) / 3_500.0).clamp(0.0, 1.0)
                * ((34_000.0 + x) / 6_000.0).clamp(0.0, 1.0);
            h -= 520.0 * c_prof * len_mask;
        }
    }

    //2. Delta Fluvial Occidental (~2.3 km al NO de Octavia E. Butler, escarpe 45-60 m)
    let dx_apex = x + 5_400.0;
    let dz_apex = z + 3_300.0;
    let dist_apex = dx_apex.hypot(dz_apex);
    if dist_apex < 5_200.0 && dx_apex > -1_200.0 && dz_apex > -1_600.0 {
        let fan_angle = dz_apex.atan2(dx_apex) - 0.52;
        if fan_angle.abs() < 0.72 {
            let ang_mask = 1.0 - (fan_angle / 0.72).powi(2);
            let scarp_edge = 3_900.0 + (fan_angle * 7.0).sin() * 260.0;
            let radial_t = ((scarp_edge - dist_apex) / 340.0).clamp(0.0, 1.0);
            let scarp = radial_t * radial_t * (3.0 - 2.0 * radial_t);
            let strata_step = (radial_t * core::f64::consts::PI * 3.0).sin() * 2.2;
            let apex_slope = ((scarp_edge - dist_apex) * 0.0055).max(0.0);
            h += (48.0 + apex_slope + strata_step) * scarp * ang_mask * ang_mask;
        }
    }

    //3. Formación Máaz (piso suave < 5° en el entorno del aterrizaje) + micro-relieve
    let maaz_broad = (x * 0.0042 + 0.3).sin() * (z * 0.0038 - 0.4).cos() * 3.2
        + (x * 0.011 - z * 0.009 + 0.8).sin() * 1.1;
    let regolith_micro = (x * 0.065 + z * 0.032).sin() * 0.22
        + (x * 0.16 - z * 0.13).cos() * 0.09;
    h += maaz_broad + regolith_micro;

    //4. Unidad Séítah (crestas fracturadas + megaripples de 1-2 m al suroeste)
    let sdx = x + 1_050.0;
    let sdz = z - 780.0;
    let sd2 = sdx * sdx + sdz * sdz;
    if sd2 < 1_100.0 * 1_100.0 {
        let u = 1.0 - sd2.sqrt() / 1_100.0;
        let mask = u * u * (3.0 - 2.0 * u);
        let ripples = (x * 0.36 + z * 0.22).sin() * 1.35;
        let bedrock = (x * 0.025 - z * 0.032).cos() * 4.2 + (x * 0.07 + z * 0.05).sin() * 1.6;
        h += (ripples + bedrock - 3.5) * mask;
    }

    //5. Fracturas Nili Fossae (oeste > 18 km) y bajada hacia Isidis Planitia (este)
    if x < -18_000.0 {
        let nf_mask = ((-x - 18_000.0) / 18_000.0).min(1.0);
        let graben = ((x * 0.45 + z * 0.89) * 0.00055).sin();
        let trench = if graben > 0.55 {
            -(graben - 0.55) * 950.0
        } else {
            0.0
        };
        h += (320.0 + trench) * nf_mask;
    } else if x > 26_000.0 {
        let isidis_mask = ((x - 26_000.0) / 28_000.0).min(1.0);
        h -= 420.0 * isidis_mask;
    }

    //6. Cráteres locales en la cuenca (incluyendo Belva junto al frente del delta)
    for c in &LOCAL_CRATERS {
        let dx = x - c[0];
        let dz = z - c[1];
        let rad = c[2];
        let d2 = dx * dx + dz * dz;
        let max_r = rad * 1.6;
        if d2 >= max_r * max_r {
            continue;
        }
        let rn = d2.sqrt() / rad;
        if rn < 1.0 {
            let bowl = 1.0 - rn * rn;
            h -= c[3] * bowl * bowl;
        }
        let d_rim = rn - 1.05;
        h += c[4] * (-d_rim * d_rim * 14.0).exp();
    }

    //Funde suavemente el relieve local entre 46 km y 64.5 km hasta empatar a -460 m con el globo 1:1
    let radial_dist = x.hypot(z);
    if radial_dist > 46_000.0 {
        let fade_t = ((radial_dist - 46_000.0) / 18_500.0).min(1.0);
        let smooth = fade_t * fade_t * (3.0 - 2.0 * fade_t);
        h = h * (1.0 - smooth) - 460.0 * smooth;
    }

    h
}

//Radio radial planetocéntrico exacto de la superficie marciana en cualquier posición LOCAL del planeta
#[inline]
pub fn sample_global_mars_surface_radius(pos_local: Vec3Local) -> f64 {
    let radial_horiz = pos_local.x().hypot(pos_local.z());
    let zero_offset = sample_jezero_elevation_raw(0.0, 0.0);
    if radial_horiz < 64_500.0 && pos_local.y() > -JEZERO_LANDING_RADIUS_M * 0.5 {
        JEZERO_LANDING_RADIUS_M + (sample_jezero_elevation_raw(pos_local.x(), pos_local.z()) - zero_offset)
    } else {
        //Empata exactamente con el radio del globo planetario 1:1 fuera del corredor de Jezero
        JEZERO_LANDING_RADIUS_M - 460.0 - zero_offset
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SoilClass {
    CompactedRegolith,
    LooseSand,
    BasaltRock,
}

#[derive(Debug, Clone, Copy)]
pub struct SoilProperties {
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

impl SoilClass {
    //Propiedades mecánicas y de Bekker-Wong calibradas según marte.md §4
    #[inline]
    pub fn properties(self) -> SoilProperties {
        match self {
            SoilClass::CompactedRegolith => SoilProperties {
                static_friction: 0.62,
                dynamic_friction: 0.52,
                restitution: 0.07,
                kc_n_mn1: 1.8e4,
                kphi_n_mn2: 1.4e6,
                sinkage_exponent_n: 0.95,
                cohesion_pa: 6_500.0,
                friction_angle_rad: 35.0_f64.to_radians(),
                shear_modulus_k_m: 0.015,
                is_deformable: true,
            },
            SoilClass::LooseSand => SoilProperties {
                static_friction: 0.42,
                dynamic_friction: 0.34,
                restitution: 0.03,
                kc_n_mn1: 1.2e3,
                kphi_n_mn2: 1.65e5,
                sinkage_exponent_n: 1.10,
                cohesion_pa: 350.0,
                friction_angle_rad: 31.0_f64.to_radians(),
                shear_modulus_k_m: 0.032,
                is_deformable: true,
            },
            SoilClass::BasaltRock => SoilProperties {
                static_friction: 0.80,
                dynamic_friction: 0.72,
                restitution: 0.25,
                kc_n_mn1: 1.0e8,
                kphi_n_mn2: 1.0e9,
                sinkage_exponent_n: 1.0,
                cohesion_pa: 45_000.0,
                friction_angle_rad: 37.0_f64.to_radians(),
                shear_modulus_k_m: 0.004,
                is_deformable: false,
            },
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct BumpObstacle {
    pub center_x: f64,
    pub center_z: f64,
    pub radius_m: f64,
    pub height_m: f64,
}

#[derive(Debug, Clone)]
pub enum TerrainProfile {
    Flat {
        base_y_m: f64,
        soil: SoilClass,
    },
    PlanarSlope {
        slope_x_rad: f64,
        soil: SoilClass,
        obstacle: Option<BumpObstacle>,
    },
    JezeroLandingZone,
}

#[derive(Debug, Clone)]
pub struct MarsTerrainDem {
    pub profile: TerrainProfile,
    pub center_x_m: f64,
    pub center_z_m: f64,
    pub extent_x_m: f64,
    pub extent_z_m: f64,
    pub grid_subdivs: usize,
    zero_elev_offset_m: f64,
}

impl MarsTerrainDem {
    pub fn jezero_default() -> Self {
        Self {
            profile: TerrainProfile::JezeroLandingZone,
            center_x_m: 0.0,
            center_z_m: 0.0,
            extent_x_m: 1_280.0,
            extent_z_m: 1_280.0,
            grid_subdivs: 128,
            zero_elev_offset_m: sample_jezero_elevation_raw(0.0, 0.0),
        }
    }

    pub fn flat_regolith(extent_m: f64, grid_subdivs: usize) -> Self {
        Self {
            profile: TerrainProfile::Flat {
                base_y_m: 0.0,
                soil: SoilClass::CompactedRegolith,
            },
            center_x_m: 0.0,
            center_z_m: 0.0,
            extent_x_m: extent_m.max(10.0),
            extent_z_m: extent_m.max(10.0),
            grid_subdivs: grid_subdivs.max(4),
            zero_elev_offset_m: 0.0,
        }
    }

    pub fn test_slope(
        slope_deg: f64,
        soil: SoilClass,
        obstacle: Option<BumpObstacle>,
        extent_m: f64,
        grid_subdivs: usize,
    ) -> Self {
        Self {
            profile: TerrainProfile::PlanarSlope {
                slope_x_rad: slope_deg.to_radians(),
                soil,
                obstacle,
            },
            center_x_m: 0.0,
            center_z_m: 0.0,
            extent_x_m: extent_m.max(10.0),
            extent_z_m: extent_m.max(10.0),
            grid_subdivs: grid_subdivs.max(8),
            zero_elev_offset_m: 0.0,
        }
    }

    #[inline]
    pub fn is_inside_patch(&self, x: f64, z: f64) -> bool {
        (x - self.center_x_m).abs() <= self.extent_x_m * 0.5
            && (z - self.center_z_m).abs() <= self.extent_z_m * 0.5
    }

    //Evalúa altura y(x, z) en marco LOCAL (m) exactamente sincronizada con marsTerrain.ts
    #[inline]
    pub fn sample_height(&self, x: f64, z: f64) -> f64 {
        match &self.profile {
            TerrainProfile::Flat { base_y_m, .. } => *base_y_m,
            TerrainProfile::PlanarSlope {
                slope_x_rad,
                obstacle,
                ..
            } => {
                let mut h = x * slope_x_rad.tan();
                if let Some(obs) = obstacle {
                    let dx = x - obs.center_x;
                    let dz = z - obs.center_z;
                    let r2 = dx * dx + dz * dz;
                    let rad2 = (obs.radius_m * obs.radius_m).max(1e-4);
                    if r2 < rad2 {
                        //Perfil cosenoidal suave C1 con altura máxima exacta obs.height_m
                        let u = (r2 / rad2).sqrt();
                        let bump = 0.5 * (1.0 + (core::f64::consts::PI * u).cos());
                        h += obs.height_m * bump;
                    }
                }
                h
            }
            TerrainProfile::JezeroLandingZone => {
                (sample_jezero_elevation_raw(x, z) - self.zero_elev_offset_m)
                    + mars_curvature_drop(x, z)
            }
        }
    }

    #[inline]
    pub fn sample_soil(&self, x: f64, z: f64) -> SoilClass {
        match &self.profile {
            TerrainProfile::Flat { soil, .. } | TerrainProfile::PlanarSlope { soil, .. } => *soil,
            TerrainProfile::JezeroLandingZone => {
                let sdx = x + 1_050.0;
                let sdz = z - 780.0;
                if sdx * sdx + sdz * sdz < 1_100.0 * 1_100.0 {
                    SoilClass::LooseSand
                } else {
                    SoilClass::CompactedRegolith
                }
            }
        }
    }

    //Evalúa altura, normal unitaria saliente (+Y) y tipo de suelo mediante diferencias finitas centradas
    #[inline]
    pub fn sample_height_normal_soil(&self, x: f64, z: f64) -> (f64, Vec3Local, SoilClass) {
        let eps = 0.05;
        let h_c = self.sample_height(x, z);
        let dh_dx = (self.sample_height(x + eps, z) - self.sample_height(x - eps, z)) / (2.0 * eps);
        let dh_dz = (self.sample_height(x, z + eps) - self.sample_height(x, z - eps)) / (2.0 * eps);

        let normal = Vec3Local::new(-dh_dx, 1.0, -dh_dz)
            .try_normalize()
            .unwrap_or(Vec3Local::new(0.0, 1.0, 0.0));
        (h_c, normal, self.sample_soil(x, z))
    }

    //Construye la geometría HeightField f64 compartida centrada en (center_x_m, center_z_m)
    pub fn build_heightfield_shape(&self) -> rapier3d_f64::prelude::SharedShape {
        let n = self.grid_subdivs.max(2);
        let verts = n + 1;
        let half_x = self.extent_x_m * 0.5;
        let half_z = self.extent_z_m * 0.5;

        //En Parry HeightField3: fila (row) avanza en +Z, columna (col) avanza en +X; Array2 es columna-mayor
        let mut heights = Array2::repeat(verts, verts, 0.0_f64);
        for col_x in 0..verts {
            let x = self.center_x_m - half_x + (col_x as f64 / n as f64) * self.extent_x_m;
            for row_z in 0..verts {
                let z = self.center_z_m - half_z + (row_z as f64 / n as f64) * self.extent_z_m;
                heights[(row_z, col_x)] = self.sample_height(x, z);
            }
        }

        rapier3d_f64::prelude::SharedShape::heightfield_with_flags(
            heights,
            Vector::new(self.extent_x_m, 1.0, self.extent_z_m),
            HeightFieldFlags::FIX_INTERNAL_EDGES,
        )
    }

    //Construye el colisionador HeightField f64 de Rapier centrado en (center_x_m, center_z_m)
    pub fn build_heightfield_collider(&self) -> ColliderBuilder {
        let base_soil = self
            .sample_soil(self.center_x_m, self.center_z_m)
            .properties();
        ColliderBuilder::new(self.build_heightfield_shape())
            .translation(Vector::new(self.center_x_m, 0.0, self.center_z_m))
            .friction(base_soil.static_friction)
            .restitution(base_soil.restitution)
    }
}
