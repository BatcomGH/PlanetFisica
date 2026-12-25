//Modelo de terreno marciano (DEM / HeightField) y clasificación geotécnica de suelos (marte.md §4).

pub mod terramechanics;

use rapier3d_f64::parry::shape::HeightFieldFlags;
use rapier3d_f64::parry::utils::Array2;
use rapier3d_f64::prelude::{ColliderBuilder, Vector};

use crate::math::frames::Vec3Local;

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
    pub extent_x_m: f64,
    pub extent_z_m: f64,
    pub grid_subdivs: usize,
}

impl MarsTerrainDem {
    pub fn jezero_default() -> Self {
        Self {
            profile: TerrainProfile::JezeroLandingZone,
            extent_x_m: 1_024.0,
            extent_z_m: 1_024.0,
            grid_subdivs: 128,
        }
    }

    pub fn flat_regolith(extent_m: f64, grid_subdivs: usize) -> Self {
        Self {
            profile: TerrainProfile::Flat {
                base_y_m: 0.0,
                soil: SoilClass::CompactedRegolith,
            },
            extent_x_m: extent_m.max(10.0),
            extent_z_m: extent_m.max(10.0),
            grid_subdivs: grid_subdivs.max(4),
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
            extent_x_m: extent_m.max(10.0),
            extent_z_m: extent_m.max(10.0),
            grid_subdivs: grid_subdivs.max(8),
        }
    }

    //Evalúa altura y(x, z) en marco LOCAL (m)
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
                //Ondulación suave < 4° de Formación Máaz + borde de Séítah al suroeste
                let maaz = (x * 0.0042 + 0.3).sin() * (z * 0.0038 - 0.4).cos() * 2.4
                    + (x * 0.011 - z * 0.009 + 0.8).sin() * 0.8;
                let sdx = x + 320.0;
                let sdz = z - 260.0;
                let sd2 = sdx * sdx + sdz * sdz;
                let seitah = if sd2 < 240.0 * 240.0 {
                    let u = 1.0 - sd2.sqrt() / 240.0;
                    let mask = u * u * (3.0 - 2.0 * u);
                    (x * 0.25 + z * 0.18).sin() * 1.1 * mask
                } else {
                    0.0
                };
                maaz + seitah
            }
        }
    }

    #[inline]
    pub fn sample_soil(&self, x: f64, z: f64) -> SoilClass {
        match &self.profile {
            TerrainProfile::Flat { soil, .. } | TerrainProfile::PlanarSlope { soil, .. } => *soil,
            TerrainProfile::JezeroLandingZone => {
                let sdx = x + 320.0;
                let sdz = z - 260.0;
                if sdx * sdx + sdz * sdz < 220.0 * 220.0 {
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

    //Construye el colisionador HeightField f64 de Rapier alineado con sample_height(x, z)
    pub fn build_heightfield_collider(&self) -> ColliderBuilder {
        let n = self.grid_subdivs.max(2);
        let verts = n + 1;
        let half_x = self.extent_x_m * 0.5;
        let half_z = self.extent_z_m * 0.5;

        //En Parry HeightField3: fila (row) avanza en +Z, columna (col) avanza en +X; Array2 es columna-mayor
        let mut heights = Array2::repeat(verts, verts, 0.0_f64);
        for col_x in 0..verts {
            let x = -half_x + (col_x as f64 / n as f64) * self.extent_x_m;
            for row_z in 0..verts {
                let z = -half_z + (row_z as f64 / n as f64) * self.extent_z_m;
                heights[(row_z, col_x)] = self.sample_height(x, z);
            }
        }

        let base_soil = self.sample_soil(0.0, 0.0).properties();
        ColliderBuilder::heightfield_with_flags(
            heights,
            Vector::new(self.extent_x_m, 1.0, self.extent_z_m),
            HeightFieldFlags::FIX_INTERNAL_EDGES,
        )
        .friction(base_soil.static_friction)
        .restitution(base_soil.restitution)
    }
}
