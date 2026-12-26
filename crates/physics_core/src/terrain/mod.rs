//Modelo genérico de terreno planetario (HeightField f64, malla de alturas + materiales) y clasificación de suelos.

pub mod terramechanics;

use rapier3d_f64::parry::shape::HeightFieldFlags;
use rapier3d_f64::parry::utils::Array2;
use rapier3d_f64::prelude::{ColliderBuilder, SharedShape, Vector};

use crate::math::frames::Vec3Local;
use crate::planet::{BekkerWongParams, PlanetConfig};

//Caída geométrica por curvatura esférica de radio R en el marco tangente LOCAL
#[inline]
pub fn spherical_curvature_drop(x: f64, z: f64, radius_m: f64) -> f64 {
    let r_safe = radius_m.max(1.0);
    let r2 = x * x + z * z;
    let r_sq = r_safe * r_safe;
    if r2 >= r_sq * 0.25 {
        return -r2 / (2.0 * r_safe);
    }
    (r_sq - r2).sqrt() - r_safe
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

impl From<BekkerWongParams> for SoilProperties {
    #[inline]
    fn from(p: BekkerWongParams) -> Self {
        Self {
            static_friction: p.static_friction,
            dynamic_friction: p.dynamic_friction,
            restitution: p.restitution,
            kc_n_mn1: p.kc_n_mn1,
            kphi_n_mn2: p.kphi_n_mn2,
            sinkage_exponent_n: p.sinkage_exponent_n,
            cohesion_pa: p.cohesion_pa,
            friction_angle_rad: p.friction_angle_rad,
            shear_modulus_k_m: p.shear_modulus_k_m,
            is_deformable: p.is_deformable,
        }
    }
}

impl SoilClass {
    #[inline]
    pub const fn from_material_id(material_id: u8) -> Self {
        match material_id {
            1 => SoilClass::LooseSand,
            2 => SoilClass::BasaltRock,
            _ => SoilClass::CompactedRegolith,
        }
    }

    #[inline]
    pub const fn to_material_id(self) -> u8 {
        match self {
            SoilClass::CompactedRegolith => 0,
            SoilClass::LooseSand => 1,
            SoilClass::BasaltRock => 2,
        }
    }

    //Propiedades mecánicas y de Bekker-Wong por defecto para cada clase base de suelo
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

//Descriptor procedural externo sin asignaciones en heap para terrenos globales recentrables
#[derive(Debug, Clone, Copy)]
pub struct ProceduralSurface {
    pub sample_height_fn: fn(f64, f64) -> f64,
    pub sample_material_fn: fn(f64, f64) -> u8,
    pub global_surface_radius_fn: Option<fn(Vec3Local) -> f64>,
    pub local_patch_radius_m: f64,
    pub recenter_enabled: bool,
    pub zero_elev_offset_m: f64,
    pub curvature_drop_radius_m: Option<f64>,
}

#[derive(Debug, Clone)]
pub enum TerrainProfile {
    Flat {
        base_y_m: f64,
        material_id: u8,
    },
    PlanarSlope {
        slope_x_rad: f64,
        material_id: u8,
        obstacle: Option<BumpObstacle>,
    },
    HeightGrid {
        heights: Vec<f64>,
        material_map: Vec<u8>,
        rows: usize,
        cols: usize,
        height_scale: f64,
    },
    Procedural(ProceduralSurface),
}

#[derive(Debug, Clone)]
pub struct TerrainDem {
    pub profile: TerrainProfile,
    pub center_x_m: f64,
    pub center_z_m: f64,
    pub extent_x_m: f64,
    pub extent_z_m: f64,
    pub grid_subdivs: usize,
}

impl TerrainDem {
    //Construye un terreno genérico desde malla de alturas fila-mayor (row_z * cols + col_x) y mapa de materiales
    pub fn from_height_grid(
        heights: &[f64],
        rows: usize,
        cols: usize,
        scale: [f64; 3],
        material_map: &[u8],
    ) -> Self {
        let safe_rows = rows.max(2);
        let safe_cols = cols.max(2);
        let total = safe_rows * safe_cols;

        let mut h_buf = vec![0.0_f64; total];
        let copy_h = heights.len().min(total);
        h_buf[..copy_h].copy_from_slice(&heights[..copy_h]);

        let mut m_buf = vec![0_u8; total];
        let copy_m = material_map.len().min(total);
        m_buf[..copy_m].copy_from_slice(&material_map[..copy_m]);

        let extent_x_m = scale[0].abs().max(1e-3);
        let height_scale = if scale[1].is_finite() { scale[1] } else { 1.0 };
        let extent_z_m = scale[2].abs().max(1e-3);

        Self {
            profile: TerrainProfile::HeightGrid {
                heights: h_buf,
                material_map: m_buf,
                rows: safe_rows,
                cols: safe_cols,
                height_scale,
            },
            center_x_m: 0.0,
            center_z_m: 0.0,
            extent_x_m,
            extent_z_m,
            grid_subdivs: safe_rows.max(safe_cols) - 1,
        }
    }

    //Construye un terreno procedural externo con soporte opcional de recentrado y radio global
    pub fn from_procedural(
        surface: ProceduralSurface,
        extent_x_m: f64,
        extent_z_m: f64,
        grid_subdivs: usize,
    ) -> Self {
        Self {
            profile: TerrainProfile::Procedural(surface),
            center_x_m: 0.0,
            center_z_m: 0.0,
            extent_x_m: extent_x_m.max(10.0),
            extent_z_m: extent_z_m.max(10.0),
            grid_subdivs: grid_subdivs.max(4),
        }
    }

    pub fn flat(extent_m: f64, grid_subdivs: usize, material_id: u8) -> Self {
        Self {
            profile: TerrainProfile::Flat {
                base_y_m: 0.0,
                material_id,
            },
            center_x_m: 0.0,
            center_z_m: 0.0,
            extent_x_m: extent_m.max(10.0),
            extent_z_m: extent_m.max(10.0),
            grid_subdivs: grid_subdivs.max(4),
        }
    }

    pub fn flat_regolith(extent_m: f64, grid_subdivs: usize) -> Self {
        Self::flat(extent_m, grid_subdivs, SoilClass::CompactedRegolith.to_material_id())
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
                material_id: soil.to_material_id(),
                obstacle,
            },
            center_x_m: 0.0,
            center_z_m: 0.0,
            extent_x_m: extent_m.max(10.0),
            extent_z_m: extent_m.max(10.0),
            grid_subdivs: grid_subdivs.max(8),
        }
    }

    #[inline]
    pub fn with_center(mut self, center_x_m: f64, center_z_m: f64) -> Self {
        self.center_x_m = center_x_m;
        self.center_z_m = center_z_m;
        self
    }

    #[inline]
    pub fn is_inside_patch(&self, x: f64, z: f64) -> bool {
        (x - self.center_x_m).abs() <= self.extent_x_m * 0.5
            && (z - self.center_z_m).abs() <= self.extent_z_m * 0.5
    }

    #[inline]
    pub fn recenter_enabled(&self) -> bool {
        matches!(
            self.profile,
            TerrainProfile::Procedural(ProceduralSurface {
                recenter_enabled: true,
                ..
            })
        )
    }

    #[inline]
    pub fn has_global_surface(&self) -> bool {
        matches!(
            self.profile,
            TerrainProfile::Procedural(ProceduralSurface {
                global_surface_radius_fn: Some(_),
                ..
            })
        )
    }

    #[inline]
    pub fn local_patch_radius_m(&self) -> f64 {
        match self.profile {
            TerrainProfile::Procedural(s) => s.local_patch_radius_m,
            _ => 0.5 * self.extent_x_m.hypot(self.extent_z_m),
        }
    }

    #[inline]
    pub fn global_surface_radius(&self, pos_local: Vec3Local, default_radius_m: f64) -> f64 {
        match self.profile {
            TerrainProfile::Procedural(ProceduralSurface {
                global_surface_radius_fn: Some(f),
                ..
            }) => f(pos_local),
            _ => default_radius_m,
        }
    }

    //Evalúa altura y(x, z) en marco LOCAL (m) sin asignaciones en heap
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
            TerrainProfile::HeightGrid {
                heights,
                rows,
                cols,
                height_scale,
                ..
            } => {
                let half_x = self.extent_x_m * 0.5;
                let half_z = self.extent_z_m * 0.5;
                let u = ((x - (self.center_x_m - half_x)) / self.extent_x_m.max(1e-6))
                    .clamp(0.0, 1.0)
                    * ((*cols - 1) as f64);
                let v = ((z - (self.center_z_m - half_z)) / self.extent_z_m.max(1e-6))
                    .clamp(0.0, 1.0)
                    * ((*rows - 1) as f64);
                let c0 = (u as usize).min(*cols - 2);
                let r0 = (v as usize).min(*rows - 2);
                let tx = (u - (c0 as f64)).clamp(0.0, 1.0);
                let tz = (v - (r0 as f64)).clamp(0.0, 1.0);

                let row0 = r0 * (*cols);
                let row1 = (r0 + 1) * (*cols);
                let h00 = heights[row0 + c0];
                let h10 = heights[row0 + c0 + 1];
                let h01 = heights[row1 + c0];
                let h11 = heights[row1 + c0 + 1];
                let h0 = h00 + (h10 - h00) * tx;
                let h1 = h01 + (h11 - h01) * tx;
                (h0 + (h1 - h0) * tz) * (*height_scale)
            }
            TerrainProfile::Procedural(s) => {
                let mut h = (s.sample_height_fn)(x, z) - s.zero_elev_offset_m;
                if let Some(r_curv) = s.curvature_drop_radius_m {
                    h += spherical_curvature_drop(x, z, r_curv);
                }
                h
            }
        }
    }

    //Devuelve el identificador de material de superficie [0..TERRAIN_MATERIAL_COUNT) en (x, z)
    #[inline]
    pub fn sample_material_id(&self, x: f64, z: f64) -> u8 {
        match &self.profile {
            TerrainProfile::Flat { material_id, .. }
            | TerrainProfile::PlanarSlope { material_id, .. } => *material_id,
            TerrainProfile::HeightGrid {
                material_map,
                rows,
                cols,
                ..
            } => {
                let half_x = self.extent_x_m * 0.5;
                let half_z = self.extent_z_m * 0.5;
                let u = ((x - (self.center_x_m - half_x)) / self.extent_x_m.max(1e-6))
                    .clamp(0.0, 1.0)
                    * ((*cols - 1) as f64);
                let v = ((z - (self.center_z_m - half_z)) / self.extent_z_m.max(1e-6))
                    .clamp(0.0, 1.0)
                    * ((*rows - 1) as f64);
                let c = (u.round() as usize).min(*cols - 1);
                let r = (v.round() as usize).min(*rows - 1);
                material_map[r * (*cols) + c]
            }
            TerrainProfile::Procedural(s) => (s.sample_material_fn)(x, z),
        }
    }

    #[inline]
    pub fn sample_soil(&self, x: f64, z: f64) -> SoilClass {
        SoilClass::from_material_id(self.sample_material_id(x, z))
    }

    #[inline]
    pub fn sample_bekker_wong(&self, planet: &PlanetConfig, x: f64, z: f64) -> BekkerWongParams {
        planet.terrain_material(self.sample_material_id(x, z))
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
    pub fn build_heightfield_shape(&self) -> SharedShape {
        if let TerrainProfile::HeightGrid {
            heights,
            rows,
            cols,
            height_scale,
            ..
        } = &self.profile
        {
            //En Parry HeightField3: fila (row) avanza en +Z, columna (col) avanza en +X
            let mut hf = Array2::repeat(*rows, *cols, 0.0_f64);
            for col_x in 0..*cols {
                for row_z in 0..*rows {
                    hf[(row_z, col_x)] = heights[row_z * (*cols) + col_x];
                }
            }
            return SharedShape::heightfield_with_flags(
                hf,
                Vector::new(self.extent_x_m, *height_scale, self.extent_z_m),
                HeightFieldFlags::FIX_INTERNAL_EDGES,
            );
        }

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

        SharedShape::heightfield_with_flags(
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

#[cfg(test)]
mod tests {
    use super::*;
    use rapier3d_f64::prelude::*;

    #[test]
    fn height_grid_interpolates_heights_materials_and_matches_rapier_heightfield_raycasts() {
        //Rejilla no cuadrada (rows=5 en Z, cols=9 en X) con pendiente lineal z_h = 0.25*x - 0.1*z + 4.0
        let rows = 5usize;
        let cols = 9usize;
        let extent_x = 80.0;
        let extent_z = 40.0;
        let height_scale = 2.0;

        let mut heights = vec![0.0_f64; rows * cols];
        let mut materials = vec![0_u8; rows * cols];
        for r in 0..rows {
            let z = -extent_z * 0.5 + (r as f64 / (rows - 1) as f64) * extent_z;
            for c in 0..cols {
                let x = -extent_x * 0.5 + (c as f64 / (cols - 1) as f64) * extent_x;
                heights[r * cols + c] = (0.25 * x - 0.10 * z + 4.0) / height_scale;
                materials[r * cols + c] = if x > 10.0 {
                    2
                } else if z < -5.0 {
                    1
                } else {
                    0
                };
            }
        }

        let dem = TerrainDem::from_height_grid(
            &heights,
            rows,
            cols,
            [extent_x, height_scale, extent_z],
            &materials,
        );

        let h_center = dem.sample_height(0.0, 0.0);
        assert!((h_center - 4.0).abs() < 1e-12);
        let h_pt = dem.sample_height(15.0, -7.5);
        let expected_pt = 0.25 * 15.0 - 0.10 * (-7.5) + 4.0;
        assert!((h_pt - expected_pt).abs() < 1e-12);

        assert_eq!(dem.sample_material_id(25.0, 0.0), 2);
        assert_eq!(dem.sample_soil(25.0, 0.0), SoilClass::BasaltRock);
        assert_eq!(dem.sample_material_id(-10.0, -15.0), 1);
        assert_eq!(dem.sample_soil(-10.0, -15.0), SoilClass::LooseSand);
        assert_eq!(dem.sample_material_id(0.0, 10.0), 0);

        //Verifica paridad exacta con el colisionador HeightField de Rapier mediante raycasts verticales
        let mut world = PhysicsWorld::new();
        world.insert(RigidBodyBuilder::fixed(), dem.build_heightfield_collider());
        world.step();

        for &(qx, qz) in &[(-22.5, 8.0), (0.0, 0.0), (15.0, -7.5), (30.0, 12.0)] {
            let ray = Ray::new(Vector::new(qx, 100.0, qz), Vector::new(0.0, -1.0, 0.0));
            let (_, hit) = world
                .cast_ray_and_get_normal(&ray, 200.0, true, QueryFilter::only_fixed())
                .expect("impacto contra HeightField");
            let hit_y = 100.0 - hit.time_of_impact;
            let sampled_y = dem.sample_height(qx, qz);
            assert!(
                (hit_y - sampled_y).abs() < 1e-9,
                "desajuste HeightField en ({qx}, {qz}): ray={hit_y}, dem={sampled_y}"
            );
        }
    }
}
