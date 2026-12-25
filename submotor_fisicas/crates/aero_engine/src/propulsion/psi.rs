//Interacción Pluma-Suelo (PSI) mediante raycasts Rapier (< 65 m AGL) y campo de reflujo radial (Zero-Alloc).

use core::f64::consts::PI;

use rapier3d_f64::prelude::*;

use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use crate::propulsion::MR80B_ENGINE_COUNT;

pub const PSI_RAYCAST_MAX_DIST_M: f64 = 65.0;
pub const PSI_MAX_PLUMES: usize = MR80B_ENGINE_COUNT;
const PSI_MIN_HIT_DIST_M: f64 = 1.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PsiPlumeHit {
    pub active: bool,
    pub impact_point_local: Vec3Local,
    pub surface_normal_local: Vec3Local,
    pub hit_distance_m: f64,
    pub stagnation_pressure_pa: f64,
    pub radial_outflow_m_s: f64,
    pub dust_intensity: f64,
}

impl PsiPlumeHit {
    #[inline]
    pub const fn inactive() -> Self {
        Self {
            active: false,
            impact_point_local: Vec3Local::zero(),
            surface_normal_local: Vec3Local::new(0.0, 1.0, 0.0),
            hit_distance_m: 0.0,
            stagnation_pressure_pa: 0.0,
            radial_outflow_m_s: 0.0,
            dust_intensity: 0.0,
        }
    }
}

//Estado completo del campo PSI producido en t y consumido por wind.rs en t+1 y dust_particles.ts (Zero-Alloc)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PsiFieldState {
    pub plumes: [PsiPlumeHit; PSI_MAX_PLUMES],
    pub active_hit_count: usize,
    pub combined_stagnation_pressure_pa: f64,
    pub max_radial_outflow_m_s: f64,
    pub dust_intensity: f64,
    pub centroid_impact_local: Vec3Local,
}

impl PsiFieldState {
    #[inline]
    pub const fn empty() -> Self {
        Self {
            plumes: [PsiPlumeHit::inactive(); PSI_MAX_PLUMES],
            active_hit_count: 0,
            combined_stagnation_pressure_pa: 0.0,
            max_radial_outflow_m_s: 0.0,
            dust_intensity: 0.0,
            centroid_impact_local: Vec3Local::zero(),
        }
    }

    //Evalúa el viento de reflujo radial y fuente ascendente generado por las plumas activas en t-1
    #[inline]
    pub fn sample_reflow_wind_at(&self, query_pos_local: Vec3Local) -> Vec3Local {
        if self.active_hit_count == 0 {
            return Vec3Local::zero();
        }

        let mut total_wind = Vec3Local::zero();
        for hit in &self.plumes {
            if !hit.active || hit.radial_outflow_m_s <= 1e-3 {
                continue;
            }
            let offset = query_pos_local - hit.impact_point_local;
            let n = hit.surface_normal_local;
            let h_above = offset.dot(n).max(0.0);
            if h_above > 30.0 {
                continue;
            }

            let tangent = offset - n.scale(offset.dot(n));
            let r_sq = tangent.norm_squared();
            let r = r_sq.sqrt();
            //Chorro de pared radial que decae con distancia lateral y altura sobre el punto de impacto
            let vert_decay = (-h_above / 4.5).exp();
            let radial_decay = 1.0 / (1.0 + 0.08 * r_sq);
            let wall_jet_speed = hit.radial_outflow_m_s * 0.28 * vert_decay * radial_decay;

            if r > 0.25 {
                total_wind = total_wind + tangent.scale(wall_jet_speed / r);
            }
            //Efecto fuente ascendente débil en el centro de convergencia de los chorros inclinados
            let fountain_speed = hit.radial_outflow_m_s * 0.06 * (-r_sq / 12.0).exp() * (-h_above / 8.0).exp();
            total_wind = total_wind + n.scale(fountain_speed);
        }

        total_wind
    }
}

impl Default for PsiFieldState {
    fn default() -> Self {
        Self::empty()
    }
}

//Lanza raycasts de Rapier a lo largo de -d_j por cada motor activo (< 65 m AGL) sin alocaciones
#[allow(clippy::too_many_arguments)]
pub fn evaluate_psi_raycasts(
    world: &PhysicsWorld,
    terrain_group: Group,
    craft_pos_local: Vec3Local,
    craft_rot: QuatBodyToLocal,
    nozzle_positions_body: &[Vec3Body; MR80B_ENGINE_COUNT],
    thrust_dirs_body: &[Vec3Body; MR80B_ENGINE_COUNT],
    engine_net_thrusts_n: &[f64; MR80B_ENGINE_COUNT],
    density_kg_m3: f64,
) -> PsiFieldState {
    let mut state = PsiFieldState::empty();
    let rho = density_kg_m3.max(1e-5);
    let filter = QueryFilter::only_fixed().groups(InteractionGroups::new(
        Group::ALL,
        terrain_group,
        InteractionTestMode::And,
    ));

    let mut weighted_centroid = Vec3Local::zero();
    let mut total_weight = 0.0;

    for j in 0..MR80B_ENGINE_COUNT {
        let thrust = engine_net_thrusts_n[j];
        if thrust <= 1.0 {
            continue;
        }
        let exhaust_local = -craft_rot.body_to_local(thrust_dirs_body[j]);
        let Some(ray_dir) = exhaust_local.try_normalize() else {
            continue;
        };
        let nozzle_world = craft_pos_local + craft_rot.body_to_local(nozzle_positions_body[j]);
        let ray = Ray::new(nozzle_world.to_glam(), ray_dir.to_glam());

        if let Some((_, hit)) =
            world.cast_ray_and_get_normal(&ray, PSI_RAYCAST_MAX_DIST_M, true, filter)
        {
            let hit_dist = hit.time_of_impact;
            if hit_dist < PSI_RAYCAST_MAX_DIST_M && hit_dist.is_finite() {
                let h_eff = hit_dist.max(PSI_MIN_HIT_DIST_M);
                let p_stag = thrust / (2.0 * PI * h_eff * h_eff);
                let radial_v = (2.0 * p_stag / rho).sqrt();
                let dust = ((p_stag - 2.5) / 80.0).clamp(0.0, 1.0);
                let impact_pt = nozzle_world + ray_dir.scale(hit_dist);
                let normal = Vec3Local::from_glam(hit.normal)
                    .try_normalize()
                    .unwrap_or(Vec3Local::new(0.0, 1.0, 0.0));

                state.plumes[j] = PsiPlumeHit {
                    active: true,
                    impact_point_local: impact_pt,
                    surface_normal_local: normal,
                    hit_distance_m: hit_dist,
                    stagnation_pressure_pa: p_stag,
                    radial_outflow_m_s: radial_v,
                    dust_intensity: dust,
                };
                state.active_hit_count += 1;
                state.combined_stagnation_pressure_pa += p_stag;
                if radial_v > state.max_radial_outflow_m_s {
                    state.max_radial_outflow_m_s = radial_v;
                }
                weighted_centroid = weighted_centroid + impact_pt.scale(p_stag);
                total_weight += p_stag;
            }
        }
    }

    if total_weight > 1e-9 {
        state.centroid_impact_local = weighted_centroid.scale(1.0 / total_weight);
        //Intensidad combinada de levantamiento de regolito fino marciano (umbral ~2.5 Pa de estancamiento)
        state.dust_intensity = ((state.combined_stagnation_pressure_pa - 2.5) / 180.0).clamp(0.0, 1.0);
    }

    state
}
