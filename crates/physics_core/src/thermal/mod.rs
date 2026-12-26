//Calentamiento aerotermodinámico (Sutton-Graves, Lees) y solver SEB implícito guiados por PlanetConfig.

pub mod ablation;
pub mod failure;
pub mod materials;
pub mod plasma;

use crate::aero::mesh_soa::AeroMeshSoa;
use crate::aero::regimes::eval_cp_max_lut_256;
use crate::aero::world::AeroWorld;
use crate::aero::AeroBodyKinematics;
use crate::atmosphere::AtmosphereSample;
use crate::config::STEFAN_BOLTZMANN_W_M2_K4;
use crate::planet::{PlanetConfig, CP_MAX_LUT_LEN};
use crate::thermal::ablation::{AblationMassTracker, AblativeMaterial};
use crate::thermal::failure::{ThermalFailureCause, ThermalFailureEvent};
use crate::thermal::materials::{ThermalMaterial, MAX_THERMAL_MATERIALS};
use crate::thermal::plasma::{PlasmaState, SahaPlasmaLut};

const NEWTON_MAX_ITERS: usize = 6;
const NEWTON_TOL_K: f64 = 1e-8;
const MIN_WALL_TEMP_K: f64 = 1.0;

#[derive(Debug, Clone, Copy)]
pub struct ThermalStepOutput {
    pub stagnation_conv_flux_w_m2: f64,
    pub stagnation_rad_flux_w_m2: f64,
    pub max_wall_temp_k: f64,
    pub step_ablated_mass_kg: f64,
    pub total_ablated_mass_kg: f64,
    pub current_mass_kg: f64,
    pub needs_inertia_update: bool,
    pub plasma: PlasmaState,
}

//Flujo térmico convectivo de pared fría según Sutton-Graves parametrizado por k_sutton_graves [W/m^2]
#[inline(always)]
pub fn sutton_graves_cold_wall_for_planet(
    k_sutton_graves: f64,
    density_kg_m3: f64,
    nose_radius_m: f64,
    rel_speed_m_s: f64,
) -> f64 {
    let k_sg = k_sutton_graves.max(0.0);
    let rho = density_kg_m3.max(0.0);
    let v = rel_speed_m_s.max(0.0);
    if k_sg <= 0.0 || rho <= 0.0 || v <= 0.0 {
        return 0.0;
    }
    let r_n = nose_radius_m.max(1e-4);
    k_sg * (rho / r_n).sqrt() * (v * v * v)
}

//Flujo convectivo en estancamiento con corrección de entalpía de pared caliente: q0 * (1 - h_w / h_0)
#[inline(always)]
pub fn sutton_graves_hot_wall_for_planet(
    k_sutton_graves: f64,
    cp_j_kg_k: f64,
    density_kg_m3: f64,
    nose_radius_m: f64,
    rel_speed_m_s: f64,
    ambient_temp_k: f64,
    wall_temp_k: f64,
) -> f64 {
    let q_cold = sutton_graves_cold_wall_for_planet(
        k_sutton_graves,
        density_kg_m3,
        nose_radius_m,
        rel_speed_m_s,
    );
    if q_cold <= 0.0 {
        return 0.0;
    }
    let cp = cp_j_kg_k.max(1.0);
    let h_0 = (cp * ambient_temp_k.max(1.0) + 0.5 * rel_speed_m_s * rel_speed_m_s).max(1.0);
    let h_w = cp * wall_temp_k.max(0.0);
    let enthalpy_factor = (1.0 - h_w / h_0).max(0.0);
    q_cold * enthalpy_factor
}

//Flujo radiativo de capa de choque parametrizado por PlanetConfig [W/m^2]
#[inline(always)]
pub fn shock_radiative_stagnation_for_planet(
    rad_coeff: f64,
    vel_threshold_m_s: f64,
    density_kg_m3: f64,
    nose_radius_m: f64,
    rel_speed_m_s: f64,
) -> f64 {
    let rho = density_kg_m3.max(0.0);
    let v = rel_speed_m_s.max(0.0);
    if rad_coeff <= 0.0 || rho <= 1e-12 || v <= vel_threshold_m_s {
        return 0.0;
    }
    let r_n = nose_radius_m.max(1e-4);
    let v_excess_km_s = (v - vel_threshold_m_s) * 1e-3;
    rad_coeff * r_n.powf(0.5) * rho.powf(1.22) * v_excess_km_s.powi(4)
}

//Resuelve implícitamente T_w^{n+1} en el Balance Térmico Superficial (SEB) mediante Newton-Raphson convexo
#[inline]
pub fn solve_seb_newton_raphson(
    prev_temp_k: f64,
    ambient_temp_k: f64,
    q_in_w_m2: f64,
    dt_s: f64,
    material: &AblativeMaterial,
) -> (f64, f64) {
    let t_prev = prev_temp_k.max(MIN_WALL_TEMP_K);
    if dt_s <= 0.0 {
        let (m_dot, _) = material.mass_flux_and_deriv(t_prev);
        return (t_prev, m_dot);
    }

    let t_amb = ambient_temp_k.max(MIN_WALL_TEMP_K);
    let q_in = q_in_w_m2.max(0.0);
    let c_over_dt = material.surface_heat_capacity_j_m2_k.max(1.0) / dt_s;
    let eps_sigma = material.emissivity.clamp(1e-4, 1.0) * STEFAN_BOLTZMANN_W_M2_K4;
    let t_amb4 = t_amb * t_amb * t_amb * t_amb;
    let q_star = material.effective_heat_of_ablation_j_kg.max(0.0);

    //Cota inferior física estricta y semilla superior convexa (convergencia monótona sin undershoot)
    let t_lower = t_prev.min(t_amb).max(MIN_WALL_TEMP_K);
    let t_rad_eq = (t_amb4 + q_in / eps_sigma).powf(0.25);
    let mut t = t_prev.max(t_rad_eq).max(t_lower);

    for _ in 0..NEWTON_MAX_ITERS {
        let t2 = t * t;
        let t3 = t2 * t;
        let t4 = t2 * t2;
        let (m_dot, dm_dot_dt) = material.mass_flux_and_deriv(t);

        let f = c_over_dt * (t - t_prev) + eps_sigma * (t4 - t_amb4) + m_dot * q_star - q_in;
        let df = c_over_dt + 4.0 * eps_sigma * t3 + dm_dot_dt * q_star;

        let step = f / df.max(1e-12);
        let next_t = (t - step).max(t_lower);
        let diff = (next_t - t).abs();
        t = next_t;
        if diff <= NEWTON_TOL_K {
            break;
        }
    }

    let (final_m_dot, _) = material.mass_flux_and_deriv(t);
    (t, final_m_dot)
}

//Resuelve implícitamente T_w^{n+1} en el Balance Térmico Superficial (SEB) usando ThermalMaterial por panel
#[inline]
pub fn solve_seb_newton_raphson_material(
    prev_temp_k: f64,
    ambient_temp_k: f64,
    q_in_w_m2: f64,
    dt_s: f64,
    material: &ThermalMaterial,
) -> (f64, f64) {
    let t_prev = prev_temp_k.max(MIN_WALL_TEMP_K);
    if dt_s <= 0.0 {
        let (m_dot, _) = material.mass_flux_and_deriv(t_prev);
        return (t_prev, m_dot);
    }

    let t_amb = ambient_temp_k.max(MIN_WALL_TEMP_K);
    let q_in = q_in_w_m2.max(0.0);
    let c_over_dt = material.c_th.max(1.0) / dt_s;
    let eps_sigma = material.emissivity.clamp(1e-4, 1.0) * STEFAN_BOLTZMANN_W_M2_K4;
    let t_amb4 = t_amb * t_amb * t_amb * t_amb;
    let q_star = material.q_star.max(0.0);

    //Cota inferior física estricta y semilla superior convexa (convergencia monótona sin undershoot)
    let t_lower = t_prev.min(t_amb).max(MIN_WALL_TEMP_K);
    let t_rad_eq = (t_amb4 + q_in / eps_sigma).powf(0.25);
    let mut t = t_prev.max(t_rad_eq).max(t_lower);

    for _ in 0..NEWTON_MAX_ITERS {
        let t2 = t * t;
        let t3 = t2 * t;
        let t4 = t2 * t2;
        let (m_dot, dm_dot_dt) = material.mass_flux_and_deriv(t);

        let f = c_over_dt * (t - t_prev) + eps_sigma * (t4 - t_amb4) + m_dot * q_star - q_in;
        let df = c_over_dt + 4.0 * eps_sigma * t3 + dm_dot_dt * q_star;

        let step = f / df.max(1e-12);
        let next_t = (t - step).max(t_lower);
        let diff = (next_t - t).abs();
        t = next_t;
        if diff <= NEWTON_TOL_K {
            break;
        }
    }

    let (final_m_dot, _) = material.mass_flux_and_deriv(t);
    (t, final_m_dot)
}

#[derive(Debug, Clone)]
pub struct ThermalSolver {
    pub nose_radius_m: f64,
    pub material: AblativeMaterial,
    pub mass_tracker: AblationMassTracker,
    pub plasma_lut: SahaPlasmaLut,
    has_atmosphere: bool,
    k_sutton_graves: f64,
    cp_j_kg_k: f64,
    shock_rad_coeff: f64,
    shock_rad_vel_threshold_m_s: f64,
    gamma: f64,
    lut_cp_max: [f64; CP_MAX_LUT_LEN],
    cp_mach_min: f64,
    cp_inv_dmach: f64,
    cp_slope_at_min: f64,
}

impl ThermalSolver {
    //Construye el solver térmico parametrizado completamente desde PlanetConfig y AblativeMaterial
    pub fn from_planet(
        planet: &PlanetConfig,
        material: AblativeMaterial,
        nose_radius_m: f64,
        initial_mass_kg: f64,
        max_ablatable_mass_kg: f64,
        antenna_freq_hz: f64,
    ) -> Self {
        Self {
            nose_radius_m: nose_radius_m.max(1e-4),
            material,
            mass_tracker: AblationMassTracker::new(initial_mass_kg, max_ablatable_mass_kg),
            plasma_lut: SahaPlasmaLut::from_planet(planet, antenna_freq_hz),
            has_atmosphere: planet.has_atmosphere,
            k_sutton_graves: planet.k_sutton_graves,
            cp_j_kg_k: planet.cp_j_kg_k(),
            shock_rad_coeff: planet.shock_rad_coeff,
            shock_rad_vel_threshold_m_s: planet.shock_rad_vel_threshold_m_s,
            gamma: planet.gamma,
            lut_cp_max: planet.lut_cp_max,
            cp_mach_min: planet.cp_mach_min,
            cp_inv_dmach: planet.cp_inv_dmach,
            cp_slope_at_min: planet.cp_slope_at_min,
        }
    }

    //Avanza temperaturas de pared, recesión ablativa, pérdida de masa y estado de plasma sobre la malla SoA
    pub fn step(
        &mut self,
        mesh: &mut AeroMeshSoa,
        atmo: &AtmosphereSample,
        kin: &AeroBodyKinematics,
        dt_s: f64,
    ) -> ThermalStepOutput {
        let t_inf = atmo.temperature_k.max(MIN_WALL_TEMP_K);
        let dt_clamped = dt_s.max(0.0);
        let n = mesh.panel_count();

        //Bypass O(1) de calentamiento aerodinámico y plasma en cuerpos sin atmósfera
        if !self.has_atmosphere {
            let mut max_wall_temp = 0.0_f64;
            for i in 0..n {
                let prev_tw = mesh.wall_temps.as_slice()[i];
                let (new_tw, _) =
                    solve_seb_newton_raphson(prev_tw, t_inf, 0.0, dt_clamped, &self.material);
                mesh.wall_temps.as_mut_slice()[i] = new_tw;
                if new_tw > max_wall_temp {
                    max_wall_temp = new_tw;
                }
            }
            return ThermalStepOutput {
                stagnation_conv_flux_w_m2: 0.0,
                stagnation_rad_flux_w_m2: 0.0,
                max_wall_temp_k: max_wall_temp,
                step_ablated_mass_kg: 0.0,
                total_ablated_mass_kg: self.mass_tracker.total_ablated_mass_kg(),
                current_mass_kg: self.mass_tracker.current_mass_kg(),
                needs_inertia_update: self.mass_tracker.needs_inertia_update(),
                plasma: PlasmaState::cold(t_inf, 0.0),
            };
        }

        let rho = atmo.density_kg_m3.max(0.0);
        let p_inf = atmo.pressure_pa.max(0.0);
        let a_sound = atmo.speed_of_sound_m_s.max(1e-3);

        let v_air_cg_local = kin.velocity_cg_local - kin.wind_local;
        let v_air_cg_body = kin.orientation.local_to_body(v_air_cg_local);
        let v_inc_cg = -v_air_cg_body;
        let v_norm = v_inc_cg.norm();

        let mach = if rho > 1e-12 { v_norm / a_sound } else { 0.0 };
        let q_inf = 0.5 * rho * v_norm * v_norm;
        let cp_max = eval_cp_max_lut_256(
            &self.lut_cp_max,
            self.cp_mach_min,
            self.cp_inv_dmach,
            self.cp_slope_at_min,
            self.gamma,
            mach,
        );

        let u_inc = if v_norm > 1e-6 {
            v_inc_cg.scale(1.0 / v_norm)
        } else {
            v_inc_cg.scale(0.0)
        };

        let q_conv_cold_0 = sutton_graves_cold_wall_for_planet(
            self.k_sutton_graves,
            rho,
            self.nose_radius_m,
            v_norm,
        );
        let q_rad_0 = shock_radiative_stagnation_for_planet(
            self.shock_rad_coeff,
            self.shock_rad_vel_threshold_m_s,
            rho,
            self.nose_radius_m,
            v_norm,
        );
        let cp = self.cp_j_kg_k.max(1.0);
        let h_0 = (cp * t_inf + 0.5 * v_norm * v_norm).max(1.0);

        let mut max_wall_temp = 0.0_f64;
        let mut max_stag_conv = 0.0_f64;
        let mut step_ablated_kg = 0.0_f64;

        for i in 0..n {
            let nx = mesh.normals_x.as_slice()[i];
            let ny = mesh.normals_y.as_slice()[i];
            let nz = mesh.normals_z.as_slice()[i];
            let area = mesh.areas.as_slice()[i];
            let prev_tw = mesh.wall_temps.as_slice()[i];

            let cos_theta = (-(nx * u_inc.x() + ny * u_inc.y() + nz * u_inc.z())).max(0.0);
            let q_in = if cos_theta > 0.0 && rho > 1e-12 && v_norm > 1e-4 {
                //Distribución laminar/blunt de Lees: (cos theta)^1.5 sobre la superficie frontal
                let lees_factor = cos_theta * cos_theta.sqrt();
                let h_w = cp * prev_tw.max(0.0);
                let enthalpy_factor = (1.0 - h_w / h_0).max(0.0);
                let q_conv_i = q_conv_cold_0 * enthalpy_factor * lees_factor;
                if q_conv_i > max_stag_conv {
                    max_stag_conv = q_conv_i;
                }
                let q_rad_i = q_rad_0 * (cos_theta * cos_theta * cos_theta);
                q_conv_i + q_rad_i
            } else {
                0.0
            };

            let (new_tw, m_dot_abl) =
                solve_seb_newton_raphson(prev_tw, t_inf, q_in, dt_clamped, &self.material);
            mesh.wall_temps.as_mut_slice()[i] = new_tw;

            if new_tw > max_wall_temp {
                max_wall_temp = new_tw;
            }

            if m_dot_abl > 0.0 && dt_clamped > 0.0 {
                let recession_m = self.material.recession_rate_m_s(m_dot_abl) * dt_clamped;
                mesh.ablation_depths.as_mut_slice()[i] += recession_m;
                step_ablated_kg += m_dot_abl * area * dt_clamped;
            }
        }

        self.mass_tracker.record_mass_loss(step_ablated_kg);

        let plasma = self.plasma_lut.evaluate_state(
            self.nose_radius_m,
            t_inf,
            p_inf,
            q_inf,
            cp_max,
            v_norm,
            mach,
        );

        ThermalStepOutput {
            stagnation_conv_flux_w_m2: max_stag_conv.max(if rho > 1e-12 {
                sutton_graves_hot_wall_for_planet(
                    self.k_sutton_graves,
                    cp,
                    rho,
                    self.nose_radius_m,
                    v_norm,
                    t_inf,
                    max_wall_temp.max(t_inf),
                )
            } else {
                0.0
            }),
            stagnation_rad_flux_w_m2: q_rad_0,
            max_wall_temp_k: max_wall_temp,
            step_ablated_mass_kg: step_ablated_kg,
            total_ablated_mass_kg: self.mass_tracker.total_ablated_mass_kg(),
            current_mass_kg: self.mass_tracker.current_mass_kg(),
            needs_inertia_update: self.mass_tracker.needs_inertia_update(),
            plasma,
        }
    }

    //Avanza temperaturas, recesión y ablación de un cuerpo en AeroWorld leyendo world.materials[material_id[i]]
    pub fn step_body_in_world(
        &mut self,
        world: &mut AeroWorld,
        body_idx: usize,
        atmo: &AtmosphereSample,
        kin: &AeroBodyKinematics,
        dt_s: f64,
    ) -> ThermalStepOutput {
        let t_inf = atmo.temperature_k.max(MIN_WALL_TEMP_K);
        let dt_clamped = dt_s.max(0.0);
        if body_idx >= world.body_count {
            return ThermalStepOutput {
                stagnation_conv_flux_w_m2: 0.0,
                stagnation_rad_flux_w_m2: 0.0,
                max_wall_temp_k: t_inf,
                step_ablated_mass_kg: 0.0,
                total_ablated_mass_kg: self.mass_tracker.total_ablated_mass_kg(),
                current_mass_kg: self.mass_tracker.current_mass_kg(),
                needs_inertia_update: self.mass_tracker.needs_inertia_update(),
                plasma: PlasmaState::cold(t_inf, 0.0),
            };
        }

        let body = world.bodies[body_idx];
        let start = body.panel_start as usize;
        let end = start + (body.panel_count as usize);
        if !body.active || start == end {
            return ThermalStepOutput {
                stagnation_conv_flux_w_m2: 0.0,
                stagnation_rad_flux_w_m2: 0.0,
                max_wall_temp_k: t_inf,
                step_ablated_mass_kg: 0.0,
                total_ablated_mass_kg: self.mass_tracker.total_ablated_mass_kg(),
                current_mass_kg: self.mass_tracker.current_mass_kg(),
                needs_inertia_update: self.mass_tracker.needs_inertia_update(),
                plasma: PlasmaState::cold(t_inf, 0.0),
            };
        }

        //Bypass O(1) de calentamiento aerodinámico y plasma en cuerpos sin atmósfera
        if !self.has_atmosphere {
            let mut max_wall_temp = 0.0_f64;
            for i in start..end {
                let mat_idx = (world.material_id[i] as usize) & (MAX_THERMAL_MATERIALS - 1);
                let mat = world.materials[mat_idx];
                let prev_tw = world.wall_temp[i];
                let (new_tw, _) =
                    solve_seb_newton_raphson_material(prev_tw, t_inf, 0.0, dt_clamped, &mat);
                world.wall_temp[i] = new_tw;
                if new_tw > max_wall_temp {
                    max_wall_temp = new_tw;
                }
                check_and_emit_thermal_failure(world, body_idx, start, i, mat_idx as u8, &mat, new_tw);
            }
            return ThermalStepOutput {
                stagnation_conv_flux_w_m2: 0.0,
                stagnation_rad_flux_w_m2: 0.0,
                max_wall_temp_k: max_wall_temp,
                step_ablated_mass_kg: 0.0,
                total_ablated_mass_kg: self.mass_tracker.total_ablated_mass_kg(),
                current_mass_kg: self.mass_tracker.current_mass_kg(),
                needs_inertia_update: self.mass_tracker.needs_inertia_update(),
                plasma: PlasmaState::cold(t_inf, 0.0),
            };
        }

        let r_nose = body.r_nose.max(1e-4);
        let rho = atmo.density_kg_m3.max(0.0);
        let p_inf = atmo.pressure_pa.max(0.0);
        let a_sound = atmo.speed_of_sound_m_s.max(1e-3);

        let v_air_cg_local = kin.velocity_cg_local - kin.wind_local;
        let v_air_cg_body = kin.orientation.local_to_body(v_air_cg_local);
        let v_inc_cg = -v_air_cg_body;
        let v_norm = v_inc_cg.norm();

        let mach = if rho > 1e-12 { v_norm / a_sound } else { 0.0 };
        let q_inf = 0.5 * rho * v_norm * v_norm;
        let cp_max = eval_cp_max_lut_256(
            &self.lut_cp_max,
            self.cp_mach_min,
            self.cp_inv_dmach,
            self.cp_slope_at_min,
            self.gamma,
            mach,
        );

        let u_inc = if v_norm > 1e-6 {
            v_inc_cg.scale(1.0 / v_norm)
        } else {
            v_inc_cg.scale(0.0)
        };

        let q_conv_cold_0 =
            sutton_graves_cold_wall_for_planet(self.k_sutton_graves, rho, r_nose, v_norm);
        let q_rad_0 = shock_radiative_stagnation_for_planet(
            self.shock_rad_coeff,
            self.shock_rad_vel_threshold_m_s,
            rho,
            r_nose,
            v_norm,
        );
        let cp = self.cp_j_kg_k.max(1.0);
        let h_0 = (cp * t_inf + 0.5 * v_norm * v_norm).max(1.0);

        let mut max_wall_temp = 0.0_f64;
        let mut max_stag_conv = 0.0_f64;
        let mut step_ablated_kg = 0.0_f64;

        for i in start..end {
            let nx = world.nx[i];
            let ny = world.ny[i];
            let nz = world.nz[i];
            let area = world.area[i];
            let prev_tw = world.wall_temp[i];
            let mat_idx = (world.material_id[i] as usize) & (MAX_THERMAL_MATERIALS - 1);
            let mat = world.materials[mat_idx];
            let exposed = ((body.active_exposure & world.exposure_bit[i]) != 0) as u8 as f64;

            let cos_theta = (-(nx * u_inc.x() + ny * u_inc.y() + nz * u_inc.z())).max(0.0);
            let q_in = if exposed > 0.0 && cos_theta > 0.0 && rho > 1e-12 && v_norm > 1e-4 {
                //Distribución laminar/blunt de Lees: (cos theta)^1.5 sobre la superficie frontal expuesta
                let lees_factor = cos_theta * cos_theta.sqrt();
                let h_w = cp * prev_tw.max(0.0);
                let enthalpy_factor = (1.0 - h_w / h_0).max(0.0);
                let q_conv_i = q_conv_cold_0 * enthalpy_factor * lees_factor;
                if q_conv_i > max_stag_conv {
                    max_stag_conv = q_conv_i;
                }
                let q_rad_i = q_rad_0 * (cos_theta * cos_theta * cos_theta);
                q_conv_i + q_rad_i
            } else {
                0.0
            };

            let (new_tw, m_dot_abl) =
                solve_seb_newton_raphson_material(prev_tw, t_inf, q_in, dt_clamped, &mat);
            world.wall_temp[i] = new_tw;

            if new_tw > max_wall_temp {
                max_wall_temp = new_tw;
            }

            if m_dot_abl > 0.0 && dt_clamped > 0.0 {
                let recession_m = mat.recession_rate_m_s(m_dot_abl) * dt_clamped;
                world.ablation_depth[i] += recession_m;
                step_ablated_kg += m_dot_abl * area * dt_clamped;
            }

            check_and_emit_thermal_failure(world, body_idx, start, i, mat_idx as u8, &mat, new_tw);
        }

        self.mass_tracker.record_mass_loss(step_ablated_kg);

        let plasma = self
            .plasma_lut
            .evaluate_state(r_nose, t_inf, p_inf, q_inf, cp_max, v_norm, mach);

        ThermalStepOutput {
            stagnation_conv_flux_w_m2: max_stag_conv.max(if rho > 1e-12 {
                sutton_graves_hot_wall_for_planet(
                    self.k_sutton_graves,
                    cp,
                    rho,
                    r_nose,
                    v_norm,
                    t_inf,
                    max_wall_temp.max(t_inf),
                )
            } else {
                0.0
            }),
            stagnation_rad_flux_w_m2: q_rad_0,
            max_wall_temp_k: max_wall_temp,
            step_ablated_mass_kg: step_ablated_kg,
            total_ablated_mass_kg: self.mass_tracker.total_ablated_mass_kg(),
            current_mass_kg: self.mass_tracker.current_mass_kg(),
            needs_inertia_update: self.mass_tracker.needs_inertia_update(),
            plasma,
        }
    }
}

//Dispara ThermalFailureEvent cuando el panel alcanza t_fail o agota su espesor ablativo
#[inline(always)]
fn check_and_emit_thermal_failure(
    world: &mut AeroWorld,
    body_idx: usize,
    body_panel_start: usize,
    panel_idx: usize,
    material_id: u8,
    mat: &ThermalMaterial,
    wall_temp_k: f64,
) {
    let depth = world.ablation_depth[panel_idx];
    let over_temp = wall_temp_k >= mat.t_fail;
    let burnthrough = mat.thickness > 0.0 && depth >= mat.thickness;
    let fail_bits = (over_temp as u8) | ((burnthrough as u8) << 1);
    if (fail_bits & !world.panel_failed[panel_idx]) != 0 {
        world.panel_failed[panel_idx] |= fail_bits;
        let cause = match fail_bits {
            1 => ThermalFailureCause::OverTemperature,
            2 => ThermalFailureCause::AblationBurnthrough,
            _ => ThermalFailureCause::Both,
        };
        world.thermal_failures.push(ThermalFailureEvent {
            body_id: body_idx as u16,
            panel_index: panel_idx as u32,
            local_panel_index: (panel_idx - body_panel_start) as u32,
            material_id,
            cause,
            wall_temp_k,
            t_fail_k: mat.t_fail,
            ablation_depth_m: depth,
            thickness_m: mat.thickness,
        });
    }
}
