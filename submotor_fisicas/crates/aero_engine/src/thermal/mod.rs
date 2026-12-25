//Calentamiento aerotermodinámico (Sutton-Graves, distribución de Lees) y solver SEB implícito por Newton-Raphson.

pub mod ablation;
pub mod plasma;

use crate::aero::mesh_soa::AeroMeshSoa;
use crate::aero::regimes::RayleighPitotLut;
use crate::aero::AeroBodyKinematics;
use crate::atmosphere::AtmosphereSample;
use crate::config::{
    MARS2020_ENTRY_MASS_KG, MARS2020_NOSE_RADIUS_M, MARS_CP_J_KG_K, MARS_GAMMA,
    MARS_SUTTON_GRAVES_K, STEFAN_BOLTZMANN_W_M2_K4,
};
use crate::thermal::ablation::{AblationMassTracker, PicaProperties};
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

//Flujo térmico convectivo de pared fría en el punto de estancamiento según Sutton-Graves [W/m^2]
#[inline]
pub fn sutton_graves_cold_wall_w_m2(
    density_kg_m3: f64,
    nose_radius_m: f64,
    rel_speed_m_s: f64,
) -> f64 {
    let rho = density_kg_m3.max(0.0);
    let r_n = nose_radius_m.max(1e-4);
    let v = rel_speed_m_s.max(0.0);
    MARS_SUTTON_GRAVES_K * (rho / r_n).sqrt() * (v * v * v)
}

//Flujo convectivo en estancamiento con corrección de entalpía de pared caliente: q0 * (1 - h_w / h_0)
#[inline]
pub fn sutton_graves_hot_wall_w_m2(
    density_kg_m3: f64,
    nose_radius_m: f64,
    rel_speed_m_s: f64,
    ambient_temp_k: f64,
    wall_temp_k: f64,
) -> f64 {
    let q_cold = sutton_graves_cold_wall_w_m2(density_kg_m3, nose_radius_m, rel_speed_m_s);
    if q_cold <= 0.0 {
        return 0.0;
    }
    let h_0 = (MARS_CP_J_KG_K * ambient_temp_k.max(1.0) + 0.5 * rel_speed_m_s * rel_speed_m_s).max(1.0);
    let h_w = MARS_CP_J_KG_K * wall_temp_k.max(0.0);
    let enthalpy_factor = (1.0 - h_w / h_0).max(0.0);
    q_cold * enthalpy_factor
}

//Estimación de flujo radiativo de capa de choque en CO2 a alta velocidad (> 3.2 km/s) [W/m^2]
#[inline]
pub fn shock_radiative_stagnation_w_m2(
    density_kg_m3: f64,
    nose_radius_m: f64,
    rel_speed_m_s: f64,
) -> f64 {
    let rho = density_kg_m3.max(0.0);
    let v = rel_speed_m_s.max(0.0);
    if rho <= 1e-12 || v <= 3_200.0 {
        return 0.0;
    }
    let r_n = nose_radius_m.max(1e-4);
    let v_km_s = v * 1e-3;
    //Correlación tipo Tauber-Sutton para radiación molecular CO/CO2 en entradas marcianas
    1.8e3 * r_n.powf(0.5) * rho.powf(1.22) * (v_km_s - 3.2).powi(4)
}

//Resuelve implícitamente T_w^{n+1} en el Balance Térmico Superficial (SEB) mediante Newton-Raphson convexo
#[inline]
pub fn solve_seb_newton_raphson(
    prev_temp_k: f64,
    ambient_temp_k: f64,
    q_in_w_m2: f64,
    dt_s: f64,
    pica: &PicaProperties,
) -> (f64, f64) {
    let t_prev = prev_temp_k.max(MIN_WALL_TEMP_K);
    if dt_s <= 0.0 {
        let (m_dot, _) = pica.mass_flux_and_deriv(t_prev);
        return (t_prev, m_dot);
    }

    let t_amb = ambient_temp_k.max(MIN_WALL_TEMP_K);
    let q_in = q_in_w_m2.max(0.0);
    let c_over_dt = pica.surface_heat_capacity_j_m2_k.max(1.0) / dt_s;
    let eps_sigma = pica.emissivity.clamp(1e-4, 1.0) * STEFAN_BOLTZMANN_W_M2_K4;
    let t_amb4 = t_amb * t_amb * t_amb * t_amb;
    let q_star = pica.effective_heat_of_ablation_j_kg.max(0.0);

    //Cota inferior física estricta y semilla superior convexa (teorema de Darboux: convergencia monótona sin undershoot)
    let t_lower = t_prev.min(t_amb).max(MIN_WALL_TEMP_K);
    let t_rad_eq = (t_amb4 + q_in / eps_sigma).powf(0.25);
    let mut t = t_prev.max(t_rad_eq).max(t_lower);

    for _ in 0..NEWTON_MAX_ITERS {
        let t2 = t * t;
        let t3 = t2 * t;
        let t4 = t2 * t2;
        let (m_dot, dm_dot_dt) = pica.mass_flux_and_deriv(t);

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

    let (final_m_dot, _) = pica.mass_flux_and_deriv(t);
    (t, final_m_dot)
}

#[derive(Debug, Clone)]
pub struct ThermalSolver {
    pub nose_radius_m: f64,
    pub pica: PicaProperties,
    pub mass_tracker: AblationMassTracker,
    pub plasma_lut: SahaPlasmaLut,
    cp_max_lut: RayleighPitotLut,
}

impl ThermalSolver {
    pub fn new_mars2020() -> Self {
        Self {
            nose_radius_m: MARS2020_NOSE_RADIUS_M,
            pica: PicaProperties::mars2020_pica(),
            mass_tracker: AblationMassTracker::new(MARS2020_ENTRY_MASS_KG, 120.0),
            plasma_lut: SahaPlasmaLut::mars2020_uhf(),
            cp_max_lut: RayleighPitotLut::new(MARS_GAMMA),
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
        let rho = atmo.density_kg_m3.max(0.0);
        let t_inf = atmo.temperature_k.max(MIN_WALL_TEMP_K);
        let p_inf = atmo.pressure_pa.max(0.0);
        let a_sound = atmo.speed_of_sound_m_s.max(1e-3);

        let v_air_cg_local = kin.velocity_cg_local - kin.wind_local;
        let v_air_cg_body = kin.orientation.local_to_body(v_air_cg_local);
        let v_inc_cg = -v_air_cg_body;
        let v_norm = v_inc_cg.norm();

        let mach = if rho > 1e-12 { v_norm / a_sound } else { 0.0 };
        let q_inf = 0.5 * rho * v_norm * v_norm;
        let cp_max = self.cp_max_lut.eval(mach);

        let u_inc = if v_norm > 1e-6 {
            v_inc_cg.scale(1.0 / v_norm)
        } else {
            v_inc_cg.scale(0.0)
        };

        let q_conv_cold_0 = sutton_graves_cold_wall_w_m2(rho, self.nose_radius_m, v_norm);
        let q_rad_0 = shock_radiative_stagnation_w_m2(rho, self.nose_radius_m, v_norm);
        let h_0 = (MARS_CP_J_KG_K * t_inf + 0.5 * v_norm * v_norm).max(1.0);

        let n = mesh.panel_count();
        let dt_clamped = dt_s.max(0.0);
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
                //Distribución laminar/blunt de Lees: (cos theta)^1.5 sobre el escudo frontal
                let lees_factor = cos_theta * cos_theta.sqrt();
                let h_w = MARS_CP_J_KG_K * prev_tw.max(0.0);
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
                solve_seb_newton_raphson(prev_tw, t_inf, q_in, dt_clamped, &self.pica);
            mesh.wall_temps.as_mut_slice()[i] = new_tw;

            if new_tw > max_wall_temp {
                max_wall_temp = new_tw;
            }

            if m_dot_abl > 0.0 && dt_clamped > 0.0 {
                let recession_m = self.pica.recession_rate_m_s(m_dot_abl) * dt_clamped;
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
                sutton_graves_hot_wall_w_m2(rho, self.nose_radius_m, v_norm, t_inf, max_wall_temp.max(t_inf))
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

impl Default for ThermalSolver {
    fn default() -> Self {
        Self::new_mars2020()
    }
}
