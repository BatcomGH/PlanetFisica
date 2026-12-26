//Sub-stepping adaptativo y estabilización implícita de seguridad para fuerzas de arrastre rígidas (PLAN.md §2.4 y §3.8).

use crate::math::frames::Vec3Local;

pub const BASE_PHYSICS_DT_S: f64 = 1.0 / 120.0;
pub const MAX_SUBSTEPS_PER_TICK: u32 = 8;
const STIFF_MOMENTUM_RATIO_LIMIT: f64 = 0.20;
const MIN_SPEED_GUARD_M_S: f64 = 1e-6;
const MIN_MASS_GUARD_KG: f64 = 1e-3;

#[derive(Debug, Clone, Copy)]
pub struct SubstepCriteria {
    pub max_dynamic_pressure_pa: f64,
    pub parachute_inflating: bool,
    pub cables_active: bool,
    pub near_ground_contact: bool,
    pub max_momentum_ratio: f64,
}

//Selecciona el factor de subdivisión temporal (120 Hz nominal hasta 960 Hz en eventos rígidos)
#[inline]
pub fn compute_adaptive_substeps(criteria: &SubstepCriteria) -> u32 {
    if criteria.parachute_inflating || criteria.max_momentum_ratio > 0.18 {
        return 8;
    }
    if criteria.cables_active
        || criteria.near_ground_contact
        || criteria.max_dynamic_pressure_pa > 10_000.0
    {
        return 4;
    }
    if criteria.max_dynamic_pressure_pa > 2_000.0 {
        return 2;
    }
    1
}

//Aplica amortiguamiento implícito analítico cuando ||F_D|| * dt > 0.2 * m * ||v_rel|| evitando inversión de velocidad
#[inline]
pub fn stabilize_aerodynamic_force(
    aero_force_local: Vec3Local,
    body_vel_local: Vec3Local,
    wind_vel_local: Vec3Local,
    effective_mass_kg: f64,
    dt_s: f64,
) -> (Vec3Local, f64) {
    let dt = dt_s.max(0.0);
    let m = effective_mass_kg.max(MIN_MASS_GUARD_KG);
    let v_rel = body_vel_local - wind_vel_local;
    let v_norm = v_rel.norm();

    if dt <= 0.0 || v_norm <= MIN_SPEED_GUARD_M_S {
        return (aero_force_local, 0.0);
    }

    let u_vel = v_rel.scale(1.0 / v_norm);
    //Componente pura de arrastre que se opone a v_rel: F_D_scalar = max(0, -F_aero . u_vel)
    let drag_mag = (-aero_force_local.dot(u_vel)).max(0.0);
    if drag_mag <= 0.0 {
        return (aero_force_local, 0.0);
    }

    let alpha = (drag_mag * dt) / (m * v_norm);
    if alpha <= STIFF_MOMENTUM_RATIO_LIMIT {
        return (aero_force_local, alpha);
    }

    //Descompone F_aero = F_drag + F_lift y atenúa únicamente F_drag por 1 / (1 + alpha)
    let f_drag = u_vel.scale(-drag_mag);
    let f_lift = aero_force_local - f_drag;
    let f_drag_implicit = f_drag.scale(1.0 / (1.0 + alpha));
    (f_lift + f_drag_implicit, alpha)
}

//Limita torques amortiguadores rígidos para impedir inversión de velocidad angular en un solo sub-step
#[inline]
pub fn stabilize_aerodynamic_torque(
    torque_local: Vec3Local,
    angvel_local: Vec3Local,
    min_principal_inertia: f64,
    dt_s: f64,
) -> Vec3Local {
    let dt = dt_s.max(0.0);
    let w_norm = angvel_local.norm();
    let inertia = min_principal_inertia.max(1e-3);
    if dt <= 0.0 || w_norm <= 1e-6 {
        return torque_local;
    }

    let u_w = angvel_local.scale(1.0 / w_norm);
    let damp_mag = (-torque_local.dot(u_w)).max(0.0);
    if damp_mag <= 0.0 {
        return torque_local;
    }

    let alpha = (damp_mag * dt) / (inertia * w_norm);
    if alpha <= STIFF_MOMENTUM_RATIO_LIMIT {
        return torque_local;
    }

    let t_damp = u_w.scale(-damp_mag);
    let t_ortho = torque_local - t_damp;
    t_ortho + t_damp.scale(1.0 / (1.0 + alpha))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn extreme_drag_never_reverses_velocity_in_single_step() {
        let v = Vec3Local::new(0.0, -100.0, 0.0);
        let wind = Vec3Local::zero();
        //Fuerza explícita 10 veces superior al momento lineal m * v / dt
        let huge_drag = Vec3Local::new(0.0, 1.0e7, 0.0);
        let mass = 100.0;
        let dt = 0.01;

        let (f_safe, alpha) = stabilize_aerodynamic_force(huge_drag, v, wind, mass, dt);
        assert!(alpha > 1.0);
        let v_next = v + f_safe.scale(dt / mass);
        //La velocidad sigue apuntando hacia abajo (< 0) sin invertirse hacia +Y
        assert!(v_next.y() < 0.0 && v_next.y() > -100.0);
    }
}
