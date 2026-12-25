//Torques de masa variable: término continuo -I_dot * omega y amortiguamiento por chorro (jet damping).

use nalgebra::Matrix3;

use crate::math::frames::Vec3Body;

//Descriptor de salida de gases por tobera en el marco estructural BODY (SI: m, kg/s)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NozzleMassFlow {
    pub pos_body: Vec3Body,
    pub mass_flow_kg_s: f64,
}

impl NozzleMassFlow {
    #[inline]
    pub const fn new(pos_body: Vec3Body, mass_flow_kg_s: f64) -> Self {
        Self {
            pos_body,
            mass_flow_kg_s,
        }
    }
}

//Resultado desglosado del torque de masa variable en marco BODY [N*m]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JetDampingOutput {
    pub i_dot: Matrix3<f64>,
    pub tau_i_dot_body: Vec3Body,
    pub tau_jet_body: Vec3Body,
    pub total_torque_body: Vec3Body,
}

impl JetDampingOutput {
    #[inline]
    pub fn zero() -> Self {
        Self {
            i_dot: Matrix3::zeros(),
            tau_i_dot_body: Vec3Body::zero(),
            tau_jet_body: Vec3Body::zero(),
            total_torque_body: Vec3Body::zero(),
        }
    }
}

//Calcula -I_dot * omega - sum(m_dot_j * r_noz_j x (omega x r_noz_j)) separando eventos discretos (Zero-Alloc)
#[derive(Debug, Clone, Copy)]
pub struct JetDampingTracker {
    prev_inertia_body: Matrix3<f64>,
    initialized: bool,
    discrete_event_pending: bool,
}

impl JetDampingTracker {
    #[inline]
    pub fn new(initial_inertia_body: Matrix3<f64>) -> Self {
        Self {
            prev_inertia_body: initial_inertia_body,
            initialized: true,
            discrete_event_pending: false,
        }
    }

    #[inline]
    pub fn uninitialized() -> Self {
        Self {
            prev_inertia_body: Matrix3::zeros(),
            initialized: false,
            discrete_event_pending: false,
        }
    }

    //Suprime el pico artificial dI/dt -> inf cuando ocurre una eyección discreta de submasas
    #[inline]
    pub fn notify_discrete_event(&mut self, post_event_inertia_body: Matrix3<f64>) {
        self.prev_inertia_body = post_event_inertia_body;
        self.initialized = true;
        self.discrete_event_pending = true;
    }

    //Evalúa el torque de masa variable sobre el sub-step dt_s sin asignaciones en heap
    #[inline]
    pub fn step_torque_body(
        &mut self,
        current_inertia_body: Matrix3<f64>,
        cg_body: Vec3Body,
        omega_body: Vec3Body,
        nozzles: &[NozzleMassFlow],
        dt_s: f64,
    ) -> JetDampingOutput {
        let i_dot = if !self.initialized || self.discrete_event_pending || dt_s <= 1e-12 {
            self.discrete_event_pending = false;
            self.initialized = true;
            Matrix3::zeros()
        } else {
            (current_inertia_body - self.prev_inertia_body) / dt_s
        };
        self.prev_inertia_body = current_inertia_body;

        let tau_i_dot_body = Vec3Body(-(i_dot * omega_body.0));

        let mut tau_jet = Vec3Body::zero();
        for nozzle in nozzles {
            if nozzle.mass_flow_kg_s <= 0.0 || !nozzle.mass_flow_kg_s.is_finite() {
                continue;
            }
            let r_noz = nozzle.pos_body - cg_body;
            let omega_x_r = omega_body.cross(r_noz);
            let jet_term = r_noz.cross(omega_x_r).scale(nozzle.mass_flow_kg_s);
            tau_jet = tau_jet - jet_term;
        }

        JetDampingOutput {
            i_dot,
            tau_i_dot_body,
            tau_jet_body: tau_jet,
            total_torque_body: tau_i_dot_body + tau_jet,
        }
    }
}

impl Default for JetDampingTracker {
    fn default() -> Self {
        Self::uninitialized()
    }
}
