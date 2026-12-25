//Curva PCHIP de amortiguamiento dinámico C_mq(M) para cápsulas romas de 70° y cálculo de torque amortiguador.

use crate::math::frames::Vec3Body;
use crate::math::pchip::PchipInterpolator;

//Perfil aerodinámico calibrado de C_mq(M) para cono-esfera de 70° (Viking / MSL / Mars 2020):
//Negativo (estabilizador) en hipersónico y ligeramente positivo (inestabilidad de estela) en M ≈ 1.0 - 2.1
const CMQ_MACH_KNOTS: [f64; 11] = [
    0.0, 0.6, 0.9, 1.2, 1.6, 2.0, 2.5, 3.5, 5.0, 10.0, 35.0,
];
const CMQ_VALUES: [f64; 11] = [
    -0.05, -0.02, 0.03, 0.10, 0.12, 0.05, -0.04, -0.12, -0.16, -0.18, -0.19,
];

#[derive(Debug, Clone)]
pub struct PitchDampingModel {
    curve: PchipInterpolator,
}

impl PitchDampingModel {
    pub fn mars2020_70deg_capsule() -> Self {
        let curve = PchipInterpolator::new(CMQ_MACH_KNOTS.to_vec(), CMQ_VALUES.to_vec())
            .expect("nodos C_mq(M) estrictamente crecientes");
        Self { curve }
    }

    #[inline]
    pub fn eval_cmq(&self, mach: f64) -> f64 {
        self.curve.eval(mach.max(0.0))
    }

    //Evalúa tau_damp = q_inf * A_ref * L_ref * (L_ref / (2 * max(||v_rel||, 1.0))) * C_mq(M) * omega
    #[inline]
    pub fn compute_torque_body(
        &self,
        dynamic_pressure_pa: f64,
        ref_area_m2: f64,
        ref_length_m: f64,
        rel_speed_m_s: f64,
        mach: f64,
        omega_body: Vec3Body,
    ) -> Vec3Body {
        let q = dynamic_pressure_pa.max(0.0);
        if q <= 0.0 {
            return Vec3Body::zero();
        }
        let v_denom = 2.0 * rel_speed_m_s.max(1.0);
        let cmq = self.eval_cmq(mach);
        let coeff = q * ref_area_m2 * ref_length_m * (ref_length_m / v_denom) * cmq;
        omega_body.scale(coeff)
    }
}

impl Default for PitchDampingModel {
    fn default() -> Self {
        Self::mars2020_70deg_capsule()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cmq_is_destabilizing_in_transonic_and_stabilizing_in_hypersonic() {
        let model = PitchDampingModel::mars2020_70deg_capsule();
        assert!(model.eval_cmq(1.5) > 0.0);
        assert!(model.eval_cmq(10.0) < -0.15);
        assert!(model.eval_cmq(20.0) < -0.15);
    }
}
