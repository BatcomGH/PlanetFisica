//Evaluación O(1) de amortiguamiento dinámico C_mq(M) por cuerpo sobre LUT fija sin curva global.

use crate::math::frames::Vec3Body;
use crate::math::pchip::PchipInterpolator;

//Longitud fija de la LUT C_mq(M) almacenada inline en cada AeroBodySlice
pub const CMQ_LUT_LEN: usize = 32;

//Evalúa C_mq(M) en tiempo O(1) mediante interpolación lineal acotada sobre [0, mach_max]
#[inline(always)]
pub fn eval_cmq_lut(lut: &[f64; CMQ_LUT_LEN], mach_max: f64, mach: f64) -> f64 {
    let m_max = mach_max.max(1e-6);
    let u = (mach.max(0.0) / m_max).clamp(0.0, 1.0) * ((CMQ_LUT_LEN - 1) as f64);
    let idx = (u as usize).min(CMQ_LUT_LEN - 2);
    let frac = u - (idx as f64);
    lut[idx] + (lut[idx + 1] - lut[idx]) * frac
}

//Muestrea una curva (mach_knots, cmq_values) mediante PCHIP hacia una LUT fija de 32 entradas
pub fn build_cmq_lut_from_knots(
    mach_knots: &[f64],
    cmq_values: &[f64],
    mach_max: f64,
) -> Option<[f64; CMQ_LUT_LEN]> {
    if !mach_max.is_finite() || mach_max <= 0.0 {
        return None;
    }
    let curve = PchipInterpolator::new(mach_knots.to_vec(), cmq_values.to_vec()).ok()?;
    let mut lut = [0.0_f64; CMQ_LUT_LEN];
    let step = mach_max / ((CMQ_LUT_LEN - 1) as f64);
    for (i, slot) in lut.iter_mut().enumerate() {
        *slot = curve.eval((i as f64) * step);
    }
    Some(lut)
}

//Calcula tau_damp = q * A_ref * L_ref * (L_ref / (2 * max(||v_rel||, 1.0))) * C_mq(M) * omega
//Solo evalúa cmq_lut cuando has_cmq_lut es verdadero; en caso contrario retorna cero
#[inline(always)]
#[allow(clippy::too_many_arguments)]
pub fn compute_body_damping_torque(
    has_cmq_lut: bool,
    cmq_lut: &[f64; CMQ_LUT_LEN],
    cmq_mach_max: f64,
    dynamic_pressure_pa: f64,
    ref_area_m2: f64,
    ref_length_m: f64,
    rel_speed_m_s: f64,
    mach: f64,
    omega_body: Vec3Body,
) -> Vec3Body {
    if !has_cmq_lut {
        return Vec3Body::zero();
    }
    let q = dynamic_pressure_pa.max(0.0);
    if q <= 0.0 {
        return Vec3Body::zero();
    }
    let v_denom = 2.0 * rel_speed_m_s.max(1.0);
    let cmq = eval_cmq_lut(cmq_lut, cmq_mach_max, mach);
    let coeff = q * ref_area_m2 * ref_length_m * (ref_length_m / v_denom) * cmq;
    omega_body.scale(coeff)
}

//Descriptor inline (Zero-Heap, Copy) de amortiguamiento dinámico C_mq(M) para configurar cada cuerpo
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PitchDampingModel {
    pub has_cmq_lut: bool,
    pub cmq_mach_max: f64,
    pub cmq_lut: [f64; CMQ_LUT_LEN],
}

impl PitchDampingModel {
    //Construye la LUT fija a partir de nodos crecientes (Mach, C_mq) cubriendo hasta el último nodo
    pub fn from_curve(mach_knots: &[f64], cmq_values: &[f64]) -> Option<Self> {
        let mach_max = *mach_knots.last()?;
        Self::from_curve_with_mach_max(mach_knots, cmq_values, mach_max)
    }

    //Construye la LUT fija muestreando la curva PCHIP hasta mach_max explícito
    pub fn from_curve_with_mach_max(
        mach_knots: &[f64],
        cmq_values: &[f64],
        mach_max: f64,
    ) -> Option<Self> {
        let cmq_lut = build_cmq_lut_from_knots(mach_knots, cmq_values, mach_max)?;
        Some(Self {
            has_cmq_lut: true,
            cmq_mach_max: mach_max.max(1e-6),
            cmq_lut,
        })
    }

    //Construye el modelo directamente desde una LUT precalculada cargada de un blueprint
    #[inline]
    pub const fn from_lut(cmq_lut: [f64; CMQ_LUT_LEN], cmq_mach_max: f64) -> Self {
        Self {
            has_cmq_lut: true,
            cmq_mach_max,
            cmq_lut,
        }
    }

    //Construye un modelo de amortiguamiento constante independiente del número de Mach
    #[inline]
    pub const fn constant(cmq: f64) -> Self {
        Self {
            has_cmq_lut: cmq != 0.0,
            cmq_mach_max: 1.0,
            cmq_lut: [cmq; CMQ_LUT_LEN],
        }
    }

    //Modelo neutro desactivado (has_cmq_lut = false) sin amortiguamiento dinámico extra
    #[inline]
    pub const fn zero() -> Self {
        Self {
            has_cmq_lut: false,
            cmq_mach_max: 1.0,
            cmq_lut: [0.0; CMQ_LUT_LEN],
        }
    }

    #[inline(always)]
    pub fn eval_cmq(&self, mach: f64) -> f64 {
        if !self.has_cmq_lut {
            return 0.0;
        }
        eval_cmq_lut(&self.cmq_lut, self.cmq_mach_max, mach)
    }

    //Evalúa el torque de amortiguamiento en marco BODY respetando has_cmq_lut
    #[inline(always)]
    pub fn compute_torque_body(
        &self,
        dynamic_pressure_pa: f64,
        ref_area_m2: f64,
        ref_length_m: f64,
        rel_speed_m_s: f64,
        mach: f64,
        omega_body: Vec3Body,
    ) -> Vec3Body {
        compute_body_damping_torque(
            self.has_cmq_lut,
            &self.cmq_lut,
            self.cmq_mach_max,
            dynamic_pressure_pa,
            ref_area_m2,
            ref_length_m,
            rel_speed_m_s,
            mach,
            omega_body,
        )
    }
}

impl Default for PitchDampingModel {
    fn default() -> Self {
        Self::zero()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn custom_cmq_curve_interpolates_between_regimes_and_respects_has_cmq_flag() {
        let knots = [0.0, 1.0, 1.5, 3.0, 10.0];
        let vals = [-0.04, 0.08, 0.11, -0.09, -0.17];
        let model = PitchDampingModel::from_curve(&knots, &vals).expect("curva válida");
        assert!(model.has_cmq_lut);
        assert!(model.eval_cmq(1.5) > 0.0);
        assert!(model.eval_cmq(10.0) < -0.15);
        assert_eq!(model.eval_cmq(25.0), model.eval_cmq(10.0));
        assert_eq!(PitchDampingModel::zero().eval_cmq(5.0), 0.0);

        //Verifica que has_cmq_lut = false anula el torque aunque cmq_lut tenga valores no nulos
        let tau_disabled = compute_body_damping_torque(
            false,
            &model.cmq_lut,
            model.cmq_mach_max,
            1_000.0,
            10.0,
            4.0,
            400.0,
            1.5,
            Vec3Body::new(0.2, -0.5, 0.3),
        );
        assert_eq!(tau_disabled.norm(), 0.0);

        let tau_enabled = compute_body_damping_torque(
            true,
            &model.cmq_lut,
            model.cmq_mach_max,
            1_000.0,
            10.0,
            4.0,
            400.0,
            1.5,
            Vec3Body::new(0.2, -0.5, 0.3),
        );
        assert!(tau_enabled.norm() > 0.0);
    }
}
