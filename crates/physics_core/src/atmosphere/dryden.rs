//Filtros IIR deterministas de turbulencia continua Dryden (1er orden longitudinal, 2do orden Tustin lateral/vertical).

use core::f64::consts::TAU;
use rand_core::{Rng, SeedableRng};
use rand_xoshiro::Xoshiro256PlusPlus;

use crate::math::frames::Vec3Local;

const MAX_ALPHA_STEP: f64 = 0.5;
const MIN_LENGTH_SCALE_M: f64 = 1.0;
const MIN_SPEED_M_S: f64 = 1e-3;

#[derive(Debug, Clone, Copy)]
pub struct DrydenParams {
    pub length_scale_u_m: f64,
    pub length_scale_v_m: f64,
    pub length_scale_w_m: f64,
    pub sigma_u_m_s: f64,
    pub sigma_v_m_s: f64,
    pub sigma_w_m_s: f64,
}

impl DrydenParams {
    //Parámetros nominales MIL-F-8785C en función de la altitud AGL y viento de referencia
    #[inline]
    pub fn for_altitude(altitude_agl_m: f64, wind_ref_m_s: f64) -> Self {
        let h = altitude_agl_m.clamp(3.0, 600.0);
        let l_w = h.min(300.0);
        let l_uv = (h / (0.177 + 0.000_823 * h).powf(1.2)).clamp(25.0, 533.0);

        let w20 = wind_ref_m_s.abs().max(1.5);
        let sigma_w = 0.1 * w20;
        let sigma_uv = sigma_w / (0.177 + 0.000_823 * h).powf(0.4).max(0.35);

        Self {
            length_scale_u_m: l_uv,
            length_scale_v_m: l_uv,
            length_scale_w_m: l_w,
            sigma_u_m_s: sigma_uv,
            sigma_v_m_s: sigma_uv,
            sigma_w_m_s: sigma_w,
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct SecondOrderIirState {
    x1: f64,
    x2: f64,
    y1: f64,
    y2: f64,
}

impl SecondOrderIirState {
    //Avanza el filtro Dryden de 2do orden discretizado por Tustin con varianza exacta sigma^2
    #[inline]
    fn step(&mut self, eta: f64, alpha: f64, sigma: f64) -> f64 {
        let sigma_safe = sigma.max(0.0);
        if sigma_safe <= 0.0 || alpha <= 1e-12 {
            return self.y1;
        }

        //c = 2 * tau / dt = 2 / alpha (>= 4.0 cuando alpha <= 0.5 -> polos estrictamente estables)
        let c = 2.0 / alpha;
        let sqrt3_c = 3.0_f64.sqrt() * c;
        let denom = (1.0 + c) * (1.0 + c);
        let inv_denom = 1.0 / denom;

        let b0_raw = (1.0 + sqrt3_c) * inv_denom;
        let b1_raw = 2.0 * inv_denom;
        let b2_raw = (1.0 - sqrt3_c) * inv_denom;
        let a1 = 2.0 * (1.0 - c * c) * inv_denom;
        let a2 = (1.0 - c) * (1.0 - c) * inv_denom;

        //Varianza analítica exacta por teorema de Parseval de la discretización Tustin: (2c + 1) / (c + 1)^2
        let unit_var = (2.0 * c + 1.0) * inv_denom;
        let gain = sigma_safe / unit_var.sqrt();
        let y = gain * (b0_raw * eta + b1_raw * self.x1 + b2_raw * self.x2)
            - a1 * self.y1
            - a2 * self.y2;

        self.x2 = self.x1;
        self.x1 = eta;
        self.y2 = self.y1;
        self.y1 = y;
        y
    }
}

#[derive(Debug, Clone)]
pub struct DrydenTurbulence {
    rng: Xoshiro256PlusPlus,
    spare_normal: Option<f64>,
    u_state: f64,
    v_state: SecondOrderIirState,
    w_state: SecondOrderIirState,
    current_gust: Vec3Local,
}

impl DrydenTurbulence {
    pub fn new(seed: u64) -> Self {
        Self {
            rng: Xoshiro256PlusPlus::seed_from_u64(seed),
            spare_normal: None,
            u_state: 0.0,
            v_state: SecondOrderIirState::default(),
            w_state: SecondOrderIirState::default(),
            current_gust: Vec3Local::zero(),
        }
    }

    pub fn reset(&mut self, seed: u64) {
        self.rng = Xoshiro256PlusPlus::seed_from_u64(seed);
        self.spare_normal = None;
        self.u_state = 0.0;
        self.v_state = SecondOrderIirState::default();
        self.w_state = SecondOrderIirState::default();
        self.current_gust = Vec3Local::zero();
    }

    #[inline]
    pub fn current_gust(&self) -> Vec3Local {
        self.current_gust
    }

    //Genera ruido gaussiano N(0,1) determinista mediante Box-Muller sin asignaciones
    #[inline]
    fn next_standard_normal(&mut self) -> f64 {
        if let Some(z) = self.spare_normal.take() {
            return z;
        }
        //Mapea u64 a (0, 1] evitando ln(0)
        const INV_2_53: f64 = 1.0 / ((1u64 << 53) as f64);
        let u1 = (((self.rng.next_u64() >> 11) as f64) + 0.5) * INV_2_53;
        let u2 = ((self.rng.next_u64() >> 11) as f64) * INV_2_53;
        let mag = (-2.0 * u1.ln()).sqrt();
        let angle = TAU * u2;
        self.spare_normal = Some(mag * angle.sin());
        mag * angle.cos()
    }

    //Avanza los tres ejes (u_g, v_g, w_g) manteniendo estabilidad con alpha <= 0.5
    #[inline]
    pub fn step(&mut self, airspeed_m_s: f64, dt_s: f64, params: DrydenParams) -> Vec3Local {
        if dt_s <= 0.0 || airspeed_m_s < MIN_SPEED_M_S {
            return self.current_gust;
        }

        let v_dt = airspeed_m_s * dt_s;
        let alpha_u =
            (v_dt / params.length_scale_u_m.max(MIN_LENGTH_SCALE_M)).clamp(0.0, MAX_ALPHA_STEP);
        let alpha_v =
            (v_dt / params.length_scale_v_m.max(MIN_LENGTH_SCALE_M)).clamp(0.0, MAX_ALPHA_STEP);
        let alpha_w =
            (v_dt / params.length_scale_w_m.max(MIN_LENGTH_SCALE_M)).clamp(0.0, MAX_ALPHA_STEP);

        let eta_u = self.next_standard_normal();
        let eta_v = self.next_standard_normal();
        let eta_w = self.next_standard_normal();

        //Eje longitudinal u_g: filtro IIR de 1er orden con varianza exacta sigma_u^2
        let decay_u = (-alpha_u).exp();
        let gain_u = params.sigma_u_m_s.max(0.0) * (1.0 - decay_u * decay_u).max(0.0).sqrt();
        self.u_state = decay_u * self.u_state + gain_u * eta_u;

        //Ejes lateral (v_g) y vertical (w_g): filtros IIR de 2do orden (Tustin)
        let v_gust = self.v_state.step(eta_v, alpha_v, params.sigma_v_m_s);
        let w_gust = self.w_state.step(eta_w, alpha_w, params.sigma_w_m_s);

        //Marco LOCAL: +X=Este (u_g), +Y=Arriba (w_g), +Z=Sur (v_g)
        self.current_gust = Vec3Local::new(self.u_state, w_gust, v_gust);
        self.current_gust
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dryden_is_bit_deterministic_for_same_seed() {
        let params = DrydenParams {
            length_scale_u_m: 120.0,
            length_scale_v_m: 120.0,
            length_scale_w_m: 60.0,
            sigma_u_m_s: 2.5,
            sigma_v_m_s: 2.0,
            sigma_w_m_s: 1.5,
        };
        let mut a = DrydenTurbulence::new(2021_0218);
        let mut b = DrydenTurbulence::new(2021_0218);

        for _ in 0..500 {
            let ga = a.step(80.0, 0.01, params);
            let gb = b.step(80.0, 0.01, params);
            assert_eq!(ga.x().to_bits(), gb.x().to_bits());
            assert_eq!(ga.y().to_bits(), gb.y().to_bits());
            assert_eq!(ga.z().to_bits(), gb.z().to_bits());
        }
    }
}
