//Modelo analítico de chapoteo (sloshing) de Abramson en [f64; 12] para 3 tanques esféricos (sin joints en Rapier).

use crate::math::frames::Vec3Body;
use crate::propulsion::blowdown::{PolytropicTank, PROPELLANT_TANK_COUNT};

pub const SLOSH_STATE_LEN: usize = PROPELLANT_TANK_COUNT * 4;
pub const SLOSH_MAX_ANGLE_RAD: f64 = 0.45;
const MIN_AXIAL_ACCEL_M_S2: f64 = 0.1;

//Convención de eje vertical/axial del tanque en el marco BODY
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SloshAxisFrame {
    //Marco Skycrane Mars 2020: +Y_body = empuje/arriba, (X, Z) = laterales
    YUp,
    //Marco estándar de Abramson (PLAN_MASA.md §2.5): +Z_body = empuje/arriba, (X, Y) = laterales
    ZUp,
}

//Parámetros modales equivalentes de Abramson (NASA SP-106) para el primer modo lateral de tanque esférico
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AbramsonTankParams {
    pub fixed_mass_m0_kg: f64,
    pub slosh_mass_m1_kg: f64,
    pub pendulum_length_l1_m: f64,
    pub damping_ratio_zeta: f64,
}

impl AbramsonTankParams {
    //Calcula (m0, m1, l1, zeta) como función suave de la fracción de llenado f en [0, 1]
    #[inline]
    pub fn for_spherical_tank(
        liquid_mass_kg: f64,
        fill_fraction: f64,
        tank_radius_m: f64,
    ) -> Self {
        let m_liq = liquid_mass_kg.max(0.0);
        let f = fill_fraction.clamp(0.0, 1.0);
        let r = tank_radius_m.max(0.05);

        //m1 se anula en vacío (f=0) y tanque lleno (f=1), alcanzando ~65% en f=0.5 (NASA SP-106)
        let parabola = (4.0 * f * (1.0 - f)).max(0.0);
        let m1_ratio = 0.65 * parabola.powf(0.85);
        let m1 = m_liq * m1_ratio;
        let m0 = (m_liq - m1).max(0.0);

        //Longitud pendular efectiva l1(f): ~0.64*R al 50% de llenado
        let l1 = (r * (0.88 - 0.48 * f)).max(0.25 * r);
        //Amortiguamiento intrínseco con deflectores internos (PMD) de hidracina
        let zeta = 0.035 + 0.025 * (1.0 - f);

        Self {
            fixed_mass_m0_kg: m0,
            slosh_mass_m1_kg: m1,
            pendulum_length_l1_m: l1,
            damping_ratio_zeta: zeta,
        }
    }

    //Frecuencia natural pendular omega_n = sqrt(max(a_axial, 0.1) / l1) [rad/s]
    #[inline]
    pub fn natural_frequency_rad_s(&self, axial_accel_m_s2: f64) -> f64 {
        (axial_accel_m_s2.max(MIN_AXIAL_ACCEL_M_S2) / self.pendulum_length_l1_m.max(1e-4)).sqrt()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SloshingOutput {
    pub force_body: Vec3Body,
    pub torque_body: Vec3Body,
    pub per_tank_forces_body: [Vec3Body; PROPELLANT_TANK_COUNT],
    pub total_energy_j: f64,
    pub max_angle_rad: f64,
}

impl SloshingOutput {
    #[inline]
    pub const fn zero() -> Self {
        Self {
            force_body: Vec3Body::zero(),
            torque_body: Vec3Body::zero(),
            per_tank_forces_body: [Vec3Body::zero(); PROPELLANT_TANK_COUNT],
            total_energy_j: 0.0,
            max_angle_rad: 0.0,
        }
    }
}

//Integrador analítico de chapoteo en stack ([f64; 12]: 4 escalares [th1, w1, th2, w2] por tanque)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AbramsonSloshing {
    pub state: [f64; SLOSH_STATE_LEN],
    pub axis_frame: SloshAxisFrame,
}

impl AbramsonSloshing {
    #[inline]
    pub const fn new(axis_frame: SloshAxisFrame) -> Self {
        Self {
            state: [0.0; SLOSH_STATE_LEN],
            axis_frame,
        }
    }

    #[inline]
    pub const fn mars2020_skycrane() -> Self {
        Self::new(SloshAxisFrame::YUp)
    }

    #[inline]
    pub fn reset(&mut self) {
        self.state = [0.0; SLOSH_STATE_LEN];
    }

    #[inline]
    pub fn tank_state(&self, tank_idx: usize) -> (f64, f64, f64, f64) {
        if tank_idx >= PROPELLANT_TANK_COUNT {
            return (0.0, 0.0, 0.0, 0.0);
        }
        let b = tank_idx * 4;
        (
            self.state[b],
            self.state[b + 1],
            self.state[b + 2],
            self.state[b + 3],
        )
    }

    #[inline]
    pub fn set_tank_state(
        &mut self,
        tank_idx: usize,
        theta_1: f64,
        omega_1: f64,
        theta_2: f64,
        omega_2: f64,
    ) {
        if tank_idx >= PROPELLANT_TANK_COUNT {
            return;
        }
        let b = tank_idx * 4;
        self.state[b] = theta_1.clamp(-SLOSH_MAX_ANGLE_RAD, SLOSH_MAX_ANGLE_RAD);
        self.state[b + 1] = omega_1;
        self.state[b + 2] = theta_2.clamp(-SLOSH_MAX_ANGLE_RAD, SLOSH_MAX_ANGLE_RAD);
        self.state[b + 3] = omega_2;
    }

    //Inyecta un impulso lateral instantáneo (m/s) en el péndulo del tanque k: dw2 += dv1/l1, dw1 -= dv2/l1
    #[inline]
    pub fn apply_lateral_impulse(
        &mut self,
        tank_idx: usize,
        dv_lat1_m_s: f64,
        dv_lat2_m_s: f64,
        pendulum_length_l1_m: f64,
    ) {
        if tank_idx >= PROPELLANT_TANK_COUNT {
            return;
        }
        let inv_l = 1.0 / pendulum_length_l1_m.max(1e-4);
        let b = tank_idx * 4;
        self.state[b + 1] -= dv_lat2_m_s * inv_l;
        self.state[b + 3] += dv_lat1_m_s * inv_l;
    }

    //Proyecta la aceleración aparente a_app = a_body - g_body a la tríada dextrógira (e1, e2, up)
    #[inline]
    fn project_apparent_accel(&self, a_app_body: Vec3Body) -> (f64, f64, f64) {
        match self.axis_frame {
            //e1 = +X, e2 = -Z, up = +Y (det = +1)
            SloshAxisFrame::YUp => (a_app_body.x(), -a_app_body.z(), a_app_body.y()),
            //e1 = +X, e2 = +Y, up = +Z (det = +1, notación literal PLAN_MASA.md §2.5)
            SloshAxisFrame::ZUp => (a_app_body.x(), a_app_body.y(), a_app_body.z()),
        }
    }

    //Convierte las fuerzas reactivas (F_e1, F_e2) de vuelta al marco BODY
    #[inline]
    fn unproject_lateral_force(&self, f_lat1: f64, f_lat2: f64) -> Vec3Body {
        match self.axis_frame {
            SloshAxisFrame::YUp => Vec3Body::new(f_lat1, 0.0, -f_lat2),
            SloshAxisFrame::ZUp => Vec3Body::new(f_lat1, f_lat2, 0.0),
        }
    }

    //Integra un único tanque por RK2 (punto medio) y devuelve (fuerza_reactiva_body, energía_J, |theta|_max)
    #[inline]
    pub fn step_single_tank(
        &mut self,
        tank_idx: usize,
        params: AbramsonTankParams,
        apparent_accel_body: Vec3Body,
        dt_s: f64,
    ) -> (Vec3Body, f64, f64) {
        if tank_idx >= PROPELLANT_TANK_COUNT || params.slosh_mass_m1_kg <= 1e-6 {
            if tank_idx < PROPELLANT_TANK_COUNT {
                let b = tank_idx * 4;
                self.state[b] = 0.0;
                self.state[b + 1] = 0.0;
                self.state[b + 2] = 0.0;
                self.state[b + 3] = 0.0;
            }
            return (Vec3Body::zero(), 0.0, 0.0);
        }

        let dt = dt_s.max(0.0);
        let (a_lat1, a_lat2, a_axial_raw) = self.project_apparent_accel(apparent_accel_body);
        let a_axial = a_axial_raw.max(MIN_AXIAL_ACCEL_M_S2);
        let l1 = params.pendulum_length_l1_m.max(1e-4);
        let inv_l1 = 1.0 / l1;
        let omega_n_sq = a_axial * inv_l1;
        let omega_n = omega_n_sq.sqrt();
        let two_zeta_wn = 2.0 * params.damping_ratio_zeta.max(0.0) * omega_n;

        let b = tank_idx * 4;
        let th1 = self.state[b];
        let w1 = self.state[b + 1];
        let th2 = self.state[b + 2];
        let w2 = self.state[b + 3];

        //Aceleraciones angulares según PLAN_MASA.md §2.5:
        //dd_th1 = -(a_axial/l1)*th1 - 2*zeta*wn*w1 - a_lat2/l1
        //dd_th2 = -(a_axial/l1)*th2 - 2*zeta*wn*w2 + a_lat1/l1
        let accel1 = |t: f64, w: f64| -omega_n_sq * t - two_zeta_wn * w - a_lat2 * inv_l1;
        let accel2 = |t: f64, w: f64| -omega_n_sq * t - two_zeta_wn * w + a_lat1 * inv_l1;

        let k1_a1 = accel1(th1, w1);
        let k1_a2 = accel2(th2, w2);

        let (mut next_th1, mut next_w1, mut next_th2, mut next_w2, eff_a1, eff_a2) = if dt > 0.0 {
            let half_dt = 0.5 * dt;
            let mid_th1 = th1 + half_dt * w1;
            let mid_w1 = w1 + half_dt * k1_a1;
            let mid_th2 = th2 + half_dt * w2;
            let mid_w2 = w2 + half_dt * k1_a2;

            let k2_a1 = accel1(mid_th1, mid_w1);
            let k2_a2 = accel2(mid_th2, mid_w2);

            (
                th1 + dt * mid_w1,
                w1 + dt * k2_a1,
                th2 + dt * mid_w2,
                w2 + dt * k2_a2,
                k2_a1,
                k2_a2,
            )
        } else {
            (th1, w1, th2, w2, k1_a1, k1_a2)
        };

        //Clamp angular estricto |theta| <= 0.45 rad anulando velocidad hacia el tope
        if next_th1 > SLOSH_MAX_ANGLE_RAD {
            next_th1 = SLOSH_MAX_ANGLE_RAD;
            if next_w1 > 0.0 {
                next_w1 = 0.0;
            }
        } else if next_th1 < -SLOSH_MAX_ANGLE_RAD {
            next_th1 = -SLOSH_MAX_ANGLE_RAD;
            if next_w1 < 0.0 {
                next_w1 = 0.0;
            }
        }

        if next_th2 > SLOSH_MAX_ANGLE_RAD {
            next_th2 = SLOSH_MAX_ANGLE_RAD;
            if next_w2 > 0.0 {
                next_w2 = 0.0;
            }
        } else if next_th2 < -SLOSH_MAX_ANGLE_RAD {
            next_th2 = -SLOSH_MAX_ANGLE_RAD;
            if next_w2 < 0.0 {
                next_w2 = 0.0;
            }
        }

        self.state[b] = next_th1;
        self.state[b + 1] = next_w1;
        self.state[b + 2] = next_th2;
        self.state[b + 3] = next_w2;

        //Fuerza lateral reactiva inyectada en r_tank: F_lat1 = m1*l1*dd_th2, F_lat2 = -m1*l1*dd_th1
        let m1_l1 = params.slosh_mass_m1_kg * l1;
        let f_lat1 = m1_l1 * eff_a2;
        let f_lat2 = -m1_l1 * eff_a1;
        let force_body = self.unproject_lateral_force(f_lat1, f_lat2);

        //Energía mecánica total del modo pendular: E = 0.5*m1*l1^2*(w1^2 + w2^2) + 0.5*m1*a_axial*l1*(th1^2 + th2^2)
        let kinetic = 0.5 * params.slosh_mass_m1_kg * l1 * l1 * (next_w1 * next_w1 + next_w2 * next_w2);
        let potential = 0.5 * params.slosh_mass_m1_kg * a_axial * l1 * (next_th1 * next_th1 + next_th2 * next_th2);
        let max_ang = next_th1.abs().max(next_th2.abs());

        (force_body, kinetic + potential, max_ang)
    }

    //Avanza el chapoteo de los 3 tanques y acumula fuerza y torque netos alrededor del CG actual (Zero-Alloc)
    pub fn step_all_tanks(
        &mut self,
        tanks: &[PolytropicTank; PROPELLANT_TANK_COUNT],
        apparent_accel_body: Vec3Body,
        cg_body: Vec3Body,
        dt_s: f64,
    ) -> SloshingOutput {
        let mut total_force = Vec3Body::zero();
        let mut total_torque = Vec3Body::zero();
        let mut per_tank = [Vec3Body::zero(); PROPELLANT_TANK_COUNT];
        let mut total_energy = 0.0;
        let mut max_ang = 0.0_f64;

        for (k, tank) in tanks.iter().enumerate() {
            let params = AbramsonTankParams::for_spherical_tank(
                tank.fuel_mass_kg(),
                tank.fill_fraction(),
                tank.radius_m,
            );
            let (fk, ek, ang) = self.step_single_tank(k, params, apparent_accel_body, dt_s);
            per_tank[k] = fk;
            total_force = total_force + fk;
            let arm = tank.pos_body - cg_body;
            total_torque = total_torque + arm.cross(fk);
            total_energy += ek;
            if ang > max_ang {
                max_ang = ang;
            }
        }

        SloshingOutput {
            force_body: total_force,
            torque_body: total_torque,
            per_tank_forces_body: per_tank,
            total_energy_j: total_energy,
            max_angle_rad: max_ang,
        }
    }
}

impl Default for AbramsonSloshing {
    fn default() -> Self {
        Self::mars2020_skycrane()
    }
}
