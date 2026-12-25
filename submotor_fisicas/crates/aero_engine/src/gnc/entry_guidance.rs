//Guiado de entrada atmosférica (Apollo Final-Phase / modulación de bank), RCS y Range Trigger (mars2020.md §§3.2-3.3).

use core::f64::consts::{PI, TAU};

use crate::atmosphere::sample_atmosphere_mola;
use crate::config::{
    JEZERO_LANDING_RADIUS_M, MARS2020_DIAMETER_M, MARS2020_ENTRY_MASS_KG, MARS2020_REF_AREA_M2,
    MARS_MU, MARS_RADIUS_MEAN_M,
};
use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};

//Límite de tasa de alabeo comandada en entrada atmosférica (~20 deg/s, mars2020.md §3.2)
pub const ENTRY_MAX_ROLL_RATE_RAD_S: f64 = 20.0 * PI / 180.0;

//Parámetros nominales del Range Trigger calibrados para disparo supersónico cerca de Jezero con viento
pub const RANGE_TRIGGER_C0_M: f64 = -3_200.0;
pub const RANGE_TRIGGER_C1_S: f64 = 24.5;
pub const RANGE_TRIGGER_V_FALLBACK_M_S: f64 = 360.0;
pub const PARACHUTE_MIN_MACH: f64 = 1.1;
pub const PARACHUTE_MAX_MACH: f64 = 2.2;
pub const PARACHUTE_MIN_Q_PA: f64 = 300.0;
pub const PARACHUTE_MAX_Q_PA: f64 = 850.0;

#[derive(Debug, Clone, Copy)]
pub struct SphericalRangeMetrics {
    pub range_to_go_m: f64,
    pub cross_range_err_m: f64,
    pub flight_path_angle_rad: f64,
    pub radial_radius_m: f64,
}

//Calcula rango geodésico restante, error lateral (cross-range) y ángulo de trayectoria sobre la esfera marciana
#[inline]
pub fn compute_spherical_range_metrics(
    pos_local: Vec3Local,
    vel_local: Vec3Local,
    target_local: Vec3Local,
) -> SphericalRangeMetrics {
    let r_vec = Vec3Local::new(
        pos_local.x(),
        pos_local.y() + JEZERO_LANDING_RADIUS_M,
        pos_local.z(),
    );
    let r_mag = r_vec.norm().max(1.0);
    let u_r = r_vec.scale(1.0 / r_mag);

    let r_tgt = Vec3Local::new(
        target_local.x(),
        target_local.y() + JEZERO_LANDING_RADIUS_M,
        target_local.z(),
    );
    let u_t = r_tgt
        .try_normalize()
        .unwrap_or(Vec3Local::new(0.0, 1.0, 0.0));

    let cos_psi = u_r.dot(u_t).clamp(-1.0, 1.0);
    let psi = cos_psi.acos();
    let range_to_go_m = JEZERO_LANDING_RADIUS_M * psi;

    let speed = vel_local.norm();
    let v_rad = vel_local.dot(u_r);
    let v_horiz_vec = vel_local - u_r.scale(v_rad);
    let v_horiz = v_horiz_vec.norm();
    let flight_path_angle_rad = if speed > 1e-3 {
        v_rad.atan2(v_horiz)
    } else {
        -0.5 * PI
    };

    //e_tgt apunta hacia el objetivo sobre la tangente local; e_right = e_tgt x u_r apunta a la derecha
    let cross_range_err_m = if let (Some(e_tgt), Some(e_v)) = (
        (u_t - u_r.scale(cos_psi)).try_normalize(),
        v_horiz_vec.try_normalize(),
    ) {
        let e_right = e_tgt.cross(u_r);
        let d_az = e_v.dot(e_right).atan2(e_v.dot(e_tgt));
        range_to_go_m * d_az.sin()
    } else {
        0.0
    };

    SphericalRangeMetrics {
        range_to_go_m,
        cross_range_err_m,
        flight_path_angle_rad,
        radial_radius_m: r_mag,
    }
}

//Predictor numérico rápido en plano vertical (sin alocaciones) para estimar el rango remanente hasta V_chute
pub fn predict_entry_range_m(
    r0_m: f64,
    v0_m_s: f64,
    gamma0_rad: f64,
    ld_vertical: f64,
    mass_kg: f64,
    v_terminal_m_s: f64,
) -> f64 {
    let mut r = r0_m.max(JEZERO_LANDING_RADIUS_M + 100.0);
    let mut v = v0_m_s.max(1.0);
    let mut gamma = gamma0_rad.clamp(-0.48 * PI, 0.45 * PI);
    let mut s = 0.0_f64;

    if v <= v_terminal_m_s {
        return 0.0;
    }

    //Coeficiente balístico efectivo de la cápsula Mars 2020 (CD ≈ 1.65 en el cono-esfera 70°)
    let cd_s_over_m = (1.65 * MARS2020_REF_AREA_M2) / mass_kg.max(500.0);
    let mut t = 0.0_f64;
    let max_time_s = 420.0;

    //Integración RK2 de paso adaptativo (~18-26 pasos efectivos hasta 420 m/s, costo < 2 us)
    for _ in 0..48 {
        if v <= v_terminal_m_s || r <= JEZERO_LANDING_RADIUS_M + 1_000.0 || t >= max_time_s {
            break;
        }
        let alt_mola = r - MARS_RADIUS_MEAN_M;
        let dt = if alt_mola > 60_000.0 {
            10.0
        } else if v > 1_800.0 {
            6.0
        } else {
            8.0
        };

        let deriv = |ri: f64, vi: f64, gi: f64| -> (f64, f64, f64, f64) {
            let h_mola = ri - MARS_RADIUS_MEAN_M;
            let rho = sample_atmosphere_mola(h_mola, MARS2020_DIAMETER_M).density_kg_m3;
            let g_r = MARS_MU / (ri * ri).max(1.0);
            let drag = 0.5 * rho * vi * vi * cd_s_over_m;
            //En SUFR (V <= 1,100 m/s) las 6 EBMs ya fueron eyectadas -> L/D = 0
            let eff_ld_v = if vi > 1_100.0 { ld_vertical } else { 0.0 };
            let lift_v = drag * eff_ld_v;
            let (sg, cg) = gi.sin_cos();
            let dr = vi * sg;
            let ds = (JEZERO_LANDING_RADIUS_M / ri) * vi * cg;
            let dv = -drag - g_r * sg;
            let dgamma = (lift_v / vi.max(10.0)) + ((vi / ri) - (g_r / vi.max(10.0))) * cg;
            (dr, ds, dv, dgamma)
        };

        let (dr1, _ds1, dv1, dg1) = deriv(r, v, gamma);
        let h_dt = 0.5 * dt;
        let r_m = (r + dr1 * h_dt).max(JEZERO_LANDING_RADIUS_M + 500.0);
        let v_m = (v + dv1 * h_dt).max(10.0);
        let g_m = (gamma + dg1 * h_dt).clamp(-0.48 * PI, 0.45 * PI);
        let (dr2, ds2, dv2, dg2) = deriv(r_m, v_m, g_m);

        let v_next = v + dv2 * dt;
        if v_next <= v_terminal_m_s && dv2 < -1e-6 {
            let frac = ((v - v_terminal_m_s) / (v - v_next)).clamp(0.0, 1.0);
            s += ds2 * dt * frac;
            break;
        }
        r += dr2 * dt;
        s += ds2 * dt;
        v = v_next.max(10.0);
        gamma = (gamma + dg2 * dt).clamp(-0.48 * PI, 0.45 * PI);
        t += dt;
    }

    s.max(0.0)
}

//Curva de disparo por rango R_trigger(V_est) = c0 + c1 * V_est (mars2020.md §3.3)
#[inline]
pub fn range_trigger_distance_m(v_est_m_s: f64) -> f64 {
    (RANGE_TRIGGER_C0_M + RANGE_TRIGGER_C1_S * v_est_m_s.max(0.0)).max(2_000.0)
}

//Evalúa la condición física completa del Range Trigger + envolvente de seguridad del paracaídas DGB
#[inline]
pub fn should_trigger_parachute(
    range_to_go_m: f64,
    v_est_m_s: f64,
    mach_est: f64,
    q_est_pa: f64,
    alt_agl_est_m: f64,
) -> bool {
    let in_mach_env = mach_est >= PARACHUTE_MIN_MACH && mach_est <= PARACHUTE_MAX_MACH;
    let in_q_env = q_est_pa >= PARACHUTE_MIN_Q_PA && q_est_pa <= PARACHUTE_MAX_Q_PA;
    let r_trig = range_trigger_distance_m(v_est_m_s);

    //Disparo nominal por Range Trigger dentro de la envolvente segura
    if range_to_go_m <= r_trig && in_mach_env && in_q_env {
        return true;
    }
    //Respaldo de seguridad por velocidad mínima o piso de altitud si ya frenó bajo presión segura
    if v_est_m_s <= RANGE_TRIGGER_V_FALLBACK_M_S
        && mach_est <= PARACHUTE_MAX_MACH
        && q_est_pa <= PARACHUTE_MAX_Q_PA
        && alt_agl_est_m < 18_000.0
    {
        return true;
    }
    if alt_agl_est_m <= 9_500.0 && mach_est <= PARACHUTE_MAX_MACH && q_est_pa <= PARACHUTE_MAX_Q_PA {
        return true;
    }
    false
}

//Ángulo de alabeo actual sigma_est alrededor del vector velocidad respecto a la vertical local
#[inline]
pub fn estimate_bank_angle_rad(
    pos_local: Vec3Local,
    vel_local: Vec3Local,
    rot: QuatBodyToLocal,
) -> f64 {
    let Some(v_hat) = vel_local.try_normalize() else {
        return 0.0;
    };
    let r_up = Vec3Local::new(
        pos_local.x(),
        pos_local.y() + JEZERO_LANDING_RADIUS_M,
        pos_local.z(),
    )
    .try_normalize()
    .unwrap_or(Vec3Local::new(0.0, 1.0, 0.0));

    let lift_up_ref = (r_up - v_hat.scale(r_up.dot(v_hat)))
        .try_normalize()
        .unwrap_or(Vec3Local::new(0.0, 1.0, 0.0));
    let lift_right_ref = v_hat.cross(lift_up_ref);

    //Con z_CG < 0 (alpha_trim = -16°), el vector de sustentación en BODY apunta hacia -Z_body
    let body_lift_dir = rot.body_to_local(Vec3Body::new(0.0, 0.0, -1.0));
    body_lift_dir.dot(lift_right_ref).atan2(body_lift_dir.dot(lift_up_ref))
}

#[inline]
pub fn wrap_pi(mut angle: f64) -> f64 {
    while angle > PI {
        angle -= TAU;
    }
    while angle < -PI {
        angle += TAU;
    }
    angle
}

//Controlador de guiado de entrada atmosférica (Apollo Final-Phase + Bank Reversals + RCS PWM)
#[derive(Debug, Clone, Copy)]
pub struct EntryGuidanceController {
    pub ld_ref: f64,
    pub sigma_ref_rad: f64,
    pub commanded_bank_rad: f64,
    pub bank_sign: f64,
    pub reversal_count: u32,
    pub last_range_to_go_m: f64,
    pub last_cross_range_m: f64,
    pub last_predicted_range_m: f64,
    guidance_accum_s: f64,
    reversal_cooldown_s: f64,
}

impl EntryGuidanceController {
    pub fn mars2020() -> Self {
        Self {
            ld_ref: 0.24,
            sigma_ref_rad: 72.0_f64.to_radians(),
            commanded_bank_rad: 72.0_f64.to_radians(),
            bank_sign: 1.0,
            reversal_count: 0,
            last_range_to_go_m: 630_000.0,
            last_cross_range_m: 0.0,
            last_predicted_range_m: 630_000.0,
            guidance_accum_s: 0.25,
            reversal_cooldown_s: 0.0,
        }
    }

    //Actualiza el ángulo de alabeo comandado a 4-8 Hz (mars2020.md §3.2) sin alocaciones
    pub fn step_guidance(
        &mut self,
        est_pos: Vec3Local,
        est_vel: Vec3Local,
        target_local: Vec3Local,
        est_mass_kg: f64,
        dt_s: f64,
    ) -> f64 {
        let dt = dt_s.max(0.0);
        self.guidance_accum_s += dt;
        self.reversal_cooldown_s = (self.reversal_cooldown_s - dt).max(0.0);

        let metrics = compute_spherical_range_metrics(est_pos, est_vel, target_local);
        self.last_range_to_go_m = metrics.range_to_go_m;
        self.last_cross_range_m = metrics.cross_range_err_m;

        //Ciclo de guiado a 4 Hz (0.25 s) para predictor numérico y cálculo de sensibilidad K_R(V)
        if self.guidance_accum_s < 0.25 - 1e-12 {
            return self.commanded_bank_rad;
        }
        self.guidance_accum_s = 0.0;

        let v_est = est_vel.norm();
        let ld_est = self.ld_ref.max(0.08);
        let ld_v_ref = ld_est * self.sigma_ref_rad.cos();
        let mass = est_mass_kg.max(2_000.0).min(MARS2020_ENTRY_MASS_KG + 200.0);

        //Resta el desplazamiento horizontal real bajo paracaídas (~6.3 km con viento en contra en Jezero)
        let r_chute_nominal = 6_300.0;
        let r_to_go_entry = (metrics.range_to_go_m - r_chute_nominal).max(0.0);

        let r_pred = predict_entry_range_m(
            metrics.radial_radius_m,
            v_est,
            metrics.flight_path_angle_rad,
            ld_v_ref,
            mass,
            420.0,
        );
        self.last_predicted_range_m = r_pred + r_chute_nominal;

        //Sensibilidad de rango K_R(V) = dR / d(L/D)_v mediante diferencia finita centrada
        let delta_ld = 0.06;
        let r_plus = predict_entry_range_m(
            metrics.radial_radius_m,
            v_est,
            metrics.flight_path_angle_rad,
            (ld_v_ref + delta_ld).clamp(-ld_est, ld_est),
            mass,
            420.0,
        );
        let r_minus = predict_entry_range_m(
            metrics.radial_radius_m,
            v_est,
            metrics.flight_path_angle_rad,
            (ld_v_ref - delta_ld).clamp(-ld_est, ld_est),
            mass,
            420.0,
        );
        let kr = ((r_plus - r_minus) / (2.0 * delta_ld)).max(35_000.0);

        let l_vert_cmd = ld_v_ref + (r_to_go_entry - r_pred) / kr;
        let cos_sigma = (l_vert_cmd / ld_est).clamp(-1.0, 1.0);
        let abs_sigma = cos_sigma.acos();

        //Banda muerta lateral dependiente de la velocidad (se estrecha al aproximarse a Jezero)
        let deadband_m = (1_200.0 + 1.4 * v_est).clamp(1_200.0, 8_500.0);
        if self.reversal_cooldown_s <= 0.0 {
            if metrics.cross_range_err_m > deadband_m && self.bank_sign > 0.0 {
                self.bank_sign = -1.0;
                self.reversal_count = self.reversal_count.saturating_add(1);
                self.reversal_cooldown_s = 12.0;
            } else if metrics.cross_range_err_m < -deadband_m && self.bank_sign < 0.0 {
                self.bank_sign = 1.0;
                self.reversal_count = self.reversal_count.saturating_add(1);
                self.reversal_cooldown_s = 12.0;
            }
        }

        self.commanded_bank_rad = self.bank_sign * abs_sigma;
        self.commanded_bank_rad
    }

    //Controlador RCS de actitud para seguir sigma_cmd con límite de tasa 20 deg/s y banda muerta PWM
    pub fn compute_rcs_bank_torque_body(
        &self,
        est_pos: Vec3Local,
        est_vel: Vec3Local,
        est_rot: QuatBodyToLocal,
        est_omega_body: Vec3Body,
    ) -> Vec3Body {
        let sigma_est = estimate_bank_angle_rad(est_pos, est_vel, est_rot);
        let err_sigma = wrap_pi(self.commanded_bank_rad - sigma_est);

        //Tasa de alabeo comandada limitada a +-20 deg/s (mars2020.md §3.2)
        let omega_roll_cmd = (1.6 * err_sigma).clamp(-ENTRY_MAX_ROLL_RATE_RAD_S, ENTRY_MAX_ROLL_RATE_RAD_S);
        let roll_rate_err = omega_roll_cmd - est_omega_body.x();

        //Histéresis / banda muerta para evitar disparos parásitos de los MR-107U
        let tx = if roll_rate_err.abs() > 0.008 {
            (2_600.0 * roll_rate_err).clamp(-1_260.0, 1_260.0)
        } else {
            0.0
        };
        let ty = if est_omega_body.y().abs() > 0.006 {
            (-2_200.0 * est_omega_body.y()).clamp(-2_520.0, 2_520.0)
        } else {
            0.0
        };
        let tz = if est_omega_body.z().abs() > 0.006 {
            (-2_200.0 * est_omega_body.z()).clamp(-2_520.0, 2_520.0)
        } else {
            0.0
        };
        Vec3Body::new(tx, ty, tz)
    }

    //Controlador RCS exoatmosférico: frena giro de crucero y alinea el escudo (+X_body) con v_rel
    pub fn compute_exoatm_align_torque_body(
        est_vel: Vec3Local,
        est_rot: QuatBodyToLocal,
        est_omega_body: Vec3Body,
    ) -> (Vec3Body, f64) {
        let v_hat = est_vel
            .try_normalize()
            .unwrap_or(Vec3Local::new(1.0, 0.0, 0.0));
        let nose_world = est_rot.body_to_local(Vec3Body::new(1.0, 0.0, 0.0));
        let cos_ang = nose_world.dot(v_hat).clamp(-1.0, 1.0);
        let align_err_rad = cos_ang.acos();
        let axis_local = nose_world.cross(v_hat);
        let axis_body = est_rot.local_to_body(axis_local);

        let tx = (-1_600.0 * est_omega_body.x()).clamp(-1_260.0, 1_260.0);
        let ty = (2_400.0 * axis_body.y() - 2_200.0 * est_omega_body.y()).clamp(-2_520.0, 2_520.0);
        let tz = (2_400.0 * axis_body.z() - 2_200.0 * est_omega_body.z()).clamp(-2_520.0, 2_520.0);
        (Vec3Body::new(tx, ty, tz), align_err_rad)
    }

    //Controlador RCS de amortiguamiento puro durante SUFR (omega -> 0 mientras alpha -> 0°)
    #[inline]
    pub fn compute_sufr_damping_torque_body(est_omega_body: Vec3Body) -> Vec3Body {
        let tx = if est_omega_body.x().abs() > 0.004 {
            (-1_600.0 * est_omega_body.x()).clamp(-1_260.0, 1_260.0)
        } else {
            0.0
        };
        let ty = if est_omega_body.y().abs() > 0.004 {
            (-2_200.0 * est_omega_body.y()).clamp(-2_520.0, 2_520.0)
        } else {
            0.0
        };
        let tz = if est_omega_body.z().abs() > 0.004 {
            (-2_200.0 * est_omega_body.z()).clamp(-2_520.0, 2_520.0)
        } else {
            0.0
        };
        Vec3Body::new(tx, ty, tz)
    }
}
