//Guiado de descenso propulsado (PDG E-Guidance), asignación de control B+ (8/4 MLE), Skycrane y Flyaway (mars2020.md §§3.5-3.7).

use core::f64::consts::FRAC_PI_4;

use nalgebra::{Matrix3, SMatrix, Vector3};

use crate::config::MARS_G0_M_S2;
use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use crate::propulsion::{
    MR80B_CANT_ANGLE_DEG, MR80B_ENGINE_COUNT, MR80B_MAX_THRUST_N, MR80B_MIN_ACTIVE_THRUST_N,
    MR80B_MIN_THROTTLE, SKYCRANE_DRY_MASS_KG,
};

pub const ROVER_NOMINAL_MASS_KG: f64 = 1_025.0;
pub const MLE_MASK_ALL_8: u8 = 0xFF;
//4 motores simétricos (uno por esquina diagonal) para descenso controlado de bajo empuje
pub const MLE_MASK_CONST_VEL_4: u8 = 0x55;

pub const SKYCRANE_TARGET_DESCENT_VY_M_S: f64 = -0.75;
pub const PDG_GATE_ALT_AGL_M: f64 = 20.0;
pub const CONST_VEL_TRANSITION_AGL_M: f64 = 140.0;

//Asignador de control por pseudoinversa precalculada B+ de los 8 MR-80B (mars2020.md §3.6, Zero-Alloc)
#[derive(Debug, Clone, Copy)]
pub struct MleControlAllocator {
    //Pseudoinversa 8x3 para [F_vertical_body, tau_x_body, tau_z_body] (las toberas radiales tienen tau_y=0)
    pinv_8: SMatrix<f64, MR80B_ENGINE_COUNT, 3>,
    pinv_4: SMatrix<f64, MR80B_ENGINE_COUNT, 3>,
    b_matrix: SMatrix<f64, 3, MR80B_ENGINE_COUNT>,
}

impl MleControlAllocator {
    //Precalcula B y las pseudoinversas de Moore-Penrose B+ para 8 MLE (0xFF) y 4 MLE (0x55)
    pub fn mars2020() -> Self {
        let cant = MR80B_CANT_ANGLE_DEG.to_radians();
        let sin_c = cant.sin();
        let cos_c = cant.cos();

        let mut b = SMatrix::<f64, 3, MR80B_ENGINE_COUNT>::zeros();
        for pair in 0..4 {
            let base_az = FRAC_PI_4 + (pair as f64) * (2.0 * FRAC_PI_4);
            for sub in 0..2 {
                let idx = pair * 2 + sub;
                let az_offset = if sub == 0 { -0.09 } else { 0.09 };
                let az = base_az + az_offset;
                let r = Vec3Body::new(1.42 * az.cos(), 0.0, 1.42 * az.sin());
                let d = Vec3Body::new(-sin_c * az.cos(), cos_c, -sin_c * az.sin());
                let m = r.cross(d);
                b[(0, idx)] = d.y();
                b[(1, idx)] = m.x();
                b[(2, idx)] = m.z();
            }
        }

        let pinv_8 = Self::compute_masked_pinv(&b, MLE_MASK_ALL_8);
        let pinv_4 = Self::compute_masked_pinv(&b, MLE_MASK_CONST_VEL_4);
        Self {
            pinv_8,
            pinv_4,
            b_matrix: b,
        }
    }

    fn compute_masked_pinv(
        b: &SMatrix<f64, 3, MR80B_ENGINE_COUNT>,
        mask: u8,
    ) -> SMatrix<f64, MR80B_ENGINE_COUNT, 3> {
        let mut bm = *b;
        for j in 0..MR80B_ENGINE_COUNT {
            if (mask & (1u8 << j)) == 0 {
                bm[(0, j)] = 0.0;
                bm[(1, j)] = 0.0;
                bm[(2, j)] = 0.0;
            }
        }
        let bbt: Matrix3<f64> = bm * bm.transpose();
        let inv = bbt
            .try_inverse()
            .unwrap_or_else(|| (bbt + Matrix3::identity() * 1e-6).try_inverse().unwrap_or(Matrix3::identity()));
        bm.transpose() * inv
    }

    #[inline]
    pub fn b_matrix(&self) -> &SMatrix<f64, 3, MR80B_ENGINE_COUNT> {
        &self.b_matrix
    }

    //Resuelve T_raw = B+ * [F_mag, tau_x, tau_z], satura en [400 N, T_max_avail] y devuelve throttles [0, 1]
    #[inline]
    pub fn allocate_throttles(
        &self,
        thrust_mag_n: f64,
        tau_cmd_body: Vec3Body,
        t_max_avail_n: f64,
        use_four_engines: bool,
    ) -> ([f64; MR80B_ENGINE_COUNT], [f64; MR80B_ENGINE_COUNT]) {
        if !t_max_avail_n.is_finite() || t_max_avail_n <= 1e-6 {
            return ([0.0; MR80B_ENGINE_COUNT], [0.0; MR80B_ENGINE_COUNT]);
        }
        let pinv = if use_four_engines {
            &self.pinv_4
        } else {
            &self.pinv_8
        };
        let mask = if use_four_engines {
            MLE_MASK_CONST_VEL_4
        } else {
            MLE_MASK_ALL_8
        };

        let wrench = Vector3::new(thrust_mag_n.max(0.0), tau_cmd_body.x(), tau_cmd_body.z());
        let t_raw = pinv * wrench;

        let min_t = MR80B_MIN_ACTIVE_THRUST_N.min(t_max_avail_n);
        let mut thrusts_n = [0.0_f64; MR80B_ENGINE_COUNT];
        let mut throttles = [0.0_f64; MR80B_ENGINE_COUNT];

        for j in 0..MR80B_ENGINE_COUNT {
            if (mask & (1u8 << j)) == 0 {
                thrusts_n[j] = 0.0;
                throttles[j] = 0.0;
            } else {
                let tj = t_raw[j].clamp(min_t, t_max_avail_n);
                thrusts_n[j] = tj;
                throttles[j] = (tj / t_max_avail_n).clamp(MR80B_MIN_THROTTLE, 1.0);
            }
        }
        (throttles, thrusts_n)
    }
}

//Calcula error de actitud en marco BODY para alinear +Y_body con desired_up_local (acotado por inclinación máxima)
#[inline]
pub fn compute_attitude_pd_torque_body(
    est_rot: QuatBodyToLocal,
    est_omega_body: Vec3Body,
    desired_thrust_dir_local: Vec3Local,
    max_tilt_rad: f64,
    kp_att: f64,
    kd_att: f64,
) -> Vec3Body {
    let raw_dir = desired_thrust_dir_local
        .try_normalize()
        .unwrap_or(Vec3Local::new(0.0, 1.0, 0.0));

    //Acota el ángulo respecto a la vertical +Y para evitar inversiones bruscas en transición
    let cos_max = max_tilt_rad.clamp(0.05, 1.25).cos();
    let clamped_dir = if raw_dir.y() < cos_max {
        let sin_max = max_tilt_rad.clamp(0.05, 1.25).sin();
        let horiz = Vec3Local::new(raw_dir.x(), 0.0, raw_dir.z())
            .try_normalize()
            .unwrap_or(Vec3Local::new(1.0, 0.0, 0.0));
        Vec3Local::new(horiz.x() * sin_max, cos_max, horiz.z() * sin_max)
    } else {
        raw_dir
    };

    let current_up = est_rot.body_to_local(Vec3Body::new(0.0, 1.0, 0.0));
    let dot = current_up.dot(clamped_dir).clamp(-1.0, 1.0);
    let cross_local = current_up.cross(clamped_dir);
    let cross_norm = cross_local.norm();

    let err_local = if cross_norm > 1e-9 {
        let ang = dot.acos();
        cross_local.scale(ang / cross_norm)
    } else if dot < 0.0 {
        //Guarda de 180°: eje ortogonal determinista
        Vec3Local::new(core::f64::consts::PI, 0.0, 0.0)
    } else {
        Vec3Local::zero()
    };

    let err_body = est_rot.local_to_body(err_local);
    Vec3Body::new(
        kp_att * err_body.x() - kd_att * est_omega_body.x(),
        -0.5 * kd_att * est_omega_body.y(),
        kp_att * err_body.z() - kd_att * est_omega_body.z(),
    )
}

//Controlador completo de descenso propulsado, aproximación final, Skycrane y detección de Touchdown
#[derive(Debug, Clone, Copy)]
pub struct PoweredDescentController {
    pub allocator: MleControlAllocator,
    pub target_xz: [f64; 2],
    pub target_ground_y_m: f64,
    pub bam_dir_horiz: Vec3Local,
    pub flyaway_dir_horiz: Vec3Local,
    pub bam_elapsed_s: f64,
    pub freefall_elapsed_s: f64,
    pub last_t_go_s: f64,
    pub pdg_t_go_initialized: bool,
    pub vertical_thrust_integral_n: f64,
    pub touchdown_persist_s: f64,
    pub touchdown_confirmed: bool,
    pub last_cmd_vert_thrust_n: f64,
    g_mars_rom: f64,
}

impl PoweredDescentController {
    pub fn mars2020() -> Self {
        Self {
            allocator: MleControlAllocator::mars2020(),
            target_xz: [0.0, 0.0],
            target_ground_y_m: 0.0,
            bam_dir_horiz: Vec3Local::new(0.0, 0.0, 1.0),
            flyaway_dir_horiz: Vec3Local::new(-0.707_106_78, 0.0, -0.707_106_78),
            bam_elapsed_s: 0.0,
            freefall_elapsed_s: 0.0,
            last_t_go_s: 32.0,
            pdg_t_go_initialized: false,
            vertical_thrust_integral_n: (SKYCRANE_DRY_MASS_KG + 200.0 + ROVER_NOMINAL_MASS_KG) * MARS_G0_M_S2,
            touchdown_persist_s: 0.0,
            touchdown_confirmed: false,
            last_cmd_vert_thrust_n: 0.0,
            g_mars_rom: MARS_G0_M_S2,
        }
    }

    pub fn set_target(&mut self, target_x: f64, target_z: f64, ground_y: f64) {
        self.target_xz = [target_x, target_z];
        self.target_ground_y_m = ground_y;
    }

    //Inicializa el integrador vertical con el peso total estimado al entrar en descenso terminal
    pub fn prime_vertical_integrator(&mut self, est_skycrane_mass_kg: f64, include_rover: bool) {
        let total = est_skycrane_mass_kg + if include_rover { ROVER_NOMINAL_MASS_KG } else { 0.0 };
        self.vertical_thrust_integral_n = total * self.g_mars_rom;
    }

    //Resuelve E-Guidance (Apollo PDG): a_cmd = 6/t_go^2 * (r_f - r - v*t_go) - 2/t_go * (v_f - v)
    //apuntando a la puerta de entrada de ConstVelAndDecel (h = 125 m AGL, v_y = -14 m/s, v_h = 0)
    #[allow(clippy::too_many_arguments)]
    pub fn step_powered_approach(
        &mut self,
        est_pos: Vec3Local,
        est_vel: Vec3Local,
        est_rot: QuatBodyToLocal,
        est_omega_body: Vec3Body,
        est_alt_agl_m: f64,
        est_pdv_mass_kg: f64,
        t_max_avail_n: f64,
        bam_active: bool,
        dt_s: f64,
    ) -> ([f64; MR80B_ENGINE_COUNT], Vec3Local) {
        let dt = dt_s.max(0.0);
        if bam_active {
            self.bam_elapsed_s += dt;
        }

        let cant_cos = MR80B_CANT_ANGLE_DEG.to_radians().cos();
        let f_cluster_max = 8.0 * t_max_avail_n.max(MR80B_MIN_ACTIVE_THRUST_N) * cant_cos;
        let g_vec = Vec3Local::new(0.0, -self.g_mars_rom, 0.0);

        let approach_gate_agl_m = 135.0;
        let v_gate_down = 12.0;
        let r_f = Vec3Local::new(
            self.target_xz[0],
            self.target_ground_y_m + approach_gate_agl_m,
            self.target_xz[1],
        );
        let r_cur = Vec3Local::new(
            est_pos.x(),
            self.target_ground_y_m + est_alt_agl_m.max(0.0),
            est_pos.z(),
        );
        let v_f = Vec3Local::new(0.0, -v_gate_down, 0.0);

        let eval_f_cmd = |t_go: f64| -> Vec3Local {
            let tg = t_go.max(2.0);
            let a_cmd = (r_f - r_cur - est_vel.scale(tg)).scale(6.0 / (tg * tg))
                - (v_f - est_vel).scale(2.0 / tg);
            (a_cmd - g_vec).scale(est_pdv_mass_kg)
        };

        let dh = (est_alt_agl_m - approach_gate_agl_m).max(1.0);
        let v_down = (-est_vel.y()).max(v_gate_down);
        let d_horiz = (self.target_xz[0] - est_pos.x()).hypot(self.target_xz[1] - est_pos.z());

        //Tiempo restante analítico exacto t_go = 2*dh/(v_down + v_gate) para desaceleración vertical óptima
        let t_vert = ((2.0 * dh) / (v_down + v_gate_down)).clamp(2.5, 44.0);
        let t_horiz = (d_horiz / 28.0).clamp(2.5, 36.0);
        let mut t_go = t_vert.max(t_horiz);
        //Solo extiende t_go brevemente si la fuerza requerida supera 90% de la capacidad disponible
        let f_hi = 0.90 * f_cluster_max;
        for _ in 0..4 {
            if eval_f_cmd(t_go).norm() > f_hi && t_go < 46.0 {
                t_go = (t_go * 1.10).min(46.0);
            } else {
                break;
            }
        }
        self.last_t_go_s = t_go;
        self.pdg_t_go_initialized = true;

        let mut f_cmd = eval_f_cmd(t_go);

        //Sesgo lateral de Backshell Avoidance Maneuver (BAM) durante los primeros 2.5 s tras separación
        if bam_active && self.bam_elapsed_s < 2.5 {
            let bam_bias = self.bam_dir_horiz.scale(5.2 * est_pdv_mass_kg);
            f_cmd = f_cmd + bam_bias;
        }

        //Garantiza componente vertical positiva y dentro de la banda segura de los 8 MLE
        let f_min_up = 8.0 * MR80B_MIN_ACTIVE_THRUST_N * cant_cos;
        if f_cmd.y() < f_min_up {
            f_cmd = Vec3Local::new(f_cmd.x(), f_min_up, f_cmd.z());
        }
        let f_mag = f_cmd.norm().clamp(f_min_up, f_cluster_max);
        let tau_cmd = compute_attitude_pd_torque_body(
            est_rot,
            est_omega_body,
            f_cmd,
            42.0_f64.to_radians(),
            10_500.0,
            4_800.0,
        );

        let (throttles, _) = self
            .allocator
            .allocate_throttles(f_mag, tau_cmd, t_max_avail_n, false);
        self.last_cmd_vert_thrust_n = f_cmd.y().clamp(f_min_up, f_cluster_max);
        (throttles, f_cmd)
    }

    //Subfase B: Velocidad constante y desaceleración suave hasta v_y = -0.75 m/s a h = 20 m AGL
    #[allow(clippy::too_many_arguments)]
    pub fn step_const_vel_and_decel(
        &mut self,
        est_pos: Vec3Local,
        est_vel: Vec3Local,
        est_rot: QuatBodyToLocal,
        est_omega_body: Vec3Body,
        est_alt_agl_m: f64,
        est_pdv_mass_kg: f64,
        t_max_avail_n: f64,
        use_four_engines: bool,
        dt_s: f64,
    ) -> ([f64; MR80B_ENGINE_COUNT], Vec3Local) {
        let dt = dt_s.max(0.0);
        let cant_cos = MR80B_CANT_ANGLE_DEG.to_radians().cos();
        let n_eng = if use_four_engines { 4.0 } else { 8.0 };
        let f_max = n_eng * t_max_avail_n.max(MR80B_MIN_ACTIVE_THRUST_N) * cant_cos;
        let f_min = n_eng * MR80B_MIN_ACTIVE_THRUST_N * cant_cos;

        //Lazo PD horizontal estricto para anular deriva por viento y centrar sobre el blanco TRN
        let ex = self.target_xz[0] - est_pos.x();
        let ez = self.target_xz[1] - est_pos.z();
        let ax_cmd = (0.45 * ex - 1.65 * est_vel.x()).clamp(-2.8, 2.8);
        let az_cmd = (0.45 * ez - 1.65 * est_vel.z()).clamp(-2.8, 2.8);

        //Rampa suave de velocidad vertical v_ref(h) -> -0.75 m/s con 4 m de margen antes de h = 20 m AGL
        let dh = (est_alt_agl_m - (PDG_GATE_ALT_AGL_M + 4.0)).max(0.0);
        let v_y_ref = (SKYCRANE_TARGET_DESCENT_VY_M_S - (2.0 * 1.15 * dh).sqrt()).max(-18.0);
        let vy_err = v_y_ref - est_vel.y();

        self.vertical_thrust_integral_n = (self.vertical_thrust_integral_n
            + 12_000.0 * vy_err * dt)
            .clamp(f_min, f_max);

        let f_y_cmd = (self.vertical_thrust_integral_n + 8_500.0 * vy_err)
            .clamp(f_min, f_max);
        let f_cmd = Vec3Local::new(
            est_pdv_mass_kg * ax_cmd,
            f_y_cmd,
            est_pdv_mass_kg * az_cmd,
        );
        let f_mag = f_cmd.norm().clamp(f_min, f_max);

        let tau_cmd = compute_attitude_pd_torque_body(
            est_rot,
            est_omega_body,
            f_cmd,
            22.0_f64.to_radians(),
            10_500.0,
            4_800.0,
        );

        let (throttles, _) = self
            .allocator
            .allocate_throttles(f_mag, tau_cmd, t_max_avail_n, use_four_engines);
        self.last_cmd_vert_thrust_n = f_y_cmd;
        (throttles, f_cmd)
    }

    //Maniobra Skycrane: mantiene v_y = -0.75 m/s, amortigua péndulo y detecta Touchdown por caída de empuje
    #[allow(clippy::too_many_arguments)]
    pub fn step_skycrane_and_touchdown(
        &mut self,
        est_vel: Vec3Local,
        est_rot: QuatBodyToLocal,
        est_omega_body: Vec3Body,
        est_skycrane_mass_kg: f64,
        t_max_avail_n: f64,
        bridles_fully_deployed: bool,
        use_four_engines: bool,
        dt_s: f64,
    ) -> ([f64; MR80B_ENGINE_COUNT], bool) {
        let dt = dt_s.max(0.0);
        let cant_cos = MR80B_CANT_ANGLE_DEG.to_radians().cos();
        let n_eng = if use_four_engines { 4.0 } else { 8.0 };
        let f_max = n_eng * t_max_avail_n.max(MR80B_MIN_ACTIVE_THRUST_N) * cant_cos;
        let f_min = n_eng * MR80B_MIN_ACTIVE_THRUST_N * cant_cos;

        //Lazo PI vertical puro: al apoyar el rover sobre Jezero, la pérdida de carga reduce f_y_cmd automáticamente
        let vy_err = SKYCRANE_TARGET_DESCENT_VY_M_S - est_vel.y();
        self.vertical_thrust_integral_n = (self.vertical_thrust_integral_n
            + 18_000.0 * vy_err * dt)
            .clamp(f_min, f_max);

        let f_y_cmd = (self.vertical_thrust_integral_n + 12_000.0 * vy_err).clamp(f_min, f_max);
        self.last_cmd_vert_thrust_n = f_y_cmd;

        let ax_cmd = (-1.35 * est_vel.x()).clamp(-1.5, 1.5);
        let az_cmd = (-1.35 * est_vel.z()).clamp(-1.5, 1.5);
        let f_cmd = Vec3Local::new(
            (est_skycrane_mass_kg + ROVER_NOMINAL_MASS_KG) * ax_cmd,
            f_y_cmd,
            (est_skycrane_mass_kg + ROVER_NOMINAL_MASS_KG) * az_cmd,
        );
        let f_mag = f_cmd.norm().clamp(f_min, f_max);

        //Mayor ganancia derivativa Kd_att para amortiguar el modo pendular del rover colgado a 7.6 m
        let tau_cmd = compute_attitude_pd_torque_body(
            est_rot,
            est_omega_body,
            f_cmd,
            12.0_f64.to_radians(),
            10_500.0,
            5_800.0,
        );

        let (throttles, _) = self
            .allocator
            .allocate_throttles(f_mag, tau_cmd, t_max_avail_n, use_four_engines);

        //Detección autónoma de Touchdown (mars2020.md §3.7): caída de empuje > 70% del peso del rover
        //sostenida durante >= 0.5 s sin sensores de contacto en ruedas
        let rover_weight_n = ROVER_NOMINAL_MASS_KG * self.g_mars_rom;
        let expected_coupled_hover_n = (est_skycrane_mass_kg + ROVER_NOMINAL_MASS_KG) * self.g_mars_rom;
        let thrust_drop_n = expected_coupled_hover_n - f_y_cmd;
        let unloaded = thrust_drop_n >= 0.70 * rover_weight_n;
        let bounded_vert_speed = est_vel.y().abs() < 1.25;

        if bridles_fully_deployed && unloaded && bounded_vert_speed {
            self.touchdown_persist_s += dt;
            if self.touchdown_persist_s >= 0.50 {
                self.touchdown_confirmed = true;
            }
        } else {
            self.touchdown_persist_s = 0.0;
        }

        (throttles, self.touchdown_confirmed)
    }

    //Maniobra Flyaway (mars2020.md §3.7): inclinación de 45° alejándose del rover y empuje al 100%
    pub fn step_flyaway(
        &self,
        est_rot: QuatBodyToLocal,
        est_omega_body: Vec3Body,
        t_max_avail_n: f64,
        use_four_engines: bool,
    ) -> [f64; MR80B_ENGINE_COUNT] {
        let horiz = Vec3Local::new(self.flyaway_dir_horiz.x(), 0.0, self.flyaway_dir_horiz.z())
            .try_normalize()
            .unwrap_or(Vec3Local::new(-0.707_106_78, 0.0, -0.707_106_78));

        //Vector de empuje a exactamente 45° respecto a la vertical (+Y)
        let desired_dir = Vec3Local::new(horiz.x() * 0.707_106_78, 0.707_106_78, horiz.z() * 0.707_106_78);
        let tau_cmd = compute_attitude_pd_torque_body(
            est_rot,
            est_omega_body,
            desired_dir,
            48.0_f64.to_radians(),
            7_500.0,
            3_600.0,
        );

        let cant_cos = MR80B_CANT_ANGLE_DEG.to_radians().cos();
        let n_eng = if use_four_engines { 4.0 } else { 8.0 };
        let f_full = n_eng * t_max_avail_n.max(MR80B_MIN_ACTIVE_THRUST_N) * cant_cos;
        let (throttles, _) = self
            .allocator
            .allocate_throttles(f_full, tau_cmd, t_max_avail_n, use_four_engines);
        throttles
    }

    #[inline]
    pub fn fallback_max_thrust_n() -> f64 {
        MR80B_MAX_THRUST_N
    }
}
