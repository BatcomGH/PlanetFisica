//Filtro de navegación inercial strapdown a bordo (IMU, 6 haces radar Doppler TDS y correlación óptica TRN LVS).

use nalgebra::{Matrix3, UnitQuaternion, Vector3};

use physics_core::gnc::bus::{
    SensorBus, PYRO_CH_SEPARATE_STAGE, RADAR_BEAM_COS_20, RADAR_BEAM_DIRS_SENSOR,
    RADAR_BEAM_SIN_20, SENSOR_BUS_RADAR_BEAMS,
};

use crate::frames::{body_x_to_y_mount_quat, QuatBodyToLocal, Vec3Body, Vec3Local};
use crate::mars2020::rom_atmo::{
    sample_rom_density_and_sound_speed, JEZERO_RADIUS_ROM_M, MARS_MU_ROM, MARS_RADIUS_MEAN_ROM_M,
};

//Filtro de navegación a bordo: solo consume SensorBus y constantes ROM de la misión (Zero Ground-Truth)
#[derive(Debug, Clone, Copy)]
pub struct NavigationFilter {
    pub est_pos_local: Vec3Local,
    pub est_vel_local: Vec3Local,
    pub est_rot: QuatBodyToLocal,
    pub est_omega_body: Vec3Body,
    pub est_alt_mola_m: f64,
    pub est_alt_agl_m: f64,
    pub est_speed_m_s: f64,
    pub est_mach: f64,
    pub est_dynamic_pressure_pa: f64,
    pub sensed_accel_m_s2: f64,
    pub sensed_accel_filtered_m_s2: f64,
    pub tds_locked: bool,
    pub trn_locked: bool,
    pub tds_update_count: u32,
    pub trn_update_count: u32,
    pub last_dt_s: f64,
    prev_sim_time_s: f64,
    has_prev_time: bool,
    switched_to_skycrane_frame: bool,
    terrain_datum_offset_m: f64,
    mars_mu_rom: f64,
    jezero_radius_rom: f64,
    mars_mean_radius_rom: f64,
}

impl NavigationFilter {
    pub fn new(
        init_pos_est: Vec3Local,
        init_vel_est: Vec3Local,
        init_rot_est: QuatBodyToLocal,
        mars_mu_rom: f64,
        jezero_radius_rom: f64,
        mars_mean_radius_rom: f64,
    ) -> Self {
        let mut nav = Self {
            est_pos_local: init_pos_est,
            est_vel_local: init_vel_est,
            est_rot: init_rot_est,
            est_omega_body: Vec3Body::zero(),
            est_alt_mola_m: 0.0,
            est_alt_agl_m: 0.0,
            est_speed_m_s: 0.0,
            est_mach: 0.0,
            est_dynamic_pressure_pa: 0.0,
            sensed_accel_m_s2: 0.0,
            sensed_accel_filtered_m_s2: 0.0,
            tds_locked: false,
            trn_locked: false,
            tds_update_count: 0,
            trn_update_count: 0,
            last_dt_s: 0.0,
            prev_sim_time_s: 0.0,
            has_prev_time: false,
            switched_to_skycrane_frame: false,
            terrain_datum_offset_m: 0.0,
            mars_mu_rom,
            jezero_radius_rom,
            mars_mean_radius_rom,
        };
        nav.recompute_derived();
        nav
    }

    pub fn mars2020(
        init_pos_est: Vec3Local,
        init_vel_est: Vec3Local,
        init_rot_est: QuatBodyToLocal,
    ) -> Self {
        Self::new(
            init_pos_est,
            init_vel_est,
            init_rot_est,
            MARS_MU_ROM,
            JEZERO_RADIUS_ROM_M,
            MARS_RADIUS_MEAN_ROM_M,
        )
    }

    //Marca que la navegación ya arranca en el marco de etapa (+Y=arriba) para escenarios terminales
    #[inline]
    pub fn set_skycrane_frame_active(&mut self) {
        self.switched_to_skycrane_frame = true;
    }

    #[inline]
    fn rom_gravity(&self, pos: Vec3Local) -> (Vec3Local, f64, f64) {
        let r_vec = Vec3Local::new(pos.x(), pos.y() + self.jezero_radius_rom, pos.z());
        let r_sq = r_vec.norm_squared().max(1.0);
        let r = r_sq.sqrt();
        let g = r_vec.scale(-self.mars_mu_rom / (r_sq * r));
        (g, r - self.mars_mean_radius_rom, r - self.jezero_radius_rom)
    }

    #[inline]
    fn compute_step_dt(&mut self, sim_time: f64) -> f64 {
        if !sim_time.is_finite() {
            return 0.0;
        }
        if !self.has_prev_time {
            self.has_prev_time = true;
            self.prev_sim_time_s = sim_time;
            if sim_time > 0.0 && sim_time <= 0.25 {
                sim_time
            } else {
                0.0
            }
        } else {
            let dt = (sim_time - self.prev_sim_time_s).max(0.0);
            self.prev_sim_time_s = sim_time;
            dt
        }
    }

    //Reconstruye altitud AGL y velocidad 3D en marco LOCAL a partir de los 6 haces Doppler del radar TDS
    #[inline]
    fn reconstruct_tds_agl_and_vel(&self, sensors: &SensorBus) -> Option<(f64, Vec3Local)> {
        let mask = sensors.radar_valid_mask & 0x3F;
        if mask == 0 {
            return None;
        }

        let q_radar = if self.switched_to_skycrane_frame {
            self.est_rot
        } else {
            QuatBodyToLocal(self.est_rot.0 * body_x_to_y_mount_quat().0)
        };

        let mut sum_alt = 0.0;
        let mut alt_w = 0.0;
        let mut ata = Matrix3::<f64>::zeros();
        let mut atb = Vector3::<f64>::zeros();
        let mut valid_count = 0u32;

        for i in 0..SENSOR_BUS_RADAR_BEAMS {
            if (mask & (1u32 << i)) == 0 {
                continue;
            }
            let r_i = sensors.radar_beams_range[i];
            let v_i = sensors.radar_beams_vel[i];
            if !r_i.is_finite() || !v_i.is_finite() {
                continue;
            }
            let u_s = RADAR_BEAM_DIRS_SENSOR[i];
            let d_local = q_radar.body_to_local(Vec3Body::new(u_s[0], u_s[1], u_s[2]));
            let neg_dy = (-d_local.y()).max(0.0);
            if neg_dy > 0.05 {
                let w = if i == 0 { 2.0 } else { 1.0 };
                sum_alt += w * (r_i * neg_dy).max(0.0);
                alt_w += w;
            }
            let d_v = d_local.0;
            ata += d_v * d_v.transpose();
            atb += d_v * v_i;
            valid_count += 1;
        }

        if alt_w <= 0.0 || valid_count == 0 {
            return None;
        }
        let est_agl = (sum_alt / alt_w).max(0.0);

        let est_vel = if (mask & 0x1F) == 0x1F {
            let v = &sensors.radar_beams_vel;
            let inv_2sin = 1.0 / (2.0 * RADAR_BEAM_SIN_20);
            let inv_4cos = 1.0 / (4.0 * RADAR_BEAM_COS_20);
            let v_rx = (v[1] - v[2]) * inv_2sin;
            let v_rz = (v[3] - v[4]) * inv_2sin;
            let v_ry_canted = -(v[1] + v[2] + v[3] + v[4]) * inv_4cos;
            let v_ry = 0.5 * (-v[0] + v_ry_canted);
            q_radar.body_to_local(Vec3Body::new(v_rx, v_ry, v_rz))
        } else if valid_count >= 3 {
            let reg = ata + Matrix3::identity() * 1e-9;
            if let Some(inv) = reg.try_inverse() {
                Vec3Local(inv * atb)
            } else {
                self.est_vel_local
            }
        } else {
            self.est_vel_local
        };

        Some((est_agl, est_vel))
    }

    //Propaga IMU a alta frecuencia y fusiona actualizaciones de radar TDS (20 Hz) y cámara LVS (TRN)
    pub fn update(&mut self, sensors: &SensorBus) {
        let dt = self.compute_step_dt(sensors.sim_time);
        self.last_dt_s = dt;

        let stage_sep = (sensors.pyro_fired_mask & PYRO_CH_SEPARATE_STAGE) != 0;
        if stage_sep && !self.switched_to_skycrane_frame {
            let q_mount = body_x_to_y_mount_quat();
            self.est_rot = QuatBodyToLocal(self.est_rot.0 * q_mount.0);
            self.switched_to_skycrane_frame = true;
        }

        let imu_ok = sensors.imu_accel_body.iter().all(|v| v.is_finite())
            && sensors.imu_gyro_body.iter().all(|v| v.is_finite());
        if imu_ok {
            let accel_body = Vec3Body::from_array(sensors.imu_accel_body);
            let omega_body = Vec3Body::from_array(sensors.imu_gyro_body);
            self.est_omega_body = omega_body;
            let a_mag = accel_body.norm();
            self.sensed_accel_m_s2 = a_mag;
            let alpha_lp = (dt / 0.08).clamp(0.0, 1.0);
            self.sensed_accel_filtered_m_s2 += alpha_lp * (a_mag - self.sensed_accel_filtered_m_s2);

            if dt > 0.0 {
                let dq_half = UnitQuaternion::from_scaled_axis(omega_body.0 * (0.5 * dt));
                let q_mid = QuatBodyToLocal(self.est_rot.0 * dq_half);
                let dq_full = UnitQuaternion::from_scaled_axis(omega_body.0 * dt);
                self.est_rot = QuatBodyToLocal(UnitQuaternion::new_normalize(
                    (self.est_rot.0 * dq_full).into_inner(),
                ));

                let (g_rom, _, _) = self.rom_gravity(self.est_pos_local);
                let a_local = q_mid.body_to_local(accel_body) + g_rom;
                let v_prev = self.est_vel_local;
                self.est_vel_local = v_prev + a_local.scale(dt);
                self.est_pos_local =
                    self.est_pos_local + (v_prev + self.est_vel_local).scale(0.5 * dt);
            }
        }

        let radar_sample = self.reconstruct_tds_agl_and_vel(sensors);
        if let Some((meas_agl, meas_vel)) = radar_sample {
            let gain_h = if self.tds_locked { 0.45 } else { 0.85 };
            let gain_v = if self.tds_locked { 0.55 } else { 0.90 };

            let cur_y = self.est_pos_local.y();
            let target_y = meas_agl + self.terrain_datum_offset_m;
            let new_y = cur_y + gain_h * (target_y - cur_y);
            self.est_pos_local =
                Vec3Local::new(self.est_pos_local.x(), new_y, self.est_pos_local.z());
            self.est_vel_local =
                self.est_vel_local + (meas_vel - self.est_vel_local).scale(gain_v);
            self.tds_locked = true;
            self.tds_update_count = self.tds_update_count.saturating_add(1);
        }

        if sensors.optical_valid != 0
            && sensors.optical_pos_local[0].is_finite()
            && sensors.optical_pos_local[2].is_finite()
        {
            let gain_xy = if self.trn_locked { 0.70 } else { 0.95 };
            let new_x = self.est_pos_local.x()
                + gain_xy * (sensors.optical_pos_local[0] - self.est_pos_local.x());
            let new_z = self.est_pos_local.z()
                + gain_xy * (sensors.optical_pos_local[2] - self.est_pos_local.z());
            self.est_pos_local = Vec3Local::new(new_x, self.est_pos_local.y(), new_z);
            self.trn_locked = true;
            self.trn_update_count = self.trn_update_count.saturating_add(1);
        }

        self.recompute_derived();

        if let Some((meas_agl, _)) = radar_sample {
            self.est_alt_agl_m = meas_agl;
        }
    }

    #[inline]
    pub fn set_terrain_datum_offset(&mut self, ground_y_m: f64) {
        self.terrain_datum_offset_m = ground_y_m;
    }

    #[inline]
    fn recompute_derived(&mut self) {
        let (_, alt_mola, alt_datum_sph) = self.rom_gravity(self.est_pos_local);
        self.est_alt_mola_m = alt_mola;
        let horiz_sq = self.est_pos_local.x() * self.est_pos_local.x()
            + self.est_pos_local.z() * self.est_pos_local.z();
        self.est_alt_agl_m = if horiz_sq < 5_000.0 * 5_000.0 {
            self.est_pos_local.y() - self.terrain_datum_offset_m
        } else {
            alt_datum_sph
        };

        self.est_speed_m_s = self.est_vel_local.norm();
        let (rho_rom, a_rom) = sample_rom_density_and_sound_speed(alt_mola);
        self.est_mach = self.est_speed_m_s / a_rom.max(1.0);
        self.est_dynamic_pressure_pa = 0.5 * rho_rom * self.est_speed_m_s * self.est_speed_m_s;
    }
}
