//Navegación inercial strapdown (IMU 200 Hz), radar Doppler (TDS 20 Hz) y correlación óptica (TRN LVS).

use core::f64::consts::TAU;

use nalgebra::{UnitQuaternion, Vector3};

use crate::atmosphere::sample_atmosphere_mola;
use crate::config::{
    JEZERO_LANDING_RADIUS_M, MARS2020_DIAMETER_M, MARS_MU, MARS_RADIUS_MEAN_M,
};
use crate::gnc::SensorBus;
use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};

//Rotación rígida fija (+90° en +Z) entre el marco BODY de la cápsula (+X=nariz) y el del Skycrane (+Y=arriba)
#[inline]
pub fn capsule_to_skycrane_body_quat() -> QuatBodyToLocal {
    QuatBodyToLocal(UnitQuaternion::from_axis_angle(
        &Vector3::z_axis(),
        core::f64::consts::FRAC_PI_2,
    ))
}

//Generador determinista SplitMix64 + Box-Muller en stack (Zero-Alloc, bit-a-bit reproducible)
#[derive(Debug, Clone, Copy)]
pub struct GncRng {
    state: u64,
    spare: f64,
    has_spare: bool,
}

impl GncRng {
    #[inline]
    pub const fn new(seed: u64) -> Self {
        let s = if seed == 0 {
            0x9E37_79B9_7F4A_7C15
        } else {
            seed
        };
        Self {
            state: s,
            spare: 0.0,
            has_spare: false,
        }
    }

    #[inline]
    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    #[inline]
    pub fn next_uniform01(&mut self) -> f64 {
        let bits = self.next_u64() >> 11;
        (bits as f64) * (1.0 / ((1u64 << 53) as f64))
    }

    #[inline]
    pub fn next_gaussian(&mut self) -> f64 {
        if self.has_spare {
            self.has_spare = false;
            return self.spare;
        }
        let u1 = self.next_uniform01().max(1e-12);
        let u2 = self.next_uniform01();
        let mag = (-2.0 * u1.ln()).sqrt();
        let (s, c) = (TAU * u2).sin_cos();
        self.spare = mag * s;
        self.has_spare = true;
        mag * c
    }
}

//Sintetizador de sensores del lado planta (genera paquetes IMU, radar TDS y LVS con ruido y sesgo)
#[derive(Debug, Clone)]
pub struct SensorSynthesizer {
    rng: GncRng,
    pub noise_scale: f64,
    acc_bias_body: Vec3Body,
    gyro_bias_body: Vec3Body,
    tds_accum_s: f64,
    lvs_accum_s: f64,
    lvs_warmup_s: f64,
}

impl SensorSynthesizer {
    pub fn new(seed: u64, noise_scale: f64) -> Self {
        let mut rng = GncRng::new(seed ^ 0x5E45_0202_2020_u64);
        let ns = noise_scale.max(0.0);
        let acc_bias_body = Vec3Body::new(
            rng.next_gaussian() * 6e-4 * ns,
            rng.next_gaussian() * 6e-4 * ns,
            rng.next_gaussian() * 6e-4 * ns,
        );
        let gyro_bias_body = Vec3Body::new(
            rng.next_gaussian() * 1.2e-5 * ns,
            rng.next_gaussian() * 1.2e-5 * ns,
            rng.next_gaussian() * 1.2e-5 * ns,
        );
        Self {
            rng,
            noise_scale: ns,
            acc_bias_body,
            gyro_bias_body,
            tds_accum_s: 0.0,
            lvs_accum_s: 0.0,
            lvs_warmup_s: 0.0,
        }
    }

    //Produce un paquete SensorBus sin filtrar estado verdadero directamente al algoritmo GNC
    #[allow(clippy::too_many_arguments)]
    pub fn sample(
        &mut self,
        dt_s: f64,
        true_pos_local: Vec3Local,
        true_vel_local: Vec3Local,
        true_non_grav_accel_body: Vec3Body,
        true_omega_body: Vec3Body,
        true_alt_agl_m: f64,
        heatshield_separated: bool,
        parachute_mortar_fired: bool,
        parachute_inflated: bool,
        backshell_separated: bool,
        bridles_fully_deployed: bool,
        mle_actual_throttle: [f64; 8],
        mle_commanded_throttle: [f64; 8],
        mle_max_avail_thrust_n: f64,
        propellant_kg: f64,
    ) -> SensorBus {
        let dt = dt_s.max(0.0);
        let ns = self.noise_scale;

        //Ruido blanco de acelerómetro y giróscopo tipo Honeywell MIMU
        let acc_noise = Vec3Body::new(
            self.rng.next_gaussian() * 3.5e-3 * ns,
            self.rng.next_gaussian() * 3.5e-3 * ns,
            self.rng.next_gaussian() * 3.5e-3 * ns,
        );
        let gyro_noise = Vec3Body::new(
            self.rng.next_gaussian() * 6e-5 * ns,
            self.rng.next_gaussian() * 6e-5 * ns,
            self.rng.next_gaussian() * 6e-5 * ns,
        );

        let imu_accel_body = true_non_grav_accel_body + self.acc_bias_body + acc_noise;
        let imu_omega_body = true_omega_body + self.gyro_bias_body + gyro_noise;

        //Radar TDS a 20 Hz únicamente con escudo eyectado y altitud real < 4,200 m AGL
        let radar_in_range = heatshield_separated && true_alt_agl_m < 4_200.0;
        let mut tds_radar_valid = false;
        let mut tds_altitude_agl_m = 0.0;
        let mut tds_vel_local = Vec3Local::zero();

        if radar_in_range {
            self.tds_accum_s += dt;
            if self.tds_accum_s >= 0.05 - 1e-12 {
                self.tds_accum_s = (self.tds_accum_s - 0.05).max(0.0);
                tds_radar_valid = true;
                let h_noise = (self.rng.next_gaussian() * 0.45 * ns).clamp(-2.5, 2.5);
                tds_altitude_agl_m = (true_alt_agl_m + h_noise).max(0.0);
                tds_vel_local = Vec3Local::new(
                    true_vel_local.x() + (self.rng.next_gaussian() * 0.04 * ns).clamp(-0.25, 0.25),
                    true_vel_local.y() + (self.rng.next_gaussian() * 0.04 * ns).clamp(-0.25, 0.25),
                    true_vel_local.z() + (self.rng.next_gaussian() * 0.04 * ns).clamp(-0.25, 0.25),
                );
            }
        } else {
            self.tds_accum_s = 0.0;
        }

        //Cámara LVS (TRN) a 2 Hz con escudo eyectado, 400 m < h < 4,200 m y error correlacionado < 40 m
        let lvs_in_range = heatshield_separated && true_alt_agl_m < 4_200.0 && true_alt_agl_m > 350.0;
        let mut lvs_trn_valid = false;
        let mut lvs_horiz_pos_local = [0.0_f64; 2];

        if lvs_in_range {
            self.lvs_warmup_s += dt;
            self.lvs_accum_s += dt;
            if self.lvs_warmup_s >= 0.6 && self.lvs_accum_s >= 0.5 - 1e-12 {
                self.lvs_accum_s = (self.lvs_accum_s - 0.5).max(0.0);
                lvs_trn_valid = true;
                let ex = (self.rng.next_gaussian() * 6.0 * ns).clamp(-22.0, 22.0);
                let ez = (self.rng.next_gaussian() * 6.0 * ns).clamp(-22.0, 22.0);
                lvs_horiz_pos_local = [true_pos_local.x() + ex, true_pos_local.z() + ez];
            }
        } else {
            self.lvs_accum_s = 0.0;
        }

        SensorBus {
            dt_s: dt,
            imu_accel_body,
            imu_omega_body,
            imu_valid: true,
            tds_radar_valid,
            tds_altitude_agl_m,
            tds_vel_local,
            lvs_trn_valid,
            lvs_horiz_pos_local,
            heatshield_separated_switch: heatshield_separated,
            parachute_mortar_fired,
            parachute_inflated_flag: parachute_inflated,
            backshell_separated_switch: backshell_separated,
            bridles_fully_deployed,
            mle_actual_throttle,
            mle_commanded_throttle,
            mle_max_avail_thrust_n,
            propellant_est_kg: propellant_kg.max(0.0),
        }
    }
}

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
            MARS_MU,
            JEZERO_LANDING_RADIUS_M,
            MARS_RADIUS_MEAN_M,
        )
    }

    //Marca que la navegación ya arranca en el marco del Skycrane (+Y=arriba) para escenarios terminales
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

    //Propaga IMU a alta frecuencia y fusiona actualizaciones de radar TDS (20 Hz) y cámara LVS (TRN)
    pub fn update(&mut self, sensors: &SensorBus) {
        let dt = sensors.dt_s.max(0.0);

        //Alineación fija de la IMU del Rover/Skycrane al separarse del backshell (+90° en +Z_body)
        if sensors.backshell_separated_switch && !self.switched_to_skycrane_frame {
            let q_mount = capsule_to_skycrane_body_quat();
            self.est_rot = QuatBodyToLocal(self.est_rot.0 * q_mount.0);
            self.switched_to_skycrane_frame = true;
        }

        if sensors.imu_valid {
            self.est_omega_body = sensors.imu_omega_body;
            let a_mag = sensors.imu_accel_body.norm();
            self.sensed_accel_m_s2 = a_mag;
            let alpha_lp = (dt / 0.08).clamp(0.0, 1.0);
            self.sensed_accel_filtered_m_s2 += alpha_lp * (a_mag - self.sensed_accel_filtered_m_s2);

            if dt > 0.0 {
                //Propagación strapdown con cuaternión de punto medio
                let dq_half = UnitQuaternion::from_scaled_axis(sensors.imu_omega_body.0 * (0.5 * dt));
                let q_mid = QuatBodyToLocal(self.est_rot.0 * dq_half);
                let dq_full = UnitQuaternion::from_scaled_axis(sensors.imu_omega_body.0 * dt);
                self.est_rot = QuatBodyToLocal(UnitQuaternion::new_normalize(
                    (self.est_rot.0 * dq_full).into_inner(),
                ));

                let (g_rom, _, _) = self.rom_gravity(self.est_pos_local);
                let a_local = q_mid.body_to_local(sensors.imu_accel_body) + g_rom;
                let v_prev = self.est_vel_local;
                self.est_vel_local = v_prev + a_local.scale(dt);
                self.est_pos_local = self.est_pos_local + (v_prev + self.est_vel_local).scale(0.5 * dt);
            }
        }

        //Fusión de radar Doppler TDS (20 Hz): corrige deriva vertical y velocidad 3D
        if sensors.tds_radar_valid {
            let gain_h = if self.tds_locked { 0.45 } else { 0.85 };
            let gain_v = if self.tds_locked { 0.55 } else { 0.90 };

            let cur_y = self.est_pos_local.y();
            let target_y = sensors.tds_altitude_agl_m + self.terrain_datum_offset_m;
            let new_y = cur_y + gain_h * (target_y - cur_y);
            self.est_pos_local = Vec3Local::new(self.est_pos_local.x(), new_y, self.est_pos_local.z());
            self.est_vel_local =
                self.est_vel_local + (sensors.tds_vel_local - self.est_vel_local).scale(gain_v);
            self.tds_locked = true;
            self.tds_update_count = self.tds_update_count.saturating_add(1);
        }

        //Fusión óptica TRN (LVS): elimina deriva horizontal inercial (~1-2 km -> < 40 m)
        if sensors.lvs_trn_valid {
            let gain_xy = if self.trn_locked { 0.70 } else { 0.95 };
            let new_x = self.est_pos_local.x()
                + gain_xy * (sensors.lvs_horiz_pos_local[0] - self.est_pos_local.x());
            let new_z = self.est_pos_local.z()
                + gain_xy * (sensors.lvs_horiz_pos_local[1] - self.est_pos_local.z());
            self.est_pos_local = Vec3Local::new(new_x, self.est_pos_local.y(), new_z);
            self.trn_locked = true;
            self.trn_update_count = self.trn_update_count.saturating_add(1);
        }

        self.recompute_derived();

        //Si el radar está bloqueado, utiliza la lectura AGL directa filtrada sobre el suelo real
        if sensors.tds_radar_valid {
            self.est_alt_agl_m = sensors.tds_altitude_agl_m;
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
        //Cerca del cráter Jezero (< 5 km) usa altura sobre el plano del DEM; lejos usa radio esférico
        let horiz_sq = self.est_pos_local.x() * self.est_pos_local.x()
            + self.est_pos_local.z() * self.est_pos_local.z();
        self.est_alt_agl_m = if horiz_sq < 5_000.0 * 5_000.0 {
            self.est_pos_local.y() - self.terrain_datum_offset_m
        } else {
            alt_datum_sph
        };

        self.est_speed_m_s = self.est_vel_local.norm();
        let rom_atmo = sample_atmosphere_mola(alt_mola, MARS2020_DIAMETER_M);
        self.est_mach = self.est_speed_m_s / rom_atmo.speed_of_sound_m_s.max(1.0);
        self.est_dynamic_pressure_pa =
            0.5 * rom_atmo.density_kg_m3 * self.est_speed_m_s * self.est_speed_m_s;
    }
}
