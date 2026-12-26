//!Subsistema GNC del lado planta: bus binario `#[repr(C)]` y sintetizador físico de sensores con ruido.

pub mod bus;

use core::f64::consts::TAU;

use nalgebra::{UnitQuaternion, Vector3};

pub use bus::{
    decode_rcs_triaxis_pwm, encode_rcs_triaxis_pwm, CommandBus, FlightComputer, NoopFlightComputer,
    SensorBus, StepStatus, COMMAND_BUS_BYTE_LEN, COMMAND_BUS_F64_LEN, COMMAND_BUS_MAX_ENGINES,
    COMMAND_BUS_MAX_SURFACES, COMMAND_BUS_U32_BYTE_OFFSET, COMMAND_BUS_U32_LEN,
    CONTACT_PARACHUTE_INFLATED, CONTACT_TERRAIN_TOUCHDOWN, CONTACT_TETHERS_EXTENDED,
    PYRO_CH_BALLAST_A, PYRO_CH_BALLAST_B, PYRO_CH_CUT_TETHERS, PYRO_CH_DEPLOY_PARACHUTE,
    PYRO_CH_DEPLOY_TETHERS, PYRO_CH_JETTISON_AERO, PYRO_CH_SEPARATE_STAGE, RADAR_BEAM_COS_20,
    RADAR_BEAM_DIRS_SENSOR, RADAR_BEAM_SIN_20, RCS_PULSE_NEG_X, RCS_PULSE_NEG_Y, RCS_PULSE_NEG_Z,
    RCS_PULSE_POS_X, RCS_PULSE_POS_Y, RCS_PULSE_POS_Z, SENSOR_BUS_BYTE_LEN, SENSOR_BUS_F64_LEN,
    SENSOR_BUS_MAX_TANKS, SENSOR_BUS_RADAR_BEAMS, SENSOR_BUS_U32_BYTE_OFFSET, SENSOR_BUS_U32_LEN,
};

use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};

///Máscara por defecto para habilitar un banco completo de 8 motores principales.
pub const MAIN_ENGINE_MASK_ALL: u8 = 0xFF;

///Rotación rígida de +90° alrededor de +Z entre marco BODY con nariz en +X y marco con eje vertical en +Y.
#[inline]
pub fn body_x_to_y_mount_quat() -> QuatBodyToLocal {
    QuatBodyToLocal(UnitQuaternion::from_axis_angle(
        &Vector3::z_axis(),
        core::f64::consts::FRAC_PI_2,
    ))
}

///Generador determinista SplitMix64 + Box-Muller en stack (Zero-Alloc, reproducible bit a bit).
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

///Parámetros de ruido, cadencia y envolvente de alcance de la suite de sensores de planta.
#[derive(Debug, Clone, Copy)]
pub struct SensorSuiteConfig {
    pub noise_scale: f64,
    pub radar_max_alt_agl_m: f64,
    pub radar_period_s: f64,
    pub optical_min_alt_agl_m: f64,
    pub optical_max_alt_agl_m: f64,
    pub optical_period_s: f64,
    pub optical_warmup_s: f64,
    pub require_secondary_detached_for_sensors: bool,
}

impl SensorSuiteConfig {
    pub const fn standard(noise_scale: f64) -> Self {
        Self {
            noise_scale,
            radar_max_alt_agl_m: 4_200.0,
            radar_period_s: 0.05,
            optical_min_alt_agl_m: 350.0,
            optical_max_alt_agl_m: 4_200.0,
            optical_period_s: 0.5,
            optical_warmup_s: 0.6,
            require_secondary_detached_for_sensors: true,
        }
    }
}

///Entrada física del lado planta para muestrear el paquete `SensorBus` sin exponer estado verdadero al FSW.
#[derive(Debug, Clone, Copy)]
pub struct PlantSensorInput {
    pub sim_time_s: f64,
    pub dt_s: f64,
    pub true_pos_local: Vec3Local,
    pub true_vel_local: Vec3Local,
    pub true_non_grav_accel_body: Vec3Body,
    pub true_omega_body: Vec3Body,
    pub sensor_frame_rot: QuatBodyToLocal,
    pub true_alt_agl_m: f64,
    pub ambient_pressure_pa: f64,
    pub tank_fuel_kg: [f64; SENSOR_BUS_MAX_TANKS],
    pub tank_pressure_pa: [f64; SENSOR_BUS_MAX_TANKS],
    pub secondary_aero_detached: bool,
    pub pyro_fired_mask: u32,
    pub contact_sensor_mask: u32,
}

///Sintetizador de sensores del lado planta (IMU, 6 haces radar Doppler, visión óptica, barómetro y tanques).
#[derive(Debug, Clone)]
pub struct SensorSynthesizer {
    rng: GncRng,
    pub config: SensorSuiteConfig,
    acc_bias_body: Vec3Body,
    gyro_bias_body: Vec3Body,
    radar_accum_s: f64,
    optical_accum_s: f64,
    optical_warmup_s: f64,
}

impl SensorSynthesizer {
    pub fn new(sensor_seed: u64, config: SensorSuiteConfig) -> Self {
        let mut rng = GncRng::new(sensor_seed);
        let ns = config.noise_scale.max(0.0);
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
            config: SensorSuiteConfig {
                noise_scale: ns,
                ..config
            },
            acc_bias_body,
            gyro_bias_body,
            radar_accum_s: 0.0,
            optical_accum_s: 0.0,
            optical_warmup_s: 0.0,
        }
    }

    ///Escribe un paquete `SensorBus` en `out` aplicando sesgos, ruido y cadencia física de sensores.
    pub fn sample_into(&mut self, input: &PlantSensorInput, out: &mut SensorBus) {
        let dt = input.dt_s.max(0.0);
        let ns = self.config.noise_scale;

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

        let imu_accel = input.true_non_grav_accel_body + self.acc_bias_body + acc_noise;
        let imu_omega = input.true_omega_body + self.gyro_bias_body + gyro_noise;

        let sensor_view_clear =
            !self.config.require_secondary_detached_for_sensors || input.secondary_aero_detached;

        let radar_in_range =
            sensor_view_clear && input.true_alt_agl_m < self.config.radar_max_alt_agl_m;
        let mut radar_valid_mask = 0u32;
        let mut radar_beams_range = [0.0_f64; SENSOR_BUS_RADAR_BEAMS];
        let mut radar_beams_vel = [0.0_f64; SENSOR_BUS_RADAR_BEAMS];

        if radar_in_range {
            self.radar_accum_s += dt;
            let period = self.config.radar_period_s.max(1e-4);
            if self.radar_accum_s >= period - 1e-12 {
                self.radar_accum_s = (self.radar_accum_s - period).max(0.0);
                let alt_safe = input.true_alt_agl_m.max(0.0);
                let max_slant = self.config.radar_max_alt_agl_m * 1.8;

                for i in 0..SENSOR_BUS_RADAR_BEAMS {
                    let u_s = RADAR_BEAM_DIRS_SENSOR[i];
                    let d_local = input
                        .sensor_frame_rot
                        .body_to_local(Vec3Body::new(u_s[0], u_s[1], u_s[2]));
                    let neg_dy = -d_local.y();
                    if neg_dy > 0.15 {
                        let slant_true = alt_safe / neg_dy;
                        if slant_true <= max_slant {
                            let r_noise = (self.rng.next_gaussian() * 0.35 * ns).clamp(-2.5, 2.5);
                            let v_noise = (self.rng.next_gaussian() * 0.025 * ns).clamp(-0.20, 0.20);
                            radar_beams_range[i] = (slant_true + r_noise).max(0.0);
                            radar_beams_vel[i] = input.true_vel_local.dot(d_local) + v_noise;
                            radar_valid_mask |= 1u32 << i;
                        }
                    }
                }
            }
        } else {
            self.radar_accum_s = 0.0;
        }

        let optical_in_range = sensor_view_clear
            && input.true_alt_agl_m < self.config.optical_max_alt_agl_m
            && input.true_alt_agl_m > self.config.optical_min_alt_agl_m;
        let mut optical_valid = 0u32;
        let mut optical_pos_local = [0.0_f64; 3];

        if optical_in_range {
            self.optical_warmup_s += dt;
            self.optical_accum_s += dt;
            let period = self.config.optical_period_s.max(1e-4);
            if self.optical_warmup_s >= self.config.optical_warmup_s
                && self.optical_accum_s >= period - 1e-12
            {
                self.optical_accum_s = (self.optical_accum_s - period).max(0.0);
                optical_valid = 1;
                let ex = (self.rng.next_gaussian() * 6.0 * ns).clamp(-22.0, 22.0);
                let ey = (self.rng.next_gaussian() * 2.5 * ns).clamp(-10.0, 10.0);
                let ez = (self.rng.next_gaussian() * 6.0 * ns).clamp(-22.0, 22.0);
                optical_pos_local = [
                    input.true_pos_local.x() + ex,
                    input.true_pos_local.y() + ey,
                    input.true_pos_local.z() + ez,
                ];
            }
        } else {
            self.optical_accum_s = 0.0;
        }

        let baro_noise = if input.ambient_pressure_pa > 0.0 {
            (self.rng.next_gaussian() * 0.5 * ns).clamp(-3.0, 3.0)
        } else {
            0.0
        };

        *out = SensorBus {
            sim_time: input.sim_time_s,
            imu_accel_body: [imu_accel.x(), imu_accel.y(), imu_accel.z()],
            imu_gyro_body: [imu_omega.x(), imu_omega.y(), imu_omega.z()],
            radar_beams_range,
            radar_beams_vel,
            optical_pos_local,
            baro_pressure: (input.ambient_pressure_pa + baro_noise).max(0.0),
            tank_fuel_kg: input.tank_fuel_kg,
            tank_pressure_pa: input.tank_pressure_pa,
            radar_valid_mask,
            optical_valid,
            pyro_fired_mask: input.pyro_fired_mask,
            contact_sensor_mask: input.contact_sensor_mask,
        };
    }

    ///Produce un paquete `SensorBus` por valor.
    #[inline]
    pub fn sample(&mut self, input: &PlantSensorInput) -> SensorBus {
        let mut bus = SensorBus::zeroed();
        self.sample_into(input, &mut bus);
        bus
    }
}
