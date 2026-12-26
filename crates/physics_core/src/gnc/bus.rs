//!Contrato binario congelado GNC (`#[repr(C)] SensorBus` <-> `CommandBus`) y estado de paso `StepStatus`.

pub const SENSOR_BUS_RADAR_BEAMS: usize = 6;
pub const SENSOR_BUS_MAX_TANKS: usize = 8;
pub const COMMAND_BUS_MAX_ENGINES: usize = 16;
pub const COMMAND_BUS_MAX_SURFACES: usize = 8;

//Tamaños y desplazamientos exactos en bytes/elementos para vistas Zero-Copy en WASM/TypeScript
pub const SENSOR_BUS_BYTE_LEN: usize = 328;
pub const SENSOR_BUS_F64_LEN: usize = 39;
pub const SENSOR_BUS_U32_BYTE_OFFSET: usize = 312;
pub const SENSOR_BUS_U32_LEN: usize = 4;

pub const COMMAND_BUS_BYTE_LEN: usize = 456;
pub const COMMAND_BUS_F64_LEN: usize = 56;
pub const COMMAND_BUS_U32_BYTE_OFFSET: usize = 448;
pub const COMMAND_BUS_U32_LEN: usize = 2;

//Índices escalares en la vista Float64Array de SensorBus (39 f64)
pub const SB_F64_SIM_TIME: usize = 0;
pub const SB_F64_IMU_ACCEL_X: usize = 1;
pub const SB_F64_IMU_ACCEL_Y: usize = 2;
pub const SB_F64_IMU_ACCEL_Z: usize = 3;
pub const SB_F64_IMU_GYRO_X: usize = 4;
pub const SB_F64_IMU_GYRO_Y: usize = 5;
pub const SB_F64_IMU_GYRO_Z: usize = 6;
pub const SB_F64_RADAR_RANGE_0: usize = 7;
pub const SB_F64_RADAR_VEL_0: usize = 13;
pub const SB_F64_OPTICAL_POS_X: usize = 19;
pub const SB_F64_OPTICAL_POS_Y: usize = 20;
pub const SB_F64_OPTICAL_POS_Z: usize = 21;
pub const SB_F64_BARO_PRESSURE: usize = 22;
pub const SB_F64_TANK_FUEL_0: usize = 23;
pub const SB_F64_TANK_PRESSURE_0: usize = 31;

//Índices escalares en la vista Uint32Array de SensorBus (4 u32 a partir del byte 312)
pub const SB_U32_RADAR_VALID_MASK: usize = 0;
pub const SB_U32_OPTICAL_VALID: usize = 1;
pub const SB_U32_PYRO_FIRED_MASK: usize = 2;
pub const SB_U32_CONTACT_SENSOR_MASK: usize = 3;

//Índices escalares en la vista Float64Array de CommandBus (56 f64)
pub const CB_F64_ENGINE_THROTTLE_0: usize = 0;
pub const CB_F64_ENGINE_GIMBAL_0: usize = 16;
pub const CB_F64_AERO_SURFACE_0: usize = 48;

//Índices escalares en la vista Uint32Array de CommandBus (2 u32 a partir del byte 448)
pub const CB_U32_RCS_PULSE_MASK: usize = 0;
pub const CB_U32_PYRO_COMMAND_MASK: usize = 1;

//Canales discretos genéricos de secuencia pirotécnica (pyro_command_mask y pyro_fired_mask)
pub const PYRO_CH_BALLAST_A: u32 = 1 << 0;
pub const PYRO_CH_BALLAST_B: u32 = 1 << 1;
pub const PYRO_CH_DEPLOY_PARACHUTE: u32 = 1 << 2;
pub const PYRO_CH_JETTISON_AERO: u32 = 1 << 3;
pub const PYRO_CH_SEPARATE_STAGE: u32 = 1 << 4;
pub const PYRO_CH_DEPLOY_TETHERS: u32 = 1 << 5;
pub const PYRO_CH_CUT_TETHERS: u32 = 1 << 6;

//Bits genéricos de micro-interruptores y contacto físico (contact_sensor_mask)
pub const CONTACT_PARACHUTE_INFLATED: u32 = 1 << 0;
pub const CONTACT_TETHERS_EXTENDED: u32 = 1 << 1;
pub const CONTACT_TERRAIN_TOUCHDOWN: u32 = 1 << 2;

//Bits discretos de disparo RCS por semieje en marco BODY (+X, -X, +Y, -Y, +Z, -Z)
pub const RCS_PULSE_POS_X: u32 = 1 << 0;
pub const RCS_PULSE_NEG_X: u32 = 1 << 1;
pub const RCS_PULSE_POS_Y: u32 = 1 << 2;
pub const RCS_PULSE_NEG_Y: u32 = 1 << 3;
pub const RCS_PULSE_POS_Z: u32 = 1 << 4;
pub const RCS_PULSE_NEG_Z: u32 = 1 << 5;

//Geometría canónica de 6 haces Doppler en marco del sensor (-Y = nadir, cant = 20° / 25°)
pub const RADAR_BEAM_SIN_20: f64 = 0.342_020_143_325_668_7;
pub const RADAR_BEAM_COS_20: f64 = 0.939_692_620_785_908_4;
pub const RADAR_BEAM_DIRS_SENSOR: [[f64; 3]; SENSOR_BUS_RADAR_BEAMS] = [
    [0.0, -1.0, 0.0],
    [RADAR_BEAM_SIN_20, -RADAR_BEAM_COS_20, 0.0],
    [-RADAR_BEAM_SIN_20, -RADAR_BEAM_COS_20, 0.0],
    [0.0, -RADAR_BEAM_COS_20, RADAR_BEAM_SIN_20],
    [0.0, -RADAR_BEAM_COS_20, -RADAR_BEAM_SIN_20],
    [0.298_836_238_730_119_8, -0.906_307_787_036_649_9, 0.298_836_238_730_119_8],
];

///Paquete binario de sensores físicos medibles alineado a 8 bytes (`328 B`).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorBus {
    pub sim_time: f64,
    pub imu_accel_body: [f64; 3],
    pub imu_gyro_body: [f64; 3],
    pub radar_beams_range: [f64; 6],
    pub radar_beams_vel: [f64; 6],
    pub optical_pos_local: [f64; 3],
    pub baro_pressure: f64,
    pub tank_fuel_kg: [f64; 8],
    pub tank_pressure_pa: [f64; 8],
    pub radar_valid_mask: u32,
    pub optical_valid: u32,
    pub pyro_fired_mask: u32,
    pub contact_sensor_mask: u32,
}

impl SensorBus {
    ///Devuelve un paquete de sensores inicializado en cero.
    #[inline]
    pub const fn zeroed() -> Self {
        Self {
            sim_time: 0.0,
            imu_accel_body: [0.0; 3],
            imu_gyro_body: [0.0; 3],
            radar_beams_range: [0.0; SENSOR_BUS_RADAR_BEAMS],
            radar_beams_vel: [0.0; SENSOR_BUS_RADAR_BEAMS],
            optical_pos_local: [0.0; 3],
            baro_pressure: 0.0,
            tank_fuel_kg: [0.0; SENSOR_BUS_MAX_TANKS],
            tank_pressure_pa: [0.0; SENSOR_BUS_MAX_TANKS],
            radar_valid_mask: 0,
            optical_valid: 0,
            pyro_fired_mask: 0,
            contact_sensor_mask: 0,
        }
    }

    ///Suma la masa remanente de propelente reportada en los 8 canales de tanque.
    #[inline]
    pub fn total_tank_fuel_kg(&self) -> f64 {
        let mut sum = 0.0;
        let mut i = 0;
        while i < SENSOR_BUS_MAX_TANKS {
            let m = self.tank_fuel_kg[i];
            if m.is_finite() && m > 0.0 {
                sum += m;
            }
            i += 1;
        }
        sum
    }
}

impl Default for SensorBus {
    #[inline]
    fn default() -> Self {
        Self::zeroed()
    }
}

///Paquete binario de comandos de actuadores emitidos por una computadora de vuelo (`456 B`).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CommandBus {
    pub engine_throttle: [f64; 16],
    pub engine_gimbal_rad: [[f64; 2]; 16],
    pub aero_surface_rad: [f64; 8],
    pub rcs_pulse_mask: u32,
    pub pyro_command_mask: u32,
}

impl CommandBus {
    ///Devuelve un paquete de comandos en reposo con todos los actuadores apagados.
    #[inline]
    pub const fn idle() -> Self {
        Self {
            engine_throttle: [0.0; COMMAND_BUS_MAX_ENGINES],
            engine_gimbal_rad: [[0.0; 2]; COMMAND_BUS_MAX_ENGINES],
            aero_surface_rad: [0.0; COMMAND_BUS_MAX_SURFACES],
            rcs_pulse_mask: 0,
            pyro_command_mask: 0,
        }
    }
}

impl Default for CommandBus {
    #[inline]
    fn default() -> Self {
        Self::idle()
    }
}

///Estado de retorno del bucle de simulación física acoplado a FSW integrado o externo.
#[repr(u32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StepStatus {
    CompletedFrame = 0,
    NeedsFswTick = 1,
}

impl StepStatus {
    #[inline]
    pub const fn as_u32(self) -> u32 {
        self as u32
    }
}

///Interfaz monomórfica obligatoria para cualquier computadora de vuelo conectada a la planta.
pub trait FlightComputer {
    fn step_fsw(&mut self, sensors: &SensorBus, cmd: &mut CommandBus);
}

///Computadora nula para simulaciones puramente físicas sin lazo de control externo.
#[derive(Debug, Clone, Copy, Default)]
pub struct NoopFlightComputer;

impl FlightComputer for NoopFlightComputer {
    #[inline(always)]
    fn step_fsw(&mut self, _sensors: &SensorBus, _cmd: &mut CommandBus) {}
}

///Codifica un comando normalizado de torque RCS `[-1.0, 1.0]^3` en la máscara PWM de 32 bits.
#[inline]
pub fn encode_rcs_triaxis_pwm(norm_x: f64, norm_y: f64, norm_z: f64) -> u32 {
    let mut mask = 0u32;

    if norm_x.is_finite() {
        let cx = norm_x.clamp(-1.0, 1.0);
        let qx = (cx.abs() * 255.0).round() as u32;
        if qx > 0 {
            mask |= if cx >= 0.0 { RCS_PULSE_POS_X } else { RCS_PULSE_NEG_X };
            mask |= (qx.min(255)) << 8;
        }
    }
    if norm_y.is_finite() {
        let cy = norm_y.clamp(-1.0, 1.0);
        let qy = (cy.abs() * 255.0).round() as u32;
        if qy > 0 {
            mask |= if cy >= 0.0 { RCS_PULSE_POS_Y } else { RCS_PULSE_NEG_Y };
            mask |= (qy.min(255)) << 16;
        }
    }
    if norm_z.is_finite() {
        let cz = norm_z.clamp(-1.0, 1.0);
        let qz = (cz.abs() * 255.0).round() as u32;
        if qz > 0 {
            mask |= if cz >= 0.0 { RCS_PULSE_POS_Z } else { RCS_PULSE_NEG_Z };
            mask |= (qz.min(255)) << 24;
        }
    }

    mask
}

///Decodifica `rcs_pulse_mask` a razones de trabajo con signo `[-1.0, 1.0]^3` (soporta bits discretos y PWM).
#[inline]
pub fn decode_rcs_triaxis_pwm(mask: u32) -> [f64; 3] {
    if mask == 0 {
        return [0.0, 0.0, 0.0];
    }
    let has_pwm_bytes = (mask & 0xFFFF_FF00) != 0;
    let inv_255 = 1.0 / 255.0;

    let dx = if has_pwm_bytes {
        ((mask >> 8) & 0xFF) as f64 * inv_255
    } else {
        1.0
    };
    let dy = if has_pwm_bytes {
        ((mask >> 16) & 0xFF) as f64 * inv_255
    } else {
        1.0
    };
    let dz = if has_pwm_bytes {
        ((mask >> 24) & 0xFF) as f64 * inv_255
    } else {
        1.0
    };

    let sx = ((mask & RCS_PULSE_POS_X != 0) as i32 - (mask & RCS_PULSE_NEG_X != 0) as i32) as f64;
    let sy = ((mask & RCS_PULSE_POS_Y != 0) as i32 - (mask & RCS_PULSE_NEG_Y != 0) as i32) as f64;
    let sz = ((mask & RCS_PULSE_POS_Z != 0) as i32 - (mask & RCS_PULSE_NEG_Z != 0) as i32) as f64;

    [sx * dx, sy * dy, sz * dz]
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::{align_of, offset_of, size_of};

    #[test]
    fn sensor_bus_repr_c_size_align_and_offsets_are_frozen() {
        assert_eq!(size_of::<SensorBus>(), SENSOR_BUS_BYTE_LEN);
        assert_eq!(size_of::<SensorBus>(), 328);
        assert_eq!(align_of::<SensorBus>(), 8);

        assert_eq!(offset_of!(SensorBus, sim_time), 0);
        assert_eq!(offset_of!(SensorBus, imu_accel_body), 8);
        assert_eq!(offset_of!(SensorBus, imu_gyro_body), 32);
        assert_eq!(offset_of!(SensorBus, radar_beams_range), 56);
        assert_eq!(offset_of!(SensorBus, radar_beams_vel), 104);
        assert_eq!(offset_of!(SensorBus, optical_pos_local), 152);
        assert_eq!(offset_of!(SensorBus, baro_pressure), 176);
        assert_eq!(offset_of!(SensorBus, tank_fuel_kg), 184);
        assert_eq!(offset_of!(SensorBus, tank_pressure_pa), 248);
        assert_eq!(offset_of!(SensorBus, radar_valid_mask), 312);
        assert_eq!(offset_of!(SensorBus, optical_valid), 316);
        assert_eq!(offset_of!(SensorBus, pyro_fired_mask), 320);
        assert_eq!(offset_of!(SensorBus, contact_sensor_mask), 324);
    }

    #[test]
    fn command_bus_repr_c_size_align_and_offsets_are_frozen() {
        assert_eq!(size_of::<CommandBus>(), COMMAND_BUS_BYTE_LEN);
        assert_eq!(size_of::<CommandBus>(), 456);
        assert_eq!(align_of::<CommandBus>(), 8);

        assert_eq!(offset_of!(CommandBus, engine_throttle), 0);
        assert_eq!(offset_of!(CommandBus, engine_gimbal_rad), 128);
        assert_eq!(offset_of!(CommandBus, aero_surface_rad), 384);
        assert_eq!(offset_of!(CommandBus, rcs_pulse_mask), 448);
        assert_eq!(offset_of!(CommandBus, pyro_command_mask), 452);
    }

    #[test]
    fn step_status_repr_u32_discriminants_and_size_are_frozen() {
        assert_eq!(size_of::<StepStatus>(), 4);
        assert_eq!(align_of::<StepStatus>(), 4);
        assert_eq!(StepStatus::CompletedFrame as u32, 0);
        assert_eq!(StepStatus::NeedsFswTick as u32, 1);
    }

    #[test]
    fn rcs_pulse_mask_supports_discrete_bits_and_pwm_duty() {
        let discrete = decode_rcs_triaxis_pwm(RCS_PULSE_POS_X | RCS_PULSE_NEG_Z);
        assert!((discrete[0] - 1.0).abs() < 1e-12);
        assert_eq!(discrete[1], 0.0);
        assert!((discrete[2] + 1.0).abs() < 1e-12);

        let mask = encode_rcs_triaxis_pwm(-0.5, 0.25, -1.0);
        let pwm = decode_rcs_triaxis_pwm(mask);
        assert!((pwm[0] + 0.5).abs() < 0.005);
        assert!((pwm[1] - 0.25).abs() < 0.005);
        assert!((pwm[2] + 1.0).abs() < 1e-12);
    }
}
