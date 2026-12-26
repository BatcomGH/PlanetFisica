//!Computadoras de vuelo compiladas (FSW) con aislamiento ciego estricto sobre `#[repr(C)] SensorBus` y `CommandBus`.

pub mod frames;
pub mod mars2020;

pub use frames::{body_x_to_y_mount_quat, QuatBodyToLocal, Vec3Body, Vec3Local};
pub use mars2020::{
    compute_mars2020_ei_initial_state, CommandBus, EdlState, FlightComputer, FswRom, GncTelemetry,
    Mars2020Fsw, Mars2020Gnc, SensorBus, GNC_FSW_DT_S, MARS2020_EI_FPA_DEG,
    MARS2020_EI_GROUND_RANGE_M, MARS2020_EI_INERTIAL_SPEED_M_S, MARS2020_EI_INITIAL_SPIN_RAD_S,
    MARS2020_EI_RADIUS_M,
};
