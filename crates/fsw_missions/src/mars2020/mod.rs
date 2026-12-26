//Computadora de vuelo autónoma Mars 2020 (FSW): máquina de 11 estados a 64 Hz con aislamiento ciego estricto.

pub mod entry_guidance;
pub mod navigation;
pub mod powered_descent;
pub mod rom_atmo;
pub mod trn;

pub use physics_core::gnc::bus::{CommandBus, FlightComputer, SensorBus};

use physics_core::gnc::bus::{
    encode_rcs_triaxis_pwm, CONTACT_PARACHUTE_INFLATED, CONTACT_TETHERS_EXTENDED,
    PYRO_CH_BALLAST_A, PYRO_CH_BALLAST_B, PYRO_CH_CUT_TETHERS, PYRO_CH_DEPLOY_PARACHUTE,
    PYRO_CH_DEPLOY_TETHERS, PYRO_CH_JETTISON_AERO, PYRO_CH_SEPARATE_STAGE,
};

use crate::frames::{body_x_to_y_mount_quat, QuatBodyToLocal, Vec3Body, Vec3Local};
use crate::mars2020::entry_guidance::{should_trigger_parachute, EntryGuidanceController};
use crate::mars2020::navigation::NavigationFilter;
use crate::mars2020::powered_descent::{
    PoweredDescentController, CONST_VEL_TRANSITION_AGL_M, MLE_MASK_ALL_8, MLE_MASK_CONST_VEL_4,
    PDG_GATE_ALT_AGL_M, ROVER_NOMINAL_MASS_KG,
};
use crate::mars2020::rom_atmo::{
    estimate_mr80b_max_avail_thrust_n, BACKSHELL_RCS_MAX_PITCH_YAW_TORQUE_ROM_N_M,
    BACKSHELL_RCS_MAX_ROLL_TORQUE_ROM_N_M, HEATSHIELD_MASS_ROM_KG, JEZERO_LAT_ROM_DEG,
    JEZERO_RADIUS_ROM_M, MARS2020_ENTRY_MASS_ROM_KG, MARS_OMEGA_ROM_RAD_S, MR80B_ENGINE_COUNT_ROM,
    SKYCRANE_DRY_MASS_ROM_KG, STANDARD_G0_ROM_M_S2,
};
use crate::mars2020::trn::{TrnHazardMap, TrnSelection};

pub use crate::frames::body_x_to_y_mount_quat as fsw_body_x_to_y_mount_quat;

//Condiciones iniciales exactas de la Interfaz de Entrada Mars 2020
pub const MARS2020_EI_RADIUS_M: f64 = 3_522_200.0;
pub const MARS2020_EI_INERTIAL_SPEED_M_S: f64 = 5_333.6;
pub const MARS2020_EI_FPA_DEG: f64 = -15.5;
pub const MARS2020_EI_GROUND_RANGE_M: f64 = 630_000.0;
pub const MARS2020_EI_INITIAL_SPIN_RAD_S: f64 = 2.0 * core::f64::consts::TAU / 60.0;

//Frecuencia nominal de la máquina de estados GNC (64 Hz)
pub const GNC_FSW_DT_S: f64 = 1.0 / 64.0;

//Estados discretos de fase de vuelo EDL Mars 2020 reportados por telemetría
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdlState {
    ExoatmPrep = 0,
    EntryGuidance = 1,
    Sufr = 2,
    ParachuteDeploy = 3,
    HeatshieldJettison = 4,
    RadarAndTrn = 5,
    BackshellSepAndBam = 6,
    PoweredApproach = 7,
    ConstVelAndDecel = 8,
    SkycraneManeuver = 9,
    TouchdownAndFlyaway = 10,
}

impl EdlState {
    #[inline]
    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    #[inline]
    pub const fn as_f32(self) -> f32 {
        (self as u8) as f32
    }
}

//Instantánea telemétrica del estado interno del GNC Mars 2020 para HUD y pruebas (Copy, Zero-Alloc)
#[derive(Debug, Clone, Copy)]
pub struct GncTelemetry {
    pub state: EdlState,
    pub range_to_target_m: f64,
    pub cross_range_m: f64,
    pub commanded_bank_deg: f64,
    pub est_alt_agl_m: f64,
    pub est_mach: f64,
    pub est_q_pa: f64,
    pub tds_locked: bool,
    pub trn_locked: bool,
    pub selected_target_x_m: f64,
    pub selected_target_z_m: f64,
    pub mle_active_count: u8,
    pub reversal_count: u32,
}

impl Default for GncTelemetry {
    fn default() -> Self {
        Self {
            state: EdlState::ExoatmPrep,
            range_to_target_m: 0.0,
            cross_range_m: 0.0,
            commanded_bank_deg: 0.0,
            est_alt_agl_m: 0.0,
            est_mach: 0.0,
            est_q_pa: 0.0,
            tds_locked: false,
            trn_locked: false,
            selected_target_x_m: 0.0,
            selected_target_z_m: 0.0,
            mle_active_count: 0,
            reversal_count: 0,
        }
    }
}

//Memoria de solo lectura (ROM) precargada en la computadora de vuelo antes del lanzamiento
#[derive(Debug, Clone, Copy)]
pub struct FswRom {
    pub nominal_target_xz: [f64; 2],
    pub hazard_map: TrnHazardMap,
    pub entry_start_accel_m_s2: f64,
    pub entry_start_sustain_s: f64,
    pub sufr_velocity_threshold_m_s: f64,
    pub backshell_sep_agl_m: f64,
    pub use_four_mle_in_const_vel: bool,
}

impl FswRom {
    pub fn mars2020_flat() -> Self {
        Self::mars2020_with_hazard_map(TrnHazardMap::flat_safe())
    }

    pub fn mars2020_with_hazard_map(hazard_map: TrnHazardMap) -> Self {
        Self {
            nominal_target_xz: [0.0, 0.0],
            hazard_map,
            entry_start_accel_m_s2: 0.2 * STANDARD_G0_ROM_M_S2,
            entry_start_sustain_s: 0.5,
            sufr_velocity_threshold_m_s: 1_100.0,
            backshell_sep_agl_m: 2_100.0,
            use_four_mle_in_const_vel: true,
        }
    }
}

//Calcula el estado inicial exacto en Interfaz de Entrada (r_EI=3,522,200 m, ~630 km OSO, V_in=5,333.6 m/s - w x r)
pub fn compute_mars2020_ei_initial_state(
    ground_range_m: f64,
    fpa_inertial_deg: f64,
) -> (Vec3Local, Vec3Local, QuatBodyToLocal) {
    let theta = ground_range_m / JEZERO_RADIUS_ROM_M;
    let u_app = Vec3Local::new(0.986_9, 0.0, -0.161_3)
        .try_normalize()
        .unwrap_or(Vec3Local::new(1.0, 0.0, 0.0));

    let (st, ct) = theta.sin_cos();
    let r_ei = Vec3Local::new(
        -MARS2020_EI_RADIUS_M * st * u_app.x(),
        MARS2020_EI_RADIUS_M * ct,
        -MARS2020_EI_RADIUS_M * st * u_app.z(),
    );
    let pos_local = Vec3Local::new(r_ei.x(), r_ei.y() - JEZERO_RADIUS_ROM_M, r_ei.z());

    let u_r = r_ei.scale(1.0 / MARS2020_EI_RADIUS_M);
    let up_jezero = Vec3Local::new(0.0, 1.0, 0.0);
    let u_h = (up_jezero - u_r.scale(up_jezero.dot(u_r)))
        .try_normalize()
        .unwrap_or(u_app);

    let gamma_rad = fpa_inertial_deg.to_radians();
    let (sg, cg) = gamma_rad.sin_cos();
    let v_inertial = u_h.scale(MARS2020_EI_INERTIAL_SPEED_M_S * cg)
        + u_r.scale(MARS2020_EI_INERTIAL_SPEED_M_S * sg);

    let lat_rad = JEZERO_LAT_ROM_DEG.to_radians();
    let omega_mars = Vec3Local::new(
        0.0,
        MARS_OMEGA_ROM_RAD_S * lat_rad.sin(),
        -MARS_OMEGA_ROM_RAD_S * lat_rad.cos(),
    );
    let v_atmo_rot = omega_mars.cross(r_ei);
    let v_rel = v_inertial - v_atmo_rot;

    let v_hat = v_rel
        .try_normalize()
        .unwrap_or(Vec3Local::new(1.0, 0.0, 0.0));
    let l0 = (u_r - v_hat.scale(u_r.dot(v_hat)))
        .try_normalize()
        .unwrap_or(Vec3Local::new(0.0, 1.0, 0.0));
    let s0 = v_hat.cross(l0);
    let (sb, cb) = 72.0_f64.to_radians().sin_cos();
    let lift_dir = l0.scale(cb) + s0.scale(sb);
    let y_world = v_hat.cross(lift_dir);
    let m_world = nalgebra::Matrix3::from_columns(&[v_hat.0, y_world.0, (-lift_dir).0]);
    let rot3 = nalgebra::Rotation3::from_matrix_unchecked(m_world);
    let init_rot = QuatBodyToLocal(nalgebra::UnitQuaternion::from_rotation_matrix(&rot3));

    (pos_local, v_rel, init_rot)
}

#[inline]
fn rcs_torque_to_pulse_mask(tau_body: Vec3Body) -> u32 {
    encode_rcs_triaxis_pwm(
        tau_body.x() / BACKSHELL_RCS_MAX_ROLL_TORQUE_ROM_N_M,
        tau_body.y() / BACKSHELL_RCS_MAX_PITCH_YAW_TORQUE_ROM_N_M,
        tau_body.z() / BACKSHELL_RCS_MAX_PITCH_YAW_TORQUE_ROM_N_M,
    )
}

#[inline]
fn write_masked_mle_throttles(
    out: &mut CommandBus,
    throttles: &[f64; MR80B_ENGINE_COUNT_ROM],
    active_mask: u8,
) {
    for i in 0..MR80B_ENGINE_COUNT_ROM {
        out.engine_throttle[i] = if (active_mask & (1u8 << i)) != 0 {
            throttles[i]
        } else {
            0.0
        };
    }
}

//Computadora de vuelo autónoma Mars 2020 (100% ciega: solo consume SensorBus y emite CommandBus)
#[derive(Debug, Clone)]
pub struct Mars2020Fsw {
    pub state: EdlState,
    pub rom: FswRom,
    pub nav: NavigationFilter,
    pub entry: EntryGuidanceController,
    pub pdg: PoweredDescentController,
    pub trn_selection: TrnSelection,
    pub telemetry: GncTelemetry,
    pub cbms_commanded: bool,
    pub ebms_commanded: bool,
    pub parachute_commanded: bool,
    pub heatshield_commanded: bool,
    pub backshell_sep_commanded: bool,
    pub bridles_commanded: bool,
    pub flyaway_cut_commanded: bool,
    pub manual_bank_override_rad: Option<f64>,
    fsw_accum_s: f64,
    entry_accel_sustain_s: f64,
    chute_settle_s: f64,
    last_cmd: CommandBus,
    last_est_capsule_mass_kg: f64,
}

pub type Mars2020Gnc = Mars2020Fsw;

impl Mars2020Fsw {
    pub fn new_at_ei(
        init_pos_est: Vec3Local,
        init_vel_est: Vec3Local,
        init_rot_est: QuatBodyToLocal,
        rom: FswRom,
    ) -> Self {
        let nav = NavigationFilter::mars2020(init_pos_est, init_vel_est, init_rot_est);
        let mut gnc = Self {
            state: EdlState::ExoatmPrep,
            rom,
            nav,
            entry: EntryGuidanceController::mars2020(),
            pdg: PoweredDescentController::mars2020(),
            trn_selection: TrnSelection::default(),
            telemetry: GncTelemetry::default(),
            cbms_commanded: false,
            ebms_commanded: false,
            parachute_commanded: false,
            heatshield_commanded: false,
            backshell_sep_commanded: false,
            bridles_commanded: false,
            flyaway_cut_commanded: false,
            manual_bank_override_rad: None,
            fsw_accum_s: GNC_FSW_DT_S,
            entry_accel_sustain_s: 0.0,
            chute_settle_s: 0.0,
            last_cmd: CommandBus::idle(),
            last_est_capsule_mass_kg: MARS2020_ENTRY_MASS_ROM_KG + 150.0,
        };
        gnc.refresh_telemetry();
        gnc
    }

    //Inicializa la computadora directamente en fase Skycrane (para arranques cortos a baja altitud)
    pub fn new_at_skycrane(
        init_pos_est: Vec3Local,
        init_vel_est: Vec3Local,
        init_rot_est: QuatBodyToLocal,
        rom: FswRom,
    ) -> Self {
        let mut nav = NavigationFilter::mars2020(init_pos_est, init_vel_est, init_rot_est);
        nav.set_skycrane_frame_active();
        nav.tds_locked = true;
        nav.trn_locked = true;
        let mut pdg = PoweredDescentController::mars2020();
        pdg.prime_vertical_integrator(SKYCRANE_DRY_MASS_ROM_KG + 400.0, true);
        let mut gnc = Self {
            state: EdlState::SkycraneManeuver,
            rom,
            nav,
            entry: EntryGuidanceController::mars2020(),
            pdg,
            trn_selection: TrnSelection {
                target_x_m: init_pos_est.x(),
                target_z_m: init_pos_est.z(),
                target_ground_y_m: 0.0,
                hazard_score: 0.0,
                estimated_divert_fuel_kg: 0.0,
                divert_distance_m: 0.0,
                valid: true,
            },
            telemetry: GncTelemetry::default(),
            cbms_commanded: true,
            ebms_commanded: true,
            parachute_commanded: true,
            heatshield_commanded: true,
            backshell_sep_commanded: true,
            bridles_commanded: true,
            flyaway_cut_commanded: false,
            manual_bank_override_rad: None,
            fsw_accum_s: GNC_FSW_DT_S,
            entry_accel_sustain_s: 1.0,
            chute_settle_s: 10.0,
            last_cmd: CommandBus::idle(),
            last_est_capsule_mass_kg: SKYCRANE_DRY_MASS_ROM_KG + 400.0 + ROVER_NOMINAL_MASS_KG,
        };
        gnc.refresh_telemetry();
        gnc
    }

    //Única firma permitida del GNC: lee SensorBus y emite CommandBus sin asignaciones en heap
    pub fn step_fsw(&mut self, sensors: &SensorBus, cmd: &mut CommandBus) {
        self.nav.update(sensors);

        self.fsw_accum_s += self.nav.last_dt_s;
        if self.fsw_accum_s < GNC_FSW_DT_S - 1e-12 {
            *cmd = self.last_cmd;
            cmd.pyro_command_mask = 0;
            return;
        }
        let fsw_dt = self.fsw_accum_s;
        self.fsw_accum_s = 0.0;

        let mut out = CommandBus::idle();

        let propellant_est_kg = sensors.total_tank_fuel_kg();
        let main_max_avail_thrust_n =
            estimate_mr80b_max_avail_thrust_n(&sensors.tank_fuel_kg, &sensors.tank_pressure_pa);
        let parachute_inflated =
            (sensors.contact_sensor_mask & CONTACT_PARACHUTE_INFLATED) != 0;
        let secondary_aero_detached =
            (sensors.pyro_fired_mask & PYRO_CH_JETTISON_AERO) != 0;
        let powered_stage_separated =
            (sensors.pyro_fired_mask & PYRO_CH_SEPARATE_STAGE) != 0;
        let tethers_fully_deployed =
            (sensors.contact_sensor_mask & CONTACT_TETHERS_EXTENDED) != 0;

        let target_local = Vec3Local::new(
            self.rom.nominal_target_xz[0],
            0.0,
            self.rom.nominal_target_xz[1],
        );

        match self.state {
            EdlState::ExoatmPrep => {
                let (tau_rcs, align_err) = EntryGuidanceController::compute_exoatm_align_torque_body(
                    self.nav.est_vel_local,
                    self.nav.est_rot,
                    self.nav.est_omega_body,
                );
                out.rcs_pulse_mask = rcs_torque_to_pulse_mask(tau_rcs);

                if !self.cbms_commanded
                    && align_err < 12.0_f64.to_radians()
                    && self.nav.est_omega_body.norm() < 0.08
                {
                    out.pyro_command_mask |= PYRO_CH_BALLAST_A;
                    self.cbms_commanded = true;
                    self.last_est_capsule_mass_kg = MARS2020_ENTRY_MASS_ROM_KG;
                }

                if self.nav.sensed_accel_filtered_m_s2 >= self.rom.entry_start_accel_m_s2 {
                    self.entry_accel_sustain_s += fsw_dt;
                    if self.entry_accel_sustain_s >= self.rom.entry_start_sustain_s {
                        if !self.cbms_commanded {
                            out.pyro_command_mask |= PYRO_CH_BALLAST_A;
                            self.cbms_commanded = true;
                            self.last_est_capsule_mass_kg = MARS2020_ENTRY_MASS_ROM_KG;
                        }
                        self.state = EdlState::EntryGuidance;
                    }
                } else {
                    self.entry_accel_sustain_s = 0.0;
                }
            }

            EdlState::EntryGuidance => {
                if let Some(manual) = self.manual_bank_override_rad {
                    self.entry.commanded_bank_rad = manual;
                } else {
                    let _ = self.entry.step_guidance(
                        self.nav.est_pos_local,
                        self.nav.est_vel_local,
                        target_local,
                        self.last_est_capsule_mass_kg,
                        fsw_dt,
                    );
                }
                let tau_rcs = self.entry.compute_rcs_bank_torque_body(
                    self.nav.est_pos_local,
                    self.nav.est_vel_local,
                    self.nav.est_rot,
                    self.nav.est_omega_body,
                );
                out.rcs_pulse_mask = rcs_torque_to_pulse_mask(tau_rcs);

                if self.nav.est_speed_m_s <= self.rom.sufr_velocity_threshold_m_s {
                    out.pyro_command_mask |= PYRO_CH_BALLAST_B;
                    self.ebms_commanded = true;
                    self.last_est_capsule_mass_kg =
                        (MARS2020_ENTRY_MASS_ROM_KG - 150.0).max(2_000.0);
                    self.state = EdlState::Sufr;
                }
            }

            EdlState::Sufr => {
                if !self.ebms_commanded {
                    out.pyro_command_mask |= PYRO_CH_BALLAST_B;
                    self.ebms_commanded = true;
                }
                let metrics = entry_guidance::compute_spherical_range_metrics(
                    self.nav.est_pos_local,
                    self.nav.est_vel_local,
                    target_local,
                );
                self.entry.last_range_to_go_m = metrics.range_to_go_m;
                self.entry.last_cross_range_m = metrics.cross_range_err_m;

                let tau_rcs = EntryGuidanceController::compute_sufr_damping_torque_body(
                    self.nav.est_omega_body,
                );
                out.rcs_pulse_mask = rcs_torque_to_pulse_mask(tau_rcs);

                if should_trigger_parachute(
                    metrics.range_to_go_m,
                    self.nav.est_speed_m_s,
                    self.nav.est_mach,
                    self.nav.est_dynamic_pressure_pa,
                    self.nav.est_alt_agl_m,
                ) {
                    out.pyro_command_mask |= PYRO_CH_DEPLOY_PARACHUTE;
                    out.rcs_pulse_mask = 0;
                    self.parachute_commanded = true;
                    self.chute_settle_s = 0.0;
                    self.state = EdlState::ParachuteDeploy;
                }
            }

            EdlState::ParachuteDeploy => {
                out.rcs_pulse_mask = 0;
                if parachute_inflated {
                    self.chute_settle_s += fsw_dt;
                }

                if parachute_inflated
                    && self.chute_settle_s >= 2.0
                    && self.nav.est_mach < 0.8
                    && self.nav.est_dynamic_pressure_pa < 150.0
                {
                    out.pyro_command_mask |= PYRO_CH_JETTISON_AERO;
                    self.heatshield_commanded = true;
                    self.last_est_capsule_mass_kg =
                        (self.last_est_capsule_mass_kg - HEATSHIELD_MASS_ROM_KG).max(1_800.0);
                    self.state = EdlState::HeatshieldJettison;
                }
            }

            EdlState::HeatshieldJettison => {
                out.rcs_pulse_mask = 0;
                if secondary_aero_detached && self.nav.est_alt_agl_m < 4_200.0 {
                    self.state = EdlState::RadarAndTrn;
                }
            }

            EdlState::RadarAndTrn => {
                out.rcs_pulse_mask = 0;

                if (self.nav.trn_locked
                    || self.nav.est_alt_agl_m <= self.rom.backshell_sep_agl_m + 300.0)
                    && !self.trn_selection.valid
                {
                    let est_pdv_mass =
                        SKYCRANE_DRY_MASS_ROM_KG + propellant_est_kg + ROVER_NOMINAL_MASS_KG;
                    let sel = self.rom.hazard_map.select_safe_target(
                        self.nav.est_pos_local.x(),
                        self.nav.est_pos_local.z(),
                        self.nav.est_vel_local.x(),
                        self.nav.est_vel_local.z(),
                        self.nav.est_alt_agl_m,
                        self.rom.nominal_target_xz,
                        propellant_est_kg,
                        est_pdv_mass,
                    );
                    self.trn_selection = sel;
                    self.pdg
                        .set_target(sel.target_x_m, sel.target_z_m, sel.target_ground_y_m);
                    self.nav.set_terrain_datum_offset(sel.target_ground_y_m);
                }

                let v_down = (-self.nav.est_vel_local.y()).max(0.0);
                let energy_margin_m = ((v_down - 90.0).max(0.0) * 6.0).min(200.0);
                let sep_agl_m = self.rom.backshell_sep_agl_m + energy_margin_m;

                if self.nav.est_alt_agl_m <= sep_agl_m && v_down < 140.0 {
                    let vh =
                        Vec3Local::new(self.nav.est_vel_local.x(), 0.0, self.nav.est_vel_local.z());
                    self.pdg.bam_dir_horiz = if let Some(u) = vh.try_normalize() {
                        Vec3Local::new(-u.z(), 0.0, u.x())
                    } else {
                        Vec3Local::new(0.0, 0.0, 1.0)
                    };
                    self.pdg.freefall_elapsed_s = 0.0;
                    self.pdg.bam_elapsed_s = 0.0;
                    out.pyro_command_mask |= PYRO_CH_SEPARATE_STAGE;
                    self.backshell_sep_commanded = true;
                    self.state = EdlState::BackshellSepAndBam;
                }
            }

            EdlState::BackshellSepAndBam => {
                if powered_stage_separated {
                    self.pdg.freefall_elapsed_s += fsw_dt;
                }
                let est_sep_m = 0.5 * 3.72 * self.pdg.freefall_elapsed_s * self.pdg.freefall_elapsed_s
                    + 12.0 * self.pdg.freefall_elapsed_s;

                if powered_stage_separated
                    && est_sep_m >= 5.0
                    && self.pdg.freefall_elapsed_s >= 0.9
                {
                    let est_pdv_mass =
                        SKYCRANE_DRY_MASS_ROM_KG + propellant_est_kg + ROVER_NOMINAL_MASS_KG;
                    let (throttles, _) = self.pdg.step_powered_approach(
                        self.nav.est_pos_local,
                        self.nav.est_vel_local,
                        self.nav.est_rot,
                        self.nav.est_omega_body,
                        self.nav.est_alt_agl_m,
                        est_pdv_mass,
                        main_max_avail_thrust_n,
                        true,
                        fsw_dt,
                    );
                    write_masked_mle_throttles(&mut out, &throttles, MLE_MASK_ALL_8);

                    let up_y = self
                        .nav
                        .est_rot
                        .body_to_local(Vec3Body::new(0.0, 1.0, 0.0))
                        .y();
                    if self.pdg.bam_elapsed_s >= 2.5 && up_y > 0.65 {
                        self.state = EdlState::PoweredApproach;
                    }
                }
            }

            EdlState::PoweredApproach => {
                let est_pdv_mass =
                    SKYCRANE_DRY_MASS_ROM_KG + propellant_est_kg + ROVER_NOMINAL_MASS_KG;
                let (throttles, _) = self.pdg.step_powered_approach(
                    self.nav.est_pos_local,
                    self.nav.est_vel_local,
                    self.nav.est_rot,
                    self.nav.est_omega_body,
                    self.nav.est_alt_agl_m,
                    est_pdv_mass,
                    main_max_avail_thrust_n,
                    false,
                    fsw_dt,
                );
                write_masked_mle_throttles(&mut out, &throttles, MLE_MASK_ALL_8);

                let horiz_err = (self.pdg.target_xz[0] - self.nav.est_pos_local.x())
                    .hypot(self.pdg.target_xz[1] - self.nav.est_pos_local.z());
                if (self.nav.est_alt_agl_m <= CONST_VEL_TRANSITION_AGL_M && horiz_err < 5.0)
                    || self.nav.est_alt_agl_m <= 115.0
                {
                    self.pdg.prime_vertical_integrator(
                        SKYCRANE_DRY_MASS_ROM_KG + propellant_est_kg,
                        true,
                    );
                    self.state = EdlState::ConstVelAndDecel;
                }
            }

            EdlState::ConstVelAndDecel => {
                let est_pdv_mass =
                    SKYCRANE_DRY_MASS_ROM_KG + propellant_est_kg + ROVER_NOMINAL_MASS_KG;
                let four_mle_cap_n = 4.0 * main_max_avail_thrust_n * 0.923_88;
                let use_4 = self.rom.use_four_mle_in_const_vel
                    && self.nav.est_vel_local.y() > -12.0
                    && four_mle_cap_n > est_pdv_mass * 3.720_76 * 1.28;
                let (throttles, _) = self.pdg.step_const_vel_and_decel(
                    self.nav.est_pos_local,
                    self.nav.est_vel_local,
                    self.nav.est_rot,
                    self.nav.est_omega_body,
                    self.nav.est_alt_agl_m,
                    est_pdv_mass,
                    main_max_avail_thrust_n,
                    use_4,
                    fsw_dt,
                );
                let mask = if use_4 {
                    MLE_MASK_CONST_VEL_4
                } else {
                    MLE_MASK_ALL_8
                };
                write_masked_mle_throttles(&mut out, &throttles, mask);

                let v_horiz = self.nav.est_vel_local.x().hypot(self.nav.est_vel_local.z());
                let v_y_ok = (self.nav.est_vel_local.y() - (-0.75)).abs() < 0.65;
                if (self.nav.est_alt_agl_m <= PDG_GATE_ALT_AGL_M && v_horiz < 0.2 && v_y_ok)
                    || self.nav.est_alt_agl_m <= 16.5
                {
                    out.pyro_command_mask |= PYRO_CH_DEPLOY_TETHERS;
                    self.bridles_commanded = true;
                    self.pdg.prime_vertical_integrator(
                        SKYCRANE_DRY_MASS_ROM_KG + propellant_est_kg,
                        true,
                    );
                    self.state = EdlState::SkycraneManeuver;
                }
            }

            EdlState::SkycraneManeuver => {
                if !self.bridles_commanded {
                    out.pyro_command_mask |= PYRO_CH_DEPLOY_TETHERS;
                    self.bridles_commanded = true;
                }
                let est_sc_mass = SKYCRANE_DRY_MASS_ROM_KG + propellant_est_kg;
                let four_mle_cap_n = 4.0 * main_max_avail_thrust_n * 0.923_88;
                let use_4 = self.rom.use_four_mle_in_const_vel
                    && four_mle_cap_n > (est_sc_mass + ROVER_NOMINAL_MASS_KG) * 3.720_76 * 1.25;
                let (throttles, td_confirmed) = self.pdg.step_skycrane_and_touchdown(
                    self.nav.est_vel_local,
                    self.nav.est_rot,
                    self.nav.est_omega_body,
                    est_sc_mass,
                    main_max_avail_thrust_n,
                    tethers_fully_deployed,
                    use_4,
                    fsw_dt,
                );
                let mask = if use_4 {
                    MLE_MASK_CONST_VEL_4
                } else {
                    MLE_MASK_ALL_8
                };
                write_masked_mle_throttles(&mut out, &throttles, mask);

                if td_confirmed {
                    out.pyro_command_mask |= PYRO_CH_CUT_TETHERS;
                    self.flyaway_cut_commanded = true;
                    self.state = EdlState::TouchdownAndFlyaway;
                }
            }

            EdlState::TouchdownAndFlyaway => {
                if propellant_est_kg > 0.0 {
                    let throttles = self.pdg.step_flyaway(
                        self.nav.est_rot,
                        self.nav.est_omega_body,
                        main_max_avail_thrust_n,
                        false,
                    );
                    write_masked_mle_throttles(&mut out, &throttles, MLE_MASK_ALL_8);
                }
            }
        }

        let _ = body_x_to_y_mount_quat;
        self.last_cmd = out;
        *cmd = out;
        self.refresh_telemetry();
    }

    #[inline]
    fn refresh_telemetry(&mut self) {
        let range_m = if self.state as u8 >= EdlState::RadarAndTrn as u8 {
            (self.pdg.target_xz[0] - self.nav.est_pos_local.x())
                .hypot(self.pdg.target_xz[1] - self.nav.est_pos_local.z())
        } else {
            self.entry.last_range_to_go_m
        };
        let mut active_mle = 0u8;
        for i in 0..MR80B_ENGINE_COUNT_ROM {
            if self.last_cmd.engine_throttle[i] > 1e-4 {
                active_mle += 1;
            }
        }
        self.telemetry = GncTelemetry {
            state: self.state,
            range_to_target_m: range_m,
            cross_range_m: self.entry.last_cross_range_m,
            commanded_bank_deg: self.entry.commanded_bank_rad.to_degrees(),
            est_alt_agl_m: self.nav.est_alt_agl_m,
            est_mach: self.nav.est_mach,
            est_q_pa: self.nav.est_dynamic_pressure_pa,
            tds_locked: self.nav.tds_locked,
            trn_locked: self.nav.trn_locked,
            selected_target_x_m: self.pdg.target_xz[0],
            selected_target_z_m: self.pdg.target_xz[1],
            mle_active_count: active_mle,
            reversal_count: self.entry.reversal_count,
        };
    }
}

impl FlightComputer for Mars2020Fsw {
    #[inline]
    fn step_fsw(&mut self, sensors: &SensorBus, cmd: &mut CommandBus) {
        Mars2020Fsw::step_fsw(self, sensors, cmd);
    }
}
