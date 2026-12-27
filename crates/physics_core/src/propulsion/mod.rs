//Subsistemas genéricos de propulsión: bancos de motores, pools multi-cuerpo, válvulas, blowdown y cables.

pub mod blowdown;
pub mod pool;
pub mod psi;
pub mod tethers;
pub mod valves;

pub use pool::{
    BodyPropulsionSummary, EngineEntry, EngineSpec, EngineValve, PropellantTankEntry,
    PropulsionPool, PropulsionPoolOutput, StagePoolHandles, TankSpec, MAX_POOL_BODIES,
    MAX_POOL_ENGINES, MAX_POOL_TANKS,
};
pub use tethers::{
    evaluate_and_apply_line_collisions, LineContactOutcome, Tether, TetherCollisionConfig,
    TetherPool, TetherPoolStepOutput, TetherSeverCause, TetherSeveredEvent, TetherSeveredQueue,
    TetherSpec, DEFAULT_TETHER_CONTACT_DAMPING_N_S_M, DEFAULT_TETHER_CONTACT_STIFFNESS_N_M,
    DEFAULT_TETHER_FRICTION_COEFF, DEFAULT_TETHER_RADIUS_M, DEFAULT_TETHER_SUB_SEGMENTS,
    MAX_TETHERS, MAX_TETHER_SEVERED_EVENTS, MAX_TETHER_SUB_SEGMENTS,
};

use crate::config::STANDARD_GRAVITY_M_S2;
use crate::mass::jet_damping::NozzleMassFlow;
use crate::mass::MassPropertiesManager;
use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use crate::propulsion::blowdown::{PropellantTankBank, PROPELLANT_TANK_COUNT};
use crate::propulsion::valves::{ProportionalValve, SolenoidPulseValve};

//Capacidades fijas en stack (Zero-Heap en el bucle caliente)
pub const MAX_MAIN_ENGINES: usize = 8;
pub const MAX_AUX_THRUSTERS: usize = 8;

//Especificación física de un motor principal con válvula proporcional
#[derive(Debug, Clone, Copy)]
pub struct MainEngineSpec {
    pub max_thrust_n: f64,
    pub min_active_thrust_n: f64,
    pub cant_angle_deg: f64,
    pub isp_s: f64,
    pub exit_area_m2: f64,
    pub valve_tau_s: f64,
}

impl MainEngineSpec {
    #[inline]
    pub fn min_throttle(&self) -> f64 {
        (self.min_active_thrust_n / self.max_thrust_n.max(1e-6)).clamp(0.0, 1.0)
    }
}

//Especificación física de un propulsor auxiliar por pulsos de solenoide
#[derive(Debug, Clone, Copy)]
pub struct AuxThrusterSpec {
    pub max_thrust_n: f64,
    pub isp_s: f64,
    pub exit_area_m2: f64,
    pub min_pulse_width_s: f64,
}

//Configuración completa de una planta propulsiva multipropulsor
#[derive(Debug, Clone, Copy)]
pub struct PropulsionConfig {
    pub main_positions_body: [Vec3Body; MAX_MAIN_ENGINES],
    pub main_thrust_dirs_body: [Vec3Body; MAX_MAIN_ENGINES],
    pub main_spec: MainEngineSpec,
    pub aux_positions_body: [Vec3Body; MAX_AUX_THRUSTERS],
    pub aux_thrust_dirs_body: [Vec3Body; MAX_AUX_THRUSTERS],
    pub aux_spec: AuxThrusterSpec,
    pub dry_mass_kg: f64,
    pub tanks: PropellantTankBank,
    pub initial_hover_thrust_n: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct PropulsionOutput {
    pub force_body: Vec3Body,
    pub torque_body: Vec3Body,
    pub force_local: Vec3Local,
    pub torque_local: Vec3Local,
    pub total_net_thrust_n: f64,
    pub total_vac_thrust_n: f64,
    pub total_raw_thrust_n: f64,
    pub remaining_propellant_kg: f64,
    pub total_mass_kg: f64,
    pub tank_mass_burned_kg: [f64; PROPELLANT_TANK_COUNT],
    pub main_nozzle_flows: [NozzleMassFlow; MAX_MAIN_ENGINES],
    pub aux_nozzle_flows: [NozzleMassFlow; MAX_AUX_THRUSTERS],
}

impl PropulsionOutput {
    //Reporta el consumo de propelente por tanque directamente al MassPropertiesManager
    #[inline]
    pub fn report_to_mass_manager(
        &self,
        manager: &mut MassPropertiesManager,
        tank_slots: [usize; PROPELLANT_TANK_COUNT],
    ) -> f64 {
        let mut total = 0.0;
        for (k, &slot) in tank_slots.iter().enumerate() {
            total += manager.consume_mass(slot, self.tank_mass_burned_kg[k]);
        }
        total
    }
}

//Sistema propulsivo genérico con banco principal proporcional, propulsores auxiliares, blowdown y contrapresión
#[derive(Debug, Clone)]
pub struct PropulsionSystem {
    main_nozzle_positions_body: [Vec3Body; MAX_MAIN_ENGINES],
    main_thrust_dirs_body: [Vec3Body; MAX_MAIN_ENGINES],
    main_spec: MainEngineSpec,
    aux_nozzle_positions_body: [Vec3Body; MAX_AUX_THRUSTERS],
    aux_thrust_dirs_body: [Vec3Body; MAX_AUX_THRUSTERS],
    aux_spec: AuxThrusterSpec,
    //Comandos normalizados [0.0, 1.0] y pulsos binarios expuestos para telemetría y sensores
    pub commanded_throttle: [f64; MAX_MAIN_ENGINES],
    pub commanded_aux: [bool; MAX_AUX_THRUSTERS],
    main_valves: [ProportionalValve; MAX_MAIN_ENGINES],
    aux_valves: [SolenoidPulseValve; MAX_AUX_THRUSTERS],
    main_net_thrust_n: [f64; MAX_MAIN_ENGINES],
    aux_net_thrust_n: [f64; MAX_AUX_THRUSTERS],
    main_operational_mask: u8,
    main_enable_mask: u8,
    engines_enabled: bool,
    aux_enabled: bool,
    dry_mass_kg: f64,
    pub tanks: PropellantTankBank,
    vertical_thrust_integral_n: f64,
}

impl PropulsionSystem {
    pub fn new(cfg: PropulsionConfig) -> Self {
        let dry = cfg.dry_mass_kg.max(1.0);
        let mut active_main_mask = 0u8;
        for (i, dir) in cfg.main_thrust_dirs_body.iter().enumerate() {
            if dir.0.norm_squared() > 1e-12 {
                active_main_mask |= 1u8 << i;
            }
        }
        Self {
            main_nozzle_positions_body: cfg.main_positions_body,
            main_thrust_dirs_body: cfg.main_thrust_dirs_body,
            main_spec: cfg.main_spec,
            aux_nozzle_positions_body: cfg.aux_positions_body,
            aux_thrust_dirs_body: cfg.aux_thrust_dirs_body,
            aux_spec: cfg.aux_spec,
            commanded_throttle: [0.0; MAX_MAIN_ENGINES],
            commanded_aux: [false; MAX_AUX_THRUSTERS],
            main_valves: [ProportionalValve::new(cfg.main_spec.valve_tau_s); MAX_MAIN_ENGINES],
            aux_valves: [SolenoidPulseValve::new(cfg.aux_spec.min_pulse_width_s);
                MAX_AUX_THRUSTERS],
            main_net_thrust_n: [0.0; MAX_MAIN_ENGINES],
            aux_net_thrust_n: [0.0; MAX_AUX_THRUSTERS],
            main_operational_mask: active_main_mask,
            main_enable_mask: active_main_mask,
            engines_enabled: false,
            aux_enabled: false,
            dry_mass_kg: dry,
            tanks: cfg.tanks,
            vertical_thrust_integral_n: cfg.initial_hover_thrust_n.max(0.0),
        }
    }

    #[inline]
    pub fn main_spec(&self) -> MainEngineSpec {
        self.main_spec
    }

    #[inline]
    pub fn aux_spec(&self) -> AuxThrusterSpec {
        self.aux_spec
    }

    #[inline]
    pub fn set_engines_enabled(&mut self, enabled: bool) {
        self.engines_enabled = enabled;
        if !enabled {
            self.commanded_throttle = [0.0; MAX_MAIN_ENGINES];
        }
    }

    #[inline]
    pub fn set_aux_enabled(&mut self, enabled: bool) {
        self.aux_enabled = enabled;
        if !enabled {
            self.commanded_aux = [false; MAX_AUX_THRUSTERS];
        }
    }

    //Permite habilitar o inhabilitar individualmente un motor principal (fallo de motor)
    #[inline]
    pub fn set_main_operational(&mut self, engine_index: usize, operational: bool) {
        if engine_index >= MAX_MAIN_ENGINES {
            return;
        }
        if operational {
            self.main_operational_mask |= 1u8 << engine_index;
        } else {
            self.main_operational_mask &= !(1u8 << engine_index);
            self.commanded_throttle[engine_index] = 0.0;
        }
    }

    #[inline]
    pub fn is_main_operational(&self, engine_index: usize) -> bool {
        engine_index < MAX_MAIN_ENGINES && (self.main_operational_mask & (1u8 << engine_index)) != 0
    }

    //Selecciona qué motores principales habilita el controlador externo
    #[inline]
    pub fn set_main_enable_mask(&mut self, mask: u8) {
        self.main_enable_mask = mask;
        for i in 0..MAX_MAIN_ENGINES {
            if (mask & (1u8 << i)) == 0 {
                self.commanded_throttle[i] = 0.0;
            }
        }
    }

    #[inline]
    pub fn effective_main_mask(&self) -> u8 {
        self.main_operational_mask & self.main_enable_mask
    }

    #[inline]
    pub fn is_main_active(&self, engine_index: usize) -> bool {
        engine_index < MAX_MAIN_ENGINES && (self.effective_main_mask() & (1u8 << engine_index)) != 0
    }

    #[inline]
    pub fn main_actual_throttles(&self) -> [f64; MAX_MAIN_ENGINES] {
        let mut out = [0.0_f64; MAX_MAIN_ENGINES];
        for i in 0..MAX_MAIN_ENGINES {
            out[i] = self.main_valves[i].actual_throttle();
        }
        out
    }

    #[inline]
    pub fn is_enabled(&self) -> bool {
        self.engines_enabled
    }

    #[inline]
    pub fn total_mass_kg(&self) -> f64 {
        self.dry_mass_kg + self.tanks.total_fuel_mass_kg()
    }

    #[inline]
    pub fn remaining_propellant_kg(&self) -> f64 {
        self.tanks.total_fuel_mass_kg()
    }

    #[inline]
    pub fn main_nozzle_positions_body(&self) -> &[Vec3Body; MAX_MAIN_ENGINES] {
        &self.main_nozzle_positions_body
    }

    #[inline]
    pub fn main_thrust_dirs_body(&self) -> &[Vec3Body; MAX_MAIN_ENGINES] {
        &self.main_thrust_dirs_body
    }

    #[inline]
    pub fn main_net_thrusts_n(&self) -> &[f64; MAX_MAIN_ENGINES] {
        &self.main_net_thrust_n
    }

    #[inline]
    pub fn main_max_available_thrust_n(&self) -> f64 {
        self.main_spec.max_thrust_n * self.tanks.main_thrust_scale()
    }

    #[inline]
    pub fn aux_max_available_thrust_n(&self) -> f64 {
        self.aux_spec.max_thrust_n * self.tanks.aux_thrust_scale()
    }

    #[inline]
    pub fn mean_commanded_throttle(&self) -> f64 {
        let mut sum = 0.0;
        let mut active = 0usize;
        for i in 0..MAX_MAIN_ENGINES {
            if self.is_main_operational(i) {
                sum += self.commanded_throttle[i];
                active += 1;
            }
        }
        if active > 0 {
            sum / (active as f64)
        } else {
            0.0
        }
    }

    //Umbral dinámico de acelerador para detección de descarga de masa suspendida al apoyar en suelo
    #[inline]
    pub fn unload_throttle_threshold(&self, gravity_m_s2: f64, payload_margin_kg: f64) -> f64 {
        let cant_cos = self.main_spec.cant_angle_deg.to_radians().cos().max(1e-4);
        let t_max_avail = self
            .main_max_available_thrust_n()
            .max(self.main_spec.min_active_thrust_n.max(1e-3));
        ((self.total_mass_kg() + payload_margin_kg.max(0.0)) * gravity_m_s2.max(0.1))
            / ((MAX_MAIN_ENGINES as f64) * cant_cos * t_max_avail)
    }

    //Asigna comandos normalizados [0.0, 1.0] respetando la banda física [min_throttle, 1.0]
    pub fn set_throttle_commands(&mut self, throttles: &[f64; MAX_MAIN_ENGINES]) {
        if !self.engines_enabled || self.tanks.all_empty() {
            self.commanded_throttle = [0.0; MAX_MAIN_ENGINES];
            return;
        }
        let min_u = self.main_spec.min_throttle();
        for (idx, &u) in throttles.iter().enumerate() {
            if !self.is_main_active(idx) || !u.is_finite() || u <= 1e-4 {
                self.commanded_throttle[idx] = 0.0;
            } else {
                self.commanded_throttle[idx] = u.clamp(min_u, 1.0);
            }
        }
    }

    //Asigna comandos en Newtons escalándolos respecto al empuje máximo disponible bajo blowdown actual
    pub fn set_engine_thrust_commands(&mut self, cmds_n: &[f64; MAX_MAIN_ENGINES]) {
        let t_max_avail = self.main_max_available_thrust_n();
        if !self.engines_enabled || t_max_avail <= 1e-6 || self.tanks.all_empty() {
            self.commanded_throttle = [0.0; MAX_MAIN_ENGINES];
            return;
        }
        let min_u = self.main_spec.min_throttle();
        let mut throttles = [0.0_f64; MAX_MAIN_ENGINES];
        for (i, &cmd_n) in cmds_n.iter().enumerate() {
            throttles[i] = if cmd_n <= 1.0 {
                0.0
            } else {
                (cmd_n / t_max_avail).clamp(min_u, 1.0)
            };
        }
        self.set_throttle_commands(&throttles);
    }

    //Controlador cerrado PI de descenso vertical y actitud para pruebas de lazo cerrado sin FSW externo
    #[allow(clippy::too_many_arguments)]
    pub fn command_guidance(
        &mut self,
        orientation: QuatBodyToLocal,
        vel_local: Vec3Local,
        omega_body: Vec3Body,
        target_vertical_vel_m_s: f64,
        gravity_m_s2: f64,
        escape_direction_local: Option<Vec3Local>,
        dt_s: f64,
    ) {
        let t_max_avail = self.main_max_available_thrust_n();
        if !self.engines_enabled
            || self.tanks.all_empty()
            || !t_max_avail.is_finite()
            || t_max_avail <= 1e-6
        {
            self.commanded_throttle = [0.0; MAX_MAIN_ENGINES];
            return;
        }
        let cant_cos = self.main_spec.cant_angle_deg.to_radians().cos().max(1e-4);
        let min_active = self.main_spec.min_active_thrust_n;

        if let Some(esc_dir) = escape_direction_local {
            let horiz = Vec3Local::new(esc_dir.x(), 0.0, esc_dir.z())
                .try_normalize()
                .unwrap_or(Vec3Local::new(-0.7071, 0.0, -0.7071));
            let desired_up = Vec3Local::new(horiz.x() * 0.38, 1.0, horiz.z() * 0.38)
                .try_normalize()
                .unwrap_or(Vec3Local::new(0.0, 1.0, 0.0));
            let current_up = orientation.body_to_local(Vec3Body::new(0.0, 1.0, 0.0));
            let err_axis_local = current_up.cross(desired_up);
            let err_body = orientation.local_to_body(err_axis_local);

            let max_base = t_max_avail * 0.90;
            let min_base = min_active.min(max_base);
            let n_eng = MAX_MAIN_ENGINES as f64;
            let base_per_engine =
                ((self.total_mass_kg() * (gravity_m_s2 + 6.5)) / (n_eng * cant_cos))
                    .clamp(min_base, max_base);
            let tau_cmd = err_body.scale(5_500.0) - omega_body.scale(2_600.0);
            self.mix_thrust_and_torque(base_per_engine, tau_cmd, t_max_avail);
            return;
        }

        let dt = dt_s.max(0.0);
        let vy_err = target_vertical_vel_m_s - vel_local.y();
        self.vertical_thrust_integral_n =
            (self.vertical_thrust_integral_n + 16_500.0 * vy_err * dt).clamp(1_200.0, 24_000.0);

        let n_eng = MAX_MAIN_ENGINES as f64;
        let min_cluster_vert = n_eng * min_active * cant_cos;
        let f_vert_needed =
            (self.vertical_thrust_integral_n + 11_500.0 * vy_err).max(min_cluster_vert);
        let max_base = t_max_avail;
        let min_base = min_active.min(max_base);
        let base_per_engine = (f_vert_needed / (n_eng * cant_cos)).clamp(min_base, max_base);

        let ax_cmd = (-1.2 * vel_local.x()).clamp(-1.2, 1.2);
        let az_cmd = (-1.2 * vel_local.z()).clamp(-1.2, 1.2);
        let desired_up = Vec3Local::new(
            ax_cmd / gravity_m_s2.max(1.0),
            1.0,
            az_cmd / gravity_m_s2.max(1.0),
        )
        .try_normalize()
        .unwrap_or(Vec3Local::new(0.0, 1.0, 0.0));
        let current_up = orientation.body_to_local(Vec3Body::new(0.0, 1.0, 0.0));
        let att_err_body = orientation.local_to_body(current_up.cross(desired_up));
        let tau_cmd = att_err_body.scale(9_500.0) - omega_body.scale(4_200.0);

        self.mix_thrust_and_torque(base_per_engine, tau_cmd, t_max_avail);
    }

    fn mix_thrust_and_torque(
        &mut self,
        base_per_engine_n: f64,
        tau_cmd_body: Vec3Body,
        t_max_avail: f64,
    ) {
        if !t_max_avail.is_finite() || t_max_avail <= 1e-6 {
            self.commanded_throttle = [0.0; MAX_MAIN_ENGINES];
            return;
        }
        let min_thrust = self.main_spec.min_active_thrust_n.min(t_max_avail);
        let mut cmds = [0.0_f64; MAX_MAIN_ENGINES];
        for i in 0..MAX_MAIN_ENGINES {
            let r = self.main_nozzle_positions_body[i];
            let d = self.main_thrust_dirs_body[i];
            let moment_arm = r.cross(d);
            let delta_f = (moment_arm.dot(tau_cmd_body)) * 0.22;
            cmds[i] = (base_per_engine_n + delta_f).clamp(min_thrust, t_max_avail);
        }
        self.set_engine_thrust_commands(&cmds);
    }

    //Paso simplificado en vacío con CG en el origen estructural
    #[inline]
    pub fn step(&mut self, orientation: QuatBodyToLocal, dt_s: f64) -> PropulsionOutput {
        self.step_with_environment(orientation, Vec3Body::zero(), 0.0, dt_s)
    }

    //Avanza válvulas, blowdown politrópico, contrapresión P_inf y flujo másico por tanque (Zero-Alloc)
    pub fn step_with_environment(
        &mut self,
        orientation: QuatBodyToLocal,
        cg_body: Vec3Body,
        ambient_pressure_pa: f64,
        dt_s: f64,
    ) -> PropulsionOutput {
        let dt = dt_s.max(0.0);
        let p_inf = ambient_pressure_pa.max(0.0);

        let mut tank_burned = [0.0_f64; PROPELLANT_TANK_COUNT];
        let mut main_flows = [NozzleMassFlow::new(Vec3Body::zero(), 0.0); MAX_MAIN_ENGINES];
        let mut aux_flows = [NozzleMassFlow::new(Vec3Body::zero(), 0.0); MAX_AUX_THRUSTERS];

        for i in 0..MAX_MAIN_ENGINES {
            main_flows[i].pos_body = self.main_nozzle_positions_body[i];
        }
        for k in 0..MAX_AUX_THRUSTERS {
            aux_flows[k].pos_body = self.aux_nozzle_positions_body[k];
        }

        let mut f_body = Vec3Body::zero();
        let mut t_body = Vec3Body::zero();
        let mut total_vac_thrust = 0.0;
        let mut total_net_thrust = 0.0;

        //1. Evaluación del banco principal con válvulas proporcionales
        let t_max_main = self.main_max_available_thrust_n();
        let main_has_fuel = !self.tanks.all_empty() && t_max_main > 0.0;
        let main_isp_g0 = self.main_spec.isp_s.max(1.0) * STANDARD_GRAVITY_M_S2;
        let mut main_vac_thrusts = [0.0_f64; MAX_MAIN_ENGINES];
        let mut main_mdots = [0.0_f64; MAX_MAIN_ENGINES];
        let mut main_total_mdot_req = 0.0;

        for i in 0..MAX_MAIN_ENGINES {
            let u_cmd = if self.engines_enabled && main_has_fuel && self.is_main_active(i) {
                self.commanded_throttle[i]
            } else {
                0.0
            };
            let u_act = self.main_valves[i].step(u_cmd, dt);
            if main_has_fuel && u_act > 0.0 {
                let t_vac = u_act * t_max_main;
                let mdot = t_vac / main_isp_g0;
                main_vac_thrusts[i] = t_vac;
                main_mdots[i] = mdot;
                main_total_mdot_req += mdot;
            }
        }

        let main_dm_req = main_total_mdot_req * dt;
        let (main_drained_tanks, main_actual_dm) = if main_dm_req > 0.0 {
            self.tanks.drain_main_manifold(main_dm_req)
        } else {
            ([0.0; PROPELLANT_TANK_COUNT], 0.0)
        };
        for k in 0..PROPELLANT_TANK_COUNT {
            tank_burned[k] += main_drained_tanks[k];
        }

        let main_supply_frac = if main_dm_req > 1e-15 {
            (main_actual_dm / main_dm_req).clamp(0.0, 1.0)
        } else if main_has_fuel && dt == 0.0 {
            1.0
        } else {
            0.0
        };

        for i in 0..MAX_MAIN_ENGINES {
            if main_vac_thrusts[i] > 0.0 && main_supply_frac > 0.0 {
                let eff_t_vac = main_vac_thrusts[i] * main_supply_frac;
                let eff_mdot = main_mdots[i] * main_supply_frac;
                let t_net =
                    (eff_t_vac - p_inf * self.main_spec.exit_area_m2 * main_supply_frac).max(0.0);

                self.main_net_thrust_n[i] = t_net;
                main_flows[i].mass_flow_kg_s = eff_mdot;
                total_vac_thrust += eff_t_vac;
                total_net_thrust += t_net;

                let fi = self.main_thrust_dirs_body[i].scale(t_net);
                let arm = self.main_nozzle_positions_body[i] - cg_body;
                f_body = f_body + fi;
                t_body = t_body + arm.cross(fi);
            } else {
                self.main_net_thrust_n[i] = 0.0;
            }
        }

        //2. Evaluación de propulsores auxiliares alimentados por el tanque auxiliar configurado
        let aux_tank_idx = self.tanks.aux_feed_tank_index;
        let t_max_aux = self.aux_max_available_thrust_n();
        let aux_has_fuel = !self.tanks.tanks[aux_tank_idx].is_empty() && t_max_aux > 0.0;
        let aux_isp_g0 = self.aux_spec.isp_s.max(1.0) * STANDARD_GRAVITY_M_S2;
        let mut aux_vac_thrusts = [0.0_f64; MAX_AUX_THRUSTERS];
        let mut aux_duties = [0.0_f64; MAX_AUX_THRUSTERS];
        let mut aux_mdots = [0.0_f64; MAX_AUX_THRUSTERS];
        let mut aux_total_mdot_req = 0.0;

        for k in 0..MAX_AUX_THRUSTERS {
            let cmd_on = self.aux_enabled && aux_has_fuel && self.commanded_aux[k];
            let duty = self.aux_valves[k].step(cmd_on, dt);
            if aux_has_fuel && duty > 0.0 {
                let t_vac = duty * t_max_aux;
                let mdot = t_vac / aux_isp_g0;
                aux_duties[k] = duty;
                aux_vac_thrusts[k] = t_vac;
                aux_mdots[k] = mdot;
                aux_total_mdot_req += mdot;
            }
        }

        let aux_dm_req = aux_total_mdot_req * dt;
        let aux_actual_dm = if aux_dm_req > 0.0 {
            self.tanks.drain_aux_tank(aux_dm_req)
        } else {
            0.0
        };
        tank_burned[aux_tank_idx] += aux_actual_dm;

        let aux_supply_frac = if aux_dm_req > 1e-15 {
            (aux_actual_dm / aux_dm_req).clamp(0.0, 1.0)
        } else if aux_has_fuel && dt == 0.0 {
            1.0
        } else {
            0.0
        };

        for k in 0..MAX_AUX_THRUSTERS {
            if aux_vac_thrusts[k] > 0.0 && aux_supply_frac > 0.0 {
                let eff_t_vac = aux_vac_thrusts[k] * aux_supply_frac;
                let eff_mdot = aux_mdots[k] * aux_supply_frac;
                let eff_open = aux_duties[k] * aux_supply_frac;
                let t_net = (eff_t_vac - p_inf * self.aux_spec.exit_area_m2 * eff_open).max(0.0);

                self.aux_net_thrust_n[k] = t_net;
                aux_flows[k].mass_flow_kg_s = eff_mdot;
                total_vac_thrust += eff_t_vac;
                total_net_thrust += t_net;

                let fk = self.aux_thrust_dirs_body[k].scale(t_net);
                let arm = self.aux_nozzle_positions_body[k] - cg_body;
                f_body = f_body + fk;
                t_body = t_body + arm.cross(fk);
            } else {
                self.aux_net_thrust_n[k] = 0.0;
            }
        }

        if self.tanks.all_empty() {
            self.commanded_throttle = [0.0; MAX_MAIN_ENGINES];
        }

        PropulsionOutput {
            force_body: f_body,
            torque_body: t_body,
            force_local: orientation.body_to_local(f_body),
            torque_local: orientation.body_to_local(t_body),
            total_net_thrust_n: total_net_thrust,
            total_vac_thrust_n: total_vac_thrust,
            total_raw_thrust_n: total_net_thrust,
            remaining_propellant_kg: self.tanks.total_fuel_mass_kg(),
            total_mass_kg: self.total_mass_kg(),
            tank_mass_burned_kg: tank_burned,
            main_nozzle_flows: main_flows,
            aux_nozzle_flows: aux_flows,
        }
    }
}

//Actuador genérico de control de actitud por torque (RCS) con tanque propio y límites por eje
#[derive(Debug, Clone, Copy)]
pub struct TorqueRcs {
    pub enabled: bool,
    pub max_torque_roll_n_m: f64,
    pub max_torque_pitch_yaw_n_m: f64,
    pub isp_s: f64,
    pub moment_arm_m: f64,
    pub propellant_used_kg: f64,
    pub fuel_remaining_kg: f64,
    pub last_torque_body: Vec3Body,
}

impl TorqueRcs {
    pub const fn new(
        max_torque_roll_n_m: f64,
        max_torque_pitch_yaw_n_m: f64,
        fuel_remaining_kg: f64,
        isp_s: f64,
        moment_arm_m: f64,
    ) -> Self {
        Self {
            enabled: true,
            max_torque_roll_n_m,
            max_torque_pitch_yaw_n_m,
            isp_s,
            moment_arm_m,
            propellant_used_kg: 0.0,
            fuel_remaining_kg,
            last_torque_body: Vec3Body::zero(),
        }
    }

    pub const fn disabled() -> Self {
        Self {
            enabled: false,
            max_torque_roll_n_m: 0.0,
            max_torque_pitch_yaw_n_m: 0.0,
            isp_s: 200.0,
            moment_arm_m: 1.0,
            propellant_used_kg: 0.0,
            fuel_remaining_kg: 0.0,
            last_torque_body: Vec3Body::zero(),
        }
    }

    pub fn step_rate_damping(
        &mut self,
        omega_body: Vec3Body,
        roll_error_rad: f64,
        dt_s: f64,
    ) -> Vec3Body {
        if !self.enabled || dt_s <= 0.0 || self.fuel_remaining_kg <= 0.0 {
            self.last_torque_body = Vec3Body::zero();
            return Vec3Body::zero();
        }
        let tx = (-1_800.0 * roll_error_rad - 1_400.0 * omega_body.x())
            .clamp(-self.max_torque_roll_n_m, self.max_torque_roll_n_m);
        let ty = (-2_200.0 * omega_body.y())
            .clamp(-self.max_torque_pitch_yaw_n_m, self.max_torque_pitch_yaw_n_m);
        let tz = (-2_200.0 * omega_body.z())
            .clamp(-self.max_torque_pitch_yaw_n_m, self.max_torque_pitch_yaw_n_m);

        self.apply_torque_and_burn(Vec3Body::new(tx, ty, tz), dt_s)
    }

    //Aplica un comando de torque externo respetando límites de actuador y consumo de propelente
    pub fn step_torque_command(&mut self, torque_cmd_body: Vec3Body, dt_s: f64) -> Vec3Body {
        if !self.enabled || dt_s <= 0.0 || self.fuel_remaining_kg <= 0.0 {
            self.last_torque_body = Vec3Body::zero();
            return Vec3Body::zero();
        }
        let clamped = Vec3Body::new(
            torque_cmd_body
                .x()
                .clamp(-self.max_torque_roll_n_m, self.max_torque_roll_n_m),
            torque_cmd_body
                .y()
                .clamp(-self.max_torque_pitch_yaw_n_m, self.max_torque_pitch_yaw_n_m),
            torque_cmd_body
                .z()
                .clamp(-self.max_torque_pitch_yaw_n_m, self.max_torque_pitch_yaw_n_m),
        );
        self.apply_torque_and_burn(clamped, dt_s)
    }

    //Proyecta el torque aplicado en BODY sobre 4 módulos perimetrales de 2 toberas (8 canales)
    #[inline]
    pub fn thruster_duties(&self) -> [f32; MAX_AUX_THRUSTERS] {
        let mut duties = [0.0_f32; MAX_AUX_THRUSTERS];
        if !self.enabled || self.fuel_remaining_kg <= 0.0 {
            return duties;
        }
        let nx = (self.last_torque_body.x() / self.max_torque_roll_n_m.max(1.0)).clamp(-1.0, 1.0);
        let ny =
            (self.last_torque_body.y() / self.max_torque_pitch_yaw_n_m.max(1.0)).clamp(-1.0, 1.0);
        let nz =
            (self.last_torque_body.z() / self.max_torque_pitch_yaw_n_m.max(1.0)).clamp(-1.0, 1.0);
        if nx.abs() < 0.012 && ny.abs() < 0.012 && nz.abs() < 0.012 {
            return duties;
        }

        //Signos (cosA, sinA) de 4 módulos en 45°, 135°, 225° y 315°
        const POD_SIGN: [(f64, f64); 4] = [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)];
        for (pod, &(cos_s, sin_s)) in POD_SIGN.iter().enumerate() {
            let pitch_c = (ny * sin_s).max(0.0);
            let yaw_c = (-nz * cos_s).max(0.0);
            let att_c = (pitch_c + yaw_c) * 0.85;

            let d0 = (nx.max(0.0) + att_c).clamp(0.0, 1.0);
            let d1 = ((-nx).max(0.0) + att_c).clamp(0.0, 1.0);
            duties[pod * 2] = if d0 >= 0.015 { d0 as f32 } else { 0.0 };
            duties[pod * 2 + 1] = if d1 >= 0.015 { d1 as f32 } else { 0.0 };
        }
        duties
    }

    #[inline]
    fn apply_torque_and_burn(&mut self, torque_body: Vec3Body, dt_s: f64) -> Vec3Body {
        let arm = self.moment_arm_m.max(1e-3);
        let equivalent_thrust =
            (torque_body.x().abs() + torque_body.y().abs() + torque_body.z().abs()) / arm;
        if equivalent_thrust <= 1e-6 {
            self.last_torque_body = Vec3Body::zero();
            return Vec3Body::zero();
        }
        let m_dot = equivalent_thrust / (self.isp_s.max(1.0) * STANDARD_GRAVITY_M_S2);
        let dm_req = m_dot * dt_s;
        let frac = if dm_req > self.fuel_remaining_kg {
            (self.fuel_remaining_kg / dm_req.max(1e-12)).clamp(0.0, 1.0)
        } else {
            1.0
        };
        let actual_dm = (dm_req * frac).min(self.fuel_remaining_kg);
        self.fuel_remaining_kg = (self.fuel_remaining_kg - actual_dm).max(0.0);
        self.propellant_used_kg += actual_dm;
        let applied = torque_body.scale(frac);
        self.last_torque_body = applied;
        applied
    }
}

impl Default for TorqueRcs {
    fn default() -> Self {
        Self::disabled()
    }
}
