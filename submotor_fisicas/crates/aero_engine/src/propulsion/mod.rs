//Subsistemas de propulsión Mars 2020: 8 MR-80B (MLE), 8 MR-107U (DRCS), válvulas, blowdown y contrapresión.

pub mod blowdown;
pub mod cables;
pub mod psi;
pub mod valves;

use core::f64::consts::FRAC_PI_4;

use crate::config::EARTH_G0_M_S2;
use crate::mass::jet_damping::NozzleMassFlow;
use crate::mass::MassPropertiesManager;
use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use crate::propulsion::blowdown::{PropellantTankBank, PROPELLANT_TANK_COUNT};
use crate::propulsion::valves::{DrcsValve, MleValve};

//Impulso axial combinado de los 9 resortes pirotécnicos del escudo térmico (perseverance.md §1 y PLAN.md §9 I3)
pub const HEATSHIELD_SEPARATION_IMPULSE_N_S: f64 = 770.0;
pub const HEATSHIELD_MASS_KG: f64 = 440.0;
pub const BACKSHELL_MASS_KG: f64 = 349.0;

//Especificaciones reales de los 8 motores Aerojet Rocketdyne MR-80B (MLE) del Skycrane (PLAN_MASA.md §2.4)
pub const MR80B_ENGINE_COUNT: usize = 8;
pub const MR80B_MAX_THRUST_N: f64 = 3_310.0;
pub const MR80B_MIN_ACTIVE_THRUST_N: f64 = 400.0;
pub const MR80B_MIN_THROTTLE: f64 = MR80B_MIN_ACTIVE_THRUST_N / MR80B_MAX_THRUST_N;
pub const MR80B_CANT_ANGLE_DEG: f64 = 22.5;
pub const MR80B_ISP_S: f64 = 215.0;
pub const MR80B_EXIT_AREA_M2: f64 = 0.02835;

pub const SKYCRANE_DRY_MASS_KG: f64 = 1_070.0;
pub const SKYCRANE_INITIAL_PROPELLANT_KG: f64 = 400.0;

//Especificaciones de los 8 propulsores DRCS (Aerojet MR-107U, ~300 N c/u, Isp = 220 s)
pub const DRCS_THRUSTER_COUNT: usize = 8;
pub const RCS_THRUSTER_FORCE_N: f64 = 300.0;
pub const RCS_ISP_S: f64 = 220.0;
pub const DRCS_EXIT_AREA_M2: f64 = 0.00152;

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
    pub mle_nozzle_flows: [NozzleMassFlow; MR80B_ENGINE_COUNT],
    pub drcs_nozzle_flows: [NozzleMassFlow; DRCS_THRUSTER_COUNT],
}

impl PropulsionOutput {
    //Reporta el consumo de hidracina por tanque directamente al MassPropertiesManager (único dueño hacia Rapier)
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

//Sistema completo de propulsión: 8 MR-80B + 8 DRCS + válvulas + blowdown politrópico + contrapresión P_inf
#[derive(Debug, Clone)]
pub struct PropulsionSystem {
    mle_nozzle_positions_body: [Vec3Body; MR80B_ENGINE_COUNT],
    mle_thrust_dirs_body: [Vec3Body; MR80B_ENGINE_COUNT],
    drcs_nozzle_positions_body: [Vec3Body; DRCS_THRUSTER_COUNT],
    drcs_thrust_dirs_body: [Vec3Body; DRCS_THRUSTER_COUNT],
    //Comando normalizado [0.0, 1.0] expuesto públicamente para el detector de Touchdown del GNC
    pub commanded_throttle: [f64; MR80B_ENGINE_COUNT],
    pub commanded_drcs: [bool; DRCS_THRUSTER_COUNT],
    mle_valves: [MleValve; MR80B_ENGINE_COUNT],
    drcs_valves: [DrcsValve; DRCS_THRUSTER_COUNT],
    mle_net_thrust_n: [f64; MR80B_ENGINE_COUNT],
    drcs_net_thrust_n: [f64; DRCS_THRUSTER_COUNT],
    mle_operational_mask: u8,
    mle_gnc_enable_mask: u8,
    engines_enabled: bool,
    drcs_enabled: bool,
    dry_mass_kg: f64,
    pub tanks: PropellantTankBank,
    vertical_thrust_integral_n: f64,
}

pub type SkycranePropulsion = PropulsionSystem;

impl PropulsionSystem {
    pub fn mars2020() -> Self {
        Self::mars2020_with_propellant(SKYCRANE_INITIAL_PROPELLANT_KG)
    }

    pub fn mars2020_with_propellant(initial_propellant_kg: f64) -> Self {
        Self::with_cant_and_propellant(
            MR80B_CANT_ANGLE_DEG,
            SKYCRANE_DRY_MASS_KG,
            initial_propellant_kg,
        )
    }

    //Configuración con ángulo de inclinación arbitrario (0° para cohete axial puro en S5, 22.5° para Mars 2020)
    pub fn with_cant_and_propellant(
        cant_angle_deg: f64,
        dry_mass_kg: f64,
        initial_propellant_kg: f64,
    ) -> Self {
        let cant = cant_angle_deg.to_radians();
        let sin_c = cant.sin();
        let cos_c = cant.cos();

        //8 motores MR-80B en 4 esquinas diagonales octogonales (radio 1.42 m, cant 22.5° hacia afuera)
        let mut mle_pos = [Vec3Body::zero(); MR80B_ENGINE_COUNT];
        let mut mle_dirs = [Vec3Body::zero(); MR80B_ENGINE_COUNT];
        for pair in 0..4 {
            let base_az = FRAC_PI_4 + (pair as f64) * (2.0 * FRAC_PI_4);
            for sub in 0..2 {
                let idx = pair * 2 + sub;
                let az_offset = if sub == 0 { -0.09 } else { 0.09 };
                let az = base_az + az_offset;
                let rx = 1.42 * az.cos();
                let rz = 1.42 * az.sin();
                mle_pos[idx] = Vec3Body::new(rx, 0.0, rz);
                mle_dirs[idx] = Vec3Body::new(-sin_c * az.cos(), cos_c, -sin_c * az.sin());
            }
        }

        //8 propulsores DRCS MR-107U en 4 pods perimetrales (radio 2.05 m, pares tangenciales/axiales)
        let mut drcs_pos = [Vec3Body::zero(); DRCS_THRUSTER_COUNT];
        let mut drcs_dirs = [Vec3Body::zero(); DRCS_THRUSTER_COUNT];
        let drcs_cant = 35.0_f64.to_radians();
        let (sin_d, cos_d) = drcs_cant.sin_cos();
        for pod in 0..4 {
            let phi = FRAC_PI_4 + (pod as f64) * (2.0 * FRAC_PI_4);
            let (sp, cp) = phi.sin_cos();
            let p_pod = Vec3Body::new(-1.15, 2.05 * cp, 2.05 * sp);
            //Vector tangencial unitario alrededor de +X_body
            let e_tan = Vec3Body::new(0.0, -sp, cp);

            drcs_pos[pod * 2] = p_pod;
            drcs_dirs[pod * 2] = Vec3Body::new(
                sin_d,
                cos_d * e_tan.y(),
                cos_d * e_tan.z(),
            );

            drcs_pos[pod * 2 + 1] = p_pod;
            drcs_dirs[pod * 2 + 1] = Vec3Body::new(
                sin_d,
                -cos_d * e_tan.y(),
                -cos_d * e_tan.z(),
            );
        }

        let tanks = PropellantTankBank::mars2020_with_total_fuel(initial_propellant_kg);
        let dry = dry_mass_kg.max(1.0);
        let init_hover_weight_n = (dry + tanks.total_fuel_mass_kg() + 1_025.0) * 3.720_76;

        Self {
            mle_nozzle_positions_body: mle_pos,
            mle_thrust_dirs_body: mle_dirs,
            drcs_nozzle_positions_body: drcs_pos,
            drcs_thrust_dirs_body: drcs_dirs,
            commanded_throttle: [0.0; MR80B_ENGINE_COUNT],
            commanded_drcs: [false; DRCS_THRUSTER_COUNT],
            mle_valves: [MleValve::mr80b(); MR80B_ENGINE_COUNT],
            drcs_valves: [DrcsValve::mr107u(); DRCS_THRUSTER_COUNT],
            mle_net_thrust_n: [0.0; MR80B_ENGINE_COUNT],
            drcs_net_thrust_n: [0.0; DRCS_THRUSTER_COUNT],
            mle_operational_mask: 0xFF,
            mle_gnc_enable_mask: 0xFF,
            engines_enabled: false,
            drcs_enabled: false,
            dry_mass_kg: dry,
            tanks,
            vertical_thrust_integral_n: init_hover_weight_n,
        }
    }

    #[inline]
    pub fn set_engines_enabled(&mut self, enabled: bool) {
        self.engines_enabled = enabled;
        if !enabled {
            self.commanded_throttle = [0.0; MR80B_ENGINE_COUNT];
        }
    }

    #[inline]
    pub fn set_drcs_enabled(&mut self, enabled: bool) {
        self.drcs_enabled = enabled;
        if !enabled {
            self.commanded_drcs = [false; DRCS_THRUSTER_COUNT];
        }
    }

    //Permite desactivar individualmente un motor MLE (ej. escenario Engine-Out SI3)
    #[inline]
    pub fn set_mle_operational(&mut self, engine_index: usize, operational: bool) {
        if engine_index >= MR80B_ENGINE_COUNT {
            return;
        }
        if operational {
            self.mle_operational_mask |= 1u8 << engine_index;
        } else {
            self.mle_operational_mask &= !(1u8 << engine_index);
            self.commanded_throttle[engine_index] = 0.0;
        }
    }

    #[inline]
    pub fn is_mle_operational(&self, engine_index: usize) -> bool {
        engine_index < MR80B_ENGINE_COUNT && (self.mle_operational_mask & (1u8 << engine_index)) != 0
    }

    //Selecciona qué motores MLE habilita el GNC (ej. 0xFF para 8 MLE o 0x55 para 4 MLE en ConstVel)
    #[inline]
    pub fn set_mle_gnc_enable_mask(&mut self, mask: u8) {
        self.mle_gnc_enable_mask = mask;
        for i in 0..MR80B_ENGINE_COUNT {
            if (mask & (1u8 << i)) == 0 {
                self.commanded_throttle[i] = 0.0;
            }
        }
    }

    #[inline]
    pub fn effective_mle_mask(&self) -> u8 {
        self.mle_operational_mask & self.mle_gnc_enable_mask
    }

    #[inline]
    pub fn is_mle_active(&self, engine_index: usize) -> bool {
        engine_index < MR80B_ENGINE_COUNT && (self.effective_mle_mask() & (1u8 << engine_index)) != 0
    }

    #[inline]
    pub fn mle_actual_throttles(&self) -> [f64; MR80B_ENGINE_COUNT] {
        let mut out = [0.0_f64; MR80B_ENGINE_COUNT];
        for i in 0..MR80B_ENGINE_COUNT {
            out[i] = self.mle_valves[i].actual_throttle();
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
    pub fn mle_nozzle_positions_body(&self) -> &[Vec3Body; MR80B_ENGINE_COUNT] {
        &self.mle_nozzle_positions_body
    }

    #[inline]
    pub fn mle_thrust_dirs_body(&self) -> &[Vec3Body; MR80B_ENGINE_COUNT] {
        &self.mle_thrust_dirs_body
    }

    #[inline]
    pub fn mle_net_thrusts_n(&self) -> &[f64; MR80B_ENGINE_COUNT] {
        &self.mle_net_thrust_n
    }

    #[inline]
    pub fn mle_max_available_thrust_n(&self) -> f64 {
        MR80B_MAX_THRUST_N * self.tanks.mle_thrust_scale()
    }

    #[inline]
    pub fn drcs_max_available_thrust_n(&self) -> f64 {
        RCS_THRUSTER_FORCE_N * self.tanks.drcs_thrust_scale()
    }

    #[inline]
    pub fn mean_commanded_throttle(&self) -> f64 {
        let mut sum = 0.0;
        let mut active = 0usize;
        for i in 0..MR80B_ENGINE_COUNT {
            if self.is_mle_operational(i) {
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

    //Umbral dinámico de throttle para detección GNC de Touchdown (descarga de los 1,025 kg del rover)
    #[inline]
    pub fn gnc_touchdown_throttle_threshold(&self, gravity_m_s2: f64) -> f64 {
        let cant_cos = MR80B_CANT_ANGLE_DEG.to_radians().cos();
        let t_max_avail = self.mle_max_available_thrust_n().max(MR80B_MIN_ACTIVE_THRUST_N);
        //Corresponde al peso del Skycrane más <34% del peso del rover (descarga >66% en suelo)
        ((self.total_mass_kg() + 345.0) * gravity_m_s2.max(0.1))
            / ((MR80B_ENGINE_COUNT as f64) * cant_cos * t_max_avail)
    }

    //Asigna comandos normalizados [0.0, 1.0] respetando la banda física [12.08%, 100%] de los MR-80B
    pub fn set_throttle_commands(&mut self, throttles: &[f64; MR80B_ENGINE_COUNT]) {
        if !self.engines_enabled || self.tanks.all_empty() {
            self.commanded_throttle = [0.0; MR80B_ENGINE_COUNT];
            return;
        }
        for (idx, &u) in throttles.iter().enumerate() {
            if !self.is_mle_active(idx) || !u.is_finite() || u <= 1e-4 {
                self.commanded_throttle[idx] = 0.0;
            } else {
                self.commanded_throttle[idx] = u.clamp(MR80B_MIN_THROTTLE, 1.0);
            }
        }
    }

    //Asigna comandos en Newtons escalándolos respecto al empuje máximo disponible bajo blowdown actual
    pub fn set_engine_thrust_commands(&mut self, cmds_n: &[f64; MR80B_ENGINE_COUNT]) {
        let t_max_avail = self.mle_max_available_thrust_n();
        if !self.engines_enabled || t_max_avail <= 1e-6 || self.tanks.all_empty() {
            self.commanded_throttle = [0.0; MR80B_ENGINE_COUNT];
            return;
        }
        let mut throttles = [0.0_f64; MR80B_ENGINE_COUNT];
        for (i, &cmd_n) in cmds_n.iter().enumerate() {
            throttles[i] = if cmd_n <= 1.0 {
                0.0
            } else {
                (cmd_n / t_max_avail).clamp(MR80B_MIN_THROTTLE, 1.0)
            };
        }
        self.set_throttle_commands(&throttles);
    }

    //Controlador cerrado PI de descenso y actitud del Skycrane (sin leer estado tramposo de contacto del rover)
    #[allow(clippy::too_many_arguments)]
    pub fn command_guidance(
        &mut self,
        orientation: QuatBodyToLocal,
        vel_local: Vec3Local,
        omega_body: Vec3Body,
        target_vertical_vel_m_s: f64,
        gravity_m_s2: f64,
        flyaway_direction_local: Option<Vec3Local>,
        dt_s: f64,
    ) {
        //Corta comandos MLE si los motores están deshabilitados, sin propelente o sin empuje disponible
        let t_max_avail = self.mle_max_available_thrust_n();
        if !self.engines_enabled
            || self.tanks.all_empty()
            || !t_max_avail.is_finite()
            || t_max_avail <= 1e-6
        {
            self.commanded_throttle = [0.0; MR80B_ENGINE_COUNT];
            return;
        }
        let cant_cos = MR80B_CANT_ANGLE_DEG.to_radians().cos();

        if let Some(fly_dir) = flyaway_direction_local {
            let horiz = Vec3Local::new(fly_dir.x(), 0.0, fly_dir.z())
                .try_normalize()
                .unwrap_or(Vec3Local::new(-0.7071, 0.0, -0.7071));
            let desired_up = Vec3Local::new(horiz.x() * 0.38, 1.0, horiz.z() * 0.38)
                .try_normalize()
                .unwrap_or(Vec3Local::new(0.0, 1.0, 0.0));
            let current_up = orientation.body_to_local(Vec3Body::new(0.0, 1.0, 0.0));
            let err_axis_local = current_up.cross(desired_up);
            let err_body = orientation.local_to_body(err_axis_local);

            //Acota el límite inferior al máximo disponible en blowdown severo para evitar pánico en clamp
            let max_base = t_max_avail * 0.90;
            let min_base = MR80B_MIN_ACTIVE_THRUST_N.min(max_base);
            let base_per_engine =
                ((self.total_mass_kg() * (gravity_m_s2 + 6.5)) / (8.0 * cant_cos))
                    .clamp(min_base, max_base);
            let tau_cmd = err_body.scale(5_500.0) - omega_body.scale(2_600.0);
            self.mix_thrust_and_torque(base_per_engine, tau_cmd, t_max_avail);
            return;
        }

        //Control vertical PI puro sobre error de velocidad vertical: al apoyar el rover reduce throttle solo
        let dt = dt_s.max(0.0);
        let vy_err = target_vertical_vel_m_s - vel_local.y();
        self.vertical_thrust_integral_n =
            (self.vertical_thrust_integral_n + 16_500.0 * vy_err * dt).clamp(1_200.0, 24_000.0);

        let min_cluster_vert = 8.0 * MR80B_MIN_ACTIVE_THRUST_N * cant_cos;
        let f_vert_needed = (self.vertical_thrust_integral_n + 11_500.0 * vy_err).max(min_cluster_vert);
        let max_base = t_max_avail;
        let min_base = MR80B_MIN_ACTIVE_THRUST_N.min(max_base);
        let base_per_engine = (f_vert_needed / (8.0 * cant_cos)).clamp(min_base, max_base);

        let ax_cmd = (-1.2 * vel_local.x()).clamp(-1.2, 1.2);
        let az_cmd = (-1.2 * vel_local.z()).clamp(-1.2, 1.2);
        let desired_up = Vec3Local::new(ax_cmd / gravity_m_s2.max(1.0), 1.0, az_cmd / gravity_m_s2.max(1.0))
            .try_normalize()
            .unwrap_or(Vec3Local::new(0.0, 1.0, 0.0));
        let current_up = orientation.body_to_local(Vec3Body::new(0.0, 1.0, 0.0));
        let att_err_body = orientation.local_to_body(current_up.cross(desired_up));
        let tau_cmd = att_err_body.scale(9_500.0) - omega_body.scale(4_200.0);

        self.mix_thrust_and_torque(base_per_engine, tau_cmd, t_max_avail);
    }

    fn mix_thrust_and_torque(&mut self, base_per_engine_n: f64, tau_cmd_body: Vec3Body, t_max_avail: f64) {
        if !t_max_avail.is_finite() || t_max_avail <= 1e-6 {
            self.commanded_throttle = [0.0; MR80B_ENGINE_COUNT];
            return;
        }
        let min_thrust = MR80B_MIN_ACTIVE_THRUST_N.min(t_max_avail);
        let mut cmds = [0.0_f64; MR80B_ENGINE_COUNT];
        for i in 0..MR80B_ENGINE_COUNT {
            let r = self.mle_nozzle_positions_body[i];
            let d = self.mle_thrust_dirs_body[i];
            let moment_arm = r.cross(d);
            let delta_f = (moment_arm.dot(tau_cmd_body)) * 0.22;
            cmds[i] = (base_per_engine_n + delta_f).clamp(min_thrust, t_max_avail);
        }
        self.set_engine_thrust_commands(&cmds);
    }

    //Paso simplificado en vacío con CG centrado (atajo compatible)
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
        let mut mle_flows = [NozzleMassFlow::new(Vec3Body::zero(), 0.0); MR80B_ENGINE_COUNT];
        let mut drcs_flows = [NozzleMassFlow::new(Vec3Body::zero(), 0.0); DRCS_THRUSTER_COUNT];

        for i in 0..MR80B_ENGINE_COUNT {
            mle_flows[i].pos_body = self.mle_nozzle_positions_body[i];
        }
        for k in 0..DRCS_THRUSTER_COUNT {
            drcs_flows[k].pos_body = self.drcs_nozzle_positions_body[k];
        }

        let mut f_body = Vec3Body::zero();
        let mut t_body = Vec3Body::zero();
        let mut total_vac_thrust = 0.0;
        let mut total_net_thrust = 0.0;

        //1. Evaluación de los 8 motores principales MR-80B (MLE)
        let t_max_mle = self.mle_max_available_thrust_n();
        let mle_has_fuel = !self.tanks.all_empty() && t_max_mle > 0.0;
        let mut mle_vac_thrusts = [0.0_f64; MR80B_ENGINE_COUNT];
        let mut mle_mdots = [0.0_f64; MR80B_ENGINE_COUNT];
        let mut mle_total_mdot_req = 0.0;

        for i in 0..MR80B_ENGINE_COUNT {
            let u_cmd = if self.engines_enabled && mle_has_fuel && self.is_mle_active(i) {
                self.commanded_throttle[i]
            } else {
                0.0
            };
            let u_act = self.mle_valves[i].step(u_cmd, dt);
            if mle_has_fuel && u_act > 0.0 {
                let t_vac = u_act * t_max_mle;
                let mdot = t_vac / (MR80B_ISP_S * EARTH_G0_M_S2);
                mle_vac_thrusts[i] = t_vac;
                mle_mdots[i] = mdot;
                mle_total_mdot_req += mdot;
            }
        }

        let mle_dm_req = mle_total_mdot_req * dt;
        let (mle_drained_tanks, mle_actual_dm) = if mle_dm_req > 0.0 {
            self.tanks.drain_mle_manifold(mle_dm_req)
        } else {
            ([0.0; PROPELLANT_TANK_COUNT], 0.0)
        };
        for k in 0..PROPELLANT_TANK_COUNT {
            tank_burned[k] += mle_drained_tanks[k];
        }

        let mle_supply_frac = if mle_dm_req > 1e-15 {
            (mle_actual_dm / mle_dm_req).clamp(0.0, 1.0)
        } else if mle_has_fuel && dt == 0.0 {
            1.0
        } else {
            0.0
        };

        for i in 0..MR80B_ENGINE_COUNT {
            if mle_vac_thrusts[i] > 0.0 && mle_supply_frac > 0.0 {
                let eff_t_vac = mle_vac_thrusts[i] * mle_supply_frac;
                let eff_mdot = mle_mdots[i] * mle_supply_frac;
                let t_net = (eff_t_vac - p_inf * MR80B_EXIT_AREA_M2 * mle_supply_frac).max(0.0);

                self.mle_net_thrust_n[i] = t_net;
                mle_flows[i].mass_flow_kg_s = eff_mdot;
                total_vac_thrust += eff_t_vac;
                total_net_thrust += t_net;

                let fi = self.mle_thrust_dirs_body[i].scale(t_net);
                let arm = self.mle_nozzle_positions_body[i] - cg_body;
                f_body = f_body + fi;
                t_body = t_body + arm.cross(fi);
            } else {
                self.mle_net_thrust_n[i] = 0.0;
            }
        }

        //2. Evaluación de los 8 propulsores DRCS MR-107U (alimentación asimétrica desde el Tanque 1)
        let t_max_drcs = self.drcs_max_available_thrust_n();
        let drcs_has_fuel = !self.tanks.tanks[blowdown::DRCS_FEED_TANK_INDEX].is_empty() && t_max_drcs > 0.0;
        let mut drcs_vac_thrusts = [0.0_f64; DRCS_THRUSTER_COUNT];
        let mut drcs_duties = [0.0_f64; DRCS_THRUSTER_COUNT];
        let mut drcs_mdots = [0.0_f64; DRCS_THRUSTER_COUNT];
        let mut drcs_total_mdot_req = 0.0;

        for k in 0..DRCS_THRUSTER_COUNT {
            let cmd_on = self.drcs_enabled && drcs_has_fuel && self.commanded_drcs[k];
            let duty = self.drcs_valves[k].step(cmd_on, dt);
            if drcs_has_fuel && duty > 0.0 {
                let t_vac = duty * t_max_drcs;
                let mdot = t_vac / (RCS_ISP_S * EARTH_G0_M_S2);
                drcs_duties[k] = duty;
                drcs_vac_thrusts[k] = t_vac;
                drcs_mdots[k] = mdot;
                drcs_total_mdot_req += mdot;
            }
        }

        let drcs_dm_req = drcs_total_mdot_req * dt;
        let drcs_actual_dm = if drcs_dm_req > 0.0 {
            self.tanks.drain_drcs_tank1(drcs_dm_req)
        } else {
            0.0
        };
        tank_burned[blowdown::DRCS_FEED_TANK_INDEX] += drcs_actual_dm;

        let drcs_supply_frac = if drcs_dm_req > 1e-15 {
            (drcs_actual_dm / drcs_dm_req).clamp(0.0, 1.0)
        } else if drcs_has_fuel && dt == 0.0 {
            1.0
        } else {
            0.0
        };

        for k in 0..DRCS_THRUSTER_COUNT {
            if drcs_vac_thrusts[k] > 0.0 && drcs_supply_frac > 0.0 {
                let eff_t_vac = drcs_vac_thrusts[k] * drcs_supply_frac;
                let eff_mdot = drcs_mdots[k] * drcs_supply_frac;
                let eff_open = drcs_duties[k] * drcs_supply_frac;
                let t_net = (eff_t_vac - p_inf * DRCS_EXIT_AREA_M2 * eff_open).max(0.0);

                self.drcs_net_thrust_n[k] = t_net;
                drcs_flows[k].mass_flow_kg_s = eff_mdot;
                total_vac_thrust += eff_t_vac;
                total_net_thrust += t_net;

                let fk = self.drcs_thrust_dirs_body[k].scale(t_net);
                let arm = self.drcs_nozzle_positions_body[k] - cg_body;
                f_body = f_body + fk;
                t_body = t_body + arm.cross(fk);
            } else {
                self.drcs_net_thrust_n[k] = 0.0;
            }
        }

        //Si todos los tanques llegaron a cero, corta comandos MLE inmediatamente
        if self.tanks.all_empty() {
            self.commanded_throttle = [0.0; MR80B_ENGINE_COUNT];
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
            mle_nozzle_flows: mle_flows,
            drcs_nozzle_flows: drcs_flows,
        }
    }
}

//Controlador RCS del backshell durante entrada atmosférica con tanques propios de hidracina (MR-107U)
pub const BACKSHELL_RCS_INITIAL_FUEL_KG: f64 = 70.0;

#[derive(Debug, Clone, Copy)]
pub struct BackshellRcs {
    pub enabled: bool,
    pub max_torque_roll_n_m: f64,
    pub max_torque_pitch_yaw_n_m: f64,
    pub propellant_used_kg: f64,
    pub fuel_remaining_kg: f64,
    pub last_torque_body: Vec3Body,
}

impl BackshellRcs {
    pub const fn mars2020() -> Self {
        Self {
            enabled: true,
            max_torque_roll_n_m: 1_260.0,
            max_torque_pitch_yaw_n_m: 2_520.0,
            propellant_used_kg: 0.0,
            fuel_remaining_kg: BACKSHELL_RCS_INITIAL_FUEL_KG,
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

    //Aplica un comando de torque emitido por el GNC respetando límites MR-107U y consumo real (Isp=220 s)
    pub fn step_gnc_torque(&mut self, torque_cmd_body: Vec3Body, dt_s: f64) -> Vec3Body {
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

    //Proyecta el torque aplicado en BODY sobre las 8 toberas MR-107U del backshell (4 pods x 2)
    #[inline]
    pub fn thruster_duties(&self) -> [f32; DRCS_THRUSTER_COUNT] {
        let mut duties = [0.0_f32; DRCS_THRUSTER_COUNT];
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

        //Signos (cosA, sinA) de los 4 pods en 45°, 135°, 225°, 315° del backshell
        const POD_SIGN: [(f64, f64); 4] = [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)];
        for (pod, &(cos_s, sin_s)) in POD_SIGN.iter().enumerate() {
            let pitch_c = (ny * sin_s).max(0.0);
            let yaw_c = (-nz * cos_s).max(0.0);
            let att_c = (pitch_c + yaw_c) * 0.85;

            //sub=0 (s=-1) genera +Tx (alabeo positivo); sub=1 (s=+1) genera -Tx (alabeo negativo)
            let d0 = (nx.max(0.0) + att_c).clamp(0.0, 1.0);
            let d1 = ((-nx).max(0.0) + att_c).clamp(0.0, 1.0);
            duties[pod * 2] = if d0 >= 0.015 { d0 as f32 } else { 0.0 };
            duties[pod * 2 + 1] = if d1 >= 0.015 { d1 as f32 } else { 0.0 };
        }
        duties
    }

    #[inline]
    fn apply_torque_and_burn(&mut self, torque_body: Vec3Body, dt_s: f64) -> Vec3Body {
        let equivalent_thrust =
            (torque_body.x().abs() + torque_body.y().abs() + torque_body.z().abs()) / 2.1;
        if equivalent_thrust <= 1e-6 {
            self.last_torque_body = Vec3Body::zero();
            return Vec3Body::zero();
        }
        let m_dot = equivalent_thrust / (RCS_ISP_S * EARTH_G0_M_S2);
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
