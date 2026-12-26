//Pool multi-cuerpo de propulsión (motores y tanques indexados por body_id y mass_id, Zero-Heap en step()).

use rapier3d_f64::prelude::{ColliderSet, RigidBodyHandle, RigidBodySet};

use crate::config::STANDARD_GRAVITY_M_S2;
use crate::mass::jet_damping::NozzleMassFlow;
use crate::mass::pool::{MassPropertiesPool, MAX_MASS_BODIES};
use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use crate::propulsion::blowdown::{PolytropicTank, PROPELLANT_TANK_COUNT};
use crate::propulsion::valves::{ProportionalValve, SolenoidPulseValve};
use crate::propulsion::{PropulsionConfig, MAX_AUX_THRUSTERS, MAX_MAIN_ENGINES};

//Capacidades fijas en stack para operación multi-etapa simultánea
pub const MAX_POOL_TANKS: usize = 16;
pub const MAX_POOL_ENGINES: usize = 32;
pub const MAX_POOL_BODIES: usize = MAX_MASS_BODIES;

//Tipo de válvula de actuador con despacho estático sin indirección dinámica
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum EngineValve {
    Proportional(ProportionalValve),
    Solenoid(SolenoidPulseValve),
}

impl EngineValve {
    #[inline]
    pub const fn proportional(tau_s: f64) -> Self {
        Self::Proportional(ProportionalValve::new(tau_s))
    }

    #[inline]
    pub const fn solenoid(min_pulse_width_s: f64) -> Self {
        Self::Solenoid(SolenoidPulseValve::new(min_pulse_width_s))
    }

    #[inline]
    pub fn step(&mut self, u_cmd: f64, dt_s: f64) -> f64 {
        match self {
            Self::Proportional(v) => v.step(u_cmd, dt_s),
            Self::Solenoid(v) => v.step(u_cmd > 0.5, dt_s),
        }
    }

    #[inline]
    pub fn actual_duty(&self) -> f64 {
        match self {
            Self::Proportional(v) => v.actual_throttle(),
            Self::Solenoid(v) => {
                if v.is_open() {
                    1.0
                } else {
                    0.0
                }
            }
        }
    }

    #[inline]
    pub fn reset(&mut self) {
        match self {
            Self::Proportional(v) => v.reset(),
            Self::Solenoid(v) => v.reset(),
        }
    }
}

//Descriptor de alta de un tanque de propelente asociado a un cuerpo y slot de submasa
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TankSpec {
    pub body_id: u16,
    pub mass_id: u16,
    pub submass_slot: u8,
    pub tank: PolytropicTank,
}

//Entrada activa de un tanque dentro de PropulsionPool
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropellantTankEntry {
    pub body_id: u16,
    pub mass_id: u16,
    pub submass_slot: u8,
    pub tank: PolytropicTank,
    pub active: bool,
}

impl PropellantTankEntry {
    #[inline]
    fn inactive() -> Self {
        Self {
            body_id: 0,
            mass_id: 0,
            submass_slot: 0,
            tank: PolytropicTank::new(Vec3Body::zero(), 0.1, 1e-3, 1.0, 0.0, 1_000.0, 1.0),
            active: false,
        }
    }
}

//Descriptor de alta de un motor o propulsor asociado a body_id, mass_id y máscara de tanques
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EngineSpec {
    pub body_id: u16,
    pub mass_id: u16,
    pub rb_handle: RigidBodyHandle,
    pub tank_mask: u16,
    pub nozzle_pos_body: Vec3Body,
    pub thrust_dir_body: Vec3Body,
    pub max_thrust_n: f64,
    pub min_active_thrust_n: f64,
    pub isp_s: f64,
    pub exit_area_m2: f64,
    pub valve: EngineValve,
    pub max_gimbal_rad: f64,
}

//Entrada activa de un motor individual dentro de PropulsionPool
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EngineEntry {
    pub body_id: u16,
    pub mass_id: u16,
    pub rb_handle: RigidBodyHandle,
    pub tank_mask: u16,
    pub nozzle_pos_body: Vec3Body,
    pub thrust_dir_body: Vec3Body,
    pub max_thrust_n: f64,
    pub min_active_thrust_n: f64,
    pub isp_s: f64,
    pub exit_area_m2: f64,
    pub valve: EngineValve,
    pub max_gimbal_rad: f64,
    pub commanded_throttle: f64,
    pub gimbal_rad: [f64; 2],
    pub last_vac_thrust_n: f64,
    pub last_net_thrust_n: f64,
    pub last_mass_flow_kg_s: f64,
    pub operational: bool,
    pub enabled: bool,
    pub active: bool,
}

impl EngineEntry {
    #[inline]
    fn inactive() -> Self {
        Self {
            body_id: 0,
            mass_id: 0,
            rb_handle: RigidBodyHandle::invalid(),
            tank_mask: 0,
            nozzle_pos_body: Vec3Body::zero(),
            thrust_dir_body: Vec3Body::new(0.0, 1.0, 0.0),
            max_thrust_n: 0.0,
            min_active_thrust_n: 0.0,
            isp_s: 1.0,
            exit_area_m2: 0.0,
            valve: EngineValve::proportional(0.02),
            max_gimbal_rad: 0.0,
            commanded_throttle: 0.0,
            gimbal_rad: [0.0; 2],
            last_vac_thrust_n: 0.0,
            last_net_thrust_n: 0.0,
            last_mass_flow_kg_s: 0.0,
            operational: true,
            enabled: false,
            active: false,
        }
    }

    #[inline(always)]
    pub fn min_throttle(&self) -> f64 {
        (self.min_active_thrust_n / self.max_thrust_n.max(1e-6)).clamp(0.0, 1.0)
    }

    //Dirección unitaria de empuje en marco BODY aplicando deflexión de cardán en 2 ejes si existe
    #[inline]
    pub fn effective_thrust_dir_body(&self) -> Vec3Body {
        if self.max_gimbal_rad <= 0.0
            || (self.gimbal_rad[0].abs() <= 1e-12 && self.gimbal_rad[1].abs() <= 1e-12)
        {
            return self.thrust_dir_body;
        }
        apply_two_axis_gimbal(self.thrust_dir_body, self.gimbal_rad, self.max_gimbal_rad)
    }
}

//Índices devueltos al cargar un PropulsionConfig completo en PropulsionPool
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StagePoolHandles {
    pub tank_ids: [usize; PROPELLANT_TANK_COUNT],
    pub main_engine_ids: [usize; MAX_MAIN_ENGINES],
    pub aux_engine_ids: Option<[usize; MAX_AUX_THRUSTERS]>,
}

//Resumen de cargas propulsivas acumuladas sobre un cuerpo rígido durante el paso
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyPropulsionSummary {
    pub body_id: u16,
    pub mass_id: u16,
    pub rb_handle: RigidBodyHandle,
    pub force_body: Vec3Body,
    pub torque_body: Vec3Body,
    pub force_local: Vec3Local,
    pub torque_local: Vec3Local,
    pub total_vac_thrust_n: f64,
    pub total_net_thrust_n: f64,
    pub total_mass_flow_kg_s: f64,
    pub active: bool,
}

impl BodyPropulsionSummary {
    #[inline]
    pub fn zero() -> Self {
        Self {
            body_id: 0,
            mass_id: 0,
            rb_handle: RigidBodyHandle::invalid(),
            force_body: Vec3Body::zero(),
            torque_body: Vec3Body::zero(),
            force_local: Vec3Local::zero(),
            torque_local: Vec3Local::zero(),
            total_vac_thrust_n: 0.0,
            total_net_thrust_n: 0.0,
            total_mass_flow_kg_s: 0.0,
            active: false,
        }
    }
}

//Salida en stack de un paso de PropulsionPool (Zero-Alloc)
#[derive(Debug, Clone, Copy)]
pub struct PropulsionPoolOutput {
    pub bodies: [BodyPropulsionSummary; MAX_POOL_BODIES],
    pub active_body_mask: u16,
    pub tank_mass_burned_kg: [f64; MAX_POOL_TANKS],
    pub nozzle_flows: [NozzleMassFlow; MAX_POOL_ENGINES],
    pub total_vac_thrust_n: f64,
    pub total_net_thrust_n: f64,
}

impl PropulsionPoolOutput {
    #[inline]
    pub fn zero() -> Self {
        Self {
            bodies: [BodyPropulsionSummary::zero(); MAX_POOL_BODIES],
            active_body_mask: 0,
            tank_mass_burned_kg: [0.0; MAX_POOL_TANKS],
            nozzle_flows: [NozzleMassFlow::new(Vec3Body::zero(), 0.0); MAX_POOL_ENGINES],
            total_vac_thrust_n: 0.0,
            total_net_thrust_n: 0.0,
        }
    }

    #[inline]
    pub fn reset(&mut self) {
        for b in &mut self.bodies {
            *b = BodyPropulsionSummary::zero();
        }
        self.active_body_mask = 0;
        self.tank_mass_burned_kg = [0.0; MAX_POOL_TANKS];
        for nf in &mut self.nozzle_flows {
            *nf = NozzleMassFlow::new(Vec3Body::zero(), 0.0);
        }
        self.total_vac_thrust_n = 0.0;
        self.total_net_thrust_n = 0.0;
    }

    //Recolecta los flujos másicos de toberas de un body_id en un buffer fijo para JetDampingTracker
    #[inline]
    pub fn collect_body_nozzle_flows(
        &self,
        pool: &PropulsionPool,
        body_id: u16,
        out: &mut [NozzleMassFlow; MAX_POOL_ENGINES],
    ) -> usize {
        let mut count = 0usize;
        let mut mask = pool.active_engine_mask;
        while mask != 0 {
            let e_idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if pool.engines[e_idx].body_id == body_id && self.nozzle_flows[e_idx].mass_flow_kg_s > 0.0
            {
                out[count] = self.nozzle_flows[e_idx];
                count += 1;
            }
        }
        count
    }
}

impl Default for PropulsionPoolOutput {
    fn default() -> Self {
        Self::zero()
    }
}

//Pool multi-cuerpo de tanques y motores con blowdown, válvulas, contrapresión y enlace directo a MassPropertiesPool
#[derive(Debug, Clone)]
pub struct PropulsionPool {
    tanks: [PropellantTankEntry; MAX_POOL_TANKS],
    active_tank_mask: u16,
    engines: [EngineEntry; MAX_POOL_ENGINES],
    active_engine_mask: u32,
}

impl PropulsionPool {
    pub fn new() -> Self {
        Self {
            tanks: [PropellantTankEntry::inactive(); MAX_POOL_TANKS],
            active_tank_mask: 0,
            engines: [EngineEntry::inactive(); MAX_POOL_ENGINES],
            active_engine_mask: 0,
        }
    }

    pub fn clear(&mut self) {
        self.tanks = [PropellantTankEntry::inactive(); MAX_POOL_TANKS];
        self.active_tank_mask = 0;
        self.engines = [EngineEntry::inactive(); MAX_POOL_ENGINES];
        self.active_engine_mask = 0;
    }

    //Registra un tanque en el primer slot libre devolviendo su índice 0..MAX_POOL_TANKS
    pub fn register_tank(&mut self, spec: TankSpec) -> Option<usize> {
        if self.active_tank_mask == u16::MAX || (spec.body_id as usize) >= MAX_POOL_BODIES {
            return None;
        }
        let idx = (!self.active_tank_mask).trailing_zeros() as usize;
        if idx >= MAX_POOL_TANKS {
            return None;
        }
        self.tanks[idx] = PropellantTankEntry {
            body_id: spec.body_id,
            mass_id: spec.mass_id,
            submass_slot: spec.submass_slot,
            tank: spec.tank,
            active: true,
        };
        self.active_tank_mask |= 1u16 << idx;
        Some(idx)
    }

    pub fn unregister_tank(&mut self, tank_id: usize) -> bool {
        if tank_id >= MAX_POOL_TANKS || (self.active_tank_mask & (1u16 << tank_id)) == 0 {
            return false;
        }
        self.tanks[tank_id] = PropellantTankEntry::inactive();
        self.active_tank_mask &= !(1u16 << tank_id);
        true
    }

    //Registra un motor en el primer slot libre devolviendo su índice 0..MAX_POOL_ENGINES
    pub fn register_engine(&mut self, spec: EngineSpec) -> Option<usize> {
        if self.active_engine_mask == u32::MAX || (spec.body_id as usize) >= MAX_POOL_BODIES {
            return None;
        }
        let idx = (!self.active_engine_mask).trailing_zeros() as usize;
        if idx >= MAX_POOL_ENGINES {
            return None;
        }
        let thrust_dir = spec
            .thrust_dir_body
            .try_normalize()
            .unwrap_or(Vec3Body::new(0.0, 1.0, 0.0));
        self.engines[idx] = EngineEntry {
            body_id: spec.body_id,
            mass_id: spec.mass_id,
            rb_handle: spec.rb_handle,
            tank_mask: spec.tank_mask,
            nozzle_pos_body: spec.nozzle_pos_body,
            thrust_dir_body: thrust_dir,
            max_thrust_n: spec.max_thrust_n.max(0.0),
            min_active_thrust_n: spec.min_active_thrust_n.max(0.0),
            isp_s: spec.isp_s.max(1.0),
            exit_area_m2: spec.exit_area_m2.max(0.0),
            valve: spec.valve,
            max_gimbal_rad: spec.max_gimbal_rad.max(0.0),
            commanded_throttle: 0.0,
            gimbal_rad: [0.0; 2],
            last_vac_thrust_n: 0.0,
            last_net_thrust_n: 0.0,
            last_mass_flow_kg_s: 0.0,
            operational: true,
            enabled: false,
            active: true,
        };
        self.active_engine_mask |= 1u32 << idx;
        Some(idx)
    }

    pub fn unregister_engine(&mut self, engine_id: usize) -> bool {
        if engine_id >= MAX_POOL_ENGINES || (self.active_engine_mask & (1u32 << engine_id)) == 0 {
            return false;
        }
        self.engines[engine_id] = EngineEntry::inactive();
        self.active_engine_mask &= !(1u32 << engine_id);
        true
    }

    //Carga un PropulsionConfig completo en el pool enlazando sus tanques y motores a body_id y mass_id
    #[allow(clippy::too_many_arguments)]
    pub fn register_from_propulsion_config(
        &mut self,
        body_id: u16,
        mass_id: u16,
        rb_handle: RigidBodyHandle,
        cfg: &PropulsionConfig,
        tank_slots: [usize; PROPELLANT_TANK_COUNT],
        register_aux: bool,
    ) -> Option<StagePoolHandles> {
        let needed_tanks = PROPELLANT_TANK_COUNT;
        let needed_engines = MAX_MAIN_ENGINES + if register_aux { MAX_AUX_THRUSTERS } else { 0 };
        let free_tanks = MAX_POOL_TANKS - (self.active_tank_mask.count_ones() as usize);
        let free_engines = MAX_POOL_ENGINES - (self.active_engine_mask.count_ones() as usize);
        if free_tanks < needed_tanks || free_engines < needed_engines {
            return None;
        }

        let mut tank_ids = [0usize; PROPELLANT_TANK_COUNT];
        let mut main_tank_mask = 0u16;
        for k in 0..PROPELLANT_TANK_COUNT {
            let tid = self.register_tank(TankSpec {
                body_id,
                mass_id,
                submass_slot: tank_slots[k] as u8,
                tank: cfg.tanks.tanks[k],
            })?;
            tank_ids[k] = tid;
            main_tank_mask |= 1u16 << tid;
        }

        let mut main_engine_ids = [0usize; MAX_MAIN_ENGINES];
        for i in 0..MAX_MAIN_ENGINES {
            main_engine_ids[i] = self.register_engine(EngineSpec {
                body_id,
                mass_id,
                rb_handle,
                tank_mask: main_tank_mask,
                nozzle_pos_body: cfg.main_positions_body[i],
                thrust_dir_body: cfg.main_thrust_dirs_body[i],
                max_thrust_n: cfg.main_spec.max_thrust_n,
                min_active_thrust_n: cfg.main_spec.min_active_thrust_n,
                isp_s: cfg.main_spec.isp_s,
                exit_area_m2: cfg.main_spec.exit_area_m2,
                valve: EngineValve::proportional(cfg.main_spec.valve_tau_s),
                max_gimbal_rad: 0.0,
            })?;
        }

        let aux_engine_ids = if register_aux {
            let aux_tid = tank_ids[cfg.tanks.aux_feed_tank_index.min(PROPELLANT_TANK_COUNT - 1)];
            let aux_mask = 1u16 << aux_tid;
            let mut ids = [0usize; MAX_AUX_THRUSTERS];
            for k in 0..MAX_AUX_THRUSTERS {
                ids[k] = self.register_engine(EngineSpec {
                    body_id,
                    mass_id,
                    rb_handle,
                    tank_mask: aux_mask,
                    nozzle_pos_body: cfg.aux_positions_body[k],
                    thrust_dir_body: cfg.aux_thrust_dirs_body[k],
                    max_thrust_n: cfg.aux_spec.max_thrust_n,
                    min_active_thrust_n: 0.0,
                    isp_s: cfg.aux_spec.isp_s,
                    exit_area_m2: cfg.aux_spec.exit_area_m2,
                    valve: EngineValve::solenoid(cfg.aux_spec.min_pulse_width_s),
                    max_gimbal_rad: 0.0,
                })?;
            }
            Some(ids)
        } else {
            None
        };

        Some(StagePoolHandles {
            tank_ids,
            main_engine_ids,
            aux_engine_ids,
        })
    }

    #[inline(always)]
    pub fn has_active_engines(&self) -> bool {
        self.active_engine_mask != 0
    }

    #[inline(always)]
    pub fn active_engine_mask(&self) -> u32 {
        self.active_engine_mask
    }

    #[inline(always)]
    pub fn active_tank_mask(&self) -> u16 {
        self.active_tank_mask
    }

    #[inline(always)]
    pub fn tank(&self, tank_id: usize) -> Option<&PropellantTankEntry> {
        if tank_id < MAX_POOL_TANKS && (self.active_tank_mask & (1u16 << tank_id)) != 0 {
            Some(&self.tanks[tank_id])
        } else {
            None
        }
    }

    #[inline(always)]
    pub fn tank_mut(&mut self, tank_id: usize) -> Option<&mut PropellantTankEntry> {
        if tank_id < MAX_POOL_TANKS && (self.active_tank_mask & (1u16 << tank_id)) != 0 {
            Some(&mut self.tanks[tank_id])
        } else {
            None
        }
    }

    #[inline(always)]
    pub fn engine(&self, engine_id: usize) -> Option<&EngineEntry> {
        if engine_id < MAX_POOL_ENGINES && (self.active_engine_mask & (1u32 << engine_id)) != 0 {
            Some(&self.engines[engine_id])
        } else {
            None
        }
    }

    #[inline(always)]
    pub fn engine_mut(&mut self, engine_id: usize) -> Option<&mut EngineEntry> {
        if engine_id < MAX_POOL_ENGINES && (self.active_engine_mask & (1u32 << engine_id)) != 0 {
            Some(&mut self.engines[engine_id])
        } else {
            None
        }
    }

    #[inline]
    pub fn set_engine_enabled(&mut self, engine_id: usize, enabled: bool) {
        if let Some(eng) = self.engine_mut(engine_id) {
            eng.enabled = enabled;
            if !enabled {
                eng.commanded_throttle = 0.0;
            }
        }
    }

    #[inline]
    pub fn set_body_engines_enabled(&mut self, body_id: u16, enabled: bool) {
        let mut mask = self.active_engine_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if self.engines[idx].body_id == body_id {
                self.engines[idx].enabled = enabled;
                if !enabled {
                    self.engines[idx].commanded_throttle = 0.0;
                }
            }
        }
    }

    #[inline]
    pub fn set_engine_operational(&mut self, engine_id: usize, operational: bool) {
        if let Some(eng) = self.engine_mut(engine_id) {
            eng.operational = operational;
            if !operational {
                eng.commanded_throttle = 0.0;
            }
        }
    }

    //Asigna comando normalizado [0.0, 1.0] respetando la banda mínima física de cada motor
    #[inline]
    pub fn set_engine_throttle(&mut self, engine_id: usize, throttle: f64) {
        if engine_id >= MAX_POOL_ENGINES || (self.active_engine_mask & (1u32 << engine_id)) == 0 {
            return;
        }
        let tank_mask = self.engines[engine_id].tank_mask;
        let has_fuel = self.manifold_has_fuel(tank_mask);
        let eng = &mut self.engines[engine_id];
        if !eng.enabled || !eng.operational || !has_fuel || !throttle.is_finite() {
            eng.commanded_throttle = 0.0;
            return;
        }
        match eng.valve {
            EngineValve::Proportional(_) => {
                if throttle <= 1e-4 {
                    eng.commanded_throttle = 0.0;
                } else {
                    eng.commanded_throttle = throttle.clamp(eng.min_throttle(), 1.0);
                }
            }
            EngineValve::Solenoid(_) => {
                eng.commanded_throttle = if throttle > 0.5 { 1.0 } else { 0.0 };
            }
        }
    }

    #[inline]
    pub fn set_engine_gimbal(&mut self, engine_id: usize, gimbal_rad: [f64; 2]) {
        if let Some(eng) = self.engine_mut(engine_id) {
            let lim = eng.max_gimbal_rad;
            eng.gimbal_rad = [
                if gimbal_rad[0].is_finite() {
                    gimbal_rad[0].clamp(-lim, lim)
                } else {
                    0.0
                },
                if gimbal_rad[1].is_finite() {
                    gimbal_rad[1].clamp(-lim, lim)
                } else {
                    0.0
                },
            ];
        }
    }

    #[inline]
    pub fn manifold_has_fuel(&self, tank_mask: u16) -> bool {
        let mut mask = tank_mask & self.active_tank_mask;
        while mask != 0 {
            let t_idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if !self.tanks[t_idx].tank.is_empty() {
                return true;
            }
        }
        false
    }

    //Escala sqrt(P/P0) promediada entre los tanques activos con propelente del colector
    #[inline]
    pub fn manifold_thrust_scale(&self, tank_mask: u16) -> f64 {
        let mut mask = tank_mask & self.active_tank_mask;
        let mut sum = 0.0;
        let mut count = 0usize;
        while mask != 0 {
            let t_idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let tank = &self.tanks[t_idx].tank;
            if !tank.is_empty() {
                sum += tank.thrust_pressure_scale();
                count += 1;
            }
        }
        if count > 0 {
            sum / (count as f64)
        } else {
            0.0
        }
    }

    //Presión media del colector sobre tanques con propelente o sobre el grupo completo si está vacío
    #[inline]
    pub fn manifold_pressure_pa(&self, tank_mask: u16) -> f64 {
        let active_group = tank_mask & self.active_tank_mask;
        if active_group == 0 {
            return 0.0;
        }
        let mut mask = active_group;
        let mut sum_wet = 0.0;
        let mut wet_count = 0usize;
        let mut sum_all = 0.0;
        let mut all_count = 0usize;
        while mask != 0 {
            let t_idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let tank = &self.tanks[t_idx].tank;
            let p = tank.pressure_pa();
            sum_all += p;
            all_count += 1;
            if !tank.is_empty() {
                sum_wet += p;
                wet_count += 1;
            }
        }
        if wet_count > 0 {
            sum_wet / (wet_count as f64)
        } else if all_count > 0 {
            sum_all / (all_count as f64)
        } else {
            0.0
        }
    }

    #[inline]
    pub fn engine_max_available_thrust_n(&self, engine_id: usize) -> f64 {
        let Some(eng) = self.engine(engine_id) else {
            return 0.0;
        };
        eng.max_thrust_n * self.manifold_thrust_scale(eng.tank_mask)
    }

    #[inline]
    pub fn body_remaining_propellant_kg(&self, body_id: u16) -> f64 {
        let mut sum = 0.0;
        let mut mask = self.active_tank_mask;
        while mask != 0 {
            let t_idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if self.tanks[t_idx].body_id == body_id {
                sum += self.tanks[t_idx].tank.fuel_mass_kg();
            }
        }
        sum
    }

    #[inline]
    pub fn total_remaining_propellant_kg(&self) -> f64 {
        let mut sum = 0.0;
        let mut mask = self.active_tank_mask;
        while mask != 0 {
            let t_idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            sum += self.tanks[t_idx].tank.fuel_mass_kg();
        }
        sum
    }

    //Evalúa válvulas, drenaje multi-tanque, consumo en MassPropertiesPool y cargas por cuerpo (Zero-Alloc)
    pub fn step_into(
        &mut self,
        mass_pool: &mut MassPropertiesPool,
        bodies: &RigidBodySet,
        ambient_pressure_by_body: &[f64],
        dt_s: f64,
        out: &mut PropulsionPoolOutput,
    ) {
        out.reset();
        if self.active_engine_mask == 0 {
            return;
        }

        let dt = dt_s.max(0.0);

        let mut eng_has_fuel = [false; MAX_POOL_ENGINES];
        let mut eng_duty = [0.0_f64; MAX_POOL_ENGINES];
        let mut eng_vac_req = [0.0_f64; MAX_POOL_ENGINES];
        let mut eng_mdot_req = [0.0_f64; MAX_POOL_ENGINES];
        let mut eng_dm_req = [0.0_f64; MAX_POOL_ENGINES];
        let mut eng_dm_rem = [0.0_f64; MAX_POOL_ENGINES];
        let mut eng_dm_supplied = [0.0_f64; MAX_POOL_ENGINES];

        //1. Avanza actuadores de válvula y calcula demanda de propelente por motor bajo blowdown actual
        let mut e_mask = self.active_engine_mask;
        while e_mask != 0 {
            let e_idx = e_mask.trailing_zeros() as usize;
            e_mask &= e_mask - 1;

            let tank_mask = self.engines[e_idx].tank_mask;
            let scale = self.manifold_thrust_scale(tank_mask);
            let eng = &mut self.engines[e_idx];
            let t_max_avail = eng.max_thrust_n * scale;
            let has_fuel = scale > 0.0 && t_max_avail > 0.0;
            eng_has_fuel[e_idx] = has_fuel;

            let u_cmd = if eng.enabled && eng.operational && has_fuel {
                eng.commanded_throttle
            } else {
                0.0
            };
            let duty = eng.valve.step(u_cmd, dt);
            eng_duty[e_idx] = duty;
            out.nozzle_flows[e_idx].pos_body = eng.nozzle_pos_body;

            if has_fuel && duty > 0.0 {
                let t_vac = duty * t_max_avail;
                let isp_g0 = eng.isp_s.max(1.0) * STANDARD_GRAVITY_M_S2;
                let mdot = t_vac / isp_g0;
                let dm = mdot * dt;
                eng_vac_req[e_idx] = t_vac;
                eng_mdot_req[e_idx] = mdot;
                eng_dm_req[e_idx] = dm;
                eng_dm_rem[e_idx] = dm;
            }
        }

        //2. Reparto exacto y determinista del drenaje entre colectores compartidos o disjuntos
        if dt > 0.0 {
            let mut tank_burned = [0.0_f64; MAX_POOL_TANKS];
            for _ in 0..MAX_POOL_TANKS {
                let mut tank_req = [0.0_f64; MAX_POOL_TANKS];
                let mut eng_wet_mask = [0u16; MAX_POOL_ENGINES];
                let mut eng_share = [0.0_f64; MAX_POOL_ENGINES];
                let mut any_req = false;

                let mut em = self.active_engine_mask;
                while em != 0 {
                    let e_idx = em.trailing_zeros() as usize;
                    em &= em - 1;
                    let rem = eng_dm_rem[e_idx];
                    if rem <= 1e-15 {
                        continue;
                    }
                    let mut wet = 0u16;
                    let mut tm = self.engines[e_idx].tank_mask & self.active_tank_mask;
                    while tm != 0 {
                        let t_idx = tm.trailing_zeros() as usize;
                        tm &= tm - 1;
                        if !self.tanks[t_idx].tank.is_empty() {
                            wet |= 1u16 << t_idx;
                        }
                    }
                    let n_wet = wet.count_ones();
                    if n_wet == 0 {
                        continue;
                    }
                    let share = rem / (n_wet as f64);
                    eng_wet_mask[e_idx] = wet;
                    eng_share[e_idx] = share;
                    any_req = true;

                    let mut wm = wet;
                    while wm != 0 {
                        let t_idx = wm.trailing_zeros() as usize;
                        wm &= wm - 1;
                        tank_req[t_idx] += share;
                    }
                }

                if !any_req {
                    break;
                }

                let mut tank_fill_ratio = [0.0_f64; MAX_POOL_TANKS];
                let mut pass_drained = 0.0;
                let mut tm = self.active_tank_mask;
                while tm != 0 {
                    let t_idx = tm.trailing_zeros() as usize;
                    tm &= tm - 1;
                    let req = tank_req[t_idx];
                    if req > 1e-15 {
                        let drained = self.tanks[t_idx].tank.drain_mass(req);
                        tank_burned[t_idx] += drained;
                        pass_drained += drained;
                        tank_fill_ratio[t_idx] = (drained / req).clamp(0.0, 1.0);
                    }
                }

                let mut em2 = self.active_engine_mask;
                while em2 != 0 {
                    let e_idx = em2.trailing_zeros() as usize;
                    em2 &= em2 - 1;
                    let mut wm = eng_wet_mask[e_idx];
                    if wm == 0 {
                        continue;
                    }
                    let share = eng_share[e_idx];
                    let mut got = 0.0;
                    while wm != 0 {
                        let t_idx = wm.trailing_zeros() as usize;
                        wm &= wm - 1;
                        got += share * tank_fill_ratio[t_idx];
                    }
                    eng_dm_supplied[e_idx] += got;
                    eng_dm_rem[e_idx] = (eng_dm_rem[e_idx] - got).max(0.0);
                }

                if pass_drained <= 1e-15 {
                    break;
                }
            }

            //3. Reporta el consumo real de cada tanque directamente al MassPropertiesPool
            let mut tm = self.active_tank_mask;
            while tm != 0 {
                let t_idx = tm.trailing_zeros() as usize;
                tm &= tm - 1;
                let dm = tank_burned[t_idx];
                out.tank_mass_burned_kg[t_idx] = dm;
                if dm > 0.0 {
                    let entry = &self.tanks[t_idx];
                    let _ = mass_pool.consume_mass(entry.mass_id, entry.submass_slot as usize, dm);
                }
            }
        }

        //4. Calcula fuerza neta con contrapresión P_inf, torque alrededor de r_cg_body y acumula por cuerpo
        let mut em = self.active_engine_mask;
        while em != 0 {
            let e_idx = em.trailing_zeros() as usize;
            em &= em - 1;

            let dm_req = eng_dm_req[e_idx];
            let supply_frac = if dm_req > 1e-15 {
                (eng_dm_supplied[e_idx] / dm_req).clamp(0.0, 1.0)
            } else if eng_has_fuel[e_idx] && dt == 0.0 && eng_vac_req[e_idx] > 0.0 {
                1.0
            } else {
                0.0
            };

            let b_idx = self.engines[e_idx].body_id as usize;
            let mass_id = self.engines[e_idx].mass_id;
            let rb_handle = self.engines[e_idx].rb_handle;
            let p_inf = ambient_pressure_by_body
                .get(b_idx)
                .copied()
                .unwrap_or(0.0)
                .max(0.0);

            if !self.manifold_has_fuel(self.engines[e_idx].tank_mask) {
                self.engines[e_idx].commanded_throttle = 0.0;
            }

            let eng = &mut self.engines[e_idx];
            if eng_vac_req[e_idx] > 0.0 && supply_frac > 0.0 {
                let eff_t_vac = eng_vac_req[e_idx] * supply_frac;
                let eff_mdot = eng_mdot_req[e_idx] * supply_frac;
                let eff_open = eng_duty[e_idx] * supply_frac;
                let t_net = (eff_t_vac - p_inf * eng.exit_area_m2 * eff_open).max(0.0);

                eng.last_vac_thrust_n = eff_t_vac;
                eng.last_net_thrust_n = t_net;
                eng.last_mass_flow_kg_s = eff_mdot;
                out.nozzle_flows[e_idx].mass_flow_kg_s = eff_mdot;

                let dir = eng.effective_thrust_dir_body();
                let f_i = dir.scale(t_net);
                let cg_body = mass_pool.cg_body(mass_id);
                let arm = eng.nozzle_pos_body - cg_body;
                let tau_i = arm.cross(f_i);

                let b_out = &mut out.bodies[b_idx];
                b_out.body_id = b_idx as u16;
                b_out.mass_id = mass_id;
                b_out.rb_handle = rb_handle;
                b_out.force_body = b_out.force_body + f_i;
                b_out.torque_body = b_out.torque_body + tau_i;
                b_out.total_vac_thrust_n += eff_t_vac;
                b_out.total_net_thrust_n += t_net;
                b_out.total_mass_flow_kg_s += eff_mdot;
                b_out.active = true;
                out.active_body_mask |= 1u16 << b_idx;

                out.total_vac_thrust_n += eff_t_vac;
                out.total_net_thrust_n += t_net;
            } else {
                eng.last_vac_thrust_n = 0.0;
                eng.last_net_thrust_n = 0.0;
                eng.last_mass_flow_kg_s = 0.0;
                out.nozzle_flows[e_idx].mass_flow_kg_s = 0.0;
            }
        }

        //5. Transforma fuerza y torque netos al marco local usando la orientación de cada RigidBody
        let mut bm = out.active_body_mask;
        while bm != 0 {
            let b_idx = bm.trailing_zeros() as usize;
            bm &= bm - 1;
            let b_out = &mut out.bodies[b_idx];
            let rot = bodies
                .get(b_out.rb_handle)
                .map_or(QuatBodyToLocal::identity(), |rb| {
                    QuatBodyToLocal::from_glam(*rb.rotation())
                });
            b_out.force_local = rot.body_to_local(b_out.force_body);
            b_out.torque_local = rot.body_to_local(b_out.torque_body);
        }
    }

    //Evalúa propulsión, recalcula y sincroniza MassPropertiesPool y aplica cargas en Rapier
    #[allow(clippy::too_many_arguments)]
    pub fn step_and_apply(
        &mut self,
        mass_pool: &mut MassPropertiesPool,
        bodies: &mut RigidBodySet,
        colliders: &ColliderSet,
        ambient_pressure_by_body: &[f64],
        dt_s: f64,
        out: &mut PropulsionPoolOutput,
    ) {
        self.step_into(mass_pool, bodies, ambient_pressure_by_body, dt_s, out);
        mass_pool.recompute_all();
        let _ = mass_pool.sync_all_to_rapier(bodies, colliders, false);

        let mut bm = out.active_body_mask;
        while bm != 0 {
            let b_idx = bm.trailing_zeros() as usize;
            bm &= bm - 1;
            let b_out = out.bodies[b_idx];
            if let Some(rb) = bodies.get_mut(b_out.rb_handle) {
                rb.add_force(b_out.force_local.to_glam(), false);
                rb.add_torque(b_out.torque_local.to_glam(), false);
            }
        }
    }
}

impl Default for PropulsionPool {
    fn default() -> Self {
        Self::new()
    }
}

//Rota una dirección unitaria de empuje mediante dos ángulos de cardán ortogonales acotados
#[inline]
fn apply_two_axis_gimbal(
    nominal_dir: Vec3Body,
    gimbal_rad: [f64; 2],
    max_gimbal_rad: f64,
) -> Vec3Body {
    let lim = max_gimbal_rad.max(0.0);
    let g0 = gimbal_rad[0].clamp(-lim, lim);
    let g1 = gimbal_rad[1].clamp(-lim, lim);
    let d = nominal_dir
        .try_normalize()
        .unwrap_or(Vec3Body::new(0.0, 1.0, 0.0));
    let ref_axis = if d.x().abs() < 0.9 {
        Vec3Body::new(1.0, 0.0, 0.0)
    } else {
        Vec3Body::new(0.0, 1.0, 0.0)
    };
    let u = d
        .cross(ref_axis)
        .try_normalize()
        .unwrap_or(Vec3Body::new(0.0, 0.0, 1.0));
    let v = d.cross(u);

    let (s0, c0) = g0.sin_cos();
    let (s1, c1) = g1.sin_cos();
    let rotated = d.scale(c0 * c1) + u.scale(s0 * c1) + v.scale(s1);
    rotated.try_normalize().unwrap_or(d)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mass::steiner::SubMass;
    use crate::mass::MassPropertiesManager;
    use rapier3d_f64::prelude::{ColliderBuilder, PhysicsWorld, RigidBodyBuilder};

    #[test]
    fn propulsion_pool_gimbal_preserves_unit_norm_and_produces_lateral_torque() {
        let mut world = PhysicsWorld::new();
        let (h, _) = world.insert(
            RigidBodyBuilder::dynamic().can_sleep(false),
            ColliderBuilder::ball(1.0).density(0.0),
        );

        let mut mass_pool = MassPropertiesPool::new();
        let mut mgr = MassPropertiesManager::new();
        mgr.set_component(0, SubMass::solid_sphere(500.0, Vec3Body::zero(), 1.0), true);
        mgr.set_component(1, SubMass::solid_sphere(200.0, Vec3Body::zero(), 0.4), true);
        mgr.recompute();
        let mass_id = mass_pool.register(h, mgr).unwrap();
        mass_pool.init_sync_to_rapier(mass_id, &mut world.bodies, &world.colliders);

        let mut prop_pool = PropulsionPool::new();
        let tid = prop_pool
            .register_tank(TankSpec {
                body_id: 0,
                mass_id,
                submass_slot: 1,
                tank: PolytropicTank::new(Vec3Body::zero(), 0.4, 0.35, 2.0e6, 200.0, 1_000.0, 1.4),
            })
            .unwrap();
        let eid = prop_pool
            .register_engine(EngineSpec {
                body_id: 0,
                mass_id,
                rb_handle: h,
                tank_mask: 1 << tid,
                nozzle_pos_body: Vec3Body::new(0.0, -1.5, 0.0),
                thrust_dir_body: Vec3Body::new(0.0, 1.0, 0.0),
                max_thrust_n: 10_000.0,
                min_active_thrust_n: 1_000.0,
                isp_s: 300.0,
                exit_area_m2: 0.04,
                valve: EngineValve::proportional(0.001),
                max_gimbal_rad: 0.15,
            })
            .unwrap();

        prop_pool.set_engine_enabled(eid, true);
        prop_pool.set_engine_throttle(eid, 1.0);
        prop_pool.set_engine_gimbal(eid, [0.10, 0.0]);

        let dir = prop_pool.engine(eid).unwrap().effective_thrust_dir_body();
        assert!((dir.norm() - 1.0).abs() < 1e-12);
        assert!(dir.y() < 1.0 && dir.y() > 0.99);

        let mut out = PropulsionPoolOutput::zero();
        prop_pool.step_into(&mut mass_pool, &world.bodies, &[0.0], 0.01, &mut out);
        assert!(out.bodies[0].total_net_thrust_n > 9_900.0);
        assert!(out.bodies[0].torque_body.norm() > 1_000.0);
    }
}
