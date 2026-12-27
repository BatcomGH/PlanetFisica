//Pool genérico de cables unilaterales solo-tracción con colisiones Zero-Heap por cápsula y corte físico emergente.

use rapier3d_f64::parry::bounding_volume::BoundingVolume;
use rapier3d_f64::parry::query::gjk::{self, CsoPoint, GJKResult, VoronoiSimplex};
use rapier3d_f64::parry::shape::{Capsule, ConvexPolyhedron, HeightField, Segment, Triangle};
use rapier3d_f64::prelude::*;

use crate::aero::world::AeroWorld;
use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use crate::physics::collisions::SeparationGuardPool;

//Capacidad fija del pool de cables en stack
pub const MAX_TETHERS: usize = 16;

//Capacidad fija (potencia de 2) de eventos de corte de cable retenidos en stack
pub const MAX_TETHER_SEVERED_EVENTS: usize = 32;

//Límite superior de sub-segmentos de cápsula evaluados por cable (PLAN_Multi.md §1.2)
pub const MAX_TETHER_SUB_SEGMENTS: u8 = 4;

//Máximo de obstáculos distintos acumulados por cable en un sub-step para evitar doble conteo
const MAX_CONTACTS_PER_TETHER: usize = 8;

//Valores físicos por defecto para colisión de cables cuando no se sobrescriben
pub const DEFAULT_TETHER_SUB_SEGMENTS: u8 = 2;
pub const DEFAULT_TETHER_RADIUS_M: f64 = 0.025;
pub const DEFAULT_TETHER_CONTACT_STIFFNESS_N_M: f64 = 45_000.0;
pub const DEFAULT_TETHER_CONTACT_DAMPING_N_S_M: f64 = 1_200.0;
pub const DEFAULT_TETHER_FRICTION_COEFF: f64 = 0.35;

//Causa del corte de un cable unilateral
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TetherSeverCause {
    None,
    Pyrotechnic,
    OverTension,
    ShearImpact,
    ThermalMelt,
}

///Evento emitido al cortarse físicamente un cable o línea de suspensión (Zero-Heap).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TetherSeveredEvent {
    pub tether_id: u16,
    pub cause: TetherSeverCause,
    pub body_a: RigidBodyHandle,
    pub body_b: RigidBodyHandle,
    pub obstacle_body: Option<RigidBodyHandle>,
    pub contact_s: f64,
    pub load_n: f64,
    pub obstacle_temp_k: f64,
    pub sim_time_s: f64,
}

impl TetherSeveredEvent {
    #[inline]
    pub fn empty() -> Self {
        Self {
            tether_id: 0,
            cause: TetherSeverCause::None,
            body_a: RigidBodyHandle::invalid(),
            body_b: RigidBodyHandle::invalid(),
            obstacle_body: None,
            contact_s: 0.0,
            load_n: 0.0,
            obstacle_temp_k: 0.0,
            sim_time_s: 0.0,
        }
    }
}

impl Default for TetherSeveredEvent {
    fn default() -> Self {
        Self::empty()
    }
}

///Ring-buffer fijo Zero-Heap de eventos `TetherSeveredEvent`.
#[derive(Debug, Clone)]
pub struct TetherSeveredQueue {
    events: [TetherSeveredEvent; MAX_TETHER_SEVERED_EVENTS],
    head: usize,
    len: usize,
    total_emitted: u64,
    dropped_count: u64,
}

impl TetherSeveredQueue {
    #[inline]
    pub fn new() -> Self {
        Self {
            events: [TetherSeveredEvent::empty(); MAX_TETHER_SEVERED_EVENTS],
            head: 0,
            len: 0,
            total_emitted: 0,
            dropped_count: 0,
        }
    }

    ///Inserta un evento en O(1); si la cola está llena sobrescribe el más antiguo.
    #[inline]
    pub fn push(&mut self, event: TetherSeveredEvent) {
        const MASK: usize = MAX_TETHER_SEVERED_EVENTS - 1;
        if self.len < MAX_TETHER_SEVERED_EVENTS {
            let tail = (self.head + self.len) & MASK;
            self.events[tail] = event;
            self.len += 1;
        } else {
            self.events[self.head] = event;
            self.head = (self.head + 1) & MASK;
            self.dropped_count += 1;
        }
        self.total_emitted += 1;
    }

    ///Extrae el evento más antiguo en orden FIFO.
    #[inline]
    pub fn pop(&mut self) -> Option<TetherSeveredEvent> {
        if self.len == 0 {
            return None;
        }
        const MASK: usize = MAX_TETHER_SEVERED_EVENTS - 1;
        let ev = self.events[self.head];
        self.head = (self.head + 1) & MASK;
        self.len -= 1;
        Some(ev)
    }

    ///Consulta el evento más antiguo sin extraerlo.
    #[inline]
    pub fn peek(&self) -> Option<&TetherSeveredEvent> {
        if self.len == 0 {
            None
        } else {
            Some(&self.events[self.head])
        }
    }

    ///Copia hasta `out.len()` eventos en un slice prealocado devolviendo cuántos se extrajeron.
    pub fn drain_into(&mut self, out: &mut [TetherSeveredEvent]) -> usize {
        let mut written = 0usize;
        while written < out.len() {
            let Some(ev) = self.pop() else {
                break;
            };
            out[written] = ev;
            written += 1;
        }
        written
    }

    #[inline]
    pub const fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub const fn total_emitted(&self) -> u64 {
        self.total_emitted
    }

    #[inline]
    pub const fn dropped_count(&self) -> u64 {
        self.dropped_count
    }

    #[inline]
    pub fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
    }

    #[inline]
    pub fn reset(&mut self) {
        self.head = 0;
        self.len = 0;
        self.total_emitted = 0;
        self.dropped_count = 0;
    }
}

impl Default for TetherSeveredQueue {
    fn default() -> Self {
        Self::new()
    }
}

///Parámetros de colisión lateral, fricción y corte por cizalla/fusión para una línea o cuerda.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TetherCollisionConfig {
    pub collision_enabled: bool,
    pub sub_segments: u8,
    pub radius_m: f64,
    pub contact_stiffness_n_m: f64,
    pub contact_damping_n_s_m: f64,
    pub friction_coeff: f64,
    pub shear_break_force_n: f64,
    pub melt_temp_k: f64,
}

impl TetherCollisionConfig {
    #[inline]
    pub const fn disabled() -> Self {
        Self {
            collision_enabled: false,
            sub_segments: DEFAULT_TETHER_SUB_SEGMENTS,
            radius_m: DEFAULT_TETHER_RADIUS_M,
            contact_stiffness_n_m: DEFAULT_TETHER_CONTACT_STIFFNESS_N_M,
            contact_damping_n_s_m: DEFAULT_TETHER_CONTACT_DAMPING_N_S_M,
            friction_coeff: DEFAULT_TETHER_FRICTION_COEFF,
            shear_break_force_n: 0.0,
            melt_temp_k: f64::INFINITY,
        }
    }

    #[inline]
    pub const fn enabled_defaults() -> Self {
        Self {
            collision_enabled: true,
            sub_segments: DEFAULT_TETHER_SUB_SEGMENTS,
            radius_m: DEFAULT_TETHER_RADIUS_M,
            contact_stiffness_n_m: DEFAULT_TETHER_CONTACT_STIFFNESS_N_M,
            contact_damping_n_s_m: DEFAULT_TETHER_CONTACT_DAMPING_N_S_M,
            friction_coeff: DEFAULT_TETHER_FRICTION_COEFF,
            shear_break_force_n: 40_000.0,
            melt_temp_k: 520.0,
        }
    }
}

impl Default for TetherCollisionConfig {
    fn default() -> Self {
        Self::disabled()
    }
}

//Especificación en datos de un cable unilateral solo-tracción (independiente de los handles de Rapier)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TetherSpec {
    pub anchor_a_body: Vec3Body,
    pub anchor_b_body: Vec3Body,
    pub rest_len: f64,
    pub max_len: f64,
    pub reel_rate: f64,
    pub stiffness: f64,
    pub damping: f64,
    pub max_tension_n: f64,
    pub pyro_group_mask: u32,
    pub collision_enabled: bool,
    pub sub_segments: u8,
    pub radius_m: f64,
    pub contact_stiffness_n_m: f64,
    pub contact_damping_n_s_m: f64,
    pub friction_coeff: f64,
    pub shear_break_force_n: f64,
    pub melt_temp_k: f64,
}

impl TetherSpec {
    #[inline]
    pub const fn inactive() -> Self {
        Self {
            anchor_a_body: Vec3Body::zero(),
            anchor_b_body: Vec3Body::zero(),
            rest_len: 0.1,
            max_len: 0.1,
            reel_rate: 0.0,
            stiffness: 0.0,
            damping: 0.0,
            max_tension_n: 0.0,
            pyro_group_mask: 0,
            collision_enabled: false,
            sub_segments: DEFAULT_TETHER_SUB_SEGMENTS,
            radius_m: DEFAULT_TETHER_RADIUS_M,
            contact_stiffness_n_m: DEFAULT_TETHER_CONTACT_STIFFNESS_N_M,
            contact_damping_n_s_m: DEFAULT_TETHER_CONTACT_DAMPING_N_S_M,
            friction_coeff: DEFAULT_TETHER_FRICTION_COEFF,
            shear_break_force_n: 0.0,
            melt_temp_k: f64::INFINITY,
        }
    }

    #[inline]
    pub const fn with_collision(mut self, cfg: TetherCollisionConfig) -> Self {
        self.collision_enabled = cfg.collision_enabled;
        self.sub_segments = cfg.sub_segments;
        self.radius_m = cfg.radius_m;
        self.contact_stiffness_n_m = cfg.contact_stiffness_n_m;
        self.contact_damping_n_s_m = cfg.contact_damping_n_s_m;
        self.friction_coeff = cfg.friction_coeff;
        self.shear_break_force_n = cfg.shear_break_force_n;
        self.melt_temp_k = cfg.melt_temp_k;
        self
    }

    #[inline]
    pub const fn collision_config(&self) -> TetherCollisionConfig {
        TetherCollisionConfig {
            collision_enabled: self.collision_enabled,
            sub_segments: self.sub_segments,
            radius_m: self.radius_m,
            contact_stiffness_n_m: self.contact_stiffness_n_m,
            contact_damping_n_s_m: self.contact_damping_n_s_m,
            friction_coeff: self.friction_coeff,
            shear_break_force_n: self.shear_break_force_n,
            melt_temp_k: self.melt_temp_k,
        }
    }
}

//Instancia viva de un cable unilateral dentro de TetherPool ([Tether; MAX_TETHERS])
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tether {
    pub body_a: RigidBodyHandle,
    pub anchor_a_body: Vec3Body,
    pub body_b: RigidBodyHandle,
    pub anchor_b_body: Vec3Body,
    pub rest_len: f64,
    pub max_len: f64,
    pub reel_rate: f64,
    pub stiffness: f64,
    pub damping: f64,
    pub max_tension_n: f64,
    pub pyro_group_mask: u32,
    pub collision_enabled: bool,
    pub sub_segments: u8,
    pub radius_m: f64,
    pub contact_stiffness_n_m: f64,
    pub contact_damping_n_s_m: f64,
    pub friction_coeff: f64,
    pub shear_break_force_n: f64,
    pub melt_temp_k: f64,
    pub last_tension_n: f64,
    pub last_contact_force_n: f64,
    pub sever_cause: TetherSeverCause,
    pub severed: bool,
    pub active: bool,
}

impl Tether {
    #[inline]
    pub fn inactive() -> Self {
        Self {
            body_a: RigidBodyHandle::invalid(),
            anchor_a_body: Vec3Body::zero(),
            body_b: RigidBodyHandle::invalid(),
            anchor_b_body: Vec3Body::zero(),
            rest_len: 0.1,
            max_len: 0.1,
            reel_rate: 0.0,
            stiffness: 0.0,
            damping: 0.0,
            max_tension_n: 0.0,
            pyro_group_mask: 0,
            collision_enabled: false,
            sub_segments: DEFAULT_TETHER_SUB_SEGMENTS,
            radius_m: DEFAULT_TETHER_RADIUS_M,
            contact_stiffness_n_m: DEFAULT_TETHER_CONTACT_STIFFNESS_N_M,
            contact_damping_n_s_m: DEFAULT_TETHER_CONTACT_DAMPING_N_S_M,
            friction_coeff: DEFAULT_TETHER_FRICTION_COEFF,
            shear_break_force_n: 0.0,
            melt_temp_k: f64::INFINITY,
            last_tension_n: 0.0,
            last_contact_force_n: 0.0,
            sever_cause: TetherSeverCause::None,
            severed: false,
            active: false,
        }
    }

    #[inline]
    pub const fn collision_config(&self) -> TetherCollisionConfig {
        TetherCollisionConfig {
            collision_enabled: self.collision_enabled,
            sub_segments: self.sub_segments,
            radius_m: self.radius_m,
            contact_stiffness_n_m: self.contact_stiffness_n_m,
            contact_damping_n_s_m: self.contact_damping_n_s_m,
            friction_coeff: self.friction_coeff,
            shear_break_force_n: self.shear_break_force_n,
            melt_temp_k: self.melt_temp_k,
        }
    }
}

///Resultado de evaluar contactos laterales sobre una línea entre dos anclas.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LineContactOutcome {
    pub contact_count: usize,
    pub max_normal_force_n: f64,
    pub contact_force_on_a_local: Vec3Local,
    pub contact_force_on_b_local: Vec3Local,
    pub severed_event: Option<TetherSeveredEvent>,
}

impl LineContactOutcome {
    #[inline]
    pub const fn empty() -> Self {
        Self {
            contact_count: 0,
            max_normal_force_n: 0.0,
            contact_force_on_a_local: Vec3Local::zero(),
            contact_force_on_b_local: Vec3Local::zero(),
            severed_event: None,
        }
    }
}

//Resultado en stack de un paso de evaluación de TetherPool (Zero-Alloc)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TetherPoolStepOutput {
    pub total_tension_n: f64,
    pub max_tension_n: f64,
    pub active_count: usize,
    pub over_tension_severed_mask: u16,
    pub shear_severed_mask: u16,
    pub thermal_severed_mask: u16,
    pub contact_count: usize,
    pub max_contact_force_n: f64,
    pub tensions_n: [f64; MAX_TETHERS],
    pub anchor_a_local: [Vec3Local; MAX_TETHERS],
    pub anchor_b_local: [Vec3Local; MAX_TETHERS],
    pub force_on_a_local: [Vec3Local; MAX_TETHERS],
    pub force_on_b_local: [Vec3Local; MAX_TETHERS],
}

impl TetherPoolStepOutput {
    #[inline]
    pub const fn zero() -> Self {
        Self {
            total_tension_n: 0.0,
            max_tension_n: 0.0,
            active_count: 0,
            over_tension_severed_mask: 0,
            shear_severed_mask: 0,
            thermal_severed_mask: 0,
            contact_count: 0,
            max_contact_force_n: 0.0,
            tensions_n: [0.0; MAX_TETHERS],
            anchor_a_local: [Vec3Local::zero(); MAX_TETHERS],
            anchor_b_local: [Vec3Local::zero(); MAX_TETHERS],
            force_on_a_local: [Vec3Local::zero(); MAX_TETHERS],
            force_on_b_local: [Vec3Local::zero(); MAX_TETHERS],
        }
    }

    //Suma la fuerza neta de todos los cables (tracción + contacto lateral) sobre un cuerpo en marco local
    #[inline]
    pub fn net_force_on_body(&self, pool: &TetherPool, target: RigidBodyHandle) -> Vec3Local {
        let mut sum = Vec3Local::zero();
        for i in 0..MAX_TETHERS {
            let t = &pool.tethers[i];
            if !t.active {
                continue;
            }
            if t.body_a == target {
                sum = sum + self.force_on_a_local[i];
            } else if t.body_b == target {
                sum = sum + self.force_on_b_local[i];
            }
        }
        sum
    }
}

#[derive(Debug, Clone, Copy)]
struct SegmentContact {
    s_sub: f64,
    depth_m: f64,
    normal_obs_to_rope: Vec3Local,
}

#[derive(Debug, Clone, Copy)]
struct PendingObstacleContact {
    collider_h: ColliderHandle,
    obstacle_body: Option<RigidBodyHandle>,
    s_global: f64,
    tie_s_min: f64,
    tie_s_max: f64,
    depth_m: f64,
    normal_obs_to_rope: Vec3Local,
    valid: bool,
}

impl PendingObstacleContact {
    #[inline]
    fn empty() -> Self {
        Self {
            collider_h: ColliderSet::invalid_handle(),
            obstacle_body: None,
            s_global: 0.0,
            tie_s_min: 0.0,
            tie_s_max: 0.0,
            depth_m: 0.0,
            normal_obs_to_rope: Vec3Local::new(0.0, 1.0, 0.0),
            valid: false,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct ResolvedContactForce {
    obstacle_body: Option<RigidBodyHandle>,
    contact_point_local: Vec3Local,
    force_on_rope_local: Vec3Local,
    s_global: f64,
    valid: bool,
}

impl ResolvedContactForce {
    #[inline]
    const fn empty() -> Self {
        Self {
            obstacle_body: None,
            contact_point_local: Vec3Local::zero(),
            force_on_rope_local: Vec3Local::zero(),
            s_global: 0.0,
            valid: false,
        }
    }
}

//Pool fijo de hasta 16 cables unilaterales genéricos en stack sin dependencias de misión
#[derive(Debug, Clone)]
pub struct TetherPool {
    pub tethers: [Tether; MAX_TETHERS],
    pub severed_events: TetherSeveredQueue,
    allocated_mask: u16,
    active_mask: u16,
}

impl TetherPool {
    pub fn new() -> Self {
        Self {
            tethers: [Tether::inactive(); MAX_TETHERS],
            severed_events: TetherSeveredQueue::new(),
            allocated_mask: 0,
            active_mask: 0,
        }
    }

    pub fn clear(&mut self) {
        self.tethers = [Tether::inactive(); MAX_TETHERS];
        self.severed_events.reset();
        self.allocated_mask = 0;
        self.active_mask = 0;
    }

    //Inserta un nuevo cable unilateral entre body_a y body_b en el primer slot libre
    pub fn add_tether(
        &mut self,
        body_a: RigidBodyHandle,
        body_b: RigidBodyHandle,
        spec: TetherSpec,
    ) -> Option<usize> {
        if self.allocated_mask == u16::MAX || body_a == body_b {
            return None;
        }
        let idx = (!self.allocated_mask).trailing_zeros() as usize;
        if idx >= MAX_TETHERS {
            return None;
        }
        let max_len = spec.max_len.max(0.05);
        let rest_len = spec.rest_len.clamp(0.05_f64.min(max_len), max_len);
        self.tethers[idx] = Tether {
            body_a,
            anchor_a_body: spec.anchor_a_body,
            body_b,
            anchor_b_body: spec.anchor_b_body,
            rest_len,
            max_len,
            reel_rate: spec.reel_rate,
            stiffness: spec.stiffness.max(0.0),
            damping: spec.damping.max(0.0),
            max_tension_n: spec.max_tension_n.max(0.0),
            pyro_group_mask: spec.pyro_group_mask,
            collision_enabled: spec.collision_enabled,
            sub_segments: spec.sub_segments.clamp(1, MAX_TETHER_SUB_SEGMENTS),
            radius_m: spec.radius_m.max(1e-3),
            contact_stiffness_n_m: spec.contact_stiffness_n_m.max(0.0),
            contact_damping_n_s_m: spec.contact_damping_n_s_m.max(0.0),
            friction_coeff: spec.friction_coeff.max(0.0),
            shear_break_force_n: spec.shear_break_force_n.max(0.0),
            melt_temp_k: if spec.melt_temp_k > 0.0 {
                spec.melt_temp_k
            } else {
                f64::INFINITY
            },
            last_tension_n: 0.0,
            last_contact_force_n: 0.0,
            sever_cause: TetherSeverCause::None,
            severed: false,
            active: true,
        };
        self.allocated_mask |= 1u16 << idx;
        self.active_mask |= 1u16 << idx;
        Some(idx)
    }

    //Inserta un lote de cables entre el mismo par de cuerpos devolviendo cuántos se registraron
    pub fn add_tether_group(
        &mut self,
        body_a: RigidBodyHandle,
        body_b: RigidBodyHandle,
        specs: &[TetherSpec],
    ) -> usize {
        let mut added = 0usize;
        for &spec in specs {
            if self.add_tether(body_a, body_b, spec).is_some() {
                added += 1;
            } else {
                break;
            }
        }
        added
    }

    //Libera completamente un slot del pool para reutilizarlo en otra etapa
    #[inline]
    pub fn remove_tether(&mut self, idx: usize) -> bool {
        if idx >= MAX_TETHERS || (self.allocated_mask & (1u16 << idx)) == 0 {
            return false;
        }
        self.tethers[idx] = Tether::inactive();
        self.allocated_mask &= !(1u16 << idx);
        self.active_mask &= !(1u16 << idx);
        true
    }

    //Corta pirotécnicamente un cable individual conservando el registro de causa de corte
    #[inline]
    pub fn cut_tether(&mut self, idx: usize) -> bool {
        if idx >= MAX_TETHERS || (self.active_mask & (1u16 << idx)) == 0 {
            return false;
        }
        let t = &mut self.tethers[idx];
        t.active = false;
        t.severed = true;
        t.last_tension_n = 0.0;
        t.last_contact_force_n = 0.0;
        t.sever_cause = TetherSeverCause::Pyrotechnic;
        let ev = TetherSeveredEvent {
            tether_id: idx as u16,
            cause: TetherSeverCause::Pyrotechnic,
            body_a: t.body_a,
            body_b: t.body_b,
            obstacle_body: None,
            contact_s: 0.0,
            load_n: 0.0,
            obstacle_temp_k: 0.0,
            sim_time_s: 0.0,
        };
        self.severed_events.push(ev);
        self.active_mask &= !(1u16 << idx);
        true
    }

    //Corta pirotécnicamente todos los cables activos cuya máscara coincida con pyro_mask
    #[inline]
    pub fn cut_pyro_mask(&mut self, pyro_mask: u32) -> usize {
        if pyro_mask == 0 || self.active_mask == 0 {
            return 0;
        }
        let mut cut = 0usize;
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if (self.tethers[idx].pyro_group_mask & pyro_mask) != 0 {
                let _ = self.cut_tether(idx);
                cut += 1;
            }
        }
        cut
    }

    //Corta pirotécnicamente todos los cables activos del pool
    #[inline]
    pub fn cut_all(&mut self) -> usize {
        let mut cut = 0usize;
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if self.cut_tether(idx) {
                cut += 1;
            }
        }
        cut
    }

    #[inline(always)]
    pub fn any_active(&self) -> bool {
        self.active_mask != 0
    }

    #[inline(always)]
    pub fn active_count(&self) -> usize {
        self.active_mask.count_ones() as usize
    }

    #[inline(always)]
    pub fn active_mask(&self) -> u16 {
        self.active_mask
    }

    #[inline]
    pub fn any_active_in_group(&self, pyro_mask: u32) -> bool {
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if (self.tethers[idx].pyro_group_mask & pyro_mask) != 0 {
                return true;
            }
        }
        false
    }

    #[inline]
    pub fn any_severed(&self) -> bool {
        let mut mask = self.allocated_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if self.tethers[idx].severed || self.tethers[idx].sever_cause != TetherSeverCause::None
            {
                return true;
            }
        }
        false
    }

    #[inline]
    pub fn any_severed_in_group(&self, pyro_mask: u32) -> bool {
        let mut mask = self.allocated_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let t = &self.tethers[idx];
            if (t.pyro_group_mask & pyro_mask) != 0
                && (t.severed || t.sever_cause != TetherSeverCause::None)
            {
                return true;
            }
        }
        false
    }

    //Indica si existe al menos un cable activo en el grupo y todos alcanzaron max_len - tol_m
    #[inline]
    pub fn all_deployed_in_group(&self, pyro_mask: u32, tol_m: f64) -> bool {
        let mut found = false;
        let tol = tol_m.max(0.0);
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let t = &self.tethers[idx];
            if (t.pyro_group_mask & pyro_mask) != 0 {
                found = true;
                if t.rest_len < t.max_len - tol {
                    return false;
                }
            }
        }
        found
    }

    #[inline]
    pub fn total_tension_in_group(&self, pyro_mask: u32) -> f64 {
        let mut sum = 0.0;
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let t = &self.tethers[idx];
            if (t.pyro_group_mask & pyro_mask) != 0 {
                sum += t.last_tension_n;
            }
        }
        sum
    }

    #[inline]
    pub fn set_reel_rate_for_group(&mut self, pyro_mask: u32, reel_rate_m_s: f64) {
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if (self.tethers[idx].pyro_group_mask & pyro_mask) != 0 {
                self.tethers[idx].reel_rate = reel_rate_m_s;
            }
        }
    }

    //Evalúa cabrestante, tensión solo-tracción y rotura por sobrecarga sin mutar Rapier (Zero-Alloc)
    pub fn step_evaluate(&mut self, bodies: &RigidBodySet, dt_s: f64) -> TetherPoolStepOutput {
        self.step_evaluate_at_time(bodies, dt_s, 0.0)
    }

    fn step_evaluate_at_time(
        &mut self,
        bodies: &RigidBodySet,
        dt_s: f64,
        sim_time_s: f64,
    ) -> TetherPoolStepOutput {
        let mut out = TetherPoolStepOutput::zero();
        if self.active_mask == 0 {
            return out;
        }

        let dt = dt_s.max(0.0);
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;

            let t = &mut self.tethers[idx];
            if !t.active {
                self.active_mask &= !(1u16 << idx);
                continue;
            }

            let (Some(rb_a), Some(rb_b)) = (bodies.get(t.body_a), bodies.get(t.body_b)) else {
                t.last_tension_n = 0.0;
                t.last_contact_force_n = 0.0;
                continue;
            };

            let pos_a = Vec3Local::from_glam(rb_a.translation());
            let rot_a = QuatBodyToLocal::from_glam(*rb_a.rotation());
            let pos_b = Vec3Local::from_glam(rb_b.translation());
            let rot_b = QuatBodyToLocal::from_glam(*rb_b.rotation());

            let pt_a = pos_a + rot_a.body_to_local(t.anchor_a_body);
            let pt_b = pos_b + rot_b.body_to_local(t.anchor_b_body);
            out.anchor_a_local[idx] = pt_a;
            out.anchor_b_local[idx] = pt_b;

            //Avanza el cabrestante respetando [min_len, max_len]
            let min_len = 0.05_f64.min(t.max_len);
            t.rest_len = (t.rest_len + t.reel_rate * dt).clamp(min_len, t.max_len);
            t.last_contact_force_n = 0.0;

            let delta = pt_b - pt_a;
            let dist = delta.norm();
            if dist > t.rest_len && dist > 1e-9 {
                let dir_a_to_b = delta.scale(1.0 / dist);
                let stretch = dist - t.rest_len;

                let vel_a = Vec3Local::from_glam(rb_a.velocity_at_point(pt_a.to_glam()));
                let vel_b = Vec3Local::from_glam(rb_b.velocity_at_point(pt_b.to_glam()));
                let rel_rate = (vel_b - vel_a).dot(dir_a_to_b);

                let tension = t.stiffness * stretch + t.damping * rel_rate;
                if tension > 0.0 {
                    //Corte estructural emergente por exceso de tensión
                    if t.max_tension_n > 0.0 && tension > t.max_tension_n {
                        t.active = false;
                        t.severed = true;
                        t.last_tension_n = 0.0;
                        t.sever_cause = TetherSeverCause::OverTension;
                        let ev = TetherSeveredEvent {
                            tether_id: idx as u16,
                            cause: TetherSeverCause::OverTension,
                            body_a: t.body_a,
                            body_b: t.body_b,
                            obstacle_body: None,
                            contact_s: 0.5,
                            load_n: tension,
                            obstacle_temp_k: 0.0,
                            sim_time_s,
                        };
                        self.severed_events.push(ev);
                        self.active_mask &= !(1u16 << idx);
                        out.over_tension_severed_mask |= 1u16 << idx;
                        continue;
                    }

                    t.last_tension_n = tension;
                    let f_on_a = dir_a_to_b.scale(tension);
                    let f_on_b = -f_on_a;
                    out.tensions_n[idx] = tension;
                    out.force_on_a_local[idx] = f_on_a;
                    out.force_on_b_local[idx] = f_on_b;
                    out.total_tension_n += tension;
                    if tension > out.max_tension_n {
                        out.max_tension_n = tension;
                    }
                } else {
                    t.last_tension_n = 0.0;
                }
            } else {
                t.last_tension_n = 0.0;
            }
        }

        out.active_count = self.active_mask.count_ones() as usize;
        out
    }

    //Evalúa todos los cables activos e inyecta solo sus pares longitudinales acción-reacción en Rapier
    pub fn step_and_apply(&mut self, bodies: &mut RigidBodySet, dt_s: f64) -> TetherPoolStepOutput {
        let out = self.step_evaluate(bodies, dt_s);
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if out.tensions_n[idx] <= 0.0 {
                continue;
            }
            let t = self.tethers[idx];
            if let Some(rb_a) = bodies.get_mut(t.body_a) {
                rb_a.add_force_at_point(
                    out.force_on_a_local[idx].to_glam(),
                    out.anchor_a_local[idx].to_glam(),
                    false,
                );
            }
            if let Some(rb_b) = bodies.get_mut(t.body_b) {
                rb_b.add_force_at_point(
                    out.force_on_b_local[idx].to_glam(),
                    out.anchor_b_local[idx].to_glam(),
                    false,
                );
            }
        }
        out
    }

    ///Evalúa cables, detecta colisiones Zero-Heap por sub-segmentos `Capsule` y aplica fuerzas conservativas.
    pub fn step_and_apply_with_collisions(
        &mut self,
        world: &mut PhysicsWorld,
        separation_guards: &SeparationGuardPool,
        aero_world: Option<&AeroWorld>,
        sim_time_s: f64,
        dt_s: f64,
    ) -> TetherPoolStepOutput {
        let mut out = self.step_evaluate_at_time(&world.bodies, dt_s, sim_time_s);
        if self.active_mask == 0 {
            return out;
        }

        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;

            let t_copy = self.tethers[idx];
            let pt_a = out.anchor_a_local[idx];
            let pt_b = out.anchor_b_local[idx];
            let tension = out.tensions_n[idx];

            if t_copy.collision_enabled {
                let col_out = evaluate_and_apply_line_collisions(
                    world,
                    separation_guards,
                    aero_world,
                    idx as u16,
                    t_copy.body_a,
                    pt_a,
                    t_copy.body_b,
                    pt_b,
                    tension,
                    t_copy.collision_config(),
                    sim_time_s,
                    dt_s,
                );

                if let Some(ev) = col_out.severed_event {
                    let t_mut = &mut self.tethers[idx];
                    t_mut.active = false;
                    t_mut.severed = true;
                    t_mut.last_tension_n = 0.0;
                    t_mut.last_contact_force_n = col_out.max_normal_force_n;
                    t_mut.sever_cause = ev.cause;
                    self.active_mask &= !(1u16 << idx);
                    self.severed_events.push(ev);

                    //Corte inmediato en el mismo sub-step: anula tensión longitudinal pendiente
                    out.total_tension_n = (out.total_tension_n - out.tensions_n[idx]).max(0.0);
                    out.tensions_n[idx] = 0.0;
                    out.force_on_a_local[idx] = Vec3Local::zero();
                    out.force_on_b_local[idx] = Vec3Local::zero();
                    match ev.cause {
                        TetherSeverCause::ShearImpact => out.shear_severed_mask |= 1u16 << idx,
                        TetherSeverCause::ThermalMelt => out.thermal_severed_mask |= 1u16 << idx,
                        _ => {}
                    }
                    continue;
                }

                self.tethers[idx].last_contact_force_n = col_out.max_normal_force_n;
                out.contact_count += col_out.contact_count;
                if col_out.max_normal_force_n > out.max_contact_force_n {
                    out.max_contact_force_n = col_out.max_normal_force_n;
                }
                out.force_on_a_local[idx] =
                    out.force_on_a_local[idx] + col_out.contact_force_on_a_local;
                out.force_on_b_local[idx] =
                    out.force_on_b_local[idx] + col_out.contact_force_on_b_local;
            }

            //Inyecta la tracción longitudinal analítica si el cable sobrevivió al sub-step
            if tension > 0.0 {
                let f_long_a = (pt_b - pt_a)
                    .try_normalize()
                    .map_or(Vec3Local::zero(), |u| u.scale(tension));
                let f_long_b = -f_long_a;
                if let Some(rb_a) = world.bodies.get_mut(t_copy.body_a) {
                    rb_a.add_force_at_point(f_long_a.to_glam(), pt_a.to_glam(), false);
                }
                if let Some(rb_b) = world.bodies.get_mut(t_copy.body_b) {
                    rb_b.add_force_at_point(f_long_b.to_glam(), pt_b.to_glam(), false);
                }
            }
        }

        //Recalcula max_tension_n y active_count tras posibles cortes por cizalla o fusión
        let mut max_t = 0.0_f64;
        for i in 0..MAX_TETHERS {
            if out.tensions_n[i] > max_t {
                max_t = out.tensions_n[i];
            }
        }
        out.max_tension_n = max_t;
        out.active_count = self.active_mask.count_ones() as usize;
        out
    }
}

impl Default for TetherPool {
    fn default() -> Self {
        Self::new()
    }
}

#[inline(always)]
fn dynamic_inv_mass(rb: &RigidBody) -> f64 {
    if !rb.is_dynamic() {
        return 0.0;
    }
    let m = rb.mass();
    if m.is_finite() && m > 1e-12 {
        1.0 / m
    } else {
        0.0
    }
}

///Evalúa colisiones Zero-Heap por sub-segmentos `Capsule` sobre cualquier línea `(body_a, p_a)-(body_b, p_b)`
///y aplica fuerzas baricéntricas conservativas `(1-s, s)` o reporta corte por cizalla/fusión térmica.
#[allow(clippy::too_many_arguments)]
pub fn evaluate_and_apply_line_collisions(
    world: &mut PhysicsWorld,
    separation_guards: &SeparationGuardPool,
    aero_world: Option<&AeroWorld>,
    tether_id: u16,
    body_a: RigidBodyHandle,
    pt_a: Vec3Local,
    body_b: RigidBodyHandle,
    pt_b: Vec3Local,
    tension_n: f64,
    cfg: TetherCollisionConfig,
    sim_time_s: f64,
    dt_s: f64,
) -> LineContactOutcome {
    if !cfg.collision_enabled {
        return LineContactOutcome::empty();
    }
    let chord = pt_b - pt_a;
    let total_len = chord.norm();
    if !total_len.is_finite() || total_len <= 1e-6 {
        return LineContactOutcome::empty();
    }

    let (Some(rb_a), Some(rb_b)) = (world.bodies.get(body_a), world.bodies.get(body_b)) else {
        return LineContactOutcome::empty();
    };
    let vel_a = Vec3Local::from_glam(rb_a.velocity_at_point(pt_a.to_glam()));
    let vel_b = Vec3Local::from_glam(rb_b.velocity_at_point(pt_b.to_glam()));
    let inv_mass_a = dynamic_inv_mass(rb_a);
    let inv_mass_b = dynamic_inv_mass(rb_b);

    let sub_k = cfg.sub_segments.clamp(1, MAX_TETHER_SUB_SEGMENTS) as usize;
    let radius = cfg.radius_m.max(1e-3);
    let inv_k = 1.0 / (sub_k as f64);

    //1. Recolecta y deduplica obstáculos por sub-segmento en stack (Zero-Heap)
    let mut contacts = [PendingObstacleContact::empty(); MAX_CONTACTS_PER_TETHER];
    let mut contact_len = 0usize;

    let qp = world.broad_phase.as_query_pipeline(
        world.narrow_phase.query_dispatcher(),
        &world.bodies,
        &world.colliders,
        QueryFilter::new().exclude_sensors(),
    );
    let use_bvh = !qp.bvh.is_empty();

    for k in 0..sub_k {
        let s0 = (k as f64) * inv_k;
        let s1 = ((k + 1) as f64) * inv_k;
        let q0 = (pt_a + chord.scale(s0)).to_glam();
        let q1 = (pt_a + chord.scale(s1)).to_glam();
        let capsule = Capsule::new(q0, q1, radius);
        let seg_aabb = capsule.compute_aabb(&Pose::IDENTITY);

        if use_bvh {
            //Consulta espacial vía QueryPipeline::intersect_aabb_conservative (SmallVec en stack, 0 bytes en heap)
            for (col_h, col) in qp.intersect_aabb_conservative(seg_aabb) {
                consider_candidate_collider(
                    world,
                    separation_guards,
                    body_a,
                    body_b,
                    col_h,
                    col,
                    q0,
                    q1,
                    radius,
                    &seg_aabb,
                    s0,
                    s1,
                    &mut contacts,
                    &mut contact_len,
                );
            }
        } else {
            //Respaldo Zero-Heap cuando el BVH aún no se ha inicializado antes del primer world.step()
            for (col_h, col) in world.colliders.iter() {
                if !qp.filter.test(&world.bodies, col_h, col) {
                    continue;
                }
                consider_candidate_collider(
                    world,
                    separation_guards,
                    body_a,
                    body_b,
                    col_h,
                    col,
                    q0,
                    q1,
                    radius,
                    &seg_aabb,
                    s0,
                    s1,
                    &mut contacts,
                    &mut contact_len,
                );
            }
        }
    }

    if contact_len == 0 {
        return LineContactOutcome::empty();
    }

    //2. Evalúa corte térmico, respuesta normal + polea + fricción y corte por cizalla (sin mutar aún)
    let dt_safe = dt_s.max(1e-6);
    let inv_dt = 1.0 / dt_safe;
    let t_eff = tension_n.max(0.0);
    let k_c = cfg.contact_stiffness_n_m.max(0.0);
    let c_c = cfg.contact_damping_n_s_m.max(0.0);
    let mu_f = cfg.friction_coeff.max(0.0);
    let shear_limit = cfg.shear_break_force_n;
    let melt_limit = cfg.melt_temp_k;

    let mut resolved = [ResolvedContactForce::empty(); MAX_CONTACTS_PER_TETHER];
    let mut resolved_len = 0usize;
    let mut max_fn = 0.0_f64;

    for c in &contacts[..contact_len] {
        if !c.valid || c.depth_m <= 0.0 {
            continue;
        }
        let s = c.s_global.clamp(0.0, 1.0);
        let w_a = 1.0 - s;
        let w_b = s;

        //Fusión térmica contra AeroBodySlice activo
        if melt_limit.is_finite() && melt_limit > 0.0 {
            if let (Some(aw), Some(obs_h)) = (aero_world, c.obstacle_body) {
                if let Some(obs_temp_k) = aw.max_wall_temp_for_body(obs_h) {
                    if obs_temp_k > melt_limit {
                        return LineContactOutcome {
                            contact_count: contact_len,
                            max_normal_force_n: max_fn,
                            contact_force_on_a_local: Vec3Local::zero(),
                            contact_force_on_b_local: Vec3Local::zero(),
                            severed_event: Some(TetherSeveredEvent {
                                tether_id,
                                cause: TetherSeverCause::ThermalMelt,
                                body_a,
                                body_b,
                                obstacle_body: Some(obs_h),
                                contact_s: s,
                                load_n: t_eff,
                                obstacle_temp_k: obs_temp_k,
                                sim_time_s,
                            }),
                        };
                    }
                }
            }
        }

        let p_c = pt_a.scale(w_a) + pt_b.scale(w_b);
        let v_rope = vel_a.scale(w_a) + vel_b.scale(w_b);

        let (v_obs, inv_mass_obs, obs_is_dynamic) = if let Some(obs_h) = c.obstacle_body {
            if let Some(rb_c) = world.bodies.get(obs_h) {
                let v_c = Vec3Local::from_glam(rb_c.velocity_at_point(p_c.to_glam()));
                let im_c = dynamic_inv_mass(rb_c);
                (v_c, im_c, rb_c.is_dynamic())
            } else {
                (Vec3Local::zero(), 0.0, false)
            }
        } else {
            (Vec3Local::zero(), 0.0, false)
        };

        let inv_mass_eff = inv_mass_obs + w_a * w_a * inv_mass_a + w_b * w_b * inv_mass_b;
        if inv_mass_eff <= 1e-12 {
            continue;
        }
        let m_eff = 1.0 / inv_mass_eff;

        let n_hat = c.normal_obs_to_rope;
        let v_rel = v_rope - v_obs;
        let v_n = v_rel.dot(n_hat);
        let d = c.depth_m;

        //Deflexión geométrica por efecto polea y tope dinámico F_cap (PLAN_Multi.md §1.2)
        let theta_def = (d / (total_len * s * (1.0 - s)).max(0.1)).clamp(0.0, core::f64::consts::PI);
        let pulley_term = 2.0 * t_eff * (0.5 * theta_def).sin();
        let f_cap = m_eff * ((-v_n).max(0.0) + d * inv_dt) * inv_dt;
        let f_n = (k_c * d - c_c * v_n + pulley_term).clamp(0.0, f_cap.max(0.0));

        if f_n > max_fn {
            max_fn = f_n;
        }

        //Corte físico por cizalla de impacto
        if shear_limit > 0.0 && f_n > shear_limit {
            return LineContactOutcome {
                contact_count: contact_len,
                max_normal_force_n: max_fn,
                contact_force_on_a_local: Vec3Local::zero(),
                contact_force_on_b_local: Vec3Local::zero(),
                severed_event: Some(TetherSeveredEvent {
                    tether_id,
                    cause: TetherSeverCause::ShearImpact,
                    body_a,
                    body_b,
                    obstacle_body: c.obstacle_body,
                    contact_s: s,
                    load_n: f_n,
                    obstacle_temp_k: 0.0,
                    sim_time_s,
                }),
            };
        }

        if f_n <= 0.0 {
            continue;
        }

        //Fricción tangencial de Coulomb acotada por amortiguamiento de parada c_t = m_eff / dt
        let v_t = v_rel - n_hat.scale(v_n);
        let vt_mag = v_t.norm();
        let f_t = if mu_f > 0.0 && vt_mag > 1e-8 {
            let c_t = m_eff * inv_dt;
            let ft_mag = (mu_f * f_n).min(c_t * vt_mag);
            v_t.scale(-ft_mag / vt_mag)
        } else {
            Vec3Local::zero()
        };

        let f_rope = n_hat.scale(f_n) + f_t;
        resolved[resolved_len] = ResolvedContactForce {
            obstacle_body: if obs_is_dynamic {
                c.obstacle_body
            } else {
                None
            },
            contact_point_local: p_c,
            force_on_rope_local: f_rope,
            s_global: s,
            valid: true,
        };
        resolved_len += 1;
    }

    //3. Distribución baricéntrica exacta (3.ª Ley de Newton): sum(F) = 0 y sum(p x F) = 0
    let mut sum_f_a = Vec3Local::zero();
    let mut sum_f_b = Vec3Local::zero();

    for rc in &resolved[..resolved_len] {
        if !rc.valid {
            continue;
        }
        let w_a = 1.0 - rc.s_global;
        let w_b = rc.s_global;
        let f_a = rc.force_on_rope_local.scale(w_a);
        let f_b = rc.force_on_rope_local.scale(w_b);
        let f_obs = -rc.force_on_rope_local;

        sum_f_a = sum_f_a + f_a;
        sum_f_b = sum_f_b + f_b;

        if let Some(obs_h) = rc.obstacle_body {
            if let Some(rb_c) = world.bodies.get_mut(obs_h) {
                rb_c.add_force_at_point(
                    f_obs.to_glam(),
                    rc.contact_point_local.to_glam(),
                    false,
                );
            }
        }
        if let Some(rb_a) = world.bodies.get_mut(body_a) {
            if rb_a.is_dynamic() {
                rb_a.add_force_at_point(f_a.to_glam(), pt_a.to_glam(), false);
            }
        }
        if let Some(rb_b) = world.bodies.get_mut(body_b) {
            if rb_b.is_dynamic() {
                rb_b.add_force_at_point(f_b.to_glam(), pt_b.to_glam(), false);
            }
        }
    }

    LineContactOutcome {
        contact_count: resolved_len,
        max_normal_force_n: max_fn,
        contact_force_on_a_local: sum_f_a,
        contact_force_on_b_local: sum_f_b,
        severed_event: None,
    }
}

#[allow(clippy::too_many_arguments)]
fn consider_candidate_collider(
    world: &PhysicsWorld,
    separation_guards: &SeparationGuardPool,
    body_a: RigidBodyHandle,
    body_b: RigidBodyHandle,
    col_h: ColliderHandle,
    col: &Collider,
    q0: Vector,
    q1: Vector,
    radius: f64,
    seg_aabb: &Aabb,
    s0: f64,
    s1: f64,
    contacts: &mut [PendingObstacleContact; MAX_CONTACTS_PER_TETHER],
    contact_len: &mut usize,
) {
    if !col.is_enabled() || col.is_sensor() {
        return;
    }
    let obs_body = col.parent();
    if let Some(obs_h) = obs_body {
        if obs_h == body_a || obs_h == body_b {
            return;
        }
        if separation_guards.is_pair_guarded(body_a, obs_h)
            || separation_guards.is_pair_guarded(body_b, obs_h)
        {
            return;
        }
        if let Some(rb) = world.bodies.get(obs_h) {
            if !rb.is_enabled() {
                return;
            }
        } else {
            return;
        }
    }

    let obs_pose = live_collider_pose(world, col);
    let col_aabb = col.shape().compute_aabb(&obs_pose);
    if !seg_aabb.intersects(&col_aabb) {
        return;
    }

    let Some(hit) = capsule_shape_contact_zero_alloc(q0, q1, radius, &obs_pose, col.shape()) else {
        return;
    };
    if hit.depth_m <= 0.0 || !hit.depth_m.is_finite() {
        return;
    }
    let s_global = (s0 + hit.s_sub * (s1 - s0)).clamp(0.0, 1.0);

    //Deduplica por obstáculo conservando mayor penetración o centroide simétrico en empates planos
    for existing in &mut contacts[..*contact_len] {
        let same_obstacle = match (existing.obstacle_body, obs_body) {
            (Some(ea), Some(eb)) => ea == eb,
            _ => existing.collider_h == col_h,
        };
        if same_obstacle {
            let depth_tol = 1e-12 * existing.depth_m.max(1.0);
            if hit.depth_m > existing.depth_m + depth_tol {
                existing.collider_h = col_h;
                existing.s_global = s_global;
                existing.tie_s_min = s_global;
                existing.tie_s_max = s_global;
                existing.depth_m = hit.depth_m;
                existing.normal_obs_to_rope = hit.normal_obs_to_rope;
            } else if (hit.depth_m - existing.depth_m).abs() <= depth_tol {
                existing.tie_s_min = existing.tie_s_min.min(s_global);
                existing.tie_s_max = existing.tie_s_max.max(s_global);
                existing.s_global = 0.5 * (existing.tie_s_min + existing.tie_s_max);
            }
            return;
        }
    }

    if *contact_len < MAX_CONTACTS_PER_TETHER {
        contacts[*contact_len] = PendingObstacleContact {
            collider_h: col_h,
            obstacle_body: obs_body,
            s_global,
            tie_s_min: s_global,
            tie_s_max: s_global,
            depth_m: hit.depth_m,
            normal_obs_to_rope: hit.normal_obs_to_rope,
            valid: true,
        };
        *contact_len += 1;
    }
}

#[inline]
fn live_collider_pose(world: &PhysicsWorld, col: &Collider) -> Pose {
    if let (Some(parent_h), Some(rel)) = (col.parent(), col.position_wrt_parent()) {
        if let Some(rb) = world.bodies.get(parent_h) {
            return *rb.position() * *rel;
        }
    }
    *col.position()
}

//Contacto geométrico exacto sin heap entre sub-segmento cápsula [a, b] y cualquier forma soportada
fn capsule_shape_contact_zero_alloc(
    a: Vector,
    b: Vector,
    r_rope: f64,
    obs_pose: &Pose,
    shape: &dyn Shape,
) -> Option<SegmentContact> {
    if let Some(comp) = shape.as_compound() {
        let mut best: Option<SegmentContact> = None;
        for (sub_pose, sub_shape) in comp.shapes() {
            let world_sub = *obs_pose * *sub_pose;
            if let Some(hit) =
                capsule_shape_contact_zero_alloc(a, b, r_rope, &world_sub, sub_shape.as_ref())
            {
                if best.is_none_or(|b_hit| hit.depth_m > b_hit.depth_m) {
                    best = Some(hit);
                }
            }
        }
        return best;
    }

    if let Some(ball) = shape.as_ball() {
        return capsule_ball_contact(a, b, r_rope, obs_pose.translation, ball.radius);
    }
    if let Some(cuboid) = shape.as_cuboid() {
        return capsule_cuboid_contact(a, b, r_rope, obs_pose, cuboid.half_extents);
    }
    if let Some(cap) = shape.as_capsule() {
        let u0 = *obs_pose * cap.segment.a;
        let u1 = *obs_pose * cap.segment.b;
        return capsule_capsule_contact(a, b, r_rope, u0, u1, cap.radius);
    }
    if let Some(cyl) = shape.as_cylinder() {
        return capsule_cylinder_contact(a, b, r_rope, obs_pose, cyl.half_height, cyl.radius);
    }
    if let Some(cone) = shape.as_cone() {
        return capsule_cone_contact(a, b, r_rope, obs_pose, cone.half_height, cone.radius);
    }
    if let Some(poly) = shape.as_convex_polyhedron() {
        return capsule_convex_polyhedron_contact(a, b, r_rope, obs_pose, poly);
    }
    if let Some(hf) = shape.as_heightfield() {
        return capsule_heightfield_contact(a, b, r_rope, obs_pose, hf);
    }
    if let Some(rc) = shape.as_round_cuboid() {
        return capsule_cuboid_contact(
            a,
            b,
            r_rope + rc.border_radius,
            obs_pose,
            rc.inner_shape.half_extents,
        );
    }
    if let Some(rcyl) = shape.as_round_cylinder() {
        return capsule_cylinder_contact(
            a,
            b,
            r_rope + rcyl.border_radius,
            obs_pose,
            rcyl.inner_shape.half_height,
            rcyl.inner_shape.radius,
        );
    }
    if let Some(rcone) = shape.as_round_cone() {
        return capsule_cone_contact(
            a,
            b,
            r_rope + rcone.border_radius,
            obs_pose,
            rcone.inner_shape.half_height,
            rcone.inner_shape.radius,
        );
    }
    if let Some(rpoly) = shape.as_round_convex_polyhedron() {
        return capsule_convex_polyhedron_contact(
            a,
            b,
            r_rope + rpoly.border_radius,
            obs_pose,
            &rpoly.inner_shape,
        );
    }
    None
}

#[inline]
fn fallback_perpendicular(seg_dir: Vector) -> Vector {
    let ref_axis = if seg_dir.y.abs() < 0.9 {
        Vector::Y
    } else {
        Vector::X
    };
    seg_dir
        .cross(ref_axis)
        .try_normalize()
        .unwrap_or(Vector::Y)
}

#[inline]
fn capsule_ball_contact(
    a: Vector,
    b: Vector,
    r_rope: f64,
    center: Vector,
    ball_radius: f64,
) -> Option<SegmentContact> {
    let d = b - a;
    let len_sq = d.length_squared();
    let s = if len_sq > 1e-18 {
        ((center - a).dot(d) / len_sq).clamp(0.0, 1.0)
    } else {
        0.5
    };
    let q = a + d * s;
    let diff = q - center;
    let dist = diff.length();
    let r_sum = ball_radius + r_rope;
    if dist >= r_sum {
        return None;
    }
    let normal = if dist > 1e-12 {
        diff / dist
    } else {
        fallback_perpendicular(d)
    };
    Some(SegmentContact {
        s_sub: s,
        depth_m: r_sum - dist,
        normal_obs_to_rope: Vec3Local::from_glam(normal),
    })
}

fn capsule_cuboid_contact(
    a: Vector,
    b: Vector,
    r_rope: f64,
    obs_pose: &Pose,
    h: Vector,
) -> Option<SegmentContact> {
    let a_l = obs_pose.inverse_transform_point(a);
    let b_l = obs_pose.inverse_transform_point(b);
    let d_l = b_l - a_l;

    //1. Prueba Liang-Barsky contra el núcleo [-h, +h] para penetración directa del eje de la cuerda
    let mut s_min = 0.0_f64;
    let mut s_max = 1.0_f64;
    let mut hits_core = true;
    let a_arr = [a_l.x, a_l.y, a_l.z];
    let d_arr = [d_l.x, d_l.y, d_l.z];
    let h_arr = [h.x, h.y, h.z];

    for i in 0..3 {
        if d_arr[i].abs() < 1e-15 {
            if a_arr[i] < -h_arr[i] || a_arr[i] > h_arr[i] {
                hits_core = false;
                break;
            }
        } else {
            let inv_d = 1.0 / d_arr[i];
            let t1 = (-h_arr[i] - a_arr[i]) * inv_d;
            let t2 = (h_arr[i] - a_arr[i]) * inv_d;
            s_min = s_min.max(t1.min(t2));
            s_max = s_max.min(t1.max(t2));
            if s_min > s_max {
                hits_core = false;
                break;
            }
        }
    }

    if hits_core {
        let s_mid = 0.5 * (s_min + s_max);
        let p = a_l + d_l * s_mid;
        let margins = [
            (h.x - p.x, Vector::X),
            (h.x + p.x, -Vector::X),
            (h.y - p.y, Vector::Y),
            (h.y + p.y, -Vector::Y),
            (h.z - p.z, Vector::Z),
            (h.z + p.z, -Vector::Z),
        ];
        let mut best_margin = margins[0].0;
        let mut best_n = margins[0].1;
        for &(m, n) in &margins[1..] {
            if m < best_margin {
                best_margin = m;
                best_n = n;
            }
        }
        let n_world = (obs_pose.rotation * best_n).normalize_or_zero();
        return Some(SegmentContact {
            s_sub: s_mid.clamp(0.0, 1.0),
            depth_m: best_margin.max(0.0) + r_rope,
            normal_obs_to_rope: Vec3Local::from_glam(n_world),
        });
    }

    //2. Segmento fuera del núcleo: mínimo exacto por tramos cuadráticos entre cruces de planos +-h
    let mut knots = [0.0_f64; 8];
    knots[0] = 0.0;
    knots[1] = 1.0;
    let mut n_knots = 2usize;

    for i in 0..3 {
        if d_arr[i].abs() > 1e-15 {
            let inv_d = 1.0 / d_arr[i];
            let t_neg = (-h_arr[i] - a_arr[i]) * inv_d;
            if t_neg > 0.0 && t_neg < 1.0 && n_knots < 8 {
                knots[n_knots] = t_neg;
                n_knots += 1;
            }
            let t_pos = (h_arr[i] - a_arr[i]) * inv_d;
            if t_pos > 0.0 && t_pos < 1.0 && n_knots < 8 {
                knots[n_knots] = t_pos;
                n_knots += 1;
            }
        }
    }

    //Ordenamiento por inserción en stack (<= 8 elementos)
    for i in 1..n_knots {
        let key = knots[i];
        let mut j = i;
        while j > 0 && knots[j - 1] > key {
            knots[j] = knots[j - 1];
            j -= 1;
        }
        knots[j] = key;
    }

    let mut tie_s_min = 0.0_f64;
    let mut tie_s_max = 0.0_f64;
    let mut best_dist_sq = f64::INFINITY;
    let mut best_diff = Vector::Y;

    let mut eval_s = |s: f64| {
        let p = a_l + d_l * s;
        let clamped = Vector::new(
            p.x.clamp(-h.x, h.x),
            p.y.clamp(-h.y, h.y),
            p.z.clamp(-h.z, h.z),
        );
        let diff = p - clamped;
        let d2 = diff.length_squared();
        if !best_dist_sq.is_finite() {
            best_dist_sq = d2;
            tie_s_min = s;
            tie_s_max = s;
            best_diff = diff;
            return;
        }
        let tol = 1e-15 * best_dist_sq.max(1.0);
        if d2 + tol < best_dist_sq {
            best_dist_sq = d2;
            tie_s_min = s;
            tie_s_max = s;
            best_diff = diff;
        } else if (d2 - best_dist_sq).abs() <= tol {
            tie_s_min = tie_s_min.min(s);
            tie_s_max = tie_s_max.max(s);
        }
    };

    for &k_s in &knots[..n_knots] {
        eval_s(k_s);
    }

    for seg in 0..(n_knots - 1) {
        let t0 = knots[seg];
        let t1 = knots[seg + 1];
        if t1 - t0 <= 1e-14 {
            continue;
        }
        let tm = 0.5 * (t0 + t1);
        let pm = a_l + d_l * tm;
        let pm_arr = [pm.x, pm.y, pm.z];
        let mut qa = 0.0_f64;
        let mut qb = 0.0_f64;
        for i in 0..3 {
            if pm_arr[i] > h_arr[i] {
                qa += d_arr[i] * d_arr[i];
                qb += d_arr[i] * (a_arr[i] - h_arr[i]);
            } else if pm_arr[i] < -h_arr[i] {
                qa += d_arr[i] * d_arr[i];
                qb += d_arr[i] * (a_arr[i] + h_arr[i]);
            }
        }
        let s_star = if qa > 1e-18 {
            (-qb / qa).clamp(t0, t1)
        } else {
            tm
        };
        eval_s(s_star);
    }

    if best_dist_sq >= r_rope * r_rope {
        return None;
    }
    let best_s = 0.5 * (tie_s_min + tie_s_max);
    let p_best = a_l + d_l * best_s;
    let clamped_best = Vector::new(
        p_best.x.clamp(-h.x, h.x),
        p_best.y.clamp(-h.y, h.y),
        p_best.z.clamp(-h.z, h.z),
    );
    let diff_best = p_best - clamped_best;
    let dist = diff_best.length();
    let n_local = if dist > 1e-12 {
        diff_best / dist
    } else if best_diff.length_squared() > 1e-24 {
        best_diff.normalize()
    } else {
        fallback_perpendicular(d_l)
    };
    let n_world = (obs_pose.rotation * n_local).normalize_or_zero();
    Some(SegmentContact {
        s_sub: best_s.clamp(0.0, 1.0),
        depth_m: r_rope - dist,
        normal_obs_to_rope: Vec3Local::from_glam(n_world),
    })
}

//Distancia exacta segmento-segmento en stack (Ericson §5.1.9) para obstáculo cápsula
fn capsule_capsule_contact(
    p1: Vector,
    q1: Vector,
    r1: f64,
    p2: Vector,
    q2: Vector,
    r2: f64,
) -> Option<SegmentContact> {
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);

    let (s, t) = if a <= 1e-18 && e <= 1e-18 {
        (0.0, 0.0)
    } else if a <= 1e-18 {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(r);
        if e <= 1e-18 {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            let mut s_val = if denom.abs() > 1e-18 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t_val = (b * s_val + f) / e;
            if t_val < 0.0 {
                t_val = 0.0;
                s_val = (-c / a).clamp(0.0, 1.0);
            } else if t_val > 1.0 {
                t_val = 1.0;
                s_val = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s_val, t_val)
        }
    };

    let c1 = p1 + d1 * s;
    let c2 = p2 + d2 * t;
    let diff = c1 - c2;
    let dist = diff.length();
    let r_sum = r1 + r2;
    if dist >= r_sum {
        return None;
    }
    let n = if dist > 1e-12 {
        diff / dist
    } else {
        fallback_perpendicular(d1)
    };
    Some(SegmentContact {
        s_sub: s,
        depth_m: r_sum - dist,
        normal_obs_to_rope: Vec3Local::from_glam(n),
    })
}

//Distancia con signo y normal exterior exacta para un cilindro vertical Y en marco local
#[inline]
fn cylinder_signed_dist_normal(p: Vector, hh: f64, radius: f64) -> (f64, Vector) {
    let r_xz = p.x.hypot(p.z);
    let d_r = r_xz - radius;
    let d_y = p.y.abs() - hh;
    let radial_dir = if r_xz > 1e-12 {
        Vector::new(p.x / r_xz, 0.0, p.z / r_xz)
    } else {
        Vector::X
    };
    let y_sign = if p.y >= 0.0 { 1.0 } else { -1.0 };

    if d_r <= 0.0 && d_y <= 0.0 {
        if d_r > d_y {
            (d_r, radial_dir)
        } else {
            (d_y, Vector::new(0.0, y_sign, 0.0))
        }
    } else {
        let ox = d_r.max(0.0);
        let oy = d_y.max(0.0);
        let dist = ox.hypot(oy);
        let n = if dist > 1e-12 {
            (radial_dir * ox + Vector::new(0.0, y_sign * oy, 0.0)) / dist
        } else {
            radial_dir
        };
        (dist, n)
    }
}

//Minimización unimodal por sección áurea en stack para distancia con signo de sólidos convexos
#[inline]
fn minimize_convex_sd_1d(mut eval: impl FnMut(f64) -> f64) -> f64 {
    const INV_PHI: f64 = 0.618_033_988_749_894_9;
    let mut lo = 0.0_f64;
    let mut hi = 1.0_f64;
    let mut x1 = hi - (hi - lo) * INV_PHI;
    let mut x2 = lo + (hi - lo) * INV_PHI;
    let mut f1 = eval(x1);
    let mut f2 = eval(x2);

    for _ in 0..28 {
        if f1 < f2 {
            hi = x2;
            x2 = x1;
            f2 = f1;
            x1 = hi - (hi - lo) * INV_PHI;
            f1 = eval(x1);
        } else {
            lo = x1;
            x1 = x2;
            f1 = f2;
            x2 = lo + (hi - lo) * INV_PHI;
            f2 = eval(x2);
        }
    }
    let s_mid = 0.5 * (lo + hi);
    let mut best_s = s_mid;
    let mut best_f = eval(s_mid);
    let f0 = eval(0.0);
    if f0 < best_f {
        best_f = f0;
        best_s = 0.0;
    }
    let f_end = eval(1.0);
    if f_end < best_f {
        best_s = 1.0;
    }
    best_s
}

fn capsule_cylinder_contact(
    a: Vector,
    b: Vector,
    r_rope: f64,
    obs_pose: &Pose,
    hh: f64,
    radius: f64,
) -> Option<SegmentContact> {
    let a_l = obs_pose.inverse_transform_point(a);
    let b_l = obs_pose.inverse_transform_point(b);
    let d_l = b_l - a_l;

    let best_s = minimize_convex_sd_1d(|s| cylinder_signed_dist_normal(a_l + d_l * s, hh, radius).0);
    let (sd, n_local) = cylinder_signed_dist_normal(a_l + d_l * best_s, hh, radius);
    if sd >= r_rope {
        return None;
    }
    let n_world = (obs_pose.rotation * n_local).normalize_or_zero();
    Some(SegmentContact {
        s_sub: best_s,
        depth_m: r_rope - sd,
        normal_obs_to_rope: Vec3Local::from_glam(n_world),
    })
}

//Distancia con signo y normal exterior para un cono vertical Y (ápice en +hh, base en -hh)
#[inline]
fn cone_signed_dist_normal(p: Vector, hh: f64, radius: f64) -> (f64, Vector) {
    let r_xz = p.x.hypot(p.z);
    let h = (2.0 * hh).max(1e-9);
    let radial_dir = if r_xz > 1e-12 {
        Vector::new(p.x / r_xz, 0.0, p.z / r_xz)
    } else {
        Vector::X
    };
    //Perfil 2D en (q_r, q_y) con origen en el ápice (0, +hh): borde lateral va de (0, 0) a (radius, -h)
    let qr = r_xz;
    let qy = p.y - hh;
    let e_r = radius;
    let e_y = -h;
    let e_len = e_r.hypot(e_y).max(1e-12);
    let side_n_r = h / e_len;
    let side_n_y = radius / e_len;

    let d_side = qr * side_n_r + qy * side_n_y;
    let d_base = -hh - p.y;

    if d_side <= 0.0 && d_base <= 0.0 {
        if d_side > d_base {
            let n = (radial_dir * side_n_r + Vector::new(0.0, side_n_y, 0.0)).normalize_or_zero();
            (d_side, n)
        } else {
            (d_base, -Vector::Y)
        }
    } else {
        //Proyección exacta en el perfil 2D al borde lateral o disco base
        let t_side = ((qr * e_r + qy * e_y) / (e_len * e_len)).clamp(0.0, 1.0);
        let cr_s = t_side * e_r;
        let cy_s = t_side * e_y;
        let dr_s = qr - cr_s;
        let dy_s = qy - cy_s;
        let d2_side = dr_s * dr_s + dy_s * dy_s;

        let cr_b = qr.min(radius);
        let cy_b = -h;
        let dr_b = qr - cr_b;
        let dy_b = qy - cy_b;
        let d2_base = dr_b * dr_b + dy_b * dy_b;

        let (dr, dy, dist) = if d2_side <= d2_base {
            (dr_s, dy_s, d2_side.sqrt())
        } else {
            (dr_b, dy_b, d2_base.sqrt())
        };
        let n = if dist > 1e-12 {
            (radial_dir * (dr / dist) + Vector::new(0.0, dy / dist, 0.0)).normalize_or_zero()
        } else {
            radial_dir
        };
        (dist, n)
    }
}

fn capsule_cone_contact(
    a: Vector,
    b: Vector,
    r_rope: f64,
    obs_pose: &Pose,
    hh: f64,
    radius: f64,
) -> Option<SegmentContact> {
    let a_l = obs_pose.inverse_transform_point(a);
    let b_l = obs_pose.inverse_transform_point(b);
    let d_l = b_l - a_l;

    let best_s = minimize_convex_sd_1d(|s| cone_signed_dist_normal(a_l + d_l * s, hh, radius).0);
    let (sd, n_local) = cone_signed_dist_normal(a_l + d_l * best_s, hh, radius);
    if sd >= r_rope {
        return None;
    }
    let n_world = (obs_pose.rotation * n_local).normalize_or_zero();
    Some(SegmentContact {
        s_sub: best_s,
        depth_m: r_rope - sd,
        normal_obs_to_rope: Vec3Local::from_glam(n_world),
    })
}

//Contacto cápsula vs casco convexo sin EPA: GJK en stack fuera del sólido y recorte por semiespacios dentro
fn capsule_convex_polyhedron_contact(
    a: Vector,
    b: Vector,
    r_rope: f64,
    obs_pose: &Pose,
    poly: &ConvexPolyhedron,
) -> Option<SegmentContact> {
    let a_l = obs_pose.inverse_transform_point(a);
    let b_l = obs_pose.inverse_transform_point(b);
    let d_l = b_l - a_l;

    //1. Recorte de segmento por los semiespacios de las caras del poliedro convexo
    let faces = poly.faces();
    let vertices = poly.points();
    let face_verts = poly.vertices_adj_to_face();

    let mut s_min = 0.0_f64;
    let mut s_max = 1.0_f64;
    let mut hits_core = !faces.is_empty();
    for face in faces {
        let Some(&v0_idx) = face_verts.get(face.first_vertex_or_edge as usize) else {
            continue;
        };
        let n = face.normal;
        let plane_d = n.dot(vertices[v0_idx as usize]);
        let num = plane_d - n.dot(a_l);
        let den = n.dot(d_l);
        if den.abs() < 1e-15 {
            if num < 0.0 {
                hits_core = false;
                break;
            }
        } else {
            let t = num / den;
            if den > 0.0 {
                s_max = s_max.min(t);
            } else {
                s_min = s_min.max(t);
            }
            if s_min > s_max {
                hits_core = false;
                break;
            }
        }
    }

    if hits_core {
        let s_mid = 0.5 * (s_min + s_max);
        let p = a_l + d_l * s_mid;
        let mut best_margin = f64::INFINITY;
        let mut best_n = Vector::Y;
        for face in faces {
            let Some(&v0_idx) = face_verts.get(face.first_vertex_or_edge as usize) else {
                continue;
            };
            let n = face.normal;
            let margin = n.dot(vertices[v0_idx as usize] - p);
            if margin < best_margin {
                best_margin = margin;
                best_n = n;
            }
        }
        let n_world = (obs_pose.rotation * best_n).normalize_or_zero();
        return Some(SegmentContact {
            s_sub: s_mid.clamp(0.0, 1.0),
            depth_m: best_margin.max(0.0) + r_rope,
            normal_obs_to_rope: Vec3Local::from_glam(n_world),
        });
    }

    //2. Fuera del núcleo: GJK puro (VoronoiSimplex en stack, 0 B en heap) para distancia < r_rope
    let seg = Segment::new(a_l, b_l);
    let mut simplex = VoronoiSimplex::new();
    let init_dir = (a_l - Vector::ZERO).try_normalize().unwrap_or(Vector::X);
    simplex.reset(CsoPoint::from_shapes(&Pose::IDENTITY, &seg, poly, init_dir));
    if let GJKResult::ClosestPoints(pt_seg, pt_poly, _n_seg_to_poly) =
        gjk::closest_points(&Pose::IDENTITY, &seg, poly, r_rope, true, &mut simplex)
    {
        let diff = pt_seg - pt_poly;
        let dist = diff.length();
        if dist < r_rope {
            let len_sq = d_l.length_squared();
            let s = if len_sq > 1e-18 {
                ((pt_seg - a_l).dot(d_l) / len_sq).clamp(0.0, 1.0)
            } else {
                0.5
            };
            let n_local = if dist > 1e-12 {
                diff / dist
            } else {
                fallback_perpendicular(d_l)
            };
            let n_world = (obs_pose.rotation * n_local).normalize_or_zero();
            return Some(SegmentContact {
                s_sub: s,
                depth_m: r_rope - dist,
                normal_obs_to_rope: Vec3Local::from_glam(n_world),
            });
        }
    }
    None
}

//Contacto cápsula vs HeightField usando map_elements_in_local_aabb en stack (0 B en heap)
fn capsule_heightfield_contact(
    a: Vector,
    b: Vector,
    r_rope: f64,
    obs_pose: &Pose,
    hf: &HeightField,
) -> Option<SegmentContact> {
    let a_l = obs_pose.inverse_transform_point(a);
    let b_l = obs_pose.inverse_transform_point(b);
    let d_l = b_l - a_l;

    let mins = Vector::new(
        a_l.x.min(b_l.x) - r_rope,
        a_l.y.min(b_l.y) - r_rope - 2.0,
        a_l.z.min(b_l.z) - r_rope,
    );
    let maxs = Vector::new(
        a_l.x.max(b_l.x) + r_rope,
        a_l.y.max(b_l.y) + r_rope + 2.0,
        a_l.z.max(b_l.z) + r_rope,
    );
    let ls_aabb = Aabb::new(mins, maxs);

    let mut has_hit = false;
    let mut best_depth = 0.0_f64;
    let mut tie_s_min = 0.5_f64;
    let mut tie_s_max = 0.5_f64;
    let mut best_n = Vec3Local::new(0.0, 1.0, 0.0);
    const SAMPLES: [f64; 5] = [0.0, 0.25, 0.5, 0.75, 1.0];

    hf.map_elements_in_local_aabb(&ls_aabb, &mut |_, tri: &Triangle| {
        let Some(raw_n) = tri.normal() else {
            return;
        };
        let n_up = if raw_n.y >= 0.0 { raw_n } else { -raw_n };
        if n_up.y < 1e-4 {
            return;
        }
        for &s in &SAMPLES {
            let p = a_l + d_l * s;
            if !point_in_triangle_xz(p, tri.a, tri.b, tri.c) {
                continue;
            }
            let signed_h = (p - tri.a).dot(n_up);
            if signed_h < r_rope {
                let depth = (r_rope - signed_h).min(2.0);
                let tol = 1e-12 * best_depth.max(1.0);
                if !has_hit || depth > best_depth + tol {
                    let n_world = (obs_pose.rotation * n_up).normalize_or_zero();
                    has_hit = true;
                    best_depth = depth;
                    tie_s_min = s;
                    tie_s_max = s;
                    best_n = Vec3Local::from_glam(n_world);
                } else if (depth - best_depth).abs() <= tol {
                    tie_s_min = tie_s_min.min(s);
                    tie_s_max = tie_s_max.max(s);
                }
            }
        }
    });

    if has_hit {
        Some(SegmentContact {
            s_sub: (0.5 * (tie_s_min + tie_s_max)).clamp(0.0, 1.0),
            depth_m: best_depth,
            normal_obs_to_rope: best_n,
        })
    } else {
        None
    }
}

#[inline]
fn point_in_triangle_xz(p: Vector, a: Vector, b: Vector, c: Vector) -> bool {
    let v0x = c.x - a.x;
    let v0z = c.z - a.z;
    let v1x = b.x - a.x;
    let v1z = b.z - a.z;
    let v2x = p.x - a.x;
    let v2z = p.z - a.z;

    let dot00 = v0x * v0x + v0z * v0z;
    let dot01 = v0x * v1x + v0z * v1z;
    let dot02 = v0x * v2x + v0z * v2z;
    let dot11 = v1x * v1x + v1z * v1z;
    let dot12 = v1x * v2x + v1z * v2z;

    let denom = dot00 * dot11 - dot01 * dot01;
    if denom.abs() <= 1e-18 {
        return false;
    }
    let inv = 1.0 / denom;
    let u = (dot11 * dot02 - dot01 * dot12) * inv;
    let v = (dot00 * dot12 - dot01 * dot02) * inv;
    u >= -1e-6 && v >= -1e-6 && (u + v) <= 1.0 + 1e-6
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::collisions::{stage_mutual_groups, GROUP_STAGE_0, GROUP_STAGE_1};

    #[test]
    fn tether_pool_is_unilateral_and_severs_on_overtension() {
        let mut world = PhysicsWorld::new();
        let (ha, _) = world.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(0.0, 10.0, 0.0))
                .can_sleep(false),
            ColliderBuilder::ball(0.5).density(1.0),
        );
        let (hb, _) = world.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(0.0, 8.0, 0.0))
                .can_sleep(false),
            ColliderBuilder::ball(0.5).density(1.0),
        );

        let mut pool = TetherPool::new();
        let tid = pool
            .add_tether(
                ha,
                hb,
                TetherSpec {
                    anchor_a_body: Vec3Body::zero(),
                    anchor_b_body: Vec3Body::zero(),
                    rest_len: 3.0,
                    max_len: 5.0,
                    reel_rate: 0.0,
                    stiffness: 10_000.0,
                    damping: 0.0,
                    max_tension_n: 5_000.0,
                    pyro_group_mask: 1,
                    ..TetherSpec::inactive()
                },
            )
            .unwrap();

        //Distancia 2.0 m < rest_len 3.0 m -> holgura total, fuerza nula (sin compresión)
        let slack = pool.step_evaluate(&world.bodies, 0.01);
        assert_eq!(slack.total_tension_n, 0.0);
        assert!(pool.tethers[tid].active);

        //Estiramiento de 0.2 m -> T = 2,000 N < 5,000 N (activo y acción-reacción exacta)
        world.bodies[hb].set_translation(Vector::new(0.0, 6.8, 0.0), false);
        let taut = pool.step_evaluate(&world.bodies, 0.01);
        assert!((taut.tensions_n[tid] - 2_000.0).abs() < 1e-9);
        assert!((taut.force_on_a_local[tid] + taut.force_on_b_local[tid]).norm() < 1e-12);

        //Estiramiento de 1.0 m -> T = 10,000 N > 5,000 N -> rotura emergente por sobrecarga
        world.bodies[hb].set_translation(Vector::new(0.0, 6.0, 0.0), false);
        let snapped = pool.step_evaluate(&world.bodies, 0.01);
        assert_eq!(snapped.total_tension_n, 0.0);
        assert_eq!(snapped.over_tension_severed_mask, 1 << tid);
        assert!(!pool.tethers[tid].active);
        assert!(pool.tethers[tid].severed);
        assert_eq!(pool.tethers[tid].sever_cause, TetherSeverCause::OverTension);
        let ev = pool.severed_events.pop().expect("evento de sobretensión");
        assert_eq!(ev.cause, TetherSeverCause::OverTension);
    }

    #[test]
    fn capsule_cuboid_contact_detects_core_penetration_and_outer_radius_accurately() {
        let pose = Pose::from_translation(Vector::new(0.0, 0.50, 0.0));
        let half = Vector::new(0.4, 0.4, 0.4);
        //Cuerda a y=0.12: penetra 0.02 m en el núcleo (-Y face en y=0.10) + radio 0.025 m = 0.045 m
        let hit_core = capsule_cuboid_contact(
            Vector::new(-5.0, 0.12, 0.0),
            Vector::new(5.0, 0.12, 0.0),
            0.025,
            &pose,
            half,
        )
        .expect("contacto en núcleo");
        assert!((hit_core.s_sub - 0.5).abs() < 1e-9);
        assert!((hit_core.depth_m - 0.045).abs() < 1e-9);
        assert!((hit_core.normal_obs_to_rope.y() + 1.0).abs() < 1e-9);

        //Cuerda a y=0.09: fuera del núcleo a 0.01 m de la cara inferior, dentro de radio 0.025 m -> d = 0.015 m
        let hit_outer = capsule_cuboid_contact(
            Vector::new(-5.0, 0.09, 0.0),
            Vector::new(5.0, 0.09, 0.0),
            0.025,
            &Pose::from_translation(Vector::new(0.0, 0.50, 0.0)),
            Vector::new(0.4, 0.4, 0.4),
        )
        .expect("contacto por radio exterior");
        assert!((hit_outer.s_sub - 0.5).abs() < 1e-9);
        assert!((hit_outer.depth_m - 0.015).abs() < 1e-9);

        //Bloque separado 0.2 m de la cuerda -> sin contacto
        let miss = capsule_cuboid_contact(
            Vector::new(-5.0, 0.0, 0.0),
            Vector::new(5.0, 0.0, 0.0),
            0.025,
            &Pose::from_translation(Vector::new(0.0, 0.65, 0.0)),
            half,
        );
        assert!(miss.is_none());

        //Verifica exclusión de pares en SeparationGuardPool
        let mut world = PhysicsWorld::new();
        let (ha, _) = world.insert(
            RigidBodyBuilder::dynamic().translation(Vector::new(-2.0, 0.0, 0.0)),
            ColliderBuilder::compound(vec![(Pose::IDENTITY, SharedShape::ball(0.2))])
                .density(0.0)
                .collision_groups(stage_mutual_groups(GROUP_STAGE_0)),
        );
        let (hb, _) = world.insert(
            RigidBodyBuilder::dynamic().translation(Vector::new(2.0, 0.0, 0.0)),
            ColliderBuilder::compound(vec![(Pose::IDENTITY, SharedShape::ball(0.2))])
                .density(0.0)
                .collision_groups(stage_mutual_groups(GROUP_STAGE_0)),
        );
        let (hc, _) = world.insert(
            RigidBodyBuilder::dynamic().translation(Vector::new(0.0, 0.0, 0.0)),
            ColliderBuilder::compound(vec![(Pose::IDENTITY, SharedShape::ball(0.3))])
                .density(0.0)
                .collision_groups(stage_mutual_groups(GROUP_STAGE_1)),
        );
        let mut guards = SeparationGuardPool::new();
        assert!(guards.register_pair_default(&mut world, ha, hc));
        let out = evaluate_and_apply_line_collisions(
            &mut world,
            &guards,
            None,
            0,
            ha,
            Vec3Local::new(-2.0, 0.0, 0.0),
            hb,
            Vec3Local::new(2.0, 0.0, 0.0),
            1_000.0,
            TetherCollisionConfig::enabled_defaults(),
            0.0,
            0.005,
        );
        assert_eq!(out.contact_count, 0);
    }
}
