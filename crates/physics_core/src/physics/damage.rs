//Pool prealocado de joints rompibles, colector Zero-Heap de CONTACT_FORCE_EVENTS y cola de fallo estructural.

use core::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

use rapier3d_f64::prelude::*;

use crate::physics::collisions::{
    ensure_ccd_enabled, SeparationGuardPool, GROUP_DEBRIS, GROUP_TERRAIN,
};

//Capacidad fija del pool de joints rompibles (PLAN_SIMGEN §6 G3b)
pub const MAX_BREAKABLE_JOINTS: usize = 32;

//Capacidad fija (potencia de 2) de eventos de fuerza de contacto retenidos por sub-step
pub const MAX_CONTACT_FORCE_EVENTS: usize = 64;

//Capacidad fija (potencia de 2) del ring-buffer de eventos de fallo estructural
pub const MAX_STRUCTURAL_EVENTS: usize = 64;

//Máximo de colisionadores por cuerpo actualizados en stack al romper un joint
const MAX_COLLIDERS_PER_BROKEN_BODY: usize = 4;

///Muestra compacta de un evento `CONTACT_FORCE_EVENTS` drenado sin asignaciones en heap.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactForceSample {
    pub collider1: ColliderHandle,
    pub collider2: ColliderHandle,
    pub body1: RigidBodyHandle,
    pub body2: RigidBodyHandle,
    pub total_force_magnitude_n: f64,
    pub dt_s: f64,
}

impl ContactForceSample {
    #[inline]
    pub fn empty() -> Self {
        Self {
            collider1: ColliderSet::invalid_handle(),
            collider2: ColliderSet::invalid_handle(),
            body1: RigidBodyHandle::invalid(),
            body2: RigidBodyHandle::invalid(),
            total_force_magnitude_n: 0.0,
            dt_s: 0.0,
        }
    }
}

impl Default for ContactForceSample {
    fn default() -> Self {
        Self::empty()
    }
}

#[derive(Debug)]
struct ContactForceRing {
    events: [ContactForceSample; MAX_CONTACT_FORCE_EVENTS],
    len: usize,
    dropped: u64,
}

impl ContactForceRing {
    #[inline]
    fn new() -> Self {
        Self {
            events: [ContactForceSample::empty(); MAX_CONTACT_FORCE_EVENTS],
            len: 0,
            dropped: 0,
        }
    }

    //Inserta un evento; si está lleno conserva siempre las mayores fuerzas de impacto
    #[inline]
    fn push(&mut self, sample: ContactForceSample) {
        if self.len < MAX_CONTACT_FORCE_EVENTS {
            self.events[self.len] = sample;
            self.len += 1;
            return;
        }
        let mut min_idx = 0usize;
        let mut min_force = self.events[0].total_force_magnitude_n;
        for i in 1..MAX_CONTACT_FORCE_EVENTS {
            let f = self.events[i].total_force_magnitude_n;
            if f < min_force {
                min_force = f;
                min_idx = i;
            }
        }
        if sample.total_force_magnitude_n > min_force {
            self.events[min_idx] = sample;
        }
        self.dropped += 1;
    }
}

///Colector `EventHandler` Zero-Heap y `Sync` para drenar `CONTACT_FORCE_EVENTS` sin `Vec` ni `HashMap`.
#[derive(Debug)]
pub struct ContactForceCollector {
    ring: Mutex<ContactForceRing>,
    pending_count: AtomicUsize,
}

impl ContactForceCollector {
    ///Crea un colector prealocado en stack sin asignaciones dinámicas.
    pub fn new() -> Self {
        Self {
            ring: Mutex::new(ContactForceRing::new()),
            pending_count: AtomicUsize::new(0),
        }
    }

    ///Devuelve la cantidad de eventos pendientes desde el último paso físico.
    #[inline]
    pub fn pending_len(&self) -> usize {
        self.pending_count.load(Ordering::Relaxed)
    }

    ///Limpia el buffer de eventos antes de iniciar un nuevo paso de `physics_pipeline`.
    #[inline]
    pub fn clear(&self) {
        if self.pending_count.load(Ordering::Relaxed) == 0 {
            return;
        }
        if let Ok(mut guard) = self.ring.lock() {
            guard.len = 0;
        }
        self.pending_count.store(0, Ordering::Relaxed);
    }

    ///Drena todos los eventos capturados hacia un slice fijo prealocado y vacía el colector.
    pub fn drain_into(&self, out: &mut [ContactForceSample]) -> usize {
        if self.pending_count.load(Ordering::Relaxed) == 0 || out.is_empty() {
            return 0;
        }
        let Ok(mut guard) = self.ring.lock() else {
            return 0;
        };
        let n = guard.len.min(out.len());
        out[..n].copy_from_slice(&guard.events[..n]);
        guard.len = 0;
        self.pending_count.store(0, Ordering::Relaxed);
        n
    }

    ///Devuelve cuántos eventos excedieron la capacidad fija en sub-steps saturados.
    pub fn dropped_count(&self) -> u64 {
        self.ring.lock().map_or(0, |g| g.dropped)
    }
}

impl Default for ContactForceCollector {
    fn default() -> Self {
        Self::new()
    }
}

impl EventHandler for ContactForceCollector {
    #[inline]
    fn handle_collision_event(
        &self,
        _bodies: &RigidBodySet,
        _colliders: &ColliderSet,
        _event: CollisionEvent,
        _contact_pair: Option<&ContactPair>,
    ) {
    }

    #[inline]
    fn handle_contact_force_event(
        &self,
        dt: Real,
        _bodies: &RigidBodySet,
        colliders: &ColliderSet,
        contact_pair: &ContactPair,
        total_force_magnitude: Real,
    ) {
        let c1 = contact_pair.collider1;
        let c2 = contact_pair.collider2;
        let body1 = colliders
            .get(c1)
            .and_then(|c| c.parent())
            .unwrap_or_else(RigidBodyHandle::invalid);
        let body2 = colliders
            .get(c2)
            .and_then(|c| c.parent())
            .unwrap_or_else(RigidBodyHandle::invalid);

        if let Ok(mut guard) = self.ring.lock() {
            guard.push(ContactForceSample {
                collider1: c1,
                collider2: c2,
                body1,
                body2,
                total_force_magnitude_n: total_force_magnitude,
                dt_s: dt,
            });
            self.pending_count.store(guard.len, Ordering::Relaxed);
        }
    }

    #[inline]
    fn handle_soft_body_tear_event(&self, _soft_bodies: &SoftBodySet, _event: &SoftBodyTearEvent) {}
}

///Activa `ActiveEvents::CONTACT_FORCE_EVENTS` en un colisionador ajustando su umbral al mínimo activo.
#[inline]
pub fn enable_contact_force_events(
    colliders: &mut ColliderSet,
    handle: ColliderHandle,
    threshold_n: f64,
) -> bool {
    let Some(col) = colliders.get_mut(handle) else {
        return false;
    };
    let clamped_threshold = threshold_n.max(0.0);
    let prev_events = col.active_events();
    let next_threshold = if prev_events.contains(ActiveEvents::CONTACT_FORCE_EVENTS) {
        col.contact_force_event_threshold().min(clamped_threshold)
    } else {
        clamped_threshold
    };
    col.set_active_events(prev_events | ActiveEvents::CONTACT_FORCE_EVENTS);
    col.set_contact_force_event_threshold(next_threshold);
    true
}

///Activa `ActiveEvents::CONTACT_FORCE_EVENTS` en todos los colisionadores adjuntos a un cuerpo.
pub fn enable_body_contact_force_events(
    world: &mut PhysicsWorld,
    body: RigidBodyHandle,
    threshold_n: f64,
) -> usize {
    let Some(rb) = world.bodies.get(body) else {
        return 0;
    };
    let invalid = ColliderSet::invalid_handle();
    let mut cols = [invalid; MAX_COLLIDERS_PER_BROKEN_BODY];
    let slice = rb.colliders();
    let n = slice.len().min(MAX_COLLIDERS_PER_BROKEN_BODY);
    cols[..n].copy_from_slice(&slice[..n]);

    let mut updated = 0usize;
    for &col_h in &cols[..n] {
        if enable_contact_force_events(&mut world.colliders, col_h, threshold_n) {
            updated += 1;
        }
    }
    updated
}

///Descriptor de un joint rompible prealocado en `JointPool`.
#[derive(Debug, Clone, Copy)]
pub struct BreakableJoint {
    pub joint_handle: ImpulseJointHandle,
    pub body_a: RigidBodyHandle,
    pub body_b: RigidBodyHandle,
    pub max_force_n: f64,
    pub broken: bool,
    pub active: bool,
    pub use_separation_guard: bool,
}

impl BreakableJoint {
    #[inline]
    pub fn empty() -> Self {
        Self {
            joint_handle: ImpulseJointHandle::invalid(),
            body_a: RigidBodyHandle::invalid(),
            body_b: RigidBodyHandle::invalid(),
            max_force_n: 0.0,
            broken: false,
            active: false,
            use_separation_guard: false,
        }
    }
}

impl Default for BreakableJoint {
    fn default() -> Self {
        Self::empty()
    }
}

///Evento emitido cuando una carga de contacto excede `joint.max_force_n` y rompe la unión.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StructuralFailureEvent {
    pub joint_slot: u16,
    pub joint_handle: ImpulseJointHandle,
    pub body_a: RigidBodyHandle,
    pub body_b: RigidBodyHandle,
    pub impact_collider_1: ColliderHandle,
    pub impact_collider_2: ColliderHandle,
    pub impact_force_n: f64,
    pub max_force_n: f64,
    pub sim_time_s: f64,
}

impl StructuralFailureEvent {
    #[inline]
    pub fn empty() -> Self {
        Self {
            joint_slot: 0,
            joint_handle: ImpulseJointHandle::invalid(),
            body_a: RigidBodyHandle::invalid(),
            body_b: RigidBodyHandle::invalid(),
            impact_collider_1: ColliderSet::invalid_handle(),
            impact_collider_2: ColliderSet::invalid_handle(),
            impact_force_n: 0.0,
            max_force_n: 0.0,
            sim_time_s: 0.0,
        }
    }
}

impl Default for StructuralFailureEvent {
    fn default() -> Self {
        Self::empty()
    }
}

///Ring-buffer fijo Zero-Heap de eventos de fallo estructural.
#[derive(Debug, Clone)]
pub struct StructuralFailureQueue {
    events: [StructuralFailureEvent; MAX_STRUCTURAL_EVENTS],
    head: usize,
    len: usize,
    total_emitted: u64,
    dropped_count: u64,
}

impl StructuralFailureQueue {
    #[inline]
    pub fn new() -> Self {
        Self {
            events: [StructuralFailureEvent::empty(); MAX_STRUCTURAL_EVENTS],
            head: 0,
            len: 0,
            total_emitted: 0,
            dropped_count: 0,
        }
    }

    ///Inserta un evento en O(1); si está llena sobrescribe el más antiguo.
    #[inline]
    pub fn push(&mut self, event: StructuralFailureEvent) {
        const MASK: usize = MAX_STRUCTURAL_EVENTS - 1;
        if self.len < MAX_STRUCTURAL_EVENTS {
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
    pub fn pop(&mut self) -> Option<StructuralFailureEvent> {
        if self.len == 0 {
            return None;
        }
        const MASK: usize = MAX_STRUCTURAL_EVENTS - 1;
        let ev = self.events[self.head];
        self.head = (self.head + 1) & MASK;
        self.len -= 1;
        Some(ev)
    }

    ///Consulta el evento más antiguo sin extraerlo.
    #[inline]
    pub fn peek(&self) -> Option<&StructuralFailureEvent> {
        if self.len == 0 {
            None
        } else {
            Some(&self.events[self.head])
        }
    }

    ///Accede por índice lógico `0..len` desde el evento más antiguo al más reciente.
    #[inline]
    pub fn get(&self, offset: usize) -> Option<&StructuralFailureEvent> {
        if offset >= self.len {
            return None;
        }
        const MASK: usize = MAX_STRUCTURAL_EVENTS - 1;
        Some(&self.events[(self.head + offset) & MASK])
    }

    ///Copia hasta `out.len()` eventos en un slice prealocado devolviendo los extraídos.
    pub fn drain_into(&mut self, out: &mut [StructuralFailureEvent]) -> usize {
        let mut written = 0;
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

impl Default for StructuralFailureQueue {
    fn default() -> Self {
        Self::new()
    }
}

///Pool fijo `[BreakableJoint; 32]` que evalúa impactos y rompe joints sin asignaciones de heap.
#[derive(Debug, Clone)]
pub struct JointPool {
    joints: [BreakableJoint; MAX_BREAKABLE_JOINTS],
    occupied_mask: u32,
    active_mask: u32,
}

impl JointPool {
    ///Crea un pool vacío prealocado en stack.
    #[inline]
    pub fn new() -> Self {
        Self {
            joints: [BreakableJoint::empty(); MAX_BREAKABLE_JOINTS],
            occupied_mask: 0,
            active_mask: 0,
        }
    }

    ///Inserta un joint en `world.impulse_joints`, activa `CONTACT_FORCE_EVENTS` y registra el slot.
    pub fn insert_joint(
        &mut self,
        world: &mut PhysicsWorld,
        body_a: RigidBodyHandle,
        body_b: RigidBodyHandle,
        joint: impl Into<GenericJoint>,
        max_force_n: f64,
        use_separation_guard: bool,
    ) -> Option<usize> {
        if body_a == body_b || self.occupied_mask == u32::MAX {
            return None;
        }
        let joint_handle = world.impulse_joints.insert(body_a, body_b, joint, true);
        let slot = self.register_existing_joint(
            world,
            joint_handle,
            body_a,
            body_b,
            max_force_n,
            use_separation_guard,
        );
        if slot.is_none() {
            let _ = world.impulse_joints.remove(joint_handle, true);
        }
        slot
    }

    ///Registra un joint ya insertado en `world` y habilita `CONTACT_FORCE_EVENTS` en ambos cuerpos.
    pub fn register_existing_joint(
        &mut self,
        world: &mut PhysicsWorld,
        joint_handle: ImpulseJointHandle,
        body_a: RigidBodyHandle,
        body_b: RigidBodyHandle,
        max_force_n: f64,
        use_separation_guard: bool,
    ) -> Option<usize> {
        if body_a == body_b || self.occupied_mask == u32::MAX {
            return None;
        }
        let slot = (!self.occupied_mask).trailing_zeros() as usize;
        if slot >= MAX_BREAKABLE_JOINTS {
            return None;
        }
        let limit_n = max_force_n.max(1e-6);

        let _ = ensure_ccd_enabled(&mut world.bodies, body_a);
        let _ = ensure_ccd_enabled(&mut world.bodies, body_b);
        let _ = enable_body_contact_force_events(world, body_a, limit_n);
        let _ = enable_body_contact_force_events(world, body_b, limit_n);

        self.joints[slot] = BreakableJoint {
            joint_handle,
            body_a,
            body_b,
            max_force_n: limit_n,
            broken: false,
            active: true,
            use_separation_guard,
        };
        let bit = 1u32 << slot;
        self.occupied_mask |= bit;
        self.active_mask |= bit;
        Some(slot)
    }

    ///Libera un slot para reutilizarlo en misiones o estructuras posteriores.
    #[inline]
    pub fn release_slot(&mut self, slot: usize) -> bool {
        if slot >= MAX_BREAKABLE_JOINTS || (self.occupied_mask & (1u32 << slot)) == 0 {
            return false;
        }
        let bit = 1u32 << slot;
        self.occupied_mask &= !bit;
        self.active_mask &= !bit;
        self.joints[slot] = BreakableJoint::empty();
        true
    }

    ///Devuelve el descriptor del joint en `slot` si está ocupado.
    #[inline]
    pub fn get(&self, slot: usize) -> Option<&BreakableJoint> {
        if slot < MAX_BREAKABLE_JOINTS && (self.occupied_mask & (1u32 << slot)) != 0 {
            Some(&self.joints[slot])
        } else {
            None
        }
    }

    ///Expone el arreglo completo de 32 joints prealocados.
    #[inline]
    pub fn joints(&self) -> &[BreakableJoint; MAX_BREAKABLE_JOINTS] {
        &self.joints
    }

    ///Cantidad de joints actualmente intactos y monitoreados.
    #[inline]
    pub fn active_count(&self) -> usize {
        self.active_mask.count_ones() as usize
    }

    ///Cantidad total de slots ocupados (intactos + rotos no liberados).
    #[inline]
    pub fn occupied_count(&self) -> usize {
        self.occupied_mask.count_ones() as usize
    }

    ///Cantidad de joints que se rompieron y aún permanecen registrados en el pool.
    #[inline]
    pub fn broken_count(&self) -> usize {
        (self.occupied_mask & !self.active_mask).count_ones() as usize
    }

    ///Limpia por completo el pool sin liberar ni reasignar memoria.
    pub fn clear(&mut self) {
        for j in &mut self.joints {
            *j = BreakableJoint::empty();
        }
        self.occupied_mask = 0;
        self.active_mask = 0;
    }

    ///Drena `collector` tras `physics_pipeline.step()` sin alocar y rompe los joints sobrecargados.
    pub fn process_contact_force_events(
        &mut self,
        collector: &ContactForceCollector,
        world: &mut PhysicsWorld,
        separation_guards: &mut SeparationGuardPool,
        failures: &mut StructuralFailureQueue,
        sim_time_s: f64,
    ) -> usize {
        let mut drained = [ContactForceSample::empty(); MAX_CONTACT_FORCE_EVENTS];
        let count = collector.drain_into(&mut drained);
        if count == 0 || self.active_mask == 0 {
            return 0;
        }
        self.process_samples(
            &drained[..count],
            world,
            separation_guards,
            failures,
            sim_time_s,
        )
    }

    ///Evalúa un slice de muestras de fuerza de contacto contra los joints intactos (Zero-Heap).
    pub fn process_samples(
        &mut self,
        samples: &[ContactForceSample],
        world: &mut PhysicsWorld,
        separation_guards: &mut SeparationGuardPool,
        failures: &mut StructuralFailureQueue,
        sim_time_s: f64,
    ) -> usize {
        if samples.is_empty() || self.active_mask == 0 {
            return 0;
        }
        let mut broken_now = 0usize;

        for &ev in samples {
            let mut mask = self.active_mask;
            while mask != 0 {
                let slot = mask.trailing_zeros() as usize;
                mask &= mask - 1;
                let joint = &mut self.joints[slot];
                let involves_joint = joint.body_a == ev.body1
                    || joint.body_a == ev.body2
                    || joint.body_b == ev.body1
                    || joint.body_b == ev.body2;
                if !involves_joint || ev.total_force_magnitude_n <= joint.max_force_n {
                    continue;
                }

                let j_handle = joint.joint_handle;
                let body_a = joint.body_a;
                let body_b = joint.body_b;
                let max_force_n = joint.max_force_n;
                let use_guard = joint.use_separation_guard;

                joint.broken = true;
                joint.active = false;
                self.active_mask &= !(1u32 << slot);

                let _ = world.impulse_joints.remove(j_handle, false);
                if world.bodies.get(body_a).is_some_and(|b| b.is_sleeping()) {
                    world.islands.wake_up(&mut world.bodies, body_a, true);
                }
                if world.bodies.get(body_b).is_some_and(|b| b.is_sleeping()) {
                    world.islands.wake_up(&mut world.bodies, body_b, true);
                }
                let _ = ensure_ccd_enabled(&mut world.bodies, body_a);
                let _ = ensure_ccd_enabled(&mut world.bodies, body_b);
                enable_mutual_body_collision(world, body_a, body_b);
                if use_guard {
                    let _ = separation_guards.register_body_separation(world, body_a, body_b);
                }

                failures.push(StructuralFailureEvent {
                    joint_slot: slot as u16,
                    joint_handle: j_handle,
                    body_a,
                    body_b,
                    impact_collider_1: ev.collider1,
                    impact_collider_2: ev.collider2,
                    impact_force_n: ev.total_force_magnitude_n,
                    max_force_n,
                    sim_time_s,
                });
                broken_now += 1;
            }
        }
        broken_now
    }
}

impl Default for JointPool {
    fn default() -> Self {
        Self::new()
    }
}

//Habilita colisión mutua inmediata entre los colisionadores de dos cuerpos tras romperse su joint
fn enable_mutual_body_collision(
    world: &mut PhysicsWorld,
    body_a: RigidBodyHandle,
    body_b: RigidBodyHandle,
) {
    let invalid = ColliderSet::invalid_handle();
    let mut cols_a = [invalid; MAX_COLLIDERS_PER_BROKEN_BODY];
    let mut cols_b = [invalid; MAX_COLLIDERS_PER_BROKEN_BODY];
    let count_a = world.bodies.get(body_a).map_or(0, |rb| {
        let slice = rb.colliders();
        let n = slice.len().min(MAX_COLLIDERS_PER_BROKEN_BODY);
        cols_a[..n].copy_from_slice(&slice[..n]);
        n
    });
    let count_b = world.bodies.get(body_b).map_or(0, |rb| {
        let slice = rb.colliders();
        let n = slice.len().min(MAX_COLLIDERS_PER_BROKEN_BODY);
        cols_b[..n].copy_from_slice(&slice[..n]);
        n
    });

    for &ca in &cols_a[..count_a] {
        for &cb in &cols_b[..count_b] {
            let (Some(ga), Some(gb)) = (
                world.colliders.get(ca).map(|c| c.collision_groups()),
                world.colliders.get(cb).map(|c| c.collision_groups()),
            ) else {
                continue;
            };
            //Si una pieza tenía grupos vacíos antes de desprenderse, la promueve a escombro con terreno
            let mem_a = if ga.memberships.is_empty() {
                GROUP_DEBRIS
            } else {
                ga.memberships
            };
            let mem_b = if gb.memberships.is_empty() {
                GROUP_DEBRIS
            } else {
                gb.memberships
            };
            let base_filter_a = if ga.memberships.is_empty() {
                ga.filter | GROUP_TERRAIN
            } else {
                ga.filter
            };
            let base_filter_b = if gb.memberships.is_empty() {
                gb.filter | GROUP_TERRAIN
            } else {
                gb.filter
            };
            let next_a = InteractionGroups::new(mem_a, base_filter_a | mem_b, ga.test_mode);
            let next_b = InteractionGroups::new(mem_b, base_filter_b | mem_a, gb.test_mode);
            world.colliders[ca].set_collision_groups(next_a);
            world.colliders[cb].set_collision_groups(next_b);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::collisions::{
        compound_ball_collider, separable_rigid_body_builder, vehicle_interaction_groups,
        GROUP_STAGE_0, GROUP_STAGE_1,
    };

    #[test]
    fn structural_failure_queue_preserves_fifo_and_wraps_cleanly() {
        let mut q = StructuralFailureQueue::new();
        assert!(q.is_empty());

        for i in 0..(MAX_STRUCTURAL_EVENTS + 6) {
            let mut ev = StructuralFailureEvent::empty();
            ev.joint_slot = i as u16;
            ev.impact_force_n = 10_000.0 + (i as f64);
            q.push(ev);
        }

        assert_eq!(q.len(), MAX_STRUCTURAL_EVENTS);
        assert_eq!(q.total_emitted(), (MAX_STRUCTURAL_EVENTS + 6) as u64);
        assert_eq!(q.dropped_count(), 6);
        assert_eq!(q.peek().unwrap().joint_slot, 6);

        for expected in 6..(MAX_STRUCTURAL_EVENTS + 6) {
            let ev = q.pop().expect("evento presente");
            assert_eq!(ev.joint_slot, expected as u16);
        }
        assert!(q.is_empty());
    }

    #[test]
    fn joint_pool_breaks_joint_removes_from_rapier_and_enables_mutual_collision() {
        let mut world = PhysicsWorld::new();
        let (body_a, col_a) = world.insert(
            separable_rigid_body_builder(Pose::IDENTITY, Vector::ZERO, Vector::ZERO),
            compound_ball_collider(
                0.5,
                vehicle_interaction_groups(GROUP_STAGE_0, GROUP_TERRAIN),
                0.5,
                0.1,
            ),
        );
        let (body_b, col_b) = world.insert(
            separable_rigid_body_builder(
                Pose::from_translation(Vector::new(1.2, 0.0, 0.0)),
                Vector::ZERO,
                Vector::ZERO,
            ),
            compound_ball_collider(
                0.4,
                vehicle_interaction_groups(GROUP_STAGE_1, GROUP_TERRAIN),
                0.5,
                0.1,
            ),
        );

        let fixed = FixedJointBuilder::new()
            .local_anchor1(Vector::new(0.6, 0.0, 0.0))
            .local_anchor2(Vector::new(-0.6, 0.0, 0.0))
            .contacts_enabled(false);

        let mut pool = JointPool::new();
        let slot = pool
            .insert_joint(&mut world, body_a, body_b, fixed, 50_000.0, false)
            .expect("slot disponible");
        let j_handle = pool.get(slot).unwrap().joint_handle;

        //Verifica activación automática de CONTACT_FORCE_EVENTS en ambos colisionadores
        assert!(world.colliders[col_a]
            .active_events()
            .contains(ActiveEvents::CONTACT_FORCE_EVENTS));
        assert!(world.colliders[col_b]
            .active_events()
            .contains(ActiveEvents::CONTACT_FORCE_EVENTS));
        assert!(!world.colliders[col_a]
            .collision_groups()
            .test(world.colliders[col_b].collision_groups()));

        let mut guards = SeparationGuardPool::new();
        let mut failures = StructuralFailureQueue::new();

        //Carga por debajo del umbral no rompe el joint
        let sub_sample = ContactForceSample {
            collider1: col_a,
            collider2: ColliderSet::invalid_handle(),
            body1: body_a,
            body2: RigidBodyHandle::invalid(),
            total_force_magnitude_n: 49_999.0,
            dt_s: 1.0 / 120.0,
        };
        assert_eq!(
            pool.process_samples(&[sub_sample], &mut world, &mut guards, &mut failures, 1.0),
            0
        );
        assert!(!pool.get(slot).unwrap().broken);
        assert!(world.impulse_joints.get(j_handle).is_some());

        //Carga superior a max_force_n rompe el joint, habilita colisión mutua y emite evento
        let overload = ContactForceSample {
            collider1: col_b,
            collider2: ColliderSet::invalid_handle(),
            body1: body_b,
            body2: RigidBodyHandle::invalid(),
            total_force_magnitude_n: 75_000.0,
            dt_s: 1.0 / 120.0,
        };
        assert_eq!(
            pool.process_samples(&[overload], &mut world, &mut guards, &mut failures, 1.25),
            1
        );
        assert!(pool.get(slot).unwrap().broken);
        assert_eq!(pool.active_count(), 0);
        assert_eq!(pool.broken_count(), 1);
        assert!(world.impulse_joints.get(j_handle).is_none());
        assert!(world.colliders[col_a]
            .collision_groups()
            .test(world.colliders[col_b].collision_groups()));

        let ev = failures.pop().expect("evento de fallo estructural");
        assert_eq!(ev.joint_slot, slot as u16);
        assert_eq!(ev.joint_handle, j_handle);
        assert_eq!(ev.body_a, body_a);
        assert_eq!(ev.body_b, body_b);
        assert!((ev.impact_force_n - 75_000.0).abs() < 1e-9);
        assert!((ev.max_force_n - 50_000.0).abs() < 1e-9);
    }
}
