//Eyecciones discretas conservativas de submasas con pool prealocado Zero-Copy.

use nalgebra::{Matrix3, Vector3};
use rapier3d_f64::prelude::*;

use crate::mass::jet_damping::JetDampingTracker;
use crate::mass::steiner::SubMass;
use crate::mass::MassPropertiesManager;
use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use crate::physics::collisions::compound_ball_collider;
use crate::physics::floating_origin::FloatingOrigin;

//Capacidad fija del pool de fragmentos prealocados
pub const MAX_EJECTION_POOL_SLOTS: usize = 10;

//Mapeo fijo a índices del buffer de transformaciones compartido (MAX_BODIES = 16)
pub const EJECTION_TRANSFORM_SLOT_PRIMARY_FRAG: usize = 1;
pub const EJECTION_TRANSFORM_SLOT_FIRST_SUBMASS: usize = 7;

#[derive(Debug, Clone, Copy)]
pub struct EjectedFragmentSlot {
    pub handle: Option<RigidBodyHandle>,
    pub transform_slot: usize,
    pub submass_slot: usize,
    pub active: bool,
    pub ccd_enabled: bool,
}

impl EjectedFragmentSlot {
    #[inline]
    const fn empty(transform_slot: usize) -> Self {
        Self {
            handle: None,
            transform_slot,
            submass_slot: 0,
            active: false,
            ccd_enabled: false,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct EjectionOutcome {
    pub fragment_handle: RigidBodyHandle,
    pub pool_index: usize,
    pub transform_slot: usize,
    pub fragment_mass_kg: f64,
    pub parent_remaining_mass_kg: f64,
    pub fragment_linvel_local: Vec3Local,
    pub parent_linvel_local: Vec3Local,
    pub parent_angvel_local: Vec3Local,
}

//Pool de RigidBody pre-registrados deshabilitados en Rapier para eyectar fragmentos con cero alocaciones
#[derive(Debug, Clone)]
pub struct EjectionPool {
    slots: [EjectedFragmentSlot; MAX_EJECTION_POOL_SLOTS],
}

impl EjectionPool {
    pub fn new() -> Self {
        //Slot 0 -> fragmento aerodinámico primario (slot 1); slots 1..10 -> submasas eyectadas (slots 7..15)
        let slots = [
            EjectedFragmentSlot::empty(EJECTION_TRANSFORM_SLOT_PRIMARY_FRAG),
            EjectedFragmentSlot::empty(EJECTION_TRANSFORM_SLOT_FIRST_SUBMASS),
            EjectedFragmentSlot::empty(EJECTION_TRANSFORM_SLOT_FIRST_SUBMASS + 1),
            EjectedFragmentSlot::empty(EJECTION_TRANSFORM_SLOT_FIRST_SUBMASS + 2),
            EjectedFragmentSlot::empty(EJECTION_TRANSFORM_SLOT_FIRST_SUBMASS + 3),
            EjectedFragmentSlot::empty(EJECTION_TRANSFORM_SLOT_FIRST_SUBMASS + 4),
            EjectedFragmentSlot::empty(EJECTION_TRANSFORM_SLOT_FIRST_SUBMASS + 5),
            EjectedFragmentSlot::empty(EJECTION_TRANSFORM_SLOT_FIRST_SUBMASS + 6),
            EjectedFragmentSlot::empty(EJECTION_TRANSFORM_SLOT_FIRST_SUBMASS + 7),
            EjectedFragmentSlot::empty(EJECTION_TRANSFORM_SLOT_FIRST_SUBMASS + 8),
        ];
        Self { slots }
    }

    //Pre-registra los cuerpos rígidos deshabilitados con colisionador density(0.0) antes de iniciar step()
    pub fn preallocate_in_world(
        &mut self,
        world: &mut PhysicsWorld,
        collision_groups: InteractionGroups,
    ) {
        self.preallocate_in_world_with_primary_shape(world, collision_groups, None);
    }

    //Pre-registra los cuerpos del pool permitiendo fijar el colisionador compuesto real del slot primario
    pub fn preallocate_in_world_with_primary_shape(
        &mut self,
        world: &mut PhysicsWorld,
        collision_groups: InteractionGroups,
        primary_shape: Option<SharedShape>,
    ) {
        for idx in 0..MAX_EJECTION_POOL_SLOTS {
            if let Some(handle) = self.slots[idx].handle {
                if let Some(body) = world.bodies.get(handle) {
                    if let Some(&col_h) = body.colliders().first() {
                        if let Some(col) = world.colliders.get_mut(col_h) {
                            col.set_collision_groups(collision_groups);
                            if idx == 0 {
                                let shape = primary_shape
                                    .clone()
                                    .unwrap_or_else(|| SharedShape::ball(0.65));
                                col.set_shape(shape);
                            }
                        }
                    }
                }
                continue;
            }
            //El slot 0 se reserva para el fragmento aerodinámico primario (colisionador del blueprint o esfera)
            let collider = if idx == 0 {
                if let Some(shape) = primary_shape.clone() {
                    ColliderBuilder::new(shape)
                        .density(0.0)
                        .collision_groups(collision_groups)
                        .friction(0.68)
                        .restitution(0.06)
                } else {
                    compound_ball_collider(0.65, collision_groups, 0.68, 0.06)
                }
            } else {
                compound_ball_collider(0.25, collision_groups, 0.65, 0.06)
            };
            let (handle, _) = world.insert(
                RigidBodyBuilder::dynamic()
                    .enabled(false)
                    .can_sleep(false)
                    .ccd_enabled(true),
                collider,
            );
            let slot = &mut self.slots[idx];
            slot.handle = Some(handle);
            slot.active = false;
            slot.ccd_enabled = true;
        }
    }

    //Actualiza la forma compuesta del slot primario prealocado sin asignar memoria en el hot loop
    pub fn set_primary_fragment_shape(&self, world: &mut PhysicsWorld, shape: SharedShape) {
        let Some(handle) = self.slots[0].handle else {
            return;
        };
        if let Some(body) = world.bodies.get(handle) {
            if let Some(&col_h) = body.colliders().first() {
                if let Some(col) = world.colliders.get_mut(col_h) {
                    col.set_shape(shape);
                }
            }
        }
    }

    //Activa el slot prealocado principal (slot 0) sin insertar nuevos cuerpos en Rapier
    #[allow(clippy::too_many_arguments)]
    pub fn activate_primary_fragment_slot(
        &mut self,
        world: &mut PhysicsWorld,
        submass_slot: usize,
        pose_pos: Vec3Local,
        pose_rot: QuatBodyToLocal,
        linvel: Vec3Local,
        angvel: Vector,
        mass_mgr: &mut MassPropertiesManager,
    ) -> Option<RigidBodyHandle> {
        let slot = &mut self.slots[0];
        let handle = slot.handle?;
        if slot.active {
            return None;
        }
        let body = &mut world.bodies[handle];
        body.set_enabled(true);
        body.set_position(Pose::from_parts(pose_pos.to_glam(), pose_rot.to_glam()), true);
        mass_mgr.init_sync_to_rapier(body, &world.colliders);
        body.set_linvel(linvel.to_glam(), true);
        body.set_angvel(angvel, true);
        body.enable_ccd(true);

        slot.submass_slot = submass_slot;
        slot.active = true;
        slot.ccd_enabled = true;
        Some(handle)
    }

    #[inline]
    pub fn slots(&self) -> &[EjectedFragmentSlot; MAX_EJECTION_POOL_SLOTS] {
        &self.slots
    }

    #[inline]
    pub fn active_count(&self) -> usize {
        self.slots.iter().filter(|s| s.active).count()
    }

    //Busca un slot libre del pool (usa slot 0 si prefer_primary_slot == true y está libre)
    fn find_free_slot(&self, prefer_primary_slot: bool) -> Option<usize> {
        if prefer_primary_slot && !self.slots[0].active && self.slots[0].handle.is_some() {
            return Some(0);
        }
        let start = if prefer_primary_slot { 0 } else { 1 };
        for i in start..MAX_EJECTION_POOL_SLOTS {
            if !self.slots[i].active && self.slots[i].handle.is_some() {
                return Some(i);
            }
        }
        None
    }

    //Eyecta una submasa conservando momento lineal y angular exactos (< 1e-12) y activando un slot prealocado
    #[allow(clippy::too_many_arguments)]
    pub fn eject_submass(
        &mut self,
        world: &mut PhysicsWorld,
        parent_handle: RigidBodyHandle,
        parent_mgr: &mut MassPropertiesManager,
        parent_jet_damping: Option<&mut JetDampingTracker>,
        submass_slot: usize,
        impulse_body: Vec3Body,
        enable_ccd: bool,
        prefer_primary_slot: bool,
    ) -> Option<EjectionOutcome> {
        if !parent_mgr.is_active(submass_slot) {
            return None;
        }
        let sub = *parent_mgr.component(submass_slot)?;
        if sub.mass <= 1e-9 {
            return None;
        }
        let pool_idx = self.find_free_slot(prefer_primary_slot)?;
        let frag_handle = self.slots[pool_idx].handle?;

        //1. Fotografía exacta del estado del padre antes de la eyección
        let parent_pos = Vec3Local::from_glam(world.bodies[parent_handle].translation());
        let parent_rot = QuatBodyToLocal::from_glam(*world.bodies[parent_handle].rotation());
        let old_v_cg = Vec3Local::from_glam(world.bodies[parent_handle].linvel());
        let old_omega_world = Vec3Local::from_glam(world.bodies[parent_handle].angvel());
        let old_cg_body = parent_mgr.cg_body();

        //2. Apaga la submasa en active_mask, recomputa Steiner y suprime pico dI/dt en jet_damping
        parent_mgr.set_active(submass_slot, false);
        parent_mgr.recompute();
        let new_cg_body = parent_mgr.cg_body();
        let m_rem = parent_mgr.total_mass_kg();
        let rem_comp = *parent_mgr.composite();
        if let Some(jd) = parent_jet_damping {
            jd.notify_discrete_event(rem_comp.inertia_total);
        }

        //3. Impulso de separación acción-reacción (+J al fragmento en su CoM, -J al padre en el mismo punto)
        let impulse_world = parent_rot.body_to_local(impulse_body);
        let d_frag_world = parent_rot.body_to_local(sub.pos_body - old_cg_body);
        let d_rem_world = parent_rot.body_to_local(new_cg_body - old_cg_body);

        //Velocidad exacta del fragmento: v_frag = v_padre + w x d_frag + J / m_k
        let v_frag = old_v_cg + old_omega_world.cross(d_frag_world) + impulse_world.scale(1.0 / sub.mass);

        //Velocidad lineal y angular exactas del padre remanente:
        //v_rem = v_padre + w x d_rem - J / M_rem
        //dw_rem_body = I_rem^-1 * ((r_k - r_CG_rem) x (-J_body))
        let v_rem = old_v_cg + old_omega_world.cross(d_rem_world) - impulse_world.scale(1.0 / m_rem);
        let r_arm_body = sub.pos_body - new_cg_body;
        let delta_l_rem_body = r_arm_body.cross(-impulse_body);

        //Invierte I_rem a través de su base principal ortonormal Q * diag(1/I_p) * Q^T (siempre SPD)
        let q_mat = rem_comp.principal_rotation_matrix;
        let inv_diag = Matrix3::from_diagonal(&Vector3::new(
            1.0 / rem_comp.principal_inertia.x.max(1e-6),
            1.0 / rem_comp.principal_inertia.y.max(1e-6),
            1.0 / rem_comp.principal_inertia.z.max(1e-6),
        ));
        let i_rem_inv = q_mat * inv_diag * q_mat.transpose();
        let delta_omega_rem_body = Vec3Body(i_rem_inv * delta_l_rem_body.0);
        let omega_rem_world = old_omega_world + parent_rot.body_to_local(delta_omega_rem_body);

        //4. Sincroniza el padre hacia Rapier a través de MassPropertiesManager y aplica velocidades conservativas
        parent_mgr.sync_to_rapier(&mut world.bodies[parent_handle], &world.colliders, true);
        world.bodies[parent_handle].set_linvel(v_rem.to_glam(), true);
        world.bodies[parent_handle].set_angvel(omega_rem_world.to_glam(), true);

        //5. Activa el RigidBody pre-registrado del fragmento con origen en su propio CoM y CCD si aplica
        let frag_world_com = parent_pos + parent_rot.body_to_local(sub.pos_body);
        let mut frag_mgr = MassPropertiesManager::new();
        frag_mgr.set_component(0, SubMass::new(sub.mass, Vec3Body::zero(), sub.inertia_local), true);
        frag_mgr.recompute();

        let frag_body = &mut world.bodies[frag_handle];
        frag_body.set_enabled(true);
        frag_body.set_position(Pose::from_parts(frag_world_com.to_glam(), parent_rot.to_glam()), true);
        frag_mgr.init_sync_to_rapier(frag_body, &world.colliders);
        frag_body.set_linvel(v_frag.to_glam(), true);
        frag_body.set_angvel(old_omega_world.to_glam(), true);
        //Todos los cuerpos separables y escombros mantienen CCD obligatorio
        let _ = enable_ccd;
        frag_body.enable_ccd(true);

        self.slots[pool_idx].submass_slot = submass_slot;
        self.slots[pool_idx].active = true;
        self.slots[pool_idx].ccd_enabled = true;

        Some(EjectionOutcome {
            fragment_handle: frag_handle,
            pool_index: pool_idx,
            transform_slot: self.slots[pool_idx].transform_slot,
            fragment_mass_kg: sub.mass,
            parent_remaining_mass_kg: m_rem,
            fragment_linvel_local: v_frag,
            parent_linvel_local: v_rem,
            parent_angvel_local: omega_rem_world,
        })
    }

    //Exporta todos los fragmentos eyectados activos al TransformBuffer usando FloatingOrigin (Zero-Copy)
    pub fn write_active_transforms(
        &self,
        world: &PhysicsWorld,
        origin: &FloatingOrigin,
        transforms: &mut [f32],
        floats_per_transform: usize,
        max_bodies: usize,
    ) -> (u32, usize) {
        let mut mask = 0u32;
        let mut count = 0usize;
        for slot in &self.slots {
            if !slot.active || slot.transform_slot >= max_bodies {
                continue;
            }
            let Some(h) = slot.handle else {
                continue;
            };
            let pos = Vec3Local::from_glam(world.bodies[h].translation());
            let rot = QuatBodyToLocal::from_glam(*world.bodies[h].rotation());
            let rel = origin.to_relative_f32(pos);
            let q = rot.to_xyzw_f32();
            let base = slot.transform_slot * floats_per_transform;
            if base + 6 < transforms.len() {
                transforms[base] = rel[0];
                transforms[base + 1] = rel[1];
                transforms[base + 2] = rel[2];
                transforms[base + 3] = q[0];
                transforms[base + 4] = q[1];
                transforms[base + 5] = q[2];
                transforms[base + 6] = q[3];
                mask |= 1u32 << slot.transform_slot;
                count += 1;
            }
        }
        (mask, count)
    }
}

impl Default for EjectionPool {
    fn default() -> Self {
        Self::new()
    }
}
