//Submotor de masa variable: único dueño de masa, CG e inercia hacia rapier3d-f64 (Zero-Alloc).

pub mod ejection;
pub mod jet_damping;
pub mod sloshing;
pub mod steiner;

use nalgebra::Matrix3;
use rapier3d_f64::prelude::{ColliderSet, MassProperties, RigidBody};

use crate::mass::steiner::{
    assemble_steiner, CompositeInertiaResult, SubMass, MAX_SUBMASSES,
};
use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};

//Umbrales unificados de sincronización hacia Rapier (PLAN_MASA.md §1.1 y §4 Fase S1)
pub const MASS_SYNC_DM_THRESHOLD_KG: f64 = 0.25;
pub const MASS_SYNC_DCG_THRESHOLD_M: f64 = 1e-3;

//Gestor central de propiedades másicas en stack: hasta 16 submasas controladas por máscara u16
#[derive(Debug, Clone, Copy)]
pub struct MassPropertiesManager {
    components: [SubMass; MAX_SUBMASSES],
    active_mask: u16,
    current: CompositeInertiaResult,
    last_synced_mass_kg: f64,
    last_synced_cg_body: Vec3Body,
    accumulated_dm_kg: f64,
    dirty: bool,
}

impl MassPropertiesManager {
    pub fn new() -> Self {
        let components = [SubMass::zero(); MAX_SUBMASSES];
        let current = assemble_steiner(&components, 0);
        Self {
            components,
            active_mask: 0,
            current,
            last_synced_mass_kg: current.total_mass_kg,
            last_synced_cg_body: current.cg_body,
            accumulated_dm_kg: 0.0,
            dirty: false,
        }
    }

    //Registra o reemplaza una submasa en el slot dado y marca el gestor para resincronizar
    #[inline]
    pub fn set_component(&mut self, slot: usize, sub: SubMass, active: bool) {
        if slot >= MAX_SUBMASSES {
            return;
        }
        self.components[slot] = sub;
        if active {
            self.active_mask |= 1u16 << slot;
        } else {
            self.active_mask &= !(1u16 << slot);
        }
        self.dirty = true;
    }

    //Activa o desactiva un slot (ej. eyección discreta de CBMs, EBMs o escudo térmico)
    #[inline]
    pub fn set_active(&mut self, slot: usize, active: bool) {
        if slot >= MAX_SUBMASSES {
            return;
        }
        let bit = 1u16 << slot;
        let was_active = (self.active_mask & bit) != 0;
        if active {
            self.active_mask |= bit;
        } else {
            self.active_mask &= !bit;
        }
        if was_active != active {
            self.dirty = true;
        }
    }

    #[inline]
    pub fn is_active(&self, slot: usize) -> bool {
        slot < MAX_SUBMASSES && (self.active_mask & (1u16 << slot)) != 0
    }

    #[inline]
    pub fn active_mask(&self) -> u16 {
        self.active_mask
    }

    #[inline]
    pub fn component(&self, slot: usize) -> Option<&SubMass> {
        self.components.get(slot)
    }

    #[inline]
    pub fn components(&self) -> &[SubMass; MAX_SUBMASSES] {
        &self.components
    }

    //Reporta consumo continuo de masa (propelente o ablación PICA) escalando la inercia local del slot
    #[inline]
    pub fn consume_mass(&mut self, slot: usize, dm_kg: f64) -> f64 {
        if slot >= MAX_SUBMASSES || dm_kg <= 0.0 || !self.is_active(slot) {
            return 0.0;
        }
        let old_mass = self.components[slot].mass;
        if old_mass <= 0.0 {
            return 0.0;
        }
        let actual_dm = dm_kg.min(old_mass);
        let new_mass = (old_mass - actual_dm).max(0.0);
        let ratio = if old_mass > 1e-12 {
            new_mass / old_mass
        } else {
            0.0
        };
        self.components[slot].mass = new_mass;
        self.components[slot].inertia_local *= ratio;
        self.accumulated_dm_kg += actual_dm;
        actual_dm
    }

    //Actualiza directamente la masa de un slot continuo (opcionalmente escalando su inercia local)
    #[inline]
    pub fn update_component_mass(&mut self, slot: usize, new_mass_kg: f64, scale_inertia: bool) {
        if slot >= MAX_SUBMASSES {
            return;
        }
        let clamped = new_mass_kg.max(0.0);
        let old_mass = self.components[slot].mass;
        let dm = (clamped - old_mass).abs();
        if scale_inertia && old_mass > 1e-12 {
            self.components[slot].inertia_local *= clamped / old_mass;
        }
        self.components[slot].mass = clamped;
        self.accumulated_dm_kg += dm;
    }

    //Actualiza un slot esférico continuo (ej. masa añadida de paracaídas) respetando el umbral de sincronización
    #[inline]
    pub fn update_component_sphere(&mut self, slot: usize, new_mass_kg: f64, radius_m: f64) {
        if slot >= MAX_SUBMASSES {
            return;
        }
        let clamped = new_mass_kg.max(0.0);
        let r = radius_m.max(0.0);
        let old_mass = self.components[slot].mass;
        let dm = (clamped - old_mass).abs();
        let i_val = 0.4 * clamped * r * r;
        self.components[slot].mass = clamped;
        self.components[slot].inertia_local = Matrix3::from_diagonal_element(i_val);
        self.accumulated_dm_kg += dm;
    }

    //Recalcula M(t), r_CG(t), I_total y el marco principal en stack sin asignaciones
    #[inline]
    pub fn recompute(&mut self) -> &CompositeInertiaResult {
        self.current = assemble_steiner(&self.components, self.active_mask);
        &self.current
    }

    //Indica si corresponde escribir nuevas propiedades másicas hacia Rapier según umbrales de PLAN_MASA.md
    #[inline]
    pub fn needs_rapier_sync(&self) -> bool {
        self.dirty
            || self.accumulated_dm_kg >= MASS_SYNC_DM_THRESHOLD_KG
            || (self.current.cg_body - self.last_synced_cg_body).norm() > MASS_SYNC_DCG_THRESHOLD_M
    }

    //Registra el estado recién sincronizado con Rapier reiniciando banderas y acumulador
    #[inline]
    pub fn mark_synced(&mut self) {
        self.last_synced_mass_kg = self.current.total_mass_kg;
        self.last_synced_cg_body = self.current.cg_body;
        self.accumulated_dm_kg = 0.0;
        self.dirty = false;
    }

    //Sincroniza masa, CG e inercia hacia Rapier corrigiendo linvel por w x dr_cg_world (PLAN_MASA.md §2.2)
    pub fn sync_to_rapier(
        &mut self,
        body: &mut RigidBody,
        colliders: &ColliderSet,
        wake_up: bool,
    ) -> bool {
        if !self.needs_rapier_sync() {
            return false;
        }

        let old_cg_body = self.last_synced_cg_body;
        let new_cg_body = self.current.cg_body;
        let dr_cg_body = new_cg_body - old_cg_body;

        let rot = QuatBodyToLocal::from_glam(*body.rotation());
        let old_linvel = Vec3Local::from_glam(body.linvel());
        let omega_world = Vec3Local::from_glam(body.angvel());
        let new_linvel = compute_linvel_after_cg_shift(old_linvel, omega_world, rot, dr_cg_body);

        let mprops = self.current.to_rapier_mass_properties();
        body.set_additional_mass_properties(mprops, wake_up);
        body.recompute_mass_properties_from_colliders(colliders);
        body.set_linvel(new_linvel.to_glam(), wake_up);

        self.mark_synced();
        true
    }

    //Fuerza la escritura inicial hacia Rapier sin aplicar corrección de velocidad (al instanciar el cuerpo)
    pub fn init_sync_to_rapier(&mut self, body: &mut RigidBody, colliders: &ColliderSet) {
        let mprops = self.current.to_rapier_mass_properties();
        body.set_additional_mass_properties(mprops, false);
        body.recompute_mass_properties_from_colliders(colliders);
        self.mark_synced();
    }

    #[inline]
    pub fn is_dirty(&self) -> bool {
        self.dirty
    }

    #[inline]
    pub fn accumulated_dm_kg(&self) -> f64 {
        self.accumulated_dm_kg
    }

    #[inline]
    pub fn last_synced_cg_body(&self) -> Vec3Body {
        self.last_synced_cg_body
    }

    #[inline]
    pub fn last_synced_mass_kg(&self) -> f64 {
        self.last_synced_mass_kg
    }

    #[inline]
    pub fn total_mass_kg(&self) -> f64 {
        self.current.total_mass_kg
    }

    #[inline]
    pub fn cg_body(&self) -> Vec3Body {
        self.current.cg_body
    }

    #[inline]
    pub fn cg_body_array(&self) -> [f64; 3] {
        [
            self.current.cg_body.x(),
            self.current.cg_body.y(),
            self.current.cg_body.z(),
        ]
    }

    #[inline]
    pub fn inertia_total(&self) -> Matrix3<f64> {
        self.current.inertia_total
    }

    #[inline]
    pub fn composite(&self) -> &CompositeInertiaResult {
        &self.current
    }

    #[inline]
    pub fn rapier_mass_properties(&self) -> MassProperties {
        self.current.to_rapier_mass_properties()
    }
}

impl Default for MassPropertiesManager {
    fn default() -> Self {
        Self::new()
    }
}

//Calcula v_CG_nuevo = v_CG_viejo + omega_world x (R_body_to_world * dr_CG_body) preservando v(P) en el chasis
#[inline]
pub fn compute_linvel_after_cg_shift(
    old_linvel_local: Vec3Local,
    omega_world_local: Vec3Local,
    rot_body_to_local: QuatBodyToLocal,
    dr_cg_body: Vec3Body,
) -> Vec3Local {
    if dr_cg_body.norm_squared() <= 0.0 || omega_world_local.norm_squared() <= 0.0 {
        return old_linvel_local;
    }
    let dr_cg_world = rot_body_to_local.body_to_local(dr_cg_body);
    old_linvel_local + omega_world_local.cross(dr_cg_world)
}
