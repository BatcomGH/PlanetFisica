//Pool multi-cuerpo de propiedades másicas indexado por mass_id (Zero-Heap en step()).

use nalgebra::Matrix3;
use rapier3d_f64::prelude::{ColliderSet, RigidBodyHandle, RigidBodySet};

use crate::mass::steiner::CompositeInertiaResult;
use crate::mass::MassPropertiesManager;
use crate::math::frames::Vec3Body;

//Capacidad fija de cuerpos gestionados simultáneamente por MassPropertiesPool
pub const MAX_MASS_BODIES: usize = 16;

//Pool en stack de hasta 16 gestores de masa, CG e inercia indexados por mass_id: u16
#[derive(Debug, Clone, Copy)]
pub struct MassPropertiesPool {
    managers: [MassPropertiesManager; MAX_MASS_BODIES],
    handles: [RigidBodyHandle; MAX_MASS_BODIES],
    active_mask: u16,
}

impl MassPropertiesPool {
    pub fn new() -> Self {
        Self {
            managers: [MassPropertiesManager::new(); MAX_MASS_BODIES],
            handles: [RigidBodyHandle::invalid(); MAX_MASS_BODIES],
            active_mask: 0,
        }
    }

    //Registra un cuerpo en el primer slot libre y devuelve su mass_id en 0..MAX_MASS_BODIES
    #[inline]
    pub fn register(
        &mut self,
        rb_handle: RigidBodyHandle,
        manager: MassPropertiesManager,
    ) -> Option<u16> {
        if self.active_mask == u16::MAX {
            return None;
        }
        let idx = (!self.active_mask).trailing_zeros() as usize;
        if idx >= MAX_MASS_BODIES {
            return None;
        }
        self.managers[idx] = manager;
        self.handles[idx] = rb_handle;
        self.active_mask |= 1u16 << idx;
        Some(idx as u16)
    }

    //Registra o reemplaza un cuerpo en un mass_id explícito dentro de la capacidad fija
    #[inline]
    pub fn register_at(
        &mut self,
        mass_id: u16,
        rb_handle: RigidBodyHandle,
        manager: MassPropertiesManager,
    ) -> bool {
        let idx = mass_id as usize;
        if idx >= MAX_MASS_BODIES {
            return false;
        }
        self.managers[idx] = manager;
        self.handles[idx] = rb_handle;
        self.active_mask |= 1u16 << idx;
        true
    }

    //Libera un slot reiniciando su gestor y desvinculando el RigidBodyHandle asociado
    #[inline]
    pub fn unregister(&mut self, mass_id: u16) -> bool {
        let idx = mass_id as usize;
        if idx >= MAX_MASS_BODIES || (self.active_mask & (1u16 << idx)) == 0 {
            return false;
        }
        self.managers[idx] = MassPropertiesManager::new();
        self.handles[idx] = RigidBodyHandle::invalid();
        self.active_mask &= !(1u16 << idx);
        true
    }

    #[inline]
    pub fn clear(&mut self) {
        self.managers = [MassPropertiesManager::new(); MAX_MASS_BODIES];
        self.handles = [RigidBodyHandle::invalid(); MAX_MASS_BODIES];
        self.active_mask = 0;
    }

    #[inline(always)]
    pub fn is_active(&self, mass_id: u16) -> bool {
        let idx = mass_id as usize;
        idx < MAX_MASS_BODIES && (self.active_mask & (1u16 << idx)) != 0
    }

    #[inline(always)]
    pub fn active_mask(&self) -> u16 {
        self.active_mask
    }

    #[inline(always)]
    pub fn active_count(&self) -> usize {
        self.active_mask.count_ones() as usize
    }

    #[inline(always)]
    pub fn get(&self, mass_id: u16) -> Option<&MassPropertiesManager> {
        let idx = mass_id as usize;
        if idx < MAX_MASS_BODIES && (self.active_mask & (1u16 << idx)) != 0 {
            Some(&self.managers[idx])
        } else {
            None
        }
    }

    #[inline(always)]
    pub fn get_mut(&mut self, mass_id: u16) -> Option<&mut MassPropertiesManager> {
        let idx = mass_id as usize;
        if idx < MAX_MASS_BODIES && (self.active_mask & (1u16 << idx)) != 0 {
            Some(&mut self.managers[idx])
        } else {
            None
        }
    }

    #[inline(always)]
    pub fn handle(&self, mass_id: u16) -> Option<RigidBodyHandle> {
        let idx = mass_id as usize;
        if idx < MAX_MASS_BODIES && (self.active_mask & (1u16 << idx)) != 0 {
            let h = self.handles[idx];
            if h != RigidBodyHandle::invalid() {
                return Some(h);
            }
        }
        None
    }

    #[inline]
    pub fn set_handle(&mut self, mass_id: u16, rb_handle: RigidBodyHandle) -> bool {
        let idx = mass_id as usize;
        if idx < MAX_MASS_BODIES && (self.active_mask & (1u16 << idx)) != 0 {
            self.handles[idx] = rb_handle;
            true
        } else {
            false
        }
    }

    //Devuelve r_CG en marco BODY para mass_id o el origen si el slot no está activo
    #[inline(always)]
    pub fn cg_body(&self, mass_id: u16) -> Vec3Body {
        let idx = mass_id as usize;
        if idx < MAX_MASS_BODIES && (self.active_mask & (1u16 << idx)) != 0 {
            self.managers[idx].cg_body()
        } else {
            Vec3Body::zero()
        }
    }

    #[inline(always)]
    pub fn cg_body_array(&self, mass_id: u16) -> [f64; 3] {
        let idx = mass_id as usize;
        if idx < MAX_MASS_BODIES && (self.active_mask & (1u16 << idx)) != 0 {
            self.managers[idx].cg_body_array()
        } else {
            [0.0; 3]
        }
    }

    #[inline(always)]
    pub fn total_mass_kg(&self, mass_id: u16) -> f64 {
        let idx = mass_id as usize;
        if idx < MAX_MASS_BODIES && (self.active_mask & (1u16 << idx)) != 0 {
            self.managers[idx].total_mass_kg()
        } else {
            0.0
        }
    }

    #[inline(always)]
    pub fn inertia_total(&self, mass_id: u16) -> Matrix3<f64> {
        let idx = mass_id as usize;
        if idx < MAX_MASS_BODIES && (self.active_mask & (1u16 << idx)) != 0 {
            self.managers[idx].inertia_total()
        } else {
            Matrix3::zeros()
        }
    }

    //Copia la tabla contigua de r_cg_body por mass_id para consumo directo en AeroWorld
    #[inline]
    pub fn fill_cg_table(&self, out: &mut [[f64; 3]]) {
        let limit = out.len().min(MAX_MASS_BODIES);
        for slot in out.iter_mut().take(limit) {
            *slot = [0.0; 3];
        }
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if idx < limit {
                out[idx] = self.managers[idx].cg_body_array();
            }
        }
    }

    //Reporta consumo continuo de masa sobre el slot de submasa de mass_id
    #[inline]
    pub fn consume_mass(&mut self, mass_id: u16, submass_slot: usize, dm_kg: f64) -> f64 {
        let idx = mass_id as usize;
        if idx < MAX_MASS_BODIES && (self.active_mask & (1u16 << idx)) != 0 {
            self.managers[idx].consume_mass(submass_slot, dm_kg)
        } else {
            0.0
        }
    }

    //Actualiza un slot esférico continuo (como masa añadida de paracaídas) sobre mass_id
    #[inline]
    pub fn update_component_sphere(
        &mut self,
        mass_id: u16,
        submass_slot: usize,
        new_mass_kg: f64,
        radius_m: f64,
    ) {
        let idx = mass_id as usize;
        if idx < MAX_MASS_BODIES && (self.active_mask & (1u16 << idx)) != 0 {
            self.managers[idx].update_component_sphere(submass_slot, new_mass_kg, radius_m);
        }
    }

    //Recalcula Steiner y ejes principales de un cuerpo activo del pool
    #[inline]
    pub fn recompute(&mut self, mass_id: u16) -> Option<&CompositeInertiaResult> {
        let idx = mass_id as usize;
        if idx < MAX_MASS_BODIES && (self.active_mask & (1u16 << idx)) != 0 {
            Some(self.managers[idx].recompute())
        } else {
            None
        }
    }

    //Recalcula Steiner en todos los cuerpos activos del pool iterando la máscara de bits
    #[inline]
    pub fn recompute_all(&mut self) {
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            self.managers[idx].recompute();
        }
    }

    //Fuerza la sincronización inicial hacia Rapier del cuerpo asociado a mass_id
    #[inline]
    pub fn init_sync_to_rapier(
        &mut self,
        mass_id: u16,
        bodies: &mut RigidBodySet,
        colliders: &ColliderSet,
    ) -> bool {
        let idx = mass_id as usize;
        if idx >= MAX_MASS_BODIES || (self.active_mask & (1u16 << idx)) == 0 {
            return false;
        }
        let h = self.handles[idx];
        if h == RigidBodyHandle::invalid() {
            return false;
        }
        let Some(body) = bodies.get_mut(h) else {
            return false;
        };
        self.managers[idx].init_sync_to_rapier(body, colliders);
        true
    }

    //Sincroniza mass_id hacia Rapier si supera los umbrales de masa o desplazamiento de CG
    #[inline]
    pub fn sync_to_rapier(
        &mut self,
        mass_id: u16,
        bodies: &mut RigidBodySet,
        colliders: &ColliderSet,
        wake_up: bool,
    ) -> bool {
        let idx = mass_id as usize;
        if idx >= MAX_MASS_BODIES || (self.active_mask & (1u16 << idx)) == 0 {
            return false;
        }
        let h = self.handles[idx];
        if h == RigidBodyHandle::invalid() {
            return false;
        }
        let Some(body) = bodies.get_mut(h) else {
            return false;
        };
        self.managers[idx].sync_to_rapier(body, colliders, wake_up)
    }

    //Sincroniza todos los cuerpos activos del pool hacia Rapier devolviendo cuántos se actualizaron
    #[inline]
    pub fn sync_all_to_rapier(
        &mut self,
        bodies: &mut RigidBodySet,
        colliders: &ColliderSet,
        wake_up: bool,
    ) -> usize {
        let mut synced = 0usize;
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let h = self.handles[idx];
            if h == RigidBodyHandle::invalid() || !self.managers[idx].needs_rapier_sync() {
                continue;
            }
            if let Some(body) = bodies.get_mut(h) {
                if self.managers[idx].sync_to_rapier(body, colliders, wake_up) {
                    synced += 1;
                }
            }
        }
        synced
    }
}

impl Default for MassPropertiesPool {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mass::steiner::SubMass;
    use rapier3d_f64::prelude::{ColliderBuilder, PhysicsWorld, RigidBodyBuilder};

    #[test]
    fn mass_pool_registers_reuses_slots_and_syncs_multiple_bodies() {
        let mut world = PhysicsWorld::new();
        let (h0, _) = world.insert(
            RigidBodyBuilder::dynamic().can_sleep(false),
            ColliderBuilder::ball(1.0).density(0.0),
        );
        let (h1, _) = world.insert(
            RigidBodyBuilder::dynamic().can_sleep(false),
            ColliderBuilder::ball(1.0).density(0.0),
        );

        let mut pool = MassPropertiesPool::new();
        let mut m0 = MassPropertiesManager::new();
        m0.set_component(0, SubMass::solid_sphere(400.0, Vec3Body::new(0.2, 0.0, 0.0), 0.5), true);
        m0.recompute();

        let mut m1 = MassPropertiesManager::new();
        m1.set_component(0, SubMass::solid_sphere(750.0, Vec3Body::new(-0.3, 0.1, 0.0), 0.6), true);
        m1.recompute();

        let id0 = pool.register(h0, m0).expect("slot 0 libre");
        let id1 = pool.register(h1, m1).expect("slot 1 libre");
        assert_eq!((id0, id1), (0, 1));
        assert!(pool.init_sync_to_rapier(id0, &mut world.bodies, &world.colliders));
        assert!(pool.init_sync_to_rapier(id1, &mut world.bodies, &world.colliders));

        assert!((world.bodies[h0].mass() - 400.0).abs() < 1e-12);
        assert!((world.bodies[h1].mass() - 750.0).abs() < 1e-12);

        let mut cgs = [[0.0; 3]; MAX_MASS_BODIES];
        pool.fill_cg_table(&mut cgs);
        assert!((cgs[0][0] - 0.2).abs() < 1e-12);
        assert!((cgs[1][0] + 0.3).abs() < 1e-12);

        assert!(pool.unregister(id0));
        assert!(!pool.is_active(id0));
        assert_eq!(pool.active_count(), 1);
        let reused = pool.register(h0, m0).expect("slot 0 reutilizado");
        assert_eq!(reused, 0);
    }
}
