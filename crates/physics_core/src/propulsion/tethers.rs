//Pool genérico de cables unilaterales solo-tracción con cabrestante y corte pirotécnico o por sobrecarga (Zero-Heap).

use rapier3d_f64::prelude::{RigidBodyHandle, RigidBodySet};

use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};

//Capacidad fija del pool de cables en stack
pub const MAX_TETHERS: usize = 16;

//Causa del corte de un cable unilateral
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TetherSeverCause {
    None,
    Pyrotechnic,
    OverTension,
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
    pub last_tension_n: f64,
    pub sever_cause: TetherSeverCause,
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
            last_tension_n: 0.0,
            sever_cause: TetherSeverCause::None,
            active: false,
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
            tensions_n: [0.0; MAX_TETHERS],
            anchor_a_local: [Vec3Local::zero(); MAX_TETHERS],
            anchor_b_local: [Vec3Local::zero(); MAX_TETHERS],
            force_on_a_local: [Vec3Local::zero(); MAX_TETHERS],
            force_on_b_local: [Vec3Local::zero(); MAX_TETHERS],
        }
    }

    //Suma la fuerza neta de todos los cables sobre un cuerpo rígido dado en marco local
    #[inline]
    pub fn net_force_on_body(&self, pool: &TetherPool, target: RigidBodyHandle) -> Vec3Local {
        let mut sum = Vec3Local::zero();
        for i in 0..MAX_TETHERS {
            let t = &pool.tethers[i];
            if self.tensions_n[i] <= 0.0 {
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

//Pool fijo de hasta 16 cables unilaterales genéricos en stack sin dependencias de misión
#[derive(Debug, Clone)]
pub struct TetherPool {
    pub tethers: [Tether; MAX_TETHERS],
    allocated_mask: u16,
    active_mask: u16,
}

impl TetherPool {
    pub fn new() -> Self {
        Self {
            tethers: [Tether::inactive(); MAX_TETHERS],
            allocated_mask: 0,
            active_mask: 0,
        }
    }

    pub fn clear(&mut self) {
        self.tethers = [Tether::inactive(); MAX_TETHERS];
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
            last_tension_n: 0.0,
            sever_cause: TetherSeverCause::None,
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
        self.tethers[idx].active = false;
        self.tethers[idx].last_tension_n = 0.0;
        self.tethers[idx].sever_cause = TetherSeverCause::Pyrotechnic;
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
                self.tethers[idx].active = false;
                self.tethers[idx].last_tension_n = 0.0;
                self.tethers[idx].sever_cause = TetherSeverCause::Pyrotechnic;
                self.active_mask &= !(1u16 << idx);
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
            self.tethers[idx].active = false;
            self.tethers[idx].last_tension_n = 0.0;
            self.tethers[idx].sever_cause = TetherSeverCause::Pyrotechnic;
            cut += 1;
        }
        self.active_mask = 0;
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
            if self.tethers[idx].sever_cause != TetherSeverCause::None {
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
            if (t.pyro_group_mask & pyro_mask) != 0 && t.sever_cause != TetherSeverCause::None {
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

    //Evalúa cabrestante, tensión solo-tracción y rotura por sobrecarga sin mutar aún Rapier (Zero-Alloc)
    pub fn step_evaluate(&mut self, bodies: &RigidBodySet, dt_s: f64) -> TetherPoolStepOutput {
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
                        t.last_tension_n = 0.0;
                        t.sever_cause = TetherSeverCause::OverTension;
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

    //Evalúa todos los cables activos e inyecta sus pares acción-reacción directamente en Rapier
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
}

impl Default for TetherPool {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rapier3d_f64::prelude::{ColliderBuilder, PhysicsWorld, RigidBodyBuilder, Vector};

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
        assert_eq!(pool.tethers[tid].sever_cause, TetherSeverCause::OverTension);
    }
}
