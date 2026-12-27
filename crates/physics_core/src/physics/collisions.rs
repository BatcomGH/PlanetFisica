//Colisionadores compuestos convexos, grupos de interacción de 6 capas, guarda híbrida PhysicsHooks y CCD.

use rapier3d_f64::parry::bounding_volume::BoundingVolume;
use rapier3d_f64::parry::query::QueryDispatcher;
use rapier3d_f64::prelude::*;

//Grupos de colisión universales de 32 bits (terreno, etapas, carga útil y escombros)
pub const GROUP_TERRAIN: Group = Group::GROUP_1;
pub const GROUP_STAGE_0: Group = Group::GROUP_2;
pub const GROUP_STAGE_1: Group = Group::GROUP_3;
pub const GROUP_STAGE_2: Group = Group::GROUP_4;
pub const GROUP_PAYLOAD: Group = Group::GROUP_5;
pub const GROUP_DEBRIS: Group = Group::GROUP_6;

//Máscara combinada de todos los grupos dinámicos de vehículo y escombros
pub const GROUP_ALL_DYNAMIC: Group = GROUP_STAGE_0
    .union(GROUP_STAGE_1)
    .union(GROUP_STAGE_2)
    .union(GROUP_PAYLOAD)
    .union(GROUP_DEBRIS);

//Máscara completa de interacción (terreno + todas las capas dinámicas = 63)
pub const GROUP_ALL_MASK: Group = GROUP_TERRAIN.union(GROUP_ALL_DYNAMIC);

//Ventana temporal por defecto de la guarda híbrida de separación [s]
pub const DEFAULT_GUARD_MIN_S: f64 = 0.020;
pub const DEFAULT_GUARD_MAX_S: f64 = 0.500;
pub const SEPARATION_GUARD_DURATION_S: f64 = DEFAULT_GUARD_MIN_S;

//Capacidad fija del pool de guardas por par de cuerpos (Zero-Heap)
pub const MAX_SEPARATION_PAIR_GUARDS: usize = 64;
pub const MAX_SEPARATION_GUARDS: usize = MAX_SEPARATION_PAIR_GUARDS;

//Tolerancia temporal para expiración exacta del temporizador en punto flotante [s]
const GUARD_EXPIRY_EPS_S: f64 = 1e-12;

//Dimensión mínima permitida para primitivas de colisión [m]
const MIN_PRIMITIVE_DIM_M: f64 = 1e-3;

///Errores de validación de colisionadores de vehículos dinámicos.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ColliderValidationError {
    EmptyCompound,
    DynamicTriMeshForbidden,
    UnsupportedDynamicShape(ShapeType),
    NonCompoundVehicleCollider(ShapeType),
    NonZeroColliderDensity,
    EmptyCollisionGroups,
    InvalidConvexHull,
}

///Construye el filtro de interacción del terreno contra todas las etapas, carga útil y escombros.
#[inline]
pub const fn terrain_interaction_groups() -> InteractionGroups {
    InteractionGroups::new(GROUP_TERRAIN, GROUP_ALL_DYNAMIC, InteractionTestMode::And)
}

///Construye un `InteractionGroups` en modo estricto `And` para una pieza de vehículo.
#[inline]
pub const fn vehicle_interaction_groups(memberships: Group, filter: Group) -> InteractionGroups {
    InteractionGroups::new(memberships, filter, InteractionTestMode::And)
}

///Construye un `InteractionGroups` de etapa con colisión mutua habilitada contra terreno y todas las piezas.
#[inline]
pub const fn stage_mutual_groups(stage_group: Group) -> InteractionGroups {
    InteractionGroups::new(stage_group, GROUP_ALL_MASK, InteractionTestMode::And)
}

///Valida recursivamente que una forma dinámica sea primitiva o casco convexo (prohíbe `TriMesh`).
pub fn validate_primitive_or_convex(shape: &dyn Shape) -> Result<(), ColliderValidationError> {
    match shape.shape_type() {
        ShapeType::Ball
        | ShapeType::Cuboid
        | ShapeType::Capsule
        | ShapeType::Cylinder
        | ShapeType::Cone
        | ShapeType::ConvexPolyhedron
        | ShapeType::RoundCuboid
        | ShapeType::RoundCylinder
        | ShapeType::RoundCone
        | ShapeType::RoundConvexPolyhedron => Ok(()),
        ShapeType::Compound => {
            let Some(compound) = shape.as_compound() else {
                return Err(ColliderValidationError::EmptyCompound);
            };
            let parts = compound.shapes();
            if parts.is_empty() {
                return Err(ColliderValidationError::EmptyCompound);
            }
            for (_, sub_shape) in parts {
                validate_primitive_or_convex(sub_shape.as_ref())?;
            }
            Ok(())
        }
        ShapeType::TriMesh => Err(ColliderValidationError::DynamicTriMeshForbidden),
        other => Err(ColliderValidationError::UnsupportedDynamicShape(other)),
    }
}

///Verifica que un colisionador de vehículo sea compuesto, libre de `TriMesh`, tenga `density == 0.0` y grupos no vacíos.
pub fn validate_vehicle_collider(collider: &Collider) -> Result<(), ColliderValidationError> {
    if collider.density().abs() > 0.0 {
        return Err(ColliderValidationError::NonZeroColliderDensity);
    }
    let groups = collider.collision_groups();
    if groups.memberships.is_empty() || groups.filter.is_empty() {
        return Err(ColliderValidationError::EmptyCollisionGroups);
    }
    let st = collider.shape().shape_type();
    if st != ShapeType::Compound {
        return Err(ColliderValidationError::NonCompoundVehicleCollider(st));
    }
    validate_primitive_or_convex(collider.shape())
}

///Audita todos los colisionadores adjuntos a cuerpos rígidos dinámicos en `world`.
pub fn audit_dynamic_vehicle_colliders(
    world: &PhysicsWorld,
) -> Result<usize, ColliderValidationError> {
    let mut checked = 0usize;
    for (_, body) in world.bodies.iter() {
        if !body.is_dynamic() {
            continue;
        }
        for &col_h in body.colliders() {
            if let Some(col) = world.colliders.get(col_h) {
                validate_vehicle_collider(col)?;
                checked += 1;
            }
        }
    }
    Ok(checked)
}

///Construye un `ColliderBuilder::compound` con `.density(0.0)` rechazando `TriMesh`, grupos vacíos y compuestos vacíos.
pub fn build_compound_vehicle_collider(
    shapes: Vec<(Pose, SharedShape)>,
    groups: InteractionGroups,
    friction: f64,
    restitution: f64,
) -> Result<ColliderBuilder, ColliderValidationError> {
    if shapes.is_empty() {
        return Err(ColliderValidationError::EmptyCompound);
    }
    if groups.memberships.is_empty() || groups.filter.is_empty() {
        return Err(ColliderValidationError::EmptyCollisionGroups);
    }
    for (_, sub_shape) in &shapes {
        validate_primitive_or_convex(sub_shape.as_ref())?;
    }
    Ok(ColliderBuilder::compound(shapes)
        .density(0.0)
        .friction(friction.max(0.0))
        .restitution(restitution.clamp(0.0, 1.0))
        .collision_groups(groups))
}

///Construye un colisionador compuesto esférico con `.density(0.0)`.
#[inline]
pub fn compound_ball_collider(
    radius_m: f64,
    groups: InteractionGroups,
    friction: f64,
    restitution: f64,
) -> ColliderBuilder {
    let r = radius_m.max(MIN_PRIMITIVE_DIM_M);
    ColliderBuilder::compound(vec![(Pose::IDENTITY, SharedShape::ball(r))])
        .density(0.0)
        .friction(friction.max(0.0))
        .restitution(restitution.clamp(0.0, 1.0))
        .collision_groups(groups)
}

///Construye un colisionador compuesto prismático con `.density(0.0)`.
#[inline]
pub fn compound_cuboid_collider(
    half_extents: Vector,
    groups: InteractionGroups,
    friction: f64,
    restitution: f64,
) -> ColliderBuilder {
    let hx = half_extents.x.abs().max(MIN_PRIMITIVE_DIM_M);
    let hy = half_extents.y.abs().max(MIN_PRIMITIVE_DIM_M);
    let hz = half_extents.z.abs().max(MIN_PRIMITIVE_DIM_M);
    ColliderBuilder::compound(vec![(Pose::IDENTITY, SharedShape::cuboid(hx, hy, hz))])
        .density(0.0)
        .friction(friction.max(0.0))
        .restitution(restitution.clamp(0.0, 1.0))
        .collision_groups(groups)
}

///Construye un colisionador compuesto cilíndrico alineado al eje Y con `.density(0.0)`.
#[inline]
pub fn compound_cylinder_collider(
    half_height_m: f64,
    radius_m: f64,
    groups: InteractionGroups,
    friction: f64,
    restitution: f64,
) -> ColliderBuilder {
    let hh = half_height_m.abs().max(MIN_PRIMITIVE_DIM_M);
    let r = radius_m.abs().max(MIN_PRIMITIVE_DIM_M);
    ColliderBuilder::compound(vec![(Pose::IDENTITY, SharedShape::cylinder(hh, r))])
        .density(0.0)
        .friction(friction.max(0.0))
        .restitution(restitution.clamp(0.0, 1.0))
        .collision_groups(groups)
}

///Construye un colisionador compuesto en cápsula alineada al eje Y con `.density(0.0)`.
#[inline]
pub fn compound_capsule_y_collider(
    half_height_m: f64,
    radius_m: f64,
    groups: InteractionGroups,
    friction: f64,
    restitution: f64,
) -> ColliderBuilder {
    let hh = half_height_m.abs().max(MIN_PRIMITIVE_DIM_M);
    let r = radius_m.abs().max(MIN_PRIMITIVE_DIM_M);
    ColliderBuilder::compound(vec![(Pose::IDENTITY, SharedShape::capsule_y(hh, r))])
        .density(0.0)
        .friction(friction.max(0.0))
        .restitution(restitution.clamp(0.0, 1.0))
        .collision_groups(groups)
}

///Construye un colisionador compuesto a partir de una nube de puntos convexa con `.density(0.0)`.
pub fn compound_convex_hull_collider(
    points: &[Vector],
    groups: InteractionGroups,
    friction: f64,
    restitution: f64,
) -> Result<ColliderBuilder, ColliderValidationError> {
    let Some(hull) = SharedShape::convex_hull(points) else {
        return Err(ColliderValidationError::InvalidConvexHull);
    };
    build_compound_vehicle_collider(vec![(Pose::IDENTITY, hull)], groups, friction, restitution)
}

///Crea un `RigidBodyBuilder` dinámico para piezas separables y escombros con CCD habilitado.
#[inline]
pub fn separable_rigid_body_builder(
    pose: Pose,
    linvel: Vector,
    angvel: Vector,
) -> RigidBodyBuilder {
    RigidBodyBuilder::dynamic()
        .pose(pose)
        .linvel(linvel)
        .angvel(angvel)
        .can_sleep(false)
        .ccd_enabled(true)
}

///Habilita detección continua de colisiones (CCD) en un cuerpo rígido existente.
#[inline]
pub fn ensure_ccd_enabled(bodies: &mut RigidBodySet, handle: RigidBodyHandle) -> bool {
    let Some(body) = bodies.get(handle) else {
        return false;
    };
    if body.is_ccd_enabled() {
        return true;
    }
    if let Some(body_mut) = bodies.get_mut(handle) {
        body_mut.enable_ccd(true);
        true
    } else {
        false
    }
}

///Guarda híbrida para un par exacto de cuerpos recién separados `(body_a, body_b)`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SeparationPairGuard {
    pub body_a: RigidBodyHandle,
    pub body_b: RigidBodyHandle,
    pub elapsed_s: f64,
    pub min_duration_s: f64,
    pub max_duration_s: f64,
}

impl SeparationPairGuard {
    #[inline]
    pub fn empty() -> Self {
        Self {
            body_a: RigidBodyHandle::invalid(),
            body_b: RigidBodyHandle::invalid(),
            elapsed_s: 0.0,
            min_duration_s: DEFAULT_GUARD_MIN_S,
            max_duration_s: DEFAULT_GUARD_MAX_S,
        }
    }

    #[inline]
    fn matches_pair(&self, a: RigidBodyHandle, b: RigidBodyHandle) -> bool {
        (self.body_a == a && self.body_b == b) || (self.body_a == b && self.body_b == a)
    }

    #[inline]
    fn contains_body(&self, body: RigidBodyHandle) -> bool {
        self.body_a == body || self.body_b == body
    }
}

impl Default for SeparationPairGuard {
    fn default() -> Self {
        Self::empty()
    }
}

#[inline]
fn live_collider_pose(rb: &RigidBody, col: &Collider) -> Pose {
    match col.position_wrt_parent() {
        Some(rel) => *rb.position() * *rel,
        None => *col.position(),
    }
}

//Prueba de intersección exacta sin heap: rechazo rápido AABB y descomposición directa de Compound
fn shapes_intersect_zero_alloc(
    dispatcher: &dyn QueryDispatcher,
    pose_a: &Pose,
    shape_a: &dyn Shape,
    pose_b: &Pose,
    shape_b: &dyn Shape,
) -> bool {
    let aabb_a = shape_a.compute_aabb(pose_a);
    let aabb_b = shape_b.compute_aabb(pose_b);
    if !aabb_a.intersects(&aabb_b) {
        return false;
    }

    if let Some(comp_a) = shape_a.as_compound() {
        for (sub_pose_a, sub_shape_a) in comp_a.shapes() {
            let world_a = *pose_a * *sub_pose_a;
            if shapes_intersect_zero_alloc(
                dispatcher,
                &world_a,
                sub_shape_a.as_ref(),
                pose_b,
                shape_b,
            ) {
                return true;
            }
        }
        return false;
    }

    if let Some(comp_b) = shape_b.as_compound() {
        for (sub_pose_b, sub_shape_b) in comp_b.shapes() {
            let world_b = *pose_b * *sub_pose_b;
            if shapes_intersect_zero_alloc(
                dispatcher,
                pose_a,
                shape_a,
                &world_b,
                sub_shape_b.as_ref(),
            ) {
                return true;
            }
        }
        return false;
    }

    let pos12 = pose_a.inv_mul(pose_b);
    dispatcher
        .intersection_test(&pos12, shape_a, shape_b)
        .is_ok_and(|hit| hit.intersecting)
}

///Evalúa sin asignaciones en heap si algún colisionador de `body_a` interseca con alguno de `body_b`.
pub fn bodies_intersect(
    world: &PhysicsWorld,
    body_a: RigidBodyHandle,
    body_b: RigidBodyHandle,
) -> bool {
    let (Some(rb_a), Some(rb_b)) = (world.bodies.get(body_a), world.bodies.get(body_b)) else {
        return false;
    };
    let dispatcher = world.narrow_phase.query_dispatcher();
    for &ca_h in rb_a.colliders() {
        let Some(col_a) = world.colliders.get(ca_h) else {
            continue;
        };
        let pose_a = live_collider_pose(rb_a, col_a);
        for &cb_h in rb_b.colliders() {
            let Some(col_b) = world.colliders.get(cb_h) else {
                continue;
            };
            let pose_b = live_collider_pose(rb_b, col_b);
            if shapes_intersect_zero_alloc(
                dispatcher,
                &pose_a,
                col_a.shape(),
                &pose_b,
                col_b.shape(),
            ) {
                return true;
            }
        }
    }
    false
}

#[inline]
fn set_filter_contact_hook(world: &mut PhysicsWorld, body: RigidBodyHandle, enabled: bool) {
    let Some(rb) = world.bodies.get(body) else {
        return;
    };
    for &col_h in rb.colliders() {
        if let Some(col) = world.colliders.get_mut(col_h) {
            let hooks = col.active_hooks();
            let next = if enabled {
                hooks | ActiveHooks::FILTER_CONTACT_PAIRS
            } else {
                hooks.difference(ActiveHooks::FILTER_CONTACT_PAIRS)
            };
            if next != hooks {
                col.set_active_hooks(next);
            }
        }
    }
}

///Pool fijo Zero-Heap `[SeparationPairGuard; 64]` que bloquea pares recién separados en `PhysicsHooks`.
#[derive(Debug, Clone)]
pub struct SeparationGuardPool {
    guards: [SeparationPairGuard; MAX_SEPARATION_PAIR_GUARDS],
    active_mask: u64,
}

impl SeparationGuardPool {
    ///Crea un pool vacío prealocado en stack.
    #[inline]
    pub fn new() -> Self {
        Self {
            guards: [SeparationPairGuard::empty(); MAX_SEPARATION_PAIR_GUARDS],
            active_mask: 0,
        }
    }

    ///Devuelve el número de pares actualmente protegidos.
    #[inline]
    pub fn active_count(&self) -> usize {
        self.active_mask.count_ones() as usize
    }

    ///Indica si no hay pares protegidos en el pool.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.active_mask == 0
    }

    ///Devuelve la máscara de 64 bits de slots activos.
    #[inline]
    pub fn active_mask(&self) -> u64 {
        self.active_mask
    }

    ///Expone el arreglo fijo de guardas para inspección o pruebas.
    #[inline]
    pub fn guards(&self) -> &[SeparationPairGuard; MAX_SEPARATION_PAIR_GUARDS] {
        &self.guards
    }

    ///Descarta todas las guardas activas sin reasignar memoria.
    #[inline]
    pub fn clear(&mut self) {
        for g in &mut self.guards {
            *g = SeparationPairGuard::empty();
        }
        self.active_mask = 0;
    }

    ///Indica si el par exacto `(body_a, body_b)` está protegido actualmente (orden simétrico).
    #[inline]
    pub fn is_pair_guarded(&self, body_a: RigidBodyHandle, body_b: RigidBodyHandle) -> bool {
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if self.guards[idx].matches_pair(body_a, body_b) {
                return true;
            }
        }
        false
    }

    #[inline]
    fn is_body_in_any_guard(&self, body: RigidBodyHandle) -> bool {
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if self.guards[idx].contains_body(body) {
                return true;
            }
        }
        false
    }

    ///Registra una guarda híbrida `[min_duration_s, max_duration_s]` para `(body_a, body_b)` sin alterar `Group`.
    pub fn register_pair(
        &mut self,
        world: &mut PhysicsWorld,
        body_a: RigidBodyHandle,
        body_b: RigidBodyHandle,
        min_duration_s: f64,
        max_duration_s: f64,
    ) -> bool {
        if body_a == body_b || !world.bodies.contains(body_a) || !world.bodies.contains(body_b) {
            return false;
        }
        let t_min = if min_duration_s.is_finite() {
            min_duration_s.max(0.0)
        } else {
            DEFAULT_GUARD_MIN_S
        };
        let t_max = if max_duration_s.is_finite() {
            max_duration_s.max(t_min)
        } else {
            DEFAULT_GUARD_MAX_S.max(t_min)
        };

        //Si el par ya existe, reinicia su ventana sin consumir un slot adicional
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if self.guards[idx].matches_pair(body_a, body_b) {
                self.guards[idx].elapsed_s = 0.0;
                self.guards[idx].min_duration_s = t_min;
                self.guards[idx].max_duration_s = t_max;
                set_filter_contact_hook(world, body_a, true);
                set_filter_contact_hook(world, body_b, true);
                return true;
            }
        }

        if self.active_mask == u64::MAX {
            return false;
        }
        let slot = (!self.active_mask).trailing_zeros() as usize;
        if slot >= MAX_SEPARATION_PAIR_GUARDS {
            return false;
        }

        self.guards[slot] = SeparationPairGuard {
            body_a,
            body_b,
            elapsed_s: 0.0,
            min_duration_s: t_min,
            max_duration_s: t_max,
        };
        self.active_mask |= 1u64 << slot;
        set_filter_contact_hook(world, body_a, true);
        set_filter_contact_hook(world, body_b, true);
        true
    }

    ///Registra una guarda híbrida con la ventana por defecto (`20 ms`..`500 ms`).
    #[inline]
    pub fn register_pair_default(
        &mut self,
        world: &mut PhysicsWorld,
        body_a: RigidBodyHandle,
        body_b: RigidBodyHandle,
    ) -> bool {
        self.register_pair(
            world,
            body_a,
            body_b,
            DEFAULT_GUARD_MIN_S,
            DEFAULT_GUARD_MAX_S,
        )
    }

    ///Registra la guarda híbrida por defecto para dos cuerpos separados devolviendo `1` si tuvo éxito.
    #[inline]
    pub fn register_body_separation(
        &mut self,
        world: &mut PhysicsWorld,
        body_a: RigidBodyHandle,
        body_b: RigidBodyHandle,
    ) -> usize {
        usize::from(self.register_pair_default(world, body_a, body_b))
    }

    ///Registra la guarda híbrida con ventana explícita `[min_duration_s, max_duration_s]`.
    #[inline]
    pub fn register_body_separation_with_window(
        &mut self,
        world: &mut PhysicsWorld,
        body_a: RigidBodyHandle,
        body_b: RigidBodyHandle,
        min_duration_s: f64,
        max_duration_s: f64,
    ) -> usize {
        usize::from(self.register_pair(world, body_a, body_b, min_duration_s, max_duration_s))
    }

    ///Avanza los temporizadores en `dt_s` y libera cada par al cumplirse `(t >= t_min && !intersect) || t >= t_max`.
    #[inline]
    pub fn step(&mut self, dt_s: f64, world: &mut PhysicsWorld) -> usize {
        if self.active_mask == 0 {
            return 0;
        }
        let dt = if dt_s.is_finite() {
            dt_s.max(0.0)
        } else {
            0.0
        };
        let mut released = 0usize;
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let g = &mut self.guards[idx];
            g.elapsed_s += dt;
            let body_a = g.body_a;
            let body_b = g.body_b;
            let elapsed = g.elapsed_s;
            let t_min = g.min_duration_s;
            let t_max = g.max_duration_s;

            let missing_body = !world.bodies.contains(body_a) || !world.bodies.contains(body_b);
            let should_release = if missing_body || elapsed + GUARD_EXPIRY_EPS_S >= t_max {
                true
            } else if elapsed + GUARD_EXPIRY_EPS_S >= t_min {
                !bodies_intersect(world, body_a, body_b)
            } else {
                false
            };

            if should_release {
                self.guards[idx] = SeparationPairGuard::empty();
                self.active_mask &= !(1u64 << idx);
                //Desactiva el hook de filtrado si el cuerpo ya no participa en ninguna guarda activa
                if !self.is_body_in_any_guard(body_a) {
                    set_filter_contact_hook(world, body_a, false);
                }
                if !self.is_body_in_any_guard(body_b) {
                    set_filter_contact_hook(world, body_b, false);
                }
                released += 1;
            }
        }
        released
    }
}

impl Default for SeparationGuardPool {
    fn default() -> Self {
        Self::new()
    }
}

impl PhysicsHooks for SeparationGuardPool {
    #[inline]
    fn filter_contact_pair(&self, context: &PairFilterContext) -> Option<SolverFlags> {
        if self.active_mask != 0 {
            if let (Some(rb1), Some(rb2)) = (context.rigid_body1, context.rigid_body2) {
                if self.is_pair_guarded(rb1, rb2) {
                    return None;
                }
            }
        }
        Some(SolverFlags::COMPUTE_RIGID_IMPULSES)
    }

    #[inline]
    fn filter_intersection_pair(&self, context: &PairFilterContext) -> bool {
        if self.active_mask != 0 {
            if let (Some(rb1), Some(rb2)) = (context.rigid_body1, context.rigid_body2) {
                if self.is_pair_guarded(rb1, rb2) {
                    return false;
                }
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn canonical_six_groups_match_expected_bit_layout() {
        assert_eq!(GROUP_TERRAIN.bits(), 1 << 0);
        assert_eq!(GROUP_STAGE_0.bits(), 1 << 1);
        assert_eq!(GROUP_STAGE_1.bits(), 1 << 2);
        assert_eq!(GROUP_STAGE_2.bits(), 1 << 3);
        assert_eq!(GROUP_PAYLOAD.bits(), 1 << 4);
        assert_eq!(GROUP_DEBRIS.bits(), 1 << 5);
        assert_eq!(GROUP_ALL_DYNAMIC.bits(), 0b11_1110);
        assert_eq!(GROUP_ALL_MASK.bits(), 0b11_1111);
    }

    #[test]
    fn compound_builder_enforces_zero_density_non_empty_groups_and_rejects_dynamic_trimesh() {
        let verts = vec![
            Vector::new(0.0, 0.0, 0.0),
            Vector::new(1.0, 0.0, 0.0),
            Vector::new(0.0, 1.0, 0.0),
        ];
        let indices = vec![[0u32, 1, 2]];
        let trimesh = SharedShape::trimesh(verts, indices).expect("trimesh válido");

        let err = build_compound_vehicle_collider(
            vec![(Pose::IDENTITY, trimesh)],
            stage_mutual_groups(GROUP_STAGE_0),
            0.5,
            0.1,
        )
        .unwrap_err();
        assert_eq!(err, ColliderValidationError::DynamicTriMeshForbidden);

        let empty_err = build_compound_vehicle_collider(
            Vec::new(),
            stage_mutual_groups(GROUP_STAGE_0),
            0.5,
            0.1,
        )
        .unwrap_err();
        assert_eq!(empty_err, ColliderValidationError::EmptyCompound);

        let none_err = build_compound_vehicle_collider(
            vec![(Pose::IDENTITY, SharedShape::ball(0.5))],
            InteractionGroups::none(),
            0.5,
            0.1,
        )
        .unwrap_err();
        assert_eq!(none_err, ColliderValidationError::EmptyCollisionGroups);

        let col = build_compound_vehicle_collider(
            vec![
                (Pose::IDENTITY, SharedShape::cuboid(0.8, 0.4, 0.8)),
                (
                    Pose::from_translation(Vector::new(0.0, 0.6, 0.0)),
                    SharedShape::ball(0.45),
                ),
            ],
            stage_mutual_groups(GROUP_STAGE_0),
            0.6,
            0.1,
        )
        .expect("compuesto convexo válido")
        .build();
        assert_eq!(col.density(), 0.0);
        assert_eq!(validate_vehicle_collider(&col), Ok(()));
    }

    #[test]
    fn separation_guard_pool_enforces_hybrid_release_and_preserves_third_party_collisions() {
        let mut world = PhysicsWorld::new();
        let (body_a, col_a) = world.insert(
            separable_rigid_body_builder(Pose::IDENTITY, Vector::ZERO, Vector::ZERO),
            compound_ball_collider(0.5, stage_mutual_groups(GROUP_STAGE_0), 0.5, 0.1),
        );
        let (body_b, col_b) = world.insert(
            separable_rigid_body_builder(
                Pose::from_translation(Vector::new(0.96, 0.0, 0.0)),
                Vector::ZERO,
                Vector::ZERO,
            ),
            compound_ball_collider(0.5, stage_mutual_groups(GROUP_STAGE_1), 0.5, 0.1),
        );
        let (body_c, col_c) = world.insert(
            separable_rigid_body_builder(
                Pose::from_translation(Vector::new(-2.0, 0.0, 0.0)),
                Vector::ZERO,
                Vector::ZERO,
            ),
            compound_ball_collider(0.5, stage_mutual_groups(GROUP_STAGE_2), 0.5, 0.1),
        );

        let mut pool = SeparationGuardPool::new();
        assert!(pool.register_pair(&mut world, body_a, body_b, 0.020, 0.500));
        assert_eq!(pool.active_count(), 1);
        assert!(pool.is_pair_guarded(body_a, body_b));
        assert!(pool.is_pair_guarded(body_b, body_a));
        assert!(!pool.is_pair_guarded(body_a, body_c));

        //Verifica que filter_contact_pair bloquea (A, B) pero permite (A, C) sin alterar Group
        let ctx_ab = PairFilterContext {
            bodies: &world.bodies,
            colliders: &world.colliders,
            collider1: col_a,
            collider2: col_b,
            rigid_body1: Some(body_a),
            rigid_body2: Some(body_b),
        };
        let ctx_ac = PairFilterContext {
            bodies: &world.bodies,
            colliders: &world.colliders,
            collider1: col_a,
            collider2: col_c,
            rigid_body1: Some(body_a),
            rigid_body2: Some(body_c),
        };
        assert!(pool.filter_contact_pair(&ctx_ab).is_none());
        assert_eq!(
            pool.filter_contact_pair(&ctx_ac),
            Some(SolverFlags::COMPUTE_RIGID_IMPULSES)
        );
        assert!(world.colliders[col_a]
            .collision_groups()
            .test(world.colliders[col_b].collision_groups()));

        //Con solapamiento de 4 cm, al vencer t_min (20 ms) la guarda sigue activa
        for _ in 0..25 {
            assert_eq!(pool.step(0.001, &mut world), 0);
        }
        assert!(pool.is_pair_guarded(body_a, body_b));

        //Al despejar las formas, la condición híbrida libera la guarda en el paso siguiente
        world.bodies[body_b].set_translation(Vector::new(1.05, 0.0, 0.0), false);
        assert!(!bodies_intersect(&world, body_a, body_b));
        assert_eq!(pool.step(0.001, &mut world), 1);
        assert!(pool.is_empty());
        assert!(!world.colliders[col_a]
            .active_hooks()
            .contains(ActiveHooks::FILTER_CONTACT_PAIRS));

        //Si nunca se despejan, t_max libera la guarda como tope de seguridad
        world.bodies[body_b].set_translation(Vector::new(0.90, 0.0, 0.0), false);
        assert!(pool.register_pair(&mut world, body_a, body_b, 0.020, 0.100));
        assert_eq!(pool.step(0.099, &mut world), 0);
        assert_eq!(pool.step(0.001, &mut world), 1);
        assert!(pool.is_empty());
    }
}
