//Colisionadores compuestos convexos, grupos de interacción de 6 capas, guarda de separación de 20 ms y CCD.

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

//Retardo de guarda tras una separación pirotécnica antes de habilitar colisión mutua [s]
pub const SEPARATION_GUARD_DURATION_S: f64 = 0.020;

//Capacidad fija de la cola de guardas de separación (Zero-Heap)
pub const MAX_SEPARATION_GUARDS: usize = 16;

//Tolerancia temporal para expiración exacta del temporizador en punto flotante [s]
const GUARD_EXPIRY_EPS_S: f64 = 1e-12;

//Dimensión mínima permitida para primitivas de colisión [m]
const MIN_PRIMITIVE_DIM_M: f64 = 1e-3;

//Máximo de colisionadores por cuerpo procesados en stack al registrar una separación
const MAX_COLLIDERS_PER_SEPARATED_BODY: usize = 4;

///Errores de validación de colisionadores de vehículos dinámicos.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ColliderValidationError {
    EmptyCompound,
    DynamicTriMeshForbidden,
    UnsupportedDynamicShape(ShapeType),
    NonCompoundVehicleCollider(ShapeType),
    NonZeroColliderDensity,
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

///Construye un `InteractionGroups` de etapa que inicialmente colisiona solo con el terreno.
#[inline]
pub const fn stage_terrain_only_groups(stage_group: Group) -> InteractionGroups {
    InteractionGroups::new(stage_group, GROUP_TERRAIN, InteractionTestMode::And)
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

///Verifica que un colisionador de vehículo sea compuesto, libre de `TriMesh` y tenga `density == 0.0`.
pub fn validate_vehicle_collider(collider: &Collider) -> Result<(), ColliderValidationError> {
    if collider.density().abs() > 0.0 {
        return Err(ColliderValidationError::NonZeroColliderDensity);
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

///Construye un `ColliderBuilder::compound` con `.density(0.0)` rechazando `TriMesh` y compuestos vacíos.
pub fn build_compound_vehicle_collider(
    shapes: Vec<(Pose, SharedShape)>,
    groups: InteractionGroups,
    friction: f64,
    restitution: f64,
) -> Result<ColliderBuilder, ColliderValidationError> {
    if shapes.is_empty() {
        return Err(ColliderValidationError::EmptyCompound);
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

///Cola fija Zero-Heap que deshabilita colisión mutua tras separación y la reactiva al vencer la guarda.
#[derive(Debug, Clone)]
pub struct SeparationGuardQueue {
    //Tupla fija (colisionador, bits_de_filtro_a_habilitar, tiempo_restante_s)
    entries: [(ColliderHandle, u32, f64); MAX_SEPARATION_GUARDS],
    active_mask: u16,
}

impl SeparationGuardQueue {
    ///Crea una cola vacía prealocada en stack.
    #[inline]
    pub fn new() -> Self {
        Self {
            entries: [(ColliderSet::invalid_handle(), 0, 0.0); MAX_SEPARATION_GUARDS],
            active_mask: 0,
        }
    }

    ///Devuelve el número de temporizadores activos pendientes.
    #[inline]
    pub fn active_count(&self) -> usize {
        self.active_mask.count_ones() as usize
    }

    ///Indica si no hay guardas activas en la cola.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.active_mask == 0
    }

    ///Devuelve la máscara de bits de entradas activas.
    #[inline]
    pub fn active_mask(&self) -> u16 {
        self.active_mask
    }

    ///Expone el arreglo fijo de entradas para inspección o pruebas.
    #[inline]
    pub fn entries(&self) -> &[(ColliderHandle, u32, f64); MAX_SEPARATION_GUARDS] {
        &self.entries
    }

    ///Descarta todas las entradas activas sin liberar ni reasignar memoria.
    #[inline]
    pub fn clear(&mut self) {
        let invalid = ColliderSet::invalid_handle();
        for entry in &mut self.entries {
            *entry = (invalid, 0, 0.0);
        }
        self.active_mask = 0;
    }

    ///Encola la activación diferida de bits en `filter` para un colisionador. Devuelve `false` si está llena.
    #[inline]
    pub fn schedule_filter_enable(
        &mut self,
        collider: ColliderHandle,
        enable_filter_bits: u32,
        guard_duration_s: f64,
    ) -> bool {
        if enable_filter_bits == 0 || self.active_mask == u16::MAX {
            return false;
        }
        let slot = (!self.active_mask).trailing_zeros() as usize;
        if slot >= MAX_SEPARATION_GUARDS {
            return false;
        }
        self.entries[slot] = (collider, enable_filter_bits, guard_duration_s.max(0.0));
        self.active_mask |= 1u16 << slot;
        true
    }

    ///Deshabilita colisión mutua entre dos colisionadores y programa su reactivación exacta a los 20 ms.
    #[inline]
    pub fn register_separation(
        &mut self,
        colliders: &mut ColliderSet,
        collider_a: ColliderHandle,
        collider_b: ColliderHandle,
    ) -> bool {
        self.register_separation_with_duration(
            colliders,
            collider_a,
            collider_b,
            SEPARATION_GUARD_DURATION_S,
        )
    }

    ///Deshabilita colisión mutua entre dos colisionadores y programa su reactivación tras `duration_s`.
    pub fn register_separation_with_duration(
        &mut self,
        colliders: &mut ColliderSet,
        collider_a: ColliderHandle,
        collider_b: ColliderHandle,
        duration_s: f64,
    ) -> bool {
        if collider_a == collider_b || self.active_mask.count_zeros() < 2 {
            return false;
        }
        let (Some(col_a), Some(col_b)) = (colliders.get(collider_a), colliders.get(collider_b))
        else {
            return false;
        };
        let groups_a = col_a.collision_groups();
        let groups_b = col_b.collision_groups();
        let bits_a = groups_a.memberships.bits();
        let bits_b = groups_b.memberships.bits();
        if bits_a == 0 || bits_b == 0 {
            return false;
        }

        //Bloquea de inmediato el contacto mutuo mientras dura la ventana de guarda
        let masked_a = groups_a.with_filter(groups_a.filter.difference(groups_b.memberships));
        let masked_b = groups_b.with_filter(groups_b.filter.difference(groups_a.memberships));
        colliders[collider_a].set_collision_groups(masked_a);
        colliders[collider_b].set_collision_groups(masked_b);

        let dur = duration_s.max(0.0);
        let ok_a = self.schedule_filter_enable(collider_a, bits_b, dur);
        let ok_b = self.schedule_filter_enable(collider_b, bits_a, dur);
        ok_a && ok_b
    }

    ///Activa CCD en ambos cuerpos y registra guardas de 20 ms para todos sus pares de colisionadores.
    pub fn register_body_separation(
        &mut self,
        world: &mut PhysicsWorld,
        body_a: RigidBodyHandle,
        body_b: RigidBodyHandle,
    ) -> usize {
        self.register_body_separation_with_duration(
            world,
            body_a,
            body_b,
            SEPARATION_GUARD_DURATION_S,
        )
    }

    ///Activa CCD en ambos cuerpos y registra guardas con duración explícita para sus colisionadores.
    pub fn register_body_separation_with_duration(
        &mut self,
        world: &mut PhysicsWorld,
        body_a: RigidBodyHandle,
        body_b: RigidBodyHandle,
        duration_s: f64,
    ) -> usize {
        if body_a == body_b {
            return 0;
        }
        if !ensure_ccd_enabled(&mut world.bodies, body_a)
            || !ensure_ccd_enabled(&mut world.bodies, body_b)
        {
            return 0;
        }

        let invalid = ColliderSet::invalid_handle();
        let mut cols_a = [invalid; MAX_COLLIDERS_PER_SEPARATED_BODY];
        let mut cols_b = [invalid; MAX_COLLIDERS_PER_SEPARATED_BODY];
        let count_a = {
            let slice = world.bodies[body_a].colliders();
            let n = slice.len().min(MAX_COLLIDERS_PER_SEPARATED_BODY);
            cols_a[..n].copy_from_slice(&slice[..n]);
            n
        };
        let count_b = {
            let slice = world.bodies[body_b].colliders();
            let n = slice.len().min(MAX_COLLIDERS_PER_SEPARATED_BODY);
            cols_b[..n].copy_from_slice(&slice[..n]);
            n
        };

        let mut scheduled = 0usize;
        for &ca in &cols_a[..count_a] {
            for &cb in &cols_b[..count_b] {
                if self.register_separation_with_duration(&mut world.colliders, ca, cb, duration_s) {
                    scheduled += 1;
                }
            }
        }
        scheduled
    }

    ///Avanza los temporizadores en `dt_s` y habilita los bits vencidos en `colliders` (Zero-Heap).
    #[inline]
    pub fn step(&mut self, dt_s: f64, colliders: &mut ColliderSet) -> usize {
        if self.active_mask == 0 {
            return 0;
        }
        let dt = dt_s.max(0.0);
        let invalid = ColliderSet::invalid_handle();
        let mut expired = 0usize;
        let mut mask = self.active_mask;
        while mask != 0 {
            let idx = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let entry = &mut self.entries[idx];
            entry.2 -= dt;
            if entry.2 <= GUARD_EXPIRY_EPS_S {
                let handle = entry.0;
                let add_bits = entry.1;
                if let Some(col) = colliders.get_mut(handle) {
                    let current = col.collision_groups();
                    let next_filter = Group::from_bits_truncate(current.filter.bits() | add_bits);
                    col.set_collision_groups(current.with_filter(next_filter));
                }
                *entry = (invalid, 0, 0.0);
                self.active_mask &= !(1u16 << idx);
                expired += 1;
            }
        }
        expired
    }
}

impl Default for SeparationGuardQueue {
    fn default() -> Self {
        Self::new()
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
    }

    #[test]
    fn compound_builder_enforces_zero_density_and_rejects_dynamic_trimesh() {
        let verts = vec![
            Vector::new(0.0, 0.0, 0.0),
            Vector::new(1.0, 0.0, 0.0),
            Vector::new(0.0, 1.0, 0.0),
        ];
        let indices = vec![[0u32, 1, 2]];
        let trimesh = SharedShape::trimesh(verts, indices).expect("trimesh válido");

        let err = build_compound_vehicle_collider(
            vec![(Pose::IDENTITY, trimesh)],
            stage_terrain_only_groups(GROUP_STAGE_0),
            0.5,
            0.1,
        )
        .unwrap_err();
        assert_eq!(err, ColliderValidationError::DynamicTriMeshForbidden);

        let empty_err = build_compound_vehicle_collider(
            Vec::new(),
            stage_terrain_only_groups(GROUP_STAGE_0),
            0.5,
            0.1,
        )
        .unwrap_err();
        assert_eq!(empty_err, ColliderValidationError::EmptyCompound);

        let col = build_compound_vehicle_collider(
            vec![
                (Pose::IDENTITY, SharedShape::cuboid(0.8, 0.4, 0.8)),
                (
                    Pose::from_translation(Vector::new(0.0, 0.6, 0.0)),
                    SharedShape::ball(0.45),
                ),
            ],
            stage_terrain_only_groups(GROUP_STAGE_0),
            0.6,
            0.1,
        )
        .expect("compuesto convexo válido")
        .build();
        assert_eq!(col.density(), 0.0);
        assert_eq!(validate_vehicle_collider(&col), Ok(()));
    }

    #[test]
    fn separation_guard_enables_mutual_collision_at_exact_20_ms() {
        let mut world = PhysicsWorld::new();
        let (_, col_a) = world.insert(
            separable_rigid_body_builder(Pose::IDENTITY, Vector::ZERO, Vector::ZERO),
            compound_ball_collider(0.5, stage_terrain_only_groups(GROUP_STAGE_0), 0.5, 0.1),
        );
        let (_, col_b) = world.insert(
            separable_rigid_body_builder(
                Pose::from_translation(Vector::new(2.0, 0.0, 0.0)),
                Vector::ZERO,
                Vector::ZERO,
            ),
            compound_ball_collider(0.5, stage_terrain_only_groups(GROUP_STAGE_1), 0.5, 0.1),
        );

        let mut queue = SeparationGuardQueue::new();
        assert!(queue.register_separation(&mut world.colliders, col_a, col_b));
        assert_eq!(queue.active_count(), 2);

        //Durante 19 ms la colisión mutua permanece estrictamente deshabilitada
        for _ in 0..19 {
            let expired = queue.step(0.001, &mut world.colliders);
            assert_eq!(expired, 0);
            assert!(!world.colliders[col_a]
                .collision_groups()
                .test(world.colliders[col_b].collision_groups()));
        }

        //Al alcanzar exactamente 20 ms ambos colisionadores habilitan el filtro mutuo
        let expired = queue.step(0.001, &mut world.colliders);
        assert_eq!(expired, 2);
        assert!(queue.is_empty());
        assert!(world.colliders[col_a]
            .collision_groups()
            .test(world.colliders[col_b].collision_groups()));
    }
}
