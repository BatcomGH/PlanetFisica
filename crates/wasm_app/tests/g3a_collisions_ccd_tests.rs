//Batería de pruebas de la Subfase G3a: colisionadores compuestos, 6 grupos, guarda de 20 ms, CCD a 450 m/s y Zero-Alloc.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use rapier3d_f64::prelude::*;

use physics_core::mass::steiner::SubMass;
use physics_core::mass::MassPropertiesManager;
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use physics_core::physics::collisions::{
    audit_dynamic_vehicle_colliders, build_compound_vehicle_collider, compound_ball_collider,
    compound_convex_hull_collider, compound_cylinder_collider, separable_rigid_body_builder,
    stage_mutual_groups, terrain_interaction_groups, validate_vehicle_collider,
    vehicle_interaction_groups, ColliderValidationError, SeparationGuardPool, GROUP_ALL_DYNAMIC,
    GROUP_ALL_MASK, GROUP_DEBRIS, GROUP_PAYLOAD, GROUP_STAGE_0, GROUP_STAGE_1, GROUP_STAGE_2,
    GROUP_TERRAIN, MAX_SEPARATION_PAIR_GUARDS, SEPARATION_GUARD_DURATION_S,
};
use physics_core::physics::PhysicsSimulation;
use physics_core::terrain::TerrainDem;
use wasm_app::{presets, vehicles};

struct CountingAlloc;

thread_local! {
    static TRACK: Cell<bool> = const { Cell::new(false) };
    static ALLOCS: Cell<usize> = const { Cell::new(0) };
    static BYTES: Cell<usize> = const { Cell::new(0) };
}

unsafe impl GlobalAlloc for CountingAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        TRACK.with(|flag| {
            if flag.get() {
                ALLOCS.with(|c| c.set(c.get() + 1));
                BYTES.with(|b| b.set(b.get() + layout.size()));
            }
        });
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static GLOBAL_ALLOC: CountingAlloc = CountingAlloc;

fn measure_allocs<F: FnOnce()>(f: F) -> (usize, usize) {
    ALLOCS.with(|c| c.set(0));
    BYTES.with(|b| b.set(0));
    TRACK.with(|t| t.set(true));
    f();
    TRACK.with(|t| t.set(false));
    (ALLOCS.with(|c| c.get()), BYTES.with(|b| b.get()))
}

fn attach_spherical_mass(world: &mut PhysicsWorld, handle: RigidBodyHandle, mass_kg: f64, r_m: f64) {
    let mut mgr = MassPropertiesManager::new();
    mgr.set_component(0, SubMass::solid_sphere(mass_kg, Vec3Body::zero(), r_m), true);
    mgr.recompute();
    mgr.init_sync_to_rapier(&mut world.bodies[handle], &world.colliders);
}

//DoD G3a: recontacto real tras separación + 20 ms sin auto-colisión previa durante la ventana de guarda
#[test]
fn g3a_recontact_after_20ms_separation_guard_without_premature_self_collision() {
    let mut sim = PhysicsSimulation::with_planet(presets::moon_vacuum(), 301);
    sim.gravity_scale = 0.0;
    sim.set_base_dt_s(0.005);
    sim.set_min_substeps(1);

    let radius = 0.60;
    let mass_kg = 120.0;
    //Etapas nacen solapadas (dist = 0.40 m < 2*r = 1.20 m) con velocidad relativa de separación 50 m/s
    let v_sep = 25.0;
    let (h_a, col_a) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(-0.20, 500.0, 0.0)),
            Vector::new(-v_sep, 0.0, 0.0),
            Vector::ZERO,
        ),
        compound_ball_collider(radius, stage_mutual_groups(GROUP_STAGE_0), 0.1, 0.85),
    );
    let (h_b, col_b) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(0.20, 500.0, 0.0)),
            Vector::new(v_sep, 0.0, 0.0),
            Vector::ZERO,
        ),
        compound_ball_collider(radius, stage_mutual_groups(GROUP_STAGE_1), 0.1, 0.85),
    );
    attach_spherical_mass(&mut sim.world, h_a, mass_kg, radius);
    attach_spherical_mass(&mut sim.world, h_b, mass_kg, radius);

    //Registra separación con guarda híbrida (t_min = 20 ms -> 4 ticks de 5 ms)
    let scheduled = sim.register_body_separation_guard(h_a, h_b);
    assert_eq!(scheduled, 1);
    assert_eq!(sim.separation_guards.active_count(), 1);
    assert!(sim.separation_guards.is_pair_guarded(h_a, h_b));
    assert!(sim.world.colliders[col_a]
        .collision_groups()
        .test(sim.world.colliders[col_b].collision_groups()));

    //Durante los 20 ms iniciales (4 pasos de 5 ms) las etapas se separan sin ninguna auto-colisión
    for step_idx in 1..=4 {
        sim.step_base_tick(0.005);
        let vx_a = sim.world.bodies[h_a].linvel().x;
        let vx_b = sim.world.bodies[h_b].linvel().x;
        assert!(
            (vx_a + v_sep).abs() < 1e-9 && (vx_b - v_sep).abs() < 1e-9,
            "auto-colisión prematura en paso {step_idx}: vx_a={vx_a}, vx_b={vx_b}"
        );
        if step_idx < 4 {
            assert!(sim.separation_guards.is_pair_guarded(h_a, h_b));
        }
    }

    //A los 20 ms exactos se libera la guarda y las etapas ya despejaron (dist = 1.40 m > 1.20 m)
    assert!(sim.separation_guards.is_empty());
    assert!(!sim.separation_guards.is_pair_guarded(h_a, h_b));
    assert!(sim.world.colliders[col_a]
        .collision_groups()
        .test(sim.world.colliders[col_b].collision_groups()));
    let sep_at_20ms =
        (sim.world.bodies[h_b].translation().x - sim.world.bodies[h_a].translation().x).abs();
    assert!(
        sep_at_20ms > 2.0 * radius + 0.15,
        "etapas no despejaron antes de liberar guarda: sep={sep_at_20ms}"
    );

    //Aplica impulso de retorno físico para forzar un recontacto real tras t > 20 ms
    let v_return = 12.0;
    let delta_j = mass_kg * (v_sep + v_return);
    sim.world.bodies[h_a].apply_impulse(Vector::new(delta_j, 0.0, 0.0), true);
    sim.world.bodies[h_b].apply_impulse(Vector::new(-delta_j, 0.0, 0.0), true);

    let p_total_before =
        sim.world.bodies[h_a].linvel().x * mass_kg + sim.world.bodies[h_b].linvel().x * mass_kg;

    let mut bounced = false;
    let mut min_dist = f64::MAX;
    for _ in 0..80 {
        sim.step_base_tick(0.005);
        let dist =
            (sim.world.bodies[h_b].translation().x - sim.world.bodies[h_a].translation().x).abs();
        min_dist = min_dist.min(dist);
        let vx_a = sim.world.bodies[h_a].linvel().x;
        let vx_b = sim.world.bodies[h_b].linvel().x;
        if vx_a < -5.0 && vx_b > 5.0 {
            bounced = true;
            break;
        }
    }

    assert!(bounced, "no se produjo rebote físico en el recontacto tras 20 ms");
    assert!(
        min_dist >= 2.0 * radius - 0.12,
        "penetración excesiva durante recontacto: min_dist={min_dist:.4} m"
    );

    let p_total_after =
        sim.world.bodies[h_a].linvel().x * mass_kg + sim.world.bodies[h_b].linvel().x * mass_kg;
    assert!(
        (p_total_after - p_total_before).abs() < 1e-6,
        "conservación de momento violada en recontacto: before={p_total_before}, after={p_total_after}"
    );
}

//DoD G3a: impacto a 450 m/s contra HeightField y contra obstáculo delgado con cero tunneling (CCD)
#[test]
fn g3a_impact_at_450_mps_has_zero_tunneling_against_heightfield_and_thin_wall() {
    //Caso A: fragmento compuesto de 0.25 m cayendo a 450 m/s contra TerrainDem HeightField (y = 0)
    let mut sim = PhysicsSimulation::with_planet(presets::moon_vacuum(), 302);
    sim.attach_terrain(TerrainDem::flat_regolith(400.0, 32));
    sim.set_base_dt_s(1.0 / 120.0);
    sim.set_min_substeps(1);

    let frag_radius = 0.25;
    let (frag_h, _) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(0.0, 12.0, 0.0)),
            Vector::new(0.0, -450.0, 0.0),
            Vector::ZERO,
        ),
        compound_ball_collider(frag_radius, stage_mutual_groups(GROUP_DEBRIS), 0.5, 0.35),
    );
    attach_spherical_mass(&mut sim.world, frag_h, 25.0, frag_radius);
    assert!(sim.world.bodies[frag_h].is_ccd_enabled());

    let mut min_y = f64::MAX;
    let mut rebounded_up = false;
    for _ in 0..40 {
        sim.step_base_tick(1.0 / 120.0);
        let y = sim.world.bodies[frag_h].translation().y;
        let vy = sim.world.bodies[frag_h].linvel().y;
        min_y = min_y.min(y);
        if vy > 10.0 {
            rebounded_up = true;
        }
        assert!(
            y > -0.10,
            "tunneling detectado en HeightField a 450 m/s: y={y:.4} m, vy={vy:.2} m/s"
        );
    }
    assert!(
        rebounded_up,
        "el proyectil a 450 m/s no rebotó contra el HeightField (min_y={min_y:.4} m)"
    );

    //Caso B: vehículo compuesto multi-primitiva a 450 m/s contra muro delgado de 0.20 m de espesor
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    world.integration_parameters.dt = 1.0 / 120.0;
    world.integration_parameters.normalized_max_linear_velocity = f64::MAX;
    world.integration_parameters.max_ccd_substeps = 4;

    let wall_x = 15.0;
    let wall_half_thick = 0.10;
    world.insert(
        RigidBodyBuilder::fixed().translation(Vector::new(wall_x, 0.0, 0.0)),
        ColliderBuilder::cuboid(wall_half_thick, 20.0, 20.0)
            .restitution(0.4)
            .collision_groups(terrain_interaction_groups()),
    );

    let vehicle_col = build_compound_vehicle_collider(
        vec![
            (Pose::IDENTITY, SharedShape::ball(0.20)),
            (
                Pose::from_translation(Vector::new(-0.30, 0.0, 0.0)),
                SharedShape::cylinder(0.15, 0.18),
            ),
        ],
        stage_mutual_groups(GROUP_STAGE_1),
        0.3,
        0.4,
    )
    .expect("compuesto multi-primitiva válido");

    let (proj_h, _) = world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(0.0, 0.0, 0.0)),
            Vector::new(450.0, 0.0, 0.0),
            Vector::ZERO,
        ),
        vehicle_col,
    );
    attach_spherical_mass(&mut world, proj_h, 60.0, 0.25);

    let mut max_x = f64::MIN;
    let mut rebounded_back = false;
    for _ in 0..30 {
        world.step();
        let x = world.bodies[proj_h].translation().x;
        let vx = world.bodies[proj_h].linvel().x;
        max_x = max_x.max(x);
        if vx < -20.0 {
            rebounded_back = true;
        }
        assert!(
            x < wall_x,
            "tunneling a través de muro delgado (0.20 m) a 450 m/s: x={x:.4} m >= wall_x={wall_x}"
        );
    }
    assert!(
        rebounded_back,
        "sin rebote contra muro delgado a 450 m/s (max_x={max_x:.4} m)"
    );
}

//Verifica que todos los cuerpos dinámicos de la simulación usen compound + density(0.0) + CCD y rechacen TriMesh
#[test]
fn g3a_all_vehicle_colliders_are_compound_zero_density_no_trimesh_and_ccd_enabled() {
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 303);
    sim.attach_terrain(TerrainDem::flat_regolith(600.0, 32));
    let _p_idx = vehicles::spawn_mars2020_ballast_capsule(
        &mut sim,
        Vec3Local::new(0.0, 3_000.0, 0.0),
        Vec3Local::new(40.0, -90.0, 0.0),
        QuatBodyToLocal::identity(),
        true,
    );

    assert_eq!(sim.eject_ballast_group_a(), 2);
    assert!(sim.deploy_parachute().is_some());
    assert!(sim.jettison_secondary_aero().is_some());
    assert!(sim.separate_powered_stage().is_some());
    assert!(sim.deploy_suspended_vehicle());

    //Audita todos los colisionadores dinámicos del mundo (cápsula, pool de eyección, paracaídas, etapa propulsada y rover)
    let audited = audit_dynamic_vehicle_colliders(&sim.world)
        .expect("todos los colisionadores de vehículo deben ser compuestos con density(0.0)");
    assert!(
        audited >= 14,
        "se esperaban al menos 14 colisionadores dinámicos auditados, encontrados {audited}"
    );

    for (h, body) in sim.world.bodies.iter() {
        if body.is_dynamic() {
            assert!(
                body.is_ccd_enabled(),
                "cuerpo dinámico {h:?} sin ccd_enabled(true)"
            );
        }
    }

    //Verifica rechazo explícito de TriMesh dinámico y aceptación de casco convexo compuesto
    let trimesh = SharedShape::trimesh(
        vec![
            Vector::new(0.0, 0.0, 0.0),
            Vector::new(1.0, 0.0, 0.0),
            Vector::new(0.0, 0.0, 1.0),
        ],
        vec![[0, 1, 2]],
    )
    .expect("trimesh válido");
    assert_eq!(
        build_compound_vehicle_collider(
            vec![(Pose::IDENTITY, trimesh)],
            stage_mutual_groups(GROUP_STAGE_0),
            0.5,
            0.1,
        )
        .unwrap_err(),
        ColliderValidationError::DynamicTriMeshForbidden
    );

    let hull_col = compound_convex_hull_collider(
        &[
            Vector::new(0.0, 1.0, 0.0),
            Vector::new(1.0, 0.0, 1.0),
            Vector::new(-1.0, 0.0, 1.0),
            Vector::new(1.0, 0.0, -1.0),
            Vector::new(-1.0, 0.0, -1.0),
        ],
        vehicle_interaction_groups(GROUP_PAYLOAD, GROUP_TERRAIN | GROUP_STAGE_1),
        0.6,
        0.05,
    )
    .expect("casco convexo válido")
    .build();
    assert_eq!(validate_vehicle_collider(&hull_col), Ok(()));
    assert_eq!(hull_col.density(), 0.0);

    //Valida también constructor cilíndrico compuesto y los 6 grupos canónicos
    let cyl_col = compound_cylinder_collider(
        0.75,
        0.50,
        stage_mutual_groups(GROUP_STAGE_2),
        0.5,
        0.1,
    )
    .build();
    assert_eq!(validate_vehicle_collider(&cyl_col), Ok(()));
    assert_eq!(GROUP_TERRAIN.bits(), 1 << 0);
    assert_eq!(GROUP_STAGE_0.bits(), 1 << 1);
    assert_eq!(GROUP_STAGE_1.bits(), 1 << 2);
    assert_eq!(GROUP_STAGE_2.bits(), 1 << 3);
    assert_eq!(GROUP_PAYLOAD.bits(), 1 << 4);
    assert_eq!(GROUP_DEBRIS.bits(), 1 << 5);
    assert_eq!(GROUP_ALL_DYNAMIC.bits(), 0b11_1110);
    assert_eq!(GROUP_ALL_MASK.bits(), 0b11_1111);
}

//Verifica Zero-Alloc absoluto y saturación segura de los 64 slots de SeparationGuardPool
#[test]
fn g3a_separation_guard_queue_is_zero_alloc_and_respects_fixed_capacity() {
    let mut world = PhysicsWorld::new();
    let mut handles = [(RigidBodyHandle::invalid(), ColliderHandle::invalid()); 16];
    let groups = [
        GROUP_STAGE_0,
        GROUP_STAGE_1,
        GROUP_STAGE_2,
        GROUP_PAYLOAD,
        GROUP_DEBRIS,
    ];
    for (i, slot) in handles.iter_mut().enumerate() {
        let g = groups[i % groups.len()];
        *slot = world.insert(
            separable_rigid_body_builder(
                Pose::from_translation(Vector::new(i as f64 * 5.0, 100.0, 0.0)),
                Vector::ZERO,
                Vector::ZERO,
            ),
            compound_ball_collider(0.5, stage_mutual_groups(g), 0.5, 0.1),
        );
    }

    let mut pool = SeparationGuardPool::new();
    let (allocs, bytes) = measure_allocs(|| {
        //64 pares distintos llenan exactamente la capacidad fija de SeparationGuardPool
        let mut count = 0usize;
        'fill: for i in 0..handles.len() {
            for j in (i + 1)..handles.len() {
                assert!(pool.register_pair_default(&mut world, handles[i].0, handles[j].0));
                count += 1;
                if count == MAX_SEPARATION_PAIR_GUARDS {
                    break 'fill;
                }
            }
        }
        assert_eq!(pool.active_count(), MAX_SEPARATION_PAIR_GUARDS);

        //Un 65.º par excede capacidad fija: devuelve false sin pánico ni asignación
        assert!(!pool.register_pair_default(&mut world, handles[14].0, handles[15].0));

        //Avanza 19 ms sin expirar, luego 1 ms exacto para liberar los 64 pares no intersecantes
        for _ in 0..19 {
            assert_eq!(pool.step(0.001, &mut world), 0);
        }
        assert_eq!(pool.step(0.001, &mut world), MAX_SEPARATION_PAIR_GUARDS);
        assert!(pool.is_empty());

        //Reutiliza slots tras vaciar el pool usando register_body_separation
        let n = pool.register_body_separation(&mut world, handles[0].0, handles[1].0);
        assert_eq!(n, 1);
        assert_eq!(pool.active_count(), 1);
        assert_eq!(pool.step(SEPARATION_GUARD_DURATION_S, &mut world), 1);
        assert!(pool.is_empty());
    });

    assert_eq!(allocs, 0, "SeparationGuardPool asignó {allocs} veces ({bytes} B)");
    assert_eq!(bytes, 0);
}
