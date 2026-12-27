//Batería de pruebas de la Subfase G3b (Test G3): CONTACT_FORCE_EVENTS, JointPool [32] y rotura estructural Zero-Alloc.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use rapier3d_f64::prelude::*;

use physics_core::mass::steiner::SubMass;
use physics_core::mass::MassPropertiesManager;
use physics_core::math::frames::Vec3Body;
use physics_core::physics::collisions::{
    compound_ball_collider, separable_rigid_body_builder, vehicle_interaction_groups,
    SeparationGuardPool, GROUP_DEBRIS, GROUP_STAGE_0, GROUP_STAGE_1, GROUP_TERRAIN,
    SEPARATION_GUARD_DURATION_S,
};
use physics_core::physics::damage::{
    ContactForceCollector, ContactForceSample, JointPool, StructuralFailureQueue,
    MAX_BREAKABLE_JOINTS,
};
use physics_core::physics::PhysicsSimulation;
use physics_core::terrain::TerrainDem;
use wasm_app::presets;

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

//Test G3 (PLAN_SIMGEN §7): impacto de etapa contra terreno a 25 m/s rompe el joint, desprende la pieza y mantiene cero tunneling
#[test]
fn g3_stage_impact_at_25_mps_breaks_joint_detaches_piece_and_has_zero_tunneling() {
    let mut sim = PhysicsSimulation::with_planet(presets::mars_jezero(), 310);
    sim.atmosphere_density_scale = 0.0;
    sim.attach_terrain(TerrainDem::flat_regolith(400.0, 32));
    sim.set_base_dt_s(1.0 / 120.0);

    let core_r = 0.70;
    let pod_r = 0.45;
    let offset = Vector::new(1.30, 0.35, 0.0);
    let init_vel = Vector::new(4.0, -25.0, 0.0);
    let core_pos = Vector::new(0.0, 5.0, 0.0);

    let (core_h, core_col) = sim.world.insert(
        separable_rigid_body_builder(Pose::from_translation(core_pos), init_vel, Vector::ZERO),
        compound_ball_collider(
            core_r,
            vehicle_interaction_groups(GROUP_STAGE_0, GROUP_TERRAIN),
            0.55,
            0.25,
        ),
    );
    let (pod_h, pod_col) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(core_pos + offset),
            init_vel,
            Vector::ZERO,
        ),
        compound_ball_collider(
            pod_r,
            vehicle_interaction_groups(GROUP_STAGE_1, GROUP_TERRAIN),
            0.55,
            0.25,
        ),
    );
    attach_spherical_mass(&mut sim.world, core_h, 400.0, core_r);
    attach_spherical_mass(&mut sim.world, pod_h, 120.0, pod_r);

    let weld = FixedJointBuilder::new()
        .local_anchor1(offset)
        .local_anchor2(Vector::ZERO)
        .contacts_enabled(false);
    let max_force_n = 120_000.0;
    let slot = sim
        .insert_breakable_joint(core_h, pod_h, weld, max_force_n, false)
        .expect("slot de JointPool disponible");
    let j_handle = sim.joint_pool.get(slot).unwrap().joint_handle;

    //Precondiciones: eventos activos en ambos colisionadores y colisión mutua bloqueada mientras están unidos
    assert!(sim.world.colliders[core_col]
        .active_events()
        .contains(ActiveEvents::CONTACT_FORCE_EVENTS));
    assert!(sim.world.colliders[pod_col]
        .active_events()
        .contains(ActiveEvents::CONTACT_FORCE_EVENTS));
    assert!(!sim.world.colliders[core_col]
        .collision_groups()
        .test(sim.world.colliders[pod_col].collision_groups()));

    let nominal_dist = offset.length();
    let mut max_dist_deviation = 0.0_f64;

    for _ in 0..180 {
        sim.step_base_tick(1.0 / 120.0);

        let p_core = sim.world.bodies[core_h].translation();
        let p_pod = sim.world.bodies[pod_h].translation();
        assert!(
            p_core.y > -0.15 && p_pod.y > -0.15,
            "tunneling detectado tras impacto a 25 m/s: core_y={:.3}, pod_y={:.3}",
            p_core.y,
            p_pod.y
        );

        let cur_dist = (p_pod - p_core).length();
        max_dist_deviation = max_dist_deviation.max((cur_dist - nominal_dist).abs());
    }

    //Verifica rotura estructural real por CONTACT_FORCE_EVENTS
    let entry = sim.joint_pool.get(slot).expect("descriptor del joint");
    assert!(entry.broken, "el joint debió romperse al impactar a 25 m/s");
    assert_eq!(sim.joint_pool.active_count(), 0);
    assert_eq!(sim.joint_pool.broken_count(), 1);
    assert!(
        sim.world.impulse_joints.get(j_handle).is_none(),
        "el joint roto no fue removido de impulse_joint_set"
    );
    assert!(
        sim.world.colliders[core_col]
            .collision_groups()
            .test(sim.world.colliders[pod_col].collision_groups()),
        "los InteractionGroups no habilitaron colisión mutua tras la rotura"
    );

    let ev = sim
        .structural_failures
        .pop()
        .expect("debe emitirse StructuralFailureEvent al romperse el joint");
    assert_eq!(ev.joint_slot, slot as u16);
    assert_eq!(ev.joint_handle, j_handle);
    assert_eq!(ev.body_a, core_h);
    assert_eq!(ev.body_b, pod_h);
    assert!(
        ev.impact_force_n > max_force_n,
        "impact_force_n={} debe superar max_force_n={}",
        ev.impact_force_n,
        max_force_n
    );
    assert!(
        max_dist_deviation > 0.35,
        "la pieza no se desprendió físicamente del cuerpo principal (max_dev={max_dist_deviation:.3} m)"
    );
}

//Control negativo: un contacto suave por debajo de max_force_n preserva el joint intacto sin eventos falsos
#[test]
fn g3b_gentle_touchdown_below_max_force_keeps_joint_intact() {
    let mut sim = PhysicsSimulation::with_planet(presets::moon_vacuum(), 311);
    sim.attach_terrain(TerrainDem::flat_regolith(300.0, 24));
    sim.set_base_dt_s(1.0 / 120.0);

    let core_r = 0.60;
    let pod_r = 0.35;
    let offset = Vector::new(1.10, 0.25, 0.0);
    let core_pos = Vector::new(0.0, 0.85, 0.0);

    let (core_h, core_col) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(core_pos),
            Vector::new(0.0, -0.5, 0.0),
            Vector::ZERO,
        ),
        compound_ball_collider(
            core_r,
            vehicle_interaction_groups(GROUP_STAGE_0, GROUP_TERRAIN),
            0.6,
            0.05,
        ),
    );
    let (pod_h, pod_col) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(core_pos + offset),
            Vector::new(0.0, -0.5, 0.0),
            Vector::ZERO,
        ),
        compound_ball_collider(
            pod_r,
            vehicle_interaction_groups(GROUP_STAGE_1, GROUP_TERRAIN),
            0.6,
            0.05,
        ),
    );
    attach_spherical_mass(&mut sim.world, core_h, 200.0, core_r);
    attach_spherical_mass(&mut sim.world, pod_h, 50.0, pod_r);

    let weld = FixedJointBuilder::new()
        .local_anchor1(offset)
        .local_anchor2(Vector::ZERO)
        .contacts_enabled(false);
    let slot = sim
        .insert_breakable_joint(core_h, pod_h, weld, 800_000.0, false)
        .expect("slot disponible");
    let j_handle = sim.joint_pool.get(slot).unwrap().joint_handle;

    for _ in 0..120 {
        sim.step_base_tick(1.0 / 120.0);
    }

    assert!(!sim.joint_pool.get(slot).unwrap().broken);
    assert_eq!(sim.joint_pool.active_count(), 1);
    assert!(sim.world.impulse_joints.get(j_handle).is_some());
    assert!(sim.structural_failures.is_empty());
    assert!(!sim.world.colliders[core_col]
        .collision_groups()
        .test(sim.world.colliders[pod_col].collision_groups()));
}

//Verifica modo con guarda de 20 ms y promoción a GROUP_DEBRIS de sub-piezas sin grupos previos
#[test]
fn g3b_broken_joint_supports_separation_guard_and_promotes_unmasked_piece() {
    let mut sim = PhysicsSimulation::with_planet(presets::moon_vacuum(), 312);
    sim.gravity_scale = 0.0;
    sim.set_base_dt_s(0.005);
    sim.set_min_substeps(1);

    let (body_a, col_a) = sim.world.insert(
        separable_rigid_body_builder(Pose::IDENTITY, Vector::ZERO, Vector::ZERO),
        compound_ball_collider(
            0.5,
            vehicle_interaction_groups(GROUP_STAGE_0, GROUP_TERRAIN),
            0.5,
            0.1,
        ),
    );
    let (body_b, col_b) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(1.5, 0.0, 0.0)),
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
    let (body_arm, col_arm) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(-1.5, 0.0, 0.0)),
            Vector::ZERO,
            Vector::ZERO,
        ),
        compound_ball_collider(0.3, InteractionGroups::none(), 0.5, 0.1),
    );
    attach_spherical_mass(&mut sim.world, body_a, 100.0, 0.5);
    attach_spherical_mass(&mut sim.world, body_b, 50.0, 0.4);
    attach_spherical_mass(&mut sim.world, body_arm, 30.0, 0.3);

    let joint_guarded = FixedJointBuilder::new()
        .local_anchor1(Vector::new(1.5, 0.0, 0.0))
        .local_anchor2(Vector::ZERO);
    let slot_guarded = sim
        .insert_breakable_joint(body_a, body_b, joint_guarded, 10_000.0, true)
        .expect("slot guarded");

    let joint_arm = FixedJointBuilder::new()
        .local_anchor1(Vector::new(-1.5, 0.0, 0.0))
        .local_anchor2(Vector::ZERO);
    let slot_arm = sim
        .insert_breakable_joint(body_a, body_arm, joint_arm, 10_000.0, false)
        .expect("slot arm");

    let overload = ContactForceSample {
        collider1: col_a,
        collider2: ColliderSet::invalid_handle(),
        body1: body_a,
        body2: RigidBodyHandle::invalid(),
        total_force_magnitude_n: 25_000.0,
        dt_s: 0.005,
    };
    let broken = sim.joint_pool.process_samples(
        &[overload],
        &mut sim.world,
        &mut sim.separation_guards,
        &mut sim.structural_failures,
        0.5,
    );
    assert_eq!(broken, 2);
    assert!(sim.joint_pool.get(slot_guarded).unwrap().broken);
    assert!(sim.joint_pool.get(slot_arm).unwrap().broken);

    //La pieza sin grupos previos fue promovida a GROUP_DEBRIS con colisión mutua y contra terreno
    let g_arm = sim.world.colliders[col_arm].collision_groups();
    assert_eq!(g_arm.memberships, GROUP_DEBRIS);
    assert!(g_arm.filter.contains(GROUP_TERRAIN));
    assert!(g_arm.test(sim.world.colliders[col_a].collision_groups()));

    //El par con guarda híbrida mantiene el contacto bloqueado por hook hasta cumplir 20 ms
    assert_eq!(sim.separation_guards.active_count(), 1);
    assert!(sim.separation_guards.is_pair_guarded(body_a, body_b));
    assert!(sim.world.colliders[col_a]
        .collision_groups()
        .test(sim.world.colliders[col_b].collision_groups()));
    let expired_early = sim.separation_guards.step(0.015, &mut sim.world);
    assert_eq!(expired_early, 0);
    assert!(sim.separation_guards.is_pair_guarded(body_a, body_b));
    let expired_done = sim
        .separation_guards
        .step(SEPARATION_GUARD_DURATION_S - 0.015, &mut sim.world);
    assert_eq!(expired_done, 1);
    assert!(!sim.separation_guards.is_pair_guarded(body_a, body_b));
    assert!(sim.world.colliders[col_a]
        .collision_groups()
        .test(sim.world.colliders[col_b].collision_groups()));
}

//Verifica Zero-Alloc absoluto al drenar eventos de contacto y romper joints, y límite fijo de 32 slots
#[test]
fn g3b_event_draining_and_joint_breakage_are_zero_alloc_with_32_slot_pool() {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    world.integration_parameters.dt = 1.0 / 120.0;

    let mut bodies = [RigidBodyHandle::invalid(); MAX_BREAKABLE_JOINTS + 2];
    let mut cols = [ColliderSet::invalid_handle(); MAX_BREAKABLE_JOINTS + 2];
    for i in 0..(MAX_BREAKABLE_JOINTS + 2) {
        let g = if i % 2 == 0 {
            GROUP_STAGE_0
        } else {
            GROUP_STAGE_1
        };
        let (bh, ch) = world.insert(
            separable_rigid_body_builder(
                Pose::from_translation(Vector::new(i as f64 * 3.0, 50.0, 0.0)),
                Vector::ZERO,
                Vector::ZERO,
            ),
            compound_ball_collider(
                0.4,
                vehicle_interaction_groups(g, GROUP_TERRAIN),
                0.5,
                0.1,
            ),
        );
        attach_spherical_mass(&mut world, bh, 50.0, 0.4);
        bodies[i] = bh;
        cols[i] = ch;
    }

    let mut pool = JointPool::new();
    for i in 0..MAX_BREAKABLE_JOINTS {
        let j = FixedJointBuilder::new()
            .local_anchor1(Vector::new(1.5, 0.0, 0.0))
            .local_anchor2(Vector::new(-1.5, 0.0, 0.0));
        assert!(pool
            .insert_joint(&mut world, bodies[i], bodies[i + 1], j, 10_000.0, false)
            .is_some());
    }
    assert_eq!(pool.occupied_count(), MAX_BREAKABLE_JOINTS);
    //El 33.º joint excede la capacidad fija de 32 sin pánico
    let extra = FixedJointBuilder::new();
    assert!(pool
        .insert_joint(
            &mut world,
            bodies[0],
            bodies[MAX_BREAKABLE_JOINTS + 1],
            extra,
            10_000.0,
            false
        )
        .is_none());

    let collector = ContactForceCollector::new();
    let mut guards = SeparationGuardPool::new();
    let mut failures = StructuralFailureQueue::new();

    //Muestras por debajo del umbral para medir escaneo Zero-Alloc sobre los 32 joints activos
    let mut sub_samples = [ContactForceSample::empty(); 8];
    for (k, s) in sub_samples.iter_mut().enumerate() {
        *s = ContactForceSample {
            collider1: cols[k],
            collider2: cols[k + 1],
            body1: bodies[k],
            body2: bodies[k + 1],
            total_force_magnitude_n: 5_000.0,
            dt_s: 1.0 / 120.0,
        };
    }

    //1. Verifica 0 bytes en heap en drenado + escaneo de 32 joints en estado estacionario
    let mut scratch = [ContactForceSample::empty(); 16];
    let (scan_allocs, scan_bytes) = measure_allocs(|| {
        for _ in 0..60 {
            collector.clear();
            let _ = collector.drain_into(&mut scratch);
            let broken =
                pool.process_samples(&sub_samples, &mut world, &mut guards, &mut failures, 1.0);
            assert_eq!(broken, 0);
        }
    });
    assert_eq!(
        scan_allocs, 0,
        "el escaneo de 32 joints asignó {scan_allocs} veces ({scan_bytes} B)"
    );
    assert_eq!(scan_bytes, 0);

    //Calentamiento previo de buffers internos de Rapier (island_events y modified_colliders) sin llamar step() que vacía island_events con mem::take
    let warmup_overload = ContactForceSample {
        collider1: cols[0],
        collider2: cols[1],
        body1: bodies[0],
        body2: bodies[1],
        total_force_magnitude_n: 50_000.0,
        dt_s: 1.0 / 120.0,
    };
    assert!(pool.process_samples(&[warmup_overload], &mut world, &mut guards, &mut failures, 1.5) >= 1);

    //2. Verifica 0 bytes en heap en rotura real en JointPool (remove + InteractionGroups + StructuralFailureEvent)
    let steady_overload = ContactForceSample {
        collider1: cols[4],
        collider2: cols[5],
        body1: bodies[4],
        body2: bodies[5],
        total_force_magnitude_n: 50_000.0,
        dt_s: 1.0 / 120.0,
    };
    let (break_allocs, break_bytes) = measure_allocs(|| {
        let broken = pool.process_samples(
            &[steady_overload],
            &mut world,
            &mut guards,
            &mut failures,
            2.0,
        );
        assert!(broken >= 1);
    });
    assert_eq!(
        break_allocs, 0,
        "la rotura en JointPool asignó {break_allocs} veces ({break_bytes} B)"
    );
    assert_eq!(break_bytes, 0);

    //Liberación y reutilización limpia de un slot del pool
    assert!(pool.release_slot(0));
    assert_eq!(pool.occupied_count(), MAX_BREAKABLE_JOINTS - 1);
    assert!(pool
        .insert_joint(
            &mut world,
            bodies[0],
            bodies[MAX_BREAKABLE_JOINTS + 1],
            FixedJointBuilder::new(),
            15_000.0,
            false
        )
        .is_some());
    assert_eq!(pool.occupied_count(), MAX_BREAKABLE_JOINTS);
}
