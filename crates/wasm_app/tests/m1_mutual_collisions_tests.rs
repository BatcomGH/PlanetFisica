//Batería de pruebas de la Fase M1 y V1: colisiones mutuas desde JSON, guarda híbrida PhysicsHooks y Zero-Alloc.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use rapier3d_f64::prelude::*;

use physics_core::blueprint::{BlueprintError, VehicleBlueprint};
use physics_core::mass::steiner::SubMass;
use physics_core::mass::MassPropertiesManager;
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use physics_core::physics::collisions::{
    audit_dynamic_vehicle_colliders, bodies_intersect, compound_ball_collider,
    separable_rigid_body_builder, stage_mutual_groups, validate_vehicle_collider,
    ColliderValidationError, SeparationGuardPool, GROUP_ALL_MASK, GROUP_DEBRIS, GROUP_PAYLOAD,
    GROUP_STAGE_0, GROUP_STAGE_1, GROUP_STAGE_2, MAX_SEPARATION_PAIR_GUARDS,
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

//DoD M1 + V1: separación lenta (v_sep = 0.5 m/s) con solapamiento de 4 cm sin explosión y recontacto real al despejarse
#[test]
fn m1_v1_slow_separation_with_4cm_overlap_has_no_explosion_and_real_recontact() {
    let mut sim = PhysicsSimulation::with_planet(presets::moon_vacuum(), 1001);
    sim.gravity_scale = 0.0;
    sim.set_base_dt_s(0.005);
    sim.set_min_substeps(1);

    let radius = 0.60;
    let mass_kg = 150.0;
    //Solapamiento inicial exacto de 4 cm: dist = 1.16 m < 2 * 0.60 = 1.20 m
    let half_dist = 0.58;
    //Velocidad relativa de separación v_sep = 0.5 m/s (-0.25 y +0.25)
    let half_v = 0.25;

    let (h_a, col_a) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(-half_dist, 400.0, 0.0)),
            Vector::new(-half_v, 0.0, 0.0),
            Vector::ZERO,
        ),
        compound_ball_collider(radius, stage_mutual_groups(GROUP_STAGE_0), 0.15, 0.80),
    );
    let (h_b, col_b) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(half_dist, 400.0, 0.0)),
            Vector::new(half_v, 0.0, 0.0),
            Vector::ZERO,
        ),
        compound_ball_collider(radius, stage_mutual_groups(GROUP_STAGE_1), 0.15, 0.80),
    );
    attach_spherical_mass(&mut sim.world, h_a, mass_kg, radius);
    attach_spherical_mass(&mut sim.world, h_b, mass_kg, radius);

    assert!(bodies_intersect(&sim.world, h_a, h_b));
    assert!(sim.register_separation_pair_guard(h_a, h_b, 0.020, 0.500));
    assert!(sim.world.colliders[col_a]
        .collision_groups()
        .test(sim.world.colliders[col_b].collision_groups()));

    //A t = 20 ms (4 ticks) todavía hay 3 cm de solapamiento: la guarda híbrida debe seguir activa
    for step_idx in 1..=15 {
        sim.step_base_tick(0.005);
        let vx_a = sim.world.bodies[h_a].linvel().x;
        let vx_b = sim.world.bodies[h_b].linvel().x;
        assert!(
            (vx_a + half_v).abs() < 1e-9 && (vx_b - half_v).abs() < 1e-9,
            "explosión o contacto prematuro en tick {step_idx} (t={:.3} s): vx_a={vx_a}, vx_b={vx_b}",
            step_idx as f64 * 0.005
        );
        assert!(
            sim.separation_guards.is_pair_guarded(h_a, h_b),
            "guarda liberada antes de despejar solapamiento en tick {step_idx}"
        );
    }

    //Entre t = 80 ms y 90 ms las esferas despejan los 4 cm y la guarda se libera antes de t_max (500 ms)
    let mut released_at_s = None;
    for step_idx in 16..=24 {
        sim.step_base_tick(0.005);
        let vx_a = sim.world.bodies[h_a].linvel().x;
        let vx_b = sim.world.bodies[h_b].linvel().x;
        assert!(
            (vx_a + half_v).abs() < 1e-9 && (vx_b - half_v).abs() < 1e-9,
            "pico de velocidad al liberar guarda en tick {step_idx}: vx_a={vx_a}, vx_b={vx_b}"
        );
        if !sim.separation_guards.is_pair_guarded(h_a, h_b) {
            released_at_s = Some(step_idx as f64 * 0.005);
            break;
        }
    }
    let rel_t = released_at_s.expect("la guarda híbrida debió liberarse al despejarse las piezas");
    assert!(
        (0.075..=0.110).contains(&rel_t),
        "liberación híbrida fuera del intervalo físico esperado (~0.085 s): t={rel_t:.3} s"
    );
    assert!(sim.separation_guards.is_empty());

    //Invierte trayectorias mediante impulso físico para forzar recontacto mutuo real
    let v_return = 4.0;
    let delta_j = mass_kg * (half_v + v_return);
    sim.world.bodies[h_a].apply_impulse(Vector::new(delta_j, 0.0, 0.0), true);
    sim.world.bodies[h_b].apply_impulse(Vector::new(-delta_j, 0.0, 0.0), true);

    let p_before =
        sim.world.bodies[h_a].linvel().x * mass_kg + sim.world.bodies[h_b].linvel().x * mass_kg;

    let mut bounced = false;
    let mut min_dist = f64::MAX;
    for _ in 0..80 {
        sim.step_base_tick(0.005);
        let dist =
            (sim.world.bodies[h_b].translation().x - sim.world.bodies[h_a].translation().x).abs();
        min_dist = min_dist.min(dist);
        if sim.world.bodies[h_a].linvel().x < -2.0 && sim.world.bodies[h_b].linvel().x > 2.0 {
            bounced = true;
            break;
        }
    }
    assert!(bounced, "no ocurrió rebote físico en el recontacto tras liberar la guarda");
    assert!(
        min_dist >= 2.0 * radius - 0.05,
        "penetración excesiva en recontacto: min_dist={min_dist:.4} m"
    );

    let p_after =
        sim.world.bodies[h_a].linvel().x * mass_kg + sim.world.bodies[h_b].linvel().x * mass_kg;
    assert!(
        (p_after - p_before).abs() < 1e-6,
        "conservación de momento violada en recontacto: before={p_before}, after={p_after}"
    );
}

//Verifica que la guarda por par `(A, B)` NO ciega colisiones con una tercera pieza `C` del mismo grupo que `B`
#[test]
fn m1_pair_guard_preserves_third_party_collision_in_same_group() {
    let mut sim = PhysicsSimulation::with_planet(presets::moon_vacuum(), 1002);
    sim.gravity_scale = 0.0;
    sim.set_base_dt_s(0.005);
    sim.set_min_substeps(1);

    let r = 0.50;
    let m = 100.0;
    //A y B solapados 4 cm separándose lentamente en +X
    let (h_a, _) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(0.0, 300.0, 0.0)),
            Vector::ZERO,
            Vector::ZERO,
        ),
        compound_ball_collider(r, stage_mutual_groups(GROUP_STAGE_0), 0.1, 0.9),
    );
    let (h_b, _) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(0.96, 300.0, 0.0)),
            Vector::new(0.5, 0.0, 0.0),
            Vector::ZERO,
        ),
        compound_ball_collider(r, stage_mutual_groups(GROUP_STAGE_1), 0.1, 0.9),
    );
    //C comparte GROUP_STAGE_1 con B, pero impacta a A desde -X durante la ventana de guarda (A, B)
    let (h_c, _) = sim.world.insert(
        separable_rigid_body_builder(
            Pose::from_translation(Vector::new(-1.15, 300.0, 0.0)),
            Vector::new(12.0, 0.0, 0.0),
            Vector::ZERO,
        ),
        compound_ball_collider(r, stage_mutual_groups(GROUP_STAGE_1), 0.1, 0.9),
    );
    attach_spherical_mass(&mut sim.world, h_a, m, r);
    attach_spherical_mass(&mut sim.world, h_b, m, r);
    attach_spherical_mass(&mut sim.world, h_c, m, r);

    assert!(sim.register_separation_pair_guard(h_a, h_b, 0.020, 0.500));

    let mut c_hit_a_while_ab_guarded = false;
    for _ in 0..8 {
        let was_guarded = sim.separation_guards.is_pair_guarded(h_a, h_b);
        sim.step_base_tick(0.005);
        //A recibe impulso de C mientras (A, B) sigue protegido y B mantiene su velocidad intacta
        let vx_a = sim.world.bodies[h_a].linvel().x;
        let vx_b = sim.world.bodies[h_b].linvel().x;
        let vx_c = sim.world.bodies[h_c].linvel().x;
        if was_guarded && vx_a > 5.0 && vx_c < 5.0 {
            assert!(
                (vx_b - 0.5).abs() < 1e-6,
                "B sufrió impulso indebido durante guarda (A, B): vx_b={vx_b}"
            );
            c_hit_a_while_ab_guarded = true;
            break;
        }
    }
    assert!(
        c_hit_a_while_ab_guarded,
        "la guarda (A, B) cegó la colisión legítima entre A y C del mismo grupo"
    );
}

//Verifica que todas las etapas de mars2020.json leen collision/separations sin InteractionGroups::none() ni densidad > 0
#[test]
fn m1_mars2020_blueprint_populates_mutual_collisions_and_survives_all_separations() {
    let bp = vehicles::mars2020_blueprint();
    assert!(
        bp.separations.len() >= 6,
        "mars2020.json debe declarar sus canales de separación en `separations`"
    );

    let expected_memberships = [
        GROUP_STAGE_0.bits(),
        GROUP_DEBRIS.bits(),
        GROUP_STAGE_2.bits(),
        GROUP_STAGE_1.bits(),
        GROUP_PAYLOAD.bits(),
    ];
    for (stage, &expected_mem) in bp.stages.iter().zip(expected_memberships.iter()) {
        let col_cfg = stage
            .collision
            .unwrap_or_else(|| panic!("etapa '{}' sin bloque `collision` en JSON", stage.id));
        assert_eq!(col_cfg.memberships, expected_mem);
        assert_eq!(col_cfg.filter, GROUP_ALL_MASK.bits());
        assert!(col_cfg.ccd_enabled);

        let built = stage
            .build_stage_collider()
            .expect("colisionador compuesto válido")
            .build();
        assert_eq!(built.density(), 0.0);
        assert_eq!(built.collision_groups().memberships.bits(), expected_mem);
        assert_eq!(built.collision_groups().filter.bits(), GROUP_ALL_MASK.bits());
        assert_eq!(validate_vehicle_collider(&built), Ok(()));
    }

    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 1003);
    sim.attach_terrain(TerrainDem::flat_regolith(800.0, 24));
    let p_idx = vehicles::spawn_mars2020_ballast_capsule(
        &mut sim,
        Vec3Local::new(0.0, 5_000.0, 0.0),
        Vec3Local::new(120.0, -80.0, 0.0),
        QuatBodyToLocal::identity(),
        true,
    );
    let primary_h = sim.aero_bodies[p_idx].handle;

    //Ejecuta la secuencia completa de separaciones con pasos intermedios verificando estabilidad
    assert_eq!(sim.eject_ballast_group_a(), 2);
    assert_eq!(sim.eject_ballast_group_b(), 6);
    assert!(sim.deploy_parachute().is_some());
    for _ in 0..10 {
        sim.step(1.0 / 60.0);
    }

    let hs_idx = sim.jettison_secondary_aero().expect("eyección de escudo");
    let hs_h = sim.aero_bodies[hs_idx].handle;
    assert!(sim.separation_guards.is_pair_guarded(primary_h, hs_h));
    for _ in 0..15 {
        sim.step(1.0 / 60.0);
    }

    let sc_h = sim.separate_powered_stage().expect("separación de etapa propulsada");
    assert!(sim.separation_guards.is_pair_guarded(primary_h, sc_h));
    for _ in 0..10 {
        sim.step(1.0 / 60.0);
    }
    assert!(sim.deploy_suspended_vehicle());
    let rover_h = sim.surface_vehicle.as_ref().unwrap().chassis_handle;
    assert!(sim.separation_guards.is_pair_guarded(sc_h, rover_h));
    for _ in 0..10 {
        sim.step(1.0 / 60.0);
    }

    //Audita todos los colisionadores dinámicos: compuesto, density == 0.0 y grupos nunca vacíos
    let audited = audit_dynamic_vehicle_colliders(&sim.world)
        .expect("ningún colisionador de vehículo puede tener grupos vacíos ni densidad > 0");
    assert!(audited >= 14);

    //Verifica que ningún cuerpo dinámico sufrió velocidades explosivas o no finitas
    for (_, body) in sim.world.bodies.iter() {
        if body.is_dynamic() && body.is_enabled() {
            let v = body.linvel();
            assert!(
                v.x.is_finite() && v.y.is_finite() && v.z.is_finite() && v.length() < 600.0,
                "velocidad anómala tras separaciones mutuas: {v:?}"
            );
        }
    }
}

//Verifica lectura de parámetros custom desde JSON sin recompilar y rechazo de grupos vacíos
#[test]
fn m1_custom_json_collision_and_separation_values_are_honored_and_validated() {
    let mut bp = vehicles::mars2020_blueprint().clone();
    bp.stages[0].collision = Some(physics_core::blueprint::StageCollisionBlueprint {
        memberships: GROUP_STAGE_0.bits(),
        filter: GROUP_STAGE_1.bits() | GROUP_PAYLOAD.bits(),
        ccd_enabled: false,
        restitution: Some(0.72),
        friction: Some(0.33),
    });
    bp.separations[0].guard_min_s = 0.035;
    bp.separations[0].guard_max_s = 0.250;

    let json = bp.to_json_pretty().expect("serialización");
    let parsed = VehicleBlueprint::from_json(&json).expect("deserialización válida");
    let st = parsed.primary_stage().unwrap();
    let col = st.build_stage_collider().unwrap().build();
    assert_eq!(col.collision_groups().memberships, GROUP_STAGE_0);
    assert_eq!(
        col.collision_groups().filter,
        GROUP_STAGE_1 | GROUP_PAYLOAD
    );
    assert!((col.restitution() - 0.72).abs() < 1e-12);
    assert!((col.friction() - 0.33).abs() < 1e-12);
    assert!(!st.ccd_enabled());
    assert_eq!(parsed.separation_guard_window(0, Some(1)), (0.035, 0.250));

    let mut sim = parsed.build_simulation(presets::moon_vacuum(), 1004).unwrap();
    let idx = parsed
        .spawn_primary_stage_with_submasses(
            &mut sim,
            Vec3Local::new(0.0, 100.0, 0.0),
            Vec3Local::zero(),
            QuatBodyToLocal::identity(),
            &[],
        )
        .unwrap();
    assert!(!sim.world.bodies[sim.aero_bodies[idx].handle].is_ccd_enabled());

    //Grupos vacíos en JSON deben ser rechazados explícitamente
    let mut invalid_bp = parsed;
    invalid_bp.stages[0].collision.as_mut().unwrap().filter = 0;
    let invalid_json = invalid_bp.to_json_pretty().unwrap();
    assert_eq!(
        VehicleBlueprint::from_json(&invalid_json).unwrap_err(),
        BlueprintError::InvalidCollider(ColliderValidationError::EmptyCollisionGroups)
    );
}

//Verifica 0 bytes en heap en registro, consulta de intersección compound-vs-compound y paso de SeparationGuardPool
#[test]
fn m1_hybrid_separation_guard_pool_and_intersection_checks_are_zero_alloc() {
    let mut world = PhysicsWorld::new();
    let mut bodies = [RigidBodyHandle::invalid(); 14];
    let mut cols = [ColliderSet::invalid_handle(); 14];

    for i in 0..bodies.len() {
        let compound = physics_core::physics::collisions::build_compound_vehicle_collider(
            vec![
                (Pose::IDENTITY, SharedShape::cuboid(0.4, 0.3, 0.4)),
                (
                    Pose::from_translation(Vector::new(0.0, 0.45, 0.0)),
                    SharedShape::ball(0.25),
                ),
            ],
            stage_mutual_groups(GROUP_STAGE_0),
            0.5,
            0.1,
        )
        .unwrap();
        let (bh, ch) = world.insert(
            separable_rigid_body_builder(
                Pose::from_translation(Vector::new((i as f64) * 0.65, 200.0, 0.0)),
                Vector::ZERO,
                Vector::ZERO,
            ),
            compound,
        );
        bodies[i] = bh;
        cols[i] = ch;
    }

    let mut pool = SeparationGuardPool::new();
    let (allocs, bytes) = measure_allocs(|| {
        let mut added = 0usize;
        'outer: for i in 0..bodies.len() {
            for j in (i + 1)..bodies.len() {
                assert!(pool.register_pair(&mut world, bodies[i], bodies[j], 0.020, 0.100));
                added += 1;
                if added == MAX_SEPARATION_PAIR_GUARDS {
                    break 'outer;
                }
            }
        }
        assert_eq!(pool.active_count(), MAX_SEPARATION_PAIR_GUARDS);
        assert!(!pool.register_pair(&mut world, bodies[12], bodies[13], 0.020, 0.100));

        //Consulta filter_contact_pair y prueba compound-vs-compound en step() con 0 B asignados
        let ctx = PairFilterContext {
            bodies: &world.bodies,
            colliders: &world.colliders,
            collider1: cols[0],
            collider2: cols[1],
            rigid_body1: Some(bodies[0]),
            rigid_body2: Some(bodies[1]),
        };
        assert!(pool.filter_contact_pair(&ctx).is_none());
        assert!(bodies_intersect(&world, bodies[0], bodies[1]));
        assert!(!bodies_intersect(&world, bodies[0], bodies[5]));

        //Al pasar t_min (0.020 s) se liberan solo los pares no intersecantes; los solapados siguen activos
        let released_at_min = pool.step(0.020, &mut world);
        assert!(released_at_min > 0 && released_at_min < MAX_SEPARATION_PAIR_GUARDS);
        assert!(pool.is_pair_guarded(bodies[0], bodies[1]));

        //Al alcanzar t_max (0.100 s) se liberan los pares restantes
        let released_at_max = pool.step(0.080, &mut world);
        assert_eq!(released_at_min + released_at_max, MAX_SEPARATION_PAIR_GUARDS);
        assert!(pool.is_empty());
    });

    assert_eq!(allocs, 0, "SeparationGuardPool asignó {allocs} veces ({bytes} B)");
    assert_eq!(bytes, 0);
}
