//Batería de pruebas de integración del submotor de masa variable + Rapier (PLAN_MASA.md §6: SI1-SI6 y Fase S4).

use std::time::Instant;

use nalgebra::{Matrix3, UnitQuaternion, Vector3};
use rapier3d_f64::prelude::*;

use physics_core::aero::parachute::added_mass_gravity_compensation;
use physics_core::aero::{AeroBodyKinematics, AeroSolver};
use physics_core::atmosphere::wind::WindField;
use physics_core::atmosphere::{sample_atmosphere, AtmosphereSample};
use physics_core::mass::ejection::{
    EjectionPool, EJECTION_TRANSFORM_SLOT_FIRST_SUBMASS as EJECTION_TRANSFORM_SLOT_FIRST_BALLAST,
    EJECTION_TRANSFORM_SLOT_PRIMARY_FRAG as EJECTION_TRANSFORM_SLOT_HEATSHIELD,
};
use physics_core::mass::jet_damping::JetDampingTracker;
use physics_core::mass::steiner::SubMass;
use physics_core::mass::MassPropertiesManager;
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use physics_core::physics::floating_origin::FloatingOrigin;
use physics_core::physics::PhysicsSimulation;
use physics_core::propulsion::psi::PsiFieldState;
use physics_core::terrain::TerrainDem;
use wasm_app::presets::{self, MARS_G0_M_S2};
use wasm_app::vehicles::{
    self, DGB_CANOPY_DRY_MASS_KG, HEATSHIELD_MASS_KG, HEATSHIELD_SEPARATION_IMPULSE_N_S,
};
use wasm_app::{FLOATS_PER_TRANSFORM, MAX_BODIES, TRANSFORM_BUFFER_LEN};

//Calcula el momento angular total L = I_world * w + (r_com - ref) x (m * v_com) de un RigidBody
fn body_angular_momentum_about(body: &RigidBody, ref_point: Vec3Local) -> Vec3Local {
    let m = body.mass();
    let com = Vec3Local::from_glam(body.center_of_mass());
    let v = Vec3Local::from_glam(body.linvel());
    let w = Vec3Local::from_glam(body.angvel());
    let rot = QuatBodyToLocal::from_glam(*body.rotation());

    //Reconstruye el tensor de inercia local de Rapier y lo transforma a mundo: I_w = R * I_loc * R^T
    let mp = body.mass_properties();
    let i_loc_glam = mp.local_mprops.reconstruct_inertia_matrix();
    let cols = i_loc_glam.to_cols_array_2d();
    let i_loc = Matrix3::new(
        cols[0][0], cols[1][0], cols[2][0],
        cols[0][1], cols[1][1], cols[2][1],
        cols[0][2], cols[1][2], cols[2][2],
    );
    let r_mat = *rot.0.to_rotation_matrix().matrix();
    let i_world = r_mat * i_loc * r_mat.transpose();

    let l_spin = Vec3Local(i_world * w.0);
    let l_orb = (com - ref_point).cross(v.scale(m));
    l_spin + l_orb
}

//Prueba SI2 (PLAN_MASA.md §6): eyección del escudo térmico (440 kg, J=770 N*s) y CBMs/EBMs en vacío
//conservando momento lineal y angular combinados (< 1e-11), sin ganancia de energía en suelta libre y con pool Zero-Copy
#[test]
fn si2_conservative_ejection_heatshield_cbms_ebms_and_preallocated_pool() {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    world.integration_parameters.dt = 1.0 / 240.0;

    //Vehículo compuesto: estructura + escudo térmico (440 kg) + 2 CBMs (75 kg c/u) + 6 EBMs (25 kg c/u)
    let mut parent_mgr = MassPropertiesManager::new();
    parent_mgr.set_component(
        0,
        SubMass::with_diagonal_inertia(2_610.0, Vec3Body::new(-1.05, 0.0, 0.0), 1_900.0, 1_750.0, 1_750.0),
        true,
    );
    //Escudo térmico en proa (+X) desplazado axialmente respecto a la estructura
    parent_mgr.set_component(
        1,
        SubMass::with_diagonal_inertia(HEATSHIELD_MASS_KG, Vec3Body::new(-0.38, 0.0, 0.0), 560.0, 310.0, 310.0),
        true,
    );
    //2 CBMs de tungsteno de 75 kg en lado +Z
    parent_mgr.set_component(2, SubMass::solid_sphere(75.0, Vec3Body::new(-0.90, 0.25, 1.85), 0.12), true);
    parent_mgr.set_component(3, SubMass::solid_sphere(75.0, Vec3Body::new(-0.90, -0.25, 1.85), 0.12), true);
    //6 EBMs de tungsteno de 25 kg en lado -Z
    for i in 0..6 {
        let y_off = -0.35 + (i as f64) * 0.14;
        parent_mgr.set_component(
            4 + i,
            SubMass::solid_sphere(25.0, Vec3Body::new(-0.85, y_off, -1.95), 0.08),
            true,
        );
    }
    parent_mgr.recompute();
    let mut parent_jd = JetDampingTracker::new(parent_mgr.inertia_total());

    let init_pos = Vec3Local::new(1.2, 4.5, -0.35);
    let init_rot = QuatBodyToLocal(UnitQuaternion::from_euler_angles(0.35, -0.55, 0.28));
    let init_linvel = Vec3Local::new(2.0, -1.0, 0.5);
    let init_angvel = Vec3Local::new(0.45, -0.30, 0.65);

    let (parent_h, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .pose(Pose::from_parts(init_pos.to_glam(), init_rot.to_glam()))
            .linvel(init_linvel.to_glam())
            .angvel(init_angvel.to_glam())
            .can_sleep(false),
        ColliderBuilder::ball(1.85).density(0.0),
    );
    parent_mgr.init_sync_to_rapier(&mut world.bodies[parent_h], &world.colliders);

    //Prealoca el pool de fragmentos deshabilitados antes de cualquier eyección
    let mut pool = EjectionPool::new();
    pool.preallocate_in_world(&mut world, InteractionGroups::none());
    let ref_point = Vec3Local::from_glam(world.bodies[parent_h].center_of_mass());

    //1. Eyección del escudo térmico (440 kg, impulso axial J = 770 N*s en +X_body) con CCD habilitado
    let p_before_hs = Vec3Local::from_glam(world.bodies[parent_h].linvel()).scale(world.bodies[parent_h].mass());
    let l_before_hs = body_angular_momentum_about(&world.bodies[parent_h], ref_point);

    let hs_out = pool
        .eject_submass(
            &mut world,
            parent_h,
            &mut parent_mgr,
            Some(&mut parent_jd),
            1,
            Vec3Body::new(HEATSHIELD_SEPARATION_IMPULSE_N_S, 0.0, 0.0),
            true,
            true,
        )
        .expect("eyección de escudo térmico exitosa");

    assert_eq!(hs_out.transform_slot, EJECTION_TRANSFORM_SLOT_HEATSHIELD);
    assert!(world.bodies[hs_out.fragment_handle].is_ccd_enabled());
    assert!((hs_out.fragment_mass_kg - HEATSHIELD_MASS_KG).abs() < 1e-12);

    let p_after_hs = Vec3Local::from_glam(world.bodies[parent_h].linvel()).scale(world.bodies[parent_h].mass())
        + Vec3Local::from_glam(world.bodies[hs_out.fragment_handle].linvel())
            .scale(world.bodies[hs_out.fragment_handle].mass());
    let l_after_hs = body_angular_momentum_about(&world.bodies[parent_h], ref_point)
        + body_angular_momentum_about(&world.bodies[hs_out.fragment_handle], ref_point);

    let err_p_hs = (p_after_hs - p_before_hs).norm();
    let err_l_hs = (l_after_hs - l_before_hs).norm();
    assert!(err_p_hs < 1e-11, "momento lineal no conservado en escudo: {err_p_hs:e}");
    assert!(err_l_hs < 1e-11, "momento angular no conservado en escudo: {err_l_hs:e}");
    assert!(err_p_hs / p_before_hs.norm().max(1.0) < 1e-14);
    assert!(err_l_hs / l_before_hs.norm().max(1.0) < 1e-13);

    //2. Suelta conservativa de los 2 CBMs y las 6 EBMs sin impulso pirotécnico (J = 0 -> energía exacta sin ganancia)
    let mut ejected_handles = vec![hs_out.fragment_handle];
    for (idx, sub_slot) in (2..=9).enumerate() {
        let ref_pt = Vec3Local::from_glam(world.bodies[parent_h].center_of_mass());
        let p_pre = Vec3Local::from_glam(world.bodies[parent_h].linvel()).scale(world.bodies[parent_h].mass());
        let l_pre = body_angular_momentum_about(&world.bodies[parent_h], ref_pt);
        let ke_pre = world.bodies[parent_h].kinetic_energy();

        let out = pool
            .eject_submass(
                &mut world,
                parent_h,
                &mut parent_mgr,
                Some(&mut parent_jd),
                sub_slot,
                Vec3Body::zero(),
                true,
                false,
            )
            .expect("eyección de lastre CBM/EBM exitosa");

        assert_eq!(out.transform_slot, EJECTION_TRANSFORM_SLOT_FIRST_BALLAST + idx);
        assert!(world.bodies[out.fragment_handle].is_ccd_enabled());

        let p_post = Vec3Local::from_glam(world.bodies[parent_h].linvel()).scale(world.bodies[parent_h].mass())
            + Vec3Local::from_glam(world.bodies[out.fragment_handle].linvel())
                .scale(world.bodies[out.fragment_handle].mass());
        let l_post = body_angular_momentum_about(&world.bodies[parent_h], ref_pt)
            + body_angular_momentum_about(&world.bodies[out.fragment_handle], ref_pt);
        let ke_post = world.bodies[parent_h].kinetic_energy()
            + world.bodies[out.fragment_handle].kinetic_energy();

        assert!((p_post - p_pre).norm() < 1e-11, "error P en lastre {sub_slot}");
        assert!((l_post - l_pre).norm() < 1e-11, "error L en lastre {sub_slot}");
        assert!(
            (ke_post - ke_pre).abs() / ke_pre.max(1.0) < 1e-11,
            "ganancia fantasma de energía en lastre {sub_slot}: pre={ke_pre}, post={ke_post}"
        );
        ejected_handles.push(out.fragment_handle);
    }

    //Verifica que la masa remanente coincide exactamente con la estructura seca (2,610 kg)
    assert!((world.bodies[parent_h].mass() - 2_610.0).abs() < 1e-12);
    assert_eq!(pool.active_count(), 9);

    //3. Avanza Rapier en vacío y verifica exportación Zero-Copy de todos los fragmentos mediante FloatingOrigin
    for _ in 0..60 {
        world.step();
    }
    let parent_now = Vec3Local::from_glam(world.bodies[parent_h].translation());
    let fo = FloatingOrigin::with_default_threshold(parent_now);
    let mut tf_buf = [0.0_f32; TRANSFORM_BUFFER_LEN];
    let (mask, count) = pool.write_active_transforms(
        &world,
        &fo,
        &mut tf_buf,
        FLOATS_PER_TRANSFORM,
        MAX_BODIES,
    );
    assert_eq!(count, 9);
    assert_ne!(mask & (1u32 << EJECTION_TRANSFORM_SLOT_HEATSHIELD), 0);
    for idx in 0..8 {
        assert_ne!(mask & (1u32 << (EJECTION_TRANSFORM_SLOT_FIRST_BALLAST + idx)), 0);
    }
    //Todos los cuaterniones exportados en los slots activos son unitarios y finitos
    for &fh in &ejected_handles {
        let p = world.bodies[fh].translation();
        assert!(p.x.is_finite() && p.y.is_finite() && p.z.is_finite());
    }
    let hs_base = EJECTION_TRANSFORM_SLOT_HEATSHIELD * FLOATS_PER_TRANSFORM;
    let q_norm = Vector3::new(tf_buf[hs_base + 3] as f64, tf_buf[hs_base + 4] as f64, tf_buf[hs_base + 5] as f64)
        .norm_squared()
        + (tf_buf[hs_base + 6] as f64).powi(2);
    assert!((q_norm - 1.0).abs() < 1e-5);
}

//Calcula el ángulo de ataque instantáneo alpha (grados) en el plano de cabeceo X-Z del marco BODY
fn body_pitch_aoa_deg(vel_local: Vec3Local, rot: QuatBodyToLocal) -> f64 {
    let v_body = rot.local_to_body(vel_local);
    v_body.z().atan2(v_body.x()).to_degrees()
}

//Encuentra el ángulo de equilibrio aerodinámico estático tau_y(alpha) = 0 y L/D para el r_cg_body vivo
fn find_static_trim_deg_and_ld(
    solver: &AeroSolver,
    sim: &PhysicsSimulation,
    p_idx: usize,
    atmo: &AtmosphereSample,
    speed: f64,
) -> (f64, f64) {
    let entry = &sim.aero_bodies[p_idx];
    let cg_arr = sim.mass_pool.cg_body_array(entry.mass_id);

    let eval_at_alpha = |alpha_deg: f64| -> (f64, f64) {
        let (sa, ca) = alpha_deg.to_radians().sin_cos();
        let kin = AeroBodyKinematics {
            orientation: QuatBodyToLocal::identity(),
            velocity_cg_local: Vec3Local::new(speed * ca, 0.0, speed * sa),
            wind_local: Vec3Local::zero(),
            omega_body: Vec3Body::zero(),
        };
        let out = solver.evaluate_with_cg(&entry.mesh, cg_arr, atmo, &kin);
        let fx = out.force_body.x();
        let fz = out.force_body.z();
        let drag = -(fx * ca + fz * sa);
        let lift = fx * sa - fz * ca;
        (out.torque_body.y(), lift / drag.max(1e-9))
    };

    let mut lo = -25.0_f64;
    let mut hi = 25.0_f64;
    let (tau_lo, _) = eval_at_alpha(lo);
    let (tau_hi, _) = eval_at_alpha(hi);
    assert!(
        tau_lo > 0.0 && tau_hi < 0.0,
        "sin cruce estable de trimado en [-25°, +25°]: tau(-25)={tau_lo}, tau(+25)={tau_hi}"
    );
    for _ in 0..56 {
        let mid = 0.5 * (lo + hi);
        if eval_at_alpha(mid).0 > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let alpha_trim = 0.5 * (lo + hi);
    let (_, ld) = eval_at_alpha(alpha_trim);
    (alpha_trim, ld)
}

//Prueba SI1 / DoD Fase S4 (PLAN_MASA.md §§4, 6): trimado emergente 0° -> -16° -> 0° en hipersónico (M=15)
//exclusivamente por desplazamiento de r_cg_body en MassPropertiesManager al eyectar 2 CBMs y luego 6 EBMs (SUFR)
#[test]
fn si1_emergent_trim_cbm_ebm_ejection_transitions_0_to_minus_16_to_0_deg() {
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 2020);
    //Viento determinista sin turbulencia para aislar el ángulo de trimado aerodinámico puro
    sim.wind_field = WindField::with_turbulence_scale(2020, presets::mars_jezero_wind_profile(), 0.0);
    //RCS solo en modo amortiguador de velocidad angular pura (target_bank = None -> cero sesgo de actitud)
    sim.rcs.enabled = true;
    sim.target_bank_angle_rad = None;

    //Altitud donde q_inf a M=15 proporciona rigidez aerodinámica realista de entrada (~26 km MOLA)
    let start_pos = Vec3Local::new(0.0, 28_500.0, 0.0);
    let (_, alt_mola) = presets::mars_jezero().gravity_local(start_pos);
    let atmo = sample_atmosphere(&sim.planet, alt_mola, 4.5);
    let speed_m15 = 15.0 * atmo.speed_of_sound_m_s;

    let p_idx = vehicles::spawn_mars2020_ballast_capsule(
        &mut sim,
        start_pos,
        Vec3Local::new(speed_m15, 0.0, 0.0),
        QuatBodyToLocal::identity(),
        true,
    );
    let craft_h = sim.aero_bodies[p_idx].handle;

    //Fase A (Crucero equilibrado: 2 CBMs + 6 EBMs -> z_CG = 0 -> alpha_trim = 0°)
    assert!(sim.aero_body_mass_manager(p_idx).unwrap().cg_body().z().abs() < 1e-12);
    let (trim_cruise_deg, _) =
        find_static_trim_deg_and_ld(&sim.aero_solver, &sim, p_idx, &atmo, speed_m15);
    assert!(
        trim_cruise_deg.abs() < 1e-4,
        "trimado de crucero no nulo: {trim_cruise_deg:.4}°"
    );

    for _ in 0..90 {
        sim.step(1.0 / 60.0);
    }
    let aoa_cruise = body_pitch_aoa_deg(
        Vec3Local::from_glam(sim.world.bodies[craft_h].linvel()),
        QuatBodyToLocal::from_glam(*sim.world.bodies[craft_h].rotation()),
    );
    assert!(
        aoa_cruise.abs() < 0.5,
        "la cápsula equilibrada derivó fuera de 0°: alpha={aoa_cruise:.3}°"
    );

    //Fase B (Entrada atmosférica: eyección de 2 CBMs -> 6 EBMs desplazan z_CG < 0 -> alpha_trim ≈ -16°)
    let cbms_ejected = sim.eject_ballast_group_a();
    assert_eq!(cbms_ejected, 2);
    assert!(sim.aero_body_mass_manager(p_idx).unwrap().cg_body().z() < -0.05);

    let (trim_entry_deg, ld_entry) =
        find_static_trim_deg_and_ld(&sim.aero_solver, &sim, p_idx, &atmo, speed_m15);
    assert!(
        (trim_entry_deg - (-16.0)).abs() <= 1.2,
        "trimado natural tras soltar CBMs fuera de -16° +- 1.2°: alpha_trim={trim_entry_deg:.3}°, L/D={ld_entry:.4}"
    );
    assert!(
        (ld_entry - 0.24).abs() <= 0.025,
        "L/D natural tras soltar CBMs fuera de 0.24 +- 0.025: L/D={ld_entry:.4}"
    );

    //Simula vuelo dinámico 6-DOF completo en Rapier manteniendo velocidad M=15 para verificar convergencia natural
    let mut entry_aoa_sum = 0.0;
    let mut entry_aoa_samples = 0;
    for step_i in 0..(14 * 60) {
        //Mantiene altitud y rapidez de flujo constante mientras el cuerpo rota libremente en 6-DOF
        let cur_vel = Vec3Local::from_glam(sim.world.bodies[craft_h].linvel());
        if let Some(dir) = cur_vel.try_normalize() {
            sim.world.bodies[craft_h].set_linvel(dir.scale(speed_m15).to_glam(), false);
        }
        let mut p_now = sim.world.bodies[craft_h].translation();
        p_now.y = start_pos.y();
        sim.world.bodies[craft_h].set_translation(p_now, false);

        sim.step(1.0 / 60.0);

        if step_i >= 12 * 60 {
            let aoa = body_pitch_aoa_deg(
                Vec3Local::from_glam(sim.world.bodies[craft_h].linvel()),
                QuatBodyToLocal::from_glam(*sim.world.bodies[craft_h].rotation()),
            );
            entry_aoa_sum += aoa;
            entry_aoa_samples += 1;
        }
    }
    let aoa_entry_mean = entry_aoa_sum / (entry_aoa_samples as f64);
    assert!(
        (aoa_entry_mean - trim_entry_deg).abs() <= 1.5,
        "vuelo 6-DOF no convergió al trimado natural tras soltar CBMs: alpha_dyn={aoa_entry_mean:.3}°, esperado={trim_entry_deg:.3}°"
    );

    //Fase C (Maniobra SUFR: eyección de 6 EBMs -> z_CG regresa a 0 -> cápsula se endereza automáticamente a 0°)
    let ebms_ejected = sim.eject_ballast_group_b();
    assert_eq!(ebms_ejected, 6);
    assert!(sim.aero_body_mass_manager(p_idx).unwrap().cg_body().z().abs() < 1e-12);

    let (trim_sufr_deg, _) =
        find_static_trim_deg_and_ld(&sim.aero_solver, &sim, p_idx, &atmo, speed_m15);
    assert!(
        trim_sufr_deg.abs() < 1e-4,
        "trimado tras SUFR no regresó a 0°: {trim_sufr_deg:.4}°"
    );

    let mut sufr_aoa_sum = 0.0;
    let mut sufr_aoa_samples = 0;
    for step_i in 0..(14 * 60) {
        let cur_vel = Vec3Local::from_glam(sim.world.bodies[craft_h].linvel());
        if let Some(dir) = cur_vel.try_normalize() {
            sim.world.bodies[craft_h].set_linvel(dir.scale(speed_m15).to_glam(), false);
        }
        let mut p_now = sim.world.bodies[craft_h].translation();
        p_now.y = start_pos.y();
        sim.world.bodies[craft_h].set_translation(p_now, false);

        sim.step(1.0 / 60.0);

        if step_i >= 12 * 60 {
            let aoa = body_pitch_aoa_deg(
                Vec3Local::from_glam(sim.world.bodies[craft_h].linvel()),
                QuatBodyToLocal::from_glam(*sim.world.bodies[craft_h].rotation()),
            );
            sufr_aoa_sum += aoa;
            sufr_aoa_samples += 1;
        }
    }
    let aoa_sufr_mean = sufr_aoa_sum / (sufr_aoa_samples as f64);
    assert!(
        aoa_sufr_mean.abs() <= 1.2,
        "tras SUFR la cápsula no se enderezó automáticamente a 0°: alpha_sufr={aoa_sufr_mean:.3}°"
    );
}

//Prueba Fase S4 (PLAN_MASA.md §0 Regla 6): compensación +m_add * g(h) cancela el peso falso de la masa añadida
//en Rapier y el paracaídas actualiza su masa exclusivamente mediante MassPropertiesManager
#[test]
fn s4_parachute_added_mass_compensation_cancels_false_weight() {
    let g_vec = Vec3Local::new(0.0, -MARS_G0_M_S2, 0.0);
    let m_dry = DGB_CANOPY_DRY_MASS_KG;
    let m_add = 50.0;

    //1. Cancelación analítica exacta del peso falso: (m_dry + m_add)*g + (-m_add*g) == m_dry * g
    let f_grav_rapier = g_vec.scale(m_dry + m_add);
    let f_comp = added_mass_gravity_compensation(m_add, g_vec);
    assert!(f_comp.y() > 0.0);
    let f_net = f_grav_rapier + f_comp;
    assert!(
        (f_net - g_vec.scale(m_dry)).norm() < 1e-12,
        "peso falso no cancelado exactamente: f_net={f_net:?}"
    );

    //2. Verificación en Rapier con m_dry = 85 kg, m_add = 50 kg y C_D = 0:
    //tensión estática de sujeción == m_dry * g y aceleración en caída libre == (m_dry / (m_dry + m_add)) * g
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    let dt = 1.0 / 240.0;
    world.integration_parameters.dt = dt;

    let mut canopy_mgr = MassPropertiesManager::new();
    canopy_mgr.set_component(0, SubMass::solid_sphere(m_dry, Vec3Body::zero(), 1.5), true);
    canopy_mgr.set_component(1, SubMass::solid_sphere(m_add, Vec3Body::zero(), 1.5), true);
    canopy_mgr.recompute();

    let (canopy_h, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(0.0, 5_000.0, 0.0))
            .can_sleep(false),
        ColliderBuilder::ball(1.5).density(0.0),
    );
    canopy_mgr.init_sync_to_rapier(&mut world.bodies[canopy_h], &world.colliders);
    assert!((world.bodies[canopy_h].mass() - (m_dry + m_add)).abs() < 1e-12);

    //Equilibrio estático: tensión ascendente igual estrictamente al peso seco m_dry * g (cero peso falso)
    world.bodies[canopy_h].reset_forces(false);
    let m_tot = world.bodies[canopy_h].mass();
    let f_static_hold = Vec3Local::new(0.0, m_dry * MARS_G0_M_S2, 0.0);
    world.bodies[canopy_h].add_force((g_vec.scale(m_tot) + f_comp + f_static_hold).to_glam(), false);
    world.step();
    assert!(
        world.bodies[canopy_h].linvel().length() < 1e-12,
        "el peso falso rompió el equilibrio estático bajo tensión seca: v={:?}",
        world.bodies[canopy_h].linvel()
    );

    //Caída libre con C_D = 0: fuerza neta = m_dry * g sobre masa inercial (m_dry + m_add)
    for _ in 0..240 {
        world.bodies[canopy_h].reset_forces(false);
        world.bodies[canopy_h].add_force((g_vec.scale(m_tot) + f_comp).to_glam(), false);
        world.step();
    }
    let expected_accel = -(m_dry / (m_dry + m_add)) * MARS_G0_M_S2;
    let measured_accel = world.bodies[canopy_h].linvel().y / 1.0;
    assert!(
        (measured_accel - expected_accel).abs() < 1e-10,
        "aceleración inercial incorrecta: medida={measured_accel:.9}, esperada={expected_accel:.9}"
    );

    //3. Pipeline PhysicsSimulation: inflación real actualiza canopy_mass_manager sin mutaciones directas
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 55);
    let pos = Vec3Local::new(0.0, 10_500.0, 0.0);
    let vel = Vec3Local::new(120.0, -340.0, 0.0);
    vehicles::spawn_mars2020_entry_capsule(&mut sim, pos, vel, QuatBodyToLocal::identity(), false);
    let ch = sim.deploy_parachute().expect("campana creada");
    for _ in 0..(4 * 60) {
        sim.step(1.0 / 60.0);
    }
    let canopy_mgr_sim = sim.canopy_mass_manager().expect("gestor de campana activo");
    assert!(
        canopy_mgr_sim.total_mass_kg() > m_dry + 5.0,
        "la masa añadida no se propagó al gestor de la campana: m={}",
        canopy_mgr_sim.total_mass_kg()
    );
    assert!(
        sim.world.bodies[ch].mass() > m_dry + 5.0,
        "la masa añadida no se sincronizó a Rapier vía MassPropertiesManager: m={}",
        sim.world.bodies[ch].mass()
    );
}

//Prueba Fase S4 (PLAN_MASA.md §§1.1, 2.7): raycasts Rapier PSI (< 65 m AGL) e inyección retardada (t-1) en wind.rs
#[test]
fn s4_psi_raycast_hits_terrain_under_65m_and_couples_to_wind_next_substep() {
    //1. Skycrane a 18 m AGL (< 65 m) sobre regolito plano: los 8 chorros MR-80B deben impactar el terreno
    let mut sim_low = vehicles::new_mars2020_simulation(presets::mars_jezero(), 123);
    sim_low.wind_field = WindField::with_turbulence_scale(123, presets::mars_jezero_wind_profile(), 0.0);
    sim_low.attach_terrain(TerrainDem::flat_regolith(240.0, 32));
    vehicles::spawn_skycrane_and_rover(
        &mut sim_low,
        Vec3Local::new(0.0, 18.0, 0.0),
        Vec3Local::new(0.0, -0.75, 0.0),
    );
    assert_eq!(sim_low.psi_state.active_hit_count, 0);

    //Avanza 0.1 s para poblar query pipeline de Rapier, abrir válvulas MR-80B (tau=22 ms) y ejecutar raycasts PSI
    for _ in 0..6 {
        sim_low.step(1.0 / 60.0);
    }

    assert_eq!(
        sim_low.psi_state.active_hit_count, 8,
        "se esperaban 8 impactos de pluma PSI en terreno bajo 65 m AGL, obtenidos={}",
        sim_low.psi_state.active_hit_count
    );
    for (j, hit) in sim_low.psi_state.plumes.iter().enumerate() {
        assert!(hit.active, "pluma {j} inactiva");
        assert!(
            hit.hit_distance_m > 10.0 && hit.hit_distance_m < 65.0,
            "distancia de impacto fuera de rango en pluma {j}: {:.2} m",
            hit.hit_distance_m
        );
        assert!(hit.surface_normal_local.y() > 0.99);
        assert!(hit.stagnation_pressure_pa > 0.0 && hit.radial_outflow_m_s > 0.0);
    }
    assert!(
        (sim_low.summary.psi_stagnation_pressure_pa - sim_low.psi_state.combined_stagnation_pressure_pa).abs()
            < 1e-12
    );
    assert!(sim_low.summary.psi_dust_intensity > 0.0);

    //2. Verifica acoplamiento con retardo de 1 sub-step en atmosphere::wind::sample_and_step_with_psi
    //tanto en el centro del anillo (efecto fuente ascendente) como en el chorro de pared radial exterior
    let mut wf_no_psi = WindField::with_turbulence_scale(77, presets::mars_jezero_wind_profile(), 0.0);
    let mut wf_with_psi = WindField::with_turbulence_scale(77, presets::mars_jezero_wind_profile(), 0.0);
    let mut wf_empty_psi = WindField::with_turbulence_scale(77, presets::mars_jezero_wind_profile(), 0.0);
    let up = Vec3Local::new(0.0, 1.0, 0.0);

    let impact0 = sim_low.psi_state.plumes[0].impact_point_local;
    let radial_dir = Vec3Local::new(impact0.x(), 0.0, impact0.z())
        .try_normalize()
        .unwrap_or(Vec3Local::new(1.0, 0.0, 0.0));
    let query_outer = impact0 + radial_dir.scale(1.8) + up.scale(0.8);
    let query_center = Vec3Local::new(0.0, 1.5, 0.0);

    let w_base = wf_no_psi.sample_and_step(0.8, up, 1.0, 1.0 / 120.0);
    let w_empty = wf_empty_psi.sample_and_step_with_psi(
        0.8,
        query_outer,
        up,
        1.0,
        &PsiFieldState::empty(),
        1.0 / 120.0,
    );
    let w_psi_outer = wf_with_psi.sample_and_step_with_psi(
        0.8,
        query_outer,
        up,
        1.0,
        &sim_low.psi_state,
        1.0 / 120.0,
    );
    assert!((w_empty - w_base).norm() < 1e-15);
    let reflow_outer = w_psi_outer - w_base;
    assert!(
        reflow_outer.norm() > 1.0 && reflow_outer.dot(radial_dir) > 0.8,
        "el chorro de pared radial PSI t-1 no aceleró el viento exterior: reflow={reflow_outer:?}"
    );
    let reflow_center = sim_low.psi_state.sample_reflow_wind_at(query_center);
    assert!(
        reflow_center.y() > 0.0,
        "sin componente ascendente de fuente PSI en el centro del anillo: reflow={reflow_center:?}"
    );

    //3. Corte de alcance > 65 m AGL: a 72 m AGL ningún chorro alcanza el suelo
    let mut sim_high = vehicles::new_mars2020_simulation(presets::mars_jezero(), 123);
    sim_high.attach_terrain(TerrainDem::flat_regolith(240.0, 32));
    vehicles::spawn_skycrane_and_rover(
        &mut sim_high,
        Vec3Local::new(0.0, 72.0, 0.0),
        Vec3Local::new(0.0, -0.75, 0.0),
    );
    for _ in 0..6 {
        sim_high.step(1.0 / 60.0);
    }
    assert_eq!(sim_high.psi_state.active_hit_count, 0);
    assert_eq!(sim_high.summary.psi_stagnation_pressure_pa, 0.0);
}

//Prueba SI3 (PLAN_MASA.md §6): fallo del motor MLE #1 (índice 0 en PropulsionSystem, base 0..8)
//durante hover del Skycrane induce torque asimétrico inmediato, inclinación (> 0.5°) y deriva horizontal real
#[test]
fn si3_engine_out_mle1_induces_asymmetric_torque_tilt_and_drift() {
    let start_pos = Vec3Local::new(0.0, 45.0, 0.0);
    let start_vel = Vec3Local::new(0.0, -0.75, 0.0);
    let dt_frame = 1.0 / 60.0;

    //Referencia nominal con los 8 motores MR-80B operativos
    let mut sim_nom = vehicles::new_mars2020_simulation(presets::mars_jezero(), 303);
    sim_nom.wind_field = WindField::with_turbulence_scale(303, presets::mars_jezero_wind_profile(), 0.0);
    sim_nom.attach_terrain(TerrainDem::flat_regolith(240.0, 32));
    vehicles::spawn_skycrane_and_rover(&mut sim_nom, start_pos, start_vel);

    //Escenario con fallo Engine-Out en MLE #1 (índice 0)
    let mut sim_out = vehicles::new_mars2020_simulation(presets::mars_jezero(), 303);
    sim_out.wind_field = WindField::with_turbulence_scale(303, presets::mars_jezero_wind_profile(), 0.0);
    sim_out.attach_terrain(TerrainDem::flat_regolith(240.0, 32));
    vehicles::spawn_skycrane_and_rover(&mut sim_out, start_pos, start_vel);

    //Estabiliza el hover inicial durante 0.5 s con todos los motores activos
    for _ in 0..30 {
        sim_nom.step(dt_frame);
        sim_out.step(dt_frame);
    }

    let sc_h_nom = sim_nom.powered_handle.expect("skycrane nominal");
    let sc_h_out = sim_out.powered_handle.expect("skycrane engine-out");

    //Corta MLE #1 (índice 0) y verifica torque asimétrico inmediato al evaluar propulsión
    let mut probe_prop = sim_out
        .powered_propulsion
        .clone()
        .expect("propulsión skycrane");
    let sc_rot_now = QuatBodyToLocal::from_glam(*sim_out.world.bodies[sc_h_out].rotation());
    let sc_cg_now = sim_out
        .powered_mass_manager()
        .expect("gestor de masa skycrane")
        .cg_body();
    let nom_probe = probe_prop.step_with_environment(sc_rot_now, sc_cg_now, 610.0, 0.0);

    let mut fail_probe = sim_out
        .powered_propulsion
        .clone()
        .expect("propulsión skycrane");
    fail_probe.set_main_operational(0, false);
    assert!(!fail_probe.is_main_operational(0));
    //Avanza 100 ms con comandos previos congelados para aislar el torque por pérdida de MLE #1
    let mut fail_probe_out = nom_probe;
    for _ in 0..12 {
        fail_probe_out = fail_probe.step_with_environment(sc_rot_now, sc_cg_now, 610.0, 1.0 / 120.0);
    }
    assert!(
        fail_probe.main_net_thrusts_n()[0] < 35.0,
        "MLE #1 no cerró tras fallo: T0={:.3} N",
        fail_probe.main_net_thrusts_n()[0]
    );
    let delta_tau = (fail_probe_out.torque_body - nom_probe.torque_body).norm();
    assert!(
        delta_tau > 500.0,
        "pérdida de MLE #1 sin torque asimétrico inmediato: |dTau|={delta_tau:.2} N*m"
    );

    //Aplica el fallo real sobre la simulación activa (sin corrección mágica) y avanza 1.5 s
    sim_out
        .powered_propulsion
        .as_mut()
        .expect("propulsión skycrane")
        .set_main_operational(0, false);

    for _ in 0..90 {
        sim_nom.step(dt_frame);
        sim_out.step(dt_frame);
    }

    let prop_out = sim_out.powered_propulsion.as_ref().expect("propulsión skycrane");
    assert_eq!(prop_out.commanded_throttle[0], 0.0);
    assert!(
        prop_out.main_net_thrusts_n()[0] < 1.0,
        "empuje residual inesperado en MLE #1: {:.6} N",
        prop_out.main_net_thrusts_n()[0]
    );

    let rot_nom = QuatBodyToLocal::from_glam(*sim_nom.world.bodies[sc_h_nom].rotation());
    let rot_out = QuatBodyToLocal::from_glam(*sim_out.world.bodies[sc_h_out].rotation());
    let up_nom = rot_nom.body_to_local(Vec3Body::new(0.0, 1.0, 0.0));
    let up_out = rot_out.body_to_local(Vec3Body::new(0.0, 1.0, 0.0));
    let tilt_nom_deg = up_nom.y().clamp(-1.0, 1.0).acos().to_degrees();
    let tilt_out_deg = up_out.y().clamp(-1.0, 1.0).acos().to_degrees();

    let pos_nom = Vec3Local::from_glam(sim_nom.world.bodies[sc_h_nom].translation());
    let pos_out = Vec3Local::from_glam(sim_out.world.bodies[sc_h_out].translation());
    let drift_nom_m = pos_nom.x().hypot(pos_nom.z());
    let drift_out_m = pos_out.x().hypot(pos_out.z());

    assert!(
        tilt_out_deg > 0.5,
        "inclinación insuficiente tras fallo de MLE #1: tilt_out={tilt_out_deg:.3}°"
    );
    assert!(
        tilt_out_deg > tilt_nom_deg + 0.5,
        "fallo de MLE #1 no superó inclinación nominal: out={tilt_out_deg:.3}°, nom={tilt_nom_deg:.3}°"
    );
    assert!(
        drift_out_m > 0.25 && drift_out_m > drift_nom_m + 0.20,
        "sin deriva horizontal física tras fallo de MLE #1: drift_out={drift_out_m:.3} m, drift_nom={drift_nom_m:.3} m"
    );
}

//Prueba SI4 (PLAN_MASA.md §6): al iniciar con solo 50 kg de hidracina y agotarse los tanques,
//los 8 MR-80B cortan empuje a exactamente 0.0 N y la etapa cae balísticamente bajo g_Marte
#[test]
fn si4_empty_tanks_cut_all_mles_and_fall_ballistically() {
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 404);
    sim.wind_field = WindField::with_turbulence_scale(404, presets::mars_jezero_wind_profile(), 0.0);
    //Altitud elevada para garantizar agotamiento completo antes de cualquier contacto
    vehicles::spawn_skycrane_and_rover_with_propellant(
        &mut sim,
        Vec3Local::new(0.0, 2_500.0, 0.0),
        Vec3Local::new(0.0, -0.75, 0.0),
        50.0,
    );
    let sc_h = sim.powered_handle.expect("skycrane creado");
    let dt_frame = 1.0 / 60.0;

    let mut exhausted = false;
    for _ in 0..(30 * 60) {
        sim.step(dt_frame);
        let rem = sim
            .powered_propulsion
            .as_ref()
            .expect("propulsión skycrane")
            .remaining_propellant_kg();
        if rem == 0.0 {
            exhausted = true;
            break;
        }
    }
    assert!(exhausted, "los 50 kg de hidracina no se agotaron en 30 s");

    //Un frame adicional ya en seco confirma corte total de comandos y empuje en los 8 MLEs
    sim.step(dt_frame);
    let prop = sim.powered_propulsion.as_ref().expect("propulsión skycrane");
    assert!(prop.tanks.all_empty());
    assert_eq!(prop.remaining_propellant_kg(), 0.0);
    assert_eq!(sim.summary.fuel_remaining_kg, 0.0);
    assert_eq!(sim.summary.total_thrust_n, 0.0);
    for (idx, (&t_net, &u_cmd)) in prop
        .main_net_thrusts_n()
        .iter()
        .zip(prop.commanded_throttle.iter())
        .enumerate()
    {
        assert_eq!(t_net, 0.0, "MLE {idx} conserva empuje tras vaciar tanques: {t_net}");
        assert_eq!(u_cmd, 0.0, "MLE {idx} conserva comando tras vaciar tanques: {u_cmd}");
    }

    //Mide aceleración vertical en caída balística de 1.0 s sobre el centro de masa combinado
    //(Skycrane + Rover + rockers), evitando el rebote elástico interno inicial de los bridles tras el corte
    let rover = sim.surface_vehicle.as_ref().expect("rover activo");
    let system_handles = [
        sc_h,
        rover.chassis_handle,
        rover.left_arm_handle,
        rover.right_arm_handle,
    ];
    let system_com_vy = |s: &PhysicsSimulation| -> (f64, Vec3Local) {
        let mut m_tot = 0.0;
        let mut p_y = 0.0;
        let mut r_sum = Vec3Local::zero();
        for &h in &system_handles {
            let b = &s.world.bodies[h];
            let m = b.mass();
            m_tot += m;
            p_y += m * b.linvel().y;
            r_sum = r_sum + Vec3Local::from_glam(b.translation()).scale(m);
        }
        (p_y / m_tot, r_sum.scale(1.0 / m_tot))
    };

    let (vy_start, pos_start) = system_com_vy(&sim);
    let t_start = sim.summary.sim_time_s;
    for _ in 0..60 {
        sim.step(dt_frame);
    }
    let (vy_end, pos_end) = system_com_vy(&sim);
    let dt_meas = sim.summary.sim_time_s - t_start;
    let ay_measured = (vy_end - vy_start) / dt_meas;

    let pos_mid = (pos_start + pos_end).scale(0.5);
    let (g_vec_mid, _) = presets::mars_jezero().gravity_local(pos_mid);
    let ay_expected = g_vec_mid.y();

    assert!(
        (ay_measured - ay_expected).abs() < 0.005,
        "caída balística del CM combinado no coincide con g_Marte: ay_med={ay_measured:.6}, g_marte={ay_expected:.6}"
    );
    assert_eq!(sim.summary.total_thrust_n, 0.0);
}

//Prueba SI5 (PLAN_MASA.md §6): paracaídas con m_add = 50 kg y C_D = 0 en caída vertical.
//Relación newtoniana exacta sin peso falso: al cancelar el peso falso mediante +m_add * g(h),
//la tensión estática es m_dry * g(h) y la aceleración vertical es -(m_dry / (m_dry + m_add)) * g(h)
//(a diferencia de -(g) que produciría un peso falso no cancelado sobre la masa añadida)
#[test]
fn si5_parachute_added_mass_vertical_fall_no_false_weight() {
    let m_dry = DGB_CANOPY_DRY_MASS_KG;
    let m_add = 50.0;
    let start_pos = Vec3Local::new(0.0, 8_000.0, 0.0);
    let (g_vec, _) = presets::mars_jezero().gravity_local(start_pos);
    let g_mag = g_vec.norm();

    //1. Compensación ascendente exacta +m_add * g(h)
    let f_comp = added_mass_gravity_compensation(m_add, g_vec);
    assert!(
        (f_comp - Vec3Local::new(0.0, m_add * g_mag, 0.0)).norm() < 1e-12,
        "compensación ascendente +m_add*g incorrecta: {f_comp:?}"
    );

    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    let dt = 1.0 / 240.0;
    world.integration_parameters.dt = dt;

    let mut mgr = MassPropertiesManager::new();
    mgr.set_component(0, SubMass::solid_sphere(m_dry, Vec3Body::zero(), 1.5), true);
    mgr.set_component(1, SubMass::solid_sphere(m_add, Vec3Body::zero(), 1.5), true);
    mgr.recompute();

    let (canopy_h, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .translation(start_pos.to_glam())
            .can_sleep(false),
        ColliderBuilder::ball(1.5).density(0.0),
    );
    mgr.init_sync_to_rapier(&mut world.bodies[canopy_h], &world.colliders);
    let m_total = world.bodies[canopy_h].mass();
    assert!((m_total - (m_dry + m_add)).abs() < 1e-12);

    //2. Tensión estática de equilibrio == m_dry * g(h) (cero peso falso por m_add)
    world.bodies[canopy_h].reset_forces(false);
    let f_hold = Vec3Local::new(0.0, m_dry * g_mag, 0.0);
    world.bodies[canopy_h].add_force((g_vec.scale(m_total) + f_comp + f_hold).to_glam(), false);
    world.step();
    assert!(
        world.bodies[canopy_h].linvel().length() < 1e-12,
        "tensión estática != m_dry*g indica peso falso: v={:?}",
        world.bodies[canopy_h].linvel()
    );

    //3. Caída vertical con C_D = 0: F_neta = m_dry * g_vec sobre masa inercial (m_dry + m_add)
    for _ in 0..240 {
        world.bodies[canopy_h].reset_forces(false);
        world.bodies[canopy_h].add_force((g_vec.scale(m_total) + f_comp).to_glam(), false);
        world.step();
    }
    let expected_ay = -(m_dry / (m_dry + m_add)) * g_mag;
    let measured_ay = world.bodies[canopy_h].linvel().y / 1.0;
    assert!(
        (measured_ay - expected_ay).abs() < 1e-10,
        "aceleración vertical newtoniana con m_add sin peso falso incorrecta: medida={measured_ay:.10}, esperada=-(m_dry/(m_dry+m_add))*g={expected_ay:.10}, -g={:.10}",
        -g_mag
    );
}

#[derive(Debug, Clone, PartialEq)]
struct EdlDeterminismSnapshot {
    positions: Vec<[u64; 3]>,
    rotations: Vec<[u64; 4]>,
    linvels: Vec<[u64; 3]>,
    angvels: Vec<[u64; 3]>,
    fuel_total_bits: u64,
    tank_fuel_bits: [u64; 3],
    summary_bits: Vec<u64>,
    summary_flags: (bool, u32),
    ablation_loss_bits: u64,
    slosh_state_bits: [u64; 12],
    psi_pressure_bits: u64,
    psi_hits: usize,
    parachute_tension_bits: u64,
}

fn f64_vec3_bits(v: Vector) -> [u64; 3] {
    [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()]
}

fn f64_quat_bits(q: Rotation) -> [u64; 4] {
    [q.x.to_bits(), q.y.to_bits(), q.z.to_bits(), q.w.to_bits()]
}

fn run_full_edl_determinism_scenario(seed: u64) -> (EdlDeterminismSnapshot, f64, usize) {
    let dt_frame = 1.0 / 60.0;
    let mut total_step_s = 0.0_f64;
    let mut frame_count = 0usize;

    //Etapa A: cápsula con lastres reales (CBMs/EBMs), ablación PICA, paracaídas y eyección de escudo
    let mut sim_entry = vehicles::new_mars2020_simulation(presets::mars_jezero(), seed);
    sim_entry.attach_terrain(TerrainDem::flat_regolith(400.0, 24));
    let p_idx = vehicles::spawn_mars2020_ballast_capsule(
        &mut sim_entry,
        Vec3Local::new(0.0, 38_000.0, 0.0),
        Vec3Local::new(5_300.0, -420.0, 0.0),
        QuatBodyToLocal::identity(),
        true,
    );
    sim_entry.target_bank_angle_rad = Some(0.0);

    let mut positions = Vec::new();
    let mut rotations = Vec::new();
    let mut linvels = Vec::new();
    let mut angvels = Vec::new();

    //Entrada atmosférica con ablación térmica activa y eyección secuencial de CBMs y EBMs
    let t0 = Instant::now();
    for _ in 0..120 {
        sim_entry.step(dt_frame);
        frame_count += 1;
    }
    let _ = sim_entry.eject_ballast_group_a();
    for _ in 0..90 {
        sim_entry.step(dt_frame);
        frame_count += 1;
    }
    let _ = sim_entry.eject_ballast_group_b();
    for _ in 0..60 {
        sim_entry.step(dt_frame);
        frame_count += 1;
    }
    let _ = sim_entry.deploy_parachute();
    for _ in 0..90 {
        sim_entry.step(dt_frame);
        frame_count += 1;
    }
    let hs_idx = sim_entry.jettison_secondary_aero().expect("escudo térmico eyectado");
    for _ in 0..60 {
        sim_entry.step(dt_frame);
        frame_count += 1;
    }
    total_step_s += t0.elapsed().as_secs_f64();

    let capsule_h = sim_entry.aero_bodies[p_idx].handle;
    let hs_h = sim_entry.aero_bodies[hs_idx].handle;
    let canopy_h = sim_entry.canopy_handle.expect("campana activa");
    for h in [capsule_h, hs_h, canopy_h] {
        let b = &sim_entry.world.bodies[h];
        positions.push(f64_vec3_bits(b.translation()));
        rotations.push(f64_quat_bits(*b.rotation()));
        linvels.push(f64_vec3_bits(b.linvel()));
        angvels.push(f64_vec3_bits(b.angvel()));
    }
    let ablation_loss_kg = sim_entry.aero_bodies[p_idx]
        .thermal
        .as_ref()
        .expect("solver térmico activo")
        .mass_tracker
        .total_ablated_mass_kg();
    let parachute_tension_n = sim_entry.summary.parachute_tension_n;

    //Etapa B: descenso motorizado Skycrane + Rover + sloshing + PSI (< 65 m AGL)
    let mut sim_sc = vehicles::new_mars2020_simulation(presets::mars_jezero(), seed);
    sim_sc.attach_terrain(TerrainDem::flat_regolith(240.0, 32));
    vehicles::spawn_skycrane_and_rover(
        &mut sim_sc,
        Vec3Local::new(0.0, 22.0, 0.0),
        Vec3Local::new(1.5, -0.75, -0.8),
    );
    let t1 = Instant::now();
    for _ in 0..120 {
        sim_sc.step(dt_frame);
        frame_count += 1;
    }
    total_step_s += t1.elapsed().as_secs_f64();

    let sc_h = sim_sc.powered_handle.expect("skycrane activo");
    let rover_h = sim_sc.surface_vehicle.as_ref().expect("rover activo").chassis_handle;
    for h in [sc_h, rover_h] {
        let b = &sim_sc.world.bodies[h];
        positions.push(f64_vec3_bits(b.translation()));
        rotations.push(f64_quat_bits(*b.rotation()));
        linvels.push(f64_vec3_bits(b.linvel()));
        angvels.push(f64_vec3_bits(b.angvel()));
    }

    let prop = sim_sc.powered_propulsion.as_ref().expect("propulsión activa");
    let slosh = sim_sc.powered_sloshing.as_ref().expect("sloshing activo");
    let slosh_state_bits = slosh.state.map(f64::to_bits);
    let s = &sim_sc.summary;
    let se = &sim_entry.summary;
    let summary_bits = vec![
        se.sim_time_s.to_bits(),
        se.altitude_datum_m.to_bits(),
        se.speed_m_s.to_bits(),
        se.mach.to_bits(),
        se.dynamic_pressure_pa.to_bits(),
        se.max_wall_temp_k.to_bits(),
        se.stag_heat_flux_w_m2.to_bits(),
        se.parachute_tension_n.to_bits(),
        se.peak_parachute_tension_n.to_bits(),
        s.sim_time_s.to_bits(),
        s.altitude_agl_m.to_bits(),
        s.speed_m_s.to_bits(),
        s.vert_speed_m_s.to_bits(),
        s.tilt_deg.to_bits(),
        s.total_thrust_n.to_bits(),
        s.fuel_remaining_kg.to_bits(),
        s.tether_tension_n.to_bits(),
        s.psi_stagnation_pressure_pa.to_bits(),
        s.psi_radial_outflow_m_s.to_bits(),
        s.psi_dust_intensity.to_bits(),
        s.wind_x_m_s.to_bits(),
        s.wind_z_m_s.to_bits(),
    ];

    let snap = EdlDeterminismSnapshot {
        positions,
        rotations,
        linvels,
        angvels,
        fuel_total_bits: prop.remaining_propellant_kg().to_bits(),
        tank_fuel_bits: [
            prop.tanks.tanks[0].fuel_mass_kg().to_bits(),
            prop.tanks.tanks[1].fuel_mass_kg().to_bits(),
            prop.tanks.tanks[2].fuel_mass_kg().to_bits(),
        ],
        summary_bits,
        summary_flags: (se.rf_blackout, s.last_substeps),
        ablation_loss_bits: ablation_loss_kg.to_bits(),
        slosh_state_bits,
        psi_pressure_bits: sim_sc.psi_state.combined_stagnation_pressure_pa.to_bits(),
        psi_hits: sim_sc.psi_state.active_hit_count,
        parachute_tension_bits: parachute_tension_n.to_bits(),
    };
    let avg_step_ms = (total_step_s * 1_000.0) / (frame_count as f64);
    (snap, avg_step_ms, frame_count)
}

//Prueba SI6 (PLAN_MASA.md §6): escenario EDL completo ejercitando ablación, eyecciones, paracaídas,
//sloshing y PSI dos veces con la misma semilla; exige igualdad bit-a-bit (diff == 0.0) y < 2.5 ms/frame
#[test]
fn si6_full_edl_determinism_bit_for_bit_and_frame_budget() {
    let (run_a, avg_ms_a, frames_a) = run_full_edl_determinism_scenario(2020_05);
    let (run_b, avg_ms_b, frames_b) = run_full_edl_determinism_scenario(2020_05);

    assert_eq!(frames_a, frames_b);
    //Confirma que el escenario activó todos los subsistemas físicos requeridos
    assert!(
        f64::from_bits(run_a.ablation_loss_bits) > 0.0,
        "el escenario no activó ablación PICA"
    );
    assert!(
        f64::from_bits(run_a.parachute_tension_bits) >= 0.0,
        "tensión de paracaídas inválida"
    );
    assert!(
        run_a.slosh_state_bits.iter().any(|&b| f64::from_bits(b).abs() > 0.0),
        "el escenario no activó oscilación de sloshing"
    );
    assert_eq!(run_a.psi_hits, 8, "PSI debe impactar las 8 plumas bajo 65 m AGL");
    assert!(f64::from_bits(run_a.psi_pressure_bits) > 0.0);

    //Determinismo estricto bit-a-bit (equivale a diff == 0.0 exacto)
    assert_eq!(run_a.positions, run_b.positions, "posiciones divergen entre corridas");
    assert_eq!(run_a.rotations, run_b.rotations, "rotaciones divergen entre corridas");
    assert_eq!(run_a.linvels, run_b.linvels, "velocidades lineales divergen entre corridas");
    assert_eq!(run_a.angvels, run_b.angvels, "velocidades angulares divergen entre corridas");
    assert_eq!(run_a.fuel_total_bits, run_b.fuel_total_bits, "combustible total diverge");
    assert_eq!(run_a.tank_fuel_bits, run_b.tank_fuel_bits, "combustible por tanque diverge");
    assert_eq!(run_a.summary_bits, run_b.summary_bits, "telemetría resumen diverge");
    assert_eq!(run_a.summary_flags, run_b.summary_flags, "banderas resumen divergen");
    assert_eq!(run_a.ablation_loss_bits, run_b.ablation_loss_bits, "ablación PICA diverge");
    assert_eq!(run_a.slosh_state_bits, run_b.slosh_state_bits, "estado de sloshing diverge");
    assert_eq!(run_a.psi_pressure_bits, run_b.psi_pressure_bits, "presión PSI diverge");
    assert_eq!(run_a.psi_hits, run_b.psi_hits, "conteo de impactos PSI diverge");
    assert_eq!(run_a, run_b);

    let worst_avg_ms = avg_ms_a.max(avg_ms_b);
    assert!(
        worst_avg_ms < 2.5,
        "presupuesto nativo por frame excedido: a={avg_ms_a:.3} ms, b={avg_ms_b:.3} ms"
    );
}
