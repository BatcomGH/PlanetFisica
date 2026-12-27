//Batería completa de integración headless Mars 2020 EDL (pruebas I1 a I7 de PLAN.md §9).

use std::time::Instant;

use nalgebra::{Matrix3, Rotation3, UnitQuaternion};
use rapier3d_f64::prelude::*;

use physics_core::atmosphere::sample_atmosphere;
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use physics_core::physics::PhysicsSimulation;
use physics_core::terrain::terramechanics::{evaluate_bekker_wong_wheel, DifferentialWheelVehicle};
use physics_core::terrain::{BumpObstacle, SoilClass, TerrainDem};
use wasm_app::presets::{self, JEZERO_LANDING_MOLA_ELEV_M, JEZERO_LANDING_RADIUS_M};
use wasm_app::vehicles::{
    self, DGB_FLIGHT_LIMIT_LOAD_N, MARS2020_DIAMETER_M, ROVER_WHEEL_RADIUS_M, ROVER_WHEEL_WIDTH_M,
};

//Construye la orientación inicial de la cápsula a ángulo de ataque de trimado y ángulo de bank dado
fn build_trimmed_entry_orientation(
    pos_local: Vec3Local,
    vel_local: Vec3Local,
    alpha_trim_deg: f64,
    bank_deg: f64,
) -> QuatBodyToLocal {
    let v_hat = vel_local.try_normalize().expect("velocidad inicial no nula");
    let r_up = Vec3Local::new(
        pos_local.x(),
        pos_local.y() + JEZERO_LANDING_RADIUS_M,
        pos_local.z(),
    )
    .try_normalize()
    .expect("radio planetario válido");

    let l0 = (r_up - v_hat.scale(r_up.dot(v_hat)))
        .try_normalize()
        .expect("vector sustentación vertical válido");
    let s0 = v_hat.cross(l0);

    let bank_rad = bank_deg.to_radians();
    let (sb, cb) = bank_rad.sin_cos();
    let l_world = l0.scale(cb) + s0.scale(sb);
    let y_world = v_hat.cross(l_world);

    let alpha_rad = alpha_trim_deg.to_radians();
    let (sa, ca) = alpha_rad.sin_cos();
    //Base ortonormal en BODY correspondiente a (v_hat, y_body, lift_up)
    let v_body = Vec3Body::new(ca, 0.0, sa);
    let y_body = Vec3Body::new(0.0, 1.0, 0.0);
    let l_body = Vec3Body::new(sa, 0.0, -ca);

    let m_world = Matrix3::from_columns(&[v_hat.0, y_world.0, l_world.0]);
    let m_body = Matrix3::from_columns(&[v_body.0, y_body.0, l_body.0]);
    let rot_mat = m_world * m_body.transpose();
    let rot3 = Rotation3::from_matrix_unchecked(rot_mat);
    QuatBodyToLocal(UnitQuaternion::from_rotation_matrix(&rot3))
}

fn run_i1_entry_trajectory(seed: u64) -> (PhysicsSimulation, RigidBodyHandle) {
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), seed);
    //h_mola = 128.22 km -> y_local sobre Octavia E. Butler (-2,569 m MOLA)
    let h_mola_init = 128_220.0;
    let y_init = h_mola_init - JEZERO_LANDING_MOLA_ELEV_M;
    let pos_init = Vec3Local::new(0.0, y_init, 0.0);

    let speed_init = 5_333.6;
    let gamma_rad = (-16.18_f64).to_radians();
    let vel_init = Vec3Local::new(speed_init * gamma_rad.cos(), speed_init * gamma_rad.sin(), 0.0);

    //Bank inicial de captura (~108°: ligera componente lift-down para compensar alivio centrífugo hiperbólico)
    let bank_deg = 108.0;
    let init_rot = build_trimmed_entry_orientation(pos_init, vel_init, -16.0, bank_deg);

    let idx = vehicles::spawn_mars2020_entry_capsule(&mut sim, pos_init, vel_init, init_rot, true);
    let handle = sim.aero_bodies[idx].handle;
    sim.target_bank_angle_rad = Some(bank_deg.to_radians());

    //Simula los primeros 115 s de reingreso hipersónico hasta superar el pico de desaceleración y calentamiento
    for _ in 0..(115 * 60) {
        //Tras superar el pico de presión dinámica y bajar de 2,800 m/s, rota a lift-up (bank = 25°) como Mars 2020
        if sim.summary.speed_m_s > 0.0 && sim.summary.speed_m_s < 2_800.0 {
            sim.target_bank_angle_rad = Some(25.0_f64.to_radians());
        }
        sim.step(1.0 / 60.0);
        let p = sim.world.bodies[handle].translation();
        let q = sim.world.bodies[handle].rotation();
        assert!(p.x.is_finite() && p.y.is_finite() && p.z.is_finite());
        assert!(q.x.is_finite() && q.y.is_finite() && q.z.is_finite() && q.w.is_finite());
    }

    (sim, handle)
}

//Prueba I1 (PLAN.md §9): reconstrucción EDL Mars 2020 (h=128.22 km, V=5333.6 m/s, gamma=-16.18° -> 10.5-11.2 g, ~29 kPa)
#[test]
fn i1_mars2020_edl_entry_peak_deceleration_and_stagnation_pressure() {
    let (sim, _) = run_i1_entry_trajectory(2021_0218);

    let peak_g = sim.summary.peak_g_load;
    let peak_p_stag_kpa = sim.summary.peak_stagnation_pressure_pa * 1e-3;

    assert!(
        (10.5..=11.2).contains(&peak_g),
        "pico de desaceleración fuera de [10.5, 11.2] g: {peak_g:.3} g (P_stag={peak_p_stag_kpa:.2} kPa)"
    );
    assert!(
        (25.0..=33.0).contains(&peak_p_stag_kpa),
        "pico de presión de estancamiento alejado de ~29 kPa: {peak_p_stag_kpa:.2} kPa"
    );
}

//Prueba I2 (PLAN.md §9): apertura supersónica de paracaídas a M ≈ 1.8, q ≈ 650 Pa (< 222 kN, sin inversión de v, oscilación amortiguada)
#[test]
fn i2_supersonic_parachute_deployment_stays_under_limit_load_and_damps() {
    let mars = presets::mars_jezero();
    let mut sim = vehicles::new_mars2020_simulation(mars.clone(), 0xD6B_2020);

    //Busca altitud en Jezero donde M = 1.8 produzca q ≈ 650 Pa (alrededor de ~8.6 km MOLA)
    let target_h_mola = 8_600.0;
    let atmo = sample_atmosphere(&mars, target_h_mola, MARS2020_DIAMETER_M);
    let speed = (2.0 * 650.0 / atmo.density_kg_m3).sqrt();
    let mach_init = speed / atmo.speed_of_sound_m_s;
    assert!((mach_init - 1.8).abs() < 0.25);

    let y_local = target_h_mola - JEZERO_LANDING_MOLA_ELEV_M;
    let pos = Vec3Local::new(0.0, y_local, 0.0);
    let gamma = (-28.0_f64).to_radians();
    let vel = Vec3Local::new(speed * gamma.cos(), speed * gamma.sin(), 0.0);
    //Pequeña perturbación angular inicial de 8° para excitar oscilación pendular realista bajo paracaídas
    let rot = build_trimmed_entry_orientation(pos, vel, 8.0, 0.0);

    let idx = vehicles::spawn_mars2020_entry_capsule(&mut sim, pos, vel, rot, false);
    sim.rcs.enabled = false;
    let craft_h = sim.aero_bodies[idx].handle;
    let canopy_h = sim.deploy_parachute().expect("paracaídas desplegado");

    let init_vel_dir = vel.try_normalize().unwrap();
    let mut max_angle_early = 0.0_f64;
    let mut max_angle_late = 0.0_f64;

    //Simula 18 segundos tras el disparo del mortero
    let total_frames = 18 * 60;
    for frame in 0..total_frames {
        sim.step(1.0 / 60.0);

        let v_craft = Vec3Local::from_glam(sim.world.bodies[craft_h].linvel());
        let v_canopy = Vec3Local::from_glam(sim.world.bodies[canopy_h].linvel());
        //Sin inversión de velocidad: tanto cápsula como campana continúan avanzando/descendiendo (> 0 en proyección o vy < 0)
        assert!(
            v_craft.dot(init_vel_dir) > 0.0 && v_canopy.dot(init_vel_dir) > 0.0,
            "inversión de velocidad detectada en frame {frame}: v_craft={v_craft:?}, v_canopy={v_canopy:?}"
        );

        //Ángulo entre el eje axial trasero de la cápsula (-X_body) y la línea hacia la campana
        let c_pos = Vec3Local::from_glam(sim.world.bodies[craft_h].translation());
        let p_pos = Vec3Local::from_glam(sim.world.bodies[canopy_h].translation());
        let c_rot = QuatBodyToLocal::from_glam(*sim.world.bodies[craft_h].rotation());
        if let Some(riser_dir) = (p_pos - c_pos).try_normalize() {
            let aft_axis = c_rot.body_to_local(Vec3Body::new(-1.0, 0.0, 0.0));
            let pend_angle = aft_axis.dot(riser_dir).clamp(-1.0, 1.0).acos();
            if (60..360).contains(&frame) {
                max_angle_early = max_angle_early.max(pend_angle);
            } else if frame >= 780 {
                max_angle_late = max_angle_late.max(pend_angle);
            }
        }
    }

    let chute = sim.parachute.as_ref().expect("paracaídas activo");
    let peak_t = chute.peak_tension_n();
    assert!(!chute.has_failed());
    assert!(
        peak_t > 50_000.0 && peak_t < DGB_FLIGHT_LIMIT_LOAD_N,
        "tensión máxima fuera de rango seguro (< 222 kN): {peak_t:.1} N"
    );
    assert!(
        max_angle_late < max_angle_early,
        "oscilación pendular no amortiguó: early={max_angle_early:.4} rad, late={max_angle_late:.4} rad"
    );
}

//Prueba I3 (PLAN.md §9): eyección del escudo térmico (770 N*s) bajo paracaídas sin recolisión ni túnel contra el terreno
#[test]
fn i3_upper_atmosphere_heatshield_recontacts_without_visual_gap() {
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 0xAE50_2021);
    let pos = Vec3Local::new(0.0, 40_000.0, 0.0);
    let vel = Vec3Local::new(3_500.0, -700.0, 0.0);
    let rot = build_trimmed_entry_orientation(pos, vel, 0.0, 0.0);
    let p_idx = vehicles::spawn_mars2020_entry_capsule(&mut sim, pos, vel, rot, false);

    let fragment_handle = sim.ejection_pool.slots()[0]
        .handle
        .expect("slot prealocado para escudo térmico");
    let collider_handle = sim.world.bodies[fragment_handle].colliders()[0];
    let collider = sim
        .world
        .colliders
        .get(collider_handle)
        .expect("collider del pool");
    let aabb = collider.shape().compute_local_aabb();
    assert!(
        (aabb.mins.x + 0.81).abs() < 1e-6 && aabb.maxs.x.abs() < 1e-6,
        "el collider debe abarcar el espesor axial real del escudo: [{}, {}]",
        aabb.mins.x,
        aabb.maxs.x
    );
    assert!(
        (aabb.mins.y + 2.25).abs() < 1e-6
            && (aabb.maxs.y - 2.25).abs() < 1e-6
            && (aabb.mins.z + 2.25).abs() < 1e-6
            && (aabb.maxs.z - 2.25).abs() < 1e-6,
        "el collider debe cubrir el diámetro real del escudo térmico: y={:?}, z={:?}",
        (aabb.mins.y, aabb.maxs.y),
        (aabb.mins.z, aabb.maxs.z)
    );

    let hs_idx = sim
        .jettison_secondary_aero()
        .expect("escudo térmico eyectado");
    let hs_handle = sim.aero_bodies[hs_idx].handle;
    assert_eq!(hs_handle, fragment_handle);
    let detached_collider = sim.world.bodies[hs_handle].colliders()[0];
    let detached_aabb = sim.world.colliders[detached_collider]
        .shape()
        .compute_local_aabb();
    assert_eq!(detached_aabb.mins, aabb.mins);
    assert_eq!(detached_aabb.maxs, aabb.maxs);

    let primary_handle = sim.aero_bodies[p_idx].handle;
    assert!(sim.world.bodies[primary_handle].is_enabled());
    let primary_collider = sim.world.bodies[primary_handle].colliders()[0];
    let mut contact_separation = None;
    for frame in 0..(2 * 60) {
        sim.step(1.0 / 60.0);
        let primary_pos = Vec3Local::from_glam(sim.world.bodies[primary_handle].translation());
        let shield_pos = Vec3Local::from_glam(sim.world.bodies[hs_handle].translation());
        let separation = (shield_pos - primary_pos).norm();
        if frame >= 36
            && sim
                .world
                .contact_pair(primary_collider, detached_collider)
                .is_some_and(|pair| pair.has_any_active_contact())
        {
            contact_separation = Some(separation);
            break;
        }
    }
    let contact_separation = contact_separation
        .expect("el escudo debe volver a contactar el backshell tras expirar la guarda");
    assert!(
        contact_separation < 0.10,
        "la recolisión debe ocurrir en la interfaz física, no con un hueco visual: {contact_separation:.3} m"
    );
}

#[test]
fn i3_heatshield_ejection_separates_cleanly_and_lands_without_tunneling() {
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 0xAE50_2020);
    let dem = TerrainDem::flat_regolith(800.0, 64);
    sim.attach_terrain(dem);

    //Cápsula descendiendo a 1,500 m AGL; despliega e infla completamente el paracaídas (4 s) antes de eyectar el escudo
    let pos = Vec3Local::new(0.0, 1_500.0, 0.0);
    let vel = Vec3Local::new(25.0, -95.0, 0.0);
    let rot = build_trimmed_entry_orientation(pos, vel, 0.0, 0.0);

    let p_idx = vehicles::spawn_mars2020_entry_capsule(&mut sim, pos, vel, rot, false);
    sim.rcs.enabled = false;
    sim.deploy_parachute();

    //4.0 s para completar bag-strip, inflación completa y frenado subsónico estable del backshell
    for _ in 0..(4 * 60) {
        sim.step(1.0 / 60.0);
    }

    let hs_idx = sim.jettison_secondary_aero().expect("escudo térmico eyectado");
    let craft_h = sim.aero_bodies[p_idx].handle;
    let hs_h = sim.aero_bodies[hs_idx].handle;

    let mut prev_sep = 0.0_f64;
    let mut impacted_ground = false;

    //Bajo paracaídas el escudo (mayor coeficiente balístico) cae ~1,100 m hasta el terreno en ~11 s
    for step_i in 0..(14 * 60) {
        sim.step(1.0 / 60.0);
        let p_craft = Vec3Local::from_glam(sim.world.bodies[craft_h].translation());
        let p_hs = Vec3Local::from_glam(sim.world.bodies[hs_h].translation());
        let sep = (p_hs - p_craft).norm();

        //En los primeros 2 segundos tras la eyección, la separación crece monótonamente (cero recolisión)
        if step_i < 120 {
            assert!(
                sep >= prev_sep - 1e-4,
                "recolisión o retroceso del escudo térmico en frame {step_i}: sep={sep}, prev={prev_sep}"
            );
            prev_sep = sep;
        }

        //Verifica ausencia total de efecto túnel contra el HeightField (radio colisionador 0.65 m)
        assert!(
            p_hs.y() > -0.35,
            "efecto túnel detectado en el escudo térmico: y={}",
            p_hs.y()
        );
        if p_hs.y() < 1.2 {
            impacted_ground = true;
        }
    }

    //A los 2 s el escudo libera por completo la envolvente del aeroshell (diámetro de 4.5 m)
    assert!(
        prev_sep > MARS2020_DIAMETER_M,
        "separación insuficiente del escudo: {prev_sep:.2} m"
    );
    assert!(impacted_ground, "el escudo térmico no llegó a contactar el terreno en el tiempo previsto");
}

//Prueba I4 (PLAN.md §9): maniobra Skycrane con 8 MR-80B, cables de 7.6 m, caída de tensión a 0 N al toque y flyaway limpio
#[test]
fn i4_skycrane_lowers_rover_cuts_at_zero_tension_and_executes_flyaway() {
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 0x5C7C_2020);
    let dem = TerrainDem::flat_regolith(400.0, 64);
    sim.attach_terrain(dem);

    //Skycrane inicia a 13.5 m AGL descendiendo suavemente a -0.75 m/s
    vehicles::spawn_skycrane_and_rover(
        &mut sim,
        Vec3Local::new(0.0, 13.5, 0.0),
        Vec3Local::new(0.0, -0.75, 0.0),
    );

    let sc_h = sim.powered_handle.expect("skycrane creado");
    let rov_h = sim.surface_vehicle.as_ref().expect("rover creado").chassis_handle;
    assert_eq!(sim.tether_pool.active_count(), 3);

    let mut peak_bridle_tension = 0.0_f64;
    let mut cut_time_s = None;
    let mut sc_y_at_cut = 0.0_f64;

    for _ in 0..(18 * 60) {
        sim.step(1.0 / 60.0);
        peak_bridle_tension = peak_bridle_tension.max(sim.summary.tether_tension_n);

        let severed = sim.tether_pool.any_severed();
        if severed && cut_time_s.is_none() {
            cut_time_s = Some(sim.summary.sim_time_s);
            sc_y_at_cut = sim.world.bodies[sc_h].translation().y;
            assert_eq!(sim.tether_pool.active_count(), 0);
            assert_eq!(sim.summary.tether_tension_n, 0.0);
        }
    }

    assert!(
        peak_bridle_tension > 2_500.0,
        "las bridas nunca sostuvieron el peso del rover: peak={peak_bridle_tension}"
    );
    assert!(cut_time_s.is_some(), "las guillotinas pirotécnicas no cortaron al tocar suelo");
    assert_eq!(sim.summary.tether_tension_n, 0.0);

    let sc_final = sim.world.bodies[sc_h].translation();
    let rov_final = sim.world.bodies[rov_h].translation();
    let horiz_escape = ((sc_final.x - rov_final.x).powi(2) + (sc_final.z - rov_final.z).powi(2)).sqrt();

    assert!(
        sc_final.y > sc_y_at_cut + 8.0 && horiz_escape > 4.0,
        "flyaway insuficiente del Skycrane: y_cut={sc_y_at_cut:.2}, sc_final={sc_final:?}"
    );

    let rover_tilt_deg = sim
        .surface_vehicle
        .as_ref()
        .unwrap()
        .chassis_up_tilt_deg(&sim.world);
    assert!(
        rover_tilt_deg < 10.0,
        "el rover se inclinó excesivamente o volcó tras el corte: {rover_tilt_deg:.2}°"
    );
}

//Prueba I5 (PLAN.md §9): terramecánica Bekker-Wong (arena 15° vs roca 25°) y barra diferencial Rocker-Bogie sobre obstáculo de 0.4 m
#[test]
fn i5_terramechanics_sand_vs_rock_and_rocker_bogie_differential_on_obstacle() {
    //1. Comparación directa Bekker-Wong bajo carga normal por rueda marciana (~635 N) e impulsión en pendiente
    let wheel_load_n = (1_025.0 * 3.720_76) / 6.0;
    let sand_sample = evaluate_bekker_wong_wheel(
        wheel_load_n,
        2.2,
        0.42,
        ROVER_WHEEL_RADIUS_M,
        ROVER_WHEEL_WIDTH_M,
        SoilClass::LooseSand,
    );
    let rock_sample = evaluate_bekker_wong_wheel(
        wheel_load_n,
        1.7,
        0.42,
        ROVER_WHEEL_RADIUS_M,
        ROVER_WHEEL_WIDTH_M,
        SoilClass::BasaltRock,
    );

    assert!(
        sand_sample.sinkage_z_m > 0.008,
        "hundimiento insuficiente en arena suelta: z={}",
        sand_sample.sinkage_z_m
    );
    assert_eq!(rock_sample.sinkage_z_m, 0.0);
    assert!(
        sand_sample.slip_ratio > 0.15 && sand_sample.slip_ratio < 0.85,
        "slip fuera de rango realista en arena: {}",
        sand_sample.slip_ratio
    );
    assert!(sand_sample.slip_ratio > rock_sample.slip_ratio);

    //2. Simulación multicuerpo completa en pendiente de arena de 15° vs roca basáltica de 25°
    let run_slope_trial = |slope_deg: f64, soil: SoilClass, omega_wheel: f64| -> (f64, f64) {
        let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 42);
        let dem = TerrainDem::test_slope(slope_deg, soil, None, 120.0, 64);
        sim.attach_terrain(dem);

        let slope_rad = slope_deg.to_radians();
        let spawn_rot = Rotation::from_rotation_z(slope_rad);
        let mut rover = DifferentialWheelVehicle::spawn(
            &mut sim.world,
            Vector::new(0.0, 0.95, 0.0),
            spawn_rot,
            InteractionGroups::new(
                physics_core::physics::GROUP_SURFACE_VEHICLE,
                physics_core::physics::GROUP_TERRAIN,
                InteractionTestMode::And,
            ),
            vehicles::mars2020_rover_config(),
        );
        rover.set_drive_wheel_speed(omega_wheel);
        sim.surface_vehicle = Some(rover);

        for _ in 0..(4 * 60) {
            sim.step(1.0 / 60.0);
        }

        let r = sim.surface_vehicle.as_ref().unwrap();
        let active: Vec<_> = r
            .last_wheel_samples
            .iter()
            .filter(|s| s.normal_load_n > 10.0)
            .collect();
        assert!(!active.is_empty());
        let avg_z = active.iter().map(|s| s.sinkage_z_m).sum::<f64>() / (active.len() as f64);
        let avg_slip = active.iter().map(|s| s.slip_ratio).sum::<f64>() / (active.len() as f64);
        (avg_z, avg_slip)
    };

    let (sand_z, sand_slip) = run_slope_trial(15.0, SoilClass::LooseSand, 3.0);
    let (rock_z, rock_slip) = run_slope_trial(25.0, SoilClass::BasaltRock, 3.0);
    assert!(sand_z > 0.005 && rock_z == 0.0);
    assert!(sand_slip > 0.05 && sand_slip > rock_slip);

    //3. Obstáculo unilateral de 0.4 m bajo las ruedas izquierdas (z = -1.06 m) mientras las derechas pisan plano
    let mut sim_obs = vehicles::new_mars2020_simulation(presets::mars_jezero(), 99);
    let obstacle = BumpObstacle {
        center_x: 1.08,
        center_z: -1.06,
        radius_m: 0.95,
        height_m: 0.40,
    };
    let dem_obs = TerrainDem::test_slope(0.0, SoilClass::CompactedRegolith, Some(obstacle), 80.0, 80);
    sim_obs.attach_terrain(dem_obs);

    let rover_obs = DifferentialWheelVehicle::spawn(
        &mut sim_obs.world,
        Vector::new(0.0, 1.25, 0.0),
        Rotation::IDENTITY,
        InteractionGroups::new(
            physics_core::physics::GROUP_SURFACE_VEHICLE,
            physics_core::physics::GROUP_TERRAIN,
            InteractionTestMode::And,
        ),
        vehicles::mars2020_rover_config(),
    );
    sim_obs.surface_vehicle = Some(rover_obs);

    for _ in 0..(4 * 60) {
        sim_obs.step(1.0 / 60.0);
    }

    let r_obs = sim_obs.surface_vehicle.as_ref().unwrap();
    let (pitch_chassis, pitch_left, pitch_right) = r_obs.world_pitch_angles(&sim_obs.world);
    let expected_avg = 0.5 * (pitch_left + pitch_right);

    //El rocker izquierdo se inclina sobre el obstáculo de 0.4 m y el chasis mantiene el ángulo promedio
    assert!(
        (pitch_left - pitch_right).abs() > 0.08,
        "el obstáculo de 0.4 m no articuló diferencialmente los rockers: L={pitch_left}, R={pitch_right}"
    );
    assert!(
        (pitch_chassis - expected_avg).abs() < 0.035,
        "la barra diferencial no mantuvo el ángulo promedio: chasis={pitch_chassis:.4}, prom={expected_avg:.4}"
    );
}

//Prueba I6 (PLAN.md §9): determinismo bit a bit ejecutando el escenario completo I1 dos veces con la misma semilla
#[test]
fn i6_bit_for_bit_determinism_across_repeated_edl_runs() {
    let (sim_a, h_a) = run_i1_entry_trajectory(0xCAFE_2020_BEEF);
    let (sim_b, h_b) = run_i1_entry_trajectory(0xCAFE_2020_BEEF);

    let pos_a = sim_a.world.bodies[h_a].translation();
    let pos_b = sim_b.world.bodies[h_b].translation();
    let rot_a = *sim_a.world.bodies[h_a].rotation();
    let rot_b = *sim_b.world.bodies[h_b].rotation();

    assert_eq!(pos_a.x.to_bits(), pos_b.x.to_bits());
    assert_eq!(pos_a.y.to_bits(), pos_b.y.to_bits());
    assert_eq!(pos_a.z.to_bits(), pos_b.z.to_bits());

    assert_eq!(rot_a.x.to_bits(), rot_b.x.to_bits());
    assert_eq!(rot_a.y.to_bits(), rot_b.y.to_bits());
    assert_eq!(rot_a.z.to_bits(), rot_b.z.to_bits());
    assert_eq!(rot_a.w.to_bits(), rot_b.w.to_bits());
}

//Prueba I7 (PLAN.md §9): benchmark de rendimiento (< 2.5 ms por frame de 60 FPS con 3 cuerpos aero + viento + paracaídas + Rapier a 240 Hz)
#[test]
fn i7_performance_benchmark_three_aero_bodies_parachute_wind_240hz_under_2_5ms() {
    let mut sim = vehicles::new_mars2020_simulation(presets::mars_jezero(), 777);
    //Fija mínimo 2 sub-steps por tick base de 120 Hz => 240 Hz internos (4 sub-steps por frame de 60 FPS)
    sim.set_min_substeps(2);

    let pos1 = Vec3Local::new(0.0, 9_500.0, 0.0);
    let vel1 = Vec3Local::new(140.0, -220.0, 15.0);
    let rot1 = build_trimmed_entry_orientation(pos1, vel1, -12.0, 15.0);
    vehicles::spawn_mars2020_entry_capsule(&mut sim, pos1, vel1, rot1, true);
    sim.deploy_parachute();
    sim.jettison_secondary_aero();

    //Añade tercer cuerpo aerodinámico independiente (ej. etapa de crucero / masa de balanceo con malla 3D completa)
    let pos3 = Vec3Local::new(-120.0, 9_850.0, 65.0);
    let vel3 = Vec3Local::new(155.0, -210.0, 10.0);
    vehicles::spawn_mars2020_entry_capsule(&mut sim, pos3, vel3, rot1, false);
    assert_eq!(sim.aero_bodies.len(), 3);

    //Calentamiento de cachés
    for _ in 0..15 {
        sim.step(1.0 / 60.0);
    }

    const BENCH_FRAMES: u32 = 120;
    let t0 = Instant::now();
    for _ in 0..BENCH_FRAMES {
        sim.step(1.0 / 60.0);
    }
    let elapsed = t0.elapsed();
    let avg_ms_per_frame = (elapsed.as_secs_f64() * 1_000.0) / (BENCH_FRAMES as f64);

    assert!(
        avg_ms_per_frame < 2.5,
        "tiempo promedio por frame de 60 FPS excedió 2.5 ms: {avg_ms_per_frame:.3} ms"
    );
}
