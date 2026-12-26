//Pruebas unitarias e integración de la Fase G0: PlanetConfig, LUTs dinámicas, gravedad J2 y 4 presets.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use physics_core::aero::regimes::rayleigh_pitot_cp_max_exact;
use physics_core::aero::{AeroBodyKinematics, AeroSolver};
use physics_core::atmosphere::sample_atmosphere;
use physics_core::config::DEFAULT_INITIAL_WALL_TEMP_K;
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use physics_core::planet::{
    PlanetConfig, ATMO_LUT_LEN, CP_MAX_LUT_LEN, SAHA_P_LEN, SAHA_T_LEN,
};
use physics_core::terrain::SoilClass;
use physics_core::thermal::ThermalSolver;
use wasm_app::presets::{self, EARTH_J2, MARS_J2, MOON_J2, TITAN_J2};
use wasm_app::vehicles::{
    self, MARS2020_DIAMETER_M, MARS2020_ENTRY_MASS_KG, MARS2020_NOSE_RADIUS_M,
    MARS2020_UHF_FREQ_HZ,
};

struct CountingAlloc;

thread_local! {
    static TRACK: Cell<bool> = const { Cell::new(false) };
    static ALLOCS: Cell<usize> = const { Cell::new(0) };
    static BYTES: Cell<usize> = const { Cell::new(0) };
}

unsafe impl GlobalAlloc for CountingAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        TRACK.with(|f| {
            if f.get() {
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
static GLOBAL: CountingAlloc = CountingAlloc;

fn measure_allocs<F: FnOnce()>(f: F) -> (usize, usize) {
    ALLOCS.with(|c| c.set(0));
    BYTES.with(|b| b.set(0));
    TRACK.with(|t| t.set(true));
    f();
    TRACK.with(|t| t.set(false));
    (ALLOCS.with(|c| c.get()), BYTES.with(|b| b.get()))
}

#[test]
fn g0_four_planetary_presets_match_physical_reference_values() {
    let mars = presets::mars_jezero();
    let earth = presets::earth_us76();
    let moon = presets::moon_vacuum();
    let titan = presets::titan_huygens();

    //Verifica dimensiones fijas de LUTs en memoria
    assert_eq!(mars.lut_temp.len(), ATMO_LUT_LEN);
    assert_eq!(mars.lut_cp_max.len(), CP_MAX_LUT_LEN);
    assert_eq!(mars.saha_ne_lut.len(), SAHA_T_LEN * SAHA_P_LEN);

    //1. Marte Jezero: datum MOLA exacto y gamma CO2
    let m_datum = sample_atmosphere(&mars, 0.0, MARS2020_DIAMETER_M);
    assert!((m_datum.temperature_k - 223.36).abs() < 1e-12);
    assert!((m_datum.pressure_pa - 585.6).abs() < 1e-12);
    assert!((m_datum.density_kg_m3 - 0.01374).abs() < 1e-12);
    assert!((m_datum.gravity_m_s2 - 3.727_88).abs() < 0.01);
    assert!(mars.has_atmosphere);

    //2. Tierra US76: nivel del mar estándar (288.15 K, 101325 Pa, ~1.225 kg/m^3, a ~340.3 m/s)
    let e_sea = sample_atmosphere(&earth, 0.0, MARS2020_DIAMETER_M);
    assert!((e_sea.temperature_k - 288.15).abs() < 1e-9);
    assert!((e_sea.pressure_pa - 101_325.0).abs() < 1e-6);
    assert!((e_sea.density_kg_m3 - 1.2250).abs() < 0.001);
    assert!((e_sea.speed_of_sound_m_s - 340.294).abs() < 0.1);
    assert!((e_sea.gravity_m_s2 - 9.82).abs() < 0.03);
    assert_eq!(earth.j2, EARTH_J2);
    assert!(earth.has_atmosphere);
    //Tropopausa isotérmica US76 (11-20 km geopotenciales -> 216.65 K exactos en 12 km geométricos)
    let e_12km = sample_atmosphere(&earth, 12_000.0, MARS2020_DIAMETER_M);
    assert!((e_12km.temperature_k - 216.65).abs() < 1e-9);

    //3. Luna vacío: has_atmosphere=false, densidad y presión exactamente 0.0, g ~ 1.625 m/s^2
    let l_surf = sample_atmosphere(&moon, 0.0, MARS2020_DIAMETER_M);
    assert!(!moon.has_atmosphere);
    assert_eq!(l_surf.density_kg_m3, 0.0);
    assert_eq!(l_surf.pressure_pa, 0.0);
    assert_eq!(l_surf.dynamic_viscosity_pa_s, 0.0);
    assert!((l_surf.gravity_m_s2 - 1.625).abs() < 0.01);
    assert_eq!(moon.j2, MOON_J2);
    assert_eq!(moon.eval_cp_max(20.0), 0.0);
    assert_eq!(moon.lookup_saha_ne_m3(6_000.0, 10_000.0), 0.0);

    //4. Titán Huygens: criogénico denso (~93.65 K, 146.7 kPa, rho ~ 5.4 kg/m^3, g ~ 1.35 m/s^2)
    let t_surf = sample_atmosphere(&titan, 0.0, MARS2020_DIAMETER_M);
    assert!(titan.has_atmosphere);
    assert!((t_surf.temperature_k - 93.65).abs() < 1e-9);
    assert!((t_surf.pressure_pa - 146_700.0).abs() < 1e-6);
    assert!(t_surf.density_kg_m3 > 5.0 && t_surf.density_kg_m3 < 5.8);
    assert!((t_surf.gravity_m_s2 - 1.354).abs() < 0.01);
    assert_eq!(titan.j2, TITAN_J2);
    //Presión estrictamente decreciente hasta > 500 km en Titán
    let t_high = sample_atmosphere(&titan, 400_000.0, MARS2020_DIAMETER_M);
    assert!(t_high.pressure_pa < t_surf.pressure_pa * 1e-4 && t_high.pressure_pa > 0.0);

    //Verifica que Cp_max(M=20) se precalcula con el gamma propio de cada planeta (CO2 1.294 vs aire 1.40)
    let cp_mars_m20 = mars.eval_cp_max(20.0);
    let cp_earth_m20 = earth.eval_cp_max(20.0);
    assert!((cp_mars_m20 - rayleigh_pitot_cp_max_exact(20.0, mars.gamma)).abs() < 1e-5);
    assert!((cp_earth_m20 - rayleigh_pitot_cp_max_exact(20.0, earth.gamma)).abs() < 1e-5);
    assert!(
        cp_mars_m20 > cp_earth_m20 + 0.02,
        "Cp_max(M=20) debe ser mayor en CO2 (gamma=1.294) que en N2/O2 (gamma=1.40)"
    );

    //Verifica que Saha 2D produce ionización no nula en planetas con atmósfera a T=7000 K
    assert!(mars.lookup_saha_ne_m3(7_000.0, 20_000.0) > 1e16);
    assert!(earth.lookup_saha_ne_m3(7_000.0, 20_000.0) > 1e14);
    assert!(titan.lookup_saha_ne_m3(7_000.0, 20_000.0) > 1e14);
    assert!(mars.lookup_saha_ne_m3(7_000.0, 20_000.0) > earth.lookup_saha_ne_m3(7_000.0, 20_000.0));
}

#[test]
fn g0_j2_gravity_matches_exact_harmonic_formula_in_mcmf_and_local() {
    let earth = presets::earth_us76();
    let r = earth.r_eq;
    let g_spherical = earth.mu / (r * r);

    //1. En el ecuador (z = 0): g_r = -(mu / r^2) * (1 + 1.5 * J2)
    let g_eq = earth.gravity_mcmf([r, 0.0, 0.0]);
    let expected_eq = -g_spherical * (1.0 + 1.5 * EARTH_J2);
    assert!((g_eq[0] - expected_eq).abs() < 1e-12);
    assert!(g_eq[1].abs() < 1e-15 && g_eq[2].abs() < 1e-15);

    //2. En el polo norte (z = r): g_z = -(mu / r^2) * (1 - 3 * J2)
    let g_pole = earth.gravity_mcmf([0.0, 0.0, r]);
    let expected_pole = -g_spherical * (1.0 - 3.0 * EARTH_J2);
    assert!((g_pole[2] - expected_pole).abs() < 1e-12);
    assert!(g_pole[0].abs() < 1e-15 && g_pole[1].abs() < 1e-15);

    //3. Latitud intermedia arbitraria: invariancia de magnitud entre MCMF y LOCAL en r = r_landing
    let mars_j2 = presets::mars_jezero_j2();
    assert_eq!(mars_j2.j2, MARS_J2);
    let r_site = mars_j2.landing_radius_m();
    let lat = 18.4447_f64.to_radians();
    let g_mcmf_site = mars_j2.gravity_mcmf([r_site * lat.cos(), 0.0, r_site * lat.sin()]);
    let mag_mcmf =
        (g_mcmf_site[0].powi(2) + g_mcmf_site[1].powi(2) + g_mcmf_site[2].powi(2)).sqrt();

    let (g_local_site, alt_mola) = mars_j2.gravity_local(Vec3Local::zero());
    assert!((alt_mola - mars_j2.landing_elev_m).abs() < 1e-9);
    assert!(
        (g_local_site.norm() - mag_mcmf).abs() < 1e-12,
        "divergencia J2 entre MCMF y LOCAL: local={}, mcmf={}",
        g_local_site.norm(),
        mag_mcmf
    );
    //Con J2 != 0 en latitud 18.44° debe aparecer pequeña componente tangencial meridional (sur/norte)
    assert!(g_local_site.z().abs() > 1e-4);

    //4. Con j2 = 0.0, gravedad es estrictamente radial pura
    let mars_sph = presets::mars_jezero();
    assert_eq!(mars_sph.j2, 0.0);
    let (g_sph_local, _) = mars_sph.gravity_local(Vec3Local::zero());
    assert_eq!(g_sph_local.x(), 0.0);
    assert_eq!(g_sph_local.z(), 0.0);
}

#[test]
fn g0_moon_vacuum_executes_with_zero_drag_zero_heating_and_lunar_gravity() {
    let moon = presets::moon_vacuum();
    let mut sim = vehicles::new_mars2020_simulation(moon.clone(), 0xA901_1011);
    sim.rcs.enabled = false;

    let pos_init = Vec3Local::new(0.0, 50_000.0, 0.0);
    let vel_init = Vec3Local::new(2_400.0, -350.0, 0.0);
    let idx = vehicles::spawn_mars2020_entry_capsule(
        &mut sim,
        pos_init,
        vel_init,
        QuatBodyToLocal::identity(),
        true,
    );
    let handle = sim.aero_bodies[idx].handle;

    //Comprueba durante 10 segundos de vuelo hipersónico sobre la Luna
    for _ in 0..(10 * 60) {
        sim.step(1.0 / 60.0);

        let aero = sim.aero_bodies[idx].last_aero;
        let thermal = sim.aero_bodies[idx]
            .last_thermal
            .expect("solver térmico presente");

        assert_eq!(aero.force_local.norm(), 0.0, "drag no nulo en moon_vacuum");
        assert_eq!(aero.torque_local.norm(), 0.0, "torque aero no nulo en moon_vacuum");
        assert_eq!(aero.dynamic_pressure_pa, 0.0);
        assert_eq!(aero.mach, 0.0);

        assert_eq!(
            thermal.stagnation_conv_flux_w_m2, 0.0,
            "calentamiento convectivo no nulo en moon_vacuum"
        );
        assert_eq!(
            thermal.stagnation_rad_flux_w_m2, 0.0,
            "calentamiento radiativo no nulo en moon_vacuum"
        );
        assert_eq!(thermal.step_ablated_mass_kg, 0.0);
        assert!(!thermal.plasma.rf_blackout);
        assert_eq!(thermal.plasma.electron_density_m3, 0.0);

        assert_eq!(sim.summary.stag_heat_flux_w_m2, 0.0);
        assert_eq!(sim.summary.wind_x_m_s, 0.0);
        assert_eq!(sim.summary.wind_z_m_s, 0.0);
        assert!(!sim.summary.rf_blackout);
    }

    //Verifica aceleración gravitacional lunar (~1.53 m/s^2 a ~46 km de altitud lunar)
    let pos_now = Vec3Local::from_glam(sim.world.bodies[handle].translation());
    let (g_expected, _) = moon.gravity_local(pos_now);
    assert!(
        (sim.summary.gravity_m_s2 - g_expected.norm()).abs() < 1e-3,
        "gravedad lunar inconsistente: sim={}, expected={}",
        sim.summary.gravity_m_s2,
        g_expected.norm()
    );
    assert!(
        sim.summary.gravity_m_s2 > 1.4 && sim.summary.gravity_m_s2 < 1.7,
        "gravedad lunar fuera de rango físico: {}",
        sim.summary.gravity_m_s2
    );
}

#[test]
fn g0_cross_planet_aero_thermal_differs_physically_and_is_zero_alloc() {
    let mars = presets::mars_jezero();
    let earth = presets::earth_us76();
    let titan = presets::titan_huygens();
    let moon = presets::moon_vacuum();

    let eval_planet = |planet: &PlanetConfig, altitude_m: f64, speed_m_s: f64| -> (f64, f64) {
        let solver = AeroSolver::from_planet_with_damping(planet, vehicles::mars2020_pitch_damping());
        let mut thermal = ThermalSolver::from_planet(
            planet,
            vehicles::mars2020_pica(),
            MARS2020_NOSE_RADIUS_M,
            MARS2020_ENTRY_MASS_KG,
            120.0,
            MARS2020_UHF_FREQ_HZ,
        );
        let mut mesh = vehicles::mars2020_aeroshell(
            Vec3Body::new(-0.945, 0.0, -0.1378),
            DEFAULT_INITIAL_WALL_TEMP_K,
        );
        let kin = AeroBodyKinematics {
            orientation: QuatBodyToLocal::identity(),
            velocity_cg_local: Vec3Local::new(speed_m_s, 0.0, 0.0),
            wind_local: Vec3Local::zero(),
            omega_body: Vec3Body::zero(),
        };

        let mut last_drag = 0.0;
        let mut last_q = 0.0;
        let (allocs, bytes) = measure_allocs(|| {
            for _ in 0..30 {
                let atmo = sample_atmosphere(planet, altitude_m, mesh.ref_length_m());
                let a_out = solver.evaluate(&mesh, &atmo, &kin);
                let t_out = thermal.step(&mut mesh, &atmo, &kin, 1.0 / 120.0);
                last_drag = -a_out.force_body.x();
                last_q = t_out.stagnation_conv_flux_w_m2;
            }
        });
        assert_eq!(allocs, 0, "hot path G0 asignó {allocs} veces ({bytes} B)");
        assert_eq!(bytes, 0);
        (last_drag, last_q)
    };

    let (drag_mars, q_mars) = eval_planet(&mars, 40_000.0, 4_500.0);
    let (drag_earth, q_earth) = eval_planet(&earth, 40_000.0, 4_500.0);
    let (drag_titan, q_titan) = eval_planet(&titan, 180_000.0, 4_500.0);
    let (drag_moon, q_moon) = eval_planet(&moon, 40_000.0, 4_500.0);

    assert!(drag_mars > 0.0 && q_mars > 0.0);
    assert!(drag_earth > drag_mars * 5.0 && q_earth > q_mars);
    assert!(drag_titan > 0.0 && q_titan > 0.0);
    assert_eq!(drag_moon, 0.0);
    assert_eq!(q_moon, 0.0);
}

#[test]
fn g0b_mars_jezero_sweep_wind_and_height_grid_dem_preserve_exact_physics() {
    let mars = presets::mars_jezero();
    let mut h = -3_000.0;
    let mut prev = sample_atmosphere(&mars, h, MARS2020_DIAMETER_M);
    while h <= 130_000.0 {
        let cur = sample_atmosphere(&mars, h, MARS2020_DIAMETER_M);
        assert!(cur.temperature_k.is_finite() && cur.temperature_k >= 130.0);
        assert!(cur.pressure_pa.is_finite() && cur.pressure_pa > 0.0);
        assert!(cur.density_kg_m3.is_finite() && cur.density_kg_m3 > 0.0);
        if h > -3_000.0 {
            assert!(cur.pressure_pa <= prev.pressure_pa);
            assert!((cur.temperature_k - prev.temperature_k).abs() / prev.temperature_k < 0.005);
            assert!((cur.pressure_pa - prev.pressure_pa).abs() / prev.pressure_pa < 0.005);
            assert!((cur.density_kg_m3 - prev.density_kg_m3).abs() / prev.density_kg_m3 < 0.005);
        }
        prev = cur;
        h += 10.0;
    }

    //Verifica reversión zonal del perfil de viento de Jezero cargado vía WindProfile
    let low = mars.wind_profile.sample_mean_shear(-2_000.0);
    let high = mars.wind_profile.sample_mean_shear(2_000.0);
    assert!(low.x() < -5.0 && high.x() > 4.0);

    //Verifica construcción de Jezero a través de TerrainDem::from_height_grid
    let grid_dem = presets::jezero_height_grid_dem(65, 65, 2_560.0);
    let proc_dem = presets::jezero_terrain_dem();
    assert!((grid_dem.sample_height(0.0, 0.0) - proc_dem.sample_height(0.0, 0.0)).abs() < 1e-9);
    assert_eq!(grid_dem.sample_soil(-1_050.0, 780.0), SoilClass::LooseSand);
    assert_eq!(grid_dem.sample_soil(0.0, 0.0), SoilClass::CompactedRegolith);
}
