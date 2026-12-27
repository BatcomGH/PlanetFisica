//Cargador de vehículo Mars 2020 respaldado 100% por assets/vehicles/mars2020.json (VehicleBlueprint).

use std::sync::OnceLock;

use fsw_missions::frames::Vec3Local as FswVec3Local;
use fsw_missions::mars2020::trn::TrnHazardMap;
use fsw_missions::mars2020::{
    compute_mars2020_ei_initial_state, FswRom, Mars2020Fsw, Mars2020Gnc, MARS2020_EI_FPA_DEG,
    MARS2020_EI_GROUND_RANGE_M, MARS2020_EI_INITIAL_SPIN_RAD_S,
};
use physics_core::aero::damping::PitchDampingModel;
use physics_core::aero::mesh_soa::AeroMeshSoa;
use physics_core::aero::parachute::SupersonicParachute;
use physics_core::blueprint::VehicleBlueprint;
use physics_core::gnc::SensorSuiteConfig;
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use physics_core::physics::{
    AeroJettisonSpec, ParachuteDeploySpec, PhysicsSimulation, PoweredStageSpec,
    SuspendedVehicleSpec,
};
use physics_core::planet::PlanetConfig;
use physics_core::propulsion::blowdown::{PropellantTankBank, PROPELLANT_TANK_COUNT};
use physics_core::propulsion::tethers::TetherSpec;
use physics_core::propulsion::{
    PropulsionConfig, PropulsionSystem, TorqueRcs, MAX_AUX_THRUSTERS, MAX_MAIN_ENGINES,
};
use physics_core::terrain::terramechanics::{WheeledVehicleConfig, SUSPENSION_WHEEL_COUNT};
use physics_core::thermal::ablation::AblativeMaterial;
use physics_core::thermal::materials::ThermalMaterial;

//Fuente JSON única de verdad del vehículo Mars 2020 (cargada y validada mediante VehicleBlueprint)
pub const MARS2020_BLUEPRINT_JSON: &str = include_str!("../../../assets/vehicles/mars2020.json");

static MARS2020_BLUEPRINT: OnceLock<VehicleBlueprint> = OnceLock::new();

//Constantes de referencia pública para suites de pruebas de integración y verificación
pub const MARS2020_DIAMETER_M: f64 = 4.5;
pub const MARS2020_NOSE_RADIUS_M: f64 = 1.125;
pub const MARS2020_ENTRY_MASS_KG: f64 = 3_350.0;
pub const MARS2020_CG_AXIAL_M: f64 = -0.945;
pub const MARS2020_CG_RADIAL_TRIM_M: f64 = -0.1378;
pub const MARS2020_UHF_FREQ_HZ: f64 = 401.58e6;

pub const DGB_CANOPY_DRY_MASS_KG: f64 = 85.0;
pub const DGB_FLIGHT_LIMIT_LOAD_N: f64 = 222_000.0;

pub const HEATSHIELD_SEPARATION_IMPULSE_N_S: f64 = 770.0;
pub const HEATSHIELD_MASS_KG: f64 = 440.0;

pub const MR80B_ENGINE_COUNT: usize = MAX_MAIN_ENGINES;
pub const MR80B_MAX_THRUST_N: f64 = 3_310.0;
pub const MR80B_MIN_ACTIVE_THRUST_N: f64 = 400.0;
pub const MR80B_CANT_ANGLE_DEG: f64 = 22.5;
pub const MR80B_ISP_S: f64 = 215.0;
pub const MR80B_EXIT_AREA_M2: f64 = 0.02835;
pub const MR80B_VALVE_TAU_S: f64 = 0.022;

pub const DRCS_THRUSTER_COUNT: usize = MAX_AUX_THRUSTERS;
pub const RCS_ISP_S: f64 = 220.0;
pub const DRCS_MIN_PULSE_WIDTH_S: f64 = 0.030;
pub const DRCS_FEED_TANK_INDEX: usize = 0;

pub const SKYCRANE_DRY_MASS_KG: f64 = 1_070.0;
pub const SKYCRANE_INITIAL_PROPELLANT_KG: f64 = 400.0;

pub const BRIDLE_COUNT: usize = 3;
pub const ROVER_TOTAL_MASS_KG: f64 = 1_025.0;
pub const ROVER_WHEEL_RADIUS_M: f64 = 0.2625;
pub const ROVER_WHEEL_WIDTH_M: f64 = 0.40;
pub const ROVER_WHEEL_COUNT: usize = SUSPENSION_WHEEL_COUNT;

pub const CAPSULE_SLOT_CBM_0: usize = 2;
pub const CAPSULE_SLOT_CBM_1: usize = 3;
pub const SKYCRANE_TANK_SLOTS: [usize; PROPELLANT_TANK_COUNT] = [1, 2, 3];

const MARS2020_SENSOR_SEED_MASK: u64 = 0x5E45_0202_2020_u64;

//Devuelve el VehicleBlueprint de Mars 2020 parseado 100% desde assets/vehicles/mars2020.json
pub fn mars2020_blueprint() -> &'static VehicleBlueprint {
    MARS2020_BLUEPRINT.get_or_init(|| {
        VehicleBlueprint::from_json(MARS2020_BLUEPRINT_JSON)
            .expect("assets/vehicles/mars2020.json debe ser un VehicleBlueprint válido")
    })
}

pub fn mars2020_aeroshell(cg_body: Vec3Body, initial_wall_temp_k: f64) -> AeroMeshSoa {
    mars2020_blueprint()
        .primary_stage()
        .expect("etapa primaria Mars 2020")
        .build_aero_mesh(cg_body, Some(initial_wall_temp_k))
        .expect("malla aero generada desde blueprint")
        .expect("etapa primaria contiene sección aero")
}

pub fn mars2020_aeroshell_structural(initial_wall_temp_k: f64) -> AeroMeshSoa {
    mars2020_aeroshell(Vec3Body::zero(), initial_wall_temp_k)
}

pub fn mars2020_pitch_damping() -> PitchDampingModel {
    mars2020_blueprint()
        .primary_stage()
        .expect("etapa primaria Mars 2020")
        .build_pitch_damping()
        .expect("curva C_mq(M) válida en mars2020.json")
}

pub fn mars2020_pica() -> AblativeMaterial {
    mars2020_blueprint()
        .material(0)
        .expect("material térmico 0 presente en mars2020.json")
        .to_ablative_material()
}

pub fn mars2020_pica_thermal_material() -> ThermalMaterial {
    mars2020_blueprint()
        .material(0)
        .expect("material térmico 0 presente en mars2020.json")
        .to_thermal_material()
}

pub fn mars2020_dgb_parachute() -> SupersonicParachute {
    mars2020_blueprint()
        .primary_stage()
        .expect("etapa primaria Mars 2020")
        .parachute
        .as_ref()
        .expect("paracaídas definido en mars2020.json")
        .build_parachute()
}

pub fn mars2020_parachute_deploy_spec() -> ParachuteDeploySpec {
    mars2020_blueprint()
        .primary_stage()
        .expect("etapa primaria Mars 2020")
        .parachute
        .as_ref()
        .expect("paracaídas definido en mars2020.json")
        .build_deploy_spec()
}

pub fn mars2020_heatshield_jettison_spec() -> AeroJettisonSpec {
    mars2020_blueprint()
        .build_aero_jettison_spec()
        .expect("aero_jettison definido en mars2020.json")
}

pub fn mars2020_tanks_with_total_fuel(total_fuel_kg: f64) -> PropellantTankBank {
    mars2020_blueprint()
        .powered_stage_blueprint()
        .expect("etapa propulsada definida en mars2020.json")
        .build_tank_bank(total_fuel_kg)
        .expect("tanques válidos en mars2020.json")
}

pub fn mars2020_propulsion_config(
    cant_angle_deg: f64,
    dry_mass_kg: f64,
    initial_propellant_kg: f64,
) -> PropulsionConfig {
    mars2020_blueprint()
        .powered_stage_blueprint()
        .expect("etapa propulsada definida en mars2020.json")
        .build_propulsion_config(
            Some(cant_angle_deg),
            Some(dry_mass_kg),
            Some(initial_propellant_kg),
        )
        .expect("configuración de propulsión válida en mars2020.json")
}

pub fn mars2020_propulsion() -> PropulsionSystem {
    mars2020_blueprint()
        .powered_stage_blueprint()
        .expect("etapa propulsada definida en mars2020.json")
        .build_propulsion_system(None, None, None)
        .expect("sistema de propulsión válido en mars2020.json")
}

pub fn mars2020_propulsion_with_propellant(initial_propellant_kg: f64) -> PropulsionSystem {
    mars2020_blueprint()
        .powered_stage_blueprint()
        .expect("etapa propulsada definida en mars2020.json")
        .build_propulsion_system(None, None, Some(initial_propellant_kg))
        .expect("sistema de propulsión válido en mars2020.json")
}

pub fn mars2020_propulsion_with_cant_and_propellant(
    cant_angle_deg: f64,
    dry_mass_kg: f64,
    initial_propellant_kg: f64,
) -> PropulsionSystem {
    mars2020_blueprint()
        .powered_stage_blueprint()
        .expect("etapa propulsada definida en mars2020.json")
        .build_propulsion_system(
            Some(cant_angle_deg),
            Some(dry_mass_kg),
            Some(initial_propellant_kg),
        )
        .expect("sistema de propulsión válido en mars2020.json")
}

pub fn mars2020_backshell_rcs() -> TorqueRcs {
    mars2020_blueprint()
        .primary_stage()
        .expect("etapa primaria Mars 2020")
        .torque_rcs
        .as_ref()
        .expect("torque_rcs definido en mars2020.json")
        .to_torque_rcs()
}

pub fn mars2020_tether_specs(initial_length_m: f64) -> [TetherSpec; BRIDLE_COUNT] {
    let vec_specs = mars2020_blueprint()
        .suspended_vehicle_blueprint()
        .expect("vehículo suspendido definido en mars2020.json")
        .build_tether_specs(Some(initial_length_m))
        .expect("cables válidos en mars2020.json");
    let mut specs = [TetherSpec::inactive(); BRIDLE_COUNT];
    for (dst, src) in specs.iter_mut().zip(vec_specs.iter()) {
        *dst = *src;
    }
    specs
}

pub fn mars2020_rover_config() -> WheeledVehicleConfig {
    mars2020_blueprint()
        .suspended_vehicle_blueprint()
        .expect("vehículo suspendido definido en mars2020.json")
        .vehicle
        .to_config()
}

pub fn mars2020_powered_stage_spec(initial_propellant_kg: f64) -> PoweredStageSpec {
    mars2020_blueprint()
        .powered_stage_blueprint()
        .expect("etapa propulsada definida en mars2020.json")
        .build_stage_spec(Some(initial_propellant_kg))
        .expect("etapa propulsada válida en mars2020.json")
}

pub fn mars2020_suspended_rover_spec() -> SuspendedVehicleSpec {
    mars2020_blueprint()
        .suspended_vehicle_blueprint()
        .expect("vehículo suspendido definido en mars2020.json")
        .build_spec()
        .expect("especificación de vehículo suspendido válida en mars2020.json")
}

//Crea una simulación física universal cargada íntegramente desde assets/vehicles/mars2020.json
pub fn new_mars2020_simulation(planet: PlanetConfig, seed: u64) -> PhysicsSimulation {
    mars2020_blueprint()
        .build_simulation(planet, seed)
        .expect("construcción de PhysicsSimulation desde mars2020.json")
}

//Inserta la cápsula de entrada Mars 2020 con CG fijo desde el VehicleBlueprint
pub fn spawn_mars2020_entry_capsule(
    sim: &mut PhysicsSimulation,
    pos_local: Vec3Local,
    vel_local: Vec3Local,
    orientation: QuatBodyToLocal,
    with_trimmed_cg: bool,
) -> usize {
    mars2020_blueprint()
        .spawn_primary_stage_fixed_cg(sim, pos_local, vel_local, orientation, with_trimmed_cg)
        .expect("spawn de etapa primaria con CG fijo desde mars2020.json")
}

//Inserta la cápsula Mars 2020 con lastres discretos reales (2 CBMs + 6 EBMs) desde el VehicleBlueprint
pub fn spawn_mars2020_ballast_capsule(
    sim: &mut PhysicsSimulation,
    pos_local: Vec3Local,
    vel_local: Vec3Local,
    orientation: QuatBodyToLocal,
    include_cbms: bool,
) -> usize {
    let disabled: &[usize] = if include_cbms {
        &[]
    } else {
        &[CAPSULE_SLOT_CBM_0, CAPSULE_SLOT_CBM_1]
    };
    mars2020_blueprint()
        .spawn_primary_stage_with_submasses(sim, pos_local, vel_local, orientation, disabled)
        .expect("spawn de etapa primaria con submasas desde mars2020.json")
}

//Instancia directamente el conjunto acoplado Skycrane + 3 bridas + Rover desde el VehicleBlueprint
pub fn spawn_skycrane_and_rover(
    sim: &mut PhysicsSimulation,
    skycrane_pos_local: Vec3Local,
    initial_vel: Vec3Local,
) {
    spawn_skycrane_and_rover_with_propellant(
        sim,
        skycrane_pos_local,
        initial_vel,
        SKYCRANE_INITIAL_PROPELLANT_KG,
    );
}

pub fn spawn_skycrane_and_rover_with_propellant(
    sim: &mut PhysicsSimulation,
    skycrane_pos_local: Vec3Local,
    initial_vel: Vec3Local,
    initial_propellant_kg: f64,
) {
    let stage_spec = mars2020_powered_stage_spec(initial_propellant_kg);
    let rover_spec = mars2020_suspended_rover_spec();
    sim.spawn_powered_stage_direct(
        skycrane_pos_local,
        initial_vel,
        stage_spec,
        Some(rover_spec),
        true,
    );
}

//Construye la ROM de vuelo Mars 2020 muestreando el DEM orbital previo al lanzamiento sin acoplar TerrainDem al FSW
pub fn build_mars2020_rom_from_dem(dem: Option<&physics_core::terrain::TerrainDem>) -> FswRom {
    match dem {
        Some(d) => {
            let map = TrnHazardMap::from_sampler(0.0, 0.0, |x, z| {
                let (h, n, soil) = d.sample_height_normal_soil(x, z);
                (h, [n.x(), n.y(), n.z()], soil.to_material_id())
            });
            FswRom::mars2020_with_hazard_map(map)
        }
        None => FswRom::mars2020_flat(),
    }
}

//Inicializa la cápsula en EI desde el VehicleBlueprint y construye Mars2020Fsw acoplada al sintetizador
pub fn spawn_mars2020_autonomous_edl(
    sim: &mut PhysicsSimulation,
    seed: u64,
    initial_nav_pos_err_m: [f64; 2],
    noise_scale: f64,
) -> (usize, Mars2020Fsw) {
    let (pos_ei_fsw, vel_ei_fsw, rot_ei_fsw) =
        compute_mars2020_ei_initial_state(MARS2020_EI_GROUND_RANGE_M, MARS2020_EI_FPA_DEG);
    let p_arr = pos_ei_fsw.to_array();
    let v_arr = vel_ei_fsw.to_array();
    let q_arr = rot_ei_fsw.to_xyzw();

    let pos_ei = Vec3Local::new(p_arr[0], p_arr[1], p_arr[2]);
    let vel_ei = Vec3Local::new(v_arr[0], v_arr[1], v_arr[2]);
    let rot_ei = QuatBodyToLocal::from_glam(
        rapier3d_f64::prelude::Rotation::from_xyzw(q_arr[0], q_arr[1], q_arr[2], q_arr[3])
            .normalize(),
    );

    let p_idx = spawn_mars2020_ballast_capsule(sim, pos_ei, vel_ei, rot_ei, true);

    let h = sim.aero_bodies[p_idx].handle;
    let spin_world =
        rot_ei.body_to_local(Vec3Body::new(MARS2020_EI_INITIAL_SPIN_RAD_S, 0.0, 0.0));
    sim.world.bodies[h].set_angvel(spin_world.to_glam(), true);

    let init_est_pos = FswVec3Local::new(
        pos_ei_fsw.x() + initial_nav_pos_err_m[0],
        pos_ei_fsw.y(),
        pos_ei_fsw.z() + initial_nav_pos_err_m[1],
    );
    let rom = build_mars2020_rom_from_dem(sim.terrain.as_ref());
    let gnc = Mars2020Gnc::new_at_ei(init_est_pos, vel_ei_fsw, rot_ei_fsw, rom);
    sim.enable_sensor_synthesizer(
        seed ^ MARS2020_SENSOR_SEED_MASK,
        SensorSuiteConfig::standard(noise_scale),
    );
    (p_idx, gnc)
}
