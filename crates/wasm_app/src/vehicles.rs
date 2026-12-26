//Definición física completa del vehículo Mars 2020 (aeroshell, PICA, DGB, MR-80B/MR-107U, Skycrane y Rover).

use core::f64::consts::{FRAC_PI_4, PI};

use rapier3d_f64::prelude::*;

use fsw_missions::frames::Vec3Local as FswVec3Local;
use fsw_missions::mars2020::trn::TrnHazardMap;
use fsw_missions::mars2020::{
    compute_mars2020_ei_initial_state, FswRom, Mars2020Fsw, Mars2020Gnc, MARS2020_EI_FPA_DEG,
    MARS2020_EI_GROUND_RANGE_M, MARS2020_EI_INITIAL_SPIN_RAD_S,
};
use physics_core::aero::damping::PitchDampingModel;
use physics_core::aero::mesh_soa::{AeroMeshSoa, SphereConeParams};
use physics_core::aero::parachute::{ParachuteConfig, SupersonicParachute};
use physics_core::config::DEFAULT_INITIAL_WALL_TEMP_K;
use physics_core::gnc::{body_x_to_y_mount_quat, SensorSuiteConfig};
use physics_core::mass::sloshing::SloshAxisFrame;
use physics_core::mass::steiner::SubMass;
use physics_core::mass::MassPropertiesManager;
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use physics_core::physics::{
    AeroBodySpawnConfig, AeroJettisonSpec, BallastGroupSpec, ParachuteDeploySpec,
    PhysicsSimulation, PoweredStageSpec, SuspendedVehicleSpec, GROUP_EJECTED_FRAGMENT,
    GROUP_PRIMARY_CRAFT, GROUP_TERRAIN, SUSPENDED_TETHER_PYRO_MASK,
};
use physics_core::planet::PlanetConfig;
use physics_core::propulsion::blowdown::{
    PolytropicTank, PropellantTankBank, PROPELLANT_TANK_COUNT,
};
use physics_core::propulsion::tethers::TetherSpec;
use physics_core::propulsion::{
    AuxThrusterSpec, MainEngineSpec, PropulsionConfig, PropulsionSystem, TorqueRcs,
    MAX_AUX_THRUSTERS, MAX_MAIN_ENGINES,
};
use physics_core::terrain::terramechanics::{WheeledVehicleConfig, SUSPENSION_WHEEL_COUNT};
use physics_core::thermal::ablation::AblativeMaterial;
use physics_core::thermal::materials::ThermalMaterial;
use physics_core::thermal::ThermalSolver;

//Geometría y masa del aeroshell Mars 2020 (70° sphere-cone)
pub const MARS2020_DIAMETER_M: f64 = 4.5;
pub const MARS2020_RADIUS_M: f64 = MARS2020_DIAMETER_M * 0.5;
pub const MARS2020_REF_AREA_M2: f64 = PI * MARS2020_RADIUS_M * MARS2020_RADIUS_M;
pub const MARS2020_NOSE_RADIUS_M: f64 = 1.125;
pub const MARS2020_HALF_CONE_DEG: f64 = 70.0;
pub const MARS2020_TOTAL_LENGTH_M: f64 = 2.90;
pub const MARS2020_AFT_CAP_RADIUS_M: f64 = 0.45;
pub const MARS2020_ENTRY_MASS_KG: f64 = 3_350.0;
pub const MARS2020_CG_AXIAL_M: f64 = -0.945;
pub const MARS2020_CG_RADIAL_TRIM_M: f64 = -0.1378;
pub const MARS2020_UHF_FREQ_HZ: f64 = 401.58e6;

//Material ablativo PICA del escudo térmico frontal
pub const PICA_DENSITY_KG_M3: f64 = 270.0;
pub const PICA_EMISSIVITY: f64 = 0.85;
pub const PICA_THERMAL_CAP_J_M2_K: f64 = 1_300.0;
pub const PICA_PYROLYSIS_TEMP_K: f64 = 1_400.0;
pub const PICA_HEAT_OF_ABLATION_J_KG: f64 = 1.8e7;
pub const PICA_ABLATION_RATE_COEFF: f64 = 4.0e-8;
pub const PICA_FAIL_TEMP_K: f64 = 3_000.0;
pub const PICA_THICKNESS_M: f64 = 0.032;

//Curva C_mq(M) de cápsula roma de 70° (Viking / MSL / Mars 2020)
const CMQ_MACH_KNOTS: [f64; 11] = [0.0, 0.6, 0.9, 1.2, 1.6, 2.0, 2.5, 3.5, 5.0, 10.0, 35.0];
const CMQ_VALUES: [f64; 11] = [
    -0.05, -0.02, 0.03, 0.10, 0.12, 0.05, -0.04, -0.12, -0.16, -0.18, -0.19,
];

//Parámetros físicos del paracaídas supersónico Disk-Gap-Band (DGB)
pub const DGB_NOMINAL_DIAMETER_M: f64 = 21.5;
pub const DGB_FULL_AREA_M2: f64 =
    PI * (DGB_NOMINAL_DIAMETER_M * 0.5) * (DGB_NOMINAL_DIAMETER_M * 0.5);
pub const DGB_CANOPY_DRY_MASS_KG: f64 = 85.0;
pub const DGB_TOTAL_LINE_LENGTH_M: f64 = 45.6;
pub const DGB_MORTAR_EJECTION_SPEED_M_S: f64 = 46.7;
pub const DGB_FLIGHT_LIMIT_LOAD_N: f64 = 222_000.0;

const DGB_CD_MACH_KNOTS: [f64; 7] = [0.0, 0.7, 0.95, 1.2, 1.5, 1.8, 3.0];
const DGB_CD_VALUES: [f64; 7] = [0.62, 0.61, 0.56, 0.49, 0.44, 0.42, 0.40];

//Separaciones pirotécnicas y masas estructurales de etapa
pub const HEATSHIELD_SEPARATION_IMPULSE_N_S: f64 = 770.0;
pub const HEATSHIELD_MASS_KG: f64 = 440.0;
pub const BACKSHELL_MASS_KG: f64 = 349.0;

//Propulsión Skycrane: 8 motores Aerojet Rocketdyne MR-80B (MLE) y 8 DRCS MR-107U
pub const MR80B_ENGINE_COUNT: usize = MAX_MAIN_ENGINES;
pub const MR80B_MAX_THRUST_N: f64 = 3_310.0;
pub const MR80B_MIN_ACTIVE_THRUST_N: f64 = 400.0;
pub const MR80B_MIN_THROTTLE: f64 = MR80B_MIN_ACTIVE_THRUST_N / MR80B_MAX_THRUST_N;
pub const MR80B_CANT_ANGLE_DEG: f64 = 22.5;
pub const MR80B_ISP_S: f64 = 215.0;
pub const MR80B_EXIT_AREA_M2: f64 = 0.02835;
pub const MR80B_VALVE_TAU_S: f64 = 0.022;

pub const DRCS_THRUSTER_COUNT: usize = MAX_AUX_THRUSTERS;
pub const RCS_THRUSTER_FORCE_N: f64 = 300.0;
pub const RCS_ISP_S: f64 = 220.0;
pub const DRCS_EXIT_AREA_M2: f64 = 0.00152;
pub const DRCS_MIN_PULSE_WIDTH_S: f64 = 0.030;
pub const BACKSHELL_RCS_INITIAL_FUEL_KG: f64 = 70.0;

pub const SKYCRANE_DRY_MASS_KG: f64 = 1_070.0;
pub const SKYCRANE_INITIAL_PROPELLANT_KG: f64 = 400.0;

//Tanques esféricos de hidracina presurizados con helio
pub const DRCS_FEED_TANK_INDEX: usize = 0;
pub const HYDRAZINE_DENSITY_KG_M3: f64 = 1_004.0;
pub const HELIUM_POLYTROPIC_K: f64 = 1.48;
pub const MARS2020_TANK_INITIAL_PRESSURE_PA: f64 = 2.80e6;
pub const MARS2020_TANK_VOLUME_M3: f64 = 0.195;
pub const MARS2020_TANK_RADIUS_M: f64 = 0.360;

pub const MARS2020_TANK_POSITIONS_BODY: [Vec3Body; PROPELLANT_TANK_COUNT] = [
    Vec3Body::new(0.88, 0.05, 0.0),
    Vec3Body::new(-0.44, 0.05, 0.7621),
    Vec3Body::new(-0.44, 0.05, -0.7621),
];

//Sistema de 3 cables (bridles) de 7.6 m del Skycrane cargados como datos de TetherPool
pub const BRIDLE_COUNT: usize = 3;
pub const BRIDLE_MAX_LENGTH_M: f64 = 7.6;
pub const BRIDLE_INITIAL_LENGTH_M: f64 = 0.30;
pub const BRIDLE_PAYOUT_RATE_M_S: f64 = 0.95;
pub const BRIDLE_MAX_TENSION_N: f64 = 50_000.0;

//Parámetros del Rover Perseverance de 6 ruedas Rocker-Bogie
pub const ROVER_TOTAL_MASS_KG: f64 = 1_025.0;
pub const ROVER_CHASSIS_MASS_KG: f64 = 745.0;
pub const ROVER_ROCKER_MASS_KG: f64 = 20.0;
pub const ROVER_WHEEL_MASS_KG: f64 = 40.0;
pub const ROVER_WHEEL_RADIUS_M: f64 = 0.2625;
pub const ROVER_WHEEL_WIDTH_M: f64 = 0.40;
pub const ROVER_WHEEL_COUNT: usize = SUSPENSION_WHEEL_COUNT;
pub const ROVER_STOWED_MASS_KG: f64 = 1_025.0;

//Slots fijos de submasas en MassPropertiesManager para la cápsula y el Skycrane
pub const CAPSULE_SLOT_STRUCTURE: usize = 0;
pub const CAPSULE_SLOT_HEATSHIELD: usize = 1;
pub const CAPSULE_SLOT_CBM_0: usize = 2;
pub const CAPSULE_SLOT_CBM_1: usize = 3;
pub const CAPSULE_SLOT_EBM_FIRST: usize = 4;
pub const CAPSULE_EBM_COUNT: usize = 6;
pub const CAPSULE_CBM_MASS_KG: f64 = 75.0;
pub const CAPSULE_EBM_MASS_KG: f64 = 25.0;
pub const CAPSULE_BALLAST_RADIUS_M: f64 = 2.18;
pub const CAPSULE_BALLAST_CG_AXIAL_M: f64 = -1.94;

pub const SKYCRANE_SLOT_STRUCTURE: usize = 0;
pub const SKYCRANE_SLOT_TANK_1: usize = 1;
pub const SKYCRANE_SLOT_TANK_2: usize = 2;
pub const SKYCRANE_SLOT_TANK_3: usize = 3;
pub const SKYCRANE_SLOT_ROVER_STOWED: usize = 4;
pub const SKYCRANE_TANK_SLOTS: [usize; PROPELLANT_TANK_COUNT] = [
    SKYCRANE_SLOT_TANK_1,
    SKYCRANE_SLOT_TANK_2,
    SKYCRANE_SLOT_TANK_3,
];

const MARS2020_SENSOR_SEED_MASK: u64 = 0x5E45_0202_2020_u64;

#[inline]
pub fn mars2020_sphere_cone_params() -> SphereConeParams {
    SphereConeParams {
        nose_radius_m: MARS2020_NOSE_RADIUS_M,
        max_radius_m: MARS2020_RADIUS_M,
        half_cone_deg: MARS2020_HALF_CONE_DEG,
        total_length_m: MARS2020_TOTAL_LENGTH_M,
        aft_cap_radius_m: MARS2020_AFT_CAP_RADIUS_M,
        ref_area_m2: MARS2020_REF_AREA_M2,
        ref_length_m: MARS2020_DIAMETER_M,
    }
}

pub fn mars2020_aeroshell(cg_body: Vec3Body, initial_wall_temp_k: f64) -> AeroMeshSoa {
    AeroMeshSoa::sphere_cone(mars2020_sphere_cone_params(), cg_body, initial_wall_temp_k)
}

pub fn mars2020_aeroshell_structural(initial_wall_temp_k: f64) -> AeroMeshSoa {
    AeroMeshSoa::sphere_cone_structural(mars2020_sphere_cone_params(), initial_wall_temp_k)
}

pub fn mars2020_pitch_damping() -> PitchDampingModel {
    PitchDampingModel::from_curve_with_mach_max(&CMQ_MACH_KNOTS, &CMQ_VALUES, 12.0)
        .expect("curva C_mq(M) Mars 2020 válida")
}

#[inline]
pub const fn mars2020_pica() -> AblativeMaterial {
    AblativeMaterial {
        density_kg_m3: PICA_DENSITY_KG_M3,
        emissivity: PICA_EMISSIVITY,
        surface_heat_capacity_j_m2_k: PICA_THERMAL_CAP_J_M2_K,
        pyrolysis_temp_k: PICA_PYROLYSIS_TEMP_K,
        effective_heat_of_ablation_j_kg: PICA_HEAT_OF_ABLATION_J_KG,
        rate_coeff_kg_m2_s_k2: PICA_ABLATION_RATE_COEFF,
    }
}

#[inline]
pub const fn mars2020_pica_thermal_material() -> ThermalMaterial {
    ThermalMaterial {
        c_th: PICA_THERMAL_CAP_J_M2_K,
        emissivity: PICA_EMISSIVITY,
        t_pyro: PICA_PYROLYSIS_TEMP_K,
        q_star: PICA_HEAT_OF_ABLATION_J_KG,
        t_fail: PICA_FAIL_TEMP_K,
        density: PICA_DENSITY_KG_M3,
        thickness: PICA_THICKNESS_M,
    }
}

pub fn mars2020_dgb_parachute() -> SupersonicParachute {
    let cfg = ParachuteConfig {
        diameter_m: DGB_NOMINAL_DIAMETER_M,
        full_area_m2: DGB_FULL_AREA_M2,
        dry_mass_kg: DGB_CANOPY_DRY_MASS_KG,
        line_length_m: DGB_TOTAL_LINE_LENGTH_M,
        mortar_ejection_speed_m_s: DGB_MORTAR_EJECTION_SPEED_M_S,
        limit_load_n: DGB_FLIGHT_LIMIT_LOAD_N,
        fill_constant_n: 9.0,
        inflation_exponent: 2.0,
        added_mass_k: 0.35,
        riser_stiffness_n_m: 5.5e4,
        riser_damping_n_s_m: 4.3e2,
        deployment_bag_area_m2: 0.45,
        ultimate_load_factor: 1.35,
    };
    SupersonicParachute::new(cfg, &DGB_CD_MACH_KNOTS, &DGB_CD_VALUES)
}

pub fn mars2020_parachute_deploy_spec() -> ParachuteDeploySpec {
    ParachuteDeploySpec {
        parachute: mars2020_dgb_parachute(),
        anchor_offset_body: Vec3Body::new(-MARS2020_TOTAL_LENGTH_M, 0.0, 0.0),
        initial_wake_offset_m: 4.0,
        canopy_collider_radius_m: 1.5,
        bridle_damp_coeff: 0.045,
        bridle_damp_max_n_m_s: 3_200.0,
        bridle_damp_ref_inertia: 1_800.0,
    }
}

pub fn mars2020_heatshield_jettison_spec() -> AeroJettisonSpec {
    let hs_cg = Vec3Body::new(-0.38, 0.0, 0.0);
    AeroJettisonSpec {
        submass_slot: CAPSULE_SLOT_HEATSHIELD,
        jettison_mass_kg: HEATSHIELD_MASS_KG,
        jettison_cg_body: hs_cg,
        jettison_inertia: Vector::new(560.0, 310.0, 310.0),
        separation_impulse_n_s: HEATSHIELD_SEPARATION_IMPULSE_N_S,
        separation_axis_body: Vec3Body::new(1.0, 0.0, 0.0),
        spawn_offset_m: 0.55,
        mesh: mars2020_aeroshell(hs_cg, DEFAULT_INITIAL_WALL_TEMP_K),
        r_nose_m: MARS2020_NOSE_RADIUS_M,
        damping: PitchDampingModel::zero(),
        thermal_material: mars2020_pica_thermal_material(),
    }
}

pub fn mars2020_tanks_with_total_fuel(total_fuel_kg: f64) -> PropellantTankBank {
    let per_tank = total_fuel_kg.max(0.0) / (PROPELLANT_TANK_COUNT as f64);
    let tanks = [
        PolytropicTank::new(
            MARS2020_TANK_POSITIONS_BODY[0],
            MARS2020_TANK_RADIUS_M,
            MARS2020_TANK_VOLUME_M3,
            MARS2020_TANK_INITIAL_PRESSURE_PA,
            per_tank,
            HYDRAZINE_DENSITY_KG_M3,
            HELIUM_POLYTROPIC_K,
        ),
        PolytropicTank::new(
            MARS2020_TANK_POSITIONS_BODY[1],
            MARS2020_TANK_RADIUS_M,
            MARS2020_TANK_VOLUME_M3,
            MARS2020_TANK_INITIAL_PRESSURE_PA,
            per_tank,
            HYDRAZINE_DENSITY_KG_M3,
            HELIUM_POLYTROPIC_K,
        ),
        PolytropicTank::new(
            MARS2020_TANK_POSITIONS_BODY[2],
            MARS2020_TANK_RADIUS_M,
            MARS2020_TANK_VOLUME_M3,
            MARS2020_TANK_INITIAL_PRESSURE_PA,
            per_tank,
            HYDRAZINE_DENSITY_KG_M3,
            HELIUM_POLYTROPIC_K,
        ),
    ];
    PropellantTankBank::new(tanks, DRCS_FEED_TANK_INDEX)
}

pub fn mars2020_propulsion_config(
    cant_angle_deg: f64,
    dry_mass_kg: f64,
    initial_propellant_kg: f64,
) -> PropulsionConfig {
    let cant = cant_angle_deg.to_radians();
    let sin_c = cant.sin();
    let cos_c = cant.cos();

    let mut main_pos = [Vec3Body::zero(); MAX_MAIN_ENGINES];
    let mut main_dirs = [Vec3Body::zero(); MAX_MAIN_ENGINES];
    for pair in 0..4 {
        let base_az = FRAC_PI_4 + (pair as f64) * (2.0 * FRAC_PI_4);
        for sub in 0..2 {
            let idx = pair * 2 + sub;
            let az_offset = if sub == 0 { -0.09 } else { 0.09 };
            let az = base_az + az_offset;
            let rx = 1.42 * az.cos();
            let rz = 1.42 * az.sin();
            main_pos[idx] = Vec3Body::new(rx, 0.0, rz);
            main_dirs[idx] = Vec3Body::new(-sin_c * az.cos(), cos_c, -sin_c * az.sin());
        }
    }

    let mut aux_pos = [Vec3Body::zero(); MAX_AUX_THRUSTERS];
    let mut aux_dirs = [Vec3Body::zero(); MAX_AUX_THRUSTERS];
    let aux_cant = 35.0_f64.to_radians();
    let (sin_d, cos_d) = aux_cant.sin_cos();
    for pod in 0..4 {
        let phi = FRAC_PI_4 + (pod as f64) * (2.0 * FRAC_PI_4);
        let (sp, cp) = phi.sin_cos();
        let p_pod = Vec3Body::new(-1.15, 2.05 * cp, 2.05 * sp);
        let e_tan = Vec3Body::new(0.0, -sp, cp);

        aux_pos[pod * 2] = p_pod;
        aux_dirs[pod * 2] = Vec3Body::new(sin_d, cos_d * e_tan.y(), cos_d * e_tan.z());

        aux_pos[pod * 2 + 1] = p_pod;
        aux_dirs[pod * 2 + 1] = Vec3Body::new(sin_d, -cos_d * e_tan.y(), -cos_d * e_tan.z());
    }

    let tanks = mars2020_tanks_with_total_fuel(initial_propellant_kg);
    let dry = dry_mass_kg.max(1.0);
    let init_hover_weight_n = (dry + tanks.total_fuel_mass_kg() + ROVER_TOTAL_MASS_KG) * 3.720_76;

    PropulsionConfig {
        main_positions_body: main_pos,
        main_thrust_dirs_body: main_dirs,
        main_spec: MainEngineSpec {
            max_thrust_n: MR80B_MAX_THRUST_N,
            min_active_thrust_n: MR80B_MIN_ACTIVE_THRUST_N,
            cant_angle_deg,
            isp_s: MR80B_ISP_S,
            exit_area_m2: MR80B_EXIT_AREA_M2,
            valve_tau_s: MR80B_VALVE_TAU_S,
        },
        aux_positions_body: aux_pos,
        aux_thrust_dirs_body: aux_dirs,
        aux_spec: AuxThrusterSpec {
            max_thrust_n: RCS_THRUSTER_FORCE_N,
            isp_s: RCS_ISP_S,
            exit_area_m2: DRCS_EXIT_AREA_M2,
            min_pulse_width_s: DRCS_MIN_PULSE_WIDTH_S,
        },
        dry_mass_kg: dry,
        tanks,
        initial_hover_thrust_n: init_hover_weight_n,
    }
}

pub fn mars2020_propulsion() -> PropulsionSystem {
    mars2020_propulsion_with_propellant(SKYCRANE_INITIAL_PROPELLANT_KG)
}

pub fn mars2020_propulsion_with_propellant(initial_propellant_kg: f64) -> PropulsionSystem {
    PropulsionSystem::new(mars2020_propulsion_config(
        MR80B_CANT_ANGLE_DEG,
        SKYCRANE_DRY_MASS_KG,
        initial_propellant_kg,
    ))
}

pub fn mars2020_propulsion_with_cant_and_propellant(
    cant_angle_deg: f64,
    dry_mass_kg: f64,
    initial_propellant_kg: f64,
) -> PropulsionSystem {
    PropulsionSystem::new(mars2020_propulsion_config(
        cant_angle_deg,
        dry_mass_kg,
        initial_propellant_kg,
    ))
}

#[inline]
pub const fn mars2020_backshell_rcs() -> TorqueRcs {
    TorqueRcs::new(1_260.0, 2_520.0, BACKSHELL_RCS_INITIAL_FUEL_KG, RCS_ISP_S, 2.1)
}

//Construye las especificaciones en datos de los 3 cables de 7.6 m para cargarlos en TetherPool
pub fn mars2020_tether_specs(initial_length_m: f64) -> [TetherSpec; BRIDLE_COUNT] {
    let upper = [
        Vec3Body::new(0.0, -0.45, 0.58),
        Vec3Body::new(-0.52, -0.45, -0.38),
        Vec3Body::new(0.52, -0.45, -0.38),
    ];
    let lower = [
        Vec3Body::new(0.0, 0.52, 0.58),
        Vec3Body::new(-0.52, 0.52, -0.38),
        Vec3Body::new(0.52, 0.52, -0.38),
    ];
    let rest_len = initial_length_m.clamp(0.1, BRIDLE_MAX_LENGTH_M);
    let mut specs = [TetherSpec::inactive(); BRIDLE_COUNT];
    for i in 0..BRIDLE_COUNT {
        specs[i] = TetherSpec {
            anchor_a_body: upper[i],
            anchor_b_body: lower[i],
            rest_len,
            max_len: BRIDLE_MAX_LENGTH_M,
            reel_rate: BRIDLE_PAYOUT_RATE_M_S,
            stiffness: 9.5e4,
            damping: 6.2e3,
            max_tension_n: BRIDLE_MAX_TENSION_N,
            pyro_group_mask: SUSPENDED_TETHER_PYRO_MASK,
        };
    }
    specs
}

pub fn mars2020_rover_config() -> WheeledVehicleConfig {
    let chassis_i = Vector::new(
        (ROVER_CHASSIS_MASS_KG / 12.0) * (0.56_f64.powi(2) + 1.36_f64.powi(2)),
        (ROVER_CHASSIS_MASS_KG / 12.0) * (1.90_f64.powi(2) + 1.36_f64.powi(2)),
        (ROVER_CHASSIS_MASS_KG / 12.0) * (1.90_f64.powi(2) + 0.56_f64.powi(2)),
    );
    let side_mass_kg = ROVER_ROCKER_MASS_KG + 3.0 * ROVER_WHEEL_MASS_KG;
    let side_i = Vector::new(
        (side_mass_kg / 12.0) * (0.24_f64.powi(2) + 0.28_f64.powi(2)),
        (side_mass_kg / 12.0) * (2.10_f64.powi(2) + 0.28_f64.powi(2)),
        (side_mass_kg / 12.0) * (2.10_f64.powi(2) + 0.24_f64.powi(2)),
    );
    let side_offsets = [
        Vector::new(1.08, -0.57, 0.0),
        Vector::new(-0.08, -0.57, 0.0),
        Vector::new(-1.09, -0.57, 0.0),
    ];
    WheeledVehicleConfig {
        chassis_mass_kg: ROVER_CHASSIS_MASS_KG,
        chassis_half_extents: Vector::new(0.95, 0.28, 0.68),
        chassis_inertia: chassis_i,
        side_mass_kg,
        side_half_extents: Vector::new(1.05, 0.12, 0.14),
        side_inertia: side_i,
        left_pivot_local: Vector::new(-0.05, -0.05, -1.06),
        right_pivot_local: Vector::new(-0.05, -0.05, 1.06),
        wheel_offsets_in_side: [side_offsets, side_offsets],
        wheel_radius_m: ROVER_WHEEL_RADIUS_M,
        wheel_width_m: ROVER_WHEEL_WIDTH_M,
        wheel_flexure_stiffness_n_m: 1.65e5,
        wheel_flexure_damping_n_s_m: 5.4e3,
        diff_bar_stiffness_n_m_rad: 9.5e4,
        diff_bar_damping_n_m_s_rad: 4.2e3,
        joint_angle_limit_rad: 0.65,
    }
}

pub fn mars2020_powered_stage_spec(initial_propellant_kg: f64) -> PoweredStageSpec {
    PoweredStageSpec {
        propulsion: mars2020_propulsion_config(
            MR80B_CANT_ANGLE_DEG,
            SKYCRANE_DRY_MASS_KG,
            initial_propellant_kg,
        ),
        structure_slot: SKYCRANE_SLOT_STRUCTURE,
        structure_mass_kg: SKYCRANE_DRY_MASS_KG,
        structure_cg_body: Vec3Body::zero(),
        structure_inertia: Vector::new(820.0, 940.0, 820.0),
        tank_slots: SKYCRANE_TANK_SLOTS,
        collider_half_extents: Vector::new(1.4, 0.65, 1.3),
        mount_quat: body_x_to_y_mount_quat(),
        spawn_offset_stage_body: Vec3Body::new(0.0, -0.60, 0.0),
        parent_post_sep_slot: CAPSULE_SLOT_STRUCTURE,
        parent_post_sep_mass_kg: BACKSHELL_MASS_KG,
        parent_post_sep_cg_body: Vec3Body::new(-1.85, 0.0, 0.0),
        parent_post_sep_inertia: Vector::new(420.0, 310.0, 310.0),
        parent_disable_slot: Some(CAPSULE_SLOT_HEATSHIELD),
        stowed_payload_slot: Some(SKYCRANE_SLOT_ROVER_STOWED),
        stowed_payload_mass_kg: ROVER_STOWED_MASS_KG,
        stowed_payload_cg_body: Vec3Body::new(0.0, -0.95, 0.0),
        stowed_payload_inertia: Vector::new(280.0, 420.0, 340.0),
        slosh_frame: SloshAxisFrame::YUp,
        ref_length_m: MARS2020_DIAMETER_M,
        unload_throttle_margin_kg: 345.0,
        default_escape_dir: Vec3Local::new(-0.7071, 0.0, -0.7071),
        default_descent_vy_m_s: -0.75,
    }
}

pub fn mars2020_suspended_rover_spec() -> SuspendedVehicleSpec {
    let tether_specs = mars2020_tether_specs(0.45);
    SuspendedVehicleSpec::with_tethers(
        mars2020_rover_config(),
        &tether_specs,
        Vec3Body::new(0.0, -1.35, 0.0),
        Some(SKYCRANE_SLOT_ROVER_STOWED),
    )
}

//Crea una simulación física universal pre-configurada con la arquitectura de etapas de Mars 2020
pub fn new_mars2020_simulation(planet: PlanetConfig, seed: u64) -> PhysicsSimulation {
    let mut sim = PhysicsSimulation::with_planet(planet, seed);
    sim.rcs = mars2020_backshell_rcs();
    sim.set_ballast_group_a(BallastGroupSpec::from_slice(
        &[CAPSULE_SLOT_CBM_0, CAPSULE_SLOT_CBM_1],
        Vec3Body::new(0.0, 0.0, 25.0),
        true,
    ));
    let mut ebm_slots = [0usize; CAPSULE_EBM_COUNT];
    for (i, s) in ebm_slots.iter_mut().enumerate() {
        *s = CAPSULE_SLOT_EBM_FIRST + i;
    }
    sim.set_ballast_group_b(BallastGroupSpec::from_slice(
        &ebm_slots,
        Vec3Body::new(0.0, 0.0, -15.0),
        true,
    ));
    sim.stage_parachute(mars2020_parachute_deploy_spec());
    sim.stage_secondary_aero_jettison(mars2020_heatshield_jettison_spec());
    sim.stage_powered_stage(mars2020_powered_stage_spec(SKYCRANE_INITIAL_PROPELLANT_KG));
    sim.stage_suspended_vehicle(mars2020_suspended_rover_spec());
    sim
}

//Inserta la cápsula de entrada Mars 2020 con CG fijo (trimado o centrado)
pub fn spawn_mars2020_entry_capsule(
    sim: &mut PhysicsSimulation,
    pos_local: Vec3Local,
    vel_local: Vec3Local,
    orientation: QuatBodyToLocal,
    with_trimmed_cg: bool,
) -> usize {
    let cg = if with_trimmed_cg {
        Vec3Body::new(MARS2020_CG_AXIAL_M, 0.0, MARS2020_CG_RADIAL_TRIM_M)
    } else {
        Vec3Body::new(MARS2020_CG_AXIAL_M, 0.0, 0.0)
    };
    let mesh = mars2020_aeroshell(cg, DEFAULT_INITIAL_WALL_TEMP_K);
    let inertia = Vector::new(2_920.0, 2_480.0, 2_480.0);

    let mut mass_manager = MassPropertiesManager::new();
    let struct_mass = (MARS2020_ENTRY_MASS_KG - HEATSHIELD_MASS_KG).max(1.0);
    mass_manager.set_component(
        CAPSULE_SLOT_STRUCTURE,
        SubMass::with_diagonal_inertia(
            struct_mass,
            cg,
            (inertia.x - 560.0).max(10.0),
            (inertia.y - 310.0).max(10.0),
            (inertia.z - 310.0).max(10.0),
        ),
        true,
    );
    mass_manager.set_component(
        CAPSULE_SLOT_HEATSHIELD,
        SubMass::with_diagonal_inertia(HEATSHIELD_MASS_KG, cg, 560.0, 310.0, 310.0),
        true,
    );

    let thermal = ThermalSolver::from_planet(
        &sim.planet,
        mars2020_pica(),
        MARS2020_NOSE_RADIUS_M,
        MARS2020_ENTRY_MASS_KG,
        120.0,
        MARS2020_UHF_FREQ_HZ,
    );

    sim.spawn_aero_body(AeroBodySpawnConfig {
        pos_local,
        vel_local,
        orientation,
        mesh,
        r_nose_m: MARS2020_NOSE_RADIUS_M,
        damping: mars2020_pitch_damping(),
        thermal_material: mars2020_pica_thermal_material(),
        thermal: Some(thermal),
        mass_manager,
        ablation_slot: CAPSULE_SLOT_HEATSHIELD,
        collider_radius_m: 1.85,
        friction: 0.65,
        restitution: 0.08,
        collision_groups: InteractionGroups::new(
            GROUP_PRIMARY_CRAFT,
            GROUP_TERRAIN,
            InteractionTestMode::And,
        ),
        fragment_collision_groups: InteractionGroups::new(
            GROUP_EJECTED_FRAGMENT,
            GROUP_TERRAIN,
            InteractionTestMode::And,
        ),
    })
}

//Inserta la cápsula Mars 2020 con lastres discretos reales (2 CBMs + 6 EBMs) para trimado emergente y SUFR
pub fn spawn_mars2020_ballast_capsule(
    sim: &mut PhysicsSimulation,
    pos_local: Vec3Local,
    vel_local: Vec3Local,
    orientation: QuatBodyToLocal,
    include_cbms: bool,
) -> usize {
    let mesh = mars2020_aeroshell_structural(DEFAULT_INITIAL_WALL_TEMP_K);

    let mut mass_manager = MassPropertiesManager::new();
    let x_ax = CAPSULE_BALLAST_CG_AXIAL_M;
    let core_mass = MARS2020_ENTRY_MASS_KG
        - HEATSHIELD_MASS_KG
        - (CAPSULE_EBM_COUNT as f64) * CAPSULE_EBM_MASS_KG;
    mass_manager.set_component(
        CAPSULE_SLOT_STRUCTURE,
        SubMass::with_diagonal_inertia(
            core_mass,
            Vec3Body::new(x_ax, 0.0, 0.0),
            1_650.0,
            1_550.0,
            1_550.0,
        ),
        true,
    );
    mass_manager.set_component(
        CAPSULE_SLOT_HEATSHIELD,
        SubMass::with_diagonal_inertia(
            HEATSHIELD_MASS_KG,
            Vec3Body::new(x_ax, 0.0, 0.0),
            560.0,
            310.0,
            310.0,
        ),
        true,
    );
    mass_manager.set_component(
        CAPSULE_SLOT_CBM_0,
        SubMass::solid_sphere(
            CAPSULE_CBM_MASS_KG,
            Vec3Body::new(x_ax, 0.18, CAPSULE_BALLAST_RADIUS_M),
            0.12,
        ),
        include_cbms,
    );
    mass_manager.set_component(
        CAPSULE_SLOT_CBM_1,
        SubMass::solid_sphere(
            CAPSULE_CBM_MASS_KG,
            Vec3Body::new(x_ax, -0.18, CAPSULE_BALLAST_RADIUS_M),
            0.12,
        ),
        include_cbms,
    );
    for i in 0..CAPSULE_EBM_COUNT {
        let y_off = -0.25 + (i as f64) * 0.10;
        mass_manager.set_component(
            CAPSULE_SLOT_EBM_FIRST + i,
            SubMass::solid_sphere(
                CAPSULE_EBM_MASS_KG,
                Vec3Body::new(x_ax, y_off, -CAPSULE_BALLAST_RADIUS_M),
                0.08,
            ),
            true,
        );
    }

    let thermal = ThermalSolver::from_planet(
        &sim.planet,
        mars2020_pica(),
        MARS2020_NOSE_RADIUS_M,
        MARS2020_ENTRY_MASS_KG,
        120.0,
        MARS2020_UHF_FREQ_HZ,
    );

    sim.spawn_aero_body(AeroBodySpawnConfig {
        pos_local,
        vel_local,
        orientation,
        mesh,
        r_nose_m: MARS2020_NOSE_RADIUS_M,
        damping: mars2020_pitch_damping(),
        thermal_material: mars2020_pica_thermal_material(),
        thermal: Some(thermal),
        mass_manager,
        ablation_slot: CAPSULE_SLOT_HEATSHIELD,
        collider_radius_m: 1.85,
        friction: 0.65,
        restitution: 0.08,
        collision_groups: InteractionGroups::new(
            GROUP_PRIMARY_CRAFT,
            GROUP_TERRAIN,
            InteractionTestMode::And,
        ),
        fragment_collision_groups: InteractionGroups::new(
            GROUP_EJECTED_FRAGMENT,
            GROUP_TERRAIN,
            InteractionTestMode::And,
        ),
    })
}

//Instancia directamente el conjunto acoplado Skycrane + 3 bridas + Rover sobre el terreno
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

//Inicializa la cápsula en EI y construye su computadora de vuelo Mars2020Fsw acoplada al sintetizador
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
    let rot_ei = QuatBodyToLocal(nalgebra::UnitQuaternion::new_normalize(
        nalgebra::Quaternion::new(q_arr[3], q_arr[0], q_arr[1], q_arr[2]),
    ));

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
