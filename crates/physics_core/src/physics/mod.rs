//Orquestador físico universal sobre rapier3d-f64 con sub-stepping adaptativo y etapas configurables por datos.

pub mod collisions;
pub mod damage;
pub mod floating_origin;
pub mod integrator;

use rapier3d_f64::prelude::*;

use crate::aero::damping::PitchDampingModel;
use crate::aero::mesh_soa::AeroMeshSoa;
use crate::aero::parachute::{
    added_mass_gravity_compensation, ParachuteLoadOutput, SupersonicParachute,
};
use crate::aero::surfaces::{update_control_surfaces, MAX_CONTROL_SURFACES};
use crate::aero::world::{AeroBodyRegistration, AeroWorld, MAX_AERO_BODIES};
use crate::aero::{AeroBodyKinematics, AeroForceOutput, AeroKernelMode, AeroSolver};
use crate::atmosphere::wind::WindField;
use crate::atmosphere::{sample_atmosphere, sample_atmosphere_scaled, AtmosphereSample};
use crate::config::{DEFAULT_INITIAL_WALL_TEMP_K, STANDARD_GRAVITY_M_S2};
use crate::gnc::{
    body_x_to_y_mount_quat, decode_rcs_triaxis_pwm, CommandBus, FlightComputer, NoopFlightComputer,
    PlantSensorInput, SensorBus, SensorSuiteConfig, SensorSynthesizer, COMMAND_BUS_MAX_ENGINES,
    COMMAND_BUS_MAX_SURFACES, CONTACT_PARACHUTE_INFLATED, CONTACT_TERRAIN_TOUCHDOWN,
    CONTACT_TETHERS_EXTENDED, PYRO_CH_BALLAST_A, PYRO_CH_BALLAST_B, PYRO_CH_CUT_TETHERS,
    PYRO_CH_DEPLOY_PARACHUTE, PYRO_CH_DEPLOY_TETHERS, PYRO_CH_JETTISON_AERO,
    PYRO_CH_SEPARATE_STAGE, SENSOR_BUS_MAX_TANKS,
};
use crate::mass::ejection::EjectionPool;
use crate::mass::jet_damping::{JetDampingTracker, NozzleMassFlow};
use crate::mass::pool::{MassPropertiesPool, MAX_MASS_BODIES};
use crate::mass::sloshing::{AbramsonSloshing, SloshAxisFrame};
use crate::mass::steiner::SubMass;
use crate::mass::MassPropertiesManager;
use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use crate::physics::floating_origin::FloatingOrigin;
use crate::physics::integrator::{
    compute_adaptive_substeps, stabilize_aerodynamic_force, stabilize_aerodynamic_torque,
    SubstepCriteria, BASE_PHYSICS_DT_S,
};
use crate::planet::PlanetConfig;
use crate::propulsion::blowdown::PROPELLANT_TANK_COUNT;
use crate::propulsion::pool::{PropulsionPool, PropulsionPoolOutput, MAX_POOL_ENGINES};
use crate::propulsion::psi::{evaluate_psi_raycasts, PsiFieldState};
use crate::propulsion::tethers::{
    evaluate_and_apply_line_collisions, TetherCollisionConfig, TetherPool, TetherSpec, MAX_TETHERS,
};
use crate::propulsion::{PropulsionConfig, PropulsionSystem, TorqueRcs, MAX_MAIN_ENGINES};
use crate::terrain::terramechanics::{DifferentialWheelVehicle, WheeledVehicleConfig};
use crate::terrain::{TerrainDem, TerrainProfile};
use crate::thermal::materials::ThermalMaterial;
use crate::thermal::{ThermalSolver, ThermalStepOutput};

//Reexporta los 6 grupos canónicos, constructores compuestos y pool híbrido de guardas de separación
pub use crate::physics::collisions::{
    audit_dynamic_vehicle_colliders, bodies_intersect, build_compound_vehicle_collider,
    compound_ball_collider, compound_capsule_y_collider, compound_convex_hull_collider,
    compound_cuboid_collider, compound_cylinder_collider, ensure_ccd_enabled,
    separable_rigid_body_builder, stage_mutual_groups, terrain_interaction_groups,
    validate_vehicle_collider, vehicle_interaction_groups, ColliderValidationError,
    SeparationGuardPool, SeparationPairGuard, DEFAULT_GUARD_MAX_S, DEFAULT_GUARD_MIN_S,
    GROUP_ALL_DYNAMIC, GROUP_ALL_MASK, GROUP_DEBRIS, GROUP_PAYLOAD, GROUP_STAGE_0, GROUP_STAGE_1,
    GROUP_STAGE_2, GROUP_TERRAIN, MAX_SEPARATION_GUARDS, MAX_SEPARATION_PAIR_GUARDS,
    SEPARATION_GUARD_DURATION_S,
};

//Reexporta el pool de joints rompibles, colector CONTACT_FORCE_EVENTS y cola de fallo estructural
pub use crate::physics::damage::{
    enable_body_contact_force_events, enable_contact_force_events, BreakableJoint,
    ContactForceCollector, ContactForceSample, JointPool, StructuralFailureEvent,
    StructuralFailureQueue, MAX_BREAKABLE_JOINTS, MAX_CONTACT_FORCE_EVENTS,
    MAX_STRUCTURAL_EVENTS,
};

//Alias de compatibilidad sobre los 6 grupos universales de InteractionGroups
pub const GROUP_PRIMARY_CRAFT: Group = GROUP_STAGE_0;
pub const GROUP_EJECTED_FRAGMENT: Group = GROUP_DEBRIS;
pub const GROUP_PARACHUTE_CANOPY: Group = GROUP_STAGE_2;
pub const GROUP_SURFACE_VEHICLE: Group = GROUP_PAYLOAD;

//Slots fijos de submasas de la campana de paracaídas en su MassPropertiesManager
pub const CANOPY_SLOT_DRY: usize = 0;
pub const CANOPY_SLOT_ADDED_MASS: usize = 1;

//Máscara pirotécnica por defecto para cables de carga suspendida
pub const SUSPENDED_TETHER_PYRO_MASK: u32 = 1 << 0;

const MAX_BALLAST_SLOTS_PER_GROUP: usize = 8;

//Descriptor de un grupo de submasas de lastre eyectable por orden discreta
#[derive(Debug, Clone, Copy)]
pub struct BallastGroupSpec {
    pub slots: [usize; MAX_BALLAST_SLOTS_PER_GROUP],
    pub count: usize,
    pub impulse_body: Vec3Body,
    pub enable_ccd: bool,
    pub guard_min_s: f64,
    pub guard_max_s: f64,
}

impl BallastGroupSpec {
    pub fn from_slice(slots_slice: &[usize], impulse_body: Vec3Body, enable_ccd: bool) -> Self {
        let mut slots = [0usize; MAX_BALLAST_SLOTS_PER_GROUP];
        let count = slots_slice.len().min(MAX_BALLAST_SLOTS_PER_GROUP);
        for (i, &s) in slots_slice.iter().take(count).enumerate() {
            slots[i] = s;
        }
        Self {
            slots,
            count,
            impulse_body,
            enable_ccd,
            guard_min_s: DEFAULT_GUARD_MIN_S,
            guard_max_s: DEFAULT_GUARD_MAX_S,
        }
    }

    #[inline]
    pub const fn with_guard_window(mut self, guard_min_s: f64, guard_max_s: f64) -> Self {
        self.guard_min_s = guard_min_s;
        self.guard_max_s = guard_max_s;
        self
    }
}

//Descriptor de un paracaídas acoplado al cuerpo aerodinámico primario
#[derive(Debug, Clone)]
pub struct ParachuteDeploySpec {
    pub parachute: SupersonicParachute,
    pub anchor_offset_body: Vec3Body,
    pub initial_wake_offset_m: f64,
    pub canopy_collider_radius_m: f64,
    pub bridle_damp_coeff: f64,
    pub bridle_damp_max_n_m_s: f64,
    pub bridle_damp_ref_inertia: f64,
    pub collision_groups: InteractionGroups,
    pub ccd_enabled: bool,
    pub friction: f64,
    pub restitution: f64,
    pub guard_min_s: f64,
    pub guard_max_s: f64,
    pub riser_collision: TetherCollisionConfig,
}

//Descriptor de eyección aerodinámica de un subcuerpo desde el cuerpo primario
#[derive(Debug, Clone)]
pub struct AeroJettisonSpec {
    pub submass_slot: usize,
    pub jettison_mass_kg: f64,
    pub jettison_cg_body: Vec3Body,
    pub jettison_inertia: Vector,
    pub separation_impulse_n_s: f64,
    pub separation_axis_body: Vec3Body,
    pub spawn_offset_m: f64,
    pub mesh: AeroMeshSoa,
    pub r_nose_m: f64,
    pub damping: PitchDampingModel,
    pub thermal_material: ThermalMaterial,
    pub collider_shape: Option<SharedShape>,
    pub collision_groups: InteractionGroups,
    pub ccd_enabled: bool,
    pub friction: f64,
    pub restitution: f64,
    pub guard_min_s: f64,
    pub guard_max_s: f64,
}

//Descriptor de una etapa propulsada multipropulsor instanciada al inicio o por separación
#[derive(Debug, Clone, Copy)]
pub struct PoweredStageSpec {
    pub propulsion: PropulsionConfig,
    pub structure_slot: usize,
    pub structure_mass_kg: f64,
    pub structure_cg_body: Vec3Body,
    pub structure_inertia: Vector,
    pub tank_slots: [usize; PROPELLANT_TANK_COUNT],
    pub collider_half_extents: Vector,
    pub mount_quat: QuatBodyToLocal,
    pub spawn_offset_stage_body: Vec3Body,
    pub parent_post_sep_slot: usize,
    pub parent_post_sep_mass_kg: f64,
    pub parent_post_sep_cg_body: Vec3Body,
    pub parent_post_sep_inertia: Vector,
    pub parent_disable_slot: Option<usize>,
    pub stowed_payload_slot: Option<usize>,
    pub stowed_payload_mass_kg: f64,
    pub stowed_payload_cg_body: Vec3Body,
    pub stowed_payload_inertia: Vector,
    pub slosh_frame: SloshAxisFrame,
    pub ref_length_m: f64,
    pub unload_throttle_margin_kg: f64,
    pub default_escape_dir: Vec3Local,
    pub default_descent_vy_m_s: f64,
    pub collision_groups: InteractionGroups,
    pub ccd_enabled: bool,
    pub friction: f64,
    pub restitution: f64,
    pub guard_min_s: f64,
    pub guard_max_s: f64,
}

//Descriptor de un vehículo terrestre de 6 ruedas suspendido por cables genéricos en TetherPool
#[derive(Debug, Clone, Copy)]
pub struct SuspendedVehicleSpec {
    pub vehicle: WheeledVehicleConfig,
    pub tethers: [TetherSpec; MAX_TETHERS],
    pub tether_count: usize,
    pub spawn_offset_stage_body: Vec3Body,
    pub stowed_payload_slot: Option<usize>,
    pub collision_groups: InteractionGroups,
    pub ccd_enabled: bool,
    pub friction: f64,
    pub restitution: f64,
    pub guard_min_s: f64,
    pub guard_max_s: f64,
}

impl SuspendedVehicleSpec {
    pub fn with_tethers(
        vehicle: WheeledVehicleConfig,
        tether_specs: &[TetherSpec],
        spawn_offset_stage_body: Vec3Body,
        stowed_payload_slot: Option<usize>,
    ) -> Self {
        let mut tethers = [TetherSpec::inactive(); MAX_TETHERS];
        let tether_count = tether_specs.len().min(MAX_TETHERS);
        for (i, &spec) in tether_specs.iter().take(tether_count).enumerate() {
            tethers[i] = spec;
        }
        Self {
            vehicle,
            tethers,
            tether_count,
            spawn_offset_stage_body,
            stowed_payload_slot,
            collision_groups: stage_mutual_groups(GROUP_SURFACE_VEHICLE),
            ccd_enabled: true,
            friction: 0.6,
            restitution: 0.05,
            guard_min_s: DEFAULT_GUARD_MIN_S,
            guard_max_s: DEFAULT_GUARD_MAX_S,
        }
    }

    #[inline]
    pub const fn with_collision_and_guard(
        mut self,
        collision_groups: InteractionGroups,
        ccd_enabled: bool,
        friction: f64,
        restitution: f64,
        guard_min_s: f64,
        guard_max_s: f64,
    ) -> Self {
        self.collision_groups = collision_groups;
        self.ccd_enabled = ccd_enabled;
        self.friction = friction;
        self.restitution = restitution;
        self.guard_min_s = guard_min_s;
        self.guard_max_s = guard_max_s;
        self
    }
}

//Configuración genérica para insertar un cuerpo aerodinámico dinámico en la simulación
#[derive(Debug, Clone)]
pub struct AeroBodySpawnConfig {
    pub pos_local: Vec3Local,
    pub vel_local: Vec3Local,
    pub orientation: QuatBodyToLocal,
    pub mesh: AeroMeshSoa,
    pub r_nose_m: f64,
    pub damping: PitchDampingModel,
    pub thermal_material: ThermalMaterial,
    pub thermal: Option<ThermalSolver>,
    pub mass_manager: MassPropertiesManager,
    pub ablation_slot: usize,
    pub collider_radius_m: f64,
    pub friction: f64,
    pub restitution: f64,
    pub collision_groups: InteractionGroups,
    pub fragment_collision_groups: InteractionGroups,
}

#[derive(Clone, Copy)]
struct PendingAeroStep {
    handle: RigidBodyHandle,
    rot: QuatBodyToLocal,
    vel: Vec3Local,
    angvel_world: Vec3Local,
    omega_body: Vec3Body,
    atmo: AtmosphereSample,
    aero_out: AeroForceOutput,
    rcs_torque_local: Vec3Local,
    var_mass_torque_local: Vec3Local,
}

#[derive(Clone, Copy)]
struct PendingParachuteStep {
    craft_h: RigidBodyHandle,
    canopy_h: RigidBodyHandle,
    anchor_world_glam: Vector,
    canopy_vel: Vec3Local,
    canopy_g_vec: Vec3Local,
    chute_out: ParachuteLoadOutput,
}

#[derive(Clone, Copy)]
struct PendingPoweredStep {
    stage_h: RigidBodyHandle,
    stage_rot: QuatBodyToLocal,
    stage_omega_body: Vec3Body,
    non_grav_force_body: Vec3Body,
    force_local: Vec3Local,
    torque_local: Vec3Local,
    main_nozzle_flows: [NozzleMassFlow; MAX_MAIN_ENGINES],
    total_thrust_n: f64,
    fuel_remaining_kg: f64,
    tether_tension_n: f64,
}

pub struct AeroRigidBodyEntry {
    pub handle: RigidBodyHandle,
    pub aero_world_id: usize,
    pub mass_id: u16,
    pub material_id: u8,
    pub mesh: AeroMeshSoa,
    pub thermal: Option<ThermalSolver>,
    pub jet_damping: JetDampingTracker,
    pub ablation_slot: usize,
    pub base_mass_kg: f64,
    pub base_principal_inertia: Vector,
    pub last_aero: AeroForceOutput,
    pub last_thermal: Option<ThermalStepOutput>,
}

#[derive(Debug, Clone, Copy)]
pub struct SimulationTelemetrySummary {
    pub sim_time_s: f64,
    pub altitude_datum_m: f64,
    pub altitude_agl_m: f64,
    pub speed_m_s: f64,
    pub horiz_speed_m_s: f64,
    pub vert_speed_m_s: f64,
    pub mach: f64,
    pub dynamic_pressure_pa: f64,
    pub stagnation_pressure_pa: f64,
    pub knudsen: f64,
    pub tilt_deg: f64,
    pub gravity_m_s2: f64,
    pub sensed_g_load: f64,
    pub peak_g_load: f64,
    pub peak_stagnation_pressure_pa: f64,
    pub stag_heat_flux_w_m2: f64,
    pub max_wall_temp_k: f64,
    pub shock_standoff_m: f64,
    pub shock_temp_k: f64,
    pub log10_electron_density: f64,
    pub parachute_tension_n: f64,
    pub peak_parachute_tension_n: f64,
    pub tether_tension_n: f64,
    pub psi_stagnation_pressure_pa: f64,
    pub psi_radial_outflow_m_s: f64,
    pub psi_dust_intensity: f64,
    pub total_thrust_n: f64,
    pub fuel_remaining_kg: f64,
    pub vel_dir_x: f64,
    pub vel_dir_y: f64,
    pub vel_dir_z: f64,
    pub wind_x_m_s: f64,
    pub wind_z_m_s: f64,
    pub rf_blackout: bool,
    pub last_substeps: u32,
}

impl Default for SimulationTelemetrySummary {
    fn default() -> Self {
        Self {
            sim_time_s: 0.0,
            altitude_datum_m: 0.0,
            altitude_agl_m: 0.0,
            speed_m_s: 0.0,
            horiz_speed_m_s: 0.0,
            vert_speed_m_s: 0.0,
            mach: 0.0,
            dynamic_pressure_pa: 0.0,
            stagnation_pressure_pa: 0.0,
            knudsen: 0.0,
            tilt_deg: 0.0,
            gravity_m_s2: 0.0,
            sensed_g_load: 0.0,
            peak_g_load: 0.0,
            peak_stagnation_pressure_pa: 0.0,
            stag_heat_flux_w_m2: 0.0,
            max_wall_temp_k: DEFAULT_INITIAL_WALL_TEMP_K,
            shock_standoff_m: 0.0,
            shock_temp_k: 200.0,
            log10_electron_density: 0.0,
            parachute_tension_n: 0.0,
            peak_parachute_tension_n: 0.0,
            tether_tension_n: 0.0,
            psi_stagnation_pressure_pa: 0.0,
            psi_radial_outflow_m_s: 0.0,
            psi_dust_intensity: 0.0,
            total_thrust_n: 0.0,
            fuel_remaining_kg: 0.0,
            vel_dir_x: 0.0,
            vel_dir_y: -1.0,
            vel_dir_z: 0.0,
            wind_x_m_s: 0.0,
            wind_z_m_s: 0.0,
            rf_blackout: false,
            last_substeps: 1,
        }
    }
}

pub struct PhysicsSimulation {
    pub planet: PlanetConfig,
    pub world: PhysicsWorld,
    pub aero_world: Box<AeroWorld>,
    pub mass_pool: MassPropertiesPool,
    pub propulsion_pool: PropulsionPool,
    pub tether_pool: TetherPool,
    pub separation_guards: SeparationGuardPool,
    pub joint_pool: JointPool,
    pub structural_failures: StructuralFailureQueue,
    contact_force_collector: ContactForceCollector,
    pub surface_commands_rad: [f64; MAX_CONTROL_SURFACES],
    pub aero_solver: AeroSolver,
    pub wind_field: WindField,
    pub terrain: Option<TerrainDem>,
    pub terrain_collider: Option<ColliderHandle>,
    pub aero_bodies: Vec<AeroRigidBodyEntry>,
    pub primary_index: Option<usize>,
    pub secondary_aero_index: Option<usize>,
    pub parachute: Option<SupersonicParachute>,
    pub canopy_handle: Option<RigidBodyHandle>,
    pub canopy_mass_id: Option<u16>,
    pub rcs: TorqueRcs,
    pub target_bank_angle_rad: Option<f64>,
    pub powered_propulsion: Option<PropulsionSystem>,
    pub powered_handle: Option<RigidBodyHandle>,
    pub powered_mass_id: Option<u16>,
    pub powered_jet_damping: Option<JetDampingTracker>,
    pub powered_sloshing: Option<AbramsonSloshing>,
    pub psi_state: PsiFieldState,
    pub ejection_pool: EjectionPool,
    pub surface_vehicle: Option<DifferentialWheelVehicle>,
    pool_jet_damping: [JetDampingTracker; MAX_MASS_BODIES],
    pub powered_stowed_payload: bool,
    pub powered_stowed_payload_cg_body: Vec3Body,
    pub powered_stage_separated: bool,
    pub escape_burn_active: bool,
    pub sensor_synth: Option<SensorSynthesizer>,
    pub floating_origin: FloatingOrigin,
    pub summary: SimulationTelemetrySummary,
    pub atmosphere_density_scale: f64,
    pub gravity_scale: f64,
    ballast_group_a: Option<BallastGroupSpec>,
    ballast_group_b: Option<BallastGroupSpec>,
    staged_parachute: Option<ParachuteDeploySpec>,
    active_parachute_anchor_body: Vec3Body,
    active_canopy_radius_m: f64,
    active_parachute_damp_coeff: f64,
    active_parachute_damp_max: f64,
    active_parachute_damp_inertia: f64,
    active_parachute_riser_collision: TetherCollisionConfig,
    staged_jettison: Option<AeroJettisonSpec>,
    staged_powered: Option<PoweredStageSpec>,
    staged_suspended_vehicle: Option<SuspendedVehicleSpec>,
    powered_tank_slots: [usize; PROPELLANT_TANK_COUNT],
    powered_ref_length_m: f64,
    powered_unload_throttle_margin_kg: f64,
    powered_default_escape_dir: Vec3Local,
    powered_default_descent_vy_m_s: f64,
    unload_confirm_timer_s: f64,
    last_primary_non_grav_accel_body: Vec3Body,
    last_powered_non_grav_accel_body: Vec3Body,
    last_gnc_cmd: CommandBus,
    ballast_a_fired: bool,
    ballast_b_fired: bool,
    external_cmd_active: bool,
    fixed_base_dt_s: f64,
    min_substeps_override: u32,
    accumulator_s: f64,
}

impl PhysicsSimulation {
    //Inicializa la simulación física enlazada a cualquier PlanetConfig sin modelos de vehículo cargados
    pub fn with_planet(planet: PlanetConfig, seed: u64) -> Self {
        Self::with_planet_and_damping(planet, seed, PitchDampingModel::zero())
    }

    //Inicializa la simulación física enlazada a PlanetConfig y a una curva de amortiguamiento dinámico
    pub fn with_planet_and_damping(
        planet: PlanetConfig,
        seed: u64,
        damping: PitchDampingModel,
    ) -> Self {
        let mut world = PhysicsWorld::new();
        //Gravedad 3D exacta (central + J2) inyectada explícitamente por cuerpo en f64
        world.gravity = Vector::ZERO;
        world.integration_parameters.dt = BASE_PHYSICS_DT_S;
        //Elimina el tope de velocidad lineal para soportar velocidades orbitales e hiperbólicas
        world.integration_parameters.normalized_max_linear_velocity = f64::MAX;
        world.integration_parameters.num_solver_iterations = 20;
        world.integration_parameters.warmstart_joints = true;
        world.integration_parameters.max_ccd_substeps = 4;

        let aero_solver = AeroSolver::from_planet_with_damping(&planet, damping);
        let wind_field = WindField::new(seed, planet.wind_profile);
        let mut summary = SimulationTelemetrySummary::default();
        summary.gravity_m_s2 = planet.gravity_radial_mag(planet.landing_elev_m);

        Self {
            planet,
            world,
            aero_world: AeroWorld::new_boxed(),
            mass_pool: MassPropertiesPool::new(),
            propulsion_pool: PropulsionPool::new(),
            tether_pool: TetherPool::new(),
            separation_guards: SeparationGuardPool::new(),
            joint_pool: JointPool::new(),
            structural_failures: StructuralFailureQueue::new(),
            contact_force_collector: ContactForceCollector::new(),
            surface_commands_rad: [0.0; MAX_CONTROL_SURFACES],
            aero_solver,
            wind_field,
            terrain: None,
            terrain_collider: None,
            aero_bodies: Vec::with_capacity(MAX_AERO_BODIES),
            primary_index: None,
            secondary_aero_index: None,
            parachute: None,
            canopy_handle: None,
            canopy_mass_id: None,
            rcs: TorqueRcs::disabled(),
            target_bank_angle_rad: None,
            powered_propulsion: None,
            powered_handle: None,
            powered_mass_id: None,
            powered_jet_damping: None,
            powered_sloshing: None,
            psi_state: PsiFieldState::empty(),
            ejection_pool: EjectionPool::new(),
            surface_vehicle: None,
            pool_jet_damping: [JetDampingTracker::uninitialized(); MAX_MASS_BODIES],
            powered_stowed_payload: false,
            powered_stowed_payload_cg_body: Vec3Body::zero(),
            powered_stage_separated: false,
            escape_burn_active: false,
            sensor_synth: None,
            floating_origin: FloatingOrigin::with_default_threshold(Vec3Local::zero()),
            summary,
            atmosphere_density_scale: 1.0,
            gravity_scale: 1.0,
            ballast_group_a: None,
            ballast_group_b: None,
            staged_parachute: None,
            active_parachute_anchor_body: Vec3Body::zero(),
            active_canopy_radius_m: 1.5,
            active_parachute_damp_coeff: 0.0,
            active_parachute_damp_max: 0.0,
            active_parachute_damp_inertia: 1_000.0,
            active_parachute_riser_collision: TetherCollisionConfig::disabled(),
            staged_jettison: None,
            staged_powered: None,
            staged_suspended_vehicle: None,
            powered_tank_slots: [1, 2, 3],
            powered_ref_length_m: 1.0,
            powered_unload_throttle_margin_kg: 0.0,
            powered_default_escape_dir: Vec3Local::new(-0.7071, 0.0, -0.7071),
            powered_default_descent_vy_m_s: -0.75,
            unload_confirm_timer_s: 0.0,
            last_primary_non_grav_accel_body: Vec3Body::zero(),
            last_powered_non_grav_accel_body: Vec3Body::zero(),
            last_gnc_cmd: CommandBus::idle(),
            ballast_a_fired: false,
            ballast_b_fired: false,
            external_cmd_active: false,
            fixed_base_dt_s: BASE_PHYSICS_DT_S,
            min_substeps_override: 1,
            accumulator_s: 0.0,
        }
    }

    pub fn set_min_substeps(&mut self, min_substeps: u32) {
        self.min_substeps_override = min_substeps.clamp(1, 16);
    }

    //Configura el paso base fijo del integrador
    pub fn set_base_dt_s(&mut self, dt_s: f64) {
        self.fixed_base_dt_s = dt_s.clamp(1.0 / 2_000.0, 1.0 / 30.0);
    }

    #[inline]
    pub fn base_dt_s(&self) -> f64 {
        self.fixed_base_dt_s
    }

    #[inline]
    pub fn accumulator_s(&self) -> f64 {
        self.accumulator_s
    }

    #[inline]
    pub fn add_frame_dt_to_accumulator(&mut self, frame_dt_s: f64) {
        self.accumulator_s += frame_dt_s.clamp(0.0, 0.25);
    }

    #[inline]
    pub fn has_pending_base_tick(&self) -> bool {
        self.accumulator_s >= self.fixed_base_dt_s - 1e-12
    }

    #[inline]
    pub fn consume_base_dt_from_accumulator(&mut self) {
        self.accumulator_s = (self.accumulator_s - self.fixed_base_dt_s).max(0.0);
    }

    //Registra el grupo de submasas eyectables A para comandos discretos del bus
    pub fn set_ballast_group_a(&mut self, spec: BallastGroupSpec) {
        self.ballast_group_a = Some(spec);
    }

    //Registra el grupo de submasas eyectables B para comandos discretos del bus
    pub fn set_ballast_group_b(&mut self, spec: BallastGroupSpec) {
        self.ballast_group_b = Some(spec);
    }

    //Registra la configuración del paracaídas que se desplegará al recibir la orden correspondiente
    pub fn stage_parachute(&mut self, spec: ParachuteDeploySpec) {
        self.staged_parachute = Some(spec);
    }

    //Registra la configuración y malla prealocada de un subcuerpo aerodinámico eyectable
    pub fn stage_secondary_aero_jettison(&mut self, spec: AeroJettisonSpec) {
        if let Some(shape) = spec.collider_shape.clone() {
            self.ejection_pool
                .set_primary_fragment_shape(&mut self.world, shape);
        }
        self.staged_jettison = Some(spec);
    }

    //Registra la configuración de la etapa propulsada que se separará del cuerpo primario
    pub fn stage_powered_stage(&mut self, spec: PoweredStageSpec) {
        self.staged_powered = Some(spec);
    }

    //Registra la configuración del vehículo terrestre y cables suspendidos desde la etapa propulsada
    pub fn stage_suspended_vehicle(&mut self, spec: SuspendedVehicleSpec) {
        self.staged_suspended_vehicle = Some(spec);
    }

    //Registra un cuerpo en MassPropertiesPool, sincroniza su inercia inicial y prepara jet damping
    pub fn register_mass_body(
        &mut self,
        rb_handle: RigidBodyHandle,
        mut manager: MassPropertiesManager,
    ) -> Option<u16> {
        manager.recompute();
        let inertia = manager.inertia_total();
        let mass_id = self.mass_pool.register(rb_handle, manager)?;
        let _ = self
            .mass_pool
            .init_sync_to_rapier(mass_id, &mut self.world.bodies, &self.world.colliders);
        self.pool_jet_damping[mass_id as usize] = JetDampingTracker::new(inertia);
        Some(mass_id)
    }

    #[inline]
    pub fn aero_body_mass_manager(&self, aero_entry_idx: usize) -> Option<&MassPropertiesManager> {
        let entry = self.aero_bodies.get(aero_entry_idx)?;
        self.mass_pool.get(entry.mass_id)
    }

    #[inline]
    pub fn aero_body_mass_manager_mut(
        &mut self,
        aero_entry_idx: usize,
    ) -> Option<&mut MassPropertiesManager> {
        let mass_id = self.aero_bodies.get(aero_entry_idx)?.mass_id;
        self.mass_pool.get_mut(mass_id)
    }

    #[inline]
    pub fn canopy_mass_manager(&self) -> Option<&MassPropertiesManager> {
        self.canopy_mass_id.and_then(|id| self.mass_pool.get(id))
    }

    #[inline]
    pub fn powered_mass_manager(&self) -> Option<&MassPropertiesManager> {
        self.powered_mass_id.and_then(|id| self.mass_pool.get(id))
    }

    #[inline]
    pub fn powered_mass_manager_mut(&mut self) -> Option<&mut MassPropertiesManager> {
        self.powered_mass_id
            .and_then(|id| self.mass_pool.get_mut(id))
    }

    #[inline]
    pub fn is_parachute_deployed(&self) -> bool {
        self.parachute.as_ref().is_some_and(|p| p.is_deployed())
    }

    #[inline]
    pub fn is_parachute_inflating(&self) -> bool {
        self.parachute.as_ref().is_some_and(|p| p.is_inflating())
    }

    #[inline]
    pub fn parachute_peak_tension_n(&self) -> f64 {
        self.parachute.as_ref().map_or(0.0, |p| p.peak_tension_n())
    }

    #[inline]
    fn active_ref_length_m(&self) -> f64 {
        if let Some(p_idx) = self.primary_index {
            self.aero_bodies[p_idx].mesh.ref_length_m()
        } else {
            self.powered_ref_length_m.max(1e-3)
        }
    }

    //Evalúa atmósfera del planeta activo aplicando el factor físico rho_scale (0.0 => vacío exacto)
    #[inline]
    fn sample_scaled_atmosphere(&self, alt_datum: f64, ref_length_m: f64) -> AtmosphereSample {
        sample_atmosphere_scaled(
            &self.planet,
            alt_datum,
            ref_length_m,
            self.atmosphere_density_scale,
        )
    }

    //Evalúa gravedad 3D del planeta activo escalada por g_scale y altitud sobre datum r_mean
    #[inline]
    fn scaled_gravity_and_datum(&self, pos_local: Vec3Local) -> (Vec3Local, f64) {
        let (g_vec, alt_datum) = self.planet.gravity_local(pos_local);
        let scale = self.gravity_scale.max(0.0);
        (g_vec.scale(scale), alt_datum)
    }

    ///Registra una guarda híbrida `(t_min, !intersect, t_max)` para un par exacto de cuerpos.
    #[inline]
    pub fn register_separation_pair_guard(
        &mut self,
        body_a: RigidBodyHandle,
        body_b: RigidBodyHandle,
        min_duration_s: f64,
        max_duration_s: f64,
    ) -> bool {
        self.separation_guards.register_pair(
            &mut self.world,
            body_a,
            body_b,
            min_duration_s,
            max_duration_s,
        )
    }

    ///Registra una guarda híbrida con la ventana por defecto (`20 ms`..`500 ms`) entre dos cuerpos.
    #[inline]
    pub fn register_body_separation_guard(
        &mut self,
        body_a: RigidBodyHandle,
        body_b: RigidBodyHandle,
    ) -> usize {
        self.separation_guards
            .register_body_separation(&mut self.world, body_a, body_b)
    }

    ///Registra una guarda híbrida con ventana explícita entre dos cuerpos separados.
    #[inline]
    pub fn register_body_separation_guard_with_window(
        &mut self,
        body_a: RigidBodyHandle,
        body_b: RigidBodyHandle,
        min_duration_s: f64,
        max_duration_s: f64,
    ) -> usize {
        self.separation_guards.register_body_separation_with_window(
            &mut self.world,
            body_a,
            body_b,
            min_duration_s,
            max_duration_s,
        )
    }

    ///Inserta un joint rompible en `world` y activa `CONTACT_FORCE_EVENTS` en ambos cuerpos.
    #[inline]
    pub fn insert_breakable_joint(
        &mut self,
        body_a: RigidBodyHandle,
        body_b: RigidBodyHandle,
        joint: impl Into<GenericJoint>,
        max_force_n: f64,
        use_separation_guard: bool,
    ) -> Option<usize> {
        self.joint_pool.insert_joint(
            &mut self.world,
            body_a,
            body_b,
            joint,
            max_force_n,
            use_separation_guard,
        )
    }

    ///Registra un joint existente en `JointPool` activando `CONTACT_FORCE_EVENTS` en sus cuerpos.
    #[inline]
    pub fn register_breakable_joint(
        &mut self,
        joint_handle: ImpulseJointHandle,
        body_a: RigidBodyHandle,
        body_b: RigidBodyHandle,
        max_force_n: f64,
        use_separation_guard: bool,
    ) -> Option<usize> {
        self.joint_pool.register_existing_joint(
            &mut self.world,
            joint_handle,
            body_a,
            body_b,
            max_force_n,
            use_separation_guard,
        )
    }

    ///Habilita `CONTACT_FORCE_EVENTS` con un umbral específico en un colisionador crítico.
    #[inline]
    pub fn enable_critical_collider_force_events(
        &mut self,
        collider: ColliderHandle,
        threshold_n: f64,
    ) -> bool {
        enable_contact_force_events(&mut self.world.colliders, collider, threshold_n)
    }

    ///Habilita `CONTACT_FORCE_EVENTS` en todos los colisionadores de un cuerpo crítico.
    #[inline]
    pub fn enable_body_critical_force_events(
        &mut self,
        body: RigidBodyHandle,
        threshold_n: f64,
    ) -> usize {
        enable_body_contact_force_events(&mut self.world, body, threshold_n)
    }

    ///Expone el colector Zero-Heap de eventos `CONTACT_FORCE_EVENTS`.
    #[inline]
    pub fn contact_force_collector(&self) -> &ContactForceCollector {
        &self.contact_force_collector
    }

    pub fn attach_terrain(&mut self, dem: TerrainDem) -> ColliderHandle {
        let collider = dem
            .build_heightfield_collider()
            .collision_groups(terrain_interaction_groups());
        let (_, col_handle) = self.world.insert(RigidBodyBuilder::fixed(), collider);
        self.terrain = Some(dem);
        self.terrain_collider = Some(col_handle);
        col_handle
    }

    //Inserta un cuerpo rígido aerodinámico genérico con su malla SoA, gestor de masa y solver térmico opcional
    pub fn spawn_aero_body(&mut self, cfg: AeroBodySpawnConfig) -> usize {
        let col = compound_ball_collider(
            cfg.collider_radius_m.max(0.05),
            cfg.collision_groups,
            cfg.friction,
            cfg.restitution,
        );
        self.spawn_aero_body_with_collider(cfg, col)
    }

    //Inserta un cuerpo rígido aerodinámico genérico usando un colisionador compuesto Rapier explícito
    pub fn spawn_aero_body_with_collider(
        &mut self,
        mut cfg: AeroBodySpawnConfig,
        col: ColliderBuilder,
    ) -> usize {
        cfg.mass_manager.recompute();
        let p_in = cfg.mass_manager.composite().principal_inertia;
        let inertia = Vector::new(p_in.x, p_in.y, p_in.z);
        let total_m = cfg.mass_manager.total_mass_kg();
        let jet_damping = JetDampingTracker::new(cfg.mass_manager.inertia_total());

        let body = RigidBodyBuilder::dynamic()
            .pose(Pose::from_parts(
                cfg.pos_local.to_glam(),
                cfg.orientation.to_glam(),
            ))
            .linvel(cfg.vel_local.to_glam())
            .can_sleep(false)
            .ccd_enabled(true)
            .allow_fast_rotation(true);

        let (handle, _) = self.world.insert(body, col);
        let mass_id = self
            .mass_pool
            .register(handle, cfg.mass_manager)
            .expect("capacidad de MassPropertiesPool excedida al registrar cuerpo");
        let _ = self
            .mass_pool
            .init_sync_to_rapier(mass_id, &mut self.world.bodies, &self.world.colliders);
        let primary_frag_shape = self
            .staged_jettison
            .as_ref()
            .and_then(|s| s.collider_shape.clone());
        self.ejection_pool.preallocate_in_world_with_primary_shape(
            &mut self.world,
            cfg.fragment_collision_groups,
            primary_frag_shape,
        );
        self.floating_origin.reset(cfg.pos_local);

        let idx = self.aero_bodies.len();
        let mat_id = self
            .aero_world
            .register_or_find_material(cfg.thermal_material)
            .unwrap_or(0);
        let aero_world_id = self
            .aero_world
            .register_body(AeroBodyRegistration {
                rb_handle: handle,
                mass_id,
                mesh: &cfg.mesh,
                r_nose: cfg.r_nose_m,
                damping: cfg.damping,
                default_material_id: mat_id,
                panel_material_ids: None,
                active_exposure: 0xFF,
            })
            .expect("capacidad de AeroWorld excedida al registrar cuerpo");
        self.aero_bodies.push(AeroRigidBodyEntry {
            handle,
            aero_world_id,
            mass_id,
            material_id: mat_id,
            mesh: cfg.mesh,
            thermal: cfg.thermal,
            jet_damping,
            ablation_slot: cfg.ablation_slot,
            base_mass_kg: total_m,
            base_principal_inertia: inertia,
            last_aero: AeroForceOutput::zero(),
            last_thermal: None,
        });
        if self.primary_index.is_none() {
            self.primary_index = Some(idx);
        }
        idx
    }

    //Eyecta conservativamente un conjunto explícito de submasas del cuerpo primario
    pub fn eject_submass_slots(
        &mut self,
        slots: &[usize],
        impulse_body: Vec3Body,
        enable_ccd: bool,
    ) -> usize {
        self.eject_submass_slots_with_guard(
            slots,
            impulse_body,
            enable_ccd,
            DEFAULT_GUARD_MIN_S,
            DEFAULT_GUARD_MAX_S,
        )
    }

    //Eyecta submasas registrando guardas híbridas padre-fragmento y entre fragmentos hermanos del lote
    pub fn eject_submass_slots_with_guard(
        &mut self,
        slots: &[usize],
        impulse_body: Vec3Body,
        enable_ccd: bool,
        guard_min_s: f64,
        guard_max_s: f64,
    ) -> usize {
        let Some(p_idx) = self.primary_index else {
            return 0;
        };
        let parent_h = self.aero_bodies[p_idx].handle;
        let mass_id = self.aero_bodies[p_idx].mass_id;
        let mut batch_handles = [RigidBodyHandle::invalid(); MAX_BALLAST_SLOTS_PER_GROUP];
        let mut ejected = 0usize;
        for &slot in slots {
            let Some(parent_mgr) = self.mass_pool.get_mut(mass_id) else {
                break;
            };
            let entry = &mut self.aero_bodies[p_idx];
            if let Some(outcome) = self.ejection_pool.eject_submass(
                &mut self.world,
                parent_h,
                parent_mgr,
                Some(&mut entry.jet_damping),
                slot,
                impulse_body,
                enable_ccd,
                false,
            ) {
                let _ = self.separation_guards.register_pair(
                    &mut self.world,
                    parent_h,
                    outcome.fragment_handle,
                    guard_min_s,
                    guard_max_s,
                );
                if ejected < MAX_BALLAST_SLOTS_PER_GROUP {
                    for prev_h in &batch_handles[..ejected] {
                        let _ = self.separation_guards.register_pair(
                            &mut self.world,
                            *prev_h,
                            outcome.fragment_handle,
                            guard_min_s,
                            guard_max_s,
                        );
                    }
                    batch_handles[ejected] = outcome.fragment_handle;
                }
                ejected += 1;
            }
        }
        ejected
    }

    //Eyecta el grupo de lastre A pre-registrado en el cuerpo primario
    pub fn eject_ballast_group_a(&mut self) -> usize {
        let Some(spec) = self.ballast_group_a else {
            return 0;
        };
        let ejected = self.eject_submass_slots_with_guard(
            &spec.slots[..spec.count],
            spec.impulse_body,
            spec.enable_ccd,
            spec.guard_min_s,
            spec.guard_max_s,
        );
        if ejected > 0 {
            self.ballast_a_fired = true;
        }
        ejected
    }

    //Eyecta el grupo de lastre B pre-registrado en el cuerpo primario
    pub fn eject_ballast_group_b(&mut self) -> usize {
        let Some(spec) = self.ballast_group_b else {
            return 0;
        };
        let ejected = self.eject_submass_slots_with_guard(
            &spec.slots[..spec.count],
            spec.impulse_body,
            spec.enable_ccd,
            spec.guard_min_s,
            spec.guard_max_s,
        );
        if ejected > 0 {
            self.ballast_b_fired = true;
        }
        ejected
    }

    //Despliega el paracaídas pre-registrado aplicando el impulso de reacción del mortero
    pub fn deploy_parachute(&mut self) -> Option<RigidBodyHandle> {
        if self.is_parachute_deployed() {
            return self.canopy_handle;
        }
        let spec = self.staged_parachute.take()?;
        self.deploy_parachute_with_spec(spec)
    }

    //Despliega un paracaídas dado sobre el cuerpo aerodinámico primario
    pub fn deploy_parachute_with_spec(
        &mut self,
        mut spec: ParachuteDeploySpec,
    ) -> Option<RigidBodyHandle> {
        let p_idx = self.primary_index?;
        if self.is_parachute_deployed() {
            return self.canopy_handle;
        }

        let craft_handle = self.aero_bodies[p_idx].handle;
        let craft_pos = Vec3Local::from_glam(self.world.bodies[craft_handle].translation());
        let craft_vel = Vec3Local::from_glam(self.world.bodies[craft_handle].linvel());
        let craft_rot = QuatBodyToLocal::from_glam(*self.world.bodies[craft_handle].rotation());

        let mortar_impulse_ns = spec.parachute.deploy_mortar();
        let eject_speed = spec.parachute.mortar_ejection_speed_m_s();
        let wake_dir = (-craft_vel)
            .try_normalize()
            .unwrap_or_else(|| craft_rot.body_to_local(Vec3Body::new(-1.0, 0.0, 0.0)));

        let anchor_world = craft_pos + craft_rot.body_to_local(spec.anchor_offset_body);
        self.world.bodies[craft_handle]
            .apply_impulse((-wake_dir.scale(mortar_impulse_ns)).to_glam(), true);

        let canopy_init_pos = anchor_world + wake_dir.scale(spec.initial_wake_offset_m);
        let canopy_init_vel = craft_vel + wake_dir.scale(eject_speed);
        let canopy_rad = spec.canopy_collider_radius_m.max(0.1);

        let mut canopy_mgr = MassPropertiesManager::new();
        canopy_mgr.set_component(
            CANOPY_SLOT_DRY,
            SubMass::solid_sphere(spec.parachute.dry_mass_kg(), Vec3Body::zero(), canopy_rad),
            true,
        );
        canopy_mgr.set_component(
            CANOPY_SLOT_ADDED_MASS,
            SubMass::solid_sphere(0.0, Vec3Body::zero(), canopy_rad),
            true,
        );
        canopy_mgr.recompute();

        let (canopy_handle, _) = self.world.insert(
            RigidBodyBuilder::dynamic()
                .translation(canopy_init_pos.to_glam())
                .linvel(canopy_init_vel.to_glam())
                .can_sleep(false)
                .ccd_enabled(spec.ccd_enabled),
            compound_ball_collider(
                canopy_rad,
                spec.collision_groups,
                spec.friction,
                spec.restitution,
            ),
        );
        let canopy_mass_id = self
            .mass_pool
            .register(canopy_handle, canopy_mgr)
            .expect("capacidad de MassPropertiesPool excedida para campana");
        let _ = self.mass_pool.init_sync_to_rapier(
            canopy_mass_id,
            &mut self.world.bodies,
            &self.world.colliders,
        );
        let _ = self.separation_guards.register_pair(
            &mut self.world,
            craft_handle,
            canopy_handle,
            spec.guard_min_s,
            spec.guard_max_s,
        );

        self.active_parachute_anchor_body = spec.anchor_offset_body;
        self.active_canopy_radius_m = canopy_rad;
        self.active_parachute_damp_coeff = spec.bridle_damp_coeff;
        self.active_parachute_damp_max = spec.bridle_damp_max_n_m_s;
        self.active_parachute_damp_inertia = spec.bridle_damp_ref_inertia.max(1.0);
        self.active_parachute_riser_collision = spec.riser_collision;
        self.parachute = Some(spec.parachute);
        self.canopy_handle = Some(canopy_handle);
        self.canopy_mass_id = Some(canopy_mass_id);
        Some(canopy_handle)
    }

    //Eyecta el subcuerpo aerodinámico secundario pre-registrado con impulso axial conservativo
    pub fn jettison_secondary_aero(&mut self) -> Option<usize> {
        if self.secondary_aero_index.is_some() {
            return self.secondary_aero_index;
        }
        let spec = self.staged_jettison.take()?;
        self.jettison_secondary_aero_with_spec(spec)
    }

    //Eyecta un subcuerpo aerodinámico dado desde el cuerpo primario activando el slot principal del pool
    pub fn jettison_secondary_aero_with_spec(&mut self, spec: AeroJettisonSpec) -> Option<usize> {
        let p_idx = self.primary_index?;
        if self.secondary_aero_index.is_some() {
            return self.secondary_aero_index;
        }

        let craft_handle = self.aero_bodies[p_idx].handle;
        let craft_pos = Vec3Local::from_glam(self.world.bodies[craft_handle].translation());
        let craft_angvel = self.world.bodies[craft_handle].angvel();
        let craft_rot = QuatBodyToLocal::from_glam(*self.world.bodies[craft_handle].rotation());

        let sep_dir_local = craft_rot.body_to_local(spec.separation_axis_body);

        let primary_mass_id = self.aero_bodies[p_idx].mass_id;
        let remaining_mass = {
            let p_mgr = self.mass_pool.get_mut(primary_mass_id)?;
            p_mgr.set_active(spec.submass_slot, false);
            p_mgr.recompute();
            let rem_mass = p_mgr.total_mass_kg();
            let p_prin = p_mgr.composite().principal_inertia;
            let p_inertia = p_mgr.inertia_total();
            p_mgr.sync_to_rapier(&mut self.world.bodies[craft_handle], &self.world.colliders, true);

            let p_entry = &mut self.aero_bodies[p_idx];
            p_entry.base_mass_kg = rem_mass;
            p_entry.base_principal_inertia = Vector::new(p_prin.x, p_prin.y, p_prin.z);
            p_entry.jet_damping.notify_discrete_event(p_inertia);
            rem_mass
        };

        let synced_craft_vel = Vec3Local::from_glam(self.world.bodies[craft_handle].linvel());
        let impulse_vec = sep_dir_local.scale(spec.separation_impulse_n_s);
        let craft_sep_vel = synced_craft_vel - impulse_vec.scale(1.0 / remaining_mass.max(1e-6));
        let frag_sep_vel =
            synced_craft_vel + impulse_vec.scale(1.0 / spec.jettison_mass_kg.max(1e-6));
        self.world.bodies[craft_handle].set_linvel(craft_sep_vel.to_glam(), true);

        let frag_pos = craft_pos + sep_dir_local.scale(spec.spawn_offset_m);
        let mut frag_mass_mgr = MassPropertiesManager::new();
        frag_mass_mgr.set_component(
            0,
            SubMass::with_diagonal_inertia(
                spec.jettison_mass_kg,
                spec.jettison_cg_body,
                spec.jettison_inertia.x,
                spec.jettison_inertia.y,
                spec.jettison_inertia.z,
            ),
            true,
        );
        frag_mass_mgr.recompute();
        let frag_jet_damping = JetDampingTracker::new(frag_mass_mgr.inertia_total());

        let frag_handle = self.ejection_pool.activate_primary_fragment_slot(
            &mut self.world,
            spec.submass_slot,
            frag_pos,
            craft_rot,
            frag_sep_vel,
            craft_angvel,
            &mut frag_mass_mgr,
        )?;
        self.world.bodies[frag_handle].enable_ccd(spec.ccd_enabled);
        let mut custom_shape = spec.collider_shape;
        for &col_h in self.world.bodies[frag_handle].colliders() {
            if let Some(col) = self.world.colliders.get_mut(col_h) {
                if let Some(shape) = custom_shape.take() {
                    col.set_shape(shape);
                }
                col.set_collision_groups(spec.collision_groups);
                col.set_friction(spec.friction.max(0.0));
                col.set_restitution(spec.restitution.clamp(0.0, 1.0));
            }
        }
        let _ = self.separation_guards.register_pair(
            &mut self.world,
            craft_handle,
            frag_handle,
            spec.guard_min_s,
            spec.guard_max_s,
        );
        let frag_mass_id = self.mass_pool.register(frag_handle, frag_mass_mgr)?;

        let frag_idx = self.aero_bodies.len();
        let mat_id = self
            .aero_world
            .register_or_find_material(spec.thermal_material)
            .unwrap_or(0);
        let aero_world_id = self.aero_world.register_body(AeroBodyRegistration {
            rb_handle: frag_handle,
            mass_id: frag_mass_id,
            mesh: &spec.mesh,
            r_nose: spec.r_nose_m,
            damping: spec.damping,
            default_material_id: mat_id,
            panel_material_ids: None,
            active_exposure: 0xFF,
        })?;
        self.aero_bodies.push(AeroRigidBodyEntry {
            handle: frag_handle,
            aero_world_id,
            mass_id: frag_mass_id,
            material_id: mat_id,
            mesh: spec.mesh,
            thermal: None,
            jet_damping: frag_jet_damping,
            ablation_slot: 0,
            base_mass_kg: spec.jettison_mass_kg,
            base_principal_inertia: spec.jettison_inertia,
            last_aero: AeroForceOutput::zero(),
            last_thermal: None,
        });
        self.secondary_aero_index = Some(frag_idx);
        Some(frag_idx)
    }

    //Instancia directamente una etapa propulsada y opcionalmente un vehículo terrestre suspendido por cables
    pub fn spawn_powered_stage_direct(
        &mut self,
        stage_pos_local: Vec3Local,
        initial_vel: Vec3Local,
        stage_spec: PoweredStageSpec,
        suspended_spec: Option<SuspendedVehicleSpec>,
        enable_engines: bool,
    ) -> RigidBodyHandle {
        let col = compound_cuboid_collider(
            stage_spec.collider_half_extents,
            stage_spec.collision_groups,
            stage_spec.friction,
            stage_spec.restitution,
        );
        self.spawn_powered_stage_with_collider(
            stage_pos_local,
            initial_vel,
            stage_spec,
            suspended_spec,
            enable_engines,
            col,
        )
    }

    //Instancia una etapa propulsada usando un colisionador compuesto Rapier explícito (.density(0.0))
    pub fn spawn_powered_stage_with_collider(
        &mut self,
        stage_pos_local: Vec3Local,
        initial_vel: Vec3Local,
        stage_spec: PoweredStageSpec,
        suspended_spec: Option<SuspendedVehicleSpec>,
        enable_engines: bool,
        col: ColliderBuilder,
    ) -> RigidBodyHandle {
        let mut prop = PropulsionSystem::new(stage_spec.propulsion);
        prop.set_engines_enabled(enable_engines);

        let mut sc_mass_mgr = MassPropertiesManager::new();
        sc_mass_mgr.set_component(
            stage_spec.structure_slot,
            SubMass::with_diagonal_inertia(
                stage_spec.structure_mass_kg,
                stage_spec.structure_cg_body,
                stage_spec.structure_inertia.x,
                stage_spec.structure_inertia.y,
                stage_spec.structure_inertia.z,
            ),
            true,
        );
        for (k, &slot) in stage_spec.tank_slots.iter().enumerate() {
            let tank = &prop.tanks.tanks[k];
            sc_mass_mgr.set_component(
                slot,
                SubMass::solid_sphere(tank.fuel_mass_kg(), tank.pos_body, tank.radius_m),
                tank.initial_fuel_mass_kg() > 0.0,
            );
        }
        sc_mass_mgr.recompute();
        let sc_jet_damping = JetDampingTracker::new(sc_mass_mgr.inertia_total());

        let (sc_handle, _) = self.world.insert(
            RigidBodyBuilder::dynamic()
                .translation(stage_pos_local.to_glam())
                .linvel(initial_vel.to_glam())
                .can_sleep(false)
                .ccd_enabled(stage_spec.ccd_enabled),
            col,
        );
        let sc_mass_id = self
            .mass_pool
            .register(sc_handle, sc_mass_mgr)
            .expect("capacidad de MassPropertiesPool excedida para etapa propulsada");
        let _ = self.mass_pool.init_sync_to_rapier(
            sc_mass_id,
            &mut self.world.bodies,
            &self.world.colliders,
        );

        self.tether_pool.clear();
        if let Some(veh_spec) = suspended_spec {
            let veh_pos = stage_pos_local + Vec3Local(veh_spec.spawn_offset_stage_body.0);
            let vehicle = DifferentialWheelVehicle::spawn_with_material(
                &mut self.world,
                veh_pos.to_glam(),
                Rotation::IDENTITY,
                veh_spec.collision_groups,
                veh_spec.ccd_enabled,
                veh_spec.friction,
                veh_spec.restitution,
                veh_spec.vehicle,
            );
            self.world.bodies[vehicle.chassis_handle].set_linvel(initial_vel.to_glam(), true);
            self.world.bodies[vehicle.left_arm_handle].set_linvel(initial_vel.to_glam(), true);
            self.world.bodies[vehicle.right_arm_handle].set_linvel(initial_vel.to_glam(), true);
            let _ = self.separation_guards.register_pair(
                &mut self.world,
                sc_handle,
                vehicle.chassis_handle,
                veh_spec.guard_min_s,
                veh_spec.guard_max_s,
            );
            let _ = self.separation_guards.register_pair(
                &mut self.world,
                sc_handle,
                vehicle.left_arm_handle,
                veh_spec.guard_min_s,
                veh_spec.guard_max_s,
            );
            let _ = self.separation_guards.register_pair(
                &mut self.world,
                sc_handle,
                vehicle.right_arm_handle,
                veh_spec.guard_min_s,
                veh_spec.guard_max_s,
            );

            let _ = self.tether_pool.add_tether_group(
                sc_handle,
                vehicle.chassis_handle,
                &veh_spec.tethers[..veh_spec.tether_count],
            );
            self.surface_vehicle = Some(vehicle);
        } else {
            self.surface_vehicle = None;
        }

        self.summary.fuel_remaining_kg = prop.remaining_propellant_kg();
        self.summary.altitude_agl_m = self.spherical_altitude_agl(stage_pos_local);
        self.summary.vert_speed_m_s = initial_vel.y();
        self.powered_propulsion = Some(prop);
        self.powered_handle = Some(sc_handle);
        self.powered_mass_id = Some(sc_mass_id);
        self.powered_jet_damping = Some(sc_jet_damping);
        self.powered_sloshing = Some(AbramsonSloshing::new(stage_spec.slosh_frame));
        self.powered_tank_slots = stage_spec.tank_slots;
        self.powered_ref_length_m = stage_spec.ref_length_m.max(1e-3);
        self.powered_unload_throttle_margin_kg = stage_spec.unload_throttle_margin_kg;
        self.powered_default_escape_dir = stage_spec.default_escape_dir;
        self.powered_default_descent_vy_m_s = stage_spec.default_descent_vy_m_s;
        self.unload_confirm_timer_s = 0.0;
        self.powered_stowed_payload = false;
        self.escape_burn_active = false;
        sc_handle
    }

    //Calcula altitud AGL exacta sobre la superficie real (parche DEM, terreno procedural o esfera)
    #[inline]
    pub fn spherical_altitude_agl(&self, pos_local: Vec3Local) -> f64 {
        let r_landing = self.planet.landing_radius_m();
        if let Some(dem) = &self.terrain {
            match &dem.profile {
                TerrainProfile::Flat { .. }
                | TerrainProfile::PlanarSlope { .. }
                | TerrainProfile::HeightGrid { .. } => {
                    if dem.is_inside_patch(pos_local.x(), pos_local.z()) {
                        return pos_local.y() - dem.sample_height(pos_local.x(), pos_local.z());
                    }
                }
                TerrainProfile::Procedural(s) => {
                    if pos_local.x().hypot(pos_local.z()) < s.local_patch_radius_m
                        && pos_local.y() > -r_landing * 0.5
                    {
                        return pos_local.y() - dem.sample_height(pos_local.x(), pos_local.z());
                    }
                    let r_vec =
                        Vec3Local::new(pos_local.x(), pos_local.y() + r_landing, pos_local.z());
                    return r_vec.norm() - dem.global_surface_radius(pos_local, r_landing);
                }
            }
        }
        let r_vec = Vec3Local::new(pos_local.x(), pos_local.y() + r_landing, pos_local.z());
        r_vec.norm() - r_landing
    }

    //Recoloca dinámicamente el colisionador HeightField bajo el vehículo si el terreno lo habilita
    fn recenter_terrain_patch_if_needed(&mut self) {
        let Some(col_h) = self.terrain_collider else {
            return;
        };
        let (can_recenter, max_patch_r) = self
            .terrain
            .as_ref()
            .map_or((false, 0.0), |d| (d.recenter_enabled(), d.local_patch_radius_m()));
        if !can_recenter {
            return;
        }
        let tracked = self.tracked_world_pos();
        let agl = self.spherical_altitude_agl(tracked);
        if agl > 14_000.0 || tracked.x().hypot(tracked.z()) > (max_patch_r - 1_500.0).max(0.0) {
            return;
        }
        let Some(dem) = self.terrain.as_mut() else {
            return;
        };
        let threshold_x = dem.extent_x_m * 0.30;
        let threshold_z = dem.extent_z_m * 0.30;
        if (tracked.x() - dem.center_x_m).abs() <= threshold_x
            && (tracked.z() - dem.center_z_m).abs() <= threshold_z
        {
            return;
        }
        dem.center_x_m = (tracked.x() / 64.0).round() * 64.0;
        dem.center_z_m = (tracked.z() / 64.0).round() * 64.0;
        let new_shape = dem.build_heightfield_shape();
        let new_cx = dem.center_x_m;
        let new_cz = dem.center_z_m;
        if let Some(col) = self.world.colliders.get_mut(col_h) {
            col.set_shape(new_shape);
            col.set_translation(Vector::new(new_cx, 0.0, new_cz));
        }
    }

    //Habilita el sintetizador de sensores de planta para acoplar cualquier computadora de vuelo externa
    pub fn enable_sensor_synthesizer(&mut self, sensor_seed: u64, config: SensorSuiteConfig) {
        self.sensor_synth = Some(SensorSynthesizer::new(sensor_seed, config));
        self.last_gnc_cmd = CommandBus::idle();
        self.external_cmd_active = false;
    }

    //Separa físicamente la etapa propulsada pre-registrada del cuerpo aerodinámico primario
    pub fn separate_powered_stage(&mut self) -> Option<RigidBodyHandle> {
        if self.powered_stage_separated || self.powered_handle.is_some() {
            return self.powered_handle;
        }
        let spec = self.staged_powered?;
        self.separate_powered_stage_with_spec(spec)
    }

    //Separa una etapa propulsada dada conservando posición, velocidad y actitud mecánica de montaje
    pub fn separate_powered_stage_with_spec(
        &mut self,
        spec: PoweredStageSpec,
    ) -> Option<RigidBodyHandle> {
        let p_idx = self.primary_index?;
        if self.powered_stage_separated || self.powered_handle.is_some() {
            return self.powered_handle;
        }

        let craft_h = self.aero_bodies[p_idx].handle;
        let craft_pos = Vec3Local::from_glam(self.world.bodies[craft_h].translation());
        let craft_vel = Vec3Local::from_glam(self.world.bodies[craft_h].linvel());
        let craft_angvel = Vec3Local::from_glam(self.world.bodies[craft_h].angvel());
        let craft_rot = QuatBodyToLocal::from_glam(*self.world.bodies[craft_h].rotation());

        let sc_rot = QuatBodyToLocal(craft_rot.0 * spec.mount_quat.0);

        //Actualiza el cuerpo remanente superior tras la separación
        let primary_mass_id = self.aero_bodies[p_idx].mass_id;
        {
            let p_mgr = self.mass_pool.get_mut(primary_mass_id)?;
            p_mgr.set_component(
                spec.parent_post_sep_slot,
                SubMass::with_diagonal_inertia(
                    spec.parent_post_sep_mass_kg,
                    spec.parent_post_sep_cg_body,
                    spec.parent_post_sep_inertia.x,
                    spec.parent_post_sep_inertia.y,
                    spec.parent_post_sep_inertia.z,
                ),
                true,
            );
            if let Some(disable_slot) = spec.parent_disable_slot {
                p_mgr.set_active(disable_slot, false);
            }
            p_mgr.recompute();
            let rem_prin = p_mgr.composite().principal_inertia;
            let rem_mass = p_mgr.total_mass_kg();
            let rem_inertia = p_mgr.inertia_total();
            p_mgr.sync_to_rapier(&mut self.world.bodies[craft_h], &self.world.colliders, true);

            let p_entry = &mut self.aero_bodies[p_idx];
            p_entry.base_mass_kg = rem_mass;
            p_entry.base_principal_inertia = Vector::new(rem_prin.x, rem_prin.y, rem_prin.z);
            p_entry.jet_damping.notify_discrete_event(rem_inertia);
        }

        let mut prop = PropulsionSystem::new(spec.propulsion);
        prop.set_engines_enabled(false);

        let mut sc_mass_mgr = MassPropertiesManager::new();
        sc_mass_mgr.set_component(
            spec.structure_slot,
            SubMass::with_diagonal_inertia(
                spec.structure_mass_kg,
                spec.structure_cg_body,
                spec.structure_inertia.x,
                spec.structure_inertia.y,
                spec.structure_inertia.z,
            ),
            true,
        );
        for (k, &slot) in spec.tank_slots.iter().enumerate() {
            let tank = &prop.tanks.tanks[k];
            sc_mass_mgr.set_component(
                slot,
                SubMass::solid_sphere(tank.fuel_mass_kg(), tank.pos_body, tank.radius_m),
                true,
            );
        }
        let has_stowed = if let Some(stowed_slot) = spec.stowed_payload_slot {
            sc_mass_mgr.set_component(
                stowed_slot,
                SubMass::with_diagonal_inertia(
                    spec.stowed_payload_mass_kg,
                    spec.stowed_payload_cg_body,
                    spec.stowed_payload_inertia.x,
                    spec.stowed_payload_inertia.y,
                    spec.stowed_payload_inertia.z,
                ),
                true,
            );
            true
        } else {
            false
        };
        sc_mass_mgr.recompute();
        let sc_jet_damping = JetDampingTracker::new(sc_mass_mgr.inertia_total());

        let sc_spawn_pos = craft_pos + sc_rot.body_to_local(spec.spawn_offset_stage_body);
        let (sc_handle, _) = self.world.insert(
            RigidBodyBuilder::dynamic()
                .pose(Pose::from_parts(sc_spawn_pos.to_glam(), sc_rot.to_glam()))
                .linvel(craft_vel.to_glam())
                .angvel(craft_angvel.to_glam())
                .can_sleep(false)
                .ccd_enabled(spec.ccd_enabled),
            compound_cuboid_collider(
                spec.collider_half_extents,
                spec.collision_groups,
                spec.friction,
                spec.restitution,
            ),
        );
        let sc_mass_id = self
            .mass_pool
            .register(sc_handle, sc_mass_mgr)
            .expect("capacidad de MassPropertiesPool excedida tras separación de etapa");
        let _ = self.mass_pool.init_sync_to_rapier(
            sc_mass_id,
            &mut self.world.bodies,
            &self.world.colliders,
        );
        let _ = self.separation_guards.register_pair(
            &mut self.world,
            craft_h,
            sc_handle,
            spec.guard_min_s,
            spec.guard_max_s,
        );

        self.summary.fuel_remaining_kg = prop.remaining_propellant_kg();
        self.powered_propulsion = Some(prop);
        self.powered_handle = Some(sc_handle);
        self.powered_mass_id = Some(sc_mass_id);
        self.powered_jet_damping = Some(sc_jet_damping);
        self.powered_sloshing = Some(AbramsonSloshing::new(spec.slosh_frame));
        self.powered_tank_slots = spec.tank_slots;
        self.powered_ref_length_m = spec.ref_length_m.max(1e-3);
        self.powered_unload_throttle_margin_kg = spec.unload_throttle_margin_kg;
        self.powered_default_escape_dir = spec.default_escape_dir;
        self.powered_default_descent_vy_m_s = spec.default_descent_vy_m_s;
        self.powered_stowed_payload = has_stowed;
        self.powered_stowed_payload_cg_body = if has_stowed {
            spec.stowed_payload_cg_body
        } else {
            Vec3Body::zero()
        };
        self.powered_stage_separated = true;
        self.tether_pool.clear();
        self.surface_vehicle = None;
        self.escape_burn_active = false;
        self.unload_confirm_timer_s = 0.0;
        Some(sc_handle)
    }

    //Libera la carga terrestre estibada pre-registrada activando sus cables unilaterales de suspensión
    pub fn deploy_suspended_vehicle(&mut self) -> bool {
        let Some(spec) = self.staged_suspended_vehicle else {
            return false;
        };
        self.deploy_suspended_vehicle_with_spec(spec)
    }

    //Libera un vehículo de superficie desde la etapa propulsada y activa sus cables de suspensión
    pub fn deploy_suspended_vehicle_with_spec(&mut self, spec: SuspendedVehicleSpec) -> bool {
        if !self.powered_stowed_payload || self.surface_vehicle.is_some() {
            return false;
        }
        let Some(sc_h) = self.powered_handle else {
            return false;
        };

        let sc_pos = Vec3Local::from_glam(self.world.bodies[sc_h].translation());
        let sc_vel = Vec3Local::from_glam(self.world.bodies[sc_h].linvel());
        let sc_angvel = Vec3Local::from_glam(self.world.bodies[sc_h].angvel());
        let sc_rot = QuatBodyToLocal::from_glam(*self.world.bodies[sc_h].rotation());

        let r_offset_world = sc_rot.body_to_local(spec.spawn_offset_stage_body);
        let veh_pos = sc_pos + r_offset_world;
        let veh_vel = sc_vel + sc_angvel.cross(r_offset_world);

        if let (Some(sc_mid), Some(stowed_slot)) =
            (self.powered_mass_id, spec.stowed_payload_slot)
        {
            if let Some(sc_mgr) = self.mass_pool.get_mut(sc_mid) {
                sc_mgr.set_active(stowed_slot, false);
                sc_mgr.recompute();
                if let Some(sc_jd) = &mut self.powered_jet_damping {
                    sc_jd.notify_discrete_event(sc_mgr.inertia_total());
                }
                sc_mgr.sync_to_rapier(&mut self.world.bodies[sc_h], &self.world.colliders, true);
            }
        }

        let vehicle = DifferentialWheelVehicle::spawn_with_material(
            &mut self.world,
            veh_pos.to_glam(),
            sc_rot.to_glam(),
            spec.collision_groups,
            spec.ccd_enabled,
            spec.friction,
            spec.restitution,
            spec.vehicle,
        );
        self.world.bodies[vehicle.chassis_handle].set_linvel(veh_vel.to_glam(), true);
        self.world.bodies[vehicle.left_arm_handle].set_linvel(veh_vel.to_glam(), true);
        self.world.bodies[vehicle.right_arm_handle].set_linvel(veh_vel.to_glam(), true);
        self.world.bodies[vehicle.chassis_handle].set_angvel(sc_angvel.to_glam(), true);
        let _ = self.separation_guards.register_pair(
            &mut self.world,
            sc_h,
            vehicle.chassis_handle,
            spec.guard_min_s,
            spec.guard_max_s,
        );
        let _ = self.separation_guards.register_pair(
            &mut self.world,
            sc_h,
            vehicle.left_arm_handle,
            spec.guard_min_s,
            spec.guard_max_s,
        );
        let _ = self.separation_guards.register_pair(
            &mut self.world,
            sc_h,
            vehicle.right_arm_handle,
            spec.guard_min_s,
            spec.guard_max_s,
        );

        let _ = self.tether_pool.add_tether_group(
            sc_h,
            vehicle.chassis_handle,
            &spec.tethers[..spec.tether_count],
        );
        self.surface_vehicle = Some(vehicle);
        self.powered_stowed_payload = false;
        true
    }

    ///Muestrea el estado físico de planta dentro de `SensorBus` sin exponer ground truth al controlador.
    pub fn sample_sensor_bus_into(&mut self, dt_s: f64, out: &mut SensorBus) -> bool {
        if self.sensor_synth.is_none() {
            return false;
        }

        let use_powered = self.powered_stage_separated
            || (self.primary_index.is_none() && self.powered_handle.is_some());

        let (true_pos, true_vel, true_omega_body, true_non_grav_accel_body, sensor_rot, sec_sep) =
            if use_powered {
                if let Some(sc_h) = self.powered_handle {
                    let pos = Vec3Local::from_glam(self.world.bodies[sc_h].translation());
                    let vel = Vec3Local::from_glam(self.world.bodies[sc_h].linvel());
                    let rot = QuatBodyToLocal::from_glam(*self.world.bodies[sc_h].rotation());
                    let angvel = Vec3Local::from_glam(self.world.bodies[sc_h].angvel());
                    (
                        pos,
                        vel,
                        rot.local_to_body(angvel),
                        self.last_powered_non_grav_accel_body,
                        rot,
                        true,
                    )
                } else {
                    (
                        Vec3Local::zero(),
                        Vec3Local::zero(),
                        Vec3Body::zero(),
                        Vec3Body::zero(),
                        QuatBodyToLocal::identity(),
                        true,
                    )
                }
            } else if let Some(p_idx) = self.primary_index {
                let h = self.aero_bodies[p_idx].handle;
                let pos = Vec3Local::from_glam(self.world.bodies[h].translation());
                let vel = Vec3Local::from_glam(self.world.bodies[h].linvel());
                let rot = QuatBodyToLocal::from_glam(*self.world.bodies[h].rotation());
                let angvel = Vec3Local::from_glam(self.world.bodies[h].angvel());
                let mount_q = self
                    .staged_powered
                    .map_or_else(body_x_to_y_mount_quat, |s| s.mount_quat);
                let s_rot = QuatBodyToLocal(rot.0 * mount_q.0);
                (
                    pos,
                    vel,
                    rot.local_to_body(angvel),
                    self.last_primary_non_grav_accel_body,
                    s_rot,
                    self.secondary_aero_index.is_some(),
                )
            } else {
                (
                    Vec3Local::zero(),
                    Vec3Local::zero(),
                    Vec3Body::zero(),
                    Vec3Body::zero(),
                    QuatBodyToLocal::identity(),
                    true,
                )
            };

        let true_alt_agl = self.spherical_altitude_agl(true_pos);
        let (_, alt_datum) = self.scaled_gravity_and_datum(true_pos);
        let atmo = self.sample_scaled_atmosphere(alt_datum, self.active_ref_length_m());

        let mut tank_fuel_kg = [0.0_f64; SENSOR_BUS_MAX_TANKS];
        let mut tank_pressure_pa = [0.0_f64; SENSOR_BUS_MAX_TANKS];
        let mut filled_tanks = 0usize;

        if let Some(prop) = &self.powered_propulsion {
            for k in 0..PROPELLANT_TANK_COUNT.min(SENSOR_BUS_MAX_TANKS) {
                tank_fuel_kg[k] = prop.tanks.tanks[k].fuel_mass_kg();
                tank_pressure_pa[k] = prop.tanks.tanks[k].pressure_pa();
            }
            filled_tanks = PROPELLANT_TANK_COUNT.min(SENSOR_BUS_MAX_TANKS);
        } else if let Some(staged) = &self.staged_powered {
            for k in 0..PROPELLANT_TANK_COUNT.min(SENSOR_BUS_MAX_TANKS) {
                tank_fuel_kg[k] = staged.propulsion.tanks.tanks[k].fuel_mass_kg();
                tank_pressure_pa[k] = staged.propulsion.tanks.tanks[k].pressure_pa();
            }
            filled_tanks = PROPELLANT_TANK_COUNT.min(SENSOR_BUS_MAX_TANKS);
        }

        let mut pool_mask = self.propulsion_pool.active_tank_mask();
        while pool_mask != 0 && filled_tanks < SENSOR_BUS_MAX_TANKS {
            let tid = pool_mask.trailing_zeros() as usize;
            pool_mask &= pool_mask - 1;
            if let Some(t_entry) = self.propulsion_pool.tank(tid) {
                tank_fuel_kg[filled_tanks] = t_entry.tank.fuel_mass_kg();
                tank_pressure_pa[filled_tanks] = t_entry.tank.pressure_pa();
                filled_tanks += 1;
            }
        }

        let chute_fired = self.is_parachute_deployed();
        let chute_inflated = chute_fired && !self.is_parachute_inflating();
        let tethers_deployed = self
            .tether_pool
            .all_deployed_in_group(SUSPENDED_TETHER_PYRO_MASK, 0.15);

        let mut pyro_fired_mask = 0u32;
        if self.ballast_a_fired {
            pyro_fired_mask |= PYRO_CH_BALLAST_A;
        }
        if self.ballast_b_fired {
            pyro_fired_mask |= PYRO_CH_BALLAST_B;
        }
        if chute_fired {
            pyro_fired_mask |= PYRO_CH_DEPLOY_PARACHUTE;
        }
        if self.secondary_aero_index.is_some() {
            pyro_fired_mask |= PYRO_CH_JETTISON_AERO;
        }
        if self.powered_stage_separated {
            pyro_fired_mask |= PYRO_CH_SEPARATE_STAGE;
        }
        if self.surface_vehicle.is_some() {
            pyro_fired_mask |= PYRO_CH_DEPLOY_TETHERS;
        }
        if self.escape_burn_active {
            pyro_fired_mask |= PYRO_CH_CUT_TETHERS;
        }

        let mut contact_sensor_mask = 0u32;
        if chute_inflated {
            contact_sensor_mask |= CONTACT_PARACHUTE_INFLATED;
        }
        if tethers_deployed {
            contact_sensor_mask |= CONTACT_TETHERS_EXTENDED;
        }
        if self.contact_force_collector.pending_len() > 0 {
            contact_sensor_mask |= CONTACT_TERRAIN_TOUCHDOWN;
        }

        let input = PlantSensorInput {
            sim_time_s: self.summary.sim_time_s + dt_s.max(0.0),
            dt_s,
            true_pos_local: true_pos,
            true_vel_local: true_vel,
            true_non_grav_accel_body,
            true_omega_body,
            sensor_frame_rot: sensor_rot,
            true_alt_agl_m: true_alt_agl,
            ambient_pressure_pa: atmo.pressure_pa,
            tank_fuel_kg,
            tank_pressure_pa,
            secondary_aero_detached: sec_sep,
            pyro_fired_mask,
            contact_sensor_mask,
        };

        self.sensor_synth
            .as_mut()
            .unwrap()
            .sample_into(&input, out);
        true
    }

    ///Aplica un paquete `CommandBus` a las superficies, motores y canales pirotécnicos de planta.
    pub fn apply_command_bus(&mut self, cmd: &CommandBus, execute_pyros: bool) {
        self.last_gnc_cmd = *cmd;

        let surf_n = COMMAND_BUS_MAX_SURFACES.min(MAX_CONTROL_SURFACES);
        for i in 0..surf_n {
            let rad = cmd.aero_surface_rad[i];
            self.surface_commands_rad[i] = if rad.is_finite() { rad } else { 0.0 };
        }

        if self.propulsion_pool.has_active_engines() {
            let active_mask = self.propulsion_pool.active_engine_mask();
            for i in 0..COMMAND_BUS_MAX_ENGINES {
                if (active_mask & (1u32 << i)) != 0 {
                    let u = if cmd.engine_throttle[i].is_finite() {
                        cmd.engine_throttle[i]
                    } else {
                        0.0
                    };
                    self.propulsion_pool.set_engine_enabled(i, u > 1e-4);
                    self.propulsion_pool.set_engine_throttle(i, u);
                    self.propulsion_pool
                        .set_engine_gimbal(i, cmd.engine_gimbal_rad[i]);
                }
            }
        }

        if execute_pyros && cmd.pyro_command_mask != 0 {
            let mask = cmd.pyro_command_mask;
            if (mask & PYRO_CH_BALLAST_A) != 0 && !self.ballast_a_fired {
                let _ = self.eject_ballast_group_a();
            }
            if (mask & PYRO_CH_BALLAST_B) != 0 && !self.ballast_b_fired {
                let _ = self.eject_ballast_group_b();
            }
            if (mask & PYRO_CH_DEPLOY_PARACHUTE) != 0 {
                let _ = self.deploy_parachute();
            }
            if (mask & PYRO_CH_JETTISON_AERO) != 0 {
                let _ = self.jettison_secondary_aero();
            }
            if (mask & PYRO_CH_SEPARATE_STAGE) != 0 {
                let _ = self.separate_powered_stage();
            }
            if (mask & PYRO_CH_DEPLOY_TETHERS) != 0 {
                let _ = self.deploy_suspended_vehicle();
            }
            if (mask & PYRO_CH_CUT_TETHERS) != 0 {
                let _ = self.tether_pool.cut_pyro_mask(SUSPENDED_TETHER_PYRO_MASK);
                self.escape_burn_active = true;
            }
        }
    }

    //Ejecuta el lazo aislado Sensores -> FSW -> Comandos discretos al inicio del sub-step (Zero Ground-Truth)
    fn step_gnc_and_execute_commands<F: FlightComputer>(&mut self, sub_dt: f64, fsw: &mut F) {
        let mut sensors = SensorBus::zeroed();
        if !self.sample_sensor_bus_into(sub_dt, &mut sensors) {
            return;
        }
        let mut cmd = CommandBus::idle();
        fsw.step_fsw(&sensors, &mut cmd);
        self.apply_command_bus(&cmd, true);
    }

    //Avanza el acumulador de tiempo fijo sin computadora de vuelo externa (despacho estático monomórfico)
    pub fn step(&mut self, frame_dt_s: f64) {
        self.external_cmd_active = false;
        self.step_internal::<NoopFlightComputer>(frame_dt_s, None);
    }

    //Avanza el acumulador de tiempo fijo acoplado a una computadora de vuelo externa (Zero-Alloc)
    pub fn step_with_fsw<F: FlightComputer>(&mut self, frame_dt_s: f64, fsw: &mut F) {
        self.external_cmd_active = false;
        self.step_internal(frame_dt_s, Some(fsw));
    }

    ///Ejecuta un tick base manteniendo un `CommandBus` externo precomputado (Zero-Alloc).
    pub fn step_base_tick_with_command(&mut self, base_dt_s: f64, cmd: &CommandBus) {
        self.external_cmd_active = true;
        self.apply_command_bus(cmd, true);

        let max_q = self
            .aero_bodies
            .iter()
            .map(|b| b.last_aero.dynamic_pressure_pa)
            .fold(0.0_f64, f64::max);
        let near_ground = self.summary.altitude_agl_m < 35.0 && self.terrain.is_some();
        let cables_on = self.tether_pool.any_active();

        let criteria = SubstepCriteria {
            max_dynamic_pressure_pa: max_q,
            parachute_inflating: self.is_parachute_inflating(),
            cables_active: cables_on,
            near_ground_contact: near_ground || self.surface_vehicle.is_some(),
            max_momentum_ratio: 0.0,
        };

        let substeps = compute_adaptive_substeps(&criteria).max(self.min_substeps_override);
        let sub_dt = base_dt_s / (substeps as f64);
        self.world.integration_parameters.dt = sub_dt;
        self.summary.last_substeps = substeps;

        self.recenter_terrain_patch_if_needed();

        let mut held_cmd = *cmd;
        held_cmd.pyro_command_mask = 0;
        self.last_gnc_cmd = held_cmd;

        for _ in 0..substeps {
            self.step_single_substep::<NoopFlightComputer>(sub_dt, None);
        }
    }

    fn step_internal<F: FlightComputer>(&mut self, frame_dt_s: f64, mut fsw: Option<&mut F>) {
        let clamped_dt = frame_dt_s.clamp(0.0, 0.25);
        self.accumulator_s += clamped_dt;

        while self.accumulator_s >= self.fixed_base_dt_s - 1e-12 {
            self.step_base_tick_internal(self.fixed_base_dt_s, fsw.as_deref_mut());
            self.accumulator_s = (self.accumulator_s - self.fixed_base_dt_s).max(0.0);
        }
    }

    //Ejecuta exactamente un tick base subdividido adaptativamente según rigidez física
    pub fn step_base_tick(&mut self, base_dt_s: f64) {
        self.step_base_tick_internal::<NoopFlightComputer>(base_dt_s, None);
    }

    fn step_base_tick_internal<F: FlightComputer>(
        &mut self,
        base_dt_s: f64,
        mut fsw: Option<&mut F>,
    ) {
        let max_q = self
            .aero_bodies
            .iter()
            .map(|b| b.last_aero.dynamic_pressure_pa)
            .fold(0.0_f64, f64::max);

        let near_ground = self.summary.altitude_agl_m < 35.0 && self.terrain.is_some();
        let cables_on = self.tether_pool.any_active();

        let criteria = SubstepCriteria {
            max_dynamic_pressure_pa: max_q,
            parachute_inflating: self.is_parachute_inflating(),
            cables_active: cables_on,
            near_ground_contact: near_ground || self.surface_vehicle.is_some(),
            max_momentum_ratio: 0.0,
        };

        let substeps = compute_adaptive_substeps(&criteria).max(self.min_substeps_override);
        let sub_dt = base_dt_s / (substeps as f64);
        self.world.integration_parameters.dt = sub_dt;
        self.summary.last_substeps = substeps;

        self.recenter_terrain_patch_if_needed();

        for _ in 0..substeps {
            self.step_single_substep(sub_dt, fsw.as_deref_mut());
        }
    }

    fn step_single_substep<F: FlightComputer>(&mut self, sub_dt: f64, fsw: Option<&mut F>) {
        //0. Computadora de vuelo autónoma externa (si está activa): Sensores -> FSW -> CommandBus
        let gnc_active = (fsw.is_some() && self.sensor_synth.is_some()) || self.external_cmd_active;
        if let Some(flight_comp) = fsw {
            self.step_gnc_and_execute_commands(sub_dt, flight_comp);
        }

        //1. Ambiente: limpia acumuladores externos y muestrea posición, gravedad y terreno de referencia
        for (_, body) in self.world.bodies.iter_mut() {
            if body.is_dynamic() {
                body.reset_forces(false);
                body.reset_torques(false);
            }
        }

        let (ref_pos, ref_speed) = if self.powered_stage_separated {
            if let Some(sc_h) = self.powered_handle {
                (
                    Vec3Local::from_glam(self.world.bodies[sc_h].translation()),
                    self.world.bodies[sc_h].linvel().length(),
                )
            } else if let Some(veh) = &self.surface_vehicle {
                let h = veh.chassis_handle;
                (
                    Vec3Local::from_glam(self.world.bodies[h].translation()),
                    self.world.bodies[h].linvel().length(),
                )
            } else {
                (Vec3Local::zero(), 0.0)
            }
        } else if let Some(p_idx) = self.primary_index {
            let h = self.aero_bodies[p_idx].handle;
            (
                Vec3Local::from_glam(self.world.bodies[h].translation()),
                self.world.bodies[h].linvel().length(),
            )
        } else if let Some(sc_h) = self.powered_handle {
            (
                Vec3Local::from_glam(self.world.bodies[sc_h].translation()),
                self.world.bodies[sc_h].linvel().length(),
            )
        } else if let Some(veh) = &self.surface_vehicle {
            let h = veh.chassis_handle;
            (
                Vec3Local::from_glam(self.world.bodies[h].translation()),
                self.world.bodies[h].linvel().length(),
            )
        } else {
            (Vec3Local::zero(), 0.0)
        };

        let (_, ref_datum) = self.planet.gravity_local(ref_pos);
        let terrain_normal = if let Some(dem) = &self.terrain {
            let (_, n, _) = dem.sample_height_normal_soil(ref_pos.x(), ref_pos.z());
            n
        } else {
            Vec3Local::new(0.0, 1.0, 0.0)
        };
        let ref_agl = self.spherical_altitude_agl(ref_pos).max(0.0);

        //2. Viento + PSI (nulo en cuerpos sin atmósfera)
        let wind_local = if self.planet.has_atmosphere {
            self.wind_field.sample_and_step_with_psi(
                ref_agl,
                ref_pos,
                terrain_normal,
                ref_speed,
                &self.psi_state,
                sub_dt,
            )
        } else {
            Vec3Local::zero()
        };

        //3. Actualización de superficies articuladas (Rodrigues) y kernel Aero SIMD128 multi-cuerpo
        if self.aero_world.surface_count > 0 {
            update_control_surfaces(&mut self.aero_world, &self.surface_commands_rad);
        }
        let aero_count = self.aero_bodies.len().min(MAX_AERO_BODIES);
        let mut cg_by_mass_id = [[0.0_f64; 3]; MAX_MASS_BODIES];
        self.mass_pool.fill_cg_table(&mut cg_by_mass_id);

        let mut world_aero_out = [AeroForceOutput::zero(); MAX_AERO_BODIES];
        let mut world_atmo_out: [Option<AtmosphereSample>; MAX_AERO_BODIES] =
            [None; MAX_AERO_BODIES];
        self.aero_solver.evaluate_world_into(
            &self.aero_world,
            &self.world.bodies,
            &cg_by_mass_id,
            &self.planet,
            self.atmosphere_density_scale,
            wind_local,
            AeroKernelMode::Simd,
            &mut world_aero_out,
            &mut world_atmo_out,
        );

        let mut pending_aero: [Option<PendingAeroStep>; MAX_AERO_BODIES] =
            [None; MAX_AERO_BODIES];

        for idx in 0..aero_count {
            let aero_id = self.aero_bodies[idx].aero_world_id;
            if aero_id >= self.aero_world.body_count || !self.aero_world.bodies[aero_id].active {
                continue;
            }
            let handle = self.aero_world.bodies[aero_id].rb_handle;
            let pos = Vec3Local::from_glam(self.world.bodies[handle].translation());
            let vel = Vec3Local::from_glam(self.world.bodies[handle].linvel());
            let angvel_world = Vec3Local::from_glam(self.world.bodies[handle].angvel());
            let rot = QuatBodyToLocal::from_glam(*self.world.bodies[handle].rotation());
            let omega_body = rot.local_to_body(angvel_world);

            let atmo = world_atmo_out[aero_id].unwrap_or_else(|| {
                let (_, alt_datum) = self.scaled_gravity_and_datum(pos);
                self.sample_scaled_atmosphere(alt_datum, self.aero_world.bodies[aero_id].l_ref)
            });
            let aero_out = world_aero_out[aero_id];

            let rcs_torque_local =
                if Some(idx) == self.primary_index && !self.powered_stage_separated {
                    if gnc_active {
                        let mask = self.last_gnc_cmd.rcs_pulse_mask;
                        self.rcs.enabled = mask != 0;
                        let duty = decode_rcs_triaxis_pwm(mask);
                        let tau_cmd = Vec3Body::new(
                            duty[0] * self.rcs.max_torque_roll_n_m,
                            duty[1] * self.rcs.max_torque_pitch_yaw_n_m,
                            duty[2] * self.rcs.max_torque_pitch_yaw_n_m,
                        );
                        let tau_rcs_body = self.rcs.step_torque_command(tau_cmd, sub_dt);
                        rot.body_to_local(tau_rcs_body)
                    } else if self.rcs.enabled {
                        let bank_err = if let Some(target_bank) = self.target_bank_angle_rad {
                            compute_bank_angle_error_rad(
                                pos,
                                vel,
                                rot,
                                target_bank,
                                self.planet.landing_radius_m(),
                            )
                        } else {
                            0.0
                        };
                        let tau_rcs_body = self.rcs.step_rate_damping(omega_body, bank_err, sub_dt);
                        rot.body_to_local(tau_rcs_body)
                    } else {
                        self.rcs.last_torque_body = Vec3Body::zero();
                        Vec3Local::zero()
                    }
                } else {
                    if Some(idx) == self.primary_index {
                        self.rcs.last_torque_body = Vec3Body::zero();
                    }
                    Vec3Local::zero()
                };

            pending_aero[idx] = Some(PendingAeroStep {
                handle,
                rot,
                vel,
                angvel_world,
                omega_body,
                atmo,
                aero_out,
                rcs_torque_local,
                var_mass_torque_local: Vec3Local::zero(),
            });
        }

        let canopy_ref_len = self.active_ref_length_m();
        let pending_chute = if let (Some(p_idx), Some(canopy_h)) =
            (self.primary_index, self.canopy_handle)
        {
            if self.parachute.is_some() {
                let craft_h = self.aero_bodies[p_idx].handle;
                let craft_rot = QuatBodyToLocal::from_glam(*self.world.bodies[craft_h].rotation());
                let anchor_offset_local =
                    craft_rot.body_to_local(self.active_parachute_anchor_body);
                let anchor_world_glam =
                    self.world.bodies[craft_h].translation() + anchor_offset_local.to_glam();
                let anchor_vel = Vec3Local::from_glam(
                    self.world.bodies[craft_h].velocity_at_point(anchor_world_glam),
                );

                let canopy_pos = Vec3Local::from_glam(self.world.bodies[canopy_h].translation());
                let canopy_vel = Vec3Local::from_glam(self.world.bodies[canopy_h].linvel());
                let (canopy_g_vec, canopy_datum) = self.scaled_gravity_and_datum(canopy_pos);
                let canopy_atmo = self.sample_scaled_atmosphere(canopy_datum, canopy_ref_len);

                let chute_out = self.parachute.as_mut().unwrap().step_loads(
                    Vec3Local::from_glam(anchor_world_glam),
                    anchor_vel,
                    canopy_pos,
                    canopy_vel,
                    wind_local,
                    canopy_g_vec,
                    canopy_atmo.density_kg_m3,
                    canopy_atmo.speed_of_sound_m_s,
                    sub_dt,
                );

                Some(PendingParachuteStep {
                    craft_h,
                    canopy_h,
                    anchor_world_glam,
                    canopy_vel,
                    canopy_g_vec,
                    chute_out,
                })
            } else {
                None
            }
        } else {
            None
        };

        //4. Aerotermodinámica: Sutton-Graves + SEB multi-material en AeroWorld reportando dm_abl
        for idx in 0..aero_count {
            let Some(p) = pending_aero[idx] else {
                continue;
            };
            let entry = &mut self.aero_bodies[idx];
            entry.last_aero = p.aero_out;
            if let Some(thermal) = &mut entry.thermal {
                let kin = AeroBodyKinematics {
                    orientation: p.rot,
                    velocity_cg_local: p.vel,
                    wind_local,
                    omega_body: p.omega_body,
                };
                let t_out = thermal.step_body_in_world(
                    &mut self.aero_world,
                    entry.aero_world_id,
                    &p.atmo,
                    &kin,
                    sub_dt,
                );
                if let Some(mgr) = self.mass_pool.get_mut(entry.mass_id) {
                    thermal
                        .mass_tracker
                        .report_to_mass_manager(mgr, entry.ablation_slot);
                }
                entry.last_thermal = Some(t_out);
            } else {
                entry.last_thermal = None;
            }
        }

        //5. Propulsión, cables genéricos en TetherPool, terramecánica y raycasts PSI guardados para t+1
        if let (Some(veh), Some(terrain)) = (&mut self.surface_vehicle, &self.terrain) {
            let _ = veh.step_terramechanics(&mut self.world, terrain);
        }

        let tether_out = self.tether_pool.step_and_apply_with_collisions(
            &mut self.world,
            &self.separation_guards,
            Some(&self.aero_world),
            self.summary.sim_time_s,
            sub_dt,
        );

        let mut next_psi_state = PsiFieldState::empty();
        let mut pending_powered: Option<PendingPoweredStep> = None;

        let sc_g_scale = self.gravity_scale.max(0.0);
        let sc_rho_scale = self.atmosphere_density_scale.max(0.0);
        let sc_ref_len = self.powered_ref_length_m;
        let sc_tank_slots = self.powered_tank_slots;
        let sc_unload_margin = self.powered_unload_throttle_margin_kg;
        let sc_default_escape = self.powered_default_escape_dir;
        let sc_default_vy = self.powered_default_descent_vy_m_s;

        if let (Some(sc_h), Some(prop)) = (self.powered_handle, &mut self.powered_propulsion) {
            let sc_pos = Vec3Local::from_glam(self.world.bodies[sc_h].translation());
            let sc_vel = Vec3Local::from_glam(self.world.bodies[sc_h].linvel());
            let sc_angvel = Vec3Local::from_glam(self.world.bodies[sc_h].angvel());
            let sc_rot = QuatBodyToLocal::from_glam(*self.world.bodies[sc_h].rotation());
            let sc_omega_body = sc_rot.local_to_body(sc_angvel);
            let (raw_g_sc_vec, sc_datum) = self.planet.gravity_local(sc_pos);
            let g_sc_vec = raw_g_sc_vec.scale(sc_g_scale);
            let g_mag = g_sc_vec.norm();
            let sc_atmo =
                sample_atmosphere_scaled(&self.planet, sc_datum, sc_ref_len, sc_rho_scale);

            let mut current_tether_tension = self
                .tether_pool
                .total_tension_in_group(SUSPENDED_TETHER_PYRO_MASK);
            let tethers_fully_deployed = self
                .tether_pool
                .all_deployed_in_group(SUSPENDED_TETHER_PYRO_MASK, 0.15);
            let tether_force_on_stage_local =
                tether_out.net_force_on_body(&self.tether_pool, sc_h);

            if gnc_active {
                let mut throttles_8 = [0.0_f64; MAX_MAIN_ENGINES];
                let mut active_mask = 0u8;
                for i in 0..MAX_MAIN_ENGINES {
                    let u = self.last_gnc_cmd.engine_throttle[i];
                    if u.is_finite() && u > 1e-4 {
                        throttles_8[i] = u.clamp(0.0, 1.0);
                        active_mask |= 1u8 << i;
                    }
                }
                prop.set_engines_enabled(active_mask != 0);
                prop.set_main_enable_mask(active_mask);
                prop.set_throttle_commands(&throttles_8);
            } else {
                let mut escape_dir = self.escape_burn_active.then_some(sc_default_escape);
                prop.command_guidance(
                    sc_rot,
                    sc_vel,
                    sc_omega_body,
                    sc_default_vy,
                    g_mag,
                    escape_dir,
                    sub_dt,
                );

                //Detección física de descarga de cables al apoyar la carga suspendida sobre el suelo
                if !self.escape_burn_active {
                    let td_thresh = prop.unload_throttle_threshold(g_mag, sc_unload_margin);
                    let mean_u = prop.mean_commanded_throttle();
                    if tethers_fully_deployed
                        && current_tether_tension <= 1.0
                        && mean_u <= td_thresh
                    {
                        self.unload_confirm_timer_s += sub_dt;
                        if self.unload_confirm_timer_s >= 0.045 {
                            let _ = self.tether_pool.cut_pyro_mask(SUSPENDED_TETHER_PYRO_MASK);
                            current_tether_tension = 0.0;
                            self.escape_burn_active = true;
                            escape_dir = Some(sc_default_escape);
                            prop.command_guidance(
                                sc_rot,
                                sc_vel,
                                sc_omega_body,
                                sc_default_vy,
                                g_mag,
                                escape_dir,
                                0.0,
                            );
                        }
                    } else {
                        self.unload_confirm_timer_s = 0.0;
                    }
                }
            }

            let sc_cg_body = self
                .powered_mass_id
                .map_or(Vec3Body::zero(), |mid| self.mass_pool.cg_body(mid));
            let prop_out =
                prop.step_with_environment(sc_rot, sc_cg_body, sc_atmo.pressure_pa, sub_dt);

            if let Some(sc_mgr) = self
                .powered_mass_id
                .and_then(|mid| self.mass_pool.get_mut(mid))
            {
                let _ = prop_out.report_to_mass_manager(sc_mgr, sc_tank_slots);
            }

            if self.terrain.is_some() {
                next_psi_state = evaluate_psi_raycasts(
                    &self.world,
                    GROUP_TERRAIN,
                    sc_pos,
                    sc_rot,
                    prop.main_nozzle_positions_body(),
                    prop.main_thrust_dirs_body(),
                    prop.main_net_thrusts_n(),
                    sc_atmo.density_kg_m3,
                );
            }

            let non_grav_force_body =
                prop_out.force_body + sc_rot.local_to_body(tether_force_on_stage_local);
            pending_powered = Some(PendingPoweredStep {
                stage_h: sc_h,
                stage_rot: sc_rot,
                stage_omega_body: sc_omega_body,
                non_grav_force_body,
                force_local: prop_out.force_local,
                torque_local: prop_out.torque_local,
                main_nozzle_flows: prop_out.main_nozzle_flows,
                total_thrust_n: prop_out.total_net_thrust_n,
                fuel_remaining_kg: prop_out.remaining_propellant_kg,
                tether_tension_n: current_tether_tension,
            });
        }
        self.psi_state = next_psi_state;

        //Evaluación del pool propulsivo multi-etapa (PropulsionPool -> MassPropertiesPool)
        let mut pool_prop_out = PropulsionPoolOutput::zero();
        if self.propulsion_pool.has_active_engines() {
            let mut p_by_body = [0.0_f64; MAX_MASS_BODIES];
            let mut sampled_mask = 0u16;
            let mut e_mask = self.propulsion_pool.active_engine_mask();
            while e_mask != 0 {
                let e_idx = e_mask.trailing_zeros() as usize;
                e_mask &= e_mask - 1;
                if let Some(eng) = self.propulsion_pool.engine(e_idx) {
                    let b_idx = eng.body_id as usize;
                    if b_idx < MAX_MASS_BODIES && (sampled_mask & (1u16 << b_idx)) == 0 {
                        sampled_mask |= 1u16 << b_idx;
                        if let Some(rb) = self.world.bodies.get(eng.rb_handle) {
                            let pos = Vec3Local::from_glam(rb.translation());
                            let (_, datum) = self.planet.gravity_local(pos);
                            let atmo = sample_atmosphere_scaled(
                                &self.planet,
                                datum,
                                1.0,
                                sc_rho_scale,
                            );
                            p_by_body[b_idx] = atmo.pressure_pa;
                        }
                    }
                }
            }
            self.propulsion_pool.step_into(
                &mut self.mass_pool,
                &self.world.bodies,
                &p_by_body,
                sub_dt,
                &mut pool_prop_out,
            );
        }

        //6. MassPropertiesPool: Steiner + SymmetricEigen + sync a Rapier + sloshing + jet damping
        let mut handled_mass_mask = 0u16;
        for idx in 0..aero_count {
            let Some(p) = &mut pending_aero[idx] else {
                continue;
            };
            let entry = &mut self.aero_bodies[idx];
            if let Some(mgr) = self.mass_pool.get_mut(entry.mass_id) {
                mgr.recompute();
                let var_tau = entry.jet_damping.step_torque_body(
                    mgr.inertia_total(),
                    mgr.cg_body(),
                    p.omega_body,
                    &[],
                    sub_dt,
                );
                p.var_mass_torque_local = p.rot.body_to_local(var_tau.total_torque_body);

                if mgr.needs_rapier_sync() {
                    mgr.sync_to_rapier(
                        &mut self.world.bodies[p.handle],
                        &self.world.colliders,
                        false,
                    );
                }
                handled_mass_mask |= 1u16 << entry.mass_id;
            }
        }

        if let (Some(chute_step), Some(canopy_mid)) = (&pending_chute, self.canopy_mass_id) {
            self.mass_pool.update_component_sphere(
                canopy_mid,
                CANOPY_SLOT_ADDED_MASS,
                chute_step.chute_out.added_mass_kg,
                self.active_canopy_radius_m,
            );
            let _ = self.mass_pool.recompute(canopy_mid);
            let _ = self.mass_pool.sync_to_rapier(
                canopy_mid,
                &mut self.world.bodies,
                &self.world.colliders,
                false,
            );
            handled_mass_mask |= 1u16 << canopy_mid;
        }

        if let (Some(sc_step), Some(sc_mid), Some(prop)) = (
            &mut pending_powered,
            self.powered_mass_id,
            &self.powered_propulsion,
        ) {
            if let Some(sc_mgr) = self.mass_pool.get_mut(sc_mid) {
                sc_mgr.recompute();
                if let Some(sc_slosh) = &mut self.powered_sloshing {
                    let sc_mass = sc_mgr.total_mass_kg().max(1.0);
                    let a_app_body = sc_step.non_grav_force_body.scale(1.0 / sc_mass);
                    let slosh_out = sc_slosh.step_all_tanks(
                        &prop.tanks.tanks,
                        a_app_body,
                        sc_mgr.cg_body(),
                        sub_dt,
                    );
                    sc_step.force_local = sc_step.force_local
                        + sc_step.stage_rot.body_to_local(slosh_out.force_body);
                    sc_step.torque_local = sc_step.torque_local
                        + sc_step.stage_rot.body_to_local(slosh_out.torque_body);
                }
                if let Some(sc_jd) = &mut self.powered_jet_damping {
                    let jd_out = sc_jd.step_torque_body(
                        sc_mgr.inertia_total(),
                        sc_mgr.cg_body(),
                        sc_step.stage_omega_body,
                        &sc_step.main_nozzle_flows,
                        sub_dt,
                    );
                    sc_step.torque_local = sc_step.torque_local
                        + sc_step.stage_rot.body_to_local(jd_out.total_torque_body);
                }
                if sc_mgr.needs_rapier_sync() {
                    sc_mgr.sync_to_rapier(
                        &mut self.world.bodies[sc_step.stage_h],
                        &self.world.colliders,
                        false,
                    );
                }
                handled_mass_mask |= 1u16 << sc_mid;
            }
        }

        //Sincroniza etapas activas en PropulsionPool y calcula su jet damping en stack
        let mut pool_jd_torque_local = [Vec3Local::zero(); MAX_MASS_BODIES];
        if pool_prop_out.active_body_mask != 0 {
            let mut nozzle_buf = [NozzleMassFlow::new(Vec3Body::zero(), 0.0); MAX_POOL_ENGINES];
            let mut bm = pool_prop_out.active_body_mask;
            while bm != 0 {
                let b_idx = bm.trailing_zeros() as usize;
                bm &= bm - 1;
                let b_out = pool_prop_out.bodies[b_idx];
                let mid = b_out.mass_id;
                if (mid as usize) < MAX_MASS_BODIES && (handled_mass_mask & (1u16 << mid)) == 0 {
                    let _ = self.mass_pool.recompute(mid);
                    let n_flows = pool_prop_out.collect_body_nozzle_flows(
                        &self.propulsion_pool,
                        b_out.body_id,
                        &mut nozzle_buf,
                    );
                    if let (Some(mgr), Some(rb)) = (
                        self.mass_pool.get(mid),
                        self.world.bodies.get(b_out.rb_handle),
                    ) {
                        let rot = QuatBodyToLocal::from_glam(*rb.rotation());
                        let omega_body = rot.local_to_body(Vec3Local::from_glam(rb.angvel()));
                        let jd_out = self.pool_jet_damping[mid as usize].step_torque_body(
                            mgr.inertia_total(),
                            mgr.cg_body(),
                            omega_body,
                            &nozzle_buf[..n_flows],
                            sub_dt,
                        );
                        pool_jd_torque_local[b_idx] = rot.body_to_local(jd_out.total_torque_body);
                    }
                    let _ = self.mass_pool.sync_to_rapier(
                        mid,
                        &mut self.world.bodies,
                        &self.world.colliders,
                        false,
                    );
                    handled_mass_mask |= 1u16 << mid;
                }
            }
        }

        //Recalcula y sincroniza cualquier cuerpo restante activo en MassPropertiesPool
        let mut rem_mass_mask = self.mass_pool.active_mask() & !handled_mass_mask;
        while rem_mass_mask != 0 {
            let mid = rem_mass_mask.trailing_zeros() as u16;
            rem_mass_mask &= rem_mass_mask - 1;
            let _ = self.mass_pool.recompute(mid);
            let _ = self.mass_pool.sync_to_rapier(
                mid,
                &mut self.world.bodies,
                &self.world.colliders,
                false,
            );
        }

        //7. Gravedad 3D exacta sobre M(t) actualizado, estabilización de arrastre y aplicación de cargas netas
        let g_scale = self.gravity_scale.max(0.0);
        let global_surface_collision = self
            .terrain
            .as_ref()
            .is_some_and(|d| d.has_global_surface());
        let r_landing = self.planet.landing_radius_m();
        let canopy_skip = self.canopy_handle;
        let inv_sub_dt = 1.0 / sub_dt.max(1e-5);

        for (handle, body) in self.world.bodies.iter_mut() {
            if body.is_dynamic() {
                let pos = Vec3Local::from_glam(body.translation());
                let (g_vec, _) = self.planet.gravity_local(pos);
                let mass = body.mass();
                if mass > 0.0 {
                    body.add_force(g_vec.scale(mass * g_scale).to_glam(), false);

                    //Colisión física global contra la superficie planetaria fuera del parche HeightField activo
                    if global_surface_collision && Some(handle) != canopy_skip {
                        let inside_patch = self
                            .terrain
                            .as_ref()
                            .is_some_and(|d| d.is_inside_patch(pos.x(), pos.z()));
                        if !inside_patch {
                            let r_vec = Vec3Local::new(pos.x(), pos.y() + r_landing, pos.z());
                            let r_mag = r_vec.norm().max(1.0);
                            let r_surf = self
                                .terrain
                                .as_ref()
                                .map_or(r_landing, |d| d.global_surface_radius(pos, r_landing));
                            let contact_rad = 0.65;
                            let depth = (r_surf + contact_rad) - r_mag;
                            if depth > 0.0 {
                                let n_up = r_vec.scale(1.0 / r_mag);
                                let vel = Vec3Local::from_glam(body.linvel());
                                let v_n = vel.dot(n_up);
                                let k_spring =
                                    (mass * 160.0).min(mass * 0.25 * inv_sub_dt * inv_sub_dt);
                                let c_damp = (mass * 24.0).min(mass * 0.45 * inv_sub_dt);
                                let f_n = (k_spring * depth.min(4.0) - c_damp * v_n).max(0.0);

                                let v_t = vel - n_up.scale(v_n);
                                let vt_mag = v_t.norm();
                                let f_t = if vt_mag > 1e-4 {
                                    let max_fric = 0.62 * f_n;
                                    let stop_fric = 0.45 * mass * vt_mag * inv_sub_dt;
                                    v_t.scale(-max_fric.min(stop_fric) / vt_mag)
                                } else {
                                    Vec3Local::zero()
                                };
                                body.add_force((n_up.scale(f_n) + f_t).to_glam(), false);

                                let angvel = Vec3Local::from_glam(body.angvel());
                                body.add_torque(angvel.scale(-0.35 * mass).to_glam(), false);

                                if depth > 0.15 && v_n < 0.0 {
                                    let clamped_pos = n_up.scale(r_surf + contact_rad)
                                        - Vec3Local::new(0.0, r_landing, 0.0);
                                    body.set_translation(clamped_pos.to_glam(), false);
                                    let bounced_vel =
                                        v_t.scale(0.85) + n_up.scale((-v_n * 0.06).max(0.0));
                                    body.set_linvel(bounced_vel.to_glam(), false);
                                }
                            }
                        }
                    }
                }
            }
        }

        let mut primary_non_grav_force = Vec3Local::zero();
        let mut primary_atmo = sample_atmosphere(&self.planet, ref_datum, canopy_ref_len);

        for idx in 0..aero_count {
            let Some(p) = pending_aero[idx] else {
                continue;
            };
            let entry = &self.aero_bodies[idx];
            let updated_mass = self.mass_pool.total_mass_kg(entry.mass_id).max(1.0);
            let current_vel = Vec3Local::from_glam(self.world.bodies[p.handle].linvel());
            let (safe_force, _) = stabilize_aerodynamic_force(
                p.aero_out.force_local,
                current_vel,
                wind_local,
                updated_mass,
                sub_dt,
            );
            let min_inertia = self
                .mass_pool
                .get(entry.mass_id)
                .map_or(10.0, |m| m.composite().principal_inertia.min().max(10.0));
            let safe_torque = stabilize_aerodynamic_torque(
                p.aero_out.torque_local + p.rcs_torque_local,
                p.angvel_world,
                min_inertia,
                sub_dt,
            );

            self.world.bodies[p.handle].add_force(safe_force.to_glam(), false);
            self.world.bodies[p.handle]
                .add_torque((safe_torque + p.var_mass_torque_local).to_glam(), false);

            if Some(idx) == self.primary_index {
                primary_non_grav_force = safe_force;
                primary_atmo = p.atmo;
            }
        }

        let mut chute_tension_n = 0.0;
        if let Some(mut chute_step) = pending_chute {
            let (chute_dry_mass, riser_intact) = self
                .parachute
                .as_ref()
                .map_or((0.0, false), |c| (c.dry_mass_kg(), !c.is_riser_severed()));
            if chute_dry_mass > 0.0 {
                //Evalúa colisiones Zero-Heap, efecto polea y corte por cizalla/fusión en la línea del paracaídas
                let mut riser_contact_on_craft = Vec3Local::zero();
                if riser_intact && self.active_parachute_riser_collision.collision_enabled {
                    let canopy_pos =
                        Vec3Local::from_glam(self.world.bodies[chute_step.canopy_h].translation());
                    let col_out = evaluate_and_apply_line_collisions(
                        &mut self.world,
                        &self.separation_guards,
                        Some(&self.aero_world),
                        MAX_TETHERS as u16,
                        chute_step.craft_h,
                        Vec3Local::from_glam(chute_step.anchor_world_glam),
                        chute_step.canopy_h,
                        canopy_pos,
                        chute_step.chute_out.tension_n,
                        self.active_parachute_riser_collision,
                        self.summary.sim_time_s,
                        sub_dt,
                    );
                    if let Some(ev) = col_out.severed_event {
                        if let Some(chute_mut) = self.parachute.as_mut() {
                            chute_mut.sever_riser();
                        }
                        self.tether_pool.severed_events.push(ev);
                        chute_step.chute_out.riser_force_on_body_local = Vec3Local::zero();
                        chute_step.chute_out.riser_force_on_canopy_local = Vec3Local::zero();
                        chute_step.chute_out.tension_n = 0.0;
                    } else {
                        riser_contact_on_craft = col_out.contact_force_on_a_local;
                    }
                }

                let canopy_rapier_mass = self.world.bodies[chute_step.canopy_h].mass();
                let eff_canopy_mass = self
                    .canopy_mass_id
                    .map_or(canopy_rapier_mass, |mid| self.mass_pool.total_mass_kg(mid))
                    .max(1.0);
                let (safe_canopy_drag, _) = stabilize_aerodynamic_force(
                    chute_step.chute_out.drag_force_on_canopy_local,
                    chute_step.canopy_vel,
                    wind_local,
                    eff_canopy_mass,
                    sub_dt,
                );

                //Cancela exactamente el peso falso m_add * g(h) de la masa añadida sincronizada en Rapier
                let synced_added_mass = (canopy_rapier_mass - chute_dry_mass).max(0.0);
                let added_mass_grav_comp =
                    added_mass_gravity_compensation(synced_added_mass, chute_step.canopy_g_vec);

                self.world.bodies[chute_step.canopy_h].add_force(
                    (safe_canopy_drag
                        + chute_step.chute_out.riser_force_on_canopy_local
                        + added_mass_grav_comp)
                        .to_glam(),
                    false,
                );
                self.world.bodies[chute_step.craft_h].add_force_at_point(
                    chute_step.chute_out.riser_force_on_body_local.to_glam(),
                    chute_step.anchor_world_glam,
                    false,
                );

                //Amortiguamiento rotacional de la brida de suspensión bajo tensión
                if chute_step.chute_out.tension_n > 10.0 && self.active_parachute_damp_coeff > 0.0 {
                    let craft_angvel =
                        Vec3Local::from_glam(self.world.bodies[chute_step.craft_h].angvel());
                    let damp_coeff =
                        (self.active_parachute_damp_coeff * chute_step.chute_out.tension_n)
                            .min(self.active_parachute_damp_max);
                    let damp_tau = stabilize_aerodynamic_torque(
                        craft_angvel.scale(-damp_coeff),
                        craft_angvel,
                        self.active_parachute_damp_inertia,
                        sub_dt,
                    );
                    self.world.bodies[chute_step.craft_h].add_torque(damp_tau.to_glam(), false);
                }

                primary_non_grav_force = primary_non_grav_force
                    + chute_step.chute_out.riser_force_on_body_local
                    + riser_contact_on_craft;
                chute_tension_n = chute_step.chute_out.tension_n;
            }
        }

        let mut current_tether_tension = tether_out.total_tension_n;
        let mut current_thrust_n = 0.0;
        let mut current_fuel_kg = 0.0;
        let mut sc_non_grav_force = Vec3Local::zero();
        if let Some(sc_step) = pending_powered {
            self.world.bodies[sc_step.stage_h].add_force(sc_step.force_local.to_glam(), false);
            self.world.bodies[sc_step.stage_h].add_torque(sc_step.torque_local.to_glam(), false);
            sc_non_grav_force = sc_step.force_local;
            current_thrust_n = sc_step.total_thrust_n;
            current_fuel_kg = sc_step.fuel_remaining_kg;
            current_tether_tension = sc_step.tether_tension_n;

            let sc_mass = self.world.bodies[sc_step.stage_h].mass().max(1.0);
            self.last_powered_non_grav_accel_body = sc_step.non_grav_force_body.scale(1.0 / sc_mass);
        }

        if pool_prop_out.active_body_mask != 0 {
            let mut bm = pool_prop_out.active_body_mask;
            while bm != 0 {
                let b_idx = bm.trailing_zeros() as usize;
                bm &= bm - 1;
                let b_out = pool_prop_out.bodies[b_idx];
                if let Some(rb) = self.world.bodies.get_mut(b_out.rb_handle) {
                    rb.add_force(b_out.force_local.to_glam(), false);
                    rb.add_torque((b_out.torque_local + pool_jd_torque_local[b_idx]).to_glam(), false);
                }
            }
            current_thrust_n += pool_prop_out.total_net_thrust_n;
        }
        if self.propulsion_pool.active_tank_mask() != 0 {
            current_fuel_kg += self.propulsion_pool.total_remaining_propellant_kg();
        }

        if let Some(p_idx) = self.primary_index {
            let ph = self.aero_bodies[p_idx].handle;
            let p_mass = self.world.bodies[ph].mass().max(1.0);
            let p_rot = QuatBodyToLocal::from_glam(*self.world.bodies[ph].rotation());
            self.last_primary_non_grav_accel_body =
                p_rot.local_to_body(primary_non_grav_force.scale(1.0 / p_mass));
        }

        //8. Paso de integración física f64 con guarda híbrida por par (PhysicsHooks) y drenado Zero-Heap
        self.contact_force_collector.clear();
        self.world
            .step_with_events(&self.separation_guards, &self.contact_force_collector);
        let _ = self.separation_guards.step(sub_dt, &mut self.world);
        if self.joint_pool.active_count() > 0 {
            let _ = self.joint_pool.process_contact_force_events(
                &self.contact_force_collector,
                &mut self.world,
                &mut self.separation_guards,
                &mut self.structural_failures,
                self.summary.sim_time_s + sub_dt,
            );
        }

        self.summary.sim_time_s += sub_dt;
        self.summary.parachute_tension_n = chute_tension_n;
        self.summary.peak_parachute_tension_n = self.parachute_peak_tension_n();
        self.summary.tether_tension_n = current_tether_tension;
        self.summary.psi_stagnation_pressure_pa = self.psi_state.combined_stagnation_pressure_pa;
        self.summary.psi_radial_outflow_m_s = self.psi_state.max_radial_outflow_m_s;
        self.summary.psi_dust_intensity = self.psi_state.dust_intensity;
        self.summary.total_thrust_n = current_thrust_n;
        self.summary.fuel_remaining_kg = current_fuel_kg;
        self.summary.wind_x_m_s = wind_local.x();
        self.summary.wind_z_m_s = wind_local.z();

        if let (Some(p_idx), false) = (self.primary_index, self.powered_stage_separated) {
            let h = self.aero_bodies[p_idx].handle;
            let pos = Vec3Local::from_glam(self.world.bodies[h].translation());
            let vel = Vec3Local::from_glam(self.world.bodies[h].linvel());
            let rot = QuatBodyToLocal::from_glam(*self.world.bodies[h].rotation());
            self.floating_origin.update_if_needed(pos);

            let (g_vec, alt_datum) = self.scaled_gravity_and_datum(pos);
            let alt_agl = self.spherical_altitude_agl(pos);
            let mass = self.world.bodies[h].mass().max(1.0);
            let g_load = primary_non_grav_force.norm() / (mass * STANDARD_GRAVITY_M_S2);
            let speed = vel.norm();

            let aero = &self.aero_bodies[p_idx].last_aero;
            let cp_max = self.aero_solver.eval_cp_max(aero.mach);
            let p_stag = primary_atmo.pressure_pa + cp_max * aero.dynamic_pressure_pa;

            let aft_up = rot.body_to_local(Vec3Body::new(-1.0, 0.0, 0.0));
            let tilt_deg = aft_up.y().clamp(-1.0, 1.0).acos().to_degrees();

            self.summary.altitude_datum_m = alt_datum;
            self.summary.altitude_agl_m = alt_agl;
            self.summary.speed_m_s = speed;
            self.summary.horiz_speed_m_s = vel.x().hypot(vel.z());
            self.summary.vert_speed_m_s = vel.y();
            self.summary.mach = aero.mach;
            self.summary.dynamic_pressure_pa = aero.dynamic_pressure_pa;
            self.summary.stagnation_pressure_pa = p_stag;
            self.summary.knudsen = primary_atmo.knudsen;
            self.summary.tilt_deg = tilt_deg;
            self.summary.gravity_m_s2 = g_vec.norm();
            self.summary.sensed_g_load = g_load;
            if speed > 1e-3 {
                let inv_s = 1.0 / speed;
                self.summary.vel_dir_x = vel.x() * inv_s;
                self.summary.vel_dir_y = vel.y() * inv_s;
                self.summary.vel_dir_z = vel.z() * inv_s;
            }
            if g_load > self.summary.peak_g_load {
                self.summary.peak_g_load = g_load;
            }
            if p_stag > self.summary.peak_stagnation_pressure_pa {
                self.summary.peak_stagnation_pressure_pa = p_stag;
            }
            if let Some(t_out) = self.aero_bodies[p_idx].last_thermal {
                self.summary.stag_heat_flux_w_m2 = t_out.stagnation_conv_flux_w_m2;
                self.summary.max_wall_temp_k = t_out.max_wall_temp_k;
                self.summary.shock_standoff_m = t_out.plasma.shock_standoff_m;
                self.summary.shock_temp_k = t_out.plasma.shock_temp_k;
                self.summary.log10_electron_density = if t_out.plasma.electron_density_m3 > 1.0 {
                    t_out.plasma.electron_density_m3.log10()
                } else {
                    0.0
                };
                self.summary.rf_blackout = t_out.plasma.rf_blackout;
            } else {
                self.summary.rf_blackout = false;
            }
        } else if let Some(track_h) = if self.escape_burn_active {
            self.surface_vehicle
                .as_ref()
                .map(|r| r.chassis_handle)
                .or(self.powered_handle)
        } else {
            self.powered_handle
                .or_else(|| self.surface_vehicle.as_ref().map(|r| r.chassis_handle))
        } {
            let pos = Vec3Local::from_glam(self.world.bodies[track_h].translation());
            let vel = Vec3Local::from_glam(self.world.bodies[track_h].linvel());
            let rot = QuatBodyToLocal::from_glam(*self.world.bodies[track_h].rotation());
            self.floating_origin.update_if_needed(pos);

            let (g_vec, alt_datum) = self.scaled_gravity_and_datum(pos);
            let alt_agl = self.spherical_altitude_agl(pos);
            let atmo = self.sample_scaled_atmosphere(alt_datum, self.powered_ref_length_m);
            let speed = vel.norm();
            let up_dir = rot.body_to_local(Vec3Body::new(0.0, 1.0, 0.0));
            let tilt_deg = up_dir.y().clamp(-1.0, 1.0).acos().to_degrees();
            let mass = self.world.bodies[track_h].mass().max(1.0);
            let g_load = sc_non_grav_force.norm() / (mass * STANDARD_GRAVITY_M_S2);

            self.summary.altitude_datum_m = alt_datum;
            self.summary.altitude_agl_m = alt_agl;
            self.summary.speed_m_s = speed;
            self.summary.horiz_speed_m_s = vel.x().hypot(vel.z());
            self.summary.vert_speed_m_s = vel.y();
            self.summary.mach = if self.planet.has_atmosphere {
                speed / atmo.speed_of_sound_m_s.max(1.0)
            } else {
                0.0
            };
            self.summary.dynamic_pressure_pa = 0.5 * atmo.density_kg_m3 * speed * speed;
            self.summary.stagnation_pressure_pa =
                atmo.pressure_pa + self.summary.dynamic_pressure_pa;
            self.summary.knudsen = atmo.knudsen;
            self.summary.tilt_deg = tilt_deg;
            self.summary.gravity_m_s2 = g_vec.norm();
            self.summary.sensed_g_load = g_load;
            self.summary.stag_heat_flux_w_m2 = 0.0;
            self.summary.max_wall_temp_k = atmo.temperature_k;
            self.summary.shock_standoff_m = 0.0;
            self.summary.shock_temp_k = atmo.temperature_k;
            self.summary.log10_electron_density = 0.0;
            self.summary.rf_blackout = false;
            if speed > 1e-3 {
                let inv_s = 1.0 / speed;
                self.summary.vel_dir_x = vel.x() * inv_s;
                self.summary.vel_dir_y = vel.y() * inv_s;
                self.summary.vel_dir_z = vel.z() * inv_s;
            }
        }
    }

    //Posición lógica en f64 del cuerpo principal rastreado para sincronizar cámara y origen flotante
    pub fn tracked_world_pos(&self) -> Vec3Local {
        if !self.powered_stage_separated {
            if let Some(p_idx) = self.primary_index {
                let h = self.aero_bodies[p_idx].handle;
                return Vec3Local::from_glam(self.world.bodies[h].translation());
            }
        }
        if self.escape_burn_active {
            if let Some(veh) = &self.surface_vehicle {
                return Vec3Local::from_glam(self.world.bodies[veh.chassis_handle].translation());
            }
        }
        if let Some(sc_h) = self.powered_handle {
            return Vec3Local::from_glam(self.world.bodies[sc_h].translation());
        }
        if let Some(veh) = &self.surface_vehicle {
            return Vec3Local::from_glam(self.world.bodies[veh.chassis_handle].translation());
        }
        Vec3Local::zero()
    }
}

//Calcula el error angular de alabeo alrededor del vector velocidad respecto al plano vertical local
fn compute_bank_angle_error_rad(
    pos_local: Vec3Local,
    vel_local: Vec3Local,
    rot: QuatBodyToLocal,
    target_bank_rad: f64,
    landing_radius_m: f64,
) -> f64 {
    let Some(v_hat) = vel_local.try_normalize() else {
        return 0.0;
    };
    let r_up = Vec3Local::new(
        pos_local.x(),
        pos_local.y() + landing_radius_m,
        pos_local.z(),
    )
    .try_normalize()
    .unwrap_or(Vec3Local::new(0.0, 1.0, 0.0));

    let lift_up_ref = (r_up - v_hat.scale(r_up.dot(v_hat)))
        .try_normalize()
        .unwrap_or(Vec3Local::new(0.0, 1.0, 0.0));
    let lift_right_ref = v_hat.cross(lift_up_ref);

    //Convención de dirección de sustentación en marco BODY (-Z_body)
    let body_lift_dir = rot.body_to_local(Vec3Body::new(0.0, 0.0, -1.0));
    let proj_up = body_lift_dir.dot(lift_up_ref);
    let proj_right = body_lift_dir.dot(lift_right_ref);
    let current_bank = proj_right.atan2(proj_up);

    let mut err = current_bank - target_bank_rad;
    while err > core::f64::consts::PI {
        err -= core::f64::consts::TAU;
    }
    while err < -core::f64::consts::PI {
        err += core::f64::consts::TAU;
    }
    err
}
