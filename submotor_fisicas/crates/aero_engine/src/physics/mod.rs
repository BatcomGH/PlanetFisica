//Orquestador físico completo sobre rapier3d-f64 con sub-stepping adaptativo y subsistemas EDL Mars 2020.

pub mod floating_origin;
pub mod integrator;

use rapier3d_f64::prelude::*;

use crate::aero::mesh_soa::AeroMeshSoa;
use crate::aero::parachute::{
    added_mass_gravity_compensation, ParachuteLoadOutput, SupersonicParachute,
};
use crate::aero::{AeroBodyKinematics, AeroForceOutput, AeroSolver};
use crate::atmosphere::wind::MarsWindField;
use crate::atmosphere::{sample_atmosphere_mola, AtmosphereSample};
use crate::config::{
    DEFAULT_INITIAL_WALL_TEMP_K, EARTH_G0_M_S2, JEZERO_LANDING_RADIUS_M, MARS2020_CG_AXIAL_M,
    MARS2020_CG_RADIAL_TRIM_M, MARS2020_DIAMETER_M, MARS2020_ENTRY_MASS_KG, MARS_MU,
    MARS_RADIUS_MEAN_M,
};
use crate::gnc::navigation::{capsule_to_skycrane_body_quat, SensorSynthesizer};
use crate::gnc::{
    compute_mars2020_ei_initial_state, CommandBus, FswRom, Mars2020Gnc,
    MARS2020_EI_FPA_DEG, MARS2020_EI_GROUND_RANGE_M, MARS2020_EI_INITIAL_SPIN_RAD_S,
};
use crate::mass::ejection::EjectionPool;
use crate::mass::jet_damping::{JetDampingTracker, NozzleMassFlow};
use crate::mass::sloshing::AbramsonSloshing;
use crate::mass::steiner::SubMass;
use crate::mass::MassPropertiesManager;
use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use crate::physics::floating_origin::FloatingOrigin;
use crate::physics::integrator::{
    compute_adaptive_substeps, stabilize_aerodynamic_force, stabilize_aerodynamic_torque,
    SubstepCriteria, BASE_PHYSICS_DT_S,
};
use crate::propulsion::blowdown::PROPELLANT_TANK_COUNT;
use crate::propulsion::cables::SkycraneBridleSystem;
use crate::propulsion::psi::{evaluate_psi_raycasts, PsiFieldState};
use crate::propulsion::{
    BackshellRcs, SkycranePropulsion, BACKSHELL_MASS_KG, HEATSHIELD_MASS_KG,
    HEATSHIELD_SEPARATION_IMPULSE_N_S, MR80B_ENGINE_COUNT, SKYCRANE_DRY_MASS_KG,
    SKYCRANE_INITIAL_PROPELLANT_KG,
};
use crate::terrain::terramechanics::RockerBogieRover;
use crate::terrain::{sample_global_mars_surface_radius, MarsTerrainDem, TerrainProfile};
use crate::thermal::{ThermalSolver, ThermalStepOutput};

//Grupos de colisión para evitar solapamiento instantáneo al separar etapas permitiendo contacto con terreno
pub const GROUP_TERRAIN: Group = Group::GROUP_1;
pub const GROUP_PRIMARY_CRAFT: Group = Group::GROUP_2;
pub const GROUP_EJECTED_HEATSHIELD: Group = Group::GROUP_3;
pub const GROUP_PARACHUTE_CANOPY: Group = Group::GROUP_4;
pub const GROUP_ROVER_CHASSIS: Group = Group::GROUP_5;

//Slots fijos de submasas para la cápsula de entrada y para el Skycrane en MassPropertiesManager
pub const CAPSULE_SLOT_STRUCTURE: usize = 0;
pub const CAPSULE_SLOT_HEATSHIELD: usize = 1;
pub const CAPSULE_SLOT_CBM_0: usize = 2;
pub const CAPSULE_SLOT_CBM_1: usize = 3;
pub const CAPSULE_SLOT_EBM_FIRST: usize = 4;
pub const CAPSULE_EBM_COUNT: usize = 6;

pub const CAPSULE_CBM_MASS_KG: f64 = 75.0;
pub const CAPSULE_EBM_MASS_KG: f64 = 25.0;
pub const CAPSULE_BALLAST_RADIUS_M: f64 = 2.18;
//Estación axial donde los 6 EBMs reales (150 kg en r=2.18 m) generan trimado natural de -16° (L/D ≈ 0.24)
pub const CAPSULE_BALLAST_CG_AXIAL_M: f64 = -1.94;

pub const CANOPY_SLOT_DRY: usize = 0;
pub const CANOPY_SLOT_ADDED_MASS: usize = 1;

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
pub const ROVER_STOWED_MASS_KG: f64 = 1_025.0;

const MAX_AERO_BODIES_STACK: usize = 8;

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
struct PendingSkycraneStep {
    sc_h: RigidBodyHandle,
    sc_rot: QuatBodyToLocal,
    sc_omega_body: Vec3Body,
    non_grav_force_body: Vec3Body,
    force_local: Vec3Local,
    torque_local: Vec3Local,
    mle_nozzle_flows: [NozzleMassFlow; MR80B_ENGINE_COUNT],
    total_thrust_n: f64,
    fuel_remaining_kg: f64,
    bridle_tension_n: f64,
}

pub struct AeroRigidBodyEntry {
    pub handle: RigidBodyHandle,
    pub mesh: AeroMeshSoa,
    pub thermal: Option<ThermalSolver>,
    pub mass_manager: MassPropertiesManager,
    pub jet_damping: JetDampingTracker,
    pub pica_slot: usize,
    pub base_mass_kg: f64,
    pub base_principal_inertia: Vector,
    pub last_aero: AeroForceOutput,
    pub last_thermal: Option<ThermalStepOutput>,
}

#[derive(Debug, Clone, Copy)]
pub struct EdlTelemetrySummary {
    pub sim_time_s: f64,
    pub altitude_mola_m: f64,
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
    pub bridle_tension_n: f64,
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

impl Default for EdlTelemetrySummary {
    fn default() -> Self {
        Self {
            sim_time_s: 0.0,
            altitude_mola_m: 0.0,
            altitude_agl_m: 0.0,
            speed_m_s: 0.0,
            horiz_speed_m_s: 0.0,
            vert_speed_m_s: 0.0,
            mach: 0.0,
            dynamic_pressure_pa: 0.0,
            stagnation_pressure_pa: 0.0,
            knudsen: 0.0,
            tilt_deg: 0.0,
            gravity_m_s2: 3.720_76,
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
            bridle_tension_n: 0.0,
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

pub struct MarsEdlSimulation {
    pub world: PhysicsWorld,
    pub aero_solver: AeroSolver,
    pub wind_field: MarsWindField,
    pub terrain: Option<MarsTerrainDem>,
    pub terrain_collider: Option<ColliderHandle>,
    pub aero_bodies: Vec<AeroRigidBodyEntry>,
    pub primary_index: Option<usize>,
    pub heatshield_index: Option<usize>,
    pub parachute: SupersonicParachute,
    pub canopy_handle: Option<RigidBodyHandle>,
    pub canopy_mass_manager: Option<MassPropertiesManager>,
    pub rcs: BackshellRcs,
    pub target_bank_angle_rad: Option<f64>,
    pub skycrane_propulsion: Option<SkycranePropulsion>,
    pub skycrane_handle: Option<RigidBodyHandle>,
    pub skycrane_mass_manager: Option<MassPropertiesManager>,
    pub skycrane_jet_damping: Option<JetDampingTracker>,
    pub skycrane_sloshing: Option<AbramsonSloshing>,
    pub psi_state: PsiFieldState,
    pub ejection_pool: EjectionPool,
    preallocated_heatshield_mesh: Option<AeroMeshSoa>,
    touchdown_confirm_timer_s: f64,
    pub bridles: Option<SkycraneBridleSystem>,
    pub rover: Option<RockerBogieRover>,
    pub skycrane_stowed_rover: bool,
    pub backshell_separated: bool,
    pub flyaway_active: bool,
    pub gnc: Option<Mars2020Gnc>,
    pub sensor_synth: Option<SensorSynthesizer>,
    last_primary_non_grav_accel_body: Vec3Body,
    last_sc_non_grav_accel_body: Vec3Body,
    last_gnc_cmd: CommandBus,
    pub floating_origin: FloatingOrigin,
    pub summary: EdlTelemetrySummary,
    pub atmosphere_density_scale: f64,
    pub gravity_scale: f64,
    fixed_base_dt_s: f64,
    min_substeps_override: u32,
    accumulator_s: f64,
}

impl MarsEdlSimulation {
    pub fn new(seed: u64) -> Self {
        let mut world = PhysicsWorld::new();
        //Gravedad esférica 3D exacta inyectada explícitamente por cuerpo en f64
        world.gravity = Vector::ZERO;
        world.integration_parameters.dt = BASE_PHYSICS_DT_S;
        //Elimina el tope por defecto de 400 m/s para soportar velocidades orbitales (> 5,300 m/s)
        world.integration_parameters.normalized_max_linear_velocity = f64::MAX;
        world.integration_parameters.num_solver_iterations = 20;
        world.integration_parameters.warmstart_joints = true;
        world.integration_parameters.max_ccd_substeps = 4;

        Self {
            world,
            aero_solver: AeroSolver::new_mars(),
            wind_field: MarsWindField::new(seed),
            terrain: None,
            terrain_collider: None,
            aero_bodies: Vec::with_capacity(MAX_AERO_BODIES_STACK),
            primary_index: None,
            heatshield_index: None,
            parachute: SupersonicParachute::mars2020_dgb(),
            canopy_handle: None,
            canopy_mass_manager: None,
            rcs: BackshellRcs::mars2020(),
            target_bank_angle_rad: None,
            skycrane_propulsion: None,
            skycrane_handle: None,
            skycrane_mass_manager: None,
            skycrane_jet_damping: None,
            skycrane_sloshing: None,
            psi_state: PsiFieldState::empty(),
            ejection_pool: EjectionPool::new(),
            preallocated_heatshield_mesh: None,
            touchdown_confirm_timer_s: 0.0,
            bridles: None,
            rover: None,
            skycrane_stowed_rover: false,
            backshell_separated: false,
            flyaway_active: false,
            gnc: None,
            sensor_synth: None,
            last_primary_non_grav_accel_body: Vec3Body::zero(),
            last_sc_non_grav_accel_body: Vec3Body::zero(),
            last_gnc_cmd: CommandBus::idle(),
            floating_origin: FloatingOrigin::with_default_threshold(Vec3Local::zero()),
            summary: EdlTelemetrySummary::default(),
            atmosphere_density_scale: 1.0,
            gravity_scale: 1.0,
            fixed_base_dt_s: BASE_PHYSICS_DT_S,
            min_substeps_override: 1,
            accumulator_s: 0.0,
        }
    }

    pub fn set_min_substeps(&mut self, min_substeps: u32) {
        self.min_substeps_override = min_substeps.clamp(1, 16);
    }

    //Configura el paso base fijo del integrador (p. ej. 1/120 s o 1/240 s para pruebas de convergencia)
    pub fn set_base_dt_s(&mut self, dt_s: f64) {
        self.fixed_base_dt_s = dt_s.clamp(1.0 / 2_000.0, 1.0 / 30.0);
    }

    //Evalúa atmósfera aplicando el factor físico rho_scale (0.0 -> vacío exacto)
    #[inline]
    fn sample_scaled_atmosphere_with_scale(
        alt_mola: f64,
        ref_length_m: f64,
        rho_scale: f64,
    ) -> AtmosphereSample {
        let mut atmo = sample_atmosphere_mola(alt_mola, ref_length_m);
        let scale = rho_scale.max(0.0);
        if (scale - 1.0).abs() > 1e-15 {
            atmo.density_kg_m3 *= scale;
            atmo.pressure_pa *= scale;
            atmo.mean_free_path_m = crate::atmosphere::mean_free_path(
                atmo.dynamic_viscosity_pa_s,
                atmo.density_kg_m3,
                atmo.temperature_k,
            );
            atmo.knudsen = crate::atmosphere::knudsen_number(atmo.mean_free_path_m, ref_length_m);
        }
        atmo
    }

    #[inline]
    fn sample_scaled_atmosphere(&self, alt_mola: f64, ref_length_m: f64) -> AtmosphereSample {
        Self::sample_scaled_atmosphere_with_scale(
            alt_mola,
            ref_length_m,
            self.atmosphere_density_scale,
        )
    }

    //Evalúa gravedad esférica 3D escalada por g_scale (1.0 nominal Marte) y altitud MOLA
    #[inline]
    fn scaled_mars_gravity_and_mola(&self, pos_local: Vec3Local) -> (Vec3Local, f64) {
        let (g_vec, alt_mola) = Self::spherical_mars_gravity_and_mola(pos_local);
        let scale = self.gravity_scale.max(0.0);
        (g_vec.scale(scale), alt_mola)
    }

    pub fn attach_terrain(&mut self, dem: MarsTerrainDem) -> ColliderHandle {
        let collider = dem
            .build_heightfield_collider()
            .collision_groups(InteractionGroups::new(
                GROUP_TERRAIN,
                GROUP_PRIMARY_CRAFT | GROUP_EJECTED_HEATSHIELD | GROUP_ROVER_CHASSIS,
                InteractionTestMode::And,
            ));
        let (_, col_handle) = self.world.insert(RigidBodyBuilder::fixed(), collider);
        self.terrain = Some(dem);
        self.terrain_collider = Some(col_handle);
        col_handle
    }

    //Calcula altitud radial MOLA y vector gravedad central 3D exacto g(p) = -mu * r / ||r||^3 en marco LOCAL
    #[inline]
    pub fn spherical_mars_gravity_and_mola(pos_local: Vec3Local) -> (Vec3Local, f64) {
        let r_vec = Vec3Local::new(
            pos_local.x(),
            pos_local.y() + JEZERO_LANDING_RADIUS_M,
            pos_local.z(),
        );
        let r_sq = r_vec.norm_squared().max(1.0);
        let r = r_sq.sqrt();
        let g_vec = r_vec.scale(-MARS_MU / (r_sq * r));
        let alt_mola = r - MARS_RADIUS_MEAN_M;
        (g_vec, alt_mola)
    }

    //Inserta la cápsula de entrada Mars 2020 (3,350 kg, tensor de inercia real y CG desplazado para trimado natural)
    pub fn spawn_mars2020_entry_capsule(
        &mut self,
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
        let mesh = AeroMeshSoa::mars2020_aeroshell(cg, DEFAULT_INITIAL_WALL_TEMP_K);
        let inertia = Vector::new(2_920.0, 2_480.0, 2_480.0);

        //Registra estructura + escudo térmico PICA en MassPropertiesManager (único dueño hacia Rapier)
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
        mass_manager.recompute();
        let jet_damping = JetDampingTracker::new(mass_manager.inertia_total());

        let body = RigidBodyBuilder::dynamic()
            .pose(Pose::from_parts(pos_local.to_glam(), orientation.to_glam()))
            .linvel(vel_local.to_glam())
            .can_sleep(false)
            .ccd_enabled(true)
            .allow_fast_rotation(true);

        let col = ColliderBuilder::ball(1.85)
            .density(0.0)
            .friction(0.65)
            .restitution(0.08)
            .collision_groups(InteractionGroups::new(
                GROUP_PRIMARY_CRAFT,
                GROUP_TERRAIN,
                InteractionTestMode::And,
            ));

        let (handle, _) = self.world.insert(body, col);
        mass_manager.init_sync_to_rapier(&mut self.world.bodies[handle], &self.world.colliders);
        self.ejection_pool.preallocate_in_world(
            &mut self.world,
            InteractionGroups::new(GROUP_EJECTED_HEATSHIELD, GROUP_TERRAIN, InteractionTestMode::And),
        );
        if self.preallocated_heatshield_mesh.is_none() {
            self.preallocated_heatshield_mesh = Some(AeroMeshSoa::mars2020_aeroshell(
                Vec3Body::new(-0.38, 0.0, 0.0),
                DEFAULT_INITIAL_WALL_TEMP_K,
            ));
        }
        self.floating_origin.reset(pos_local);

        let idx = self.aero_bodies.len();
        self.aero_bodies.push(AeroRigidBodyEntry {
            handle,
            mesh,
            thermal: Some(ThermalSolver::new_mars2020()),
            mass_manager,
            jet_damping,
            pica_slot: CAPSULE_SLOT_HEATSHIELD,
            base_mass_kg: MARS2020_ENTRY_MASS_KG,
            base_principal_inertia: inertia,
            last_aero: AeroForceOutput::zero(),
            last_thermal: None,
        });
        if self.primary_index.is_none() {
            self.primary_index = Some(idx);
        }
        idx
    }

    //Inserta la cápsula Mars 2020 con submasas reales de lastre (2 CBMs de 75 kg + 6 EBMs de 25 kg) para trimado emergente y SUFR
    pub fn spawn_mars2020_ballast_capsule(
        &mut self,
        pos_local: Vec3Local,
        vel_local: Vec3Local,
        orientation: QuatBodyToLocal,
        include_cbms: bool,
    ) -> usize {
        //Malla en coordenadas estructurales puras: r_cg_body se lee dinámicamente desde MassPropertiesManager
        let mesh = AeroMeshSoa::mars2020_aeroshell_structural(DEFAULT_INITIAL_WALL_TEMP_K);

        let mut mass_manager = MassPropertiesManager::new();
        let x_ax = CAPSULE_BALLAST_CG_AXIAL_M;
        let core_mass = MARS2020_ENTRY_MASS_KG - HEATSHIELD_MASS_KG - (CAPSULE_EBM_COUNT as f64) * CAPSULE_EBM_MASS_KG;
        mass_manager.set_component(
            CAPSULE_SLOT_STRUCTURE,
            SubMass::with_diagonal_inertia(core_mass, Vec3Body::new(x_ax, 0.0, 0.0), 1_650.0, 1_550.0, 1_550.0),
            true,
        );
        mass_manager.set_component(
            CAPSULE_SLOT_HEATSHIELD,
            SubMass::with_diagonal_inertia(HEATSHIELD_MASS_KG, Vec3Body::new(x_ax, 0.0, 0.0), 560.0, 310.0, 310.0),
            true,
        );

        //2 CBMs de tungsteno (75 kg c/u) en +Z_body equilibrando las 6 EBMs durante el crucero (z_CG = 0)
        mass_manager.set_component(
            CAPSULE_SLOT_CBM_0,
            SubMass::solid_sphere(CAPSULE_CBM_MASS_KG, Vec3Body::new(x_ax, 0.18, CAPSULE_BALLAST_RADIUS_M), 0.12),
            include_cbms,
        );
        mass_manager.set_component(
            CAPSULE_SLOT_CBM_1,
            SubMass::solid_sphere(CAPSULE_CBM_MASS_KG, Vec3Body::new(x_ax, -0.18, CAPSULE_BALLAST_RADIUS_M), 0.12),
            include_cbms,
        );

        //6 EBMs de tungsteno (25 kg c/u) en -Z_body: al soltar CBMs desplazan el CG a -Z y generan trimado -16°
        for i in 0..CAPSULE_EBM_COUNT {
            let y_off = -0.25 + (i as f64) * 0.10;
            mass_manager.set_component(
                CAPSULE_SLOT_EBM_FIRST + i,
                SubMass::solid_sphere(CAPSULE_EBM_MASS_KG, Vec3Body::new(x_ax, y_off, -CAPSULE_BALLAST_RADIUS_M), 0.08),
                true,
            );
        }
        mass_manager.recompute();

        let p_in = mass_manager.composite().principal_inertia;
        let inertia = Vector::new(p_in.x, p_in.y, p_in.z);
        let total_m = mass_manager.total_mass_kg();
        let jet_damping = JetDampingTracker::new(mass_manager.inertia_total());

        let body = RigidBodyBuilder::dynamic()
            .pose(Pose::from_parts(pos_local.to_glam(), orientation.to_glam()))
            .linvel(vel_local.to_glam())
            .can_sleep(false)
            .ccd_enabled(true)
            .allow_fast_rotation(true);

        let col = ColliderBuilder::ball(1.85)
            .density(0.0)
            .friction(0.65)
            .restitution(0.08)
            .collision_groups(InteractionGroups::new(
                GROUP_PRIMARY_CRAFT,
                GROUP_TERRAIN,
                InteractionTestMode::And,
            ));

        let (handle, _) = self.world.insert(body, col);
        mass_manager.init_sync_to_rapier(&mut self.world.bodies[handle], &self.world.colliders);
        self.ejection_pool.preallocate_in_world(
            &mut self.world,
            InteractionGroups::new(GROUP_EJECTED_HEATSHIELD, GROUP_TERRAIN, InteractionTestMode::And),
        );
        if self.preallocated_heatshield_mesh.is_none() {
            self.preallocated_heatshield_mesh = Some(AeroMeshSoa::mars2020_aeroshell(
                Vec3Body::new(-0.38, 0.0, 0.0),
                DEFAULT_INITIAL_WALL_TEMP_K,
            ));
        }
        self.floating_origin.reset(pos_local);

        let idx = self.aero_bodies.len();
        self.aero_bodies.push(AeroRigidBodyEntry {
            handle,
            mesh,
            thermal: Some(ThermalSolver::new_mars2020()),
            mass_manager,
            jet_damping,
            pica_slot: CAPSULE_SLOT_HEATSHIELD,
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

    //Eyecta conservativamente las 2 masas de balanceo de crucero (CBMs) desplazando el CG fuera del eje
    pub fn eject_cruise_balance_masses(&mut self) -> usize {
        let Some(p_idx) = self.primary_index else {
            return 0;
        };
        let parent_h = self.aero_bodies[p_idx].handle;
        let mut ejected = 0usize;
        for slot in [CAPSULE_SLOT_CBM_0, CAPSULE_SLOT_CBM_1] {
            let entry = &mut self.aero_bodies[p_idx];
            if self
                .ejection_pool
                .eject_submass(
                    &mut self.world,
                    parent_h,
                    &mut entry.mass_manager,
                    Some(&mut entry.jet_damping),
                    slot,
                    Vec3Body::new(0.0, 0.0, 25.0),
                    true,
                    false,
                )
                .is_some()
            {
                ejected += 1;
            }
        }
        ejected
    }

    //Ejecuta maniobra SUFR: eyecta conservativamente las 6 EBMs devolviendo r_CG al eje (alpha_trim -> 0°)
    pub fn eject_entry_balance_masses_sufr(&mut self) -> usize {
        let Some(p_idx) = self.primary_index else {
            return 0;
        };
        let parent_h = self.aero_bodies[p_idx].handle;
        let mut ejected = 0usize;
        for i in 0..CAPSULE_EBM_COUNT {
            let slot = CAPSULE_SLOT_EBM_FIRST + i;
            let entry = &mut self.aero_bodies[p_idx];
            if self
                .ejection_pool
                .eject_submass(
                    &mut self.world,
                    parent_h,
                    &mut entry.mass_manager,
                    Some(&mut entry.jet_damping),
                    slot,
                    Vec3Body::new(0.0, 0.0, -15.0),
                    true,
                    false,
                )
                .is_some()
            {
                ejected += 1;
            }
        }
        ejected
    }

    //Despliega el paracaídas supersónico DGB aplicando el impulso de reacción del mortero sobre el backshell
    pub fn deploy_parachute(&mut self) -> Option<RigidBodyHandle> {
        let p_idx = self.primary_index?;
        if self.parachute.is_deployed() {
            return self.canopy_handle;
        }

        let craft_handle = self.aero_bodies[p_idx].handle;
        let craft_pos = Vec3Local::from_glam(self.world.bodies[craft_handle].translation());
        let craft_vel = Vec3Local::from_glam(self.world.bodies[craft_handle].linvel());
        let craft_rot = QuatBodyToLocal::from_glam(*self.world.bodies[craft_handle].rotation());

        let mortar_impulse_ns = self.parachute.deploy_mortar();
        //Dirección trasera respecto al vector velocidad (estela tras el backshell)
        let wake_dir = (-craft_vel)
            .try_normalize()
            .unwrap_or_else(|| craft_rot.body_to_local(Vec3Body::new(-1.0, 0.0, 0.0)));

        //Reacción hacia adelante sobre el backshell y salida de la campana a 46.7 m/s hacia atrás
        let anchor_world = craft_pos + craft_rot.body_to_local(Vec3Body::new(-2.90, 0.0, 0.0));
        self.world.bodies[craft_handle]
            .apply_impulse((-wake_dir.scale(mortar_impulse_ns)).to_glam(), true);

        let canopy_init_pos = anchor_world + wake_dir.scale(4.0);
        let canopy_init_vel = craft_vel + wake_dir.scale(46.7);

        let mut canopy_mgr = MassPropertiesManager::new();
        canopy_mgr.set_component(
            CANOPY_SLOT_DRY,
            SubMass::solid_sphere(self.parachute.dry_mass_kg, Vec3Body::zero(), 1.5),
            true,
        );
        canopy_mgr.set_component(
            CANOPY_SLOT_ADDED_MASS,
            SubMass::solid_sphere(0.0, Vec3Body::zero(), 1.5),
            true,
        );
        canopy_mgr.recompute();

        let (canopy_handle, _) = self.world.insert(
            RigidBodyBuilder::dynamic()
                .translation(canopy_init_pos.to_glam())
                .linvel(canopy_init_vel.to_glam())
                .can_sleep(false),
            ColliderBuilder::ball(1.5)
                .density(0.0)
                .collision_groups(InteractionGroups::new(
                    GROUP_PARACHUTE_CANOPY,
                    Group::NONE,
                    InteractionTestMode::And,
                )),
        );
        canopy_mgr.init_sync_to_rapier(&mut self.world.bodies[canopy_handle], &self.world.colliders);

        self.canopy_handle = Some(canopy_handle);
        self.canopy_mass_manager = Some(canopy_mgr);
        Some(canopy_handle)
    }

    //Eyecta el escudo térmico (440 kg) con el impulso axial de 770 N*s de los 9 resortes perimetrales y CCD activo
    pub fn eject_heatshield(&mut self) -> Option<usize> {
        let p_idx = self.primary_index?;
        if self.heatshield_index.is_some() {
            return self.heatshield_index;
        }

        let craft_handle = self.aero_bodies[p_idx].handle;
        let craft_pos = Vec3Local::from_glam(self.world.bodies[craft_handle].translation());
        let craft_angvel = self.world.bodies[craft_handle].angvel();
        let craft_rot = QuatBodyToLocal::from_glam(*self.world.bodies[craft_handle].rotation());

        let nose_dir_local = craft_rot.body_to_local(Vec3Body::new(1.0, 0.0, 0.0));

        //Desactiva el slot del escudo térmico en MassPropertiesManager y notifica evento discreto al jet damping
        let p_entry = &mut self.aero_bodies[p_idx];
        p_entry.mass_manager.set_active(CAPSULE_SLOT_HEATSHIELD, false);
        p_entry.mass_manager.recompute();
        let remaining_mass = p_entry.mass_manager.total_mass_kg();
        let p_prin = p_entry.mass_manager.composite().principal_inertia;
        p_entry.base_mass_kg = remaining_mass;
        p_entry.base_principal_inertia = Vector::new(p_prin.x, p_prin.y, p_prin.z);
        p_entry
            .jet_damping
            .notify_discrete_event(p_entry.mass_manager.inertia_total());
        p_entry
            .mass_manager
            .sync_to_rapier(&mut self.world.bodies[craft_handle], &self.world.colliders, true);

        //Lee la velocidad ya corregida por w x dr_cg tras sync_to_rapier antes de aplicar el impulso
        let synced_craft_vel = Vec3Local::from_glam(self.world.bodies[craft_handle].linvel());
        let impulse_vec = nose_dir_local.scale(HEATSHIELD_SEPARATION_IMPULSE_N_S);
        let craft_sep_vel = synced_craft_vel - impulse_vec.scale(1.0 / remaining_mass);
        let hs_sep_vel = synced_craft_vel + impulse_vec.scale(1.0 / HEATSHIELD_MASS_KG);
        self.world.bodies[craft_handle].set_linvel(craft_sep_vel.to_glam(), true);

        //Activa el cuerpo prealocado del escudo térmico (slot 0 de EjectionPool) con CCD contra el terreno
        let hs_cg = Vec3Body::new(-0.38, 0.0, 0.0);
        let hs_inertia = Vector::new(560.0, 310.0, 310.0);
        let hs_pos = craft_pos + nose_dir_local.scale(0.55);

        let mut hs_mass_mgr = MassPropertiesManager::new();
        hs_mass_mgr.set_component(
            0,
            SubMass::with_diagonal_inertia(HEATSHIELD_MASS_KG, hs_cg, hs_inertia.x, hs_inertia.y, hs_inertia.z),
            true,
        );
        hs_mass_mgr.recompute();
        let hs_jet_damping = JetDampingTracker::new(hs_mass_mgr.inertia_total());

        let hs_handle = self.ejection_pool.activate_heatshield_slot(
            &mut self.world,
            CAPSULE_SLOT_HEATSHIELD,
            hs_pos,
            craft_rot,
            hs_sep_vel,
            craft_angvel,
            &mut hs_mass_mgr,
        )?;

        let hs_mesh = self
            .preallocated_heatshield_mesh
            .take()
            .unwrap_or_else(|| AeroMeshSoa::mars2020_aeroshell(hs_cg, DEFAULT_INITIAL_WALL_TEMP_K));
        let hs_idx = self.aero_bodies.len();
        self.aero_bodies.push(AeroRigidBodyEntry {
            handle: hs_handle,
            mesh: hs_mesh,
            thermal: None,
            mass_manager: hs_mass_mgr,
            jet_damping: hs_jet_damping,
            pica_slot: 0,
            base_mass_kg: HEATSHIELD_MASS_KG,
            base_principal_inertia: hs_inertia,
            last_aero: AeroForceOutput::zero(),
            last_thermal: None,
        });
        self.heatshield_index = Some(hs_idx);
        Some(hs_idx)
    }

    //Inicializa el escenario acoplado Skycrane + 3 Bridles de 7.6 m + Rover Rocker-Bogie sobre el terreno
    pub fn spawn_skycrane_and_rover(&mut self, skycrane_pos_local: Vec3Local, initial_vel: Vec3Local) {
        self.spawn_skycrane_and_rover_with_propellant(
            skycrane_pos_local,
            initial_vel,
            SKYCRANE_INITIAL_PROPELLANT_KG,
        );
    }

    pub fn spawn_skycrane_and_rover_with_propellant(
        &mut self,
        skycrane_pos_local: Vec3Local,
        initial_vel: Vec3Local,
        initial_propellant_kg: f64,
    ) {
        let mut prop = SkycranePropulsion::mars2020_with_propellant(initial_propellant_kg);
        prop.set_engines_enabled(true);

        //Compone estructura seca + 3 tanques esféricos de hidracina en MassPropertiesManager
        let mut sc_mass_mgr = MassPropertiesManager::new();
        sc_mass_mgr.set_component(
            SKYCRANE_SLOT_STRUCTURE,
            SubMass::with_diagonal_inertia(
                SKYCRANE_DRY_MASS_KG,
                Vec3Body::zero(),
                820.0,
                940.0,
                820.0,
            ),
            true,
        );
        for (k, &slot) in SKYCRANE_TANK_SLOTS.iter().enumerate() {
            let tank = &prop.tanks.tanks[k];
            sc_mass_mgr.set_component(
                slot,
                SubMass::solid_sphere(tank.fuel_mass_kg(), tank.pos_body, tank.radius_m),
                true,
            );
        }
        sc_mass_mgr.recompute();
        let sc_jet_damping = JetDampingTracker::new(sc_mass_mgr.inertia_total());

        let (sc_handle, _) = self.world.insert(
            RigidBodyBuilder::dynamic()
                .translation(skycrane_pos_local.to_glam())
                .linvel(initial_vel.to_glam())
                .can_sleep(false)
                .ccd_enabled(true),
            ColliderBuilder::cuboid(1.4, 0.65, 1.3)
                .density(0.0)
                .collision_groups(InteractionGroups::none()),
        );
        sc_mass_mgr.init_sync_to_rapier(&mut self.world.bodies[sc_handle], &self.world.colliders);

        let rover_pos = skycrane_pos_local + Vec3Local::new(0.0, -1.35, 0.0);
        let rover = RockerBogieRover::spawn(
            &mut self.world,
            rover_pos.to_glam(),
            Rotation::IDENTITY,
            InteractionGroups::new(GROUP_ROVER_CHASSIS, GROUP_TERRAIN, InteractionTestMode::And),
        );
        self.world.bodies[rover.chassis_handle].set_linvel(initial_vel.to_glam(), true);
        self.world.bodies[rover.left_rocker_handle].set_linvel(initial_vel.to_glam(), true);
        self.world.bodies[rover.right_rocker_handle].set_linvel(initial_vel.to_glam(), true);

        let mut bridles = SkycraneBridleSystem::mars2020();
        bridles.activate(0.45);

        self.skycrane_propulsion = Some(prop);
        self.skycrane_handle = Some(sc_handle);
        self.skycrane_mass_manager = Some(sc_mass_mgr);
        self.skycrane_jet_damping = Some(sc_jet_damping);
        self.skycrane_sloshing = Some(AbramsonSloshing::mars2020_skycrane());
        self.touchdown_confirm_timer_s = 0.0;
        self.bridles = Some(bridles);
        self.rover = Some(rover);
        self.flyaway_active = false;
    }

    //Calcula altitud AGL exacta sobre la superficie real (parche DEM, corredor Jezero y globo 1:1)
    #[inline]
    pub fn spherical_altitude_agl(&self, pos_local: Vec3Local) -> f64 {
        if let Some(dem) = &self.terrain {
            match dem.profile {
                TerrainProfile::Flat { .. } | TerrainProfile::PlanarSlope { .. } => {
                    if dem.is_inside_patch(pos_local.x(), pos_local.z()) {
                        return pos_local.y() - dem.sample_height(pos_local.x(), pos_local.z());
                    }
                }
                TerrainProfile::JezeroLandingZone => {
                    if pos_local.x().hypot(pos_local.z()) < 64_500.0
                        && pos_local.y() > -JEZERO_LANDING_RADIUS_M * 0.5
                    {
                        return pos_local.y() - dem.sample_height(pos_local.x(), pos_local.z());
                    }
                    let r_vec = Vec3Local::new(
                        pos_local.x(),
                        pos_local.y() + JEZERO_LANDING_RADIUS_M,
                        pos_local.z(),
                    );
                    return r_vec.norm() - sample_global_mars_surface_radius(pos_local);
                }
            }
        }
        let r_vec = Vec3Local::new(
            pos_local.x(),
            pos_local.y() + JEZERO_LANDING_RADIUS_M,
            pos_local.z(),
        );
        r_vec.norm() - JEZERO_LANDING_RADIUS_M
    }

    //Recoloca dinámicamente el colisionador HeightField de alta resolución bajo el vehículo en Jezero/Marte
    fn recenter_terrain_patch_if_needed(&mut self) {
        let Some(col_h) = self.terrain_collider else {
            return;
        };
        let is_jezero = self
            .terrain
            .as_ref()
            .is_some_and(|d| matches!(d.profile, TerrainProfile::JezeroLandingZone));
        if !is_jezero {
            return;
        }
        let tracked = self.tracked_world_pos();
        //Recoloca cuando el vehículo baja de 14 km AGL y se desplaza > 30% del semiancho del parche
        let agl = self.spherical_altitude_agl(tracked);
        if agl > 14_000.0 || tracked.x().hypot(tracked.z()) > 63_000.0 {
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
        //Cuantiza el centro a pasos de 64 m para mantener continuidad geométrica y determinismo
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

    //Inicializa el escenario completo Mars 2020 autónomo desde Entry Interface (r_EI=3,522,200 m, ~630 km OSO)
    pub fn spawn_mars2020_autonomous_edl(
        &mut self,
        seed: u64,
        initial_nav_pos_err_m: [f64; 2],
        noise_scale: f64,
    ) -> usize {
        let (pos_ei, vel_ei, rot_ei) =
            compute_mars2020_ei_initial_state(MARS2020_EI_GROUND_RANGE_M, MARS2020_EI_FPA_DEG);
        let p_idx = self.spawn_mars2020_ballast_capsule(pos_ei, vel_ei, rot_ei, true);

        //Giro residual inicial de crucero (2 rpm alrededor de +X_body) para de-spin en EXOATM_PREP
        let h = self.aero_bodies[p_idx].handle;
        let spin_world = rot_ei.body_to_local(Vec3Body::new(MARS2020_EI_INITIAL_SPIN_RAD_S, 0.0, 0.0));
        self.world.bodies[h].set_angvel(spin_world.to_glam(), true);

        //Estado inicial del filtro de navegación (admite error horizontal inicial simulado de ~1-2 km)
        let init_est_pos = Vec3Local::new(
            pos_ei.x() + initial_nav_pos_err_m[0],
            pos_ei.y(),
            pos_ei.z() + initial_nav_pos_err_m[1],
        );
        let rom = FswRom::mars2020_with_dem(self.terrain.as_ref());
        self.gnc = Some(Mars2020Gnc::new_at_ei(init_est_pos, vel_ei, rot_ei, rom));
        self.sensor_synth = Some(SensorSynthesizer::new(seed, noise_scale));
        self.backshell_separated = false;
        self.skycrane_stowed_rover = false;
        self.last_primary_non_grav_accel_body = Vec3Body::zero();
        self.last_sc_non_grav_accel_body = Vec3Body::zero();
        self.last_gnc_cmd = CommandBus::idle();
        p_idx
    }

    //Separa físicamente el conjunto Skycrane + Rover estibado (2,495 kg) del backshell (349 kg) bajo paracaídas
    pub fn separate_backshell_to_pdv(&mut self) -> Option<RigidBodyHandle> {
        let p_idx = self.primary_index?;
        if self.backshell_separated || self.skycrane_handle.is_some() {
            return self.skycrane_handle;
        }

        let craft_h = self.aero_bodies[p_idx].handle;
        let craft_pos = Vec3Local::from_glam(self.world.bodies[craft_h].translation());
        let craft_vel = Vec3Local::from_glam(self.world.bodies[craft_h].linvel());
        let craft_angvel = Vec3Local::from_glam(self.world.bodies[craft_h].angvel());
        let craft_rot = QuatBodyToLocal::from_glam(*self.world.bodies[craft_h].rotation());

        //Alineación mecánica fija: +Y_skycrane apunta hacia -X_cápsula (arriba hacia el backshell)
        let q_mount = capsule_to_skycrane_body_quat();
        let sc_rot = QuatBodyToLocal(craft_rot.0 * q_mount.0);

        //Reduce el cuerpo primario a la masa seca del backshell (349 kg) permaneciendo bajo el paracaídas
        let p_entry = &mut self.aero_bodies[p_idx];
        p_entry.mass_manager.set_component(
            CAPSULE_SLOT_STRUCTURE,
            SubMass::with_diagonal_inertia(
                BACKSHELL_MASS_KG,
                Vec3Body::new(-1.85, 0.0, 0.0),
                420.0,
                310.0,
                310.0,
            ),
            true,
        );
        p_entry.mass_manager.set_active(CAPSULE_SLOT_HEATSHIELD, false);
        p_entry.mass_manager.recompute();
        let bs_prin = p_entry.mass_manager.composite().principal_inertia;
        p_entry.base_mass_kg = p_entry.mass_manager.total_mass_kg();
        p_entry.base_principal_inertia = Vector::new(bs_prin.x, bs_prin.y, bs_prin.z);
        p_entry
            .jet_damping
            .notify_discrete_event(p_entry.mass_manager.inertia_total());
        p_entry
            .mass_manager
            .sync_to_rapier(&mut self.world.bodies[craft_h], &self.world.colliders, true);

        //Instancia el PDV (Skycrane + 3 tanques 400 kg + Rover estibado 1,025 kg = 2,495 kg) sin teletransporte
        let mut prop = SkycranePropulsion::mars2020_with_propellant(SKYCRANE_INITIAL_PROPELLANT_KG);
        prop.set_engines_enabled(false);

        let mut sc_mass_mgr = MassPropertiesManager::new();
        sc_mass_mgr.set_component(
            SKYCRANE_SLOT_STRUCTURE,
            SubMass::with_diagonal_inertia(
                SKYCRANE_DRY_MASS_KG,
                Vec3Body::zero(),
                820.0,
                940.0,
                820.0,
            ),
            true,
        );
        for (k, &slot) in SKYCRANE_TANK_SLOTS.iter().enumerate() {
            let tank = &prop.tanks.tanks[k];
            sc_mass_mgr.set_component(
                slot,
                SubMass::solid_sphere(tank.fuel_mass_kg(), tank.pos_body, tank.radius_m),
                true,
            );
        }
        sc_mass_mgr.set_component(
            SKYCRANE_SLOT_ROVER_STOWED,
            SubMass::with_diagonal_inertia(
                ROVER_STOWED_MASS_KG,
                Vec3Body::new(0.0, -0.95, 0.0),
                280.0,
                420.0,
                340.0,
            ),
            true,
        );
        sc_mass_mgr.recompute();
        let sc_jet_damping = JetDampingTracker::new(sc_mass_mgr.inertia_total());

        let sc_spawn_pos = craft_pos + sc_rot.body_to_local(Vec3Body::new(0.0, -0.60, 0.0));
        let (sc_handle, _) = self.world.insert(
            RigidBodyBuilder::dynamic()
                .pose(Pose::from_parts(sc_spawn_pos.to_glam(), sc_rot.to_glam()))
                .linvel(craft_vel.to_glam())
                .angvel(craft_angvel.to_glam())
                .can_sleep(false)
                .ccd_enabled(true),
            ColliderBuilder::cuboid(1.4, 0.65, 1.3)
                .density(0.0)
                .collision_groups(InteractionGroups::none()),
        );
        sc_mass_mgr.init_sync_to_rapier(&mut self.world.bodies[sc_handle], &self.world.colliders);

        self.skycrane_propulsion = Some(prop);
        self.skycrane_handle = Some(sc_handle);
        self.skycrane_mass_manager = Some(sc_mass_mgr);
        self.skycrane_jet_damping = Some(sc_jet_damping);
        self.skycrane_sloshing = Some(AbramsonSloshing::mars2020_skycrane());
        self.skycrane_stowed_rover = true;
        self.backshell_separated = true;
        self.bridles = None;
        self.rover = None;
        self.flyaway_active = false;
        self.touchdown_confirm_timer_s = 0.0;
        Some(sc_handle)
    }

    //Libera el Rover estibado al iniciar SKYCRANE_MANEUVER y activa los 3 cables unilaterales de 7.6 m
    pub fn deploy_rover_on_bridles(&mut self) -> bool {
        if !self.skycrane_stowed_rover || self.rover.is_some() {
            return false;
        }
        let Some(sc_h) = self.skycrane_handle else {
            return false;
        };

        let sc_pos = Vec3Local::from_glam(self.world.bodies[sc_h].translation());
        let sc_vel = Vec3Local::from_glam(self.world.bodies[sc_h].linvel());
        let sc_angvel = Vec3Local::from_glam(self.world.bodies[sc_h].angvel());
        let sc_rot = QuatBodyToLocal::from_glam(*self.world.bodies[sc_h].rotation());

        let r_offset_world = sc_rot.body_to_local(Vec3Body::new(0.0, -1.35, 0.0));
        let rover_pos = sc_pos + r_offset_world;
        let rover_vel = sc_vel + sc_angvel.cross(r_offset_world);

        //Desactiva la submasa estibada en MassPropertiesManager conservando momento lineal y angular
        if let Some(sc_mgr) = &mut self.skycrane_mass_manager {
            sc_mgr.set_active(SKYCRANE_SLOT_ROVER_STOWED, false);
            sc_mgr.recompute();
            if let Some(sc_jd) = &mut self.skycrane_jet_damping {
                sc_jd.notify_discrete_event(sc_mgr.inertia_total());
            }
            sc_mgr.sync_to_rapier(&mut self.world.bodies[sc_h], &self.world.colliders, true);
        }

        let rover = RockerBogieRover::spawn(
            &mut self.world,
            rover_pos.to_glam(),
            sc_rot.to_glam(),
            InteractionGroups::new(GROUP_ROVER_CHASSIS, GROUP_TERRAIN, InteractionTestMode::And),
        );
        self.world.bodies[rover.chassis_handle].set_linvel(rover_vel.to_glam(), true);
        self.world.bodies[rover.left_rocker_handle].set_linvel(rover_vel.to_glam(), true);
        self.world.bodies[rover.right_rocker_handle].set_linvel(rover_vel.to_glam(), true);
        self.world.bodies[rover.chassis_handle].set_angvel(sc_angvel.to_glam(), true);

        let mut bridles = SkycraneBridleSystem::mars2020();
        bridles.activate(0.45);
        self.bridles = Some(bridles);
        self.rover = Some(rover);
        self.skycrane_stowed_rover = false;
        true
    }

    //Ejecuta el lazo aislado Sensores -> GNC -> Comandos discretos al inicio del sub-step (Zero Ground-Truth)
    fn step_gnc_and_execute_commands(&mut self, sub_dt: f64) {
        if self.gnc.is_none() || self.sensor_synth.is_none() {
            return;
        }

        //Lee únicamente magnitudes físicas medibles por IMU, radar TDS, cámara LVS e interruptores discretos
        let (true_pos, true_vel, true_omega_body, true_non_grav_accel_body) =
            if self.backshell_separated {
                if let Some(sc_h) = self.skycrane_handle {
                    let pos = Vec3Local::from_glam(self.world.bodies[sc_h].translation());
                    let vel = Vec3Local::from_glam(self.world.bodies[sc_h].linvel());
                    let rot = QuatBodyToLocal::from_glam(*self.world.bodies[sc_h].rotation());
                    let angvel = Vec3Local::from_glam(self.world.bodies[sc_h].angvel());
                    (
                        pos,
                        vel,
                        rot.local_to_body(angvel),
                        self.last_sc_non_grav_accel_body,
                    )
                } else {
                    (Vec3Local::zero(), Vec3Local::zero(), Vec3Body::zero(), Vec3Body::zero())
                }
            } else if let Some(p_idx) = self.primary_index {
                let h = self.aero_bodies[p_idx].handle;
                let pos = Vec3Local::from_glam(self.world.bodies[h].translation());
                let vel = Vec3Local::from_glam(self.world.bodies[h].linvel());
                let rot = QuatBodyToLocal::from_glam(*self.world.bodies[h].rotation());
                let angvel = Vec3Local::from_glam(self.world.bodies[h].angvel());
                (
                    pos,
                    vel,
                    rot.local_to_body(angvel),
                    self.last_primary_non_grav_accel_body,
                )
            } else {
                (Vec3Local::zero(), Vec3Local::zero(), Vec3Body::zero(), Vec3Body::zero())
            };

        let true_alt_agl = self.spherical_altitude_agl(true_pos);
        let heatshield_sep = self.heatshield_index.is_some();
        let chute_fired = self.parachute.is_deployed();
        let chute_inflated = chute_fired && !self.parachute.is_inflating();
        let bridles_deployed = self
            .bridles
            .as_ref()
            .is_some_and(|b| b.is_fully_deployed());

        let (mle_actual, mle_cmd, mle_max_avail, prop_kg) = if let Some(prop) =
            &self.skycrane_propulsion
        {
            (
                prop.mle_actual_throttles(),
                prop.commanded_throttle,
                prop.mle_max_available_thrust_n(),
                prop.remaining_propellant_kg(),
            )
        } else {
            (
                [0.0; MR80B_ENGINE_COUNT],
                [0.0; MR80B_ENGINE_COUNT],
                crate::propulsion::MR80B_MAX_THRUST_N,
                SKYCRANE_INITIAL_PROPELLANT_KG,
            )
        };

        let sensors = self.sensor_synth.as_mut().unwrap().sample(
            sub_dt,
            true_pos,
            true_vel,
            true_non_grav_accel_body,
            true_omega_body,
            true_alt_agl,
            heatshield_sep,
            chute_fired,
            chute_inflated,
            self.backshell_separated,
            bridles_deployed,
            mle_actual,
            mle_cmd,
            mle_max_avail,
            prop_kg,
        );

        let mut cmd = CommandBus::idle();
        self.gnc.as_mut().unwrap().step_fsw(&sensors, &mut cmd);
        self.last_gnc_cmd = cmd;

        //Ejecuta exclusivamente comandos pirotécnicos/discretos emitidos por el CommandBus
        if cmd.eject_cbms {
            let _ = self.eject_cruise_balance_masses();
        }
        if cmd.eject_ebms_sufr {
            let _ = self.eject_entry_balance_masses_sufr();
        }
        if cmd.deploy_parachute {
            let _ = self.deploy_parachute();
        }
        if cmd.eject_heatshield {
            let _ = self.eject_heatshield();
        }
        if cmd.separate_backshell {
            let _ = self.separate_backshell_to_pdv();
        }
        if cmd.deploy_bridles {
            let _ = self.deploy_rover_on_bridles();
        }
        if cmd.cut_bridles_pyro {
            if let Some(bridles) = &mut self.bridles {
                bridles.cut_pyrotechnic();
            }
            self.flyaway_active = true;
        }
    }

    //Avanza el acumulador de tiempo fijo ejecutando sub-stepping adaptativo (120 a 960 Hz)
    pub fn step(&mut self, frame_dt_s: f64) {
        let clamped_dt = frame_dt_s.clamp(0.0, 0.25);
        self.accumulator_s += clamped_dt;

        while self.accumulator_s >= self.fixed_base_dt_s - 1e-12 {
            self.step_base_tick(self.fixed_base_dt_s);
            self.accumulator_s = (self.accumulator_s - self.fixed_base_dt_s).max(0.0);
        }
    }

    //Ejecuta exactamente un tick base (1/120 s) subdividido adaptativamente según rigidez física
    pub fn step_base_tick(&mut self, base_dt_s: f64) {
        let max_q = self
            .aero_bodies
            .iter()
            .map(|b| b.last_aero.dynamic_pressure_pa)
            .fold(0.0_f64, f64::max);

        let near_ground = self.summary.altitude_agl_m < 35.0 && self.terrain.is_some();
        let cables_on = self
            .bridles
            .as_ref()
            .is_some_and(|b| b.is_active());

        let criteria = SubstepCriteria {
            max_dynamic_pressure_pa: max_q,
            parachute_inflating: self.parachute.is_inflating(),
            cables_active: cables_on,
            near_ground_contact: near_ground || self.rover.is_some(),
            max_momentum_ratio: 0.0,
        };

        let substeps = compute_adaptive_substeps(&criteria).max(self.min_substeps_override);
        let sub_dt = base_dt_s / (substeps as f64);
        self.world.integration_parameters.dt = sub_dt;
        self.summary.last_substeps = substeps;

        self.recenter_terrain_patch_if_needed();

        for _ in 0..substeps {
            self.step_single_substep(sub_dt);
        }
    }

    fn step_single_substep(&mut self, sub_dt: f64) {
        //0. Computadora de vuelo autónoma GNC (si está activa): Sensores -> FSW -> CommandBus
        let gnc_active = self.gnc.is_some();
        if gnc_active {
            self.step_gnc_and_execute_commands(sub_dt);
        }

        //1. Ambiente: limpia acumuladores externos y muestrea posición, gravedad y terreno de referencia
        for (_, body) in self.world.bodies.iter_mut() {
            if body.is_dynamic() {
                body.reset_forces(false);
                body.reset_torques(false);
            }
        }

        let (ref_pos, ref_speed) = if self.backshell_separated {
            if let Some(sc_h) = self.skycrane_handle {
                (
                    Vec3Local::from_glam(self.world.bodies[sc_h].translation()),
                    self.world.bodies[sc_h].linvel().length(),
                )
            } else if let Some(rover) = &self.rover {
                let h = rover.chassis_handle;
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
        } else if let Some(sc_h) = self.skycrane_handle {
            (
                Vec3Local::from_glam(self.world.bodies[sc_h].translation()),
                self.world.bodies[sc_h].linvel().length(),
            )
        } else if let Some(rover) = &self.rover {
            let h = rover.chassis_handle;
            (
                Vec3Local::from_glam(self.world.bodies[h].translation()),
                self.world.bodies[h].linvel().length(),
            )
        } else {
            (Vec3Local::zero(), 0.0)
        };

        let (_, ref_mola) = Self::spherical_mars_gravity_and_mola(ref_pos);
        let terrain_normal = if let Some(dem) = &self.terrain {
            let (_, n, _) = dem.sample_height_normal_soil(ref_pos.x(), ref_pos.z());
            n
        } else {
            Vec3Local::new(0.0, 1.0, 0.0)
        };
        let ref_agl = self.spherical_altitude_agl(ref_pos).max(0.0);

        //2. Viento + PSI (lectura del campo de reflujo de plumas calculado en el sub-step t-1)
        let wind_local = self.wind_field.sample_and_step_with_psi(
            ref_agl,
            ref_pos,
            terrain_normal,
            ref_speed,
            &self.psi_state,
            sub_dt,
        );

        //3. Kernel Aero SIMD leyendo r_cg_body dinámico desde MassPropertiesManager y cargas del paracaídas
        let aero_count = self.aero_bodies.len().min(MAX_AERO_BODIES_STACK);
        let mut pending_aero: [Option<PendingAeroStep>; MAX_AERO_BODIES_STACK] =
            [None; MAX_AERO_BODIES_STACK];

        for idx in 0..aero_count {
            let handle = self.aero_bodies[idx].handle;
            let pos = Vec3Local::from_glam(self.world.bodies[handle].translation());
            let vel = Vec3Local::from_glam(self.world.bodies[handle].linvel());
            let angvel_world = Vec3Local::from_glam(self.world.bodies[handle].angvel());
            let rot = QuatBodyToLocal::from_glam(*self.world.bodies[handle].rotation());
            let omega_body = rot.local_to_body(angvel_world);

            let (_, alt_mola) = self.scaled_mars_gravity_and_mola(pos);
            let atmo = self.sample_scaled_atmosphere(alt_mola, self.aero_bodies[idx].mesh.ref_length_m());

            let kin = AeroBodyKinematics {
                orientation: rot,
                velocity_cg_local: vel,
                wind_local,
                omega_body,
            };

            let r_cg_body = self.aero_bodies[idx].mass_manager.cg_body_array();
            let aero_out = self
                .aero_solver
                .evaluate_with_cg(&self.aero_bodies[idx].mesh, r_cg_body, &atmo, &kin);

            //Control RCS de actitud / bank en el vehículo primario antes de separar backshell
            let rcs_torque_local = if Some(idx) == self.primary_index && !self.backshell_separated {
                if gnc_active {
                    self.rcs.enabled = self.last_gnc_cmd.rcs_enabled;
                    let tau_rcs_body =
                        self.rcs
                            .step_gnc_torque(self.last_gnc_cmd.rcs_torque_cmd_body, sub_dt);
                    rot.body_to_local(tau_rcs_body)
                } else if self.rcs.enabled {
                    let bank_err = if let Some(target_bank) = self.target_bank_angle_rad {
                        compute_bank_angle_error_rad(pos, vel, rot, target_bank)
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

        let pending_chute = if let (Some(p_idx), Some(canopy_h)) =
            (self.primary_index, self.canopy_handle)
        {
            let craft_h = self.aero_bodies[p_idx].handle;
            let craft_rot = QuatBodyToLocal::from_glam(*self.world.bodies[craft_h].rotation());
            let anchor_offset_local = craft_rot.body_to_local(Vec3Body::new(-2.90, 0.0, 0.0));
            let anchor_world_glam =
                self.world.bodies[craft_h].translation() + anchor_offset_local.to_glam();
            let anchor_vel = Vec3Local::from_glam(
                self.world.bodies[craft_h].velocity_at_point(anchor_world_glam),
            );

            let canopy_pos = Vec3Local::from_glam(self.world.bodies[canopy_h].translation());
            let canopy_vel = Vec3Local::from_glam(self.world.bodies[canopy_h].linvel());
            let (canopy_g_vec, canopy_mola) = self.scaled_mars_gravity_and_mola(canopy_pos);
            let canopy_atmo = self.sample_scaled_atmosphere(canopy_mola, MARS2020_DIAMETER_M);

            let chute_out = self.parachute.step_loads(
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
        };

        //4. Aerotermodinámica: Sutton-Graves + SEB + ablación PICA reportando dm_abl a MassPropertiesManager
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
                let t_out = thermal.step(&mut entry.mesh, &p.atmo, &kin, sub_dt);
                thermal
                    .mass_tracker
                    .report_to_mass_manager(&mut entry.mass_manager, entry.pica_slot);
                entry.last_thermal = Some(t_out);
            } else {
                entry.last_thermal = None;
            }
        }

        //5. Propulsión, cables pasivos, terramecánica y raycasts PSI (< 65 m AGL) guardados para t+1
        if let (Some(rover), Some(terrain)) = (&mut self.rover, &self.terrain) {
            let _ = rover.step_terramechanics(&mut self.world, terrain);
        }

        let mut next_psi_state = PsiFieldState::empty();
        let mut pending_sc: Option<PendingSkycraneStep> = None;

        let sc_g_scale = self.gravity_scale.max(0.0);
        let sc_rho_scale = self.atmosphere_density_scale.max(0.0);
        if let (Some(sc_h), Some(prop)) = (self.skycrane_handle, &mut self.skycrane_propulsion) {
            let sc_pos = Vec3Local::from_glam(self.world.bodies[sc_h].translation());
            let sc_vel = Vec3Local::from_glam(self.world.bodies[sc_h].linvel());
            let sc_angvel = Vec3Local::from_glam(self.world.bodies[sc_h].angvel());
            let sc_rot = QuatBodyToLocal::from_glam(*self.world.bodies[sc_h].rotation());
            let sc_omega_body = sc_rot.local_to_body(sc_angvel);
            let (raw_g_sc_vec, sc_mola) = Self::spherical_mars_gravity_and_mola(sc_pos);
            let g_sc_vec = raw_g_sc_vec.scale(sc_g_scale);
            let g_mag = g_sc_vec.norm();
            let sc_atmo =
                Self::sample_scaled_atmosphere_with_scale(sc_mola, MARS2020_DIAMETER_M, sc_rho_scale);

            let mut current_bridle_tension = 0.0;
            let mut bridles_fully_deployed = false;
            let mut bridle_force_on_sc_local = Vec3Local::zero();
            if let (Some(bridles), Some(rover)) = (&mut self.bridles, &self.rover) {
                let r_h = rover.chassis_handle;
                let r_pos = Vec3Local::from_glam(self.world.bodies[r_h].translation());
                let r_vel = Vec3Local::from_glam(self.world.bodies[r_h].linvel());
                let r_angvel = Vec3Local::from_glam(self.world.bodies[r_h].angvel());
                let r_rot = QuatBodyToLocal::from_glam(*self.world.bodies[r_h].rotation());

                let b_out = bridles.step(
                    sc_pos,
                    sc_rot,
                    sc_vel,
                    sc_angvel,
                    r_pos,
                    r_rot,
                    r_vel,
                    r_angvel,
                    sub_dt,
                );
                current_bridle_tension = b_out.total_tension_n;
                bridles_fully_deployed = bridles.is_fully_deployed();

                for i in 0..3 {
                    let f_rov = b_out.forces_on_rover_local[i];
                    if f_rov.norm_squared() > 0.0 {
                        bridle_force_on_sc_local = bridle_force_on_sc_local - f_rov;
                        self.world.bodies[r_h].add_force_at_point(
                            f_rov.to_glam(),
                            b_out.rover_anchors_local[i].to_glam(),
                            false,
                        );
                        self.world.bodies[sc_h].add_force_at_point(
                            (-f_rov).to_glam(),
                            b_out.skycrane_anchors_local[i].to_glam(),
                            false,
                        );
                    }
                }
            }

            if gnc_active {
                //Modo GNC autónomo: aplica directamente los comandos de acelerador y máscara del CommandBus
                prop.set_engines_enabled(self.last_gnc_cmd.mle_enabled);
                prop.set_mle_gnc_enable_mask(self.last_gnc_cmd.mle_active_mask);
                prop.set_throttle_commands(&self.last_gnc_cmd.mle_throttle_cmd);
            } else {
                let mut flyaway_dir = self
                    .flyaway_active
                    .then_some(Vec3Local::new(-0.7071, 0.0, -0.7071));
                prop.command_guidance(
                    sc_rot,
                    sc_vel,
                    sc_omega_body,
                    -0.75,
                    g_mag,
                    flyaway_dir,
                    sub_dt,
                );

                //Detector GNC de Touchdown: evalúa caída de commanded_throttle[8] y descarga de cables tras despliegue
                if !self.flyaway_active {
                    let td_thresh = prop.gnc_touchdown_throttle_threshold(g_mag);
                    let mean_u = prop.mean_commanded_throttle();
                    if bridles_fully_deployed && current_bridle_tension <= 1.0 && mean_u <= td_thresh {
                        self.touchdown_confirm_timer_s += sub_dt;
                        if self.touchdown_confirm_timer_s >= 0.045 {
                            if let Some(bridles) = &mut self.bridles {
                                bridles.cut_pyrotechnic();
                            }
                            current_bridle_tension = 0.0;
                            self.flyaway_active = true;
                            flyaway_dir = Some(Vec3Local::new(-0.7071, 0.0, -0.7071));
                            prop.command_guidance(
                                sc_rot,
                                sc_vel,
                                sc_omega_body,
                                -0.75,
                                g_mag,
                                flyaway_dir,
                                0.0,
                            );
                        }
                    } else {
                        self.touchdown_confirm_timer_s = 0.0;
                    }
                }
            }

            let sc_cg_body = self
                .skycrane_mass_manager
                .as_ref()
                .map_or(Vec3Body::zero(), |m| m.cg_body());
            let prop_out =
                prop.step_with_environment(sc_rot, sc_cg_body, sc_atmo.pressure_pa, sub_dt);

            if let Some(sc_mgr) = &mut self.skycrane_mass_manager {
                let _ = prop_out.report_to_mass_manager(sc_mgr, SKYCRANE_TANK_SLOTS);
            }

            //Lanza raycasts Rapier PSI (< 65 m AGL) por los 8 chorros MR-80B para el sub-step t+1
            if self.terrain.is_some() {
                next_psi_state = evaluate_psi_raycasts(
                    &self.world,
                    GROUP_TERRAIN,
                    sc_pos,
                    sc_rot,
                    prop.mle_nozzle_positions_body(),
                    prop.mle_thrust_dirs_body(),
                    prop.mle_net_thrusts_n(),
                    sc_atmo.density_kg_m3,
                );
            }

            let non_grav_force_body =
                prop_out.force_body + sc_rot.local_to_body(bridle_force_on_sc_local);
            pending_sc = Some(PendingSkycraneStep {
                sc_h,
                sc_rot,
                sc_omega_body,
                non_grav_force_body,
                force_local: prop_out.force_local,
                torque_local: prop_out.torque_local,
                mle_nozzle_flows: prop_out.mle_nozzle_flows,
                total_thrust_n: prop_out.total_net_thrust_n,
                fuel_remaining_kg: prop_out.remaining_propellant_kg,
                bridle_tension_n: current_bridle_tension,
            });
        }
        self.psi_state = next_psi_state;

        //6. MassPropertiesManager: Steiner + SymmetricEigen + sync a Rapier (linvel corregida) + sloshing + jet damping
        for idx in 0..aero_count {
            let Some(p) = &mut pending_aero[idx] else {
                continue;
            };
            let entry = &mut self.aero_bodies[idx];
            entry.mass_manager.recompute();
            let var_tau = entry.jet_damping.step_torque_body(
                entry.mass_manager.inertia_total(),
                entry.mass_manager.cg_body(),
                p.omega_body,
                &[],
                sub_dt,
            );
            p.var_mass_torque_local = p.rot.body_to_local(var_tau.total_torque_body);

            if entry.mass_manager.needs_rapier_sync() {
                entry.mass_manager.sync_to_rapier(
                    &mut self.world.bodies[p.handle],
                    &self.world.colliders,
                    false,
                );
            }
        }

        if let (Some(chute_step), Some(canopy_mgr)) =
            (&pending_chute, &mut self.canopy_mass_manager)
        {
            canopy_mgr.update_component_sphere(
                CANOPY_SLOT_ADDED_MASS,
                chute_step.chute_out.added_mass_kg,
                1.5,
            );
            canopy_mgr.recompute();
            if canopy_mgr.needs_rapier_sync() {
                canopy_mgr.sync_to_rapier(
                    &mut self.world.bodies[chute_step.canopy_h],
                    &self.world.colliders,
                    false,
                );
            }
        }

        if let (Some(sc_step), Some(sc_mgr), Some(prop)) = (
            &mut pending_sc,
            &mut self.skycrane_mass_manager,
            &self.skycrane_propulsion,
        ) {
            sc_mgr.recompute();
            if let Some(sc_slosh) = &mut self.skycrane_sloshing {
                let sc_mass = sc_mgr.total_mass_kg().max(1.0);
                let a_app_body = sc_step.non_grav_force_body.scale(1.0 / sc_mass);
                let slosh_out = sc_slosh.step_all_tanks(
                    &prop.tanks.tanks,
                    a_app_body,
                    sc_mgr.cg_body(),
                    sub_dt,
                );
                sc_step.force_local =
                    sc_step.force_local + sc_step.sc_rot.body_to_local(slosh_out.force_body);
                sc_step.torque_local =
                    sc_step.torque_local + sc_step.sc_rot.body_to_local(slosh_out.torque_body);
            }
            if let Some(sc_jd) = &mut self.skycrane_jet_damping {
                let jd_out = sc_jd.step_torque_body(
                    sc_mgr.inertia_total(),
                    sc_mgr.cg_body(),
                    sc_step.sc_omega_body,
                    &sc_step.mle_nozzle_flows,
                    sub_dt,
                );
                sc_step.torque_local =
                    sc_step.torque_local + sc_step.sc_rot.body_to_local(jd_out.total_torque_body);
            }
            if sc_mgr.needs_rapier_sync() {
                sc_mgr.sync_to_rapier(
                    &mut self.world.bodies[sc_step.sc_h],
                    &self.world.colliders,
                    false,
                );
            }
        }

        //7. Inyecta gravedad 3D exacta sobre M(t) actualizado, estabiliza drag leyendo M(t) y aplica fuerzas/torques netos
        let g_scale = self.gravity_scale.max(0.0);
        let jezero_global_collision = self
            .terrain
            .as_ref()
            .is_some_and(|d| matches!(d.profile, TerrainProfile::JezeroLandingZone));
        let canopy_skip = self.canopy_handle;
        let inv_sub_dt = 1.0 / sub_dt.max(1e-5);

        for (handle, body) in self.world.bodies.iter_mut() {
            if body.is_dynamic() {
                let pos = Vec3Local::from_glam(body.translation());
                let (g_vec, _) = Self::spherical_mars_gravity_and_mola(pos);
                let mass = body.mass();
                if mass > 0.0 {
                    body.add_force(g_vec.scale(mass * g_scale).to_glam(), false);

                    //Colisión física global contra toda la esfera de Marte fuera del parche HeightField activo
                    if jezero_global_collision && Some(handle) != canopy_skip {
                        let inside_patch = self
                            .terrain
                            .as_ref()
                            .is_some_and(|d| d.is_inside_patch(pos.x(), pos.z()));
                        if !inside_patch {
                            let r_vec = Vec3Local::new(
                                pos.x(),
                                pos.y() + JEZERO_LANDING_RADIUS_M,
                                pos.z(),
                            );
                            let r_mag = r_vec.norm().max(1.0);
                            let r_surf = sample_global_mars_surface_radius(pos);
                            let contact_rad = 0.65;
                            let depth = (r_surf + contact_rad) - r_mag;
                            if depth > 0.0 {
                                let n_up = r_vec.scale(1.0 / r_mag);
                                let vel = Vec3Local::from_glam(body.linvel());
                                let v_n = vel.dot(n_up);
                                //Reacción normal elasto-amortiguada estable en f64 + fricción de Coulomb
                                let k_spring = (mass * 160.0).min(mass * 0.25 * inv_sub_dt * inv_sub_dt);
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

                                //Evita túnel en impactos a velocidades hipersónicas fuera del parche local
                                if depth > 0.15 && v_n < 0.0 {
                                    let clamped_pos = n_up.scale(r_surf + contact_rad)
                                        - Vec3Local::new(0.0, JEZERO_LANDING_RADIUS_M, 0.0);
                                    body.set_translation(clamped_pos.to_glam(), false);
                                    let bounced_vel = v_t.scale(0.85) + n_up.scale((-v_n * 0.06).max(0.0));
                                    body.set_linvel(bounced_vel.to_glam(), false);
                                }
                            }
                        }
                    }
                }
            }
        }

        let mut primary_non_grav_force = Vec3Local::zero();
        let mut primary_atmo = AtmosphereSample {
            altitude_mola_m: ref_mola,
            temperature_k: 210.0,
            pressure_pa: 600.0,
            density_kg_m3: 0.015,
            speed_of_sound_m_s: 230.0,
            dynamic_viscosity_pa_s: 1.2e-5,
            mean_free_path_m: 1e-4,
            knudsen: 1e-5,
            gravity_m_s2: 3.72,
        };

        for idx in 0..aero_count {
            let Some(p) = pending_aero[idx] else {
                continue;
            };
            let entry = &self.aero_bodies[idx];
            let updated_mass = entry.mass_manager.total_mass_kg().max(1.0);
            let current_vel = Vec3Local::from_glam(self.world.bodies[p.handle].linvel());
            let (safe_force, _) = stabilize_aerodynamic_force(
                p.aero_out.force_local,
                current_vel,
                wind_local,
                updated_mass,
                sub_dt,
            );
            let min_inertia = entry
                .mass_manager
                .composite()
                .principal_inertia
                .min()
                .max(10.0);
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
        if let Some(chute_step) = pending_chute {
            let canopy_rapier_mass = self.world.bodies[chute_step.canopy_h].mass();
            let eff_canopy_mass = self
                .canopy_mass_manager
                .as_ref()
                .map_or(canopy_rapier_mass, |m| m.total_mass_kg())
                .max(1.0);
            let (safe_canopy_drag, _) = stabilize_aerodynamic_force(
                chute_step.chute_out.drag_force_on_canopy_local,
                chute_step.canopy_vel,
                wind_local,
                eff_canopy_mass,
                sub_dt,
            );

            //Cancela exactamente el peso falso m_add * g(h) de la masa añadida sincronizada en Rapier (Regla 6)
            let synced_added_mass = (canopy_rapier_mass - self.parachute.dry_mass_kg).max(0.0);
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
                chute_step.chute_out.riser_force_on_capsule_local.to_glam(),
                chute_step.anchor_world_glam,
                false,
            );

            //Amortiguamiento rotacional de la brida triple (1.30 m en el perímetro del backshell) bajo tensión
            if chute_step.chute_out.tension_n > 10.0 {
                let craft_angvel = Vec3Local::from_glam(self.world.bodies[chute_step.craft_h].angvel());
                let bridle_damp_coeff = (0.045 * chute_step.chute_out.tension_n).min(3_200.0);
                let bridle_damp_tau = stabilize_aerodynamic_torque(
                    craft_angvel.scale(-bridle_damp_coeff),
                    craft_angvel,
                    1_800.0,
                    sub_dt,
                );
                self.world.bodies[chute_step.craft_h].add_torque(bridle_damp_tau.to_glam(), false);
            }

            primary_non_grav_force =
                primary_non_grav_force + chute_step.chute_out.riser_force_on_capsule_local;
            chute_tension_n = chute_step.chute_out.tension_n;
        }

        let mut current_bridle_tension = 0.0;
        let mut current_thrust_n = 0.0;
        let mut current_fuel_kg = 0.0;
        let mut sc_non_grav_force = Vec3Local::zero();
        if let Some(sc_step) = pending_sc {
            self.world.bodies[sc_step.sc_h].add_force(sc_step.force_local.to_glam(), false);
            self.world.bodies[sc_step.sc_h].add_torque(sc_step.torque_local.to_glam(), false);
            sc_non_grav_force = sc_step.force_local;
            current_thrust_n = sc_step.total_thrust_n;
            current_fuel_kg = sc_step.fuel_remaining_kg;
            current_bridle_tension = sc_step.bridle_tension_n;

            let sc_mass = self.world.bodies[sc_step.sc_h].mass().max(1.0);
            self.last_sc_non_grav_accel_body = sc_step.non_grav_force_body.scale(1.0 / sc_mass);
        }

        if let Some(p_idx) = self.primary_index {
            let ph = self.aero_bodies[p_idx].handle;
            let p_mass = self.world.bodies[ph].mass().max(1.0);
            let p_rot = QuatBodyToLocal::from_glam(*self.world.bodies[ph].rotation());
            self.last_primary_non_grav_accel_body =
                p_rot.local_to_body(primary_non_grav_force.scale(1.0 / p_mass));
        }

        //8. Paso de integración física f64 de Rapier y actualización de origen flotante / telemetría
        self.world.step();

        self.summary.sim_time_s += sub_dt;
        self.summary.parachute_tension_n = chute_tension_n;
        self.summary.peak_parachute_tension_n = self.parachute.peak_tension_n();
        self.summary.bridle_tension_n = current_bridle_tension;
        self.summary.psi_stagnation_pressure_pa = self.psi_state.combined_stagnation_pressure_pa;
        self.summary.psi_radial_outflow_m_s = self.psi_state.max_radial_outflow_m_s;
        self.summary.psi_dust_intensity = self.psi_state.dust_intensity;
        self.summary.total_thrust_n = current_thrust_n;
        self.summary.fuel_remaining_kg = current_fuel_kg;
        self.summary.wind_x_m_s = wind_local.x();
        self.summary.wind_z_m_s = wind_local.z();

        if let (Some(p_idx), false) = (self.primary_index, self.backshell_separated) {
            let h = self.aero_bodies[p_idx].handle;
            let pos = Vec3Local::from_glam(self.world.bodies[h].translation());
            let vel = Vec3Local::from_glam(self.world.bodies[h].linvel());
            let rot = QuatBodyToLocal::from_glam(*self.world.bodies[h].rotation());
            self.floating_origin.update_if_needed(pos);

            let (g_vec, alt_mola) = self.scaled_mars_gravity_and_mola(pos);
            let alt_agl = self.spherical_altitude_agl(pos);
            let mass = self.world.bodies[h].mass().max(1.0);
            let g_load = primary_non_grav_force.norm() / (mass * EARTH_G0_M_S2);
            let speed = vel.norm();

            let aero = &self.aero_bodies[p_idx].last_aero;
            let cp_max = self.aero_solver.cp_max_lut().eval(aero.mach);
            let p_stag = primary_atmo.pressure_pa + cp_max * aero.dynamic_pressure_pa;

            //Inclinación del eje trasero (-X_body = arriba visual) respecto a la vertical local (+Y)
            let aft_up = rot.body_to_local(Vec3Body::new(-1.0, 0.0, 0.0));
            let tilt_deg = aft_up.y().clamp(-1.0, 1.0).acos().to_degrees();

            self.summary.altitude_mola_m = alt_mola;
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
        } else if let Some(track_h) = if self.flyaway_active {
            self.rover.as_ref().map(|r| r.chassis_handle).or(self.skycrane_handle)
        } else {
            self.skycrane_handle.or_else(|| self.rover.as_ref().map(|r| r.chassis_handle))
        } {
            let pos = Vec3Local::from_glam(self.world.bodies[track_h].translation());
            let vel = Vec3Local::from_glam(self.world.bodies[track_h].linvel());
            let rot = QuatBodyToLocal::from_glam(*self.world.bodies[track_h].rotation());
            self.floating_origin.update_if_needed(pos);

            let (g_vec, alt_mola) = self.scaled_mars_gravity_and_mola(pos);
            let alt_agl = self.spherical_altitude_agl(pos);
            let atmo = self.sample_scaled_atmosphere(alt_mola, MARS2020_DIAMETER_M);
            let speed = vel.norm();
            let up_dir = rot.body_to_local(Vec3Body::new(0.0, 1.0, 0.0));
            let tilt_deg = up_dir.y().clamp(-1.0, 1.0).acos().to_degrees();
            let mass = self.world.bodies[track_h].mass().max(1.0);
            let g_load = sc_non_grav_force.norm() / (mass * EARTH_G0_M_S2);

            self.summary.altitude_mola_m = alt_mola;
            self.summary.altitude_agl_m = alt_agl;
            self.summary.speed_m_s = speed;
            self.summary.horiz_speed_m_s = vel.x().hypot(vel.z());
            self.summary.vert_speed_m_s = vel.y();
            self.summary.mach = speed / atmo.speed_of_sound_m_s.max(1.0);
            self.summary.dynamic_pressure_pa = 0.5 * atmo.density_kg_m3 * speed * speed;
            self.summary.stagnation_pressure_pa = atmo.pressure_pa + self.summary.dynamic_pressure_pa;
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

    //Posición lógica en f64 del cuerpo principal rastreado para sincronizar cámara y planeta
    pub fn tracked_world_pos(&self) -> Vec3Local {
        if !self.backshell_separated {
            if let Some(p_idx) = self.primary_index {
                let h = self.aero_bodies[p_idx].handle;
                return Vec3Local::from_glam(self.world.bodies[h].translation());
            }
        }
        if self.flyaway_active {
            if let Some(rover) = &self.rover {
                return Vec3Local::from_glam(self.world.bodies[rover.chassis_handle].translation());
            }
        }
        if let Some(sc_h) = self.skycrane_handle {
            return Vec3Local::from_glam(self.world.bodies[sc_h].translation());
        }
        if let Some(rover) = &self.rover {
            return Vec3Local::from_glam(self.world.bodies[rover.chassis_handle].translation());
        }
        Vec3Local::zero()
    }
}

//Calcula el error angular de bank alrededor del vector velocidad respecto al plano vertical local
fn compute_bank_angle_error_rad(
    pos_local: Vec3Local,
    vel_local: Vec3Local,
    rot: QuatBodyToLocal,
    target_bank_rad: f64,
) -> f64 {
    let Some(v_hat) = vel_local.try_normalize() else {
        return 0.0;
    };
    let r_up = Vec3Local::new(
        pos_local.x(),
        pos_local.y() + JEZERO_LANDING_RADIUS_M,
        pos_local.z(),
    )
    .try_normalize()
    .unwrap_or(Vec3Local::new(0.0, 1.0, 0.0));

    //Dirección "arriba" en el plano perpendicular a la trayectoria de vuelo
    let lift_up_ref = (r_up - v_hat.scale(r_up.dot(v_hat)))
        .try_normalize()
        .unwrap_or(Vec3Local::new(0.0, 1.0, 0.0));
    let lift_right_ref = v_hat.cross(lift_up_ref);

    //En nuestra cápsula con z_cg < 0 (alpha_trim = -16°), el vector de sustentación en BODY apunta hacia -Z_body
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
