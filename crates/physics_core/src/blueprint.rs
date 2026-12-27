//Contrato universal de plano de vehículo (VehicleBlueprint) y fábrica procedural GeometrySource.

use core::f64::consts::PI;

use nalgebra::UnitQuaternion;
use rapier3d_f64::prelude::*;
use serde::{Deserialize, Serialize};

use crate::aero::damping::PitchDampingModel;
use crate::aero::generators::{generate_aero_mesh, AeroShape};
use crate::aero::mesh_soa::AeroMeshSoa;
use crate::aero::parachute::{ParachuteConfig, SupersonicParachute};
use crate::atmosphere::wind::WindProfile;
use crate::config::DEFAULT_INITIAL_WALL_TEMP_K;
use crate::mass::sloshing::SloshAxisFrame;
use crate::mass::steiner::SubMass;
use crate::mass::MassPropertiesManager;
use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use crate::physics::collisions::{
    build_compound_vehicle_collider, stage_mutual_groups, vehicle_interaction_groups,
    ColliderValidationError, DEFAULT_GUARD_MAX_S, DEFAULT_GUARD_MIN_S, GROUP_DEBRIS, GROUP_PAYLOAD,
    GROUP_STAGE_0, GROUP_STAGE_1, GROUP_STAGE_2,
};
use crate::physics::{
    AeroBodySpawnConfig, AeroJettisonSpec, BallastGroupSpec, ParachuteDeploySpec,
    PhysicsSimulation, PoweredStageSpec, SuspendedVehicleSpec, SUSPENDED_TETHER_PYRO_MASK,
};
use crate::planet::{
    BekkerWongParams, PlanetConfig, PlanetRawParams, ATMO_LUT_LEN, TERRAIN_MATERIAL_COUNT,
};
use crate::propulsion::blowdown::{
    PolytropicTank, PropellantTankBank, PROPELLANT_TANK_COUNT,
};
use crate::propulsion::tethers::{
    TetherCollisionConfig, TetherSpec, DEFAULT_TETHER_CONTACT_DAMPING_N_S_M,
    DEFAULT_TETHER_CONTACT_STIFFNESS_N_M, DEFAULT_TETHER_FRICTION_COEFF, DEFAULT_TETHER_RADIUS_M,
    DEFAULT_TETHER_SUB_SEGMENTS, MAX_TETHER_SUB_SEGMENTS,
};
use crate::propulsion::{
    AuxThrusterSpec, MainEngineSpec, PropulsionConfig, PropulsionSystem, TorqueRcs,
    MAX_AUX_THRUSTERS, MAX_MAIN_ENGINES,
};
use crate::terrain::terramechanics::WheeledVehicleConfig;
use crate::thermal::ablation::AblativeMaterial;
use crate::thermal::materials::ThermalMaterial;
use crate::thermal::ThermalSolver;

//Versión congelada del esquema JSON para PlanetConfig, VehicleBlueprint y MissionManifest
pub const VEHICLE_BLUEPRINT_SCHEMA_VERSION: u32 = 1;
pub const PLANET_BLUEPRINT_SCHEMA_VERSION: u32 = 1;
pub const MISSION_MANIFEST_SCHEMA_VERSION: u32 = 1;

const MIN_BLUEPRINT_DIM_M: f64 = 1e-4;

//Errores tipados al deserializar o instanciar un VehicleBlueprint
#[derive(Debug, Clone, PartialEq)]
pub enum BlueprintError {
    JsonParse(String),
    UnsupportedSchemaVersion(u32),
    GlbAssetNotImplemented(String),
    EmptyStages,
    MissingStage(String),
    MissingSection(&'static str),
    InvalidMaterialIndex(usize),
    InvalidCmqCurve,
    InvalidCollider(ColliderValidationError),
    InvalidSeparation(String),
    InvalidPropulsionLayout(String),
    InvalidTetherLayout(String),
    InvalidPlanetConfig(String),
    InvalidMissionManifest(String),
}

impl core::fmt::Display for BlueprintError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::JsonParse(msg) => write!(f, "error al parsear JSON de plano: {msg}"),
            Self::UnsupportedSchemaVersion(v) => {
                write!(f, "schema_version no soportada: {v}")
            }
            Self::GlbAssetNotImplemented(uri) => write!(
                f,
                "GeometrySource::GlbAsset ({uri}) reservado para una fase futura y no implementado"
            ),
            Self::EmptyStages => write!(f, "VehicleBlueprint no contiene etapas"),
            Self::MissingStage(id) => write!(f, "etapa no encontrada en VehicleBlueprint: {id}"),
            Self::MissingSection(name) => {
                write!(f, "sección obligatoria ausente en VehicleBlueprint: {name}")
            }
            Self::InvalidMaterialIndex(idx) => {
                write!(f, "índice de material térmico fuera de rango: {idx}")
            }
            Self::InvalidCmqCurve => write!(f, "curva C_mq(M) inválida en VehicleBlueprint"),
            Self::InvalidCollider(err) => write!(f, "colisionador compuesto inválido: {err:?}"),
            Self::InvalidSeparation(msg) => {
                write!(f, "configuración de separación inválida: {msg}")
            }
            Self::InvalidPropulsionLayout(msg) => {
                write!(f, "configuración de propulsión inválida: {msg}")
            }
            Self::InvalidTetherLayout(msg) => write!(f, "configuración de cables inválida: {msg}"),
            Self::InvalidPlanetConfig(msg) => {
                write!(f, "configuración planetaria inválida: {msg}")
            }
            Self::InvalidMissionManifest(msg) => {
                write!(f, "manifiesto de misión inválido: {msg}")
            }
        }
    }
}

impl std::error::Error for BlueprintError {}

//Fuente geométrica desacoplada respecto al origen estructural (0, 0, 0)
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum GeometrySource {
    Procedural(ProceduralShape),
    //Variante reservada para futura importación de activos externos sin implementar cargador
    GlbAsset {
        uri: String,
        #[serde(default = "default_unit_scale")]
        scale: [f64; 3],
        #[serde(default)]
        origin_offset_m: [f64; 3],
    },
}

impl GeometrySource {
    #[inline]
    pub fn ensure_supported(&self) -> Result<&ProceduralShape, BlueprintError> {
        match self {
            Self::Procedural(shape) => Ok(shape),
            Self::GlbAsset { uri, .. } => Err(BlueprintError::GlbAssetNotImplemented(uri.clone())),
        }
    }
}

//Definición procedural de un ensamblaje visual en marco estructural BODY con origen (0, 0, 0)
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProceduralShape {
    #[serde(default)]
    pub root_offset_m: [f64; 3],
    #[serde(default)]
    pub root_rotation_rad: [f64; 3],
    pub primitives: Vec<ProceduralPrimitive>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProceduralPrimitive {
    pub id: String,
    pub shape: VisualPrimitiveShape,
    #[serde(default)]
    pub position_m: [f64; 3],
    #[serde(default)]
    pub rotation_rad: [f64; 3],
    #[serde(default = "default_unit_scale")]
    pub scale: [f64; 3],
    pub material: VisualMaterialSpec,
    #[serde(default = "default_true")]
    pub cast_shadow: bool,
    #[serde(default = "default_true")]
    pub receive_shadow: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum VisualPrimitiveShape {
    Box {
        size_m: [f64; 3],
    },
    Sphere {
        radius_m: f64,
        #[serde(default = "default_sphere_segments")]
        width_segments: u32,
        #[serde(default = "default_sphere_height_segments")]
        height_segments: u32,
    },
    Cylinder {
        radius_top_m: f64,
        radius_bottom_m: f64,
        height_m: f64,
        #[serde(default = "default_radial_segments")]
        radial_segments: u32,
        #[serde(default)]
        open_ended: bool,
    },
    Capsule {
        radius_m: f64,
        length_m: f64,
        #[serde(default = "default_capsule_cap_segments")]
        cap_segments: u32,
        #[serde(default = "default_radial_segments")]
        radial_segments: u32,
    },
    Cone {
        radius_m: f64,
        height_m: f64,
        #[serde(default = "default_radial_segments")]
        radial_segments: u32,
    },
    Lathe {
        profile_points: Vec<[f64; 2]>,
        #[serde(default = "default_radial_segments")]
        radial_segments: u32,
    },
    Torus {
        radius_m: f64,
        tube_m: f64,
        #[serde(default = "default_torus_radial")]
        radial_segments: u32,
        #[serde(default = "default_radial_segments")]
        tubular_segments: u32,
    },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VisualMaterialSpec {
    pub key: String,
    pub color_hex: u32,
    #[serde(default = "default_roughness")]
    pub roughness: f64,
    #[serde(default = "default_metalness")]
    pub metalness: f64,
    #[serde(default)]
    pub double_sided: bool,
}

//Colisionador compuesto convexo para Rapier (siempre con .density(0.0), cero TriMesh dinámico)
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CompoundColliderBlueprint {
    pub primitives: Vec<ColliderPrimitiveBlueprint>,
    #[serde(default = "default_friction")]
    pub friction: f64,
    #[serde(default = "default_restitution")]
    pub restitution: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ColliderPrimitiveBlueprint {
    pub shape: ColliderPrimitiveShape,
    #[serde(default)]
    pub position_m: [f64; 3],
    #[serde(default)]
    pub rotation_rad: [f64; 3],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ColliderPrimitiveShape {
    Ball { radius_m: f64 },
    Cuboid { half_extents_m: [f64; 3] },
    Cylinder { half_height_m: f64, radius_m: f64 },
    CapsuleY { half_height_m: f64, radius_m: f64 },
    Cone { half_height_m: f64, radius_m: f64 },
    ConvexHull { points_m: Vec<[f64; 3]> },
}

impl CompoundColliderBlueprint {
    //Construye el ColliderBuilder::compound con .density(0.0) y validación estricta sin TriMesh
    pub fn build_collider(&self, groups: InteractionGroups) -> Result<ColliderBuilder, BlueprintError> {
        self.build_collider_with_material(groups, self.friction, self.restitution)
    }

    //Construye el ColliderBuilder::compound permitiendo sobrescribir fricción y restitución desde `collision`
    pub fn build_collider_with_material(
        &self,
        groups: InteractionGroups,
        friction: f64,
        restitution: f64,
    ) -> Result<ColliderBuilder, BlueprintError> {
        let mut parts: Vec<(Pose, SharedShape)> = Vec::with_capacity(self.primitives.len());
        for prim in &self.primitives {
            let pose = pose_from_pos_euler(prim.position_m, prim.rotation_rad);
            let shared = match &prim.shape {
                ColliderPrimitiveShape::Ball { radius_m } => {
                    SharedShape::ball(radius_m.abs().max(MIN_BLUEPRINT_DIM_M))
                }
                ColliderPrimitiveShape::Cuboid { half_extents_m } => SharedShape::cuboid(
                    half_extents_m[0].abs().max(MIN_BLUEPRINT_DIM_M),
                    half_extents_m[1].abs().max(MIN_BLUEPRINT_DIM_M),
                    half_extents_m[2].abs().max(MIN_BLUEPRINT_DIM_M),
                ),
                ColliderPrimitiveShape::Cylinder {
                    half_height_m,
                    radius_m,
                } => SharedShape::cylinder(
                    half_height_m.abs().max(MIN_BLUEPRINT_DIM_M),
                    radius_m.abs().max(MIN_BLUEPRINT_DIM_M),
                ),
                ColliderPrimitiveShape::CapsuleY {
                    half_height_m,
                    radius_m,
                } => SharedShape::capsule_y(
                    half_height_m.abs().max(MIN_BLUEPRINT_DIM_M),
                    radius_m.abs().max(MIN_BLUEPRINT_DIM_M),
                ),
                ColliderPrimitiveShape::Cone {
                    half_height_m,
                    radius_m,
                } => SharedShape::cone(
                    half_height_m.abs().max(MIN_BLUEPRINT_DIM_M),
                    radius_m.abs().max(MIN_BLUEPRINT_DIM_M),
                ),
                ColliderPrimitiveShape::ConvexHull { points_m } => {
                    let pts: Vec<Vector> = points_m
                        .iter()
                        .map(|p| Vector::new(p[0], p[1], p[2]))
                        .collect();
                    SharedShape::convex_hull(&pts).ok_or(BlueprintError::InvalidCollider(
                        ColliderValidationError::InvalidConvexHull,
                    ))?
                }
            };
            parts.push((pose, shared));
        }

        build_compound_vehicle_collider(parts, groups, friction, restitution)
            .map_err(BlueprintError::InvalidCollider)
    }
}

//Configuración declarativa de colisión por etapa leída directamente desde JSON
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct StageCollisionBlueprint {
    pub memberships: u32,
    pub filter: u32,
    #[serde(default = "default_true")]
    pub ccd_enabled: bool,
    #[serde(default)]
    pub restitution: Option<f64>,
    #[serde(default)]
    pub friction: Option<f64>,
}

//Descriptor declarativo de separación entre etapas y ventana híbrida de guarda
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SeparationBlueprint {
    pub pyro_bit: u32,
    pub parent_stage_id: u32,
    pub child_stage_id: u32,
    #[serde(default = "default_guard_min_s")]
    pub guard_min_s: f64,
    #[serde(default = "default_guard_max_s")]
    pub guard_max_s: f64,
}

//Material térmico superficial del plano de vehículo
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ThermalMaterialBlueprint {
    pub id: String,
    pub c_th: f64,
    pub emissivity: f64,
    pub t_pyro: Option<f64>,
    pub q_star: f64,
    pub t_fail: Option<f64>,
    pub density: f64,
    pub thickness: f64,
    #[serde(default)]
    pub ablation_rate_coeff_kg_m2_s_k2: f64,
}

impl ThermalMaterialBlueprint {
    #[inline]
    pub fn to_thermal_material(&self) -> ThermalMaterial {
        ThermalMaterial {
            c_th: self.c_th.max(1.0),
            emissivity: self.emissivity.clamp(0.0, 1.0),
            t_pyro: self.t_pyro.unwrap_or(f64::INFINITY),
            q_star: self.q_star.max(0.0),
            t_fail: self.t_fail.unwrap_or(f64::INFINITY),
            density: self.density.max(1.0),
            thickness: self.thickness.max(MIN_BLUEPRINT_DIM_M),
        }
    }

    #[inline]
    pub fn to_ablative_material(&self) -> AblativeMaterial {
        AblativeMaterial {
            density_kg_m3: self.density.max(1.0),
            emissivity: self.emissivity.clamp(0.0, 1.0),
            surface_heat_capacity_j_m2_k: self.c_th.max(1.0),
            pyrolysis_temp_k: self.t_pyro.unwrap_or(f64::INFINITY),
            effective_heat_of_ablation_j_kg: self.q_star.max(0.0),
            rate_coeff_kg_m2_s_k2: self.ablation_rate_coeff_kg_m2_s_k2.max(0.0),
        }
    }
}

//Curva C_mq(M) por cuerpo para muestrear su LUT fija en AeroWorld
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CmqCurveBlueprint {
    pub mach_knots: Vec<f64>,
    pub cmq_values: Vec<f64>,
    #[serde(default)]
    pub mach_max: Option<f64>,
}

impl CmqCurveBlueprint {
    pub fn build_damping_model(&self) -> Result<PitchDampingModel, BlueprintError> {
        let model = match self.mach_max {
            Some(m_max) => PitchDampingModel::from_curve_with_mach_max(
                &self.mach_knots,
                &self.cmq_values,
                m_max,
            ),
            None => PitchDampingModel::from_curve(&self.mach_knots, &self.cmq_values),
        };
        model.ok_or(BlueprintError::InvalidCmqCurve)
    }
}

//Descriptor de superficie aerodinámica móvil (ControlSurface)
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ControlSurfaceBlueprint {
    pub id: String,
    pub panel_start: u32,
    pub panel_count: u32,
    pub hinge_pos_body: [f64; 3],
    pub hinge_axis_body: [f64; 3],
    pub min_rad: f64,
    pub max_rad: f64,
}

//Sección aerodinámica y térmica de una etapa
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AeroStageBlueprint {
    pub aero_shape: AeroShape,
    pub r_nose_m: f64,
    pub thermal_material_index: usize,
    #[serde(default)]
    pub cmq_curve: Option<CmqCurveBlueprint>,
    #[serde(default = "default_initial_wall_temp")]
    pub initial_wall_temp_k: f64,
    #[serde(default)]
    pub ablation_slot: usize,
    #[serde(default)]
    pub entry_mass_kg: f64,
    #[serde(default = "default_thermal_node_mass")]
    pub thermal_node_mass_kg: f64,
    #[serde(default = "default_rf_freq_hz")]
    pub rf_freq_hz: f64,
    #[serde(default = "default_exposure_mask")]
    pub active_exposure: u8,
    #[serde(default)]
    pub trimmed_cg_body: Option<[f64; 3]>,
    #[serde(default)]
    pub centered_cg_body: Option<[f64; 3]>,
    #[serde(default)]
    pub entry_total_inertia: Option<[f64; 3]>,
    #[serde(default)]
    pub jettison_submass_inertia: Option<[f64; 3]>,
    #[serde(default)]
    pub control_surfaces: Vec<ControlSurfaceBlueprint>,
}

//Submasa discreta registrada en MassPropertiesManager
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SubMassBlueprint {
    pub slot: usize,
    pub id: String,
    pub mass_kg: f64,
    pub cg_body: [f64; 3],
    pub inertia: SubMassInertiaBlueprint,
    #[serde(default = "default_true")]
    pub active: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum SubMassInertiaBlueprint {
    Diagonal { ixx: f64, iyy: f64, izz: f64 },
    SolidSphere { radius_m: f64 },
}

impl SubMassBlueprint {
    #[inline]
    pub fn to_submass(&self) -> SubMass {
        let cg = Vec3Body::new(self.cg_body[0], self.cg_body[1], self.cg_body[2]);
        match self.inertia {
            SubMassInertiaBlueprint::Diagonal { ixx, iyy, izz } => {
                SubMass::with_diagonal_inertia(self.mass_kg, cg, ixx, iyy, izz)
            }
            SubMassInertiaBlueprint::SolidSphere { radius_m } => {
                SubMass::solid_sphere(self.mass_kg, cg, radius_m)
            }
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BallastGroupBlueprint {
    pub group_id: String,
    pub slots: Vec<usize>,
    pub impulse_body: [f64; 3],
    #[serde(default = "default_true")]
    pub enable_ccd: bool,
}

impl BallastGroupBlueprint {
    #[inline]
    pub fn to_spec(&self) -> BallastGroupSpec {
        BallastGroupSpec::from_slice(
            &self.slots,
            Vec3Body::new(
                self.impulse_body[0],
                self.impulse_body[1],
                self.impulse_body[2],
            ),
            self.enable_ccd,
        )
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TorqueRcsBlueprint {
    pub max_roll_torque_nm: f64,
    pub max_pitch_yaw_torque_nm: f64,
    pub initial_fuel_kg: f64,
    pub isp_s: f64,
    pub lever_arm_m: f64,
}

impl TorqueRcsBlueprint {
    #[inline]
    pub const fn to_torque_rcs(&self) -> TorqueRcs {
        TorqueRcs::new(
            self.max_roll_torque_nm,
            self.max_pitch_yaw_torque_nm,
            self.initial_fuel_kg,
            self.isp_s,
            self.lever_arm_m,
        )
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParachuteBlueprint {
    pub diameter_m: f64,
    pub dry_mass_kg: f64,
    pub line_length_m: f64,
    pub mortar_ejection_speed_m_s: f64,
    pub limit_load_n: f64,
    pub fill_constant_n: f64,
    pub inflation_exponent: f64,
    pub added_mass_k: f64,
    pub riser_stiffness_n_m: f64,
    pub riser_damping_n_s_m: f64,
    pub deployment_bag_area_m2: f64,
    pub ultimate_load_factor: f64,
    pub cd_mach_knots: Vec<f64>,
    pub cd_values: Vec<f64>,
    pub anchor_offset_body: [f64; 3],
    pub initial_wake_offset_m: f64,
    pub canopy_collider_radius_m: f64,
    pub bridle_damp_coeff: f64,
    pub bridle_damp_max_n_m_s: f64,
    pub bridle_damp_ref_inertia: f64,
}

impl ParachuteBlueprint {
    pub fn build_parachute(&self) -> SupersonicParachute {
        let r = (self.diameter_m * 0.5).max(MIN_BLUEPRINT_DIM_M);
        let cfg = ParachuteConfig {
            diameter_m: self.diameter_m.max(MIN_BLUEPRINT_DIM_M),
            full_area_m2: PI * r * r,
            dry_mass_kg: self.dry_mass_kg.max(1e-3),
            line_length_m: self.line_length_m.max(0.1),
            mortar_ejection_speed_m_s: self.mortar_ejection_speed_m_s.max(0.0),
            limit_load_n: self.limit_load_n.max(1.0),
            fill_constant_n: self.fill_constant_n.max(0.1),
            inflation_exponent: self.inflation_exponent.max(0.1),
            added_mass_k: self.added_mass_k.max(0.0),
            riser_stiffness_n_m: self.riser_stiffness_n_m.max(1.0),
            riser_damping_n_s_m: self.riser_damping_n_s_m.max(0.0),
            deployment_bag_area_m2: self.deployment_bag_area_m2.max(1e-4),
            ultimate_load_factor: self.ultimate_load_factor.max(1.0),
        };
        SupersonicParachute::new(cfg, &self.cd_mach_knots, &self.cd_values)
    }

    pub fn build_deploy_spec(&self) -> ParachuteDeploySpec {
        ParachuteDeploySpec {
            parachute: self.build_parachute(),
            anchor_offset_body: Vec3Body::new(
                self.anchor_offset_body[0],
                self.anchor_offset_body[1],
                self.anchor_offset_body[2],
            ),
            initial_wake_offset_m: self.initial_wake_offset_m,
            canopy_collider_radius_m: self.canopy_collider_radius_m,
            bridle_damp_coeff: self.bridle_damp_coeff,
            bridle_damp_max_n_m_s: self.bridle_damp_max_n_m_s,
            bridle_damp_ref_inertia: self.bridle_damp_ref_inertia,
            collision_groups: stage_mutual_groups(GROUP_STAGE_2),
            ccd_enabled: true,
            friction: 0.5,
            restitution: 0.0,
            guard_min_s: DEFAULT_GUARD_MIN_S,
            guard_max_s: DEFAULT_GUARD_MAX_S,
            riser_collision: TetherCollisionConfig::disabled(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AeroJettisonBlueprint {
    pub submass_slot: usize,
    pub jettison_mass_kg: f64,
    pub jettison_cg_body: [f64; 3],
    pub jettison_inertia: [f64; 3],
    pub separation_impulse_n_s: f64,
    pub separation_axis_body: [f64; 3],
    pub spawn_offset_m: f64,
    pub aero_shape: AeroShape,
    pub r_nose_m: f64,
    pub thermal_material_index: usize,
    #[serde(default = "default_initial_wall_temp")]
    pub initial_wall_temp_k: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ThrusterMountBlueprint {
    pub position_body: [f64; 3],
    pub thrust_dir_body: [f64; 3],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MainEngineBlueprintSpec {
    pub max_thrust_n: f64,
    pub min_active_thrust_n: f64,
    pub cant_angle_deg: f64,
    pub isp_s: f64,
    pub exit_area_m2: f64,
    pub valve_tau_s: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AuxThrusterBlueprintSpec {
    pub max_thrust_n: f64,
    pub isp_s: f64,
    pub exit_area_m2: f64,
    pub min_pulse_width_s: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PropellantTankBlueprint {
    pub position_body: [f64; 3],
    pub radius_m: f64,
    pub volume_m3: f64,
    pub initial_pressure_pa: f64,
    pub propellant_density_kg_m3: f64,
    pub polytropic_k: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SloshFrameBlueprint {
    YUp,
    ZUp,
}

impl From<SloshFrameBlueprint> for SloshAxisFrame {
    #[inline]
    fn from(value: SloshFrameBlueprint) -> Self {
        match value {
            SloshFrameBlueprint::YUp => SloshAxisFrame::YUp,
            SloshFrameBlueprint::ZUp => SloshAxisFrame::ZUp,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PoweredStageBlueprint {
    pub dry_mass_kg: f64,
    pub initial_propellant_kg: f64,
    pub hover_ref_gravity_m_s2: f64,
    pub aux_feed_tank_index: usize,
    pub main_spec: MainEngineBlueprintSpec,
    pub main_engines: Vec<ThrusterMountBlueprint>,
    pub aux_spec: AuxThrusterBlueprintSpec,
    pub aux_thrusters: Vec<ThrusterMountBlueprint>,
    pub tanks: Vec<PropellantTankBlueprint>,
    pub structure_slot: usize,
    pub structure_cg_body: [f64; 3],
    pub structure_inertia: [f64; 3],
    pub tank_slots: [usize; PROPELLANT_TANK_COUNT],
    pub collider_half_extents: [f64; 3],
    pub mount_quat_xyzw: [f64; 4],
    pub spawn_offset_stage_body: [f64; 3],
    pub parent_post_sep_slot: usize,
    pub parent_post_sep_mass_kg: f64,
    pub parent_post_sep_cg_body: [f64; 3],
    pub parent_post_sep_inertia: [f64; 3],
    #[serde(default)]
    pub parent_disable_slot: Option<usize>,
    #[serde(default)]
    pub stowed_payload_slot: Option<usize>,
    pub stowed_payload_mass_kg: f64,
    pub stowed_payload_cg_body: [f64; 3],
    pub stowed_payload_inertia: [f64; 3],
    pub slosh_frame: SloshFrameBlueprint,
    pub ref_length_m: f64,
    pub unload_throttle_margin_kg: f64,
    pub default_escape_dir: [f64; 3],
    pub default_descent_vy_m_s: f64,
}

impl PoweredStageBlueprint {
    //Construye la banca de tanques (1..=3 tanques activos; los restantes quedan en 0 kg)
    pub fn build_tank_bank(&self, total_fuel_kg: f64) -> Result<PropellantTankBank, BlueprintError> {
        if self.tanks.is_empty() || self.tanks.len() > PROPELLANT_TANK_COUNT {
            return Err(BlueprintError::InvalidPropulsionLayout(format!(
                "se esperaban 1..={PROPELLANT_TANK_COUNT} tanques y se recibieron {}",
                self.tanks.len()
            )));
        }
        let active_count = self.tanks.len();
        let per_tank = total_fuel_kg.max(0.0) / (active_count as f64);
        let mut built = [PolytropicTank::new(
            Vec3Body::zero(),
            0.2,
            0.1,
            1e5,
            0.0,
            1000.0,
            1.4,
        ); PROPELLANT_TANK_COUNT];
        for (i, t) in self.tanks.iter().enumerate() {
            built[i] = PolytropicTank::new(
                Vec3Body::new(t.position_body[0], t.position_body[1], t.position_body[2]),
                t.radius_m.max(0.05),
                t.volume_m3.max(1e-4),
                t.initial_pressure_pa.max(1.0),
                per_tank,
                t.propellant_density_kg_m3.max(1.0),
                t.polytropic_k.max(1.01),
            );
        }
        Ok(PropellantTankBank::new(
            built,
            self.aux_feed_tank_index % active_count,
        ))
    }

    //Construye PropulsionConfig permitiendo sobrescribir ángulo de cant, masa seca y propelente
    pub fn build_propulsion_config(
        &self,
        cant_override_deg: Option<f64>,
        dry_mass_override_kg: Option<f64>,
        propellant_override_kg: Option<f64>,
    ) -> Result<PropulsionConfig, BlueprintError> {
        if self.main_engines.is_empty() || self.main_engines.len() > MAX_MAIN_ENGINES {
            return Err(BlueprintError::InvalidPropulsionLayout(format!(
                "cantidad inválida de motores principales: {}",
                self.main_engines.len()
            )));
        }
        if self.aux_thrusters.len() > MAX_AUX_THRUSTERS {
            return Err(BlueprintError::InvalidPropulsionLayout(format!(
                "cantidad inválida de propulsores auxiliares: {}",
                self.aux_thrusters.len()
            )));
        }

        let cant_deg = cant_override_deg.unwrap_or(self.main_spec.cant_angle_deg);
        let recompute_cant = cant_override_deg
            .is_some_and(|c| (c - self.main_spec.cant_angle_deg).abs() > 1e-12);
        let (sin_c, cos_c) = cant_deg.to_radians().sin_cos();

        let mut main_pos = [Vec3Body::zero(); MAX_MAIN_ENGINES];
        let mut main_dirs = [Vec3Body::zero(); MAX_MAIN_ENGINES];
        for (i, eng) in self.main_engines.iter().enumerate() {
            let p = Vec3Body::new(
                eng.position_body[0],
                eng.position_body[1],
                eng.position_body[2],
            );
            main_pos[i] = p;
            if recompute_cant {
                let r_xz = p.x().hypot(p.z());
                if r_xz > 1e-9 {
                    let ux = p.x() / r_xz;
                    let uz = p.z() / r_xz;
                    main_dirs[i] = Vec3Body::new(-sin_c * ux, cos_c, -sin_c * uz);
                } else {
                    main_dirs[i] = Vec3Body::new(0.0, cos_c, 0.0);
                }
            } else {
                main_dirs[i] = Vec3Body::new(
                    eng.thrust_dir_body[0],
                    eng.thrust_dir_body[1],
                    eng.thrust_dir_body[2],
                );
            }
        }

        let mut aux_pos = [Vec3Body::zero(); MAX_AUX_THRUSTERS];
        let mut aux_dirs = [Vec3Body::zero(); MAX_AUX_THRUSTERS];
        for (i, aux) in self.aux_thrusters.iter().enumerate() {
            aux_pos[i] = Vec3Body::new(
                aux.position_body[0],
                aux.position_body[1],
                aux.position_body[2],
            );
            aux_dirs[i] = Vec3Body::new(
                aux.thrust_dir_body[0],
                aux.thrust_dir_body[1],
                aux.thrust_dir_body[2],
            );
        }

        let fuel_kg = propellant_override_kg.unwrap_or(self.initial_propellant_kg);
        let tanks = self.build_tank_bank(fuel_kg)?;
        let dry = dry_mass_override_kg.unwrap_or(self.dry_mass_kg).max(1.0);
        let init_hover_weight_n =
            (dry + tanks.total_fuel_mass_kg() + self.stowed_payload_mass_kg.max(0.0))
                * self.hover_ref_gravity_m_s2.max(0.0);

        Ok(PropulsionConfig {
            main_positions_body: main_pos,
            main_thrust_dirs_body: main_dirs,
            main_spec: MainEngineSpec {
                max_thrust_n: self.main_spec.max_thrust_n.max(0.0),
                min_active_thrust_n: self.main_spec.min_active_thrust_n.max(0.0),
                cant_angle_deg: cant_deg,
                isp_s: self.main_spec.isp_s.max(1.0),
                exit_area_m2: self.main_spec.exit_area_m2.max(0.0),
                valve_tau_s: self.main_spec.valve_tau_s.max(1e-4),
            },
            aux_positions_body: aux_pos,
            aux_thrust_dirs_body: aux_dirs,
            aux_spec: AuxThrusterSpec {
                max_thrust_n: self.aux_spec.max_thrust_n.max(0.0),
                isp_s: self.aux_spec.isp_s.max(1.0),
                exit_area_m2: self.aux_spec.exit_area_m2.max(0.0),
                min_pulse_width_s: self.aux_spec.min_pulse_width_s.max(0.0),
            },
            dry_mass_kg: dry,
            tanks,
            initial_hover_thrust_n: init_hover_weight_n,
        })
    }

    pub fn build_propulsion_system(
        &self,
        cant_override_deg: Option<f64>,
        dry_mass_override_kg: Option<f64>,
        propellant_override_kg: Option<f64>,
    ) -> Result<PropulsionSystem, BlueprintError> {
        Ok(PropulsionSystem::new(self.build_propulsion_config(
            cant_override_deg,
            dry_mass_override_kg,
            propellant_override_kg,
        )?))
    }

    pub fn build_stage_spec(
        &self,
        propellant_override_kg: Option<f64>,
    ) -> Result<PoweredStageSpec, BlueprintError> {
        let propulsion = self.build_propulsion_config(None, None, propellant_override_kg)?;
        let q = self.mount_quat_xyzw;
        let mount_quat = QuatBodyToLocal(UnitQuaternion::new_normalize(nalgebra::Quaternion::new(
            q[3], q[0], q[1], q[2],
        )));
        Ok(PoweredStageSpec {
            propulsion,
            structure_slot: self.structure_slot,
            structure_mass_kg: self.dry_mass_kg.max(1.0),
            structure_cg_body: Vec3Body::new(
                self.structure_cg_body[0],
                self.structure_cg_body[1],
                self.structure_cg_body[2],
            ),
            structure_inertia: Vector::new(
                self.structure_inertia[0],
                self.structure_inertia[1],
                self.structure_inertia[2],
            ),
            tank_slots: self.tank_slots,
            collider_half_extents: Vector::new(
                self.collider_half_extents[0],
                self.collider_half_extents[1],
                self.collider_half_extents[2],
            ),
            mount_quat,
            spawn_offset_stage_body: Vec3Body::new(
                self.spawn_offset_stage_body[0],
                self.spawn_offset_stage_body[1],
                self.spawn_offset_stage_body[2],
            ),
            parent_post_sep_slot: self.parent_post_sep_slot,
            parent_post_sep_mass_kg: self.parent_post_sep_mass_kg.max(1.0),
            parent_post_sep_cg_body: Vec3Body::new(
                self.parent_post_sep_cg_body[0],
                self.parent_post_sep_cg_body[1],
                self.parent_post_sep_cg_body[2],
            ),
            parent_post_sep_inertia: Vector::new(
                self.parent_post_sep_inertia[0],
                self.parent_post_sep_inertia[1],
                self.parent_post_sep_inertia[2],
            ),
            parent_disable_slot: self.parent_disable_slot,
            stowed_payload_slot: self.stowed_payload_slot,
            stowed_payload_mass_kg: self.stowed_payload_mass_kg.max(0.0),
            stowed_payload_cg_body: Vec3Body::new(
                self.stowed_payload_cg_body[0],
                self.stowed_payload_cg_body[1],
                self.stowed_payload_cg_body[2],
            ),
            stowed_payload_inertia: Vector::new(
                self.stowed_payload_inertia[0],
                self.stowed_payload_inertia[1],
                self.stowed_payload_inertia[2],
            ),
            slosh_frame: self.slosh_frame.into(),
            ref_length_m: self.ref_length_m.max(MIN_BLUEPRINT_DIM_M),
            unload_throttle_margin_kg: self.unload_throttle_margin_kg.max(0.0),
            default_escape_dir: Vec3Local::new(
                self.default_escape_dir[0],
                self.default_escape_dir[1],
                self.default_escape_dir[2],
            ),
            default_descent_vy_m_s: self.default_descent_vy_m_s,
            collision_groups: stage_mutual_groups(GROUP_STAGE_1),
            ccd_enabled: true,
            friction: 0.5,
            restitution: 0.05,
            guard_min_s: DEFAULT_GUARD_MIN_S,
            guard_max_s: DEFAULT_GUARD_MAX_S,
        })
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TetherBlueprint {
    #[serde(default)]
    pub tether_id: Option<u32>,
    #[serde(default)]
    pub body_a_stage_id: Option<u32>,
    #[serde(default)]
    pub body_b_stage_id: Option<u32>,
    #[serde(default)]
    pub anchor_a_body: [f64; 3],
    #[serde(default)]
    pub anchor_b_body: [f64; 3],
    #[serde(default = "default_tether_len_m")]
    pub initial_rest_len_m: f64,
    #[serde(default = "default_tether_len_m")]
    pub max_len_m: f64,
    #[serde(default)]
    pub reel_rate_m_s: f64,
    #[serde(default = "default_tether_stiffness")]
    pub stiffness_n_m: f64,
    #[serde(default = "default_tether_damping")]
    pub damping_n_s_m: f64,
    #[serde(default = "default_tether_max_tension")]
    pub max_tension_n: f64,
    #[serde(default = "default_tether_pyro_mask")]
    pub pyro_group_mask: u32,
    #[serde(default)]
    pub collision_enabled: bool,
    #[serde(default = "default_tether_sub_segments")]
    pub sub_segments: u8,
    #[serde(default = "default_tether_radius_m")]
    pub radius_m: f64,
    #[serde(default = "default_tether_contact_stiffness")]
    pub contact_stiffness_n_m: f64,
    #[serde(default = "default_tether_contact_damping")]
    pub contact_damping_n_s_m: f64,
    #[serde(default = "default_tether_friction")]
    pub friction_coeff: f64,
    #[serde(default)]
    pub break_tension_n: Option<f64>,
    #[serde(default)]
    pub shear_break_force_n: Option<f64>,
    #[serde(default)]
    pub melt_temp_k: Option<f64>,
}

impl TetherBlueprint {
    #[inline]
    pub fn to_collision_config(&self) -> TetherCollisionConfig {
        TetherCollisionConfig {
            collision_enabled: self.collision_enabled,
            sub_segments: self.sub_segments.clamp(1, MAX_TETHER_SUB_SEGMENTS),
            radius_m: self.radius_m.max(1e-3),
            contact_stiffness_n_m: self.contact_stiffness_n_m.max(0.0),
            contact_damping_n_s_m: self.contact_damping_n_s_m.max(0.0),
            friction_coeff: self.friction_coeff.max(0.0),
            shear_break_force_n: self.shear_break_force_n.unwrap_or(0.0).max(0.0),
            melt_temp_k: self
                .melt_temp_k
                .filter(|&t| t.is_finite() && t > 0.0)
                .unwrap_or(f64::INFINITY),
        }
    }

    pub fn validate(&self) -> Result<(), BlueprintError> {
        if self.sub_segments == 0 || self.sub_segments > MAX_TETHER_SUB_SEGMENTS {
            return Err(BlueprintError::InvalidTetherLayout(format!(
                "sub_segments fuera de rango 1..={MAX_TETHER_SUB_SEGMENTS}: {}",
                self.sub_segments
            )));
        }
        if !self.radius_m.is_finite() || self.radius_m <= 0.0 {
            return Err(BlueprintError::InvalidTetherLayout(
                "radius_m debe ser finito y positivo".to_string(),
            ));
        }
        if !self.contact_stiffness_n_m.is_finite()
            || self.contact_stiffness_n_m < 0.0
            || !self.contact_damping_n_s_m.is_finite()
            || self.contact_damping_n_s_m < 0.0
            || !self.friction_coeff.is_finite()
            || self.friction_coeff < 0.0
        {
            return Err(BlueprintError::InvalidTetherLayout(
                "parámetros de contacto del cable deben ser finitos y >= 0".to_string(),
            ));
        }
        if let Some(sb) = self.shear_break_force_n {
            if !sb.is_finite() || sb < 0.0 {
                return Err(BlueprintError::InvalidTetherLayout(
                    "shear_break_force_n debe ser finito y >= 0".to_string(),
                ));
            }
        }
        if let Some(mt) = self.melt_temp_k {
            if !mt.is_finite() || mt <= 0.0 {
                return Err(BlueprintError::InvalidTetherLayout(
                    "melt_temp_k debe ser finito y > 0".to_string(),
                ));
            }
        }
        Ok(())
    }

    #[inline]
    pub fn to_spec(&self, rest_len_override_m: Option<f64>) -> TetherSpec {
        let max_len = self.max_len_m.max(0.1);
        let rest_len = rest_len_override_m
            .unwrap_or(self.initial_rest_len_m)
            .clamp(0.1, max_len);
        let break_tension = self
            .break_tension_n
            .unwrap_or(self.max_tension_n)
            .max(1.0);
        TetherSpec {
            anchor_a_body: Vec3Body::new(
                self.anchor_a_body[0],
                self.anchor_a_body[1],
                self.anchor_a_body[2],
            ),
            anchor_b_body: Vec3Body::new(
                self.anchor_b_body[0],
                self.anchor_b_body[1],
                self.anchor_b_body[2],
            ),
            rest_len,
            max_len,
            reel_rate: self.reel_rate_m_s.max(0.0),
            stiffness: self.stiffness_n_m.max(1.0),
            damping: self.damping_n_s_m.max(0.0),
            max_tension_n: break_tension,
            pyro_group_mask: self.pyro_group_mask,
            ..TetherSpec::inactive()
        }
        .with_collision(self.to_collision_config())
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WheeledVehicleBlueprint {
    pub chassis_mass_kg: f64,
    pub chassis_half_extents: [f64; 3],
    pub side_mass_kg: f64,
    pub side_half_extents: [f64; 3],
    pub left_pivot_local: [f64; 3],
    pub right_pivot_local: [f64; 3],
    pub left_wheel_offsets: [[f64; 3]; 3],
    pub right_wheel_offsets: [[f64; 3]; 3],
    pub wheel_radius_m: f64,
    pub wheel_width_m: f64,
    pub wheel_flexure_stiffness_n_m: f64,
    pub wheel_flexure_damping_n_s_m: f64,
    pub diff_bar_stiffness_n_m_rad: f64,
    pub diff_bar_damping_n_m_s_rad: f64,
    pub joint_angle_limit_rad: f64,
}

impl WheeledVehicleBlueprint {
    pub fn to_config(&self) -> WheeledVehicleConfig {
        let cx = (2.0 * self.chassis_half_extents[0]).max(MIN_BLUEPRINT_DIM_M);
        let cy = (2.0 * self.chassis_half_extents[1]).max(MIN_BLUEPRINT_DIM_M);
        let cz = (2.0 * self.chassis_half_extents[2]).max(MIN_BLUEPRINT_DIM_M);
        let cm = self.chassis_mass_kg.max(1.0);
        let chassis_i = Vector::new(
            (cm / 12.0) * (cy * cy + cz * cz),
            (cm / 12.0) * (cx * cx + cz * cz),
            (cm / 12.0) * (cx * cx + cy * cy),
        );

        let sx = (2.0 * self.side_half_extents[0]).max(MIN_BLUEPRINT_DIM_M);
        let sy = (2.0 * self.side_half_extents[1]).max(MIN_BLUEPRINT_DIM_M);
        let sz = (2.0 * self.side_half_extents[2]).max(MIN_BLUEPRINT_DIM_M);
        let sm = self.side_mass_kg.max(1.0);
        let side_i = Vector::new(
            (sm / 12.0) * (sy * sy + sz * sz),
            (sm / 12.0) * (sx * sx + sz * sz),
            (sm / 12.0) * (sx * sx + sy * sy),
        );

        let left_wheels = [
            Vector::new(
                self.left_wheel_offsets[0][0],
                self.left_wheel_offsets[0][1],
                self.left_wheel_offsets[0][2],
            ),
            Vector::new(
                self.left_wheel_offsets[1][0],
                self.left_wheel_offsets[1][1],
                self.left_wheel_offsets[1][2],
            ),
            Vector::new(
                self.left_wheel_offsets[2][0],
                self.left_wheel_offsets[2][1],
                self.left_wheel_offsets[2][2],
            ),
        ];
        let right_wheels = [
            Vector::new(
                self.right_wheel_offsets[0][0],
                self.right_wheel_offsets[0][1],
                self.right_wheel_offsets[0][2],
            ),
            Vector::new(
                self.right_wheel_offsets[1][0],
                self.right_wheel_offsets[1][1],
                self.right_wheel_offsets[1][2],
            ),
            Vector::new(
                self.right_wheel_offsets[2][0],
                self.right_wheel_offsets[2][1],
                self.right_wheel_offsets[2][2],
            ),
        ];

        WheeledVehicleConfig {
            chassis_mass_kg: cm,
            chassis_half_extents: Vector::new(
                self.chassis_half_extents[0],
                self.chassis_half_extents[1],
                self.chassis_half_extents[2],
            ),
            chassis_inertia: chassis_i,
            side_mass_kg: sm,
            side_half_extents: Vector::new(
                self.side_half_extents[0],
                self.side_half_extents[1],
                self.side_half_extents[2],
            ),
            side_inertia: side_i,
            left_pivot_local: Vector::new(
                self.left_pivot_local[0],
                self.left_pivot_local[1],
                self.left_pivot_local[2],
            ),
            right_pivot_local: Vector::new(
                self.right_pivot_local[0],
                self.right_pivot_local[1],
                self.right_pivot_local[2],
            ),
            wheel_offsets_in_side: [left_wheels, right_wheels],
            wheel_radius_m: self.wheel_radius_m.max(0.01),
            wheel_width_m: self.wheel_width_m.max(0.01),
            wheel_flexure_stiffness_n_m: self.wheel_flexure_stiffness_n_m.max(1.0),
            wheel_flexure_damping_n_s_m: self.wheel_flexure_damping_n_s_m.max(0.0),
            diff_bar_stiffness_n_m_rad: self.diff_bar_stiffness_n_m_rad.max(1.0),
            diff_bar_damping_n_m_s_rad: self.diff_bar_damping_n_m_s_rad.max(0.0),
            joint_angle_limit_rad: self.joint_angle_limit_rad.clamp(0.01, PI * 0.5),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SuspendedVehicleBlueprint {
    pub vehicle: WheeledVehicleBlueprint,
    pub tethers: Vec<TetherBlueprint>,
    pub spawn_offset_stage_body: [f64; 3],
    #[serde(default)]
    pub stowed_payload_slot: Option<usize>,
}

impl SuspendedVehicleBlueprint {
    pub fn build_tether_specs(
        &self,
        rest_len_override_m: Option<f64>,
    ) -> Result<Vec<TetherSpec>, BlueprintError> {
        if self.tethers.is_empty() {
            return Err(BlueprintError::InvalidTetherLayout(
                "la lista de cables suspendidos está vacía".to_string(),
            ));
        }
        Ok(self
            .tethers
            .iter()
            .map(|t| t.to_spec(rest_len_override_m))
            .collect())
    }

    pub fn build_spec(&self) -> Result<SuspendedVehicleSpec, BlueprintError> {
        let specs = self.build_tether_specs(None)?;
        Ok(SuspendedVehicleSpec::with_tethers(
            self.vehicle.to_config(),
            &specs,
            Vec3Body::new(
                self.spawn_offset_stage_body[0],
                self.spawn_offset_stage_body[1],
                self.spawn_offset_stage_body[2],
            ),
            self.stowed_payload_slot,
        ))
    }
}

//Etapa estructural individual de un vehículo con su geometría, colisionador y subsistemas
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VehicleStageBlueprint {
    pub id: String,
    pub body_slot: u32,
    #[serde(default)]
    pub stage_id: Option<u32>,
    #[serde(default = "default_collision_group_name")]
    pub collision_group: String,
    #[serde(default)]
    pub collision: Option<StageCollisionBlueprint>,
    pub geometry: GeometrySource,
    pub collider: CompoundColliderBlueprint,
    #[serde(default)]
    pub aero: Option<AeroStageBlueprint>,
    #[serde(default)]
    pub submasses: Vec<SubMassBlueprint>,
    #[serde(default)]
    pub ballast_groups: Vec<BallastGroupBlueprint>,
    #[serde(default)]
    pub torque_rcs: Option<TorqueRcsBlueprint>,
    #[serde(default)]
    pub parachute: Option<ParachuteBlueprint>,
    #[serde(default)]
    pub aero_jettison: Option<AeroJettisonBlueprint>,
    #[serde(default)]
    pub powered_stage: Option<PoweredStageBlueprint>,
    #[serde(default)]
    pub suspended_vehicle: Option<SuspendedVehicleBlueprint>,
}

impl VehicleStageBlueprint {
    #[inline]
    pub fn effective_stage_id(&self) -> u32 {
        self.stage_id.unwrap_or(self.body_slot)
    }

    #[inline]
    pub fn collision_group_bits(&self) -> Group {
        match self.collision_group.as_str() {
            "stage_0" => GROUP_STAGE_0,
            "stage_1" => GROUP_STAGE_1,
            "stage_2" => GROUP_STAGE_2,
            "payload" => GROUP_PAYLOAD,
            "debris" => GROUP_DEBRIS,
            _ => GROUP_STAGE_0,
        }
    }

    //Resuelve memberships y filter desde la sección `collision` o colisión mutua completa por defecto
    #[inline]
    pub fn interaction_groups(&self) -> InteractionGroups {
        if let Some(col) = self.collision {
            vehicle_interaction_groups(
                Group::from_bits_truncate(col.memberships),
                Group::from_bits_truncate(col.filter),
            )
        } else {
            stage_mutual_groups(self.collision_group_bits())
        }
    }

    #[inline]
    pub fn ccd_enabled(&self) -> bool {
        self.collision.map_or(true, |c| c.ccd_enabled)
    }

    #[inline]
    pub fn effective_friction(&self) -> f64 {
        self.collision
            .and_then(|c| c.friction)
            .unwrap_or(self.collider.friction)
            .max(0.0)
    }

    #[inline]
    pub fn effective_restitution(&self) -> f64 {
        self.collision
            .and_then(|c| c.restitution)
            .unwrap_or(self.collider.restitution)
            .clamp(0.0, 1.0)
    }

    //Construye el colisionador compuesto Rapier usando los grupos, fricción y restitución declarados
    pub fn build_stage_collider(&self) -> Result<ColliderBuilder, BlueprintError> {
        self.build_compound_collider(self.interaction_groups())
    }

    //Construye el colisionador compuesto Rapier de la etapa verificando soporte de GeometrySource
    pub fn build_compound_collider(
        &self,
        groups: InteractionGroups,
    ) -> Result<ColliderBuilder, BlueprintError> {
        let _ = self.geometry.ensure_supported()?;
        self.collider.build_collider_with_material(
            groups,
            self.effective_friction(),
            self.effective_restitution(),
        )
    }

    //Genera la malla aerodinámica analítica SoA de la etapa desde AeroShape
    pub fn build_aero_mesh(
        &self,
        cg_body: Vec3Body,
        wall_temp_override_k: Option<f64>,
    ) -> Result<Option<AeroMeshSoa>, BlueprintError> {
        let _ = self.geometry.ensure_supported()?;
        let Some(aero) = &self.aero else {
            return Ok(None);
        };
        let t_init = wall_temp_override_k.unwrap_or(aero.initial_wall_temp_k);
        Ok(Some(generate_aero_mesh(&aero.aero_shape, cg_body, t_init)))
    }

    pub fn build_pitch_damping(&self) -> Result<PitchDampingModel, BlueprintError> {
        let Some(aero) = &self.aero else {
            return Ok(PitchDampingModel::zero());
        };
        match &aero.cmq_curve {
            Some(curve) => curve.build_damping_model(),
            None => Ok(PitchDampingModel::zero()),
        }
    }

    pub fn build_mass_manager(&self, disable_slots: &[usize]) -> MassPropertiesManager {
        let mut mgr = MassPropertiesManager::new();
        for sub in &self.submasses {
            let disabled = disable_slots.contains(&sub.slot);
            mgr.set_component(sub.slot, sub.to_submass(), sub.active && !disabled);
        }
        mgr.recompute();
        mgr
    }
}

//Plano maestro universal de vehículo multi-etapa cargado desde JSON en init_mission()
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VehicleBlueprint {
    pub schema_version: u32,
    pub id: String,
    pub display_name: String,
    pub thermal_materials: Vec<ThermalMaterialBlueprint>,
    pub stages: Vec<VehicleStageBlueprint>,
    #[serde(default)]
    pub separations: Vec<SeparationBlueprint>,
    #[serde(default)]
    pub tethers: Vec<TetherBlueprint>,
}

impl VehicleBlueprint {
    //Deserializa un plano de vehículo desde JSON verificando schema_version y geometría soportada
    pub fn from_json(json: &str) -> Result<Self, BlueprintError> {
        let bp: Self =
            serde_json::from_str(json).map_err(|e| BlueprintError::JsonParse(e.to_string()))?;
        bp.validate_core()?;
        Ok(bp)
    }

    pub fn to_json_pretty(&self) -> Result<String, BlueprintError> {
        serde_json::to_string_pretty(self).map_err(|e| BlueprintError::JsonParse(e.to_string()))
    }

    //Validación mínima estructural del plano (sin lógica específica de vehículos)
    pub fn validate_core(&self) -> Result<(), BlueprintError> {
        if self.schema_version != VEHICLE_BLUEPRINT_SCHEMA_VERSION {
            return Err(BlueprintError::UnsupportedSchemaVersion(
                self.schema_version,
            ));
        }
        if self.stages.is_empty() {
            return Err(BlueprintError::EmptyStages);
        }
        for stage in &self.stages {
            let _ = stage.geometry.ensure_supported()?;
            if let Some(col) = stage.collision {
                if col.memberships == 0 || col.filter == 0 {
                    return Err(BlueprintError::InvalidCollider(
                        ColliderValidationError::EmptyCollisionGroups,
                    ));
                }
                if let Some(f) = col.friction {
                    if !f.is_finite() || f < 0.0 {
                        return Err(BlueprintError::InvalidSeparation(
                            "friction debe ser finito y >= 0".to_string(),
                        ));
                    }
                }
                if let Some(r) = col.restitution {
                    if !r.is_finite() || !(0.0..=1.0).contains(&r) {
                        return Err(BlueprintError::InvalidSeparation(
                            "restitution debe estar en [0, 1]".to_string(),
                        ));
                    }
                }
            }
            if let Some(aero) = &stage.aero {
                if aero.thermal_material_index >= self.thermal_materials.len() {
                    return Err(BlueprintError::InvalidMaterialIndex(
                        aero.thermal_material_index,
                    ));
                }
            }
            if let Some(jet) = &stage.aero_jettison {
                if jet.thermal_material_index >= self.thermal_materials.len() {
                    return Err(BlueprintError::InvalidMaterialIndex(
                        jet.thermal_material_index,
                    ));
                }
            }
            if let Some(sv) = &stage.suspended_vehicle {
                for tether in &sv.tethers {
                    tether.validate()?;
                }
            }
        }
        for tether in &self.tethers {
            tether.validate()?;
        }
        for sep in &self.separations {
            if !sep.guard_min_s.is_finite()
                || sep.guard_min_s < 0.0
                || !sep.guard_max_s.is_finite()
                || sep.guard_max_s < sep.guard_min_s
            {
                return Err(BlueprintError::InvalidSeparation(format!(
                    "ventana de guarda inválida en pyro_bit {}: [{}, {}]",
                    sep.pyro_bit, sep.guard_min_s, sep.guard_max_s
                )));
            }
        }
        Ok(())
    }

    #[inline]
    pub fn primary_stage(&self) -> Result<&VehicleStageBlueprint, BlueprintError> {
        self.stages.first().ok_or(BlueprintError::EmptyStages)
    }

    #[inline]
    pub fn stage_by_id(&self, id: &str) -> Result<&VehicleStageBlueprint, BlueprintError> {
        self.stages
            .iter()
            .find(|s| s.id == id)
            .ok_or_else(|| BlueprintError::MissingStage(id.to_string()))
    }

    #[inline]
    pub fn stage_by_slot(&self, body_slot: u32) -> Option<&VehicleStageBlueprint> {
        self.stages.iter().find(|s| s.body_slot == body_slot)
    }

    #[inline]
    pub fn stage_by_stage_id(&self, stage_id: u32) -> Option<&VehicleStageBlueprint> {
        self.stages
            .iter()
            .find(|s| s.effective_stage_id() == stage_id)
    }

    //Busca la definición de separación declarada por canal pirotécnico y opcionalmente por etapa hija
    #[inline]
    pub fn separation_for_pyro(
        &self,
        pyro_bit: u32,
        child_stage_id: Option<u32>,
    ) -> Option<&SeparationBlueprint> {
        if let Some(cid) = child_stage_id {
            if let Some(exact) = self
                .separations
                .iter()
                .find(|s| s.pyro_bit == pyro_bit && s.child_stage_id == cid)
            {
                return Some(exact);
            }
        }
        self.separations.iter().find(|s| s.pyro_bit == pyro_bit)
    }

    //Devuelve la ventana `(guard_min_s, guard_max_s)` configurada en JSON o los valores por defecto
    #[inline]
    pub fn separation_guard_window(&self, pyro_bit: u32, child_stage_id: Option<u32>) -> (f64, f64) {
        self.separation_for_pyro(pyro_bit, child_stage_id)
            .map_or((DEFAULT_GUARD_MIN_S, DEFAULT_GUARD_MAX_S), |s| {
                (s.guard_min_s.max(0.0), s.guard_max_s.max(s.guard_min_s.max(0.0)))
            })
    }

    #[inline]
    pub fn material(&self, index: usize) -> Result<&ThermalMaterialBlueprint, BlueprintError> {
        self.thermal_materials
            .get(index)
            .ok_or(BlueprintError::InvalidMaterialIndex(index))
    }

    #[inline]
    pub fn powered_stage_blueprint(&self) -> Result<&PoweredStageBlueprint, BlueprintError> {
        self.stages
            .iter()
            .find_map(|s| s.powered_stage.as_ref())
            .ok_or(BlueprintError::MissingSection("powered_stage"))
    }

    #[inline]
    pub fn suspended_vehicle_blueprint(&self) -> Result<&SuspendedVehicleBlueprint, BlueprintError> {
        self.stages
            .iter()
            .find_map(|s| s.suspended_vehicle.as_ref())
            .ok_or(BlueprintError::MissingSection("suspended_vehicle"))
    }

    //Construye la especificación de paracaídas combinando su etapa de colisión y ventana de guarda JSON
    pub fn build_parachute_deploy_spec(&self) -> Result<ParachuteDeploySpec, BlueprintError> {
        let primary = self.primary_stage()?;
        let chute = primary
            .parachute
            .as_ref()
            .ok_or(BlueprintError::MissingSection("parachute"))?;
        let mut spec = chute.build_deploy_spec();
        let sep = self.separation_for_pyro(2, None);
        let canopy_stage = sep
            .and_then(|s| self.stage_by_stage_id(s.child_stage_id))
            .or_else(|| self.stages.iter().find(|s| s.collision_group == "stage_2"));
        if let Some(st) = canopy_stage {
            spec.collision_groups = st.interaction_groups();
            spec.ccd_enabled = st.ccd_enabled();
            spec.friction = st.effective_friction();
            spec.restitution = st.effective_restitution();
        }
        let (g_min, g_max) = self.separation_guard_window(
            2,
            canopy_stage.map(VehicleStageBlueprint::effective_stage_id),
        );
        spec.guard_min_s = g_min;
        spec.guard_max_s = g_max;
        if let Some(canopy_id) = canopy_stage.map(VehicleStageBlueprint::effective_stage_id) {
            let primary_id = primary.effective_stage_id();
            if let Some(tb) = self.tether_for_stages(primary_id, canopy_id) {
                spec.riser_collision = tb.to_collision_config();
            }
        }
        Ok(spec)
    }

    //Busca una declaración de cable en `tethers` que conecte el par de etapas `(stage_a, stage_b)`
    #[inline]
    pub fn tether_for_stages(&self, stage_a: u32, stage_b: u32) -> Option<&TetherBlueprint> {
        self.tethers.iter().find(|t| {
            matches!(
                (t.body_a_stage_id, t.body_b_stage_id),
                (Some(a), Some(b)) if (a == stage_a && b == stage_b) || (a == stage_b && b == stage_a)
            )
        })
    }

    //Construye la especificación de etapa propulsada leyendo colisión y guarda desde JSON
    pub fn build_powered_stage_spec(
        &self,
        propellant_override_kg: Option<f64>,
    ) -> Result<PoweredStageSpec, BlueprintError> {
        let stage = self
            .stages
            .iter()
            .find(|s| s.powered_stage.is_some())
            .ok_or(BlueprintError::MissingSection("powered_stage"))?;
        let powered = stage
            .powered_stage
            .as_ref()
            .ok_or(BlueprintError::MissingSection("powered_stage"))?;
        let mut spec = powered.build_stage_spec(propellant_override_kg)?;
        spec.collision_groups = stage.interaction_groups();
        spec.ccd_enabled = stage.ccd_enabled();
        spec.friction = stage.effective_friction();
        spec.restitution = stage.effective_restitution();
        let (g_min, g_max) =
            self.separation_guard_window(4, Some(stage.effective_stage_id()));
        spec.guard_min_s = g_min;
        spec.guard_max_s = g_max;
        Ok(spec)
    }

    //Construye la especificación de vehículo suspendido leyendo colisión y guarda desde JSON
    pub fn build_suspended_vehicle_spec(&self) -> Result<SuspendedVehicleSpec, BlueprintError> {
        let stage = self
            .stages
            .iter()
            .find(|s| s.suspended_vehicle.is_some())
            .ok_or(BlueprintError::MissingSection("suspended_vehicle"))?;
        let suspended = stage
            .suspended_vehicle
            .as_ref()
            .ok_or(BlueprintError::MissingSection("suspended_vehicle"))?;
        let (g_min, g_max) =
            self.separation_guard_window(5, Some(stage.effective_stage_id()));
        Ok(suspended.build_spec()?.with_collision_and_guard(
            stage.interaction_groups(),
            stage.ccd_enabled(),
            stage.effective_friction(),
            stage.effective_restitution(),
            g_min,
            g_max,
        ))
    }

    pub fn build_aero_jettison_spec(&self) -> Result<AeroJettisonSpec, BlueprintError> {
        let primary = self.primary_stage()?;
        let jet = primary
            .aero_jettison
            .as_ref()
            .ok_or(BlueprintError::MissingSection("aero_jettison"))?;
        let mat = self.material(jet.thermal_material_index)?;
        let cg = Vec3Body::new(
            jet.jettison_cg_body[0],
            jet.jettison_cg_body[1],
            jet.jettison_cg_body[2],
        );
        let sep = self.separation_for_pyro(3, None);
        let child_stage = sep
            .and_then(|s| self.stage_by_stage_id(s.child_stage_id))
            .or_else(|| self.stage_by_slot(1))
            .or_else(|| self.stages.iter().find(|s| s.collision_group == "debris"));
        let (collider_shape, collision_groups, ccd_enabled, friction, restitution) =
            match child_stage {
                Some(st) => {
                    let built = st.build_stage_collider()?.build();
                    (
                        Some(built.shared_shape().clone()),
                        st.interaction_groups(),
                        st.ccd_enabled(),
                        st.effective_friction(),
                        st.effective_restitution(),
                    )
                }
                None => (None, stage_mutual_groups(GROUP_DEBRIS), true, 0.65, 0.08),
            };
        let (guard_min_s, guard_max_s) = self.separation_guard_window(
            3,
            child_stage.map(VehicleStageBlueprint::effective_stage_id),
        );
        Ok(AeroJettisonSpec {
            submass_slot: jet.submass_slot,
            jettison_mass_kg: jet.jettison_mass_kg.max(1e-3),
            jettison_cg_body: cg,
            jettison_inertia: Vector::new(
                jet.jettison_inertia[0],
                jet.jettison_inertia[1],
                jet.jettison_inertia[2],
            ),
            separation_impulse_n_s: jet.separation_impulse_n_s,
            separation_axis_body: Vec3Body::new(
                jet.separation_axis_body[0],
                jet.separation_axis_body[1],
                jet.separation_axis_body[2],
            ),
            spawn_offset_m: jet.spawn_offset_m,
            mesh: generate_aero_mesh(&jet.aero_shape, cg, jet.initial_wall_temp_k),
            r_nose_m: jet.r_nose_m.max(MIN_BLUEPRINT_DIM_M),
            damping: PitchDampingModel::zero(),
            thermal_material: mat.to_thermal_material(),
            collider_shape,
            collision_groups,
            ccd_enabled,
            friction,
            restitution,
            guard_min_s,
            guard_max_s,
        })
    }

    //Resuelve los grupos de colisión de fragmentos prealocados desde la etapa de escombros del JSON
    #[inline]
    fn fragment_interaction_groups(&self) -> InteractionGroups {
        self.stages
            .iter()
            .find(|s| s.collision_group == "debris")
            .map_or_else(
                || stage_mutual_groups(GROUP_DEBRIS),
                VehicleStageBlueprint::interaction_groups,
            )
    }

    //Prepara una PhysicsSimulation completamente poblada a partir del VehicleBlueprint
    pub fn build_simulation(
        &self,
        planet: PlanetConfig,
        seed: u64,
    ) -> Result<PhysicsSimulation, BlueprintError> {
        self.validate_core()?;
        let primary = self.primary_stage()?;
        let mut sim = PhysicsSimulation::with_planet(planet, seed);

        if let Some(rcs) = &primary.torque_rcs {
            sim.rcs = rcs.to_torque_rcs();
        }
        for group in &primary.ballast_groups {
            match group.group_id.as_str() {
                "A" | "a" => {
                    let (g_min, g_max) = self.separation_guard_window(0, None);
                    sim.set_ballast_group_a(group.to_spec().with_guard_window(g_min, g_max));
                }
                "B" | "b" => {
                    let (g_min, g_max) = self.separation_guard_window(1, None);
                    sim.set_ballast_group_b(group.to_spec().with_guard_window(g_min, g_max));
                }
                _ => {}
            }
        }
        if primary.parachute.is_some() {
            sim.stage_parachute(self.build_parachute_deploy_spec()?);
        }
        if primary.aero_jettison.is_some() {
            sim.stage_secondary_aero_jettison(self.build_aero_jettison_spec()?);
        }
        if self.powered_stage_blueprint().is_ok() {
            sim.stage_powered_stage(self.build_powered_stage_spec(None)?);
        }
        if self.suspended_vehicle_blueprint().is_ok() {
            sim.stage_suspended_vehicle(self.build_suspended_vehicle_spec()?);
        }

        Ok(sim)
    }

    //Inserta la etapa primaria con submasas discretas (lastres, estructura y escudo) desde el blueprint
    pub fn spawn_primary_stage_with_submasses(
        &self,
        sim: &mut PhysicsSimulation,
        pos_local: Vec3Local,
        vel_local: Vec3Local,
        orientation: QuatBodyToLocal,
        disable_slots: &[usize],
    ) -> Result<usize, BlueprintError> {
        let primary = self.primary_stage()?;
        let aero = primary
            .aero
            .as_ref()
            .ok_or(BlueprintError::MissingSection("aero"))?;
        let mat_bp = self.material(aero.thermal_material_index)?;

        let mesh = generate_aero_mesh(
            &aero.aero_shape,
            Vec3Body::zero(),
            aero.initial_wall_temp_k,
        );
        let mass_manager = primary.build_mass_manager(disable_slots);
        let damping = primary.build_pitch_damping()?;
        let entry_mass = if aero.entry_mass_kg > 0.0 {
            aero.entry_mass_kg
        } else {
            mass_manager.total_mass_kg()
        };
        let thermal = ThermalSolver::from_planet(
            &sim.planet,
            mat_bp.to_ablative_material(),
            aero.r_nose_m,
            entry_mass,
            aero.thermal_node_mass_kg,
            aero.rf_freq_hz,
        );
        let groups = primary.interaction_groups();
        let collider = primary.build_compound_collider(groups)?;
        let frag_groups = self.fragment_interaction_groups();

        let idx = sim.spawn_aero_body_with_collider(
            AeroBodySpawnConfig {
                pos_local,
                vel_local,
                orientation,
                mesh,
                r_nose_m: aero.r_nose_m,
                damping,
                thermal_material: mat_bp.to_thermal_material(),
                thermal: Some(thermal),
                mass_manager,
                ablation_slot: aero.ablation_slot,
                collider_radius_m: 1.0,
                friction: primary.effective_friction(),
                restitution: primary.effective_restitution(),
                collision_groups: groups,
                fragment_collision_groups: frag_groups,
            },
            collider,
        );
        let rb_h = sim.aero_bodies[idx].handle;
        sim.world.bodies[rb_h].enable_ccd(primary.ccd_enabled());
        Ok(idx)
    }

    //Inserta la etapa primaria usando el CG fijo (trimado o centrado) declarado en el blueprint
    pub fn spawn_primary_stage_fixed_cg(
        &self,
        sim: &mut PhysicsSimulation,
        pos_local: Vec3Local,
        vel_local: Vec3Local,
        orientation: QuatBodyToLocal,
        use_trimmed_cg: bool,
    ) -> Result<usize, BlueprintError> {
        let primary = self.primary_stage()?;
        let aero = primary
            .aero
            .as_ref()
            .ok_or(BlueprintError::MissingSection("aero"))?;
        let mat_bp = self.material(aero.thermal_material_index)?;

        let cg_arr = if use_trimmed_cg {
            aero.trimmed_cg_body
                .or(aero.centered_cg_body)
                .unwrap_or([0.0, 0.0, 0.0])
        } else {
            aero.centered_cg_body.unwrap_or([0.0, 0.0, 0.0])
        };
        let cg = Vec3Body::new(cg_arr[0], cg_arr[1], cg_arr[2]);
        let mesh = generate_aero_mesh(&aero.aero_shape, cg, aero.initial_wall_temp_k);

        let total_inertia = aero.entry_total_inertia.unwrap_or([1_000.0, 1_000.0, 1_000.0]);
        let jet_inertia = aero
            .jettison_submass_inertia
            .unwrap_or([0.0, 0.0, 0.0]);
        let jettison_mass = primary
            .aero_jettison
            .as_ref()
            .map_or(0.0, |j| j.jettison_mass_kg);
        let jettison_slot = primary
            .aero_jettison
            .as_ref()
            .map_or(aero.ablation_slot, |j| j.submass_slot);
        let entry_mass = aero.entry_mass_kg.max(1.0);
        let struct_mass = (entry_mass - jettison_mass).max(1.0);

        let mut mass_manager = MassPropertiesManager::new();
        mass_manager.set_component(
            0,
            SubMass::with_diagonal_inertia(
                struct_mass,
                cg,
                (total_inertia[0] - jet_inertia[0]).max(10.0),
                (total_inertia[1] - jet_inertia[1]).max(10.0),
                (total_inertia[2] - jet_inertia[2]).max(10.0),
            ),
            true,
        );
        if jettison_mass > 0.0 {
            mass_manager.set_component(
                jettison_slot,
                SubMass::with_diagonal_inertia(
                    jettison_mass,
                    cg,
                    jet_inertia[0].max(1.0),
                    jet_inertia[1].max(1.0),
                    jet_inertia[2].max(1.0),
                ),
                true,
            );
        }

        let damping = primary.build_pitch_damping()?;
        let thermal = ThermalSolver::from_planet(
            &sim.planet,
            mat_bp.to_ablative_material(),
            aero.r_nose_m,
            entry_mass,
            aero.thermal_node_mass_kg,
            aero.rf_freq_hz,
        );
        let groups = primary.interaction_groups();
        let collider = primary.build_compound_collider(groups)?;
        let frag_groups = self.fragment_interaction_groups();

        let idx = sim.spawn_aero_body_with_collider(
            AeroBodySpawnConfig {
                pos_local,
                vel_local,
                orientation,
                mesh,
                r_nose_m: aero.r_nose_m,
                damping,
                thermal_material: mat_bp.to_thermal_material(),
                thermal: Some(thermal),
                mass_manager,
                ablation_slot: aero.ablation_slot,
                collider_radius_m: 1.0,
                friction: primary.effective_friction(),
                restitution: primary.effective_restitution(),
                collision_groups: groups,
                fragment_collision_groups: frag_groups,
            },
            collider,
        );
        let rb_h = sim.aero_bodies[idx].handle;
        sim.world.bodies[rb_h].enable_ccd(primary.ccd_enabled());
        Ok(idx)
    }

    //Instancia una etapa propulsada directamente con su colisionador compuesto (.density(0.0))
    pub fn spawn_powered_stage(
        &self,
        sim: &mut PhysicsSimulation,
        pos_local: Vec3Local,
        vel_local: Vec3Local,
        propellant_override_kg: Option<f64>,
        include_suspended_vehicle: bool,
        enable_engines: bool,
    ) -> Result<RigidBodyHandle, BlueprintError> {
        let stage = self
            .stages
            .iter()
            .find(|s| s.powered_stage.is_some())
            .ok_or(BlueprintError::MissingSection("powered_stage"))?;
        let stage_spec = self.build_powered_stage_spec(propellant_override_kg)?;
        let suspended_spec = if include_suspended_vehicle {
            if self.suspended_vehicle_blueprint().is_ok() {
                Some(self.build_suspended_vehicle_spec()?)
            } else {
                None
            }
        } else {
            None
        };
        let collider = stage.build_stage_collider()?;
        let handle = sim.spawn_powered_stage_with_collider(
            pos_local,
            vel_local,
            stage_spec,
            suspended_spec,
            enable_engines,
            collider,
        );
        sim.floating_origin.reset(pos_local);
        Ok(handle)
    }
}

//Parámetros Bekker-Wong serializables para activos JSON de planetas
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BekkerWongBlueprint {
    pub static_friction: f64,
    pub dynamic_friction: f64,
    pub restitution: f64,
    pub kc_n_mn1: f64,
    pub kphi_n_mn2: f64,
    pub sinkage_exponent_n: f64,
    pub cohesion_pa: f64,
    pub friction_angle_rad: f64,
    pub shear_modulus_k_m: f64,
    pub is_deformable: bool,
}

impl BekkerWongBlueprint {
    #[inline]
    pub fn to_params(self) -> BekkerWongParams {
        BekkerWongParams {
            static_friction: self.static_friction.max(0.0),
            dynamic_friction: self.dynamic_friction.max(0.0),
            restitution: self.restitution.clamp(0.0, 1.0),
            kc_n_mn1: self.kc_n_mn1.max(0.0),
            kphi_n_mn2: self.kphi_n_mn2.max(0.0),
            sinkage_exponent_n: self.sinkage_exponent_n.max(0.01),
            cohesion_pa: self.cohesion_pa.max(0.0),
            friction_angle_rad: self.friction_angle_rad.clamp(0.0, PI * 0.49),
            shear_modulus_k_m: self.shear_modulus_k_m.max(1e-4),
            is_deformable: self.is_deformable,
        }
    }
}

//Nodo altitudinal [altitud_m, temp_K, presion_Pa, densidad_kg_m3] para perfiles atmosféricos JSON
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AtmoKnotBlueprint {
    pub alt_m: f64,
    pub temp_k: f64,
    pub pressure_pa: f64,
    pub density_kg_m3: f64,
}

//Perfil atmosférico en JSON: vacío absoluto o tabla altitudinal interpolada hacia 512 celdas O(1)
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum AtmosphereProfileBlueprint {
    Vacuum {
        surface_temp_k: f64,
    },
    Tabulated {
        h_min_m: f64,
        dh_m: f64,
        knots: Vec<AtmoKnotBlueprint>,
        #[serde(default = "default_upper_scale_height")]
        upper_scale_height_m: f64,
    },
}

//Perfil tabular de viento medio en JSON
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WindProfileBlueprint {
    #[serde(default)]
    pub table_min_alt_m: f64,
    #[serde(default = "default_wind_step")]
    pub table_step_m: f64,
    #[serde(default)]
    pub east_m_s: Vec<f64>,
    #[serde(default)]
    pub north_m_s: Vec<f64>,
    #[serde(default = "default_wind_decay")]
    pub upper_decay_scale_m: f64,
    #[serde(default = "default_roughness_z0")]
    pub roughness_z0_m: f64,
}

//Cartucho JSON universal de planeta (schema_version: 1) compilado hacia PlanetConfig O(1)
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlanetBlueprint {
    pub schema_version: u32,
    pub id: String,
    pub display_name: String,
    pub mu: f64,
    pub r_eq: f64,
    pub r_mean: f64,
    pub landing_elev_m: f64,
    pub j2: f64,
    pub omega_vec_mcmf: [f64; 3],
    pub landing_lat_deg: f64,
    pub has_atmosphere: bool,
    pub r_spec: f64,
    pub gamma: f64,
    pub k_sutton_graves: f64,
    pub sutherland_mu0: f64,
    pub sutherland_t0: f64,
    pub sutherland_s: f64,
    pub ionization_energy_ev: f64,
    pub shock_rad_coeff: f64,
    pub shock_rad_vel_threshold_m_s: Option<f64>,
    pub post_shock_dissoc_temp_k: f64,
    pub post_shock_dissoc_amp_k: f64,
    pub post_shock_dissoc_scale_k: f64,
    pub post_shock_dissoc_slope: f64,
    pub plasma_rgb: [f32; 3],
    pub atmosphere_profile: AtmosphereProfileBlueprint,
    #[serde(default)]
    pub wind_profile: Option<WindProfileBlueprint>,
    pub terrain_materials: Vec<BekkerWongBlueprint>,
}

impl PlanetBlueprint {
    pub fn from_json(json: &str) -> Result<Self, BlueprintError> {
        let bp: Self =
            serde_json::from_str(json).map_err(|e| BlueprintError::JsonParse(e.to_string()))?;
        bp.validate_core()?;
        Ok(bp)
    }

    pub fn validate_core(&self) -> Result<(), BlueprintError> {
        if self.schema_version != PLANET_BLUEPRINT_SCHEMA_VERSION {
            return Err(BlueprintError::UnsupportedSchemaVersion(
                self.schema_version,
            ));
        }
        if !self.mu.is_finite() || self.mu <= 0.0 {
            return Err(BlueprintError::InvalidPlanetConfig(
                "mu debe ser finito y positivo".to_string(),
            ));
        }
        if !self.r_eq.is_finite() || self.r_eq <= 0.0 || !self.r_mean.is_finite() || self.r_mean <= 0.0
        {
            return Err(BlueprintError::InvalidPlanetConfig(
                "r_eq y r_mean deben ser finitos y positivos".to_string(),
            ));
        }
        if self.terrain_materials.is_empty() || self.terrain_materials.len() > TERRAIN_MATERIAL_COUNT
        {
            return Err(BlueprintError::InvalidPlanetConfig(format!(
                "terrain_materials debe tener 1..={TERRAIN_MATERIAL_COUNT} entradas"
            )));
        }
        if self.has_atmosphere {
            if !self.gamma.is_finite() || self.gamma <= 1.0 {
                return Err(BlueprintError::InvalidPlanetConfig(
                    "gamma debe ser > 1.0 cuando has_atmosphere es true".to_string(),
                ));
            }
            if !self.r_spec.is_finite() || self.r_spec <= 0.0 {
                return Err(BlueprintError::InvalidPlanetConfig(
                    "r_spec debe ser > 0.0 cuando has_atmosphere es true".to_string(),
                ));
            }
            match &self.atmosphere_profile {
                AtmosphereProfileBlueprint::Tabulated { dh_m, knots, .. } => {
                    if !dh_m.is_finite() || *dh_m <= 0.0 || knots.len() < 2 {
                        return Err(BlueprintError::InvalidPlanetConfig(
                            "perfil atmosférico tabulado requiere dh_m > 0 y >= 2 nodos".to_string(),
                        ));
                    }
                    for w in knots.windows(2) {
                        if w[1].alt_m <= w[0].alt_m {
                            return Err(BlueprintError::InvalidPlanetConfig(
                                "los nodos de altitud atmosférica deben ser estrictamente crecientes"
                                    .to_string(),
                            ));
                        }
                    }
                }
                AtmosphereProfileBlueprint::Vacuum { .. } => {
                    return Err(BlueprintError::InvalidPlanetConfig(
                        "has_atmosphere=true incompatible con perfil vacuum".to_string(),
                    ));
                }
            }
        }
        Ok(())
    }

    pub fn to_planet_config(&self) -> Result<PlanetConfig, BlueprintError> {
        self.validate_core()?;
        let default_mat = self.terrain_materials[0].to_params();
        let mut mats = [default_mat; TERRAIN_MATERIAL_COUNT];
        for (i, m) in self.terrain_materials.iter().enumerate() {
            mats[i] = m.to_params();
        }

        if !self.has_atmosphere {
            let surf_t = match self.atmosphere_profile {
                AtmosphereProfileBlueprint::Vacuum { surface_temp_k } => surface_temp_k,
                AtmosphereProfileBlueprint::Tabulated { ref knots, .. } => {
                    knots.first().map_or(250.0, |k| k.temp_k)
                }
            };
            return Ok(PlanetConfig::vacuum(
                self.mu,
                self.r_eq,
                self.r_mean,
                self.landing_elev_m,
                self.j2,
                self.omega_vec_mcmf[2],
                self.landing_lat_deg,
                surf_t,
                mats,
            ));
        }

        let (h_min, dh, knots, upper_h) = match &self.atmosphere_profile {
            AtmosphereProfileBlueprint::Tabulated {
                h_min_m,
                dh_m,
                knots,
                upper_scale_height_m,
            } => (*h_min_m, *dh_m, knots.as_slice(), upper_scale_height_m.max(100.0)),
            AtmosphereProfileBlueprint::Vacuum { .. } => {
                return Err(BlueprintError::InvalidPlanetConfig(
                    "perfil vacuum con has_atmosphere=true".to_string(),
                ));
            }
        };

        let mut lut_temp = [0.0; ATMO_LUT_LEN];
        let mut lut_pressure = [0.0; ATMO_LUT_LEN];
        let mut lut_rho = [0.0; ATMO_LUT_LEN];
        for i in 0..ATMO_LUT_LEN {
            let h = h_min + (i as f64) * dh;
            let (t, p, rho) = sample_tabulated_atmo(h, knots, upper_h, self.r_spec);
            lut_temp[i] = t;
            lut_pressure[i] = p;
            lut_rho[i] = rho;
        }

        let wind_profile = match &self.wind_profile {
            Some(wp) if !wp.east_m_s.is_empty() && wp.east_m_s.len() == wp.north_m_s.len() => {
                WindProfile::from_table(
                    wp.table_min_alt_m,
                    wp.table_step_m.max(1.0),
                    self.landing_elev_m,
                    &wp.east_m_s,
                    &wp.north_m_s,
                    wp.upper_decay_scale_m.max(100.0),
                    wp.roughness_z0_m.max(1e-4),
                )
            }
            _ => WindProfile::calm(self.landing_elev_m),
        };

        Ok(PlanetConfig::from_raw(PlanetRawParams {
            mu: self.mu,
            r_eq: self.r_eq,
            r_mean: self.r_mean,
            landing_elev_m: self.landing_elev_m,
            j2: self.j2,
            omega_vec_mcmf: self.omega_vec_mcmf,
            landing_lat_deg: self.landing_lat_deg,
            has_atmosphere: true,
            r_spec: self.r_spec,
            gamma: self.gamma,
            k_sutton_graves: self.k_sutton_graves,
            sutherland_mu0: self.sutherland_mu0,
            sutherland_t0: self.sutherland_t0,
            sutherland_s: self.sutherland_s,
            h_min,
            dh,
            lut_temp,
            lut_pressure,
            lut_rho,
            ionization_energy_ev: self.ionization_energy_ev,
            shock_rad_coeff: self.shock_rad_coeff,
            shock_rad_vel_threshold_m_s: self.shock_rad_vel_threshold_m_s.unwrap_or(f64::INFINITY),
            post_shock_dissoc_temp_k: self.post_shock_dissoc_temp_k,
            post_shock_dissoc_amp_k: self.post_shock_dissoc_amp_k,
            post_shock_dissoc_scale_k: self.post_shock_dissoc_scale_k,
            post_shock_dissoc_slope: self.post_shock_dissoc_slope,
            plasma_rgb: self.plasma_rgb,
            wind_profile,
            terrain_materials: mats,
        }))
    }
}

fn sample_tabulated_atmo(
    h: f64,
    knots: &[AtmoKnotBlueprint],
    upper_scale_height_m: f64,
    r_spec: f64,
) -> (f64, f64, f64) {
    let first = knots[0];
    if h <= first.alt_m {
        let dh = h - first.alt_m;
        let t = first.temp_k.max(1.0);
        let p = (first.pressure_pa * (-dh / upper_scale_height_m.max(100.0)).exp()).max(0.0);
        let rho = (p / (r_spec.max(1.0) * t)).max(0.0);
        return (t, p, rho);
    }
    for w in knots.windows(2) {
        if h <= w[1].alt_m {
            let span = (w[1].alt_m - w[0].alt_m).max(1e-6);
            let frac = ((h - w[0].alt_m) / span).clamp(0.0, 1.0);
            let t = (w[0].temp_k + (w[1].temp_k - w[0].temp_k) * frac).max(1.0);
            //Interpolación log-lineal de presión y densidad para continuidad hidrostática exacta
            let p = if w[0].pressure_pa > 0.0 && w[1].pressure_pa > 0.0 {
                (w[0].pressure_pa.ln() * (1.0 - frac) + w[1].pressure_pa.ln() * frac).exp()
            } else {
                (w[0].pressure_pa + (w[1].pressure_pa - w[0].pressure_pa) * frac).max(0.0)
            };
            let rho = if w[0].density_kg_m3 > 0.0 && w[1].density_kg_m3 > 0.0 {
                (w[0].density_kg_m3.ln() * (1.0 - frac) + w[1].density_kg_m3.ln() * frac).exp()
            } else {
                (p / (r_spec.max(1.0) * t)).max(0.0)
            };
            return (t, p, rho);
        }
    }
    let last = knots[knots.len() - 1];
    let dh = h - last.alt_m;
    let t = last.temp_k.max(1.0);
    let decay = (-dh / upper_scale_height_m.max(100.0)).exp();
    let p = (last.pressure_pa * decay).max(0.0);
    let rho = (last.density_kg_m3 * decay).max(0.0);
    (t, p, rho)
}

//Estado inicial de misión en marco tangente LOCAL
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MissionInitialStateEi {
    pub pos_local_m: [f64; 3],
    pub vel_local_m_s: [f64; 3],
    #[serde(default = "default_identity_quat")]
    pub orientation_xyzw: [f64; 4],
    #[serde(default)]
    pub angvel_body_rad_s: [f64; 3],
    #[serde(default = "default_spawn_mode")]
    pub spawn_mode: String,
}

//Manifiesto de misión JSON (schema_version: 1) que enlaza los 4 cartuchos ortogonales
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MissionManifest {
    pub schema_version: u32,
    pub id: String,
    pub display_name: String,
    pub planet_id: String,
    pub vehicle_id: String,
    pub fsw_id: String,
    pub fsw_rom_id: String,
    pub initial_state_ei: MissionInitialStateEi,
    pub random_seed: u64,
    #[serde(default = "default_terrain_extent")]
    pub terrain_extent_m: f64,
}

impl MissionManifest {
    pub fn from_json(json: &str) -> Result<Self, BlueprintError> {
        let m: Self =
            serde_json::from_str(json).map_err(|e| BlueprintError::JsonParse(e.to_string()))?;
        m.validate_core()?;
        Ok(m)
    }

    pub fn validate_core(&self) -> Result<(), BlueprintError> {
        if self.schema_version != MISSION_MANIFEST_SCHEMA_VERSION {
            return Err(BlueprintError::UnsupportedSchemaVersion(
                self.schema_version,
            ));
        }
        if self.planet_id.is_empty() || self.vehicle_id.is_empty() || self.fsw_id.is_empty() {
            return Err(BlueprintError::InvalidMissionManifest(
                "planet_id, vehicle_id y fsw_id son obligatorios".to_string(),
            ));
        }
        for &v in self
            .initial_state_ei
            .pos_local_m
            .iter()
            .chain(self.initial_state_ei.vel_local_m_s.iter())
            .chain(self.initial_state_ei.orientation_xyzw.iter())
            .chain(self.initial_state_ei.angvel_body_rad_s.iter())
        {
            if !v.is_finite() {
                return Err(BlueprintError::InvalidMissionManifest(
                    "initial_state_ei contiene valores no finitos".to_string(),
                ));
            }
        }
        let q = self.initial_state_ei.orientation_xyzw;
        let q_norm_sq = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
        if q_norm_sq < 1e-6 {
            return Err(BlueprintError::InvalidMissionManifest(
                "orientation_xyzw tiene norma nula".to_string(),
            ));
        }
        Ok(())
    }
}

#[inline]
const fn default_upper_scale_height() -> f64 {
    10_000.0
}

#[inline]
const fn default_wind_step() -> f64 {
    500.0
}

#[inline]
const fn default_wind_decay() -> f64 {
    5_000.0
}

#[inline]
const fn default_roughness_z0() -> f64 {
    0.01
}

#[inline]
const fn default_identity_quat() -> [f64; 4] {
    [0.0, 0.0, 0.0, 1.0]
}

#[inline]
fn default_spawn_mode() -> String {
    "powered_direct".to_string()
}

#[inline]
const fn default_terrain_extent() -> f64 {
    2_000.0
}

#[inline]
fn pose_from_pos_euler(pos: [f64; 3], euler_xyz: [f64; 3]) -> Pose {
    let uq = UnitQuaternion::from_euler_angles(euler_xyz[0], euler_xyz[1], euler_xyz[2]);
    let q = uq.quaternion();
    Pose::from_parts(
        Vector::new(pos[0], pos[1], pos[2]),
        Rotation::from_xyzw(q.i, q.j, q.k, q.w).normalize(),
    )
}

#[inline]
const fn default_unit_scale() -> [f64; 3] {
    [1.0, 1.0, 1.0]
}

#[inline]
const fn default_true() -> bool {
    true
}

#[inline]
const fn default_sphere_segments() -> u32 {
    24
}

#[inline]
const fn default_sphere_height_segments() -> u32 {
    16
}

#[inline]
const fn default_radial_segments() -> u32 {
    24
}

#[inline]
const fn default_capsule_cap_segments() -> u32 {
    8
}

#[inline]
const fn default_torus_radial() -> u32 {
    12
}

#[inline]
const fn default_roughness() -> f64 {
    0.55
}

#[inline]
const fn default_metalness() -> f64 {
    0.25
}

#[inline]
const fn default_friction() -> f64 {
    0.65
}

#[inline]
const fn default_restitution() -> f64 {
    0.08
}

#[inline]
const fn default_initial_wall_temp() -> f64 {
    DEFAULT_INITIAL_WALL_TEMP_K
}

#[inline]
const fn default_thermal_node_mass() -> f64 {
    120.0
}

#[inline]
const fn default_rf_freq_hz() -> f64 {
    400.0e6
}

#[inline]
const fn default_exposure_mask() -> u8 {
    0xFF
}

#[inline]
const fn default_tether_pyro_mask() -> u32 {
    SUSPENDED_TETHER_PYRO_MASK
}

#[inline]
const fn default_tether_len_m() -> f64 {
    1.0
}

#[inline]
const fn default_tether_stiffness() -> f64 {
    50_000.0
}

#[inline]
const fn default_tether_damping() -> f64 {
    1_000.0
}

#[inline]
const fn default_tether_max_tension() -> f64 {
    260_000.0
}

#[inline]
const fn default_tether_sub_segments() -> u8 {
    DEFAULT_TETHER_SUB_SEGMENTS
}

#[inline]
const fn default_tether_radius_m() -> f64 {
    DEFAULT_TETHER_RADIUS_M
}

#[inline]
const fn default_tether_contact_stiffness() -> f64 {
    DEFAULT_TETHER_CONTACT_STIFFNESS_N_M
}

#[inline]
const fn default_tether_contact_damping() -> f64 {
    DEFAULT_TETHER_CONTACT_DAMPING_N_S_M
}

#[inline]
const fn default_tether_friction() -> f64 {
    DEFAULT_TETHER_FRICTION_COEFF
}

#[inline]
fn default_collision_group_name() -> String {
    "stage_0".to_string()
}

#[inline]
const fn default_guard_min_s() -> f64 {
    DEFAULT_GUARD_MIN_S
}

#[inline]
const fn default_guard_max_s() -> f64 {
    DEFAULT_GUARD_MAX_S
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::collisions::validate_vehicle_collider;

    fn sample_procedural_blueprint() -> VehicleBlueprint {
        VehicleBlueprint {
            schema_version: VEHICLE_BLUEPRINT_SCHEMA_VERSION,
            id: "generic_probe".to_string(),
            display_name: "Generic Entry Probe".to_string(),
            thermal_materials: vec![ThermalMaterialBlueprint {
                id: "ablator_a".to_string(),
                c_th: 1_200.0,
                emissivity: 0.85,
                t_pyro: Some(1_350.0),
                q_star: 1.5e7,
                t_fail: Some(2_800.0),
                density: 300.0,
                thickness: 0.03,
                ablation_rate_coeff_kg_m2_s_k2: 3.5e-8,
            }],
            stages: vec![VehicleStageBlueprint {
                id: "core_stage".to_string(),
                body_slot: 0,
                stage_id: Some(0),
                collision_group: "stage_0".to_string(),
                collision: Some(StageCollisionBlueprint {
                    memberships: GROUP_STAGE_0.bits(),
                    filter: 63,
                    ccd_enabled: true,
                    restitution: Some(0.1),
                    friction: Some(0.6),
                }),
                geometry: GeometrySource::Procedural(ProceduralShape {
                    root_offset_m: [0.0, 0.0, 0.0],
                    root_rotation_rad: [0.0, 0.0, 0.0],
                    primitives: vec![ProceduralPrimitive {
                        id: "hull".to_string(),
                        shape: VisualPrimitiveShape::Cylinder {
                            radius_top_m: 0.6,
                            radius_bottom_m: 1.4,
                            height_m: 1.8,
                            radial_segments: 24,
                            open_ended: false,
                        },
                        position_m: [0.0, 0.0, 0.0],
                        rotation_rad: [0.0, 0.0, 0.0],
                        scale: [1.0, 1.0, 1.0],
                        material: VisualMaterialSpec {
                            key: "shell_white".to_string(),
                            color_hex: 0xEAEAEA,
                            roughness: 0.5,
                            metalness: 0.1,
                            double_sided: false,
                        },
                        cast_shadow: true,
                        receive_shadow: true,
                    }],
                }),
                collider: CompoundColliderBlueprint {
                    primitives: vec![
                        ColliderPrimitiveBlueprint {
                            shape: ColliderPrimitiveShape::Ball { radius_m: 1.2 },
                            position_m: [0.0, 0.0, 0.0],
                            rotation_rad: [0.0, 0.0, 0.0],
                        },
                        ColliderPrimitiveBlueprint {
                            shape: ColliderPrimitiveShape::Cylinder {
                                half_height_m: 0.5,
                                radius_m: 0.9,
                            },
                            position_m: [-0.8, 0.0, 0.0],
                            rotation_rad: [0.0, 0.0, 0.5 * PI],
                        },
                    ],
                    friction: 0.6,
                    restitution: 0.1,
                },
                aero: Some(AeroStageBlueprint {
                    aero_shape: AeroShape::SphereCone {
                        half_angle_rad: 65.0_f64.to_radians(),
                        r_base: 1.5,
                        r_nose: 0.6,
                        total_length_m: Some(2.0),
                        aft_cap_radius_m: Some(0.35),
                    },
                    r_nose_m: 0.6,
                    thermal_material_index: 0,
                    cmq_curve: None,
                    initial_wall_temp_k: 220.0,
                    ablation_slot: 0,
                    entry_mass_kg: 1_200.0,
                    thermal_node_mass_kg: 90.0,
                    rf_freq_hz: 400.0e6,
                    active_exposure: 0xFF,
                    trimmed_cg_body: Some([-0.5, 0.0, -0.05]),
                    centered_cg_body: Some([-0.5, 0.0, 0.0]),
                    entry_total_inertia: Some([900.0, 850.0, 850.0]),
                    jettison_submass_inertia: None,
                    control_surfaces: Vec::new(),
                }),
                submasses: vec![SubMassBlueprint {
                    slot: 0,
                    id: "structure".to_string(),
                    mass_kg: 1_200.0,
                    cg_body: [-0.5, 0.0, 0.0],
                    inertia: SubMassInertiaBlueprint::Diagonal {
                        ixx: 900.0,
                        iyy: 850.0,
                        izz: 850.0,
                    },
                    active: true,
                }],
                ballast_groups: Vec::new(),
                torque_rcs: None,
                parachute: None,
                aero_jettison: None,
                powered_stage: None,
                suspended_vehicle: None,
            }],
            separations: vec![SeparationBlueprint {
                pyro_bit: 0,
                parent_stage_id: 0,
                child_stage_id: 1,
                guard_min_s: 0.02,
                guard_max_s: 0.50,
            }],
            tethers: Vec::new(),
        }
    }

    #[test]
    fn blueprint_builds_compound_zero_density_collider_and_aero_mesh() {
        let bp = sample_procedural_blueprint();
        let json = bp.to_json_pretty().expect("serialización válida");
        let parsed = VehicleBlueprint::from_json(&json).expect("deserialización válida");
        assert_eq!(parsed, bp);

        let stage = parsed.primary_stage().expect("etapa primaria");
        let col = stage
            .build_stage_collider()
            .expect("colisionador compuesto válido")
            .build();
        assert_eq!(col.density(), 0.0);
        assert_eq!(col.collision_groups().memberships, GROUP_STAGE_0);
        assert_eq!(col.collision_groups().filter.bits(), 63);
        assert_eq!(validate_vehicle_collider(&col), Ok(()));

        let mesh = stage
            .build_aero_mesh(Vec3Body::zero(), None)
            .expect("generación válida")
            .expect("malla presente");
        assert!(mesh.panel_count() > 0);
    }

    #[test]
    fn glb_asset_geometry_source_is_explicitly_unimplemented() {
        let mut bp = sample_procedural_blueprint();
        bp.stages[0].geometry = GeometrySource::GlbAsset {
            uri: "assets/models/placeholder.glb".to_string(),
            scale: [1.0, 1.0, 1.0],
            origin_offset_m: [0.0, 0.0, 0.0],
        };
        let err = bp.validate_core().unwrap_err();
        assert_eq!(
            err,
            BlueprintError::GlbAssetNotImplemented("assets/models/placeholder.glb".to_string())
        );
    }
}
