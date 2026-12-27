import type { Vec3Tuple, VehicleBlueprintJson } from "./procedural_vehicle";

export const SCHEMA_VERSION = 1 as const;

export interface ValidationIssue {
  readonly path: string;
  readonly message: string;
}

export type ValidationResult<T> =
  | { readonly ok: true; readonly value: T }
  | { readonly ok: false; readonly errors: readonly ValidationIssue[] };

export interface BekkerWongJson {
  readonly static_friction: number;
  readonly dynamic_friction: number;
  readonly restitution: number;
  readonly kc_n_mn1: number;
  readonly kphi_n_mn2: number;
  readonly sinkage_exponent_n: number;
  readonly cohesion_pa: number;
  readonly friction_angle_rad: number;
  readonly shear_modulus_k_m: number;
  readonly is_deformable: boolean;
}

export interface AtmoKnotJson {
  readonly alt_m: number;
  readonly temp_k: number;
  readonly pressure_pa: number;
  readonly density_kg_m3: number;
}

export type AtmosphereProfileJson =
  | {
      readonly kind: "vacuum";
      readonly surface_temp_k: number;
    }
  | {
      readonly kind: "tabulated";
      readonly h_min_m: number;
      readonly dh_m: number;
      readonly upper_scale_height_m?: number;
      readonly knots: readonly AtmoKnotJson[];
    };

export interface WindProfileJson {
  readonly table_min_alt_m?: number;
  readonly table_step_m?: number;
  readonly east_m_s: readonly number[];
  readonly north_m_s: readonly number[];
  readonly upper_decay_scale_m?: number;
  readonly roughness_z0_m?: number;
}

export interface PlanetConfigJson {
  readonly schema_version: 1;
  readonly id: string;
  readonly display_name: string;
  readonly mu: number;
  readonly r_eq: number;
  readonly r_mean: number;
  readonly landing_elev_m: number;
  readonly j2: number;
  readonly omega_vec_mcmf: Vec3Tuple;
  readonly landing_lat_deg: number;
  readonly has_atmosphere: boolean;
  readonly r_spec: number;
  readonly gamma: number;
  readonly k_sutton_graves: number;
  readonly sutherland_mu0: number;
  readonly sutherland_t0: number;
  readonly sutherland_s: number;
  readonly ionization_energy_ev: number;
  readonly shock_rad_coeff: number;
  readonly shock_rad_vel_threshold_m_s: number | null;
  readonly post_shock_dissoc_temp_k: number;
  readonly post_shock_dissoc_amp_k: number;
  readonly post_shock_dissoc_scale_k: number;
  readonly post_shock_dissoc_slope: number;
  readonly plasma_rgb: Vec3Tuple;
  readonly atmosphere_profile: AtmosphereProfileJson;
  readonly wind_profile?: WindProfileJson;
  readonly terrain_materials: readonly BekkerWongJson[];
}

export interface MissionInitialStateEiJson {
  readonly pos_local_m: Vec3Tuple;
  readonly vel_local_m_s: Vec3Tuple;
  readonly orientation_xyzw?: readonly [number, number, number, number];
  readonly angvel_body_rad_s?: Vec3Tuple;
  readonly spawn_mode?: string;
}

export interface MissionManifestJson {
  readonly schema_version: 1;
  readonly id: string;
  readonly display_name: string;
  readonly planet_id: string;
  readonly vehicle_id: string;
  readonly fsw_id: string;
  readonly fsw_rom_id: string;
  readonly initial_state_ei: MissionInitialStateEiJson;
  readonly random_seed: number;
  readonly terrain_extent_m?: number;
}

export interface MissionBundleJson {
  readonly planet: PlanetConfigJson;
  readonly vehicle: VehicleBlueprintJson;
  readonly mission: MissionManifestJson;
}

const VALID_COLLISION_GROUPS = new Set(["stage_0", "stage_1", "stage_2", "payload", "debris"]);
const VALID_VISUAL_TYPES = new Set(["box", "sphere", "cylinder", "capsule", "cone", "lathe", "torus"]);
const VALID_COLLIDER_TYPES = new Set(["ball", "cuboid", "cylinder", "capsule_y", "cone", "convex_hull"]);
const VALID_AERO_SHAPES = new Set(["geodesic_sphere", "sphere_cone", "cylinder", "box"]);
const MAX_TERRAIN_MATERIALS = 8;

type JsonObject = Record<string, unknown>;

function isRecord(value: unknown): value is JsonObject {
  return typeof value === "object" && value !== null && !Array.isArray(value);
}

function isFiniteNumber(value: unknown): value is number {
  return typeof value === "number" && Number.isFinite(value);
}

function isNonEmptyString(value: unknown): value is string {
  return typeof value === "string" && value.trim().length > 0;
}

function pushIssue(errors: ValidationIssue[], path: string, message: string): void {
  errors.push({ path, message });
}

function checkSchemaVersion(obj: JsonObject, errors: ValidationIssue[]): void {
  if (obj.schema_version !== SCHEMA_VERSION) {
    pushIssue(
      errors,
      "schema_version",
      `se esperaba schema_version === ${SCHEMA_VERSION}, recibido ${String(obj.schema_version)}`,
    );
  }
}

function checkFiniteNum(
  obj: JsonObject,
  key: string,
  path: string,
  errors: ValidationIssue[],
  min?: number,
  strictMin?: number,
  max?: number,
): number | null {
  const val = obj[key];
  if (!isFiniteNumber(val)) {
    pushIssue(errors, path, "debe ser un número finito");
    return null;
  }
  if (min !== undefined && val < min) {
    pushIssue(errors, path, `debe ser >= ${min}`);
  }
  if (strictMin !== undefined && val <= strictMin) {
    pushIssue(errors, path, `debe ser > ${strictMin}`);
  }
  if (max !== undefined && val > max) {
    pushIssue(errors, path, `debe ser <= ${max}`);
  }
  return val;
}

function checkTuple(
  value: unknown,
  len: number,
  path: string,
  errors: ValidationIssue[],
): readonly number[] | null {
  if (!Array.isArray(value) || value.length !== len) {
    pushIssue(errors, path, `debe ser un arreglo de longitud ${len}`);
    return null;
  }
  for (let i = 0; i < len; i = (i + 1) | 0) {
    if (!isFiniteNumber(value[i])) {
      pushIssue(errors, `${path}[${i}]`, "debe ser un número finito");
      return null;
    }
  }
  return value as readonly number[];
}

function validateBekkerWong(raw: unknown, path: string, errors: ValidationIssue[]): void {
  if (!isRecord(raw)) {
    pushIssue(errors, path, "debe ser un objeto BekkerWong");
    return;
  }
  checkFiniteNum(raw, "static_friction", `${path}.static_friction`, errors, 0);
  checkFiniteNum(raw, "dynamic_friction", `${path}.dynamic_friction`, errors, 0);
  checkFiniteNum(raw, "restitution", `${path}.restitution`, errors, 0, undefined, 1);
  checkFiniteNum(raw, "kc_n_mn1", `${path}.kc_n_mn1`, errors, 0);
  checkFiniteNum(raw, "kphi_n_mn2", `${path}.kphi_n_mn2`, errors, 0);
  checkFiniteNum(raw, "sinkage_exponent_n", `${path}.sinkage_exponent_n`, errors, undefined, 0);
  checkFiniteNum(raw, "cohesion_pa", `${path}.cohesion_pa`, errors, 0);
  checkFiniteNum(raw, "friction_angle_rad", `${path}.friction_angle_rad`, errors, 0, undefined, Math.PI * 0.5);
  checkFiniteNum(raw, "shear_modulus_k_m", `${path}.shear_modulus_k_m`, errors, undefined, 0);
  if (typeof raw.is_deformable !== "boolean") {
    pushIssue(errors, `${path}.is_deformable`, "debe ser booleano");
  }
}

//Valida estrictamente un cartucho JSON PlanetConfig (schema_version: 1)
export function validatePlanetConfig(raw: unknown): ValidationResult<PlanetConfigJson> {
  const errors: ValidationIssue[] = [];
  if (!isRecord(raw)) {
    return { ok: false, errors: [{ path: "$", message: "PlanetConfig debe ser un objeto JSON" }] };
  }

  checkSchemaVersion(raw, errors);
  if (!isNonEmptyString(raw.id)) {
    pushIssue(errors, "id", "id no vacío obligatorio");
  }
  if (!isNonEmptyString(raw.display_name)) {
    pushIssue(errors, "display_name", "display_name no vacío obligatorio");
  }

  checkFiniteNum(raw, "mu", "mu", errors, undefined, 0);
  checkFiniteNum(raw, "r_eq", "r_eq", errors, undefined, 0);
  checkFiniteNum(raw, "r_mean", "r_mean", errors, undefined, 0);
  checkFiniteNum(raw, "landing_elev_m", "landing_elev_m", errors);
  checkFiniteNum(raw, "j2", "j2", errors);
  checkTuple(raw.omega_vec_mcmf, 3, "omega_vec_mcmf", errors);
  checkFiniteNum(raw, "landing_lat_deg", "landing_lat_deg", errors, -90, undefined, 90);

  if (typeof raw.has_atmosphere !== "boolean") {
    pushIssue(errors, "has_atmosphere", "debe ser booleano");
  }
  const hasAtmo = raw.has_atmosphere === true;
  checkFiniteNum(raw, "r_spec", "r_spec", errors, 0, hasAtmo ? 0 : undefined);
  checkFiniteNum(raw, "gamma", "gamma", errors, undefined, hasAtmo ? 1.0 : 0);
  checkFiniteNum(raw, "k_sutton_graves", "k_sutton_graves", errors, 0);
  checkFiniteNum(raw, "sutherland_mu0", "sutherland_mu0", errors, 0);
  checkFiniteNum(raw, "sutherland_t0", "sutherland_t0", errors, undefined, 0);
  checkFiniteNum(raw, "sutherland_s", "sutherland_s", errors, 0);
  checkFiniteNum(raw, "ionization_energy_ev", "ionization_energy_ev", errors, 0);
  checkFiniteNum(raw, "shock_rad_coeff", "shock_rad_coeff", errors, 0);
  if (raw.shock_rad_vel_threshold_m_s !== null && !isFiniteNumber(raw.shock_rad_vel_threshold_m_s)) {
    pushIssue(errors, "shock_rad_vel_threshold_m_s", "debe ser número finito o null");
  }
  checkFiniteNum(raw, "post_shock_dissoc_temp_k", "post_shock_dissoc_temp_k", errors, 0);
  checkFiniteNum(raw, "post_shock_dissoc_amp_k", "post_shock_dissoc_amp_k", errors, 0);
  checkFiniteNum(raw, "post_shock_dissoc_scale_k", "post_shock_dissoc_scale_k", errors, undefined, 0);
  checkFiniteNum(raw, "post_shock_dissoc_slope", "post_shock_dissoc_slope", errors, 0);
  const rgb = checkTuple(raw.plasma_rgb, 3, "plasma_rgb", errors);
  if (rgb !== null) {
    for (let i = 0; i < 3; i = (i + 1) | 0) {
      const c = rgb[i] ?? -1;
      if (c < 0 || c > 1) {
        pushIssue(errors, `plasma_rgb[${i}]`, "debe estar en [0, 1]");
      }
    }
  }

  //Valida perfil atmosférico coherente con has_atmosphere
  const prof = raw.atmosphere_profile;
  if (!isRecord(prof)) {
    pushIssue(errors, "atmosphere_profile", "debe ser un objeto");
  } else if (prof.kind === "vacuum") {
    if (hasAtmo) {
      pushIssue(errors, "atmosphere_profile.kind", "vacuum es incompatible con has_atmosphere=true");
    }
    checkFiniteNum(prof, "surface_temp_k", "atmosphere_profile.surface_temp_k", errors, undefined, 0);
  } else if (prof.kind === "tabulated") {
    if (!hasAtmo) {
      pushIssue(errors, "atmosphere_profile.kind", "tabulated requiere has_atmosphere=true");
    }
    checkFiniteNum(prof, "h_min_m", "atmosphere_profile.h_min_m", errors);
    checkFiniteNum(prof, "dh_m", "atmosphere_profile.dh_m", errors, undefined, 0);
    if (prof.upper_scale_height_m !== undefined) {
      checkFiniteNum(
        prof,
        "upper_scale_height_m",
        "atmosphere_profile.upper_scale_height_m",
        errors,
        undefined,
        0,
      );
    }
    if (!Array.isArray(prof.knots) || prof.knots.length < 2) {
      pushIssue(errors, "atmosphere_profile.knots", "requiere al menos 2 nodos altitudinales");
    } else {
      let prevAlt = -Infinity;
      for (let i = 0; i < prof.knots.length; i = (i + 1) | 0) {
        const knot = prof.knots[i];
        const kPath = `atmosphere_profile.knots[${i}]`;
        if (!isRecord(knot)) {
          pushIssue(errors, kPath, "debe ser un objeto de nodo atmosférico");
          continue;
        }
        const alt = checkFiniteNum(knot, "alt_m", `${kPath}.alt_m`, errors);
        if (alt !== null && alt <= prevAlt) {
          pushIssue(errors, `${kPath}.alt_m`, "las altitudes deben ser estrictamente crecientes");
        }
        if (alt !== null) {
          prevAlt = alt;
        }
        checkFiniteNum(knot, "temp_k", `${kPath}.temp_k`, errors, undefined, 0);
        checkFiniteNum(knot, "pressure_pa", `${kPath}.pressure_pa`, errors, 0);
        checkFiniteNum(knot, "density_kg_m3", `${kPath}.density_kg_m3`, errors, 0);
      }
    }
  } else {
    pushIssue(errors, "atmosphere_profile.kind", "debe ser 'vacuum' o 'tabulated'");
  }

  //Valida perfil de viento opcional
  if (raw.wind_profile !== undefined) {
    if (!isRecord(raw.wind_profile)) {
      pushIssue(errors, "wind_profile", "debe ser un objeto");
    } else {
      const east = raw.wind_profile.east_m_s;
      const north = raw.wind_profile.north_m_s;
      if (!Array.isArray(east) || !Array.isArray(north) || east.length !== north.length) {
        pushIssue(errors, "wind_profile", "east_m_s y north_m_s deben ser arreglos de igual longitud");
      } else {
        for (let i = 0; i < east.length; i = (i + 1) | 0) {
          if (!isFiniteNumber(east[i])) {
            pushIssue(errors, `wind_profile.east_m_s[${i}]`, "debe ser número finito");
          }
          if (!isFiniteNumber(north[i])) {
            pushIssue(errors, `wind_profile.north_m_s[${i}]`, "debe ser número finito");
          }
        }
      }
    }
  }

  //Valida tabla Bekker-Wong (1..=8 suelos)
  if (
    !Array.isArray(raw.terrain_materials) ||
    raw.terrain_materials.length === 0 ||
    raw.terrain_materials.length > MAX_TERRAIN_MATERIALS
  ) {
    pushIssue(
      errors,
      "terrain_materials",
      `debe contener entre 1 y ${MAX_TERRAIN_MATERIALS} materiales Bekker-Wong`,
    );
  } else {
    for (let i = 0; i < raw.terrain_materials.length; i = (i + 1) | 0) {
      validateBekkerWong(raw.terrain_materials[i], `terrain_materials[${i}]`, errors);
    }
  }

  if (errors.length > 0) {
    return { ok: false, errors };
  }
  return { ok: true, value: raw as unknown as PlanetConfigJson };
}

export function parsePlanetConfigJson(jsonText: string): ValidationResult<PlanetConfigJson> {
  try {
    return validatePlanetConfig(JSON.parse(jsonText));
  } catch (err) {
    return {
      ok: false,
      errors: [{ path: "$", message: `JSON inválido: ${err instanceof Error ? err.message : String(err)}` }],
    };
  }
}

function validateColliderPrimitive(raw: unknown, path: string, errors: ValidationIssue[]): void {
  if (!isRecord(raw)) {
    pushIssue(errors, path, "debe ser un objeto de primitiva de colisión");
    return;
  }
  if (raw.position_m !== undefined) {
    checkTuple(raw.position_m, 3, `${path}.position_m`, errors);
  }
  if (raw.rotation_rad !== undefined) {
    checkTuple(raw.rotation_rad, 3, `${path}.rotation_rad`, errors);
  }
  const shape = raw.shape;
  if (!isRecord(shape) || typeof shape.type !== "string") {
    pushIssue(errors, `${path}.shape`, "debe ser un objeto con campo 'type'");
    return;
  }
  if (shape.type === "trimesh") {
    pushIssue(errors, `${path}.shape.type`, "TriMesh dinámico está estrictamente prohibido");
    return;
  }
  if (!VALID_COLLIDER_TYPES.has(shape.type)) {
    pushIssue(errors, `${path}.shape.type`, `tipo de colisionador no soportado: ${shape.type}`);
    return;
  }
  switch (shape.type) {
    case "ball":
      checkFiniteNum(shape, "radius_m", `${path}.shape.radius_m`, errors, undefined, 0);
      break;
    case "cuboid": {
      const he = checkTuple(shape.half_extents_m, 3, `${path}.shape.half_extents_m`, errors);
      if (he !== null) {
        for (let i = 0; i < 3; i = (i + 1) | 0) {
          if ((he[i] ?? 0) <= 0) {
            pushIssue(errors, `${path}.shape.half_extents_m[${i}]`, "debe ser > 0");
          }
        }
      }
      break;
    }
    case "cylinder":
    case "capsule_y":
    case "cone":
      checkFiniteNum(shape, "half_height_m", `${path}.shape.half_height_m`, errors, undefined, 0);
      checkFiniteNum(shape, "radius_m", `${path}.shape.radius_m`, errors, undefined, 0);
      break;
    case "convex_hull":
      if (!Array.isArray(shape.points_m) || shape.points_m.length < 4) {
        pushIssue(errors, `${path}.shape.points_m`, "convex_hull requiere al menos 4 puntos 3D");
      } else {
        for (let i = 0; i < shape.points_m.length; i = (i + 1) | 0) {
          checkTuple(shape.points_m[i], 3, `${path}.shape.points_m[${i}]`, errors);
        }
      }
      break;
  }
}

function validateVisualPrimitive(raw: unknown, path: string, errors: ValidationIssue[]): void {
  if (!isRecord(raw)) {
    pushIssue(errors, path, "debe ser un objeto de primitiva visual");
    return;
  }
  if (!isNonEmptyString(raw.id)) {
    pushIssue(errors, `${path}.id`, "id no vacío obligatorio");
  }
  const shape = raw.shape;
  if (!isRecord(shape) || typeof shape.type !== "string" || !VALID_VISUAL_TYPES.has(shape.type)) {
    pushIssue(errors, `${path}.shape.type`, "tipo de primitiva visual inválido");
  }
  if (!isRecord(raw.material)) {
    pushIssue(errors, `${path}.material`, "material visual obligatorio");
  } else {
    if (!isNonEmptyString(raw.material.key)) {
      pushIssue(errors, `${path}.material.key`, "clave de material obligatoria");
    }
    checkFiniteNum(raw.material, "color_hex", `${path}.material.color_hex`, errors, 0, undefined, 0xffffff);
  }
}

//Valida estrictamente un cartucho JSON VehicleBlueprint (schema_version: 1)
export function validateVehicleBlueprint(
  raw: unknown,
  rejectGlbAsset = true,
): ValidationResult<VehicleBlueprintJson> {
  const errors: ValidationIssue[] = [];
  if (!isRecord(raw)) {
    return { ok: false, errors: [{ path: "$", message: "VehicleBlueprint debe ser un objeto JSON" }] };
  }

  checkSchemaVersion(raw, errors);
  if (!isNonEmptyString(raw.id)) {
    pushIssue(errors, "id", "id no vacío obligatorio");
  }
  if (!isNonEmptyString(raw.display_name)) {
    pushIssue(errors, "display_name", "display_name no vacío obligatorio");
  }

  const matCount = Array.isArray(raw.thermal_materials) ? raw.thermal_materials.length : -1;
  if (matCount <= 0) {
    pushIssue(errors, "thermal_materials", "debe incluir al menos 1 material térmico");
  } else {
    const mats = raw.thermal_materials as unknown[];
    for (let i = 0; i < mats.length; i = (i + 1) | 0) {
      const m = mats[i];
      const mPath = `thermal_materials[${i}]`;
      if (!isRecord(m)) {
        pushIssue(errors, mPath, "debe ser un objeto de material térmico");
        continue;
      }
      if (!isNonEmptyString(m.id)) {
        pushIssue(errors, `${mPath}.id`, "id obligatorio");
      }
      checkFiniteNum(m, "c_th", `${mPath}.c_th`, errors, undefined, 0);
      checkFiniteNum(m, "emissivity", `${mPath}.emissivity`, errors, 0, undefined, 1);
      checkFiniteNum(m, "q_star", `${mPath}.q_star`, errors, 0);
      checkFiniteNum(m, "density", `${mPath}.density`, errors, undefined, 0);
      checkFiniteNum(m, "thickness", `${mPath}.thickness`, errors, undefined, 0);
    }
  }

  if (!Array.isArray(raw.stages) || raw.stages.length === 0) {
    pushIssue(errors, "stages", "debe contener al menos 1 etapa");
  } else {
    const stageIds = new Set<string>();
    for (let i = 0; i < raw.stages.length; i = (i + 1) | 0) {
      const st = raw.stages[i];
      const sPath = `stages[${i}]`;
      if (!isRecord(st)) {
        pushIssue(errors, sPath, "debe ser un objeto de etapa");
        continue;
      }
      if (!isNonEmptyString(st.id)) {
        pushIssue(errors, `${sPath}.id`, "id de etapa obligatorio");
      } else if (stageIds.has(st.id)) {
        pushIssue(errors, `${sPath}.id`, `id de etapa duplicado: ${st.id}`);
      } else {
        stageIds.add(st.id);
      }

      const slot = checkFiniteNum(st, "body_slot", `${sPath}.body_slot`, errors, 0, undefined, 15);
      if (slot !== null && !Number.isInteger(slot)) {
        pushIssue(errors, `${sPath}.body_slot`, "debe ser entero en [0, 15]");
      }
      if (typeof st.collision_group !== "string" || !VALID_COLLISION_GROUPS.has(st.collision_group)) {
        pushIssue(errors, `${sPath}.collision_group`, "grupo de colisión inválido");
      }

      //Valida GeometrySource (Procedural activo, GlbAsset reservado)
      const geom = st.geometry;
      if (!isRecord(geom)) {
        pushIssue(errors, `${sPath}.geometry`, "geometry obligatorio");
      } else if (geom.kind === "procedural") {
        if (!Array.isArray(geom.primitives) || geom.primitives.length === 0) {
          pushIssue(errors, `${sPath}.geometry.primitives`, "debe incluir al menos 1 primitiva procedural");
        } else {
          for (let p = 0; p < geom.primitives.length; p = (p + 1) | 0) {
            validateVisualPrimitive(geom.primitives[p], `${sPath}.geometry.primitives[${p}]`, errors);
          }
        }
      } else if (geom.kind === "glb_asset") {
        if (rejectGlbAsset) {
          pushIssue(
            errors,
            `${sPath}.geometry.kind`,
            "GeometrySource::glb_asset está reservado para una fase futura y no soportado en schema_version 1",
          );
        } else if (!isNonEmptyString(geom.uri)) {
          pushIssue(errors, `${sPath}.geometry.uri`, "uri obligatoria");
        }
      } else {
        pushIssue(errors, `${sPath}.geometry.kind`, "debe ser 'procedural' o 'glb_asset'");
      }

      //Valida colisionador compuesto Rapier
      const col = st.collider;
      if (!isRecord(col)) {
        pushIssue(errors, `${sPath}.collider`, "collider obligatorio");
      } else {
        if (!Array.isArray(col.primitives) || col.primitives.length === 0) {
          pushIssue(errors, `${sPath}.collider.primitives`, "requiere al menos 1 primitiva convexa");
        } else {
          for (let c = 0; c < col.primitives.length; c = (c + 1) | 0) {
            validateColliderPrimitive(col.primitives[c], `${sPath}.collider.primitives[${c}]`, errors);
          }
        }
        if (col.friction !== undefined) {
          checkFiniteNum(col, "friction", `${sPath}.collider.friction`, errors, 0);
        }
        if (col.restitution !== undefined) {
          checkFiniteNum(col, "restitution", `${sPath}.collider.restitution`, errors, 0, undefined, 1);
        }
      }

      //Valida sección aero opcional
      if (st.aero !== undefined && st.aero !== null) {
        if (!isRecord(st.aero)) {
          pushIssue(errors, `${sPath}.aero`, "debe ser un objeto");
        } else {
          const shape = st.aero.aero_shape;
          if (!isRecord(shape) || typeof shape.shape !== "string" || !VALID_AERO_SHAPES.has(shape.shape)) {
            pushIssue(errors, `${sPath}.aero.aero_shape.shape`, "forma aerodinámica analítica inválida");
          }
          checkFiniteNum(st.aero, "r_nose_m", `${sPath}.aero.r_nose_m`, errors, undefined, 0);
          const matIdx = checkFiniteNum(
            st.aero,
            "thermal_material_index",
            `${sPath}.aero.thermal_material_index`,
            errors,
            0,
          );
          if (matIdx !== null && (!Number.isInteger(matIdx) || (matCount > 0 && matIdx >= matCount))) {
            pushIssue(errors, `${sPath}.aero.thermal_material_index`, "índice de material fuera de rango");
          }
        }
      }

      //Valida etapa propulsada opcional
      if (st.powered_stage !== undefined && st.powered_stage !== null) {
        if (!isRecord(st.powered_stage)) {
          pushIssue(errors, `${sPath}.powered_stage`, "debe ser un objeto");
        } else {
          checkFiniteNum(st.powered_stage, "dry_mass_kg", `${sPath}.powered_stage.dry_mass_kg`, errors, undefined, 0);
          checkFiniteNum(
            st.powered_stage,
            "initial_propellant_kg",
            `${sPath}.powered_stage.initial_propellant_kg`,
            errors,
            0,
          );
          if (!Array.isArray(st.powered_stage.main_engines) || st.powered_stage.main_engines.length === 0) {
            pushIssue(errors, `${sPath}.powered_stage.main_engines`, "requiere al menos 1 motor principal");
          }
          if (
            !Array.isArray(st.powered_stage.tanks) ||
            st.powered_stage.tanks.length === 0 ||
            st.powered_stage.tanks.length > 3
          ) {
            pushIssue(errors, `${sPath}.powered_stage.tanks`, "requiere entre 1 y 3 tanques");
          }
        }
      }
    }
  }

  if (errors.length > 0) {
    return { ok: false, errors };
  }
  return { ok: true, value: raw as unknown as VehicleBlueprintJson };
}

export function parseVehicleBlueprintJson(
  jsonText: string,
  rejectGlbAsset = true,
): ValidationResult<VehicleBlueprintJson> {
  try {
    return validateVehicleBlueprint(JSON.parse(jsonText), rejectGlbAsset);
  } catch (err) {
    return {
      ok: false,
      errors: [{ path: "$", message: `JSON inválido: ${err instanceof Error ? err.message : String(err)}` }],
    };
  }
}

//Valida estrictamente un cartucho JSON MissionManifest (schema_version: 1)
export function validateMissionManifest(raw: unknown): ValidationResult<MissionManifestJson> {
  const errors: ValidationIssue[] = [];
  if (!isRecord(raw)) {
    return { ok: false, errors: [{ path: "$", message: "MissionManifest debe ser un objeto JSON" }] };
  }

  checkSchemaVersion(raw, errors);
  if (!isNonEmptyString(raw.id)) {
    pushIssue(errors, "id", "id no vacío obligatorio");
  }
  if (!isNonEmptyString(raw.display_name)) {
    pushIssue(errors, "display_name", "display_name no vacío obligatorio");
  }
  if (!isNonEmptyString(raw.planet_id)) {
    pushIssue(errors, "planet_id", "planet_id obligatorio");
  }
  if (!isNonEmptyString(raw.vehicle_id)) {
    pushIssue(errors, "vehicle_id", "vehicle_id obligatorio");
  }
  if (!isNonEmptyString(raw.fsw_id)) {
    pushIssue(errors, "fsw_id", "fsw_id obligatorio");
  }
  if (!isNonEmptyString(raw.fsw_rom_id)) {
    pushIssue(errors, "fsw_rom_id", "fsw_rom_id obligatorio");
  }

  const seed = checkFiniteNum(raw, "random_seed", "random_seed", errors, 0);
  if (seed !== null && !Number.isInteger(seed)) {
    pushIssue(errors, "random_seed", "debe ser un entero no negativo");
  }
  if (raw.terrain_extent_m !== undefined) {
    checkFiniteNum(raw, "terrain_extent_m", "terrain_extent_m", errors, undefined, 0);
  }

  const init = raw.initial_state_ei;
  if (!isRecord(init)) {
    pushIssue(errors, "initial_state_ei", "objeto initial_state_ei obligatorio");
  } else {
    checkTuple(init.pos_local_m, 3, "initial_state_ei.pos_local_m", errors);
    checkTuple(init.vel_local_m_s, 3, "initial_state_ei.vel_local_m_s", errors);
    if (init.orientation_xyzw !== undefined) {
      const q = checkTuple(init.orientation_xyzw, 4, "initial_state_ei.orientation_xyzw", errors);
      if (q !== null) {
        const normSq =
          (q[0] ?? 0) * (q[0] ?? 0) +
          (q[1] ?? 0) * (q[1] ?? 0) +
          (q[2] ?? 0) * (q[2] ?? 0) +
          (q[3] ?? 0) * (q[3] ?? 0);
        if (normSq < 1e-6) {
          pushIssue(errors, "initial_state_ei.orientation_xyzw", "cuaternión con norma nula");
        }
      }
    }
    if (init.angvel_body_rad_s !== undefined) {
      checkTuple(init.angvel_body_rad_s, 3, "initial_state_ei.angvel_body_rad_s", errors);
    }
  }

  if (errors.length > 0) {
    return { ok: false, errors };
  }
  return { ok: true, value: raw as unknown as MissionManifestJson };
}

export function parseMissionManifestJson(jsonText: string): ValidationResult<MissionManifestJson> {
  try {
    return validateMissionManifest(JSON.parse(jsonText));
  } catch (err) {
    return {
      ok: false,
      errors: [{ path: "$", message: `JSON inválido: ${err instanceof Error ? err.message : String(err)}` }],
    };
  }
}

//Valida un paquete completo (Planeta + Vehículo + Manifiesto) y comprueba la integridad de sus enlaces
export function validateMissionBundle(
  planetRaw: unknown,
  vehicleRaw: unknown,
  missionRaw: unknown,
): ValidationResult<MissionBundleJson> {
  const pRes = validatePlanetConfig(planetRaw);
  const vRes = validateVehicleBlueprint(vehicleRaw);
  const mRes = validateMissionManifest(missionRaw);

  const errors: ValidationIssue[] = [];
  if (!pRes.ok) {
    for (let i = 0; i < pRes.errors.length; i = (i + 1) | 0) {
      const e = pRes.errors[i];
      if (e !== undefined) {
        errors.push({ path: `planet.${e.path}`, message: e.message });
      }
    }
  }
  if (!vRes.ok) {
    for (let i = 0; i < vRes.errors.length; i = (i + 1) | 0) {
      const e = vRes.errors[i];
      if (e !== undefined) {
        errors.push({ path: `vehicle.${e.path}`, message: e.message });
      }
    }
  }
  if (!mRes.ok) {
    for (let i = 0; i < mRes.errors.length; i = (i + 1) | 0) {
      const e = mRes.errors[i];
      if (e !== undefined) {
        errors.push({ path: `mission.${e.path}`, message: e.message });
      }
    }
  }

  if (pRes.ok && vRes.ok && mRes.ok) {
    if (mRes.value.planet_id !== pRes.value.id) {
      errors.push({
        path: "mission.planet_id",
        message: `planet_id '${mRes.value.planet_id}' no coincide con planet.id '${pRes.value.id}'`,
      });
    }
    if (mRes.value.vehicle_id !== vRes.value.id) {
      errors.push({
        path: "mission.vehicle_id",
        message: `vehicle_id '${mRes.value.vehicle_id}' no coincide con vehicle.id '${vRes.value.id}'`,
      });
    }
  }

  if (errors.length > 0 || !pRes.ok || !vRes.ok || !mRes.ok) {
    return { ok: false, errors };
  }
  return {
    ok: true,
    value: {
      planet: pRes.value,
      vehicle: vRes.value,
      mission: mRes.value,
    },
  };
}
