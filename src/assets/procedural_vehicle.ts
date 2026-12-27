import * as THREE from "three";
import type { WasmAeroBridge } from "../wasm_bridge";

export const VEHICLE_BLUEPRINT_SCHEMA_VERSION = 1;

export type Vec3Tuple = readonly [number, number, number];
export type Vec2Tuple = readonly [number, number];

export interface VisualMaterialSpecJson {
  readonly key: string;
  readonly color_hex: number;
  readonly roughness?: number;
  readonly metalness?: number;
  readonly double_sided?: boolean;
}

export type VisualPrimitiveShapeJson =
  | {
      readonly type: "box";
      readonly size_m: Vec3Tuple;
    }
  | {
      readonly type: "sphere";
      readonly radius_m: number;
      readonly width_segments?: number;
      readonly height_segments?: number;
    }
  | {
      readonly type: "cylinder";
      readonly radius_top_m: number;
      readonly radius_bottom_m: number;
      readonly height_m: number;
      readonly radial_segments?: number;
      readonly open_ended?: boolean;
    }
  | {
      readonly type: "capsule";
      readonly radius_m: number;
      readonly length_m: number;
      readonly cap_segments?: number;
      readonly radial_segments?: number;
    }
  | {
      readonly type: "cone";
      readonly radius_m: number;
      readonly height_m: number;
      readonly radial_segments?: number;
    }
  | {
      readonly type: "lathe";
      readonly profile_points: readonly Vec2Tuple[];
      readonly radial_segments?: number;
    }
  | {
      readonly type: "torus";
      readonly radius_m: number;
      readonly tube_m: number;
      readonly radial_segments?: number;
      readonly tubular_segments?: number;
    };

export interface ProceduralPrimitiveJson {
  readonly id: string;
  readonly shape: VisualPrimitiveShapeJson;
  readonly position_m?: Vec3Tuple;
  readonly rotation_rad?: Vec3Tuple;
  readonly scale?: Vec3Tuple;
  readonly material: VisualMaterialSpecJson;
  readonly cast_shadow?: boolean;
  readonly receive_shadow?: boolean;
}

export interface ProceduralShapeJson {
  readonly kind: "procedural";
  readonly root_offset_m?: Vec3Tuple;
  readonly root_rotation_rad?: Vec3Tuple;
  readonly primitives: readonly ProceduralPrimitiveJson[];
}

//Variante reservada para futura importación de activos externos .glb (sin cargador en G5a)
export interface GlbAssetSourceJson {
  readonly kind: "glb_asset";
  readonly uri: string;
  readonly scale?: Vec3Tuple;
  readonly origin_offset_m?: Vec3Tuple;
}

export type GeometrySourceJson = ProceduralShapeJson | GlbAssetSourceJson;

export interface VehicleStageBlueprintJson {
  readonly id: string;
  readonly body_slot: number;
  readonly collision_group: string;
  readonly geometry: GeometrySourceJson;
}

export interface VehicleBlueprintJson {
  readonly schema_version: number;
  readonly id: string;
  readonly display_name: string;
  readonly stages: readonly VehicleStageBlueprintJson[];
}

export interface ProceduralStageHandle {
  readonly id: string;
  readonly bodySlot: number;
  readonly root: THREE.Group;
  readonly structuralGroup: THREE.Group;
  readonly meshes: readonly THREE.Mesh[];
}

export interface ProceduralVehicleAssembly {
  readonly blueprintId: string;
  readonly displayName: string;
  readonly root: THREE.Group;
  readonly stages: readonly ProceduralStageHandle[];
  readonly stageById: ReadonlyMap<string, ProceduralStageHandle>;
  readonly stageBySlot: ReadonlyMap<number, ProceduralStageHandle>;
  readonly geometries: readonly THREE.BufferGeometry[];
  readonly materials: readonly THREE.Material[];
}

const MIN_DIM_M = 1e-4;

//Variables scratch a nivel de módulo: 0 asignaciones en heap durante requestAnimationFrame
const SCRATCH_TRACKED_POS = new THREE.Vector3();
const SCRATCH_TRACKED_QUAT = new THREE.Quaternion();
const SCRATCH_STAGE_POS = new THREE.Vector3();
const SCRATCH_STAGE_QUAT = new THREE.Quaternion();

function clampPositive(value: number, fallback: number): number {
  return Number.isFinite(value) && value > MIN_DIM_M ? value : fallback;
}

function clampSegments(value: number | undefined, fallback: number, min: number, max: number): number {
  if (value === undefined || !Number.isFinite(value)) {
    return fallback;
  }
  const rounded = value | 0;
  if (rounded < min) {
    return min;
  }
  if (rounded > max) {
    return max;
  }
  return rounded;
}

function createPrimitiveGeometry(shape: VisualPrimitiveShapeJson): THREE.BufferGeometry {
  switch (shape.type) {
    case "box": {
      const sx = clampPositive(shape.size_m[0], 0.5);
      const sy = clampPositive(shape.size_m[1], 0.5);
      const sz = clampPositive(shape.size_m[2], 0.5);
      return new THREE.BoxGeometry(sx, sy, sz);
    }
    case "sphere": {
      const r = clampPositive(shape.radius_m, 0.5);
      const ws = clampSegments(shape.width_segments, 24, 6, 64);
      const hs = clampSegments(shape.height_segments, 16, 4, 48);
      return new THREE.SphereGeometry(r, ws, hs);
    }
    case "cylinder": {
      const rt = Number.isFinite(shape.radius_top_m) && shape.radius_top_m >= 0 ? shape.radius_top_m : 0.5;
      const rb =
        Number.isFinite(shape.radius_bottom_m) && shape.radius_bottom_m >= 0 ? shape.radius_bottom_m : 0.5;
      const h = clampPositive(shape.height_m, 1.0);
      const segs = clampSegments(shape.radial_segments, 24, 3, 64);
      return new THREE.CylinderGeometry(rt, rb, h, segs, 1, shape.open_ended === true);
    }
    case "capsule": {
      const r = clampPositive(shape.radius_m, 0.25);
      const len = clampPositive(shape.length_m, 0.5);
      const caps = clampSegments(shape.cap_segments, 8, 2, 32);
      const rad = clampSegments(shape.radial_segments, 20, 4, 64);
      return new THREE.CapsuleGeometry(r, len, caps, rad);
    }
    case "cone": {
      const r = clampPositive(shape.radius_m, 0.5);
      const h = clampPositive(shape.height_m, 1.0);
      const segs = clampSegments(shape.radial_segments, 24, 3, 64);
      return new THREE.ConeGeometry(r, h, segs);
    }
    case "lathe": {
      const pts: THREE.Vector2[] = [];
      for (let i = 0; i < shape.profile_points.length; i = (i + 1) | 0) {
        const pair = shape.profile_points[i];
        if (pair === undefined) {
          continue;
        }
        const radius = Number.isFinite(pair[0]) && pair[0] >= 0 ? pair[0] : 0;
        const axial = Number.isFinite(pair[1]) ? pair[1] : 0;
        pts.push(new THREE.Vector2(radius, axial));
      }
      if (pts.length < 2) {
        throw new Error("VisualPrimitiveShape::lathe requiere al menos 2 puntos de perfil");
      }
      const segs = clampSegments(shape.radial_segments, 24, 3, 64);
      return new THREE.LatheGeometry(pts, segs);
    }
    case "torus": {
      const r = clampPositive(shape.radius_m, 0.5);
      const tube = clampPositive(shape.tube_m, 0.08);
      const rad = clampSegments(shape.radial_segments, 12, 3, 32);
      const tub = clampSegments(shape.tubular_segments, 24, 6, 64);
      return new THREE.TorusGeometry(r, tube, rad, tub);
    }
  }
}

function getOrCreateMaterial(
  spec: VisualMaterialSpecJson,
  cache: Map<string, THREE.MeshStandardMaterial>,
): THREE.MeshStandardMaterial {
  const roughness = Number.isFinite(spec.roughness) ? Math.min(1, Math.max(0, spec.roughness!)) : 0.55;
  const metalness = Number.isFinite(spec.metalness) ? Math.min(1, Math.max(0, spec.metalness!)) : 0.25;
  const side = spec.double_sided === true ? THREE.DoubleSide : THREE.FrontSide;
  const cacheKey = `${spec.key}|${spec.color_hex}|${roughness}|${metalness}|${side}`;
  const existing = cache.get(cacheKey);
  if (existing !== undefined) {
    return existing;
  }
  const mat = new THREE.MeshStandardMaterial({
    color: spec.color_hex >>> 0,
    roughness,
    metalness,
    side,
  });
  mat.name = spec.key;
  cache.set(cacheKey, mat);
  return mat;
}

//Construye una etapa visual Three.js con matrixAutoUpdate = false respetando el origen estructural (0, 0, 0)
export function buildProceduralStageGroup(
  stage: VehicleStageBlueprintJson,
  materialCache: Map<string, THREE.MeshStandardMaterial>,
  ownedGeometries: THREE.BufferGeometry[],
): ProceduralStageHandle {
  if (stage.geometry.kind === "glb_asset") {
    throw new Error(
      `GeometrySource::glb_asset (${stage.geometry.uri}) está reservado para una fase futura y no implementado en G5a`,
    );
  }

  const root = new THREE.Group();
  root.name = `Stage_${stage.id}`;
  root.matrixAutoUpdate = false;

  //Subgrupo estructural anclado en (0, 0, 0) respecto al cuerpo rígido de Rapier
  const structuralGroup = new THREE.Group();
  structuralGroup.name = `Structural_${stage.id}`;
  structuralGroup.matrixAutoUpdate = false;

  const rootOff = stage.geometry.root_offset_m;
  if (rootOff !== undefined) {
    structuralGroup.position.set(rootOff[0], rootOff[1], rootOff[2]);
  }
  const rootRot = stage.geometry.root_rotation_rad;
  if (rootRot !== undefined) {
    structuralGroup.rotation.set(rootRot[0], rootRot[1], rootRot[2], "XYZ");
  }

  const meshes: THREE.Mesh[] = [];
  const primitives = stage.geometry.primitives;
  for (let i = 0; i < primitives.length; i = (i + 1) | 0) {
    const prim = primitives[i];
    if (prim === undefined) {
      continue;
    }
    const geo = createPrimitiveGeometry(prim.shape);
    ownedGeometries.push(geo);
    const mat = getOrCreateMaterial(prim.material, materialCache);
    const mesh = new THREE.Mesh(geo, mat);
    mesh.name = prim.id;
    mesh.castShadow = prim.cast_shadow !== false;
    mesh.receiveShadow = prim.receive_shadow !== false;

    const pos = prim.position_m;
    if (pos !== undefined) {
      mesh.position.set(pos[0], pos[1], pos[2]);
    }
    const rot = prim.rotation_rad;
    if (rot !== undefined) {
      mesh.rotation.set(rot[0], rot[1], rot[2], "XYZ");
    }
    const scl = prim.scale;
    if (scl !== undefined) {
      mesh.scale.set(scl[0], scl[1], scl[2]);
    }

    mesh.matrixAutoUpdate = false;
    mesh.updateMatrix();
    structuralGroup.add(mesh);
    meshes.push(mesh);
  }

  structuralGroup.updateMatrix();
  root.add(structuralGroup);
  root.updateMatrix();

  return {
    id: stage.id,
    bodySlot: stage.body_slot | 0,
    root,
    structuralGroup,
    meshes,
  };
}

//Construye todos los grupos visuales de un VehicleBlueprint JSON con matrixAutoUpdate = false
export function buildProceduralVehicle(blueprint: VehicleBlueprintJson): ProceduralVehicleAssembly {
  if (blueprint.schema_version !== VEHICLE_BLUEPRINT_SCHEMA_VERSION) {
    throw new Error(
      `VehicleBlueprint schema_version no soportada: ${blueprint.schema_version} (esperada ${VEHICLE_BLUEPRINT_SCHEMA_VERSION})`,
    );
  }
  if (blueprint.stages.length === 0) {
    throw new Error(`VehicleBlueprint (${blueprint.id}) no contiene etapas`);
  }

  const root = new THREE.Group();
  root.name = `Vehicle_${blueprint.id}`;
  root.matrixAutoUpdate = false;

  const materialCache = new Map<string, THREE.MeshStandardMaterial>();
  const ownedGeometries: THREE.BufferGeometry[] = [];
  const stages: ProceduralStageHandle[] = [];
  const stageById = new Map<string, ProceduralStageHandle>();
  const stageBySlot = new Map<number, ProceduralStageHandle>();

  for (let i = 0; i < blueprint.stages.length; i = (i + 1) | 0) {
    const stageSpec = blueprint.stages[i];
    if (stageSpec === undefined) {
      continue;
    }
    const handle = buildProceduralStageGroup(stageSpec, materialCache, ownedGeometries);
    stages.push(handle);
    stageById.set(handle.id, handle);
    stageBySlot.set(handle.bodySlot, handle);
    root.add(handle.root);
  }

  root.updateMatrix();

  const materials: THREE.Material[] = [];
  for (const mat of materialCache.values()) {
    materials.push(mat);
  }

  return {
    blueprintId: blueprint.id,
    displayName: blueprint.display_name,
    root,
    stages,
    stageById,
    stageBySlot,
    geometries: ownedGeometries,
    materials,
  };
}

//Parsea un JSON crudo de VehicleBlueprint y construye el ensamblaje procedural en Three.js
export function buildProceduralVehicleFromJson(jsonText: string): ProceduralVehicleAssembly {
  const parsed = JSON.parse(jsonText) as VehicleBlueprintJson;
  return buildProceduralVehicle(parsed);
}

//Sincroniza las poses de todas las etapas desde el puente WASM Zero-Copy sin asignar memoria (Zero-GC)
export function syncProceduralVehicleFromBridge(
  assembly: ProceduralVehicleAssembly,
  bridge: WasmAeroBridge,
  trackedSlot: number,
  outTrackedPos?: THREE.Vector3,
): void {
  bridge.readBodyTransform(trackedSlot, SCRATCH_TRACKED_POS, SCRATCH_TRACKED_QUAT);
  const tx = SCRATCH_TRACKED_POS.x;
  const ty = SCRATCH_TRACKED_POS.y;
  const tz = SCRATCH_TRACKED_POS.z;
  if (outTrackedPos !== undefined) {
    outTrackedPos.set(tx, ty, tz);
  }

  const stages = assembly.stages;
  for (let i = 0; i < stages.length; i = (i + 1) | 0) {
    const stage = stages[i];
    if (stage === undefined) {
      continue;
    }
    const active = bridge.isBodySlotActive(stage.bodySlot);
    stage.root.visible = active;
    if (!active) {
      continue;
    }
    bridge.readBodyTransform(stage.bodySlot, SCRATCH_STAGE_POS, SCRATCH_STAGE_QUAT);
    stage.root.position.set(
      SCRATCH_STAGE_POS.x - tx,
      SCRATCH_STAGE_POS.y - ty,
      SCRATCH_STAGE_POS.z - tz,
    );
    stage.root.quaternion.copy(SCRATCH_STAGE_QUAT);
    stage.root.updateMatrix();
  }
}

//Libera explícitamente geometrías y materiales GPU de un ensamblaje procedural
export function disposeProceduralVehicle(assembly: ProceduralVehicleAssembly): void {
  const geometries = assembly.geometries;
  for (let i = 0; i < geometries.length; i = (i + 1) | 0) {
    geometries[i]?.dispose();
  }
  const materials = assembly.materials;
  for (let i = 0; i < materials.length; i = (i + 1) | 0) {
    materials[i]?.dispose();
  }
}
