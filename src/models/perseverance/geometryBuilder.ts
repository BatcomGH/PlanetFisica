import * as THREE from "three";
import * as BufferGeometryUtils from "three/addons/utils/BufferGeometryUtils.js";

const UP_AXIS = new THREE.Vector3(0, 1, 0);
const SCRATCH_POS = new THREE.Vector3();
const SCRATCH_DIR = new THREE.Vector3();
const SCRATCH_SCALE = new THREE.Vector3(1, 1, 1);
const SCRATCH_QUAT = new THREE.Quaternion();
const SCRATCH_EULER = new THREE.Euler();
const SCRATCH_MAT = new THREE.Matrix4();

//Normaliza atributos para asegurar compatibilidad al fusionar geometrías estáticas
function normalizeForMerge(raw: THREE.BufferGeometry): THREE.BufferGeometry {
  const geo = raw.index !== null ? raw.toNonIndexed() : raw;
  if (geo !== raw) {
    raw.dispose();
  }
  if (geo.getAttribute("normal") === undefined) {
    geo.computeVertexNormals();
  }
  if (geo.getAttribute("uv") === undefined) {
    const count = geo.getAttribute("position").count;
    geo.setAttribute("uv", new THREE.BufferAttribute(new Float32Array(count * 2), 2));
  }
  const names = Object.keys(geo.attributes);
  for (let i = 0; i < names.length; i = (i + 1) | 0) {
    const name = names[i];
    if (name !== undefined && name !== "position" && name !== "normal" && name !== "uv") {
      geo.deleteAttribute(name);
    }
  }
  return geo;
}

//Acumula primitivas por material y genera una sola malla fusionada por material
export class MaterialGeometryBuilder<TKey extends string> {
  private readonly buckets = new Map<TKey, THREE.BufferGeometry[]>();

  addGeometry(
    materialKey: TKey,
    raw: THREE.BufferGeometry,
    px = 0,
    py = 0,
    pz = 0,
    rx = 0,
    ry = 0,
    rz = 0,
    sx = 1,
    sy = 1,
    sz = 1,
  ): void {
    const geo = normalizeForMerge(raw);
    SCRATCH_POS.set(px, py, pz);
    SCRATCH_EULER.set(rx, ry, rz);
    SCRATCH_QUAT.setFromEuler(SCRATCH_EULER);
    SCRATCH_SCALE.set(sx, sy, sz);
    SCRATCH_MAT.compose(SCRATCH_POS, SCRATCH_QUAT, SCRATCH_SCALE);
    geo.applyMatrix4(SCRATCH_MAT);

    let list = this.buckets.get(materialKey);
    if (list === undefined) {
      list = [];
      this.buckets.set(materialKey, list);
    }
    list.push(geo);
  }

  addBox(
    materialKey: TKey,
    w: number,
    h: number,
    d: number,
    px = 0,
    py = 0,
    pz = 0,
    rx = 0,
    ry = 0,
    rz = 0,
  ): void {
    this.addGeometry(materialKey, new THREE.BoxGeometry(w, h, d), px, py, pz, rx, ry, rz);
  }

  addCylinder(
    materialKey: TKey,
    rTop: number,
    rBottom: number,
    height: number,
    radialSegments: number,
    px = 0,
    py = 0,
    pz = 0,
    rx = 0,
    ry = 0,
    rz = 0,
  ): void {
    this.addGeometry(
      materialKey,
      new THREE.CylinderGeometry(rTop, rBottom, height, radialSegments),
      px,
      py,
      pz,
      rx,
      ry,
      rz,
    );
  }

  addSphere(
    materialKey: TKey,
    radius: number,
    widthSegments: number,
    heightSegments: number,
    px = 0,
    py = 0,
    pz = 0,
    sx = 1,
    sy = 1,
    sz = 1,
  ): void {
    this.addGeometry(
      materialKey,
      new THREE.SphereGeometry(radius, widthSegments, heightSegments),
      px,
      py,
      pz,
      0,
      0,
      0,
      sx,
      sy,
      sz,
    );
  }

  addTorus(
    materialKey: TKey,
    radius: number,
    tube: number,
    radialSegments: number,
    tubularSegments: number,
    px = 0,
    py = 0,
    pz = 0,
    rx = 0,
    ry = 0,
    rz = 0,
  ): void {
    this.addGeometry(
      materialKey,
      new THREE.TorusGeometry(radius, tube, radialSegments, tubularSegments),
      px,
      py,
      pz,
      rx,
      ry,
      rz,
    );
  }

  addLathe(
    materialKey: TKey,
    points: THREE.Vector2[],
    segments: number,
    px = 0,
    py = 0,
    pz = 0,
    rx = 0,
    ry = 0,
    rz = 0,
  ): void {
    this.addGeometry(
      materialKey,
      new THREE.LatheGeometry(points, segments),
      px,
      py,
      pz,
      rx,
      ry,
      rz,
    );
  }

  //Crea un segmento cilíndrico alineado directamente entre dos puntos 3D
  addTubeSegment(
    materialKey: TKey,
    x0: number,
    y0: number,
    z0: number,
    x1: number,
    y1: number,
    z1: number,
    radius: number,
    radialSegments = 10,
  ): void {
    SCRATCH_DIR.set(x1 - x0, y1 - y0, z1 - z0);
    const length = SCRATCH_DIR.length();
    if (length < 1e-5) {
      return;
    }
    SCRATCH_DIR.multiplyScalar(1 / length);
    const geo = normalizeForMerge(
      new THREE.CylinderGeometry(radius, radius, length, radialSegments),
    );
    SCRATCH_POS.set((x0 + x1) * 0.5, (y0 + y1) * 0.5, (z0 + z1) * 0.5);
    if (SCRATCH_DIR.y < -0.9999) {
      SCRATCH_QUAT.set(1, 0, 0, 0);
    } else {
      SCRATCH_QUAT.setFromUnitVectors(UP_AXIS, SCRATCH_DIR);
    }
    SCRATCH_SCALE.set(1, 1, 1);
    SCRATCH_MAT.compose(SCRATCH_POS, SCRATCH_QUAT, SCRATCH_SCALE);
    geo.applyMatrix4(SCRATCH_MAT);

    let list = this.buckets.get(materialKey);
    if (list === undefined) {
      list = [];
      this.buckets.set(materialKey, list);
    }
    list.push(geo);
  }

  buildGroup(
    name: string,
    materials: Record<TKey, THREE.Material>,
  ): {
    root: THREE.Group;
    halfExtents: readonly [number, number, number];
    centerOffset: readonly [number, number, number];
  } {
    const bounds = new THREE.Box3();
    const mergedList: Array<{ key: TKey; geo: THREE.BufferGeometry }> = [];

    for (const [key, geometries] of this.buckets) {
      if (geometries.length === 0) {
        continue;
      }
      const merged = BufferGeometryUtils.mergeGeometries(geometries, false);
      for (let i = 0; i < geometries.length; i = (i + 1) | 0) {
        geometries[i]?.dispose();
      }
      if (merged === null) {
        continue;
      }
      merged.computeBoundingBox();
      if (merged.boundingBox !== null) {
        bounds.union(merged.boundingBox);
      }
      mergedList.push({ key, geo: merged });
    }
    this.buckets.clear();

    const center = new THREE.Vector3();
    const size = new THREE.Vector3();
    bounds.getCenter(center);
    bounds.getSize(size);

    const root = new THREE.Group();
    root.name = name;

    //Centra la geometría en el origen local para que la etapa gire y repose sin sesgo
    for (let i = 0; i < mergedList.length; i = (i + 1) | 0) {
      const entry = mergedList[i];
      if (entry === undefined) {
        continue;
      }
      entry.geo.translate(-center.x, -center.y, -center.z);
      entry.geo.computeBoundingSphere();

      const mesh = new THREE.Mesh(entry.geo, materials[entry.key]);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      mesh.matrixAutoUpdate = false;
      mesh.updateMatrix();
      root.add(mesh);
    }

    return {
      root,
      halfExtents: [size.x * 0.5, size.y * 0.5, size.z * 0.5],
      centerOffset: [center.x, center.y, center.z],
    };
  }
}
