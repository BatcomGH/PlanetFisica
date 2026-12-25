import * as THREE from "three";
import { MaterialGeometryBuilder } from "./geometryBuilder";
import { getSpacecraftMaterials, type SpacecraftMaterialKey } from "./materials";
import type { StageModel } from "./types";

//Dimensiones exactas según perseverance.md y silueta de perseverance.png:
//Estructura octogonal abierta: Ancho ≈ 3.1 m (X), Profundidad ≈ 2.7 m (Z), Altura ≈ 1.7 m (Y)
//8 motores MR-80B en 4 pares en las esquinas diagonales inclinados 22.5° (rango 20°-25°)
const CANT_ANGLE = (22.5 * Math.PI) / 180;
const OUTER_RX = 1.15;
const OUTER_RZ = 0.96;
const INNER_RX = 0.58;
const INNER_RZ = 0.5;
const TRUSS_BOT_Y = 0.84;
const TRUSS_TOP_Y = 1.46;

//Perfil hueco con grosor de pared para las 8 toberas Aerojet Rocketdyne MR-80B
const NOZZLE_PROFILE: THREE.Vector2[] = [
  new THREE.Vector2(0.116, 0.0),
  new THREE.Vector2(0.104, 0.075),
  new THREE.Vector2(0.085, 0.17),
  new THREE.Vector2(0.061, 0.27),
  new THREE.Vector2(0.044, 0.35),
  new THREE.Vector2(0.064, 0.42),
  new THREE.Vector2(0.072, 0.48),
  new THREE.Vector2(0.052, 0.48),
  new THREE.Vector2(0.034, 0.35),
  new THREE.Vector2(0.052, 0.26),
  new THREE.Vector2(0.075, 0.16),
  new THREE.Vector2(0.094, 0.065),
  new THREE.Vector2(0.105, 0.0),
  new THREE.Vector2(0.116, 0.0),
];

//Devuelve el vértice octogonal escalado a la planta asimétrica (ancho X > profundidad Z)
function octagonPoint(index: number, rx: number, rz: number): readonly [number, number] {
  const a = (index / 8) * Math.PI * 2 + Math.PI / 8;
  return [Math.cos(a) * rx, Math.sin(a) * rz];
}

//Construye la jaula octogonal abierta de celosía metálica visible en perseverance.png
function addOpenOctagonalTruss(builder: MaterialGeometryBuilder<SpacecraftMaterialKey>): void {
  for (let i = 0; i < 8; i = (i + 1) | 0) {
    const next = (i + 1) % 8;
    const [ox0, oz0] = octagonPoint(i, OUTER_RX, OUTER_RZ);
    const [ox1, oz1] = octagonPoint(next, OUTER_RX, OUTER_RZ);
    const [ix0, iz0] = octagonPoint(i, INNER_RX, INNER_RZ);
    const [ix1, iz1] = octagonPoint(next, INNER_RX, INNER_RZ);

    //Anillos perimetrales exterior e interior (superior e inferior)
    builder.addTubeSegment("aluminumPanel", ox0, TRUSS_BOT_Y, oz0, ox1, TRUSS_BOT_Y, oz1, 0.036, 10);
    builder.addTubeSegment("aluminumPanel", ox0, TRUSS_TOP_Y, oz0, ox1, TRUSS_TOP_Y, oz1, 0.036, 10);
    builder.addTubeSegment("titanium", ix0, TRUSS_BOT_Y, iz0, ix1, TRUSS_BOT_Y, iz1, 0.028, 8);
    builder.addTubeSegment("titanium", ix0, TRUSS_TOP_Y, iz0, ix1, TRUSS_TOP_Y, iz1, 0.028, 8);

    //Montantes verticales y diagonales en cruz en las 8 caras exteriores
    builder.addTubeSegment("aluminumPanel", ox0, TRUSS_BOT_Y, oz0, ox0, TRUSS_TOP_Y, oz0, 0.034, 10);
    builder.addTubeSegment("titanium", ox0, TRUSS_BOT_Y, oz0, ox1, TRUSS_TOP_Y, oz1, 0.022, 8);
    builder.addTubeSegment("titanium", ox1, TRUSS_BOT_Y, oz1, ox0, TRUSS_TOP_Y, oz0, 0.022, 8);

    //Vigas radiales superior e inferior conectando el anillo interior con el exterior
    builder.addTubeSegment("titanium", ix0, TRUSS_BOT_Y, iz0, ox0, TRUSS_BOT_Y, oz0, 0.028, 8);
    builder.addTubeSegment("titanium", ix0, TRUSS_TOP_Y, iz0, ox0, TRUSS_TOP_Y, oz0, 0.028, 8);
    builder.addTubeSegment("darkTitanium", ix0, TRUSS_BOT_Y, iz0, ix0, TRUSS_TOP_Y, iz0, 0.024, 8);
    builder.addTubeSegment("darkTitanium", ix0, TRUSS_BOT_Y, iz0, ox0, TRUSS_TOP_Y, oz0, 0.018, 8);
  }

  //Trípode superior de interfaz con el backshell (altura total ~1.68 m)
  for (let i = 0; i < 3; i = (i + 1) | 0) {
    const a = (i / 3) * Math.PI * 2 + Math.PI / 6;
    const x0 = Math.cos(a) * 0.92;
    const z0 = Math.sin(a) * 0.78;
    const tx = Math.cos(a) * 0.56;
    const tz = Math.sin(a) * 0.48;
    builder.addTubeSegment("titanium", x0, TRUSS_TOP_Y, z0, tx, 1.66, tz, 0.024, 8);
    builder.addCylinder("darkTitanium", 0.06, 0.07, 0.06, 14, tx, 1.66, tz);
    builder.addCylinder("accentOrange", 0.064, 0.064, 0.02, 14, tx, 1.63, tz);
  }

  //Cajas compactas de aviónica acopladas en caras cardinales
  for (let s = -1; s <= 1; s = (s + 2) | 0) {
    builder.addBox("goldMli", 0.16, 0.32, 0.4, s * 0.98, 1.15, 0);
    builder.addBox("whitePaint", 0.38, 0.26, 0.14, 0, 1.15, s * 0.84);
  }
}

//Añade los 3 tanques esféricos de hidracina (400 kg) y 3 botellas de helio dentro de la jaula
function addPropellantTanks(builder: MaterialGeometryBuilder<SpacecraftMaterialKey>): void {
  const orbitX = 0.54;
  const orbitZ = 0.46;
  const tankY = 1.22;

  for (let i = 0; i < 3; i = (i + 1) | 0) {
    const angle = (i / 3) * Math.PI * 2 - Math.PI / 6;
    const cx = Math.cos(angle) * orbitX;
    const cz = Math.sin(angle) * orbitZ;

    builder.addSphere("tankSilver", 0.33, 24, 18, cx, tankY, cz);
    builder.addTorus("titanium", 0.334, 0.015, 8, 24, cx, tankY, cz, Math.PI * 0.5, 0, 0);
    builder.addCylinder("darkTitanium", 0.062, 0.075, 0.062, 14, cx, tankY + 0.34, cz);
    builder.addCylinder("copperGold", 0.036, 0.036, 0.052, 12, cx, tankY + 0.39, cz);

    builder.addTubeSegment("darkTitanium", cx, TRUSS_BOT_Y, cz, cx * 1.48, TRUSS_BOT_Y, cz * 1.48, 0.018, 8);
    builder.addTubeSegment("titanium", cx, tankY - 0.31, cz, cx * 1.52, TRUSS_BOT_Y + 0.08, cz * 1.52, 0.016, 8);
  }

  for (let i = 0; i < 3; i = (i + 1) | 0) {
    const angle = (i / 3) * Math.PI * 2 + Math.PI / 6;
    const hx = Math.cos(angle) * 0.84;
    const hz = Math.sin(angle) * 0.72;
    builder.addSphere("titanium", 0.15, 18, 14, hx, 1.16, hz);
    builder.addTorus("darkTitanium", 0.153, 0.011, 8, 18, hx, 1.16, hz, Math.PI * 0.5, 0, 0);
  }
}

//Ancla cada par de motores MR-80B directamente a los vértices exactos de las 4 caras diagonales
function addMr80bThrusterPods(builder: MaterialGeometryBuilder<SpacecraftMaterialKey>): void {
  const sinC = Math.sin(CANT_ANGLE);
  const cosC = Math.cos(CANT_ANGLE);
  const cornerFaceStartIndices = [0, 2, 4, 6];

  for (let c = 0; c < cornerFaceStartIndices.length; c = (c + 1) | 0) {
    const idx0 = cornerFaceStartIndices[c];
    if (idx0 === undefined) {
      continue;
    }
    const idx1 = (idx0 + 1) % 8;
    const [ax, az] = octagonPoint(idx0, OUTER_RX, OUTER_RZ);
    const [bx, bz] = octagonPoint(idx1, OUTER_RX, OUTER_RZ);

    const midX = (ax + bx) * 0.5;
    const midZ = (az + bz) * 0.5;
    const dx = bx - ax;
    const dz = bz - az;
    const faceLen = Math.hypot(dx, dz);
    const tx = dx / faceLen;
    const tz = dz / faceLen;

    //Normal exterior perpendicular a la cara diagonal del octógono
    const nx = tz;
    const nz = -tx;
    const outAngle = Math.atan2(nz, nx);

    //Bloque colector apoyado directamente frente a la cara diagonal y arriostrado a sus 4 nodos
    const podOffset = 0.34;
    const podX = midX + nx * podOffset;
    const podZ = midZ + nz * podOffset;
    const podY = TRUSS_BOT_Y - 0.04;

    const p0x = podX - tx * 0.22;
    const p0z = podZ - tz * 0.22;
    const p1x = podX + tx * 0.22;
    const p1z = podZ + tz * 0.22;

    //6 puntales triangulados desde los vértices exactos del octógono hasta el interior del colector
    builder.addTubeSegment("aluminumPanel", ax, TRUSS_TOP_Y, az, p0x, podY + 0.06, p0z, 0.028, 10);
    builder.addTubeSegment("aluminumPanel", bx, TRUSS_TOP_Y, bz, p1x, podY + 0.06, p1z, 0.028, 10);
    builder.addTubeSegment("titanium", ax, TRUSS_BOT_Y, az, p0x, podY - 0.06, p0z, 0.028, 10);
    builder.addTubeSegment("titanium", bx, TRUSS_BOT_Y, bz, p1x, podY - 0.06, p1z, 0.028, 10);
    builder.addTubeSegment("darkTitanium", ax, TRUSS_BOT_Y, az, p1x, podY + 0.05, p1z, 0.02, 8);
    builder.addTubeSegment("darkTitanium", bx, TRUSS_BOT_Y, bz, p0x, podY + 0.05, p0z, 0.02, 8);

    //Bloque colector de válvulas y montura estructural de ambos propulsores
    builder.addBox("darkTitanium", 0.26, 0.22, 0.56, podX, podY, podZ, 0, -outAngle, 0);
    builder.addBox("titanium", 0.28, 0.045, 0.58, podX, podY - 0.095, podZ, 0, -outAngle, 0);

    //Par de motores MR-80B empotrados en el colector e inclinados 22.5° hacia afuera
    const qYaw = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), -outAngle);
    const qCant = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), CANT_ANGLE);
    qYaw.multiply(qCant);

    for (let pair = -1; pair <= 1; pair = (pair + 2) | 0) {
      //Origen del motor dentro del colector para garantizar unión sólida sin huecos
      const anchorX = podX + tx * (pair * 0.165);
      const anchorY = podY - 0.02;
      const anchorZ = podZ + tz * (pair * 0.165);

      const dirX = nx * sinC;
      const dirY = -cosC;
      const dirZ = nz * sinC;

      //Brida superior de anclaje empotrada en la base del colector (s = 0.00 a 0.11)
      const collarDist = 0.06;
      const collarMat = new THREE.Matrix4().compose(
        new THREE.Vector3(anchorX + dirX * collarDist, anchorY + dirY * collarDist, anchorZ + dirZ * collarDist),
        qYaw,
        new THREE.Vector3(1, 1, 1),
      );
      const collarGeo = new THREE.CylinderGeometry(0.088, 0.082, 0.12, 16);
      collarGeo.applyMatrix4(collarMat);
      builder.addGeometry("titanium", collarGeo);

      //Cámara superior anodizada azul-acero solapada con la brida y la garganta (s = 0.10 a 0.36)
      const chamberDist = 0.23;
      const chamberMat = new THREE.Matrix4().compose(
        new THREE.Vector3(anchorX + dirX * chamberDist, anchorY + dirY * chamberDist, anchorZ + dirZ * chamberDist),
        qYaw,
        new THREE.Vector3(1, 1, 1),
      );
      const chamberGeo = new THREE.CylinderGeometry(0.072, 0.082, 0.26, 16);
      chamberGeo.applyMatrix4(chamberMat);
      builder.addGeometry("blueAnodized", chamberGeo);

      //Tobera MR-80B con garganta solapada dentro de la cámara (s = 0.34 a 0.82)
      const exitDist = 0.82;
      const bellMat = new THREE.Matrix4().compose(
        new THREE.Vector3(anchorX + dirX * exitDist, anchorY + dirY * exitDist, anchorZ + dirZ * exitDist),
        qYaw,
        new THREE.Vector3(1, 1, 1),
      );
      const nozzleGeo = new THREE.LatheGeometry(NOZZLE_PROFILE, 22);
      nozzleGeo.applyMatrix4(bellMat);
      builder.addGeometry("nozzleMetal", nozzleGeo);

      const rimGeo = new THREE.TorusGeometry(0.116, 0.011, 8, 22);
      rimGeo.rotateX(Math.PI * 0.5);
      rimGeo.applyMatrix4(bellMat);
      builder.addGeometry("titanium", rimGeo);
    }
  }
}

//Coordenadas de diseño de los 3 cabrestantes de brida y el carrete umbilical
export const SKYCRANE_WINCH_DESIGN_ANCHORS: ReadonlyArray<readonly [number, number, number]> = [
  [0, TRUSS_BOT_Y + 0.14, 0.48],
  [-0.467, TRUSS_BOT_Y + 0.14, -0.24],
  [0.467, TRUSS_BOT_Y + 0.14, -0.24],
];

export const SKYCRANE_UMBILICAL_DESIGN_ANCHOR: readonly [number, number, number] = [
  0,
  TRUSS_BOT_Y + 0.06,
  -0.34,
];

//Añade los 3 cabrestantes de brida triangular, carrete umbilical y el panel del radar TDS
function addDescentSystems(builder: MaterialGeometryBuilder<SpacecraftMaterialKey>): void {
  //Tres tambores cabrestantes de los cables de carga (7.6 m) en triángulo bajo el anillo interior
  for (let i = 0; i < 3; i = (i + 1) | 0) {
    const anchor = SKYCRANE_WINCH_DESIGN_ANCHORS[i];
    if (anchor === undefined) {
      continue;
    }
    const wx = anchor[0];
    const wy = anchor[1];
    const wz = anchor[2];
    const a = Math.atan2(wz, wx);
    builder.addCylinder("copperGold", 0.084, 0.084, 0.14, 16, wx, wy, wz, Math.PI * 0.5, -a, 0);
    builder.addCylinder("darkTitanium", 0.108, 0.108, 0.022, 16, wx - Math.sin(a) * 0.072, wy, wz + Math.cos(a) * 0.072, Math.PI * 0.5, -a, 0);
    builder.addCylinder("darkTitanium", 0.108, 0.108, 0.022, 16, wx + Math.sin(a) * 0.072, wy, wz - Math.cos(a) * 0.072, Math.PI * 0.5, -a, 0);
  }

  //Carrete central del cordón umbilical
  builder.addCylinder("goldMli", 0.11, 0.11, 0.11, 18, 0, TRUSS_BOT_Y + 0.1, -0.34);
  builder.addCylinder("darkTitanium", 0.048, 0.06, 0.08, 14, 0, TRUSS_BOT_Y + 0.02, -0.34);

  //Panel plano inclinado del Radar TDS anclado a los vértices exactos de la cara frontal (+Z)
  const [f0x, f0z] = octagonPoint(1, OUTER_RX, OUTER_RZ);
  const [f1x, f1z] = octagonPoint(2, OUTER_RX, OUTER_RZ);
  const tdsX = 0.0;
  const tdsY = 0.52;
  const tdsZ = 1.02;
  builder.addTubeSegment("titanium", f0x * 0.65, TRUSS_BOT_Y, f0z, tdsX + 0.2, tdsY + 0.2, tdsZ - 0.1, 0.022, 8);
  builder.addTubeSegment("titanium", f1x * 0.65, TRUSS_BOT_Y, f1z, tdsX - 0.2, tdsY + 0.2, tdsZ - 0.1, 0.022, 8);

  const qTds = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.58, 0, 0));
  const tdsMat = new THREE.Matrix4().compose(new THREE.Vector3(tdsX, tdsY, tdsZ), qTds, new THREE.Vector3(1, 1, 1));

  const plateGeo = new THREE.BoxGeometry(0.6, 0.58, 0.042);
  plateGeo.applyMatrix4(tdsMat);
  builder.addGeometry("warmWhiteDeck", plateGeo);

  const rimPlateGeo = new THREE.BoxGeometry(0.63, 0.61, 0.022);
  rimPlateGeo.translate(0, 0, -0.018);
  rimPlateGeo.applyMatrix4(tdsMat);
  builder.addGeometry("darkTitanium", rimPlateGeo);

  for (let r = -1; r <= 1; r = (r + 1) | 0) {
    for (let c = -1; c <= 1; c = (c + 2) | 0) {
      const horn = new THREE.CylinderGeometry(0.056, 0.062, 0.03, 14);
      horn.rotateX(Math.PI * 0.5);
      horn.translate(c * 0.145, r * 0.165, 0.03);
      horn.applyMatrix4(tdsMat);
      builder.addGeometry("whitePaint", horn);
    }
  }

  //Cámara óptica LVS orientada hacia abajo
  builder.addBox("whitePaint", 0.15, 0.13, 0.15, -0.46, TRUSS_BOT_Y - 0.08, -0.78);
  builder.addCylinder("darkTitanium", 0.046, 0.054, 0.055, 16, -0.46, TRUSS_BOT_Y - 0.16, -0.78);
  builder.addCylinder("opticLens", 0.036, 0.036, 0.018, 16, -0.46, TRUSS_BOT_Y - 0.19, -0.78);
}

//Crea una malla fusionada con los 8 penachos de escape alineados a las toberas MR-80B
export function createSkyCranePlumes(centerOffset: readonly [number, number, number]): THREE.Mesh {
  const builder = new MaterialGeometryBuilder<"plume">();
  const sinC = Math.sin(CANT_ANGLE);
  const cosC = Math.cos(CANT_ANGLE);
  const cornerFaceStartIndices = [0, 2, 4, 6];

  for (let c = 0; c < cornerFaceStartIndices.length; c = (c + 1) | 0) {
    const idx0 = cornerFaceStartIndices[c];
    if (idx0 === undefined) {
      continue;
    }
    const idx1 = (idx0 + 1) % 8;
    const [ax, az] = octagonPoint(idx0, OUTER_RX, OUTER_RZ);
    const [bx, bz] = octagonPoint(idx1, OUTER_RX, OUTER_RZ);

    const midX = (ax + bx) * 0.5;
    const midZ = (az + bz) * 0.5;
    const dx = bx - ax;
    const dz = bz - az;
    const faceLen = Math.hypot(dx, dz);
    const tx = dx / faceLen;
    const tz = dz / faceLen;
    const nx = tz;
    const nz = -tx;
    const outAngle = Math.atan2(nz, nx);

    const podX = midX + nx * 0.34;
    const podZ = midZ + nz * 0.34;
    const podY = TRUSS_BOT_Y - 0.04;

    const qYaw = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), -outAngle);
    const qCant = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), CANT_ANGLE);
    qYaw.multiply(qCant);

    for (let pair = -1; pair <= 1; pair = (pair + 2) | 0) {
      const anchorX = podX + tx * (pair * 0.165);
      const anchorY = podY - 0.02;
      const anchorZ = podZ + tz * (pair * 0.165);
      const dirX = nx * sinC;
      const dirY = -cosC;
      const dirZ = nz * sinC;

      const plumeLen = 1.05;
      const dist = 0.82 + plumeLen * 0.5;
      const cone = new THREE.ConeGeometry(0.11, plumeLen, 14, 1, true);
      cone.rotateX(Math.PI);
      const mat = new THREE.Matrix4().compose(
        new THREE.Vector3(
          anchorX + dirX * dist - centerOffset[0],
          anchorY + dirY * dist - centerOffset[1],
          anchorZ + dirZ * dist - centerOffset[2],
        ),
        qYaw,
        new THREE.Vector3(1, 1, 1),
      );
      cone.applyMatrix4(mat);
      builder.addGeometry("plume", cone);
    }
  }

  const plumeMat = new THREE.MeshBasicMaterial({
    color: 0xaad4ff,
    transparent: true,
    opacity: 0.42,
    blending: THREE.AdditiveBlending,
    depthWrite: false,
    side: THREE.DoubleSide,
  });

  const group = builder.buildGroup("SkyCranePlumes", { plume: plumeMat });
  const mesh = group.root.children[0];
  if (mesh instanceof THREE.Mesh) {
    //Restaura el origen local exacto del Skycrane (deshace el recentrado automático de buildGroup)
    mesh.geometry.translate(group.centerOffset[0], group.centerOffset[1], group.centerOffset[2]);
    mesh.castShadow = false;
    mesh.receiveShadow = false;
    mesh.visible = false;
    mesh.matrixAutoUpdate = false;
    mesh.updateMatrix();
    return mesh;
  }
  return new THREE.Mesh(new THREE.BufferGeometry(), plumeMat);
}

//Crea el modelo independiente del Skycrane con anclajes exactos en el octógono
export function createSkyCrane(): StageModel {
  const builder = new MaterialGeometryBuilder<SpacecraftMaterialKey>();

  addOpenOctagonalTruss(builder);
  addPropellantTanks(builder);
  addMr80bThrusterPods(builder);
  addDescentSystems(builder);

  return builder.buildGroup("SkyCrane", getSpacecraftMaterials());
}
