import * as THREE from "three";
import { MaterialGeometryBuilder } from "./geometryBuilder";
import { getSpacecraftMaterials, type SpacecraftMaterialKey } from "./materials";
import type { StageModel } from "./types";

//Dimensiones basadas en perseverance.md y silueta anular abierta de perseverance.png:
//Anillo exterior alineado al diámetro del aeroshell (4.50 m -> radio exterior 2.215 m + aro)
//Abertura interior amplia (radio interior 1.48 m), altura de cuerpo ~0.72 m
const OUTER_R = 2.215;
const INNER_R = 1.48;
const RING_HEIGHT = 0.72;

//Pared exterior remachada hueca de la etapa de crucero
const OUTER_WALL_PROFILE: THREE.Vector2[] = [
  new THREE.Vector2(OUTER_R - 0.03, 0.03),
  new THREE.Vector2(OUTER_R, RING_HEIGHT - 0.03),
  new THREE.Vector2(OUTER_R - 0.07, RING_HEIGHT - 0.03),
  new THREE.Vector2(OUTER_R - 0.1, 0.03),
  new THREE.Vector2(OUTER_R - 0.03, 0.03),
];

//Pared interior abierta del anillo estructural
const INNER_WALL_PROFILE: THREE.Vector2[] = [
  new THREE.Vector2(INNER_R + 0.06, 0.04),
  new THREE.Vector2(INNER_R + 0.06, RING_HEIGHT - 0.02),
  new THREE.Vector2(INNER_R, RING_HEIGHT - 0.02),
  new THREE.Vector2(INNER_R, 0.04),
  new THREE.Vector2(INNER_R + 0.06, 0.04),
];

//Perfil hueco para toberas cilíndricas de propulsores RCS laterales
const THRUSTER_BELL_PROFILE: THREE.Vector2[] = [
  new THREE.Vector2(0.095, 0.0),
  new THREE.Vector2(0.088, 0.07),
  new THREE.Vector2(0.072, 0.15),
  new THREE.Vector2(0.078, 0.22),
  new THREE.Vector2(0.062, 0.22),
  new THREE.Vector2(0.056, 0.14),
  new THREE.Vector2(0.074, 0.06),
  new THREE.Vector2(0.082, 0.0),
  new THREE.Vector2(0.095, 0.0),
];

const MGA_HORN_PROFILE: THREE.Vector2[] = [
  new THREE.Vector2(0.026, 0.0),
  new THREE.Vector2(0.038, 0.055),
  new THREE.Vector2(0.105, 0.115),
  new THREE.Vector2(0.155, 0.17),
  new THREE.Vector2(0.162, 0.18),
  new THREE.Vector2(0.145, 0.18),
  new THREE.Vector2(0.094, 0.115),
  new THREE.Vector2(0.028, 0.055),
  new THREE.Vector2(0.026, 0.0),
];

//Crea un sector plano del anillo solar superior con UVs planares sin distorsión
function createSolarSectorGeometry(
  innerR: number,
  outerR: number,
  startAngle: number,
  endAngle: number,
  thickness: number,
): THREE.BufferGeometry {
  const shape = new THREE.Shape();
  const steps = 14;

  shape.moveTo(Math.cos(startAngle) * innerR, Math.sin(startAngle) * innerR);
  shape.lineTo(Math.cos(startAngle) * outerR, Math.sin(startAngle) * outerR);
  for (let i = 1; i <= steps; i = (i + 1) | 0) {
    const a = startAngle + ((endAngle - startAngle) * i) / steps;
    shape.lineTo(Math.cos(a) * outerR, Math.sin(a) * outerR);
  }
  shape.lineTo(Math.cos(endAngle) * innerR, Math.sin(endAngle) * innerR);
  for (let i = steps - 1; i >= 0; i = (i - 1) | 0) {
    const a = startAngle + ((endAngle - startAngle) * i) / steps;
    shape.lineTo(Math.cos(a) * innerR, Math.sin(a) * innerR);
  }
  shape.closePath();

  const geo = new THREE.ExtrudeGeometry(shape, {
    depth: thickness,
    bevelEnabled: false,
    curveSegments: 14,
  });
  geo.rotateX(-Math.PI * 0.5);

  const pos = geo.getAttribute("position");
  const uvs = new Float32Array(pos.count * 2);
  for (let i = 0; i < pos.count; i = (i + 1) | 0) {
    uvs[i * 2] = pos.getX(i) * 0.42 + 0.5;
    uvs[i * 2 + 1] = pos.getZ(i) * 0.42 + 0.5;
  }
  geo.setAttribute("uv", new THREE.BufferAttribute(uvs, 2));
  return geo;
}

//Construye la carcasa anular abierta de 4.50 m, costillas radiales y radiadores perimetrales
function addAnnularStructure(builder: MaterialGeometryBuilder<SpacecraftMaterialKey>): void {
  //Pared exterior metálica remachada y pared interior abierta
  builder.addLathe("aluminumPanel", OUTER_WALL_PROFILE, 48);
  builder.addLathe("titanium", INNER_WALL_PROFILE, 40);

  //Aros reforzados superior e inferior (tanto exteriores como interiores)
  builder.addTorus("titanium", OUTER_R, 0.036, 10, 52, 0, RING_HEIGHT - 0.015, 0, Math.PI * 0.5, 0, 0);
  builder.addTorus("titanium", OUTER_R - 0.03, 0.038, 10, 52, 0, 0.035, 0, Math.PI * 0.5, 0, 0);
  builder.addTorus("titanium", INNER_R, 0.032, 10, 40, 0, RING_HEIGHT - 0.015, 0, Math.PI * 0.5, 0, 0);
  builder.addTorus("darkTitanium", INNER_R + 0.02, 0.03, 8, 40, 0, 0.04, 0, Math.PI * 0.5, 0, 0);

  //12 costillas estructurales radiales alrededor del anillo y paneles radiadores alternados
  const bays = 12;
  for (let i = 0; i < bays; i = (i + 1) | 0) {
    const a = (i / bays) * Math.PI * 2;
    const cosA = Math.cos(a);
    const sinA = Math.sin(a);

    //Costilla radial superior e inferior cruzando el grosor del anillo
    builder.addTubeSegment("titanium", cosA * INNER_R, RING_HEIGHT - 0.015, sinA * INNER_R, cosA * OUTER_R, RING_HEIGHT - 0.015, sinA * OUTER_R, 0.022, 8);
    builder.addTubeSegment("darkTitanium", cosA * (INNER_R + 0.02), 0.06, sinA * (INNER_R + 0.02), cosA * (OUTER_R - 0.05), 0.06, sinA * (OUTER_R - 0.05), 0.024, 8);

    //Refuerzo vertical exterior sobre cada junta de panel
    builder.addBox("darkTitanium", 0.04, RING_HEIGHT - 0.08, 0.035, cosA * (OUTER_R - 0.005), RING_HEIGHT * 0.5, sinA * (OUTER_R - 0.005), 0, -a, 0);

    //Pestañas de separación cada 60° (6 puntos de anclaje al backshell)
    if ((i & 1) === 0) {
      builder.addBox("darkTitanium", 0.1, 0.1, 0.12, cosA * (OUTER_R - 0.01), 0.09, sinA * (OUTER_R - 0.01), 0, -a, 0);
      builder.addBox("accentOrange", 0.035, 0.045, 0.08, cosA * (OUTER_R + 0.03), 0.09, sinA * (OUTER_R + 0.03), 0, -a, 0);
    }

    //Paneles radiadores térmicos blancos montados sobre la pared perimetral
    const midA = a + Math.PI / bays;
    const rWall = OUTER_R - 0.005;
    builder.addBox(
      "radiatorWhite",
      0.035,
      0.46,
      0.92,
      Math.cos(midA) * rWall,
      RING_HEIGHT * 0.5,
      Math.sin(midA) * rWall,
      0,
      -midA,
      0.04,
    );
  }
}

//Añade los 12 sectores del panel solar anular sobre la cubierta superior del anillo
function addSolarRingDeck(builder: MaterialGeometryBuilder<SpacecraftMaterialKey>): void {
  const sectors = 12;
  const span = (Math.PI * 2) / sectors;
  const gap = 0.042;

  for (let i = 0; i < sectors; i = (i + 1) | 0) {
    const startA = i * span + gap * 0.5;
    const endA = (i + 1) * span - gap * 0.5;

    const backing = createSolarSectorGeometry(INNER_R + 0.04, OUTER_R - 0.04, startA, endA, 0.025);
    builder.addGeometry("darkTitanium", backing, 0, RING_HEIGHT - 0.04, 0);

    const solar = createSolarSectorGeometry(INNER_R + 0.06, OUTER_R - 0.06, startA + 0.008, endA - 0.008, 0.022);
    builder.addGeometry("solarArray", solar, 0, RING_HEIGHT - 0.012, 0);
  }
}

//Añade los 2 tanques de hidracina y cajas internas alojadas dentro de la cavidad del anillo
function addRingInternals(builder: MaterialGeometryBuilder<SpacecraftMaterialKey>): void {
  const midR = (INNER_R + OUTER_R) * 0.5;
  for (let s = -1; s <= 1; s = (s + 2) | 0) {
    //Tanques esféricos de hidracina alojados entre la pared interna y externa del anillo
    builder.addSphere("tankSilver", 0.29, 20, 16, 0, RING_HEIGHT * 0.48, s * midR);
    builder.addTorus("titanium", 0.295, 0.014, 8, 20, 0, RING_HEIGHT * 0.48, s * midR, Math.PI * 0.5, 0, 0);

    //Bloques de aviónica y bombas térmicas HRS recubiertos en MLI dorado
    builder.addBox("goldMli", 0.34, 0.36, 0.56, s * midR, RING_HEIGHT * 0.48, 0);
    //Dos masas de balanceo de crucero (2 x 75 kg según perseverance.md) alojadas en el borde inferior
    builder.addBox("darkTitanium", 0.26, 0.16, 0.24, s * (OUTER_R - 0.22), 0.18, s * 0.48);
  }
}

//Añade los propulsores RCS cilíndricos perimetrales (como se destacan en perseverance.png)
function addPerimeterThrusters(builder: MaterialGeometryBuilder<SpacecraftMaterialKey>): void {
  //Dos conjuntos principales opuestos (2 pares cada uno) alrededor del anillo exterior
  const clusterAngles = [0.22, -0.22, Math.PI + 0.22, Math.PI - 0.22];
  for (let i = 0; i < clusterAngles.length; i = (i + 1) | 0) {
    const a = clusterAngles[i];
    if (a === undefined) {
      continue;
    }
    const cosA = Math.cos(a);
    const sinA = Math.sin(a);
    const px = cosA * (OUTER_R + 0.02);
    const py = RING_HEIGHT * 0.48;
    const pz = sinA * (OUTER_R + 0.02);

    //Base cilíndrica del módulo propulsor en el costado del anillo
    const qRadial = new THREE.Quaternion().setFromUnitVectors(
      new THREE.Vector3(0, 1, 0),
      new THREE.Vector3(cosA, 0, sinA),
    );
    const housingGeo = new THREE.CylinderGeometry(0.115, 0.125, 0.18, 18);
    const housingMat = new THREE.Matrix4().compose(
      new THREE.Vector3(px, py, pz),
      qRadial,
      new THREE.Vector3(1, 1, 1),
    );
    housingGeo.applyMatrix4(housingMat);
    builder.addGeometry("darkTitanium", housingGeo);

    //Tobera cilíndrica saliente hueca
    const qOut = new THREE.Quaternion().setFromUnitVectors(
      new THREE.Vector3(0, -1, 0),
      new THREE.Vector3(cosA, 0, sinA),
    );
    const bellGeo = new THREE.LatheGeometry(THRUSTER_BELL_PROFILE, 18);
    const bellMat = new THREE.Matrix4().compose(
      new THREE.Vector3(cosA * (OUTER_R + 0.14), py, sinA * (OUTER_R + 0.14)),
      qOut,
      new THREE.Vector3(1, 1, 1),
    );
    bellGeo.applyMatrix4(bellMat);
    builder.addGeometry("nozzleMetal", bellGeo);

    const rimGeo = new THREE.TorusGeometry(0.095, 0.01, 8, 18);
    rimGeo.rotateX(Math.PI * 0.5);
    rimGeo.applyMatrix4(bellMat);
    builder.addGeometry("titanium", rimGeo);
  }
}

//Añade antenas MGA/LGA y seguidores estelares sobre el aro superior
function addCruiseInstruments(builder: MaterialGeometryBuilder<SpacecraftMaterialKey>): void {
  const ringTop = RING_HEIGHT + 0.01;
  const midR = (INNER_R + OUTER_R) * 0.5;

  //Antena de ganancia media (MGA)
  const mgaA = 0.85;
  const mgaX = Math.cos(mgaA) * midR;
  const mgaZ = Math.sin(mgaA) * midR;
  builder.addTubeSegment("titanium", mgaX, ringTop - 0.02, mgaZ, mgaX, ringTop + 0.14, mgaZ, 0.022, 10);
  builder.addLathe("whitePaint", MGA_HORN_PROFILE, 22, mgaX, ringTop + 0.14, mgaZ, 0.22, 0, -0.22);

  //Antena de baja ganancia (LGA) en el lado opuesto
  const lgaA = mgaA + Math.PI;
  const lgaX = Math.cos(lgaA) * midR;
  const lgaZ = Math.sin(lgaA) * midR;
  builder.addCylinder("titanium", 0.022, 0.028, 0.18, 12, lgaX, ringTop + 0.09, lgaZ);
  builder.addCylinder("whitePaint", 0.038, 0.03, 0.075, 14, lgaX, ringTop + 0.2, lgaZ);

  //Dos seguidores estelares montados en el borde superior del anillo
  for (let i = 0; i < 2; i = (i + 1) | 0) {
    const a = i * Math.PI + Math.PI * 0.5;
    const sx = Math.cos(a) * (OUTER_R - 0.16);
    const sz = Math.sin(a) * (OUTER_R - 0.16);
    const tiltAxis = new THREE.Vector3(-Math.sin(a), 0, Math.cos(a));
    const q = new THREE.Quaternion().setFromAxisAngle(tiltAxis, 0.58);

    const barrel = new THREE.CylinderGeometry(0.074, 0.052, 0.21, 16);
    const mat = new THREE.Matrix4().compose(new THREE.Vector3(sx, ringTop + 0.09, sz), q, new THREE.Vector3(1, 1, 1));
    barrel.applyMatrix4(mat);
    builder.addGeometry("carbonBlack", barrel);

    const lens = new THREE.CylinderGeometry(0.048, 0.048, 0.018, 16);
    lens.translate(0, 0.092, 0);
    lens.applyMatrix4(mat);
    builder.addGeometry("opticLens", lens);
  }
}

//Crea el modelo independiente de la Etapa de Crucero ajustado a perseverance.md y perseverance.png
export function createCruiseStage(): StageModel {
  const builder = new MaterialGeometryBuilder<SpacecraftMaterialKey>();

  addAnnularStructure(builder);
  addSolarRingDeck(builder);
  addRingInternals(builder);
  addPerimeterThrusters(builder);
  addCruiseInstruments(builder);

  return builder.buildGroup("CruiseStage", getSpacecraftMaterials());
}
