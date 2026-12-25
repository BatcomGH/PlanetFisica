import * as THREE from "three";
import { MaterialGeometryBuilder } from "./geometryBuilder";
import { getSpacecraftMaterials, type SpacecraftMaterialKey } from "./materials";
import type { StageModel } from "./types";

//Coordenadas extraídas directamente del modelo oficial NASA (25042_Perseverance.glb) + perseverance.md:
//+Z = frente, +Y = arriba, +X = costado izquierdo del rover, -X = costado derecho (SuperCam)
const WHEEL_RADIUS = 0.2625;
const WHEEL_WIDTH = 0.4;
const WHEEL_GROUSERS = 48;
const WHEEL_SPOKES = 6;
const GROUND_CLEARANCE = 0.6;
const DECK_TOP_Y = 1.134;
const FORK_TOP_Y = 0.575;
const FORK_CLEARANCE_X = WHEEL_WIDTH * 0.5 + 0.055;

//Bisagra real de despliegue del mástil de SuperCam (nodo base/bottom del GLB oficial: [-0.553, 1.21, 0.695])
const MAST_HINGE_X = -0.553;
const MAST_HINGE_Y = 1.215;
const MAST_HINGE_Z = 0.695;
const MAST_STOWED_ANGLE_X = -1.46;

export const ROVER_BRIDLE_DESIGN_ANCHORS: ReadonlyArray<readonly [number, number, number]> = [
  [0, DECK_TOP_Y + 0.05, 0.52],
  [-0.44, DECK_TOP_Y + 0.05, -0.34],
  [0.44, DECK_TOP_Y + 0.05, -0.34],
];

export const ROVER_UMBILICAL_DESIGN_ANCHOR: readonly [number, number, number] = [
  0,
  DECK_TOP_Y + 0.05,
  -0.38,
];

//Centros de las 6 ruedas extraídos de Wheels_objs en 25042_Perseverance.glb (ajustados a ancho 2.70 m)
export const ROVER_WHEEL_DESIGN_CENTERS: ReadonlyArray<readonly [number, number, number]> = [
  [-1.062, WHEEL_RADIUS, 1.075],
  [1.062, WHEEL_RADIUS, 1.075],
  [-1.148, WHEEL_RADIUS, -0.075],
  [1.148, WHEEL_RADIUS, -0.075],
  [-1.062, WHEEL_RADIUS, -1.09],
  [1.062, WHEEL_RADIUS, -1.09],
];

export interface RoverStageModel extends StageModel {
  setMastDeployProgress(progress: number): void;
}

//Añade rueda Ø0.525 m x 0.40 m con 48 garras curvadas y radios curvos de titanio
function addRoverWheel(
  builder: MaterialGeometryBuilder<SpacecraftMaterialKey>,
  cx: number,
  cy: number,
  cz: number,
  sideSign: number,
): void {
  builder.addCylinder(
    "darkTitanium",
    WHEEL_RADIUS - 0.005,
    WHEEL_RADIUS - 0.005,
    WHEEL_WIDTH,
    32,
    cx,
    cy,
    cz,
    0,
    0,
    Math.PI * 0.5,
  );

  const outerRimX = cx + sideSign * (WHEEL_WIDTH * 0.475);
  const innerRimX = cx - sideSign * (WHEEL_WIDTH * 0.475);
  builder.addTorus("titanium", WHEEL_RADIUS - 0.015, 0.014, 8, 32, outerRimX, cy, cz, 0, Math.PI * 0.5, 0);
  builder.addTorus("titanium", WHEEL_RADIUS - 0.015, 0.014, 8, 32, innerRimX, cy, cz, 0, Math.PI * 0.5, 0);
  builder.addTorus("copperGold", WHEEL_RADIUS - 0.028, 0.009, 8, 28, outerRimX - sideSign * 0.015, cy, cz, 0, Math.PI * 0.5, 0);

  builder.addCylinder(
    "carbonBlack",
    WHEEL_RADIUS - 0.036,
    WHEEL_RADIUS - 0.036,
    WHEEL_WIDTH * 0.55,
    24,
    cx,
    cy,
    cz,
    0,
    0,
    Math.PI * 0.5,
  );
  builder.addCylinder(
    "titanium",
    0.078,
    0.078,
    WHEEL_WIDTH * 0.88,
    16,
    cx,
    cy,
    cz,
    0,
    0,
    Math.PI * 0.5,
  );
  builder.addCylinder(
    "copperGold",
    0.048,
    0.048,
    WHEEL_WIDTH * 0.96,
    14,
    cx,
    cy,
    cz,
    0,
    0,
    Math.PI * 0.5,
  );

  const grouserR = WHEEL_RADIUS;
  const halfSpan = WHEEL_WIDTH * 0.235;
  const segW = WHEEL_WIDTH * 0.47;
  for (let i = 0; i < WHEEL_GROUSERS; i = (i + 1) | 0) {
    const a = (i / WHEEL_GROUSERS) * Math.PI * 2;
    const gy = cy + Math.cos(a) * grouserR;
    const gz = cz + Math.sin(a) * grouserR;
    builder.addBox("titanium", segW, 0.009, 0.008, cx - halfSpan, gy, gz, a, 0.09, 0);
    builder.addBox("titanium", segW, 0.009, 0.008, cx + halfSpan, gy, gz, a, -0.09, 0);
  }

  const spokeX = cx + sideSign * (WHEEL_WIDTH * 0.34);
  for (let i = 0; i < WHEEL_SPOKES; i = (i + 1) | 0) {
    const a0 = (i / WHEEL_SPOKES) * Math.PI * 2;
    const aMid = a0 + 0.34;
    const a1 = a0 + 0.56;
    const y0 = cy + Math.cos(a0) * 0.074;
    const z0 = cz + Math.sin(a0) * 0.074;
    const yMid = cy + Math.cos(aMid) * 0.165;
    const zMid = cz + Math.sin(aMid) * 0.165;
    const y1 = cy + Math.cos(a1) * (WHEEL_RADIUS - 0.025);
    const z1 = cz + Math.sin(a1) * (WHEEL_RADIUS - 0.025);

    builder.addTubeSegment("titanium", spokeX, y0, z0, spokeX, yMid, zMid, 0.011, 8);
    builder.addTubeSegment("titanium", spokeX, yMid, zMid, spokeX, y1, z1, 0.011, 8);
  }
}

//Horquilla interior en L librando el neumático por dentro hasta el eje central
function addInboardWheelFork(
  builder: MaterialGeometryBuilder<SpacecraftMaterialKey>,
  wx: number,
  wz: number,
  side: number,
  steerable: boolean,
): number {
  const inboardX = wx - side * FORK_CLEARANCE_X;

  builder.addTubeSegment("darkTitanium", inboardX, WHEEL_RADIUS, wz, wx, WHEEL_RADIUS, wz, 0.032, 12);
  builder.addCylinder("titanium", 0.052, 0.052, 0.08, 14, inboardX, WHEEL_RADIUS, wz, 0, 0, Math.PI * 0.5);

  builder.addTubeSegment("darkTitanium", inboardX, WHEEL_RADIUS, wz, inboardX, FORK_TOP_Y, wz, 0.028, 10);
  builder.addSphere("titanium", 0.04, 12, 10, inboardX, FORK_TOP_Y, wz);

  if (steerable) {
    builder.addTubeSegment("darkTitanium", inboardX, FORK_TOP_Y, wz, wx, FORK_TOP_Y, wz, 0.028, 10);
    builder.addCylinder("darkTitanium", 0.068, 0.068, 0.13, 16, wx, FORK_TOP_Y + 0.065, wz);
    builder.addCylinder("copperGold", 0.072, 0.072, 0.026, 16, wx, FORK_TOP_Y + 0.01, wz);
  } else {
    builder.addCylinder("darkTitanium", 0.048, 0.048, 0.075, 14, inboardX, FORK_TOP_Y + 0.025, wz);
  }

  return inboardX;
}

//Suspensión Rocker-Bogie en titanio oscuro (gunmetal) según nodo suspension del GLB oficial
function addRockerBogieSide(
  builder: MaterialGeometryBuilder<SpacecraftMaterialKey>,
  side: number,
): void {
  const fx = side * 1.062;
  const mx = side * 1.148;
  const rx = side * 1.062;

  const fz = 1.075;
  const mz = -0.075;
  const rz = -1.09;

  addRoverWheel(builder, fx, WHEEL_RADIUS, fz, side);
  addRoverWheel(builder, mx, WHEEL_RADIUS, mz, side);
  addRoverWheel(builder, rx, WHEEL_RADIUS, rz, side);

  addInboardWheelFork(builder, fx, fz, side, true);
  const midInboardX = addInboardWheelFork(builder, mx, mz, side, false);
  addInboardWheelFork(builder, rx, rz, side, true);

  //Pivote principal del rocker acoplado al chasis (altura ~0.92 m en el GLB)
  const pivotWallX = side * 0.62;
  const pivotX = side * 0.76;
  const pivotY = 0.92;
  const pivotZ = -0.18;
  builder.addTubeSegment("darkTitanium", pivotWallX, pivotY, pivotZ, pivotX, pivotY, pivotZ, 0.062, 16);
  builder.addCylinder("copperGold", 0.048, 0.048, 0.05, 14, pivotX + side * 0.015, pivotY, pivotZ, 0, 0, Math.PI * 0.5);

  //Brazo Rocker trasero arqueado hacia el actuador de dirección posterior
  const rearElbowX = side * 0.95;
  const rearElbowY = 0.94;
  const rearElbowZ = -0.74;
  const rearTargetY = FORK_TOP_Y + 0.095;
  builder.addTubeSegment("darkTitanium", pivotX, pivotY, pivotZ, rearElbowX, rearElbowY, rearElbowZ, 0.036, 12);
  builder.addTubeSegment("darkTitanium", rearElbowX, rearElbowY, rearElbowZ, rx, rearTargetY, rz, 0.034, 12);
  builder.addSphere("titanium", 0.044, 12, 10, rearElbowX, rearElbowY, rearElbowZ);
  builder.addTubeSegment(
    "titanium",
    (pivotX + rearElbowX) * 0.5,
    (pivotY + rearElbowY) * 0.5,
    (pivotZ + rearElbowZ) * 0.5,
    (rearElbowX + rx) * 0.5,
    (rearElbowY + rearTargetY) * 0.5,
    (rearElbowZ + rz) * 0.5,
    0.018,
    8,
  );

  //Brazo delantero del rocker hacia el pivote del bogie delantero/central
  const bogieX = side * 0.9;
  const bogieY = 0.79;
  const bogieZ = 0.46;
  builder.addTubeSegment("darkTitanium", pivotX, pivotY, pivotZ, bogieX, bogieY, bogieZ, 0.036, 12);
  builder.addCylinder("titanium", 0.062, 0.062, 0.12, 14, bogieX, bogieY, bogieZ, 0, 0, Math.PI * 0.5);

  //Brazos del Bogie hacia la rueda delantera y la horquilla interior de la rueda central
  const frontTargetY = FORK_TOP_Y + 0.095;
  const midTargetY = FORK_TOP_Y + 0.03;
  builder.addTubeSegment("darkTitanium", bogieX, bogieY, bogieZ, fx, frontTargetY, fz, 0.032, 12);
  builder.addTubeSegment("darkTitanium", bogieX, bogieY, bogieZ, midInboardX, midTargetY, mz, 0.032, 12);
  builder.addTubeSegment(
    "titanium",
    (bogieX + fx) * 0.5,
    (bogieY + frontTargetY) * 0.5,
    (bogieZ + fz) * 0.5,
    (bogieX + midInboardX) * 0.5,
    (bogieY + midTargetY) * 0.5,
    (bogieZ + mz) * 0.5,
    0.016,
    8,
  );

  //Biela del diferencial superior conectada exactamente sobre el brazo delantero del rocker
  const diffZ = 0.02;
  const t = (diffZ - pivotZ) / (bogieZ - pivotZ);
  const attachX = pivotX + t * (bogieX - pivotX);
  const attachY = pivotY + t * (bogieY - pivotY);
  builder.addSphere("titanium", 0.034, 10, 8, attachX, attachY, diffZ);
  builder.addTubeSegment("titanium", attachX, attachY, diffZ, side * 0.64, DECK_TOP_Y + 0.055, diffZ, 0.018, 8);
}

//Chasis WEB con proporciones exactas de los nodos Body, lab, hazcams, RIMFAX e Ingenuity del GLB
function addRoverChassis(builder: MaterialGeometryBuilder<SpacecraftMaterialKey>): void {
  //Bandeja inferior en y = 0.60 m (despeje exacto) y casco principal hasta cubierta en y = 1.134 m
  builder.addBox("goldMli", 1.12, 0.12, 1.56, 0, GROUND_CLEARANCE + 0.06, -0.06);
  builder.addBox("whitePaint", 1.26, 0.4, 1.68, 0, 0.91, -0.06);

  //Salientes laterales estructurales del chasis (ancho Body ~1.36 m en el GLB)
  for (let s = -1; s <= 1; s = (s + 2) | 0) {
    builder.addBox("whitePaint", 0.08, 0.34, 1.38, s * 0.66, 0.93, -0.05);
    builder.addBox("goldMli", 0.03, 0.18, 1.22, s * 0.702, 0.88, -0.05);
    builder.addBox("darkTitanium", 0.045, 0.035, 1.58, s * 0.66, DECK_TOP_Y - 0.015, -0.05);
    for (let r = 0; r < 5; r = (r + 1) | 0) {
      builder.addBox("titanium", 0.025, 0.12, 0.05, s * 0.705, 0.98, -0.48 + r * 0.22);
    }
  }

  //Frente del chasis, módulo central de muestreo (nodo lab) y Hazcams frontales bajas
  builder.addBox("whitePaint", 1.04, 0.36, 0.24, 0, 0.9, 0.86);
  builder.addBox("warmWhiteDeck", 0.74, 0.22, 0.68, -0.014, DECK_TOP_Y + 0.11, 0.46);
  builder.addBox("darkTitanium", 0.42, 0.14, 0.16, -0.077, 0.75, 0.96);
  builder.addBox("titanium", 0.41, 0.05, 0.1, -0.077, 0.67, 0.95);
  for (let s = -1; s <= 1; s = (s + 2) | 0) {
    builder.addCylinder("opticLens", 0.022, 0.022, 0.024, 12, -0.077 + s * 0.11, 0.75, 1.04, Math.PI * 0.5, 0, 0);
  }

  //Mamparo trasero, Hazcams traseras en esquinas y radar RIMFAX (nodos 3, 4, 5 y 35 del GLB)
  builder.addBox("whitePaint", 1.08, 0.38, 0.22, 0, 0.91, -0.96);
  builder.addBox("darkTitanium", 0.58, 0.18, 0.18, 0, 0.78, -1.03);
  for (let s = -1; s <= 1; s = (s + 2) | 0) {
    builder.addBox("darkTitanium", 0.16, 0.17, 0.16, s * 0.46, 0.8, -1.06);
    builder.addCylinder("opticLens", 0.02, 0.02, 0.022, 12, s * 0.46, 0.8, -1.14, Math.PI * 0.5, 0, 0);
  }

  //Cubierta superior de equipos (RED en y = 1.134 m) y barra diferencial (gray_krinkle en z = 0.02 m)
  builder.addBox("warmWhiteDeck", 1.32, 0.048, 1.76, 0, DECK_TOP_Y - 0.02, -0.06);
  builder.addCylinder("darkTitanium", 0.095, 0.11, 0.075, 16, 0, DECK_TOP_Y + 0.038, 0.02);
  builder.addBox("darkTitanium", 1.3, 0.038, 0.055, 0, DECK_TOP_Y + 0.055, 0.02);
  builder.addTubeSegment("aluminumPanel", 0, DECK_TOP_Y + 0.045, 0.02, -0.44, DECK_TOP_Y + 0.03, -0.42, 0.018, 8);
  builder.addTubeSegment("aluminumPanel", 0, DECK_TOP_Y + 0.045, 0.02, 0.44, DECK_TOP_Y + 0.03, -0.42, 0.018, 8);

  //Pedestal fijo del mástil de SuperCam en el frente-derecho (nodos base 48 y bottom.001 49: [-0.563, 1.211, 0.72])
  builder.addBox("darkTitanium", 0.24, 0.13, 0.21, -0.555, DECK_TOP_Y + 0.06, 0.7);
  builder.addCylinder("goldMli", 0.078, 0.088, 0.16, 16, -0.504, DECK_TOP_Y + 0.08, 0.51);

  //Tres anclajes triangulares en cubierta para las bridas del Skycrane
  for (let i = 0; i < ROVER_BRIDLE_DESIGN_ANCHORS.length; i = (i + 1) | 0) {
    const a = ROVER_BRIDLE_DESIGN_ANCHORS[i];
    if (a !== undefined) {
      builder.addCylinder("copperGold", 0.032, 0.04, 0.05, 12, a[0], a[1] - 0.02, a[2]);
    }
  }

  //Caja trasera-derecha de aviónica (nodo box 64: [-0.419, 1.272, -0.493]) y chip de nombres (nodo 36)
  builder.addBox("whitePaint", 0.36, 0.24, 0.34, -0.41, DECK_TOP_Y + 0.12, -0.49);
  builder.addBox("goldMli", 0.22, 0.13, 0.17, 0.28, DECK_TOP_Y + 0.065, 0.08);
  builder.addBox("titanium", 0.2, 0.04, 0.08, 0, DECK_TOP_Y + 0.22, -0.88);

  //Helicóptero Ingenuity alojado bajo el vientre (nodos arm_01/arm_02 en z ≈ -0.23)
  const ingY = GROUND_CLEARANCE + 0.035;
  const ingZ = -0.18;
  builder.addBox("goldMli", 0.18, 0.13, 0.16, 0, ingY + 0.03, ingZ);
  builder.addBox("solarArray", 0.25, 0.014, 0.14, 0, ingY + 0.1, ingZ);
  builder.addBox("carbonBlack", 0.86, 0.01, 0.055, 0, ingY + 0.005, ingZ, 0, 0.2, 0);
  builder.addBox("carbonBlack", 0.86, 0.01, 0.055, 0, ingY + 0.022, ingZ, 0, -0.2, 0);
  for (let i = 0; i < 4; i = (i + 1) | 0) {
    const a = i * Math.PI * 0.5 + Math.PI * 0.25;
    builder.addTubeSegment(
      "carbonBlack",
      Math.cos(a) * 0.07,
      ingY + 0.035,
      ingZ + Math.sin(a) * 0.07,
      Math.cos(a) * 0.25,
      ingY + 0.005,
      ingZ + Math.sin(a) * 0.25,
      0.007,
      6,
    );
  }
}

//Construye el mástil articulado de SuperCam con la geometría y posición exacta del GLB oficial NASA
function buildArticulatedSuperCamMast(): THREE.Group {
  const builder = new MaterialGeometryBuilder<SpacecraftMaterialKey>();

  //Coordenadas relativas a la bisagra MAST_HINGE (-0.553, 1.215, 0.695) en pose vertical desplegada:
  //Columna inferior (nodo bottom 41: y = 1.215 a 1.691) y collarín central (bottom.003 en y = 1.50)
  builder.addCylinder("whitePaint", 0.054, 0.06, 0.48, 18, 0, 0.24, 0);
  builder.addCylinder("darkTitanium", 0.074, 0.074, 0.095, 16, 0, 0.285, -0.005);

  //Sensores meteorológicos de viento MEDA (nodos bottom.002 en y=1.601 y probe.001 hacia -X)
  builder.addTubeSegment("aluminumPanel", -0.04, 0.386, 0.01, -0.14, 0.386, 0.19, 0.018, 10);
  builder.addCylinder("darkTitanium", 0.022, 0.022, 0.06, 10, -0.14, 0.386, 0.2, Math.PI * 0.5, 0, 0);
  builder.addTubeSegment("aluminumPanel", -0.05, 0.385, -0.04, -0.28, 0.385, -0.18, 0.018, 10);
  builder.addCylinder("darkTitanium", 0.022, 0.022, 0.065, 10, -0.28, 0.385, -0.18, 0, 0, Math.PI * 0.5);

  //Cuello superior de azimut/elevación (nodo top 40: y = 1.691 a 1.92)
  builder.addCylinder("goldMli", 0.068, 0.072, 0.21, 18, -0.015, 0.58, 0.015);
  builder.addCylinder("darkTitanium", 0.076, 0.076, 0.045, 16, -0.015, 0.69, 0.015);

  //Cabeza oficial asimétrica en dos niveles (nodo head 46: y = 1.91 a 2.225):
  //Nivel inferior ancho (0.51 m) para Mastcam-Z interiores (43) y NavCams exteriores (45) en y = 1.973
  const barY = 1.973 - MAST_HINGE_Y;
  const barZ = 0.715 - MAST_HINGE_Z;
  builder.addBox("whitePaint", 0.51, 0.115, 0.22, 0, barY, barZ);
  builder.addBox("darkTitanium", 0.52, 0.022, 0.23, 0, barY - 0.058, barZ);

  for (let s = -1; s <= 1; s = (s + 2) | 0) {
    //Cámaras zoom Mastcam-Z (par interior)
    builder.addBox("darkTitanium", 0.082, 0.078, 0.065, s * 0.105, barY + 0.002, barZ + 0.11);
    builder.addCylinder("opticLens", 0.026, 0.026, 0.02, 16, s * 0.105, barY + 0.002, barZ + 0.142, Math.PI * 0.5, 0, 0);

    //Cámaras estéreo NavCams (par exterior en las alas laterales de la cabeza)
    builder.addBox("darkTitanium", 0.062, 0.056, 0.048, s * 0.21, barY, barZ + 0.095);
    builder.addCylinder("opticLens", 0.018, 0.018, 0.018, 14, s * 0.21, barY, barZ + 0.12, Math.PI * 0.5, 0, 0);
  }

  //Nivel superior desplazado hacia adentro (+X: x = -0.445 -> offset +0.108 m) con el gran ojo SuperCam (nodo lens 42)
  const scX = -0.445 - MAST_HINGE_X;
  const scY = 2.125 - MAST_HINGE_Y;
  const scZ = 0.71 - MAST_HINGE_Z;
  builder.addBox("whitePaint", 0.27, 0.2, 0.25, scX, scY, scZ);
  builder.addBox("warmWhiteDeck", 0.285, 0.026, 0.265, scX, scY + 0.1, scZ);
  builder.addBox("accentOrange", 0.024, 0.05, 0.13, scX - 0.138, scY, scZ);

  //Telescopio circular de SuperCam (Ø0.15 m en [-0.445, 2.136, 0.781]) + micrófono
  const lensY = 2.136 - MAST_HINGE_Y;
  const lensZ = 0.781 - MAST_HINGE_Z;
  builder.addCylinder("titanium", 0.074, 0.076, 0.06, 24, scX, lensY, lensZ + 0.035, Math.PI * 0.5, 0, 0);
  builder.addCylinder("carbonBlack", 0.06, 0.06, 0.064, 22, scX, lensY, lensZ + 0.038, Math.PI * 0.5, 0, 0);
  builder.addCylinder("opticLens", 0.05, 0.05, 0.016, 22, scX, lensY, lensZ + 0.066, Math.PI * 0.5, 0, 0);
  builder.addCylinder("darkTitanium", 0.012, 0.012, 0.03, 10, scX - 0.095, lensY - 0.04, lensZ + 0.055, Math.PI * 0.5, 0, 0);

  const built = builder.buildGroup("SuperCamMast", getSpacecraftMaterials());
  const pivot = new THREE.Group();
  pivot.name = "SuperCamMastPivot";

  //Restaura el origen exacto en la bisagra MAST_HINGE deshaciendo el centrado automático de buildGroup
  for (let i = 0; i < built.root.children.length; i = (i + 1) | 0) {
    const child = built.root.children[i];
    if (child instanceof THREE.Mesh) {
      child.geometry.translate(
        built.centerOffset[0],
        built.centerOffset[1],
        built.centerOffset[2],
      );
      child.geometry.computeBoundingSphere();
    }
  }
  while (built.root.children.length > 0) {
    const first = built.root.children[0];
    if (first !== undefined) {
      pivot.add(first);
    }
  }
  pivot.matrixAutoUpdate = false;
  return pivot;
}

//Brazo robótico de 5 DOF montado en el frente-izquierdo (+X: nodos arm.001 y arm.003 del GLB oficial)
function addStowedRoboticArm(builder: MaterialGeometryBuilder<SpacecraftMaterialKey>): void {
  //Base del hombro en [+0.43, 0.96, +1.04] según nodos arm.001/arm.003
  const sx = 0.43;
  const sy = 0.94;
  const sz = 1.01;
  builder.addBox("darkTitanium", 0.24, 0.26, 0.24, 0.418, 1.01, 0.98);
  builder.addCylinder("titanium", 0.082, 0.088, 0.15, 16, sx, sy, sz + 0.06);
  builder.addCylinder("goldMli", 0.072, 0.072, 0.11, 16, sx, sy - 0.1, sz + 0.1);

  //Tramo superior plegado transversalmente hacia el frente-derecho (-X)
  const ex = -0.36;
  const ey = 0.95;
  const ez = 1.15;
  builder.addTubeSegment("whitePaint", sx, sy - 0.06, sz + 0.1, ex, ey, ez, 0.036, 12);
  builder.addTubeSegment("carbonBlack", sx, sy - 0.02, sz + 0.11, ex, ey + 0.04, ez, 0.013, 8);
  builder.addCylinder("darkTitanium", 0.066, 0.066, 0.13, 16, ex, ey, ez);
  builder.addCylinder("copperGold", 0.07, 0.07, 0.026, 16, ex, ey, ez);

  //Antebrazo regresando hacia el centro-izquierdo frontal
  const wx = 0.26;
  const wy = 0.91;
  const wz = 1.24;
  builder.addTubeSegment("whitePaint", ex, ey, ez, wx, wy, wz, 0.032, 12);
  builder.addTubeSegment("carbonBlack", ex, ey + 0.038, ez, wx, wy + 0.038, wz, 0.011, 8);
  builder.addCylinder("darkTitanium", 0.06, 0.06, 0.11, 16, wx, wy, wz);

  //Torreta de instrumentos (corring_drill, PIXL, WATSON) alojada en el soporte frontal
  const tx = 0.04;
  const ty = 0.9;
  const tz = 1.28;
  builder.addTubeSegment("titanium", wx, wy, wz, tx, ty, tz, 0.028, 10);
  builder.addTorus("titanium", 0.135, 0.02, 10, 20, tx, ty, tz, 0, -0.15, 0);
  builder.addBox("goldMli", 0.17, 0.15, 0.15, tx, ty, tz);
  builder.addCylinder("darkTitanium", 0.052, 0.048, 0.23, 16, tx - 0.1, ty - 0.05, tz + 0.04, 0, 0, 0.35);
  builder.addCylinder("titanium", 0.016, 0.012, 0.12, 12, tx - 0.16, ty - 0.16, tz + 0.04, 0, 0, 0.35);
  builder.addBox("whitePaint", 0.13, 0.11, 0.12, tx + 0.12, ty + 0.05, tz + 0.04);
  builder.addCylinder("opticLens", 0.026, 0.026, 0.02, 14, tx + 0.12, ty + 0.05, tz + 0.11, Math.PI * 0.5, 0, 0);

  //Soporte y objetivo de calibración frontal-derecho (nodos 61 y 63: [-0.48, 0.84, 1.10])
  builder.addBox("titanium", 0.14, 0.18, 0.2, -0.47, 0.82, 1.04);
  builder.addBox("whitePaint", 0.13, 0.055, 0.03, -0.48, 0.89, 1.14);
}

//MMRTG posterior según nodo rtg (28) del GLB oficial: inclinado hacia arriba con placas laterales
function addMmrtg(builder: MaterialGeometryBuilder<SpacecraftMaterialKey>): void {
  const baseY = 0.99;
  const baseZ = -0.88;
  const tilt = -0.36;
  const dirY = Math.sin(-tilt);
  const dirZ = -Math.cos(tilt);
  const len = 0.66;
  const midY = baseY + dirY * (len * 0.5);
  const midZ = baseZ + dirZ * (len * 0.5);
  const coreRx = -Math.PI * 0.5 - tilt;

  //Placas estructurales laterales de protección trasera del RTG visibles en el GLB
  for (let s = -1; s <= 1; s = (s + 2) | 0) {
    builder.addBox("aluminumPanel", 0.035, 0.36, 0.28, s * 0.46, 0.98, -1.04, -0.2, 0, 0);
  }
  builder.addBox("darkTitanium", 0.4, 0.26, 0.16, 0, 0.98, -0.94);
  builder.addCylinder(
    "goldMli",
    0.19,
    0.205,
    0.11,
    18,
    0,
    baseY + dirY * 0.04,
    baseZ + dirZ * 0.04,
    coreRx,
    0,
    0,
  );

  builder.addCylinder("carbonBlack", 0.165, 0.175, len, 20, 0, midY, midZ, coreRx, 0, 0);
  builder.addCylinder(
    "copperGold",
    0.145,
    0.165,
    0.055,
    18,
    0,
    baseY + dirY * (len + 0.01),
    baseZ + dirZ * (len + 0.01),
    coreRx,
    0,
    0,
  );

  //8 aletas blancas con diámetro exterior exacto 0.64 m y líneas de enfriamiento
  const finCount = 8;
  const sinT = Math.sin(-tilt);
  const cosT = Math.cos(tilt);
  const finRadialLen = 0.16;
  const finCenterR = 0.32 - finRadialLen * 0.5;
  for (let i = 0; i < finCount; i = (i + 1) | 0) {
    const a = (i / finCount) * Math.PI * 2;
    const fx = Math.cos(a) * finCenterR;
    const localY = Math.sin(a) * finCenterR;
    const fy = midY + localY * cosT;
    const fz = midZ + localY * sinT;
    builder.addBox("whitePaint", finRadialLen, 0.02, len * 0.94, fx, fy, fz, -tilt, 0, a);
  }

  for (let s = -1; s <= 1; s = (s + 2) | 0) {
    builder.addTubeSegment("copperGold", s * 0.2, 1.08, -1.06, s * 0.26, DECK_TOP_Y + 0.04, -0.8, 0.016, 8);
    builder.addTubeSegment("titanium", s * 0.26, DECK_TOP_Y + 0.04, -0.8, s * 0.24, DECK_TOP_Y + 0.03, -0.56, 0.016, 8);
  }
}

//Antenas en sus cuadrantes exactos del GLB oficial: HGA y LGA en +X (izq.), UHF en -X (der.)
function addDeckAntennas(builder: MaterialGeometryBuilder<SpacecraftMaterialKey>): void {
  //Antena de alta ganancia HGA (nodo antenna_hg 30: [+0.418, 1.284, -0.394])
  const hgaX = 0.418;
  const hgaZ = -0.394;
  builder.addCylinder("darkTitanium", 0.055, 0.068, 0.08, 14, hgaX, DECK_TOP_Y + 0.04, hgaZ);
  builder.addTubeSegment("titanium", hgaX, DECK_TOP_Y + 0.07, hgaZ, hgaX + 0.02, DECK_TOP_Y + 0.2, hgaZ - 0.02, 0.022, 10);
  builder.addCylinder(
    "whitePaint",
    0.18,
    0.18,
    0.026,
    6,
    hgaX + 0.02,
    DECK_TOP_Y + 0.25,
    hgaZ - 0.03,
    -0.25,
    -0.2,
    -0.12,
  );
  builder.addCylinder(
    "copperGold",
    0.16,
    0.16,
    0.03,
    6,
    hgaX + 0.02,
    DECK_TOP_Y + 0.252,
    hgaZ - 0.03,
    -0.25,
    -0.2,
    -0.12,
  );

  //Antena de baja ganancia LGA (nodo antenna_lg 31: [+0.495, 1.509, -0.939])
  builder.addCylinder("titanium", 0.02, 0.026, 0.24, 12, 0.48, DECK_TOP_Y + 0.14, -0.88);
  builder.addCylinder("whitePaint", 0.034, 0.026, 0.07, 14, 0.48, DECK_TOP_Y + 0.29, -0.88);

  //Antena UHF helicoidal negra en esquina trasera-derecha (nodo antenna_uhf 29: [-0.505, 1.64, -1.083])
  const uhfX = -0.49;
  const uhfZ = -0.96;
  builder.addCylinder("titanium", 0.055, 0.068, 0.1, 14, uhfX, DECK_TOP_Y + 0.06, uhfZ);
  builder.addCylinder("carbonBlack", 0.075, 0.075, 0.34, 18, uhfX, DECK_TOP_Y + 0.28, uhfZ);
  builder.addCylinder("darkTitanium", 0.078, 0.078, 0.026, 18, uhfX, DECK_TOP_Y + 0.45, uhfZ);
}

//Crea el Rover Perseverance alineado al GLB oficial NASA con mástil articulado
export function createPerseveranceRover(initialStowedMast = true): RoverStageModel {
  const builder = new MaterialGeometryBuilder<SpacecraftMaterialKey>();

  addRoverChassis(builder);
  addRockerBogieSide(builder, -1);
  addRockerBogieSide(builder, 1);
  addStowedRoboticArm(builder);
  addMmrtg(builder);
  addDeckAntennas(builder);

  const baseStage = builder.buildGroup("RoverPerseverance", getSpacecraftMaterials());
  const mastPivot = buildArticulatedSuperCamMast();

  mastPivot.position.set(
    MAST_HINGE_X - baseStage.centerOffset[0],
    MAST_HINGE_Y - baseStage.centerOffset[1],
    MAST_HINGE_Z - baseStage.centerOffset[2],
  );

  const setMastDeployProgress = (progress: number): void => {
    const clamped = progress < 0 ? 0 : progress > 1 ? 1 : progress;
    //Suavizado cúbico entre plegado (-83.6° hacia atrás sobre cubierta) y vertical exacto NASA (0°)
    const smooth = clamped * clamped * (3 - 2 * clamped);
    mastPivot.rotation.set(MAST_STOWED_ANGLE_X * (1 - smooth), 0, 0);
    mastPivot.updateMatrix();
  };

  setMastDeployProgress(initialStowedMast ? 0 : 1);
  baseStage.root.add(mastPivot);

  return {
    root: baseStage.root,
    halfExtents: baseStage.halfExtents,
    centerOffset: baseStage.centerOffset,
    setMastDeployProgress,
  };
}
