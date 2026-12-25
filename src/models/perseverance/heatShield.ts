import * as THREE from "three";
import { MaterialGeometryBuilder } from "./geometryBuilder";
import { getSpacecraftMaterials, type SpacecraftMaterialKey } from "./materials";
import type { StageModel } from "./types";

//Escudo térmico PICA según perseverance.md:
//Diámetro máximo: 4.50 m (radio 2.25 m), esfera-cono de 70°, radio de nariz 1.125 m
//9 mecanismos perimetrales (pernos pirotécnicos + resortes de empuje)
const NOSE_RADIUS = 1.125;
const CONE_SLOPE = Math.tan((20 * Math.PI) / 180);
const SHELL_THICKNESS = 0.055;

function buildHeatShieldOuterProfile(): THREE.Vector2[] {
  const pts: THREE.Vector2[] = [];
  const capSteps = 8;
  const maxCapAngle = (20 * Math.PI) / 180;

  for (let i = 0; i <= capSteps; i = (i + 1) | 0) {
    const a = (i / capSteps) * maxCapAngle;
    const r = Math.max(0.002, NOSE_RADIUS * Math.sin(a));
    const y = NOSE_RADIUS * (1 - Math.cos(a));
    pts.push(new THREE.Vector2(r, y));
  }

  const rTan = NOSE_RADIUS * Math.sin(maxCapAngle);
  const yTan = NOSE_RADIUS * (1 - Math.cos(maxCapAngle));
  const rShoulder = 2.18;
  const yShoulder = yTan + (rShoulder - rTan) * CONE_SLOPE;

  pts.push(new THREE.Vector2(1.25, yTan + (1.25 - rTan) * CONE_SLOPE));
  pts.push(new THREE.Vector2(rShoulder, yShoulder));
  pts.push(new THREE.Vector2(2.24, yShoulder + 0.045));
  pts.push(new THREE.Vector2(2.25, yShoulder + 0.088));
  return pts;
}

function buildHeatShieldInnerProfile(): THREE.Vector2[] {
  const outer = buildHeatShieldOuterProfile();
  const inner: THREE.Vector2[] = [];

  //Pared interior regresando desde el borde hacia la nariz para normales hacia adentro
  for (let i = outer.length - 1; i >= 0; i = (i - 1) | 0) {
    const p = outer[i];
    if (p === undefined) {
      continue;
    }
    const insetR = i === outer.length - 1 ? p.x - SHELL_THICKNESS : Math.max(0.002, p.x - 0.03);
    const insetY = i === outer.length - 1 ? p.y : p.y + SHELL_THICKNESS;
    inner.push(new THREE.Vector2(insetR, insetY));
  }
  return inner;
}

//Crea el modelo independiente del Escudo Térmico (PICA, 4.5 m, 440 kg)
export function createHeatShield(): StageModel {
  const builder = new MaterialGeometryBuilder<SpacecraftMaterialKey>();

  const outerPts = buildHeatShieldOuterProfile();
  const innerPts = buildHeatShieldInnerProfile();
  const rimTopY = outerPts[outerPts.length - 1]?.y ?? 0.81;

  //Cara exterior ablativa de losetas PICA y cara interior estructural hueca
  builder.addLathe("picaTiles", outerPts, 56);
  builder.addLathe("warmComposite", innerPts, 56);

  //Aro metálico superior de unión con el backshell
  builder.addTorus("titanium", 2.22, 0.032, 10, 56, 0, rimTopY, 0, Math.PI * 0.5, 0, 0);
  builder.addTorus("darkTitanium", 2.18, 0.022, 8, 56, 0, rimTopY - 0.02, 0, Math.PI * 0.5, 0, 0);

  //9 mecanismos perimetrales de eyección (pernos pirotécnicos + resortes)
  for (let i = 0; i < 9; i = (i + 1) | 0) {
    const a = (i / 9) * Math.PI * 2;
    const cosA = Math.cos(a);
    const sinA = Math.sin(a);
    builder.addBox("darkTitanium", 0.09, 0.08, 0.11, cosA * 2.17, rimTopY - 0.04, sinA * 2.17, 0, -a, 0);
    builder.addCylinder("copperGold", 0.024, 0.024, 0.075, 10, cosA * 2.16, rimTopY + 0.02, sinA * 2.16);
    builder.addBox("accentOrange", 0.035, 0.04, 0.06, cosA * 2.23, rimTopY - 0.03, sinA * 2.23, 0, -a, 0);
  }

  return builder.buildGroup("HeatShield", getSpacecraftMaterials());
}
