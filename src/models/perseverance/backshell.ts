import * as THREE from "three";
import { MaterialGeometryBuilder } from "./geometryBuilder";
import { getSpacecraftMaterials, type SpacecraftMaterialKey } from "./materials";
import type { StageModel } from "./types";

//Backshell tricónico según perseverance.md y perseverance.png:
//Diámetro base: 4.50 m (radio 2.25 m), altura ~2.09 m (aeroshell completo = 2.90 m)
//Contenedor superior de paracaídas, 8 propulsores DRCS (4 pares) y 6 masas de tungsteno
const WALL = 0.055;

const BACKSHELL_OUTER_PROFILE: THREE.Vector2[] = [
  new THREE.Vector2(2.25, 0.0),
  new THREE.Vector2(2.2, 0.2),
  new THREE.Vector2(1.56, 1.54),
  new THREE.Vector2(0.7, 1.98),
  new THREE.Vector2(0.56, 2.09),
  new THREE.Vector2(0.002, 2.09),
];

const BACKSHELL_INNER_PROFILE: THREE.Vector2[] = [
  new THREE.Vector2(0.002, 2.03),
  new THREE.Vector2(0.54, 2.03),
  new THREE.Vector2(0.66, 1.92),
  new THREE.Vector2(1.5, 1.49),
  new THREE.Vector2(2.14, 0.19),
  new THREE.Vector2(2.19, 0.0),
  new THREE.Vector2(2.25, 0.0),
];

//Crea el modelo independiente del Backshell Tricónico (349 kg)
export function createBackshell(): StageModel {
  const builder = new MaterialGeometryBuilder<SpacecraftMaterialKey>();

  //Carcasa tricónica exterior blanca/térmica e interior hueco oscuro
  builder.addLathe("whitePaint", BACKSHELL_OUTER_PROFILE, 56);
  builder.addLathe("darkTitanium", BACKSHELL_INNER_PROFILE, 56);

  //Aro metálico base y juntas perimetrales de los tres segmentos cónicos
  builder.addTorus("darkTitanium", 2.23, 0.032, 10, 56, 0, 0.02, 0, Math.PI * 0.5, 0, 0);
  builder.addTorus("titanium", 2.2, 0.02, 8, 56, 0, 0.2, 0, Math.PI * 0.5, 0, 0);
  builder.addTorus("titanium", 1.56, 0.024, 8, 48, 0, 1.54, 0, Math.PI * 0.5, 0, 0);

  //Contenedor superior del paracaídas supersónico (mortero en el ápice)
  builder.addCylinder("titanium", 0.52, 0.62, 0.12, 32, 0, 2.04, 0);
  builder.addCylinder("darkTitanium", 0.42, 0.45, 0.06, 28, 0, 2.1, 0);
  builder.addTorus("copperGold", 0.43, 0.016, 8, 28, 0, 2.12, 0, Math.PI * 0.5, 0, 0);

  //4 pares de propulsores DRCS (8 MR-107U) alrededor del perímetro inferior
  for (let i = 0; i < 4; i = (i + 1) | 0) {
    const a = i * Math.PI * 0.5 + Math.PI * 0.25;
    const cosA = Math.cos(a);
    const sinA = Math.sin(a);
    const tangX = -sinA;
    const tangZ = cosA;
    const rPod = 2.02;
    const py = 0.48;

    builder.addBox("aluminumPanel", 0.26, 0.34, 0.46, cosA * rPod, py, sinA * rPod, 0, -a, 0.42);
    builder.addBox("darkTitanium", 0.28, 0.05, 0.48, cosA * rPod, py - 0.14, sinA * rPod, 0, -a, 0.42);

    //Par de toberas MR-107U emergiendo del carenado DRCS
    for (let s = -1; s <= 1; s = (s + 2) | 0) {
      const nx = cosA * (rPod + 0.12) + tangX * (s * 0.13);
      const nz = sinA * (rPod + 0.12) + tangZ * (s * 0.13);
      builder.addCylinder("nozzleMetal", 0.036, 0.052, 0.11, 14, nx, py + 0.02, nz, 0, -a, -1.1);
    }
  }

  //6 alojamientos de masas eyectables de tungsteno (6 x 25 kg) en el faldón inferior
  for (let i = 0; i < 6; i = (i + 1) | 0) {
    const a = (i / 6) * Math.PI * 2;
    const r = 2.13 - WALL * 0.2;
    builder.addBox("darkTitanium", 0.14, 0.24, 0.26, Math.cos(a) * r, 0.24, Math.sin(a) * r, 0, -a, 0.36);
    builder.addBox("accentOrange", 0.03, 0.04, 0.18, Math.cos(a) * (r + 0.06), 0.24, Math.sin(a) * (r + 0.06), 0, -a, 0.36);
  }

  return builder.buildGroup("Backshell", getSpacecraftMaterials());
}
