import RAPIER from "@dimforge/rapier3d-compat";
import * as THREE from "three";
import { sampleMarsWorldY, type MarsTerrainAsset } from "../mars/marsTerrain";
import { createBackshell } from "../models/perseverance/backshell";
import { createCruiseStage } from "../models/perseverance/cruiseStage";
import { createHeatShield } from "../models/perseverance/heatShield";
import { createPerseveranceRover } from "../models/perseverance/rover";
import { createSkyCrane } from "../models/perseverance/skyCrane";
import {
  computeMarsGravityAGL,
  JEZERO_LANDING_RADIUS,
  MARS_G0,
  MARS_RADIUS_MEAN,
  MARS_REGOLITH_FRICTION,
  MARS_REGOLITH_RESTITUTION,
  sampleMarsAtmosphereAGL,
  type MarsAtmoSample,
} from "./marsEnvironment";
import { ensureRapierInit } from "./studioPhysics";

const FIXED_DT = 1 / 120;
const MAX_FRAME_DELTA = 0.1;

//Altitud inicial exacta de la Interfaz de Entrada (125 km sobre Octavia E. Butler, escala 1:1)
export const ENTRY_DROP_ALTITUDE_M = 125000;

//Masa total del vehículo Mars 2020 integrado según perseverance.md (kg)
const INTEGRATED_TOTAL_MASS = 4123;
const INTEGRATED_COM_Y = 1.46;

const SCRATCH_FORCE = { x: 0, y: 0, z: 0 };
const SCRATCH_ATMO_TELEMETRY: MarsAtmoSample = {
  temperatureK: 235,
  pressurePa: 724,
  densityKgM3: 0.01614,
  speedOfSound: 245,
  dynamicViscosity: 1.2e-5,
  windEastMs: 0,
  windNorthMs: 0,
};
const RAD2DEG = 180 / Math.PI;

export interface MarsTelemetrySnapshot {
  altitudeAgl: number;
  altitudeMola: number;
  relSpeed: number;
  horizontalSpeed: number;
  verticalSpeed: number;
  mach: number;
  tiltDeg: number;
  gravityMs2: number;
}

//Ensambla las 5 etapas independientes en un único cuerpo rígido integrado (escala 1:1)
export function createIntegratedPerseverance(): THREE.Group {
  const root = new THREE.Group();
  root.name = "IntegratedPerseverance";
  root.matrixAutoUpdate = false;

  const heatShield = createHeatShield();
  const backshell = createBackshell();
  const cruise = createCruiseStage();
  const skyCrane = createSkyCrane();
  const rover = createPerseveranceRover(true);

  const placements: ReadonlyArray<readonly [THREE.Group, number, number, number]> = [
    [heatShield.root, 0, heatShield.centerOffset[1] - INTEGRATED_COM_Y, 0],
    [backshell.root, 0, 0.81 + backshell.centerOffset[1] - INTEGRATED_COM_Y, 0],
    [cruise.root, 0, 2.42 + cruise.centerOffset[1] - INTEGRATED_COM_Y, 0],
    [skyCrane.root, 0, 1.0 + skyCrane.centerOffset[1] - INTEGRATED_COM_Y, 0],
    [
      rover.root,
      rover.centerOffset[0],
      0.65 + rover.centerOffset[1] - INTEGRATED_COM_Y,
      rover.centerOffset[2],
    ],
  ];

  for (let i = 0; i < placements.length; i = (i + 1) | 0) {
    const entry = placements[i];
    if (entry === undefined) {
      continue;
    }
    const child = entry[0];
    child.position.set(entry[1], entry[2], entry[3]);
    child.matrixAutoUpdate = false;
    child.updateMatrix();
    root.add(child);
  }

  return root;
}

function buildIntegratedCapsuleHullPoints(): Float32Array {
  const rings: ReadonlyArray<readonly [number, number]> = [
    [0.42, 0.08 - INTEGRATED_COM_Y],
    [2.24, 0.81 - INTEGRATED_COM_Y],
    [2.2, 1.01 - INTEGRATED_COM_Y],
    [2.22, 2.46 - INTEGRATED_COM_Y],
    [2.22, 3.14 - INTEGRATED_COM_Y],
  ];
  const segments = 16;
  const totalVerts = 2 + rings.length * segments;
  const pts = new Float32Array(totalVerts * 3);
  let ptr = 0;

  pts[ptr++] = 0;
  pts[ptr++] = -INTEGRATED_COM_Y;
  pts[ptr++] = 0;

  pts[ptr++] = 0;
  pts[ptr++] = 3.16 - INTEGRATED_COM_Y;
  pts[ptr++] = 0;

  for (let r = 0; r < rings.length; r = (r + 1) | 0) {
    const ring = rings[r];
    if (ring === undefined) {
      continue;
    }
    const radius = ring[0];
    const y = ring[1];
    for (let s = 0; s < segments; s = (s + 1) | 0) {
      const a = (s / segments) * Math.PI * 2;
      pts[ptr++] = Math.cos(a) * radius;
      pts[ptr++] = y;
      pts[ptr++] = Math.sin(a) * radius;
    }
  }
  return pts;
}

export class MarsFreeFallSimulation {
  private readonly world: RAPIER.World;
  private readonly craftRoot: THREE.Group;
  private readonly craftBody: RAPIER.RigidBody;

  private readonly prevPos = new THREE.Vector3();
  private readonly currPos = new THREE.Vector3();
  private readonly interpPos = new THREE.Vector3();
  private readonly prevQuat = new THREE.Quaternion();
  private readonly currQuat = new THREE.Quaternion();

  private accumulator = 0;

  constructor(craftRoot: THREE.Group, terrain: MarsTerrainAsset) {
    this.world = new RAPIER.World({ x: 0, y: -MARS_G0, z: 0 });
    this.world.integrationParameters.dt = FIXED_DT;
    //Amplía el límite interno de velocidad de Rapier hasta 1600 m/s preservando tolerancia milimétrica
    this.world.integrationParameters.lengthUnit = 4.0;
    this.world.integrationParameters.normalizedAllowedLinearError = 0.00025;
    this.world.integrationParameters.normalizedPredictionDistance = 0.0005;
    this.world.integrationParameters.maxCcdSubsteps = 4;

    this.craftRoot = craftRoot;

    //Colisionador heightfield 1:1 exacto de la Formación Máaz en Octavia E. Butler
    const groundColliderDesc = RAPIER.ColliderDesc.heightfield(
      terrain.coreSegments,
      terrain.coreSegments,
      terrain.rapierHeights,
      { x: terrain.coreSize, y: 1, z: terrain.coreSize },
    )
      .setFriction(MARS_REGOLITH_FRICTION)
      .setRestitution(MARS_REGOLITH_RESTITUTION);
    this.world.createCollider(groundColliderDesc);

    //Caída libre pura iniciando exactamente a 125,000 m sobre Octavia E. Butler (0, 0)
    const groundY = sampleMarsWorldY(0, 0);
    const startY = groundY + ENTRY_DROP_ALTITUDE_M;

    const initQuat = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.18, 0.35, 0.1));
    this.craftBody = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(0, startY, 0)
        .setRotation({ x: initQuat.x, y: initQuat.y, z: initQuat.z, w: initQuat.w })
        .setAngvel({ x: 0.02, y: 0.06, z: -0.02 })
        .setLinearDamping(0)
        .setAngularDamping(0.01)
        .setCanSleep(false)
        .setCcdEnabled(true),
    );

    const hullDesc = RAPIER.ColliderDesc.convexHull(buildIntegratedCapsuleHullPoints());
    if (hullDesc !== null) {
      hullDesc
        .setMass(INTEGRATED_TOTAL_MASS)
        .setFriction(0.65)
        .setRestitution(0.07);
      this.world.createCollider(hullDesc, this.craftBody);
    } else {
      this.world.createCollider(
        RAPIER.ColliderDesc.cylinder(1.55, 2.24)
          .setMass(INTEGRATED_TOTAL_MASS)
          .setFriction(0.65)
          .setRestitution(0.07),
        this.craftBody,
      );
    }

    this.snapshotBody(true);
    this.syncVisual(1);
  }

  private applyAltitudeGravityCorrection(): void {
    const pos = this.craftBody.translation();
    //Gravedad variable exacta g(h) = mu / (R_landing + h)^2 (-6.8% a 125 km respecto a superficie)
    const gAtAlt = computeMarsGravityAGL(pos.y);
    const deltaG = MARS_G0 - gAtAlt;
    this.craftBody.resetForces(false);
    SCRATCH_FORCE.x = 0;
    SCRATCH_FORCE.y = INTEGRATED_TOTAL_MASS * deltaG;
    SCRATCH_FORCE.z = 0;
    this.craftBody.addForce(SCRATCH_FORCE, false);
  }

  private snapshotBody(copyToPrev: boolean): void {
    if (!copyToPrev) {
      this.prevPos.copy(this.currPos);
      this.prevQuat.copy(this.currQuat);
    }
    const t = this.craftBody.translation();
    const r = this.craftBody.rotation();
    this.currPos.set(t.x, t.y, t.z);
    this.currQuat.set(r.x, r.y, r.z, r.w);
    if (copyToPrev) {
      this.prevPos.copy(this.currPos);
      this.prevQuat.copy(this.currQuat);
    }
  }

  private syncVisual(alpha: number): void {
    this.interpPos.lerpVectors(this.prevPos, this.currPos, alpha);
    //Origen flotante en cámara: la nave permanece en (0, 0, 0) para precisión submilimétrica en WebGL
    this.craftRoot.position.set(0, 0, 0);
    this.craftRoot.quaternion.slerpQuaternions(this.prevQuat, this.currQuat, alpha);
    this.craftRoot.updateMatrix();
  }

  public update(deltaSeconds: number): void {
    const clamped = deltaSeconds > MAX_FRAME_DELTA ? MAX_FRAME_DELTA : deltaSeconds;
    this.accumulator += clamped;

    while (this.accumulator >= FIXED_DT) {
      this.applyAltitudeGravityCorrection();
      this.world.step();
      this.snapshotBody(false);
      this.accumulator -= FIXED_DT;
    }

    const alpha = this.accumulator / FIXED_DT;
    this.syncVisual(alpha);
  }

  //Devuelve la posición lógica Float64 (m) en el marco ENU de Octavia E. Butler
  public getCraftWorldPosition(out: THREE.Vector3): THREE.Vector3 {
    return out.copy(this.interpPos);
  }

  //Llena la telemetría de vuelo desde Rapier y el modelo atmosférico sin asignaciones en memoria
  public getTelemetry(out: MarsTelemetrySnapshot): void {
    const px = this.interpPos.x;
    const py = this.interpPos.y;
    const pz = this.interpPos.z;
    const groundY = sampleMarsWorldY(px, pz);
    const agl = py - groundY;

    const vel = this.craftBody.linvel();
    const relSpeed = Math.hypot(vel.x, vel.y, vel.z);
    sampleMarsAtmosphereAGL(agl, SCRATCH_ATMO_TELEMETRY);

    //Inclinación del eje vertical local de la nave respecto a +Y: up.y = 1 - 2*(qx^2 + qz^2)
    const q = this.craftRoot.quaternion;
    const upY = Math.max(-1, Math.min(1, 1 - 2 * (q.x * q.x + q.z * q.z)));

    out.altitudeAgl = agl;
    out.altitudeMola = Math.hypot(px, JEZERO_LANDING_RADIUS + py, pz) - MARS_RADIUS_MEAN;
    out.relSpeed = relSpeed;
    out.horizontalSpeed = Math.hypot(vel.x, vel.z);
    out.verticalSpeed = vel.y;
    out.mach =
      SCRATCH_ATMO_TELEMETRY.speedOfSound > 0 ? relSpeed / SCRATCH_ATMO_TELEMETRY.speedOfSound : 0;
    out.tiltDeg = Math.acos(upY) * RAD2DEG;
    out.gravityMs2 = computeMarsGravityAGL(py);
  }

  public dispose(): void {
    this.world.free();
  }
}

export { ensureRapierInit };
