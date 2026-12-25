import RAPIER from "@dimforge/rapier3d-compat";
import * as THREE from "three";
import {
  ROVER_BRIDLE_DESIGN_ANCHORS,
  ROVER_UMBILICAL_DESIGN_ANCHOR,
  ROVER_WHEEL_DESIGN_CENTERS,
  type RoverStageModel,
} from "../models/perseverance/rover";
import {
  SKYCRANE_UMBILICAL_DESIGN_ANCHOR,
  SKYCRANE_WINCH_DESIGN_ANCHORS,
} from "../models/perseverance/skyCrane";
import type { StageModel } from "../models/perseverance/types";

export const PHASE_ASSEMBLED = 0;
export const PHASE_CRUISE_EJECTED = 1;
export const PHASE_HEATSHIELD_EJECTED = 2;
export const PHASE_BACKSHELL_EJECTED = 3;
export const PHASE_LOWERING = 4;
export const PHASE_DROPPED = 5;

export const STAGE_CRUISE = 0;
export const STAGE_HEATSHIELD = 1;
export const STAGE_BACKSHELL = 2;
export const STAGE_SKYCRANE = 3;
export const STAGE_ROVER = 4;
const STAGE_TOTAL = 5;

const EARTH_GRAVITY = -9.81;
const FIXED_DT = 1 / 120;
const MAX_FRAME_DELTA = 0.1;

//Alturas de ensamblaje (punta del escudo térmico en y = 5.88 m, suelo final en y = 0.0 m)
const STACK_BASE_Y = 5.88;
const HEATSHIELD_BASE_Y = STACK_BASE_Y;
const BACKSHELL_BASE_Y = STACK_BASE_Y + 0.81;
const CRUISE_BASE_Y = STACK_BASE_Y + 2.42;
const SKYCRANE_BASE_Y = STACK_BASE_Y + 1.0;
const ROVER_BASE_Y = STACK_BASE_Y + 0.65;

//Aproximación ultrarrápida desde 190 m de profundidad (0.01% opacidad en niebla #121214 en t=0)
const ENTRY_OMEGA = 7.8;
const ENTRY_START_X = -36;
const ENTRY_START_DY = 18;
const ENTRY_START_Z = -185;
const ENTRY_INIT_VX = -ENTRY_START_X * ENTRY_OMEGA;
const ENTRY_INIT_VY = -ENTRY_START_DY * ENTRY_OMEGA;
const ENTRY_INIT_VZ = -ENTRY_START_Z * ENTRY_OMEGA;

//Elevación física del suelo desde lo profundo del abismo hasta y = 0.0 m
const FLOOR_DEEP_START_Y = -165;
const FLOOR_RISE_RATE = 4.8;

//Masas reales según perseverance.md
const MASS_CRUISE = 539;
const MASS_HEATSHIELD = 440;
const MASS_BACKSHELL = 349;
const MASS_SKYCRANE = 1470;
const MASS_ROVER_CHASSIS = 785;
const MASS_ROVER_WHEEL = 40;
const MASS_ROVER_TOTAL = MASS_ROVER_CHASSIS + MASS_ROVER_WHEEL * 6;

//Parámetros de cables de brida (restricción unilateral nylon trenzado, descenso ágil)
const WINCH_PAYOUT_SPEED = 2.4;
const MAX_BRIDLE_LENGTH = 7.6;
const DROP_RELEASE_HEIGHT = 1.0;
const CABLE_STIFFNESS = 175000;
const CABLE_DAMPING = 13200;

//Grupos de colisión Rapier (16 bits superiores = membresía, 16 bits inferiores = filtro)
const BIT_FLOOR = 0x0001;
const BIT_ROVER = 0x0002;
const BIT_SKYCRANE = 0x0004;
const BIT_EJECTED = 0x0008;

const GROUP_FLOOR = (BIT_FLOOR << 16) | BIT_ROVER;
const GROUP_ROVER = (BIT_ROVER << 16) | BIT_FLOOR;
const GROUP_SKYCRANE = (BIT_SKYCRANE << 16) | 0;
const GROUP_EJECTED = (BIT_EJECTED << 16) | 0;

//Variables scratch preasignadas para cero asignaciones en el bucle de física
const SCRATCH_FORCE = { x: 0, y: 0, z: 0 };
const SCRATCH_TORQUE = { x: 0, y: 0, z: 0 };
const SCRATCH_IMPULSE = { x: 0, y: 0, z: 0 };
const SCRATCH_POINT = { x: 0, y: 0, z: 0 };
const SCRATCH_POS_A = new THREE.Vector3();
const SCRATCH_POS_B = new THREE.Vector3();
const SCRATCH_DIR = new THREE.Vector3();
const SCRATCH_QUAT_A = new THREE.Quaternion();
const SCRATCH_QUAT_B = new THREE.Quaternion();
const SCRATCH_OFFSET = new THREE.Vector3();

let rapierReady: Promise<void> | null = null;

export function ensureRapierInit(): Promise<void> {
  if (rapierReady === null) {
    rapierReady = RAPIER.init();
  }
  return rapierReady;
}

export interface StudioStageBundle {
  readonly cruise: StageModel;
  readonly heatShield: StageModel;
  readonly backshell: StageModel;
  readonly skyCrane: StageModel;
  readonly rover: RoverStageModel;
}

export class StudioPhysicsSimulation {
  private readonly world: RAPIER.World;
  private readonly roverModel: RoverStageModel;
  private readonly stages: readonly StageModel[];
  private readonly bodies: Array<RAPIER.RigidBody | null>;
  private readonly attachedToSkycrane: Uint8Array;
  private readonly attachedLocalOffset: Float32Array;
  private readonly prevPos: THREE.Vector3[];
  private readonly currPos: THREE.Vector3[];
  private readonly prevQuat: THREE.Quaternion[];
  private readonly currQuat: THREE.Quaternion[];

  private readonly skyWinchLocal: THREE.Vector3[];
  private readonly roverBridleLocal: THREE.Vector3[];
  private readonly skyUmbilicalLocal: THREE.Vector3;
  private readonly roverUmbilicalLocal: THREE.Vector3;

  private readonly skyHoverY: number;
  private readonly roverWheelOffsetY: number;

  private floorBody: RAPIER.RigidBody | null = null;
  private floorSurfaceY = FLOOR_DEEP_START_Y;
  private prevFloorY = FLOOR_DEEP_START_Y;
  private currFloorY = FLOOR_DEEP_START_Y;
  private interpFloorY = FLOOR_DEEP_START_Y;

  private phase = PHASE_ASSEMBLED;
  private accumulator = 0;
  private backshellEjectElapsed = -1;
  private currentCableLength = 0.2;
  private cablesActive = false;
  private arriving = true;
  private mastDeployProgress = 0;

  constructor(bundle: StudioStageBundle) {
    this.world = new RAPIER.World({ x: 0, y: EARTH_GRAVITY, z: 0 });
    this.world.integrationParameters.dt = FIXED_DT;

    this.roverModel = bundle.rover;
    this.roverModel.setMastDeployProgress(0);

    this.stages = [
      bundle.cruise,
      bundle.heatShield,
      bundle.backshell,
      bundle.skyCrane,
      bundle.rover,
    ];
    this.bodies = [null, null, null, null, null];
    this.attachedToSkycrane = new Uint8Array([1, 1, 1, 0, 1]);
    this.attachedLocalOffset = new Float32Array(STAGE_TOTAL * 3);

    this.prevPos = [];
    this.currPos = [];
    this.prevQuat = [];
    this.currQuat = [];
    for (let i = 0; i < STAGE_TOTAL; i = (i + 1) | 0) {
      this.prevPos.push(new THREE.Vector3());
      this.currPos.push(new THREE.Vector3());
      this.prevQuat.push(new THREE.Quaternion());
      this.currQuat.push(new THREE.Quaternion());
    }

    const cruiseY = CRUISE_BASE_Y + bundle.cruise.centerOffset[1];
    const heatShieldY = HEATSHIELD_BASE_Y + bundle.heatShield.centerOffset[1];
    const backshellY = BACKSHELL_BASE_Y + bundle.backshell.centerOffset[1];
    const skyCraneY = SKYCRANE_BASE_Y + bundle.skyCrane.centerOffset[1];
    const roverY = ROVER_BASE_Y + bundle.rover.centerOffset[1];

    this.skyHoverY = skyCraneY;
    this.roverWheelOffsetY = bundle.rover.centerOffset[1];

    this.skyWinchLocal = [];
    this.roverBridleLocal = [];
    const scOff = bundle.skyCrane.centerOffset;
    const rvOff = bundle.rover.centerOffset;
    for (let i = 0; i < 3; i = (i + 1) | 0) {
      const sa = SKYCRANE_WINCH_DESIGN_ANCHORS[i];
      const ra = ROVER_BRIDLE_DESIGN_ANCHORS[i];
      this.skyWinchLocal.push(
        new THREE.Vector3(
          (sa?.[0] ?? 0) - scOff[0],
          (sa?.[1] ?? 0) - scOff[1],
          (sa?.[2] ?? 0) - scOff[2],
        ),
      );
      this.roverBridleLocal.push(
        new THREE.Vector3(
          (ra?.[0] ?? 0) - rvOff[0],
          (ra?.[1] ?? 0) - rvOff[1],
          (ra?.[2] ?? 0) - rvOff[2],
        ),
      );
    }

    this.skyUmbilicalLocal = new THREE.Vector3(
      SKYCRANE_UMBILICAL_DESIGN_ANCHOR[0] - scOff[0],
      SKYCRANE_UMBILICAL_DESIGN_ANCHOR[1] - scOff[1],
      SKYCRANE_UMBILICAL_DESIGN_ANCHOR[2] - scOff[2],
    );
    this.roverUmbilicalLocal = new THREE.Vector3(
      ROVER_UMBILICAL_DESIGN_ANCHOR[0] - rvOff[0],
      ROVER_UMBILICAL_DESIGN_ANCHOR[1] - rvOff[1],
      ROVER_UMBILICAL_DESIGN_ANCHOR[2] - rvOff[2],
    );

    const offCruiseY = cruiseY - skyCraneY;
    const offHsY = heatShieldY - skyCraneY;
    const offBsY = backshellY - skyCraneY;
    const offRoverX = rvOff[0] - scOff[0];
    const offRoverY = roverY - skyCraneY;
    const offRoverZ = rvOff[2] - scOff[2];

    this.setAttachedOffset(STAGE_CRUISE, 0, offCruiseY, 0);
    this.setAttachedOffset(STAGE_HEATSHIELD, 0, offHsY, 0);
    this.setAttachedOffset(STAGE_BACKSHELL, 0, offBsY, 0);
    this.setAttachedOffset(STAGE_ROVER, offRoverX, offRoverY, offRoverZ);

    //Inicia a 328 m en el fondo oscuro (oculto por la niebla en t=0, sin amortiguación parásita)
    const startX = ENTRY_START_X;
    const startY = skyCraneY + ENTRY_START_DY;
    const startZ = ENTRY_START_Z;

    const skyBody = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(startX, startY, startZ)
        .setRotation({ x: 0.16, y: -0.2, z: -0.11, w: 0.96 })
        .setLinvel(ENTRY_INIT_VX, ENTRY_INIT_VY, ENTRY_INIT_VZ)
        .setLinearDamping(0.0)
        .setAngularDamping(0.18)
        .setCanSleep(false),
    );
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(1.4, 0.72, 1.3)
        .setMass(MASS_SKYCRANE)
        .setCollisionGroups(GROUP_SKYCRANE),
      skyBody,
    );
    this.bodies[STAGE_SKYCRANE] = skyBody;

    this.createMatedStageBody(STAGE_CRUISE, startX, startY + offCruiseY, startZ, 2.2, 0.4, 2.2, MASS_CRUISE);
    this.createMatedStageBody(STAGE_HEATSHIELD, startX, startY + offHsY, startZ, 2.2, 0.42, 2.2, MASS_HEATSHIELD);
    this.createMatedStageBody(STAGE_BACKSHELL, startX, startY + offBsY, startZ, 2.1, 1.0, 2.1, MASS_BACKSHELL);
    this.createMatedRoverBody(startX + offRoverX, startY + offRoverY, startZ + offRoverZ);

    this.placeMatedBodiesImmediate();
    this.snapshotAllBodies(true);
    this.syncStageVisuals(1);
  }

  private setAttachedOffset(index: number, x: number, y: number, z: number): void {
    const base = index * 3;
    this.attachedLocalOffset[base] = x;
    this.attachedLocalOffset[base + 1] = y;
    this.attachedLocalOffset[base + 2] = z;
  }

  private createMatedStageBody(
    index: number,
    px: number,
    py: number,
    pz: number,
    hx: number,
    hy: number,
    hz: number,
    mass: number,
  ): void {
    const body = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.kinematicPositionBased().setTranslation(px, py, pz),
    );
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(hx, hy, hz)
        .setMass(mass)
        .setCollisionGroups(GROUP_EJECTED),
      body,
    );
    this.bodies[index] = body;
  }

  private createMatedRoverBody(px: number, py: number, pz: number): void {
    const rover = this.stages[STAGE_ROVER];
    if (rover === undefined) {
      return;
    }
    const body = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.kinematicPositionBased()
        .setTranslation(px, py, pz)
        .setLinearDamping(0.05)
        .setAngularDamping(0.16),
    );

    const cx = rover.centerOffset[0];
    const cy = rover.centerOffset[1];
    const cz = rover.centerOffset[2];

    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(0.62, 0.28, 0.82)
        .setTranslation(0 - cx, 0.88 - cy, -0.06 - cz)
        .setMass(MASS_ROVER_CHASSIS)
        .setFriction(0.6)
        .setRestitution(0.1)
        .setCollisionGroups(GROUP_ROVER),
      body,
    );

    const wheelRot = { x: 0, y: 0, z: Math.SQRT1_2, w: Math.SQRT1_2 };
    for (let i = 0; i < ROVER_WHEEL_DESIGN_CENTERS.length; i = (i + 1) | 0) {
      const wc = ROVER_WHEEL_DESIGN_CENTERS[i];
      if (wc === undefined) {
        continue;
      }
      this.world.createCollider(
        RAPIER.ColliderDesc.cylinder(0.2, 0.2625)
          .setTranslation(wc[0] - cx, wc[1] - cy, wc[2] - cz)
          .setRotation(wheelRot)
          .setMass(MASS_ROVER_WHEEL)
          .setFriction(0.92)
          .setRestitution(0.2)
          .setCollisionGroups(GROUP_ROVER),
        body,
      );
    }

    this.bodies[STAGE_ROVER] = body;
  }

  private placeMatedBodiesImmediate(): void {
    const sky = this.bodies[STAGE_SKYCRANE];
    if (sky === null || sky === undefined) {
      return;
    }
    const st = sky.translation();
    const sr = sky.rotation();
    SCRATCH_QUAT_A.set(sr.x, sr.y, sr.z, sr.w);

    for (let i = 0; i < STAGE_TOTAL; i = (i + 1) | 0) {
      if (this.attachedToSkycrane[i] !== 1) {
        continue;
      }
      const body = this.bodies[i];
      if (body === null || body === undefined) {
        continue;
      }
      const base = i * 3;
      SCRATCH_OFFSET.set(
        this.attachedLocalOffset[base] ?? 0,
        this.attachedLocalOffset[base + 1] ?? 0,
        this.attachedLocalOffset[base + 2] ?? 0,
      ).applyQuaternion(SCRATCH_QUAT_A);

      SCRATCH_POINT.x = st.x + SCRATCH_OFFSET.x;
      SCRATCH_POINT.y = st.y + SCRATCH_OFFSET.y;
      SCRATCH_POINT.z = st.z + SCRATCH_OFFSET.z;
      body.setTranslation(SCRATCH_POINT, false);
      body.setRotation(sr, false);
    }
  }

  public getPhase(): number {
    return this.phase;
  }

  public areEnginesFiring(): boolean {
    return this.phase >= PHASE_BACKSHELL_EJECTED;
  }

  public areCablesVisible(): boolean {
    return this.cablesActive;
  }

  public isFloorActive(): boolean {
    return this.floorBody !== null;
  }

  public getFloorWorldY(): number {
    return this.interpFloorY;
  }

  public getHoverTargetY(): number {
    return this.skyHoverY;
  }

  public getRoverWorldY(): number {
    return this.currPos[STAGE_ROVER]?.y ?? this.skyHoverY;
  }

  public getSkyCraneWorldY(): number {
    return this.currPos[STAGE_SKYCRANE]?.y ?? this.skyHoverY;
  }

  public triggerNextStage(): boolean {
    if (this.arriving) {
      return false;
    }
    if (this.phase === PHASE_ASSEMBLED) {
      this.ejectCruiseStage();
      this.phase = PHASE_CRUISE_EJECTED;
      return true;
    }
    if (this.phase === PHASE_CRUISE_EJECTED) {
      this.ejectHeatShield();
      this.phase = PHASE_HEATSHIELD_EJECTED;
      return true;
    }
    if (this.phase === PHASE_HEATSHIELD_EJECTED) {
      this.ejectBackshell();
      this.phase = PHASE_BACKSHELL_EJECTED;
      return true;
    }
    if (this.phase === PHASE_BACKSHELL_EJECTED) {
      this.beginSkycraneLowering();
      this.phase = PHASE_LOWERING;
      return true;
    }
    return false;
  }

  private detachStageToDynamic(index: number): RAPIER.RigidBody | null {
    const body = this.bodies[index];
    const sky = this.bodies[STAGE_SKYCRANE];
    if (body === null || body === undefined || sky === null || sky === undefined) {
      return null;
    }
    this.attachedToSkycrane[index] = 0;
    body.setBodyType(RAPIER.RigidBodyType.Dynamic, true);
    body.recomputeMassPropertiesFromColliders();

    const sv = sky.linvel();
    SCRATCH_IMPULSE.x = sv.x;
    SCRATCH_IMPULSE.y = sv.y;
    SCRATCH_IMPULSE.z = sv.z;
    body.setLinvel(SCRATCH_IMPULSE, true);
    return body;
  }

  private ejectCruiseStage(): void {
    const body = this.detachStageToDynamic(STAGE_CRUISE);
    const sky = this.bodies[STAGE_SKYCRANE];
    if (body === null || sky === null || sky === undefined) {
      return;
    }
    const jx = -2650;
    const jy = 4650;
    const jz = -1250;
    SCRATCH_IMPULSE.x = jx;
    SCRATCH_IMPULSE.y = jy;
    SCRATCH_IMPULSE.z = jz;
    body.applyImpulse(SCRATCH_IMPULSE, true);

    SCRATCH_TORQUE.x = 640;
    SCRATCH_TORQUE.y = 1450;
    SCRATCH_TORQUE.z = 820;
    body.applyTorqueImpulse(SCRATCH_TORQUE, true);

    SCRATCH_IMPULSE.x = -jx * 0.45;
    SCRATCH_IMPULSE.y = -jy * 0.45;
    SCRATCH_IMPULSE.z = -jz * 0.45;
    sky.applyImpulse(SCRATCH_IMPULSE, true);
  }

  private ejectHeatShield(): void {
    const body = this.detachStageToDynamic(STAGE_HEATSHIELD);
    const sky = this.bodies[STAGE_SKYCRANE];
    if (body === null || sky === null || sky === undefined) {
      return;
    }
    const jx = 540;
    const jy = -2980;
    const jz = 420;
    SCRATCH_IMPULSE.x = jx;
    SCRATCH_IMPULSE.y = jy;
    SCRATCH_IMPULSE.z = jz;
    body.applyImpulse(SCRATCH_IMPULSE, true);

    SCRATCH_TORQUE.x = 520;
    SCRATCH_TORQUE.y = 160;
    SCRATCH_TORQUE.z = -440;
    body.applyTorqueImpulse(SCRATCH_TORQUE, true);

    SCRATCH_IMPULSE.x = -jx * 0.55;
    SCRATCH_IMPULSE.y = -jy * 0.55;
    SCRATCH_IMPULSE.z = -jz * 0.55;
    sky.applyImpulse(SCRATCH_IMPULSE, true);
  }

  private ejectBackshell(): void {
    const body = this.detachStageToDynamic(STAGE_BACKSHELL);
    const sky = this.bodies[STAGE_SKYCRANE];
    if (body === null || sky === null || sky === undefined) {
      return;
    }
    const jy = 4050;
    SCRATCH_IMPULSE.x = 0;
    SCRATCH_IMPULSE.y = jy;
    SCRATCH_IMPULSE.z = 0;
    body.applyImpulse(SCRATCH_IMPULSE, true);

    SCRATCH_IMPULSE.y = -jy * 0.6;
    sky.applyImpulse(SCRATCH_IMPULSE, true);
    this.backshellEjectElapsed = 0;
  }

  private beginSkycraneLowering(): void {
    //Crea el suelo físico en lo profundo del abismo (y = -165 m) para que se eleve suavemente a y = 0
    if (this.floorBody === null) {
      this.floorSurfaceY = FLOOR_DEEP_START_Y;
      this.prevFloorY = FLOOR_DEEP_START_Y;
      this.currFloorY = FLOOR_DEEP_START_Y;
      this.interpFloorY = FLOOR_DEEP_START_Y;

      this.floorBody = this.world.createRigidBody(
        RAPIER.RigidBodyDesc.kinematicPositionBased().setTranslation(0, FLOOR_DEEP_START_Y, 0),
      );
      this.world.createCollider(
        RAPIER.ColliderDesc.cuboid(45, 0.5, 45)
          .setTranslation(0, -0.5, 0)
          .setFriction(0.95)
          .setRestitution(0.14)
          .setCollisionGroups(GROUP_FLOOR),
        this.floorBody,
      );
    }

    const rover = this.detachStageToDynamic(STAGE_ROVER);
    const sky = this.bodies[STAGE_SKYCRANE];
    if (rover === null || sky === null || sky === undefined) {
      return;
    }

    let maxDist = 0.08;
    for (let i = 0; i < 3; i = (i + 1) | 0) {
      this.computeAnchorWorld(sky, this.skyWinchLocal[i], SCRATCH_POS_A);
      this.computeAnchorWorld(rover, this.roverBridleLocal[i], SCRATCH_POS_B);
      const d = SCRATCH_POS_A.distanceTo(SCRATCH_POS_B);
      if (d > maxDist) {
        maxDist = d;
      }
    }
    this.currentCableLength = maxDist;
    this.cablesActive = true;

    SCRATCH_IMPULSE.x = 185;
    SCRATCH_IMPULSE.y = -420;
    SCRATCH_IMPULSE.z = -115;
    rover.applyImpulse(SCRATCH_IMPULSE, true);
  }

  private stepRisingFloor(): void {
    if (this.floorBody === null) {
      return;
    }
    this.prevFloorY = this.currFloorY;
    if (this.floorSurfaceY < 0) {
      this.floorSurfaceY *= Math.exp(-FLOOR_RISE_RATE * FIXED_DT);
      if (this.floorSurfaceY > -0.003) {
        this.floorSurfaceY = 0;
      }
      SCRATCH_POINT.x = 0;
      SCRATCH_POINT.y = this.floorSurfaceY;
      SCRATCH_POINT.z = 0;
      this.floorBody.setNextKinematicTranslation(SCRATCH_POINT);
    }
    this.currFloorY = this.floorSurfaceY;
  }

  private stepMastDeployment(): void {
    if (this.phase < PHASE_LOWERING || this.mastDeployProgress >= 1) {
      return;
    }
    //Despliega el mástil de SuperCam en cuanto el rover desciende libre por debajo del Skycrane
    if (this.currentCableLength >= 1.35 || this.phase === PHASE_DROPPED) {
      this.mastDeployProgress = Math.min(1, this.mastDeployProgress + 1.85 * FIXED_DT);
      this.roverModel.setMastDeployProgress(this.mastDeployProgress);
    }
  }

  private computeAnchorWorld(
    body: RAPIER.RigidBody,
    localAnchor: THREE.Vector3 | undefined,
    out: THREE.Vector3,
  ): void {
    const t = body.translation();
    const r = body.rotation();
    SCRATCH_QUAT_A.set(r.x, r.y, r.z, r.w);
    if (localAnchor !== undefined) {
      out.copy(localAnchor).applyQuaternion(SCRATCH_QUAT_A);
    } else {
      out.set(0, 0, 0);
    }
    out.x += t.x;
    out.y += t.y;
    out.z += t.z;
  }

  private applySkycraneThrusters(): void {
    const sky = this.bodies[STAGE_SKYCRANE];
    if (sky === null || sky === undefined) {
      return;
    }
    sky.resetForces(false);
    sky.resetTorques(false);

    const pos = sky.translation();
    const vel = sky.linvel();
    const rot = sky.rotation();
    const ang = sky.angvel();

    if (this.phase === PHASE_DROPPED) {
      SCRATCH_FORCE.x = -8800;
      SCRATCH_FORCE.y = MASS_SKYCRANE * (-EARTH_GRAVITY + 11.8);
      SCRATCH_FORCE.z = -3200;
      sky.addForce(SCRATCH_FORCE, true);

      SCRATCH_TORQUE.x = -340;
      SCRATCH_TORQUE.y = 0;
      SCRATCH_TORQUE.z = 1150;
      sky.addTorque(SCRATCH_TORQUE, true);
      return;
    }

    const extraSuspendedMass = this.cablesActive ? MASS_ROVER_TOTAL : 0;
    const hoverFeedForward = (MASS_SKYCRANE + extraSuspendedMass) * -EARTH_GRAVITY;

    if (this.arriving) {
      //Frenado crítico exacto (ω = 5.5 rad/s): acerca 328 m sin rebasar y fija posición en ~1 s
      const errX = -pos.x;
      const errY = this.skyHoverY - pos.y;
      const errZ = -pos.z;
      const distSq = errX * errX + errY * errY + errZ * errZ;
      if (distSq < 0.35) {
        this.arriving = false;
        sky.setLinearDamping(0.06);
      }

      const kp = MASS_SKYCRANE * ENTRY_OMEGA * ENTRY_OMEGA;
      const kd = 2 * MASS_SKYCRANE * ENTRY_OMEGA;
      SCRATCH_FORCE.x = kp * errX - kd * vel.x;
      SCRATCH_FORCE.y = hoverFeedForward + kp * errY - kd * vel.y;
      SCRATCH_FORCE.z = kp * errZ - kd * vel.z;
      sky.addForce(SCRATCH_FORCE, true);

      const signW = rot.w < 0 ? -1 : 1;
      SCRATCH_TORQUE.x = -120000 * (rot.x * signW) - 22000 * ang.x;
      SCRATCH_TORQUE.y = -110000 * (rot.y * signW) - 20000 * ang.y;
      SCRATCH_TORQUE.z = -120000 * (rot.z * signW) - 22000 * ang.z;
      sky.addTorque(SCRATCH_TORQUE, true);
      return;
    }

    SCRATCH_FORCE.x = -38000 * pos.x - 13500 * vel.x;
    SCRATCH_FORCE.y = hoverFeedForward + 96000 * (this.skyHoverY - pos.y) - 21600 * vel.y;
    SCRATCH_FORCE.z = -38000 * pos.z - 13500 * vel.z;
    sky.addForce(SCRATCH_FORCE, true);

    const signW = rot.w < 0 ? -1 : 1;
    SCRATCH_TORQUE.x = -90000 * (rot.x * signW) - 16000 * ang.x;
    SCRATCH_TORQUE.y = -70000 * (rot.y * signW) - 14000 * ang.y;
    SCRATCH_TORQUE.z = -90000 * (rot.z * signW) - 16000 * ang.z;
    sky.addTorque(SCRATCH_TORQUE, true);
  }

  private applyBridleCableForces(): void {
    if (!this.cablesActive) {
      return;
    }
    const sky = this.bodies[STAGE_SKYCRANE];
    const rover = this.bodies[STAGE_ROVER];
    if (sky === null || sky === undefined || rover === null || rover === undefined) {
      return;
    }

    rover.resetForces(false);
    rover.resetTorques(false);

    this.currentCableLength = Math.min(
      MAX_BRIDLE_LENGTH,
      this.currentCableLength + WINCH_PAYOUT_SPEED * FIXED_DT,
    );

    const roverPos = rover.translation();
    const wheelBottomY = roverPos.y - this.roverWheelOffsetY;
    if (wheelBottomY <= DROP_RELEASE_HEIGHT) {
      this.cablesActive = false;
      this.phase = PHASE_DROPPED;
      return;
    }

    for (let i = 0; i < 3; i = (i + 1) | 0) {
      this.computeAnchorWorld(sky, this.skyWinchLocal[i], SCRATCH_POS_A);
      this.computeAnchorWorld(rover, this.roverBridleLocal[i], SCRATCH_POS_B);

      SCRATCH_DIR.subVectors(SCRATCH_POS_B, SCRATCH_POS_A);
      const dist = SCRATCH_DIR.length();
      if (dist <= this.currentCableLength || dist < 1e-5) {
        continue;
      }

      const invDist = 1 / dist;
      SCRATCH_DIR.multiplyScalar(invDist);
      const stretch = dist - this.currentCableLength;

      SCRATCH_POINT.x = SCRATCH_POS_A.x;
      SCRATCH_POINT.y = SCRATCH_POS_A.y;
      SCRATCH_POINT.z = SCRATCH_POS_A.z;
      const skyVel = sky.velocityAtPoint(SCRATCH_POINT);

      SCRATCH_POINT.x = SCRATCH_POS_B.x;
      SCRATCH_POINT.y = SCRATCH_POS_B.y;
      SCRATCH_POINT.z = SCRATCH_POS_B.z;
      const roverVel = rover.velocityAtPoint(SCRATCH_POINT);

      const relVel =
        (roverVel.x - skyVel.x) * SCRATCH_DIR.x +
        (roverVel.y - skyVel.y) * SCRATCH_DIR.y +
        (roverVel.z - skyVel.z) * SCRATCH_DIR.z;

      const tension = CABLE_STIFFNESS * stretch + CABLE_DAMPING * relVel;
      if (tension <= 0) {
        continue;
      }

      SCRATCH_FORCE.x = -tension * SCRATCH_DIR.x;
      SCRATCH_FORCE.y = -tension * SCRATCH_DIR.y;
      SCRATCH_FORCE.z = -tension * SCRATCH_DIR.z;
      rover.addForceAtPoint(SCRATCH_FORCE, SCRATCH_POINT, true);

      SCRATCH_POINT.x = SCRATCH_POS_A.x;
      SCRATCH_POINT.y = SCRATCH_POS_A.y;
      SCRATCH_POINT.z = SCRATCH_POS_A.z;
      SCRATCH_FORCE.x = -SCRATCH_FORCE.x;
      SCRATCH_FORCE.y = -SCRATCH_FORCE.y;
      SCRATCH_FORCE.z = -SCRATCH_FORCE.z;
      sky.addForceAtPoint(SCRATCH_FORCE, SCRATCH_POINT, true);
    }
  }

  private applyBackshellDivert(): void {
    if (this.backshellEjectElapsed < 0) {
      return;
    }
    const backshell = this.bodies[STAGE_BACKSHELL];
    if (backshell === null || backshell === undefined) {
      return;
    }
    this.backshellEjectElapsed += FIXED_DT;
    backshell.resetForces(false);
    backshell.resetTorques(false);

    if (this.backshellEjectElapsed >= 0.14 && this.backshellEjectElapsed <= 0.68) {
      SCRATCH_FORCE.x = 5200;
      SCRATCH_FORCE.y = 1400;
      SCRATCH_FORCE.z = -2100;
      backshell.addForce(SCRATCH_FORCE, true);

      SCRATCH_TORQUE.x = -260;
      SCRATCH_TORQUE.y = 110;
      SCRATCH_TORQUE.z = -460;
      backshell.addTorque(SCRATCH_TORQUE, true);
    }
  }

  private syncMatedKinematicBodies(): void {
    const sky = this.bodies[STAGE_SKYCRANE];
    if (sky === null || sky === undefined) {
      return;
    }
    const st = sky.translation();
    const sr = sky.rotation();
    SCRATCH_QUAT_A.set(sr.x, sr.y, sr.z, sr.w);

    for (let i = 0; i < STAGE_TOTAL; i = (i + 1) | 0) {
      if (this.attachedToSkycrane[i] !== 1) {
        continue;
      }
      const body = this.bodies[i];
      if (body === null || body === undefined) {
        continue;
      }
      const base = i * 3;
      SCRATCH_OFFSET.set(
        this.attachedLocalOffset[base] ?? 0,
        this.attachedLocalOffset[base + 1] ?? 0,
        this.attachedLocalOffset[base + 2] ?? 0,
      ).applyQuaternion(SCRATCH_QUAT_A);

      SCRATCH_POINT.x = st.x + SCRATCH_OFFSET.x;
      SCRATCH_POINT.y = st.y + SCRATCH_OFFSET.y;
      SCRATCH_POINT.z = st.z + SCRATCH_OFFSET.z;
      body.setNextKinematicTranslation(SCRATCH_POINT);
      body.setNextKinematicRotation(sr);
    }
  }

  private snapshotAllBodies(copyToPrev: boolean): void {
    for (let i = 0; i < STAGE_TOTAL; i = (i + 1) | 0) {
      const body = this.bodies[i];
      const pPos = this.prevPos[i];
      const cPos = this.currPos[i];
      const pQuat = this.prevQuat[i];
      const cQuat = this.currQuat[i];
      if (
        body === null ||
        body === undefined ||
        pPos === undefined ||
        cPos === undefined ||
        pQuat === undefined ||
        cQuat === undefined
      ) {
        continue;
      }
      if (!copyToPrev) {
        pPos.copy(cPos);
        pQuat.copy(cQuat);
      }
      const t = body.translation();
      const r = body.rotation();
      cPos.set(t.x, t.y, t.z);
      cQuat.set(r.x, r.y, r.z, r.w);
      if (copyToPrev) {
        pPos.copy(cPos);
        pQuat.copy(cQuat);
      }

      if (!this.arriving && i !== STAGE_ROVER && (t.y < -65 || t.y > 85)) {
        const stage = this.stages[i];
        if (stage !== undefined && stage.root.visible) {
          stage.root.visible = false;
          body.sleep();
        }
      }
    }
  }

  public update(deltaSeconds: number): void {
    const clamped = deltaSeconds > MAX_FRAME_DELTA ? MAX_FRAME_DELTA : deltaSeconds;
    this.accumulator += clamped;

    while (this.accumulator >= FIXED_DT) {
      this.applySkycraneThrusters();
      this.applyBridleCableForces();
      this.applyBackshellDivert();
      this.stepRisingFloor();
      this.stepMastDeployment();
      this.syncMatedKinematicBodies();
      this.world.step();
      this.snapshotAllBodies(false);
      this.accumulator -= FIXED_DT;
    }

    const alpha = this.accumulator / FIXED_DT;
    if (this.floorBody !== null) {
      this.interpFloorY = this.prevFloorY + (this.currFloorY - this.prevFloorY) * alpha;
    }
    this.syncStageVisuals(alpha);
  }

  private syncStageVisuals(alpha: number): void {
    for (let i = 0; i < STAGE_TOTAL; i = (i + 1) | 0) {
      const stage = this.stages[i];
      const pPos = this.prevPos[i];
      const cPos = this.currPos[i];
      const pQuat = this.prevQuat[i];
      const cQuat = this.currQuat[i];
      if (
        stage === undefined ||
        !stage.root.visible ||
        pPos === undefined ||
        cPos === undefined ||
        pQuat === undefined ||
        cQuat === undefined
      ) {
        continue;
      }
      stage.root.position.lerpVectors(pPos, cPos, alpha);
      stage.root.quaternion.slerpQuaternions(pQuat, cQuat, alpha);
      stage.root.updateMatrix();
    }
  }

  public getCableEndpoints(
    cableIndex: number,
    outSky: THREE.Vector3,
    outRover: THREE.Vector3,
  ): void {
    const skyRoot = this.stages[STAGE_SKYCRANE]?.root;
    const roverRoot = this.stages[STAGE_ROVER]?.root;
    if (skyRoot === undefined || roverRoot === undefined) {
      return;
    }

    const skyLocal = cableIndex < 3 ? this.skyWinchLocal[cableIndex] : this.skyUmbilicalLocal;
    const roverLocal =
      cableIndex < 3 ? this.roverBridleLocal[cableIndex] : this.roverUmbilicalLocal;

    SCRATCH_QUAT_A.copy(skyRoot.quaternion);
    SCRATCH_QUAT_B.copy(roverRoot.quaternion);

    if (skyLocal !== undefined) {
      outSky.copy(skyLocal).applyQuaternion(SCRATCH_QUAT_A).add(skyRoot.position);
    }
    if (roverLocal !== undefined) {
      outRover.copy(roverLocal).applyQuaternion(SCRATCH_QUAT_B).add(roverRoot.position);
    }
  }

  public dispose(): void {
    this.world.free();
  }
}
