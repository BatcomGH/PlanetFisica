//Protocolo binario Zero-Copy sobre SharedArrayBuffer, reloj de paso fijo y gobernador visual (G6a).

import {
  GNC_BUFFER_LEN,
  PSI_BUFFER_LEN,
  RCS_BUFFER_LEN,
  THROTTLE_BUFFER_LEN,
} from "../wasm_bridge";

//Constantes físicas deterministas sincronizadas con physics_core::physics::integrator::BASE_PHYSICS_DT_S
export const FIXED_PHYSICS_DT_S = 1.0 / 120.0;
export const DEFAULT_MAX_STEPS_PER_FRAME = 4;
export const FRAME_BUDGET_MS = 16.6;

//Longitudes congeladas de los buffers Zero-Copy exportados por wasm_app::AeroEngine
export const SAB_TRANSFORM_LEN = 112;
export const SAB_TELEMETRY_LEN = 32;
export const SAB_THERMAL_LEN = 640;
export const SAB_META_F64_LEN = 8;

//Layout alineado a 64 bytes del SharedArrayBuffer compartido entre hilo principal y Web Worker
export const SAB_CTRL_I32_OFFSET = 0;
export const SAB_CTRL_I32_LEN = 16;
export const SAB_CTRL_F64_OFFSET = 64;
export const SAB_CTRL_F64_LEN = 8;

export const SAB_SLOT_META_F64_OFFSET = 0;
export const SAB_SLOT_TRANSFORMS_OFFSET = 64;
export const SAB_SLOT_TELEMETRY_OFFSET = 512;
export const SAB_SLOT_THROTTLE_OFFSET = 640;
export const SAB_SLOT_RCS_OFFSET = 672;
export const SAB_SLOT_PSI_OFFSET = 704;
export const SAB_SLOT_GNC_OFFSET = 768;
export const SAB_SLOT_THERMAL_OFFSET = 832;
export const SAB_SLOT_STRIDE_BYTES = 3456;

export const SAB_SLOT_0_OFFSET = 128;
export const SAB_SLOT_1_OFFSET = SAB_SLOT_0_OFFSET + SAB_SLOT_STRIDE_BYTES;
export const SAB_TOTAL_BYTES = SAB_SLOT_0_OFFSET + SAB_SLOT_STRIDE_BYTES * 2;

//Índices de la cabecera de control Int32Array (Atomics)
export const CTRL_WAKE_SEQ = 0;
export const CTRL_ACTIVE_SLOT = 1;
export const CTRL_PENDING_TICKS = 2;
export const CTRL_CMD_MASK = 3;
export const CTRL_WORKER_STATE = 4;
export const CTRL_COMPLETED_TICKS = 5;
export const CTRL_SEED = 6;
export const CTRL_PLANET_PRESET = 7;
export const CTRL_AUTO_SEQ = 8;
export const CTRL_MANUAL_BANK_FLAG = 9;
export const CTRL_SNAPSHOT_SEQ = 10;
export const CTRL_CMD_ACK_SEQ = 11;

//Índices de la cabecera de control Float64Array
export const CTRL_F64_MANUAL_BANK_RAD = 0;
export const CTRL_F64_TIME_SCALE = 1;

//Índices de metadatos mundiales Float64 por slot
export const META_ORIGIN_X = 0;
export const META_ORIGIN_Y = 1;
export const META_ORIGIN_Z = 2;
export const META_CRAFT_X = 3;
export const META_CRAFT_Y = 4;
export const META_CRAFT_Z = 5;
export const META_SIM_TIME_S = 6;
export const META_ORIGIN_SHIFTS = 7;

//Estados de ciclo de vida del Worker
export const WORKER_STATE_BOOTING = 0;
export const WORKER_STATE_READY = 1;
export const WORKER_STATE_ERROR = 2;
export const WORKER_STATE_DISPOSED = 3;

//Máscara de comandos discretos escritos sin postMessage en el hot loop
export const CMD_RESET_ENTRY = 1 << 0;
export const CMD_RESET_SKYCRANE = 1 << 1;
export const CMD_DEPLOY_PARACHUTE = 1 << 2;
export const CMD_EJECT_HEATSHIELD = 1 << 3;
export const CMD_TRIGGER_SKYCRANE = 1 << 4;
export const CMD_SYNC_INPUTS = 1 << 5;
export const CMD_DISPOSE = 1 << 6;

export interface SabSlotViews {
  readonly metaF64: Float64Array;
  readonly transforms: Float32Array;
  readonly telemetry: Float32Array;
  readonly commandedThrottle: Float32Array;
  readonly rcsThrusters: Float32Array;
  readonly psiField: Float32Array;
  readonly gncState: Float32Array;
  readonly thermal: Float32Array;
}

export interface SabRuntimeViews {
  readonly sab: SharedArrayBuffer;
  readonly ctrlI32: Int32Array;
  readonly ctrlF64: Float64Array;
  readonly slots: readonly [SabSlotViews, SabSlotViews];
}

function createSlotViews(sab: SharedArrayBuffer, baseByteOffset: number): SabSlotViews {
  return {
    metaF64: new Float64Array(sab, baseByteOffset + SAB_SLOT_META_F64_OFFSET, SAB_META_F64_LEN),
    transforms: new Float32Array(
      sab,
      baseByteOffset + SAB_SLOT_TRANSFORMS_OFFSET,
      SAB_TRANSFORM_LEN,
    ),
    telemetry: new Float32Array(
      sab,
      baseByteOffset + SAB_SLOT_TELEMETRY_OFFSET,
      SAB_TELEMETRY_LEN,
    ),
    commandedThrottle: new Float32Array(
      sab,
      baseByteOffset + SAB_SLOT_THROTTLE_OFFSET,
      THROTTLE_BUFFER_LEN,
    ),
    rcsThrusters: new Float32Array(sab, baseByteOffset + SAB_SLOT_RCS_OFFSET, RCS_BUFFER_LEN),
    psiField: new Float32Array(sab, baseByteOffset + SAB_SLOT_PSI_OFFSET, PSI_BUFFER_LEN),
    gncState: new Float32Array(sab, baseByteOffset + SAB_SLOT_GNC_OFFSET, GNC_BUFFER_LEN),
    thermal: new Float32Array(sab, baseByteOffset + SAB_SLOT_THERMAL_OFFSET, SAB_THERMAL_LEN),
  };
}

//Crea las vistas tipadas sobre SharedArrayBuffer una sola vez (0 asignaciones por frame)
export function createSabRuntimeViews(sab: SharedArrayBuffer): SabRuntimeViews {
  const ctrlI32 = new Int32Array(sab, SAB_CTRL_I32_OFFSET, SAB_CTRL_I32_LEN);
  const ctrlF64 = new Float64Array(sab, SAB_CTRL_F64_OFFSET, SAB_CTRL_F64_LEN);
  const slot0 = createSlotViews(sab, SAB_SLOT_0_OFFSET);
  const slot1 = createSlotViews(sab, SAB_SLOT_1_OFFSET);
  return {
    sab,
    ctrlI32,
    ctrlF64,
    slots: [slot0, slot1],
  };
}

function sanitizeMaxSteps(maxSteps: number): number {
  if (!Number.isFinite(maxSteps)) {
    return DEFAULT_MAX_STEPS_PER_FRAME;
  }
  const truncated = maxSteps | 0;
  return truncated < 1 ? 1 : truncated > 64 ? 64 : truncated;
}

//Acumulador de paso físico estrictamente fijo con tope max_steps_per_frame (Zero-GC)
export class FixedStepAccumulator {
  private accumulatorS = 0;
  private maxStepsPerFrame: number;
  private totalTicks = 0;

  constructor(maxStepsPerFrame = DEFAULT_MAX_STEPS_PER_FRAME) {
    this.maxStepsPerFrame = sanitizeMaxSteps(maxStepsPerFrame);
  }

  public getMaxStepsPerFrame(): number {
    return this.maxStepsPerFrame;
  }

  public setMaxStepsPerFrame(maxSteps: number): void {
    this.maxStepsPerFrame = sanitizeMaxSteps(maxSteps);
  }

  public getTotalTicks(): number {
    return this.totalTicks;
  }

  public reset(): void {
    this.accumulatorS = 0;
    this.totalTicks = 0;
  }

  //Devuelve cuántos ticks fijos (dt=1/120 s) ejecutar sin espiral de muerte en dispositivos lentos
  public advance(rawFrameDtSeconds: number, timeScale = 1): number {
    const dt = Number.isFinite(rawFrameDtSeconds) && rawFrameDtSeconds > 0 ? rawFrameDtSeconds : 0;
    const scale =
      Number.isFinite(timeScale) && timeScale > 0 ? (timeScale > 30 ? 30 : timeScale) : 1;
    const stepCap =
      scale <= 1
        ? this.maxStepsPerFrame
        : Math.min(Math.ceil(this.maxStepsPerFrame * scale), 60);

    this.accumulatorS += dt * scale;
    let steps = 0;
    while (this.accumulatorS >= FIXED_PHYSICS_DT_S - 1e-12 && steps < stepCap) {
      this.accumulatorS -= FIXED_PHYSICS_DT_S;
      if (this.accumulatorS < 0) {
        this.accumulatorS = 0;
      }
      steps = (steps + 1) | 0;
    }
    //Descarta exceso acumulado cuando se alcanza el tope para correr en cámara lenta determinista
    if (steps >= stepCap && this.accumulatorS >= FIXED_PHYSICS_DT_S) {
      this.accumulatorS = 0;
    }
    this.totalTicks = (this.totalTicks + steps) | 0;
    return steps;
  }
}

export const VISUAL_QUALITY_HIGH = 0;
export const VISUAL_QUALITY_MEDIUM = 1;
export const VISUAL_QUALITY_LOW = 2;

//Gobernador adaptativo estrictamente visual (>16.6 ms degrada partículas PSI y sombras, nunca dt ni f64)
export class VisualQualityGovernor {
  private tier = VISUAL_QUALITY_HIGH;
  private smoothedFrameMs = FRAME_BUDGET_MS;
  private overBudgetFrames = 0;
  private underBudgetFrames = 0;
  private readonly budgetMs: number;

  constructor(budgetMs = FRAME_BUDGET_MS) {
    this.budgetMs = budgetMs;
  }

  public getTier(): number {
    return this.tier;
  }

  public getSmoothedFrameMs(): number {
    return this.smoothedFrameMs;
  }

  public getShadowsEnabled(): boolean {
    return this.tier === VISUAL_QUALITY_HIGH;
  }

  public getPsiParticleScale(): number {
    if (this.tier === VISUAL_QUALITY_HIGH) {
      return 1.0;
    }
    if (this.tier === VISUAL_QUALITY_MEDIUM) {
      return 0.5;
    }
    return 0.15;
  }

  public getMaxPixelRatio(): number {
    if (this.tier === VISUAL_QUALITY_HIGH) {
      return 2.0;
    }
    if (this.tier === VISUAL_QUALITY_MEDIUM) {
      return 1.5;
    }
    return 1.0;
  }

  public reset(): void {
    this.tier = VISUAL_QUALITY_HIGH;
    this.smoothedFrameMs = this.budgetMs;
    this.overBudgetFrames = 0;
    this.underBudgetFrames = 0;
  }

  //Registra la duración real del frame (ms) y retorna true solo si cambió el nivel de calidad visual
  public recordFrameMs(frameMs: number): boolean {
    if (!Number.isFinite(frameMs) || frameMs < 0) {
      return false;
    }
    const clampedMs = frameMs > 250 ? 250 : frameMs;
    this.smoothedFrameMs = this.smoothedFrameMs * 0.85 + clampedMs * 0.15;

    if (clampedMs > this.budgetMs && this.smoothedFrameMs > this.budgetMs) {
      this.overBudgetFrames = (this.overBudgetFrames + 1) | 0;
      this.underBudgetFrames = 0;
      if (this.overBudgetFrames >= 10 && this.tier < VISUAL_QUALITY_LOW) {
        this.tier = (this.tier + 1) | 0;
        this.overBudgetFrames = 0;
        return true;
      }
      return false;
    }

    if (this.smoothedFrameMs < this.budgetMs * 0.8) {
      this.underBudgetFrames = (this.underBudgetFrames + 1) | 0;
      this.overBudgetFrames = 0;
      if (this.underBudgetFrames >= 90 && this.tier > VISUAL_QUALITY_HIGH) {
        this.tier = (this.tier - 1) | 0;
        this.underBudgetFrames = 0;
        return true;
      }
      return false;
    }

    this.overBudgetFrames = 0;
    this.underBudgetFrames = 0;
    return false;
  }
}

export type WorkerInboundMessage =
  | { readonly type: "init"; readonly sab: SharedArrayBuffer }
  | { readonly type: "wake" }
  | {
      readonly type: "init_mission_json";
      readonly requestId: number;
      readonly planetJson: string;
      readonly vehicleJson: string;
      readonly missionJson: string;
    };

export type WorkerOutboundMessage =
  | { readonly type: "ready" }
  | { readonly type: "error"; readonly message: string }
  | {
      readonly type: "mission_loaded";
      readonly requestId: number;
      readonly ok: boolean;
      readonly error?: string;
    };
