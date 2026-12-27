//Cliente unificado de simulación: Web Worker + SharedArrayBuffer con fallback transparente al hilo principal (G6a).

import type * as THREE from "three";
import {
  FLOATS_PER_TRANSFORM,
  PLANET_PRESET_MARS,
  TEL_BODY_MASK,
  WasmAeroBridge,
} from "../wasm_bridge";
import {
  CMD_DEPLOY_PARACHUTE,
  CMD_DISPOSE,
  CMD_EJECT_HEATSHIELD,
  CMD_RESET_ENTRY,
  CMD_RESET_SKYCRANE,
  CMD_SYNC_INPUTS,
  CMD_TRIGGER_SKYCRANE,
  createSabRuntimeViews,
  CTRL_ACTIVE_SLOT,
  CTRL_AUTO_SEQ,
  CTRL_CMD_MASK,
  CTRL_COMPLETED_TICKS,
  CTRL_F64_MANUAL_BANK_RAD,
  CTRL_F64_TIME_SCALE,
  CTRL_MANUAL_BANK_FLAG,
  CTRL_PENDING_TICKS,
  CTRL_PLANET_PRESET,
  CTRL_SEED,
  CTRL_WAKE_SEQ,
  DEFAULT_MAX_STEPS_PER_FRAME,
  FIXED_PHYSICS_DT_S,
  FixedStepAccumulator,
  META_CRAFT_X,
  META_CRAFT_Y,
  META_CRAFT_Z,
  META_ORIGIN_X,
  META_ORIGIN_Y,
  META_ORIGIN_Z,
  META_SIM_TIME_S,
  SAB_TOTAL_BYTES,
  type SabRuntimeViews,
  type SabSlotViews,
  type WorkerOutboundMessage,
} from "./sim_protocol";

export type SimulationExecutionMode = "worker-sab" | "main-thread";

export interface SimulationRuntimeCapabilities {
  readonly crossOriginIsolated: boolean;
  readonly sharedArrayBufferSupported: boolean;
  readonly workerSupported: boolean;
  readonly canUseWorkerSab: boolean;
}

export interface CreateSimulationRuntimeOptions {
  readonly maxStepsPerFrame?: number;
  readonly forceMainThread?: boolean;
}

//Contrato Zero-GC común para ejecución en Web Worker + SAB y fallback en hilo principal
export interface ISimulationRuntime {
  readonly mode: SimulationExecutionMode;
  readonly crossOriginIsolated: boolean;
  readonly fixedDtSeconds: number;
  readonly transforms: Float32Array;
  readonly telemetry: Float32Array;
  readonly thermal: Float32Array;
  readonly commandedThrottle: Float32Array;
  readonly rcsThrusters: Float32Array;
  readonly psiField: Float32Array;
  readonly gncState: Float32Array;

  getMaxStepsPerFrame(): number;
  setMaxStepsPerFrame(maxSteps: number): void;
  getCompletedTicks(): number;
  getSimTimeSeconds(): number;

  setTimeScale(scale: number): void;
  setAutoSequence(enabled: boolean): void;
  setManualBankAngle(bankRad: number | null): void;

  resetMars2020Entry(seed: number, planetId?: number): void;
  resetSkycraneLanding(seed: number, planetId?: number): void;
  deployParachute(): void;
  ejectHeatshield(): void;
  triggerSkycranePhase(): void;
  initMissionFromJson(planetJson: string, vehicleJson: string, missionJson: string): Promise<void>;

  stepFrame(rawFrameDtSeconds: number): number;

  readOriginWorld(out: THREE.Vector3): THREE.Vector3;
  readCraftWorld(out: THREE.Vector3): THREE.Vector3;
  readBodyTransform(slot: number, outPos: THREE.Vector3, outQuat: THREE.Quaternion): void;
  isBodySlotActive(slot: number): boolean;
  dispose(): void;
}

//Inspecciona capacidades de aislamiento COOP/COEP y SharedArrayBuffer sin lanzar excepciones
export function detectSimulationCapabilities(): SimulationRuntimeCapabilities {
  const crossOriginIsolated = Boolean(
    (globalThis as { readonly crossOriginIsolated?: boolean }).crossOriginIsolated,
  );
  const sharedArrayBufferSupported = typeof SharedArrayBuffer === "function";
  const workerSupported = typeof Worker === "function";
  return {
    crossOriginIsolated,
    sharedArrayBufferSupported,
    workerSupported,
    canUseWorkerSab: crossOriginIsolated && sharedArrayBufferSupported && workerSupported,
  };
}

//Ejecución en hilo principal (fallback automático cuando crossOriginIsolated === false)
export class MainThreadSimulationRuntime implements ISimulationRuntime {
  public readonly mode: SimulationExecutionMode = "main-thread";
  public readonly crossOriginIsolated: boolean;
  public readonly fixedDtSeconds = FIXED_PHYSICS_DT_S;

  private readonly bridge: WasmAeroBridge;
  private readonly accumulator: FixedStepAccumulator;
  private timeScale = 1.0;
  private completedTicks = 0;
  private disposed = false;

  constructor(bridge: WasmAeroBridge, maxStepsPerFrame = DEFAULT_MAX_STEPS_PER_FRAME) {
    this.bridge = bridge;
    this.bridge.setTimeScale(1.0);
    this.accumulator = new FixedStepAccumulator(maxStepsPerFrame);
    this.crossOriginIsolated = detectSimulationCapabilities().crossOriginIsolated;
  }

  public get transforms(): Float32Array {
    return this.bridge.transforms;
  }

  public get telemetry(): Float32Array {
    return this.bridge.telemetry;
  }

  public get thermal(): Float32Array {
    return this.bridge.thermal;
  }

  public get commandedThrottle(): Float32Array {
    return this.bridge.commandedThrottle;
  }

  public get rcsThrusters(): Float32Array {
    return this.bridge.rcsThrusters;
  }

  public get psiField(): Float32Array {
    return this.bridge.psiField;
  }

  public get gncState(): Float32Array {
    return this.bridge.gncState;
  }

  public getBridge(): WasmAeroBridge {
    return this.bridge;
  }

  public getMaxStepsPerFrame(): number {
    return this.accumulator.getMaxStepsPerFrame();
  }

  public setMaxStepsPerFrame(maxSteps: number): void {
    this.accumulator.setMaxStepsPerFrame(maxSteps);
  }

  public getCompletedTicks(): number {
    return this.completedTicks;
  }

  public getSimTimeSeconds(): number {
    return this.bridge.getSimTimeSeconds();
  }

  public setTimeScale(scale: number): void {
    this.timeScale = Number.isFinite(scale) && scale > 0 ? Math.min(scale, 30) : 1.0;
    this.bridge.setTimeScale(1.0);
  }

  public setAutoSequence(enabled: boolean): void {
    this.bridge.setAutoSequence(enabled);
  }

  public setManualBankAngle(bankRad: number | null): void {
    this.bridge.setManualBankAngle(bankRad);
  }

  public resetMars2020Entry(seed: number, planetId = PLANET_PRESET_MARS): void {
    this.accumulator.reset();
    this.completedTicks = 0;
    this.bridge.setTimeScale(1.0);
    this.bridge.resetMars2020EntryOnPlanet(planetId, seed);
  }

  public resetSkycraneLanding(seed: number, planetId = PLANET_PRESET_MARS): void {
    this.accumulator.reset();
    this.completedTicks = 0;
    this.bridge.setTimeScale(1.0);
    this.bridge.resetSkycraneLandingOnPlanet(planetId, seed);
  }

  public deployParachute(): void {
    this.bridge.deployParachute();
  }

  public ejectHeatshield(): void {
    this.bridge.ejectHeatshield();
  }

  public triggerSkycranePhase(): void {
    this.accumulator.reset();
    this.bridge.setTimeScale(1.0);
    this.bridge.triggerSkycranePhase();
  }

  public initMissionFromJson(
    planetJson: string,
    vehicleJson: string,
    missionJson: string,
  ): Promise<void> {
    this.accumulator.reset();
    this.completedTicks = 0;
    this.bridge.initMissionFromJson(planetJson, vehicleJson, missionJson);
    this.bridge.setTimeScale(1.0);
    return Promise.resolve();
  }

  //Avanza el motor en ticks fijos exactos (dt=1/120 s) respetando max_steps_per_frame
  public stepFrame(rawFrameDtSeconds: number): number {
    if (this.disposed) {
      return 0;
    }
    const ticks = this.accumulator.advance(rawFrameDtSeconds, this.timeScale);
    for (let i = 0; i < ticks; i = (i + 1) | 0) {
      this.bridge.step(FIXED_PHYSICS_DT_S);
    }
    this.completedTicks = (this.completedTicks + ticks) | 0;
    return ticks;
  }

  public readOriginWorld(out: THREE.Vector3): THREE.Vector3 {
    return this.bridge.readOriginWorld(out);
  }

  public readCraftWorld(out: THREE.Vector3): THREE.Vector3 {
    return this.bridge.readCraftWorld(out);
  }

  public readBodyTransform(
    slot: number,
    outPos: THREE.Vector3,
    outQuat: THREE.Quaternion,
  ): void {
    this.bridge.readBodyTransform(slot, outPos, outQuat);
  }

  public isBodySlotActive(slot: number): boolean {
    return this.bridge.isBodySlotActive(slot);
  }

  public dispose(): void {
    if (this.disposed) {
      return;
    }
    this.disposed = true;
    this.bridge.dispose();
  }
}

interface PendingMissionRequest {
  readonly resolve: () => void;
  readonly reject: (err: Error) => void;
}

//Ejecución concurrente en Web Worker + SharedArrayBuffer sin asignaciones por frame en rAF
export class WorkerSabSimulationRuntime implements ISimulationRuntime {
  public readonly mode: SimulationExecutionMode = "worker-sab";
  public readonly crossOriginIsolated = true;
  public readonly fixedDtSeconds = FIXED_PHYSICS_DT_S;

  private readonly worker: Worker;
  private readonly views: SabRuntimeViews;
  private readonly accumulator: FixedStepAccumulator;
  private readonly useAtomicsWaitAsync: boolean;
  private readonly pendingMissionRequests = new Map<number, PendingMissionRequest>();
  private nextRequestId = 1;
  private timeScale = 1.0;
  private disposed = false;

  private constructor(
    worker: Worker,
    views: SabRuntimeViews,
    maxStepsPerFrame: number,
  ) {
    this.worker = worker;
    this.views = views;
    this.accumulator = new FixedStepAccumulator(maxStepsPerFrame);
    this.useAtomicsWaitAsync =
      typeof (Atomics as unknown as { waitAsync?: unknown }).waitAsync === "function";

    this.worker.onmessage = (event: MessageEvent<WorkerOutboundMessage>): void => {
      const msg = event.data;
      if (msg.type === "mission_loaded") {
        const pending = this.pendingMissionRequests.get(msg.requestId);
        if (pending !== undefined) {
          this.pendingMissionRequests.delete(msg.requestId);
          if (msg.ok) {
            pending.resolve();
          } else {
            pending.reject(new Error(msg.error ?? "Error cargando misión en Worker"));
          }
        }
      }
    };
  }

  public static async create(
    maxStepsPerFrame = DEFAULT_MAX_STEPS_PER_FRAME,
  ): Promise<WorkerSabSimulationRuntime> {
    const sab = new SharedArrayBuffer(SAB_TOTAL_BYTES);
    const views = createSabRuntimeViews(sab);
    Atomics.store(views.ctrlI32, CTRL_AUTO_SEQ, 1);
    views.ctrlF64[CTRL_F64_TIME_SCALE] = 1.0;

    const worker = new Worker(new URL("./sim_worker.ts", import.meta.url), {
      type: "module",
    });

    await new Promise<void>((resolve, reject) => {
      const onMessage = (event: MessageEvent<WorkerOutboundMessage>): void => {
        const msg = event.data;
        if (msg.type === "ready") {
          cleanup();
          resolve();
        } else if (msg.type === "error") {
          cleanup();
          reject(new Error(msg.message));
        }
      };
      const onError = (event: ErrorEvent): void => {
        cleanup();
        reject(new Error(event.message || "Fallo al iniciar Web Worker de física"));
      };
      const cleanup = (): void => {
        worker.removeEventListener("message", onMessage);
        worker.removeEventListener("error", onError);
      };
      worker.addEventListener("message", onMessage);
      worker.addEventListener("error", onError);
      worker.postMessage({ type: "init", sab });
    });

    return new WorkerSabSimulationRuntime(worker, views, maxStepsPerFrame);
  }

  private activeSlot(): SabSlotViews {
    const idx = Atomics.load(this.views.ctrlI32, CTRL_ACTIVE_SLOT) & 1;
    return this.views.slots[idx] ?? this.views.slots[0];
  }

  private notifyWorker(): void {
    Atomics.add(this.views.ctrlI32, CTRL_WAKE_SEQ, 1);
    Atomics.notify(this.views.ctrlI32, CTRL_WAKE_SEQ, 1);
    if (!this.useAtomicsWaitAsync) {
      this.worker.postMessage({ type: "wake" });
    }
  }

  public get transforms(): Float32Array {
    return this.activeSlot().transforms;
  }

  public get telemetry(): Float32Array {
    return this.activeSlot().telemetry;
  }

  public get thermal(): Float32Array {
    return this.activeSlot().thermal;
  }

  public get commandedThrottle(): Float32Array {
    return this.activeSlot().commandedThrottle;
  }

  public get rcsThrusters(): Float32Array {
    return this.activeSlot().rcsThrusters;
  }

  public get psiField(): Float32Array {
    return this.activeSlot().psiField;
  }

  public get gncState(): Float32Array {
    return this.activeSlot().gncState;
  }

  public getMaxStepsPerFrame(): number {
    return this.accumulator.getMaxStepsPerFrame();
  }

  public setMaxStepsPerFrame(maxSteps: number): void {
    this.accumulator.setMaxStepsPerFrame(maxSteps);
  }

  public getCompletedTicks(): number {
    return Atomics.load(this.views.ctrlI32, CTRL_COMPLETED_TICKS);
  }

  public getSimTimeSeconds(): number {
    return this.activeSlot().metaF64[META_SIM_TIME_S] ?? 0;
  }

  public setTimeScale(scale: number): void {
    this.timeScale = Number.isFinite(scale) && scale > 0 ? Math.min(scale, 30) : 1.0;
    this.views.ctrlF64[CTRL_F64_TIME_SCALE] = this.timeScale;
  }

  public setAutoSequence(enabled: boolean): void {
    Atomics.store(this.views.ctrlI32, CTRL_AUTO_SEQ, enabled ? 1 : 0);
    Atomics.or(this.views.ctrlI32, CTRL_CMD_MASK, CMD_SYNC_INPUTS);
    this.notifyWorker();
  }

  public setManualBankAngle(bankRad: number | null): void {
    if (bankRad === null) {
      Atomics.store(this.views.ctrlI32, CTRL_MANUAL_BANK_FLAG, 0);
    } else {
      this.views.ctrlF64[CTRL_F64_MANUAL_BANK_RAD] = bankRad;
      Atomics.store(this.views.ctrlI32, CTRL_MANUAL_BANK_FLAG, 1);
    }
    Atomics.or(this.views.ctrlI32, CTRL_CMD_MASK, CMD_SYNC_INPUTS);
    this.notifyWorker();
  }

  public resetMars2020Entry(seed: number, planetId = PLANET_PRESET_MARS): void {
    this.accumulator.reset();
    Atomics.store(this.views.ctrlI32, CTRL_SEED, seed | 0);
    Atomics.store(this.views.ctrlI32, CTRL_PLANET_PRESET, planetId | 0);
    Atomics.store(this.views.ctrlI32, CTRL_PENDING_TICKS, 0);
    Atomics.or(this.views.ctrlI32, CTRL_CMD_MASK, CMD_RESET_ENTRY);
    this.notifyWorker();
  }

  public resetSkycraneLanding(seed: number, planetId = PLANET_PRESET_MARS): void {
    this.accumulator.reset();
    Atomics.store(this.views.ctrlI32, CTRL_SEED, seed | 0);
    Atomics.store(this.views.ctrlI32, CTRL_PLANET_PRESET, planetId | 0);
    Atomics.store(this.views.ctrlI32, CTRL_PENDING_TICKS, 0);
    Atomics.or(this.views.ctrlI32, CTRL_CMD_MASK, CMD_RESET_SKYCRANE);
    this.notifyWorker();
  }

  public deployParachute(): void {
    Atomics.or(this.views.ctrlI32, CTRL_CMD_MASK, CMD_DEPLOY_PARACHUTE);
    this.notifyWorker();
  }

  public ejectHeatshield(): void {
    Atomics.or(this.views.ctrlI32, CTRL_CMD_MASK, CMD_EJECT_HEATSHIELD);
    this.notifyWorker();
  }

  public triggerSkycranePhase(): void {
    this.accumulator.reset();
    Atomics.store(this.views.ctrlI32, CTRL_PENDING_TICKS, 0);
    Atomics.or(this.views.ctrlI32, CTRL_CMD_MASK, CMD_TRIGGER_SKYCRANE);
    this.notifyWorker();
  }

  public initMissionFromJson(
    planetJson: string,
    vehicleJson: string,
    missionJson: string,
  ): Promise<void> {
    if (this.disposed) {
      return Promise.reject(new Error("Runtime de simulación liberado"));
    }
    this.accumulator.reset();
    const requestId = this.nextRequestId;
    this.nextRequestId = (this.nextRequestId + 1) | 0;
    return new Promise<void>((resolve, reject) => {
      this.pendingMissionRequests.set(requestId, { resolve, reject });
      this.worker.postMessage({
        type: "init_mission_json",
        requestId,
        planetJson,
        vehicleJson,
        missionJson,
      });
    });
  }

  //Encola ticks fijos en el SharedArrayBuffer sin crear objetos ni usar postMessage
  public stepFrame(rawFrameDtSeconds: number): number {
    if (this.disposed) {
      return 0;
    }
    const ticks = this.accumulator.advance(rawFrameDtSeconds, this.timeScale);
    if (ticks <= 0) {
      return 0;
    }
    const ctrlI32 = this.views.ctrlI32;
    const maxQueued =
      this.timeScale <= 1
        ? this.accumulator.getMaxStepsPerFrame()
        : Math.min(Math.ceil(this.accumulator.getMaxStepsPerFrame() * this.timeScale), 60);
    const pending = Atomics.load(ctrlI32, CTRL_PENDING_TICKS);
    const allowed = maxQueued - pending;
    if (allowed <= 0) {
      return 0;
    }
    const enqueue = ticks < allowed ? ticks : allowed;
    Atomics.add(ctrlI32, CTRL_PENDING_TICKS, enqueue);
    this.notifyWorker();
    return enqueue;
  }

  public readOriginWorld(out: THREE.Vector3): THREE.Vector3 {
    const meta = this.activeSlot().metaF64;
    return out.set(meta[META_ORIGIN_X] ?? 0, meta[META_ORIGIN_Y] ?? 0, meta[META_ORIGIN_Z] ?? 0);
  }

  public readCraftWorld(out: THREE.Vector3): THREE.Vector3 {
    const meta = this.activeSlot().metaF64;
    return out.set(meta[META_CRAFT_X] ?? 0, meta[META_CRAFT_Y] ?? 0, meta[META_CRAFT_Z] ?? 0);
  }

  public readBodyTransform(
    slot: number,
    outPos: THREE.Vector3,
    outQuat: THREE.Quaternion,
  ): void {
    const tf = this.activeSlot().transforms;
    const base = slot * FLOATS_PER_TRANSFORM;
    outPos.set(tf[base] ?? 0, tf[base + 1] ?? 0, tf[base + 2] ?? 0);
    outQuat.set(tf[base + 3] ?? 0, tf[base + 4] ?? 0, tf[base + 5] ?? 0, tf[base + 6] ?? 1);
  }

  public isBodySlotActive(slot: number): boolean {
    const mask = (this.activeSlot().telemetry[TEL_BODY_MASK] ?? 0) | 0;
    return (mask & (1 << slot)) !== 0;
  }

  public dispose(): void {
    if (this.disposed) {
      return;
    }
    this.disposed = true;
    for (const pending of this.pendingMissionRequests.values()) {
      pending.reject(new Error("Runtime de simulación liberado"));
    }
    this.pendingMissionRequests.clear();
    Atomics.or(this.views.ctrlI32, CTRL_CMD_MASK, CMD_DISPOSE);
    this.notifyWorker();
    this.worker.terminate();
  }
}

//Crea el runtime óptimo: Worker + SharedArrayBuffer si hay aislamiento COOP/COEP, si no hilo principal
export async function createSimulationRuntime(
  options: CreateSimulationRuntimeOptions = {},
): Promise<ISimulationRuntime> {
  const maxSteps = options.maxStepsPerFrame ?? DEFAULT_MAX_STEPS_PER_FRAME;
  const caps = detectSimulationCapabilities();

  if (!options.forceMainThread && caps.canUseWorkerSab) {
    try {
      return await WorkerSabSimulationRuntime.create(maxSteps);
    } catch (err: unknown) {
      console.warn("Fallback al hilo principal tras fallo de Worker/SAB:", err);
    }
  }

  const bridge = await WasmAeroBridge.create();
  return new MainThreadSimulationRuntime(bridge, maxSteps);
}
