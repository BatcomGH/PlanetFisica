//Web Worker dedicado para física Rust/WASM con doble buffer lock-free sobre SharedArrayBuffer (G6a).

import { WasmAeroBridge } from "../wasm_bridge";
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
  CTRL_CMD_ACK_SEQ,
  CTRL_CMD_MASK,
  CTRL_COMPLETED_TICKS,
  CTRL_F64_MANUAL_BANK_RAD,
  CTRL_MANUAL_BANK_FLAG,
  CTRL_PENDING_TICKS,
  CTRL_PLANET_PRESET,
  CTRL_SEED,
  CTRL_SNAPSHOT_SEQ,
  CTRL_WAKE_SEQ,
  CTRL_WORKER_STATE,
  FIXED_PHYSICS_DT_S,
  type SabRuntimeViews,
  WORKER_STATE_DISPOSED,
  WORKER_STATE_ERROR,
  WORKER_STATE_READY,
  type WorkerInboundMessage,
  type WorkerOutboundMessage,
} from "./sim_protocol";

interface DedicatedWorkerLike {
  onmessage: ((event: MessageEvent<WorkerInboundMessage>) => void) | null;
  postMessage(message: WorkerOutboundMessage): void;
  close(): void;
}

interface AtomicsWaitAsyncResult {
  readonly async: boolean;
  readonly value: Promise<"ok" | "not-equal" | "timed-out"> | "ok" | "not-equal" | "timed-out";
}

interface AtomicsWithWaitAsync {
  waitAsync?: (
    typedArray: Int32Array,
    index: number,
    value: number,
    timeout?: number,
  ) => AtomicsWaitAsyncResult;
}

const workerScope = globalThis as unknown as DedicatedWorkerLike;
const atomicsExt = Atomics as unknown as AtomicsWithWaitAsync;

let bridge: WasmAeroBridge | null = null;
let views: SabRuntimeViews | null = null;
let waitingForWake = false;
let pumpScheduled = false;
let disposed = false;

//Publica una instantánea coherente en el slot inactivo y cambia CTRL_ACTIVE_SLOT atómicamente
function publishSnapshot(): void {
  if (bridge === null || views === null) {
    return;
  }
  const ctrlI32 = views.ctrlI32;
  const nextSlot = (Atomics.load(ctrlI32, CTRL_ACTIVE_SLOT) ^ 1) & 1;
  const slot = views.slots[nextSlot];
  if (slot === undefined) {
    return;
  }

  bridge.readWorldCoordsInto(slot.metaF64, 0);
  slot.transforms.set(bridge.transforms);
  slot.telemetry.set(bridge.telemetry);
  slot.commandedThrottle.set(bridge.commandedThrottle);
  slot.rcsThrusters.set(bridge.rcsThrusters);
  slot.psiField.set(bridge.psiField);
  slot.gncState.set(bridge.gncState);
  slot.thermal.set(bridge.thermal);

  Atomics.store(ctrlI32, CTRL_ACTIVE_SLOT, nextSlot);
  Atomics.add(ctrlI32, CTRL_SNAPSHOT_SEQ, 1);
}

function syncUserInputs(): void {
  if (bridge === null || views === null) {
    return;
  }
  const ctrlI32 = views.ctrlI32;
  const autoSeq = Atomics.load(ctrlI32, CTRL_AUTO_SEQ) !== 0;
  const manualBankFlag = Atomics.load(ctrlI32, CTRL_MANUAL_BANK_FLAG) !== 0;
  bridge.setAutoSequence(autoSeq);
  bridge.setTimeScale(1.0);
  if (manualBankFlag) {
    bridge.setManualBankAngle(views.ctrlF64[CTRL_F64_MANUAL_BANK_RAD] ?? 0);
  } else {
    bridge.setManualBankAngle(null);
  }
}

function scheduleNextWait(): void {
  if (disposed || views === null || waitingForWake) {
    return;
  }
  const ctrlI32 = views.ctrlI32;
  const seenWake = Atomics.load(ctrlI32, CTRL_WAKE_SEQ);
  if (
    Atomics.load(ctrlI32, CTRL_PENDING_TICKS) > 0 ||
    Atomics.load(ctrlI32, CTRL_CMD_MASK) !== 0
  ) {
    schedulePump();
    return;
  }

  if (typeof atomicsExt.waitAsync === "function") {
    const res = atomicsExt.waitAsync(ctrlI32, CTRL_WAKE_SEQ, seenWake);
    if (!res.async) {
      schedulePump();
      return;
    }
    waitingForWake = true;
    void Promise.resolve(res.value).then(() => {
      waitingForWake = false;
      schedulePump();
    });
  }
}

function schedulePump(): void {
  if (disposed || pumpScheduled) {
    return;
  }
  pumpScheduled = true;
  queueMicrotask(drainWork);
}

//Drena comandos discretos y ticks fijos pendientes sin asignar objetos en el lazo caliente
function drainWork(): void {
  pumpScheduled = false;
  if (disposed || bridge === null || views === null) {
    return;
  }

  const ctrlI32 = views.ctrlI32;
  let dirty = false;

  const cmdMask = Atomics.exchange(ctrlI32, CTRL_CMD_MASK, 0);
  if ((cmdMask & CMD_DISPOSE) !== 0) {
    disposed = true;
    bridge.dispose();
    bridge = null;
    Atomics.store(ctrlI32, CTRL_WORKER_STATE, WORKER_STATE_DISPOSED);
    workerScope.close();
    return;
  }

  if ((cmdMask & CMD_SYNC_INPUTS) !== 0) {
    syncUserInputs();
  }

  if ((cmdMask & CMD_RESET_ENTRY) !== 0) {
    const seed = Atomics.load(ctrlI32, CTRL_SEED) >>> 0;
    const planetPreset = Atomics.load(ctrlI32, CTRL_PLANET_PRESET) >>> 0;
    bridge.resetMars2020EntryOnPlanet(planetPreset, seed);
    syncUserInputs();
    Atomics.store(ctrlI32, CTRL_PENDING_TICKS, 0);
    Atomics.store(ctrlI32, CTRL_COMPLETED_TICKS, 0);
    Atomics.add(ctrlI32, CTRL_CMD_ACK_SEQ, 1);
    dirty = true;
  }

  if ((cmdMask & CMD_RESET_SKYCRANE) !== 0) {
    const seed = Atomics.load(ctrlI32, CTRL_SEED) >>> 0;
    const planetPreset = Atomics.load(ctrlI32, CTRL_PLANET_PRESET) >>> 0;
    bridge.resetSkycraneLandingOnPlanet(planetPreset, seed);
    syncUserInputs();
    Atomics.store(ctrlI32, CTRL_PENDING_TICKS, 0);
    Atomics.store(ctrlI32, CTRL_COMPLETED_TICKS, 0);
    Atomics.add(ctrlI32, CTRL_CMD_ACK_SEQ, 1);
    dirty = true;
  }

  if ((cmdMask & CMD_TRIGGER_SKYCRANE) !== 0) {
    bridge.triggerSkycranePhase();
    syncUserInputs();
    Atomics.store(ctrlI32, CTRL_PENDING_TICKS, 0);
    Atomics.add(ctrlI32, CTRL_CMD_ACK_SEQ, 1);
    dirty = true;
  }

  if ((cmdMask & CMD_DEPLOY_PARACHUTE) !== 0) {
    if (bridge.deployParachute()) {
      dirty = true;
    }
  }

  if ((cmdMask & CMD_EJECT_HEATSHIELD) !== 0) {
    if (bridge.ejectHeatshield()) {
      dirty = true;
    }
  }

  const ticksToRun = Atomics.exchange(ctrlI32, CTRL_PENDING_TICKS, 0);
  if (ticksToRun > 0) {
    for (let i = 0; i < ticksToRun; i = (i + 1) | 0) {
      bridge.step(FIXED_PHYSICS_DT_S);
    }
    Atomics.add(ctrlI32, CTRL_COMPLETED_TICKS, ticksToRun);
    dirty = true;
  }

  if (dirty) {
    publishSnapshot();
  }

  scheduleNextWait();
}

async function handleInit(sab: SharedArrayBuffer): Promise<void> {
  try {
    views = createSabRuntimeViews(sab);
    bridge = await WasmAeroBridge.create();
    bridge.setTimeScale(1.0);
    bridge.setAutoSequence(true);
    publishSnapshot();
    Atomics.store(views.ctrlI32, CTRL_WORKER_STATE, WORKER_STATE_READY);
    Atomics.notify(views.ctrlI32, CTRL_WORKER_STATE, 1);
    workerScope.postMessage({ type: "ready" });
    scheduleNextWait();
  } catch (err: unknown) {
    if (views !== null) {
      Atomics.store(views.ctrlI32, CTRL_WORKER_STATE, WORKER_STATE_ERROR);
      Atomics.notify(views.ctrlI32, CTRL_WORKER_STATE, 1);
    }
    const message = err instanceof Error ? err.message : String(err);
    workerScope.postMessage({ type: "error", message });
  }
}

workerScope.onmessage = (event: MessageEvent<WorkerInboundMessage>): void => {
  const msg = event.data;
  if (msg.type === "init") {
    void handleInit(msg.sab);
    return;
  }
  if (msg.type === "wake") {
    schedulePump();
    return;
  }
  if (msg.type === "init_mission_json") {
    if (bridge === null || views === null) {
      workerScope.postMessage({
        type: "mission_loaded",
        requestId: msg.requestId,
        ok: false,
        error: "Worker no inicializado",
      });
      return;
    }
    try {
      bridge.initMissionFromJson(msg.planetJson, msg.vehicleJson, msg.missionJson);
      bridge.setTimeScale(1.0);
      Atomics.store(views.ctrlI32, CTRL_PENDING_TICKS, 0);
      Atomics.store(views.ctrlI32, CTRL_COMPLETED_TICKS, 0);
      publishSnapshot();
      workerScope.postMessage({
        type: "mission_loaded",
        requestId: msg.requestId,
        ok: true,
      });
    } catch (err: unknown) {
      const error = err instanceof Error ? err.message : String(err);
      workerScope.postMessage({
        type: "mission_loaded",
        requestId: msg.requestId,
        ok: false,
        error,
      });
    }
  }
};
