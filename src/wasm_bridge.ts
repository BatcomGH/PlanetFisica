import * as THREE from "three";
import initWasm, {
  AeroEngine,
  type InitOutput,
} from "../submotor_fisicas/crates/aero_engine/pkg/aero_engine.js";
import wasmUrl from "../submotor_fisicas/crates/aero_engine/pkg/aero_engine_bg.wasm?url";

//Constantes de diseño de buffers Zero-Copy (deben coincidir exactamente con crates/aero_engine/src/lib.rs)
export const FLOATS_PER_TRANSFORM = 7;

export const BODY_SLOT_PRIMARY = 0;
export const BODY_SLOT_HEATSHIELD = 1;
export const BODY_SLOT_CANOPY = 2;
export const BODY_SLOT_SKYCRANE = 3;
export const BODY_SLOT_ROVER = 4;
export const BODY_SLOT_LEFT_ROCKER = 5;
export const BODY_SLOT_RIGHT_ROCKER = 6;

export const TEL_SIM_TIME_S = 0;
export const TEL_ALTITUDE_AGL_M = 1;
export const TEL_ALTITUDE_MOLA_M = 2;
export const TEL_REL_SPEED_M_S = 3;
export const TEL_HORIZ_SPEED_M_S = 4;
export const TEL_VERT_SPEED_M_S = 5;
export const TEL_MACH = 6;
export const TEL_DYNAMIC_PRESSURE_PA = 7;
export const TEL_KNUDSEN = 8;
export const TEL_G_LOAD = 9;
export const TEL_TILT_DEG = 10;
export const TEL_GRAVITY_M_S2 = 11;
export const TEL_STAG_HEAT_FLUX_W_M2 = 12;
export const TEL_MAX_WALL_TEMP_K = 13;
export const TEL_SHOCK_STANDOFF_M = 14;
export const TEL_RF_BLACKOUT = 15;
export const TEL_ACTIVE_BODIES = 16;
export const TEL_ORIGIN_SHIFTS = 17;
export const TEL_SHOCK_TEMP_K = 18;
export const TEL_LOG10_NE = 19;
export const TEL_PARACHUTE_TENSION_N = 20;
export const TEL_BRIDLE_TENSION_N = 21;
export const TEL_PSI_STAG_PA = 22;
export const TEL_PSI_RADIAL_OUTFLOW_M_S = 23;
export const TEL_PSI_DUST_INTENSITY = 24;
export const TEL_TOTAL_THRUST_N = 25;
export const TEL_FUEL_REMAINING_KG = 26;
export const TEL_BODY_MASK = 27;
export const TEL_EDL_PHASE = 28;
export const TEL_VEL_DIR_X = 29;
export const TEL_VEL_DIR_Y = 30;
export const TEL_VEL_DIR_Z = 31;

export const IN_BANK_ANGLE_RAD = 0;
export const IN_MANUAL_BANK_FLAG = 1;
export const IN_TIME_SCALE = 2;
export const IN_AUTO_SEQUENCE = 3;

export const THROTTLE_BUFFER_LEN = 8;
export const RCS_BUFFER_LEN = 8;
export const PSI_BUFFER_LEN = 16;
export const GNC_BUFFER_LEN = 16;

export const PSI_IMPACT_REL_X = 0;
export const PSI_IMPACT_REL_Y = 1;
export const PSI_IMPACT_REL_Z = 2;
export const PSI_STAG_PA = 3;
export const PSI_RADIAL_OUTFLOW_M_S = 4;
export const PSI_DUST_INTENSITY = 5;
export const PSI_WIND_X_M_S = 6;
export const PSI_WIND_Z_M_S = 7;
export const PSI_ACTIVE_HITS = 8;

export const GNC_STATE_ID = 0;
export const GNC_RANGE_TO_TARGET_M = 1;
export const GNC_CROSS_RANGE_M = 2;
export const GNC_CMD_BANK_DEG = 3;
export const GNC_EST_ALT_AGL_M = 4;
export const GNC_EST_MACH = 5;
export const GNC_EST_Q_PA = 6;
export const GNC_TDS_LOCKED = 7;
export const GNC_TRN_LOCKED = 8;
export const GNC_TARGET_X_M = 9;
export const GNC_TARGET_Z_M = 10;
export const GNC_RCS_FUEL_USED_KG = 11;
export const GNC_MLE_ACTIVE_COUNT = 12;
export const GNC_REVERSAL_COUNT = 13;
export const GNC_BRIDLES_ACTIVE = 14;

export const EDL_PHASE_EXOATM_PREP = 0;
export const EDL_PHASE_ENTRY = 1;
export const EDL_PHASE_SUFR = 2;
export const EDL_PHASE_PARACHUTE = 3;
export const EDL_PHASE_HEATSHIELD_SEP = 4;
export const EDL_PHASE_RADAR_TRN = 5;
export const EDL_PHASE_BACKSHELL_SEP_BAM = 6;
export const EDL_PHASE_POWERED_APPROACH = 7;
export const EDL_PHASE_CONST_VEL_DECEL = 8;
export const EDL_PHASE_SKYCRANE = 9;
export const EDL_PHASE_TOUCHDOWN = 10;

let wasmInitPromise: Promise<InitOutput> | null = null;
let wasmExportsCache: InitOutput | null = null;

//Inicializa el binario WASM compilado (rapier3d-f64 + motor aero + termodinámica) una sola vez
export function ensureAeroWasmInit(): Promise<InitOutput> {
  if (wasmExportsCache !== null) {
    return Promise.resolve(wasmExportsCache);
  }
  if (wasmInitPromise === null) {
    wasmInitPromise = initWasm({ module_or_path: wasmUrl }).then((exports) => {
      wasmExportsCache = exports;
      return exports;
    });
  }
  return wasmInitPromise;
}

//Puente Zero-Copy sobre WebAssembly.Memory: 0 bytes asignados en el heap de JS por frame
export class WasmAeroBridge {
  private readonly memory: WebAssembly.Memory;
  private readonly engine: AeroEngine;

  private readonly transformPtr: number;
  private readonly transformLen: number;
  private readonly telemetryPtr: number;
  private readonly telemetryLen: number;
  private readonly thermalPtr: number;
  private readonly thermalLen: number;
  private readonly inputPtr: number;
  private readonly inputLen: number;
  private readonly throttlePtr: number;
  private readonly throttleLen: number;
  private readonly rcsPtr: number;
  private readonly rcsLen: number;
  private readonly psiPtr: number;
  private readonly psiLen: number;
  private readonly gncPtr: number;
  private readonly gncLen: number;

  private lastBuffer: ArrayBufferLike | null = null;
  private transformsView: Float32Array = new Float32Array(0);
  private telemetryView: Float32Array = new Float32Array(0);
  private thermalView: Float32Array = new Float32Array(0);
  private inputsView: Float32Array = new Float32Array(0);
  private throttleView: Float32Array = new Float32Array(0);
  private rcsView: Float32Array = new Float32Array(0);
  private psiView: Float32Array = new Float32Array(0);
  private gncView: Float32Array = new Float32Array(0);
  private disposed = false;

  private constructor(exports: InitOutput) {
    this.memory = exports.memory;
    this.engine = new AeroEngine();

    this.transformPtr = this.engine.transform_buffer_ptr();
    this.transformLen = this.engine.transform_buffer_len();
    this.telemetryPtr = this.engine.telemetry_buffer_ptr();
    this.telemetryLen = this.engine.telemetry_buffer_len();
    this.thermalPtr = this.engine.thermal_buffer_ptr();
    this.thermalLen = this.engine.thermal_buffer_len();
    this.inputPtr = this.engine.input_buffer_ptr();
    this.inputLen = this.engine.input_buffer_len();
    this.throttlePtr = this.engine.commanded_throttle_buffer_ptr();
    this.throttleLen = this.engine.commanded_throttle_buffer_len();
    this.rcsPtr = this.engine.rcs_buffer_ptr();
    this.rcsLen = this.engine.rcs_buffer_len();
    this.psiPtr = this.engine.psi_buffer_ptr();
    this.psiLen = this.engine.psi_buffer_len();
    this.gncPtr = this.engine.gnc_buffer_ptr();
    this.gncLen = this.engine.gnc_buffer_len();

    this.refreshViewsIfNeeded();
  }

  public static async create(): Promise<WasmAeroBridge> {
    const exports = await ensureAeroWasmInit();
    return new WasmAeroBridge(exports);
  }

  //Recrea las vistas Float32Array únicamente si WebAssembly.Memory creció (0 asignaciones por frame)
  private refreshViewsIfNeeded(): void {
    const buf = this.memory.buffer;
    if (this.lastBuffer === buf) {
      return;
    }
    this.lastBuffer = buf;
    this.transformsView = new Float32Array(buf, this.transformPtr, this.transformLen);
    this.telemetryView = new Float32Array(buf, this.telemetryPtr, this.telemetryLen);
    this.thermalView = new Float32Array(buf, this.thermalPtr, this.thermalLen);
    this.inputsView = new Float32Array(buf, this.inputPtr, this.inputLen);
    this.throttleView = new Float32Array(buf, this.throttlePtr, this.throttleLen);
    this.rcsView = new Float32Array(buf, this.rcsPtr, this.rcsLen);
    this.psiView = new Float32Array(buf, this.psiPtr, this.psiLen);
    this.gncView = new Float32Array(buf, this.gncPtr, this.gncLen);
  }

  public get transforms(): Float32Array {
    this.refreshViewsIfNeeded();
    return this.transformsView;
  }

  public get telemetry(): Float32Array {
    this.refreshViewsIfNeeded();
    return this.telemetryView;
  }

  public get thermal(): Float32Array {
    this.refreshViewsIfNeeded();
    return this.thermalView;
  }

  public get inputs(): Float32Array {
    this.refreshViewsIfNeeded();
    return this.inputsView;
  }

  public get commandedThrottle(): Float32Array {
    this.refreshViewsIfNeeded();
    return this.throttleView;
  }

  public get rcsThrusters(): Float32Array {
    this.refreshViewsIfNeeded();
    return this.rcsView;
  }

  public get psiField(): Float32Array {
    this.refreshViewsIfNeeded();
    return this.psiView;
  }

  public get gncState(): Float32Array {
    this.refreshViewsIfNeeded();
    return this.gncView;
  }

  public setTimeScale(scale: number): void {
    this.refreshViewsIfNeeded();
    this.inputsView[IN_TIME_SCALE] = scale;
  }

  public setAutoSequence(enabled: boolean): void {
    this.refreshViewsIfNeeded();
    this.inputsView[IN_AUTO_SEQUENCE] = enabled ? 1.0 : 0.0;
  }

  public setManualBankAngle(bankRad: number | null): void {
    this.refreshViewsIfNeeded();
    if (bankRad === null) {
      this.inputsView[IN_MANUAL_BANK_FLAG] = 0.0;
    } else {
      this.inputsView[IN_BANK_ANGLE_RAD] = bankRad;
      this.inputsView[IN_MANUAL_BANK_FLAG] = 1.0;
    }
  }

  public resetMars2020Entry(seed: number): void {
    this.engine.reset_mars2020_entry(seed >>> 0);
    this.refreshViewsIfNeeded();
  }

  public resetSkycraneLanding(seed: number): void {
    this.engine.reset_skycrane_landing(seed >>> 0);
    this.refreshViewsIfNeeded();
  }

  public deployParachute(): boolean {
    const ok = this.engine.deploy_parachute();
    this.refreshViewsIfNeeded();
    return ok;
  }

  public ejectHeatshield(): boolean {
    const ok = this.engine.eject_heatshield();
    this.refreshViewsIfNeeded();
    return ok;
  }

  public triggerSkycranePhase(): void {
    this.engine.trigger_skycrane_phase();
    this.refreshViewsIfNeeded();
  }

  public step(dtSeconds: number): void {
    if (this.disposed) {
      return;
    }
    this.engine.step(dtSeconds);
    this.refreshViewsIfNeeded();
  }

  //Lee la posición del origen flotante en Float64 mutando el vector destino sin crear objetos
  public readOriginWorld(out: THREE.Vector3): THREE.Vector3 {
    return out.set(
      this.engine.origin_x_f64(),
      this.engine.origin_y_f64(),
      this.engine.origin_z_f64(),
    );
  }

  //Lee la posición mundial exacta en Float64 del vehículo rastreado
  public readCraftWorld(out: THREE.Vector3): THREE.Vector3 {
    return out.set(
      this.engine.craft_world_x_f64(),
      this.engine.craft_world_y_f64(),
      this.engine.craft_world_z_f64(),
    );
  }

  //Copia posición y orientación de un slot del buffer de transformaciones sin asignaciones
  public readBodyTransform(
    slot: number,
    outPos: THREE.Vector3,
    outQuat: THREE.Quaternion,
  ): void {
    const tf = this.transforms;
    const base = slot * FLOATS_PER_TRANSFORM;
    outPos.set(tf[base] ?? 0, tf[base + 1] ?? 0, tf[base + 2] ?? 0);
    outQuat.set(tf[base + 3] ?? 0, tf[base + 4] ?? 0, tf[base + 5] ?? 0, tf[base + 6] ?? 1);
  }

  public isBodySlotActive(slot: number): boolean {
    const mask = (this.telemetry[TEL_BODY_MASK] ?? 0) | 0;
    return (mask & (1 << slot)) !== 0;
  }

  public dispose(): void {
    if (this.disposed) {
      return;
    }
    this.disposed = true;
    this.engine.free();
  }
}
