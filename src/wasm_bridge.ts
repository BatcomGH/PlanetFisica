import type * as THREE from "three";
import initWasm, {
  AeroEngine,
  type InitOutput,
} from "../crates/wasm_app/pkg/wasm_app.js";
import wasmUrl from "../crates/wasm_app/pkg/wasm_app_bg.wasm?url";

//Constantes de diseño de buffers Zero-Copy (coinciden bit a bit con crates/wasm_app y physics_core::gnc::bus)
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

//Estado de retorno StepStatus (#[repr(u32)])
export const STEP_STATUS_COMPLETED_FRAME = 0;
export const STEP_STATUS_NEEDS_FSW_TICK = 1;

export const FSW_MODE_NONE = 0;
export const FSW_MODE_BUILTIN_MARS2020 = 1;
export const FSW_MODE_EXTERNAL_JS = 2;

export const PLANET_PRESET_MARS = 0;
export const PLANET_PRESET_EARTH = 1;
export const PLANET_PRESET_MOON = 2;
export const PLANET_PRESET_TITAN = 3;

//Offsets congelados de #[repr(C)] SensorBus (328 B = 39 f64 + 4 u32)
export const SENSOR_BUS_BYTE_LEN = 328;
export const SENSOR_BUS_F64_LEN = 39;
export const SENSOR_BUS_U32_BYTE_OFFSET = 312;
export const SENSOR_BUS_U32_LEN = 4;

export const SB_F64_SIM_TIME = 0;
export const SB_F64_IMU_ACCEL_X = 1;
export const SB_F64_IMU_ACCEL_Y = 2;
export const SB_F64_IMU_ACCEL_Z = 3;
export const SB_F64_IMU_GYRO_X = 4;
export const SB_F64_IMU_GYRO_Y = 5;
export const SB_F64_IMU_GYRO_Z = 6;
export const SB_F64_RADAR_RANGE_0 = 7;
export const SB_F64_RADAR_VEL_0 = 13;
export const SB_F64_OPTICAL_POS_X = 19;
export const SB_F64_OPTICAL_POS_Y = 20;
export const SB_F64_OPTICAL_POS_Z = 21;
export const SB_F64_BARO_PRESSURE = 22;
export const SB_F64_TANK_FUEL_0 = 23;
export const SB_F64_TANK_PRESSURE_0 = 31;

export const SB_U32_RADAR_VALID_MASK = 0;
export const SB_U32_OPTICAL_VALID = 1;
export const SB_U32_PYRO_FIRED_MASK = 2;
export const SB_U32_CONTACT_SENSOR_MASK = 3;

//Offsets congelados de #[repr(C)] CommandBus (456 B = 56 f64 + 2 u32)
export const COMMAND_BUS_BYTE_LEN = 456;
export const COMMAND_BUS_F64_LEN = 56;
export const COMMAND_BUS_U32_BYTE_OFFSET = 448;
export const COMMAND_BUS_U32_LEN = 2;

export const CB_F64_ENGINE_THROTTLE_0 = 0;
export const CB_F64_ENGINE_GIMBAL_0 = 16;
export const CB_F64_AERO_SURFACE_0 = 48;

export const CB_U32_RCS_PULSE_MASK = 0;
export const CB_U32_PYRO_COMMAND_MASK = 1;

//Canales pirotécnicos, sensores de contacto y pulsos RCS discretos
export const PYRO_CH_BALLAST_A = 1 << 0;
export const PYRO_CH_BALLAST_B = 1 << 1;
export const PYRO_CH_DEPLOY_PARACHUTE = 1 << 2;
export const PYRO_CH_JETTISON_AERO = 1 << 3;
export const PYRO_CH_SEPARATE_STAGE = 1 << 4;
export const PYRO_CH_DEPLOY_TETHERS = 1 << 5;
export const PYRO_CH_CUT_TETHERS = 1 << 6;

export const CONTACT_PARACHUTE_INFLATED = 1 << 0;
export const CONTACT_TETHERS_EXTENDED = 1 << 1;
export const CONTACT_TERRAIN_TOUCHDOWN = 1 << 2;

export const RCS_PULSE_POS_X = 1 << 0;
export const RCS_PULSE_NEG_X = 1 << 1;
export const RCS_PULSE_POS_Y = 1 << 2;
export const RCS_PULSE_NEG_Y = 1 << 3;
export const RCS_PULSE_POS_Z = 1 << 4;
export const RCS_PULSE_NEG_Z = 1 << 5;

export type ExternalFswCallback = (
  sensorF64: Float64Array,
  sensorU32: Uint32Array,
  commandF64: Float64Array,
  commandU32: Uint32Array,
) => void;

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

  private readonly sensorBusPtr: number;
  private readonly sensorBusF64Len: number;
  private readonly sensorBusU32ByteOffset: number;
  private readonly sensorBusU32Len: number;
  private readonly commandBusPtr: number;
  private readonly commandBusF64Len: number;
  private readonly commandBusU32ByteOffset: number;
  private readonly commandBusU32Len: number;

  private lastBuffer: ArrayBufferLike | null = null;
  private transformsView: Float32Array = new Float32Array(0);
  private telemetryView: Float32Array = new Float32Array(0);
  private thermalView: Float32Array = new Float32Array(0);
  private inputsView: Float32Array = new Float32Array(0);
  private throttleView: Float32Array = new Float32Array(0);
  private rcsView: Float32Array = new Float32Array(0);
  private psiView: Float32Array = new Float32Array(0);
  private gncView: Float32Array = new Float32Array(0);
  private sensorBusF64View: Float64Array = new Float64Array(0);
  private sensorBusU32View: Uint32Array = new Uint32Array(0);
  private commandBusF64View: Float64Array = new Float64Array(0);
  private commandBusU32View: Uint32Array = new Uint32Array(0);
  private externalFswCallback: ExternalFswCallback | null = null;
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

    this.sensorBusPtr = this.engine.sensor_bus_ptr();
    this.sensorBusF64Len = this.engine.sensor_bus_f64_len();
    this.sensorBusU32ByteOffset = this.engine.sensor_bus_u32_byte_offset();
    this.sensorBusU32Len = this.engine.sensor_bus_u32_len();
    this.commandBusPtr = this.engine.command_bus_ptr();
    this.commandBusF64Len = this.engine.command_bus_f64_len();
    this.commandBusU32ByteOffset = this.engine.command_bus_u32_byte_offset();
    this.commandBusU32Len = this.engine.command_bus_u32_len();

    this.refreshViewsIfNeeded();
  }

  public static fromExports(exports: InitOutput): WasmAeroBridge {
    return new WasmAeroBridge(exports);
  }

  public static async create(): Promise<WasmAeroBridge> {
    const exports = await ensureAeroWasmInit();
    return new WasmAeroBridge(exports);
  }

  //Recrea las vistas tipadas únicamente si WebAssembly.Memory creció (0 asignaciones por frame)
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
    this.sensorBusF64View = new Float64Array(buf, this.sensorBusPtr, this.sensorBusF64Len);
    this.sensorBusU32View = new Uint32Array(
      buf,
      this.sensorBusPtr + this.sensorBusU32ByteOffset,
      this.sensorBusU32Len,
    );
    this.commandBusF64View = new Float64Array(buf, this.commandBusPtr, this.commandBusF64Len);
    this.commandBusU32View = new Uint32Array(
      buf,
      this.commandBusPtr + this.commandBusU32ByteOffset,
      this.commandBusU32Len,
    );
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

  public get sensorBusF64(): Float64Array {
    this.refreshViewsIfNeeded();
    return this.sensorBusF64View;
  }

  public get sensorBusU32(): Uint32Array {
    this.refreshViewsIfNeeded();
    return this.sensorBusU32View;
  }

  public get commandBusF64(): Float64Array {
    this.refreshViewsIfNeeded();
    return this.commandBusF64View;
  }

  public get commandBusU32(): Uint32Array {
    this.refreshViewsIfNeeded();
    return this.commandBusU32View;
  }

  public get fswMode(): number {
    return this.engine.fsw_mode();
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

  public enableExternalJsFsw(
    seed: number,
    noiseScale: number,
    callback: ExternalFswCallback | null = null,
  ): void {
    this.externalFswCallback = callback;
    this.engine.enable_external_js_fsw(seed >>> 0, noiseScale);
    this.refreshViewsIfNeeded();
  }

  public setExternalFswCallback(callback: ExternalFswCallback | null): void {
    this.externalFswCallback = callback;
  }

  public setExternalFswHz(hz: number): void {
    this.engine.set_external_fsw_hz(hz);
  }

  public resetMars2020Entry(seed: number): void {
    this.externalFswCallback = null;
    this.engine.reset_mars2020_entry(seed >>> 0);
    this.refreshViewsIfNeeded();
  }

  public resetMars2020EntryOnPlanet(planetId: number, seed: number): void {
    this.externalFswCallback = null;
    this.engine.reset_mars2020_entry_on_planet(planetId >>> 0, seed >>> 0);
    this.refreshViewsIfNeeded();
  }

  public resetSkycraneLanding(seed: number): void {
    this.externalFswCallback = null;
    this.engine.reset_skycrane_landing(seed >>> 0);
    this.refreshViewsIfNeeded();
  }

  public resetSkycraneLandingOnPlanet(planetId: number, seed: number): void {
    this.externalFswCallback = null;
    this.engine.reset_skycrane_landing_on_planet(planetId >>> 0, seed >>> 0);
    this.refreshViewsIfNeeded();
  }

  //Carga cualquier combinación Planeta + Vehículo + Manifiesto JSON (schema_version: 1) sin recompilar WASM
  public initMissionFromJson(planetJson: string, vehicleJson: string, missionJson: string): void {
    this.externalFswCallback = null;
    this.engine.init_mission_from_json(planetJson, vehicleJson, missionJson);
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
    this.externalFswCallback = null;
    this.engine.trigger_skycrane_phase();
    this.refreshViewsIfNeeded();
  }

  public stepUntilFswTick(dtSeconds: number): number {
    if (this.disposed) {
      return STEP_STATUS_COMPLETED_FRAME;
    }
    const status = this.engine.step_until_fsw_tick(dtSeconds);
    this.refreshViewsIfNeeded();
    return status;
  }

  public resumeAfterFsw(): number {
    if (this.disposed) {
      return STEP_STATUS_COMPLETED_FRAME;
    }
    const status = this.engine.resume_after_fsw();
    this.refreshViewsIfNeeded();
    return status;
  }

  public stepWithExternalFsw(dtSeconds: number, callback: ExternalFswCallback): void {
    if (this.disposed) {
      return;
    }
    let status = this.engine.step_until_fsw_tick(dtSeconds);
    while (status === STEP_STATUS_NEEDS_FSW_TICK) {
      this.refreshViewsIfNeeded();
      callback(
        this.sensorBusF64View,
        this.sensorBusU32View,
        this.commandBusF64View,
        this.commandBusU32View,
      );
      status = this.engine.resume_after_fsw();
    }
    this.refreshViewsIfNeeded();
  }

  public step(dtSeconds: number): void {
    if (this.disposed) {
      return;
    }
    if (this.externalFswCallback !== null) {
      this.stepWithExternalFsw(dtSeconds, this.externalFswCallback);
      return;
    }
    this.engine.step(dtSeconds);
    this.refreshViewsIfNeeded();
  }

  //Copia coordenadas mundiales f64 y tiempo de simulación a un Float64Array prealocado (Zero-GC)
  public readWorldCoordsInto(out: Float64Array, offset = 0): void {
    out[offset] = this.engine.origin_x_f64();
    out[offset + 1] = this.engine.origin_y_f64();
    out[offset + 2] = this.engine.origin_z_f64();
    out[offset + 3] = this.engine.craft_world_x_f64();
    out[offset + 4] = this.engine.craft_world_y_f64();
    out[offset + 5] = this.engine.craft_world_z_f64();
    out[offset + 6] = this.engine.sim_time_s();
    out[offset + 7] = this.engine.origin_shift_count();
  }

  public getSimTimeSeconds(): number {
    return this.engine.sim_time_s();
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
