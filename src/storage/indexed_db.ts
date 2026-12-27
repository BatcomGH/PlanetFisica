//Almacén local persistente en IndexedDB para cartuchos JSON, scripts FSW y ajustes (G6b, 0 backend).

import {
  parseMissionManifestJson,
  parsePlanetConfigJson,
  parseVehicleBlueprintJson,
  SCHEMA_VERSION,
  type MissionManifestJson,
  type PlanetConfigJson,
  type ValidationIssue,
} from "../assets/blueprint_validator";
import type { VehicleBlueprintJson } from "../assets/procedural_vehicle";

export const LOCAL_DB_NAME = "landingsim_local_db";
export const LOCAL_DB_VERSION = 1;

export const STORE_PLANETS = "planets";
export const STORE_VEHICLES = "vehicles";
export const STORE_MISSIONS = "missions";
export const STORE_FSW_SCRIPTS = "fsw_scripts";
export const STORE_SETTINGS = "settings";

export type CartridgeKind = "planet" | "vehicle" | "mission";
export type CartridgeSource = "builtin" | "user";
export type StoredItemKind = CartridgeKind | "fsw_script";

export interface StoredCartridge<T> {
  readonly id: string;
  readonly schemaVersion: typeof SCHEMA_VERSION;
  readonly displayName: string;
  readonly rawJson: string;
  readonly source: CartridgeSource;
  readonly updatedAtMs: number;
  readonly data?: T;
}

export interface StoredCartridgeMeta {
  readonly id: string;
  readonly displayName: string;
  readonly source: CartridgeSource;
  readonly updatedAtMs: number;
  readonly planetId?: string;
  readonly vehicleId?: string;
  readonly fswId?: string;
}

export interface StoredFswScript {
  readonly id: string;
  readonly displayName: string;
  readonly code: string;
  readonly source: CartridgeSource;
  readonly updatedAtMs: number;
  readonly notes?: string;
}

export interface StoredFswScriptMeta {
  readonly id: string;
  readonly displayName: string;
  readonly source: CartridgeSource;
  readonly updatedAtMs: number;
  readonly byteLength: number;
}

interface SettingRecord {
  readonly key: string;
  readonly value: string;
}

interface MissionStoredRecord extends StoredCartridge<never> {
  readonly planetId: string;
  readonly vehicleId: string;
  readonly fswId: string;
}

type PersistedCartridgeRecord = Omit<StoredCartridge<never>, "data">;

export class CartridgeValidationError extends Error {
  public readonly issues: readonly ValidationIssue[];

  constructor(message: string, issues: readonly ValidationIssue[]) {
    super(message);
    this.name = "CartridgeValidationError";
    this.issues = issues;
  }
}

export interface OpenCartridgeStoreOptions {
  readonly dbName?: string;
  readonly indexedDbFactory?: IDBFactory;
}

function requestToPromise<T>(request: IDBRequest<T>): Promise<T> {
  return new Promise<T>((resolve, reject) => {
    request.onsuccess = (): void => {
      resolve(request.result);
    };
    request.onerror = (): void => {
      reject(request.error ?? new Error("Error de operación en IndexedDB"));
    };
  });
}

function transactionDone(tx: IDBTransaction): Promise<void> {
  return new Promise<void>((resolve, reject) => {
    tx.oncomplete = (): void => {
      resolve();
    };
    tx.onerror = (): void => {
      reject(tx.error ?? new Error("Transacción IndexedDB fallida"));
    };
    tx.onabort = (): void => {
      reject(tx.error ?? new Error("Transacción IndexedDB abortada"));
    };
  });
}

function formatIssues(issues: readonly ValidationIssue[]): string {
  const first = issues[0];
  if (first === undefined) {
    return "error de validación desconocido";
  }
  const extra = issues.length > 1 ? ` (+${issues.length - 1} más)` : "";
  return `${first.path}: ${first.message}${extra}`;
}

function normalizeRecordMeta(record: PersistedCartridgeRecord): StoredCartridgeMeta {
  const missionRec = record as Partial<MissionStoredRecord>;
  return {
    id: record.id,
    displayName: record.displayName,
    source: record.source,
    updatedAtMs: record.updatedAtMs,
    planetId: missionRec.planetId,
    vehicleId: missionRec.vehicleId,
    fswId: missionRec.fswId,
  };
}

function ensureStoreSchema(db: IDBDatabase): void {
  if (!db.objectStoreNames.contains(STORE_PLANETS)) {
    db.createObjectStore(STORE_PLANETS, { keyPath: "id" });
  }
  if (!db.objectStoreNames.contains(STORE_VEHICLES)) {
    db.createObjectStore(STORE_VEHICLES, { keyPath: "id" });
  }
  if (!db.objectStoreNames.contains(STORE_MISSIONS)) {
    db.createObjectStore(STORE_MISSIONS, { keyPath: "id" });
  }
  if (!db.objectStoreNames.contains(STORE_FSW_SCRIPTS)) {
    db.createObjectStore(STORE_FSW_SCRIPTS, { keyPath: "id" });
  }
  if (!db.objectStoreNames.contains(STORE_SETTINGS)) {
    db.createObjectStore(STORE_SETTINGS, { keyPath: "key" });
  }
}

//Cliente de persistencia IndexedDB para planetas, vehículos, manifiestos y scripts FSW
export class LocalCartridgeStore {
  private readonly db: IDBDatabase;
  private closed = false;

  private constructor(db: IDBDatabase) {
    this.db = db;
  }

  public static open(options: OpenCartridgeStoreOptions = {}): Promise<LocalCartridgeStore> {
    const factory = options.indexedDbFactory ?? globalThis.indexedDB;
    if (factory === undefined || factory === null) {
      return Promise.reject(new Error("IndexedDB no está disponible en este entorno"));
    }
    const dbName = options.dbName ?? LOCAL_DB_NAME;

    return new Promise<LocalCartridgeStore>((resolve, reject) => {
      const req = factory.open(dbName, LOCAL_DB_VERSION);
      req.onupgradeneeded = (): void => {
        ensureStoreSchema(req.result);
      };
      req.onsuccess = (): void => {
        const db = req.result;
        db.onversionchange = (): void => {
          db.close();
        };
        resolve(new LocalCartridgeStore(db));
      };
      req.onerror = (): void => {
        reject(req.error ?? new Error(`No se pudo abrir IndexedDB '${dbName}'`));
      };
      req.onblocked = (): void => {
        reject(new Error(`Apertura de IndexedDB '${dbName}' bloqueada por otra pestaña`));
      };
    });
  }

  private assertOpen(): void {
    if (this.closed) {
      throw new Error("LocalCartridgeStore ya fue cerrado");
    }
  }

  private async putRecord<T>(storeName: string, record: T): Promise<void> {
    this.assertOpen();
    const tx = this.db.transaction(storeName, "readwrite");
    const store = tx.objectStore(storeName);
    await requestToPromise(store.put(record));
    await transactionDone(tx);
  }

  private async getRecord<T>(storeName: string, key: string): Promise<T | null> {
    this.assertOpen();
    const tx = this.db.transaction(storeName, "readonly");
    const store = tx.objectStore(storeName);
    const result = await requestToPromise(store.get(key));
    return (result as T | undefined) ?? null;
  }

  private async deleteRecord(storeName: string, key: string): Promise<void> {
    this.assertOpen();
    const tx = this.db.transaction(storeName, "readwrite");
    const store = tx.objectStore(storeName);
    await requestToPromise(store.delete(key));
    await transactionDone(tx);
  }

  private async listAll<T>(storeName: string): Promise<T[]> {
    this.assertOpen();
    const tx = this.db.transaction(storeName, "readonly");
    const store = tx.objectStore(storeName);
    const result = await requestToPromise(store.getAll());
    return result as T[];
  }

  //Guarda un PlanetConfig validado; preserva rawJson exacto para Zero-Copy hacia WASM y exportación fiel
  public async putPlanet(
    rawJson: string,
    source: CartridgeSource = "user",
  ): Promise<StoredCartridge<PlanetConfigJson>> {
    const parsed = parsePlanetConfigJson(rawJson);
    if (!parsed.ok) {
      throw new CartridgeValidationError(
        `PlanetConfig inválido: ${formatIssues(parsed.errors)}`,
        parsed.errors,
      );
    }
    const record: PersistedCartridgeRecord = {
      id: parsed.value.id,
      schemaVersion: SCHEMA_VERSION,
      displayName: parsed.value.display_name,
      rawJson,
      source,
      updatedAtMs: Date.now(),
    };
    await this.putRecord(STORE_PLANETS, record);
    return { ...record, data: parsed.value };
  }

  public async getPlanet(id: string): Promise<StoredCartridge<PlanetConfigJson> | null> {
    const record = await this.getRecord<PersistedCartridgeRecord>(STORE_PLANETS, id);
    if (record === null) {
      return null;
    }
    return { ...record, data: JSON.parse(record.rawJson) as PlanetConfigJson };
  }

  public async getPlanetRaw(id: string): Promise<StoredCartridge<never> | null> {
    return this.getRecord<PersistedCartridgeRecord>(STORE_PLANETS, id);
  }

  public async listPlanetsMeta(): Promise<StoredCartridgeMeta[]> {
    const rows = await this.listAll<PersistedCartridgeRecord>(STORE_PLANETS);
    return rows.map(normalizeRecordMeta);
  }

  public deletePlanet(id: string): Promise<void> {
    return this.deleteRecord(STORE_PLANETS, id);
  }

  //Guarda un VehicleBlueprint validado (rechaza glb_asset y schema_version != 1)
  public async putVehicle(
    rawJson: string,
    source: CartridgeSource = "user",
  ): Promise<StoredCartridge<VehicleBlueprintJson>> {
    const parsed = parseVehicleBlueprintJson(rawJson, true);
    if (!parsed.ok) {
      throw new CartridgeValidationError(
        `VehicleBlueprint inválido: ${formatIssues(parsed.errors)}`,
        parsed.errors,
      );
    }
    const record: PersistedCartridgeRecord = {
      id: parsed.value.id,
      schemaVersion: SCHEMA_VERSION,
      displayName: parsed.value.display_name,
      rawJson,
      source,
      updatedAtMs: Date.now(),
    };
    await this.putRecord(STORE_VEHICLES, record);
    return { ...record, data: parsed.value };
  }

  public async getVehicle(id: string): Promise<StoredCartridge<VehicleBlueprintJson> | null> {
    const record = await this.getRecord<PersistedCartridgeRecord>(STORE_VEHICLES, id);
    if (record === null) {
      return null;
    }
    return { ...record, data: JSON.parse(record.rawJson) as VehicleBlueprintJson };
  }

  public async getVehicleRaw(id: string): Promise<StoredCartridge<never> | null> {
    return this.getRecord<PersistedCartridgeRecord>(STORE_VEHICLES, id);
  }

  public async listVehiclesMeta(): Promise<StoredCartridgeMeta[]> {
    const rows = await this.listAll<PersistedCartridgeRecord>(STORE_VEHICLES);
    return rows.map(normalizeRecordMeta);
  }

  public deleteVehicle(id: string): Promise<void> {
    return this.deleteRecord(STORE_VEHICLES, id);
  }

  //Guarda un MissionManifest validado con sus enlaces declarados en metadatos
  public async putMission(
    rawJson: string,
    source: CartridgeSource = "user",
  ): Promise<StoredCartridge<MissionManifestJson>> {
    const parsed = parseMissionManifestJson(rawJson);
    if (!parsed.ok) {
      throw new CartridgeValidationError(
        `MissionManifest inválido: ${formatIssues(parsed.errors)}`,
        parsed.errors,
      );
    }
    const record: MissionStoredRecord = {
      id: parsed.value.id,
      schemaVersion: SCHEMA_VERSION,
      displayName: parsed.value.display_name,
      rawJson,
      source,
      updatedAtMs: Date.now(),
      planetId: parsed.value.planet_id,
      vehicleId: parsed.value.vehicle_id,
      fswId: parsed.value.fsw_id,
    };
    await this.putRecord(STORE_MISSIONS, record);
    return { ...record, data: parsed.value };
  }

  public async getMission(id: string): Promise<StoredCartridge<MissionManifestJson> | null> {
    const record = await this.getRecord<MissionStoredRecord>(STORE_MISSIONS, id);
    if (record === null) {
      return null;
    }
    return { ...record, data: JSON.parse(record.rawJson) as MissionManifestJson };
  }

  public async getMissionRaw(id: string): Promise<StoredCartridge<never> | null> {
    return this.getRecord<MissionStoredRecord>(STORE_MISSIONS, id);
  }

  public async listMissionsMeta(): Promise<StoredCartridgeMeta[]> {
    const rows = await this.listAll<MissionStoredRecord>(STORE_MISSIONS);
    return rows.map(normalizeRecordMeta);
  }

  public deleteMission(id: string): Promise<void> {
    return this.deleteRecord(STORE_MISSIONS, id);
  }

  //Guarda un script FSW del usuario como texto inerte (no ejecuta eval al persistir)
  public async putFswScript(
    input: Omit<StoredFswScript, "updatedAtMs"> & { readonly updatedAtMs?: number },
  ): Promise<StoredFswScript> {
    const id = input.id.trim();
    const displayName = input.displayName.trim();
    if (id.length === 0) {
      throw new CartridgeValidationError("Script FSW inválido: id vacío", [
        { path: "id", message: "id no vacío obligatorio" },
      ]);
    }
    if (displayName.length === 0) {
      throw new CartridgeValidationError("Script FSW inválido: displayName vacío", [
        { path: "display_name", message: "display_name no vacío obligatorio" },
      ]);
    }
    if (typeof input.code !== "string" || input.code.trim().length === 0) {
      throw new CartridgeValidationError("Script FSW inválido: código vacío", [
        { path: "code", message: "el script FSW debe contener código no vacío" },
      ]);
    }
    const record: StoredFswScript = {
      id,
      displayName,
      code: input.code,
      source: input.source,
      updatedAtMs: input.updatedAtMs ?? Date.now(),
      notes: input.notes,
    };
    await this.putRecord(STORE_FSW_SCRIPTS, record);
    return record;
  }

  public getFswScript(id: string): Promise<StoredFswScript | null> {
    return this.getRecord<StoredFswScript>(STORE_FSW_SCRIPTS, id);
  }

  public async listFswScriptsMeta(): Promise<StoredFswScriptMeta[]> {
    const rows = await this.listAll<StoredFswScript>(STORE_FSW_SCRIPTS);
    return rows.map((row) => ({
      id: row.id,
      displayName: row.displayName,
      source: row.source,
      updatedAtMs: row.updatedAtMs,
      byteLength: row.code.length,
    }));
  }

  public deleteFswScript(id: string): Promise<void> {
    return this.deleteRecord(STORE_FSW_SCRIPTS, id);
  }

  //Evita sobreescribir un cartucho creado por el usuario al cachear un recurso integrado
  public async cacheBuiltinIfMissing(kind: CartridgeKind, id: string, rawJson: string): Promise<void> {
    switch (kind) {
      case "planet":
        if ((await this.getPlanetRaw(id)) === null) {
          await this.putPlanet(rawJson, "builtin");
        }
        break;
      case "vehicle":
        if ((await this.getVehicleRaw(id)) === null) {
          await this.putVehicle(rawJson, "builtin");
        }
        break;
      case "mission":
        if ((await this.getMissionRaw(id)) === null) {
          await this.putMission(rawJson, "builtin");
        }
        break;
    }
  }

  public async getSetting(key: string): Promise<string | null> {
    const record = await this.getRecord<SettingRecord>(STORE_SETTINGS, key);
    return record === null ? null : record.value;
  }

  public async setSetting(key: string, value: string): Promise<void> {
    await this.putRecord<SettingRecord>(STORE_SETTINGS, { key, value });
  }

  public deleteSetting(key: string): Promise<void> {
    return this.deleteRecord(STORE_SETTINGS, key);
  }

  public async clearAll(): Promise<void> {
    this.assertOpen();
    const tx = this.db.transaction(
      [STORE_PLANETS, STORE_VEHICLES, STORE_MISSIONS, STORE_FSW_SCRIPTS, STORE_SETTINGS],
      "readwrite",
    );
    tx.objectStore(STORE_PLANETS).clear();
    tx.objectStore(STORE_VEHICLES).clear();
    tx.objectStore(STORE_MISSIONS).clear();
    tx.objectStore(STORE_FSW_SCRIPTS).clear();
    tx.objectStore(STORE_SETTINGS).clear();
    await transactionDone(tx);
  }

  public close(): void {
    if (this.closed) {
      return;
    }
    this.closed = true;
    this.db.close();
  }
}

let sharedStorePromise: Promise<LocalCartridgeStore> | null = null;

//Devuelve la conexión compartida a IndexedDB para todo el ciclo de vida de la pestaña
export function getSharedCartridgeStore(): Promise<LocalCartridgeStore> {
  if (sharedStorePromise === null) {
    sharedStorePromise = LocalCartridgeStore.open().catch((err: unknown) => {
      sharedStorePromise = null;
      throw err;
    });
  }
  return sharedStorePromise;
}
