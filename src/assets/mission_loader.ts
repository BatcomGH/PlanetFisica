//Cargador bajo demanda de misiones (lazy chunks), caché offline en IndexedDB e importación/exportación File API (G6b).

import {
  CartridgeValidationError,
  type CartridgeKind,
  type LocalCartridgeStore,
  type StoredFswScript,
  type StoredItemKind,
} from "../storage/indexed_db";
import {
  SCHEMA_VERSION,
  validateMissionBundle,
  type MissionManifestJson,
  type PlanetConfigJson,
  type ValidationIssue,
} from "./blueprint_validator";
import type { VehicleBlueprintJson } from "./procedural_vehicle";

export type LazyTextLoader = () => Promise<string>;
export type ImportableKind = StoredItemKind | "mission_bundle";

export interface BuiltinMissionCatalogEntry {
  readonly id: string;
  readonly displayName: string;
  readonly planetId: string;
  readonly vehicleId: string;
  readonly fswId: string;
}

export interface LoadedMissionAssets {
  readonly missionId: string;
  readonly planetId: string;
  readonly vehicleId: string;
  readonly planetJson: string;
  readonly vehicleJson: string;
  readonly missionJson: string;
  readonly planet: PlanetConfigJson;
  readonly vehicle: VehicleBlueprintJson;
  readonly mission: MissionManifestJson;
  readonly fswScript: StoredFswScript | null;
  readonly loadedFrom: {
    readonly planet: "memory" | "indexeddb" | "lazy-asset";
    readonly vehicle: "memory" | "indexeddb" | "lazy-asset";
    readonly mission: "memory" | "indexeddb" | "lazy-asset";
  };
}

export interface MissionAssetLoaders {
  readonly planets: ReadonlyMap<string, LazyTextLoader>;
  readonly vehicles: ReadonlyMap<string, LazyTextLoader>;
  readonly missions: ReadonlyMap<string, LazyTextLoader>;
}

export interface MissionBundleEnvelopeJson {
  readonly schema_version: typeof SCHEMA_VERSION;
  readonly kind: "mission_bundle";
  readonly planet: PlanetConfigJson;
  readonly vehicle: VehicleBlueprintJson;
  readonly mission: MissionManifestJson;
  readonly fsw_script?: {
    readonly id: string;
    readonly display_name: string;
    readonly code: string;
    readonly notes?: string;
  };
}

export interface FswScriptEnvelopeJson {
  readonly schema_version: typeof SCHEMA_VERSION;
  readonly kind: "fsw_script";
  readonly id: string;
  readonly display_name: string;
  readonly code: string;
  readonly notes?: string;
}

export interface FileImportResult {
  readonly fileName: string;
  readonly ok: boolean;
  readonly kind?: ImportableKind;
  readonly id?: string;
  readonly displayName?: string;
  readonly error?: string;
  readonly issues?: readonly ValidationIssue[];
}

export interface BatchImportResult {
  readonly results: readonly FileImportResult[];
  readonly succeeded: number;
  readonly failed: number;
}

export interface MissionCatalogItem {
  readonly id: string;
  readonly displayName: string;
  readonly planetId: string;
  readonly vehicleId: string;
  readonly fswId: string;
  readonly source: "builtin" | "user" | "override";
  readonly cachedInDb: boolean;
}

//Metadatos ligeros del catálogo integrado: no descarga ningún archivo JSON hasta seleccionar la misión
export const BUILTIN_MISSION_CATALOG: readonly BuiltinMissionCatalogEntry[] = [
  {
    id: "mars2020_jezero",
    displayName: "Mars 2020 Perseverance — Jezero Crater EDL",
    planetId: "mars_jezero",
    vehicleId: "mars2020",
    fswId: "builtin_mars2020",
  },
  {
    id: "lunar_vtvl_moon",
    displayName: "Lunar VTVL Powered Vertical Descent — Moon Vacuum",
    planetId: "moon_vacuum",
    vehicleId: "lunar_vtvl",
    fswId: "external_js",
  },
  {
    id: "mars2020_on_earth",
    displayName: "Mars 2020 Cross-Planet Test — Earth US76",
    planetId: "earth_us76",
    vehicleId: "mars2020",
    fswId: "builtin_mars2020",
  },
  {
    id: "mars2020_on_moon",
    displayName: "Mars 2020 Cross-Planet Test — Moon Vacuum",
    planetId: "moon_vacuum",
    vehicleId: "mars2020",
    fswId: "builtin_mars2020",
  },
];

//URLs estáticas de cartuchos JSON (Vite emite archivos separados en dist/assets sin incrustar su contenido)
const PLANET_URLS = import.meta.glob<string>("../../assets/planets/*.json", {
  query: "?url",
  import: "default",
  eager: true,
});
const VEHICLE_URLS = import.meta.glob<string>("../../assets/vehicles/*.json", {
  query: "?url",
  import: "default",
  eager: true,
});
const MISSION_URLS = import.meta.glob<string>("../../assets/missions/*.json", {
  query: "?url",
  import: "default",
  eager: true,
});

function createStaticUrlLoader(assetUrl: string): LazyTextLoader {
  return async (): Promise<string> => {
    const response = await fetch(assetUrl);
    if (!response.ok) {
      throw new Error(`No se pudo cargar recurso estático '${assetUrl}' (HTTP ${response.status})`);
    }
    return response.text();
  };
}

function buildLoaderMap(urlRecord: Readonly<Record<string, string>>): Map<string, LazyTextLoader> {
  const map = new Map<string, LazyTextLoader>();
  const keys = Object.keys(urlRecord);
  for (let i = 0; i < keys.length; i = (i + 1) | 0) {
    const fullPath = keys[i];
    if (fullPath === undefined) {
      continue;
    }
    const assetUrl = urlRecord[fullPath];
    if (assetUrl === undefined) {
      continue;
    }
    const slashIdx = fullPath.lastIndexOf("/");
    const fileName = slashIdx >= 0 ? fullPath.slice(slashIdx + 1) : fullPath;
    const id = fileName.endsWith(".json") ? fileName.slice(0, -5) : fileName;
    if (id.length > 0) {
      map.set(id, createStaticUrlLoader(assetUrl));
    }
  }
  return map;
}

function createDefaultAssetLoaders(): MissionAssetLoaders {
  return {
    planets: buildLoaderMap(PLANET_URLS),
    vehicles: buildLoaderMap(VEHICLE_URLS),
    missions: buildLoaderMap(MISSION_URLS),
  };
}

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === "object" && value !== null && !Array.isArray(value);
}

function sanitizeScriptId(raw: string): string {
  const lower = raw.trim().toLowerCase();
  const replaced = lower.replace(/[^a-z0-9_-]+/g, "_").replace(/^_+|_+$/g, "");
  return replaced.length > 0 ? replaced : "custom_fsw_script";
}

function safeFileStem(id: string): string {
  return id.replace(/[^a-zA-Z0-9._-]+/g, "_");
}

function loaderMapForKind(loaders: MissionAssetLoaders, kind: CartridgeKind): ReadonlyMap<string, LazyTextLoader> {
  if (kind === "planet") {
    return loaders.planets;
  }
  if (kind === "vehicle") {
    return loaders.vehicles;
  }
  return loaders.missions;
}

function cacheMapForKind(
  planets: Map<string, string>,
  vehicles: Map<string, string>,
  missions: Map<string, string>,
  kind: CartridgeKind,
): Map<string, string> {
  if (kind === "planet") {
    return planets;
  }
  if (kind === "vehicle") {
    return vehicles;
  }
  return missions;
}

//Detecta el tipo de cartucho a partir de la estructura JSON sin ejecutar código
export function detectImportableKind(raw: unknown): ImportableKind | null {
  if (!isRecord(raw)) {
    return null;
  }
  if (raw.kind === "mission_bundle") {
    return "mission_bundle";
  }
  if (raw.kind === "fsw_script") {
    return "fsw_script";
  }
  if ("atmosphere_profile" in raw && "terrain_materials" in raw) {
    return "planet";
  }
  if ("stages" in raw && "thermal_materials" in raw) {
    return "vehicle";
  }
  if ("planet_id" in raw && "vehicle_id" in raw && "initial_state_ei" in raw) {
    return "mission";
  }
  return null;
}

//Gestiona carga perezosa por misión y caché local con prioridad a registros de IndexedDB
export class MissionLoader {
  private readonly loaders: MissionAssetLoaders;
  private readonly planetCache = new Map<string, string>();
  private readonly vehicleCache = new Map<string, string>();
  private readonly missionCache = new Map<string, string>();
  private readonly fetchedLazyKeys = new Set<string>();

  constructor(loaders: MissionAssetLoaders = createDefaultAssetLoaders()) {
    this.loaders = loaders;
  }

  public getFetchedLazyKeys(): readonly string[] {
    return Array.from(this.fetchedLazyKeys);
  }

  public clearMemoryCache(): void {
    this.planetCache.clear();
    this.vehicleCache.clear();
    this.missionCache.clear();
  }

  public invalidateEntry(kind: CartridgeKind, id: string): void {
    cacheMapForKind(this.planetCache, this.vehicleCache, this.missionCache, kind).delete(id);
  }

  public listAvailablePlanetIds(): readonly string[] {
    return Array.from(this.loaders.planets.keys());
  }

  public listAvailableVehicleIds(): readonly string[] {
    return Array.from(this.loaders.vehicles.keys());
  }

  public listAvailableMissionIds(): readonly string[] {
    return Array.from(this.loaders.missions.keys());
  }

  private async resolveCartridgeJson(
    kind: CartridgeKind,
    id: string,
    store: LocalCartridgeStore | null,
  ): Promise<{ readonly rawJson: string; readonly from: "memory" | "indexeddb" | "lazy-asset" }> {
    const cache = cacheMapForKind(this.planetCache, this.vehicleCache, this.missionCache, kind);

    //Prioriza IndexedDB para que los cartuchos importados o actualizados por el usuario ganen siempre
    if (store !== null) {
      const stored =
        kind === "planet"
          ? await store.getPlanetRaw(id)
          : kind === "vehicle"
            ? await store.getVehicleRaw(id)
            : await store.getMissionRaw(id);
      if (stored !== null) {
        cache.set(id, stored.rawJson);
        return { rawJson: stored.rawJson, from: "indexeddb" };
      }
    }

    const cached = cache.get(id);
    if (cached !== undefined) {
      return { rawJson: cached, from: "memory" };
    }

    const loader = loaderMapForKind(this.loaders, kind).get(id);
    if (loader === undefined) {
      throw new Error(`No se encontró ${kind} '${id}' en IndexedDB ni en assets locales`);
    }

    const rawJson = await loader();
    this.fetchedLazyKeys.add(`${kind}:${id}`);
    cache.set(id, rawJson);

    //Persiste bajo demanda como caché offline sin sobrescribir cartuchos del usuario
    if (store !== null) {
      await store.cacheBuiltinIfMissing(kind, id, rawJson);
    }

    return { rawJson, from: "lazy-asset" };
  }

  //Carga únicamente el manifiesto elegido, su planeta, su vehículo y su script FSW opcional
  public async loadMissionAssets(
    missionId: string,
    store: LocalCartridgeStore | null = null,
  ): Promise<LoadedMissionAssets> {
    const missionRes = await this.resolveCartridgeJson("mission", missionId, store);
    let missionParsed: unknown;
    try {
      missionParsed = JSON.parse(missionRes.rawJson);
    } catch (err) {
      throw new Error(
        `JSON inválido en misión '${missionId}': ${err instanceof Error ? err.message : String(err)}`,
      );
    }
    if (!isRecord(missionParsed) || typeof missionParsed.planet_id !== "string" || typeof missionParsed.vehicle_id !== "string") {
      throw new Error(`Manifiesto '${missionId}' carece de planet_id o vehicle_id`);
    }

    const planetId = missionParsed.planet_id;
    const vehicleId = missionParsed.vehicle_id;

    //Descarga únicamente planeta y vehículo requeridos por esta misión en paralelo
    const [planetRes, vehicleRes] = await Promise.all([
      this.resolveCartridgeJson("planet", planetId, store),
      this.resolveCartridgeJson("vehicle", vehicleId, store),
    ]);

    let planetParsed: unknown;
    let vehicleParsed: unknown;
    try {
      planetParsed = JSON.parse(planetRes.rawJson);
      vehicleParsed = JSON.parse(vehicleRes.rawJson);
    } catch (err) {
      throw new Error(
        `JSON inválido en dependencias de '${missionId}': ${err instanceof Error ? err.message : String(err)}`,
      );
    }

    const validated = validateMissionBundle(planetParsed, vehicleParsed, missionParsed);
    if (!validated.ok) {
      const first = validated.errors[0];
      const detail = first === undefined ? "error desconocido" : `${first.path}: ${first.message}`;
      throw new CartridgeValidationError(`Paquete de misión '${missionId}' inválido: ${detail}`, validated.errors);
    }

    const fswScript =
      store !== null ? await store.getFswScript(validated.value.mission.fsw_id) : null;

    return {
      missionId: validated.value.mission.id,
      planetId: validated.value.planet.id,
      vehicleId: validated.value.vehicle.id,
      planetJson: planetRes.rawJson,
      vehicleJson: vehicleRes.rawJson,
      missionJson: missionRes.rawJson,
      planet: validated.value.planet,
      vehicle: validated.value.vehicle,
      mission: validated.value.mission,
      fswScript,
      loadedFrom: {
        planet: planetRes.from,
        vehicle: vehicleRes.from,
        mission: missionRes.from,
      },
    };
  }

  //Compone el listado del catálogo combinando metadatos integrados y misiones guardadas en IndexedDB
  public async buildMissionCatalog(store: LocalCartridgeStore | null): Promise<MissionCatalogItem[]> {
    const byId = new Map<string, MissionCatalogItem>();
    for (let i = 0; i < BUILTIN_MISSION_CATALOG.length; i = (i + 1) | 0) {
      const entry = BUILTIN_MISSION_CATALOG[i];
      if (entry === undefined) {
        continue;
      }
      byId.set(entry.id, {
        id: entry.id,
        displayName: entry.displayName,
        planetId: entry.planetId,
        vehicleId: entry.vehicleId,
        fswId: entry.fswId,
        source: "builtin",
        cachedInDb: false,
      });
    }

    if (store !== null) {
      const storedMissions = await store.listMissionsMeta();
      for (let i = 0; i < storedMissions.length; i = (i + 1) | 0) {
        const meta = storedMissions[i];
        if (meta === undefined) {
          continue;
        }
        const existing = byId.get(meta.id);
        const source: "builtin" | "user" | "override" =
          existing !== undefined && meta.source === "user"
            ? "override"
            : existing !== undefined
              ? "builtin"
              : "user";
        byId.set(meta.id, {
          id: meta.id,
          displayName: meta.displayName,
          planetId: meta.planetId ?? existing?.planetId ?? "",
          vehicleId: meta.vehicleId ?? existing?.vehicleId ?? "",
          fswId: meta.fswId ?? existing?.fswId ?? "",
          source,
          cachedInDb: true,
        });
      }
    }

    return Array.from(byId.values());
  }
}

let sharedMissionLoader: MissionLoader | null = null;

export function getSharedMissionLoader(): MissionLoader {
  if (sharedMissionLoader === null) {
    sharedMissionLoader = new MissionLoader();
  }
  return sharedMissionLoader;
}

//Importa un archivo local (.json de cartucho/bundle/script o .js/.mjs FSW) hacia IndexedDB sin backend
export async function importLocalFile(
  file: File,
  store: LocalCartridgeStore,
  expectedKind?: ImportableKind,
  loader: MissionLoader = getSharedMissionLoader(),
): Promise<FileImportResult> {
  const fileName = file.name || "archivo";
  let text: string;
  try {
    text = await file.text();
  } catch (err) {
    return {
      fileName,
      ok: false,
      error: `No se pudo leer el archivo: ${err instanceof Error ? err.message : String(err)}`,
    };
  }

  const lowerName = fileName.toLowerCase();
  if (expectedKind === "fsw_script" && (lowerName.endsWith(".js") || lowerName.endsWith(".mjs"))) {
    return importRawJsFswScript(fileName, text, store);
  }
  if (expectedKind === undefined && (lowerName.endsWith(".js") || lowerName.endsWith(".mjs"))) {
    return importRawJsFswScript(fileName, text, store);
  }

  let parsed: unknown;
  try {
    parsed = JSON.parse(text);
  } catch (err) {
    return {
      fileName,
      ok: false,
      error: `JSON inválido: ${err instanceof Error ? err.message : String(err)}`,
    };
  }

  const detected = expectedKind ?? detectImportableKind(parsed);
  if (detected === null) {
    return {
      fileName,
      ok: false,
      error: "No se pudo identificar el tipo (planet, vehicle, mission, fsw_script o mission_bundle)",
    };
  }

  try {
    if (detected === "planet") {
      const saved = await store.putPlanet(text, "user");
      loader.invalidateEntry("planet", saved.id);
      return { fileName, ok: true, kind: "planet", id: saved.id, displayName: saved.displayName };
    }
    if (detected === "vehicle") {
      const saved = await store.putVehicle(text, "user");
      loader.invalidateEntry("vehicle", saved.id);
      return { fileName, ok: true, kind: "vehicle", id: saved.id, displayName: saved.displayName };
    }
    if (detected === "mission") {
      const saved = await store.putMission(text, "user");
      loader.invalidateEntry("mission", saved.id);
      return { fileName, ok: true, kind: "mission", id: saved.id, displayName: saved.displayName };
    }
    if (detected === "fsw_script") {
      if (!isRecord(parsed)) {
        return { fileName, ok: false, error: "fsw_script debe ser un objeto JSON" };
      }
      if (parsed.schema_version !== undefined && parsed.schema_version !== SCHEMA_VERSION) {
        return {
          fileName,
          ok: false,
          error: `schema_version no soportada: ${String(parsed.schema_version)}`,
        };
      }
      const id = typeof parsed.id === "string" ? parsed.id : "";
      const displayName =
        typeof parsed.display_name === "string" ? parsed.display_name : id;
      const code = typeof parsed.code === "string" ? parsed.code : "";
      const notes = typeof parsed.notes === "string" ? parsed.notes : undefined;
      const saved = await store.putFswScript({ id, displayName, code, source: "user", notes });
      return { fileName, ok: true, kind: "fsw_script", id: saved.id, displayName: saved.displayName };
    }

    //Paquete completo portable: valida referencias cruzadas antes de persistir las 3 piezas
    if (!isRecord(parsed)) {
      return { fileName, ok: false, error: "mission_bundle debe ser un objeto JSON" };
    }
    if (parsed.schema_version !== SCHEMA_VERSION) {
      return {
        fileName,
        ok: false,
        error: `schema_version no soportada: ${String(parsed.schema_version)}`,
      };
    }
    const bundleCheck = validateMissionBundle(parsed.planet, parsed.vehicle, parsed.mission);
    if (!bundleCheck.ok) {
      const first = bundleCheck.errors[0];
      return {
        fileName,
        ok: false,
        kind: "mission_bundle",
        error: first === undefined ? "Paquete de misión inválido" : `${first.path}: ${first.message}`,
        issues: bundleCheck.errors,
      };
    }
    await store.putPlanet(JSON.stringify(bundleCheck.value.planet, null, 2), "user");
    await store.putVehicle(JSON.stringify(bundleCheck.value.vehicle, null, 2), "user");
    await store.putMission(JSON.stringify(bundleCheck.value.mission, null, 2), "user");
    loader.invalidateEntry("planet", bundleCheck.value.planet.id);
    loader.invalidateEntry("vehicle", bundleCheck.value.vehicle.id);
    loader.invalidateEntry("mission", bundleCheck.value.mission.id);

    if (isRecord(parsed.fsw_script)) {
      const s = parsed.fsw_script;
      if (typeof s.id === "string" && typeof s.code === "string" && s.code.trim().length > 0) {
        await store.putFswScript({
          id: s.id,
          displayName: typeof s.display_name === "string" ? s.display_name : s.id,
          code: s.code,
          source: "user",
          notes: typeof s.notes === "string" ? s.notes : undefined,
        });
      }
    }

    return {
      fileName,
      ok: true,
      kind: "mission_bundle",
      id: bundleCheck.value.mission.id,
      displayName: bundleCheck.value.mission.display_name,
    };
  } catch (err) {
    if (err instanceof CartridgeValidationError) {
      return {
        fileName,
        ok: false,
        kind: detected,
        error: err.message,
        issues: err.issues,
      };
    }
    return {
      fileName,
      ok: false,
      kind: detected,
      error: err instanceof Error ? err.message : String(err),
    };
  }
}

async function importRawJsFswScript(
  fileName: string,
  code: string,
  store: LocalCartridgeStore,
): Promise<FileImportResult> {
  const dotIdx = fileName.lastIndexOf(".");
  const stem = dotIdx > 0 ? fileName.slice(0, dotIdx) : fileName;
  const id = sanitizeScriptId(stem);
  try {
    const saved = await store.putFswScript({
      id,
      displayName: stem,
      code,
      source: "user",
      notes: `Importado desde ${fileName}`,
    });
    return { fileName, ok: true, kind: "fsw_script", id: saved.id, displayName: saved.displayName };
  } catch (err) {
    return {
      fileName,
      ok: false,
      kind: "fsw_script",
      error: err instanceof Error ? err.message : String(err),
    };
  }
}

export async function importLocalFiles(
  files: FileList | readonly File[],
  store: LocalCartridgeStore,
  loader: MissionLoader = getSharedMissionLoader(),
): Promise<BatchImportResult> {
  const results: FileImportResult[] = [];
  let succeeded = 0;
  let failed = 0;
  for (let i = 0; i < files.length; i = (i + 1) | 0) {
    const file = files[i];
    if (file === undefined) {
      continue;
    }
    const res = await importLocalFile(file, store, undefined, loader);
    results.push(res);
    if (res.ok) {
      succeeded = (succeeded + 1) | 0;
    } else {
      failed = (failed + 1) | 0;
    }
  }
  return { results, succeeded, failed };
}

//Serializa un cartucho o script FSW almacenado en IndexedDB sin llamadas a red
export async function exportCartridgeToJson(
  kind: StoredItemKind,
  id: string,
  store: LocalCartridgeStore,
): Promise<{ readonly fileName: string; readonly jsonText: string }> {
  const stem = safeFileStem(id);
  if (kind === "planet") {
    const row = await store.getPlanetRaw(id);
    if (row === null) {
      throw new Error(`Planeta '${id}' no encontrado en IndexedDB`);
    }
    return { fileName: `planet_${stem}.json`, jsonText: row.rawJson };
  }
  if (kind === "vehicle") {
    const row = await store.getVehicleRaw(id);
    if (row === null) {
      throw new Error(`Vehículo '${id}' no encontrado en IndexedDB`);
    }
    return { fileName: `vehicle_${stem}.json`, jsonText: row.rawJson };
  }
  if (kind === "mission") {
    const row = await store.getMissionRaw(id);
    if (row === null) {
      throw new Error(`Misión '${id}' no encontrada en IndexedDB`);
    }
    return { fileName: `mission_${stem}.json`, jsonText: row.rawJson };
  }

  const script = await store.getFswScript(id);
  if (script === null) {
    throw new Error(`Script FSW '${id}' no encontrado en IndexedDB`);
  }
  const envelope: FswScriptEnvelopeJson = {
    schema_version: SCHEMA_VERSION,
    kind: "fsw_script",
    id: script.id,
    display_name: script.displayName,
    code: script.code,
    ...(script.notes !== undefined ? { notes: script.notes } : {}),
  };
  return { fileName: `fsw_${stem}.json`, jsonText: JSON.stringify(envelope, null, 2) };
}

//Empaqueta la misión seleccionada (planeta + vehículo + manifiesto + script FSW opcional) en un solo JSON portable
export async function exportMissionBundleToJson(
  missionId: string,
  store: LocalCartridgeStore,
  loader: MissionLoader = getSharedMissionLoader(),
): Promise<{ readonly fileName: string; readonly jsonText: string }> {
  const assets = await loader.loadMissionAssets(missionId, store);
  const envelope: MissionBundleEnvelopeJson = {
    schema_version: SCHEMA_VERSION,
    kind: "mission_bundle",
    planet: assets.planet,
    vehicle: assets.vehicle,
    mission: assets.mission,
    ...(assets.fswScript !== null
      ? {
          fsw_script: {
            id: assets.fswScript.id,
            display_name: assets.fswScript.displayName,
            code: assets.fswScript.code,
            ...(assets.fswScript.notes !== undefined ? { notes: assets.fswScript.notes } : {}),
          },
        }
      : {}),
  };
  return {
    fileName: `mission_bundle_${safeFileStem(missionId)}.json`,
    jsonText: JSON.stringify(envelope, null, 2),
  };
}

//Dispara la descarga local mediante Blob y URL temporal (100% client-side)
export function triggerLocalJsonDownload(fileName: string, jsonText: string): void {
  const blob = new Blob([jsonText], { type: "application/json;charset=utf-8" });
  const objectUrl = URL.createObjectURL(blob);
  const anchor = document.createElement("a");
  anchor.href = objectUrl;
  anchor.download = fileName;
  anchor.style.display = "none";
  document.body.append(anchor);
  anchor.click();
  anchor.remove();
  setTimeout(() => {
    URL.revokeObjectURL(objectUrl);
  }, 0);
}

//Habilita drag-and-drop de archivos .json/.js sobre un contenedor DOM y devuelve función de limpieza
export function attachFileDropZone(
  element: HTMLElement,
  store: LocalCartridgeStore,
  onImported: (result: BatchImportResult) => void,
  loader: MissionLoader = getSharedMissionLoader(),
): () => void {
  const onDragOver = (event: DragEvent): void => {
    event.preventDefault();
    if (event.dataTransfer !== null) {
      event.dataTransfer.dropEffect = "copy";
    }
    element.classList.add("is-drag-over");
  };
  const onDragLeave = (event: DragEvent): void => {
    if (event.relatedTarget instanceof Node && element.contains(event.relatedTarget)) {
      return;
    }
    element.classList.remove("is-drag-over");
  };
  const onDrop = (event: DragEvent): void => {
    event.preventDefault();
    element.classList.remove("is-drag-over");
    const files = event.dataTransfer?.files;
    if (files === undefined || files.length === 0) {
      return;
    }
    void importLocalFiles(files, store, loader).then(onImported);
  };

  element.addEventListener("dragover", onDragOver);
  element.addEventListener("dragleave", onDragLeave);
  element.addEventListener("drop", onDrop);

  return (): void => {
    element.classList.remove("is-drag-over");
    element.removeEventListener("dragover", onDragOver);
    element.removeEventListener("dragleave", onDragLeave);
    element.removeEventListener("drop", onDrop);
  };
}
