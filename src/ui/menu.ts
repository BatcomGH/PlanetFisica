import {
  attachFileDropZone,
  BUILTIN_MISSION_CATALOG,
  exportMissionBundleToJson,
  getSharedMissionLoader,
  importLocalFiles,
  triggerLocalJsonDownload,
  type BatchImportResult,
  type MissionCatalogItem,
} from "../assets/mission_loader";
import {
  VEHICLE_AGENCIES,
  VEHICLE_COUNT,
  VEHICLE_LANDING_YEARS,
  VEHICLE_NAMES,
  VEHICLE_THUMBNAILS,
} from "../data/vehicles";
import {
  initMarsSimulation,
  setMarsSimulationActive,
  setPendingMissionAssets,
} from "../render/marsView";
import { initStudio, setStudioActive } from "../render/studioView";
import { getSharedCartridgeStore, type LocalCartridgeStore } from "../storage/indexed_db";

const VIEW_MENU = 0;
const VIEW_VEHICLES = 1;
const VIEW_VEHICLE_DETAIL = 2;
const VIEW_SIMULATION_MENU = 3;
const VIEW_DESCENT_SETUP = 4;
const VIEW_MARS_SIM = 5;
const SETTING_LAST_MISSION_ID = "last_mission_id";
const DEFAULT_MISSION_ID = "mars2020_jezero";

let activeView = VIEW_MENU;
let selectedVehicleIndex = -1;
let descentVehicleIndex = -1;
let selectedMissionId = DEFAULT_MISSION_ID;
let localStore: LocalCartridgeStore | null = null;
let storeInitStarted = false;
let missionCatalog: MissionCatalogItem[] = BUILTIN_MISSION_CATALOG.map((entry) => ({
  ...entry,
  source: "builtin",
  cachedInDb: false,
}));
let dropZoneCleanup: (() => void) | null = null;

let menuSection: HTMLElement | null = null;
let vehiclesSection: HTMLElement | null = null;
let vehicleDetailSection: HTMLElement | null = null;
let simulationMenuSection: HTMLElement | null = null;
let descentSetupSection: HTMLElement | null = null;
let marsSimSection: HTMLElement | null = null;

let studioHostEl: HTMLElement | null = null;
let marsHostEl: HTMLElement | null = null;
let descentStartBtn: HTMLButtonElement | null = null;
let missionSelectEl: HTMLSelectElement | null = null;
let cartridgeStatusEl: HTMLParagraphElement | null = null;
let cartridgeSummaryEl: HTMLParagraphElement | null = null;
let deleteMissionBtn: HTMLButtonElement | null = null;
let exportMissionBtn: HTMLButtonElement | null = null;
let importFileInputEl: HTMLInputElement | null = null;
const descentVehicleButtons: HTMLButtonElement[] = [];

function setCartridgeStatus(message: string, isError = false): void {
  if (cartridgeStatusEl === null) {
    return;
  }
  cartridgeStatusEl.textContent = message;
  cartridgeStatusEl.classList.toggle("is-error", isError);
}

function renderMissionSelect(): void {
  if (missionSelectEl === null) {
    return;
  }
  const frag = document.createDocumentFragment();
  let foundSelected = false;
  let selectedSource: "builtin" | "user" | "override" = "builtin";

  for (let i = 0; i < missionCatalog.length; i = (i + 1) | 0) {
    const item = missionCatalog[i];
    if (item === undefined) {
      continue;
    }
    const opt = document.createElement("option");
    opt.value = item.id;
    const tag =
      item.source === "user"
        ? " [local]"
        : item.source === "override"
          ? " [override]"
          : item.cachedInDb
            ? " [offline]"
            : "";
    opt.textContent = `${item.displayName}${tag}`;
    if (item.id === selectedMissionId) {
      opt.selected = true;
      foundSelected = true;
      selectedSource = item.source;
    }
    frag.append(opt);
  }

  missionSelectEl.replaceChildren(frag);
  if (!foundSelected && missionCatalog[0] !== undefined) {
    selectedMissionId = missionCatalog[0].id;
    selectedSource = missionCatalog[0].source;
    missionSelectEl.value = selectedMissionId;
  }
  if (deleteMissionBtn !== null) {
    deleteMissionBtn.disabled = selectedSource === "builtin" || localStore === null;
  }
  if (exportMissionBtn !== null) {
    exportMissionBtn.disabled = selectedMissionId.length === 0;
  }
}

async function refreshCartridgeState(): Promise<void> {
  const loader = getSharedMissionLoader();
  missionCatalog = await loader.buildMissionCatalog(localStore);
  renderMissionSelect();

  if (cartridgeSummaryEl === null) {
    return;
  }
  if (localStore === null) {
    cartridgeSummaryEl.textContent = "Almacenamiento local IndexedDB no disponible.";
    return;
  }
  const [planets, vehicles, missions, scripts] = await Promise.all([
    localStore.listPlanetsMeta(),
    localStore.listVehiclesMeta(),
    localStore.listMissionsMeta(),
    localStore.listFswScriptsMeta(),
  ]);
  cartridgeSummaryEl.textContent =
    `IndexedDB: ${planets.length} planetas, ${vehicles.length} vehículos, ` +
    `${missions.length} misiones, ${scripts.length} scripts FSW.`;
}

function ensureLocalStoreInitialized(): void {
  if (storeInitStarted) {
    return;
  }
  storeInitStarted = true;
  void getSharedCartridgeStore()
    .then(async (store) => {
      localStore = store;
      const savedMissionId = await store.getSetting(SETTING_LAST_MISSION_ID);
      if (savedMissionId !== null && savedMissionId.trim().length > 0) {
        selectedMissionId = savedMissionId;
        if (savedMissionId === DEFAULT_MISSION_ID && descentVehicleIndex < 0) {
          descentVehicleIndex = 0;
          syncDescentVehicleButtons();
        }
      }
      if (descentSetupSection !== null && dropZoneCleanup === null) {
        dropZoneCleanup = attachFileDropZone(descentSetupSection, store, handleBatchImported);
      }
      await refreshCartridgeState();
      setCartridgeStatus("Persistencia offline lista (arrastra .json o .js aquí).");
    })
    .catch((err: unknown) => {
      localStore = null;
      setCartridgeStatus(
        `IndexedDB no disponible: ${err instanceof Error ? err.message : String(err)}`,
        true,
      );
      void refreshCartridgeState();
    });
}

function syncDescentVehicleButtons(): void {
  for (let i = 0; i < descentVehicleButtons.length; i = (i + 1) | 0) {
    const item = descentVehicleButtons[i];
    if (item !== undefined) {
      const isSelected = i === descentVehicleIndex;
      item.classList.toggle("is-selected", isSelected);
      item.setAttribute("aria-pressed", isSelected ? "true" : "false");
    }
  }
  if (descentStartBtn !== null) {
    descentStartBtn.disabled = descentVehicleIndex < 0 && selectedMissionId.length === 0;
  }
}

function handleBatchImported(result: BatchImportResult): void {
  if (result.succeeded > 0) {
    const firstOk = result.results.find((r) => r.ok && (r.kind === "mission" || r.kind === "mission_bundle"));
    if (firstOk?.id !== undefined) {
      selectedMissionId = firstOk.id;
      if (localStore !== null) {
        void localStore.setSetting(SETTING_LAST_MISSION_ID, selectedMissionId);
      }
    }
  }
  void refreshCartridgeState();
  if (result.failed > 0) {
    const firstErr = result.results.find((r) => !r.ok);
    setCartridgeStatus(
      `Importados: ${result.succeeded}, errores: ${result.failed}. ${firstErr?.fileName ?? ""}: ${firstErr?.error ?? ""}`,
      true,
    );
  } else {
    setCartridgeStatus(`Importados ${result.succeeded} archivo(s) en IndexedDB.`);
  }
}

function setView(nextView: number): void {
  if (
    activeView === nextView ||
    menuSection === null ||
    vehiclesSection === null ||
    vehicleDetailSection === null ||
    simulationMenuSection === null ||
    descentSetupSection === null ||
    marsSimSection === null
  ) {
    return;
  }
  activeView = nextView;
  menuSection.hidden = nextView !== VIEW_MENU;
  vehiclesSection.hidden = nextView !== VIEW_VEHICLES;
  vehicleDetailSection.hidden = nextView !== VIEW_VEHICLE_DETAIL;
  simulationMenuSection.hidden = nextView !== VIEW_SIMULATION_MENU;
  descentSetupSection.hidden = nextView !== VIEW_DESCENT_SETUP;
  marsSimSection.hidden = nextView !== VIEW_MARS_SIM;

  if (nextView === VIEW_DESCENT_SETUP) {
    ensureLocalStoreInitialized();
    renderMissionSelect();
  }

  if (nextView === VIEW_VEHICLE_DETAIL && studioHostEl !== null) {
    initStudio(studioHostEl);
    setStudioActive(true);
  } else {
    setStudioActive(false);
  }

  if (nextView === VIEW_MARS_SIM && marsHostEl !== null) {
    initMarsSimulation(marsHostEl);
    setMarsSimulationActive(true);
  } else {
    setMarsSimulationActive(false);
  }
}

function handleOpenSimulationMenu(): void {
  setView(VIEW_SIMULATION_MENU);
}

function handleOpenDescentSetup(): void {
  setView(VIEW_DESCENT_SETUP);
}

function handleStartDescent(): void {
  const missionId = selectedMissionId.length > 0 ? selectedMissionId : DEFAULT_MISSION_ID;
  if (descentVehicleIndex < 0 && missionId.length === 0) {
    return;
  }
  if (descentStartBtn !== null) {
    descentStartBtn.disabled = true;
  }
  const loader = getSharedMissionLoader();
  setCartridgeStatus(`Cargando misión '${missionId}' bajo demanda...`);

  void loader
    .loadMissionAssets(missionId, localStore)
    .then(async (assets) => {
      let useNativeMars2020 = false;
      if (missionId === DEFAULT_MISSION_ID) {
        const storedMission = localStore !== null ? await localStore.getMissionRaw(missionId) : null;
        useNativeMars2020 = storedMission === null || storedMission.source !== "user";
      }
      if (localStore !== null) {
        await localStore.setSetting(SETTING_LAST_MISSION_ID, missionId);
      }
      await refreshCartridgeState();
      setCartridgeStatus(
        `Misión '${missionId}' lista (${assets.loadedFrom.mission}/${assets.loadedFrom.planet}/${assets.loadedFrom.vehicle}).`,
      );
      setPendingMissionAssets(assets, useNativeMars2020);
      setView(VIEW_MARS_SIM);
    })
    .catch((err: unknown) => {
      setCartridgeStatus(
        `Error cargando '${missionId}': ${err instanceof Error ? err.message : String(err)}`,
        true,
      );
    })
    .finally(() => {
      if (descentStartBtn !== null) {
        descentStartBtn.disabled = false;
      }
    });
}

function handleBackToSimulationMenu(): void {
  setView(VIEW_SIMULATION_MENU);
}

function handleBackToDescentSetup(): void {
  setView(VIEW_DESCENT_SETUP);
}

function handleDescentVehicleClick(event: MouseEvent): void {
  const target = event.target;
  if (!(target instanceof Element)) {
    return;
  }
  const btn = target.closest(".descent-vehicle-btn");
  if (!(btn instanceof HTMLButtonElement)) {
    return;
  }
  const rawIndex = btn.dataset.vehicleIndex;
  if (rawIndex === undefined) {
    return;
  }
  const index = Number(rawIndex) | 0;
  if (index < 0 || index >= VEHICLE_COUNT) {
    return;
  }
  descentVehicleIndex = index;
  if (index === 0) {
    selectedMissionId = DEFAULT_MISSION_ID;
    if (localStore !== null) {
      void localStore.setSetting(SETTING_LAST_MISSION_ID, selectedMissionId);
    }
    renderMissionSelect();
  }
  syncDescentVehicleButtons();
}

function handleMissionSelectChange(): void {
  if (missionSelectEl === null) {
    return;
  }
  selectedMissionId = missionSelectEl.value;
  if (descentVehicleIndex < 0 && selectedMissionId === DEFAULT_MISSION_ID) {
    descentVehicleIndex = 0;
  }
  syncDescentVehicleButtons();
  renderMissionSelect();
  if (localStore !== null) {
    void localStore.setSetting(SETTING_LAST_MISSION_ID, selectedMissionId);
  }
}

function handleImportButtonClick(): void {
  importFileInputEl?.click();
}

function handleImportInputChange(): void {
  if (importFileInputEl === null || importFileInputEl.files === null || localStore === null) {
    return;
  }
  const files = importFileInputEl.files;
  if (files.length === 0) {
    return;
  }
  const loader = getSharedMissionLoader();
  void importLocalFiles(files, localStore, loader).then((res) => {
    if (importFileInputEl !== null) {
      importFileInputEl.value = "";
    }
    handleBatchImported(res);
  });
}

function handleExportMissionClick(): void {
  if (localStore === null) {
    setCartridgeStatus("IndexedDB no disponible para exportar.", true);
    return;
  }
  const missionId = selectedMissionId;
  setCartridgeStatus(`Empaquetando '${missionId}' para descarga local...`);
  void exportMissionBundleToJson(missionId, localStore, getSharedMissionLoader())
    .then(({ fileName, jsonText }) => {
      triggerLocalJsonDownload(fileName, jsonText);
      setCartridgeStatus(`Exportado '${fileName}' localmente (0 backend).`);
      return refreshCartridgeState();
    })
    .catch((err: unknown) => {
      setCartridgeStatus(
        `Error exportando '${missionId}': ${err instanceof Error ? err.message : String(err)}`,
        true,
      );
    });
}

function handleDeleteMissionClick(): void {
  if (localStore === null) {
    return;
  }
  const missionId = selectedMissionId;
  void localStore
    .deleteMission(missionId)
    .then(() => {
      getSharedMissionLoader().invalidateEntry("mission", missionId);
      setCartridgeStatus(`Misión local '${missionId}' eliminada de IndexedDB.`);
      return refreshCartridgeState();
    })
    .catch((err: unknown) => {
      setCartridgeStatus(
        `Error eliminando '${missionId}': ${err instanceof Error ? err.message : String(err)}`,
        true,
      );
    });
}

function handleOpenVehicles(): void {
  setView(VIEW_VEHICLES);
}

function handleBackToMenu(): void {
  setView(VIEW_MENU);
}

function handleBackToVehicles(): void {
  setView(VIEW_VEHICLES);
}

//Delegación única en el grid para evitar crear un closure por cada tarjeta
function handleVehicleGridClick(event: MouseEvent): void {
  const target = event.target;
  if (!(target instanceof Element)) {
    return;
  }
  const card = target.closest(".vehicle-card");
  if (!(card instanceof HTMLButtonElement)) {
    return;
  }
  const rawIndex = card.dataset.vehicleIndex;
  if (rawIndex === undefined) {
    return;
  }
  const index = Number(rawIndex) | 0;
  if (index < 0 || index >= VEHICLE_COUNT) {
    return;
  }
  selectedVehicleIndex = index;
  setView(VIEW_VEHICLE_DETAIL);
}

export function getSelectedVehicleIndex(): number {
  return selectedVehicleIndex;
}

function createMenuButton(label: string, enabled: boolean): HTMLButtonElement {
  const button = document.createElement("button");
  button.type = "button";
  button.textContent = label;
  button.disabled = !enabled;
  return button;
}

function buildMenuSection(): HTMLElement {
  const section = document.createElement("section");
  section.className = "view";

  const nav = document.createElement("nav");
  nav.className = "menu-list";
  nav.setAttribute("aria-label", "Menú principal");

  const simButton = createMenuButton("Entrar al modo simulación", true);
  const vehiclesButton = createMenuButton("Vehículos disponibles", true);
  const optionsButton = createMenuButton("Opciones", false);
  const aboutButton = createMenuButton("Acerca de", false);

  simButton.addEventListener("click", handleOpenSimulationMenu);
  vehiclesButton.addEventListener("click", handleOpenVehicles);

  nav.append(simButton, vehiclesButton, optionsButton, aboutButton);
  section.append(nav);
  return section;
}

function buildVehicleCard(index: number): HTMLButtonElement {
  const card = document.createElement("button");
  card.type = "button";
  card.className = "vehicle-card";
  card.dataset.vehicleIndex = String(index);

  //Miniatura WebP pre-renderizada desde el modelo 3D real
  const thumb = document.createElement("div");
  thumb.className = "vehicle-thumb";
  const thumbSrc = VEHICLE_THUMBNAILS[index];
  if (thumbSrc !== undefined && thumbSrc !== "") {
    const img = document.createElement("img");
    img.className = "vehicle-thumb-img";
    img.src = thumbSrc;
    img.alt = VEHICLE_NAMES[index] ?? "";
    img.loading = "lazy";
    img.decoding = "async";
    thumb.append(img);
  }

  const name = document.createElement("h2");
  name.className = "vehicle-name";
  name.textContent = VEHICLE_NAMES[index] ?? "";

  const agency = document.createElement("p");
  agency.className = "vehicle-meta";
  agency.textContent = `Agencia: ${VEHICLE_AGENCIES[index] ?? ""}`;

  const year = document.createElement("p");
  year.className = "vehicle-meta";
  year.textContent = `Año de aterrizaje: ${VEHICLE_LANDING_YEARS[index] ?? 0}`;

  card.append(thumb, name, agency, year);
  return card;
}

function buildVehiclesSection(): HTMLElement {
  const section = document.createElement("section");
  section.className = "view";
  section.hidden = true;

  const header = document.createElement("div");
  header.className = "vehicles-header";

  const backButton = document.createElement("button");
  backButton.type = "button";
  backButton.textContent = "Volver";
  backButton.addEventListener("click", handleBackToMenu);

  const title = document.createElement("h1");
  title.textContent = "Vehículos disponibles";

  header.append(backButton, title);

  const grid = document.createElement("div");
  grid.className = "vehicles-grid";
  grid.addEventListener("click", handleVehicleGridClick);

  const fragment = document.createDocumentFragment();
  for (let i = 0; i < VEHICLE_COUNT; i = (i + 1) | 0) {
    fragment.append(buildVehicleCard(i));
  }
  grid.append(fragment);

  section.append(header, grid);
  return section;
}

function buildVehicleDetailSection(): HTMLElement {
  const section = document.createElement("section");
  section.className = "view view-studio";
  section.hidden = true;

  const host = document.createElement("div");
  host.className = "studio-canvas-host";
  studioHostEl = host;

  const backButton = document.createElement("button");
  backButton.type = "button";
  backButton.className = "studio-back-btn";
  backButton.textContent = "Volver";
  backButton.addEventListener("click", handleBackToVehicles);

  section.append(host, backButton);
  return section;
}

function buildSimulationMenuSection(): HTMLElement {
  const section = document.createElement("section");
  section.className = "view";
  section.hidden = true;

  const header = document.createElement("div");
  header.className = "vehicles-header";

  const backButton = document.createElement("button");
  backButton.type = "button";
  backButton.textContent = "Volver";
  backButton.addEventListener("click", handleBackToMenu);

  const title = document.createElement("h1");
  title.textContent = "Modo simulación";

  header.append(backButton, title);

  const nav = document.createElement("nav");
  nav.className = "menu-list";
  nav.setAttribute("aria-label", "Modo simulación");

  const descentButton = createMenuButton("Simular descenso", true);
  const physicsLabButton = createMenuButton("Física interactiva del descenso", false);

  descentButton.addEventListener("click", handleOpenDescentSetup);

  nav.append(descentButton, physicsLabButton);
  section.append(header, nav);
  return section;
}

function buildDescentSetupSection(): HTMLElement {
  const section = document.createElement("section");
  section.className = "view";
  section.hidden = true;

  const header = document.createElement("div");
  header.className = "vehicles-header";

  const backButton = document.createElement("button");
  backButton.type = "button";
  backButton.textContent = "Volver";
  backButton.addEventListener("click", handleBackToSimulationMenu);

  const title = document.createElement("h1");
  title.textContent = "Simular descenso — Elegir vehículo";

  header.append(backButton, title);

  const list = document.createElement("div");
  list.className = "descent-vehicle-list";
  list.addEventListener("click", handleDescentVehicleClick);

  descentVehicleButtons.length = 0;
  for (let i = 0; i < VEHICLE_COUNT; i = (i + 1) | 0) {
    const btn = document.createElement("button");
    btn.type = "button";
    btn.className = "descent-vehicle-btn";
    btn.dataset.vehicleIndex = String(i);
    btn.setAttribute("aria-pressed", "false");
    btn.textContent = `${VEHICLE_NAMES[i] ?? ""} (${VEHICLE_AGENCIES[i] ?? ""})`;
    descentVehicleButtons.push(btn);
    list.append(btn);
  }

  const cartridgePanel = document.createElement("div");
  cartridgePanel.className = "cartridge-panel";

  const panelTitle = document.createElement("h2");
  panelTitle.className = "cartridge-panel-title";
  panelTitle.textContent = "Cartuchos de misión locales (IndexedDB / Offline)";

  const selectRow = document.createElement("label");
  selectRow.className = "cartridge-row";
  const selectLabel = document.createElement("span");
  selectLabel.textContent = "Misión:";
  const missionSelect = document.createElement("select");
  missionSelect.className = "cartridge-select";
  missionSelect.addEventListener("change", handleMissionSelectChange);
  missionSelectEl = missionSelect;
  selectRow.append(selectLabel, missionSelect);

  const fileInput = document.createElement("input");
  fileInput.type = "file";
  fileInput.multiple = true;
  fileInput.accept = ".json,.js,.mjs";
  fileInput.hidden = true;
  fileInput.addEventListener("change", handleImportInputChange);
  importFileInputEl = fileInput;

  const toolRow = document.createElement("div");
  toolRow.className = "cartridge-actions";
  const importBtn = createMenuButton("Importar .json / .js", true);
  importBtn.addEventListener("click", handleImportButtonClick);
  const exportBtn = createMenuButton("Exportar misión (.json)", true);
  exportBtn.addEventListener("click", handleExportMissionClick);
  exportMissionBtn = exportBtn;
  const deleteBtn = createMenuButton("Eliminar local", false);
  deleteBtn.addEventListener("click", handleDeleteMissionClick);
  deleteMissionBtn = deleteBtn;
  toolRow.append(importBtn, exportBtn, deleteBtn, fileInput);

  const summary = document.createElement("p");
  summary.className = "cartridge-meta";
  summary.textContent = "Carga perezosa activa: los JSON se descargan solo al iniciar o exportar.";
  cartridgeSummaryEl = summary;

  const status = document.createElement("p");
  status.className = "cartridge-status";
  status.textContent = "Arrastra archivos .json o .js aquí para guardarlos en el navegador.";
  cartridgeStatusEl = status;

  cartridgePanel.append(panelTitle, selectRow, toolRow, summary, status);

  const actions = document.createElement("div");
  actions.className = "descent-actions";

  const startButton = createMenuButton("Iniciar", true);
  startButton.addEventListener("click", handleStartDescent);
  descentStartBtn = startButton;

  actions.append(startButton);
  section.append(header, list, cartridgePanel, actions);
  renderMissionSelect();
  return section;
}

function buildMarsSimSection(): HTMLElement {
  const section = document.createElement("section");
  section.className = "view view-studio";
  section.hidden = true;

  const host = document.createElement("div");
  host.className = "studio-canvas-host";
  marsHostEl = host;

  const backButton = document.createElement("button");
  backButton.type = "button";
  backButton.className = "studio-back-btn";
  backButton.textContent = "Volver";
  backButton.addEventListener("click", handleBackToDescentSetup);

  section.append(host, backButton);
  return section;
}

//Preasigna las vistas una sola vez para evitar reconstruir el DOM al navegar
export function initMenu(root: HTMLElement): void {
  menuSection = buildMenuSection();
  vehiclesSection = buildVehiclesSection();
  vehicleDetailSection = buildVehicleDetailSection();
  simulationMenuSection = buildSimulationMenuSection();
  descentSetupSection = buildDescentSetupSection();
  marsSimSection = buildMarsSimSection();
  activeView = VIEW_MENU;

  const fragment = document.createDocumentFragment();
  fragment.append(
    menuSection,
    vehiclesSection,
    vehicleDetailSection,
    simulationMenuSection,
    descentSetupSection,
    marsSimSection,
  );
  root.replaceChildren(fragment);
}
