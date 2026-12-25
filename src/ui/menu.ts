import {
  VEHICLE_AGENCIES,
  VEHICLE_COUNT,
  VEHICLE_LANDING_YEARS,
  VEHICLE_NAMES,
  VEHICLE_THUMBNAILS,
} from "../data/vehicles";
import { initMarsSimulation, setMarsSimulationActive } from "../render/marsView";
import { initStudio, setStudioActive } from "../render/studioView";

const VIEW_MENU = 0;
const VIEW_VEHICLES = 1;
const VIEW_VEHICLE_DETAIL = 2;
const VIEW_SIMULATION_MENU = 3;
const VIEW_DESCENT_SETUP = 4;
const VIEW_MARS_SIM = 5;

let activeView = VIEW_MENU;
let selectedVehicleIndex = -1;
let descentVehicleIndex = -1;

let menuSection: HTMLElement | null = null;
let vehiclesSection: HTMLElement | null = null;
let vehicleDetailSection: HTMLElement | null = null;
let simulationMenuSection: HTMLElement | null = null;
let descentSetupSection: HTMLElement | null = null;
let marsSimSection: HTMLElement | null = null;

let studioHostEl: HTMLElement | null = null;
let marsHostEl: HTMLElement | null = null;
let descentStartBtn: HTMLButtonElement | null = null;
const descentVehicleButtons: HTMLButtonElement[] = [];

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
  if (descentVehicleIndex < 0 || descentVehicleIndex >= VEHICLE_COUNT) {
    return;
  }
  setView(VIEW_MARS_SIM);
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
  for (let i = 0; i < descentVehicleButtons.length; i = (i + 1) | 0) {
    const item = descentVehicleButtons[i];
    if (item !== undefined) {
      const isSelected = i === index;
      item.classList.toggle("is-selected", isSelected);
      item.setAttribute("aria-pressed", isSelected ? "true" : "false");
    }
  }
  if (descentStartBtn !== null) {
    descentStartBtn.disabled = false;
  }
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

  const actions = document.createElement("div");
  actions.className = "descent-actions";

  const startButton = createMenuButton("Iniciar", false);
  startButton.addEventListener("click", handleStartDescent);
  descentStartBtn = startButton;

  actions.append(startButton);
  section.append(header, list, actions);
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
