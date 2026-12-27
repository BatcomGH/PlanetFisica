import type { LoadedMissionAssets } from "../assets/mission_loader";
import { MarsEdlScene } from "../renderer/scene";

let edlScene: MarsEdlScene | null = null;
let isInitializing = false;
let desiredActive = false;
let pendingMission: LoadedMissionAssets | null = null;
let pendingUseNativeMars2020 = false;

function applyPendingMissionIfAny(scene: MarsEdlScene): void {
  if (pendingMission === null) {
    return;
  }
  const mission = pendingMission;
  const useNative = pendingUseNativeMars2020;
  pendingMission = null;
  pendingUseNativeMars2020 = false;

  if (useNative) {
    scene.resetEntryScenario();
    return;
  }
  void scene
    .loadCustomMission(mission.planetJson, mission.vehicleJson, mission.missionJson)
    .catch((err: unknown) => {
      console.error("Error cargando misión JSON en WASM:", err);
    });
}

//Programa el paquete de misión seleccionado al abrir o reactivar la escena EDL
export function setPendingMissionAssets(
  assets: LoadedMissionAssets | null,
  useNativeMars2020 = false,
): void {
  pendingMission = assets;
  pendingUseNativeMars2020 = useNativeMars2020;
  if (edlScene !== null && assets !== null) {
    applyPendingMissionIfAny(edlScene);
  }
}

//Inicializa la escena EDL conectada en Zero-Copy al motor aerodinámico Rust/WASM
export function initMarsSimulation(container: HTMLElement): void {
  if (edlScene !== null) {
    applyPendingMissionIfAny(edlScene);
    return;
  }
  if (isInitializing) {
    return;
  }
  isInitializing = true;

  void MarsEdlScene.create(container)
    .then((created) => {
      edlScene = created;
      isInitializing = false;
      applyPendingMissionIfAny(created);
      if (desiredActive) {
        edlScene.setActive(true);
      }
    })
    .catch((err: unknown) => {
      isInitializing = false;
      console.error("Error inicializando el motor EDL WASM:", err);
    });
}

export function setMarsSimulationActive(active: boolean): void {
  desiredActive = active;
  if (edlScene !== null) {
    edlScene.setActive(active);
  }
}

export function getActiveMarsEdlScene(): MarsEdlScene | null {
  return edlScene;
}
