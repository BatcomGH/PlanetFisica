import { MarsEdlScene } from "../renderer/scene";

let edlScene: MarsEdlScene | null = null;
let isInitializing = false;
let desiredActive = false;

//Inicializa la escena EDL conectada en Zero-Copy al motor aerodinámico Rust/WASM
export function initMarsSimulation(container: HTMLElement): void {
  if (edlScene !== null || isInitializing) {
    return;
  }
  isInitializing = true;

  void MarsEdlScene.create(container)
    .then((created) => {
      edlScene = created;
      isInitializing = false;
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
