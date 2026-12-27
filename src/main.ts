import "./styles.css";
import { initMenu } from "./ui/menu";
import { DEFAULT_MAX_STEPS_PER_FRAME, FIXED_PHYSICS_DT_S, FRAME_BUDGET_MS } from "./worker/sim_protocol";
import { detectSimulationCapabilities, type SimulationRuntimeCapabilities } from "./worker/sim_runtime";

export interface LandingSimRuntimeInfo {
  readonly capabilities: SimulationRuntimeCapabilities;
  readonly fixedDtSeconds: number;
  readonly maxStepsPerFrame: number;
  readonly frameBudgetMs: number;
}

const RUNTIME_CAPABILITIES = detectSimulationCapabilities();
const RUNTIME_INFO: LandingSimRuntimeInfo = {
  capabilities: RUNTIME_CAPABILITIES,
  fixedDtSeconds: FIXED_PHYSICS_DT_S,
  maxStepsPerFrame: DEFAULT_MAX_STEPS_PER_FRAME,
  frameBudgetMs: FRAME_BUDGET_MS,
};

//Expone diagnóstico de aislamiento COOP/COEP y parámetros de frame en el ámbito global sin costo en rAF
(globalThis as { __LANDINGSIM_RUNTIME__?: LandingSimRuntimeInfo }).__LANDINGSIM_RUNTIME__ =
  RUNTIME_INFO;

//Registra el Service Worker offline únicamente en builds de producción estáticos
if (import.meta.env.PROD && "serviceWorker" in navigator) {
  window.addEventListener("load", () => {
    void navigator.serviceWorker.register("./sw.js", { scope: "./" }).catch((err: unknown) => {
      console.warn("No se pudo registrar el Service Worker offline:", err);
    });
  });
}

const root = document.getElementById("app");
if (root !== null) {
  root.dataset.crossOriginIsolated = RUNTIME_CAPABILITIES.crossOriginIsolated ? "true" : "false";
  root.dataset.simExecutionMode = RUNTIME_CAPABILITIES.canUseWorkerSab
    ? "worker-sab"
    : "main-thread";
  initMenu(root);
}
