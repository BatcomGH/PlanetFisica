import {
  EDL_PHASE_ENTRY,
  EDL_PHASE_HEATSHIELD_SEP,
  EDL_PHASE_PARACHUTE,
  EDL_PHASE_SKYCRANE,
  EDL_PHASE_TOUCHDOWN,
  TEL_ALTITUDE_AGL_M,
  TEL_ALTITUDE_MOLA_M,
  TEL_BRIDLE_TENSION_N,
  TEL_DYNAMIC_PRESSURE_PA,
  TEL_EDL_PHASE,
  TEL_G_LOAD,
  TEL_GRAVITY_M_S2,
  TEL_HORIZ_SPEED_M_S,
  TEL_MACH,
  TEL_MAX_WALL_TEMP_K,
  TEL_PARACHUTE_TENSION_N,
  TEL_PSI_DUST_INTENSITY,
  TEL_PSI_RADIAL_OUTFLOW_M_S,
  TEL_REL_SPEED_M_S,
  TEL_RF_BLACKOUT,
  TEL_SHOCK_STANDOFF_M,
  TEL_STAG_HEAT_FLUX_W_M2,
  TEL_TILT_DEG,
  TEL_TOTAL_THRUST_N,
  TEL_VERT_SPEED_M_S,
} from "../wasm_bridge";

export interface TelemetryControlsCallbacks {
  readonly onResetEntry: () => void;
  readonly onResetSkycrane: () => void;
  readonly onDeployParachute: () => void;
  readonly onEjectHeatshield: () => void;
  readonly onTimeScaleChange: (scale: number) => void;
}

const PHASE_LABELS: ReadonlyArray<string> = [
  "REINGRESO",
  "PARACAÍDAS DGB",
  "SEP. ESCUDO",
  "SKYCRANE MR-80B",
  "ATERRIZAJE",
];

function formatDistance(meters: number, signed: boolean): string {
  const abs = Math.abs(meters);
  const sign = meters < 0 ? "-" : signed ? "+" : "";
  if (abs >= 1000) {
    return `${sign}${(abs * 0.001).toFixed(2)} km`;
  }
  return `${sign}${abs.toFixed(1)} m`;
}

function formatForce(newtons: number): string {
  if (newtons >= 1000) {
    return `${(newtons * 0.001).toFixed(1)} kN`;
  }
  return `${newtons.toFixed(0)} N`;
}

//HUD de telemetría en vivo y panel de control EDL construidos en DOM Vanilla puro (preasignados)
export class EdlTelemetryHud {
  private readonly hudEl: HTMLElement;
  private readonly controlsEl: HTMLElement;

  private readonly phaseEl: HTMLSpanElement;
  private readonly altAglEl: HTMLSpanElement;
  private readonly altMolaEl: HTMLSpanElement;
  private readonly velRelEl: HTMLSpanElement;
  private readonly velHorizEl: HTMLSpanElement;
  private readonly velVertEl: HTMLSpanElement;
  private readonly machEl: HTMLSpanElement;
  private readonly gLoadEl: HTMLSpanElement;
  private readonly qDynEl: HTMLSpanElement;
  private readonly wallTempEl: HTMLSpanElement;
  private readonly heatFluxEl: HTMLSpanElement;
  private readonly standoffEl: HTMLSpanElement;
  private readonly blackoutEl: HTMLSpanElement;
  private readonly tensionEl: HTMLSpanElement;
  private readonly thrustEl: HTMLSpanElement;
  private readonly psiDustEl: HTMLSpanElement;
  private readonly tiltEl: HTMLSpanElement;
  private readonly gravityEl: HTMLSpanElement;
  private readonly fpsEl: HTMLSpanElement;

  private readonly speedButtons: HTMLButtonElement[] = [];
  private readonly parachuteBtn: HTMLButtonElement;
  private readonly heatshieldBtn: HTMLButtonElement;

  constructor(parent: HTMLElement, callbacks: TelemetryControlsCallbacks) {
    this.hudEl = document.createElement("aside");
    this.hudEl.className = "mars-hud";
    this.hudEl.setAttribute("aria-label", "Telemetría EDL en vivo");

    const fragment = document.createDocumentFragment();
    const makeRow = (labelText: string): HTMLSpanElement => {
      const label = document.createElement("span");
      label.className = "mars-hud-label";
      label.textContent = labelText;

      const value = document.createElement("span");
      value.className = "mars-hud-value";
      value.textContent = "--";

      fragment.append(label, value);
      return value;
    };

    this.phaseEl = makeRow("FASE EDL");
    this.altAglEl = makeRow("ALT REL");
    this.altMolaEl = makeRow("ALT MOLA");
    this.velRelEl = makeRow("VEL REL");
    this.velHorizEl = makeRow("VEL HORIZ");
    this.velVertEl = makeRow("VEL VERT");
    this.machEl = makeRow("MACH");
    this.gLoadEl = makeRow("CARGA G");
    this.qDynEl = makeRow("PRESIÓN DIN");
    this.wallTempEl = makeRow("TEMP PICA");
    this.heatFluxEl = makeRow("FLUJO TÉRM");
    this.standoffEl = makeRow("CHOQUE δ");
    this.blackoutEl = makeRow("ENLACE RF");
    this.tensionEl = makeRow("TENSIÓN");
    this.thrustEl = makeRow("EMPUJE");
    this.psiDustEl = makeRow("POLVO PSI");
    this.tiltEl = makeRow("INCLINACIÓN");
    this.gravityEl = makeRow("GRAVEDAD");
    this.fpsEl = makeRow("FPS");

    this.hudEl.append(fragment);

    //Panel inferior izquierdo para controlar fases EDL y escala temporal
    this.controlsEl = document.createElement("div");
    this.controlsEl.className = "edl-controls";
    this.controlsEl.setAttribute("aria-label", "Controles de simulación EDL");

    const makeBtn = (label: string, onClick: () => void): HTMLButtonElement => {
      const btn = document.createElement("button");
      btn.type = "button";
      btn.className = "edl-ctrl-btn";
      btn.textContent = label;
      btn.addEventListener("click", onClick);
      return btn;
    };

    const entryBtn = makeBtn("Reingreso 128 km", callbacks.onResetEntry);
    const skycraneBtn = makeBtn("Skycrane 18 m", callbacks.onResetSkycrane);
    this.parachuteBtn = makeBtn("Paracaídas", callbacks.onDeployParachute);
    this.heatshieldBtn = makeBtn("Escudo", callbacks.onEjectHeatshield);

    const speeds: ReadonlyArray<number> = [1, 4, 10];
    const ctrlFrag = document.createDocumentFragment();
    ctrlFrag.append(entryBtn, skycraneBtn, this.parachuteBtn, this.heatshieldBtn);

    for (let i = 0; i < speeds.length; i = (i + 1) | 0) {
      const s = speeds[i] ?? 1;
      const btn = makeBtn(`${s}x`, () => {
        this.highlightSpeed(s);
        callbacks.onTimeScaleChange(s);
      });
      btn.dataset.speed = String(s);
      if (s === 1) {
        btn.classList.add("is-active");
      }
      this.speedButtons.push(btn);
      ctrlFrag.append(btn);
    }

    this.controlsEl.append(ctrlFrag);
    parent.append(this.hudEl, this.controlsEl);
  }

  public highlightSpeed(scale: number): void {
    for (let i = 0; i < this.speedButtons.length; i = (i + 1) | 0) {
      const btn = this.speedButtons[i];
      if (btn !== undefined) {
        btn.classList.toggle("is-active", Number(btn.dataset.speed) === scale);
      }
    }
  }

  //Actualiza los valores directamente desde la vista Float32Array compartida con WASM
  public update(telemetry: Float32Array, fps: number): void {
    const phaseIdx = (telemetry[TEL_EDL_PHASE] ?? 0) | 0;
    this.phaseEl.textContent = PHASE_LABELS[phaseIdx] ?? "EDL";

    const altAgl = telemetry[TEL_ALTITUDE_AGL_M] ?? 0;
    const altMola = telemetry[TEL_ALTITUDE_MOLA_M] ?? 0;
    const velRel = telemetry[TEL_REL_SPEED_M_S] ?? 0;
    const velHoriz = telemetry[TEL_HORIZ_SPEED_M_S] ?? 0;
    const velVert = telemetry[TEL_VERT_SPEED_M_S] ?? 0;
    const mach = telemetry[TEL_MACH] ?? 0;
    const gLoad = telemetry[TEL_G_LOAD] ?? 0;
    const qDyn = telemetry[TEL_DYNAMIC_PRESSURE_PA] ?? 0;
    const wallTemp = telemetry[TEL_MAX_WALL_TEMP_K] ?? 0;
    const heatFlux = telemetry[TEL_STAG_HEAT_FLUX_W_M2] ?? 0;
    const standoff = telemetry[TEL_SHOCK_STANDOFF_M] ?? 0;
    const blackout = (telemetry[TEL_RF_BLACKOUT] ?? 0) > 0.5;
    const chuteTension = telemetry[TEL_PARACHUTE_TENSION_N] ?? 0;
    const bridleTension = telemetry[TEL_BRIDLE_TENSION_N] ?? 0;
    const thrust = telemetry[TEL_TOTAL_THRUST_N] ?? 0;
    const psiOutflow = telemetry[TEL_PSI_RADIAL_OUTFLOW_M_S] ?? 0;
    const psiSaltation = Math.max(0, Math.min(1, (psiOutflow - 20) / 45));
    const psiDust = Math.max(telemetry[TEL_PSI_DUST_INTENSITY] ?? 0, psiSaltation);
    const tilt = telemetry[TEL_TILT_DEG] ?? 0;
    const gravity = telemetry[TEL_GRAVITY_M_S2] ?? 0;

    this.altAglEl.textContent = formatDistance(altAgl, false);
    this.altMolaEl.textContent = formatDistance(altMola, true);
    this.velRelEl.textContent = `${velRel.toFixed(1)} m/s`;
    this.velHorizEl.textContent = `${velHoriz.toFixed(1)} m/s`;
    this.velVertEl.textContent = `${velVert >= 0 ? "+" : ""}${velVert.toFixed(1)} m/s`;
    this.machEl.textContent = mach.toFixed(2);
    this.gLoadEl.textContent = `${gLoad.toFixed(2)} g`;
    this.qDynEl.textContent = qDyn >= 1000 ? `${(qDyn * 0.001).toFixed(2)} kPa` : `${qDyn.toFixed(0)} Pa`;
    this.wallTempEl.textContent = `${wallTemp.toFixed(0)} K`;
    this.heatFluxEl.textContent = `${(heatFlux * 1e-4).toFixed(1)} W/cm²`;
    this.standoffEl.textContent = `${(standoff * 100).toFixed(1)} cm`;
    this.blackoutEl.textContent = blackout ? "BLACKOUT" : "NOMINAL";
    this.blackoutEl.classList.toggle("is-alert", blackout);

    const activeTension =
      phaseIdx === EDL_PHASE_SKYCRANE || phaseIdx === EDL_PHASE_TOUCHDOWN
        ? bridleTension
        : chuteTension;
    this.tensionEl.textContent = formatForce(activeTension);
    this.thrustEl.textContent = formatForce(thrust);
    this.psiDustEl.textContent = `${(psiDust * 100).toFixed(0)} %`;
    this.tiltEl.textContent = `${tilt.toFixed(1)}°`;
    this.gravityEl.textContent = `${gravity.toFixed(3)} m/s²`;
    this.fpsEl.textContent = `${fps.toFixed(0)}`;

    this.parachuteBtn.disabled = phaseIdx !== EDL_PHASE_ENTRY;
    this.heatshieldBtn.disabled =
      phaseIdx !== EDL_PHASE_ENTRY && phaseIdx !== EDL_PHASE_PARACHUTE;
  }

  public dispose(): void {
    this.hudEl.remove();
    this.controlsEl.remove();
  }
}

export {
  EDL_PHASE_ENTRY,
  EDL_PHASE_HEATSHIELD_SEP,
  EDL_PHASE_PARACHUTE,
  EDL_PHASE_SKYCRANE,
  EDL_PHASE_TOUCHDOWN,
};
