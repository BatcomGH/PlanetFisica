import {
  EDL_PHASE_BACKSHELL_SEP_BAM,
  EDL_PHASE_ENTRY,
  EDL_PHASE_EXOATM_PREP,
  EDL_PHASE_HEATSHIELD_SEP,
  EDL_PHASE_PARACHUTE,
  EDL_PHASE_SKYCRANE,
  EDL_PHASE_SUFR,
  EDL_PHASE_TOUCHDOWN,
  GNC_CMD_BANK_DEG,
  GNC_RANGE_TO_TARGET_M,
  GNC_TDS_LOCKED,
  GNC_TRN_LOCKED,
  TEL_ALTITUDE_AGL_M,
  TEL_ALTITUDE_MOLA_M,
  TEL_BRIDLE_TENSION_N,
  TEL_DYNAMIC_PRESSURE_PA,
  TEL_EDL_PHASE,
  TEL_FUEL_REMAINING_KG,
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

const SKYCRANE_INITIAL_FUEL_KG = 400.0;
const INV_SKYCRANE_INITIAL_FUEL_KG = 1 / SKYCRANE_INITIAL_FUEL_KG;
const SVG_NS = "http://www.w3.org/2000/svg";
const GAUGE_CX = 72;
const GAUGE_CY = 72;
const GAUGE_ARC_R = 56;
const GAUGE_START_DEG = 150;
const GAUGE_SWEEP_DEG = 240;
const GAUGE_ARC_LEN = (2 * Math.PI * GAUGE_ARC_R * GAUGE_SWEEP_DEG) / 360;

const PHASE_LABELS: ReadonlyArray<string> = [
  "PREP EXOATM",
  "GUIADO ENTRADA",
  "SUFR (6 EBMs)",
  "PARACAÍDAS DGB",
  "SEP. ESCUDO",
  "RADAR / TRN",
  "SEP. BACKSHELL",
  "APROX. PROPULS.",
  "VEL. CONSTANTE",
  "SKYCRANE MR-80B",
  "TOUCHDOWN",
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

function describeGaugeArc(radius: number, startDeg: number, endDeg: number): string {
  const sRad = (startDeg * Math.PI) / 180;
  const eRad = (endDeg * Math.PI) / 180;
  const x0 = GAUGE_CX + radius * Math.cos(sRad);
  const y0 = GAUGE_CY + radius * Math.sin(sRad);
  const x1 = GAUGE_CX + radius * Math.cos(eRad);
  const y1 = GAUGE_CY + radius * Math.sin(eRad);
  const largeArc = endDeg - startDeg > 180 ? 1 : 0;
  return `M ${x0.toFixed(2)} ${y0.toFixed(2)} A ${radius} ${radius} 0 ${largeArc} 1 ${x1.toFixed(2)} ${y1.toFixed(2)}`;
}

//HUD de telemetría en vivo, indicador circular de combustible y panel de control EDL (DOM Vanilla)
export class EdlTelemetryHud {
  private readonly hudEl: HTMLElement;
  private readonly fuelCardEl: HTMLElement;
  private readonly fuelArcEl: SVGPathElement;
  private readonly fuelNeedleEl: SVGGElement;
  private readonly fuelPctEl: HTMLSpanElement;
  private readonly controlsEl: HTMLElement;
  private lastFuelRatio = -1;

  private readonly phaseEl: HTMLSpanElement;
  private readonly rangeEl: HTMLSpanElement;
  private readonly bankCmdEl: HTMLSpanElement;
  private readonly navLockEl: HTMLSpanElement;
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
  private readonly fuelEl: HTMLSpanElement;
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
    this.rangeEl = makeRow("DIST JEZERO");
    this.bankCmdEl = makeRow("ALABEO CMD");
    this.navLockEl = makeRow("TDS / TRN");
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
    this.fuelEl = makeRow("N2H4 REST");
    this.psiDustEl = makeRow("POLVO PSI");
    this.tiltEl = makeRow("INCLINACIÓN");
    this.gravityEl = makeRow("GRAVEDAD");
    this.fpsEl = makeRow("FPS");

    this.hudEl.append(fragment);

    //Tarjeta circular inferior derecha con indicador analógico tipo acelerómetro y % de combustible
    this.fuelCardEl = document.createElement("aside");
    this.fuelCardEl.className = "mars-fuel-gauge";
    this.fuelCardEl.setAttribute("aria-label", "Nivel de combustible");

    const svg = document.createElementNS(SVG_NS, "svg");
    svg.setAttribute("class", "mars-fuel-svg");
    svg.setAttribute("viewBox", "0 0 144 144");
    svg.setAttribute("aria-hidden", "true");

    const trackPath = document.createElementNS(SVG_NS, "path");
    trackPath.setAttribute("class", "mars-fuel-track");
    trackPath.setAttribute(
      "d",
      describeGaugeArc(GAUGE_ARC_R, GAUGE_START_DEG, GAUGE_START_DEG + GAUGE_SWEEP_DEG),
    );
    svg.append(trackPath);

    const lowZonePath = document.createElementNS(SVG_NS, "path");
    lowZonePath.setAttribute("class", "mars-fuel-lowzone");
    lowZonePath.setAttribute(
      "d",
      describeGaugeArc(GAUGE_ARC_R, GAUGE_START_DEG, GAUGE_START_DEG + GAUGE_SWEEP_DEG * 0.2),
    );
    svg.append(lowZonePath);

    this.fuelArcEl = document.createElementNS(SVG_NS, "path");
    this.fuelArcEl.setAttribute("class", "mars-fuel-arc");
    this.fuelArcEl.setAttribute(
      "d",
      describeGaugeArc(GAUGE_ARC_R, GAUGE_START_DEG, GAUGE_START_DEG + GAUGE_SWEEP_DEG),
    );
    this.fuelArcEl.style.strokeDasharray = GAUGE_ARC_LEN.toFixed(2);
    this.fuelArcEl.style.strokeDashoffset = "0";
    svg.append(this.fuelArcEl);

    //Marcas radiales mayores (cada 25%) y menores (cada 5%) a lo largo del arco de 240°
    for (let i = 0; i <= 20; i = (i + 1) | 0) {
      const frac = i * 0.05;
      const deg = GAUGE_START_DEG + frac * GAUGE_SWEEP_DEG;
      const rad = (deg * Math.PI) / 180;
      const cos = Math.cos(rad);
      const sin = Math.sin(rad);
      const isMajor = i % 5 === 0;
      const rOuter = 49.0;
      const rInner = isMajor ? 41.5 : 45.0;

      const tick = document.createElementNS(SVG_NS, "line");
      tick.setAttribute("x1", (GAUGE_CX + rInner * cos).toFixed(2));
      tick.setAttribute("y1", (GAUGE_CY + rInner * sin).toFixed(2));
      tick.setAttribute("x2", (GAUGE_CX + rOuter * cos).toFixed(2));
      tick.setAttribute("y2", (GAUGE_CY + rOuter * sin).toFixed(2));
      tick.setAttribute(
        "class",
        i <= 4
          ? isMajor
            ? "mars-fuel-tick is-major is-low"
            : "mars-fuel-tick is-low"
          : isMajor
            ? "mars-fuel-tick is-major"
            : "mars-fuel-tick",
      );
      svg.append(tick);
    }

    const makeDialText = (x: number, y: number, text: string, cls: string): SVGTextElement => {
      const el = document.createElementNS(SVG_NS, "text");
      el.setAttribute("x", x.toFixed(1));
      el.setAttribute("y", y.toFixed(1));
      el.setAttribute("class", cls);
      el.setAttribute("text-anchor", "middle");
      el.textContent = text;
      return el;
    };

    svg.append(
      makeDialText(72, 51, "N2H4", "mars-fuel-tag"),
      makeDialText(42.5, 92, "E", "mars-fuel-bound is-low"),
      makeDialText(101.5, 92, "F", "mars-fuel-bound"),
    );

    this.fuelNeedleEl = document.createElementNS(SVG_NS, "g");
    this.fuelNeedleEl.setAttribute("class", "mars-fuel-needle-group");
    this.fuelNeedleEl.setAttribute("transform", `rotate(120 ${GAUGE_CX} ${GAUGE_CY})`);

    const needlePoly = document.createElementNS(SVG_NS, "polygon");
    needlePoly.setAttribute("class", "mars-fuel-needle");
    needlePoly.setAttribute("points", "72,22 74.4,76 69.6,76");
    this.fuelNeedleEl.append(needlePoly);
    svg.append(this.fuelNeedleEl);

    const hubOuter = document.createElementNS(SVG_NS, "circle");
    hubOuter.setAttribute("class", "mars-fuel-hub");
    hubOuter.setAttribute("cx", String(GAUGE_CX));
    hubOuter.setAttribute("cy", String(GAUGE_CY));
    hubOuter.setAttribute("r", "5.5");

    const hubInner = document.createElementNS(SVG_NS, "circle");
    hubInner.setAttribute("class", "mars-fuel-hub-dot");
    hubInner.setAttribute("cx", String(GAUGE_CX));
    hubInner.setAttribute("cy", String(GAUGE_CY));
    hubInner.setAttribute("r", "2.3");
    svg.append(hubOuter, hubInner);

    this.fuelPctEl = document.createElement("span");
    this.fuelPctEl.className = "mars-fuel-pct";
    this.fuelPctEl.textContent = "100.000%";

    this.fuelCardEl.append(svg, this.fuelPctEl);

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

    const entryBtn = makeBtn("Misión EI 630 km", callbacks.onResetEntry);
    const skycraneBtn = makeBtn("Skycrane 18 m", callbacks.onResetSkycrane);
    this.parachuteBtn = makeBtn("Paracaídas", callbacks.onDeployParachute);
    this.heatshieldBtn = makeBtn("Escudo", callbacks.onEjectHeatshield);

    const speeds: ReadonlyArray<number> = [1, 4, 10, 25];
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
    parent.append(this.hudEl, this.fuelCardEl, this.controlsEl);
  }

  public highlightSpeed(scale: number): void {
    for (let i = 0; i < this.speedButtons.length; i = (i + 1) | 0) {
      const btn = this.speedButtons[i];
      if (btn !== undefined) {
        btn.classList.toggle("is-active", Number(btn.dataset.speed) === scale);
      }
    }
  }

  //Actualiza los valores directamente desde las vistas Float32Array compartidas con WASM
  public update(telemetry: Float32Array, gncState: Float32Array, fps: number): void {
    const phaseIdx = (telemetry[TEL_EDL_PHASE] ?? 0) | 0;
    this.phaseEl.textContent = PHASE_LABELS[phaseIdx] ?? "EDL";

    const rangeToTarget = gncState[GNC_RANGE_TO_TARGET_M] ?? 0;
    const cmdBankDeg = gncState[GNC_CMD_BANK_DEG] ?? 0;
    const tdsLocked = (gncState[GNC_TDS_LOCKED] ?? 0) > 0.5;
    const trnLocked = (gncState[GNC_TRN_LOCKED] ?? 0) > 0.5;
    this.rangeEl.textContent = formatDistance(rangeToTarget, false);
    this.bankCmdEl.textContent =
      phaseIdx <= EDL_PHASE_SUFR ? `${cmdBankDeg >= 0 ? "+" : ""}${cmdBankDeg.toFixed(1)}°` : "--";
    this.navLockEl.textContent =
      tdsLocked && trnLocked
        ? "TDS+TRN"
        : tdsLocked
          ? "TDS LOCK"
          : trnLocked
            ? "TRN LOCK"
            : "IMU SOLO";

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
    const fuelKg = telemetry[TEL_FUEL_REMAINING_KG] ?? 0;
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
      phaseIdx >= EDL_PHASE_SKYCRANE
        ? bridleTension
        : chuteTension;
    this.tensionEl.textContent = formatForce(activeTension);
    this.thrustEl.textContent = formatForce(thrust);
    const effectiveFuelKg =
      phaseIdx >= EDL_PHASE_BACKSHELL_SEP_BAM
        ? Math.max(0, Math.min(SKYCRANE_INITIAL_FUEL_KG, fuelKg))
        : SKYCRANE_INITIAL_FUEL_KG;
    this.fuelEl.textContent = `${effectiveFuelKg.toFixed(1)} kg`;
    this.updateFuelGauge(effectiveFuelKg * INV_SKYCRANE_INITIAL_FUEL_KG);
    this.psiDustEl.textContent = `${(psiDust * 100).toFixed(0)} %`;
    this.tiltEl.textContent = `${tilt.toFixed(1)}°`;
    this.gravityEl.textContent = `${gravity.toFixed(3)} m/s²`;
    this.fpsEl.textContent = `${fps.toFixed(0)}`;

    this.parachuteBtn.disabled =
      phaseIdx !== EDL_PHASE_EXOATM_PREP &&
      phaseIdx !== EDL_PHASE_ENTRY &&
      phaseIdx !== EDL_PHASE_SUFR;
    this.heatshieldBtn.disabled = phaseIdx >= EDL_PHASE_HEATSHIELD_SEP;
  }

  //Actualiza aguja, arco y lectura porcentual (3 decimales) evitando escrituras DOM redundantes
  private updateFuelGauge(ratio: number): void {
    const clamped = ratio < 0 ? 0 : ratio > 1 ? 1 : ratio;
    if (Math.abs(clamped - this.lastFuelRatio) < 1e-7) {
      return;
    }
    this.lastFuelRatio = clamped;

    const angleDeg = -120 + clamped * GAUGE_SWEEP_DEG;
    const dashOffset = GAUGE_ARC_LEN * (1 - clamped);
    this.fuelArcEl.style.strokeDashoffset = dashOffset.toFixed(2);
    this.fuelNeedleEl.setAttribute("transform", `rotate(${angleDeg.toFixed(2)} ${GAUGE_CX} ${GAUGE_CY})`);
    this.fuelPctEl.textContent = `${(clamped * 100).toFixed(3)}%`;

    const isAlert = clamped < 0.15;
    const isCaution = !isAlert && clamped < 0.35;
    this.fuelCardEl.classList.toggle("is-alert", isAlert);
    this.fuelCardEl.classList.toggle("is-caution", isCaution);
  }

  public dispose(): void {
    this.hudEl.remove();
    this.fuelCardEl.remove();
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
