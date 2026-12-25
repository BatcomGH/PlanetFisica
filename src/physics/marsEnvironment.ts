//Constantes físicas exactas de Marte según marte.md y marte_sup_mars2020.md
export const MARS_MU = 4.282837e13;
export const MARS_MASS = 6.4171e23;
export const MARS_RADIUS_MEAN = 3389500;
export const MARS_RADIUS_EQ = 3396200;
export const MARS_RADIUS_POL = 3376200;
export const MARS_G0 = 3.72076;
export const MARS_OMEGA = 7.088218e-5;
export const MARS_J2 = 1.96045e-3;

//Sitio de aterrizaje Mars 2020 (Octavia E. Butler) en coordenadas planetocéntricas IAU/MOLA
export const JEZERO_LANDING_LAT_DEG = 18.4447;
export const JEZERO_LANDING_LON_DEG = 77.4508;
export const JEZERO_LANDING_MOLA_ELEV = -2569;
export const JEZERO_LANDING_RADIUS = MARS_RADIUS_MEAN + JEZERO_LANDING_MOLA_ELEV;

//Atmósfera y termodinámica marciana (CO2 95.32%, N2 2.7%, Ar 1.6%)
export const MARS_MOLAR_MASS = 0.04334;
export const MARS_R_SPEC = 191.84;
export const MARS_GAMMA = 1.294;
export const MARS_PRESSURE_DATUM = 699;
export const MARS_SCALE_HEIGHT = 11100;
export const MARS_MIN_TEMP_K = 130;

//Propiedades de contacto superficial en Rapier (marte.md §4)
export const MARS_REGOLITH_FRICTION = 0.62;
export const MARS_REGOLITH_RESTITUTION = 0.07;
export const MARS_SAND_FRICTION = 0.42;
export const MARS_SAND_RESTITUTION = 0.03;
export const MARS_BASALT_FRICTION = 0.78;
export const MARS_BASALT_RESTITUTION = 0.25;

//Perfil atmosférico real reconstruido sobre Jezero (marte_sup_mars2020.md §3, SoA ascendente en MOLA)
const JEZERO_MOLA_ALT = new Float32Array([
  -2500, -2000, -1500, -1000, -500, 0, 500, 1000, 1500, 2000,
]);
const JEZERO_TEMP_K = new Float32Array([
  235.3, 232.69, 230.09, 227.61, 225.43, 223.36, 221.42, 219.74, 218.52, 217.88,
]);
const JEZERO_PRESSURE_PA = new Float32Array([
  724.7, 695.1, 666.4, 638.5, 611.6, 585.6, 560.5, 536.2, 512.9, 490.5,
]);
const JEZERO_DENSITY = new Float32Array([
  0.01614, 0.01566, 0.01518, 0.0147, 0.01422, 0.01374, 0.01327, 0.01279, 0.0123, 0.0118,
]);
const JEZERO_WIND_EAST = new Float32Array([
  -5.94, -6.01, -5.94, -5.65, -4.99, -4.16, -2.86, -0.66, 1.76, 4.25,
]);
const JEZERO_WIND_NORTH = new Float32Array([
  1.98, 1.85, 1.45, 1.02, 0.54, 0.04, -0.53, -1.26, -2.04, -2.95,
]);

export interface MarsAtmoSample {
  temperatureK: number;
  pressurePa: number;
  densityKgM3: number;
  speedOfSound: number;
  dynamicViscosity: number;
  windEastMs: number;
  windNorthMs: number;
}

//Calcula la magnitud de gravedad marciana g(h) = mu / (R_landing + h_agl)^2
export function computeMarsGravityAGL(altitudeAglMeters: number): number {
  const r = JEZERO_LANDING_RADIUS + (altitudeAglMeters > -500 ? altitudeAglMeters : -500);
  return MARS_MU / (r * r);
}

//Evalúa el perfil atmosférico real de Jezero (<= 2000 m MOLA) y la extensión analítica superior
export function sampleMarsAtmosphereAGL(altitudeAglMeters: number, out: MarsAtmoSample): void {
  const molaAlt = JEZERO_LANDING_MOLA_ELEV + altitudeAglMeters;
  let temp: number;
  let pressure: number;
  let density: number;
  let windE = 0;
  let windN = 0;

  if (molaAlt <= 2000) {
    const clamped = molaAlt < -2500 ? -2500 : molaAlt;
    const fIdx = (clamped + 2500) * 0.002;
    const i0 = Math.min(8, fIdx | 0);
    const i1 = (i0 + 1) | 0;
    const t = fIdx - i0;

    temp = (JEZERO_TEMP_K[i0] ?? 235.3) + ((JEZERO_TEMP_K[i1] ?? 235.3) - (JEZERO_TEMP_K[i0] ?? 235.3)) * t;
    pressure =
      (JEZERO_PRESSURE_PA[i0] ?? 724.7) +
      ((JEZERO_PRESSURE_PA[i1] ?? 724.7) - (JEZERO_PRESSURE_PA[i0] ?? 724.7)) * t;
    density =
      (JEZERO_DENSITY[i0] ?? 0.01614) +
      ((JEZERO_DENSITY[i1] ?? 0.01614) - (JEZERO_DENSITY[i0] ?? 0.01614)) * t;
    windE =
      (JEZERO_WIND_EAST[i0] ?? 0) + ((JEZERO_WIND_EAST[i1] ?? 0) - (JEZERO_WIND_EAST[i0] ?? 0)) * t;
    windN =
      (JEZERO_WIND_NORTH[i0] ?? 0) +
      ((JEZERO_WIND_NORTH[i1] ?? 0) - (JEZERO_WIND_NORTH[i0] ?? 0)) * t;
  } else {
    //Continuidad exacta desde los +2000 m MOLA (490.5 Pa, 217.88 K) hasta 125 km
    const dh = molaAlt - 2000;
    const lapse = molaAlt <= 7000 ? 0.000998 : 0.00222;
    temp = 217.88 - lapse * dh;
    if (temp < MARS_MIN_TEMP_K) {
      temp = MARS_MIN_TEMP_K;
    }
    pressure = 490.5 * Math.exp(-0.00009 * dh);
    density = pressure / (MARS_R_SPEC * temp);
    const decay = Math.exp(-dh * 0.00018);
    windE = 4.25 * decay;
    windN = -2.95 * decay;
  }

  const speedOfSound = Math.sqrt(MARS_GAMMA * MARS_R_SPEC * temp);
  const tempRatio = temp / 293.15;
  const viscosity = 1.48e-5 * tempRatio * Math.sqrt(tempRatio) * ((293.15 + 240) / (temp + 240));

  out.temperatureK = temp;
  out.pressurePa = pressure;
  out.densityKgM3 = density;
  out.speedOfSound = speedOfSound;
  out.dynamicViscosity = viscosity;
  out.windEastMs = windE;
  out.windNorthMs = windN;
}

export { JEZERO_MOLA_ALT };
