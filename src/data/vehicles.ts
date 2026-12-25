//Catálogo de vehículos en estructura SoA para acceso contiguo
export const VEHICLE_COUNT = 1;

export const VEHICLE_NAMES: readonly string[] = ["Rover Perseverance"];
export const VEHICLE_AGENCIES: readonly string[] = ["NASA"];
export const VEHICLE_LANDING_YEARS = new Uint16Array([2021]);
export const VEHICLE_THUMBNAILS: readonly string[] = ["./thumbnails/perseverance.webp"];

export interface ModuleSpecSheet {
  readonly title: string;
  readonly rows: ReadonlyArray<readonly [string, string]>;
}

//Fichas técnicas por fase del estudio (indexadas por PHASE_* en studioPhysics.ts)
export const PERSEVERANCE_STUDIO_SPECS: readonly ModuleSpecSheet[] = [
  {
    title: "MARS 2020 · CRUCERO",
    rows: [
      ["MASA TOTAL", "4,123 kg"],
      ["ETAPA CRUCERO", "539 kg"],
      ["LASTRE CRUCERO", "2 × 75 kg (W)"],
      ["DIÁMETRO", "4.5 m"],
      ["ALT. AEROSHELL", "~2.9 m"],
      ["SEMIÁNGULO", "70°"],
      ["GRAVEDAD", "9.81 m/s²"],
    ],
  },
  {
    title: "ESCUDO TÉRMICO (PICA)",
    rows: [
      ["MASA", "440 kg"],
      ["DIÁMETRO", "4.5 m"],
      ["RADIO NARIZ", "1.125 m"],
      ["SEMIÁNGULO", "70°"],
      ["EYECTORES", "9 perimetrales"],
      ["IMPULSO AXIAL", "660–880 N·s"],
      ["VEL. SEPARACIÓN", "1.5–2.0 m/s"],
    ],
  },
  {
    title: "CARCASA TRASERA (BACKSHELL)",
    rows: [
      ["MASA", "349 kg"],
      ["LASTRE ENTRADA", "6 × 25 kg (W)"],
      ["SISTEMA RCS", "8 × MR-107U"],
      ["EMPUJE RCS", "~300 N c/u"],
      ["PARACAÍDAS DGB", "Ø 21.5 m (85 kg)"],
      ["CARGA LÍMITE", "222 kN"],
      ["MORTERO", "46.7 m/s"],
    ],
  },
  {
    title: "SKYCRANE (DESCENSO)",
    rows: [
      ["DIMENSIONES", "3.1 × 2.7 × 1.7 m"],
      ["MASA SECA", "1,070 kg"],
      ["PROPELENTE", "400 kg (N₂H₄)"],
      ["MOTORES MLE", "8 × MR-80B"],
      ["EMPUJE MOTOR", "400–3,310 N"],
      ["ÁNGULO CANT", "20°–25°"],
      ["ISP PROMEDIO", "215 s"],
    ],
  },
  {
    title: "ROVER PERSEVERANCE",
    rows: [
      ["MASA TOTAL", "1,025 kg"],
      ["DIMENSIONES", "3.0 × 2.7 × 2.2 m"],
      ["DESPEJE SUELO", "0.60 m"],
      ["SUSPENSIÓN", "Rocker-Bogie"],
      ["RUEDAS", "6 × Ø 0.525 m"],
      ["ÁNGULO VUELCO", "45° máx."],
      ["MMRTG", "45 kg (Ø 0.64 m)"],
      ["BRAZO ROBÓTICO", "2.1 m (5 DOF)"],
    ],
  },
];
