//Constantes físicas fundamentales de Marte y del vehículo Mars 2020 en unidades SI (f64).

use core::f64::consts::PI;

//Constantes planetarias de Marte (IAU / MOLA)
pub const MARS_MU: f64 = 4.282_837e13;
pub const MARS_MASS_KG: f64 = 6.4171e23;
pub const MARS_RADIUS_MEAN_M: f64 = 3_389_500.0;
pub const MARS_RADIUS_EQ_M: f64 = 3_396_200.0;
pub const MARS_RADIUS_POL_M: f64 = 3_376_200.0;
pub const MARS_OMEGA_RAD_S: f64 = 7.088_218e-5;
pub const MARS_G0_M_S2: f64 = 3.720_76;
pub const EARTH_G0_M_S2: f64 = 9.806_65;

//Constantes termodinámicas de la atmósfera de Marte (CO2 predominante)
pub const MARS_R_SPEC_J_KG_K: f64 = 191.84;
pub const MARS_GAMMA: f64 = 1.294;
pub const MARS_CP_J_KG_K: f64 = (MARS_GAMMA * MARS_R_SPEC_J_KG_K) / (MARS_GAMMA - 1.0);
pub const MARS_SUTTON_GRAVES_K: f64 = 1.9027e-4;
pub const STEFAN_BOLTZMANN_W_M2_K4: f64 = 5.670_374_419e-8;

//Sitio de aterrizaje Octavia E. Butler en el Cráter Jezero
pub const JEZERO_LANDING_LAT_DEG: f64 = 18.4447;
pub const JEZERO_LANDING_LON_DEG: f64 = 77.4508;
pub const JEZERO_LANDING_MOLA_ELEV_M: f64 = -2_569.0;
pub const JEZERO_LANDING_RADIUS_M: f64 = MARS_RADIUS_MEAN_M + JEZERO_LANDING_MOLA_ELEV_M;

//Parámetros geométricos y aerodinámicos del aeroshell Mars 2020 (ápice frontal en x = 0, eje hacia -X)
pub const MARS2020_DIAMETER_M: f64 = 4.5;
pub const MARS2020_RADIUS_M: f64 = MARS2020_DIAMETER_M * 0.5;
pub const MARS2020_REF_AREA_M2: f64 = PI * MARS2020_RADIUS_M * MARS2020_RADIUS_M;
pub const MARS2020_NOSE_RADIUS_M: f64 = 1.125;
pub const MARS2020_HALF_CONE_DEG: f64 = 70.0;
pub const MARS2020_TOTAL_LENGTH_M: f64 = 2.90;
pub const MARS2020_AFT_CAP_RADIUS_M: f64 = 0.45;
pub const MARS2020_ENTRY_MASS_KG: f64 = 3_350.0;

//Posición del centro de masa en marco geométrico del aeroshell (m desde el ápice de nariz)
pub const MARS2020_CG_AXIAL_M: f64 = -0.945;
pub const MARS2020_CG_RADIAL_TRIM_M: f64 = -0.1378;

//Coeficientes de acomodación térmica superficial para flujo molecular libre
pub const AERO_SIGMA_NORMAL: f64 = 0.9;
pub const AERO_SIGMA_TANGENTIAL: f64 = 0.9;
pub const DEFAULT_INITIAL_WALL_TEMP_K: f64 = 220.0;

//Propiedades termofísicas del escudo térmico PICA (Phenolic Impregnated Carbon Ablator) en unidades SI
pub const PICA_DENSITY_KG_M3: f64 = 270.0;
pub const PICA_EMISSIVITY: f64 = 0.85;
pub const PICA_THERMAL_CAP_J_M2_K: f64 = 1_300.0;
pub const PICA_PYROLYSIS_TEMP_K: f64 = 1_400.0;
pub const PICA_HEAT_OF_ABLATION_J_KG: f64 = 1.8e7;
pub const PICA_ABLATION_RATE_COEFF: f64 = 4.0e-8;
pub const ABLATION_INERTIA_UPDATE_THRESHOLD_KG: f64 = 0.5;

//Frecuencias de enlace de radiofrecuencia Mars 2020 para detección de blackout por plasma
pub const MARS2020_UHF_FREQ_HZ: f64 = 401.58e6;
pub const MARS2020_XBAND_FREQ_HZ: f64 = 8.4e9;

//Umbral por defecto de recentrado para origen flotante (m)
pub const DEFAULT_FLOATING_ORIGIN_THRESHOLD_M: f64 = 500.0;
