//Constantes físicas universales en SI (f64) y umbrales numéricos por defecto del núcleo físico.

//Constantes físicas universales (CODATA / ISO)
pub const STANDARD_GRAVITY_M_S2: f64 = 9.806_65;
pub const STEFAN_BOLTZMANN_W_M2_K4: f64 = 5.670_374_419e-8;

//Coeficientes de acomodación térmica superficial para flujo molecular libre
pub const AERO_SIGMA_NORMAL: f64 = 0.9;
pub const AERO_SIGMA_TANGENTIAL: f64 = 0.9;
pub const DEFAULT_INITIAL_WALL_TEMP_K: f64 = 220.0;

//Umbrales numéricos por defecto de origen flotante y actualización inercial por ablación
pub const ABLATION_INERTIA_UPDATE_THRESHOLD_KG: f64 = 0.5;
pub const DEFAULT_FLOATING_ORIGIN_THRESHOLD_M: f64 = 500.0;
