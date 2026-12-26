//Presets planetarios físicos en SI (f64) y topografía de referencia (Marte Jezero, Tierra US76, Luna y Titán).

use physics_core::atmosphere::wind::WindProfile;
use physics_core::math::frames::Vec3Local;
use physics_core::planet::{
    BekkerWongParams, PlanetConfig, PlanetRawParams, ATMO_LUT_LEN, TERRAIN_MATERIAL_COUNT,
};
use physics_core::terrain::{spherical_curvature_drop, ProceduralSurface, TerrainDem};

//Constantes planetarias de Marte (IAU / MOLA) y gravedad estándar de referencia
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

//Sitio de aterrizaje Octavia E. Butler en el Cráter Jezero
pub const JEZERO_LANDING_LAT_DEG: f64 = 18.4447;
pub const JEZERO_LANDING_LON_DEG: f64 = 77.4508;
pub const JEZERO_LANDING_MOLA_ELEV_M: f64 = -2_569.0;
pub const JEZERO_LANDING_RADIUS_M: f64 = MARS_RADIUS_MEAN_M + JEZERO_LANDING_MOLA_ELEV_M;

//Armónicos zonales J2 oficiales (IAU / WGS-84 / GRAIL / Cassini)
pub const MARS_J2: f64 = 1.960_45e-3;
pub const EARTH_J2: f64 = 1.082_626_68e-3;
pub const MOON_J2: f64 = 2.032_6e-4;
pub const TITAN_J2: f64 = 3.346e-5;

//Tabla post-vuelo NASA/AIAA sobre Cráter Jezero (-2,500 a +2,000 m MOLA, paso 500 m)
pub const JEZERO_TABLE_MIN_MOLA_M: f64 = -2_500.0;
pub const JEZERO_TABLE_MAX_MOLA_M: f64 = 2_000.0;
pub const JEZERO_TABLE_STEP_M: f64 = 500.0;
pub const JEZERO_TABLE_INV_STEP: f64 = 1.0 / JEZERO_TABLE_STEP_M;

pub const JEZERO_TEMP_K: [f64; 10] = [
    235.30, 232.69, 230.09, 227.61, 225.43, 223.36, 221.42, 219.74, 218.52, 217.88,
];
pub const JEZERO_PRESSURE_PA: [f64; 10] = [
    724.7, 695.1, 666.4, 638.5, 611.6, 585.6, 560.5, 536.2, 512.9, 490.5,
];
pub const JEZERO_DENSITY_KG_M3: [f64; 10] = [
    0.01614, 0.01566, 0.01518, 0.01470, 0.01422, 0.01374, 0.01327, 0.01279, 0.01230, 0.01180,
];

//Vientos post-vuelo reconstruidos sobre Cráter Jezero (-2,500 a +2,000 m MOLA)
pub const JEZERO_WIND_EAST_M_S: [f64; 10] = [
    -5.94, -6.01, -5.94, -5.65, -4.99, -4.16, -2.86, -0.66, 1.76, 4.25,
];
pub const JEZERO_WIND_NORTH_M_S: [f64; 10] = [
    1.98, 1.85, 1.45, 1.02, 0.54, 0.04, -0.53, -1.26, -2.04, -2.95,
];

//Constantes del modelo analítico superior de Marte ancladas con continuidad C0 en +2 km y +7 km MOLA
const MARS_UPPER_LAPSE_LOW_K_M: f64 = 0.000_998;
const MARS_UPPER_LAPSE_HIGH_K_M: f64 = 0.002_22;
const MARS_UPPER_PRESSURE_DECAY_1_M: f64 = 0.000_09;
const MARS_UPPER_KINK_MOLA_M: f64 = 7_000.0;
const MARS_UPPER_TEMP_AT_2KM_K: f64 = 217.88;
const MARS_UPPER_PRESSURE_AT_2KM_PA: f64 = 490.5;
const MARS_UPPER_DENSITY_AT_2KM_KG_M3: f64 = 0.01180;
const MARS_UPPER_TEMP_AT_7KM_K: f64 = MARS_UPPER_TEMP_AT_2KM_K
    - MARS_UPPER_LAPSE_LOW_K_M * (MARS_UPPER_KINK_MOLA_M - JEZERO_TABLE_MAX_MOLA_M);
const MARS_MIN_TEMP_K: f64 = 130.0;
const MARS_SUB_FLOOR_LAPSE_K_M: f64 = (232.69 - 235.30) / 500.0;
const MARS_SUB_FLOOR_PRESSURE_DECAY_1_M: f64 = 0.000_083_4;

//Parámetros topográficos exactos del corredor Mars 2020 en Jezero (sincronizados 1:1 con marsTerrain.ts)
const JEZERO_CENTER_X_M: f64 = 7_250.0;
const JEZERO_CENTER_Z_M: f64 = 3_827.0;
const JEZERO_RADIUS_M: f64 = 22_500.0;

//Cráteres secundarios de referencia: [cx, cz, radio, profundidad, borde]
const LOCAL_CRATERS: [[f64; 5]; 9] = [
    [-3_150.0, -1_850.0, 450.0, 48.0, 12.0],
    [1_450.0, 1_200.0, 180.0, 19.0, 4.5],
    [-1_150.0, 920.0, 110.0, 11.0, 2.8],
    [410.0, -280.0, 32.0, 3.6, 0.9],
    [-210.0, -340.0, 24.0, 2.7, 0.7],
    [620.0, 390.0, 42.0, 4.4, 1.1],
    [-540.0, -190.0, 28.0, 3.1, 0.8],
    [86.0, -62.0, 14.0, 1.5, 0.35],
    [-74.0, 58.0, 12.0, 1.3, 0.3],
];

//Construye el perfil tabular de viento medio sobre Cráter Jezero
pub fn mars_jezero_wind_profile() -> WindProfile {
    WindProfile::from_table(
        JEZERO_TABLE_MIN_MOLA_M,
        JEZERO_TABLE_STEP_M,
        JEZERO_LANDING_MOLA_ELEV_M,
        &JEZERO_WIND_EAST_M_S,
        &JEZERO_WIND_NORTH_M_S,
        5_500.0,
        0.01,
    )
}

//Caída exacta por curvatura esférica de Marte (R = 3,386,931 m) en el marco tangente LOCAL
#[inline]
pub fn mars_curvature_drop(x: f64, z: f64) -> f64 {
    spherical_curvature_drop(x, z, JEZERO_LANDING_RADIUS_M)
}

//Elevación topográfica bruta del corredor Mars 2020 (idéntica a sampleJezeroElevation en marsTerrain.ts)
#[inline]
pub fn sample_jezero_elevation_raw(x: f64, z: f64) -> f64 {
    let jx = x - JEZERO_CENTER_X_M;
    let jz = z - JEZERO_CENTER_Z_M;
    let j_dist = jx.hypot(jz);
    let j_angle = jz.atan2(jx);

    let mut h = 0.0;

    //1. Pared y borde elevado del Cráter Jezero (45 km de diámetro)
    if j_dist > 16_500.0 {
        let rim_t = ((j_dist - 16_500.0) / 5_600.0).min(1.0);
        let rim_climb = rim_t * rim_t * (3.0 - 2.0 * rim_t);
        let west_w = 0.68 + 0.36 * (-j_angle.cos()).max(0.0);
        let crest_u = (j_dist - JEZERO_RADIUS_M) / 3_600.0;
        let rim_crest = (-crest_u * crest_u).exp() * 280.0 * west_w;
        let ridge_var =
            1.0 + 0.14 * (j_angle * 5.0 + 0.6).sin() + 0.09 * (j_angle * 11.0 - 0.9).cos();
        let outer_decay = if j_dist > JEZERO_RADIUS_M {
            (-(j_dist - JEZERO_RADIUS_M) / 26_000.0).exp()
        } else {
            1.0
        };
        h += (rim_climb * 780.0 * west_w * outer_decay + rim_crest) * ridge_var;
    }

    //Valle Neretva Vallis cortando el borde occidental del cráter hacia el delta
    if x < -4_200.0 && x > -34_000.0 {
        let canyon_z = -3_200.0 + (x + 5_000.0) * 0.16 + (x * 0.00055).sin() * 950.0;
        let dz_c = z - canyon_z;
        let half_w = 1_550.0;
        if dz_c.abs() < half_w * 2.2 {
            let c_prof = (-(dz_c * dz_c) / (half_w * half_w)).exp();
            let len_mask = ((-x - 4_200.0) / 3_500.0).clamp(0.0, 1.0)
                * ((34_000.0 + x) / 6_000.0).clamp(0.0, 1.0);
            h -= 520.0 * c_prof * len_mask;
        }
    }

    //2. Delta Fluvial Occidental (~2.3 km al NO de Octavia E. Butler, escarpe 45-60 m)
    let dx_apex = x + 5_400.0;
    let dz_apex = z + 3_300.0;
    let dist_apex = dx_apex.hypot(dz_apex);
    if dist_apex < 5_200.0 && dx_apex > -1_200.0 && dz_apex > -1_600.0 {
        let fan_angle = dz_apex.atan2(dx_apex) - 0.52;
        if fan_angle.abs() < 0.72 {
            let ang_mask = 1.0 - (fan_angle / 0.72).powi(2);
            let scarp_edge = 3_900.0 + (fan_angle * 7.0).sin() * 260.0;
            let radial_t = ((scarp_edge - dist_apex) / 340.0).clamp(0.0, 1.0);
            let scarp = radial_t * radial_t * (3.0 - 2.0 * radial_t);
            let strata_step = (radial_t * core::f64::consts::PI * 3.0).sin() * 2.2;
            let apex_slope = ((scarp_edge - dist_apex) * 0.0055).max(0.0);
            h += (48.0 + apex_slope + strata_step) * scarp * ang_mask * ang_mask;
        }
    }

    //3. Formación Máaz (piso suave < 5° en el entorno del aterrizaje) + micro-relieve
    let maaz_broad = (x * 0.0042 + 0.3).sin() * (z * 0.0038 - 0.4).cos() * 3.2
        + (x * 0.011 - z * 0.009 + 0.8).sin() * 1.1;
    let regolith_micro =
        (x * 0.065 + z * 0.032).sin() * 0.22 + (x * 0.16 - z * 0.13).cos() * 0.09;
    h += maaz_broad + regolith_micro;

    //4. Unidad Séítah (crestas fracturadas + megaripples de 1-2 m al suroeste)
    let sdx = x + 1_050.0;
    let sdz = z - 780.0;
    let sd2 = sdx * sdx + sdz * sdz;
    if sd2 < 1_100.0 * 1_100.0 {
        let u = 1.0 - sd2.sqrt() / 1_100.0;
        let mask = u * u * (3.0 - 2.0 * u);
        let ripples = (x * 0.36 + z * 0.22).sin() * 1.35;
        let bedrock = (x * 0.025 - z * 0.032).cos() * 4.2 + (x * 0.07 + z * 0.05).sin() * 1.6;
        h += (ripples + bedrock - 3.5) * mask;
    }

    //5. Fracturas Nili Fossae (oeste > 18 km) y bajada hacia Isidis Planitia (este)
    if x < -18_000.0 {
        let nf_mask = ((-x - 18_000.0) / 18_000.0).min(1.0);
        let graben = ((x * 0.45 + z * 0.89) * 0.00055).sin();
        let trench = if graben > 0.55 {
            -(graben - 0.55) * 950.0
        } else {
            0.0
        };
        h += (320.0 + trench) * nf_mask;
    } else if x > 26_000.0 {
        let isidis_mask = ((x - 26_000.0) / 28_000.0).min(1.0);
        h -= 420.0 * isidis_mask;
    }

    //6. Cráteres locales en la cuenca (incluyendo Belva junto al frente del delta)
    for c in &LOCAL_CRATERS {
        let dx = x - c[0];
        let dz = z - c[1];
        let rad = c[2];
        let d2 = dx * dx + dz * dz;
        let max_r = rad * 1.6;
        if d2 >= max_r * max_r {
            continue;
        }
        let rn = d2.sqrt() / rad;
        if rn < 1.0 {
            let bowl = 1.0 - rn * rn;
            h -= c[3] * bowl * bowl;
        }
        let d_rim = rn - 1.05;
        h += c[4] * (-d_rim * d_rim * 14.0).exp();
    }

    //Funde suavemente el relieve local entre 46 km y 64.5 km hasta empatar a -460 m con el globo 1:1
    let radial_dist = x.hypot(z);
    if radial_dist > 46_000.0 {
        let fade_t = ((radial_dist - 46_000.0) / 18_500.0).min(1.0);
        let smooth = fade_t * fade_t * (3.0 - 2.0 * fade_t);
        h = h * (1.0 - smooth) - 460.0 * smooth;
    }

    h
}

#[inline]
pub fn sample_jezero_material(x: f64, z: f64) -> u8 {
    let sdx = x + 1_050.0;
    let sdz = z - 780.0;
    if sdx * sdx + sdz * sdz < 1_100.0 * 1_100.0 {
        1
    } else {
        0
    }
}

//Radio radial planetocéntrico exacto de la superficie marciana en cualquier posición LOCAL del planeta
#[inline]
pub fn sample_global_mars_surface_radius(pos_local: Vec3Local) -> f64 {
    let radial_horiz = pos_local.x().hypot(pos_local.z());
    let zero_offset = sample_jezero_elevation_raw(0.0, 0.0);
    if radial_horiz < 64_500.0 && pos_local.y() > -JEZERO_LANDING_RADIUS_M * 0.5 {
        JEZERO_LANDING_RADIUS_M
            + (sample_jezero_elevation_raw(pos_local.x(), pos_local.z()) - zero_offset)
    } else {
        JEZERO_LANDING_RADIUS_M - 460.0 - zero_offset
    }
}

//Construye el terreno procedural recentrable de Jezero inyectado en physics_core::terrain::TerrainDem
pub fn jezero_terrain_dem() -> TerrainDem {
    TerrainDem::from_procedural(
        ProceduralSurface {
            sample_height_fn: sample_jezero_elevation_raw,
            sample_material_fn: sample_jezero_material,
            global_surface_radius_fn: Some(sample_global_mars_surface_radius),
            local_patch_radius_m: 64_500.0,
            recenter_enabled: true,
            zero_elev_offset_m: sample_jezero_elevation_raw(0.0, 0.0),
            curvature_drop_radius_m: Some(JEZERO_LANDING_RADIUS_M),
        },
        1_280.0,
        1_280.0,
        128,
    )
}

//Construye un parche estático de Jezero usando el constructor genérico TerrainDem::from_height_grid
pub fn jezero_height_grid_dem(rows: usize, cols: usize, extent_m: f64) -> TerrainDem {
    let safe_rows = rows.max(2);
    let safe_cols = cols.max(2);
    let zero_offset = sample_jezero_elevation_raw(0.0, 0.0);
    let half = extent_m * 0.5;
    let mut heights = vec![0.0_f64; safe_rows * safe_cols];
    let mut materials = vec![0_u8; safe_rows * safe_cols];

    for r in 0..safe_rows {
        let z = -half + (r as f64 / (safe_rows - 1) as f64) * extent_m;
        for c in 0..safe_cols {
            let x = -half + (c as f64 / (safe_cols - 1) as f64) * extent_m;
            let idx = r * safe_cols + c;
            heights[idx] = (sample_jezero_elevation_raw(x, z) - zero_offset)
                + mars_curvature_drop(x, z);
            materials[idx] = sample_jezero_material(x, z);
        }
    }
    TerrainDem::from_height_grid(
        &heights,
        safe_rows,
        safe_cols,
        [extent_m, 1.0, extent_m],
        &materials,
    )
}

//Evalúa el perfil atmosférico marciano de referencia para poblar la LUT de Mars Jezero
#[inline]
fn eval_mars_jezero_profile(altitude_mola_m: f64) -> (f64, f64, f64) {
    if altitude_mola_m < JEZERO_TABLE_MIN_MOLA_M {
        let dh = altitude_mola_m - JEZERO_TABLE_MIN_MOLA_M;
        let t = (JEZERO_TEMP_K[0] + MARS_SUB_FLOOR_LAPSE_K_M * dh).max(1.0);
        let p = JEZERO_PRESSURE_PA[0] * (-MARS_SUB_FLOOR_PRESSURE_DECAY_1_M * dh).exp();
        let rho = JEZERO_DENSITY_KG_M3[0] * (p / JEZERO_PRESSURE_PA[0]) * (JEZERO_TEMP_K[0] / t);
        (t, p, rho)
    } else if altitude_mola_m <= JEZERO_TABLE_MAX_MOLA_M {
        let f_idx = (altitude_mola_m - JEZERO_TABLE_MIN_MOLA_M) * JEZERO_TABLE_INV_STEP;
        let i0 = (f_idx as usize).min(JEZERO_TEMP_K.len() - 2);
        let i1 = i0 + 1;
        let frac = (f_idx - (i0 as f64)).clamp(0.0, 1.0);
        let t = JEZERO_TEMP_K[i0] + (JEZERO_TEMP_K[i1] - JEZERO_TEMP_K[i0]) * frac;
        let p = JEZERO_PRESSURE_PA[i0] + (JEZERO_PRESSURE_PA[i1] - JEZERO_PRESSURE_PA[i0]) * frac;
        let rho = JEZERO_DENSITY_KG_M3[i0]
            + (JEZERO_DENSITY_KG_M3[i1] - JEZERO_DENSITY_KG_M3[i0]) * frac;
        (t, p, rho)
    } else {
        let dh_2km = altitude_mola_m - JEZERO_TABLE_MAX_MOLA_M;
        let raw_t = if altitude_mola_m <= MARS_UPPER_KINK_MOLA_M {
            MARS_UPPER_TEMP_AT_2KM_K - MARS_UPPER_LAPSE_LOW_K_M * dh_2km
        } else {
            MARS_UPPER_TEMP_AT_7KM_K
                - MARS_UPPER_LAPSE_HIGH_K_M * (altitude_mola_m - MARS_UPPER_KINK_MOLA_M)
        };
        let t = raw_t.max(MARS_MIN_TEMP_K);
        let p = MARS_UPPER_PRESSURE_AT_2KM_PA * (-MARS_UPPER_PRESSURE_DECAY_1_M * dh_2km).exp();
        let ideal_rho_2km =
            MARS_UPPER_PRESSURE_AT_2KM_PA / (MARS_R_SPEC_J_KG_K * MARS_UPPER_TEMP_AT_2KM_K);
        let z_blend = 1.0
            + ((MARS_UPPER_DENSITY_AT_2KM_KG_M3 / ideal_rho_2km) - 1.0)
                * (-dh_2km * 0.0005).exp();
        let rho = (p / (MARS_R_SPEC_J_KG_K * t)) * z_blend;
        (t, p, rho)
    }
}

//Evalúa la atmósfera estándar US76 (0 a 86 km exacto en 7 capas + termosfera hidrostática superior)
fn eval_earth_us76_profile(h_geom_m: f64, r_mean: f64, r_spec: f64, g0: f64) -> (f64, f64, f64) {
    const LAYERS: [(f64, f64, f64); 8] = [
        (0.0, 288.15, -0.0065),
        (11_000.0, 216.65, 0.0),
        (20_000.0, 216.65, 0.0010),
        (32_000.0, 228.65, 0.0028),
        (47_000.0, 270.65, 0.0),
        (51_000.0, 270.65, -0.0028),
        (71_000.0, 214.65, -0.0020),
        (84_852.0, 186.946, 0.0),
    ];

    let h_geop = (r_mean * h_geom_m.max(0.0)) / (r_mean + h_geom_m.max(0.0));
    let mut p = 101_325.0_f64;
    let mut t = 288.15_f64;

    for idx in 0..LAYERS.len() {
        let (hb, tb, lapse) = LAYERS[idx];
        let h_top = if idx + 1 < LAYERS.len() {
            LAYERS[idx + 1].0
        } else {
            f64::INFINITY
        };
        if h_geop <= hb {
            t = tb;
            break;
        }
        let dh = h_geop.min(h_top) - hb;
        if lapse.abs() < 1e-12 {
            t = tb;
            p *= (-g0 * dh / (r_spec * tb)).exp();
        } else {
            t = (tb + lapse * dh).max(1.0);
            p *= (t / tb).powf(-g0 / (r_spec * lapse));
        }
        if h_geop <= h_top {
            break;
        }
    }

    let t_safe = t.max(1.0);
    let p_safe = p.max(0.0);
    let rho = (p_safe / (r_spec * t_safe)).max(0.0);
    (t_safe, p_safe, rho)
}

//Integra hidrostáticamente el perfil térmico de Titán (Huygens HASI: superficie 93.65 K, 146.7 kPa)
fn build_titan_huygens_atmo_luts(
    h_min: f64,
    dh: f64,
    mu: f64,
    r_mean: f64,
    r_spec: f64,
) -> ([f64; ATMO_LUT_LEN], [f64; ATMO_LUT_LEN], [f64; ATMO_LUT_LEN]) {
    const KNOTS: [(f64, f64); 6] = [
        (0.0, 93.65),
        (18_000.0, 78.0),
        (44_000.0, 70.4),
        (120_000.0, 155.0),
        (250_000.0, 186.0),
        (550_000.0, 152.0),
    ];

    let sample_t = |h: f64| -> f64 {
        if h <= KNOTS[0].0 {
            return KNOTS[0].1;
        }
        for w in KNOTS.windows(2) {
            if h <= w[1].0 {
                let frac = (h - w[0].0) / (w[1].0 - w[0].0);
                return w[0].1 + (w[1].1 - w[0].1) * frac;
            }
        }
        KNOTS[KNOTS.len() - 1].1
    };

    let mut lut_t = [93.65_f64; ATMO_LUT_LEN];
    let mut lut_p = [0.0_f64; ATMO_LUT_LEN];
    let mut lut_rho = [0.0_f64; ATMO_LUT_LEN];

    let mut p_cur = 146_700.0_f64;
    for i in 0..ATMO_LUT_LEN {
        let h = h_min + (i as f64) * dh;
        let t = sample_t(h).max(1.0);
        if i > 0 {
            let h_prev = h_min + ((i - 1) as f64) * dh;
            let h_mid = 0.5 * (h_prev + h);
            let t_mid = 0.5 * (lut_t[i - 1] + t);
            let r_mid = (r_mean + h_mid).max(1.0);
            let g_mid = mu / (r_mid * r_mid);
            p_cur *= (-g_mid * dh / (r_spec * t_mid)).exp();
        }
        lut_t[i] = t;
        lut_p[i] = p_cur.max(0.0);
        lut_rho[i] = (lut_p[i] / (r_spec * t)).max(0.0);
    }

    (lut_t, lut_p, lut_rho)
}

fn mars_terrain_materials() -> [BekkerWongParams; TERRAIN_MATERIAL_COUNT] {
    let regolith = BekkerWongParams {
        static_friction: 0.62,
        dynamic_friction: 0.52,
        restitution: 0.07,
        kc_n_mn1: 1.8e4,
        kphi_n_mn2: 1.4e6,
        sinkage_exponent_n: 0.95,
        cohesion_pa: 6_500.0,
        friction_angle_rad: 35.0_f64.to_radians(),
        shear_modulus_k_m: 0.015,
        is_deformable: true,
    };
    let loose_sand = BekkerWongParams {
        static_friction: 0.42,
        dynamic_friction: 0.34,
        restitution: 0.03,
        kc_n_mn1: 1.2e3,
        kphi_n_mn2: 1.65e5,
        sinkage_exponent_n: 1.10,
        cohesion_pa: 350.0,
        friction_angle_rad: 31.0_f64.to_radians(),
        shear_modulus_k_m: 0.032,
        is_deformable: true,
    };
    let basalt = BekkerWongParams::rigid_rock();

    let mut mats = [regolith; TERRAIN_MATERIAL_COUNT];
    mats[0] = regolith;
    mats[1] = loose_sand;
    mats[2] = basalt;
    mats
}

fn earth_terrain_materials() -> [BekkerWongParams; TERRAIN_MATERIAL_COUNT] {
    let dry_soil = BekkerWongParams {
        static_friction: 0.68,
        dynamic_friction: 0.58,
        restitution: 0.08,
        kc_n_mn1: 2.2e4,
        kphi_n_mn2: 1.8e6,
        sinkage_exponent_n: 0.85,
        cohesion_pa: 8_000.0,
        friction_angle_rad: 34.0_f64.to_radians(),
        shear_modulus_k_m: 0.018,
        is_deformable: true,
    };
    let beach_sand = BekkerWongParams {
        static_friction: 0.48,
        dynamic_friction: 0.38,
        restitution: 0.04,
        kc_n_mn1: 9.9e2,
        kphi_n_mn2: 1.53e6,
        sinkage_exponent_n: 1.10,
        cohesion_pa: 1_040.0,
        friction_angle_rad: 28.0_f64.to_radians(),
        shear_modulus_k_m: 0.025,
        is_deformable: true,
    };
    let bedrock = BekkerWongParams::rigid_rock();

    let mut mats = [dry_soil; TERRAIN_MATERIAL_COUNT];
    mats[0] = dry_soil;
    mats[1] = beach_sand;
    mats[2] = bedrock;
    mats
}

fn moon_terrain_materials() -> [BekkerWongParams; TERRAIN_MATERIAL_COUNT] {
    let lunar_regolith = BekkerWongParams {
        static_friction: 0.65,
        dynamic_friction: 0.55,
        restitution: 0.05,
        kc_n_mn1: 1.4e3,
        kphi_n_mn2: 8.2e5,
        sinkage_exponent_n: 1.0,
        cohesion_pa: 170.0,
        friction_angle_rad: 35.0_f64.to_radians(),
        shear_modulus_k_m: 0.018,
        is_deformable: true,
    };
    let lunar_fines = BekkerWongParams {
        static_friction: 0.45,
        dynamic_friction: 0.36,
        restitution: 0.03,
        kc_n_mn1: 8.0e2,
        kphi_n_mn2: 2.5e5,
        sinkage_exponent_n: 1.05,
        cohesion_pa: 100.0,
        friction_angle_rad: 30.0_f64.to_radians(),
        shear_modulus_k_m: 0.028,
        is_deformable: true,
    };
    let lunar_basalt = BekkerWongParams::rigid_rock();

    let mut mats = [lunar_regolith; TERRAIN_MATERIAL_COUNT];
    mats[0] = lunar_regolith;
    mats[1] = lunar_fines;
    mats[2] = lunar_basalt;
    mats
}

fn titan_terrain_materials() -> [BekkerWongParams; TERRAIN_MATERIAL_COUNT] {
    let damp_ice_gravel = BekkerWongParams {
        static_friction: 0.50,
        dynamic_friction: 0.40,
        restitution: 0.06,
        kc_n_mn1: 9.5e3,
        kphi_n_mn2: 6.8e5,
        sinkage_exponent_n: 0.90,
        cohesion_pa: 2_800.0,
        friction_angle_rad: 29.0_f64.to_radians(),
        shear_modulus_k_m: 0.022,
        is_deformable: true,
    };
    let organic_dunes = BekkerWongParams {
        static_friction: 0.38,
        dynamic_friction: 0.30,
        restitution: 0.03,
        kc_n_mn1: 1.1e3,
        kphi_n_mn2: 1.4e5,
        sinkage_exponent_n: 1.10,
        cohesion_pa: 250.0,
        friction_angle_rad: 27.0_f64.to_radians(),
        shear_modulus_k_m: 0.035,
        is_deformable: true,
    };
    let water_ice_rock = BekkerWongParams::rigid_rock();

    let mut mats = [damp_ice_gravel; TERRAIN_MATERIAL_COUNT];
    mats[0] = damp_ice_gravel;
    mats[1] = organic_dunes;
    mats[2] = water_ice_rock;
    mats
}

//Preset 1: Marte (Cráter Jezero / Mars 2020, gravedad esférica J2=0 por defecto para regresión exacta)
pub fn mars_jezero() -> PlanetConfig {
    let h_min = -3_000.0;
    let dh = 500.0;

    let mut lut_temp = [0.0; ATMO_LUT_LEN];
    let mut lut_pressure = [0.0; ATMO_LUT_LEN];
    let mut lut_rho = [0.0; ATMO_LUT_LEN];
    for i in 0..ATMO_LUT_LEN {
        let h = h_min + (i as f64) * dh;
        let (t, p, rho) = eval_mars_jezero_profile(h);
        lut_temp[i] = t;
        lut_pressure[i] = p;
        lut_rho[i] = rho;
    }

    PlanetConfig::from_raw(PlanetRawParams {
        mu: MARS_MU,
        r_eq: MARS_RADIUS_EQ_M,
        r_mean: MARS_RADIUS_MEAN_M,
        landing_elev_m: JEZERO_LANDING_MOLA_ELEV_M,
        j2: 0.0,
        omega_vec_mcmf: [0.0, 0.0, MARS_OMEGA_RAD_S],
        landing_lat_deg: JEZERO_LANDING_LAT_DEG,
        has_atmosphere: true,
        r_spec: MARS_R_SPEC_J_KG_K,
        gamma: MARS_GAMMA,
        k_sutton_graves: MARS_SUTTON_GRAVES_K,
        sutherland_mu0: 1.48e-5,
        sutherland_t0: 293.15,
        sutherland_s: 240.0,
        h_min,
        dh,
        lut_temp,
        lut_pressure,
        lut_rho,
        ionization_energy_ev: 12.1,
        shock_rad_coeff: 1.8e3,
        shock_rad_vel_threshold_m_s: 3_200.0,
        post_shock_dissoc_temp_k: 2_200.0,
        post_shock_dissoc_amp_k: 5_800.0,
        post_shock_dissoc_scale_k: 9_500.0,
        post_shock_dissoc_slope: 0.085,
        plasma_rgb: [1.0, 0.38, 0.18],
        wind_profile: mars_jezero_wind_profile(),
        terrain_materials: mars_terrain_materials(),
    })
}

//Variante de Marte con armónico zonal J2 real activado (1.96045e-3)
pub fn mars_jezero_j2() -> PlanetConfig {
    mars_jezero().with_j2(MARS_J2)
}

//Preset 2: Tierra (WGS-84 + J2 + atmósfera estándar US76 hasta 153.3 km)
pub fn earth_us76() -> PlanetConfig {
    let mu = 3.986_004_418e14;
    let r_eq = 6_378_137.0;
    let r_mean = 6_371_008.8;
    let r_spec = 287.052_87;
    let g0 = 9.806_65;

    let h_min = 0.0;
    let dh = 300.0;

    let mut lut_temp = [0.0; ATMO_LUT_LEN];
    let mut lut_pressure = [0.0; ATMO_LUT_LEN];
    let mut lut_rho = [0.0; ATMO_LUT_LEN];
    for i in 0..ATMO_LUT_LEN {
        let h = h_min + (i as f64) * dh;
        let (t, p, rho) = eval_earth_us76_profile(h, r_mean, r_spec, g0);
        lut_temp[i] = t;
        lut_pressure[i] = p;
        lut_rho[i] = rho;
    }

    PlanetConfig::from_raw(PlanetRawParams {
        mu,
        r_eq,
        r_mean,
        landing_elev_m: 0.0,
        j2: EARTH_J2,
        omega_vec_mcmf: [0.0, 0.0, 7.292_115_0e-5],
        landing_lat_deg: 28.5,
        has_atmosphere: true,
        r_spec,
        gamma: 1.40,
        k_sutton_graves: 1.7415e-4,
        sutherland_mu0: 1.716e-5,
        sutherland_t0: 273.15,
        sutherland_s: 110.4,
        h_min,
        dh,
        lut_temp,
        lut_pressure,
        lut_rho,
        ionization_energy_ev: 14.53,
        shock_rad_coeff: 3.2e2,
        shock_rad_vel_threshold_m_s: 6_500.0,
        post_shock_dissoc_temp_k: 2_800.0,
        post_shock_dissoc_amp_k: 6_500.0,
        post_shock_dissoc_scale_k: 11_000.0,
        post_shock_dissoc_slope: 0.095,
        plasma_rgb: [0.75, 0.85, 1.0],
        wind_profile: WindProfile::calm(0.0),
        terrain_materials: earth_terrain_materials(),
    })
}

//Preset 3: Luna (vacío absoluto con has_atmosphere=false para bypass O(1) en aero y térmico)
pub fn moon_vacuum() -> PlanetConfig {
    PlanetConfig::vacuum(
        4.904_869_5e12,
        1_738_100.0,
        1_737_400.0,
        0.0,
        MOON_J2,
        2.661_7e-6,
        0.0,
        250.0,
        moon_terrain_materials(),
    )
}

//Preset 4: Titán (perfil Huygens HASI denso en N2/CH4 hasta 511 km, baja gravedad 1.35 m/s^2)
pub fn titan_huygens() -> PlanetConfig {
    let mu = 8.978_138_2e12;
    let r_eq = 2_574_730.0;
    let r_mean = 2_574_730.0;
    let r_spec = 290.0;

    let h_min = 0.0;
    let dh = 1_000.0;
    let (lut_temp, lut_pressure, lut_rho) =
        build_titan_huygens_atmo_luts(h_min, dh, mu, r_mean, r_spec);

    PlanetConfig::from_raw(PlanetRawParams {
        mu,
        r_eq,
        r_mean,
        landing_elev_m: 0.0,
        j2: TITAN_J2,
        omega_vec_mcmf: [0.0, 0.0, 4.560_7e-6],
        landing_lat_deg: -10.3,
        has_atmosphere: true,
        r_spec,
        gamma: 1.39,
        k_sutton_graves: 1.7407e-4,
        sutherland_mu0: 1.663e-5,
        sutherland_t0: 273.15,
        sutherland_s: 107.0,
        h_min,
        dh,
        lut_temp,
        lut_pressure,
        lut_rho,
        ionization_energy_ev: 14.5,
        shock_rad_coeff: 9.5e2,
        shock_rad_vel_threshold_m_s: 3_800.0,
        post_shock_dissoc_temp_k: 2_500.0,
        post_shock_dissoc_amp_k: 6_000.0,
        post_shock_dissoc_scale_k: 10_000.0,
        post_shock_dissoc_slope: 0.09,
        plasma_rgb: [0.85, 0.45, 1.0],
        wind_profile: WindProfile::calm(0.0),
        terrain_materials: titan_terrain_materials(),
    })
}
