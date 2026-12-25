//Navegación Relativa al Terreno (TRN): mapa orbital de peligros y Safe Target Selection (mars2020.md §3.4).

use crate::config::{EARTH_G0_M_S2, MARS_G0_M_S2};
use crate::propulsion::{MR80B_CANT_ANGLE_DEG, MR80B_ISP_S};
use crate::terrain::{MarsTerrainDem, SoilClass};

pub const TRN_GRID_N: usize = 33;
pub const TRN_CELL_COUNT: usize = TRN_GRID_N * TRN_GRID_N;
pub const TRN_CELL_SIZE_M: f64 = 40.0;
pub const TRN_MAX_DIVERT_RADIUS_M: f64 = 600.0;
pub const TRN_SLOPE_HAZARD_DEG: f64 = 15.0;

#[derive(Debug, Clone, Copy)]
pub struct TrnSelection {
    pub target_x_m: f64,
    pub target_z_m: f64,
    pub target_ground_y_m: f64,
    pub hazard_score: f64,
    pub estimated_divert_fuel_kg: f64,
    pub divert_distance_m: f64,
    pub valid: bool,
}

impl Default for TrnSelection {
    fn default() -> Self {
        Self {
            target_x_m: 0.0,
            target_z_m: 0.0,
            target_ground_y_m: 0.0,
            hazard_score: 0.0,
            estimated_divert_fuel_kg: 0.0,
            divert_distance_m: 0.0,
            valid: false,
        }
    }
}

//Mapa orbital 2D precalculado en ROM de vuelo (stack/fijo, Zero-Alloc en step())
#[derive(Debug, Clone, Copy)]
pub struct TrnHazardMap {
    pub origin_x_m: f64,
    pub origin_z_m: f64,
    pub cell_size_m: f64,
    pub hazard: [f64; TRN_CELL_COUNT],
    pub elevation_m: [f64; TRN_CELL_COUNT],
}

impl TrnHazardMap {
    pub fn flat_safe() -> Self {
        let half = ((TRN_GRID_N - 1) as f64) * 0.5 * TRN_CELL_SIZE_M;
        Self {
            origin_x_m: -half,
            origin_z_m: -half,
            cell_size_m: TRN_CELL_SIZE_M,
            hazard: [0.0; TRN_CELL_COUNT],
            elevation_m: [0.0; TRN_CELL_COUNT],
        }
    }

    //Precalcula la cuadrícula 33x33 de peligros (pendiente > 15° y dunas/escarpes) desde el DEM orbital
    pub fn from_dem(dem: &MarsTerrainDem, center_x_m: f64, center_z_m: f64) -> Self {
        let half = ((TRN_GRID_N - 1) as f64) * 0.5 * TRN_CELL_SIZE_M;
        let origin_x_m = center_x_m - half;
        let origin_z_m = center_z_m - half;
        let mut hazard = [0.0_f64; TRN_CELL_COUNT];
        let mut elevation_m = [0.0_f64; TRN_CELL_COUNT];

        let offsets: [(f64, f64); 5] = [
            (0.0, 0.0),
            (8.0, 0.0),
            (-8.0, 0.0),
            (0.0, 8.0),
            (0.0, -8.0),
        ];

        for iz in 0..TRN_GRID_N {
            let z = origin_z_m + (iz as f64) * TRN_CELL_SIZE_M;
            for ix in 0..TRN_GRID_N {
                let x = origin_x_m + (ix as f64) * TRN_CELL_SIZE_M;
                let (h_c, _, soil) = dem.sample_height_normal_soil(x, z);

                let mut max_slope_deg = 0.0_f64;
                let mut min_h = h_c;
                let mut max_h = h_c;
                for &(ox, oz) in &offsets {
                    let (hs, n, _) = dem.sample_height_normal_soil(x + ox, z + oz);
                    let slope_deg = n.y().clamp(-1.0, 1.0).acos().to_degrees();
                    if slope_deg > max_slope_deg {
                        max_slope_deg = slope_deg;
                    }
                    if hs < min_h {
                        min_h = hs;
                    }
                    if hs > max_h {
                        max_h = hs;
                    }
                }

                //Penalización estricta para pendientes > 15° (mars2020.md §3.4) + rugosidad y arena suelta
                let slope_cost = if max_slope_deg >= TRN_SLOPE_HAZARD_DEG {
                    1.0
                } else {
                    (max_slope_deg / TRN_SLOPE_HAZARD_DEG).powi(2) * 0.65
                };
                let relief_cost = ((max_h - min_h) / 4.0).clamp(0.0, 0.45);
                let soil_cost = match soil {
                    SoilClass::CompactedRegolith => 0.0,
                    SoilClass::BasaltRock => 0.20,
                    SoilClass::LooseSand => 0.40,
                };

                let idx = iz * TRN_GRID_N + ix;
                hazard[idx] = (slope_cost + relief_cost + soil_cost).clamp(0.0, 1.0);
                elevation_m[idx] = h_c;
            }
        }

        Self {
            origin_x_m,
            origin_z_m,
            cell_size_m: TRN_CELL_SIZE_M,
            hazard,
            elevation_m,
        }
    }

    //Inyecta manualmente una zona de peligro (pendiente > 15° o escarpe) para pruebas de desvío STS
    pub fn mark_hazard_circle(&mut self, cx: f64, cz: f64, radius_m: f64, hazard_val: f64) {
        let r2 = radius_m * radius_m;
        let hv = hazard_val.clamp(0.0, 1.0);
        for iz in 0..TRN_GRID_N {
            let z = self.origin_z_m + (iz as f64) * self.cell_size_m;
            for ix in 0..TRN_GRID_N {
                let x = self.origin_x_m + (ix as f64) * self.cell_size_m;
                let dx = x - cx;
                let dz = z - cz;
                if dx * dx + dz * dz <= r2 {
                    let idx = iz * TRN_GRID_N + ix;
                    if hv > self.hazard[idx] {
                        self.hazard[idx] = hv;
                    }
                }
            }
        }
    }

    //Evalúa la elevación del mapa orbital mediante interpolación bilineal (Zero-Alloc)
    #[inline]
    pub fn sample_elevation(&self, x: f64, z: f64) -> f64 {
        let fx = ((x - self.origin_x_m) / self.cell_size_m).clamp(0.0, (TRN_GRID_N - 1) as f64);
        let fz = ((z - self.origin_z_m) / self.cell_size_m).clamp(0.0, (TRN_GRID_N - 1) as f64);
        let ix0 = (fx as usize).min(TRN_GRID_N - 2);
        let iz0 = (fz as usize).min(TRN_GRID_N - 2);
        let tx = (fx - (ix0 as f64)).clamp(0.0, 1.0);
        let tz = (fz - (iz0 as f64)).clamp(0.0, 1.0);

        let e00 = self.elevation_m[iz0 * TRN_GRID_N + ix0];
        let e10 = self.elevation_m[iz0 * TRN_GRID_N + (ix0 + 1)];
        let e01 = self.elevation_m[(iz0 + 1) * TRN_GRID_N + ix0];
        let e11 = self.elevation_m[(iz0 + 1) * TRN_GRID_N + (ix0 + 1)];
        let e0 = e00 + (e10 - e00) * tx;
        let e1 = e01 + (e11 - e01) * tx;
        e0 + (e1 - e0) * tz
    }

    //Safe Target Selection (STS): minimiza J(x,z) = w_h*Hazard + w_f*dm_fuel + w_d*||p - p_nom||
    #[allow(clippy::too_many_arguments)]
    pub fn select_safe_target(
        &self,
        est_x_m: f64,
        est_z_m: f64,
        est_vx_m_s: f64,
        est_vz_m_s: f64,
        est_alt_agl_m: f64,
        nominal_target_xz: [f64; 2],
        available_fuel_kg: f64,
        pdv_mass_kg: f64,
    ) -> TrnSelection {
        //Proyección aproximada del punto de impacto balístico antes del desvío propulsado
        let t_to_pdg = ((est_alt_agl_m - 2_100.0).max(0.0) / 75.0).min(30.0);
        let bal_x = est_x_m + est_vx_m_s * t_to_pdg;
        let bal_z = est_z_m + est_vz_m_s * t_to_pdg;

        //Si la nave está fuera de la cuadrícula de Jezero, proyecta el centro de búsqueda al punto más cercano
        let grid_min_x = self.origin_x_m;
        let grid_max_x = self.origin_x_m + ((TRN_GRID_N - 1) as f64) * self.cell_size_m;
        let grid_min_z = self.origin_z_m;
        let grid_max_z = self.origin_z_m + ((TRN_GRID_N - 1) as f64) * self.cell_size_m;
        let far_from_grid = bal_x < grid_min_x - TRN_MAX_DIVERT_RADIUS_M
            || bal_x > grid_max_x + TRN_MAX_DIVERT_RADIUS_M
            || bal_z < grid_min_z - TRN_MAX_DIVERT_RADIUS_M
            || bal_z > grid_max_z + TRN_MAX_DIVERT_RADIUS_M;

        if far_from_grid {
            //Fuera del mapa orbital local: aterriza en la vertical balística actual para no agotar combustible
            return TrnSelection {
                target_x_m: bal_x,
                target_z_m: bal_z,
                target_ground_y_m: 0.0,
                hazard_score: 0.0,
                estimated_divert_fuel_kg: 0.0,
                divert_distance_m: 0.0,
                valid: true,
            };
        }

        let cant_cos = MR80B_CANT_ANGLE_DEG.to_radians().cos();
        let ve_eff = MR80B_ISP_S * EARTH_G0_M_S2 * cant_cos;
        let mass = pdv_mass_kg.max(1_500.0);
        let fuel_budget = (available_fuel_kg * 0.85).max(10.0);

        //Pesos normalizados de la función de costo STS (mars2020.md §3.4)
        const W_HAZARD: f64 = 120.0;
        const W_FUEL: f64 = 0.65;
        const W_DIST: f64 = 0.025;

        let mut best_cost = f64::INFINITY;
        let mut best = TrnSelection::default();

        for iz in 0..TRN_GRID_N {
            let cz = self.origin_z_m + (iz as f64) * self.cell_size_m;
            for ix in 0..TRN_GRID_N {
                let cx = self.origin_x_m + (ix as f64) * self.cell_size_m;
                let idx = iz * TRN_GRID_N + ix;
                let h_score = self.hazard[idx];
                if h_score >= 0.95 {
                    continue;
                }

                let divert_dist = (cx - bal_x).hypot(cz - bal_z);
                if divert_dist > TRN_MAX_DIVERT_RADIUS_M {
                    continue;
                }

                //Estimación de delta-v y combustible necesario para desvío lateral + frenado vertical
                let t_div = 38.0_f64;
                let dv_horiz = (2.0 * divert_dist) / t_div + est_vx_m_s.hypot(est_vz_m_s) * 0.5;
                let dv_vert = 85.0 + MARS_G0_M_S2 * t_div * 0.65;
                let dv_total = dv_horiz.hypot(dv_vert);
                let dm_fuel = mass * (1.0 - (-dv_total / ve_eff).exp());
                if dm_fuel > fuel_budget {
                    continue;
                }

                let dist_nom = (cx - nominal_target_xz[0]).hypot(cz - nominal_target_xz[1]);
                let cost = W_HAZARD * h_score + W_FUEL * dm_fuel + W_DIST * dist_nom;

                if cost < best_cost {
                    best_cost = cost;
                    best = TrnSelection {
                        target_x_m: cx,
                        target_z_m: cz,
                        target_ground_y_m: self.elevation_m[idx],
                        hazard_score: h_score,
                        estimated_divert_fuel_kg: dm_fuel,
                        divert_distance_m: divert_dist,
                        valid: true,
                    };
                }
            }
        }

        if !best.valid {
            best = TrnSelection {
                target_x_m: bal_x.clamp(grid_min_x, grid_max_x),
                target_z_m: bal_z.clamp(grid_min_z, grid_max_z),
                target_ground_y_m: self.sample_elevation(bal_x, bal_z),
                hazard_score: 0.0,
                estimated_divert_fuel_kg: 0.0,
                divert_distance_m: 0.0,
                valid: true,
            };
        }
        best
    }
}
