//Propiedades de materiales térmicos superficiales para el solver SEB de AeroWorld.

use crate::thermal::ablation::AblativeMaterial;

//Número máximo de materiales térmicos registrados por instancia de AeroWorld
pub const MAX_THERMAL_MATERIALS: usize = 16;

//Descriptor termofísico de un material superficial indexado por panel mediante material_id
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalMaterial {
    pub c_th: f64,
    pub emissivity: f64,
    pub t_pyro: f64,
    pub q_star: f64,
    pub t_fail: f64,
    pub density: f64,
    pub thickness: f64,
}

impl ThermalMaterial {
    //Construye un material puramente radiativo sin pirólisis ni pérdida de masa
    #[inline]
    pub const fn non_ablating(
        c_th: f64,
        emissivity: f64,
        t_fail: f64,
        density: f64,
        thickness: f64,
    ) -> Self {
        Self {
            c_th,
            emissivity,
            t_pyro: f64::INFINITY,
            q_star: 0.0,
            t_fail,
            density,
            thickness,
        }
    }

    //Convierte un AblativeMaterial heredado a ThermalMaterial añadiendo límites de fallo y espesor
    #[inline]
    pub const fn from_ablative(mat: &AblativeMaterial, t_fail: f64, thickness: f64) -> Self {
        Self {
            c_th: mat.surface_heat_capacity_j_m2_k,
            emissivity: mat.emissivity,
            t_pyro: mat.pyrolysis_temp_k,
            q_star: mat.effective_heat_of_ablation_j_kg,
            t_fail,
            density: mat.density_kg_m3,
            thickness,
        }
    }

    //Indica si el material admite ablación térmica activa al superar t_pyro
    #[inline(always)]
    pub fn is_ablating(&self) -> bool {
        self.t_pyro.is_finite() && self.q_star > 0.0
    }

    //Evalúa flujo másico de ablación m_dot(T_w) [kg/(m^2*s)] y su derivada dm_dot/dT_w (C1 y convexa)
    #[inline(always)]
    pub fn mass_flux_and_deriv(&self, wall_temp_k: f64) -> (f64, f64) {
        if !self.t_pyro.is_finite() || self.q_star <= 0.0 {
            return (0.0, 0.0);
        }
        let dt = wall_temp_k - self.t_pyro;
        if dt <= 0.0 {
            return (0.0, 0.0);
        }
        //Escala cinética dimensional c_th / (q_star * t_pyro) con escala temporal unitaria de 1 s
        let denom = (self.q_star.max(1.0) * self.t_pyro.max(1.0)).max(1.0);
        let k = self.c_th.max(1.0) / denom;
        (k * dt * dt, 2.0 * k * dt)
    }

    //Velocidad lineal de recesión superficial ds/dt [m/s]
    #[inline(always)]
    pub fn recession_rate_m_s(&self, mass_flux_kg_m2_s: f64) -> f64 {
        mass_flux_kg_m2_s.max(0.0) / self.density.max(1.0)
    }
}

impl Default for ThermalMaterial {
    fn default() -> Self {
        Self::non_ablating(1_300.0, 0.85, f64::INFINITY, 1_000.0, 1.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn thermal_material_distinguishes_non_ablating_and_ablating_regimes() {
        let metal = ThermalMaterial::non_ablating(900.0, 0.25, 933.0, 2_700.0, 0.005);
        assert!(!metal.is_ablating());
        assert_eq!(metal.mass_flux_and_deriv(2_500.0), (0.0, 0.0));

        let ablator = ThermalMaterial {
            c_th: 1_300.0,
            emissivity: 0.85,
            t_pyro: 1_400.0,
            q_star: 1.8e7,
            t_fail: 3_000.0,
            density: 270.0,
            thickness: 0.032,
        };
        assert!(ablator.is_ablating());
        assert_eq!(ablator.mass_flux_and_deriv(1_000.0), (0.0, 0.0));
        assert_eq!(ablator.mass_flux_and_deriv(1_400.0), (0.0, 0.0));

        let (m_dot, dm_dt) = ablator.mass_flux_and_deriv(1_900.0);
        assert!(m_dot > 0.0 && dm_dt > 0.0);
        assert!(ablator.recession_rate_m_s(m_dot) > 0.0);

        let stronger = ThermalMaterial {
            q_star: ablator.q_star * 2.0,
            ..ablator
        };
        let (m_dot_stronger, _) = stronger.mass_flux_and_deriv(1_900.0);
        assert!((m_dot_stronger - 0.5 * m_dot).abs() < 1e-15);
    }
}
