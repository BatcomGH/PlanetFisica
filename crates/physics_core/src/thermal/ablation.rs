//Pirólisis, recesión superficial ablativa y seguimiento de pérdida de masa e inercia.

use crate::config::ABLATION_INERTIA_UPDATE_THRESHOLD_KG;
use crate::mass::MassPropertiesManager;

//Propiedades termofísicas de un material superficial ablativo o puramente radiativo
#[derive(Debug, Clone, Copy)]
pub struct AblativeMaterial {
    pub density_kg_m3: f64,
    pub emissivity: f64,
    pub surface_heat_capacity_j_m2_k: f64,
    pub pyrolysis_temp_k: f64,
    pub effective_heat_of_ablation_j_kg: f64,
    pub rate_coeff_kg_m2_s_k2: f64,
}

impl AblativeMaterial {
    //Material puramente radiativo sin pirólisis ni pérdida de masa
    #[inline]
    pub const fn non_ablating(emissivity: f64, surface_heat_capacity_j_m2_k: f64) -> Self {
        Self {
            density_kg_m3: 1_000.0,
            emissivity,
            surface_heat_capacity_j_m2_k,
            pyrolysis_temp_k: f64::INFINITY,
            effective_heat_of_ablation_j_kg: 0.0,
            rate_coeff_kg_m2_s_k2: 0.0,
        }
    }

    //Evalúa flujo másico de ablación m_dot(T_w) [kg/(m^2*s)] y su derivada analítica dm_dot/dT_w (C1 y convexa)
    #[inline]
    pub fn mass_flux_and_deriv(&self, wall_temp_k: f64) -> (f64, f64) {
        let dt = wall_temp_k - self.pyrolysis_temp_k;
        if dt <= 0.0 || self.rate_coeff_kg_m2_s_k2 <= 0.0 {
            (0.0, 0.0)
        } else {
            let k = self.rate_coeff_kg_m2_s_k2.max(0.0);
            (k * dt * dt, 2.0 * k * dt)
        }
    }

    //Velocidad lineal de recesión superficial ds/dt [m/s]
    #[inline]
    pub fn recession_rate_m_s(&self, mass_flux_kg_m2_s: f64) -> f64 {
        mass_flux_kg_m2_s.max(0.0) / self.density_kg_m3.max(1.0)
    }
}

impl Default for AblativeMaterial {
    fn default() -> Self {
        Self::non_ablating(0.85, 1_300.0)
    }
}

//Acumulador de pérdida de masa ablativa que reporta dm_abl a MassPropertiesManager sin mutar Rapier
#[derive(Debug, Clone, Copy)]
pub struct AblationMassTracker {
    initial_mass_kg: f64,
    min_dry_mass_kg: f64,
    current_mass_kg: f64,
    total_ablated_mass_kg: f64,
    pending_delta_mass_kg: f64,
    unreported_delta_mass_kg: f64,
    update_threshold_kg: f64,
    needs_inertia_update: bool,
}

impl AblationMassTracker {
    pub fn new(initial_mass_kg: f64, max_ablatable_mass_kg: f64) -> Self {
        let init = initial_mass_kg.max(1.0);
        let max_abl = max_ablatable_mass_kg.clamp(0.0, init * 0.5);
        Self {
            initial_mass_kg: init,
            min_dry_mass_kg: init - max_abl,
            current_mass_kg: init,
            total_ablated_mass_kg: 0.0,
            pending_delta_mass_kg: 0.0,
            unreported_delta_mass_kg: 0.0,
            update_threshold_kg: ABLATION_INERTIA_UPDATE_THRESHOLD_KG,
            needs_inertia_update: false,
        }
    }

    //Registra pérdida de masa delta_m_kg en el sub-step actual para reportarla al MassPropertiesManager
    #[inline]
    pub fn record_mass_loss(&mut self, delta_m_kg: f64) {
        if delta_m_kg <= 0.0 || !delta_m_kg.is_finite() {
            return;
        }
        let available = (self.current_mass_kg - self.min_dry_mass_kg).max(0.0);
        let actual_loss = delta_m_kg.min(available);
        if actual_loss <= 0.0 {
            return;
        }

        self.current_mass_kg -= actual_loss;
        self.total_ablated_mass_kg += actual_loss;
        self.pending_delta_mass_kg += actual_loss;
        self.unreported_delta_mass_kg += actual_loss;

        if self.pending_delta_mass_kg > self.update_threshold_kg {
            self.needs_inertia_update = true;
        }
    }

    //Reporta la pérdida acumulada dm_abl al gestor central de masa
    #[inline]
    pub fn report_to_mass_manager(
        &mut self,
        manager: &mut MassPropertiesManager,
        ablation_slot: usize,
    ) -> f64 {
        let dm = self.unreported_delta_mass_kg;
        if dm <= 0.0 {
            return 0.0;
        }
        self.unreported_delta_mass_kg = 0.0;
        manager.consume_mass(ablation_slot, dm)
    }

    #[inline]
    pub fn unreported_delta_mass_kg(&self) -> f64 {
        self.unreported_delta_mass_kg
    }

    #[inline]
    pub fn current_mass_kg(&self) -> f64 {
        self.current_mass_kg
    }

    #[inline]
    pub fn total_ablated_mass_kg(&self) -> f64 {
        self.total_ablated_mass_kg
    }

    #[inline]
    pub fn pending_delta_mass_kg(&self) -> f64 {
        self.pending_delta_mass_kg
    }

    #[inline]
    pub fn needs_inertia_update(&self) -> bool {
        self.needs_inertia_update
    }

    //Consume la bandera de actualización inercial devolviendo (masa_actual_kg, factor_escala_respecto_inicial)
    #[inline]
    pub fn consume_inertia_update(&mut self) -> Option<(f64, f64)> {
        if !self.needs_inertia_update {
            return None;
        }
        self.needs_inertia_update = false;
        self.pending_delta_mass_kg = 0.0;
        Some((self.current_mass_kg, self.current_mass_kg / self.initial_mass_kg))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pyrolysis_activates_above_threshold_and_triggers_inertia_flag() {
        let mat = AblativeMaterial {
            density_kg_m3: 300.0,
            emissivity: 0.85,
            surface_heat_capacity_j_m2_k: 1_200.0,
            pyrolysis_temp_k: 1_400.0,
            effective_heat_of_ablation_j_kg: 1.5e7,
            rate_coeff_kg_m2_s_k2: 4.0e-8,
        };
        assert_eq!(mat.mass_flux_and_deriv(900.0), (0.0, 0.0));
        assert_eq!(mat.mass_flux_and_deriv(1_400.0), (0.0, 0.0));

        let (flux, deriv) = mat.mass_flux_and_deriv(1_800.0);
        assert!(flux > 0.0 && deriv > 0.0);

        let mut tracker = AblationMassTracker::new(2_500.0, 80.0);
        tracker.record_mass_loss(0.30);
        assert!(!tracker.needs_inertia_update());

        tracker.record_mass_loss(0.25);
        assert!(tracker.needs_inertia_update());

        let (new_mass, ratio) = tracker.consume_inertia_update().expect("bandera activa");
        assert!((new_mass - 2_499.45).abs() < 1e-12);
        assert!(ratio < 1.0 && ratio > 0.99);
        assert!(!tracker.needs_inertia_update());
    }
}
