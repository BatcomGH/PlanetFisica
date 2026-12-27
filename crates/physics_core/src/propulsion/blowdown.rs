//Presurización por expansión de gas presurizante (blowdown) para un banco de tanques de propelente líquido.

use crate::math::frames::Vec3Body;

pub const PROPELLANT_TANK_COUNT: usize = 3;

//Tanque individual de propelente líquido presurizado por colchón de gas politrópico
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PolytropicTank {
    pub pos_body: Vec3Body,
    pub radius_m: f64,
    tank_volume_m3: f64,
    initial_pressure_pa: f64,
    initial_gas_volume_m3: f64,
    initial_fuel_mass_kg: f64,
    fuel_mass_kg: f64,
    liquid_density_kg_m3: f64,
    polytropic_k: f64,
}

impl PolytropicTank {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        pos_body: Vec3Body,
        radius_m: f64,
        tank_volume_m3: f64,
        initial_pressure_pa: f64,
        initial_fuel_mass_kg: f64,
        liquid_density_kg_m3: f64,
        polytropic_k: f64,
    ) -> Self {
        let m0 = initial_fuel_mass_kg.max(0.0);
        let rho_liq = liquid_density_kg_m3.max(1.0);
        let liq_vol0 = m0 / rho_liq;
        //Garantiza colchón mínimo de gas (ullage >= 15% del volumen líquido) contra singularidades
        let vol_total = tank_volume_m3.max(liq_vol0 * 1.18 + 1e-4);
        let v_gas0 = (vol_total - liq_vol0).max(1e-5);

        Self {
            pos_body,
            radius_m: radius_m.max(0.05),
            tank_volume_m3: vol_total,
            initial_pressure_pa: initial_pressure_pa.max(1.0),
            initial_gas_volume_m3: v_gas0,
            initial_fuel_mass_kg: m0,
            fuel_mass_kg: m0,
            liquid_density_kg_m3: rho_liq,
            polytropic_k: polytropic_k.max(1.0),
        }
    }

    #[inline]
    pub fn fuel_mass_kg(&self) -> f64 {
        self.fuel_mass_kg
    }

    #[inline]
    pub fn initial_fuel_mass_kg(&self) -> f64 {
        self.initial_fuel_mass_kg
    }

    #[inline]
    pub fn fill_fraction(&self) -> f64 {
        if self.initial_fuel_mass_kg <= 1e-9 {
            0.0
        } else {
            (self.fuel_mass_kg / self.initial_fuel_mass_kg).clamp(0.0, 1.0)
        }
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.fuel_mass_kg <= 0.0
    }

    #[inline]
    pub fn gas_volume_m3(&self) -> f64 {
        let liq_vol = self.fuel_mass_kg.max(0.0) / self.liquid_density_kg_m3.max(1.0);
        (self.tank_volume_m3 - liq_vol).max(1e-5)
    }

    //P_tank(t) = P_0 * (V_gas,0 / V_gas(t))^k
    #[inline]
    pub fn pressure_pa(&self) -> f64 {
        let ratio = (self.initial_gas_volume_m3 / self.gas_volume_m3()).max(1e-6);
        self.initial_pressure_pa * ratio.powf(self.polytropic_k)
    }

    //Factor de escala de empuje máximo disponible: sqrt(P_tank / P_0)
    #[inline]
    pub fn thrust_pressure_scale(&self) -> f64 {
        if self.fuel_mass_kg <= 0.0 {
            0.0
        } else {
            (self.pressure_pa() / self.initial_pressure_pa.max(1.0))
                .max(0.0)
                .sqrt()
        }
    }

    //Extrae masa de propelente del tanque devolviendo la masa efectivamente consumida [kg]
    #[inline]
    pub fn drain_mass(&mut self, requested_kg: f64) -> f64 {
        if requested_kg <= 0.0 || !requested_kg.is_finite() || self.fuel_mass_kg <= 0.0 {
            return 0.0;
        }
        let drained = requested_kg.min(self.fuel_mass_kg);
        self.fuel_mass_kg = (self.fuel_mass_kg - drained).max(0.0);
        if self.fuel_mass_kg < 1e-12 {
            self.fuel_mass_kg = 0.0;
        }
        drained
    }
}

//Banco de 3 tanques con colector común principal y tanque configurable de alimentación auxiliar
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropellantTankBank {
    pub tanks: [PolytropicTank; PROPELLANT_TANK_COUNT],
    pub aux_feed_tank_index: usize,
}

impl PropellantTankBank {
    #[inline]
    pub fn new(
        tanks: [PolytropicTank; PROPELLANT_TANK_COUNT],
        aux_feed_tank_index: usize,
    ) -> Self {
        Self {
            tanks,
            aux_feed_tank_index: aux_feed_tank_index.min(PROPELLANT_TANK_COUNT - 1),
        }
    }

    #[inline]
    pub fn total_fuel_mass_kg(&self) -> f64 {
        self.tanks[0].fuel_mass_kg() + self.tanks[1].fuel_mass_kg() + self.tanks[2].fuel_mass_kg()
    }

    #[inline]
    pub fn all_empty(&self) -> bool {
        self.tanks[0].is_empty() && self.tanks[1].is_empty() && self.tanks[2].is_empty()
    }

    //Presión efectiva en el colector principal (promedio de tanques con propelente disponible)
    #[inline]
    pub fn manifold_pressure_pa(&self) -> f64 {
        let mut sum_p = 0.0;
        let mut count = 0usize;
        for t in &self.tanks {
            if !t.is_empty() {
                sum_p += t.pressure_pa();
                count += 1;
            }
        }
        if count > 0 {
            sum_p / (count as f64)
        } else {
            (self.tanks[0].pressure_pa() + self.tanks[1].pressure_pa() + self.tanks[2].pressure_pa())
                / 3.0
        }
    }

    //Factor sqrt(P_manifold / P_0) para escalar el empuje máximo del banco principal
    #[inline]
    pub fn main_thrust_scale(&self) -> f64 {
        let mut sum_s = 0.0;
        let mut count = 0usize;
        for t in &self.tanks {
            if !t.is_empty() {
                sum_s += t.thrust_pressure_scale();
                count += 1;
            }
        }
        if count > 0 {
            sum_s / (count as f64)
        } else {
            0.0
        }
    }

    //Factor sqrt(P_aux / P_0) para escalar el empuje de propulsores auxiliares alimentados por un tanque dedicado
    #[inline]
    pub fn aux_thrust_scale(&self) -> f64 {
        self.tanks[self.aux_feed_tank_index].thrust_pressure_scale()
    }

    //Consume masa del colector principal repartida equitativamente entre los tanques no vacíos
    #[inline]
    pub fn drain_main_manifold(&mut self, requested_total_kg: f64) -> ([f64; PROPELLANT_TANK_COUNT], f64) {
        let mut drained_per_tank = [0.0_f64; PROPELLANT_TANK_COUNT];
        let mut remaining = requested_total_kg.max(0.0);
        if remaining <= 0.0 || !remaining.is_finite() {
            return (drained_per_tank, 0.0);
        }

        //Hasta 3 pasadas por si un tanque con consumo asimétrico se vacía antes que el resto
        for _ in 0..PROPELLANT_TANK_COUNT {
            let active_count = self.tanks.iter().filter(|t| !t.is_empty()).count();
            if active_count == 0 || remaining <= 1e-15 {
                break;
            }
            let share = remaining / (active_count as f64);
            let mut pass_drained = 0.0;
            for (idx, tank) in self.tanks.iter_mut().enumerate() {
                if !tank.is_empty() {
                    let d = tank.drain_mass(share);
                    drained_per_tank[idx] += d;
                    pass_drained += d;
                }
            }
            remaining = (remaining - pass_drained).max(0.0);
            if pass_drained <= 1e-15 {
                break;
            }
        }

        let total_drained = drained_per_tank[0] + drained_per_tank[1] + drained_per_tank[2];
        (drained_per_tank, total_drained)
    }

    //Consumo asimétrico exclusivo del tanque asignado al circuito auxiliar
    #[inline]
    pub fn drain_aux_tank(&mut self, requested_kg: f64) -> f64 {
        self.tanks[self.aux_feed_tank_index].drain_mass(requested_kg)
    }
}
