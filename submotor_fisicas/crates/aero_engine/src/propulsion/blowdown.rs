//Presurización politrópica por helio (blowdown) para los 3 tanques esféricos de hidracina (N2H4).

use crate::math::frames::Vec3Body;

pub const PROPELLANT_TANK_COUNT: usize = 3;
//Tanque 1 (índice 0): alimenta de forma asimétrica el circuito DRCS además de los motores MLE
pub const DRCS_FEED_TANK_INDEX: usize = 0;

pub const HYDRAZINE_DENSITY_KG_M3: f64 = 1_004.0;
pub const HELIUM_POLYTROPIC_K: f64 = 1.48;
pub const MARS2020_TANK_INITIAL_PRESSURE_PA: f64 = 2.80e6;
pub const MARS2020_TANK_VOLUME_M3: f64 = 0.195;
pub const MARS2020_TANK_RADIUS_M: f64 = 0.360;

//Posiciones estructurales de los 3 tanques esféricos a 120° en el chasis del Skycrane
pub const MARS2020_TANK_POSITIONS_BODY: [Vec3Body; PROPELLANT_TANK_COUNT] = [
    Vec3Body::new(0.88, 0.05, 0.0),
    Vec3Body::new(-0.44, 0.05, 0.7621),
    Vec3Body::new(-0.44, 0.05, -0.7621),
];

//Tanque individual de hidracina presurizado por colchón de helio politrópico
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PolytropicTank {
    pub pos_body: Vec3Body,
    pub radius_m: f64,
    tank_volume_m3: f64,
    initial_pressure_pa: f64,
    initial_gas_volume_m3: f64,
    initial_fuel_mass_kg: f64,
    fuel_mass_kg: f64,
    polytropic_k: f64,
}

impl PolytropicTank {
    pub fn new(
        pos_body: Vec3Body,
        radius_m: f64,
        tank_volume_m3: f64,
        initial_pressure_pa: f64,
        initial_fuel_mass_kg: f64,
    ) -> Self {
        let m0 = initial_fuel_mass_kg.max(0.0);
        let liq_vol0 = m0 / HYDRAZINE_DENSITY_KG_M3;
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
            polytropic_k: HELIUM_POLYTROPIC_K,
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
        let liq_vol = self.fuel_mass_kg.max(0.0) / HYDRAZINE_DENSITY_KG_M3;
        (self.tank_volume_m3 - liq_vol).max(1e-5)
    }

    //P_tank(t) = P_0 * (V_gas,0 / V_gas(t))^k (PLAN_MASA.md §2.4)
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

    //Extrae masa de hidracina del tanque devolviendo la masa efectivamente consumida [kg]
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

//Banco de 3 tanques esféricos con colector común para MLE y alimentación asimétrica del Tanque 1 para DRCS
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropellantTankBank {
    pub tanks: [PolytropicTank; PROPELLANT_TANK_COUNT],
}

impl PropellantTankBank {
    pub fn mars2020_with_total_fuel(total_fuel_kg: f64) -> Self {
        let per_tank = (total_fuel_kg.max(0.0)) / (PROPELLANT_TANK_COUNT as f64);
        let tanks = [
            PolytropicTank::new(
                MARS2020_TANK_POSITIONS_BODY[0],
                MARS2020_TANK_RADIUS_M,
                MARS2020_TANK_VOLUME_M3,
                MARS2020_TANK_INITIAL_PRESSURE_PA,
                per_tank,
            ),
            PolytropicTank::new(
                MARS2020_TANK_POSITIONS_BODY[1],
                MARS2020_TANK_RADIUS_M,
                MARS2020_TANK_VOLUME_M3,
                MARS2020_TANK_INITIAL_PRESSURE_PA,
                per_tank,
            ),
            PolytropicTank::new(
                MARS2020_TANK_POSITIONS_BODY[2],
                MARS2020_TANK_RADIUS_M,
                MARS2020_TANK_VOLUME_M3,
                MARS2020_TANK_INITIAL_PRESSURE_PA,
                per_tank,
            ),
        ];
        Self { tanks }
    }

    #[inline]
    pub fn total_fuel_mass_kg(&self) -> f64 {
        self.tanks[0].fuel_mass_kg() + self.tanks[1].fuel_mass_kg() + self.tanks[2].fuel_mass_kg()
    }

    #[inline]
    pub fn all_empty(&self) -> bool {
        self.tanks[0].is_empty() && self.tanks[1].is_empty() && self.tanks[2].is_empty()
    }

    //Presión efectiva en el colector MLE (promedio de tanques con combustible disponible)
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
            //Si se agotó el líquido, reporta la presión residual del colchón expandido
            (self.tanks[0].pressure_pa() + self.tanks[1].pressure_pa() + self.tanks[2].pressure_pa())
                / 3.0
        }
    }

    //Factor sqrt(P_manifold / P_0) para escalar T_max de los 8 motores MR-80B
    #[inline]
    pub fn mle_thrust_scale(&self) -> f64 {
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

    //Factor sqrt(P_tank1 / P_0) para escalar el empuje de los 8 propulsores DRCS alimentados por el Tanque 1
    #[inline]
    pub fn drcs_thrust_scale(&self) -> f64 {
        self.tanks[DRCS_FEED_TANK_INDEX].thrust_pressure_scale()
    }

    //Consume masa del colector MLE repartida equitativamente entre los tanques no vacíos
    #[inline]
    pub fn drain_mle_manifold(&mut self, requested_total_kg: f64) -> ([f64; PROPELLANT_TANK_COUNT], f64) {
        let mut drained_per_tank = [0.0_f64; PROPELLANT_TANK_COUNT];
        let mut remaining = requested_total_kg.max(0.0);
        if remaining <= 0.0 || !remaining.is_finite() {
            return (drained_per_tank, 0.0);
        }

        //Hasta 3 pasadas por si un tanque (ej. Tanque 1 con gasto previo DRCS) se vacía antes que los otros dos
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

    //Consumo asimétrico exclusivo del Tanque 1 (índice 0) por disparos de propulsores DRCS
    #[inline]
    pub fn drain_drcs_tank1(&mut self, requested_kg: f64) -> f64 {
        self.tanks[DRCS_FEED_TANK_INDEX].drain_mass(requested_kg)
    }
}
