//Paracaídas supersónico Disk-Gap-Band (DGB) de Mars 2020: inflación temporal, masa añadida y línea unilateral.

use core::f64::consts::PI;

use crate::math::frames::Vec3Local;
use crate::math::pchip::PchipInterpolator;

//Parámetros físicos reales del paracaídas DGB Mars 2020 (perseverance.md §1 y PLAN.md §3.8)
pub const DGB_NOMINAL_DIAMETER_M: f64 = 21.5;
pub const DGB_FULL_AREA_M2: f64 = PI * (DGB_NOMINAL_DIAMETER_M * 0.5) * (DGB_NOMINAL_DIAMETER_M * 0.5);
pub const DGB_CANOPY_DRY_MASS_KG: f64 = 85.0;
pub const DGB_TOTAL_LINE_LENGTH_M: f64 = 45.6;
pub const DGB_MORTAR_EJECTION_SPEED_M_S: f64 = 46.7;
pub const DGB_FLIGHT_LIMIT_LOAD_N: f64 = 222_000.0;

const DGB_FILL_CONSTANT_N: f64 = 9.0;
const DGB_INFLATION_EXPONENT: f64 = 2.0;
const DGB_ADDED_MASS_K: f64 = 0.35;

//Rigidez axial efectiva (~6.5% elongación textil sobre 45.6 m a 165 kN) del conjunto Technora/riser
const DGB_RISER_STIFFNESS_N_M: f64 = 5.5e4;
//Histéresis textil con razón de amortiguamiento ~0.1 respecto a la masa reducida campana-cápsula (~83 kg)
const DGB_RISER_DAMPING_N_S_M: f64 = 4.3e2;
const DGB_DEPLOYMENT_BAG_AREA_M2: f64 = 0.45;

const CD_MACH_KNOTS: [f64; 7] = [0.0, 0.7, 0.95, 1.2, 1.5, 1.8, 3.0];
const CD_VALUES: [f64; 7] = [0.62, 0.61, 0.56, 0.49, 0.44, 0.42, 0.40];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParachuteLoadOutput {
    pub drag_force_on_canopy_local: Vec3Local,
    pub riser_force_on_capsule_local: Vec3Local,
    pub riser_force_on_canopy_local: Vec3Local,
    pub added_mass_gravity_comp_local: Vec3Local,
    pub tension_n: f64,
    pub effective_area_m2: f64,
    pub added_mass_kg: f64,
    pub structural_failure: bool,
}

impl ParachuteLoadOutput {
    #[inline]
    pub const fn inactive() -> Self {
        Self {
            drag_force_on_canopy_local: Vec3Local::zero(),
            riser_force_on_capsule_local: Vec3Local::zero(),
            riser_force_on_canopy_local: Vec3Local::zero(),
            added_mass_gravity_comp_local: Vec3Local::zero(),
            tension_n: 0.0,
            effective_area_m2: 0.0,
            added_mass_kg: 0.0,
            structural_failure: false,
        }
    }
}

//Fuerza vertical ascendente que cancela el peso falso m_add * g(h) al incluir m_add en Rapier (PLAN_MASA.md §0 Regla 6)
#[inline]
pub fn added_mass_gravity_compensation(
    added_mass_kg: f64,
    gravity_vec_local: Vec3Local,
) -> Vec3Local {
    (-gravity_vec_local).scale(added_mass_kg.max(0.0))
}

#[derive(Debug, Clone)]
pub struct SupersonicParachute {
    cd_curve: PchipInterpolator,
    pub diameter_m: f64,
    pub full_area_m2: f64,
    pub dry_mass_kg: f64,
    pub line_length_m: f64,
    pub limit_load_n: f64,
    deployed: bool,
    line_stretched: bool,
    failed: bool,
    elapsed_since_deploy_s: f64,
    elapsed_since_stretch_s: f64,
    peak_tension_n: f64,
}

impl SupersonicParachute {
    pub fn mars2020_dgb() -> Self {
        let cd_curve = PchipInterpolator::new(CD_MACH_KNOTS.to_vec(), CD_VALUES.to_vec())
            .expect("nodos CD paracaídas válidos");
        Self {
            cd_curve,
            diameter_m: DGB_NOMINAL_DIAMETER_M,
            full_area_m2: DGB_FULL_AREA_M2,
            dry_mass_kg: DGB_CANOPY_DRY_MASS_KG,
            line_length_m: DGB_TOTAL_LINE_LENGTH_M,
            limit_load_n: DGB_FLIGHT_LIMIT_LOAD_N,
            deployed: false,
            line_stretched: false,
            failed: false,
            elapsed_since_deploy_s: 0.0,
            elapsed_since_stretch_s: 0.0,
            peak_tension_n: 0.0,
        }
    }

    #[inline]
    pub fn is_deployed(&self) -> bool {
        self.deployed
    }

    #[inline]
    pub fn is_inflating(&self) -> bool {
        self.deployed && !self.failed && self.elapsed_since_stretch_s < 2.5
    }

    #[inline]
    pub fn has_failed(&self) -> bool {
        self.failed
    }

    #[inline]
    pub fn peak_tension_n(&self) -> f64 {
        self.peak_tension_n
    }

    #[inline]
    pub fn elapsed_s(&self) -> f64 {
        self.elapsed_since_deploy_s
    }

    //Dispara el mortero devolviendo la magnitud del impulso de reacción sobre el backshell (N*s)
    pub fn deploy_mortar(&mut self) -> f64 {
        self.deployed = true;
        self.line_stretched = false;
        self.failed = false;
        self.elapsed_since_deploy_s = 0.0;
        self.elapsed_since_stretch_s = 0.0;
        self.dry_mass_kg * DGB_MORTAR_EJECTION_SPEED_M_S
    }

    #[inline]
    pub fn eval_cd(&self, mach: f64) -> f64 {
        self.cd_curve.eval(mach.max(0.0))
    }

    //Área efectiva: bolsa cerrada hasta tensar los 45.6 m (bag strip), seguida de inflación A_full * min(1, (t/t_fill)^n)
    #[inline]
    pub fn effective_area_m2(&self, airspeed_m_s: f64) -> f64 {
        if !self.deployed || self.failed {
            return 0.0;
        }
        if !self.line_stretched {
            return DGB_DEPLOYMENT_BAG_AREA_M2;
        }
        let t_fill = (DGB_FILL_CONSTANT_N * self.diameter_m) / airspeed_m_s.max(1.0);
        let ratio = (self.elapsed_since_stretch_s / t_fill.max(1e-3)).clamp(0.0, 1.0);
        DGB_DEPLOYMENT_BAG_AREA_M2 + (self.full_area_m2 - DGB_DEPLOYMENT_BAG_AREA_M2) * ratio.powf(DGB_INFLATION_EXPONENT)
    }

    //Masa añadida de gas atrapado en la campana: m_add = k_add * rho * D_eff^3
    #[inline]
    pub fn added_mass_kg(&self, density_kg_m3: f64, effective_area_m2: f64) -> f64 {
        if !self.deployed || self.failed || effective_area_m2 <= 0.0 {
            return 0.0;
        }
        let area_ratio = (effective_area_m2 / self.full_area_m2.max(1e-4)).clamp(0.0, 1.0);
        let d3_eff = self.diameter_m.powi(3) * area_ratio * area_ratio.sqrt();
        DGB_ADDED_MASS_K * density_kg_m3.max(0.0) * d3_eff
    }

    //Avanza la inflación y calcula arrastre, tensión unilateral y compensación gravitatoria de masa añadida
    #[allow(clippy::too_many_arguments)]
    pub fn step_loads(
        &mut self,
        capsule_anchor_local: Vec3Local,
        capsule_anchor_vel_local: Vec3Local,
        canopy_pos_local: Vec3Local,
        canopy_vel_local: Vec3Local,
        wind_local: Vec3Local,
        gravity_vec_local: Vec3Local,
        density_kg_m3: f64,
        speed_of_sound_m_s: f64,
        dt_s: f64,
    ) -> ParachuteLoadOutput {
        if !self.deployed || self.failed {
            return ParachuteLoadOutput::inactive();
        }

        let dt = dt_s.max(0.0);
        self.elapsed_since_deploy_s += dt;

        let delta = canopy_pos_local - capsule_anchor_local;
        let dist = delta.norm();
        if dist >= self.line_length_m {
            self.line_stretched = true;
        }
        if self.line_stretched {
            self.elapsed_since_stretch_s += dt;
        }

        let v_rel = canopy_vel_local - wind_local;
        let airspeed = v_rel.norm();
        let a_eff = self.effective_area_m2(airspeed);
        let m_add = self.added_mass_kg(density_kg_m3, a_eff);
        let grav_comp = added_mass_gravity_compensation(m_add, gravity_vec_local);

        //Arrastre aerodinámico sobre la campana (incluye amortiguamiento transversal natural al alinearse a v_rel)
        let drag_force = if airspeed > 1e-4 && density_kg_m3 > 1e-12 && a_eff > 0.0 {
            let mach = airspeed / speed_of_sound_m_s.max(1e-3);
            let cd = self.eval_cd(mach);
            let q = 0.5 * density_kg_m3 * airspeed * airspeed;
            let u_v = v_rel.scale(1.0 / airspeed);
            u_v.scale(-q * a_eff * cd)
        } else {
            Vec3Local::zero()
        };

        //Restricción unilateral solo-tracción cuando la separación supera L = 45.6 m
        let mut tension_n = 0.0;
        let mut f_on_capsule = Vec3Local::zero();
        let mut f_on_canopy = Vec3Local::zero();

        if dist > self.line_length_m && dist > 1e-6 {
            let dir_to_canopy = delta.scale(1.0 / dist);
            let stretch = dist - self.line_length_m;
            let rel_vel_along = (canopy_vel_local - capsule_anchor_vel_local).dot(dir_to_canopy);
            let raw_tension = DGB_RISER_STIFFNESS_N_M * stretch + DGB_RISER_DAMPING_N_S_M * rel_vel_along;
            if raw_tension > 0.0 {
                tension_n = raw_tension;
                if tension_n > self.peak_tension_n {
                    self.peak_tension_n = tension_n;
                }
                //Margen de rotura última (1.35x Flight Limit Load) para fallo estructural catastrófico
                if tension_n > self.limit_load_n * 1.35 {
                    self.failed = true;
                    return ParachuteLoadOutput {
                        drag_force_on_canopy_local: Vec3Local::zero(),
                        riser_force_on_capsule_local: Vec3Local::zero(),
                        riser_force_on_canopy_local: Vec3Local::zero(),
                        added_mass_gravity_comp_local: Vec3Local::zero(),
                        tension_n,
                        effective_area_m2: 0.0,
                        added_mass_kg: 0.0,
                        structural_failure: true,
                    };
                }
                f_on_capsule = dir_to_canopy.scale(tension_n);
                f_on_canopy = dir_to_canopy.scale(-tension_n);
            }
        }

        ParachuteLoadOutput {
            drag_force_on_canopy_local: drag_force,
            riser_force_on_capsule_local: f_on_capsule,
            riser_force_on_canopy_local: f_on_canopy,
            added_mass_gravity_comp_local: grav_comp,
            tension_n,
            effective_area_m2: a_eff,
            added_mass_kg: m_add,
            structural_failure: false,
        }
    }
}
