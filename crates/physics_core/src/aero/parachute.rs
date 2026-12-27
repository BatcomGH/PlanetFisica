//Paracaídas supersónico paramétrico: inflación temporal, masa añadida y línea de tracción unilateral.

use crate::math::frames::Vec3Local;
use crate::math::pchip::PchipInterpolator;

//Parámetros físicos y estructurales de un paracaídas supersónico genérico
#[derive(Debug, Clone, Copy)]
pub struct ParachuteConfig {
    pub diameter_m: f64,
    pub full_area_m2: f64,
    pub dry_mass_kg: f64,
    pub line_length_m: f64,
    pub mortar_ejection_speed_m_s: f64,
    pub limit_load_n: f64,
    pub fill_constant_n: f64,
    pub inflation_exponent: f64,
    pub added_mass_k: f64,
    pub riser_stiffness_n_m: f64,
    pub riser_damping_n_s_m: f64,
    pub deployment_bag_area_m2: f64,
    pub ultimate_load_factor: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParachuteLoadOutput {
    pub drag_force_on_canopy_local: Vec3Local,
    pub riser_force_on_body_local: Vec3Local,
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
            riser_force_on_body_local: Vec3Local::zero(),
            riser_force_on_canopy_local: Vec3Local::zero(),
            added_mass_gravity_comp_local: Vec3Local::zero(),
            tension_n: 0.0,
            effective_area_m2: 0.0,
            added_mass_kg: 0.0,
            structural_failure: false,
        }
    }
}

//Fuerza vertical ascendente que cancela el peso falso m_add * g(h) al incluir m_add en Rapier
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
    pub config: ParachuteConfig,
    deployed: bool,
    line_stretched: bool,
    failed: bool,
    riser_severed: bool,
    elapsed_since_deploy_s: f64,
    elapsed_since_stretch_s: f64,
    peak_tension_n: f64,
}

impl SupersonicParachute {
    //Construye un paracaídas parametrizado a partir de su configuración y curva C_D(Mach)
    pub fn new(config: ParachuteConfig, cd_mach_knots: &[f64], cd_values: &[f64]) -> Self {
        let cd_curve = PchipInterpolator::new(cd_mach_knots.to_vec(), cd_values.to_vec())
            .expect("nodos C_D(Mach) estrictamente crecientes");
        Self {
            cd_curve,
            config,
            deployed: false,
            line_stretched: false,
            failed: false,
            riser_severed: false,
            elapsed_since_deploy_s: 0.0,
            elapsed_since_stretch_s: 0.0,
            peak_tension_n: 0.0,
        }
    }

    #[inline]
    pub fn diameter_m(&self) -> f64 {
        self.config.diameter_m
    }

    #[inline]
    pub fn full_area_m2(&self) -> f64 {
        self.config.full_area_m2
    }

    #[inline]
    pub fn dry_mass_kg(&self) -> f64 {
        self.config.dry_mass_kg
    }

    #[inline]
    pub fn line_length_m(&self) -> f64 {
        self.config.line_length_m
    }

    #[inline]
    pub fn limit_load_n(&self) -> f64 {
        self.config.limit_load_n
    }

    #[inline]
    pub fn mortar_ejection_speed_m_s(&self) -> f64 {
        self.config.mortar_ejection_speed_m_s
    }

    #[inline]
    pub fn is_deployed(&self) -> bool {
        self.deployed
    }

    #[inline]
    pub fn is_inflating(&self) -> bool {
        self.deployed && !self.failed && !self.riser_severed && self.elapsed_since_stretch_s < 2.5
    }

    #[inline]
    pub fn has_failed(&self) -> bool {
        self.failed
    }

    ///Indica si la línea de suspensión del paracaídas fue cortada por cizalla, fusión o sobrecarga.
    #[inline]
    pub fn is_riser_severed(&self) -> bool {
        self.riser_severed
    }

    ///Corta físicamente la línea de suspensión dejando la campana desacoplada del vehículo portador.
    #[inline]
    pub fn sever_riser(&mut self) {
        self.riser_severed = true;
    }

    #[inline]
    pub fn peak_tension_n(&self) -> f64 {
        self.peak_tension_n
    }

    #[inline]
    pub fn elapsed_s(&self) -> f64 {
        self.elapsed_since_deploy_s
    }

    //Dispara el mortero devolviendo la magnitud del impulso de reacción sobre el vehículo portador [N*s]
    pub fn deploy_mortar(&mut self) -> f64 {
        self.deployed = true;
        self.line_stretched = false;
        self.failed = false;
        self.riser_severed = false;
        self.elapsed_since_deploy_s = 0.0;
        self.elapsed_since_stretch_s = 0.0;
        self.config.dry_mass_kg * self.config.mortar_ejection_speed_m_s
    }

    #[inline]
    pub fn eval_cd(&self, mach: f64) -> f64 {
        self.cd_curve.eval(mach.max(0.0))
    }

    //Área efectiva: bolsa cerrada hasta tensar las líneas, seguida de inflación A_full * min(1, (t/t_fill)^n)
    #[inline]
    pub fn effective_area_m2(&self, airspeed_m_s: f64) -> f64 {
        if !self.deployed || self.failed {
            return 0.0;
        }
        let bag_area = self.config.deployment_bag_area_m2;
        if !self.line_stretched {
            return bag_area;
        }
        let t_fill = (self.config.fill_constant_n * self.config.diameter_m) / airspeed_m_s.max(1.0);
        let ratio = (self.elapsed_since_stretch_s / t_fill.max(1e-3)).clamp(0.0, 1.0);
        bag_area + (self.config.full_area_m2 - bag_area) * ratio.powf(self.config.inflation_exponent)
    }

    //Masa añadida de gas atrapado en la campana: m_add = k_add * rho * D_eff^3
    #[inline]
    pub fn added_mass_kg(&self, density_kg_m3: f64, effective_area_m2: f64) -> f64 {
        if !self.deployed || self.failed || effective_area_m2 <= 0.0 {
            return 0.0;
        }
        let area_ratio = (effective_area_m2 / self.config.full_area_m2.max(1e-4)).clamp(0.0, 1.0);
        let d3_eff = self.config.diameter_m.powi(3) * area_ratio * area_ratio.sqrt();
        self.config.added_mass_k * density_kg_m3.max(0.0) * d3_eff
    }

    //Avanza la inflación y calcula arrastre, tensión unilateral y compensación gravitatoria de masa añadida
    #[allow(clippy::too_many_arguments)]
    pub fn step_loads(
        &mut self,
        body_anchor_local: Vec3Local,
        body_anchor_vel_local: Vec3Local,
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

        let delta = canopy_pos_local - body_anchor_local;
        let dist = delta.norm();
        if dist >= self.config.line_length_m {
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

        //Arrastre aerodinámico sobre la campana alineado al vector velocidad relativa al flujo
        let drag_force = if airspeed > 1e-4 && density_kg_m3 > 1e-12 && a_eff > 0.0 {
            let mach = airspeed / speed_of_sound_m_s.max(1e-3);
            let cd = self.eval_cd(mach);
            let q = 0.5 * density_kg_m3 * airspeed * airspeed;
            let u_v = v_rel.scale(1.0 / airspeed);
            u_v.scale(-q * a_eff * cd)
        } else {
            Vec3Local::zero()
        };

        //Restricción unilateral solo-tracción cuando la línea sigue intacta y supera line_length_m
        let mut tension_n = 0.0;
        let mut f_on_body = Vec3Local::zero();
        let mut f_on_canopy = Vec3Local::zero();

        if !self.riser_severed && dist > self.config.line_length_m && dist > 1e-6 {
            let dir_to_canopy = delta.scale(1.0 / dist);
            let stretch = dist - self.config.line_length_m;
            let rel_vel_along = (canopy_vel_local - body_anchor_vel_local).dot(dir_to_canopy);
            let raw_tension = self.config.riser_stiffness_n_m * stretch
                + self.config.riser_damping_n_s_m * rel_vel_along;
            if raw_tension > 0.0 {
                tension_n = raw_tension;
                if tension_n > self.peak_tension_n {
                    self.peak_tension_n = tension_n;
                }
                if tension_n > self.config.limit_load_n * self.config.ultimate_load_factor {
                    self.failed = true;
                    self.riser_severed = true;
                    return ParachuteLoadOutput {
                        drag_force_on_canopy_local: Vec3Local::zero(),
                        riser_force_on_body_local: Vec3Local::zero(),
                        riser_force_on_canopy_local: Vec3Local::zero(),
                        added_mass_gravity_comp_local: Vec3Local::zero(),
                        tension_n,
                        effective_area_m2: 0.0,
                        added_mass_kg: 0.0,
                        structural_failure: true,
                    };
                }
                f_on_body = dir_to_canopy.scale(tension_n);
                f_on_canopy = dir_to_canopy.scale(-tension_n);
            }
        }

        ParachuteLoadOutput {
            drag_force_on_canopy_local: drag_force,
            riser_force_on_body_local: f_on_body,
            riser_force_on_canopy_local: f_on_canopy,
            added_mass_gravity_comp_local: grav_comp,
            tension_n,
            effective_area_m2: a_eff,
            added_mass_kg: m_add,
            structural_failure: false,
        }
    }
}
