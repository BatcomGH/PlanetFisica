//Orquestador del kernel aerodinámico por paneles (versión escalar y SIMD de 128 bits).

pub mod damping;
pub mod generators;
pub mod mesh_soa;
pub mod parachute;
pub mod regimes;
pub mod surfaces;
pub mod world;

use core::f64::consts::PI;

use rapier3d_f64::prelude::RigidBodySet;

use crate::aero::damping::{compute_body_damping_torque, PitchDampingModel};
use crate::aero::mesh_soa::AeroMeshSoa;
use crate::aero::regimes::{base_drag_cp, eval_cp_max_lut_256, wilmoth_bridging_weight};
use crate::aero::world::{AeroWorld, MAX_AERO_BODIES};
use crate::atmosphere::{sample_atmosphere_scaled, AtmosphereSample};
use crate::config::{AERO_SIGMA_NORMAL, AERO_SIGMA_TANGENTIAL};
use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use crate::planet::{PlanetConfig, CP_MAX_LUT_LEN};

const MIN_DENSITY_EXIT_KG_M3: f64 = 1e-12;
const MIN_VELOCITY_EXIT_M_S: f64 = 1e-4;
const TANGENT_NORM_SQ_EPS: f64 = 1e-16;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AeroKernelMode {
    Scalar,
    Simd,
}

#[derive(Debug, Clone, Copy)]
pub struct AeroBodyKinematics {
    pub orientation: QuatBodyToLocal,
    pub velocity_cg_local: Vec3Local,
    pub wind_local: Vec3Local,
    pub omega_body: Vec3Body,
}

#[derive(Debug, Clone, Copy)]
pub struct AeroForceOutput {
    pub force_local: Vec3Local,
    pub torque_local: Vec3Local,
    pub force_body: Vec3Body,
    pub torque_body: Vec3Body,
    pub dynamic_pressure_pa: f64,
    pub mach: f64,
    pub knudsen: f64,
    pub bridging_weight: f64,
}

impl AeroForceOutput {
    #[inline]
    pub const fn zero() -> Self {
        Self {
            force_local: Vec3Local::zero(),
            torque_local: Vec3Local::zero(),
            force_body: Vec3Body::zero(),
            torque_body: Vec3Body::zero(),
            dynamic_pressure_pa: 0.0,
            mach: 0.0,
            knudsen: 0.0,
            bridging_weight: 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct PanelLoopConsts {
    cg_x: f64,
    cg_y: f64,
    cg_z: f64,
    wx: f64,
    wy: f64,
    wz: f64,
    vinc_cg_x: f64,
    vinc_cg_y: f64,
    vinc_cg_z: f64,
    half_rho: f64,
    cp_max: f64,
    cp_base: f64,
    w_bridge: f64,
    one_minus_w: f64,
    fm_norm_coeff: f64,
    fm_therm_coeff: f64,
    fm_shear_coeff: f64,
}

#[derive(Debug, Clone)]
pub struct AeroSolver {
    has_atmosphere: bool,
    gamma: f64,
    lut_cp_max: [f64; CP_MAX_LUT_LEN],
    cp_mach_min: f64,
    cp_inv_dmach: f64,
    cp_slope_at_min: f64,
    damping: PitchDampingModel,
}

impl AeroSolver {
    //Construye el solver aerodinámico desde PlanetConfig con amortiguamiento dinámico configurable
    pub fn from_planet_with_damping(planet: &PlanetConfig, damping: PitchDampingModel) -> Self {
        Self {
            has_atmosphere: planet.has_atmosphere,
            gamma: planet.gamma,
            lut_cp_max: planet.lut_cp_max,
            cp_mach_min: planet.cp_mach_min,
            cp_inv_dmach: planet.cp_inv_dmach,
            cp_slope_at_min: planet.cp_slope_at_min,
            damping,
        }
    }

    //Construye el solver aerodinámico desde PlanetConfig sin amortiguamiento rotacional predefinido
    pub fn from_planet(planet: &PlanetConfig) -> Self {
        Self::from_planet_with_damping(planet, PitchDampingModel::zero())
    }

    pub fn set_damping(&mut self, damping: PitchDampingModel) {
        self.damping = damping;
    }

    #[inline(always)]
    pub fn eval_cp_max(&self, mach: f64) -> f64 {
        if !self.has_atmosphere {
            return 0.0;
        }
        eval_cp_max_lut_256(
            &self.lut_cp_max,
            self.cp_mach_min,
            self.cp_inv_dmach,
            self.cp_slope_at_min,
            self.gamma,
            mach,
        )
    }

    #[inline]
    pub fn gamma(&self) -> f64 {
        self.gamma
    }

    #[inline]
    pub fn has_atmosphere(&self) -> bool {
        self.has_atmosphere
    }

    #[inline]
    pub fn damping(&self) -> &PitchDampingModel {
        &self.damping
    }

    //Evalúa cargas aerodinámicas totales usando el kernel SIMD y el CG almacenado en la malla
    #[inline]
    pub fn evaluate(
        &self,
        mesh: &AeroMeshSoa,
        atmo: &AtmosphereSample,
        kin: &AeroBodyKinematics,
    ) -> AeroForceOutput {
        self.evaluate_with_cg_and_mode(mesh, mesh.cg_body_array(), atmo, kin, AeroKernelMode::Simd)
    }

    //Evalúa cargas aerodinámicas leyendo r_cg_body dinámico desde MassPropertiesManager
    #[inline]
    pub fn evaluate_with_cg(
        &self,
        mesh: &AeroMeshSoa,
        r_cg_body: [f64; 3],
        atmo: &AtmosphereSample,
        kin: &AeroBodyKinematics,
    ) -> AeroForceOutput {
        self.evaluate_with_cg_and_mode(mesh, r_cg_body, atmo, kin, AeroKernelMode::Simd)
    }

    //Evalúa cargas aerodinámicas permitiendo seleccionar explícitamente el kernel escalar o SIMD
    #[inline]
    pub fn evaluate_with_mode(
        &self,
        mesh: &AeroMeshSoa,
        atmo: &AtmosphereSample,
        kin: &AeroBodyKinematics,
        mode: AeroKernelMode,
    ) -> AeroForceOutput {
        self.evaluate_with_cg_and_mode(mesh, mesh.cg_body_array(), atmo, kin, mode)
    }

    //Evalúa el kernel aerodinámico restando r_cg_body dinámico en registros SIMD antes de (r_i - r_cg) x F_i
    pub fn evaluate_with_cg_and_mode(
        &self,
        mesh: &AeroMeshSoa,
        r_cg_body: [f64; 3],
        atmo: &AtmosphereSample,
        kin: &AeroBodyKinematics,
        mode: AeroKernelMode,
    ) -> AeroForceOutput {
        if !self.has_atmosphere {
            return AeroForceOutput::zero();
        }
        let rho = atmo.density_kg_m3.max(0.0);
        if rho < MIN_DENSITY_EXIT_KG_M3 || mesh.panel_count() == 0 {
            return AeroForceOutput::zero();
        }

        //Velocidad del vehículo respecto a la masa de aire trasladada al marco BODY
        let v_air_cg_local = kin.velocity_cg_local - kin.wind_local;
        let v_air_cg_body = kin.orientation.local_to_body(v_air_cg_local);
        //Flujo incidente sobre el vehículo en marco BODY (opuesto al movimiento relativo)
        let v_inc_cg_body = -v_air_cg_body;

        let v_cg_norm = v_inc_cg_body.norm();
        let rot_tip_speed = kin.omega_body.norm() * mesh.ref_length_m();
        if v_cg_norm < MIN_VELOCITY_EXIT_M_S && rot_tip_speed < MIN_VELOCITY_EXIT_M_S {
            return AeroForceOutput::zero();
        }

        let t_inf = atmo.temperature_k.max(1.0);
        let a_sound = atmo.speed_of_sound_m_s.max(1e-3);
        let mach_cg = v_cg_norm / a_sound;
        let q_inf_cg = 0.5 * rho * v_cg_norm * v_cg_norm;
        let kn = atmo.knudsen.max(1e-12);
        let w_bridge = wilmoth_bridging_weight(kn);

        let cp_max = self.eval_cp_max(mach_cg);
        let cp_base = base_drag_cp(mach_cg, self.gamma, w_bridge);
        let s_mol = (mach_cg * (self.gamma.max(1.01) * 0.5).sqrt()).max(1e-6);

        let consts = PanelLoopConsts {
            cg_x: r_cg_body[0],
            cg_y: r_cg_body[1],
            cg_z: r_cg_body[2],
            wx: kin.omega_body.x(),
            wy: kin.omega_body.y(),
            wz: kin.omega_body.z(),
            vinc_cg_x: v_inc_cg_body.x(),
            vinc_cg_y: v_inc_cg_body.y(),
            vinc_cg_z: v_inc_cg_body.z(),
            half_rho: 0.5 * rho,
            cp_max,
            cp_base,
            w_bridge,
            one_minus_w: 1.0 - w_bridge,
            fm_norm_coeff: 2.0 * (2.0 - AERO_SIGMA_NORMAL),
            fm_therm_coeff: (AERO_SIGMA_NORMAL / s_mol) * (PI / t_inf).sqrt(),
            fm_shear_coeff: 2.0 * AERO_SIGMA_TANGENTIAL,
        };

        let (force_panels, torque_panels) = match mode {
            AeroKernelMode::Scalar => evaluate_panels_scalar(mesh, &consts),
            AeroKernelMode::Simd => evaluate_panels_simd(mesh, &consts),
        };

        let torque_damp = self.damping.compute_torque_body(
            q_inf_cg,
            mesh.ref_area_m2(),
            mesh.ref_length_m(),
            v_cg_norm,
            mach_cg,
            kin.omega_body,
        );

        let force_body = force_panels;
        let torque_body = torque_panels + torque_damp;
        let force_local = kin.orientation.body_to_local(force_body);
        let torque_local = kin.orientation.body_to_local(torque_body);

        AeroForceOutput {
            force_local,
            torque_local,
            force_body,
            torque_body,
            dynamic_pressure_pa: q_inf_cg,
            mach: mach_cg,
            knudsen: kn,
            bridging_weight: w_bridge,
        }
    }

    //Evalúa un cuerpo registrado en AeroWorld usando el kernel SIMD128 y su propia LUT C_mq(M)
    #[inline]
    pub fn evaluate_world_body(
        &self,
        world: &AeroWorld,
        body_idx: usize,
        r_cg_body: [f64; 3],
        atmo: &AtmosphereSample,
        kin: &AeroBodyKinematics,
    ) -> AeroForceOutput {
        self.evaluate_world_body_with_mode(
            world,
            body_idx,
            r_cg_body,
            atmo,
            kin,
            AeroKernelMode::Simd,
        )
    }

    //Evalúa un cuerpo de AeroWorld con modo explícito (Scalar o Simd) y C_mq(M) por cuerpo
    pub fn evaluate_world_body_with_mode(
        &self,
        world: &AeroWorld,
        body_idx: usize,
        r_cg_body: [f64; 3],
        atmo: &AtmosphereSample,
        kin: &AeroBodyKinematics,
        mode: AeroKernelMode,
    ) -> AeroForceOutput {
        if !self.has_atmosphere || body_idx >= world.body_count {
            return AeroForceOutput::zero();
        }
        let body = &world.bodies[body_idx];
        if !body.active || body.panel_count == 0 {
            return AeroForceOutput::zero();
        }
        let rho = atmo.density_kg_m3.max(0.0);
        if rho < MIN_DENSITY_EXIT_KG_M3 {
            return AeroForceOutput::zero();
        }

        let v_air_cg_local = kin.velocity_cg_local - kin.wind_local;
        let v_air_cg_body = kin.orientation.local_to_body(v_air_cg_local);
        let v_inc_cg_body = -v_air_cg_body;

        let v_cg_norm = v_inc_cg_body.norm();
        let rot_tip_speed = kin.omega_body.norm() * body.l_ref;
        if v_cg_norm < MIN_VELOCITY_EXIT_M_S && rot_tip_speed < MIN_VELOCITY_EXIT_M_S {
            return AeroForceOutput::zero();
        }

        let t_inf = atmo.temperature_k.max(1.0);
        let a_sound = atmo.speed_of_sound_m_s.max(1e-3);
        let mach_cg = v_cg_norm / a_sound;
        let q_inf_cg = 0.5 * rho * v_cg_norm * v_cg_norm;
        let kn = atmo.knudsen.max(1e-12);
        let w_bridge = wilmoth_bridging_weight(kn);

        let cp_max = self.eval_cp_max(mach_cg);
        let cp_base = base_drag_cp(mach_cg, self.gamma, w_bridge);
        let s_mol = (mach_cg * (self.gamma.max(1.01) * 0.5).sqrt()).max(1e-6);

        let consts = PanelLoopConsts {
            cg_x: r_cg_body[0],
            cg_y: r_cg_body[1],
            cg_z: r_cg_body[2],
            wx: kin.omega_body.x(),
            wy: kin.omega_body.y(),
            wz: kin.omega_body.z(),
            vinc_cg_x: v_inc_cg_body.x(),
            vinc_cg_y: v_inc_cg_body.y(),
            vinc_cg_z: v_inc_cg_body.z(),
            half_rho: 0.5 * rho,
            cp_max,
            cp_base,
            w_bridge,
            one_minus_w: 1.0 - w_bridge,
            fm_norm_coeff: 2.0 * (2.0 - AERO_SIGMA_NORMAL),
            fm_therm_coeff: (AERO_SIGMA_NORMAL / s_mol) * (PI / t_inf).sqrt(),
            fm_shear_coeff: 2.0 * AERO_SIGMA_TANGENTIAL,
        };

        let start = body.panel_start as usize;
        let count = body.panel_count as usize;
        let padded = body.padded_panel_count();
        let active_exposure = body.active_exposure;
        let (force_panels, torque_panels) = match mode {
            AeroKernelMode::Scalar => evaluate_panel_slice_scalar_masked(
                &world.cx[start..start + count],
                &world.cy[start..start + count],
                &world.cz[start..start + count],
                &world.nx[start..start + count],
                &world.ny[start..start + count],
                &world.nz[start..start + count],
                &world.area[start..start + count],
                &world.wall_temp[start..start + count],
                &world.exposure_bit[start..start + count],
                active_exposure,
                &consts,
            ),
            AeroKernelMode::Simd => unsafe {
                //Seguro: start es múltiplo de 8 sobre arrays alineados a 64 bytes y start+padded <= MAX_AERO_PANELS
                evaluate_panel_ptrs_simd::<true>(
                    world.cx.as_ptr().add(start),
                    world.cy.as_ptr().add(start),
                    world.cz.as_ptr().add(start),
                    world.nx.as_ptr().add(start),
                    world.ny.as_ptr().add(start),
                    world.nz.as_ptr().add(start),
                    world.area.as_ptr().add(start),
                    world.wall_temp.as_ptr().add(start),
                    world.exposure_bit.as_ptr().add(start),
                    active_exposure,
                    padded,
                    &consts,
                )
            },
        };

        let torque_damp = compute_body_damping_torque(
            body.has_cmq_lut,
            &body.cmq_lut,
            body.cmq_mach_max,
            q_inf_cg,
            body.a_ref,
            body.l_ref,
            v_cg_norm,
            mach_cg,
            kin.omega_body,
        );

        let force_body = force_panels;
        let torque_body = torque_panels + torque_damp;
        let force_local = kin.orientation.body_to_local(force_body);
        let torque_local = kin.orientation.body_to_local(torque_body);

        AeroForceOutput {
            force_local,
            torque_local,
            force_body,
            torque_body,
            dynamic_pressure_pa: q_inf_cg,
            mach: mach_cg,
            knudsen: kn,
            bridging_weight: w_bridge,
        }
    }

    //Itera sobre 0..world.body_count leyendo r_cg_body por mass_id y evaluando cargas sin alocar
    #[allow(clippy::too_many_arguments)]
    pub fn evaluate_world_into(
        &self,
        world: &AeroWorld,
        bodies: &RigidBodySet,
        cg_by_mass_id: &[[f64; 3]],
        planet: &PlanetConfig,
        density_scale: f64,
        wind_local: Vec3Local,
        mode: AeroKernelMode,
        out_forces: &mut [AeroForceOutput; MAX_AERO_BODIES],
        out_atmo: &mut [Option<AtmosphereSample>; MAX_AERO_BODIES],
    ) {
        let count = world.body_count.min(MAX_AERO_BODIES);
        for idx in 0..count {
            let body = &world.bodies[idx];
            if !body.active {
                out_forces[idx] = AeroForceOutput::zero();
                out_atmo[idx] = None;
                continue;
            }
            let Some(rb) = bodies.get(body.rb_handle) else {
                out_forces[idx] = AeroForceOutput::zero();
                out_atmo[idx] = None;
                continue;
            };

            let pos = Vec3Local::from_glam(rb.translation());
            let vel = Vec3Local::from_glam(rb.linvel());
            let angvel_world = Vec3Local::from_glam(rb.angvel());
            let rot = QuatBodyToLocal::from_glam(*rb.rotation());
            let omega_body = rot.local_to_body(angvel_world);

            let (_, alt_datum) = planet.gravity_local(pos);
            let atmo = sample_atmosphere_scaled(planet, alt_datum, body.l_ref, density_scale);
            let kin = AeroBodyKinematics {
                orientation: rot,
                velocity_cg_local: vel,
                wind_local,
                omega_body,
            };
            let r_cg_body = cg_by_mass_id
                .get(body.mass_id as usize)
                .copied()
                .unwrap_or([0.0; 3]);

            out_forces[idx] =
                self.evaluate_world_body_with_mode(world, idx, r_cg_body, &atmo, &kin, mode);
            out_atmo[idx] = Some(atmo);
        }
    }

    //Itera sobre 0..world.body_count con SIMD128 leyendo r_cg_body y aplicando F y tau a body.rb_handle
    #[allow(clippy::too_many_arguments)]
    pub fn step_world_forces(
        &self,
        world: &AeroWorld,
        bodies: &mut RigidBodySet,
        cg_by_mass_id: &[[f64; 3]],
        planet: &PlanetConfig,
        density_scale: f64,
        wind_local: Vec3Local,
        out_forces: &mut [AeroForceOutput; MAX_AERO_BODIES],
    ) {
        self.step_world_forces_with_mode(
            world,
            bodies,
            cg_by_mass_id,
            planet,
            density_scale,
            wind_local,
            AeroKernelMode::Simd,
            out_forces,
        );
    }

    //Itera sobre 0..world.body_count leyendo r_cg_body por cuerpo y aplicando F y tau a body.rb_handle
    #[allow(clippy::too_many_arguments)]
    pub fn step_world_forces_with_mode(
        &self,
        world: &AeroWorld,
        bodies: &mut RigidBodySet,
        cg_by_mass_id: &[[f64; 3]],
        planet: &PlanetConfig,
        density_scale: f64,
        wind_local: Vec3Local,
        mode: AeroKernelMode,
        out_forces: &mut [AeroForceOutput; MAX_AERO_BODIES],
    ) {
        let count = world.body_count.min(MAX_AERO_BODIES);
        for idx in 0..count {
            let body = &world.bodies[idx];
            if !body.active {
                out_forces[idx] = AeroForceOutput::zero();
                continue;
            }
            let Some(rb) = bodies.get_mut(body.rb_handle) else {
                out_forces[idx] = AeroForceOutput::zero();
                continue;
            };

            let pos = Vec3Local::from_glam(rb.translation());
            let vel = Vec3Local::from_glam(rb.linvel());
            let angvel_world = Vec3Local::from_glam(rb.angvel());
            let rot = QuatBodyToLocal::from_glam(*rb.rotation());
            let omega_body = rot.local_to_body(angvel_world);

            let (_, alt_datum) = planet.gravity_local(pos);
            let atmo = sample_atmosphere_scaled(planet, alt_datum, body.l_ref, density_scale);
            let kin = AeroBodyKinematics {
                orientation: rot,
                velocity_cg_local: vel,
                wind_local,
                omega_body,
            };
            let r_cg_body = cg_by_mass_id
                .get(body.mass_id as usize)
                .copied()
                .unwrap_or([0.0; 3]);

            let out =
                self.evaluate_world_body_with_mode(world, idx, r_cg_body, &atmo, &kin, mode);
            rb.add_force(out.force_local.to_glam(), false);
            rb.add_torque(out.torque_local.to_glam(), false);
            out_forces[idx] = out;
        }
    }
}

//Evalúa un único panel con aritmética branchless idéntica a los carriles SIMD
#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn eval_single_panel(
    cx: f64,
    cy: f64,
    cz: f64,
    nx: f64,
    ny: f64,
    nz: f64,
    area: f64,
    tw: f64,
    k: &PanelLoopConsts,
) -> (f64, f64, f64, f64, f64, f64) {
    let dr_x = cx - k.cg_x;
    let dr_y = cy - k.cg_y;
    let dr_z = cz - k.cg_z;

    let wx_r_x = k.wy * dr_z - k.wz * dr_y;
    let wx_r_y = k.wz * dr_x - k.wx * dr_z;
    let wx_r_z = k.wx * dr_y - k.wy * dr_x;

    let vx = k.vinc_cg_x - wx_r_x;
    let vy = k.vinc_cg_y - wx_r_y;
    let vz = k.vinc_cg_z - wx_r_z;

    let v_sq = vx * vx + vy * vy + vz * vz;
    let v_valid = v_sq > TANGENT_NORM_SQ_EPS;
    let safe_v_sq = if v_valid { v_sq } else { 1.0 };
    let inv_v = if v_valid { 1.0 / safe_v_sq.sqrt() } else { 0.0 };
    let q_i = if v_valid { k.half_rho * v_sq } else { 0.0 };

    let ux = vx * inv_v;
    let uy = vy * inv_v;
    let uz = vz * inv_v;

    let dot = nx * ux + ny * uy + nz * uz;
    let neg_dot = 0.0 - dot;
    let is_wind = neg_dot > 0.0;
    let c = if is_wind { neg_dot } else { 0.0 };
    let c2 = c * c;

    let omc2_raw = 1.0 - c2;
    let omc2 = if omc2_raw > 0.0 { omc2_raw } else { 0.0 };
    let sin_theta = omc2.sqrt();

    let tw_safe = if tw > 1.0 { tw } else { 1.0 };
    let cp_cont = k.cp_max * c2;
    let cp_fm = k.fm_norm_coeff * c2 + (k.fm_therm_coeff * tw_safe.sqrt()) * c;
    let ctau_fm = k.fm_shear_coeff * (c * sin_theta);

    let cp_wind = k.one_minus_w * cp_cont + k.w_bridge * cp_fm;
    let cp = if is_wind { cp_wind } else { k.cp_base };
    let ctau = if is_wind { k.w_bridge * ctau_fm } else { 0.0 };

    let tx_raw = ux - dot * nx;
    let ty_raw = uy - dot * ny;
    let tz_raw = uz - dot * nz;
    let t_sq = tx_raw * tx_raw + ty_raw * ty_raw + tz_raw * tz_raw;
    let t_valid = t_sq > TANGENT_NORM_SQ_EPS;
    let safe_t_sq = if t_valid { t_sq } else { 1.0 };
    let inv_t = if t_valid { 1.0 / safe_t_sq.sqrt() } else { 0.0 };

    let th_x = tx_raw * inv_t;
    let th_y = ty_raw * inv_t;
    let th_z = tz_raw * inv_t;

    let qa = q_i * area;
    let neg_cp = 0.0 - cp;
    let fx = qa * (neg_cp * nx + ctau * th_x);
    let fy = qa * (neg_cp * ny + ctau * th_y);
    let fz = qa * (neg_cp * nz + ctau * th_z);

    let tau_x = dr_y * fz - dr_z * fy;
    let tau_y = dr_z * fx - dr_x * fz;
    let tau_z = dr_x * fy - dr_y * fx;

    (fx, fy, fz, tau_x, tau_y, tau_z)
}

//Acumulador compensado de Neumaier para eliminar deriva de redondeo al sumar cientos de paneles
#[derive(Clone, Copy, Default)]
struct NeumaierSum {
    sum: f64,
    comp: f64,
}

impl NeumaierSum {
    #[inline(always)]
    fn add(&mut self, val: f64) {
        let t = self.sum + val;
        if self.sum.abs() >= val.abs() {
            self.comp += (self.sum - t) + val;
        } else {
            self.comp += (val - t) + self.sum;
        }
        self.sum = t;
    }

    #[inline(always)]
    fn finish(self) -> f64 {
        self.sum + self.comp
    }
}

fn evaluate_panels_scalar(mesh: &AeroMeshSoa, k: &PanelLoopConsts) -> (Vec3Body, Vec3Body) {
    evaluate_panel_slice_scalar(
        mesh.centroids_x.as_slice(),
        mesh.centroids_y.as_slice(),
        mesh.centroids_z.as_slice(),
        mesh.normals_x.as_slice(),
        mesh.normals_y.as_slice(),
        mesh.normals_z.as_slice(),
        mesh.areas.as_slice(),
        mesh.wall_temps.as_slice(),
        k,
    )
}

#[allow(clippy::too_many_arguments)]
fn evaluate_panel_slice_scalar(
    cx: &[f64],
    cy: &[f64],
    cz: &[f64],
    nx: &[f64],
    ny: &[f64],
    nz: &[f64],
    areas: &[f64],
    tw: &[f64],
    k: &PanelLoopConsts,
) -> (Vec3Body, Vec3Body) {
    let n = areas.len();

    let mut sum_fx = NeumaierSum::default();
    let mut sum_fy = NeumaierSum::default();
    let mut sum_fz = NeumaierSum::default();
    let mut sum_tx = NeumaierSum::default();
    let mut sum_ty = NeumaierSum::default();
    let mut sum_tz = NeumaierSum::default();

    for i in 0..n {
        let (fx, fy, fz, tx, ty, tz) =
            eval_single_panel(cx[i], cy[i], cz[i], nx[i], ny[i], nz[i], areas[i], tw[i], k);
        sum_fx.add(fx);
        sum_fy.add(fy);
        sum_fz.add(fz);
        sum_tx.add(tx);
        sum_ty.add(ty);
        sum_tz.add(tz);
    }

    (
        Vec3Body::new(sum_fx.finish(), sum_fy.finish(), sum_fz.finish()),
        Vec3Body::new(sum_tx.finish(), sum_ty.finish(), sum_tz.finish()),
    )
}

//Evaluación escalar de AeroWorld con máscara branchless de oclusión por panel
#[allow(clippy::too_many_arguments)]
fn evaluate_panel_slice_scalar_masked(
    cx: &[f64],
    cy: &[f64],
    cz: &[f64],
    nx: &[f64],
    ny: &[f64],
    nz: &[f64],
    areas: &[f64],
    tw: &[f64],
    exposure_bits: &[u8],
    active_exposure: u8,
    k: &PanelLoopConsts,
) -> (Vec3Body, Vec3Body) {
    let n = areas.len();

    let mut sum_fx = NeumaierSum::default();
    let mut sum_fy = NeumaierSum::default();
    let mut sum_fz = NeumaierSum::default();
    let mut sum_tx = NeumaierSum::default();
    let mut sum_ty = NeumaierSum::default();
    let mut sum_tz = NeumaierSum::default();

    for i in 0..n {
        let exposed = ((active_exposure & exposure_bits[i]) != 0) as u8 as f64;
        let eff_area = areas[i] * exposed;
        let (fx, fy, fz, tx, ty, tz) =
            eval_single_panel(cx[i], cy[i], cz[i], nx[i], ny[i], nz[i], eff_area, tw[i], k);
        sum_fx.add(fx);
        sum_fy.add(fy);
        sum_fz.add(fz);
        sum_tx.add(tx);
        sum_ty.add(ty);
        sum_tz.add(tz);
    }

    (
        Vec3Body::new(sum_fx.finish(), sum_fy.finish(), sum_fz.finish()),
        Vec3Body::new(sum_tx.finish(), sum_ty.finish(), sum_tz.finish()),
    )
}

//Abstracción mínima de vector SIMD de 128 bits (2 x f64) para wasm32 (+simd128) y x86_64 (SSE2)
#[cfg(target_arch = "wasm32")]
mod simd_backend {
    use core::arch::wasm32::*;

    #[derive(Clone, Copy)]
    pub struct F64x2(pub v128);

    impl F64x2 {
        #[inline(always)]
        pub fn splat(v: f64) -> Self {
            Self(f64x2_splat(v))
        }

        #[inline(always)]
        pub fn from_lanes(a: f64, b: f64) -> Self {
            Self(f64x2_replace_lane::<1>(f64x2_splat(a), b))
        }

        #[inline(always)]
        pub unsafe fn load_aligned(ptr: *const f64) -> Self {
            Self(unsafe { v128_load(ptr as *const v128) })
        }

        #[inline(always)]
        pub fn extract(self) -> (f64, f64) {
            (f64x2_extract_lane::<0>(self.0), f64x2_extract_lane::<1>(self.0))
        }

        #[inline(always)]
        pub fn add(self, b: Self) -> Self {
            Self(f64x2_add(self.0, b.0))
        }

        #[inline(always)]
        pub fn sub(self, b: Self) -> Self {
            Self(f64x2_sub(self.0, b.0))
        }

        #[inline(always)]
        pub fn mul(self, b: Self) -> Self {
            Self(f64x2_mul(self.0, b.0))
        }

        #[inline(always)]
        pub fn div(self, b: Self) -> Self {
            Self(f64x2_div(self.0, b.0))
        }

        #[inline(always)]
        pub fn sqrt(self) -> Self {
            Self(f64x2_sqrt(self.0))
        }

        #[inline(always)]
        pub fn gt_mask(self, b: Self) -> Self {
            Self(f64x2_gt(self.0, b.0))
        }

        #[inline(always)]
        pub fn select(mask: Self, on_true: Self, on_false: Self) -> Self {
            Self(v128_bitselect(on_true.0, on_false.0, mask.0))
        }
    }
}

#[cfg(target_arch = "x86_64")]
mod simd_backend {
    use core::arch::x86_64::*;

    #[derive(Clone, Copy)]
    pub struct F64x2(pub __m128d);

    impl F64x2 {
        #[inline(always)]
        pub fn splat(v: f64) -> Self {
            Self(unsafe { _mm_set1_pd(v) })
        }

        #[inline(always)]
        pub fn from_lanes(a: f64, b: f64) -> Self {
            //_mm_set_pd(hi, lo) coloca a en carril 0 y b en carril 1 igual que _mm_load_pd
            Self(unsafe { _mm_set_pd(b, a) })
        }

        #[inline(always)]
        pub unsafe fn load_aligned(ptr: *const f64) -> Self {
            Self(unsafe { _mm_load_pd(ptr) })
        }

        #[inline(always)]
        pub fn extract(self) -> (f64, f64) {
            let mut out = [0.0_f64; 2];
            unsafe { _mm_storeu_pd(out.as_mut_ptr(), self.0) };
            (out[0], out[1])
        }

        #[inline(always)]
        pub fn add(self, b: Self) -> Self {
            Self(unsafe { _mm_add_pd(self.0, b.0) })
        }

        #[inline(always)]
        pub fn sub(self, b: Self) -> Self {
            Self(unsafe { _mm_sub_pd(self.0, b.0) })
        }

        #[inline(always)]
        pub fn mul(self, b: Self) -> Self {
            Self(unsafe { _mm_mul_pd(self.0, b.0) })
        }

        #[inline(always)]
        pub fn div(self, b: Self) -> Self {
            Self(unsafe { _mm_div_pd(self.0, b.0) })
        }

        #[inline(always)]
        pub fn sqrt(self) -> Self {
            Self(unsafe { _mm_sqrt_pd(self.0) })
        }

        #[inline(always)]
        pub fn gt_mask(self, b: Self) -> Self {
            Self(unsafe { _mm_cmpgt_pd(self.0, b.0) })
        }

        #[inline(always)]
        pub fn select(mask: Self, on_true: Self, on_false: Self) -> Self {
            Self(unsafe {
                _mm_or_pd(_mm_and_pd(mask.0, on_true.0), _mm_andnot_pd(mask.0, on_false.0))
            })
        }
    }
}

#[cfg(any(target_arch = "wasm32", target_arch = "x86_64"))]
#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn eval_pair_simd(
    cx: simd_backend::F64x2,
    cy: simd_backend::F64x2,
    cz: simd_backend::F64x2,
    nx: simd_backend::F64x2,
    ny: simd_backend::F64x2,
    nz: simd_backend::F64x2,
    area: simd_backend::F64x2,
    tw: simd_backend::F64x2,
    k: &PanelLoopConsts,
) -> (
    simd_backend::F64x2,
    simd_backend::F64x2,
    simd_backend::F64x2,
    simd_backend::F64x2,
    simd_backend::F64x2,
    simd_backend::F64x2,
) {
    use simd_backend::F64x2;

    let zero = F64x2::splat(0.0);
    let one = F64x2::splat(1.0);
    let eps_sq = F64x2::splat(TANGENT_NORM_SQ_EPS);

    let dr_x = cx.sub(F64x2::splat(k.cg_x));
    let dr_y = cy.sub(F64x2::splat(k.cg_y));
    let dr_z = cz.sub(F64x2::splat(k.cg_z));

    let wx = F64x2::splat(k.wx);
    let wy = F64x2::splat(k.wy);
    let wz = F64x2::splat(k.wz);

    let wx_r_x = wy.mul(dr_z).sub(wz.mul(dr_y));
    let wx_r_y = wz.mul(dr_x).sub(wx.mul(dr_z));
    let wx_r_z = wx.mul(dr_y).sub(wy.mul(dr_x));

    let vx = F64x2::splat(k.vinc_cg_x).sub(wx_r_x);
    let vy = F64x2::splat(k.vinc_cg_y).sub(wx_r_y);
    let vz = F64x2::splat(k.vinc_cg_z).sub(wx_r_z);

    let v_sq = vx.mul(vx).add(vy.mul(vy)).add(vz.mul(vz));
    let v_valid = v_sq.gt_mask(eps_sq);
    let safe_v_sq = F64x2::select(v_valid, v_sq, one);
    let inv_v = F64x2::select(v_valid, one.div(safe_v_sq.sqrt()), zero);
    let q_i = F64x2::select(v_valid, F64x2::splat(k.half_rho).mul(v_sq), zero);

    let ux = vx.mul(inv_v);
    let uy = vy.mul(inv_v);
    let uz = vz.mul(inv_v);

    let dot = nx.mul(ux).add(ny.mul(uy)).add(nz.mul(uz));
    let neg_dot = zero.sub(dot);
    let is_wind = neg_dot.gt_mask(zero);
    let c = F64x2::select(is_wind, neg_dot, zero);
    let c2 = c.mul(c);

    let omc2_raw = one.sub(c2);
    let omc2 = F64x2::select(omc2_raw.gt_mask(zero), omc2_raw, zero);
    let sin_theta = omc2.sqrt();

    let tw_safe = F64x2::select(tw.gt_mask(one), tw, one);
    let cp_cont = F64x2::splat(k.cp_max).mul(c2);
    let cp_fm = F64x2::splat(k.fm_norm_coeff)
        .mul(c2)
        .add(F64x2::splat(k.fm_therm_coeff).mul(tw_safe.sqrt()).mul(c));
    let ctau_fm = F64x2::splat(k.fm_shear_coeff).mul(c.mul(sin_theta));

    let w_vec = F64x2::splat(k.w_bridge);
    let cp_wind = F64x2::splat(k.one_minus_w).mul(cp_cont).add(w_vec.mul(cp_fm));
    let cp = F64x2::select(is_wind, cp_wind, F64x2::splat(k.cp_base));
    let ctau = F64x2::select(is_wind, w_vec.mul(ctau_fm), zero);

    let tx_raw = ux.sub(dot.mul(nx));
    let ty_raw = uy.sub(dot.mul(ny));
    let tz_raw = uz.sub(dot.mul(nz));
    let t_sq = tx_raw.mul(tx_raw).add(ty_raw.mul(ty_raw)).add(tz_raw.mul(tz_raw));
    let t_valid = t_sq.gt_mask(eps_sq);
    let safe_t_sq = F64x2::select(t_valid, t_sq, one);
    let inv_t = F64x2::select(t_valid, one.div(safe_t_sq.sqrt()), zero);

    let th_x = tx_raw.mul(inv_t);
    let th_y = ty_raw.mul(inv_t);
    let th_z = tz_raw.mul(inv_t);

    let qa = q_i.mul(area);
    let neg_cp = zero.sub(cp);
    let fx = qa.mul(neg_cp.mul(nx).add(ctau.mul(th_x)));
    let fy = qa.mul(neg_cp.mul(ny).add(ctau.mul(th_y)));
    let fz = qa.mul(neg_cp.mul(nz).add(ctau.mul(th_z)));

    let tau_x = dr_y.mul(fz).sub(dr_z.mul(fy));
    let tau_y = dr_z.mul(fx).sub(dr_x.mul(fz));
    let tau_z = dr_x.mul(fy).sub(dr_y.mul(fx));

    (fx, fy, fz, tau_x, tau_y, tau_z)
}

#[cfg(any(target_arch = "wasm32", target_arch = "x86_64"))]
fn evaluate_panels_simd(mesh: &AeroMeshSoa, k: &PanelLoopConsts) -> (Vec3Body, Vec3Body) {
    //padded_count es siempre múltiplo de 8 (bloques de 64 bytes), con área = 0.0 en carriles de relleno
    unsafe {
        evaluate_panel_ptrs_simd::<false>(
            mesh.centroids_x.as_ptr(),
            mesh.centroids_y.as_ptr(),
            mesh.centroids_z.as_ptr(),
            mesh.normals_x.as_ptr(),
            mesh.normals_y.as_ptr(),
            mesh.normals_z.as_ptr(),
            mesh.areas.as_ptr(),
            mesh.wall_temps.as_ptr(),
            core::ptr::null(),
            0xFF,
            mesh.padded_count(),
            k,
        )
    }
}

#[cfg(any(target_arch = "wasm32", target_arch = "x86_64"))]
#[allow(clippy::too_many_arguments)]
unsafe fn evaluate_panel_ptrs_simd<const USE_EXPOSURE: bool>(
    cx_ptr: *const f64,
    cy_ptr: *const f64,
    cz_ptr: *const f64,
    nx_ptr: *const f64,
    ny_ptr: *const f64,
    nz_ptr: *const f64,
    area_ptr: *const f64,
    tw_ptr: *const f64,
    exp_ptr: *const u8,
    active_exposure: u8,
    padded: usize,
    k: &PanelLoopConsts,
) -> (Vec3Body, Vec3Body) {
    use simd_backend::F64x2;

    debug_assert_eq!((cx_ptr as usize) % 16, 0);
    debug_assert_eq!(padded % 4, 0);

    let mut sum_fx = NeumaierSum::default();
    let mut sum_fy = NeumaierSum::default();
    let mut sum_fz = NeumaierSum::default();
    let mut sum_tx = NeumaierSum::default();
    let mut sum_ty = NeumaierSum::default();
    let mut sum_tz = NeumaierSum::default();

    //Procesa 4 paneles simultáneamente por iteración mediante dos pares f64x2 alineados
    let mut i = 0;
    while i < padded {
        let (fx_a, fy_a, fz_a, tx_a, ty_a, tz_a, fx_b, fy_b, fz_b, tx_b, ty_b, tz_b) = unsafe {
            let area_a = if USE_EXPOSURE {
                let e0 = ((active_exposure & *exp_ptr.add(i)) != 0) as u8 as f64;
                let e1 = ((active_exposure & *exp_ptr.add(i + 1)) != 0) as u8 as f64;
                F64x2::load_aligned(area_ptr.add(i)).mul(F64x2::from_lanes(e0, e1))
            } else {
                F64x2::load_aligned(area_ptr.add(i))
            };
            let a = eval_pair_simd(
                F64x2::load_aligned(cx_ptr.add(i)),
                F64x2::load_aligned(cy_ptr.add(i)),
                F64x2::load_aligned(cz_ptr.add(i)),
                F64x2::load_aligned(nx_ptr.add(i)),
                F64x2::load_aligned(ny_ptr.add(i)),
                F64x2::load_aligned(nz_ptr.add(i)),
                area_a,
                F64x2::load_aligned(tw_ptr.add(i)),
                k,
            );
            let j = i + 2;
            let area_b = if USE_EXPOSURE {
                let e2 = ((active_exposure & *exp_ptr.add(j)) != 0) as u8 as f64;
                let e3 = ((active_exposure & *exp_ptr.add(j + 1)) != 0) as u8 as f64;
                F64x2::load_aligned(area_ptr.add(j)).mul(F64x2::from_lanes(e2, e3))
            } else {
                F64x2::load_aligned(area_ptr.add(j))
            };
            let b = eval_pair_simd(
                F64x2::load_aligned(cx_ptr.add(j)),
                F64x2::load_aligned(cy_ptr.add(j)),
                F64x2::load_aligned(cz_ptr.add(j)),
                F64x2::load_aligned(nx_ptr.add(j)),
                F64x2::load_aligned(ny_ptr.add(j)),
                F64x2::load_aligned(nz_ptr.add(j)),
                area_b,
                F64x2::load_aligned(tw_ptr.add(j)),
                k,
            );
            (a.0, a.1, a.2, a.3, a.4, a.5, b.0, b.1, b.2, b.3, b.4, b.5)
        };

        let (fx0, fx1) = fx_a.extract();
        let (fx2, fx3) = fx_b.extract();
        sum_fx.add(fx0);
        sum_fx.add(fx1);
        sum_fx.add(fx2);
        sum_fx.add(fx3);

        let (fy0, fy1) = fy_a.extract();
        let (fy2, fy3) = fy_b.extract();
        sum_fy.add(fy0);
        sum_fy.add(fy1);
        sum_fy.add(fy2);
        sum_fy.add(fy3);

        let (fz0, fz1) = fz_a.extract();
        let (fz2, fz3) = fz_b.extract();
        sum_fz.add(fz0);
        sum_fz.add(fz1);
        sum_fz.add(fz2);
        sum_fz.add(fz3);

        let (tx0, tx1) = tx_a.extract();
        let (tx2, tx3) = tx_b.extract();
        sum_tx.add(tx0);
        sum_tx.add(tx1);
        sum_tx.add(tx2);
        sum_tx.add(tx3);

        let (ty0, ty1) = ty_a.extract();
        let (ty2, ty3) = ty_b.extract();
        sum_ty.add(ty0);
        sum_ty.add(ty1);
        sum_ty.add(ty2);
        sum_ty.add(ty3);

        let (tz0, tz1) = tz_a.extract();
        let (tz2, tz3) = tz_b.extract();
        sum_tz.add(tz0);
        sum_tz.add(tz1);
        sum_tz.add(tz2);
        sum_tz.add(tz3);

        i += 4;
    }

    (
        Vec3Body::new(sum_fx.finish(), sum_fy.finish(), sum_fz.finish()),
        Vec3Body::new(sum_tx.finish(), sum_ty.finish(), sum_tz.finish()),
    )
}

#[cfg(not(any(target_arch = "wasm32", target_arch = "x86_64")))]
fn evaluate_panels_simd(mesh: &AeroMeshSoa, k: &PanelLoopConsts) -> (Vec3Body, Vec3Body) {
    evaluate_panels_scalar(mesh, k)
}

#[cfg(not(any(target_arch = "wasm32", target_arch = "x86_64")))]
#[allow(clippy::too_many_arguments)]
unsafe fn evaluate_panel_ptrs_simd<const USE_EXPOSURE: bool>(
    cx_ptr: *const f64,
    cy_ptr: *const f64,
    cz_ptr: *const f64,
    nx_ptr: *const f64,
    ny_ptr: *const f64,
    nz_ptr: *const f64,
    area_ptr: *const f64,
    tw_ptr: *const f64,
    exp_ptr: *const u8,
    active_exposure: u8,
    padded: usize,
    k: &PanelLoopConsts,
) -> (Vec3Body, Vec3Body) {
    //Seguro: punteros válidos por padded elementos con área 0.0 en carriles de relleno
    unsafe {
        if USE_EXPOSURE {
            evaluate_panel_slice_scalar_masked(
                core::slice::from_raw_parts(cx_ptr, padded),
                core::slice::from_raw_parts(cy_ptr, padded),
                core::slice::from_raw_parts(cz_ptr, padded),
                core::slice::from_raw_parts(nx_ptr, padded),
                core::slice::from_raw_parts(ny_ptr, padded),
                core::slice::from_raw_parts(nz_ptr, padded),
                core::slice::from_raw_parts(area_ptr, padded),
                core::slice::from_raw_parts(tw_ptr, padded),
                core::slice::from_raw_parts(exp_ptr, padded),
                active_exposure,
                k,
            )
        } else {
            evaluate_panel_slice_scalar(
                core::slice::from_raw_parts(cx_ptr, padded),
                core::slice::from_raw_parts(cy_ptr, padded),
                core::slice::from_raw_parts(cz_ptr, padded),
                core::slice::from_raw_parts(nx_ptr, padded),
                core::slice::from_raw_parts(ny_ptr, padded),
                core::slice::from_raw_parts(nz_ptr, padded),
                core::slice::from_raw_parts(area_ptr, padded),
                core::slice::from_raw_parts(tw_ptr, padded),
                k,
            )
        }
    }
}
