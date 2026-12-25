//!Motor aerodinámico y aerotermodinámico en Rust/WASM con Rapier3D f64.

pub mod aero;
pub mod atmosphere;
pub mod config;
pub mod gnc;
pub mod mass;
pub mod math;
pub mod physics;
pub mod propulsion;
pub mod terrain;
pub mod thermal;

use wasm_bindgen::prelude::*;

use crate::aero::mesh_soa::AeroMeshSoa;
use crate::gnc::EdlState;
use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use crate::physics::floating_origin::FloatingOrigin;
use crate::physics::MarsEdlSimulation;
use crate::propulsion::{DRCS_THRUSTER_COUNT, MR80B_ENGINE_COUNT};
use crate::terrain::MarsTerrainDem;
use crate::thermal::ThermalStepOutput;

//Capacidad fija de buffers Zero-Copy compartidos con TypeScript (sin realocaciones en runtime)
pub const MAX_BODIES: usize = 16;
pub const FLOATS_PER_TRANSFORM: usize = 7;
pub const TRANSFORM_BUFFER_LEN: usize = MAX_BODIES * FLOATS_PER_TRANSFORM;

//Slots fijos de cuerpos rígidos en el buffer de transformaciones
pub const BODY_SLOT_PRIMARY: usize = 0;
pub const BODY_SLOT_HEATSHIELD: usize = 1;
pub const BODY_SLOT_CANOPY: usize = 2;
pub const BODY_SLOT_SKYCRANE: usize = 3;
pub const BODY_SLOT_ROVER: usize = 4;
pub const BODY_SLOT_LEFT_ROCKER: usize = 5;
pub const BODY_SLOT_RIGHT_ROCKER: usize = 6;

pub const TELEMETRY_BUFFER_LEN: usize = 32;
pub const MAX_THERMAL_PANELS: usize = 320;
//Por panel: [temperatura_pared_K, profundidad_ablacion_m]
pub const THERMAL_BUFFER_LEN: usize = MAX_THERMAL_PANELS * 2;
pub const INPUT_BUFFER_LEN: usize = 16;
pub const THROTTLE_BUFFER_LEN: usize = MR80B_ENGINE_COUNT;
pub const RCS_BUFFER_LEN: usize = DRCS_THRUSTER_COUNT;
pub const PSI_BUFFER_LEN: usize = 16;
pub const GNC_BUFFER_LEN: usize = 16;

//Índices fijos del buffer de estado GNC (16 f32 = 64 bytes) compartido con TypeScript
pub const GNC_STATE_ID: usize = 0;
pub const GNC_RANGE_TO_TARGET_M: usize = 1;
pub const GNC_CROSS_RANGE_M: usize = 2;
pub const GNC_CMD_BANK_DEG: usize = 3;
pub const GNC_EST_ALT_AGL_M: usize = 4;
pub const GNC_EST_MACH: usize = 5;
pub const GNC_EST_Q_PA: usize = 6;
pub const GNC_TDS_LOCKED: usize = 7;
pub const GNC_TRN_LOCKED: usize = 8;
pub const GNC_TARGET_X_M: usize = 9;
pub const GNC_TARGET_Z_M: usize = 10;
pub const GNC_RCS_FUEL_USED_KG: usize = 11;
pub const GNC_MLE_ACTIVE_COUNT: usize = 12;
pub const GNC_REVERSAL_COUNT: usize = 13;
pub const GNC_BRIDLES_ACTIVE: usize = 14;

//Índices fijos del buffer radial PSI (16 f32 = 64 bytes) compartido con dust_particles.ts
pub const PSI_IMPACT_REL_X: usize = 0;
pub const PSI_IMPACT_REL_Y: usize = 1;
pub const PSI_IMPACT_REL_Z: usize = 2;
pub const PSI_STAG_PA: usize = 3;
pub const PSI_RADIAL_OUTFLOW_M_S: usize = 4;
pub const PSI_DUST_INTENSITY: usize = 5;
pub const PSI_WIND_X_M_S: usize = 6;
pub const PSI_WIND_Z_M_S: usize = 7;
pub const PSI_ACTIVE_HITS: usize = 8;

//Índices fijos del buffer de telemetría Zero-Copy (32 f32 = 128 bytes, alineado a 64 bytes)
pub const TEL_SIM_TIME_S: usize = 0;
pub const TEL_ALTITUDE_AGL_M: usize = 1;
pub const TEL_ALTITUDE_MOLA_M: usize = 2;
pub const TEL_REL_SPEED_M_S: usize = 3;
pub const TEL_HORIZ_SPEED_M_S: usize = 4;
pub const TEL_VERT_SPEED_M_S: usize = 5;
pub const TEL_MACH: usize = 6;
pub const TEL_DYNAMIC_PRESSURE_PA: usize = 7;
pub const TEL_KNUDSEN: usize = 8;
pub const TEL_G_LOAD: usize = 9;
pub const TEL_TILT_DEG: usize = 10;
pub const TEL_GRAVITY_M_S2: usize = 11;
pub const TEL_STAG_HEAT_FLUX_W_M2: usize = 12;
pub const TEL_MAX_WALL_TEMP_K: usize = 13;
pub const TEL_SHOCK_STANDOFF_M: usize = 14;
pub const TEL_RF_BLACKOUT: usize = 15;
pub const TEL_ACTIVE_BODIES: usize = 16;
pub const TEL_ORIGIN_SHIFTS: usize = 17;
pub const TEL_SHOCK_TEMP_K: usize = 18;
pub const TEL_LOG10_NE: usize = 19;
pub const TEL_PARACHUTE_TENSION_N: usize = 20;
pub const TEL_BRIDLE_TENSION_N: usize = 21;
pub const TEL_PSI_STAG_PA: usize = 22;
pub const TEL_PSI_RADIAL_OUTFLOW_M_S: usize = 23;
pub const TEL_PSI_DUST_INTENSITY: usize = 24;
pub const TEL_TOTAL_THRUST_N: usize = 25;
pub const TEL_FUEL_REMAINING_KG: usize = 26;
pub const TEL_BODY_MASK: usize = 27;
pub const TEL_EDL_PHASE: usize = 28;
pub const TEL_VEL_DIR_X: usize = 29;
pub const TEL_VEL_DIR_Y: usize = 30;
pub const TEL_VEL_DIR_Z: usize = 31;

//Índices fijos del buffer de entradas de usuario Zero-Copy
pub const IN_BANK_ANGLE_RAD: usize = 0;
pub const IN_MANUAL_BANK_FLAG: usize = 1;
pub const IN_TIME_SCALE: usize = 2;
pub const IN_AUTO_SEQUENCE: usize = 3;

//Los 11 estados físicos de la máquina de estados Mars 2020 reportados en TEL_EDL_PHASE
pub const EDL_PHASE_EXOATM_PREP: f32 = 0.0;
pub const EDL_PHASE_ENTRY: f32 = 1.0;
pub const EDL_PHASE_SUFR: f32 = 2.0;
pub const EDL_PHASE_PARACHUTE: f32 = 3.0;
pub const EDL_PHASE_HEATSHIELD_SEP: f32 = 4.0;
pub const EDL_PHASE_RADAR_TRN: f32 = 5.0;
pub const EDL_PHASE_BACKSHELL_SEP_BAM: f32 = 6.0;
pub const EDL_PHASE_POWERED_APPROACH: f32 = 7.0;
pub const EDL_PHASE_CONST_VEL_DECEL: f32 = 8.0;
pub const EDL_PHASE_SKYCRANE: f32 = 9.0;
pub const EDL_PHASE_TOUCHDOWN: f32 = 10.0;

#[repr(C, align(64))]
struct AlignedBuffer<const N: usize>([f32; N]);

impl<const N: usize> AlignedBuffer<N> {
    #[inline]
    const fn zeroed() -> Self {
        Self([0.0; N])
    }
}

//Instancia principal del motor EDL con buffers alineados a 64 bytes expuestos por puntero a JS
#[wasm_bindgen]
pub struct AeroEngine {
    sim: Option<MarsEdlSimulation>,
    floating_origin: FloatingOrigin,
    sim_time_s: f64,
    active_bodies: usize,
    edl_phase: f32,
    transforms: AlignedBuffer<TRANSFORM_BUFFER_LEN>,
    telemetry: AlignedBuffer<TELEMETRY_BUFFER_LEN>,
    thermal: AlignedBuffer<THERMAL_BUFFER_LEN>,
    inputs: AlignedBuffer<INPUT_BUFFER_LEN>,
    commanded_throttle: AlignedBuffer<THROTTLE_BUFFER_LEN>,
    rcs_thrusters: AlignedBuffer<RCS_BUFFER_LEN>,
    psi_field: AlignedBuffer<PSI_BUFFER_LEN>,
    gnc_state: AlignedBuffer<GNC_BUFFER_LEN>,
}

#[wasm_bindgen]
impl AeroEngine {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        let mut engine = Self {
            sim: None,
            floating_origin: FloatingOrigin::with_default_threshold(Vec3Local::zero()),
            sim_time_s: 0.0,
            active_bodies: 0,
            edl_phase: EDL_PHASE_EXOATM_PREP,
            transforms: AlignedBuffer::zeroed(),
            telemetry: AlignedBuffer::zeroed(),
            thermal: AlignedBuffer::zeroed(),
            inputs: AlignedBuffer::zeroed(),
            commanded_throttle: AlignedBuffer::zeroed(),
            rcs_thrusters: AlignedBuffer::zeroed(),
            psi_field: AlignedBuffer::zeroed(),
            gnc_state: AlignedBuffer::zeroed(),
        };
        //Inicializa cuaterniones identidad y parámetros por defecto del buffer de entrada
        for i in 0..MAX_BODIES {
            engine.transforms.0[i * FLOATS_PER_TRANSFORM + 6] = 1.0;
        }
        engine.inputs.0[IN_TIME_SCALE] = 1.0;
        engine.inputs.0[IN_AUTO_SEQUENCE] = 1.0;
        engine
    }

    pub fn transform_buffer_ptr(&self) -> *const f32 {
        self.transforms.0.as_ptr()
    }

    pub fn transform_buffer_len(&self) -> usize {
        TRANSFORM_BUFFER_LEN
    }

    pub fn telemetry_buffer_ptr(&self) -> *const f32 {
        self.telemetry.0.as_ptr()
    }

    pub fn telemetry_buffer_len(&self) -> usize {
        TELEMETRY_BUFFER_LEN
    }

    pub fn thermal_buffer_ptr(&self) -> *const f32 {
        self.thermal.0.as_ptr()
    }

    pub fn thermal_buffer_len(&self) -> usize {
        THERMAL_BUFFER_LEN
    }

    pub fn input_buffer_ptr(&mut self) -> *mut f32 {
        self.inputs.0.as_mut_ptr()
    }

    pub fn input_buffer_len(&self) -> usize {
        INPUT_BUFFER_LEN
    }

    pub fn commanded_throttle_buffer_ptr(&self) -> *const f32 {
        self.commanded_throttle.0.as_ptr()
    }

    pub fn commanded_throttle_buffer_len(&self) -> usize {
        THROTTLE_BUFFER_LEN
    }

    pub fn rcs_buffer_ptr(&self) -> *const f32 {
        self.rcs_thrusters.0.as_ptr()
    }

    pub fn rcs_buffer_len(&self) -> usize {
        RCS_BUFFER_LEN
    }

    pub fn psi_buffer_ptr(&self) -> *const f32 {
        self.psi_field.0.as_ptr()
    }

    pub fn psi_buffer_len(&self) -> usize {
        PSI_BUFFER_LEN
    }

    pub fn gnc_buffer_ptr(&self) -> *const f32 {
        self.gnc_state.0.as_ptr()
    }

    pub fn gnc_buffer_len(&self) -> usize {
        GNC_BUFFER_LEN
    }

    pub fn origin_x_f64(&self) -> f64 {
        self.active_floating_origin().origin().x()
    }

    pub fn origin_y_f64(&self) -> f64 {
        self.active_floating_origin().origin().y()
    }

    pub fn origin_z_f64(&self) -> f64 {
        self.active_floating_origin().origin().z()
    }

    pub fn craft_world_x_f64(&self) -> f64 {
        self.sim
            .as_ref()
            .map_or(self.floating_origin.origin().x(), |s| s.tracked_world_pos().x())
    }

    pub fn craft_world_y_f64(&self) -> f64 {
        self.sim
            .as_ref()
            .map_or(self.floating_origin.origin().y(), |s| s.tracked_world_pos().y())
    }

    pub fn craft_world_z_f64(&self) -> f64 {
        self.sim
            .as_ref()
            .map_or(self.floating_origin.origin().z(), |s| s.tracked_world_pos().z())
    }

    pub fn origin_shift_count(&self) -> u32 {
        self.active_floating_origin().shift_count() as u32
    }

    pub fn sim_time_s(&self) -> f64 {
        self.sim_time_s
    }

    //Inicializa la misión autónoma completa Mars 2020 desde Entry Interface (r_EI=3,522,200 m, ~630 km)
    pub fn reset_mars2020_entry(&mut self, seed: u32) {
        let mut sim = MarsEdlSimulation::new(seed as u64);
        //Parche HeightField de alta resolución (10 m/celda) que se recentra dinámicamente + colisión global
        let dem = MarsTerrainDem::jezero_default();
        sim.attach_terrain(dem);

        sim.spawn_mars2020_autonomous_edl(seed as u64, [1_200.0, -650.0], 1.0);
        let pos_init = sim.tracked_world_pos();
        sim.floating_origin.reset(pos_init);

        self.sim = Some(sim);
        self.floating_origin.reset(pos_init);
        self.sim_time_s = 0.0;
        self.edl_phase = EdlState::ExoatmPrep.as_f32();
        self.clear_thermal_buffer();
        self.sync_simulation_to_buffers();
    }

    //Inicializa directamente la fase terminal Skycrane + 8 MR-80B + 3 bridas de 7.6 m + Rover a 18 m AGL
    pub fn reset_skycrane_landing(&mut self, seed: u32) {
        let mut sim = MarsEdlSimulation::new(seed as u64);
        let dem = MarsTerrainDem::flat_regolith(600.0, 48);
        sim.attach_terrain(dem);

        let start_pos = Vec3Local::new(0.0, 18.0, 0.0);
        sim.spawn_skycrane_and_rover(start_pos, Vec3Local::new(0.0, -0.75, 0.0));
        sim.floating_origin.reset(start_pos);

        self.sim = Some(sim);
        self.floating_origin.reset(start_pos);
        self.sim_time_s = 0.0;
        self.edl_phase = EDL_PHASE_SKYCRANE;
        self.clear_thermal_buffer();
        self.sync_simulation_to_buffers();
    }

    //Dispara manualmente el mortero del paracaídas DGB si la cápsula primaria está activa
    pub fn deploy_parachute(&mut self) -> bool {
        let Some(sim) = self.sim.as_mut() else {
            return false;
        };
        if sim.parachute.is_deployed() || sim.primary_index.is_none() {
            return false;
        }
        if sim.deploy_parachute().is_some() {
            self.edl_phase = EDL_PHASE_PARACHUTE;
            self.sync_simulation_to_buffers();
            true
        } else {
            false
        }
    }

    //Eyecta manualmente el escudo térmico (770 N*s)
    pub fn eject_heatshield(&mut self) -> bool {
        let Some(sim) = self.sim.as_mut() else {
            return false;
        };
        if sim.heatshield_index.is_some() || sim.primary_index.is_none() {
            return false;
        }
        if sim.eject_heatshield().is_some() {
            self.edl_phase = EDL_PHASE_HEATSHIELD_SEP;
            self.sync_simulation_to_buffers();
            true
        } else {
            false
        }
    }

    //Transiciona a la fase motorizada Skycrane sobre la superficie de Jezero
    pub fn trigger_skycrane_phase(&mut self) {
        let seed = (self.sim_time_s * 1_000.0) as u32 ^ 0x5C7C_2020;
        self.reset_skycrane_landing(seed);
    }

    //Avanza el motor físico (sin asignaciones en estado estacionario) y actualiza buffers Zero-Copy
    pub fn step(&mut self, dt_seconds: f64) {
        let clamped_dt = dt_seconds.clamp(0.0, 0.1);
        let time_scale = (self.inputs.0[IN_TIME_SCALE] as f64).clamp(0.0, 30.0);
        let effective_dt = clamped_dt * if time_scale > 0.0 { time_scale } else { 1.0 };

        if self.sim.is_none() {
            self.sim_time_s += clamped_dt;
            self.telemetry.0[TEL_SIM_TIME_S] = self.sim_time_s as f32;
            self.telemetry.0[TEL_ACTIVE_BODIES] = self.active_bodies as f32;
            self.telemetry.0[TEL_ORIGIN_SHIFTS] = self.floating_origin.shift_count() as f32;
            return;
        }

        let manual_bank = self.inputs.0[IN_MANUAL_BANK_FLAG] > 0.5;
        let bank_cmd = self.inputs.0[IN_BANK_ANGLE_RAD] as f64;
        let auto_seq = self.inputs.0[IN_AUTO_SEQUENCE] > 0.5;

        if let Some(sim) = self.sim.as_mut() {
            if let Some(gnc) = sim.gnc.as_mut() {
                gnc.manual_bank_override_rad = manual_bank.then_some(bank_cmd);
            } else if manual_bank {
                sim.target_bank_angle_rad = Some(bank_cmd);
            } else if auto_seq && sim.primary_index.is_some() && !sim.parachute.is_deployed() {
                if sim.summary.speed_m_s > 0.0 && sim.summary.speed_m_s < 2_800.0 {
                    sim.target_bank_angle_rad = Some(25.0_f64.to_radians());
                }
            }

            //Subdivide pasos acelerados en tramos de <= 0.1 s para mantener estabilidad del acumulador
            let mut rem = effective_dt;
            while rem > 1e-9 {
                let chunk = rem.min(0.1);
                sim.step(chunk);
                rem -= chunk;
            }

            self.sim_time_s = sim.summary.sim_time_s;

            if let Some(gnc) = sim.gnc.as_ref() {
                self.edl_phase = gnc.state.as_f32();
            } else if sim.flyaway_active {
                self.edl_phase = EDL_PHASE_TOUCHDOWN;
            }
        }

        self.sync_simulation_to_buffers();
    }
}

impl Default for AeroEngine {
    fn default() -> Self {
        Self::new()
    }
}

impl AeroEngine {
    #[inline]
    fn active_floating_origin(&self) -> &FloatingOrigin {
        match &self.sim {
            Some(s) => &s.floating_origin,
            None => &self.floating_origin,
        }
    }

    fn clear_thermal_buffer(&mut self) {
        self.thermal.0.fill(0.0);
    }

    #[inline]
    fn write_slot_from_origin(
        transforms: &mut [f32; TRANSFORM_BUFFER_LEN],
        origin: &FloatingOrigin,
        slot: usize,
        world_pos: Vec3Local,
        orientation: QuatBodyToLocal,
    ) {
        if slot >= MAX_BODIES {
            return;
        }
        let rel = origin.to_relative_f32(world_pos);
        let q = orientation.to_xyzw_f32();
        let base = slot * FLOATS_PER_TRANSFORM;
        transforms[base] = rel[0];
        transforms[base + 1] = rel[1];
        transforms[base + 2] = rel[2];
        transforms[base + 3] = q[0];
        transforms[base + 4] = q[1];
        transforms[base + 5] = q[2];
        transforms[base + 6] = q[3];
    }

    //Sincroniza transformaciones relativas, telemetría, plasma y PSI en los buffers estáticos Zero-Copy
    fn sync_simulation_to_buffers(&mut self) {
        let Some(sim) = self.sim.as_ref() else {
            return;
        };

        let origin = &sim.floating_origin;
        let mut mask: u32 = 0;
        let mut count: usize = 0;

        if let Some(p_idx) = sim.primary_index {
            let h = sim.aero_bodies[p_idx].handle;
            let pos = Vec3Local::from_glam(sim.world.bodies[h].translation());
            let rot = QuatBodyToLocal::from_glam(*sim.world.bodies[h].rotation());
            Self::write_slot_from_origin(&mut self.transforms.0, origin, BODY_SLOT_PRIMARY, pos, rot);
            mask |= 1 << BODY_SLOT_PRIMARY;
            count += 1;

            //Actualiza temperaturas de pared y ablación del escudo térmico sin asignaciones
            let mesh = &sim.aero_bodies[p_idx].mesh;
            let n_panels = mesh.panel_count().min(MAX_THERMAL_PANELS);
            let temps = mesh.wall_temps.as_slice();
            let depths = mesh.ablation_depths.as_slice();
            for i in 0..n_panels {
                let base = i * 2;
                self.thermal.0[base] = temps[i] as f32;
                self.thermal.0[base + 1] = depths[i] as f32;
            }
        }

        if let Some(hs_idx) = sim.heatshield_index {
            let h = sim.aero_bodies[hs_idx].handle;
            let pos = Vec3Local::from_glam(sim.world.bodies[h].translation());
            let rot = QuatBodyToLocal::from_glam(*sim.world.bodies[h].rotation());
            Self::write_slot_from_origin(&mut self.transforms.0, origin, BODY_SLOT_HEATSHIELD, pos, rot);
            mask |= 1 << BODY_SLOT_HEATSHIELD;
            count += 1;
        }

        if let Some(ch) = sim.canopy_handle {
            let pos = Vec3Local::from_glam(sim.world.bodies[ch].translation());
            let rot = QuatBodyToLocal::from_glam(*sim.world.bodies[ch].rotation());
            Self::write_slot_from_origin(&mut self.transforms.0, origin, BODY_SLOT_CANOPY, pos, rot);
            mask |= 1 << BODY_SLOT_CANOPY;
            count += 1;
        }

        if let Some(sc_h) = sim.skycrane_handle {
            let pos = Vec3Local::from_glam(sim.world.bodies[sc_h].translation());
            let rot = QuatBodyToLocal::from_glam(*sim.world.bodies[sc_h].rotation());
            Self::write_slot_from_origin(&mut self.transforms.0, origin, BODY_SLOT_SKYCRANE, pos, rot);
            mask |= 1 << BODY_SLOT_SKYCRANE;
            count += 1;

            //Mientras el Rover permanece estibado bajo el Skycrane (BAM / Powered Approach), exporta su pose acoplada
            if sim.skycrane_stowed_rover && sim.rover.is_none() {
                let stowed_pos = pos + rot.body_to_local(Vec3Body::new(0.0, -0.95, 0.0));
                Self::write_slot_from_origin(
                    &mut self.transforms.0,
                    origin,
                    BODY_SLOT_ROVER,
                    stowed_pos,
                    rot,
                );
                mask |= 1 << BODY_SLOT_ROVER;
                count += 1;
            }
        }

        if let Some(rover) = &sim.rover {
            let rh = rover.chassis_handle;
            let r_pos = Vec3Local::from_glam(sim.world.bodies[rh].translation());
            let r_rot = QuatBodyToLocal::from_glam(*sim.world.bodies[rh].rotation());
            Self::write_slot_from_origin(&mut self.transforms.0, origin, BODY_SLOT_ROVER, r_pos, r_rot);
            mask |= 1 << BODY_SLOT_ROVER;
            count += 1;

            let lh = rover.left_rocker_handle;
            let l_pos = Vec3Local::from_glam(sim.world.bodies[lh].translation());
            let l_rot = QuatBodyToLocal::from_glam(*sim.world.bodies[lh].rotation());
            Self::write_slot_from_origin(&mut self.transforms.0, origin, BODY_SLOT_LEFT_ROCKER, l_pos, l_rot);
            mask |= 1 << BODY_SLOT_LEFT_ROCKER;
            count += 1;

            let rrh = rover.right_rocker_handle;
            let rr_pos = Vec3Local::from_glam(sim.world.bodies[rrh].translation());
            let rr_rot = QuatBodyToLocal::from_glam(*sim.world.bodies[rrh].rotation());
            Self::write_slot_from_origin(&mut self.transforms.0, origin, BODY_SLOT_RIGHT_ROCKER, rr_pos, rr_rot);
            mask |= 1 << BODY_SLOT_RIGHT_ROCKER;
            count += 1;
        }

        let (pool_mask, _) = sim.ejection_pool.write_active_transforms(
            &sim.world,
            origin,
            &mut self.transforms.0,
            FLOATS_PER_TRANSFORM,
            MAX_BODIES,
        );
        let new_pool_bits = pool_mask & !mask;
        mask |= pool_mask;
        count += new_pool_bits.count_ones() as usize;

        //Exporta commanded_throttle[8] en Zero-Copy para el GNC y renderizado de plumas MR-80B
        if let Some(prop) = &sim.skycrane_propulsion {
            for i in 0..THROTTLE_BUFFER_LEN {
                self.commanded_throttle.0[i] = prop.commanded_throttle[i] as f32;
            }
        } else {
            self.commanded_throttle.0.fill(0.0);
        }

        if !sim.backshell_separated {
            self.rcs_thrusters.0 = sim.rcs.thruster_duties();
        } else {
            self.rcs_thrusters.0.fill(0.0);
        }

        //Exporta campo radial PSI y viento vivo en Zero-Copy para dust_particles.ts
        let psi = &sim.psi_state;
        let psi_rel = origin.to_relative_f32(psi.centroid_impact_local);
        let p = &mut self.psi_field.0;
        p[PSI_IMPACT_REL_X] = psi_rel[0];
        p[PSI_IMPACT_REL_Y] = psi_rel[1];
        p[PSI_IMPACT_REL_Z] = psi_rel[2];
        p[PSI_STAG_PA] = psi.combined_stagnation_pressure_pa as f32;
        p[PSI_RADIAL_OUTFLOW_M_S] = psi.max_radial_outflow_m_s as f32;
        p[PSI_DUST_INTENSITY] = psi.dust_intensity as f32;
        p[PSI_WIND_X_M_S] = sim.summary.wind_x_m_s as f32;
        p[PSI_WIND_Z_M_S] = sim.summary.wind_z_m_s as f32;
        p[PSI_ACTIVE_HITS] = psi.active_hit_count as f32;

        //Exporta telemetría de la computadora de vuelo autónoma GNC en Zero-Copy
        let bridles_on = sim.bridles.as_ref().is_some_and(|b| b.is_active());
        let g = &mut self.gnc_state.0;
        if let Some(gnc) = &sim.gnc {
            let gt = &gnc.telemetry;
            g[GNC_STATE_ID] = gt.state.as_f32();
            g[GNC_RANGE_TO_TARGET_M] = gt.range_to_target_m as f32;
            g[GNC_CROSS_RANGE_M] = gt.cross_range_m as f32;
            g[GNC_CMD_BANK_DEG] = gt.commanded_bank_deg as f32;
            g[GNC_EST_ALT_AGL_M] = gt.est_alt_agl_m as f32;
            g[GNC_EST_MACH] = gt.est_mach as f32;
            g[GNC_EST_Q_PA] = gt.est_q_pa as f32;
            g[GNC_TDS_LOCKED] = if gt.tds_locked { 1.0 } else { 0.0 };
            g[GNC_TRN_LOCKED] = if gt.trn_locked { 1.0 } else { 0.0 };
            g[GNC_TARGET_X_M] = gt.selected_target_x_m as f32;
            g[GNC_TARGET_Z_M] = gt.selected_target_z_m as f32;
            g[GNC_RCS_FUEL_USED_KG] = sim.rcs.propellant_used_kg as f32;
            g[GNC_MLE_ACTIVE_COUNT] = gt.mle_active_count as f32;
            g[GNC_REVERSAL_COUNT] = gt.reversal_count as f32;
            g[GNC_BRIDLES_ACTIVE] = if bridles_on { 1.0 } else { 0.0 };
        } else {
            g.fill(0.0);
            g[GNC_STATE_ID] = self.edl_phase;
            g[GNC_BRIDLES_ACTIVE] = if bridles_on { 1.0 } else { 0.0 };
        }

        self.active_bodies = count;

        let s = &sim.summary;
        let t = &mut self.telemetry.0;
        t[TEL_SIM_TIME_S] = s.sim_time_s as f32;
        t[TEL_ALTITUDE_AGL_M] = s.altitude_agl_m as f32;
        t[TEL_ALTITUDE_MOLA_M] = s.altitude_mola_m as f32;
        t[TEL_REL_SPEED_M_S] = s.speed_m_s as f32;
        t[TEL_HORIZ_SPEED_M_S] = s.horiz_speed_m_s as f32;
        t[TEL_VERT_SPEED_M_S] = s.vert_speed_m_s as f32;
        t[TEL_MACH] = s.mach as f32;
        t[TEL_DYNAMIC_PRESSURE_PA] = s.dynamic_pressure_pa as f32;
        t[TEL_KNUDSEN] = s.knudsen as f32;
        t[TEL_G_LOAD] = s.sensed_g_load as f32;
        t[TEL_TILT_DEG] = s.tilt_deg as f32;
        t[TEL_GRAVITY_M_S2] = s.gravity_m_s2 as f32;
        t[TEL_STAG_HEAT_FLUX_W_M2] = s.stag_heat_flux_w_m2 as f32;
        t[TEL_MAX_WALL_TEMP_K] = s.max_wall_temp_k as f32;
        t[TEL_SHOCK_STANDOFF_M] = s.shock_standoff_m as f32;
        t[TEL_RF_BLACKOUT] = if s.rf_blackout { 1.0 } else { 0.0 };
        t[TEL_ACTIVE_BODIES] = count as f32;
        t[TEL_ORIGIN_SHIFTS] = origin.shift_count() as f32;
        t[TEL_SHOCK_TEMP_K] = s.shock_temp_k as f32;
        t[TEL_LOG10_NE] = s.log10_electron_density as f32;
        t[TEL_PARACHUTE_TENSION_N] = s.parachute_tension_n as f32;
        t[TEL_BRIDLE_TENSION_N] = s.bridle_tension_n as f32;
        t[TEL_PSI_STAG_PA] = s.psi_stagnation_pressure_pa as f32;
        t[TEL_PSI_RADIAL_OUTFLOW_M_S] = s.psi_radial_outflow_m_s as f32;
        t[TEL_PSI_DUST_INTENSITY] = s.psi_dust_intensity as f32;
        t[TEL_TOTAL_THRUST_N] = s.total_thrust_n as f32;
        t[TEL_FUEL_REMAINING_KG] = s.fuel_remaining_kg as f32;
        t[TEL_BODY_MASK] = mask as f32;
        t[TEL_EDL_PHASE] = self.edl_phase;
        t[TEL_VEL_DIR_X] = s.vel_dir_x as f32;
        t[TEL_VEL_DIR_Y] = s.vel_dir_y as f32;
        t[TEL_VEL_DIR_Z] = s.vel_dir_z as f32;
    }

    //Escribe la transformación relativa de un cuerpo rígido en el buffer Zero-Copy
    #[inline]
    pub fn write_body_transform(
        &mut self,
        body_index: usize,
        world_pos: Vec3Local,
        orientation: QuatBodyToLocal,
    ) {
        if body_index >= MAX_BODIES {
            return;
        }
        Self::write_slot_from_origin(
            &mut self.transforms.0,
            &self.floating_origin,
            body_index,
            world_pos,
            orientation,
        );
        if body_index + 1 > self.active_bodies {
            self.active_bodies = body_index + 1;
        }
    }

    #[inline]
    pub fn floating_origin_mut(&mut self) -> &mut FloatingOrigin {
        &mut self.floating_origin
    }

    #[inline]
    pub fn telemetry_slice(&self) -> &[f32; TELEMETRY_BUFFER_LEN] {
        &self.telemetry.0
    }

    #[inline]
    pub fn transform_slice(&self) -> &[f32; TRANSFORM_BUFFER_LEN] {
        &self.transforms.0
    }

    #[inline]
    pub fn thermal_slice(&self) -> &[f32; THERMAL_BUFFER_LEN] {
        &self.thermal.0
    }

    #[inline]
    pub fn commanded_throttle_slice(&self) -> &[f32; THROTTLE_BUFFER_LEN] {
        &self.commanded_throttle.0
    }

    #[inline]
    pub fn psi_slice(&self) -> &[f32; PSI_BUFFER_LEN] {
        &self.psi_field.0
    }

    //Copia temperaturas de pared, ablación y métricas de plasma a los buffers Zero-Copy sin asignaciones
    #[inline]
    pub fn write_thermal_state(&mut self, mesh: &AeroMeshSoa, out: &ThermalStepOutput) {
        let count = mesh.panel_count().min(MAX_THERMAL_PANELS);
        let temps = mesh.wall_temps.as_slice();
        let depths = mesh.ablation_depths.as_slice();
        for i in 0..count {
            let base = i * 2;
            self.thermal.0[base] = temps[i] as f32;
            self.thermal.0[base + 1] = depths[i] as f32;
        }

        self.telemetry.0[TEL_STAG_HEAT_FLUX_W_M2] = out.stagnation_conv_flux_w_m2 as f32;
        self.telemetry.0[TEL_MAX_WALL_TEMP_K] = out.max_wall_temp_k as f32;
        self.telemetry.0[TEL_SHOCK_STANDOFF_M] = out.plasma.shock_standoff_m as f32;
        self.telemetry.0[TEL_RF_BLACKOUT] = if out.plasma.rf_blackout { 1.0 } else { 0.0 };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zero_copy_buffers_are_64_byte_aligned_and_update_cleanly() {
        let mut engine = AeroEngine::new();
        assert_eq!((engine.transform_buffer_ptr() as usize) % 64, 0);
        assert_eq!((engine.telemetry_buffer_ptr() as usize) % 64, 0);
        assert_eq!((engine.thermal_buffer_ptr() as usize) % 64, 0);
        assert_eq!((engine.input_buffer_ptr() as usize) % 64, 0);
        assert_eq!((engine.commanded_throttle_buffer_ptr() as usize) % 64, 0);
        assert_eq!((engine.psi_buffer_ptr() as usize) % 64, 0);
        assert_eq!((engine.gnc_buffer_ptr() as usize) % 64, 0);

        engine
            .floating_origin_mut()
            .reset(Vec3Local::new(0.0, 125_000.0, 0.0));
        engine.write_body_transform(
            0,
            Vec3Local::new(1.25, 125_002.5, -3.5),
            QuatBodyToLocal::identity(),
        );
        engine.step(1.0 / 120.0);

        let tf = engine.transform_slice();
        assert!((tf[0] - 1.25).abs() < 1e-6);
        assert!((tf[1] - 2.5).abs() < 1e-6);
        assert!((tf[2] + 3.5).abs() < 1e-6);
        assert!((tf[6] - 1.0).abs() < 1e-6);
        assert!((engine.telemetry_slice()[TEL_SIM_TIME_S] - (1.0 / 120.0) as f32).abs() < 1e-6);
    }

    #[test]
    fn wasm_engine_exports_entry_and_skycrane_psi_to_zero_copy_buffers() {
        let mut engine = AeroEngine::new();
        engine.reset_mars2020_entry(2021_0218);
        for _ in 0..30 {
            engine.step(1.0 / 60.0);
        }
        let tel = engine.telemetry_slice();
        assert!(tel[TEL_ALTITUDE_MOLA_M] > 120_000.0);
        assert!(tel[TEL_REL_SPEED_M_S] > 5_000.0);
        assert!(tel[TEL_MACH] > 20.0);
        assert_eq!(tel[TEL_BODY_MASK] as u32 & (1 << BODY_SLOT_PRIMARY), 1);

        engine.reset_skycrane_landing(42);
        for _ in 0..30 {
            engine.step(1.0 / 60.0);
        }
        let tel_sc = engine.telemetry_slice();
        assert!(tel_sc[TEL_TOTAL_THRUST_N] > 5_000.0);
        assert!(tel_sc[TEL_PSI_RADIAL_OUTFLOW_M_S] > 1.0);
        assert!(tel_sc[TEL_BRIDLE_TENSION_N] > 0.0);

        let thr = engine.commanded_throttle_slice();
        assert!(thr.iter().all(|&u| u > 0.1 && u <= 1.0));
        let psi = engine.psi_slice();
        assert_eq!(psi[PSI_ACTIVE_HITS] as u32, 8);
        assert!(psi[PSI_RADIAL_OUTFLOW_M_S] > 1.0);
        assert!(psi[PSI_STAG_PA] > 0.0);
    }
}
