//Física pasiva unilateral de los 3 cables de carga (bridles) de 7.6 m y cabrestante del Skycrane (sin lógica GNC).

use crate::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};

pub const BRIDLE_COUNT: usize = 3;
pub const BRIDLE_MAX_LENGTH_M: f64 = 7.6;
pub const BRIDLE_INITIAL_LENGTH_M: f64 = 0.30;
pub const BRIDLE_PAYOUT_RATE_M_S: f64 = 0.95;

//Rigidez axial y amortiguamiento interno de cada brida de nylon trenzado
const BRIDLE_STIFFNESS_N_M: f64 = 9.5e4;
const BRIDLE_DAMPING_N_S_M: f64 = 6.2e3;

#[derive(Debug, Clone, Copy)]
pub struct BridleAnchorForces {
    pub skycrane_anchors_local: [Vec3Local; BRIDLE_COUNT],
    pub rover_anchors_local: [Vec3Local; BRIDLE_COUNT],
    pub forces_on_rover_local: [Vec3Local; BRIDLE_COUNT],
    pub tensions_n: [f64; BRIDLE_COUNT],
    pub total_tension_n: f64,
    pub deployed_length_m: f64,
    pub is_severed: bool,
}

#[derive(Debug, Clone)]
pub struct SkycraneBridleSystem {
    sky_anchors_body: [Vec3Body; BRIDLE_COUNT],
    rover_anchors_body: [Vec3Body; BRIDLE_COUNT],
    deployed_length_m: f64,
    payout_rate_m_s: f64,
    active: bool,
    severed: bool,
}

impl SkycraneBridleSystem {
    //Configuración triangular real entre los tambores del Skycrane y la cubierta superior del Rover
    pub fn mars2020() -> Self {
        let sky_anchors_body = [
            Vec3Body::new(0.0, -0.45, 0.58),
            Vec3Body::new(-0.52, -0.45, -0.38),
            Vec3Body::new(0.52, -0.45, -0.38),
        ];
        let rover_anchors_body = [
            Vec3Body::new(0.0, 0.52, 0.58),
            Vec3Body::new(-0.52, 0.52, -0.38),
            Vec3Body::new(0.52, 0.52, -0.38),
        ];
        Self {
            sky_anchors_body,
            rover_anchors_body,
            deployed_length_m: BRIDLE_INITIAL_LENGTH_M,
            payout_rate_m_s: BRIDLE_PAYOUT_RATE_M_S,
            active: false,
            severed: false,
        }
    }

    pub fn activate(&mut self, initial_length_m: f64) {
        self.active = true;
        self.severed = false;
        self.deployed_length_m = initial_length_m.clamp(0.1, BRIDLE_MAX_LENGTH_M);
    }

    //Acciona las guillotinas pirotécnicas por orden explícita del detector de Touchdown del GNC
    #[inline]
    pub fn cut_pyrotechnic(&mut self) {
        self.severed = true;
        self.active = false;
    }

    #[inline]
    pub fn is_active(&self) -> bool {
        self.active && !self.severed
    }

    #[inline]
    pub fn is_severed(&self) -> bool {
        self.severed
    }

    #[inline]
    pub fn deployed_length_m(&self) -> f64 {
        self.deployed_length_m
    }

    #[inline]
    pub fn is_fully_deployed(&self) -> bool {
        self.deployed_length_m >= BRIDLE_MAX_LENGTH_M - 0.15
    }

    #[inline]
    pub fn set_payout_rate_m_s(&mut self, rate_m_s: f64) {
        self.payout_rate_m_s = rate_m_s.max(0.0);
    }

    //Evalúa exclusivamente la mecánica pasiva solo-tracción de las 3 bridas y el desenrollado del cabrestante
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        sky_pos_local: Vec3Local,
        sky_rot: QuatBodyToLocal,
        sky_linvel_local: Vec3Local,
        sky_angvel_local: Vec3Local,
        rover_pos_local: Vec3Local,
        rover_rot: QuatBodyToLocal,
        rover_linvel_local: Vec3Local,
        rover_angvel_local: Vec3Local,
        dt_s: f64,
    ) -> BridleAnchorForces {
        let mut sky_pts = [sky_pos_local; BRIDLE_COUNT];
        let mut rov_pts = [rover_pos_local; BRIDLE_COUNT];
        for i in 0..BRIDLE_COUNT {
            sky_pts[i] = sky_pos_local + sky_rot.body_to_local(self.sky_anchors_body[i]);
            rov_pts[i] = rover_pos_local + rover_rot.body_to_local(self.rover_anchors_body[i]);
        }

        if !self.active || self.severed {
            return BridleAnchorForces {
                skycrane_anchors_local: sky_pts,
                rover_anchors_local: rov_pts,
                forces_on_rover_local: [Vec3Local::zero(); BRIDLE_COUNT],
                tensions_n: [0.0; BRIDLE_COUNT],
                total_tension_n: 0.0,
                deployed_length_m: self.deployed_length_m,
                is_severed: self.severed,
            };
        }

        let dt = dt_s.max(0.0);
        self.deployed_length_m =
            (self.deployed_length_m + self.payout_rate_m_s * dt).min(BRIDLE_MAX_LENGTH_M);

        let mut forces_on_rover = [Vec3Local::zero(); BRIDLE_COUNT];
        let mut tensions = [0.0_f64; BRIDLE_COUNT];
        let mut total_tension = 0.0;

        for i in 0..BRIDLE_COUNT {
            let delta = rov_pts[i] - sky_pts[i];
            let dist = delta.norm();
            if dist > self.deployed_length_m && dist > 1e-6 {
                let dir_sky_to_rov = delta.scale(1.0 / dist);
                let stretch = dist - self.deployed_length_m;

                let r_sky = sky_pts[i] - sky_pos_local;
                let r_rov = rov_pts[i] - rover_pos_local;
                let v_sky_anchor = sky_linvel_local + sky_angvel_local.cross(r_sky);
                let v_rov_anchor = rover_linvel_local + rover_angvel_local.cross(r_rov);

                let rel_rate = (v_rov_anchor - v_sky_anchor).dot(dir_sky_to_rov);
                let t = BRIDLE_STIFFNESS_N_M * stretch + BRIDLE_DAMPING_N_S_M * rel_rate;
                if t > 0.0 {
                    tensions[i] = t;
                    total_tension += t;
                    //Tracción hacia arriba sobre el rover (-dir_sky_to_rov)
                    forces_on_rover[i] = dir_sky_to_rov.scale(-t);
                }
            }
        }

        BridleAnchorForces {
            skycrane_anchors_local: sky_pts,
            rover_anchors_local: rov_pts,
            forces_on_rover_local: forces_on_rover,
            tensions_n: tensions,
            total_tension_n: total_tension,
            deployed_length_m: self.deployed_length_m,
            is_severed: self.severed,
        }
    }
}
