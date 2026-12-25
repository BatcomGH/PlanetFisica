//Terramecánica Bekker-Wong / Janosi-Hanamoto para ruedas y suspensión cinemática Rocker-Bogie con barra diferencial.

use rapier3d_f64::prelude::*;

use crate::math::frames::QuatBodyToLocal;
use crate::terrain::{MarsTerrainDem, SoilClass};

//Geometría real del Rover Perseverance y sus 6 ruedas de aluminio con flexures de titanio (perseverance.md §3)
pub const ROVER_TOTAL_MASS_KG: f64 = 1_025.0;
pub const ROVER_CHASSIS_MASS_KG: f64 = 745.0;
pub const ROVER_ROCKER_MASS_KG: f64 = 20.0;
pub const ROVER_WHEEL_MASS_KG: f64 = 40.0;
pub const ROVER_WHEEL_RADIUS_M: f64 = 0.2625;
pub const ROVER_WHEEL_WIDTH_M: f64 = 0.40;
pub const ROVER_WHEEL_COUNT: usize = 6;

//Rigidez radial equivalente de los radios flexibles de titanio (compliant flexures)
const TITANIUM_FLEXURE_STIFFNESS_N_M: f64 = 1.65e5;
const TITANIUM_FLEXURE_DAMPING_N_S_M: f64 = 5.4e3;

//Rigidez cinemática de la barra diferencial que acopla theta_rocker_izq = -theta_rocker_der respecto al chasis
const DIFFERENTIAL_BAR_STIFFNESS_N_M_RAD: f64 = 9.5e4;
const DIFFERENTIAL_BAR_DAMPING_N_M_S_RAD: f64 = 4.2e3;

#[derive(Debug, Clone, Copy)]
pub struct WheelTerramechanicsSample {
    pub normal_load_n: f64,
    pub sinkage_z_m: f64,
    pub slip_ratio: f64,
    pub compaction_resistance_n: f64,
    pub gross_traction_n: f64,
    pub drawbar_pull_n: f64,
    pub soil: SoilClass,
}

impl WheelTerramechanicsSample {
    #[inline]
    pub const fn airborne(soil: SoilClass) -> Self {
        Self {
            normal_load_n: 0.0,
            sinkage_z_m: 0.0,
            slip_ratio: 0.0,
            compaction_resistance_n: 0.0,
            gross_traction_n: 0.0,
            drawbar_pull_n: 0.0,
            soil,
        }
    }
}

//Calcula hundimiento Bekker (z), resistencia a la compactación (Rc), slip y tracción Mohr-Coulomb / Janosi-Hanamoto
#[inline]
pub fn evaluate_bekker_wong_wheel(
    normal_load_n: f64,
    wheel_angular_speed_rad_s: f64,
    hub_longitudinal_speed_m_s: f64,
    soil: SoilClass,
) -> WheelTerramechanicsSample {
    let w_n = normal_load_n.max(0.0);
    if w_n <= 1e-3 {
        return WheelTerramechanicsSample::airborne(soil);
    }

    let props = soil.properties();
    let b = ROVER_WHEEL_WIDTH_M;
    let r = ROVER_WHEEL_RADIUS_M;

    let (sinkage_z, compaction_rc) = if props.is_deformable {
        let n = props.sinkage_exponent_n.clamp(0.4, 2.0);
        let k_eq = (props.kc_n_mn1 / b + props.kphi_n_mn2).max(1e3);
        let denom = (b * k_eq * (2.0 * r).sqrt()).max(1.0);
        let base = (((3.0 - n).max(0.5) * w_n) / denom).max(0.0);
        let z = base.powf(1.0 / (n + 0.5)).clamp(0.0, r * 0.65);
        let rc = (b * k_eq / (n + 1.0)) * z.powf(n + 1.0);
        (z, rc)
    } else {
        (0.0, 0.0)
    };

    let v_rim = r * wheel_angular_speed_rad_s;
    let v_hub = hub_longitudinal_speed_m_s;
    let slip = if v_rim.abs() <= 1e-4 && v_hub.abs() <= 1e-4 {
        0.0
    } else if v_rim >= v_hub && v_rim > 1e-4 {
        ((v_rim - v_hub) / v_rim).clamp(0.0, 1.0)
    } else if v_hub.abs() > 1e-4 {
        ((v_rim - v_hub) / v_hub.abs()).clamp(-1.0, 0.0)
    } else {
        0.0
    };

    //Longitud del arco de contacto rueda-suelo y esfuerzo cortante máximo de Mohr-Coulomb
    let chord_arg = (2.0 * r * sinkage_z - sinkage_z * sinkage_z).max(0.0);
    let contact_len = chord_arg.sqrt().max(0.045);
    let contact_area = b * contact_len;
    let h_max = contact_area * props.cohesion_pa + w_n * props.friction_angle_rad.tan();

    let j_shear = slip.abs() * contact_len;
    let mobilization = 1.0 - (-j_shear / props.shear_modulus_k_m.max(1e-4)).exp();
    let gross_h = h_max * mobilization * slip.signum();
    let resist = if v_hub >= -1e-3 {
        compaction_rc
    } else {
        -compaction_rc
    };

    WheelTerramechanicsSample {
        normal_load_n: w_n,
        sinkage_z_m: sinkage_z,
        slip_ratio: slip,
        compaction_resistance_n: compaction_rc,
        gross_traction_n: gross_h,
        drawbar_pull_n: gross_h - resist,
        soil,
    }
}

#[derive(Debug, Clone)]
pub struct RockerBogieRover {
    pub chassis_handle: RigidBodyHandle,
    pub left_rocker_handle: RigidBodyHandle,
    pub right_rocker_handle: RigidBodyHandle,
    pub left_joint_handle: ImpulseJointHandle,
    pub right_joint_handle: ImpulseJointHandle,
    //Posiciones locales de los 3 ejes de rueda por costado en el marco de cada rocker (+X=frente, +Y=arriba, +Z=derecha)
    wheel_offsets_in_rocker: [[Vector; 3]; 2],
    wheel_omega_rad_s: [f64; ROVER_WHEEL_COUNT],
    pub last_wheel_samples: [WheelTerramechanicsSample; ROVER_WHEEL_COUNT],
}

impl RockerBogieRover {
    //Inserta el chasis y los 2 conjuntos Rocker-Bogie articulados por RevoluteJoints libres de resortes
    pub fn spawn(
        world: &mut PhysicsWorld,
        spawn_pos: Vector,
        spawn_rot: Rotation,
        collision_groups: InteractionGroups,
    ) -> Self {
        world.integration_parameters.num_solver_iterations =
            world.integration_parameters.num_solver_iterations.max(20);
        world.integration_parameters.warmstart_joints = true;

        //Propiedades másicas explícitas del chasis (colisionador con densidad 0.0 según PLAN_MASA.md §0)
        let chassis_i = Vector::new(
            (ROVER_CHASSIS_MASS_KG / 12.0) * (0.56_f64.powi(2) + 1.36_f64.powi(2)),
            (ROVER_CHASSIS_MASS_KG / 12.0) * (1.90_f64.powi(2) + 1.36_f64.powi(2)),
            (ROVER_CHASSIS_MASS_KG / 12.0) * (1.90_f64.powi(2) + 0.56_f64.powi(2)),
        );

        //Chasis principal (1.9 m largo x 0.56 m alto x 1.35 m ancho; masa total conjunto = 1,025 kg)
        let (chassis_handle, _) = world.insert(
            RigidBodyBuilder::dynamic()
                .pose(Pose::from_parts(spawn_pos, spawn_rot))
                .additional_mass_properties(MassProperties::new(
                    Vector::ZERO,
                    ROVER_CHASSIS_MASS_KG,
                    chassis_i,
                ))
                .can_sleep(false)
                .ccd_enabled(true)
                .additional_solver_iterations(8),
            ColliderBuilder::cuboid(0.95, 0.28, 0.68)
                .density(0.0)
                .friction(0.6)
                .restitution(0.05)
                .collision_groups(collision_groups),
        );

        //Pivotes laterales del diferencial en el chasis: z = -1.06 m (izquierda) y z = +1.06 m (derecha)
        let left_pivot_local = Vector::new(-0.05, -0.05, -1.06);
        let right_pivot_local = Vector::new(-0.05, -0.05, 1.06);
        //Cada costado suma 20 kg de estructura rocker + 3 * 40 kg de ruedas = 140 kg (745 + 2*140 = 1,025 kg exactos)
        let side_mass_kg = ROVER_ROCKER_MASS_KG + 3.0 * ROVER_WHEEL_MASS_KG;
        let side_i = Vector::new(
            (side_mass_kg / 12.0) * (0.24_f64.powi(2) + 0.28_f64.powi(2)),
            (side_mass_kg / 12.0) * (2.10_f64.powi(2) + 0.28_f64.powi(2)),
            (side_mass_kg / 12.0) * (2.10_f64.powi(2) + 0.24_f64.powi(2)),
        );
        let side_mprops = MassProperties::new(Vector::ZERO, side_mass_kg, side_i);

        let left_world_pos = spawn_pos + spawn_rot * left_pivot_local;
        let right_world_pos = spawn_pos + spawn_rot * right_pivot_local;

        //Los colisionadores de contacto rueda-terreno se resuelven mediante las flexures + Bekker-Wong sin doble rebote
        let rocker_sensor_group = InteractionGroups::none();

        let (left_rocker_handle, _) = world.insert(
            RigidBodyBuilder::dynamic()
                .pose(Pose::from_parts(left_world_pos, spawn_rot))
                .additional_mass_properties(side_mprops)
                .can_sleep(false)
                .additional_solver_iterations(8),
            ColliderBuilder::cuboid(1.05, 0.12, 0.14)
                .density(0.0)
                .collision_groups(rocker_sensor_group),
        );

        let (right_rocker_handle, _) = world.insert(
            RigidBodyBuilder::dynamic()
                .pose(Pose::from_parts(right_world_pos, spawn_rot))
                .additional_mass_properties(side_mprops)
                .can_sleep(false)
                .additional_solver_iterations(8),
            ColliderBuilder::cuboid(1.05, 0.12, 0.14)
                .density(0.0)
                .collision_groups(rocker_sensor_group),
        );

        //Articulaciones de revoluta alrededor del eje transversal +Z del chasis (libres de muelles de suspensión)
        let mut left_joint = RevoluteJoint::new(Vector::Z);
        left_joint
            .set_local_anchor1(left_pivot_local)
            .set_local_anchor2(Vector::ZERO)
            .set_contacts_enabled(false);
        left_joint.data.set_limits(JointAxis::AngX, [-0.65, 0.65]);

        let mut right_joint = RevoluteJoint::new(Vector::Z);
        right_joint
            .set_local_anchor1(right_pivot_local)
            .set_local_anchor2(Vector::ZERO)
            .set_contacts_enabled(false);
        right_joint.data.set_limits(JointAxis::AngX, [-0.65, 0.65]);

        let left_joint_handle =
            world
                .impulse_joints
                .insert(chassis_handle, left_rocker_handle, left_joint, true);
        let right_joint_handle =
            world
                .impulse_joints
                .insert(chassis_handle, right_rocker_handle, right_joint, true);

        //Centros de los 3 ejes de rueda respecto al pivote del rocker (+X=frente, despeje panza ~0.60 m)
        let side_offsets = [
            Vector::new(1.08, -0.57, 0.0),
            Vector::new(-0.08, -0.57, 0.0),
            Vector::new(-1.09, -0.57, 0.0),
        ];

        Self {
            chassis_handle,
            left_rocker_handle,
            right_rocker_handle,
            left_joint_handle,
            right_joint_handle,
            wheel_offsets_in_rocker: [side_offsets, side_offsets],
            wheel_omega_rad_s: [0.0; ROVER_WHEEL_COUNT],
            last_wheel_samples: [WheelTerramechanicsSample::airborne(SoilClass::CompactedRegolith);
                ROVER_WHEEL_COUNT],
        }
    }

    pub fn set_drive_wheel_speed(&mut self, omega_rad_s: f64) {
        self.wheel_omega_rad_s = [omega_rad_s; ROVER_WHEEL_COUNT];
    }

    //Devuelve (pitch_chasis_rad, pitch_rocker_izq_rad, pitch_rocker_der_rad) en el marco del mundo
    pub fn world_pitch_angles(&self, world: &PhysicsWorld) -> (f64, f64, f64) {
        let pitch_of = |rot: Rotation| -> f64 {
            let fwd = rot * Vector::X;
            fwd.y.clamp(-1.0, 1.0).asin()
        };
        let c_rot = *world.bodies[self.chassis_handle].rotation();
        let l_rot = *world.bodies[self.left_rocker_handle].rotation();
        let r_rot = *world.bodies[self.right_rocker_handle].rotation();
        (pitch_of(c_rot), pitch_of(l_rot), pitch_of(r_rot))
    }

    //Aplica la restricción de barra diferencial y las fuerzas rueda-terreno (flexures de titanio + Bekker-Wong)
    pub fn step_terramechanics(&mut self, world: &mut PhysicsWorld, terrain: &MarsTerrainDem) -> bool {
        let c_rot = *world.bodies[self.chassis_handle].rotation();
        let c_angvel = world.bodies[self.chassis_handle].angvel();
        let l_rot = *world.bodies[self.left_rocker_handle].rotation();
        let l_angvel = world.bodies[self.left_rocker_handle].angvel();
        let r_rot = *world.bodies[self.right_rocker_handle].rotation();
        let r_angvel = world.bodies[self.right_rocker_handle].angvel();

        //Ángulos relativos de los rockers respecto al chasis alrededor del eje transversal +Z_chasis
        let pitch_axis_world = c_rot * Vector::Z;
        let rel_angle = |rocker_rot: Rotation| -> f64 {
            let rel = c_rot.inverse() * rocker_rot;
            let fwd = rel * Vector::X;
            fwd.y.atan2(fwd.x)
        };
        let theta_l = rel_angle(l_rot);
        let theta_r = rel_angle(r_rot);

        let omega_l_rel = (l_angvel - c_angvel).dot(pitch_axis_world);
        let omega_r_rel = (r_angvel - c_angvel).dot(pitch_axis_world);

        //Barra diferencial: impone theta_L + theta_R = 0 -> pitch_chasis = 0.5 * (pitch_L_world + pitch_R_world)
        let diff_sum = theta_l + theta_r;
        let diff_rate = omega_l_rel + omega_r_rel;
        let tau_diff_scalar =
            -DIFFERENTIAL_BAR_STIFFNESS_N_M_RAD * diff_sum - DIFFERENTIAL_BAR_DAMPING_N_M_S_RAD * diff_rate;
        let tau_on_rocker = pitch_axis_world * tau_diff_scalar;

        world.bodies[self.left_rocker_handle].add_torque(tau_on_rocker, true);
        world.bodies[self.right_rocker_handle].add_torque(tau_on_rocker, true);
        world.bodies[self.chassis_handle].add_torque(-tau_on_rocker * 2.0, true);

        let rocker_handles = [self.left_rocker_handle, self.right_rocker_handle];
        let mut any_contact = false;

        for side in 0..2 {
            let r_handle = rocker_handles[side];
            let r_pos = world.bodies[r_handle].translation();
            let r_rot_s = *world.bodies[r_handle].rotation();

            for w_idx in 0..3 {
                let global_idx = side * 3 + w_idx;
                let hub_world = r_pos + r_rot_s * self.wheel_offsets_in_rocker[side][w_idx];
                let hub_vel = world.bodies[r_handle].velocity_at_point(hub_world);

                let (ground_y, n_local, soil) =
                    terrain.sample_height_normal_soil(hub_world.x, hub_world.z);
                let n_world = n_local.to_glam();

                //Penetración elástica radial de la rueda (flexures de titanio) sobre la superficie del DEM
                let wheel_bottom_y = hub_world.y - ROVER_WHEEL_RADIUS_M * n_world.y.max(0.5);
                let penetration = ground_y - wheel_bottom_y;

                if penetration > 0.0 {
                    any_contact = true;
                    let v_normal = hub_vel.dot(n_world);
                    let w_normal = (TITANIUM_FLEXURE_STIFFNESS_N_M * penetration
                        - TITANIUM_FLEXURE_DAMPING_N_S_M * v_normal)
                        .max(0.0);

                    //Dirección longitudinal tangente al terreno hacia el frente (+X del rocker)
                    let fwd_raw = r_rot_s * Vector::X;
                    let fwd_tangent = (fwd_raw - n_world * fwd_raw.dot(n_world))
                        .try_normalize()
                        .unwrap_or(Vector::X);
                    let lat_tangent = n_world.cross(fwd_tangent).normalize_or_zero();

                    let v_long = hub_vel.dot(fwd_tangent);
                    let v_lat = hub_vel.dot(lat_tangent);

                    let sample = evaluate_bekker_wong_wheel(
                        w_normal,
                        self.wheel_omega_rad_s[global_idx],
                        v_long,
                        soil,
                    );
                    self.last_wheel_samples[global_idx] = sample;

                    let props = soil.properties();
                    //Fuerza longitudinal neta: si rueda frenada (omega=0), actúa fricción estática/Coulomb de estacionamiento
                    let f_long = if self.wheel_omega_rad_s[global_idx].abs() <= 1e-4 {
                        let max_static = props.static_friction * w_normal;
                        (-4.8e4 * v_long).clamp(-max_static, max_static)
                    } else {
                        sample.drawbar_pull_n
                    };

                    //Resistencia lateral anti-deriva acotada por cono de fricción de Coulomb
                    let max_lat = props.static_friction * w_normal;
                    let f_lat = (-3.5e4 * v_lat).clamp(-max_lat, max_lat);

                    let contact_point = hub_world - n_world * ROVER_WHEEL_RADIUS_M;
                    let total_wheel_force =
                        n_world * w_normal + fwd_tangent * f_long + lat_tangent * f_lat;
                    world.bodies[r_handle].add_force_at_point(total_wheel_force, contact_point, true);
                } else {
                    self.last_wheel_samples[global_idx] = WheelTerramechanicsSample::airborne(soil);
                }
            }
        }

        any_contact
    }

    pub fn chassis_up_tilt_deg(&self, world: &PhysicsWorld) -> f64 {
        let rot = QuatBodyToLocal::from_glam(*world.bodies[self.chassis_handle].rotation());
        let up = rot.body_to_local(crate::math::frames::Vec3Body::new(0.0, 1.0, 0.0));
        up.y().clamp(-1.0, 1.0).acos().to_degrees()
    }
}
