//Terramecánica Bekker-Wong / Janosi-Hanamoto para ruedas y suspensión articulada diferencial de 6 ruedas.

use rapier3d_f64::prelude::*;

use crate::math::frames::{QuatBodyToLocal, Vec3Body};
use crate::physics::collisions::{
    compound_cuboid_collider, vehicle_interaction_groups, GROUP_ALL_DYNAMIC, GROUP_TERRAIN,
};
use crate::planet::BekkerWongParams;
use crate::terrain::{SoilClass, SoilProperties, TerrainDem};

pub const SUSPENSION_WHEEL_COUNT: usize = 6;

//Parámetros físicos y geométricos de un vehículo articulado de 6 ruedas con barra diferencial
#[derive(Debug, Clone, Copy)]
pub struct WheeledVehicleConfig {
    pub chassis_mass_kg: f64,
    pub chassis_half_extents: Vector,
    pub chassis_inertia: Vector,
    pub side_mass_kg: f64,
    pub side_half_extents: Vector,
    pub side_inertia: Vector,
    pub left_pivot_local: Vector,
    pub right_pivot_local: Vector,
    pub wheel_offsets_in_side: [[Vector; 3]; 2],
    pub wheel_radius_m: f64,
    pub wheel_width_m: f64,
    pub wheel_flexure_stiffness_n_m: f64,
    pub wheel_flexure_damping_n_s_m: f64,
    pub diff_bar_stiffness_n_m_rad: f64,
    pub diff_bar_damping_n_m_s_rad: f64,
    pub joint_angle_limit_rad: f64,
}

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

//Calcula hundimiento Bekker (z), resistencia a la compactación (Rc), slip y tracción con geometría explícita
#[inline]
#[allow(clippy::too_many_arguments)]
pub fn evaluate_bekker_wong_wheel_with_props(
    normal_load_n: f64,
    wheel_angular_speed_rad_s: f64,
    hub_longitudinal_speed_m_s: f64,
    wheel_radius_m: f64,
    wheel_width_m: f64,
    soil: SoilClass,
    props: SoilProperties,
) -> WheelTerramechanicsSample {
    let w_n = normal_load_n.max(0.0);
    if w_n <= 1e-3 {
        return WheelTerramechanicsSample::airborne(soil);
    }

    let b = wheel_width_m.max(1e-3);
    let r = wheel_radius_m.max(1e-3);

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

//Evalúa hundimiento y tracción usando propiedades asociadas a una clase de suelo
#[inline]
pub fn evaluate_bekker_wong_wheel(
    normal_load_n: f64,
    wheel_angular_speed_rad_s: f64,
    hub_longitudinal_speed_m_s: f64,
    wheel_radius_m: f64,
    wheel_width_m: f64,
    soil: SoilClass,
) -> WheelTerramechanicsSample {
    evaluate_bekker_wong_wheel_with_props(
        normal_load_n,
        wheel_angular_speed_rad_s,
        hub_longitudinal_speed_m_s,
        wheel_radius_m,
        wheel_width_m,
        soil,
        soil.properties(),
    )
}

//Evalúa una rueda utilizando directamente BekkerWongParams de PlanetConfig
#[inline]
#[allow(clippy::too_many_arguments)]
pub fn evaluate_bekker_wong_wheel_from_params(
    normal_load_n: f64,
    wheel_angular_speed_rad_s: f64,
    hub_longitudinal_speed_m_s: f64,
    wheel_radius_m: f64,
    wheel_width_m: f64,
    material_id: u8,
    params: BekkerWongParams,
) -> WheelTerramechanicsSample {
    evaluate_bekker_wong_wheel_with_props(
        normal_load_n,
        wheel_angular_speed_rad_s,
        hub_longitudinal_speed_m_s,
        wheel_radius_m,
        wheel_width_m,
        SoilClass::from_material_id(material_id),
        SoilProperties::from(params),
    )
}

#[derive(Debug, Clone)]
pub struct DifferentialWheelVehicle {
    pub chassis_handle: RigidBodyHandle,
    pub left_arm_handle: RigidBodyHandle,
    pub right_arm_handle: RigidBodyHandle,
    pub left_joint_handle: ImpulseJointHandle,
    pub right_joint_handle: ImpulseJointHandle,
    config: WheeledVehicleConfig,
    wheel_omega_rad_s: [f64; SUSPENSION_WHEEL_COUNT],
    pub last_wheel_samples: [WheelTerramechanicsSample; SUSPENSION_WHEEL_COUNT],
}

impl DifferentialWheelVehicle {
    //Inserta el chasis y los 2 brazos articulados por RevoluteJoints acoplados por barra diferencial
    pub fn spawn(
        world: &mut PhysicsWorld,
        spawn_pos: Vector,
        spawn_rot: Rotation,
        collision_groups: InteractionGroups,
        config: WheeledVehicleConfig,
    ) -> Self {
        Self::spawn_with_material(
            world,
            spawn_pos,
            spawn_rot,
            collision_groups,
            true,
            0.6,
            0.05,
            config,
        )
    }

    //Inserta chasis y brazos con parámetros de colisión, CCD, fricción y restitución desde blueprint
    #[allow(clippy::too_many_arguments)]
    pub fn spawn_with_material(
        world: &mut PhysicsWorld,
        spawn_pos: Vector,
        spawn_rot: Rotation,
        collision_groups: InteractionGroups,
        ccd_enabled: bool,
        friction: f64,
        restitution: f64,
        config: WheeledVehicleConfig,
    ) -> Self {
        world.integration_parameters.num_solver_iterations =
            world.integration_parameters.num_solver_iterations.max(20);
        world.integration_parameters.warmstart_joints = true;

        let (chassis_handle, _) = world.insert(
            RigidBodyBuilder::dynamic()
                .pose(Pose::from_parts(spawn_pos, spawn_rot))
                .additional_mass_properties(MassProperties::new(
                    Vector::ZERO,
                    config.chassis_mass_kg.max(1.0),
                    config.chassis_inertia,
                ))
                .can_sleep(false)
                .ccd_enabled(ccd_enabled)
                .additional_solver_iterations(8),
            compound_cuboid_collider(
                config.chassis_half_extents,
                collision_groups,
                friction,
                restitution,
            ),
        );

        let side_mprops =
            MassProperties::new(Vector::ZERO, config.side_mass_kg.max(1.0), config.side_inertia);

        let left_world_pos = spawn_pos + spawn_rot * config.left_pivot_local;
        let right_world_pos = spawn_pos + spawn_rot * config.right_pivot_local;

        //Brazos excluyen el terreno (contacto rueda-suelo vía Bekker-Wong) manteniendo colisión mutua real
        let arm_filter = collision_groups.filter.difference(GROUP_TERRAIN);
        let arm_groups = if arm_filter.is_empty() {
            vehicle_interaction_groups(collision_groups.memberships, GROUP_ALL_DYNAMIC)
        } else {
            vehicle_interaction_groups(collision_groups.memberships, arm_filter)
        };

        let (left_arm_handle, _) = world.insert(
            RigidBodyBuilder::dynamic()
                .pose(Pose::from_parts(left_world_pos, spawn_rot))
                .additional_mass_properties(side_mprops)
                .can_sleep(false)
                .ccd_enabled(ccd_enabled)
                .additional_solver_iterations(8),
            compound_cuboid_collider(config.side_half_extents, arm_groups, friction, restitution),
        );

        let (right_arm_handle, _) = world.insert(
            RigidBodyBuilder::dynamic()
                .pose(Pose::from_parts(right_world_pos, spawn_rot))
                .additional_mass_properties(side_mprops)
                .can_sleep(false)
                .ccd_enabled(ccd_enabled)
                .additional_solver_iterations(8),
            compound_cuboid_collider(config.side_half_extents, arm_groups, friction, restitution),
        );

        //Articulaciones de revoluta alrededor del eje transversal +Z del chasis
        let lim = config.joint_angle_limit_rad.abs().max(0.05);
        let mut left_joint = RevoluteJoint::new(Vector::Z);
        left_joint
            .set_local_anchor1(config.left_pivot_local)
            .set_local_anchor2(Vector::ZERO)
            .set_contacts_enabled(false);
        left_joint.data.set_limits(JointAxis::AngX, [-lim, lim]);

        let mut right_joint = RevoluteJoint::new(Vector::Z);
        right_joint
            .set_local_anchor1(config.right_pivot_local)
            .set_local_anchor2(Vector::ZERO)
            .set_contacts_enabled(false);
        right_joint.data.set_limits(JointAxis::AngX, [-lim, lim]);

        let left_joint_handle =
            world
                .impulse_joints
                .insert(chassis_handle, left_arm_handle, left_joint, true);
        let right_joint_handle =
            world
                .impulse_joints
                .insert(chassis_handle, right_arm_handle, right_joint, true);

        Self {
            chassis_handle,
            left_arm_handle,
            right_arm_handle,
            left_joint_handle,
            right_joint_handle,
            config,
            wheel_omega_rad_s: [0.0; SUSPENSION_WHEEL_COUNT],
            last_wheel_samples: [WheelTerramechanicsSample::airborne(SoilClass::CompactedRegolith);
                SUSPENSION_WHEEL_COUNT],
        }
    }

    #[inline]
    pub fn config(&self) -> WheeledVehicleConfig {
        self.config
    }

    pub fn set_drive_wheel_speed(&mut self, omega_rad_s: f64) {
        self.wheel_omega_rad_s = [omega_rad_s; SUSPENSION_WHEEL_COUNT];
    }

    //Devuelve (pitch_chasis_rad, pitch_brazo_izq_rad, pitch_brazo_der_rad) en el marco del mundo
    pub fn world_pitch_angles(&self, world: &PhysicsWorld) -> (f64, f64, f64) {
        let pitch_of = |rot: Rotation| -> f64 {
            let fwd = rot * Vector::X;
            fwd.y.clamp(-1.0, 1.0).asin()
        };
        let c_rot = *world.bodies[self.chassis_handle].rotation();
        let l_rot = *world.bodies[self.left_arm_handle].rotation();
        let r_rot = *world.bodies[self.right_arm_handle].rotation();
        (pitch_of(c_rot), pitch_of(l_rot), pitch_of(r_rot))
    }

    //Aplica la barra diferencial y las fuerzas elasto-terramecánicas de cada rueda sobre el terreno
    pub fn step_terramechanics(&mut self, world: &mut PhysicsWorld, terrain: &TerrainDem) -> bool {
        let c_rot = *world.bodies[self.chassis_handle].rotation();
        let c_angvel = world.bodies[self.chassis_handle].angvel();
        let l_rot = *world.bodies[self.left_arm_handle].rotation();
        let l_angvel = world.bodies[self.left_arm_handle].angvel();
        let r_rot = *world.bodies[self.right_arm_handle].rotation();
        let r_angvel = world.bodies[self.right_arm_handle].angvel();

        let pitch_axis_world = c_rot * Vector::Z;
        let rel_angle = |arm_rot: Rotation| -> f64 {
            let rel = c_rot.inverse() * arm_rot;
            let fwd = rel * Vector::X;
            fwd.y.atan2(fwd.x)
        };
        let theta_l = rel_angle(l_rot);
        let theta_r = rel_angle(r_rot);

        let omega_l_rel = (l_angvel - c_angvel).dot(pitch_axis_world);
        let omega_r_rel = (r_angvel - c_angvel).dot(pitch_axis_world);

        //Barra diferencial: impone theta_L + theta_R = 0 -> pitch_chasis = 0.5 * (pitch_L + pitch_R)
        let diff_sum = theta_l + theta_r;
        let diff_rate = omega_l_rel + omega_r_rel;
        let tau_diff_scalar = -self.config.diff_bar_stiffness_n_m_rad * diff_sum
            - self.config.diff_bar_damping_n_m_s_rad * diff_rate;
        let tau_on_arm = pitch_axis_world * tau_diff_scalar;

        world.bodies[self.left_arm_handle].add_torque(tau_on_arm, true);
        world.bodies[self.right_arm_handle].add_torque(tau_on_arm, true);
        world.bodies[self.chassis_handle].add_torque(-tau_on_arm * 2.0, true);

        let arm_handles = [self.left_arm_handle, self.right_arm_handle];
        let mut any_contact = false;
        let wheel_r = self.config.wheel_radius_m;
        let wheel_w = self.config.wheel_width_m;

        for side in 0..2 {
            let a_handle = arm_handles[side];
            let a_pos = world.bodies[a_handle].translation();
            let a_rot_s = *world.bodies[a_handle].rotation();

            for w_idx in 0..3 {
                let global_idx = side * 3 + w_idx;
                let hub_world = a_pos + a_rot_s * self.config.wheel_offsets_in_side[side][w_idx];
                let hub_vel = world.bodies[a_handle].velocity_at_point(hub_world);

                let (ground_y, n_local, soil) =
                    terrain.sample_height_normal_soil(hub_world.x, hub_world.z);
                let n_world = n_local.to_glam();

                //Penetración elástica radial de la rueda sobre la superficie del terreno
                let wheel_bottom_y = hub_world.y - wheel_r * n_world.y.max(0.5);
                let penetration = ground_y - wheel_bottom_y;

                if penetration > 0.0 {
                    any_contact = true;
                    let v_normal = hub_vel.dot(n_world);
                    let w_normal = (self.config.wheel_flexure_stiffness_n_m * penetration
                        - self.config.wheel_flexure_damping_n_s_m * v_normal)
                        .max(0.0);

                    //Dirección longitudinal tangente al terreno hacia el frente (+X del brazo)
                    let fwd_raw = a_rot_s * Vector::X;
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
                        wheel_r,
                        wheel_w,
                        soil,
                    );
                    self.last_wheel_samples[global_idx] = sample;

                    let props = soil.properties();
                    let f_long = if self.wheel_omega_rad_s[global_idx].abs() <= 1e-4 {
                        let max_static = props.static_friction * w_normal;
                        (-4.8e4 * v_long).clamp(-max_static, max_static)
                    } else {
                        sample.drawbar_pull_n
                    };

                    let max_lat = props.static_friction * w_normal;
                    let f_lat = (-3.5e4 * v_lat).clamp(-max_lat, max_lat);

                    let contact_point = hub_world - n_world * wheel_r;
                    let total_wheel_force =
                        n_world * w_normal + fwd_tangent * f_long + lat_tangent * f_lat;
                    world.bodies[a_handle].add_force_at_point(
                        total_wheel_force,
                        contact_point,
                        true,
                    );
                } else {
                    self.last_wheel_samples[global_idx] = WheelTerramechanicsSample::airborne(soil);
                }
            }
        }

        any_contact
    }

    pub fn chassis_up_tilt_deg(&self, world: &PhysicsWorld) -> f64 {
        let rot = QuatBodyToLocal::from_glam(*world.bodies[self.chassis_handle].rotation());
        let up = rot.body_to_local(Vec3Body::new(0.0, 1.0, 0.0));
        up.y().clamp(-1.0, 1.0).acos().to_degrees()
    }
}
