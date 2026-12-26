//Superficies aerodinámicas móviles mediante rotación exacta de Rodrigues desde coordenadas base_*.

use crate::aero::world::{AeroWorld, MAX_AERO_PANELS};

//Capacidad fija de superficies aerodinámicas articuladas en AeroWorld
pub const MAX_CONTROL_SURFACES: usize = 16;

//Descriptor de una superficie de control (flap, alerón, timón o rejilla) sobre un tramo de paneles
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ControlSurface {
    pub body_id: u16,
    pub panel_start: u32,
    pub panel_count: u32,
    pub hinge_pos_body: [f64; 3],
    pub hinge_axis_body: [f64; 3],
    pub min_rad: f64,
    pub max_rad: f64,
    pub current_rad: f64,
}

impl ControlSurface {
    #[inline]
    pub const fn inactive() -> Self {
        Self {
            body_id: 0,
            panel_start: 0,
            panel_count: 0,
            hinge_pos_body: [0.0; 3],
            hinge_axis_body: [1.0, 0.0, 0.0],
            min_rad: 0.0,
            max_rad: 0.0,
            current_rad: 0.0,
        }
    }
}

//Rotación de Rodrigues de v alrededor del eje unitario u por ángulo dado por (sin_d, cos_d)
#[inline(always)]
pub fn rodrigues_rotate(v: [f64; 3], u: [f64; 3], sin_d: f64, cos_d: f64) -> [f64; 3] {
    let one_m_cos = 1.0 - cos_d;
    let cx = u[1] * v[2] - u[2] * v[1];
    let cy = u[2] * v[0] - u[0] * v[2];
    let cz = u[0] * v[1] - u[1] * v[0];
    let dot = u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    let k = dot * one_m_cos;
    [
        v[0] * cos_d + cx * sin_d + u[0] * k,
        v[1] * cos_d + cy * sin_d + u[1] * k,
        v[2] * cos_d + cz * sin_d + u[2] * k,
    ]
}

//Actualiza centroides y normales activos de cada ControlSurface rotando siempre desde base_*
pub fn update_control_surfaces(world: &mut AeroWorld, surface_cmds: &[f64]) {
    let count = world
        .surface_count
        .min(surface_cmds.len())
        .min(MAX_CONTROL_SURFACES);

    for s_idx in 0..count {
        let surf = world.surfaces[s_idx];
        let body_idx = surf.body_id as usize;
        if body_idx >= world.body_count || !world.bodies[body_idx].active {
            continue;
        }
        let start = surf.panel_start as usize;
        let p_count = surf.panel_count as usize;
        let end = start.saturating_add(p_count);
        if p_count == 0 || end > MAX_AERO_PANELS {
            continue;
        }

        let lo = surf.min_rad.min(surf.max_rad);
        let hi = surf.min_rad.max(surf.max_rad);
        let raw_cmd = surface_cmds[s_idx];
        let delta = if raw_cmd.is_finite() {
            raw_cmd.clamp(lo, hi)
        } else {
            surf.current_rad.clamp(lo, hi)
        };
        world.surfaces[s_idx].current_rad = delta;

        let ax = surf.hinge_axis_body[0];
        let ay = surf.hinge_axis_body[1];
        let az = surf.hinge_axis_body[2];
        let axis_norm_sq = ax * ax + ay * ay + az * az;
        if axis_norm_sq <= 1e-24 {
            continue;
        }
        let inv_axis = 1.0 / axis_norm_sq.sqrt();
        let u = [ax * inv_axis, ay * inv_axis, az * inv_axis];
        let (sin_d, cos_d) = delta.sin_cos();

        let px = surf.hinge_pos_body[0];
        let py = surf.hinge_pos_body[1];
        let pz = surf.hinge_pos_body[2];

        //Rota siempre desde los arrays base_* inmutables hacia los arrays activos sin deriva acumulada
        for i in start..end {
            let rel = [
                world.base_cx[i] - px,
                world.base_cy[i] - py,
                world.base_cz[i] - pz,
            ];
            let rot_rel = rodrigues_rotate(rel, u, sin_d, cos_d);
            world.cx[i] = px + rot_rel[0];
            world.cy[i] = py + rot_rel[1];
            world.cz[i] = pz + rot_rel[2];

            let n_rot = rodrigues_rotate(
                [world.base_nx[i], world.base_ny[i], world.base_nz[i]],
                u,
                sin_d,
                cos_d,
            );
            world.nx[i] = n_rot[0];
            world.ny[i] = n_rot[1];
            world.nz[i] = n_rot[2];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::FRAC_PI_2;

    #[test]
    fn rodrigues_rotates_orthogonal_basis_accurately_and_preserves_norm() {
        let (s, c) = FRAC_PI_2.sin_cos();
        let out = rodrigues_rotate([1.0, 0.0, 0.0], [0.0, 0.0, 1.0], s, c);
        assert!(out[0].abs() < 1e-15);
        assert!((out[1] - 1.0).abs() < 1e-15);
        assert!(out[2].abs() < 1e-15);

        let inv_sqrt3 = 1.0 / 3.0_f64.sqrt();
        let u = [inv_sqrt3, inv_sqrt3, inv_sqrt3];
        let (s2, c2) = 0.73_f64.sin_cos();
        let v = [1.2, -0.7, 0.45];
        let r = rodrigues_rotate(v, u, s2, c2);
        let norm_before = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        let norm_after = (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).sqrt();
        assert!((norm_after - norm_before).abs() < 1e-15);
    }
}
