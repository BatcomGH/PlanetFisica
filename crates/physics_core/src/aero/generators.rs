//Generadores analíticos genéricos de mallas aerodinámicas cerradas en marco BODY estructural.

use core::f64::consts::PI;

use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

use crate::aero::mesh_soa::{AeroMeshSoa, SphereConeParams};
use crate::math::frames::Vec3Body;

const MIN_DIM_M: f64 = 1e-4;
const MAX_GEODESIC_SUBDIVISIONS: u32 = 4;
const MIN_CYLINDER_SEGMENTS: usize = 8;
const MAX_CYLINDER_SEGMENTS: usize = 64;
const SPHERE_CONE_AZIMUTHAL_SECTORS: usize = 28;

//Forma aerodinámica analítica agnóstica a vehículos y misiones (centrada en origen estructural)
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "shape", rename_all = "snake_case")]
pub enum AeroShape {
    GeodesicSphere {
        radius_m: f64,
        #[serde(default = "default_geodesic_subdivisions")]
        subdivisions: u32,
    },
    SphereCone {
        half_angle_rad: f64,
        r_base: f64,
        r_nose: f64,
        #[serde(default)]
        total_length_m: Option<f64>,
        #[serde(default)]
        aft_cap_radius_m: Option<f64>,
    },
    Cylinder {
        radius_m: f64,
        length_m: f64,
        #[serde(default = "default_cylinder_segments")]
        radial_segments: u32,
    },
    Box {
        half_extents_m: [f64; 3],
    },
}

#[inline]
const fn default_geodesic_subdivisions() -> u32 {
    2
}

#[inline]
const fn default_cylinder_segments() -> u32 {
    24
}

//Despacha el generador analítico correspondiente para construir una malla AeroMeshSoa cerrada
pub fn generate_aero_mesh(
    shape: &AeroShape,
    cg_body: Vec3Body,
    initial_wall_temp_k: f64,
) -> AeroMeshSoa {
    match *shape {
        AeroShape::GeodesicSphere {
            radius_m,
            subdivisions,
        } => generate_geodesic_sphere(radius_m, subdivisions, cg_body, initial_wall_temp_k),
        AeroShape::SphereCone {
            half_angle_rad,
            r_base,
            r_nose,
            total_length_m,
            aft_cap_radius_m,
        } => generate_sphere_cone_from_radians(
            half_angle_rad,
            r_base,
            r_nose,
            total_length_m,
            aft_cap_radius_m,
            cg_body,
            initial_wall_temp_k,
        ),
        AeroShape::Cylinder {
            radius_m,
            length_m,
            radial_segments,
        } => generate_cylinder(
            radius_m,
            length_m,
            radial_segments,
            cg_body,
            initial_wall_temp_k,
        ),
        AeroShape::Box { half_extents_m } => {
            generate_box(half_extents_m, cg_body, initial_wall_temp_k)
        }
    }
}

//Genera una esfera geodésica cerrada (20 * 4^subdivisions triángulos; subdivisions=2 -> 320 paneles)
pub fn generate_geodesic_sphere(
    radius_m: f64,
    subdivisions: u32,
    cg_body: Vec3Body,
    initial_wall_temp_k: f64,
) -> AeroMeshSoa {
    let r = if radius_m.is_finite() {
        radius_m.max(MIN_DIM_M)
    } else {
        1.0
    };
    let subs = subdivisions.min(MAX_GEODESIC_SUBDIVISIONS);
    let phi = 0.5 * (1.0 + 5.0_f64.sqrt());
    let raw_verts = [
        Vector3::new(-1.0, phi, 0.0),
        Vector3::new(1.0, phi, 0.0),
        Vector3::new(-1.0, -phi, 0.0),
        Vector3::new(1.0, -phi, 0.0),
        Vector3::new(0.0, -1.0, phi),
        Vector3::new(0.0, 1.0, phi),
        Vector3::new(0.0, -1.0, -phi),
        Vector3::new(0.0, 1.0, -phi),
        Vector3::new(phi, 0.0, -1.0),
        Vector3::new(phi, 0.0, 1.0),
        Vector3::new(-phi, 0.0, -1.0),
        Vector3::new(-phi, 0.0, 1.0),
    ];

    let faces: [[usize; 3]; 20] = [
        [0, 11, 5],
        [0, 5, 1],
        [0, 1, 7],
        [0, 7, 10],
        [0, 10, 11],
        [1, 5, 9],
        [5, 11, 4],
        [11, 10, 2],
        [10, 7, 6],
        [7, 1, 8],
        [3, 9, 4],
        [3, 4, 2],
        [3, 2, 6],
        [3, 6, 8],
        [3, 8, 9],
        [4, 9, 5],
        [2, 4, 11],
        [6, 2, 10],
        [8, 6, 7],
        [9, 8, 1],
    ];

    let mut tris: Vec<[Vector3<f64>; 3]> = faces
        .iter()
        .map(|&[i0, i1, i2]| {
            [
                raw_verts[i0].normalize() * r,
                raw_verts[i1].normalize() * r,
                raw_verts[i2].normalize() * r,
            ]
        })
        .collect();

    for _ in 0..subs {
        let mut next = Vec::with_capacity(tris.len() * 4);
        for [a, b, c] in tris {
            let ab = (a + b).normalize() * r;
            let bc = (b + c).normalize() * r;
            let ca = (c + a).normalize() * r;
            next.push([a, ab, ca]);
            next.push([b, bc, ab]);
            next.push([c, ca, bc]);
            next.push([ab, bc, ca]);
        }
        tris = next;
    }

    for tri in &mut tris {
        let c = (tri[0] + tri[1] + tri[2]) / 3.0;
        let n = (tri[1] - tri[0]).cross(&(tri[2] - tri[0]));
        if n.dot(&c) < 0.0 {
            tri.swap(1, 2);
        }
    }

    let ref_area = PI * r * r;
    AeroMeshSoa::from_triangles(&tris, cg_body, ref_area, 2.0 * r, initial_wall_temp_k)
}

//Genera un cono-esfera cerrado directamente desde parámetros angulares en radianes
pub fn generate_sphere_cone_from_radians(
    half_angle_rad: f64,
    r_base: f64,
    r_nose: f64,
    total_length_m: Option<f64>,
    aft_cap_radius_m: Option<f64>,
    cg_body: Vec3Body,
    initial_wall_temp_k: f64,
) -> AeroMeshSoa {
    let half_cone = if half_angle_rad.is_finite() {
        half_angle_rad.clamp(5.0_f64.to_radians(), 89.0_f64.to_radians())
    } else {
        70.0_f64.to_radians()
    };
    let r_max = if r_base.is_finite() {
        r_base.max(MIN_DIM_M)
    } else {
        1.0
    };
    let rn = if r_nose.is_finite() {
        r_nose.max(MIN_DIM_M)
    } else {
        0.5 * r_max
    };

    let psi_tan = 0.5 * PI - half_cone;
    let r_tan = rn * psi_tan.sin();
    let x_tan = -rn * (1.0 - psi_tan.cos());
    let cot_cone = 1.0 / half_cone.tan().max(1e-12);
    let x_shoulder = x_tan - (r_max - r_tan).max(0.0) * cot_cone;

    let min_length = (-x_shoulder + MIN_DIM_M).max(MIN_DIM_M * 2.0);
    let length_m = match total_length_m {
        Some(l) if l.is_finite() => l.max(min_length),
        _ => (-x_shoulder + r_max).max(min_length),
    };
    let r_aft = match aft_cap_radius_m {
        Some(ra) if ra.is_finite() => ra.clamp(MIN_DIM_M, r_max),
        _ => (0.2 * r_max).clamp(MIN_DIM_M, r_max),
    };

    generate_sphere_cone_core(
        rn,
        r_max,
        half_cone,
        length_m,
        r_aft,
        PI * r_max * r_max,
        2.0 * r_max,
        cg_body,
        initial_wall_temp_k,
    )
}

//Genera un cono-esfera cerrado desde SphereConeParams manteniendo paridad bit-a-bit con la tabla trigonométrica
pub fn generate_sphere_cone(
    params: SphereConeParams,
    cg_body: Vec3Body,
    initial_wall_temp_k: f64,
) -> AeroMeshSoa {
    let half_cone = params.half_cone_deg.to_radians();
    generate_sphere_cone_core(
        params.nose_radius_m,
        params.max_radius_m,
        half_cone,
        params.total_length_m,
        params.aft_cap_radius_m,
        params.ref_area_m2,
        params.ref_length_m,
        cg_body,
        initial_wall_temp_k,
    )
}

#[allow(clippy::too_many_arguments)]
fn generate_sphere_cone_core(
    rn: f64,
    r_max: f64,
    half_cone: f64,
    total_length_m: f64,
    r_aft: f64,
    ref_area_m2: f64,
    ref_length_m: f64,
    cg_body: Vec3Body,
    initial_wall_temp_k: f64,
) -> AeroMeshSoa {
    const N_AZ: usize = SPHERE_CONE_AZIMUTHAL_SECTORS;
    let psi_tan = 0.5 * PI - half_cone;

    let r_tan = rn * psi_tan.sin();
    let x_tan = -rn * (1.0 - psi_tan.cos());
    let cot_cone = 1.0 / half_cone.tan();
    let x_shoulder = x_tan - (r_max - r_tan) * cot_cone;

    let psi_mid = 0.5 * psi_tan;
    let r_cap_mid = rn * psi_mid.sin();
    let x_cap_mid = -rn * (1.0 - psi_mid.cos());

    let r_cone_mid = 0.5 * (r_tan + r_max);
    let x_cone_mid = x_tan - (r_cone_mid - r_tan) * cot_cone;

    let x_aft = -total_length_m;

    let (cos_phi, sin_phi) = build_symmetric_azimuth_table::<N_AZ>();
    let q = N_AZ / 4;
    let half_az = N_AZ / 2;

    let ring_vert = |x: f64, r: f64, idx: usize| -> Vector3<f64> {
        let i = idx % N_AZ;
        Vector3::new(x, r * cos_phi[i], r * sin_phi[i])
    };
    let rot180_x = |v: Vector3<f64>| -> Vector3<f64> { Vector3::new(v.x, -v.y, -v.z) };
    let mut tris = Vec::with_capacity(N_AZ * 10);

    let push_symmetric_pair = |out: &mut Vec<[Vector3<f64>; 3]>, tri: [Vector3<f64>; 3]| {
        out.push(tri);
        out.push([rot180_x(tri[0]), rot180_x(tri[1]), rot180_x(tri[2])]);
    };

    //1. Abanico del ápice esférico frontal (normal saliente +X)
    let apex = Vector3::new(0.0, 0.0, 0.0);
    for i in 0..half_az {
        let p0 = ring_vert(x_cap_mid, r_cap_mid, i);
        let p1 = ring_vert(x_cap_mid, r_cap_mid, i + 1);
        push_symmetric_pair(&mut tris, [apex, p0, p1]);
    }

    //2. Anillos troncocónicos cerrados: [x0, r0] -> [x1, r1]
    let rings = [
        (x_cap_mid, r_cap_mid, x_tan, r_tan),
        (x_tan, r_tan, x_cone_mid, r_cone_mid),
        (x_cone_mid, r_cone_mid, x_shoulder, r_max),
        (x_shoulder, r_max, x_aft, r_aft),
    ];

    for &(x0, r0, x1, r1) in &rings {
        for i in 0..half_az {
            let a0 = ring_vert(x0, r0, i);
            let a1 = ring_vert(x0, r0, i + 1);
            let b0 = ring_vert(x1, r1, i);
            let b1 = ring_vert(x1, r1, i + 1);

            if i >= q {
                push_symmetric_pair(&mut tris, [a0, b0, a1]);
                push_symmetric_pair(&mut tris, [a1, b0, b1]);
            } else {
                push_symmetric_pair(&mut tris, [a0, b1, a1]);
                push_symmetric_pair(&mut tris, [a0, b0, b1]);
            }
        }
    }

    //3. Tapa circular trasera (normal saliente -X)
    let aft_center = Vector3::new(x_aft, 0.0, 0.0);
    for i in 0..half_az {
        let p0 = ring_vert(x_aft, r_aft, i);
        let p1 = ring_vert(x_aft, r_aft, i + 1);
        push_symmetric_pair(&mut tris, [aft_center, p1, p0]);
    }

    //Verifica orientación saliente respecto a un punto interior sobre el eje de simetría
    let interior = Vector3::new(-0.4 * total_length_m, 0.0, 0.0);
    for tri in &mut tris {
        let c = (tri[0] + tri[1] + tri[2]) / 3.0;
        let n = (tri[1] - tri[0]).cross(&(tri[2] - tri[0]));
        if n.dot(&(c - interior)) < 0.0 {
            tri.swap(1, 2);
        }
    }

    AeroMeshSoa::from_triangles(&tris, cg_body, ref_area_m2, ref_length_m, initial_wall_temp_k)
}

//Genera un cilindro cerrado simétrico centrado en (0, 0, 0) con eje axial sobre X
pub fn generate_cylinder(
    radius_m: f64,
    length_m: f64,
    radial_segments: u32,
    cg_body: Vec3Body,
    initial_wall_temp_k: f64,
) -> AeroMeshSoa {
    let r = if radius_m.is_finite() {
        radius_m.max(MIN_DIM_M)
    } else {
        1.0
    };
    let len = if length_m.is_finite() {
        length_m.max(MIN_DIM_M)
    } else {
        1.0
    };
    let half_l = 0.5 * len;

    //Redondea al múltiplo de 4 más cercano para simetría especular exacta en Y y Z
    let raw_seg = (radial_segments as usize).clamp(MIN_CYLINDER_SEGMENTS, MAX_CYLINDER_SEGMENTS);
    let n_az = raw_seg.div_ceil(4) * 4;
    let q = n_az / 4;
    let half_az = n_az / 2;

    let mut cos_phi = vec![0.0_f64; n_az];
    let mut sin_phi = vec![0.0_f64; n_az];
    for k in 0..q {
        let angle = (k as f64) * (2.0 * PI / (n_az as f64));
        let (s, c) = angle.sin_cos();
        cos_phi[k] = c;
        sin_phi[k] = s;
        if k == 0 {
            cos_phi[q] = 0.0;
            sin_phi[q] = 1.0;
            cos_phi[2 * q] = -1.0;
            sin_phi[2 * q] = 0.0;
            cos_phi[3 * q] = 0.0;
            sin_phi[3 * q] = -1.0;
        } else {
            cos_phi[2 * q - k] = -c;
            sin_phi[2 * q - k] = s;
            cos_phi[2 * q + k] = -c;
            sin_phi[2 * q + k] = -s;
            cos_phi[4 * q - k] = c;
            sin_phi[4 * q - k] = -s;
        }
    }

    let ring_vert = |x: f64, idx: usize| -> Vector3<f64> {
        let i = idx % n_az;
        Vector3::new(x, r * cos_phi[i], r * sin_phi[i])
    };
    let rot180_x = |v: Vector3<f64>| -> Vector3<f64> { Vector3::new(v.x, -v.y, -v.z) };
    let mut tris = Vec::with_capacity(n_az * 4);

    let push_symmetric_pair = |out: &mut Vec<[Vector3<f64>; 3]>, tri: [Vector3<f64>; 3]| {
        out.push(tri);
        out.push([rot180_x(tri[0]), rot180_x(tri[1]), rot180_x(tri[2])]);
    };

    //Tapa frontal (+X), manto cilíndrico y tapa trasera (-X)
    let front_c = Vector3::new(half_l, 0.0, 0.0);
    let aft_c = Vector3::new(-half_l, 0.0, 0.0);
    for i in 0..half_az {
        let f0 = ring_vert(half_l, i);
        let f1 = ring_vert(half_l, i + 1);
        let a0 = ring_vert(-half_l, i);
        let a1 = ring_vert(-half_l, i + 1);

        push_symmetric_pair(&mut tris, [front_c, f0, f1]);
        if i >= q {
            push_symmetric_pair(&mut tris, [f0, a0, f1]);
            push_symmetric_pair(&mut tris, [f1, a0, a1]);
        } else {
            push_symmetric_pair(&mut tris, [f0, a1, f1]);
            push_symmetric_pair(&mut tris, [f0, a0, a1]);
        }
        push_symmetric_pair(&mut tris, [aft_c, a1, a0]);
    }

    for tri in &mut tris {
        let c = (tri[0] + tri[1] + tri[2]) / 3.0;
        let n = (tri[1] - tri[0]).cross(&(tri[2] - tri[0]));
        if n.dot(&c) < 0.0 {
            tri.swap(1, 2);
        }
    }

    let ref_area = PI * r * r;
    let ref_length = (2.0 * r).max(len);
    AeroMeshSoa::from_triangles(&tris, cg_body, ref_area, ref_length, initial_wall_temp_k)
}

//Genera un prisma rectangular cerrado centrado en (0, 0, 0) con 12 triángulos orientados hacia afuera
pub fn generate_box(
    half_extents_m: [f64; 3],
    cg_body: Vec3Body,
    initial_wall_temp_k: f64,
) -> AeroMeshSoa {
    let hx = if half_extents_m[0].is_finite() {
        half_extents_m[0].abs().max(MIN_DIM_M)
    } else {
        0.5
    };
    let hy = if half_extents_m[1].is_finite() {
        half_extents_m[1].abs().max(MIN_DIM_M)
    } else {
        0.5
    };
    let hz = if half_extents_m[2].is_finite() {
        half_extents_m[2].abs().max(MIN_DIM_M)
    } else {
        0.5
    };

    let v000 = Vector3::new(-hx, -hy, -hz);
    let v001 = Vector3::new(-hx, -hy, hz);
    let v010 = Vector3::new(-hx, hy, -hz);
    let v011 = Vector3::new(-hx, hy, hz);
    let v100 = Vector3::new(hx, -hy, -hz);
    let v101 = Vector3::new(hx, -hy, hz);
    let v110 = Vector3::new(hx, hy, -hz);
    let v111 = Vector3::new(hx, hy, hz);

    let mut tris = [
        //Cara +X
        [v100, v110, v111],
        [v100, v111, v101],
        //Cara -X
        [v000, v001, v011],
        [v000, v011, v010],
        //Cara +Y
        [v010, v011, v111],
        [v010, v111, v110],
        //Cara -Y
        [v000, v100, v101],
        [v000, v101, v001],
        //Cara +Z
        [v001, v101, v111],
        [v001, v111, v011],
        //Cara -Z
        [v000, v010, v110],
        [v000, v110, v100],
    ];

    for tri in &mut tris {
        let c = (tri[0] + tri[1] + tri[2]) / 3.0;
        let n = (tri[1] - tri[0]).cross(&(tri[2] - tri[0]));
        if n.dot(&c) < 0.0 {
            tri.swap(1, 2);
        }
    }

    let ref_area = 4.0 * hy * hz;
    let ref_length = 2.0 * hx.max(hy).max(hz);
    AeroMeshSoa::from_triangles(&tris, cg_body, ref_area, ref_length, initial_wall_temp_k)
}

fn build_symmetric_azimuth_table<const N: usize>() -> ([f64; N], [f64; N]) {
    let q = N / 4;
    let mut cos_phi = [0.0_f64; N];
    let mut sin_phi = [0.0_f64; N];
    for k in 0..q {
        let angle = (k as f64) * (2.0 * PI / (N as f64));
        let (s, c) = angle.sin_cos();
        cos_phi[k] = c;
        sin_phi[k] = s;
        if k == 0 {
            cos_phi[q] = 0.0;
            sin_phi[q] = 1.0;
            cos_phi[2 * q] = -1.0;
            sin_phi[2 * q] = 0.0;
            cos_phi[3 * q] = 0.0;
            sin_phi[3 * q] = -1.0;
        } else {
            cos_phi[2 * q - k] = -c;
            sin_phi[2 * q - k] = s;
            cos_phi[2 * q + k] = -c;
            sin_phi[2 * q + k] = -s;
            cos_phi[4 * q - k] = c;
            sin_phi[4 * q - k] = -s;
        }
    }
    (cos_phi, sin_phi)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_closed_and_aligned(mesh: &AeroMeshSoa) {
        assert!(mesh.panel_count() > 0);
        assert_eq!((mesh.centroids_x.as_ptr() as usize) % 64, 0);
        assert_eq!((mesh.normals_x.as_ptr() as usize) % 64, 0);
        assert_eq!((mesh.areas.as_ptr() as usize) % 64, 0);

        let mut sx = 0.0;
        let mut sy = 0.0;
        let mut sz = 0.0;
        let mut total_area = 0.0;
        for i in 0..mesh.panel_count() {
            let a = mesh.areas.as_slice()[i];
            let nx = mesh.normals_x.as_slice()[i];
            let ny = mesh.normals_y.as_slice()[i];
            let nz = mesh.normals_z.as_slice()[i];
            assert!(a > 0.0);
            assert!((nx * nx + ny * ny + nz * nz - 1.0).abs() < 1e-12);
            total_area += a;
            sx += a * nx;
            sy += a * ny;
            sz += a * nz;
        }
        assert!(total_area > 0.0);
        assert!(
            sx.abs() < 1e-12 && sy.abs() < 1e-12 && sz.abs() < 1e-12,
            "superficie no cerrada: ({sx}, {sy}, {sz})"
        );
    }

    #[test]
    fn all_four_generic_aero_shapes_satisfy_divergence_theorem_and_alignment() {
        let shapes = [
            AeroShape::GeodesicSphere {
                radius_m: 1.25,
                subdivisions: 2,
            },
            AeroShape::SphereCone {
                half_angle_rad: 68.0_f64.to_radians(),
                r_base: 2.0,
                r_nose: 0.9,
                total_length_m: Some(2.6),
                aft_cap_radius_m: Some(0.4),
            },
            AeroShape::Cylinder {
                radius_m: 1.1,
                length_m: 3.4,
                radial_segments: 24,
            },
            AeroShape::Box {
                half_extents_m: [1.5, 0.8, 0.6],
            },
        ];

        for shape in &shapes {
            let mesh = generate_aero_mesh(shape, Vec3Body::zero(), 240.0);
            assert_closed_and_aligned(&mesh);
        }

        //Verifica área superficial exacta del prisma rectangular: 8*(hx*hy + hy*hz + hz*hx)
        let box_mesh = generate_box([1.5, 0.8, 0.6], Vec3Body::zero(), 240.0);
        assert_eq!(box_mesh.panel_count(), 12);
        let box_area: f64 = box_mesh.areas.as_slice().iter().sum();
        let expected_box_area = 8.0 * (1.5 * 0.8 + 0.8 * 0.6 + 0.6 * 1.5);
        assert!((box_area - expected_box_area).abs() < 1e-12);
    }

    #[test]
    fn aero_shape_roundtrips_json_and_handles_minimal_sphere_cone() {
        let minimal_json = r#"{"shape":"sphere_cone","half_angle_rad":1.15,"r_base":1.8,"r_nose":0.7}"#;
        let parsed: AeroShape = serde_json::from_str(minimal_json).expect("JSON válido");
        let mesh = generate_aero_mesh(&parsed, Vec3Body::zero(), 250.0);
        assert_closed_and_aligned(&mesh);
    }
}
