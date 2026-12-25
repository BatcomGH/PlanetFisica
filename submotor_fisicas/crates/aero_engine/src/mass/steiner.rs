//Ensamblaje dinámico de masa e inercia mediante Teorema de Steiner y diagonalización de mano derecha.

use nalgebra::{Matrix3, Rotation3, SymmetricEigen, UnitQuaternion, Vector3};
use rapier3d_f64::prelude::{MassProperties, Rotation, Vector};

use crate::math::frames::Vec3Body;

pub const MAX_SUBMASSES: usize = 16;
pub const MIN_TOTAL_MASS_KG: f64 = 1e-3;
pub const MIN_PRINCIPAL_INERTIA_KG_M2: f64 = 1e-4;

//Subcomponente rígido en coordenadas estructurales fijas BODY (SI: kg, m, kg*m^2)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SubMass {
    pub mass: f64,
    pub pos_body: Vec3Body,
    pub inertia_local: Matrix3<f64>,
}

impl SubMass {
    #[inline]
    pub const fn zero() -> Self {
        Self {
            mass: 0.0,
            pos_body: Vec3Body::zero(),
            inertia_local: Matrix3::new(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        }
    }

    #[inline]
    pub fn new(mass: f64, pos_body: Vec3Body, inertia_local: Matrix3<f64>) -> Self {
        Self {
            mass: mass.max(0.0),
            pos_body,
            inertia_local,
        }
    }

    #[inline]
    pub fn point_mass(mass: f64, pos_body: Vec3Body) -> Self {
        Self {
            mass: mass.max(0.0),
            pos_body,
            inertia_local: Matrix3::zeros(),
        }
    }

    #[inline]
    pub fn with_diagonal_inertia(
        mass: f64,
        pos_body: Vec3Body,
        ixx: f64,
        iyy: f64,
        izz: f64,
    ) -> Self {
        Self {
            mass: mass.max(0.0),
            pos_body,
            inertia_local: Matrix3::from_diagonal(&Vector3::new(
                ixx.max(0.0),
                iyy.max(0.0),
                izz.max(0.0),
            )),
        }
    }

    //Esfera sólida homogénea: I = (2/5) * m * r^2 * E_3
    #[inline]
    pub fn solid_sphere(mass: f64, pos_body: Vec3Body, radius_m: f64) -> Self {
        let m = mass.max(0.0);
        let r = radius_m.max(0.0);
        let i_val = 0.4 * m * r * r;
        Self::with_diagonal_inertia(m, pos_body, i_val, i_val, i_val)
    }

    //Prisma rectangular sólido homogéneo con semiejes (hx, hy, hz) en metros
    #[inline]
    pub fn solid_cuboid(mass: f64, pos_body: Vec3Body, half_extents_m: Vec3Body) -> Self {
        let m = mass.max(0.0);
        let sx = (2.0 * half_extents_m.x().max(0.0)).powi(2);
        let sy = (2.0 * half_extents_m.y().max(0.0)).powi(2);
        let sz = (2.0 * half_extents_m.z().max(0.0)).powi(2);
        let c = m / 12.0;
        Self::with_diagonal_inertia(m, pos_body, c * (sy + sz), c * (sx + sz), c * (sx + sy))
    }
}

//Resultado completo de la composición de Steiner y su diagonalización en ejes principales
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CompositeInertiaResult {
    pub total_mass_kg: f64,
    pub cg_body: Vec3Body,
    pub inertia_total: Matrix3<f64>,
    pub principal_inertia: Vector3<f64>,
    pub principal_rotation_matrix: Matrix3<f64>,
    pub principal_frame: UnitQuaternion<f64>,
}

impl CompositeInertiaResult {
    #[inline]
    pub fn to_rapier_mass_properties(&self) -> MassProperties {
        let q = self.principal_frame.quaternion();
        let rot = Rotation::from_xyzw(q.i, q.j, q.k, q.w).normalize();
        MassProperties::with_principal_inertia_frame(
            self.cg_body.to_glam(),
            self.total_mass_kg.max(MIN_TOTAL_MASS_KG),
            Vector::new(
                self.principal_inertia.x.max(MIN_PRINCIPAL_INERTIA_KG_M2),
                self.principal_inertia.y.max(MIN_PRINCIPAL_INERTIA_KG_M2),
                self.principal_inertia.z.max(MIN_PRINCIPAL_INERTIA_KG_M2),
            ),
            rot,
        )
    }
}

//Guardia de mano derecha: si det(Q) < 0 invierte la tercera columna para eliminar reflexiones
#[inline]
pub fn ensure_right_handed_eigen_frame(
    mut q_mat: Matrix3<f64>,
) -> (Matrix3<f64>, UnitQuaternion<f64>) {
    if q_mat.determinant() < 0.0 {
        q_mat.column_mut(2).neg_mut();
    }
    let rot3 = Rotation3::from_matrix_unchecked(q_mat);
    let quat = UnitQuaternion::from_rotation_matrix(&rot3);
    (q_mat, quat)
}

//Diagonaliza un tensor de inercia simétrico 3x3 garantizando det(Q) = +1 y momentos >= 1e-4 kg*m^2
#[inline]
pub fn diagonalize_inertia_tensor(
    inertia_total: Matrix3<f64>,
) -> (Vector3<f64>, Matrix3<f64>, UnitQuaternion<f64>) {
    let symmetric = (inertia_total + inertia_total.transpose()) * 0.5;
    let eigen = SymmetricEigen::new(symmetric);
    let (q_mat, frame) = ensure_right_handed_eigen_frame(eigen.eigenvectors);
    let clamped = eigen.eigenvalues.map(|v| {
        if v.is_finite() {
            v.max(MIN_PRINCIPAL_INERTIA_KG_M2)
        } else {
            MIN_PRINCIPAL_INERTIA_KG_M2
        }
    });
    (clamped, q_mat, frame)
}

//Combina las submasas activas (bitmask u16) mediante el Teorema de Steiner en stack (cero heap)
pub fn assemble_steiner(
    components: &[SubMass; MAX_SUBMASSES],
    active_mask: u16,
) -> CompositeInertiaResult {
    let mut raw_mass = 0.0_f64;
    let mut weighted_pos = Vector3::zeros();

    for (idx, sub) in components.iter().enumerate() {
        if (active_mask & (1u16 << idx)) == 0 || sub.mass <= 0.0 {
            continue;
        }
        raw_mass += sub.mass;
        weighted_pos += sub.pos_body.0 * sub.mass;
    }

    let safe_mass = raw_mass.max(MIN_TOTAL_MASS_KG);
    let cg_vec = if raw_mass > 0.0 {
        weighted_pos / safe_mass
    } else {
        Vector3::zeros()
    };
    let cg_body = Vec3Body(cg_vec);

    let eye = Matrix3::identity();
    let mut inertia_total = Matrix3::zeros();

    for (idx, sub) in components.iter().enumerate() {
        if (active_mask & (1u16 << idx)) == 0 || sub.mass <= 0.0 {
            continue;
        }
        let d = sub.pos_body.0 - cg_vec;
        let d_norm_sq = d.norm_squared();
        let steiner_term = (eye * d_norm_sq - d * d.transpose()) * sub.mass;
        inertia_total += sub.inertia_local + steiner_term;
    }

    let (principal_inertia, principal_rotation_matrix, principal_frame) =
        diagonalize_inertia_tensor(inertia_total);

    CompositeInertiaResult {
        total_mass_kg: safe_mass,
        cg_body,
        inertia_total,
        principal_inertia,
        principal_rotation_matrix,
        principal_frame,
    }
}
