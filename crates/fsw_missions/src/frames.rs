//!Tipos geométricos locales de computadora de vuelo (BODY <-> LOCAL) sobre `nalgebra` sin depender de planta.

use core::ops::{Add, Neg, Sub};
use nalgebra::{Quaternion, UnitQuaternion, Vector3};

const NORM_EPS: f64 = 1e-12;

macro_rules! define_fsw_vec3 {
    ($name:ident) => {
        #[derive(Debug, Clone, Copy, PartialEq)]
        #[repr(transparent)]
        pub struct $name(pub Vector3<f64>);

        impl $name {
            #[inline]
            pub const fn new(x: f64, y: f64, z: f64) -> Self {
                Self(Vector3::new(x, y, z))
            }

            #[inline]
            pub const fn zero() -> Self {
                Self(Vector3::new(0.0, 0.0, 0.0))
            }

            #[inline]
            pub const fn from_array(a: [f64; 3]) -> Self {
                Self(Vector3::new(a[0], a[1], a[2]))
            }

            #[inline]
            pub fn to_array(self) -> [f64; 3] {
                [self.0.x, self.0.y, self.0.z]
            }

            #[inline]
            pub fn x(self) -> f64 {
                self.0.x
            }

            #[inline]
            pub fn y(self) -> f64 {
                self.0.y
            }

            #[inline]
            pub fn z(self) -> f64 {
                self.0.z
            }

            #[inline]
            pub fn norm_squared(self) -> f64 {
                self.0.norm_squared()
            }

            #[inline]
            pub fn norm(self) -> f64 {
                self.0.norm()
            }

            #[inline]
            pub fn dot(self, rhs: Self) -> f64 {
                self.0.dot(&rhs.0)
            }

            #[inline]
            pub fn cross(self, rhs: Self) -> Self {
                Self(self.0.cross(&rhs.0))
            }

            #[inline]
            pub fn scale(self, s: f64) -> Self {
                Self(self.0 * s)
            }

            #[inline]
            pub fn try_normalize(self) -> Option<Self> {
                let n = self.0.norm();
                if n > NORM_EPS {
                    Some(Self(self.0 / n))
                } else {
                    None
                }
            }
        }

        impl Add for $name {
            type Output = Self;

            #[inline]
            fn add(self, rhs: Self) -> Self {
                Self(self.0 + rhs.0)
            }
        }

        impl Sub for $name {
            type Output = Self;

            #[inline]
            fn sub(self, rhs: Self) -> Self {
                Self(self.0 - rhs.0)
            }
        }

        impl Neg for $name {
            type Output = Self;

            #[inline]
            fn neg(self) -> Self {
                Self(-self.0)
            }
        }
    };
}

define_fsw_vec3!(Vec3Local);
define_fsw_vec3!(Vec3Body);

///Rotación unitaria estimada a bordo desde el marco BODY hacia el marco tangente LOCAL.
#[derive(Debug, Clone, Copy, PartialEq)]
#[repr(transparent)]
pub struct QuatBodyToLocal(pub UnitQuaternion<f64>);

impl QuatBodyToLocal {
    #[inline]
    pub fn identity() -> Self {
        Self(UnitQuaternion::identity())
    }

    #[inline]
    pub fn from_xyzw(xyzw: [f64; 4]) -> Self {
        let q = Quaternion::new(xyzw[3], xyzw[0], xyzw[1], xyzw[2]);
        let n = q.norm();
        if n > NORM_EPS {
            Self(UnitQuaternion::new_normalize(q))
        } else {
            Self::identity()
        }
    }

    #[inline]
    pub fn to_xyzw(self) -> [f64; 4] {
        let q = self.0.quaternion();
        [q.i, q.j, q.k, q.w]
    }

    #[inline]
    pub fn body_to_local(self, v: Vec3Body) -> Vec3Local {
        Vec3Local(self.0.transform_vector(&v.0))
    }

    #[inline]
    pub fn local_to_body(self, v: Vec3Local) -> Vec3Body {
        Vec3Body(self.0.inverse_transform_vector(&v.0))
    }
}

///Rotación rígida de montaje (+90° alrededor de +Z) entre marco de cápsula (+X nariz) y etapa (+Y arriba).
#[inline]
pub fn body_x_to_y_mount_quat() -> QuatBodyToLocal {
    QuatBodyToLocal(UnitQuaternion::from_axis_angle(
        &Vector3::z_axis(),
        core::f64::consts::FRAC_PI_2,
    ))
}
