//Tipos fuertes para impedir mezclar vectores o cuaterniones entre marcos MCMF, LOCAL, BODY y WIND.

use core::ops::{Add, Neg, Sub};
use glamx::{DQuat, DVec3};
use nalgebra::{Matrix3, UnitQuaternion, Vector3};

const NORM_EPS: f64 = 1e-12;

macro_rules! define_frame_vec3 {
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

            //Normaliza con guarda explícita contra vector nulo
            #[inline]
            pub fn try_normalize(self) -> Option<Self> {
                let n = self.0.norm();
                if n > NORM_EPS {
                    Some(Self(self.0 / n))
                } else {
                    None
                }
            }

            #[inline]
            pub fn to_glam(self) -> DVec3 {
                DVec3::new(self.0.x, self.0.y, self.0.z)
            }

            #[inline]
            pub fn from_glam(v: DVec3) -> Self {
                Self(Vector3::new(v.x, v.y, v.z))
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

//Vector en marco planetocéntrico fijo a Marte (Mars-Centered Mars-Fixed)
define_frame_vec3!(Vec3Mcmf);
//Vector en marco topocéntrico tangente local (+X=Este, +Y=Arriba, +Z=Sur)
define_frame_vec3!(Vec3Local);
//Vector fijo al centro de masa y ejes del vehículo
define_frame_vec3!(Vec3Body);
//Vector alineado al flujo aerodinámico relativo
define_frame_vec3!(Vec3Wind);

//Rotación unitaria desde marco BODY hacia marco LOCAL
#[derive(Debug, Clone, Copy, PartialEq)]
#[repr(transparent)]
pub struct QuatBodyToLocal(pub UnitQuaternion<f64>);

impl QuatBodyToLocal {
    #[inline]
    pub fn identity() -> Self {
        Self(UnitQuaternion::identity())
    }

    #[inline]
    pub fn from_glam(q: DQuat) -> Self {
        let norm = q.length();
        if norm > NORM_EPS {
            let uq = q / norm;
            Self(UnitQuaternion::new_normalize(nalgebra::Quaternion::new(
                uq.w, uq.x, uq.y, uq.z,
            )))
        } else {
            Self::identity()
        }
    }

    #[inline]
    pub fn to_glam(self) -> DQuat {
        let q = self.0.quaternion();
        DQuat::from_xyzw(q.i, q.j, q.k, q.w)
    }

    #[inline]
    pub fn to_xyzw_f32(self) -> [f32; 4] {
        let q = self.0.quaternion();
        [q.i as f32, q.j as f32, q.k as f32, q.w as f32]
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

//Rotación unitaria desde marco BODY hacia marco MCMF
#[derive(Debug, Clone, Copy, PartialEq)]
#[repr(transparent)]
pub struct QuatBodyToMcmf(pub UnitQuaternion<f64>);

impl QuatBodyToMcmf {
    #[inline]
    pub fn identity() -> Self {
        Self(UnitQuaternion::identity())
    }

    #[inline]
    pub fn body_to_mcmf(self, v: Vec3Body) -> Vec3Mcmf {
        Vec3Mcmf(self.0.transform_vector(&v.0))
    }

    #[inline]
    pub fn mcmf_to_body(self, v: Vec3Mcmf) -> Vec3Body {
        Vec3Body(self.0.inverse_transform_vector(&v.0))
    }
}

//Base topocéntrica tangente (+X=Este, +Y=Arriba, +Z=Sur) respecto al marco MCMF planetario
#[derive(Debug, Clone, Copy)]
pub struct LocalTangentFrame {
    origin_mcmf: Vec3Mcmf,
    local_to_mcmf: Matrix3<f64>,
    mcmf_to_local: Matrix3<f64>,
}

impl LocalTangentFrame {
    //Construye la base topocéntrica en (lat_rad, lon_rad) a distancia radial radius_m
    pub fn from_planetocentric(lat_rad: f64, lon_rad: f64, radius_m: f64) -> Self {
        let cos_lat = lat_rad.cos();
        let sin_lat = lat_rad.sin();
        let cos_lon = lon_rad.cos();
        let sin_lon = lon_rad.sin();

        //Convención diestra: +X_mcmf=(0°N,0°E), +Y_mcmf=Polo Norte, -Z_mcmf=(0°N,90°E)
        let up = Vector3::new(cos_lat * cos_lon, sin_lat, -cos_lat * sin_lon);
        let east = Vector3::new(-sin_lon, 0.0, -cos_lon);
        let south = east.cross(&up);

        let local_to_mcmf = Matrix3::from_columns(&[east, up, south]);
        let mcmf_to_local = local_to_mcmf.transpose();
        let origin_mcmf = Vec3Mcmf(up * radius_m);

        Self {
            origin_mcmf,
            local_to_mcmf,
            mcmf_to_local,
        }
    }

    #[inline]
    pub fn origin_mcmf(&self) -> Vec3Mcmf {
        self.origin_mcmf
    }

    #[inline]
    pub fn direction_local_to_mcmf(&self, v: Vec3Local) -> Vec3Mcmf {
        Vec3Mcmf(self.local_to_mcmf * v.0)
    }

    #[inline]
    pub fn direction_mcmf_to_local(&self, v: Vec3Mcmf) -> Vec3Local {
        Vec3Local(self.mcmf_to_local * v.0)
    }

    #[inline]
    pub fn point_local_to_mcmf(&self, p: Vec3Local) -> Vec3Mcmf {
        self.origin_mcmf + self.direction_local_to_mcmf(p)
    }

    #[inline]
    pub fn point_mcmf_to_local(&self, p: Vec3Mcmf) -> Vec3Local {
        self.direction_mcmf_to_local(p - self.origin_mcmf)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::{JEZERO_LANDING_LAT_DEG, JEZERO_LANDING_LON_DEG, JEZERO_LANDING_RADIUS_M};

    #[test]
    fn body_local_roundtrip_preserves_vector() {
        let q = QuatBodyToLocal(UnitQuaternion::from_euler_angles(0.37, -1.12, 0.54));
        let v_body = Vec3Body::new(1.5, -2.25, 4.75);
        let v_local = q.body_to_local(v_body);
        let recovered = q.local_to_body(v_local);
        assert!((recovered - v_body).norm() < 1e-14);
    }

    #[test]
    fn tangent_frame_is_orthonormal_and_right_handed() {
        let frame = LocalTangentFrame::from_planetocentric(
            JEZERO_LANDING_LAT_DEG.to_radians(),
            JEZERO_LANDING_LON_DEG.to_radians(),
            JEZERO_LANDING_RADIUS_M,
        );
        let det = frame.local_to_mcmf.determinant();
        assert!((det - 1.0).abs() < 1e-14);

        let p_local = Vec3Local::new(1250.0, 125_000.0, -840.0);
        let p_mcmf = frame.point_local_to_mcmf(p_local);
        let recovered = frame.point_mcmf_to_local(p_mcmf);
        assert!((recovered - p_local).norm() < 1e-9);
    }
}
