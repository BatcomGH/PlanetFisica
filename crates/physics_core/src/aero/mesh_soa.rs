//Malla aerodinámica cerrada en formato Structure of Arrays (SoA) alineado a 64 bytes con generadores analíticos.

use core::f64::consts::PI;
use nalgebra::Vector3;

use crate::math::frames::{QuatBodyToLocal, Vec3Body};

//Parámetros geométricos de una cápsula genérica de cono-esfera cerrada (ápice frontal en x=0, eje hacia -X)
#[derive(Debug, Clone, Copy)]
pub struct SphereConeParams {
    pub nose_radius_m: f64,
    pub max_radius_m: f64,
    pub half_cone_deg: f64,
    pub total_length_m: f64,
    pub aft_cap_radius_m: f64,
    pub ref_area_m2: f64,
    pub ref_length_m: f64,
}

impl SphereConeParams {
    #[inline]
    pub fn new(
        nose_radius_m: f64,
        diameter_m: f64,
        half_cone_deg: f64,
        total_length_m: f64,
        aft_cap_radius_m: f64,
    ) -> Self {
        let max_radius_m = (diameter_m * 0.5).max(1e-4);
        Self {
            nose_radius_m: nose_radius_m.max(1e-4),
            max_radius_m,
            half_cone_deg: half_cone_deg.clamp(5.0, 89.0),
            total_length_m: total_length_m.max(1e-4),
            aft_cap_radius_m: aft_cap_radius_m.clamp(1e-4, max_radius_m),
            ref_area_m2: PI * max_radius_m * max_radius_m,
            ref_length_m: diameter_m.max(1e-4),
        }
    }
}

//Bloque de 64 bytes (8 x f64) que garantiza alineación de línea de caché y múltiplo exacto de carriles SIMD
#[repr(C, align(64))]
#[derive(Debug, Clone, Copy)]
pub struct CacheLineF64([f64; 8]);

#[derive(Debug, Clone)]
pub struct AlignedF64Array {
    blocks: Box<[CacheLineF64]>,
    len: usize,
}

impl AlignedF64Array {
    pub fn filled(len: usize, active_val: f64, pad_val: f64) -> Self {
        let block_count = len.div_ceil(8).max(1);
        let mut vec = vec![CacheLineF64([pad_val; 8]); block_count];
        for i in 0..len {
            vec[i / 8].0[i % 8] = active_val;
        }
        Self {
            blocks: vec.into_boxed_slice(),
            len,
        }
    }

    pub fn from_slice_padded(values: &[f64], pad_val: f64) -> Self {
        let len = values.len();
        let block_count = len.div_ceil(8).max(1);
        let mut vec = vec![CacheLineF64([pad_val; 8]); block_count];
        for (i, &v) in values.iter().enumerate() {
            vec[i / 8].0[i % 8] = v;
        }
        Self {
            blocks: vec.into_boxed_slice(),
            len,
        }
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub fn padded_len(&self) -> usize {
        self.blocks.len() * 8
    }

    #[inline]
    pub fn as_ptr(&self) -> *const f64 {
        self.blocks.as_ptr() as *const f64
    }

    #[inline]
    pub fn as_mut_ptr(&mut self) -> *mut f64 {
        self.blocks.as_mut_ptr() as *mut f64
    }

    #[inline]
    pub fn as_slice(&self) -> &[f64] {
        //Seguro: CacheLineF64 es #[repr(C, align(64))] con [f64; 8] contiguos sin relleno interno
        unsafe { core::slice::from_raw_parts(self.as_ptr(), self.len) }
    }

    #[inline]
    pub fn as_padded_slice(&self) -> &[f64] {
        //Seguro: expone la totalidad de los bloques contiguos de 8 x f64
        unsafe { core::slice::from_raw_parts(self.as_ptr(), self.padded_len()) }
    }

    #[inline]
    pub fn as_mut_slice(&mut self) -> &mut [f64] {
        let len = self.len;
        //Seguro: longitud acotada a los elementos inicializados
        unsafe { core::slice::from_raw_parts_mut(self.as_mut_ptr(), len) }
    }
}

#[derive(Debug, Clone)]
pub struct AeroMeshSoa {
    pub centroids_x: AlignedF64Array,
    pub centroids_y: AlignedF64Array,
    pub centroids_z: AlignedF64Array,
    pub normals_x: AlignedF64Array,
    pub normals_y: AlignedF64Array,
    pub normals_z: AlignedF64Array,
    pub areas: AlignedF64Array,
    pub wall_temps: AlignedF64Array,
    pub ablation_depths: AlignedF64Array,
    panel_count: usize,
    padded_count: usize,
    cg_body: Vec3Body,
    ref_area_m2: f64,
    ref_length_m: f64,
}

impl AeroMeshSoa {
    //Construye la malla SoA a partir de una lista de triángulos orientados hacia afuera
    pub fn from_triangles(
        triangles: &[[Vector3<f64>; 3]],
        cg_body: Vec3Body,
        ref_area_m2: f64,
        ref_length_m: f64,
        initial_wall_temp_k: f64,
    ) -> Self {
        let mut cx = Vec::with_capacity(triangles.len());
        let mut cy = Vec::with_capacity(triangles.len());
        let mut cz = Vec::with_capacity(triangles.len());
        let mut nx = Vec::with_capacity(triangles.len());
        let mut ny = Vec::with_capacity(triangles.len());
        let mut nz = Vec::with_capacity(triangles.len());
        let mut areas = Vec::with_capacity(triangles.len());

        for tri in triangles {
            let e1 = tri[1] - tri[0];
            let e2 = tri[2] - tri[0];
            let cross = e1.cross(&e2);
            let double_area = cross.norm();
            if double_area <= 1e-14 {
                continue;
            }
            let n = cross / double_area;
            let c = (tri[0] + tri[1] + tri[2]) / 3.0;
            cx.push(c.x);
            cy.push(c.y);
            cz.push(c.z);
            nx.push(n.x);
            ny.push(n.y);
            nz.push(n.z);
            areas.push(0.5 * double_area);
        }

        let panel_count = areas.len();
        let t_init = initial_wall_temp_k.max(1.0);
        //Carriles de relleno con área 0.0 y normal unitaria válida para ejecución SIMD sin ramas
        let centroids_x = AlignedF64Array::from_slice_padded(&cx, 0.0);
        let padded_count = centroids_x.padded_len();

        Self {
            centroids_x,
            centroids_y: AlignedF64Array::from_slice_padded(&cy, 0.0),
            centroids_z: AlignedF64Array::from_slice_padded(&cz, 0.0),
            normals_x: AlignedF64Array::from_slice_padded(&nx, 1.0),
            normals_y: AlignedF64Array::from_slice_padded(&ny, 0.0),
            normals_z: AlignedF64Array::from_slice_padded(&nz, 0.0),
            areas: AlignedF64Array::from_slice_padded(&areas, 0.0),
            wall_temps: AlignedF64Array::filled(panel_count, t_init, t_init),
            ablation_depths: AlignedF64Array::filled(panel_count, 0.0, 0.0),
            panel_count,
            padded_count,
            cg_body,
            ref_area_m2: ref_area_m2.max(1e-6),
            ref_length_m: ref_length_m.max(1e-6),
        }
    }

    //Genera una esfera geodésica cerrada (20 * 4^subdivisions triángulos; subdivisions=2 -> 320 paneles)
    pub fn geodesic_sphere(
        radius_m: f64,
        subdivisions: u32,
        cg_body: Vec3Body,
        initial_wall_temp_k: f64,
    ) -> Self {
        crate::aero::generators::generate_geodesic_sphere(
            radius_m,
            subdivisions,
            cg_body,
            initial_wall_temp_k,
        )
    }

    //Genera una malla cerrada de cono-esfera (ápice frontal en x=0, eje de simetría hacia -X)
    pub fn sphere_cone(
        params: SphereConeParams,
        cg_body: Vec3Body,
        initial_wall_temp_k: f64,
    ) -> Self {
        crate::aero::generators::generate_sphere_cone(params, cg_body, initial_wall_temp_k)
    }

    //Genera el cono-esfera con centroides respecto al origen estructural fijo (CG dinámico leído por tick)
    pub fn sphere_cone_structural(params: SphereConeParams, initial_wall_temp_k: f64) -> Self {
        Self::sphere_cone(params, Vec3Body::zero(), initial_wall_temp_k)
    }

    //Devuelve una copia con todos los paneles y el CG rotados en marco BODY por un cuaternión dado
    pub fn rotated_in_body(&self, q: QuatBodyToLocal) -> Self {
        let mut copy = self.clone();
        let n = self.panel_count;
        for i in 0..n {
            let c = Vec3Body::new(
                self.centroids_x.as_slice()[i],
                self.centroids_y.as_slice()[i],
                self.centroids_z.as_slice()[i],
            );
            let nr = Vec3Body::new(
                self.normals_x.as_slice()[i],
                self.normals_y.as_slice()[i],
                self.normals_z.as_slice()[i],
            );
            let c_rot = q.0.transform_vector(&c.0);
            let n_rot = q.0.transform_vector(&nr.0);
            copy.centroids_x.as_mut_slice()[i] = c_rot.x;
            copy.centroids_y.as_mut_slice()[i] = c_rot.y;
            copy.centroids_z.as_mut_slice()[i] = c_rot.z;
            copy.normals_x.as_mut_slice()[i] = n_rot.x;
            copy.normals_y.as_mut_slice()[i] = n_rot.y;
            copy.normals_z.as_mut_slice()[i] = n_rot.z;
        }
        copy.cg_body = Vec3Body(q.0.transform_vector(&self.cg_body.0));
        copy
    }

    #[inline]
    pub fn panel_count(&self) -> usize {
        self.panel_count
    }

    #[inline]
    pub fn padded_count(&self) -> usize {
        self.padded_count
    }

    #[inline]
    pub fn cg_body(&self) -> Vec3Body {
        self.cg_body
    }

    #[inline]
    pub fn cg_body_array(&self) -> [f64; 3] {
        [self.cg_body.x(), self.cg_body.y(), self.cg_body.z()]
    }

    #[inline]
    pub fn set_cg_body(&mut self, cg_body: Vec3Body) {
        self.cg_body = cg_body;
    }

    #[inline]
    pub fn ref_area_m2(&self) -> f64 {
        self.ref_area_m2
    }

    #[inline]
    pub fn ref_length_m(&self) -> f64 {
        self.ref_length_m
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn soa_arrays_are_64_byte_aligned_and_closed_surface_sums_to_zero() {
        let sphere = AeroMeshSoa::geodesic_sphere(1.5, 2, Vec3Body::zero(), 220.0);
        assert_eq!(sphere.panel_count(), 320);
        assert_eq!((sphere.centroids_x.as_ptr() as usize) % 64, 0);
        assert_eq!((sphere.normals_x.as_ptr() as usize) % 64, 0);
        assert_eq!((sphere.areas.as_ptr() as usize) % 64, 0);
        assert_eq!((sphere.wall_temps.as_ptr() as usize) % 64, 0);

        let cone_params = SphereConeParams::new(0.8, 3.2, 65.0, 2.2, 0.35);
        let aeroshell = AeroMeshSoa::sphere_cone(cone_params, Vec3Body::new(-0.7, 0.0, 0.0), 220.0);
        assert!(aeroshell.panel_count() >= 100 && aeroshell.panel_count() <= 300);

        //Teorema de la divergencia: en toda superficie cerrada, sum(A_i * n_i) == 0
        for mesh in [&sphere, &aeroshell] {
            let mut sx = 0.0;
            let mut sy = 0.0;
            let mut sz = 0.0;
            for i in 0..mesh.panel_count() {
                let a = mesh.areas.as_slice()[i];
                sx += a * mesh.normals_x.as_slice()[i];
                sy += a * mesh.normals_y.as_slice()[i];
                sz += a * mesh.normals_z.as_slice()[i];
            }
            assert!(sx.abs() < 1e-13 && sy.abs() < 1e-13 && sz.abs() < 1e-13);
        }
    }
}
