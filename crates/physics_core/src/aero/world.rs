//Pool aerodinámico y térmico global multi-cuerpo en SoA alineado a 64 bytes (Zero-Heap en step()).

use std::alloc::{alloc_zeroed, handle_alloc_error, Layout};
use std::ptr::{addr_of_mut, write};

use rapier3d_f64::prelude::RigidBodyHandle;

pub use crate::aero::damping::{PitchDampingModel, CMQ_LUT_LEN};
use crate::aero::mesh_soa::AeroMeshSoa;
pub use crate::aero::surfaces::{ControlSurface, MAX_CONTROL_SURFACES};
use crate::config::DEFAULT_INITIAL_WALL_TEMP_K;
pub use crate::thermal::failure::{
    ThermalFailureCause, ThermalFailureEvent, ThermalFailureQueue, MAX_THERMAL_EVENTS,
};
pub use crate::thermal::materials::{ThermalMaterial, MAX_THERMAL_MATERIALS};

//Capacidad fija de cuerpos aerodinámicos y paneles contiguos en AeroWorld
pub const MAX_AERO_BODIES: usize = 32;
pub const MAX_AERO_PANELS: usize = 4096;

//Múltiplo de carriles por cuerpo para alinear cada slice a línea de caché de 64 bytes (8 x f64)
const PANEL_ALIGN_LANES: usize = 8;

//Descriptor por cuerpo dentro del pool contiguo AeroWorld
#[derive(Debug, Clone, Copy)]
pub struct AeroBodySlice {
    pub rb_handle: RigidBodyHandle,
    pub mass_id: u16,
    pub panel_start: u32,
    pub panel_count: u32,
    pub l_ref: f64,
    pub a_ref: f64,
    pub r_nose: f64,
    pub has_cmq_lut: bool,
    pub cmq_mach_max: f64,
    pub cmq_lut: [f64; CMQ_LUT_LEN],
    pub active_exposure: u8,
    pub active: bool,
}

impl AeroBodySlice {
    //Descriptor inactivo por defecto con handle centinela inválido de Rapier
    #[inline]
    pub fn inactive() -> Self {
        Self {
            rb_handle: RigidBodyHandle::invalid(),
            mass_id: 0,
            panel_start: 0,
            panel_count: 0,
            l_ref: 1.0,
            a_ref: 1.0,
            r_nose: 1.0,
            has_cmq_lut: false,
            cmq_mach_max: 1.0,
            cmq_lut: [0.0; CMQ_LUT_LEN],
            active_exposure: 0xFF,
            active: false,
        }
    }

    //Número de paneles redondeado al siguiente múltiplo de 8 para cargas SIMD alineadas sin resto
    #[inline(always)]
    pub const fn padded_panel_count(&self) -> usize {
        let count = self.panel_count as usize;
        if count == 0 {
            0
        } else {
            count.div_ceil(PANEL_ALIGN_LANES) * PANEL_ALIGN_LANES
        }
    }

    //Asigna o actualiza la curva C_mq(M) específica de este cuerpo
    #[inline]
    pub fn set_damping(&mut self, damping: PitchDampingModel) {
        self.has_cmq_lut = damping.has_cmq_lut;
        self.cmq_mach_max = damping.cmq_mach_max.max(1e-6);
        self.cmq_lut = damping.cmq_lut;
    }
}

//Parámetros de registro de un nuevo cuerpo aerodinámico en AeroWorld
pub struct AeroBodyRegistration<'a> {
    pub rb_handle: RigidBodyHandle,
    pub mass_id: u16,
    pub mesh: &'a AeroMeshSoa,
    pub r_nose: f64,
    pub damping: PitchDampingModel,
    pub default_material_id: u8,
    pub panel_material_ids: Option<&'a [u8]>,
    pub active_exposure: u8,
}

//Pool global en formato SoA alineado a 64 bytes para evaluación SIMD128 y SEB multi-cuerpo
#[repr(C, align(64))]
pub struct AeroWorld {
    //Coordenadas en marco BODY estructural
    pub base_cx: [f64; MAX_AERO_PANELS],
    pub base_cy: [f64; MAX_AERO_PANELS],
    pub base_cz: [f64; MAX_AERO_PANELS],
    pub base_nx: [f64; MAX_AERO_PANELS],
    pub base_ny: [f64; MAX_AERO_PANELS],
    pub base_nz: [f64; MAX_AERO_PANELS],

    //Coordenadas activas evaluadas por los kernels aerodinámico y térmico
    pub cx: [f64; MAX_AERO_PANELS],
    pub cy: [f64; MAX_AERO_PANELS],
    pub cz: [f64; MAX_AERO_PANELS],
    pub nx: [f64; MAX_AERO_PANELS],
    pub ny: [f64; MAX_AERO_PANELS],
    pub nz: [f64; MAX_AERO_PANELS],
    pub area: [f64; MAX_AERO_PANELS],

    //Estado térmico, material, máscara de exposición y banderas de fallo por panel
    pub wall_temp: [f64; MAX_AERO_PANELS],
    pub ablation_depth: [f64; MAX_AERO_PANELS],
    pub material_id: [u8; MAX_AERO_PANELS],
    pub exposure_bit: [u8; MAX_AERO_PANELS],
    pub panel_failed: [u8; MAX_AERO_PANELS],

    //Descriptores de cuerpos, superficies articuladas, materiales y cola de fallos térmicos
    pub bodies: [AeroBodySlice; MAX_AERO_BODIES],
    pub body_count: usize,
    pub surfaces: [ControlSurface; MAX_CONTROL_SURFACES],
    pub surface_count: usize,
    pub materials: [ThermalMaterial; MAX_THERMAL_MATERIALS],
    pub material_count: usize,
    pub thermal_failures: ThermalFailureQueue,
    panel_cursor: u32,
}

impl AeroWorld {
    //Asigna el pool directamente en heap alineado a 64 bytes sin colocar el struct en la pila
    pub fn new_boxed() -> Box<Self> {
        let layout = Layout::new::<Self>();
        //Seguro: Layout::new::<Self>() tiene tamaño no nulo y alineación exacta de 64 bytes
        let raw = unsafe { alloc_zeroed(layout) as *mut Self };
        if raw.is_null() {
            handle_alloc_error(layout);
        }

        //Seguro: escribe los valores iniciales no nulos sobre la memoria recién asignada y puesta a cero
        unsafe {
            let base_nx_ptr = addr_of_mut!((*raw).base_nx).cast::<f64>();
            let nx_ptr = addr_of_mut!((*raw).nx).cast::<f64>();
            let wall_temp_ptr = addr_of_mut!((*raw).wall_temp).cast::<f64>();
            let exp_ptr = addr_of_mut!((*raw).exposure_bit).cast::<u8>();
            for i in 0..MAX_AERO_PANELS {
                write(base_nx_ptr.add(i), 1.0);
                write(nx_ptr.add(i), 1.0);
                write(wall_temp_ptr.add(i), DEFAULT_INITIAL_WALL_TEMP_K);
                write(exp_ptr.add(i), 0xFF);
            }

            let bodies_ptr = addr_of_mut!((*raw).bodies).cast::<AeroBodySlice>();
            for i in 0..MAX_AERO_BODIES {
                write(bodies_ptr.add(i), AeroBodySlice::inactive());
            }

            let surfaces_ptr = addr_of_mut!((*raw).surfaces).cast::<ControlSurface>();
            for i in 0..MAX_CONTROL_SURFACES {
                write(surfaces_ptr.add(i), ControlSurface::inactive());
            }

            let mats_ptr = addr_of_mut!((*raw).materials).cast::<ThermalMaterial>();
            let default_mat = ThermalMaterial::default();
            for i in 0..MAX_THERMAL_MATERIALS {
                write(mats_ptr.add(i), default_mat);
            }
            write(addr_of_mut!((*raw).material_count), 1);
            write(addr_of_mut!((*raw).thermal_failures), ThermalFailureQueue::new());

            Box::from_raw(raw)
        }
    }

    //Registra un material térmico en el siguiente slot libre devolviendo su material_id
    pub fn register_material(&mut self, material: ThermalMaterial) -> Option<u8> {
        if self.material_count >= MAX_THERMAL_MATERIALS {
            return None;
        }
        let id = self.material_count;
        self.materials[id] = material;
        self.material_count += 1;
        Some(id as u8)
    }

    //Reutiliza un material idéntico ya registrado o añade uno nuevo si hay capacidad disponible
    pub fn register_or_find_material(&mut self, material: ThermalMaterial) -> Option<u8> {
        for idx in 0..self.material_count {
            if thermal_materials_bit_eq(&self.materials[idx], &material) {
                return Some(idx as u8);
            }
        }
        self.register_material(material)
    }

    //Sobrescribe explícitamente un slot de material térmico válido (0..MAX_THERMAL_MATERIALS)
    pub fn set_material(&mut self, id: u8, material: ThermalMaterial) -> bool {
        let idx = id as usize;
        if idx >= MAX_THERMAL_MATERIALS {
            return false;
        }
        self.materials[idx] = material;
        if idx + 1 > self.material_count {
            self.material_count = idx + 1;
        }
        true
    }

    //Indexación sin ramas sobre la tabla fija de materiales (MAX_THERMAL_MATERIALS = 16)
    #[inline(always)]
    pub fn material(&self, material_id: u8) -> &ThermalMaterial {
        &self.materials[(material_id as usize) & (MAX_THERMAL_MATERIALS - 1)]
    }

    //Registra un cuerpo aerodinámico copiando su malla a un tramo contiguo alineado a 8 paneles
    pub fn register_body(&mut self, reg: AeroBodyRegistration<'_>) -> Option<usize> {
        if self.body_count >= MAX_AERO_BODIES {
            return None;
        }
        let count = reg.mesh.panel_count();
        let start = self.panel_cursor as usize;
        let padded = if count == 0 {
            0
        } else {
            count.div_ceil(PANEL_ALIGN_LANES) * PANEL_ALIGN_LANES
        };
        if start + padded > MAX_AERO_PANELS {
            return None;
        }

        let src_cx = reg.mesh.centroids_x.as_slice();
        let src_cy = reg.mesh.centroids_y.as_slice();
        let src_cz = reg.mesh.centroids_z.as_slice();
        let src_nx = reg.mesh.normals_x.as_slice();
        let src_ny = reg.mesh.normals_y.as_slice();
        let src_nz = reg.mesh.normals_z.as_slice();
        let src_area = reg.mesh.areas.as_slice();
        let src_tw = reg.mesh.wall_temps.as_slice();
        let src_abl = reg.mesh.ablation_depths.as_slice();

        let default_mat = reg.default_material_id & ((MAX_THERMAL_MATERIALS - 1) as u8);

        for local_i in 0..count {
            let dst = start + local_i;
            self.base_cx[dst] = src_cx[local_i];
            self.base_cy[dst] = src_cy[local_i];
            self.base_cz[dst] = src_cz[local_i];
            self.base_nx[dst] = src_nx[local_i];
            self.base_ny[dst] = src_ny[local_i];
            self.base_nz[dst] = src_nz[local_i];

            self.cx[dst] = src_cx[local_i];
            self.cy[dst] = src_cy[local_i];
            self.cz[dst] = src_cz[local_i];
            self.nx[dst] = src_nx[local_i];
            self.ny[dst] = src_ny[local_i];
            self.nz[dst] = src_nz[local_i];
            self.area[dst] = src_area[local_i];

            self.wall_temp[dst] = src_tw[local_i].max(1.0);
            self.ablation_depth[dst] = src_abl[local_i].max(0.0);
            let mat_id = reg
                .panel_material_ids
                .and_then(|ids| ids.get(local_i).copied())
                .unwrap_or(default_mat)
                & ((MAX_THERMAL_MATERIALS - 1) as u8);
            self.material_id[dst] = mat_id;
            self.exposure_bit[dst] = 0xFF;
            self.panel_failed[dst] = 0;
        }

        //Rellena los carriles de padding hasta el múltiplo de 8 con área 0.0 para SIMD sin ramas
        for dst in (start + count)..(start + padded) {
            self.base_cx[dst] = 0.0;
            self.base_cy[dst] = 0.0;
            self.base_cz[dst] = 0.0;
            self.base_nx[dst] = 1.0;
            self.base_ny[dst] = 0.0;
            self.base_nz[dst] = 0.0;

            self.cx[dst] = 0.0;
            self.cy[dst] = 0.0;
            self.cz[dst] = 0.0;
            self.nx[dst] = 1.0;
            self.ny[dst] = 0.0;
            self.nz[dst] = 0.0;
            self.area[dst] = 0.0;

            self.wall_temp[dst] = DEFAULT_INITIAL_WALL_TEMP_K;
            self.ablation_depth[dst] = 0.0;
            self.material_id[dst] = 0;
            self.exposure_bit[dst] = 0;
            self.panel_failed[dst] = 0;
        }

        let body_idx = self.body_count;
        self.bodies[body_idx] = AeroBodySlice {
            rb_handle: reg.rb_handle,
            mass_id: reg.mass_id,
            panel_start: start as u32,
            panel_count: count as u32,
            l_ref: reg.mesh.ref_length_m().max(1e-6),
            a_ref: reg.mesh.ref_area_m2().max(1e-6),
            r_nose: reg.r_nose.max(1e-4),
            has_cmq_lut: reg.damping.has_cmq_lut,
            cmq_mach_max: reg.damping.cmq_mach_max.max(1e-6),
            cmq_lut: reg.damping.cmq_lut,
            active_exposure: reg.active_exposure,
            active: true,
        };
        self.body_count += 1;
        self.panel_cursor = (start + padded) as u32;
        Some(body_idx)
    }

    //Activa o desactiva un cuerpo sin liberar ni realocar su slice en el pool
    #[inline]
    pub fn set_body_active(&mut self, body_idx: usize, active: bool) {
        if body_idx < self.body_count {
            self.bodies[body_idx].active = active;
        }
    }

    //Asigna un material_id a un panel específico de un cuerpo registrado
    #[inline]
    pub fn set_body_panel_material(&mut self, body_idx: usize, local_panel_idx: usize, mat_id: u8) {
        if body_idx >= self.body_count {
            return;
        }
        let body = self.bodies[body_idx];
        if local_panel_idx < (body.panel_count as usize) {
            let dst = (body.panel_start as usize) + local_panel_idx;
            self.material_id[dst] = mat_id & ((MAX_THERMAL_MATERIALS - 1) as u8);
        }
    }

    //Asigna el mismo material_id a todos los paneles activos de un cuerpo registrado
    pub fn set_body_all_materials(&mut self, body_idx: usize, mat_id: u8) {
        if body_idx >= self.body_count {
            return;
        }
        let body = self.bodies[body_idx];
        let start = body.panel_start as usize;
        let end = start + (body.panel_count as usize);
        let clamped = mat_id & ((MAX_THERMAL_MATERIALS - 1) as u8);
        self.material_id[start..end].fill(clamped);
    }

    //Actualiza la máscara de bits de caras expuestas de un cuerpo para oclusión branchless
    #[inline]
    pub fn set_body_active_exposure(&mut self, body_idx: usize, active_exposure: u8) {
        if body_idx < self.body_count {
            self.bodies[body_idx].active_exposure = active_exposure;
        }
    }

    //Asigna el bit de exposición requerido para un panel específico de un cuerpo registrado
    #[inline]
    pub fn set_body_panel_exposure_bit(
        &mut self,
        body_idx: usize,
        local_panel_idx: usize,
        exposure_bit: u8,
    ) {
        if body_idx >= self.body_count {
            return;
        }
        let body = self.bodies[body_idx];
        if local_panel_idx < (body.panel_count as usize) {
            let dst = (body.panel_start as usize) + local_panel_idx;
            self.exposure_bit[dst] = exposure_bit;
        }
    }

    //Asigna el mismo bit de exposición requerido a todos los paneles activos de un cuerpo
    pub fn set_body_all_exposure_bits(&mut self, body_idx: usize, exposure_bit: u8) {
        if body_idx >= self.body_count {
            return;
        }
        let body = self.bodies[body_idx];
        let start = body.panel_start as usize;
        let end = start + (body.panel_count as usize);
        self.exposure_bit[start..end].fill(exposure_bit);
    }

    //Limpia las banderas de fallo térmico registradas en los paneles de un cuerpo
    pub fn clear_body_failure_flags(&mut self, body_idx: usize) {
        if body_idx >= self.body_count {
            return;
        }
        let body = self.bodies[body_idx];
        let start = body.panel_start as usize;
        let end = start + (body.panel_count as usize);
        self.panel_failed[start..end].fill(0);
    }

    //Registra una superficie aerodinámica articulada sobre un subrango local de paneles del cuerpo
    #[allow(clippy::too_many_arguments)]
    pub fn register_control_surface(
        &mut self,
        body_idx: usize,
        local_panel_start: u32,
        panel_count: u32,
        hinge_pos_body: [f64; 3],
        hinge_axis_body: [f64; 3],
        min_rad: f64,
        max_rad: f64,
    ) -> Option<usize> {
        if body_idx >= self.body_count
            || self.surface_count >= MAX_CONTROL_SURFACES
            || panel_count == 0
        {
            return None;
        }
        let body = self.bodies[body_idx];
        let local_end = local_panel_start.checked_add(panel_count)?;
        if local_end > body.panel_count {
            return None;
        }

        let ax = hinge_axis_body[0];
        let ay = hinge_axis_body[1];
        let az = hinge_axis_body[2];
        let norm_sq = ax * ax + ay * ay + az * az;
        if !norm_sq.is_finite() || norm_sq <= 1e-24 {
            return None;
        }
        let inv_n = 1.0 / norm_sq.sqrt();
        let unit_axis = [ax * inv_n, ay * inv_n, az * inv_n];

        let surf_idx = self.surface_count;
        self.surfaces[surf_idx] = ControlSurface {
            body_id: body_idx as u16,
            panel_start: body.panel_start + local_panel_start,
            panel_count,
            hinge_pos_body,
            hinge_axis_body: unit_axis,
            min_rad: min_rad.min(max_rad),
            max_rad: min_rad.max(max_rad),
            current_rad: 0.0,
        };
        self.surface_count += 1;
        Some(surf_idx)
    }

    //Devuelve vistas de solo lectura a (wall_temp, ablation_depth) del cuerpo para exportación Zero-Copy
    #[inline]
    pub fn body_thermal_slices(&self, body_idx: usize) -> (&[f64], &[f64]) {
        if body_idx >= self.body_count {
            return (&[], &[]);
        }
        let body = self.bodies[body_idx];
        let start = body.panel_start as usize;
        let end = start + (body.panel_count as usize);
        (&self.wall_temp[start..end], &self.ablation_depth[start..end])
    }

    ///Devuelve la temperatura superficial máxima actual [K] de un `AeroBodySlice` activo (Zero-Heap).
    #[inline]
    pub fn max_wall_temp_for_body(&self, rb_handle: RigidBodyHandle) -> Option<f64> {
        for b in 0..self.body_count {
            let slice = &self.bodies[b];
            if slice.active && slice.rb_handle == rb_handle && slice.panel_count > 0 {
                let start = slice.panel_start as usize;
                let end = start + (slice.panel_count as usize);
                let mut max_t = 0.0_f64;
                for &t in &self.wall_temp[start..end] {
                    if t > max_t {
                        max_t = t;
                    }
                }
                return Some(max_t);
            }
        }
        None
    }

    #[inline]
    pub fn used_panels(&self) -> usize {
        self.panel_cursor as usize
    }

    #[inline]
    pub fn remaining_panel_capacity(&self) -> usize {
        MAX_AERO_PANELS.saturating_sub(self.panel_cursor as usize)
    }
}

#[inline]
fn thermal_materials_bit_eq(a: &ThermalMaterial, b: &ThermalMaterial) -> bool {
    a.c_th.to_bits() == b.c_th.to_bits()
        && a.emissivity.to_bits() == b.emissivity.to_bits()
        && a.t_pyro.to_bits() == b.t_pyro.to_bits()
        && a.q_star.to_bits() == b.q_star.to_bits()
        && a.t_fail.to_bits() == b.t_fail.to_bits()
        && a.density.to_bits() == b.density.to_bits()
        && a.thickness.to_bits() == b.thickness.to_bits()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aero::mesh_soa::SphereConeParams;
    use crate::math::frames::Vec3Body;
    use nalgebra::Vector3;

    #[test]
    fn aero_world_arrays_and_body_slices_are_64_byte_aligned() {
        let mut world = AeroWorld::new_boxed();
        assert_eq!(std::mem::align_of::<AeroWorld>(), 64);
        assert_eq!((world.base_cx.as_ptr() as usize) % 64, 0);
        assert_eq!((world.cx.as_ptr() as usize) % 64, 0);
        assert_eq!((world.cy.as_ptr() as usize) % 64, 0);
        assert_eq!((world.cz.as_ptr() as usize) % 64, 0);
        assert_eq!((world.nx.as_ptr() as usize) % 64, 0);
        assert_eq!((world.ny.as_ptr() as usize) % 64, 0);
        assert_eq!((world.nz.as_ptr() as usize) % 64, 0);
        assert_eq!((world.area.as_ptr() as usize) % 64, 0);
        assert_eq!((world.wall_temp.as_ptr() as usize) % 64, 0);
        assert_eq!((world.ablation_depth.as_ptr() as usize) % 64, 0);

        //Malla con número de paneles NO múltiplo de 8 (5 triángulos) para comprobar relleno y alineación
        let mut tris = Vec::new();
        for k in 0..5 {
            let z0 = (k as f64) * 0.2;
            tris.push([
                Vector3::new(0.0, 0.0, z0),
                Vector3::new(0.0, 1.0, z0),
                Vector3::new(0.0, 0.0, z0 + 0.15),
            ]);
        }
        let odd_mesh = AeroMeshSoa::from_triangles(&tris, Vec3Body::zero(), 1.0, 1.0, 230.0);
        assert_eq!(odd_mesh.panel_count(), 5);

        let sphere = AeroMeshSoa::geodesic_sphere(1.0, 2, Vec3Body::zero(), 220.0);
        let cone = AeroMeshSoa::sphere_cone(
            SphereConeParams::new(0.8, 3.2, 65.0, 2.2, 0.35),
            Vec3Body::zero(),
            210.0,
        );

        let id0 = world
            .register_body(AeroBodyRegistration {
                rb_handle: RigidBodyHandle::from_raw_parts(1, 0),
                mass_id: 0,
                mesh: &odd_mesh,
                r_nose: 0.5,
                damping: PitchDampingModel::zero(),
                default_material_id: 0,
                panel_material_ids: None,
                active_exposure: 0xFF,
            })
            .expect("cuerpo 0 registrado");
        let id1 = world
            .register_body(AeroBodyRegistration {
                rb_handle: RigidBodyHandle::from_raw_parts(2, 0),
                mass_id: 1,
                mesh: &sphere,
                r_nose: 1.0,
                damping: PitchDampingModel::constant(-0.15),
                default_material_id: 0,
                panel_material_ids: None,
                active_exposure: 0xFF,
            })
            .expect("cuerpo 1 registrado");
        let id2 = world
            .register_body(AeroBodyRegistration {
                rb_handle: RigidBodyHandle::from_raw_parts(3, 0),
                mass_id: 2,
                mesh: &cone,
                r_nose: 0.8,
                damping: PitchDampingModel::zero(),
                default_material_id: 0,
                panel_material_ids: None,
                active_exposure: 0xFF,
            })
            .expect("cuerpo 2 registrado");

        assert_eq!((id0, id1, id2), (0, 1, 2));
        assert_eq!(world.body_count, 3);
        assert_eq!(world.bodies[0].panel_start, 0);
        assert_eq!(world.bodies[0].panel_count, 5);
        assert_eq!(world.bodies[0].padded_panel_count(), 8);
        assert_eq!(world.bodies[1].panel_start, 8);
        assert_eq!(world.bodies[1].panel_start % 8, 0);
        assert_eq!(world.bodies[2].panel_start % 8, 0);

        //Verifica que las direcciones iniciales de cada cuerpo estén alineadas a 64 bytes
        for b in 0..world.body_count {
            let start = world.bodies[b].panel_start as usize;
            assert_eq!((unsafe { world.cx.as_ptr().add(start) } as usize) % 64, 0);
        }

        //Verifica área nula en carriles de padding del cuerpo 0
        for pad_i in 5..8 {
            assert_eq!(world.area[pad_i], 0.0);
        }
    }
}
