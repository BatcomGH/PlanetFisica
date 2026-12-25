//Desplazamiento de origen flotante en f64 para exportar coordenadas f32 submilimétricas a Three.js.

use crate::config::DEFAULT_FLOATING_ORIGIN_THRESHOLD_M;
use crate::math::frames::Vec3Local;

#[derive(Debug, Clone, Copy)]
pub struct FloatingOrigin {
    origin: Vec3Local,
    threshold_sq: f64,
    shift_count: u64,
}

impl FloatingOrigin {
    #[inline]
    pub fn new(initial_origin: Vec3Local, threshold_m: f64) -> Self {
        let clamped_threshold = threshold_m.max(1.0);
        Self {
            origin: initial_origin,
            threshold_sq: clamped_threshold * clamped_threshold,
            shift_count: 0,
        }
    }

    #[inline]
    pub fn with_default_threshold(initial_origin: Vec3Local) -> Self {
        Self::new(initial_origin, DEFAULT_FLOATING_ORIGIN_THRESHOLD_M)
    }

    #[inline]
    pub fn origin(&self) -> Vec3Local {
        self.origin
    }

    #[inline]
    pub fn shift_count(&self) -> u64 {
        self.shift_count
    }

    //Recoloca el origen si la distancia al cuadrado excede el umbral configurado
    #[inline]
    pub fn update_if_needed(&mut self, anchor_pos: Vec3Local) -> bool {
        let delta = anchor_pos - self.origin;
        if delta.norm_squared() > self.threshold_sq {
            self.origin = anchor_pos;
            self.shift_count = self.shift_count.saturating_add(1);
            true
        } else {
            false
        }
    }

    //Resta en f64 antes de convertir a f32 para evitar pérdida de precisión a miles de km
    #[inline]
    pub fn to_relative_f32(&self, world_pos: Vec3Local) -> [f32; 3] {
        let rel = world_pos - self.origin;
        [rel.x() as f32, rel.y() as f32, rel.z() as f32]
    }

    #[inline]
    pub fn reset(&mut self, origin: Vec3Local) {
        self.origin = origin;
        self.shift_count = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shifts_origin_only_beyond_threshold_and_preserves_submillimeter_precision() {
        let entry_pos = Vec3Local::new(0.0, 3_522_000.0, 0.0);
        let mut fo = FloatingOrigin::with_default_threshold(entry_pos);

        //Dentro de 500 m no desplaza el origen
        assert!(!fo.update_if_needed(Vec3Local::new(200.0, 3_522_300.0, 100.0)));
        assert_eq!(fo.shift_count(), 0);

        //Más allá de 500 m sí desplaza el origen
        let shifted_pos = Vec3Local::new(600.0, 3_522_000.0, 0.0);
        assert!(fo.update_if_needed(shifted_pos));
        assert_eq!(fo.shift_count(), 1);

        //Un desplazamiento de 1 mm respecto al origen a 3,522 km conserva precisión en f32
        let target = Vec3Local::new(600.001, 3_522_000.002, -0.003);
        let rel = fo.to_relative_f32(target);
        assert!((rel[0] as f64 - 0.001).abs() < 1e-6);
        assert!((rel[1] as f64 - 0.002).abs() < 1e-6);
        assert!((rel[2] as f64 + 0.003).abs() < 1e-6);
    }
}
