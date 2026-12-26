//Ring-buffer fijo Zero-Heap de eventos de fallo térmico emergente para AeroWorld.

//Capacidad fija (potencia de 2) de eventos retenidos en el ring-buffer térmico
pub const MAX_THERMAL_EVENTS: usize = 64;

//Causa física que disparó el fallo estructural o térmico del panel
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ThermalFailureCause {
    OverTemperature = 0,
    AblationBurnthrough = 1,
    Both = 2,
}

//Registro compacto de fallo térmico emergente por fusión (t_fail) o perforación ablativa (thickness)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalFailureEvent {
    pub body_id: u16,
    pub panel_index: u32,
    pub local_panel_index: u32,
    pub material_id: u8,
    pub cause: ThermalFailureCause,
    pub wall_temp_k: f64,
    pub t_fail_k: f64,
    pub ablation_depth_m: f64,
    pub thickness_m: f64,
}

impl ThermalFailureEvent {
    #[inline]
    pub const fn empty() -> Self {
        Self {
            body_id: 0,
            panel_index: 0,
            local_panel_index: 0,
            material_id: 0,
            cause: ThermalFailureCause::OverTemperature,
            wall_temp_k: 0.0,
            t_fail_k: 0.0,
            ablation_depth_m: 0.0,
            thickness_m: 0.0,
        }
    }
}

impl Default for ThermalFailureEvent {
    fn default() -> Self {
        Self::empty()
    }
}

//Ring-buffer fijo [ThermalFailureEvent; 64] sin asignaciones de heap en runtime
#[derive(Debug, Clone)]
pub struct ThermalFailureQueue {
    events: [ThermalFailureEvent; MAX_THERMAL_EVENTS],
    head: usize,
    len: usize,
    total_emitted: u64,
    dropped_count: u64,
}

impl ThermalFailureQueue {
    #[inline]
    pub const fn new() -> Self {
        Self {
            events: [ThermalFailureEvent::empty(); MAX_THERMAL_EVENTS],
            head: 0,
            len: 0,
            total_emitted: 0,
            dropped_count: 0,
        }
    }

    //Inserta un evento en O(1); si la cola está llena sobrescribe el más antiguo
    #[inline]
    pub fn push(&mut self, event: ThermalFailureEvent) {
        const MASK: usize = MAX_THERMAL_EVENTS - 1;
        if self.len < MAX_THERMAL_EVENTS {
            let tail = (self.head + self.len) & MASK;
            self.events[tail] = event;
            self.len += 1;
        } else {
            self.events[self.head] = event;
            self.head = (self.head + 1) & MASK;
            self.dropped_count += 1;
        }
        self.total_emitted += 1;
    }

    //Extrae el evento más antiguo del ring-buffer en orden FIFO
    #[inline]
    pub fn pop(&mut self) -> Option<ThermalFailureEvent> {
        if self.len == 0 {
            return None;
        }
        const MASK: usize = MAX_THERMAL_EVENTS - 1;
        let ev = self.events[self.head];
        self.head = (self.head + 1) & MASK;
        self.len -= 1;
        Some(ev)
    }

    //Consulta el evento más antiguo sin extraerlo
    #[inline]
    pub fn peek(&self) -> Option<&ThermalFailureEvent> {
        if self.len == 0 {
            None
        } else {
            Some(&self.events[self.head])
        }
    }

    //Accede por índice lógico 0..len desde el evento más antiguo al más reciente
    #[inline]
    pub fn get(&self, offset: usize) -> Option<&ThermalFailureEvent> {
        if offset >= self.len {
            return None;
        }
        const MASK: usize = MAX_THERMAL_EVENTS - 1;
        Some(&self.events[(self.head + offset) & MASK])
    }

    //Extrae hasta out.len() eventos en un buffer prealocado devolviendo la cantidad copiada
    pub fn drain_into(&mut self, out: &mut [ThermalFailureEvent]) -> usize {
        let mut written = 0;
        while written < out.len() {
            let Some(ev) = self.pop() else {
                break;
            };
            out[written] = ev;
            written += 1;
        }
        written
    }

    #[inline]
    pub const fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub const fn total_emitted(&self) -> u64 {
        self.total_emitted
    }

    #[inline]
    pub const fn dropped_count(&self) -> u64 {
        self.dropped_count
    }

    //Vacía los eventos pendientes preservando los contadores históricos o reiniciando índices
    #[inline]
    pub fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
    }

    //Reinicia cola y contadores por completo
    #[inline]
    pub fn reset(&mut self) {
        self.head = 0;
        self.len = 0;
        self.total_emitted = 0;
        self.dropped_count = 0;
    }
}

impl Default for ThermalFailureQueue {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ring_buffer_preserves_fifo_order_and_overwrites_oldest_past_capacity() {
        let mut q = ThermalFailureQueue::new();
        assert!(q.is_empty());

        for i in 0..(MAX_THERMAL_EVENTS + 10) {
            q.push(ThermalFailureEvent {
                body_id: 0,
                panel_index: i as u32,
                local_panel_index: i as u32,
                material_id: 1,
                cause: ThermalFailureCause::OverTemperature,
                wall_temp_k: 1_000.0 + (i as f64),
                t_fail_k: 933.0,
                ablation_depth_m: 0.0,
                thickness_m: 0.005,
            });
        }

        assert_eq!(q.len(), MAX_THERMAL_EVENTS);
        assert_eq!(q.total_emitted(), (MAX_THERMAL_EVENTS + 10) as u64);
        assert_eq!(q.dropped_count(), 10);
        assert_eq!(q.peek().unwrap().panel_index, 10);

        for expected in 10..(MAX_THERMAL_EVENTS + 10) {
            let ev = q.pop().expect("evento presente");
            assert_eq!(ev.panel_index, expected as u32);
        }
        assert!(q.is_empty());
        assert!(q.pop().is_none());
    }
}
