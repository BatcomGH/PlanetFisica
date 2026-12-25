//Dinámica de actuadores de válvula: 1er orden para MR-80B (22 ms) y pulso mínimo (30 ms) para DRCS.

//Constante de tiempo de válvula reguladora del motor MR-80B (alcanza ~90% en ~50.6 ms)
pub const MR80B_VALVE_TAU_S: f64 = 0.022;
//Ancho de pulso mínimo garantizado por enclavamiento de solenoide en DRCS MR-107U
pub const DRCS_MIN_PULSE_WIDTH_S: f64 = 0.030;

//Filtro discreto de 1er orden para válvula proporcional de hidracina (MR-80B)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MleValve {
    tau_s: f64,
    u_actual: f64,
}

impl MleValve {
    #[inline]
    pub const fn new(tau_s: f64) -> Self {
        Self {
            tau_s,
            u_actual: 0.0,
        }
    }

    #[inline]
    pub const fn mr80b() -> Self {
        Self::new(MR80B_VALVE_TAU_S)
    }

    #[inline]
    pub fn actual_throttle(&self) -> f64 {
        self.u_actual
    }

    #[inline]
    pub fn reset(&mut self) {
        self.u_actual = 0.0;
    }

    //Avanza u_actual[n] = u_actual[n-1] + min(1.0, dt / tau_v) * (u_cmd - u_actual[n-1]) (PLAN_MASA.md §2.4)
    #[inline]
    pub fn step(&mut self, u_cmd: f64, dt_s: f64) -> f64 {
        let cmd = if u_cmd.is_finite() {
            u_cmd.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let dt = dt_s.max(0.0);
        if dt <= 0.0 {
            return self.u_actual;
        }
        let tau = self.tau_s.max(1e-6);
        let alpha = (dt / tau).min(1.0);
        self.u_actual = (self.u_actual + alpha * (cmd - self.u_actual)).clamp(0.0, 1.0);
        self.u_actual
    }
}

impl Default for MleValve {
    fn default() -> Self {
        Self::mr80b()
    }
}

//Válvula todo-nada con temporizador de enclavamiento de pulso mínimo >= 30 ms para DRCS (MR-107U)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DrcsValve {
    min_pulse_width_s: f64,
    min_pulse_timer_s: f64,
    open: bool,
}

impl DrcsValve {
    #[inline]
    pub const fn new(min_pulse_width_s: f64) -> Self {
        Self {
            min_pulse_width_s,
            min_pulse_timer_s: 0.0,
            open: false,
        }
    }

    #[inline]
    pub const fn mr107u() -> Self {
        Self::new(DRCS_MIN_PULSE_WIDTH_S)
    }

    #[inline]
    pub fn is_open(&self) -> bool {
        self.open
    }

    #[inline]
    pub fn remaining_latch_s(&self) -> f64 {
        self.min_pulse_timer_s
    }

    #[inline]
    pub fn reset(&mut self) {
        self.min_pulse_timer_s = 0.0;
        self.open = false;
    }

    //Avanza el enclavamiento devolviendo la fracción efectiva de apertura [0.0, 1.0] durante dt_s
    #[inline]
    pub fn step(&mut self, cmd_on: bool, dt_s: f64) -> f64 {
        let dt = dt_s.max(0.0);
        let min_pw = self.min_pulse_width_s.max(0.0);

        if cmd_on && !self.open {
            self.open = true;
            self.min_pulse_timer_s = min_pw;
        }

        if !self.open {
            return 0.0;
        }

        if dt <= 0.0 {
            return 1.0;
        }

        if cmd_on {
            self.min_pulse_timer_s = (self.min_pulse_timer_s - dt).max(0.0);
            1.0
        } else if self.min_pulse_timer_s > 1e-12 {
            if self.min_pulse_timer_s >= dt - 1e-12 {
                self.min_pulse_timer_s = (self.min_pulse_timer_s - dt).max(0.0);
                if self.min_pulse_timer_s <= 1e-12 {
                    self.min_pulse_timer_s = 0.0;
                    self.open = false;
                }
                1.0
            } else {
                //Fracción exacta del último sub-step para conservar impulso = F * 30 ms independiente de dt
                let duty = (self.min_pulse_timer_s / dt).clamp(0.0, 1.0);
                self.min_pulse_timer_s = 0.0;
                self.open = false;
                duty
            }
        } else {
            self.min_pulse_timer_s = 0.0;
            self.open = false;
            0.0
        }
    }
}

impl Default for DrcsValve {
    fn default() -> Self {
        Self::mr107u()
    }
}
