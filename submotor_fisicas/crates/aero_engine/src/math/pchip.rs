//Interpolador cúbico hermítico monótono C1 (Fritsch-Carlson / PCHIP) sin overshoot ni asignaciones en eval().

#[derive(Debug, Clone, PartialEq)]
pub enum PchipError {
    TooFewPoints,
    LengthMismatch,
    NonFiniteInput,
    NotStrictlyIncreasing,
}

#[derive(Debug, Clone)]
pub struct PchipInterpolator {
    xs: Vec<f64>,
    ys: Vec<f64>,
    slopes: Vec<f64>,
}

impl PchipInterpolator {
    //Construye la tabla PCHIP validando nodos estrictamente crecientes y calculando derivadas monótonas
    pub fn new(xs: Vec<f64>, ys: Vec<f64>) -> Result<Self, PchipError> {
        let n = xs.len();
        if n < 2 {
            return Err(PchipError::TooFewPoints);
        }
        if n != ys.len() {
            return Err(PchipError::LengthMismatch);
        }

        for i in 0..n {
            if !xs[i].is_finite() || !ys[i].is_finite() {
                return Err(PchipError::NonFiniteInput);
            }
            if i > 0 && xs[i] <= xs[i - 1] {
                return Err(PchipError::NotStrictlyIncreasing);
            }
        }

        let mut h = Vec::with_capacity(n - 1);
        let mut delta = Vec::with_capacity(n - 1);
        for i in 0..(n - 1) {
            let hi = xs[i + 1] - xs[i];
            h.push(hi);
            delta.push((ys[i + 1] - ys[i]) / hi);
        }

        let mut slopes = vec![0.0; n];
        if n == 2 {
            slopes[0] = delta[0];
            slopes[1] = delta[0];
            return Ok(Self { xs, ys, slopes });
        }

        //Pendientes interiores con media armónica ponderada (preserva monotonicidad estricta)
        for k in 1..(n - 1) {
            let d_prev = delta[k - 1];
            let d_curr = delta[k];
            if d_prev * d_curr <= 0.0 {
                slopes[k] = 0.0;
            } else {
                let w1 = 2.0 * h[k] + h[k - 1];
                let w2 = h[k] + 2.0 * h[k - 1];
                slopes[k] = (w1 + w2) / (w1 / d_prev + w2 / d_curr);
            }
        }

        //Pendientes en los extremos mediante fórmula de 3 puntos acotada (Fritsch-Butland)
        slopes[0] = endpoint_slope(h[0], h[1], delta[0], delta[1]);
        slopes[n - 1] = endpoint_slope(h[n - 2], h[n - 3], delta[n - 2], delta[n - 3]);

        Ok(Self { xs, ys, slopes })
    }

    //Evalúa p(x) acotando x al dominio [x_min, x_max] sin extrapolación inestable
    #[inline]
    pub fn eval(&self, x: f64) -> f64 {
        let last = self.xs.len() - 1;
        if x <= self.xs[0] {
            return self.ys[0];
        }
        if x >= self.xs[last] {
            return self.ys[last];
        }

        let idx = self.find_interval(x);
        let x0 = self.xs[idx];
        let h = self.xs[idx + 1] - x0;
        let t = (x - x0) / h;
        let t2 = t * t;
        let t3 = t2 * t;

        let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
        let h10 = t3 - 2.0 * t2 + t;
        let h01 = -2.0 * t3 + 3.0 * t2;
        let h11 = t3 - t2;

        h00 * self.ys[idx]
            + h10 * h * self.slopes[idx]
            + h01 * self.ys[idx + 1]
            + h11 * h * self.slopes[idx + 1]
    }

    //Evalúa la derivada analítica p'(x) dentro del dominio (0.0 fuera del rango acotado)
    #[inline]
    pub fn eval_derivative(&self, x: f64) -> f64 {
        let last = self.xs.len() - 1;
        if x < self.xs[0] || x > self.xs[last] {
            return 0.0;
        }
        if x == self.xs[0] {
            return self.slopes[0];
        }
        if x == self.xs[last] {
            return self.slopes[last];
        }

        let idx = self.find_interval(x);
        let x0 = self.xs[idx];
        let h = self.xs[idx + 1] - x0;
        let t = (x - x0) / h;
        let t2 = t * t;

        let dh00 = (6.0 * t2 - 6.0 * t) / h;
        let dh10 = 3.0 * t2 - 4.0 * t + 1.0;
        let dh01 = (-6.0 * t2 + 6.0 * t) / h;
        let dh11 = 3.0 * t2 - 2.0 * t;

        dh00 * self.ys[idx]
            + dh10 * self.slopes[idx]
            + dh01 * self.ys[idx + 1]
            + dh11 * self.slopes[idx + 1]
    }

    #[inline]
    pub fn domain(&self) -> (f64, f64) {
        (self.xs[0], self.xs[self.xs.len() - 1])
    }

    #[inline]
    fn find_interval(&self, x: f64) -> usize {
        //Búsqueda binaria O(log N) sin asignaciones
        let pos = self.xs.partition_point(|&xi| xi <= x);
        pos.saturating_sub(1).min(self.xs.len() - 2)
    }
}

#[inline]
fn endpoint_slope(h0: f64, h1: f64, d0: f64, d1: f64) -> f64 {
    let mut d = ((2.0 * h0 + h1) * d0 - h0 * d1) / (h0 + h1);
    if d * d0 <= 0.0 {
        d = 0.0;
    } else if d0 * d1 <= 0.0 && d.abs() > 3.0 * d0.abs() {
        d = 3.0 * d0;
    }
    d
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn steep_step_has_zero_overshoot_and_is_monotonic() {
        //Escalón pronunciado típico de coeficientes aerodinámicos transónicos
        let xs = vec![0.0, 0.8, 0.95, 1.05, 1.2, 2.0, 5.0];
        let ys = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let pchip = PchipInterpolator::new(xs, ys).expect("nodos válidos");

        let mut prev = pchip.eval(0.0);
        for i in 0..=5000 {
            let x = (i as f64) * 0.001;
            let y = pchip.eval(x);
            assert!(y.is_finite());
            assert!(y >= -1e-15 && y <= 1.0 + 1e-15, "overshoot detectado en x={x}: y={y}");
            assert!(y + 1e-14 >= prev, "ruptura de monotonicidad en x={x}: {y} < {prev}");
            prev = y;
        }
    }

    #[test]
    fn preserves_exact_knots_and_c1_continuity() {
        let xs = vec![0.5, 1.0, 1.5, 2.5, 4.0, 10.0];
        let ys = vec![-0.4, 0.15, 0.22, -0.05, -0.18, -0.25];
        let pchip = PchipInterpolator::new(xs.clone(), ys.clone()).expect("nodos válidos");

        for (&x, &y) in xs.iter().zip(ys.iter()) {
            assert!((pchip.eval(x) - y).abs() < 1e-14);
        }

        //Verifica continuidad C1 de la derivada a izquierda y derecha en nodos interiores
        let eps = 1e-7;
        for &xk in &xs[1..(xs.len() - 1)] {
            let d_left = pchip.eval_derivative(xk - eps);
            let d_right = pchip.eval_derivative(xk + eps);
            assert!((d_left - d_right).abs() < 1e-4, "discontinuidad C1 en x={xk}");
        }
    }

    #[test]
    fn clamps_out_of_domain_and_rejects_invalid_inputs() {
        assert_eq!(
            PchipInterpolator::new(vec![0.0], vec![1.0]).unwrap_err(),
            PchipError::TooFewPoints
        );
        assert_eq!(
            PchipInterpolator::new(vec![0.0, 1.0], vec![1.0]).unwrap_err(),
            PchipError::LengthMismatch
        );
        assert_eq!(
            PchipInterpolator::new(vec![0.0, 0.0, 1.0], vec![0.0, 1.0, 2.0]).unwrap_err(),
            PchipError::NotStrictlyIncreasing
        );
        assert_eq!(
            PchipInterpolator::new(vec![0.0, f64::NAN], vec![0.0, 1.0]).unwrap_err(),
            PchipError::NonFiniteInput
        );

        let pchip = PchipInterpolator::new(vec![1.0, 3.0], vec![10.0, 20.0]).expect("válido");
        assert!((pchip.eval(-5.0) - 10.0).abs() < 1e-14);
        assert!((pchip.eval(99.0) - 20.0).abs() < 1e-14);
        assert!((pchip.eval(2.0) - 15.0).abs() < 1e-14);
    }
}
