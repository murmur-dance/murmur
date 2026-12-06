//! q_a by flight phase (E2-sim-qa's candidate S, session 23, #58; registered in docs/EXPERIMENTS.md, commit 4cc2241,
//! before this code existed). The position filters' white-acceleration process noise q_a is raised from release until
//! the throw is recovered, then dropped back for the rest of the flight. Every number is PLACEHOLDER.
//!
//! The caller sets the filter's q_a to `QaPhase::update`'s value at each position-controller update in a throw's flight,
//! and leaves it at `QaSchedule::low` before release and outside throws. Changing q_a changes only the process noise
//! added from then on; the filter's state and covariance carry over.
use crate::math::V3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QaSchedule {
    /// q_a in flight, from release until recovered, m^2/s^3. PLACEHOLDER (E2-sim's 0.01).
    pub high: f32,
    /// q_a before release, outside throws and after recovery, m^2/s^3. PLACEHOLDER (E2-sim-out's 1e-4).
    pub low: f32,
    /// The earliest time after arming at which the flight can count as recovered, s: the end of the throw window, where
    /// tilt and bias mode stop using Mahony's accelerometer.
    pub after_arm: f32,
    /// Recovered: |p_hat - p_des| < `p_tol` (m; E1's hover line) and |v_hat| < `v_tol` (m/s; PLACEHOLDER).
    pub p_tol: f32,
    pub v_tol: f32,
}

impl Default for QaSchedule {
    /// The E2-sim-qa registration's values.
    fn default() -> Self {
        QaSchedule { high: 0.01, low: 1e-4, after_arm: 2.0, p_tol: 0.10, v_tol: 0.10 }
    }
}

/// One throw's flight phase under a `QaSchedule`: high until recovered, then low for the rest of the flight (latched).
#[derive(Clone, Copy, Debug)]
pub struct QaPhase {
    pub g: QaSchedule,
    recovered_at: Option<f32>,
}

impl QaPhase {
    /// At release.
    pub fn new(g: QaSchedule) -> Self {
        QaPhase { g, recovered_at: None }
    }
    /// At a position-controller update in flight: `since_arm` s after arming (negative before it), the estimate
    /// (`p_hat`, `v_hat`) and the setpoint `p_des`. Returns the q_a to use from now on.
    pub fn update(&mut self, since_arm: f32, p_hat: V3, v_hat: V3, p_des: V3) -> f32 {
        if self.recovered_at.is_none()
            && since_arm >= self.g.after_arm
            && (p_hat - p_des).norm() < self.g.p_tol
            && v_hat.norm() < self.g.v_tol
        {
            self.recovered_at = Some(since_arm);
        }
        self.qa()
    }
    /// The q_a in force.
    pub fn qa(&self) -> f32 {
        if self.recovered_at.is_some() { self.g.low } else { self.g.high }
    }
    /// The time after arming at which the flight counted as recovered, s; `None` if it has not.
    pub fn recovered_at(&self) -> Option<f32> {
        self.recovered_at
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const P: V3 = V3 { x: 0.0, y: 0.0, z: 1.5 };

    #[test]
    fn high_from_release_until_recovered_then_low_latched() {
        let mut ph = QaPhase::new(QaSchedule::default());
        // Before arming and inside the throw window, a recovered-looking state does not switch.
        assert_eq!(ph.update(-0.1, P, V3::ZERO, P), 0.01);
        assert_eq!(ph.update(1.99, P, V3::ZERO, P), 0.01);
        assert_eq!(ph.recovered_at(), None);
        // After the window: still far, then still fast, then recovered.
        assert_eq!(ph.update(2.0, P + V3::new(0.10, 0.0, 0.0), V3::ZERO, P), 0.01);
        assert_eq!(ph.update(2.01, P, V3::new(0.0, 0.0, -0.10), P), 0.01);
        assert_eq!(ph.update(2.02, P + V3::new(0.0, 0.05, 0.0), V3::new(0.05, 0.0, 0.0), P), 1e-4);
        assert_eq!(ph.recovered_at(), Some(2.02));
        // Latched: leaving the tolerance later does not raise q_a again.
        assert_eq!(ph.update(3.0, P + V3::new(1.0, 0.0, 0.0), V3::new(1.0, 0.0, 0.0), P), 1e-4);
        assert_eq!(ph.recovered_at(), Some(2.02));
    }

    #[test]
    fn nan_estimate_never_counts_as_recovered() {
        let mut ph = QaPhase::new(QaSchedule::default());
        let nan = V3::new(f32::NAN, 0.0, 0.0);
        assert_eq!(ph.update(5.0, nan, V3::ZERO, P), 0.01);
        assert_eq!(ph.update(5.0, P, nan, P), 0.01);
        assert_eq!(ph.recovered_at(), None);
    }
}
