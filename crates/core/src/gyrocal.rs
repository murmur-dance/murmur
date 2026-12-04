//! Stationary gyro-bias calibration with a stillness check (E9-sim-cal, registered in docs/EXPERIMENTS.md, commit
//! 3399961, before this code existed).
//!
//! While the drone sits still before pick-up, the gyro reads its bias plus noise, so the window mean is the bias
//! estimate. The stillness check refuses windows the mean cannot be trusted for: a gyro that spreads more than noise
//! (the drone was moved), an accelerometer that turned between the two half-windows (it rotated about a horizontal
//! axis), or one that does not read 1 g (it was accelerated). A constant rotation about gravity passes all three and
//! is absorbed into the bias: no check built from these two sensors can see it, so calibrate with the drone set down.
//! Every threshold is PLACEHOLDER until a real IMU's noise, bias instability and table vibration are measured (#5).

use crate::control::GRAVITY;
use crate::math::V3;

#[derive(Clone, Copy, Debug)]
pub struct CalParams {
    /// Samples in the window (1 kHz). PLACEHOLDER.
    pub samples: u32,
    /// Largest per-axis gyro standard deviation over the window, rad/s. PLACEHOLDER.
    pub max_gyro_std: f32,
    /// Largest angle between the first- and second-half mean accelerometer readings, rad. PLACEHOLDER.
    pub max_accel_turn: f32,
    /// Largest | |mean accelerometer reading| - g |, as a fraction of g. PLACEHOLDER.
    pub max_accel_norm_err: f32,
}

impl Default for CalParams {
    /// E9-sim-cal registration: 1.0 s, 0.10 rad/s, 0.01 rad, 0.05 g.
    fn default() -> Self {
        CalParams { samples: 1000, max_gyro_std: 0.10, max_accel_turn: 0.01, max_accel_norm_err: 0.05 }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CalOutcome {
    /// The window was still: estimated gyro bias, rad/s, body frame.
    Bias(V3),
    GyroNotStill,
    AccelTurned,
    AccelNotOneG,
    /// Fewer than `samples` readings so far.
    Incomplete,
}

#[derive(Clone, Copy, Debug)]
pub struct GyroCal {
    p: CalParams,
    n: u32,
    /// First gyro reading; sums are of deviations from it, so a large bias does not swamp the variance in f32.
    g0: V3,
    sum: V3,
    sumsq: V3,
    a_first: V3,
    a_second: V3,
}

impl GyroCal {
    pub fn new(p: CalParams) -> Self {
        GyroCal { p, n: 0, g0: V3::ZERO, sum: V3::ZERO, sumsq: V3::ZERO, a_first: V3::ZERO, a_second: V3::ZERO }
    }
    /// Add one gyro (rad/s) and accelerometer (m/s^2, specific force) reading, body frame. Returns true once the
    /// window is full; readings after that are ignored.
    pub fn push(&mut self, gyro: V3, accel: V3) -> bool {
        if self.n >= self.p.samples {
            return true;
        }
        if self.n == 0 {
            self.g0 = gyro;
        }
        let d = gyro - self.g0;
        self.sum = self.sum + d;
        self.sumsq = self.sumsq + d.hadamard(d);
        if self.n < self.p.samples / 2 {
            self.a_first = self.a_first + accel;
        } else {
            self.a_second = self.a_second + accel;
        }
        self.n += 1;
        self.n >= self.p.samples
    }
    /// Per-axis gyro standard deviation over the readings so far, rad/s.
    pub fn gyro_std(&self) -> V3 {
        if self.n == 0 {
            return V3::ZERO;
        }
        let k = 1.0 / self.n as f32;
        let m = self.sum * k;
        let v = self.sumsq * k - m.hadamard(m);
        V3::new(libm::sqrtf(v.x.max(0.0)), libm::sqrtf(v.y.max(0.0)), libm::sqrtf(v.z.max(0.0)))
    }
    pub fn outcome(&self) -> CalOutcome {
        if self.n < self.p.samples || self.p.samples < 2 {
            return CalOutcome::Incomplete;
        }
        let s = self.gyro_std();
        if s.x > self.p.max_gyro_std || s.y > self.p.max_gyro_std || s.z > self.p.max_gyro_std {
            return CalOutcome::GyroNotStill;
        }
        let h1 = (self.p.samples / 2) as f32;
        let h2 = (self.p.samples - self.p.samples / 2) as f32;
        let mean = (self.a_first + self.a_second) * (1.0 / self.n as f32);
        if libm::fabsf(mean.norm() - GRAVITY) > self.p.max_accel_norm_err * GRAVITY {
            return CalOutcome::AccelNotOneG;
        }
        let (m1, m2) = (self.a_first * (1.0 / h1), self.a_second * (1.0 / h2));
        let (n1, n2) = (m1.norm(), m2.norm());
        if n1 <= 0.0 || n2 <= 0.0 {
            return CalOutcome::AccelNotOneG;
        }
        let turn = libm::acosf((m1.dot(m2) / (n1 * n2)).clamp(-1.0, 1.0));
        if turn > self.p.max_accel_turn {
            return CalOutcome::AccelTurned;
        }
        CalOutcome::Bias(self.g0 + self.sum * (1.0 / self.n as f32))
    }
}
