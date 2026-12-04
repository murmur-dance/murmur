//! Attitude estimator: Mahony nonlinear complementary filter on the quaternion, gyro + accelerometer.
//!
//! Why Mahony rather than an Euler-angle complementary filter or an EKF: a hand throw tumbles through
//! inverted and +-90 deg pitch, where Euler-angle filters hit singularities; Mahony works on the full
//! rotation, costs a few dozen flops per step on the MCU, and its integral term estimates roll/pitch gyro
//! bias with two gains instead of a covariance model we have no data for yet. The position EKF comes later.
//!
//! Accelerometer use is gated: the reading is trusted as "up" only when its magnitude is near 1 g. In free
//! fall it reads ~0 and under hard thrust it reads thrust/mass, both rejected, and attitude then comes from
//! gyro integration alone. The gate cannot tell thrust from gravity when thrust happens to be ~1 g while the
//! airframe is tilted: a multirotor accelerometer reads specific force along body z, not gravity.
//! Yaw is not observable from gravity, so z-axis gyro bias is never corrected (no magnetometer).
//! `ThrowAccelPolicy` adds a throw-mode decision on top of the gate; `Mahony::update` itself is unchanged.

use crate::control::GRAVITY;
use crate::math::{Quat, V3};

#[derive(Clone, Copy, Debug)]
pub struct MahonyGains {
    /// Proportional correction toward the accelerometer's "up", rad/s.
    pub kp: f32,
    /// Integral (bias-estimate) gain, rad/s^2.
    pub ki: f32,
    /// Accelerometer is used only when | |a| - g | <= gate * g.
    pub gate: f32,
    /// Per-axis clamp on the bias estimate, rad/s.
    pub bias_limit: f32,
}

impl Default for MahonyGains {
    /// Linearized tilt/bias error poles at s^2 + kp s + ki = (s + 1)^2: critically damped, 1 s time constant.
    fn default() -> Self {
        MahonyGains { kp: 2.0, ki: 1.0, gate: 0.15, bias_limit: 0.5 }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Mahony {
    pub g: MahonyGains,
    q: Quat,
    bias: V3,
}

impl Mahony {
    pub fn new(g: MahonyGains, q0: Quat) -> Self {
        Mahony { g, q: q0.normalized(), bias: V3::ZERO }
    }
    /// Estimated attitude (body to world).
    pub fn q(&self) -> Quat {
        self.q
    }
    /// Estimated gyro bias, rad/s, body frame.
    pub fn bias(&self) -> V3 {
        self.bias
    }
    /// Body rate with the bias estimate removed, for the rate loop.
    pub fn rate(&self, gyro: V3) -> V3 {
        gyro - self.bias
    }
    /// True if this accelerometer reading would be used as a gravity reference.
    pub fn accel_admitted(&self, accel: V3) -> bool {
        let n = accel.norm();
        n > 0.0 && libm::fabsf(n - GRAVITY) <= self.g.gate * GRAVITY
    }
    /// Advance one step. `gyro` rad/s and `accel` m/s^2 (specific force) are body-frame readings.
    /// Returns whether the accelerometer was used.
    pub fn update(&mut self, gyro: V3, accel: V3, dt: f32) -> bool {
        let used = self.accel_admitted(accel);
        self.update_with(gyro, accel, dt, used)
    }
    /// Advance one step with the accelerometer decision made by the caller (e.g. a throw-mode hold-off,
    /// or an oracle in a sim diagnostic). `update` is this with `use_accel = accel_admitted(accel)`.
    pub fn update_with(&mut self, gyro: V3, accel: V3, dt: f32, use_accel: bool) -> bool {
        let used = use_accel && accel.norm() > 0.0;
        let mut w = gyro - self.bias;
        if used {
            let a = accel * (1.0 / accel.norm());
            let up_est = self.q.rotate_inv(V3::new(0.0, 0.0, 1.0));
            // Rotation that carries the estimated "up" toward the measured one, body frame.
            let e = a.cross(up_est);
            self.bias = self.bias - e * (self.g.ki * dt);
            let l = self.g.bias_limit;
            self.bias = V3::new(self.bias.x.clamp(-l, l), self.bias.y.clamp(-l, l), self.bias.z.clamp(-l, l));
            w = gyro - self.bias + e * self.g.kp;
        }
        self.q = self.q.integrate(w, dt);
        used
    }
    /// Angle between the measured specific force and the *estimated* "up", both body frame, rad. Under thrust
    /// the reading lies along body z, so this is the estimator's own tilt, not the true one. PI for a zero reading.
    pub fn accel_innovation(&self, accel: V3) -> f32 {
        let n = accel.norm();
        if n <= 0.0 {
            return core::f32::consts::PI;
        }
        let up_est = self.q.rotate_inv(V3::new(0.0, 0.0, 1.0));
        libm::acosf((accel.dot(up_est) / n).clamp(-1.0, 1.0))
    }
}

/// Throw-mode accelerometer policy (E9-sim-est2, registered in docs/EXPERIMENTS.md before this code existed).
///
/// During a throw recovery the magnitude gate admits thrust as gravity whenever collective thrust is near 1 g
/// while the airframe is still tilted (#1). In throw mode, from release until `window` s after arming, the
/// accelerometer is used only when the magnitude gate passes AND it is within `max_innovation` rad of the
/// estimated "up", i.e. only when the estimator itself believes the airframe is near level. Onboard inputs
/// only: the readings, the estimate and the time since arming. After the window, the magnitude gate alone.
#[derive(Clone, Copy, Debug)]
pub struct ThrowAccelPolicy {
    /// Largest admitted angle between the accelerometer reading and the estimated "up", rad.
    pub max_innovation: f32,
    /// Throw mode ends this long after arming, s.
    pub window: f32,
}

impl Default for ThrowAccelPolicy {
    /// Both values inherited, not tuned: 0.10 rad is the session-01 oracle threshold, 2.0 s the window in
    /// which the tilt kill is already suspended after a throw.
    fn default() -> Self {
        ThrowAccelPolicy { max_innovation: 0.10, window: 2.0 }
    }
}

impl ThrowAccelPolicy {
    /// Whether to use this accelerometer reading. `since_arm` is seconds since arming (negative between release
    /// and arming) for a throw launch, `None` otherwise (normal flight: magnitude gate alone).
    pub fn admit(&self, m: &Mahony, accel: V3, since_arm: Option<f32>) -> bool {
        match since_arm {
            Some(s) if s < self.window => m.accel_admitted(accel) && m.accel_innovation(accel) <= self.max_innovation,
            _ => m.accel_admitted(accel),
        }
    }
    /// Pre-release ("held") use, E9-sim-hand (b), registered before this code existed: while the drone is in the
    /// hand during a wind-up, the same decision as inside the throw window (magnitude gate AND within
    /// `max_innovation` of the estimated "up"), with no time limit. How firmware knows a wind-up has begun is not
    /// decided here; the sim applies it from the start of the modeled wind-up.
    pub fn admit_held(&self, m: &Mahony, accel: V3) -> bool {
        m.accel_admitted(accel) && m.accel_innovation(accel) <= self.max_innovation
    }
}
