//! IMU-only release (throw) detector, E9-sim-detect (session 08). The same code runs in the sim and on firmware.
//! Every threshold is PLACEHOLDER: registered in docs/EXPERIMENTS.md before this code, not measured on hardware.
//!
//! After release with the motors off, the accelerometer reads only drag and noise: free fall. The detector fires when
//! the accelerometer magnitude stays below `max_accel` for `samples` consecutive samples while the caller says the drone
//! is held (in firmware, `HeldTrigger` in held mode). It latches. It cannot tell free fall from a hand that accelerates
//! the drone downward at about 1 g: no accelerometer-magnitude test can.
use crate::control::GRAVITY;
use crate::math::V3;

#[derive(Clone, Copy, Debug)]
pub struct DetectParams {
    /// Free-fall threshold on |accel|, m/s^2 (strictly below counts). PLACEHOLDER: 0.3 g.
    pub max_accel: f32,
    /// Consecutive sub-threshold samples that mean release. PLACEHOLDER: 100 (100 ms at 1 kHz).
    pub samples: u32,
}

impl Default for DetectParams {
    fn default() -> Self {
        DetectParams { max_accel: 0.3 * GRAVITY, samples: 100 }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ReleaseDetector {
    pub p: DetectParams,
    run: u32,
    fired: bool,
}

impl ReleaseDetector {
    pub fn new(p: DetectParams) -> Self {
        ReleaseDetector { p, run: 0, fired: false }
    }
    /// One IMU sample. `armed`: the drone is held (held mode). Returns true from the sample that fires on (latched).
    pub fn update(&mut self, armed: bool, accel: V3) -> bool {
        if self.fired {
            return true;
        }
        if armed && accel.norm() < self.p.max_accel {
            self.run += 1;
        } else {
            self.run = 0;
        }
        if self.run >= self.p.samples {
            self.fired = true;
        }
        self.fired
    }
    /// Current run of consecutive armed sub-threshold samples.
    pub fn run(&self) -> u32 {
        self.run
    }
    pub fn fired(&self) -> bool {
        self.fired
    }
}

// ---------------------------------------------------------------------------------------------------------
// E9-sim-detect2 (session 09): D2, D1's magnitude run plus a check that the gyro follows a torque-free rigid body
// over the same run. Registered in docs/EXPERIMENTS.md before this code. Every number is PLACEHOLDER.
//
// With the motors off, J w' + w x J w = 0. A hand that changes the drone's rotation applies a torque, and the gyro
// leaves the torque-free path. A hand that accelerates the drone without changing its rotation does not, and D2 cannot
// see it either.

/// The torque-free check's parameters.
#[derive(Clone, Copy, Debug)]
pub struct TorqueParams {
    /// Diagonal body inertia the detector assumes, kg*m^2. PLACEHOLDER: the sim airframe's (micro45), itself a guess.
    pub inertia: V3,
    /// Largest |gyro - torque-free prediction| that still counts as torque-free, rad/s (strictly below). PLACEHOLDER: 0.5.
    pub max_residual: f32,
    /// Sample period, s (1 kHz).
    pub dt: f32,
}

impl Default for TorqueParams {
    fn default() -> Self {
        TorqueParams { inertia: V3::new(2.4e-5, 2.4e-5, 4.0e-5), max_residual: 0.5, dt: 0.001 }
    }
}

/// One explicit-Euler step of a torque-free rigid body: w - dt J^-1 (w x J w).
pub fn torque_free_step(w: V3, inertia: V3, dt: f32) -> V3 {
    let g = w.cross(w.hadamard(inertia));
    w - V3::new(g.x / inertia.x, g.y / inertia.y, g.z / inertia.z) * dt
}

/// D2. A run counts armed samples with |accel| below `mag.max_accel` (as D1) whose gyro also stays within
/// `tq.max_residual` of a torque-free prediction started at the run's first sample. A sample that breaks the
/// torque-free check restarts the run at that sample. Fires when the run reaches `mag.samples`, and latches.
#[derive(Clone, Copy, Debug)]
pub struct TorqueFreeDetector {
    pub mag: DetectParams,
    pub tq: TorqueParams,
    run: u32,
    w_pred: V3,
    fired: bool,
}

impl TorqueFreeDetector {
    pub fn new(mag: DetectParams, tq: TorqueParams) -> Self {
        TorqueFreeDetector { mag, tq, run: 0, w_pred: V3::ZERO, fired: false }
    }
    /// One IMU sample. `armed`: held mode. `gyro`: bias-corrected body rate, rad/s. True from the sample it fires on.
    pub fn update(&mut self, armed: bool, accel: V3, gyro: V3) -> bool {
        if self.fired {
            return true;
        }
        if !(armed && accel.norm() < self.mag.max_accel) {
            self.run = 0;
            return false;
        }
        if self.run == 0 {
            self.w_pred = gyro;
            self.run = 1;
        } else {
            self.w_pred = torque_free_step(self.w_pred, self.tq.inertia, self.tq.dt);
            if (gyro - self.w_pred).norm() < self.tq.max_residual {
                self.run += 1;
            } else {
                self.w_pred = gyro;
                self.run = 1;
            }
        }
        if self.run >= self.mag.samples {
            self.fired = true;
        }
        self.fired
    }
    /// Current run (consecutive armed sub-threshold, torque-free samples).
    pub fn run(&self) -> u32 {
        self.run
    }
    pub fn fired(&self) -> bool {
        self.fired
    }
}

// E9-sim-detect3 (session 10, #25): D3, D2 with a band on the precession rate. Every number is PLACEHOLDER, registered in
// docs/EXPERIMENTS.md before this code.

/// D3's band: the precession-rate coefficient k = Izz / Ixx - 1 may be off by up to this much (PLACEHOLDER). 0.35 covers
/// a detector Izz within +-20% of the truth at micro45's ratio (|dk| <= 0.333).
pub const D3_K_TOL: f32 = 0.35;

/// Distance from `g` to the nearest point of the arc { R_z(theta) p : |theta| <= theta_max }, with R_z a rotation about
/// body z (which keeps p_z and |p_xy|). At theta_max = 0 this is |g - p|, with the same arithmetic as D2.
pub fn arc_residual(g: V3, p: V3, theta_max: f32) -> f32 {
    let phi = libm::atan2f(p.x * g.y - p.y * g.x, p.x * g.x + p.y * g.y);
    let th = phi.max(-theta_max).min(theta_max);
    let q = if th == 0.0 {
        p
    } else {
        let (s, c) = (libm::sinf(th), libm::cosf(th));
        V3::new(c * p.x - s * p.y, s * p.x + c * p.y, p.z)
    };
    (g - q).norm()
}

/// D3. As D2 (`TorqueFreeDetector`), but a sample continues the run if the gyro is within `tq.max_residual` of the
/// torque-free prediction turned about body z by any angle up to `k_tol |w_pred,z| t` (t: time since the run's first
/// sample): every precession rate within `k_tol` of the detector's own. An axisymmetric inertia-ratio error only turns
/// the prediction about body z, so it is absorbed; a hand that changes |w_xy| or w_z is not. `k_tol = 0` is D2.
#[derive(Clone, Copy, Debug)]
pub struct TorqueBandDetector {
    pub mag: DetectParams,
    pub tq: TorqueParams,
    pub k_tol: f32,
    run: u32,
    w_pred: V3,
    fired: bool,
}

impl TorqueBandDetector {
    pub fn new(mag: DetectParams, tq: TorqueParams, k_tol: f32) -> Self {
        TorqueBandDetector { mag, tq, k_tol, run: 0, w_pred: V3::ZERO, fired: false }
    }
    /// One IMU sample. `armed`: held mode. `gyro`: bias-corrected body rate, rad/s. True from the sample it fires on.
    pub fn update(&mut self, armed: bool, accel: V3, gyro: V3) -> bool {
        if self.fired {
            return true;
        }
        if !(armed && accel.norm() < self.mag.max_accel) {
            self.run = 0;
            return false;
        }
        if self.run == 0 {
            self.w_pred = gyro;
            self.run = 1;
        } else {
            self.w_pred = torque_free_step(self.w_pred, self.tq.inertia, self.tq.dt);
            // This is sample run + 1 of the run, run samples (run * dt) after its first.
            let t = self.run as f32 * self.tq.dt;
            let theta_max = (self.k_tol * self.w_pred.z.abs() * t).min(core::f32::consts::PI);
            if arc_residual(gyro, self.w_pred, theta_max) < self.tq.max_residual {
                self.run += 1;
            } else {
                self.w_pred = gyro;
                self.run = 1;
            }
        }
        if self.run >= self.mag.samples {
            self.fired = true;
        }
        self.fired
    }
    /// Current run (consecutive armed sub-threshold samples inside the band).
    pub fn run(&self) -> u32 {
        self.run
    }
    pub fn fired(&self) -> bool {
        self.fired
    }
}
