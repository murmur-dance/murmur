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
