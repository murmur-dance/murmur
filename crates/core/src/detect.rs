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
