//! The reference rows other binaries' controls compare against (#40, session 18). Before this, `bin/gyro_cal` and
//! `bin/throw_heading` hard-coded the ok and crash counts that E9-sim, E9-sim-est, E9-sim-est2 and E9-sim-est3 printed at
//! the time, so any controller change that moved one of those rows VOIDed them even when every registered line still
//! held. Now a control computes its reference row at the commit it runs on, with the reference experiment's own harness.
//!
//! Each function is that experiment's per-condition loop, copied unchanged from its binary (which is not edited and keeps
//! its own copy): the same draws in the same order, the same scenario and the same classification. A control then
//! compares the binary's own harness against code that is not that harness, so a harness that drifts still VOIDs.
//! Domain: ideal-state sim (`e9`) and estimated-attitude, ideal-position sim (the rest). Every parameter is PLACEHOLDER.
use crate::{run_from, simulate, tilt_error, Attitude, ImuParams, QuadParams, Rng, Scenario, State};
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};

/// Out of `N` throws per condition: the successes (not crashed, RMS position error over 6-8 s under 0.10 m) and crashes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Counts {
    pub ok: usize,
    pub crash: usize,
}

pub const N: usize = 300;
const ACCEL_NOISE: f32 = 0.05; // m/s^2, PLACEHOLDER
const ACCEL_SEED: u64 = 13;
const BIAS_DIR_SEED: u64 = 7;
const AXIS_SEED: u64 = 17;

fn target(_t: f32) -> V3 {
    V3::new(0.0, 0.0, 1.5)
}
fn none(_t: f32) -> V3 {
    V3::ZERO
}

fn scenario() -> Scenario {
    Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 }
}

/// The E9-sim initial-condition draw (`bin/throw.rs`, spin <= 8 rad/s, speed <= 3 m/s).
fn throw_state(rng: &mut Rng) -> State {
    let (max_spin, max_speed) = (8.0f32, 3.0f32);
    let q = Quat { w: rng.gauss(), x: rng.gauss(), y: rng.gauss(), z: rng.gauss() }.normalized();
    let dir = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let w = dir * (max_spin * (0.5 + 0.5 * (rng.gauss() / 3.0).abs().min(1.0)));
    let vd = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let v = vd * (max_speed * ((rng.gauss() / 3.0).abs().min(1.0)));
    State { p: V3::new(0.0, 0.0, 2.0), v, q, w, thrust: [0.0; 4] }
}

fn imu(bias: V3) -> ImuParams {
    ImuParams { gyro_bias: bias, accel_noise: ACCEL_NOISE, accel_seed: ACCEL_SEED }
}

/// E9-sim (`bin/throw.rs` at its default spin and speed): true attitude, through `run_from`.
pub fn e9(qp: &QuadParams, delay: f32) -> Counts {
    let mut rng = Rng::new(42);
    let (mut ok, mut crash) = (0usize, 0usize);
    for _ in 0..N {
        let s0 = throw_state(&mut rng);
        let r = run_from(qp, &scenario(), s0, delay, true);
        let crashed = r.min_z() < 0.05;
        if crashed {
            crash += 1;
        }
        if !crashed && r.rms(6.0, 8.0) < 0.10 {
            ok += 1;
        }
    }
    Counts { ok, crash }
}

/// `bin/throw_est2`'s condition loop: the bias direction drawn per throw from its own stream, after the throw's state.
fn est2_loop(qp: &QuadParams, delay: f32, attitude_for: &dyn Fn(V3) -> Attitude) -> Counts {
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let (mut ok, mut crash) = (0usize, 0usize);
    for _ in 0..N {
        let s0 = throw_state(&mut rng);
        let bdir = V3::new(brng.gauss(), brng.gauss(), brng.gauss()).normalized();
        let (r, _) = simulate(qp, &scenario(), s0, delay, true, attitude_for(bdir));
        let crashed = r.min_z() < 0.05;
        if crashed {
            crash += 1;
        } else if r.rms(6.0, 8.0) < 0.10 {
            ok += 1;
        }
    }
    Counts { ok, crash }
}

/// E9-sim-est (`bin/throw_est2`'s gate rows): the plain magnitude gate, gyro bias of size `b` in a random direction.
pub fn est_gate(qp: &QuadParams, gains: MahonyGains, b: f32, delay: f32) -> Counts {
    est2_loop(qp, delay, &|dir| Attitude::Estimated { imu: imu(dir * b), gains })
}

/// E9-sim-est2 (`bin/throw_est2`'s policy rows): the throw-mode accelerometer policy.
pub fn est2_policy(qp: &QuadParams, gains: MahonyGains, policy: ThrowAccelPolicy, b: f32, delay: f32) -> Counts {
    est2_loop(qp, delay, &|dir| Attitude::EstimatedThrowPolicy { imu: imu(dir * b), gains, policy })
}

/// E9-sim-est3 (`bin/throw_est3`'s rows): the estimate started off by a pure tilt error `e0` about a horizontal axis
/// drawn per throw from its own stream; `policy` None is the gate.
pub fn est3(qp: &QuadParams, gains: MahonyGains, policy: Option<ThrowAccelPolicy>, b: f32, e0: f32, delay: f32) -> Counts {
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut arng = Rng::new(AXIS_SEED);
    let (mut ok, mut crash) = (0usize, 0usize);
    for _ in 0..N {
        let s0 = throw_state(&mut rng);
        let bdir = V3::new(brng.gauss(), brng.gauss(), brng.gauss()).normalized();
        let axis = V3::new(arng.gauss(), arng.gauss(), 0.0);
        let att = Attitude::EstimatedFrom { imu: imu(bdir * b), gains, policy, init_err: tilt_error(axis, e0) };
        let (r, _) = simulate(qp, &scenario(), s0, delay, true, att);
        let crashed = r.min_z() < 0.05;
        if crashed {
            crash += 1;
        } else if r.rms(6.0, 8.0) < 0.10 {
            ok += 1;
        }
    }
    Counts { ok, crash }
}
