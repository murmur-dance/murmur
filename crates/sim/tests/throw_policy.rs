//! E9-sim-est2 plumbing (session 02, new file). Sim only, PLACEHOLDER IMU: checks that the throw-mode policy is
//! wired in where it should be and nowhere else; it says nothing about throw outcomes.
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn hover(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.0) }
fn none(_t: f32) -> V3 { V3::ZERO }

fn imu() -> ImuParams {
    ImuParams { gyro_bias: V3::new(0.01, -0.02, 0.01), accel_noise: 0.05, accel_seed: 13 }
}
fn tumble() -> State {
    let q = Quat { w: 0.3, x: 0.8, y: -0.4, z: 0.2 }.normalized();
    State { p: V3::new(0.0, 0.0, 2.0), v: V3::new(0.5, 0.0, 0.0), q, w: V3::new(4.0, -3.0, 1.0), thrust: [0.0; 4] }
}
fn run(throw_mode: bool, att: Attitude) -> (Vec<f32>, EstStats) {
    let sc = Scenario { duration: 4.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
    let (r, st) = simulate(&QuadParams::micro45(), &sc, tumble(), 0.1, throw_mode, att);
    (r.trace.iter().flat_map(|s| [s.p.x, s.p.y, s.p.z]).collect(), st)
}

#[test]
fn outside_throw_mode_the_policy_is_the_magnitude_gate() {
    let est = Attitude::Estimated { imu: imu(), gains: MahonyGains::default() };
    let pol = Attitude::EstimatedThrowPolicy { imu: imu(), gains: MahonyGains::default(), policy: ThrowAccelPolicy::default() };
    let (a, _) = run(false, est);
    let (b, _) = run(false, pol);
    assert_eq!(a, b, "normal flight must be bit-identical to the session-01 estimator");
}

#[test]
fn in_throw_mode_the_policy_changes_the_run() {
    // The other direction: if the policy were not wired in, throw mode would also be bit-identical.
    let est = Attitude::Estimated { imu: imu(), gains: MahonyGains::default() };
    let pol = Attitude::EstimatedThrowPolicy { imu: imu(), gains: MahonyGains::default(), policy: ThrowAccelPolicy::default() };
    let (a, _) = run(true, est);
    let (b, _) = run(true, pol);
    assert_ne!(a, b);
}
