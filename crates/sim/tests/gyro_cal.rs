//! E9-sim-cal plumbing (session 04, new file). IMU-model sim with PLACEHOLDER noise: checks the calibration window's
//! motion model and how the result is applied, not any real IMU or throw outcome.
use murmur_core::gyrocal::{CalOutcome, CalParams};
use murmur_core::math::V3;
use murmur_sim::*;

fn run(motion: CalMotion, bias: V3, noise: f32) -> CalOutcome {
    calibrate(CalParams::default(), motion, bias, noise, noise, &mut Rng::new(19), &mut Rng::new(23))
}

#[test]
fn still_and_noiseless_returns_the_bias() {
    // Fails if the window's gyro model drops the bias.
    let b = V3::new(0.12, -0.2, 0.07);
    match run(CalMotion::Still, b, 0.0) {
        CalOutcome::Bias(bh) => assert!((bh - b).norm() < 1e-5, "b_hat {bh:?}"),
        o => panic!("refused: {o:?}"),
    }
}

#[test]
fn constant_yaw_rotation_is_absorbed_as_bias() {
    // The registered blind spot: rotating about gravity leaves the accelerometer unchanged, so the rate ends up in
    // b_hat. Fails if the motion is not fed to the gyro.
    let b = V3::new(0.12, -0.2, 0.07);
    match run(CalMotion::Rotate(V3::new(0.0, 0.0, 0.1)), b, 0.0) {
        CalOutcome::Bias(bh) => assert!((bh - (b + V3::new(0.0, 0.0, 0.1))).norm() < 1e-4, "b_hat {bh:?}"),
        o => panic!("refused: {o:?}"),
    }
}

#[test]
fn tilting_rotation_is_refused() {
    // 0.1 rad/s about a horizontal axis turns gravity 0.05 rad between half-windows. Fails if the window's
    // accelerometer does not rotate with the drone.
    assert_eq!(run(CalMotion::Rotate(V3::new(0.6, -0.8, 0.0) * 0.1), V3::ZERO, 0.05), CalOutcome::AccelTurned);
}

#[test]
fn pick_up_is_refused() {
    // Fails if the pick-up pulse never reaches the readings.
    let m = CalMotion::PickUp { at: 0.5, dur: 0.3, rate: V3::new(0.0, 1.5, 0.0), lift: 3.0 };
    assert!(!matches!(run(m, V3::ZERO, 0.05), CalOutcome::Bias(_)));
}

#[test]
fn the_flight_sees_true_bias_minus_estimate() {
    // Fails if the estimate is added instead of subtracted (the flight would see 2b, not ~0).
    let b = V3::new(0.0, 0.0, 0.2);
    let r = calibrated_bias(b, run(CalMotion::Still, b, 0.0)).expect("still window refused");
    assert!(r.norm() < 1e-5, "residual {r:?}");
    assert_eq!(calibrated_bias(b, CalOutcome::GyroNotStill), None);
}
