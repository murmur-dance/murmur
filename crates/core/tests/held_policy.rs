//! Pre-release ("held") accelerometer policy mechanics (session 05, new file, E9-sim-hand (b)). Noiseless,
//! closed-form inputs: these check the decision, not any hand motion or throw outcome (that is E9-sim-hand).
use murmur_core::control::GRAVITY;
use murmur_core::estimator::{Mahony, MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};

#[test]
fn rejects_an_in_band_hand_push() {
    // A level drone pushed horizontally at 0.4 g reads 1.08 g, 0.38 rad off up: inside the magnitude gate.
    // Fails if `admit_held` is the magnitude gate alone.
    let m = Mahony::new(MahonyGains::default(), Quat::IDENTITY);
    let a = V3::new(0.4 * GRAVITY, 0.0, GRAVITY);
    assert!(m.accel_admitted(a), "precondition: the magnitude gate admits it");
    assert!(!ThrowAccelPolicy::default().admit_held(&m, a));
}

#[test]
fn admits_gravity_when_still() {
    // Fails if the policy rejects everything (gyro-only would pass the test above).
    let m = Mahony::new(MahonyGains::default(), Quat::IDENTITY);
    let p = ThrowAccelPolicy::default();
    assert!(p.admit_held(&m, V3::new(0.0, 0.0, GRAVITY)));
    assert!(p.admit_held(&m, V3::new(0.05 * GRAVITY, 0.0, GRAVITY))); // 0.05 rad off: inside 0.10
}

#[test]
fn magnitude_gate_still_applies() {
    // Aligned with the estimated up but 1.5 g (a vertical hand push): rejected. Fails if the magnitude check is dropped.
    let m = Mahony::new(MahonyGains::default(), Quat::IDENTITY);
    assert!(!ThrowAccelPolicy::default().admit_held(&m, V3::new(0.0, 0.0, 1.5 * GRAVITY)));
}

#[test]
fn same_decision_as_the_throw_window() {
    // `admit_held` is the throw-window decision without the time limit.
    let p = ThrowAccelPolicy::default();
    let m = Mahony::new(MahonyGains::default(), Quat { w: 0.99, x: 0.1, y: -0.05, z: 0.02 });
    for a in [V3::new(0.0, 0.0, GRAVITY), V3::new(1.0, -2.0, 9.0), V3::new(0.5, 0.3, 10.5), V3::ZERO] {
        assert_eq!(p.admit_held(&m, a), p.admit(&m, a, Some(0.0)), "{a:?}");
    }
}
