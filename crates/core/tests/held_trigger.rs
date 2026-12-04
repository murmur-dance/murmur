//! IMU-only held-mode trigger mechanics (session 06, new file, E9-sim-trigger, #19). Noiseless, closed-form inputs:
//! these check the state machine, not any hand motion or throw outcome (that is `bin/held_trigger`).
use murmur_core::control::GRAVITY;
use murmur_core::estimator::{HeldTrigger, Mahony, MahonyGains, PreRelease, ThrowAccelPolicy};
use murmur_core::gyrocal::CalOutcome;
use murmur_core::math::{Quat, V3};

fn push() -> V3 {
    // A level drone pushed horizontally at 0.4 g: inside the magnitude gate, 0.38 rad off up.
    V3::new(0.4 * GRAVITY, 0.0, GRAVITY)
}
fn still() -> V3 {
    V3::new(0.0, 0.0, GRAVITY)
}

#[test]
fn waiting_uses_the_magnitude_gate_and_an_accepted_calibration_enters_held() {
    // Fails if the trigger starts held (no gate before calibration) or never enters held.
    let mut m = Mahony::new(MahonyGains::default(), Quat::IDENTITY);
    let mut t = HeldTrigger::new(ThrowAccelPolicy::default());
    assert_eq!(t.state(), PreRelease::Waiting);
    assert!(t.admit(&m, push()), "waiting must use the magnitude gate");
    assert!(t.on_calibration(CalOutcome::Bias(V3::new(0.01, -0.02, 0.03)), &mut m));
    assert_eq!(t.state(), PreRelease::Held);
    assert!(!t.admit(&m, push()), "held must reject an in-band push");
    assert!(t.admit(&m, still()), "held must admit a still reading");
}

#[test]
fn a_refused_calibration_does_not_enter_held() {
    // Fails if any outcome other than an accepted bias starts held mode or sets a bias.
    let mut m = Mahony::new(MahonyGains::default(), Quat::IDENTITY);
    let mut t = HeldTrigger::new(ThrowAccelPolicy::default());
    for o in [CalOutcome::GyroNotStill, CalOutcome::AccelTurned, CalOutcome::AccelNotOneG, CalOutcome::Incomplete] {
        assert!(!t.on_calibration(o, &mut m), "{o:?}");
        assert_eq!(t.state(), PreRelease::Waiting, "{o:?}");
        assert_eq!(t.gyro_bias(), V3::ZERO, "{o:?}");
    }
}

#[test]
fn entry_takes_the_bias_and_resets_the_estimators_bias_estimate_keeping_attitude() {
    // Fails if the estimator keeps its own bias estimate (the bias would be removed twice), or if entry moves the
    // attitude estimate.
    let g = MahonyGains::default();
    let mut m = Mahony::new(g, Quat::IDENTITY);
    let tilted = V3::new(0.0, 0.2 * GRAVITY, GRAVITY);
    for _ in 0..500 {
        m.update(V3::new(0.1, 0.0, 0.0), tilted, 0.001);
    }
    assert!(m.bias().norm() > 0.01, "precondition: a learned bias estimate, {:?}", m.bias());
    let q = m.q();
    let b = V3::new(0.2, -0.1, 0.05);
    let mut t = HeldTrigger::new(ThrowAccelPolicy::default());
    assert!(t.on_calibration(CalOutcome::Bias(b), &mut m));
    assert_eq!(m.bias(), V3::ZERO);
    assert_eq!((m.q().w, m.q().x, m.q().y, m.q().z), (q.w, q.x, q.y, q.z));
    assert_eq!(t.gyro_bias(), b);
}

#[test]
fn later_calibrations_are_ignored() {
    // Once held, a second window must not change the bias or reset the estimator again.
    let mut m = Mahony::new(MahonyGains::default(), Quat::IDENTITY);
    let mut t = HeldTrigger::new(ThrowAccelPolicy::default());
    let b = V3::new(0.01, 0.0, 0.0);
    t.on_calibration(CalOutcome::Bias(b), &mut m);
    for _ in 0..200 {
        m.update(V3::new(0.0, 0.05, 0.0), V3::new(0.0, 0.05 * GRAVITY, GRAVITY), 0.001);
    }
    let before = m.bias();
    assert!(!t.on_calibration(CalOutcome::Bias(V3::new(0.5, 0.5, 0.5)), &mut m));
    assert_eq!(t.gyro_bias(), b);
    assert_eq!(m.bias(), before);
}
