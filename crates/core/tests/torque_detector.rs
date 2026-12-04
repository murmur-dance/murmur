//! E9-sim-detect2 (session 09, new file): D2's counting and torque-free rules. No hand model, no flight.
use murmur_core::control::GRAVITY;
use murmur_core::detect::{torque_free_step, DetectParams, ReleaseDetector, TorqueFreeDetector, TorqueParams};
use murmur_core::math::V3;

fn zero_g() -> V3 {
    V3::new(0.01, -0.02, 0.03)
}
fn one_g() -> V3 {
    V3::new(0.0, 0.0, GRAVITY)
}
fn d2() -> TorqueFreeDetector {
    TorqueFreeDetector::new(DetectParams::default(), TorqueParams::default())
}
/// A tumbling spin with large |w_xy| |w_z|, so the gyroscopic term is large (21 rad/s^2 at |w| = 8 rad/s).
fn tumble() -> V3 {
    V3::new(4.0, -3.0, 5.6)
}

#[test]
fn defaults_are_the_registered_d2() {
    let t = TorqueParams::default();
    assert_eq!((t.inertia.x, t.inertia.y, t.inertia.z), (2.4e-5, 2.4e-5, 4.0e-5));
    assert_eq!((t.max_residual, t.dt), (0.5, 0.001));
    let d = d2();
    assert_eq!(d.mag.samples, 100);
    assert!((d.mag.max_accel - 0.3 * GRAVITY).abs() < 1e-6);
}

#[test]
fn a_torque_free_tumble_fires_on_exactly_the_100th_sample_and_latches() {
    let t = TorqueParams::default();
    let mut d = d2();
    let mut w = tumble();
    for _ in 0..500 {
        assert!(!d.update(true, one_g(), w));
    }
    for k in 1..=100u32 {
        let f = d.update(true, zero_g(), w);
        assert_eq!(f, k == 100, "sample {k}");
        assert_eq!(d.run(), k);
        w = torque_free_step(w, t.inertia, t.dt);
    }
    assert!(d.update(true, one_g(), V3::ZERO) && d.update(false, one_g(), V3::ZERO) && d.fired());
    // The prediction is stepped once per sample before the comparison: with a threshold of 1e-4 rad/s the exact
    // sequence still fires on sample 100 (a one-step lag would be off by w'_tf dt = 0.02 rad/s here).
    let tight = TorqueParams { max_residual: 1e-4, ..t };
    let mut d = TorqueFreeDetector::new(DetectParams::default(), tight);
    let mut w = tumble();
    for k in 1..=100u32 {
        assert_eq!(d.update(true, zero_g(), w), k == 100, "tight, sample {k}");
        w = torque_free_step(w, t.inertia, t.dt);
    }
}

#[test]
fn the_gyroscopic_term_is_needed_a_held_rate_and_a_spin_up_never_fire() {
    let t = TorqueParams::default();
    // Holding the tumble's rate constant is a torque (w x J w): 21 rad/s^2 here, so it never survives 100 samples.
    let mut d = d2();
    for _ in 0..1000 {
        assert!(!d.update(true, zero_g(), tumble()));
        assert!(d.run() < 100);
    }
    // A spin-up along the rate (the hand model's wind-up at T_w 0.5 s, |w0| 4 rad/s: 8 rad/s^2) on top of the torque-free
    // path: the residual passes 0.5 rad/s within 63 samples of any start.
    let mut d = d2();
    let mut w = V3::new(0.0, 0.6, 0.8);
    let (mut longest, mut restarts) = (0, 0);
    for _ in 0..1000 {
        let before = d.run();
        assert!(!d.update(true, zero_g(), w));
        restarts += (d.run() == 1 && before > 0) as u32;
        longest = longest.max(d.run());
        w = torque_free_step(w, t.inertia, t.dt) + w.normalized() * (8.0 * t.dt);
    }
    assert!(longest <= 63 && restarts > 10, "longest run {longest}, restarts {restarts}");
    // The same tumble with an isotropic detector inertia (no gyroscopic term) never fires either: the model matters.
    let iso = TorqueParams { inertia: V3::new(2.4e-5, 2.4e-5, 2.4e-5), ..t };
    let mut d = TorqueFreeDetector::new(DetectParams::default(), iso);
    let mut w = tumble();
    for _ in 0..1000 {
        assert!(!d.update(true, zero_g(), w));
        w = torque_free_step(w, t.inertia, t.dt);
    }
}

#[test]
fn a_torque_break_restarts_the_run_at_that_sample_and_magnitude_or_disarm_resets_it() {
    let t = TorqueParams::default();
    let mut w = tumble();
    let mut d = d2();
    for _ in 0..60 {
        d.update(true, zero_g(), w);
        w = torque_free_step(w, t.inertia, t.dt);
    }
    assert_eq!(d.run(), 60);
    // A 0.6 rad/s jump (a hand) breaks it: the run restarts at 1 from this sample, then fires 99 samples later.
    w = w + V3::new(0.6, 0.0, 0.0);
    assert!(!d.update(true, zero_g(), w));
    assert_eq!(d.run(), 1);
    for k in 2..=100u32 {
        w = torque_free_step(w, t.inertia, t.dt);
        assert_eq!(d.update(true, zero_g(), w), k == 100, "sample {k} after the restart");
    }
    // As D1: a reading at or above the threshold, or one unarmed sample, resets to 0.
    let at = V3::new(0.0, 0.0, DetectParams::default().max_accel);
    for (armed, a) in [(true, one_g()), (true, at), (false, zero_g())] {
        let mut d = d2();
        let mut w = tumble();
        for _ in 0..99 {
            d.update(true, zero_g(), w);
            w = torque_free_step(w, t.inertia, t.dt);
        }
        assert!(!d.update(armed, a, w));
        assert_eq!(d.run(), 0, "breaker {armed} {a:?}");
    }
}

#[test]
fn d2_never_fires_where_d1_would_not_and_never_before_it() {
    // A stream that mixes free fall, 1 g, and rates with and without torque: on every sample D2's run <= D1's run.
    let t = TorqueParams::default();
    let mut d1 = ReleaseDetector::new(DetectParams::default());
    let mut d2 = d2();
    let mut w = tumble();
    for k in 0..5000u32 {
        let a = if (k / 137) % 3 == 2 { one_g() } else { zero_g() };
        let kick = if k % 211 == 0 { V3::new(0.0, 0.0, 0.7) } else { V3::ZERO };
        w = torque_free_step(w, t.inertia, t.dt) + kick;
        let (f1, f2) = (d1.update(true, a), d2.update(true, a, w));
        assert!(!f2 || f1, "sample {k}: D2 fired, D1 did not");
        assert!(d2.run() <= d1.run() || d1.fired(), "sample {k}");
        if f1 {
            break;
        }
    }
}
