//! E9-sim-detect (session 08, new file): the release detector's counting rules. No hand model, no flight.
use murmur_core::control::GRAVITY;
use murmur_core::detect::{DetectParams, ReleaseDetector};
use murmur_core::math::V3;

fn zero_g() -> V3 {
    V3::new(0.01, -0.02, 0.03)
}
fn one_g() -> V3 {
    V3::new(0.0, 0.0, GRAVITY)
}

#[test]
fn fires_on_exactly_the_nth_consecutive_free_fall_sample_and_latches() {
    let mut d = ReleaseDetector::new(DetectParams::default());
    for _ in 0..500 {
        assert!(!d.update(true, one_g()));
    }
    for k in 1..=100u32 {
        let f = d.update(true, zero_g());
        assert_eq!(f, k == 100, "sample {k}");
        assert_eq!(d.run(), k);
    }
    // Latched: a 1 g reading or disarming no longer clears it.
    assert!(d.update(true, one_g()));
    assert!(d.update(false, one_g()));
    assert!(d.fired());
}

#[test]
fn one_reading_at_or_above_threshold_or_one_unarmed_sample_restarts_the_count() {
    let p = DetectParams::default();
    let at = V3::new(0.0, 0.0, p.max_accel); // exactly at the threshold: not free fall (strict)
    for breaker in [(true, one_g()), (true, at), (false, zero_g())] {
        let mut d = ReleaseDetector::new(p);
        for _ in 0..99 {
            d.update(true, zero_g());
        }
        assert!(!d.update(breaker.0, breaker.1), "breaker {breaker:?}");
        assert_eq!(d.run(), 0);
        for k in 1..100 {
            assert!(!d.update(true, zero_g()), "after breaker {breaker:?}, sample {k}");
        }
        assert!(d.update(true, zero_g()));
    }
}

#[test]
fn never_fires_while_not_armed() {
    let mut d = ReleaseDetector::new(DetectParams::default());
    for _ in 0..10_000 {
        assert!(!d.update(false, zero_g()));
    }
    assert_eq!(d.run(), 0);
}

#[test]
fn defaults_are_the_registered_d1() {
    let p = DetectParams::default();
    assert_eq!(p.samples, 100);
    assert!((p.max_accel - 0.3 * GRAVITY).abs() < 1e-6);
}
