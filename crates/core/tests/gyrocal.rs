//! Gyro-bias calibration and stillness check mechanics (session 04, new file). Deterministic inputs: these check the
//! arithmetic and the refusals, not any real IMU (every threshold is PLACEHOLDER, #5).
use murmur_core::control::GRAVITY;
use murmur_core::gyrocal::{CalOutcome, CalParams, GyroCal};
use murmur_core::math::V3;

const UP: V3 = V3::new(0.0, 0.0, GRAVITY);

fn tilted_up(th: f32) -> V3 {
    V3::new(GRAVITY * libm::sinf(th), 0.0, GRAVITY * libm::cosf(th))
}
/// Fill a default window: gyro = bias + alternating +-amp on every axis, accel from `accel(k)`.
fn window(bias: V3, amp: f32, accel: &dyn Fn(u32) -> V3) -> GyroCal {
    let p = CalParams::default();
    let mut c = GyroCal::new(p);
    for k in 0..p.samples {
        let s = if k % 2 == 0 { amp } else { -amp };
        c.push(bias + V3::new(s, s, s), accel(k));
    }
    c
}

#[test]
fn bias_and_std_are_exact_at_a_large_offset() {
    // 0.5 rad/s bias with +-0.05 alternating noise: mean is the bias, population std is 0.05. Fails if the window mean
    // drops the first-sample offset, or if the variance loses precision at a large offset.
    let b = V3::new(0.5, -0.3, 0.45);
    let c = window(b, 0.05, &|_| UP);
    let s = c.gyro_std();
    assert!((s.x - 0.05).abs() < 1e-4 && (s.y - 0.05).abs() < 1e-4 && (s.z - 0.05).abs() < 1e-4, "std {s:?}");
    match c.outcome() {
        CalOutcome::Bias(bh) => assert!((bh - b).norm() < 1e-5, "b_hat {bh:?}"),
        o => panic!("still window refused: {o:?}"),
    }
}

#[test]
fn a_gyro_that_spreads_more_than_noise_is_refused() {
    // +-0.15 rad/s is three times the PLACEHOLDER noise and above the 0.10 rad/s limit. Fails if the std check is skipped.
    assert_eq!(window(V3::ZERO, 0.15, &|_| UP).outcome(), CalOutcome::GyroNotStill);
    assert!(matches!(window(V3::ZERO, 0.08, &|_| UP).outcome(), CalOutcome::Bias(_)));
}

#[test]
fn an_accelerometer_that_turns_between_half_windows_is_refused() {
    // Second half tilted 0.02 rad (twice the 0.01 rad limit) must be refused; 0.005 rad must pass. Both directions.
    let half = CalParams::default().samples / 2;
    let turned = |th: f32| move |k: u32| if k < half { UP } else { tilted_up(th) };
    assert_eq!(window(V3::ZERO, 0.0, &turned(0.02)).outcome(), CalOutcome::AccelTurned);
    assert!(matches!(window(V3::ZERO, 0.0, &turned(0.005)).outcome(), CalOutcome::Bias(_)));
}

#[test]
fn an_accelerometer_that_does_not_read_one_g_is_refused() {
    assert_eq!(window(V3::ZERO, 0.0, &|_| UP * 1.1).outcome(), CalOutcome::AccelNotOneG);
    assert_eq!(window(V3::ZERO, 0.0, &|_| V3::ZERO).outcome(), CalOutcome::AccelNotOneG);
    assert!(matches!(window(V3::ZERO, 0.0, &|_| UP * 1.04).outcome(), CalOutcome::Bias(_)));
}

#[test]
fn incomplete_until_full_then_later_samples_are_ignored() {
    let p = CalParams::default();
    let mut c = GyroCal::new(p);
    for _ in 0..p.samples - 1 {
        assert!(!c.push(V3::new(0.1, 0.0, 0.0), UP));
    }
    assert_eq!(c.outcome(), CalOutcome::Incomplete);
    assert!(c.push(V3::new(0.1, 0.0, 0.0), UP));
    // A pick-up after the window closed must not change the result.
    for _ in 0..500 {
        assert!(c.push(V3::new(3.0, -2.0, 1.0), UP * 2.0));
    }
    match c.outcome() {
        CalOutcome::Bias(bh) => assert!((bh - V3::new(0.1, 0.0, 0.0)).norm() < 1e-6, "b_hat {bh:?}"),
        o => panic!("refused: {o:?}"),
    }
}
