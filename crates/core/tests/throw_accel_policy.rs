//! Throw-mode accelerometer policy mechanics (session 02, new file). Noiseless, closed-form inputs: these
//! check the decision logic, not any real IMU or any throw outcome (that is E9-sim-est2).
use murmur_core::control::GRAVITY;
use murmur_core::estimator::{Mahony, MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};

fn axis_angle(axis: V3, th: f32) -> Quat {
    let a = axis.normalized() * libm::sinf(th / 2.0);
    Quat { w: libm::cosf(th / 2.0), x: a.x, y: a.y, z: a.z }
}
/// What a multirotor accelerometer reads under collective thrust: along body z, whatever the tilt.
fn thrust_reading(g_units: f32) -> V3 {
    V3::new(0.0, 0.0, g_units * GRAVITY)
}

#[test]
fn rejects_one_g_thrust_while_estimate_says_tilted() {
    // The #1 failure: 1 g of thrust at 0.4 rad tilt passes the magnitude gate. In the throw window the policy
    // must reject it, before arming and after. Fails if `admit` falls back to the magnitude gate alone.
    let m = Mahony::new(MahonyGains::default(), axis_angle(V3::new(1.0, 0.0, 0.0), 0.4));
    let a = thrust_reading(1.0);
    let p = ThrowAccelPolicy::default();
    assert!(m.accel_admitted(a), "precondition: the magnitude gate admits it");
    assert!((m.accel_innovation(a) - 0.4).abs() < 1e-4, "innovation {}", m.accel_innovation(a));
    for s in [-0.1f32, 0.0, 0.5, 1.99] {
        assert!(!p.admit(&m, a, Some(s)), "admitted at since_arm {s}");
    }
}

#[test]
fn admits_one_g_when_estimate_is_near_level() {
    // Fails if the policy rejects everything (a policy that never uses the accelerometer would pass the test above).
    let m = Mahony::new(MahonyGains::default(), axis_angle(V3::new(0.3, 1.0, 0.0), 0.05));
    let p = ThrowAccelPolicy::default();
    assert!(p.admit(&m, thrust_reading(1.0), Some(0.5)));
    assert!(p.admit(&m, thrust_reading(1.1), Some(0.5)));
}

#[test]
fn magnitude_gate_still_applies_in_the_window() {
    let m = Mahony::new(MahonyGains::default(), Quat::IDENTITY);
    let p = ThrowAccelPolicy::default();
    assert!(!p.admit(&m, thrust_reading(1.5), Some(0.5)), "1.5 g level climb is not gravity");
    assert!(!p.admit(&m, V3::ZERO, Some(0.5)), "free fall");
    assert!(m.accel_innovation(V3::ZERO).is_finite());
}

#[test]
fn after_the_window_and_outside_throw_mode_it_is_the_magnitude_gate() {
    // Registered failure mode (b): after the window, tilted 1 g thrust is admitted again, exactly as `update` would.
    let m = Mahony::new(MahonyGains::default(), axis_angle(V3::new(1.0, 0.0, 0.0), 0.4));
    let p = ThrowAccelPolicy::default();
    for a in [thrust_reading(1.0), thrust_reading(1.5), V3::new(0.5, -0.2, 9.7), V3::ZERO] {
        assert_eq!(p.admit(&m, a, Some(2.0)), m.accel_admitted(a));
        assert_eq!(p.admit(&m, a, None), m.accel_admitted(a));
    }
}

#[test]
fn registered_values() {
    // E9-sim-est2 registration (e75d117): 0.10 rad, 2.0 s.
    let p = ThrowAccelPolicy::default();
    assert_eq!((p.max_innovation, p.window), (0.10, 2.0));
}
