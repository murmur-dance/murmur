//! Mahony attitude estimator: correctness against closed-form truth (session 01, new file).
//! These check the filter's mechanics on noiseless inputs; they say nothing about real IMU data.
use murmur_core::control::GRAVITY;
use murmur_core::estimator::{Mahony, MahonyGains};
use murmur_core::math::{Quat, V3};

const DT: f32 = 0.001;

fn angle(a: Quat, b: Quat) -> f32 {
    let d = (a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z).abs().min(1.0);
    2.0 * libm::acosf(d)
}
fn axis_angle(axis: V3, th: f32) -> Quat {
    let a = axis.normalized() * libm::sinf(th / 2.0);
    Quat { w: libm::cosf(th / 2.0), x: a.x, y: a.y, z: a.z }
}
/// Specific force a resting IMU reads with attitude q (gravity reaction, body frame).
fn rest_accel(q: Quat) -> V3 {
    q.rotate_inv(V3::new(0.0, 0.0, GRAVITY))
}
fn run(m: &mut Mahony, gyro: V3, accel: V3, secs: f32) {
    for _ in 0..(secs / DT) as usize {
        m.update(gyro, accel, DT);
    }
}

#[test]
fn level_and_static_stays_level() {
    let mut m = Mahony::new(MahonyGains::default(), Quat::IDENTITY);
    run(&mut m, V3::ZERO, rest_accel(Quat::IDENTITY), 5.0);
    assert!(angle(m.q(), Quat::IDENTITY) < 1e-4);
}

#[test]
fn inverted_and_static_stays_inverted() {
    // An Euler-angle filter is singular here; the quaternion filter must just hold.
    let q = axis_angle(V3::new(1.0, 0.0, 0.0), core::f32::consts::PI);
    let mut m = Mahony::new(MahonyGains::default(), q);
    run(&mut m, V3::ZERO, rest_accel(q), 5.0);
    assert!(angle(m.q(), q) < 1e-4, "err {}", angle(m.q(), q));
}

#[test]
fn corrects_a_half_radian_tilt_error() {
    let mut m = Mahony::new(MahonyGains::default(), axis_angle(V3::new(1.0, 0.0, 0.0), 0.5));
    run(&mut m, V3::ZERO, rest_accel(Quat::IDENTITY), 10.0);
    assert!(m.q().tilt() < 0.005, "tilt err {}", m.q().tilt());
}

#[test]
fn estimates_roll_pitch_gyro_bias() {
    let b = V3::new(0.05, -0.03, 0.0);
    let mut m = Mahony::new(MahonyGains::default(), Quat::IDENTITY);
    run(&mut m, b, rest_accel(Quat::IDENTITY), 15.0);
    let e = m.bias() - b;
    assert!(e.x.abs() < 0.003 && e.y.abs() < 0.003, "bias err {e:?}");
    assert!(m.q().tilt() < 0.003, "tilt err {}", m.q().tilt());
}

#[test]
fn yaw_bias_is_not_observable() {
    // Stated limitation, not a goal: without a yaw reference, z bias integrates into yaw error.
    let b = V3::new(0.0, 0.0, 0.05);
    let mut m = Mahony::new(MahonyGains::default(), Quat::IDENTITY);
    run(&mut m, b, rest_accel(Quat::IDENTITY), 10.0);
    assert!(m.bias().z.abs() < 1e-3);
    let yaw_err = angle(m.q(), Quat::IDENTITY);
    assert!((yaw_err - 0.5).abs() < 0.01, "yaw err {yaw_err}");
}

#[test]
fn free_fall_is_gyro_only_and_matches_closed_form() {
    let q0 = axis_angle(V3::new(0.3, -1.0, 0.5), 1.1);
    let w = V3::new(1.0, 2.0, -0.5);
    let mut m = Mahony::new(MahonyGains::default(), q0);
    let mut used = 0;
    for _ in 0..300 {
        used += m.update(w, V3::ZERO, DT) as u32;
    }
    assert_eq!(used, 0, "accelerometer must be ignored in free fall");
    let truth = q0.hamilton(axis_angle(w, w.norm() * 0.3));
    assert!(angle(m.q(), truth) < 1e-3, "err {}", angle(m.q(), truth));
}

#[test]
fn gate_admits_near_1g_only() {
    let m = Mahony::new(MahonyGains::default(), Quat::IDENTITY);
    let z = |k: f32| V3::new(0.0, 0.0, k * GRAVITY);
    assert!(m.accel_admitted(z(1.0)) && m.accel_admitted(z(1.14)) && m.accel_admitted(z(0.86)));
    for k in [0.0, 0.8, 1.2, 2.5] {
        assert!(!m.accel_admitted(z(k)), "admitted {k} g");
    }
}
