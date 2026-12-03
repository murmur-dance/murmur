//! IMU model physics and estimator-in-the-loop sanity (session 01, new file). Domain: sim only; the IMU
//! parameters are PLACEHOLDER, so these check the model's physics, not any real sensor.
use murmur_core::control::GRAVITY;
use murmur_core::estimator::MahonyGains;
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn tilted(axis: V3, th: f32) -> Quat {
    let a = axis.normalized() * (th / 2.0).sin();
    Quat { w: (th / 2.0).cos(), x: a.x, y: a.y, z: a.z }
}
fn state(q: Quat, v: V3, w: V3, each: f32) -> State {
    State { p: V3::new(0.0, 0.0, 5.0), v, q, w, thrust: [each; 4] }
}

#[test]
fn free_fall_reads_zero() {
    let qp = QuadParams::micro45();
    let s = state(tilted(V3::new(1.0, 2.0, -1.0), 2.0), V3::ZERO, V3::new(3.0, -2.0, 1.0), 0.0);
    assert!(specific_force(&qp, &s, V3::ZERO).norm() < 1e-6);
}

#[test]
fn thrust_reads_along_body_z_at_any_tilt() {
    // The fact the accelerometer gate cannot see past: tilt does not change the reading, thrust does.
    let qp = QuadParams::micro45();
    for th in [0.0f32, 0.5, 1.0, 2.5] {
        let s = state(tilted(V3::new(0.0, 1.0, 0.0), th), V3::ZERO, V3::ZERO, 0.1);
        let a = specific_force(&qp, &s, V3::ZERO);
        let want = 0.4 / qp.af.mass;
        assert!(a.x.abs() < 1e-5 && a.y.abs() < 1e-5 && (a.z - want).abs() < 1e-4, "tilt {th}: {a:?}");
    }
}

#[test]
fn hover_thrust_reads_one_g() {
    let qp = QuadParams::micro45();
    let s = state(Quat::IDENTITY, V3::ZERO, V3::ZERO, qp.af.mass * GRAVITY / 4.0);
    let a = specific_force(&qp, &s, V3::ZERO);
    assert!((a.z - GRAVITY).abs() < 1e-4 && a.x.abs() < 1e-6 && a.y.abs() < 1e-6);
}

#[test]
fn specific_force_matches_plant_acceleration() {
    // Finite difference of the plant's velocity, plus gravity, rotated into the body frame, must equal the
    // model's reading. Zero body rate and steady motor thrust so neither changes within the step.
    let qp = QuadParams::micro45();
    let q = tilted(V3::new(1.0, -0.5, 0.2), 0.7);
    let each = 0.09;
    let mut s = state(q, V3::new(1.0, -2.0, 0.5), V3::ZERO, each);
    let dist = V3::new(0.01, 0.02, -0.005);
    let a_model = specific_force(&qp, &s, dist);
    let v0 = s.v;
    let dt = 1e-4;
    plant_step(&qp, &mut s, &[each; 4], dist, dt);
    let a_fd = q.rotate_inv((s.v - v0) * (1.0 / dt) + V3::new(0.0, 0.0, GRAVITY));
    assert!((a_fd - a_model).norm() < 1e-2, "fd {a_fd:?} model {a_model:?}");
}

#[test]
fn estimated_attitude_hover_meets_e1_sim_line_with_small_bias() {
    // Sanity, not an experiment: hover from the ground with the estimator in the loop, 0.01 rad/s
    // bias on every axis, against the E1-sim pass line (< 10 cm RMS over the last 10 s).
    fn hover(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.0) }
    fn none(_t: f32) -> V3 { V3::ZERO }
    let sc = Scenario { duration: 20.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 7 };
    let imu = ImuParams { gyro_bias: V3::new(0.01, 0.01, 0.01), accel_noise: 0.05, accel_seed: 13 };
    let s0 = State { p: V3::ZERO, v: V3::ZERO, q: Quat::IDENTITY, w: V3::ZERO, thrust: [0.0; 4] };
    let (r, st) = simulate(&QuadParams::micro45(), &sc, s0, 0.0, false, Attitude::Estimated { imu, gains: MahonyGains::default() });
    assert!(!r.killed);
    assert!(r.rms(10.0, 20.0) < 0.10, "rms {}", r.rms(10.0, 20.0));
    assert!(st.tilt_err_end < 0.02, "tilt err {}", st.tilt_err_end);
}
