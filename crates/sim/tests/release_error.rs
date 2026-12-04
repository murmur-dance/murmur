//! E9-sim-est3 plumbing (session 03, new file). Sim only, PLACEHOLDER IMU: checks that the release-error helper is a
//! pure world-frame tilt of the registered size and that the new initial-error path is wired in; no throw outcomes.
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn up_body(q: Quat) -> V3 {
    q.rotate_inv(V3::new(0.0, 0.0, 1.0))
}
fn angle(a: V3, b: V3) -> f32 {
    (a.normalized().dot(b.normalized())).clamp(-1.0, 1.0).acos()
}
/// Twist of `q` about world vertical (swing-twist decomposition), rad.
fn twist_about_z(q: Quat) -> f32 {
    2.0 * q.z.atan2(q.w).abs()
}
fn some_attitudes() -> [Quat; 3] {
    [
        Quat::IDENTITY,
        Quat { w: 0.3, x: 0.8, y: -0.4, z: 0.2 }.normalized(),
        Quat { w: -0.6, x: 0.1, y: 0.5, z: 0.6 }.normalized(),
    ]
}

#[test]
fn tilt_error_moves_up_by_exactly_e0_with_no_twist() {
    // Fails if the error is applied in the body frame (q * err): "up" then moves by a different angle and the error
    // carries heading. Checked at attitudes far from level, where the two frames differ.
    for q in some_attitudes() {
        for (ax, ay) in [(1.0f32, 0.0f32), (0.3, -0.9), (-2.0, 1.5)] {
            for e0 in [0.05f32, 0.1, 0.3, 0.5] {
                let err = tilt_error(V3::new(ax, ay, 7.0), e0);
                let q_est = estimate_start(err, q);
                let d = angle(up_body(q_est), up_body(q));
                assert!((d - e0).abs() < 1e-4, "q {q:?} axis ({ax},{ay}) e0 {e0}: up moved {d}");
                assert!(twist_about_z(err) < 1e-6);
                assert!((quat_angle(q_est, q) - e0).abs() < 1e-4);
            }
        }
    }
}

#[test]
fn tilt_error_zero_is_exact_identity() {
    let e = tilt_error(V3::new(0.4, -1.2, 0.0), 0.0);
    for q in some_attitudes() {
        let p = estimate_start(e, q);
        assert_eq!((p.w, p.x, p.y, p.z), (q.w, q.x, q.y, q.z));
    }
}

fn hover(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.0) }
fn none(_t: f32) -> V3 { V3::ZERO }
fn tumble() -> State {
    let q = Quat { w: 0.3, x: 0.8, y: -0.4, z: 0.2 }.normalized();
    State { p: V3::new(0.0, 0.0, 2.0), v: V3::new(0.5, 0.0, 0.0), q, w: V3::new(4.0, -3.0, 1.0), thrust: [0.0; 4] }
}
fn trace(att: Attitude) -> Vec<f32> {
    let sc = Scenario { duration: 3.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
    let (r, _) = simulate(&QuadParams::micro45(), &sc, tumble(), 0.1, true, att);
    r.trace.iter().flat_map(|s| [s.p.x, s.p.y, s.p.z]).collect()
}

#[test]
fn zero_error_path_matches_the_session_02_variants_and_nonzero_differs() {
    let imu = ImuParams { gyro_bias: V3::new(0.01, -0.02, 0.01), accel_noise: 0.05, accel_seed: 13 };
    let g = MahonyGains::default();
    let p = ThrowAccelPolicy::default();
    let zero = tilt_error(V3::new(1.0, 0.0, 0.0), 0.0);
    let from = |policy, e| Attitude::EstimatedFrom { imu, gains: g, policy, init_err: e };
    assert_eq!(trace(from(None, zero)), trace(Attitude::Estimated { imu, gains: g }));
    assert_eq!(trace(from(Some(p), zero)), trace(Attitude::EstimatedThrowPolicy { imu, gains: g, policy: p }));
    // The other direction: a nonzero error must reach the estimator.
    let e = tilt_error(V3::new(1.0, 0.0, 0.0), 0.2);
    assert_ne!(trace(from(Some(p), e)), trace(from(Some(p), zero)));
}
