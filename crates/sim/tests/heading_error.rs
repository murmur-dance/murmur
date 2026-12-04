//! E9-sim-heading plumbing (session 07, new file). Sim only, PLACEHOLDER IMU: checks that the release-error helper is a
//! world-vertical heading error of the registered size on top of the E9-sim-est3 tilt error, and that it reaches the
//! estimator and the flight; no throw outcomes.
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn up_body(q: Quat) -> V3 {
    q.rotate_inv(V3::new(0.0, 0.0, 1.0))
}
fn angle(a: V3, b: V3) -> f32 {
    (a.normalized().dot(b.normalized())).clamp(-1.0, 1.0).acos()
}
/// Signed twist about world vertical of the world-frame error d = q_est * q_true^-1 (swing-twist), rad.
fn heading_of(q_est: Quat, q_true: Quat) -> f32 {
    let d = q_est.hamilton(q_true.conj());
    let (w, z) = if d.w < 0.0 { (-d.w, -d.z) } else { (d.w, d.z) };
    2.0 * z.atan2(w)
}
fn some_attitudes() -> [Quat; 3] {
    [
        Quat::IDENTITY,
        Quat { w: 0.3, x: 0.8, y: -0.4, z: 0.2 }.normalized(),
        Quat { w: -0.6, x: 0.1, y: 0.5, z: 0.6 }.normalized(),
    ]
}
const PSIS: [f32; 6] = [0.1, -0.1, 0.5, -0.75, 1.0, 1.5];

#[test]
fn release_error_has_exactly_the_registered_tilt_and_heading() {
    // Fails if psi is applied in the body frame (q * R_z): "up" then moves and the heading is not psi at attitudes far
    // from level. Fails if the order is T * R_z: the body-frame "up" error then turns with psi (pairing across psi lost).
    for q in some_attitudes() {
        for (ax, ay) in [(1.0f32, 0.0f32), (0.3, -0.9), (-2.0, 1.5)] {
            for e_t in [0.0f32, 0.2] {
                let up0 = up_body(estimate_start(tilt_error(V3::new(ax, ay, 0.0), e_t), q));
                for psi in PSIS {
                    let q_est = estimate_start(release_error(V3::new(ax, ay, 0.0), e_t, psi), q);
                    let tilt = angle(up_body(q_est), up_body(q));
                    assert!((tilt - e_t).abs() < 2e-3, "q {q:?} e_t {e_t} psi {psi}: tilt {tilt}");
                    let up = up_body(q_est);
                    let du = ((up.x - up0.x).powi(2) + (up.y - up0.y).powi(2) + (up.z - up0.z).powi(2)).sqrt();
                    assert!(du < 1e-5, "q {q:?} e_t {e_t} psi {psi}: body up moved {du} with psi");
                    let h = heading_of(q_est, q);
                    assert!((h - psi).abs() < 1e-4, "q {q:?} e_t {e_t} psi {psi}: heading {h}");
                }
            }
        }
    }
}

#[test]
fn zero_heading_is_exactly_the_session_03_tilt_error() {
    // The E9-sim-heading controls (psi0 = 0 reproduces E9-sim-est2, E9-sim-est and E9-sim-est3) depend on this.
    for e_t in [0.0f32, 0.2] {
        let a = release_error(V3::new(0.4, -1.2, 0.0), e_t, 0.0);
        let b = tilt_error(V3::new(0.4, -1.2, 0.0), e_t);
        assert_eq!((a.w, a.x, a.y, a.z), (b.w, b.x, b.y, b.z));
    }
}

fn hover(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.0) }
fn none(_t: f32) -> V3 { V3::ZERO }
fn tumble() -> State {
    let q = Quat { w: 0.3, x: 0.8, y: -0.4, z: 0.2 }.normalized();
    State { p: V3::new(0.0, 0.0, 2.0), v: V3::new(0.5, 0.0, 0.0), q, w: V3::new(4.0, -3.0, 1.0), thrust: [0.0; 4] }
}
fn run(att: Attitude) -> (Vec<f32>, EstStats) {
    let sc = Scenario { duration: 3.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
    let (r, st) = simulate(&QuadParams::micro45(), &sc, tumble(), 0.1, true, att);
    (r.trace.iter().flat_map(|s| [s.p.x, s.p.y, s.p.z]).collect(), st)
}

#[test]
fn heading_error_reaches_the_flight_and_the_estimator_cannot_remove_it() {
    let imu = ImuParams { gyro_bias: V3::ZERO, accel_noise: 0.05, accel_seed: 13 };
    let g = MahonyGains::default();
    let p = ThrowAccelPolicy::default();
    let from = |e| Attitude::EstimatedFrom { imu, gains: g, policy: Some(p), init_err: e };
    let ax = V3::new(1.0, 0.0, 0.0);
    let (t0, s0) = run(from(release_error(ax, 0.0, 0.0)));
    let (t1, s1) = run(from(release_error(ax, 0.0, 0.5)));
    // It reaches the flight: a different trajectory.
    assert_ne!(t0, t1);
    // The estimator has no heading reference, so after 3 s the total error is still about psi while the tilt error is
    // small. Fails if the init path drops psi (err_end near s0's) or if something corrects heading.
    assert!(s0.err_end < 0.05, "psi 0: err_end {}", s0.err_end);
    assert!((s1.err_end - 0.5).abs() < 0.05, "psi 0.5: err_end {}", s1.err_end);
    assert!(s1.tilt_err_end < 0.05, "psi 0.5: tilt_err_end {}", s1.tilt_err_end);
}
