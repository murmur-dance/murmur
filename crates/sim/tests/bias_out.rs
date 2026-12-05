//! E2-sim-bias's filter (session 20, #53; new file, written before the registered run). Seeds 2000 and up, short runs and
//! hand-made states: none of these is a registered row.
use murmur_core::biaspos::{BiasPosEstimator, BiasPosParams};
use murmur_core::control::GRAVITY;
use murmur_core::estimator::{Mahony, MahonyGains, ThrowAccelPolicy};
use murmur_core::lighthouse::MAX_SENSORS;
use murmur_core::math::{Quat, V3};
use murmur_core::tiltpos::TiltPosParams;
use murmur_sim::*;

fn up_err(a: Quat, b: Quat) -> f32 {
    let z = V3::new(0.0, 0.0, 1.0);
    a.rotate_inv(z).dot(b.rotate_inv(z)).clamp(-1.0, 1.0).acos()
}

fn yaw(a: f32) -> Quat {
    Quat { w: (0.5 * a).cos(), x: 0.0, y: 0.0, z: (0.5 * a).sin() }
}

fn xy(v: V3) -> f32 {
    (v.x * v.x + v.y * v.y).sqrt()
}

const B: V3 = V3 { x: 0.015, y: -0.01, z: 0.0 };

/// A still, level drone at `heading` with gyro bias `B` (body x and y), Mahony on the gyro alone from the true attitude
/// and zero bias estimate, the filter reset into it after every sweep for 20 s. Returns Mahony's bias-estimate error in
/// body x-y (rad/s) and its tilt error (rad). With `add` false the bias error is taken from the filter and dropped.
/// At heading 2.5 rad a body-frame coupling read as world-frame turns the wrong way (cos 2.5 < 0); at 1.6 rad R^T is
/// about -R, so a transposed B acts as a flipped sign.
fn still_bias(heading: f32, add: bool) -> (f32, f32) {
    let lh = LhSim { seed: 2000, ..LhSim::placeholder() };
    let q_true = yaw(heading);
    let p_true = V3::new(0.3, -0.2, 1.0);
    let mut m = Mahony::new(MahonyGains::default(), q_true);
    let mut e = BiasPosEstimator::new(BiasPosParams::default(), p_true + V3::new(0.01, 0.0, -0.01), V3::ZERO);
    let mut rng = Rng::new(lh.seed);
    let f = q_true.rotate_inv(V3::new(0.0, 0.0, GRAVITY));
    for k in 0..20_000usize {
        for j in 0..2 {
            if k % lh.period == lh.offset[j] {
                let sw = lh_sweep(&lh, j, p_true, q_true, &[false; MAX_SENSORS], &mut rng);
                e.update_sweep(&lh.stations[j], &lh.rx, &sw, m.q());
                m.rotate_world(e.take_tilt());
                let db = e.take_bias();
                if add {
                    m.add_bias(db);
                }
            }
        }
        let q_k = m.q();
        m.update_with(B, f, 0.001, false);
        e.predict(f, q_k, 0.001);
    }
    (xy(m.bias() - B), up_err(m.q(), q_true))
}

#[test]
fn the_bias_states_find_a_body_frame_gyro_bias_at_two_headings() {
    for h in [2.5f32, 1.6] {
        let (b, t) = still_bias(h, true);
        assert!(b < 1e-3, "heading {h}: bias-estimate error {b} rad/s after 20 s");
        assert!(t < 2e-3, "heading {h}: tilt error {t} rad after 20 s");
    }
    // The probe can fail: if the bias error is never handed to Mahony, its estimate stays at zero, |B_xy| = 0.018 rad/s.
    let (kept, _) = still_bias(2.5, false);
    assert!(kept > 0.017, "without add_bias: {kept} rad/s");
}

#[test]
fn add_bias_adds_clamps_and_leaves_the_attitude() {
    let q0 = yaw(1.0);
    let mut m = Mahony::new(MahonyGains::default(), q0);
    m.add_bias(V3::new(0.01, -0.02, 0.03));
    assert_eq!(format!("{:?}", m.q()), format!("{:?}", q0.normalized()));
    let b = m.bias();
    assert!((b.x - 0.01).abs() < 1e-9 && (b.y + 0.02).abs() < 1e-9 && (b.z - 0.03).abs() < 1e-9, "{b:?}");
    let l = m.g.bias_limit;
    m.add_bias(V3::new(10.0, -10.0, 0.0));
    let b = m.bias();
    assert!(b.x == l && b.y == -l && (b.z - 0.03).abs() < 1e-9, "not clamped to {l}: {b:?}");
}

/// The trace of an open-loop hover, seed 2001, 10 s, gyro bias 0.01 rad/s about (1, 1, 0) / sqrt 2.
fn hover(est: OutState) -> (PosTrace, OutTrace) {
    let qp = QuadParams::micro45();
    let (mut sc, mut imu, start, lh) = e2_case(e2_hover, 2001);
    sc.duration = 10.0;
    imu.gyro_bias = V3::new(0.01, 0.01, 0.0) * core::f32::consts::FRAC_1_SQRT_2;
    let (_, _, pt, ot) = simulate_out(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &OutRun::scenario(&lh, est, false, None));
    (pt, ot)
}

#[test]
fn with_no_bias_uncertainty_bias_mode_is_tilt_mode() {
    let p0 = e2_start().p + E2_P0_ERR;
    let none = BiasPosParams { bias_psd: 0.0, bias0_sd: 0.0, ..BiasPosParams::default() };
    let (a, _) = hover(OutState::bias(none, p0));
    let (t, _) = hover(OutState::tilt(TiltPosParams::default(), p0));
    assert_eq!(a.samples.len(), t.samples.len());
    let same = a.samples.iter().zip(&t.samples).all(|(x, y)| x.p_hat == y.p_hat && x.v_hat == y.v_hat);
    assert!(same, "bias mode with zero bias covariance differs from tilt mode");
    // The probe can fail: with the registered bias covariance the trace is not tilt mode's.
    let (r, _) = hover(OutState::bias(BiasPosParams::default(), p0));
    assert!(r.samples.iter().zip(&t.samples).any(|(x, y)| x.p_hat != y.p_hat), "bias states changed nothing");
}

#[test]
fn in_a_hover_the_bias_states_find_the_x_y_bias_and_tilt_mode_does_not() {
    let p0 = e2_start().p + E2_P0_ERR;
    let b = V3::new(0.01, 0.01, 0.0) * core::f32::consts::FRAC_1_SQRT_2;
    let (_, ot) = hover(OutState::bias(BiasPosParams::default(), p0));
    let end = xy(*ot.bias.last().unwrap() - b);
    assert!(end < 2e-3, "bias mode: x-y bias-estimate error {end} rad/s after 10 s");
    // The probe can fail: tilt mode never moves Mahony's bias estimate in flight (accelerometer off), so its error is |b|.
    let (_, ot) = hover(OutState::tilt(TiltPosParams::default(), p0));
    let tilt = xy(*ot.bias.last().unwrap() - b);
    assert!(tilt > 9e-3, "tilt mode: x-y bias-estimate error {tilt} rad/s after 10 s");
}
