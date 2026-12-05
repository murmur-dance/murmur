//! E2-sim-out's filter and loop (session 19, #46; new file). Seeds 100 and up, short runs and hand-made states: none of
//! these is a registered row (the registration's rows are E2-sim's seeds 0-19 and the E9 throws, IC seed 42).
use murmur_core::control::{PositionGains, GRAVITY};
use murmur_core::estimator::{Mahony, MahonyGains, ThrowAccelPolicy};
use murmur_core::lighthouse::MAX_SENSORS;
use murmur_core::math::{Quat, V3};
use murmur_core::position::PosEstParams;
use murmur_core::tiltpos::{TiltPosEstimator, TiltPosParams};
use murmur_sim::*;

fn up_err(a: Quat, b: Quat) -> f32 {
    let z = V3::new(0.0, 0.0, 1.0);
    a.rotate_inv(z).dot(b.rotate_inv(z)).clamp(-1.0, 1.0).acos()
}

fn yaw(a: f32) -> Quat {
    Quat { w: (0.5 * a).cos(), x: 0.0, y: 0.0, z: (0.5 * a).sin() }
}

/// A still drone at heading 2.5 rad whose attitude estimate starts 20 mrad off in tilt (world frame), Mahony on the gyro
/// alone, the filter reset into it after every sweep. At this heading a reset applied in the body frame turns the wrong
/// way (cos 2.5 < 0), and a flipped tilt Jacobian drives the tilt the wrong way: either way the error does not shrink.
fn still_recovery(reset: bool) -> (f32, f32, f32) {
    let lh = LhSim { seed: 1900, ..LhSim::placeholder() };
    let q_true = yaw(2.5);
    let p_true = V3::new(0.3, -0.2, 1.0);
    let err = tilt_error(V3::new(1.0, 1.0, 0.0), 0.02);
    let mut m = Mahony::new(MahonyGains::default(), err.conj().hamilton(q_true));
    let start = up_err(m.q(), q_true);
    let mut e = TiltPosEstimator::new(TiltPosParams::default(), p_true + V3::new(0.01, 0.0, -0.01), V3::ZERO);
    let mut rng = Rng::new(lh.seed);
    let f = q_true.rotate_inv(V3::new(0.0, 0.0, GRAVITY));
    for k in 0..5000usize {
        for j in 0..2 {
            if k % lh.period == lh.offset[j] {
                let sw = lh_sweep(&lh, j, p_true, q_true, &[false; MAX_SENSORS], &mut rng);
                e.update_sweep(&lh.stations[j], &lh.rx, &sw, m.q());
                let th = e.take_tilt();
                if reset {
                    m.rotate_world(th);
                }
            }
        }
        let q_k = m.q();
        m.update_with(V3::ZERO, f, 0.001, false);
        e.predict(f, q_k, 0.001);
    }
    (start, up_err(m.q(), q_true), (e.p() - p_true).norm())
}

#[test]
fn the_tilt_correction_recovers_a_tilt_error_in_the_world_frame() {
    let (start, end, pe) = still_recovery(true);
    assert!((start - 0.02).abs() < 1e-4, "start tilt error {start}");
    assert!(end < 0.002, "tilt error after 5 s: {end} rad");
    assert!(pe < 0.005, "position error after 5 s: {pe} m");
    // The probe can fail: without the reset the attitude estimate keeps its 20 mrad.
    let (_, kept, _) = still_recovery(false);
    assert!(kept > 0.019, "without the reset: {kept} rad");
}

#[test]
fn rotate_world_turns_in_the_world_frame_and_zero_changes_nothing() {
    let q0 = yaw(1.0).hamilton(tilt_error(V3::new(0.0, 1.0, 0.0), 0.3));
    let mut m = Mahony::new(MahonyGains::default(), q0);
    m.rotate_world(V3::ZERO);
    assert_eq!(format!("{:?}", m.q()), format!("{:?}", q0.normalized()));
    let r = V3::new(0.01, -0.02, 0.0);
    m.rotate_world(r);
    let want = tilt_error(r, r.norm()).hamilton(q0).normalized();
    let d = m.q().conj().hamilton(want);
    assert!(d.vec().norm() < 1e-6, "rotate_world is not exp(r) q: {d:?}");
}

#[test]
fn hand_truth_lands_on_the_release_state_and_the_hold_is_still() {
    let wind = HandParams {
        duration: 0.3,
        swing: 0.5,
        wobble: 4.0,
        swing_dir: V3::new(0.6, 0.0, 0.8),
        wobble_axis: V3::new(0.0, 1.0, 0.0),
    };
    let (q0, w0, v0) = (yaw(0.7).hamilton(tilt_error(V3::new(1.0, 0.0, 0.0), 2.0)), V3::new(3.0, -5.0, 2.0), V3::new(-1.0, 2.0, 1.5));
    let p_rel = V3::new(0.0, 0.0, 2.0);
    let path = out_path(&wind, q0, w0, v0);
    assert_eq!(path.samples.len(), 4300);
    assert_eq!((path.table_end, path.wind_start), (3000, 4000));
    let tr = hand_truth(&path, p_rel, v0);
    assert_eq!(tr.len(), path.samples.len() + 1);
    let (p, v) = hand_truth_forward(&path, tr[0].0, tr[0].1);
    assert!((p - p_rel).norm() < 1e-4 && (v - v0).norm() < 1e-4, "lands at {p:?} {v:?}");
    // C5 as amended: the half-sine wind-up sums to v0 (1 - 9.14e-6), so the hold drifts at up to 2.74e-5 m/s.
    let speed = tr[..=path.wind_start].iter().map(|x| x.1.norm()).fold(0.0, f32::max);
    assert!(speed < 1e-4, "the hold moves at {speed} m/s");
    assert!(speed > 0.0, "a hold at exactly zero speed would mean the wind-up was not integrated");
    // The wind-up does move it, so the check above can fail.
    assert!((tr[path.wind_start].0 - p_rel).norm() > 0.1);
}

fn same(a: &Report, b: &Report) -> bool {
    a.killed == b.killed
        && a.trace.len() == b.trace.len()
        && a.trace.iter().zip(&b.trace).all(|(x, y)| {
            let v = |p: V3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
            x.t.to_bits() == y.t.to_bits() && v(x.p) == v(y.p) && v(x.p_des) == v(y.p_des) && x.tilt.to_bits() == y.tilt.to_bits() && x.sat == y.sat
        })
}

#[test]
fn e2_mode_is_simulate_pos_bit_for_bit() {
    let qp = QuadParams::micro45();
    let policy = ThrowAccelPolicy::default();
    for (setpoint, i, fb) in [(e2_hover as fn(f32) -> V3, 100, true), (e2_circle, 101, true), (e2_circle, 102, false)] {
        let (mut sc, imu, start, lh) = e2_case(setpoint, i);
        sc.duration = 4.0;
        let outage = Some((1.5, 2.5));
        let pr = PosRun { outage, ..PosRun::nominal(&lh, E2_P0_ERR, fb) };
        let (r0, s0, p0) = simulate_pos(&qp, &sc, e2_start(), imu, policy, start, lh, &pr);
        let est = OutState::e2(pr.params, E2_P0_ERR);
        let (r1, s1, p1, _) = simulate_out(&qp, &sc, e2_start(), imu, policy, start, lh, &OutRun::scenario(&lh, est, fb, outage));
        assert!(same(&r0, &r1), "seed {i}: trace");
        assert_eq!(format!("{s0:?}"), format!("{s1:?}"), "seed {i}: EstStats");
        assert_eq!(format!("{p0:?}"), format!("{p1:?}"), "seed {i}: PosTrace");
    }
}

#[test]
fn an_e2_mode_throw_in_open_loop_is_simulate_split_bit_for_bit() {
    let qp = QuadParams::micro45();
    let policy = ThrowAccelPolicy::default();
    let imu = ImuParams { gyro_bias: V3::ZERO, accel_noise: 0.05, accel_seed: 113 };
    let lh = LhSim { seed: 183, rule: FitRule::Gated, ..LhSim::placeholder() };
    let start = Mahony::new(MahonyGains::default(), yaw(0.4).hamilton(tilt_error(V3::new(1.0, 0.0, 0.0), 1.0)));
    let s0 = || State { p: V3::new(0.0, 0.0, 2.0), v: V3::new(0.5, -1.0, 1.0), q: start.q(), w: V3::new(2.0, 4.0, -3.0), thrust: [0.0; 4] };
    fn target(_t: f32) -> V3 {
        V3::new(0.0, 0.0, 1.5)
    }
    fn none(_t: f32) -> V3 {
        V3::ZERO
    }
    let sc = Scenario { duration: 3.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 111 };
    for delay in [0.05f32, 0.15] {
        let att = Attitude::EstimatedFromStateLh { imu, policy, start, lh, dropout: 0.3 };
        let (r0, s_0) = simulate_split(&qp, &qp, V3::ZERO, &sc, s0(), delay, true, att, PositionGains::default());
        let est = OutState::e2(PosEstParams::default(), s0().p + V3::new(0.05, 0.0, 0.0));
        let run = OutRun { fit_start_truth: true, throw_mode: true, arm_delay: delay, dropout: 0.3, ..OutRun::scenario(&lh, est, false, None) };
        let (r1, s_1, _, _) = simulate_out(&qp, &sc, s0(), imu, policy, start, lh, &run);
        assert!(same(&r0, &r1), "delay {delay}: trace");
        assert_eq!(format!("{s_0:?}"), format!("{s_1:?}"), "delay {delay}: EstStats");
        // Closed loop flies the estimate: the probe can tell the two apart.
        let (r2, _, _, _) = simulate_out(&qp, &sc, s0(), imu, policy, start, lh, &OutRun { feedback: true, ..run });
        assert!(!same(&r0, &r2), "delay {delay}: closed loop equals open loop");
    }
}

/// Max |p_hat - p| over [3, 5) s of a closed-loop circle with both stations off over [3, 4) s (seed 103, 5 s).
fn circle_outage(est: OutState) -> f32 {
    let qp = QuadParams::micro45();
    let (mut sc, imu, start, lh) = e2_case(e2_circle, 103);
    sc.duration = 5.0;
    let (_, _, pt, _) = simulate_out(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &OutRun::scenario(&lh, est, true, Some((3.0, 4.0))));
    pt.max_err(3.0, 5.0)
}

#[test]
fn in_a_closed_loop_circle_outage_tilt_mode_holds_where_e2_mode_runs_off() {
    let e2 = circle_outage(OutState::e2(PosEstParams::default(), E2_P0_ERR));
    let tilt = circle_outage(OutState::tilt(TiltPosParams::default(), E2_P0_ERR));
    assert!(e2 > 0.3, "E2 mode: {e2} m");
    assert!(tilt < 0.3, "tilt mode: {tilt} m");
}

#[test]
fn pre_out_covers_every_photodiode_from_all_from() {
    let wind = HandParams { duration: 0.3, swing: 0.5, wobble: 4.0, swing_dir: V3::new(1.0, 0.0, 0.0), wobble_axis: V3::new(0.0, 0.0, 1.0) };
    let (q0, w0, v0) = (yaw(0.2), V3::new(1.0, 2.0, 0.0), V3::new(0.0, 0.5, 0.5));
    let path = out_path(&wind, q0, w0, v0);
    let tr = hand_truth(&path, V3::new(0.0, 0.0, 1.6), v0);
    let imu = ImuParams { gyro_bias: V3::ZERO, accel_noise: 0.05, accel_seed: 137 };
    let lh = LhSim { seed: 179, rule: FitRule::Gated, ..LhSim::placeholder() };
    let run = |all_from: usize| {
        let m = Mahony::new(MahonyGains::default(), path.samples[0].q);
        let est = OutState::tilt(TiltPosParams::default(), tr[0].0 + E2_P0_ERR);
        pre_out(&path, &tr, &imu, 0.05, 131, ThrowAccelPolicy::default(), m, &lh, [false; MAX_SENSORS], all_from, path.table_end, est)
    };
    let (all, none) = (run(0), run(path.samples.len()));
    assert_eq!((all.hold_used, all.fixes), (0, 0));
    assert!(none.hold_used > 1000 && none.fixes > 100, "uncovered: {} updates, {} fixes", none.hold_used, none.fixes);
    assert!((none.est.p() - tr[path.samples.len()].0).norm() < 0.05, "uncovered estimate at release");
}
