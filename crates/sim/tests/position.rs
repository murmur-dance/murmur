//! E2-sim's loop (`simulate_pos`, session 16; new file). Seeds 100 and up and short runs: none of these is a registered
//! row (the registration's rows are seeds 0-19, 20 s, window [10, 20) s).
use murmur_core::control::GRAVITY;
use murmur_core::estimator::ThrowAccelPolicy;
use murmur_core::math::{Quat, V3};
use murmur_core::control::PositionGains;
use murmur_sim::*;

fn short(setpoint: fn(f32) -> V3, i: u64, dur: f32) -> (Scenario, ImuParams, murmur_core::estimator::Mahony, LhSim) {
    let (mut sc, imu, start, lh) = e2_case(setpoint, i);
    sc.duration = dur;
    (sc, imu, start, lh)
}

fn hovering() -> State {
    let m = QuadParams::micro45().af.mass;
    State { p: V3::new(0.0, 0.0, 1.0), v: V3::ZERO, q: Quat::IDENTITY, w: V3::ZERO, thrust: [m * GRAVITY / 4.0; 4] }
}

fn same_trace(a: &Report, b: &Report) -> bool {
    a.killed == b.killed
        && a.trace.len() == b.trace.len()
        && a.trace.iter().zip(&b.trace).all(|(x, y)| {
            let v = |p: V3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
            x.t.to_bits() == y.t.to_bits() && v(x.p) == v(y.p) && v(x.p_des) == v(y.p_des) && x.tilt.to_bits() == y.tilt.to_bits() && x.sat == y.sat
        })
}

#[test]
fn c1_open_loop_with_the_fit_at_the_truth_is_simulate_split_bit_for_bit() {
    let qp = QuadParams::micro45();
    for (setpoint, i) in [(e2_hover as fn(f32) -> V3, 100), (e2_circle, 101)] {
        let (sc, imu, start, lh) = short(setpoint, i, 4.0);
        let policy = ThrowAccelPolicy::default();
        let att = Attitude::EstimatedFromStateLh { imu, policy, start, lh, dropout: 0.0 };
        let (r0, s0) = simulate_split(&qp, &qp, V3::ZERO, &sc, e2_start(), 0.0, false, att, PositionGains::default());
        let pr = PosRun { fit_start_truth: true, ..PosRun::nominal(&lh, E2_P0_ERR, false) };
        let (r1, s1, pt) = simulate_pos(&qp, &sc, e2_start(), imu, policy, start, lh, &pr);
        assert!(same_trace(&r0, &r1), "seed {i}: trace differs from simulate_split");
        assert_eq!(format!("{s0:?}"), format!("{s1:?}"), "seed {i}: EstStats differ");
        assert!(s1.lh_fixes > 0 && pt.used > 0, "seed {i}: Lighthouse did nothing");
        // The other direction: the yaw fit started at the estimate is a different firmware, and the trace shows it.
        let (r2, _, _) = simulate_pos(&qp, &sc, e2_start(), imu, policy, start, lh, &PosRun::nominal(&lh, E2_P0_ERR, false));
        assert!(!same_trace(&r0, &r2), "seed {i}: the fit's start changed nothing");
    }
}

#[test]
fn closed_loop_flies_the_estimate_and_open_loop_flies_the_truth() {
    // Station 0's firmware pose 5 cm off biases the estimate. Closed loop, the controller holds p_hat on the setpoint, so
    // the truth sits off it by minus the bias; open loop, the truth is on the setpoint and the bias is still there.
    // (With Lighthouse off, closed loop runs away instead: the tilt estimate under acceleration hides the acceleration
    // the controller keeps commanding. Found writing this test, session 16.)
    let qp = QuadParams::micro45();
    let (sc, imu, start, lh) = short(e2_hover, 102, 12.0);
    let mean = |f: &dyn Fn(&PosSample) -> V3, pt: &PosTrace| {
        let w: Vec<V3> = pt.samples.iter().filter(|s| s.t >= 8.0).map(f).collect();
        w.iter().fold(V3::ZERO, |a, b| a + *b) * (1.0 / w.len() as f32)
    };
    let run = |feedback: bool| {
        let mut pr = PosRun::nominal(&lh, E2_P0_ERR, feedback);
        pr.fw_stations[0].origin = pr.fw_stations[0].origin + V3::new(0.05, 0.0, 0.0);
        let (_, _, pt) = simulate_pos(&qp, &sc, hovering(), imu, ThrowAccelPolicy::default(), start, lh, &pr);
        (mean(&|s| s.p - V3::new(0.0, 0.0, 1.0), &pt), mean(&|s| s.p_hat - s.p, &pt))
    };
    let ((off_open, bias_open), (off_closed, bias_closed)) = (run(false), run(true));
    assert!(bias_open.norm() > 0.005 && bias_closed.norm() > 0.005, "bias open {bias_open:?} closed {bias_closed:?}");
    assert!(off_open.norm() < 0.002, "open loop: truth off the setpoint by {off_open:?}");
    assert!((off_closed + bias_closed).norm() < 0.003, "closed loop: truth off by {off_closed:?}, bias {bias_closed:?}");
}

#[test]
fn the_estimate_and_the_truth_are_compared_at_the_same_instant() {
    // Noise-free sweeps and IMU on the circle: the aligned error is far below the error against the truth one trace
    // sample (10 ms, about 1 cm at 1 m/s) earlier. This resolves 10 ms, not one 1 ms step.
    let qp = QuadParams::micro45();
    let (mut sc, mut imu, start, mut lh) = short(e2_circle, 103, 8.0);
    sc.gyro_noise = 0.0;
    imu.accel_noise = 0.0;
    lh.sigma = 0.0;
    let (_, _, pt) = simulate_pos(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &PosRun::nominal(&lh, E2_P0_ERR, false));
    let w: Vec<&PosSample> = pt.samples.iter().filter(|s| s.t >= 5.0).collect();
    let rms = |f: &dyn Fn(usize) -> f32| ((1..w.len()).map(|k| f(k).powi(2)).sum::<f32>() / (w.len() - 1) as f32).sqrt();
    let aligned = rms(&|k| (w[k].p_hat - w[k].p).norm());
    let shifted = rms(&|k| (w[k].p_hat - w[k - 1].p).norm());
    assert!(pt.mean_speed(5.0, 8.0) > 0.8, "speed {}", pt.mean_speed(5.0, 8.0));
    assert!(aligned < 0.4 * shifted, "aligned {aligned} shifted {shifted}");
}

#[test]
fn the_firmware_uses_its_own_station_poses() {
    let qp = QuadParams::micro45();
    let (sc, imu, start, lh) = short(e2_hover, 104, 6.0);
    let run = |pr: PosRun| simulate_pos(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &pr).2.rms_err(3.0, 6.0);
    let nominal = PosRun::nominal(&lh, E2_P0_ERR, false);
    let mut wrong = nominal;
    wrong.fw_stations[0].origin = wrong.fw_stations[0].origin + V3::new(0.05, 0.0, 0.0);
    let (a, b) = (run(nominal), run(wrong));
    assert!(b > 0.005 && b > 3.0 * a, "nominal {a}, station 0 moved 5 cm {b}");
}

#[test]
fn an_outage_and_a_station_off_remove_exactly_their_sweeps() {
    let qp = QuadParams::micro45();
    let (sc, imu, start, lh) = short(e2_hover, 105, 3.0);
    let run = |lh: LhSim, pr: PosRun| simulate_pos(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &pr).2;
    let nominal = PosRun::nominal(&lh, E2_P0_ERR, false);
    let all = run(lh, nominal);
    assert_eq!(all.sweeps, 300, "50 Hz x 2 stations x 3 s");
    let out = run(lh, PosRun { outage: Some((1.0, 2.0)), ..nominal });
    assert_eq!(out.sweeps, 200);
    let mut one = lh;
    one.on[1] = false;
    assert_eq!(run(one, nominal).sweeps, 150);
    // No update in the outage: the estimate dead-reckons, so its error at the outage's end is larger than without it.
    assert!(out.err_at(2.0) > all.err_at(2.0), "outage {} nominal {}", out.err_at(2.0), all.err_at(2.0));
    // And every sweep of this hover saw all 4 photodiodes.
    assert_eq!((all.sweeps_seen3, all.used, all.skipped), (300, 2400, 0));
}

#[test]
fn the_trace_measures_fail_closed() {
    let t = PosTrace::default();
    assert!(t.rms_err(0.0, 1.0).is_nan() && t.max_err(0.0, 1.0).is_nan() && t.err_at(0.0).is_nan() && t.mean_speed(0.0, 1.0).is_nan());
    let s = |t: f32, e: f32| PosSample { t, p: V3::ZERO, v: V3::new(1.0, 0.0, 0.0), p_hat: V3::new(e, 0.0, 0.0), v_hat: V3::ZERO };
    let mut t = PosTrace { samples: vec![s(0.0, 0.02), s(0.01, f32::NAN), s(0.02, 0.0)], ..PosTrace::default() };
    assert!(t.rms_err(0.0, 1.0).is_nan() && t.max_err(0.0, 1.0).is_nan());
    t.samples[1] = s(0.01, 0.005);
    assert!((t.max_err(0.0, 1.0) - 0.02).abs() < 1e-7);
    assert!((t.rms_err(0.0, 1.0) - ((0.02f32.powi(2) + 0.005f32.powi(2)) / 3.0).sqrt()).abs() < 1e-7);
    assert_eq!(t.settled_after(0.0, 0.01), 0.01);
    assert_eq!(t.settled_after(0.0, 0.001), 0.02);
    assert!((t.mean_speed(0.0, 1.0) - 1.0).abs() < 1e-7);
}
