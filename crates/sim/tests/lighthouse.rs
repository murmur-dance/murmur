//! E9-sim-lh plumbing (session 11, new file, #29): the level-table path, the Lighthouse sweep model, and the Lighthouse
//! in the pre-release and in flight. Closed-form or single runs; no PLACEHOLDER hand result (that is `bin/throw_lh`).
use murmur_core::detect::{DetectParams, TorqueParams, D3_K_TOL};
use murmur_core::estimator::{HeldTrigger, MahonyGains, ThrowAccelPolicy};
use murmur_core::lighthouse::MAX_SENSORS;
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn release() -> (Quat, V3, V3) {
    (Quat { w: 0.3, x: -0.7, y: 0.5, z: 0.4 }.normalized(), V3::new(3.0, -5.0, 2.5), V3::new(1.8, 0.9, 1.2))
}
fn params() -> PreReleaseParams {
    PreReleaseParams {
        table: 10.0,
        pickup: 0.3,
        pickup_rate: 1.5,
        pickup_lift: 3.0,
        hold: 2.0,
        tremor_rate: 0.5,
        tremor_accel: 0.05,
        tremor_hz: 8.0,
        sway: 0.0,
        sway_hz: 1.0,
        pickup_axis: V3::new(0.3, -0.9, 0.3).normalized(),
        tremor_axis: V3::new(-0.5, 0.2, 0.84).normalized(),
        tremor_dir: V3::new(0.6, 0.6, -0.53).normalized(),
        sway_dir: V3::new(0.8, -0.6, 0.0),
    }
}
fn wind() -> HandParams {
    HandParams { duration: 0.5, swing: 1.0, wobble: 4.0, swing_dir: V3::new(0.3, -0.8, 0.5).normalized(), wobble_axis: V3::new(0.0, 0.6, 0.8) }
}
fn same_q(a: Quat, b: Quat, tol: f32) -> bool {
    (a.w - b.w).abs().max((a.x - b.x).abs()).max((a.y - b.y).abs()).max((a.z - b.z).abs()) < tol
}
fn bit_q(a: Quat, b: Quat) -> bool {
    a.w == b.w && a.x == b.x && a.y == b.y && a.z == b.z
}
fn imu() -> ImuParams {
    ImuParams { gyro_bias: V3::new(0.12, -0.14, 0.06).normalized() * 0.2, accel_noise: 0.05, accel_seed: 37 }
}
fn lh_pre(on: [bool; 2], covered: [bool; MAX_SENSORS], boot: f32) -> LhPre {
    LhPre { lh: LhSim { on, ..LhSim::placeholder() }, p_hand: V3::new(0.0, 0.0, 1.2), covered, boot_heading: boot }
}
fn pre(path: &PreReleasePath, lh: Option<&LhPre>) -> (PreReleaseOutcome, LhStats, [DetectTrace; 1], [Detect3Trace; 1]) {
    let mut d1 = [DetectTrace::new(DetectParams::default())];
    let mut d3 = [Detect3Trace::new(DetectParams::default(), TorqueParams::default(), D3_K_TOL)];
    let (g, trig) = (MahonyGains::default(), HeldTrigger::new(ThrowAccelPolicy::default()));
    match lh {
        Some(l) => {
            let (o, s) = prerelease_lh(path, &imu(), 0.05, 31, g, trig, PreReleaseRun::default(), &mut d1, &mut d3, l);
            (o, s, d1, d3)
        }
        None => {
            let o = prerelease_detect3(path, &imu(), 0.05, 31, g, trig, PreReleaseRun::default(), &mut d1, &mut [], &mut d3);
            (o, LhStats::default(), d1, d3)
        }
    }
}

#[test]
fn the_level_table_path_is_level_turns_onto_the_old_table_attitude_and_is_the_ramp_path_from_pick_up_on() {
    let (q0, w0, v0) = release();
    for t_r in [0.0f32, 0.02] {
        let base = release_ramp_path(&params(), &wind(), t_r, q0, w0, v0);
        let lvl = level_table_path(&params(), &wind(), t_r, 1.0, q0, w0, v0);
        let n = 1000;
        assert_eq!(lvl.samples.len(), base.samples.len() + n);
        assert_eq!((lvl.table_end, lvl.wind_start, lvl.hold.start, lvl.hold.end), (base.table_end, base.wind_start + n, base.hold.start + n, base.hold.end + n));
        assert!(bit_q(lvl.q_release, base.q_release));
        // From pick-up on, sample for sample the ramp path.
        for (a, b) in lvl.samples[lvl.table_end + n..].iter().zip(&base.samples[base.table_end..]) {
            assert!(bit_q(a.q, b.q) && a.w.x == b.w.x && a.w.y == b.w.y && a.w.z == b.w.z && a.a.x == b.a.x && a.a.y == b.a.y && a.a.z == b.a.z);
        }
        // The table is level, at the old table attitude's heading, and still.
        let q_t = base.samples[base.table_end].q;
        let table = lvl.samples[0].q;
        assert!(table.tilt() < 2e-3, "table tilt {}", table.tilt());
        assert!(base.samples[0].q.tilt() > 0.3, "the old table was already level, so this test shows nothing");
        let turn_to_old = heading_turn(table, q_t);
        assert!(turn_to_old.abs() < 2e-3, "table heading off the old table's by {turn_to_old}");
        assert!(lvl.samples[..lvl.table_end].iter().all(|x| bit_q(x.q, table) && x.w.norm() == 0.0 && x.a.norm() == 0.0));
        // The turn: no acceleration, a fixed body axis, and forward integration lands on q_t.
        let turn = &lvl.samples[lvl.table_end..lvl.table_end + n];
        assert!(turn.iter().all(|x| x.a.norm() == 0.0));
        let axis = turn[n / 2].w.normalized();
        assert!(turn[1..].iter().all(|x| (x.w.normalized() - axis).norm() < 1e-5));
        let mut q = table;
        for x in turn {
            q = q.integrate(x.w, lvl.dt);
        }
        assert!(same_q(q, q_t, 2e-3), "turn lands {:?} vs {:?}", q, q_t);
        let theta = q_t.tilt();
        let peak = turn.iter().map(|x| x.w.norm()).fold(0.0f32, f32::max);
        assert!((peak - theta * std::f32::consts::PI / 2.0).abs() < 1e-3 * theta.max(1.0), "peak {peak} for tilt {theta}");
    }
}

#[test]
fn a_sweep_draws_two_noise_values_per_photodiode_seen_or_not_and_sees_only_up_facing_uncovered_photodiodes() {
    let lh = LhSim::placeholder();
    let p = V3::new(0.0, 0.0, 1.2);
    let level = Quat::IDENTITY;
    let flipped = Quat { w: 0.0, x: 1.0, y: 0.0, z: 0.0 };
    let none = [false; MAX_SENSORS];
    let mut cov = none;
    cov[2] = true;
    for j in 0..2 {
        let a = lh_sweep(&lh, j, p, level, &none, &mut Rng::new(5));
        let b = lh_sweep(&lh, j, p, level, &cov, &mut Rng::new(5));
        let c = lh_sweep(&lh, j, p, flipped, &none, &mut Rng::new(5));
        assert_eq!(a.seen, [true; MAX_SENSORS], "station {j} does not see a level receiver");
        assert_eq!(b.seen, [true, true, false, true]);
        assert_eq!(c.seen, [false; MAX_SENSORS], "station {j} sees a receiver facing the floor");
        assert!(a.angles == b.angles, "covering a photodiode moved the noise stream");
        // The stream after one sweep is the same whatever was seen: 8 gauss draws.
        let (mut r1, mut r2) = (Rng::new(5), Rng::new(5));
        lh_sweep(&lh, j, p, level, &none, &mut r1);
        lh_sweep(&lh, j, p, flipped, &none, &mut r2);
        let (x1, x2) = (r1.gauss(), r2.gauss());
        assert_eq!(x1, x2);
        let mut r3 = Rng::new(5);
        for _ in 0..8 {
            r3.gauss();
        }
        assert_eq!(x1, r3.gauss());
        // Noise is sigma: the angles minus the noise-free angles.
        let st = &lh.stations[j];
        let mut r = Rng::new(5);
        for i in 0..4 {
            let (az, el) = st.angles(p + level.rotate(lh.rx.sensors[i]));
            let (na, ne) = (r.gauss() * lh.sigma, r.gauss() * lh.sigma);
            assert!((a.angles[i].0 - az - na).abs() < 1e-6 && (a.angles[i].1 - el - ne).abs() < 1e-6);
        }
    }
}

#[test]
fn with_the_stations_off_the_lighthouse_pre_release_is_prerelease_detect3_bit_for_bit_and_with_them_on_the_detectors_are_unchanged() {
    let (q0, w0, v0) = release();
    let path = level_table_path(&params(), &wind(), 0.02, 1.0, q0, w0, v0);
    let (o0, _, d1a, d3a) = pre(&path, None);
    let off = lh_pre([false, false], [false; MAX_SENSORS], 0.0);
    let (o1, s1, d1b, d3b) = pre(&path, Some(&off));
    assert!(bit_q(o0.est.q(), o1.est.q()) && o0.est.bias().x == o1.est.bias().x && o0.tilt_err == o1.tilt_err);
    assert_eq!((s1.sweeps, s1.fixes_table, s1.fixes_held), (0, 0, 0));
    let on = lh_pre([true, true], [false, false, true, false], 0.0);
    let (o2, s2, d1c, d3c) = pre(&path, Some(&on));
    for (a, b, c) in [(d1a[0].fired_at, d1b[0].fired_at, d1c[0].fired_at), (d3a[0].fired_at, d3b[0].fired_at, d3c[0].fired_at)] {
        assert!(a == b && b == c);
    }
    assert!(d1a[0].max_run == d1c[0].max_run && d3a[0].max_run == d3c[0].max_run);
    // The path ends at contact end, so neither fires here; the 20 ms ramp starts a run in both before it ends.
    assert!(d1a[0].max_run >= 5 && d3a[0].max_run >= 5, "no run ({}, {}), so the detector check shows nothing", d1a[0].max_run, d3a[0].max_run);
    // A level table, both stations: every sweep of the 10 s table is a fix (500 per station).
    assert_eq!(s2.sweeps as usize, path.samples.len().div_ceil(20) + (path.samples.len() + 9) / 20);
    assert!(s2.fixes_table >= 990 && s2.fixes_table <= 1000, "table fixes {}", s2.fixes_table);
    assert!(s2.table_sd.len() == s2.fixes_table as usize);
    // Covering starts at table end: with 2 of 4 covered the table still fixes every sweep, the hand never does.
    let two = lh_pre([true, true], [true, false, true, false], 0.0);
    let (_, s3, _, _) = pre(&path, Some(&two));
    assert!(s3.fixes_table == s2.fixes_table && s3.fixes_held == 0, "2 covered: table {} held {}", s3.fixes_table, s3.fixes_held);
    // Tilt is untouched by the turn (to f32 rounding), heading is fixed: without Lighthouse the table's 10 s of
    // uncalibrated bias leaves a large heading error; with it, inside the spec.
    assert!((o2.tilt_err - o0.tilt_err).abs() < 1e-3, "tilt {} vs {}", o2.tilt_err, o0.tilt_err);
    let (h0, h2) = (heading_aligned_angle(&path, o0.est.q()), heading_aligned_angle(&path, o2.est.q()));
    assert!(h0 > 0.3 && h2 < 0.06, "release heading without {h0}, with {h2}");
}

fn heading_aligned_angle(path: &PreReleasePath, est: Quat) -> f32 {
    heading_turn(est, path.q_release).abs()
}

#[test]
fn a_boot_heading_error_is_found_on_the_table_from_any_angle() {
    let (q0, w0, v0) = release();
    let path = level_table_path(&params(), &wind(), 0.0, 1.0, q0, w0, v0);
    let table_end_q = path.samples[path.table_end].q;
    // With the stations off, a boot heading turns the whole run by exactly that (the estimator cannot see heading).
    let (o0, _, _, _) = pre(&path, Some(&lh_pre([false, false], [false; MAX_SENSORS], 0.0)));
    for boot in [1.0f32, -2.0] {
        let (ob, _, _, _) = pre(&path, Some(&lh_pre([false, false], [false; MAX_SENSORS], boot)));
        let t = heading_turn(o0.est.q(), ob.est.q());
        assert!((t - boot).abs() < 2e-3, "boot {boot}: stations-off run turned by {t}");
    }
    for boot in [0.0f32, 1.0, -2.0, 3.1] {
        // Cut the path at the end of the table: the estimate there against the truth.
        let mut cut = PreReleasePath { samples: path.samples[..path.table_end].to_vec(), dt: path.dt, q_release: table_end_q, table_end: path.table_end, hold: 0..0, wind_start: path.table_end };
        cut.samples.push(path.samples[path.table_end]);
        let l = lh_pre([true, true], [false; MAX_SENSORS], boot);
        let (o, s, _, _) = pre(&cut, Some(&l));
        let h = heading_turn(o.est.q(), cut.q_release).abs();
        assert!(h < 0.06, "boot {boot}: heading at table end {h}");
        assert!(s.fixes_table >= 990, "boot {boot}: {} fixes", s.fixes_table);
    }
}

#[test]
fn in_flight_the_stations_off_or_a_whole_flight_dropout_is_estimated_from_state_and_fixes_pull_a_heading_error_in() {
    let qp = QuadParams::micro45();
    let (q, w, v) = release();
    let s0 = || State { p: V3::new(0.0, 0.0, 2.0), v, q, w: w * 0.5, thrust: [0.0; 4] };
    let target = |_t: f32| V3::new(0.0, 0.0, 1.5);
    let none = |_t: f32| V3::ZERO;
    let sc = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
    let imu = ImuParams { gyro_bias: V3::new(0.001, -0.002, 0.0015), accel_noise: 0.05, accel_seed: 13 };
    let pol = ThrowAccelPolicy::default();
    let start = murmur_core::estimator::Mahony::new(MahonyGains::default(), Quat { w: 0.25f32.cos(), x: 0.0, y: 0.0, z: 0.25f32.sin() }.hamilton(q));
    let base = simulate(&qp, &sc, s0(), 0.1, true, Attitude::EstimatedFromState { imu, policy: pol, start });
    let lh = LhSim { seed: 83, ..LhSim::placeholder() };
    for (on, dropout) in [([false, false], 0.3f32), ([true, true], 9.0)] {
        let r = simulate(&qp, &sc, s0(), 0.1, true, Attitude::EstimatedFromStateLh { imu, policy: pol, start, lh: LhSim { on, ..lh }, dropout });
        assert_eq!(r.1.lh_fixes, 0);
        assert_eq!(r.0.trace.len(), base.0.trace.len());
        assert!(r.0.trace.iter().zip(&base.0.trace).all(|(a, b)| a.p.x == b.p.x && a.p.y == b.p.y && a.p.z == b.p.z));
        assert!(r.1.heading_err_end == base.1.heading_err_end);
    }
    // The start estimate is 0.5 rad off in heading. Without Lighthouse it stays off; with it, it is pulled in.
    let r = simulate(&qp, &sc, s0(), 0.1, true, Attitude::EstimatedFromStateLh { imu, policy: pol, start, lh, dropout: 0.3 });
    assert!(base.1.heading_err_end > 0.25, "without Lighthouse the heading error ended at {}", base.1.heading_err_end);
    assert!(r.1.heading_err_end < 0.03 && r.1.lh_fixes > 300, "with: {} after {} fixes", r.1.heading_err_end, r.1.lh_fixes);
}

#[test]
fn the_sweep_of_a_step_is_fused_before_that_steps_estimator_update() {
    // A level receiver turning about vertical at 2 rad/s for 5 s, noise-free IMU and sweeps: the estimate integrates the
    // same path exactly, so a fix taken before the update finds nothing to correct. Taken after the update, it would compare
    // the estimate one step ahead (2 mrad) with this step's truth and hold a 2 mrad lag.
    let q0 = Quat { w: 0.9f32.cos(), x: 0.0, y: 0.0, z: 0.9f32.sin() };
    let mut p = PreReleasePath { samples: Vec::new(), dt: 0.001, q_release: q0, table_end: 5000, hold: 5000..5000, wind_start: 5000 };
    append_forward(&mut p, q0, 5000, |_, _| (V3::new(0.0, 0.0, 2.0), V3::ZERO));
    let quiet = ImuParams { gyro_bias: V3::ZERO, accel_noise: 0.0, accel_seed: 37 };
    let (g, trig) = (MahonyGains::default(), HeldTrigger::new(ThrowAccelPolicy::default()));
    let run = |on: [bool; 2]| {
        let l = LhPre { lh: LhSim { on, sigma: 0.0, ..LhSim::placeholder() }, p_hand: V3::new(0.0, 0.0, 1.2), covered: [false; MAX_SENSORS], boot_heading: 0.0 };
        prerelease_lh(&p, &quiet, 0.0, 31, g, trig, PreReleaseRun::default(), &mut [], &mut [], &l)
    };
    let (off, _) = run([false, false]);
    let (on, st) = run([true, true]);
    assert!(st.fixes_table >= 490, "fixes {}", st.fixes_table);
    let (e_off, e_on) = (heading_turn(off.est.q(), p.q_release).abs(), heading_turn(on.est.q(), p.q_release).abs());
    assert!(e_off < 2e-4 && e_on < 4e-4, "heading error without {e_off}, with {e_on}");
}
