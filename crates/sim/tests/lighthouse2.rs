//! E9-sim-lh2 (session 13, new file, #30): the gated yaw fit against session 11's. Fit-level properties, each probed in both
//! directions; no PLACEHOLDER hand result (that is `bin/throw_lh2`).
use murmur_core::detect::{DetectParams, TorqueParams, D3_K_TOL};
use murmur_core::estimator::{HeldTrigger, MahonyGains, ThrowAccelPolicy};
use murmur_core::lighthouse::*;
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn p_hand() -> V3 {
    V3::new(0.0, 0.0, 1.2)
}
fn yaw(a: f32) -> Quat {
    Quat { w: (0.5 * a).cos(), x: 0.0, y: 0.0, z: (0.5 * a).sin() }
}
/// The placeholder model with the true and the assumed noise scaled by `k`.
fn noisy(k: f32) -> LhSim {
    let l = LhSim::placeholder();
    LhSim { sigma: l.sigma * k, fix: FixParams { sigma: l.fix.sigma * k, ..l.fix }, ..l }
}
fn random_q(rng: &mut Rng) -> Quat {
    Quat { w: rng.gauss(), x: rng.gauss(), y: rng.gauss(), z: rng.gauss() }.normalized()
}
fn seen(sw: &Sweep) -> usize {
    sw.seen.iter().filter(|&&s| s).count()
}

#[test]
fn a_failed_fit_that_session_11_accepted_is_rejected_and_every_other_accepted_fit_is_kept() {
    // Sigma x 20, level receiver, the sd gate opened in both fits so that only the failed-fit gates differ. Session 11's fit
    // accepts some fits with sd 0 (a failed inverse) or a position far from the start (#30); the gated fit must reject each
    // of those by the inverse or position gate, and keep every other fit session 11 accepted, with the same turn.
    let lh = noisy(20.0);
    let fp = FixParams { max_sd: 1e30, ..lh.fix };
    let mut rng = Rng::new(99);
    let (mut failed, mut kept) = (0, 0);
    for t in 0..4000 {
        let q = yaw(t as f32 * 0.0157);
        let j = t % 2;
        let sw = lh_sweep(&lh, j, p_hand(), q, &[false; MAX_SENSORS], &mut rng);
        let Some(old) = yaw_fix(&lh.stations[j], &lh.rx, &sw, q, p_hand(), &fp) else { continue };
        let new = yaw_fix_gated(&lh.stations[j], &lh.rx, &sw, q, p_hand(), &fp);
        if old.sd == 0.0 || (old.p - p_hand()).norm() > MAX_JUMP {
            failed += 1;
            assert!(matches!(new, Err(Reject::Inverse) | Err(Reject::Position)), "sweep {t}: failed fit {old:?} gave {new:?}");
        } else {
            kept += 1;
            let f = new.unwrap_or_else(|r| panic!("sweep {t}: good fit {old:?} rejected by {r:?}"));
            assert_eq!(f.delta.to_bits(), old.delta.to_bits(), "sweep {t}");
        }
    }
    assert!(failed >= 3 && kept >= 3, "the probe needs both kinds: {failed} failed, {kept} kept");
}

#[test]
fn the_sd_gate_is_decided_by_the_geometry_not_by_the_noise() {
    // Sigma x 4, hand position, one photodiode covered, many noise draws per pose. The gated fit's sd and its prior-sd
    // decision must be the same for every draw of a pose; session 11's sd (at the fitted point) must vary with the draw.
    let lh = noisy(4.0);
    let mut rng = Rng::new(5);
    let (mut poses, mut passed, mut refused, mut old_varies) = (0, 0, 0, 0);
    while poses < 40 {
        let q = random_q(&mut rng);
        let j = ((rng.uniform() * 2.0) as usize).min(1);
        let mut cov = [false; MAX_SENSORS];
        cov[((rng.uniform() * 4.0) as usize).min(3)] = true;
        let clean = lh_sweep(&LhSim { sigma: 0.0, ..lh }, j, p_hand(), q, &cov, &mut Rng::new(1));
        if seen(&clean) < 3 {
            continue;
        }
        poses += 1;
        let (mut prior_sd, mut by_prior, mut old_sd) = (Vec::new(), Vec::new(), Vec::new());
        for _ in 0..50 {
            let sw = lh_sweep(&lh, j, p_hand(), q, &cov, &mut rng);
            let r = yaw_fix_gated(&lh.stations[j], &lh.rx, &sw, q, p_hand(), &lh.fix);
            by_prior.push(matches!(r, Err(Reject::PriorSd)));
            if let Ok(f) = r {
                prior_sd.push(f.sd.to_bits());
            }
            if let Some(f) = yaw_fix(&lh.stations[j], &lh.rx, &sw, q, p_hand(), &FixParams { max_sd: 1e30, ..lh.fix }) {
                old_sd.push(f.sd.to_bits());
            }
        }
        assert!(by_prior.iter().all(|&b| b == by_prior[0]), "pose {poses}: the prior gate changed with the draw");
        assert!(prior_sd.windows(2).all(|w| w[0] == w[1]), "pose {poses}: the gated sd changed with the draw");
        if by_prior[0] { refused += 1 } else { passed += 1 }
        old_varies += old_sd.windows(2).any(|w| w[0] != w[1]) as usize;
    }
    assert!(passed >= 5 && refused >= 5, "the probe needs poses on both sides of the gate: {passed} pass, {refused} refused");
    assert!(old_varies >= 30, "session 11's sd should vary with the draw: {old_varies} of 40 poses");
}

#[test]
fn the_position_gate_rejects_a_fit_that_moved_more_than_max_jump_and_keeps_one_that_moved_less() {
    // Noise-free sweep; the fit starts off the true position along the line of sight and converges onto it.
    let lh = LhSim::placeholder();
    let clean = LhSim { sigma: 0.0, ..lh };
    let q = yaw(0.4);
    let st = &lh.stations[0];
    let sw = lh_sweep(&clean, 0, p_hand(), q, &[false; MAX_SENSORS], &mut Rng::new(1));
    assert_eq!(seen(&sw), 4);
    let los = (p_hand() - st.origin).normalized();
    let near = yaw_fix_gated(st, &lh.rx, &sw, q, p_hand() - los * 0.5, &lh.fix).expect("0.5 m start offset");
    assert!((near.p - p_hand()).norm() < 1e-3 && near.delta.abs() < 1e-4, "{near:?}");
    let far = yaw_fix_gated(st, &lh.rx, &sw, q, p_hand() - los * 1.5, &lh.fix);
    assert_eq!(far.map(|f| f.p), Err(Reject::Position));
    // Session 11's fit accepts the same converged fit from the far start.
    assert!(yaw_fix(st, &lh.rx, &sw, q, p_hand() - los * 1.5, &lh.fix).is_some());
}

#[test]
fn on_clean_data_the_gated_fit_is_session_11s_fit() {
    // Noise-free sweeps at random poses, with the estimate turned by `e` from the truth: the fit itself is unchanged, so
    // where both accept, the turn, chi-square and position are bit-equal, and the gated sd equals the fitted-point sd to
    // the fit's tolerance when e = 0 (then the prior point is the solution).
    let lh = LhSim::placeholder();
    let clean = LhSim { sigma: 0.0, ..lh };
    let mut rng = Rng::new(23);
    let (mut both, mut n) = (0, 0);
    while n < 300 {
        let q = random_q(&mut rng);
        let j = ((rng.uniform() * 2.0) as usize).min(1);
        let sw = lh_sweep(&clean, j, p_hand(), q, &[false; MAX_SENSORS], &mut Rng::new(1));
        if seen(&sw) < 3 {
            continue;
        }
        n += 1;
        let e = if n % 2 == 0 { 0.0 } else { 0.3 * (2.0 * rng.uniform() - 1.0) };
        let q_est = yaw(e).conj().hamilton(q);
        let old = yaw_fix(&lh.stations[j], &lh.rx, &sw, q_est, p_hand(), &lh.fix);
        let new = yaw_fix_gated(&lh.stations[j], &lh.rx, &sw, q_est, p_hand(), &lh.fix);
        if let (Some(a), Ok(b)) = (old, new) {
            both += 1;
            assert!(a.delta == b.delta && a.chi2 == b.chi2 && a.p.x == b.p.x && a.p.y == b.p.y && a.p.z == b.p.z, "{a:?} {b:?}");
            assert!((wrap(a.delta - e)).abs() < 1e-4, "{a:?} e {e}");
            if e == 0.0 {
                assert!((a.sd - b.sd).abs() <= 1e-3 * a.sd, "e 0: sd at the fit {} vs prior {}", a.sd, b.sd);
            }
        }
    }
    assert!(both >= 250, "only {both} of 300 accepted by both");
}

#[test]
fn before_release_every_sweep_is_a_fix_or_a_counted_reject_and_session_11s_rule_counts_none() {
    let p = PreReleaseParams {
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
    };
    let w = HandParams { duration: 0.5, swing: 1.0, wobble: 4.0, swing_dir: V3::new(0.3, -0.8, 0.5).normalized(), wobble_axis: V3::new(0.0, 0.6, 0.8) };
    let q0 = Quat { w: 0.3, x: -0.7, y: 0.5, z: 0.4 }.normalized();
    let path = level_table_path(&p, &w, 0.0, 1.0, q0, V3::new(3.0, -5.0, 2.5), V3::new(1.8, 0.9, 1.2));
    let imu = ImuParams { gyro_bias: V3::new(0.12, -0.14, 0.06).normalized() * 0.2, accel_noise: 0.05, accel_seed: 37 };
    let run = |lh: LhSim| {
        let pre = LhPre { lh, p_hand: p_hand(), covered: [true, false, false, false], boot_heading: 0.0 };
        let mut d1 = [DetectTrace::new(DetectParams::default())];
        let mut d3 = [Detect3Trace::new(DetectParams::default(), TorqueParams::default(), D3_K_TOL)];
        let (g, trig) = (MahonyGains::default(), HeldTrigger::new(ThrowAccelPolicy::default()));
        prerelease_lh(&path, &imu, 0.05, 31, g, trig, PreReleaseRun::default(), &mut d1, &mut d3, &pre).1
    };
    let s11 = run(LhSim::placeholder());
    assert_eq!(s11.rejects, [0; 6]);
    for (k, want_fixes) in [(1.0f32, true), (4.0, true), (20.0, false)] {
        let s = run(LhSim { rule: FitRule::Gated, ..noisy(k) });
        let total = s.fixes_table + s.fixes_held + s.rejects.iter().sum::<u32>();
        assert_eq!(total, s.sweeps, "x{k}: fixes + rejects {total} vs sweeps {}", s.sweeps);
        assert_eq!(s.fixes_table + s.fixes_held > 0, want_fixes, "x{k}: {s:?}");
        assert!(s.rejects[Reject::TooFew.index()] > 0, "x{k}: some sweeps see fewer than 3 (the turn, the hand)");
        if k == 20.0 {
            assert_eq!(s.rejects[Reject::PriorSd.index()] + s.rejects[Reject::TooFew.index()], s.sweeps, "x20: {s:?}");
        }
    }
}

#[test]
fn a_failed_inverse_near_the_start_is_caught_by_the_inverse_gate_itself() {
    // Random attitudes, the sd and chi-square gates opened in both fits: sigma x 20 with the 30 x 15 mm receiver, and
    // nominal noise with a 1 x 0.5 mm one. Session 11's fit returns sd 0 for a failed inverse (inverse <= 0 or NaN). The
    // gated fit must never accept one: it rejects it at the prior (when the geometry already fails there) or by the inverse
    // gate. An inverse reject must be one of session 11's sd-0 fits, or a +inf inverse, which session 11 refuses by its sd.
    // At sigma x 20 every failed inverse lies more than MAX_JUMP from the start (the position gate would catch it too); the
    // 1 mm receiver gives some within it, where only the inverse gate can reject.
    let (mut inverse, mut near) = (0, 0);
    for lh in [noisy(20.0), LhSim { rx: Receiver::rectangle(0.001, 0.0005), ..LhSim::placeholder() }] {
        let fp = FixParams { max_sd: 1e30, max_chi2: 1e30, ..lh.fix };
        let mut rng = Rng::new(3);
        for t in 0..20000 {
            let q = random_q(&mut rng);
            let j = t % 2;
            let sw = lh_sweep(&lh, j, p_hand(), q, &[false; MAX_SENSORS], &mut rng);
            let old = yaw_fix(&lh.stations[j], &lh.rx, &sw, q, p_hand(), &fp);
            let new = yaw_fix_gated(&lh.stations[j], &lh.rx, &sw, q, p_hand(), &fp);
            let old_failed = old.is_some_and(|f| f.sd == 0.0);
            let is_inverse = matches!(new, Err(Reject::Inverse));
            assert!(!old_failed || matches!(new, Err(Reject::PriorSd) | Err(Reject::Inverse)), "sweep {t}: {old:?} gave {new:?}");
            assert!(!is_inverse || old_failed || old.is_none(), "sweep {t}: gated {new:?}, session 11 {old:?}");
            if old_failed && is_inverse {
                inverse += 1;
                near += old.is_some_and(|f| (f.p - p_hand()).norm() <= MAX_JUMP) as usize;
            }
        }
    }
    assert!(inverse >= 10 && near >= 1, "the probe needs failed inverses, one near the start: {inverse}, {near} near");
}
