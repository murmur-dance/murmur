//! E9-sim-lh2 (session 13, #30): E9-sim-lh with the yaw fit's two defects fixed (`murmur_core::lighthouse::yaw_fix_gated`:
//! the sd gate at the prior point, failed-inverse and position gates). Registered in docs/EXPERIMENTS.md (commit 8e46f21)
//! before this binary existed. Built from bin/throw_lh (same draws, sequences, seeds and path).
//! Domain: (a) IMU- and Lighthouse-model sim; (b) estimated-attitude, ideal-position sim. Every hand, Lighthouse, IMU,
//! airframe and detector number is PLACEHOLDER.
//! Controls (mismatch: VOID, exit code 2, before any gated-fit row): C1-C6 as E9-sim-lh; C7 session 11's fit reproduces
//! E9-sim-lh's main row and its three missed stress rows.
//! Since session 30 (#50) C1 and C2 compute their references at the commit this runs on, with `bin/throw`'s and
//! `bin/held_trigger`'s loops (`murmur_sim::refrows::e9`, `trigger`), not hard-coded. Since session 31 (#50) C3 and C7 are computed too,
//! by `bin/throw_detect`'s, `bin/throw_detect3`'s and `bin/throw_lh`'s harnesses (`murmur_sim::refrows::detect_d1`,
//! `detect3_c3`, `lh_row`).
use murmur_core::detect::{TorqueParams, D3_K_TOL};
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_sim::*;
use murmur_sim::exp::throw_lh2::*;

fn main() {
    let qp = QuadParams::micro45();
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    let m = main_row();
    println!(
        "E9-sim-lh2 | domain: (a) IMU- and Lighthouse-model sim; (b) estimated-attitude, ideal-position sim; PLACEHOLDER hand, \
         Lighthouse, IMU, airframe and detector models | {}",
        provenance::line()
    );
    println!(
        "params: QuadParams::micro45 (PLACEHOLDER) mass {} kg, inertia {:?}, motor tau {} s | {g:?} | {pol:?} | {:?}",
        qp.af.mass, qp.af.inertia, qp.motor_tau, murmur_core::gyrocal::CalParams::default()
    );
    println!("detector (PLACEHOLDER): D3 {:?}, k_tol {D3_K_TOL}, armed in held mode; arm {ARM} s; D1 {:?} (control)", TorqueParams::default(), d1());
    println!(
        "Lighthouse (PLACEHOLDER): stations {:?} on {:?}; receiver {:?}; sigma {} rad; period {} ms offsets {:?}; sensor fov {:.4} rad; \
         station fov {:?} rad; fit {:?}; seeds pre {LH_PRE_SEED} flight {LH_FLIGHT_SEED}",
        m.pre.stations, m.pre.on, m.pre.rx, m.pre.sigma, m.pre.period, m.pre.offset, m.pre.sensor_fov, m.pre.station_fov, m.pre.fix
    );
    println!(
        "fit rule {:?} (yaw_fix_gated: sd gate at the prior point, inverse gate, position within MAX_JUMP {} m of the start, PLACEHOLDER); C7: {:?}",
        m.pre.rule, murmur_core::lighthouse::MAX_JUMP, FitRule::Session11
    );
    println!(
        "hand (PLACEHOLDER): level table 10 s, turn {T_TURN} s, pick-up 0.3 s, hold 2 s tremor; wind-up T_w {T_WS:?} x A {AS:?} g x Om {OMS:?}; \
         release ramp T_r {T_RS:?} s; position before release {:?} m; cover f {F_MAIN} (seed {COVER_SEED}); dropout after release {DROPOUT_MAIN} s; \
         boot heading 0 (stress: U(-pi, pi], seed {BOOT_SEED})",
        p_hand()
    );
    println!(
        "IMU (PLACEHOLDER): gyro noise {GYRO_NOISE} rad/s, accel noise {ACCEL_NOISE} m/s^2; flight seeds 11 / {ACCEL_SEED}; post-release gyro {POST_GYRO_SEED}; \
         pre-release {PRE_GYRO_SEED} / {PRE_ACCEL_SEED}; bias dir {BIAS_DIR_SEED}, true bias {TRUE_BIAS} rad/s calibrated; hand dirs {HAND_DIR_SEED}, motion {MOTION_SEED}"
    );
    println!("throws: n={N} per condition, IC seed 42, spin <= 8 rad/s, speed <= 3 m/s, release 2.0 m, setpoint z 1.5 m, 8 s");

    // ---- Controls. Nothing from a Lighthouse row is printed unless all pass.
    let mut void = Vec::new();
    let (mut ok, mut crash) = ([0usize; 3], [0usize; 3]);
    let mut rng = Rng::new(42);
    for _ in 0..N {
        let s0 = throw_state(&mut rng, 8.0, 3.0);
        for (i, &d) in DELAYS.iter().enumerate() {
            let (good, crashed, _) = fly(&qp, copy(&s0), d, Attitude::Truth);
            ok[i] += good as usize;
            crash[i] += crashed as usize;
        }
    }
    let (want_ok, want_crash) = refrows::row3(|d| refrows::e9(&qp, d));
    println!("control C1 truth: ok {ok:?} crash {crash:?} (E9-sim {want_ok:?} {want_crash:?})");
    if ok != want_ok || crash != want_crash {
        void.push("C1 truth".to_string());
    }
    let off = LhRow { pre: LhSim { on: [false, false], ..m.pre }, flight: LhSim { on: [false, false], ..m.flight }, ..m };
    for swing in [1.0f32, 0.25] {
        // Session 06's `bin/held_trigger` row "T1 cal 2 tremor A", computed by its loop at this commit.
        let refrows::HandRow { tilt: want_tilt, ok: want_ok, crash: want_crash } = refrows::trigger(&qp, false, 2.0, false, swing);
        let (tilt, ok, crash) = c2(&qp, swing, None);
        println!("control C2 A {swing}: tilt {tilt:?} ok {ok:?} crash {crash:?} (session 06 {want_tilt:?} {want_ok:?} {want_crash:?})");
        if tilt != want_tilt || ok != want_ok || crash != want_crash {
            void.push(format!("C2 A {swing}"));
        }
        let (tilt5, ok5, crash5) = c2(&qp, swing, Some(off));
        println!("control C5 A {swing}, Lighthouse paths, stations off: tilt {tilt5:?} ok {ok5:?} crash {crash5:?} (C2 {tilt:?} {ok:?} {crash:?})");
        if tilt5 != tilt || ok5 != ok || crash5 != crash {
            void.push(format!("C5 A {swing}"));
        }
    }
    let cs = conds();
    let c3 = par(&cs, |c| c3_cond(&qp, c));
    // C3's references: E9-sim-detect's D1 and E9-sim-detect3's D3 s=1 (c) totals, run by `bin/throw_detect`'s and
    // `bin/throw_detect3`'s harnesses at this commit (session 31, #50; until then pinned here).
    for (k, (name, want)) in [("D1", refrows::detect_d1().c), ("D3 s=1", refrows::detect3_c3())].into_iter().enumerate() {
        let got = (c3.iter().map(|x| x[k].0).sum::<usize>(), c3.iter().map(|x| x[k].0).min().unwrap(), c3.iter().map(|x| x[k].1).sum::<usize>());
        println!("control C3 {name}, heading by construction, session 08 path: sum ok / lowest / sum crash {got:?} (want {want:?})");
        if got != want {
            void.push(format!("C3 {name}"));
        }
    }
    let c4: Vec<_> = std::thread::scope(|sc| {
        let hs: Vec<_> = C4.iter().map(|&(psi, b)| sc.spawn(move || c4_row(&qp, psi, b))).collect();
        hs.into_iter().map(|h| h.join().unwrap()).collect()
    });
    for (&(psi, b), (ok, crash)) in C4.iter().zip(&c4) {
        let (want_ok, want_crash) = refrows::row3(|d| refrows::heading(&qp, g, Some(pol), b, 0.0, psi, d));
        println!("control C4 session 07 policy psi0 {psi} b {b}: ok {ok:?} crash {crash:?} (want {want_ok:?} {want_crash:?})");
        if *ok != want_ok || *crash != want_crash {
            void.push(format!("C4 psi0 {psi} b {b}"));
        }
    }
    // The main grid runs before C6 can be checked; its rows are printed only after.
    let main_out = par(&cs, |c| main_cond(&qp, c));
    let c6: usize = main_out.iter().map(|o| o.c6_mismatch).sum();
    println!("control C6 D1 and D3 with and without Lighthouse (fired_at, max_run), every throw sequence: {c6} mismatches (must be 0)");
    if c6 != 0 {
        void.push("C6".to_string());
    }
    let c7: Vec<Vec<RowOut>> = c7_rows().into_iter().map(|r| par(&cs, |c| stress_cond(&qp, c, r))).collect();
    // C7's reference: E9-sim-lh's rows, run by `bin/throw_lh`'s harness at this commit (session 31, #50; until then pinned).
    let c7_want: Vec<(String, usize, usize)> = C7_ROWS.iter().map(|l| refrows::lh_row(l)).collect();
    for ((label, (want_h, want_ok, want_crash)), outs) in C7_ROWS.iter().zip(&c7_want).zip(&c7) {
        let h = format!("{:.3}", outs.iter().map(|o| pct_f(&o.heading, 95)).fold(0.0f32, f32::max));
        let (ok, crash) = (outs.iter().map(|o| o.b1_ok).sum::<usize>(), outs.iter().map(|o| o.b1_crash).sum::<usize>());
        println!("control C7 session 11's fit, {label}: worst heading p95 {h}, (b1) sum ok {ok} crash {crash} (E9-sim-lh {want_h}, {want_ok}, {want_crash})");
        if h != *want_h || ok != *want_ok || crash != *want_crash {
            void.push(format!("C7 {label}"));
        }
    }
    if !void.is_empty() {
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }
    println!(
        "controls: C1 truth = E9-sim; C2 session 06 rows; C3 = sessions 08 and 10; C4 = session 07; C5 stations off = C2; C6 detectors unchanged; \
         C7 session 11's fit = E9-sim-lh"
    );

    // ---- (a) and (b), main grid.
    println!("main grid (cover f {F_MAIN}, dropout {DROPOUT_MAIN} s), per condition:");
    println!(
        "  (a) heading p50/p95/max rad | tilt p95 | (b1) D3 ok crash early missed | (b2) ok at 50/100/150 ms (crash) | fixes per throw table/held/flight | heading at 8 s p95"
    );
    let mut a_pass = true;
    let mut b_pass = true;
    for (c, o) in cs.iter().zip(&main_out) {
        let (h95, t95) = (pct_f(&o.lh.heading, 95), pct_f(&o.lh.tilt, 95));
        a_pass &= h95 <= SPEC_HEADING && t95 <= SPEC_TILT;
        b_pass &= o.lh.b1_ok >= LINE_OK && o.b2_ok.iter().all(|&k| k >= LINE_OK);
        println!(
            "  {} | cal {:>3} | {} | {:.3} | {:>3} {:>2} {:>2} {:>2} | {:?} ({:?}) | {:.0}/{:.0}/{:.0} | {:.3}",
            cond_label(c), o.accepted, hp(&o.lh.heading), t95, o.lh.b1_ok, o.lh.b1_crash, o.lh.early, o.lh.missed, o.b2_ok, o.b2_crash,
            o.lh.fixes_table as f32 / N as f32, o.lh.fixes_held as f32 / N as f32, o.lh.fixes_flight as f32 / N as f32,
            if o.lh.heading_end.is_empty() { f32::NAN } else { pct_f(&o.lh.heading_end, 95) }
        );
    }
    let worst_h = main_out.iter().map(|o| pct_f(&o.lh.heading, 95)).fold(0.0f32, f32::max);
    let worst_t = main_out.iter().map(|o| pct_f(&o.lh.tilt, 95)).fold(0.0f32, f32::max);
    let low_b1 = main_out.iter().map(|o| o.lh.b1_ok).min().unwrap();
    let low_b2: Vec<usize> = (0..3).map(|i| main_out.iter().map(|o| o.b2_ok[i]).min().unwrap()).collect();
    println!("(a) worst heading p95 {worst_h:.3} rad, worst tilt p95 {worst_t:.3} rad over 48 conditions");
    println!("(b) lowest (b1) {low_b1}; lowest (b2) at 50/100/150 ms {low_b2:?}; sum (b1) ok {} crash {}", main_out.iter().map(|o| o.lh.b1_ok).sum::<usize>(), main_out.iter().map(|o| o.lh.b1_crash).sum::<usize>());
    println!("registered pass line (a) heading p95 <= {SPEC_HEADING} and tilt p95 <= {SPEC_TILT} rad in all 48: {}", if a_pass { "PASS" } else { "FAIL" });
    println!("registered pass line (b) >= {LINE_OK}/300 in all 48, (b1) and each (b2) delay: {}", if b_pass { "PASS" } else { "FAIL" });

    // ---- Reported rows (no line).
    let sd_med: Vec<f32> = main_out.iter().map(|o| o.lh.table_sd_med).collect();
    let rms: Vec<f32> = main_out.iter().map(|o| o.lh.table_rms).collect();
    let ratio: Vec<f32> = sd_med.iter().zip(&rms).map(|(s, r)| r / s).collect();
    println!(
        "reported: table fixes, median predicted sd {:.4}..{:.4} rad, RMS of delta - true turn {:.4}..{:.4} rad, ratio {:.3}..{:.3} (over 48 conditions)",
        sd_med.iter().cloned().fold(f32::MAX, f32::min), sd_med.iter().cloned().fold(0.0, f32::max),
        rms.iter().cloned().fold(f32::MAX, f32::min), rms.iter().cloned().fold(0.0, f32::max),
        ratio.iter().cloned().fold(f32::MAX, f32::min), ratio.iter().cloned().fold(0.0, f32::max)
    );
    let al_b1_low = main_out.iter().map(|o| o.al_b1.0).min().unwrap();
    let al_b2_low: Vec<usize> = (0..3).map(|i| main_out.iter().map(|o| o.al_b2.0[i]).min().unwrap()).collect();
    let d_b1 = main_out.iter().map(|o| o.lh.b1_ok as i64 - o.al_b1.0 as i64).fold((i64::MAX, i64::MIN), |(l, h), x| (l.min(x), h.max(x)));
    let d_b2: Vec<(i64, i64)> = (0..3).map(|i| main_out.iter().map(|o| o.b2_ok[i] as i64 - o.al_b2.0[i] as i64).fold((i64::MAX, i64::MIN), |(l, h), x| (l.min(x), h.max(x)))).collect();
    println!(
        "reported: heading by construction (no Lighthouse), level-table path: (b1) D3 sum ok {} lowest {al_b1_low} sum crash {}; (b2) lowest {al_b2_low:?}; \
         Lighthouse minus it per condition: (b1) {d_b1:?}, (b2) {d_b2:?}",
        main_out.iter().map(|o| o.al_b1.0).sum::<usize>(), main_out.iter().map(|o| o.al_b1.1).sum::<usize>()
    );
    let d_c3 = main_out.iter().zip(&c3).map(|(o, c)| o.al_b1.0 as i64 - c[1].0 as i64).fold((i64::MAX, i64::MIN), |(l, h), x| (l.min(x), h.max(x)));
    println!("reported: heading by construction with D3, level-table path minus C3's D3 (session 08 path), per condition: {d_c3:?}");
    let offh: Vec<f32> = main_out.iter().map(|o| pct_f(&o.off_heading, 50)).collect();
    let offt: f32 = main_out.iter().map(|o| (pct_f(&o.lh.tilt, 95) - pct_f(&o.off_tilt, 95)).abs()).fold(0.0, f32::max);
    println!(
        "reported: Lighthouse off, level-table path: release heading p50 {:.3}..{:.3} rad; (b1) lowest {} highest {}; 150 ms lowest {} highest {}; \
         tilt p95 Lighthouse minus off, max |diff| {offt:.4} rad",
        offh.iter().cloned().fold(f32::MAX, f32::min), offh.iter().cloned().fold(0.0, f32::max),
        main_out.iter().map(|o| o.off_b1.0).min().unwrap(), main_out.iter().map(|o| o.off_b1.0).max().unwrap(),
        main_out.iter().map(|o| o.off_b2_150.0).min().unwrap(), main_out.iter().map(|o| o.off_b2_150.0).max().unwrap()
    );

    let dh = main_out.iter().zip(&c7[0]).map(|(o, s)| pct_f(&o.lh.heading, 95) - pct_f(&s.heading, 95)).fold((f32::MAX, f32::MIN), |(l, h), x| (l.min(x), h.max(x)));
    let db = main_out.iter().zip(&c7[0]).map(|(o, s)| o.lh.b1_ok as i64 - s.b1_ok as i64).fold((i64::MAX, i64::MIN), |(l, h), x| (l.min(x), h.max(x)));
    println!("reported: main, gated fit minus session 11's (C7), per condition: heading p95 ({:.4}, {:.4}) rad; (b1) ok {db:?}", dh.0, dh.1);

    // ---- Stress rows (no line), then the spec rows and sigma x 20's identity (lines).
    println!(
        "stress rows, over 48 conditions: (a) worst heading p95, worst tilt p95, conditions failing (a); (b1) lowest, sum ok, sum crash; fixes per throw \
         table/held/flight; table sd median range; worst heading p95 at table end / hold end; rejects per 1000 sweeps before release \
         (too few/prior sd/no fit/chi2/inverse/position)"
    );
    let row_line = |label: &str, outs: &[RowOut]| {
        let wh = outs.iter().map(|o| pct_f(&o.heading, 95)).fold(0.0f32, f32::max);
        let wt = outs.iter().map(|o| pct_f(&o.tilt, 95)).fold(0.0f32, f32::max);
        let fail = outs.iter().filter(|o| pct_f(&o.heading, 95) > SPEC_HEADING || pct_f(&o.tilt, 95) > SPEC_TILT).count();
        let n = (outs.len() * N) as f32;
        let sds: Vec<f32> = outs.iter().map(|o| o.table_sd_med).collect();
        let wte = outs.iter().map(|o| pct_f(&o.heading_table_end, 95)).fold(0.0f32, f32::max);
        let whe = outs.iter().map(|o| pct_f(&o.heading_hold_end, 95)).fold(0.0f32, f32::max);
        let sweeps = outs.iter().map(|o| o.sweeps).sum::<u64>() as f64;
        let rej: Vec<String> = (0..6).map(|i| format!("{:.1}", 1000.0 * outs.iter().map(|o| o.rejects[i]).sum::<u64>() as f64 / sweeps)).collect();
        println!(
            "  {label:>24}: (a) {wh:.3} {wt:.3} fail {fail:>2} | (b1) lowest {:>3} sum {:>5} crash {:>3} early {} missed {} | fixes {:.0}/{:.0}/{:.0} | sd {:.4}..{:.4} \
             | table/hold end {wte:.3}/{whe:.3} | rejects {}",
            outs.iter().map(|o| o.b1_ok).min().unwrap(), outs.iter().map(|o| o.b1_ok).sum::<usize>(), outs.iter().map(|o| o.b1_crash).sum::<usize>(),
            outs.iter().map(|o| o.early).sum::<usize>(), outs.iter().map(|o| o.missed).sum::<usize>(),
            outs.iter().map(|o| o.fixes_table).sum::<u64>() as f32 / n, outs.iter().map(|o| o.fixes_held).sum::<u64>() as f32 / n,
            outs.iter().map(|o| o.fixes_flight).sum::<u64>() as f32 / n,
            sds.iter().cloned().fold(f32::MAX, f32::min), sds.iter().cloned().fold(0.0, f32::max), rej.join("/")
        );
        fail
    };
    let main_rows: Vec<RowOut> = main_out.iter().map(|o| o.lh.clone()).collect();
    row_line("main", &main_rows);
    for (i, &l) in DROPOUTS.iter().enumerate() {
        println!(
            "  {:>24}: (a) = main | (b1) lowest {:>3} sum {:>5} crash {:>3} (main lowest {low_b1})",
            format!("dropout {l} s"), main_out.iter().map(|o| o.dropout_ok[i]).min().unwrap(),
            main_out.iter().map(|o| o.dropout_ok[i]).sum::<usize>(), main_out.iter().map(|o| o.dropout_crash[i]).sum::<usize>()
        );
    }
    let mut spec = Vec::new();
    let mut x20 = None;
    for row in stress_rows() {
        let outs = par(&cs, |c| stress_cond(&qp, c, row));
        let fail = row_line(row.label, &outs);
        if row.label == "sigma x4" || row.label == "rect /3 (10 x 5 mm)" {
            spec.push((row.label, fail));
        }
        if row.label == "sigma x20" {
            x20 = Some(outs);
        }
    }
    for (label, fail) in spec {
        println!("registered spec row {label}: (a)'s line (heading p95 <= {SPEC_HEADING}, tilt p95 <= {SPEC_TILT} rad) in all 48: {}", if fail == 0 { "PASS" } else { "FAIL" });
    }
    // Sigma x 20 against Lighthouse off on the same path: no fix anywhere; per throw, release heading and tilt bit-equal;
    // per condition, (b1) ok and crash equal.
    let x20 = x20.expect("sigma x20 row");
    let fixes: u64 = x20.iter().map(|o| o.fixes_table + o.fixes_held + o.fixes_flight).sum();
    let bits = |v: &[f32]| v.iter().map(|x| x.to_bits()).collect::<Vec<u32>>();
    let differ = x20
        .iter()
        .zip(&main_out)
        .filter(|(x, o)| bits(&x.heading) != bits(&o.off_heading) || bits(&x.tilt) != bits(&o.off_tilt) || (x.b1_ok, x.b1_crash) != o.off_b1)
        .count();
    println!(
        "registered line sigma x20 = Lighthouse off: fixes accepted {fixes} (must be 0); conditions differing from off (heading, tilt per throw; (b1) ok, crash) {differ} (must be 0): {}",
        if fixes == 0 && differ == 0 { "PASS" } else { "FAIL" }
    );
}
