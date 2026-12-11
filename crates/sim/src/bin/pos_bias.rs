//! E2-sim-bias (session 20, #53): gyro bias in flight. Registered in docs/EXPERIMENTS.md (commit 5a4e4f0) before this
//! binary existed. Domain: closed loop estimated-state sim (position, velocity and attitude from estimators); open-loop
//! rows and controls fly the controller on the truth. IMU-, Lighthouse- and hand-model sim, every number PLACEHOLDER.
//! Controls C1, C2, C3, C5, C6 (mismatch: VOID, exit code 2, before any row or line is printed). E2-sim-out's helpers
//! (`bin/pos_out.rs`), with bias mode and a bias level per row.
use murmur_core::biaspos::BiasPosParams;
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::tiltpos::TiltPosParams;
use murmur_sim::*;
use murmur_sim::exp::pos_bias::*;

fn main() {
    let t_start = std::time::Instant::now();
    let (_, imu0, _, lh0) = e2_case(e2_hover, 0);
    println!(
        "E2-sim-bias | domain: closed loop estimated-state sim; open-loop rows and controls fly the controller on the truth; \
         IMU-, Lighthouse- and hand-model sim; every parameter PLACEHOLDER | {}",
        provenance::line()
    );
    println!(
        "bias mode: {:?} | tilt mode: {:?} | both: Mahony accelerometer off outside the throw window",
        BiasPosParams { sigma: lh0.fix.sigma, accel_psd: QA, ..BiasPosParams::default() },
        TiltPosParams { sigma: lh0.fix.sigma, accel_psd: QA, ..TiltPosParams::default() },
    );
    println!(
        "Mahony {:?}; Lighthouse: sigma {} rad, period {} ms, offsets {:?}, fit {:?}; IMU noise gyro {NOISE} rad/s, accel {} m/s^2; start error {:?} m",
        MahonyGains::default(),
        lh0.sigma,
        lh0.period,
        lh0.offset,
        lh0.rule,
        imu0.accel_noise,
        E2_P0_ERR
    );
    println!(
        "H, C: seeds i = 0-{} (gyro 1600 + i, accel 1700 + i, Lighthouse 1800 + i), 20 s; outage both stations off over [{T_OUT}, {T_OUT} + L), L = {LS_HC:?} s; \
         gyro bias b = {BS:?} rad/s along the i-th unit vector of Rng({BIAS_DIR_SEED}); p_ref: same seed and bias, no outage",
        SEEDS - 1
    );
    println!(
        "T: n={N}, IC seed {IC_SEED}, release {:?} m, setpoint z 1.5 m, 8 s, arm delays {DELAYS:?} s; hand (PLACEHOLDER) hold 3.0 s, turn 1.0 s, \
         wind-up T_w 0.3 s A 0.5 g Om 4 rad/s (dirs seed {HAND_DIR_SEED}); cover f {F_COVER} (seed {COVER_SEED}) and all over the last L = {LS_T:?} s; \
         seeds pre-release gyro {PRE_GYRO_SEED} accel {PRE_ACCEL_SEED} Lighthouse {LH_PRE_SEED}, flight gyro {FLIGHT_GYRO_SEED} accel {FLIGHT_ACCEL_SEED} \
         Lighthouse {LH_FLIGHT_SEED}, dropout {DROPOUT} s; bias row b = {B2_B} rad/s along the throw's draw of Rng({BIAS_DIR_SEED})",
        p_release()
    );

    // ---- Every row, in parallel; nothing is printed until the controls pass.
    let hc_list: Vec<(String, Hc)> = {
        let mut v = Vec::new();
        let bm = |s, closed, l, b| Hc { s, mode: Mode::Bias, closed, l, b };
        v.push(("R1 H open".to_string(), bm(Scen::H, false, None, 0.0)));
        v.push(("R2 C open".to_string(), bm(Scen::C, false, None, 0.0)));
        v.push(("R3 H closed".to_string(), bm(Scen::H, true, None, 0.0)));
        v.push(("R4 C closed".to_string(), bm(Scen::C, true, None, 0.0)));
        for s in [Scen::H, Scen::C] {
            for l in LS_HC {
                v.push((o_name(s, l), bm(s, true, Some(l), 0.0)));
            }
            for b in BS {
                v.push((ref_name(s, b), bm(s, true, None, b)));
                for l in &LS_HC[..3] {
                    v.push((b_name(s, b, *l), bm(s, true, Some(*l), b)));
                }
            }
            for b in [0.0].iter().chain(BS.iter()) {
                v.push((tilt_name(s, *b), Hc { s, mode: Mode::Tilt, closed: true, l: Some(1.0), b: *b }));
            }
        }
        v
    };
    let t_list: Vec<(String, Tc)> = {
        let mut v: Vec<(String, Tc)> = LS_T.iter().map(|&l| (format!("T bias mode L={l}"), Tc { mode: Mode::Bias, l, b: 0.0 })).collect();
        v.push((format!("T bias mode b={B2_B} L=1"), Tc { mode: Mode::Bias, l: 1.0, b: B2_B }));
        v
    };
    let ds = draws();
    let (hc, tr, c1, c5) = std::thread::scope(|sc| {
        let hh: Vec<_> = hc_list.iter().map(|&(_, c)| sc.spawn(move || run_hc_row(c))).collect();
        let dsr = &ds;
        let th: Vec<_> = t_list.iter().map(|&(_, c)| sc.spawn(move || run_t_row(c, dsr))).collect();
        // C1: E2 mode against simulate_pos, H and C, open and closed, with and without [12, 13), every seed.
        let c1 = sc.spawn(|| {
            let qp = QuadParams::micro45();
            let mut bad = Vec::new();
            for s in [Scen::H, Scen::C] {
                for closed in [false, true] {
                    for outage in [None, Some((T_OUT, T_OUT + 1.0))] {
                        for i in 0..SEEDS {
                            let (sc, imu, start, lh) = e2_case(setpoint(s), i);
                            let pol = ThrowAccelPolicy::default();
                            let pr = PosRun { outage, ..PosRun::nominal(&lh, e2_start().p + E2_P0_ERR, closed) };
                            let (r0, s0, p0) = simulate_pos(&qp, &sc, e2_start(), imu, pol, start, lh, &pr);
                            let run = OutRun::scenario(&lh, OutState::e2(pr.params, pr.p0), closed, outage);
                            let (r1, s1, p1, _) = simulate_out(&qp, &sc, e2_start(), imu, pol, start, lh, &run);
                            let ok = same_report(&r0, &r1) && format!("{s0:?}") == format!("{s1:?}") && format!("{p0:?}") == format!("{p1:?}");
                            if !ok {
                                bad.push(format!("{s:?} closed={closed} outage={} seed {i}", outage.is_some()));
                            }
                        }
                    }
                }
            }
            bad
        });
        // C5: the hand truth, every throw.
        let c5 = sc.spawn(move || {
            let mut bad = 0usize;
            let (mut worst_land, mut worst_speed) = (0.0f32, 0.0f32);
            for d in dsr {
                let path = out_path(&d.wind, d.q, d.w, d.v);
                let truth = hand_truth(&path, p_release(), d.v);
                let (p, v) = hand_truth_forward(&path, truth[0].0, truth[0].1);
                let land = (p - p_release()).norm().max((v - d.v).norm());
                let speed = worst(truth[..=path.wind_start].iter().map(|x| x.1.norm()));
                worst_land = worst_land.max(land);
                worst_speed = worst_speed.max(speed);
                if !(land < 1e-4 && speed < 1e-4) {
                    bad += 1;
                }
            }
            (bad, worst_land, worst_speed)
        });
        let hc: Vec<Vec<OneHc>> = hh.into_iter().map(|h| h.join().unwrap()).collect();
        let tr: Vec<TRow> = th.into_iter().map(|h| h.join().unwrap()).collect();
        (hc, tr, c1.join().unwrap(), c5.join().unwrap())
    });
    let row = |name: &str| &hc[hc_list.iter().position(|(n, _)| n == name).unwrap()];
    let trow = |name: &str| &tr[t_list.iter().position(|(n, _)| n == name).unwrap()];

    // ---- Controls.
    let mut void = Vec::new();
    println!("\ncontrols");
    println!(
        "C1 E2 mode vs simulate_pos, H and C x open and closed x no outage and [12, 13) x 20 seeds: {}",
        if c1.is_empty() { "ok (bit-equal, 160 of 160)".to_string() } else { format!("MISMATCH in {} ({})", c1.len(), c1.join("; ")) }
    );
    if !c1.is_empty() {
        void.push("C1");
    }
    let mut c2_ok = true;
    for (b, want_h, want_c) in C2_WANT {
        for (s, want) in [(Scen::H, want_h), (Scen::C, want_c)] {
            let got = format!("{:.2}", mm(worst(row(&tilt_name(s, b)).iter().map(|o| o.max_out))));
            let ok = got == want;
            c2_ok &= ok;
            println!("C2 tilt mode closed {} b = {b}, L = 1.0: worst max |e| over [12, 14) {got} mm, E2-sim-out printed {want} mm: {}", tag(s), if ok { "ok" } else { "MISMATCH" });
        }
    }
    if !c2_ok {
        void.push("C2");
    }
    let c3_ok = row("R1 H open").iter().zip(row("R3 H closed")).all(|(a, b)| a.fp != b.fp);
    println!("C3 bias mode closed H's trace differs from open H's in every seed: {}", if c3_ok { "ok" } else { "MISMATCH" });
    if !c3_ok {
        void.push("C3");
    }
    let (c5_bad, c5_land, c5_speed) = c5;
    println!(
        "C5 hand truth: worst landing error {:.3e} (m and m/s), worst speed before the wind-up {:.3e} m/s, throws outside 1e-4: {c5_bad}: {}",
        c5_land,
        c5_speed,
        if c5_bad == 0 { "ok" } else { "MISMATCH" }
    );
    if c5_bad != 0 {
        void.push("C5");
    }
    let c6 = trow("T bias mode L=0").c6_differ;
    println!("C6 bias-mode throw closed loop differs from open loop at 100 ms, L = 0: {c6} of {N}: {}", if c6 == N { "ok" } else { "MISMATCH" });
    if c6 != N {
        void.push("C6");
    }
    if !void.is_empty() {
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }

    // ---- Rows.
    println!("\nregression rows R1-R4 (bias mode, zero bias, E2-sim's L1-L4; window [{}, {}) s)", W.0, W.1);
    for n in ["R1 H open", "R2 C open", "R3 H closed", "R4 C closed"] {
        print_main(n, row(n), n.contains("closed"));
    }
    println!("\noutage rows (bias mode unless named, closed loop; worst over 20 seeds; tilt-mode rows show no p_ref)");
    let mut deps = std::collections::HashMap::new();
    for (s, refn) in [(Scen::H, "R3 H closed"), (Scen::C, "R4 C closed")] {
        for l in LS_HC {
            let n = o_name(s, l);
            let d = departure(row(&n), row(refn), l);
            print_out(&n, row(&n), Some(&d), l);
            deps.insert(n, d);
        }
        for b in BS {
            let rn = ref_name(s, b);
            print_main(&rn, row(&rn), true);
            for l in &LS_HC[..3] {
                let n = b_name(s, b, *l);
                let d = departure(row(&n), row(&rn), *l);
                print_out(&n, row(&n), Some(&d), *l);
                deps.insert(n, d);
            }
        }
        for b in [0.0].iter().chain(BS.iter()) {
            let n = tilt_name(s, *b);
            print_out(&n, row(&n), None, 1.0);
        }
    }
    println!("\nthrow rows (closed loop; {N} throws per cell)");
    for (n, _) in &t_list {
        print_t(n, trow(n));
    }

    // ---- Lines.
    let speed_ok = |r: &[OneHc]| r.iter().all(|o| o.speed >= MIN_SPEED);
    let verdict = |ok: bool| if ok { "PASS" } else { "FAIL" };
    let guarded = |ok: bool, r: &[OneHc]| if !speed_ok(r) { "VOID (speed guard)" } else { verdict(ok) };
    let (r1, r2, r3, r4) = (row("R1 H open"), row("R2 C open"), row("R3 H closed"), row("R4 C closed"));
    let l1 = every_below(r1, L_STATIC);
    let l2 = every_below(r2, L_MOVING) && speed_ok(r2);
    let l3 = every_below(r3, L_STATIC) && r3.iter().all(|o| !o.killed && o.track < L_E1);
    let l4 = every_below(r4, L_MOVING) && r4.iter().all(|o| !o.killed) && speed_ok(r4);
    println!("\nlines");
    println!("R1 open H, RMS_e < {} mm every seed: {}", mm(L_STATIC), verdict(l1));
    println!("R2 open C, RMS_e < {} mm every seed, speed >= {MIN_SPEED} m/s: {}", mm(L_MOVING), guarded(l2, r2));
    println!("R3 closed H, RMS_e < {} mm, not killed, track RMS < {} mm, every seed: {}", mm(L_STATIC), mm(L_E1), verdict(l3));
    println!("R4 closed C, RMS_e < {} mm, not killed, speed >= {MIN_SPEED} m/s, every seed: {}", mm(L_MOVING), guarded(l4, r4));
    let mut all = l1 && l2 && l3 && l4;
    for (s, after) in [(Scen::H, L_STATIC), (Scen::C, L_MOVING)] {
        for l in &LS_HC[..3] {
            let n = o_name(s, *l);
            let r = row(&n);
            let mut ok = out_line(r, &deps[&n], after);
            let shown = if s == Scen::C {
                ok &= speed_ok(r);
                guarded(ok, r)
            } else {
                verdict(ok)
            };
            all &= ok;
            println!(
                "O{} closed {}, L = {l} s, zero bias: max |e| and max |p - p_ref| < {} mm over [{T_OUT}, {}), RMS_e after < {} mm, not killed, every seed: {shown}",
                if s == Scen::H { 1 } else { 2 },
                tag(s),
                mm(L_E1),
                T_OUT + l + 1.0,
                mm(after)
            );
        }
    }
    for l in &LS_T[..4] {
        let r = trow(&format!("T bias mode L={l}"));
        let ok = r.cells.iter().all(|c| c.ok >= LINE_OK);
        all &= ok;
        let oks: Vec<usize> = r.cells.iter().map(|c| c.ok).collect();
        println!("O3 closed T, L = {l} s, zero bias: ok {oks:?} of {N} at {DELAYS:?} s, each >= {LINE_OK}: {}", verdict(ok));
    }
    for b in &BS[..3] {
        for (s, after) in [(Scen::H, L_STATIC), (Scen::C, L_MOVING)] {
            let rr = row(&ref_name(s, *b));
            let ref_ok = every_below(rr, after) && rr.iter().all(|o| !o.killed);
            for l in &LS_HC[..3] {
                let n = b_name(s, *b, *l);
                let r = row(&n);
                let mut ok = out_line(r, &deps[&n], after) && ref_ok;
                let shown = if s == Scen::C {
                    ok &= speed_ok(r) && speed_ok(rr);
                    if !(speed_ok(r) && speed_ok(rr)) {
                        "VOID (speed guard)"
                    } else {
                        verdict(ok)
                    }
                } else {
                    verdict(ok)
                };
                all &= ok;
                println!(
                    "B1 closed {}, b = {b} rad/s, L = {l} s: max |e| and max |p - p_ref| < {} mm over [{T_OUT}, {}), RMS_e after < {} mm, not killed; \
                     no-outage run RMS_e over [{}, {}) < {} mm, not killed; every seed: {shown}",
                    tag(s),
                    mm(L_E1),
                    T_OUT + l + 1.0,
                    mm(after),
                    W.0,
                    W.1,
                    mm(after)
                );
            }
        }
    }
    for s in [Scen::H, Scen::C] {
        let w = worst(row(&b_name(s, B2_B, 1.0)).iter().map(|o| o.max_out));
        let ok = w < L_MOVING; // false for NaN
        all &= ok;
        println!("B2 closed {}, b = {B2_B} rad/s, L = 1.0 s: worst max |e| over [{T_OUT}, 14) {:.2} mm < {} mm: {}", tag(s), mm(w), mm(L_MOVING), verdict(ok));
    }
    println!("E2-sim-bias: {}", if all { "PASS" } else { "not PASS" });
    println!("elapsed {:.1} s", t_start.elapsed().as_secs_f64());
}
