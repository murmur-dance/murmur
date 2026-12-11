//! E9-sim-detect3: D3, D2 with a precession-rate band (`murmur_core::detect::TorqueBandDetector`), at detector Izz scales
//! 0.8-1.2. Registered in docs/EXPERIMENTS.md (commit c3b9d98) before this binary existed. Built from bin/throw_detect2
//! (same draws, sequences and seeds).
//! Domain: (a), (b) IMU-model sim, PLACEHOLDER hand model; (c) estimated-attitude, ideal-position sim, PLACEHOLDER hand
//! model, heading at release set to truth by construction (`heading_aligned`), reported only. Every hand, IMU, airframe
//! and detector number is PLACEHOLDER.
//! Controls (mismatch: VOID, exit code 2, before any D3 row): C1, C2, D1 as E9-sim-detect2; D2 reproduces E9-sim-detect2;
//! D3 with no band equals D2 on every sequence.
//! Since session 30 (#50) C1 and C2 compute their references at the commit this runs on, with `bin/throw`'s and
//! `bin/held_trigger`'s loops (`murmur_sim::refrows::e9`, `trigger`), not hard-coded. D1 and D2 are still hard-coded: they need `bin/throw_detect`'s and `bin/throw_detect2`'s whole
//! harnesses (#50, left for Scott).
use murmur_core::detect::D3_K_TOL;
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_sim::*;
use murmur_sim::exp::throw_detect3::*;

fn main() {
    let qp = QuadParams::micro45();
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    println!(
        "E9-sim-detect3 | domain: (a)(b) IMU-model sim, PLACEHOLDER hand model; (c) estimated-attitude, ideal-position sim, \
         PLACEHOLDER hand model, heading at release = truth by construction (reported only) | {}",
        provenance::line()
    );
    println!(
        "params: QuadParams::micro45 (PLACEHOLDER) mass {} kg, inertia {:?}, motor tau {} s | {g:?} | {pol:?} | {:?}",
        qp.af.mass, qp.af.inertia, qp.motor_tau, murmur_core::gyrocal::CalParams::default()
    );
    println!("detector (PLACEHOLDER): D1 {:?}; armed in held mode; arm {ARM} s; budget latency <= {BUDGET_MS} ms", d1());
    for (l, t) in d2_variants() {
        println!("  {l}: magnitude as D1 + {t:?}");
    }
    for (l, t, b) in d3_variants() {
        println!("  {l}: magnitude as D1 + {t:?}, k_tol {b}");
    }
    println!(
        "IMU (PLACEHOLDER): gyro noise {GYRO_NOISE} rad/s, accel noise {ACCEL_NOISE} m/s^2; flight seeds 11 / {ACCEL_SEED}; post-release gyro \
         {POST_GYRO_SEED}; pre-release {PRE_GYRO_SEED} / {PRE_ACCEL_SEED}; bias dir {BIAS_DIR_SEED}, true bias {TRUE_BIAS} rad/s calibrated; hand dirs \
         {HAND_DIR_SEED}, motion {MOTION_SEED}; plant-asymmetry stress: Ixx x1.1 after release ({:?})",
        asym(&qp).af.inertia
    );
    println!(
        "hand (PLACEHOLDER): table 10 s, pick-up 0.3 s, hold 2 s tremor; wind-up T_w {T_WS:?} x A {AS:?} g x Om {OMS:?}; release ramp T_r {T_RS:?} s; \
         pump fake brake T_b = T_w + 1 s tremor; carry 10 s 0.25 g 2 Hz vertical; set-down 0.6 s + 1 s still; late spin-up: last {LATE_FRAC} of tau"
    );
    println!("throws: n={N} per condition, IC seed 42, spin <= 8 rad/s, speed <= 3 m/s, release 2.0 m, setpoint z 1.5 m, 8 s");

    let mut void = Vec::new();
    let (mut ok, mut crash) = ([0usize; 3], [0usize; 3]);
    let mut rng = Rng::new(42);
    for _ in 0..N {
        let s0 = throw_state(&mut rng, 8.0, 3.0);
        for (i, &d) in DELAYS.iter().enumerate() {
            let (good, crashed) = fly(&qp, copy(&s0), d, Attitude::Truth);
            ok[i] += good as usize;
            crash[i] += crashed as usize;
        }
    }
    let (want_ok, want_crash) = refrows::row3(|d| refrows::e9(&qp, d));
    println!("control C1 truth: ok {ok:?} crash {crash:?} (E9-sim {want_ok:?} {want_crash:?})");
    if ok != want_ok || crash != want_crash {
        void.push("C1 truth".to_string());
    }
    for swing in [1.0f32, 0.25] {
        // Session 06's `bin/held_trigger` row "T1 cal 2 tremor A", computed by its loop at this commit.
        let refrows::HandRow { tilt: want_tilt, ok: want_ok, crash: want_crash } = refrows::trigger(&qp, false, 2.0, false, swing);
        let (tilt, ok, crash) = c2(&qp, swing);
        println!("control C2 A {swing}: tilt {tilt:?} ok {ok:?} crash {crash:?} (session 06 {want_tilt:?} {want_ok:?} {want_crash:?})");
        if tilt != want_tilt || ok != want_ok || crash != want_crash {
            void.push(format!("C2 A {swing}"));
        }
    }
    if !void.is_empty() {
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }

    let mut tconds = Vec::new();
    for &t_w in &T_WS {
        for &a in &AS {
            for &om in &OMS {
                for &t_r in &T_RS {
                    tconds.push((t_w, a, om, t_r, false));
                }
            }
        }
    }
    tconds.push((0.5, 1.0, 0.0, 0.0, true)); // late spin-up (stress)
    let mut nconds: Vec<(String, NoRel, bool)> = Vec::new();
    for &t_w in &T_WS {
        for &a in &AS {
            for &om in &OMS {
                nconds.push((format!("pump T_w {t_w} A {a} Om {om}"), NoRel::Pump { t_w, swing: a, wobble: om }, true));
            }
        }
    }
    nconds.push(("carry 10 s".into(), NoRel::Carry, true));
    for (a_d, main) in [(0.3f32, true), (0.6, true), (0.8, false), (0.9, false)] {
        nconds.push((format!("set-down a_d {a_d}{}", if main { "" } else { " (stress)" }), NoRel::SetDown(a_d), main));
    }
    let (touts, nouts) = std::thread::scope(|sc| {
        let th: Vec<_> = tconds.iter().map(|&(t_w, a, om, t_r, late)| { let qp = &qp; sc.spawn(move || throw_cond(qp, t_w, a, om, t_r, late)) }).collect();
        let nh: Vec<_> = nconds.iter().map(|&(_, c, _)| sc.spawn(move || norel_cond(c))).collect();
        (th.into_iter().map(|h| h.join().unwrap()).collect::<Vec<_>>(), nh.into_iter().map(|h| h.join().unwrap()).collect::<Vec<_>>())
    });
    let main_t: Vec<_> = tconds.iter().zip(&touts).filter(|((.., late), _)| !late).collect();
    let main_n: Vec<_> = nconds.iter().zip(&nouts).filter(|((_, _, m), _)| *m).collect();
    let late = tconds.iter().zip(&touts).find(|((.., l), _)| *l).unwrap().1;
    let n2 = d2_variants().len();
    // Column of a detector in NoRelOut: D1 0, D2 variant i at 1 + i, D3 variant j at 1 + n2 + j.
    let nfired = |col: usize| main_n.iter().map(|(_, o)| o.fired[col]).sum::<usize>();
    let tsum = |f: &dyn Fn(&ThrowOut) -> usize| main_t.iter().map(|(_, o)| f(o)).sum::<usize>();
    let tlat = |f: &dyn Fn(&ThrowOut) -> &DetOut| main_t.iter().flat_map(|(_, o)| f(o).lat_ms.iter().copied()).collect::<Vec<usize>>();

    // D1 control.
    let (b1, e1) = (nfired(0), tsum(&|o| o.d1.early));
    let n1: usize = main_n.iter().map(|(_, o)| o.near[0]).sum();
    let lat1 = tlat(&|o| &o.d1);
    let l1 = (pct_u(&lat1, 50), pct_u(&lat1, 95), *lat1.iter().max().unwrap(), lat1.len());
    let c1 = (tsum(&|o| o.c1.0), main_t.iter().map(|(_, o)| o.c1.0).min().unwrap(), tsum(&|o| o.c1.1));
    println!(
        "control D1: false {b1} early {e1} near(no-release) {n1}; latency p50/p95/max/n {l1:?}; (c) sum ok / lowest / sum crash {c1:?} \
         (session 08: {D1_FALSE} {D1_EARLY} {D1_NEAR_NOREL}; {D1_LAT:?}; {D1_C:?})"
    );
    if b1 != D1_FALSE || e1 != D1_EARLY || n1 != D1_NEAR_NOREL || l1 != D1_LAT || c1 != D1_C {
        void.push("D1".to_string());
    }
    // D2 controls.
    let lat2 = tlat(&|o| &o.d2[0]);
    let l2 = (pct_u(&lat2, 50), pct_u(&lat2, 95), *lat2.iter().max().unwrap(), lat2.len());
    let b2 = (nfired(1), tsum(&|o| o.d2[0].early));
    let c2v = (tsum(&|o| o.c2.0), main_t.iter().map(|(_, o)| o.c2.0).min().unwrap(), tsum(&|o| o.c2.1));
    println!(
        "control D2 s=1: false/early {b2:?}; latency {l2:?}; (c) {c2v:?}; late spin-up early {} (session 09: {D2_B:?}; {D2_LAT:?}; {D2_C:?}; {D2_LATE})",
        late.d2[0].early
    );
    if b2 != D2_B || l2 != D2_LAT || c2v != D2_C || late.d2[0].early != D2_LATE {
        void.push("D2 s=1".to_string());
    }
    for (k, &(s, want_missed, want_over, want_max)) in D2_IZZ.iter().enumerate() {
        let i = k + 1;
        let (missed, lat) = (tsum(&|o| o.d2[i].missed), tlat(&|o| &o.d2[i]));
        let (over, max) = (lat.iter().filter(|&&l| l > BUDGET_MS).count(), *lat.iter().max().unwrap());
        println!("control D2 Izz x{s}: missed {missed} over {over} max {max} ms (session 09: {want_missed} {want_over} {want_max})");
        if (missed, over, max) != (want_missed, want_over, want_max) {
            void.push(format!("D2 Izz x{s}"));
        }
    }
    let iso_missed = tsum(&|o| o.d2[3].missed);
    println!("control D2 J iso: missed {iso_missed} (E9-sim-detect2 (floor): {D2_ISO_MISSED}; session 09, before the floor: {D2_ISO_MISSED_S09})");
    if iso_missed != D2_ISO_MISSED {
        void.push("D2 J iso".to_string());
    }
    let beta0 = tsum(&|o| o.beta0_mismatch) + late.beta0_mismatch + nouts.iter().map(|o| o.beta0_mismatch).sum::<usize>();
    println!("control D3 beta 0 = D2 s=1 on every throw and no-release sequence: {beta0} mismatches (must be 0)");
    if beta0 != 0 {
        void.push("D3 beta 0".to_string());
    }
    if !void.is_empty() {
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }
    println!("controls: C1 truth = E9-sim; C2 session 06 rows; D1 = session 08; D2 = session 09; D3 beta 0 = D2");

    println!("(a)(c) per condition. D2 s=1 (control) and D3 s=1: early fires, near misses (>= half the window), missed (no fire within");
    println!("        {MAX_AFTER} ms), latency ms p50/p95/max; diff: D3 outcome != D2's; (c) ok/crash, D2 then D3");
    println!("{:>4} {:>4} {:>2} {:>4} | {:>3} | {:>5} {:>4} {:>4} {:>13} | {:>5} {:>4} {:>4} {:>13} {:>4} | {:>7} {:>7}",
        "T_w", "A", "Om", "T_r", "cal", "early", "near", "miss", "D2 lat", "early", "near", "miss", "D3 lat", "diff", "(c) D2", "(c) D3");
    for (&(t_w, a, om, t_r, _), o) in &main_t {
        let (x, y) = (&o.d2[0], &o.d3[D3_NOM]);
        println!("{:>4} {:>4} {:>2} {:>4} | {:>3} | {:>5} {:>4} {:>4} {:>13} | {:>5} {:>4} {:>4} {:>13} {:>4} | {:>3}/{:<3} {:>3}/{:<3}",
            t_w, a, om, t_r, o.accepted, x.early, x.near, x.missed, lat_str(&x.lat_ms),
            y.early, y.near, y.missed, lat_str(&y.lat_ms), o.d3_vs_d2[D3_NOM], o.c2.0, o.c2.1, o.c3.0, o.c3.1);
    }
    let c3v = (tsum(&|o| o.c3.0), main_t.iter().map(|(_, o)| o.c3.0).min().unwrap(), tsum(&|o| o.c3.1));
    println!("(c) D3 s=1, reported (no line): sum ok / lowest / sum crash {c3v:?} (D2 {c2v:?})");

    // The longest pre-release run at A 1 g, T_w 0.5 s, per Omega: throws (both T_r) and pump fakes.
    let longest = |col_t: &dyn Fn(&ThrowOut) -> u32, col_n: usize, om: f32| -> u32 {
        let t = main_t.iter().filter(|((t_w, a, o_, ..), _)| *t_w == 0.5 && *a == 1.0 && *o_ == om).map(|(_, o)| col_t(o)).max().unwrap();
        let n = nconds.iter().zip(&nouts).find(|((l, ..), _)| *l == format!("pump T_w 0.5 A 1 Om {om}")).unwrap().1.max_run[col_n];
        t.max(n)
    };
    println!("per detector Izz scale s (D3: lines at 0.8-1.2; D2: s=1, 0.9, 1.1, iso controls, 0.8, 1.2 stress; D3 0.7, 1.3, iso stress)");
    println!("{:>12} | {:>6} {:>5} {:>13} {:>7} {:>4} | {:>5} {:>8} | longest run A1 T_w0.5 Om0 / Om4",
        "detector", "missed", "n", "lat", "over", "diff", "early", "no-rel");
    let (mut a_pass, mut b_pass) = ([true; 5], [true; 5]);
    for (j, (label, ..)) in d3_variants().iter().enumerate() {
        let (missed, early) = (tsum(&|o| o.d3[j].missed), tsum(&|o| o.d3[j].early));
        let (lat, n, over) = lat_sum(&tlat(&|o| &o.d3[j]));
        let nf = nfired(1 + n2 + j);
        let diff = tsum(&|o| o.d3_vs_d2[j]);
        let (r0, r4) = (longest(&|o| o.d3[j].max_run, 1 + n2 + j, 0.0), longest(&|o| o.d3[j].max_run, 1 + n2 + j, 4.0));
        println!("{label:>12} | {missed:>6} {n:>5} {lat:>13} {over:>7} {diff:>4} | {early:>5} {nf:>8} | {r0} / {r4}");
        if j < D3_LINES.len() {
            let max_lat = main_t.iter().flat_map(|(_, o)| o.d3[j].lat_ms.iter().copied()).max().unwrap_or(usize::MAX);
            a_pass[j] = missed == 0 && max_lat <= BUDGET_MS;
            b_pass[j] = early == 0 && nf == 0;
        }
    }
    for (i, (label, _)) in d2_variants().iter().enumerate() {
        let (missed, early) = (tsum(&|o| o.d2[i].missed), tsum(&|o| o.d2[i].early));
        let (lat, n, over) = lat_sum(&tlat(&|o| &o.d2[i]));
        let (r0, r4) = (longest(&|o| o.d2[i].max_run, 1 + i, 0.0), longest(&|o| o.d2[i].max_run, 1 + i, 4.0));
        println!("{label:>12} | {missed:>6} {n:>5} {lat:>13} {over:>7} {:>4} | {early:>5} {:>8} | {r0} / {r4}", "-", nfired(1 + i));
    }

    println!("(b) no-release sequences: fired (false trigger) and longest armed run; D1, D2 s=1, D3 at s = 0.8 0.9 1.0 1.1 1.2");
    for ((label, _, _), o) in nconds.iter().zip(&nouts) {
        let f3: Vec<String> = (0..5).map(|j| format!("{:>3}/{:<3}", o.fired[1 + n2 + j], o.max_run[1 + n2 + j])).collect();
        println!("{label:>32} | D1 {:>3}/{:<4} | D2 {:>3}/{:<4} | D3 {}", o.fired[0], o.max_run[0], o.fired[1], o.max_run[1], f3.join(" "));
    }
    println!("totals: D3 false triggers in 8,100 no-release + early fires in 14,400 throws, per s: {}",
        (0..5).map(|j| format!("x{} {} + {}", D3_LINES[j], nfired(1 + n2 + j), tsum(&|o| o.d3[j].early))).collect::<Vec<_>>().join("; "));

    println!("D2's +-10% over-budget throws and their D3 latency at the same s:");
    for (k, s) in [0.9f32, 1.1].iter().enumerate() {
        let cases: Vec<Option<usize>> = main_t.iter().flat_map(|(_, o)| o.restart_cases[k].iter().copied()).collect();
        let got: Vec<usize> = cases.iter().flatten().copied().collect();
        println!("  Izz x{s}: {} throws; D3 detected {}, latency {}, over {BUDGET_MS} ms {}", cases.len(), got.len(), lat_str(&got),
            got.iter().filter(|&&l| l > BUDGET_MS).count());
    }

    println!("stress (no line):");
    println!("  late spin-up, T_w 0.5 A 1 Om 0 T_r 0: early fires D1 {} | D2 {} | D3 {}", late.d1.early,
        late.d2.iter().map(|x| x.early.to_string()).collect::<Vec<_>>().join(" "),
        late.d3.iter().map(|x| x.early.to_string()).collect::<Vec<_>>().join(" "));
    for (k, label) in ["D2 s=1", "D3 s=1"].iter().enumerate() {
        let missed = tsum(&|o| if k == 0 { o.asym.0.missed } else { o.asym.1.missed });
        let (lat, n, over) = lat_sum(&tlat(&|o| if k == 0 { &o.asym.0 } else { &o.asym.1 }));
        println!("  plant Ixx x1.1 after release, {label}: missed {missed}, latency {lat} (n {n}), over {BUDGET_MS} ms {over}");
    }
    for (i, s) in [(1usize, 0.9f32), (2, 1.1)] {
        let by_tr: Vec<String> = T_RS.iter().map(|&tr| {
            let over: usize = main_t.iter().filter(|((.., t_r, _), _)| *t_r == tr).map(|(_, o)| o.d2[i].lat_ms.iter().filter(|&&l| l > BUDGET_MS).count()).sum();
            format!("T_r {tr}: {over}")
        }).collect();
        println!("  D2 Izz x{s} over-budget throws by T_r: {}", by_tr.join(", "));
    }
    let pf = |b: bool| if b { "PASS" } else { "FAIL" };
    let per = |v: &[bool; 5]| (0..5).map(|j| format!("x{} {}", D3_LINES[j], pf(v[j]))).collect::<Vec<_>>().join(", ");
    println!("registered pass lines (D3, k_tol {D3_K_TOL}):");
    println!("  (a) every release detected, max latency <= {BUDGET_MS} ms in all 48, at each s: {} => {}", per(&a_pass), pf(a_pass.iter().all(|&x| x)));
    println!("  (b) zero false triggers in 8,100 no-release and 14,400 throws, at each s: {} => {}", per(&b_pass), pf(b_pass.iter().all(|&x| x)));
}
