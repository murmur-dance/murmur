//! E9-sim-detect2: D2, D1's magnitude run plus a torque-free gyro check (`murmur_core::detect::TorqueFreeDetector`),
//! in place of D1. Registered in docs/EXPERIMENTS.md (commit cc5be9a) before this binary existed.
//! Domain: (a), (b) IMU-model sim, PLACEHOLDER hand model; (c) estimated-attitude, ideal-position sim, PLACEHOLDER hand
//! model, heading at release set to truth by construction (`heading_aligned`). Every hand, IMU, airframe and detector
//! number is PLACEHOLDER.
//! Controls (mismatch: VOID, exit code 2, before any D2 row): C1 truth reproduces E9-sim; C2 two session-06 rows; D1, on
//! the same sequences, reproduces session 08's E9-sim-detect totals.
//! Since session 30 (#50) C1 and C2 compute their references at the commit this runs on, with `bin/throw`'s and
//! `bin/held_trigger`'s loops (`murmur_sim::refrows::e9`, `trigger`), not hard-coded. D1 is still hard-coded: it needs `bin/throw_detect`'s whole harness (#50, left for Scott).
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_sim::*;
use murmur_sim::exp::throw_detect2::*;

fn main() {
    let qp = QuadParams::micro45();
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    println!(
        "E9-sim-detect2 | domain: (a)(b) IMU-model sim, PLACEHOLDER hand model; (c) estimated-attitude, ideal-position sim, \
         PLACEHOLDER hand model, heading at release = truth by construction | {}",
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
    println!(
        "IMU (PLACEHOLDER): gyro noise {GYRO_NOISE} rad/s, accel noise {ACCEL_NOISE} m/s^2; flight seeds 11 / {ACCEL_SEED}; D2 post-release gyro \
         {POST_GYRO_SEED}; pre-release {PRE_GYRO_SEED} / {PRE_ACCEL_SEED}; bias dir {BIAS_DIR_SEED}, true bias {TRUE_BIAS} rad/s calibrated; hand dirs \
         {HAND_DIR_SEED}, motion {MOTION_SEED}; lever-arm dirs {LEVER_SEED}, |r| {LEVERS_MM:?} mm (stress, after release only)"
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

    // D1 control, before any D2 row.
    let b1: usize = nconds.iter().zip(&nouts).filter(|((_, _, m), _)| *m).map(|(_, o)| o.fired[0]).sum();
    let n1: usize = nconds.iter().zip(&nouts).filter(|((_, _, m), _)| *m).map(|(_, o)| o.near[0]).sum();
    let e1: usize = main_t.iter().map(|(_, o)| o.d1.early).sum();
    let lat1: Vec<usize> = main_t.iter().flat_map(|(_, o)| o.d1.lat_ms.iter().copied()).collect();
    let l1 = (pct_u(&lat1, 50), pct_u(&lat1, 95), *lat1.iter().max().unwrap(), lat1.len());
    let c1 = (main_t.iter().map(|(_, o)| o.c1.0).sum::<usize>(), main_t.iter().map(|(_, o)| o.c1.0).min().unwrap(), main_t.iter().map(|(_, o)| o.c1.1).sum::<usize>());
    println!(
        "control D1: false {b1} early {e1} near(no-release) {n1}; latency p50/p95/max/n {l1:?}; (c) sum ok / lowest / sum crash {c1:?} \
         (session 08: {D1_FALSE} {D1_EARLY} {D1_NEAR_NOREL}; {D1_LAT:?}; {D1_C:?})"
    );
    if b1 != D1_FALSE || e1 != D1_EARLY || n1 != D1_NEAR_NOREL || l1 != D1_LAT || c1 != D1_C {
        println!("CONTROL MISMATCH (D1): this run is VOID");
        std::process::exit(2);
    }
    println!("controls: C1 truth = E9-sim; C2 session 06 rows; D1 = session 08 E9-sim-detect");

    println!("(a)(c) throw sequences, per condition. D1 (control) and D2: early fires (before contact end), near misses (>= half the window),");
    println!("        missed (no fire within {MAX_AFTER} ms), latency ms p50/p95/max; dlat: D2 latency != D1's; (c) ok/crash, D1 then D2");
    println!("{:>4} {:>4} {:>2} {:>4} | {:>3} | {:>5} {:>4} {:>4} {:>13} | {:>5} {:>4} {:>4} {:>13} {:>4} | {:>7} {:>7}",
        "T_w", "A", "Om", "T_r", "cal", "early", "near", "miss", "D1 lat", "early", "near", "miss", "D2 lat", "dlat", "(c) D1", "(c) D2");
    let (mut a_pass, mut c_pass, mut e2, mut dlat) = (true, true, 0usize, 0usize);
    let mut lat2 = Vec::new();
    for (&(t_w, a, om, t_r, _), o) in &main_t {
        let d = &o.d2[0];
        println!("{:>4} {:>4} {:>2} {:>4} | {:>3} | {:>5} {:>4} {:>4} {:>13} | {:>5} {:>4} {:>4} {:>13} {:>4} | {:>3}/{:<3} {:>3}/{:<3}",
            t_w, a, om, t_r, o.accepted, o.d1.early, o.d1.near, o.d1.missed, lat_str(&o.d1.lat_ms),
            d.early, d.near, d.missed, lat_str(&d.lat_ms), o.lat_diff, o.c1.0, o.c1.1, o.c2.0, o.c2.1);
        let max_lat = d.lat_ms.iter().max().copied().unwrap_or(usize::MAX);
        a_pass &= d.missed == 0 && max_lat <= BUDGET_MS;
        c_pass &= o.c2.0 * 100 >= 95 * N;
        e2 += d.early;
        dlat += o.lat_diff;
        lat2.extend(d.lat_ms.iter().copied());
    }
    println!("(b) no-release sequences: fired (false trigger), near misses, longest armed run (samples); D1 (control), D2");
    let mut b2 = 0usize;
    for ((label, _, main), o) in nconds.iter().zip(&nouts) {
        println!("{label:>32} | D1 fired {:>3} near {:>3} max_run {:>4} | D2 fired {:>3} near {:>3} max_run {:>4}",
            o.fired[0], o.near[0], o.max_run[0], o.fired[1], o.near[1], o.max_run[1]);
        if *main {
            b2 += o.fired[1];
        }
    }
    let b_pass = b2 == 0 && e2 == 0;
    println!("totals: D2 false triggers {b2} in 8,100 no-release + {e2} early fires in 14,400 throws (D1: {b1} + {e1})");
    println!("D2 latency over all detected throws: p50 {} p95 {} max {} ms (n {}); D2 latency != D1 latency in {dlat} throws",
        pct_u(&lat2, 50), pct_u(&lat2, 95), lat2.iter().max().unwrap(), lat2.len());

    println!("stress (no line):");
    let late = tconds.iter().zip(&touts).find(|((.., l), _)| *l).unwrap().1;
    println!("  late spin-up, T_w 0.5 A 1 Om 0 T_r 0: D1 early {} | D2 early {} near {} missed {} lat {}",
        late.d1.early, late.d2[0].early, late.d2[0].near, late.d2[0].missed, lat_str(&late.d2[0].lat_ms));
    for (i, (label, _)) in d2_variants().iter().enumerate().skip(1) {
        let (early, missed) = (main_t.iter().map(|(_, o)| o.d2[i].early).sum::<usize>(), main_t.iter().map(|(_, o)| o.d2[i].missed).sum::<usize>());
        let worst = main_t.iter().map(|(_, o)| o.d2[i].missed).max().unwrap();
        let lat: Vec<usize> = main_t.iter().flat_map(|(_, o)| o.d2[i].lat_ms.iter().copied()).collect();
        let over = lat.iter().filter(|&&l| l > BUDGET_MS).count();
        let nf: usize = nconds.iter().zip(&nouts).filter(|((_, _, m), _)| *m).map(|(_, o)| o.fired[1 + i]).sum();
        println!("  detector {label:>8}: missed {missed} in 14,400 (worst condition {worst}), latency {} (n {}), {over} over {BUDGET_MS} ms; early {early}, no-release fired {nf}",
            lat_str(&lat), lat.len());
    }
    for (li, mm) in LEVERS_MM.iter().enumerate() {
        let sum = |f: &dyn Fn(&LeverOut) -> usize| main_t.iter().map(|(_, o)| f(&o.lever[li])).sum::<usize>();
        let worst2 = main_t.iter().map(|(_, o)| o.lever[li].3).max().unwrap();
        let l2: Vec<usize> = main_t.iter().flat_map(|(_, o)| o.lever[li].1.lat_ms.iter().copied()).collect();
        let l1v: Vec<usize> = main_t.iter().flat_map(|(_, o)| o.lever[li].0.lat_ms.iter().copied()).collect();
        println!("  lever arm {mm} mm: D1 missed {} latency {} changed {} | D2 missed {} latency {} changed {} (worst condition {worst2})",
            sum(&|e| e.0.missed), lat_str(&l1v), sum(&|e| e.2), sum(&|e| e.1.missed), lat_str(&l2), sum(&|e| e.3));
    }
    let pf = |b: bool| if b { "PASS" } else { "FAIL" };
    println!("registered pass lines (D2): (a) every release detected, max latency <= {BUDGET_MS} ms in all 48: {}", pf(a_pass));
    println!("                            (b) zero false triggers in 8,100 no-release and 14,400 throw sequences: {}", pf(b_pass));
    println!("                            (c) >= 95% success in all 48 throw conditions: {}", pf(c_pass));
}
