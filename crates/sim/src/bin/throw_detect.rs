//! E9-sim-detect: the IMU-only release detector D1 (`murmur_core::detect`) in place of the arm-delay timer.
//! Registered in docs/EXPERIMENTS.md (commit 537808e) before this binary existed.
//! Domain: (a), (b) IMU-model sim, PLACEHOLDER hand model; (c) estimated-attitude, ideal-position sim, PLACEHOLDER hand
//! model, heading at release set to truth by construction (`heading_aligned`). Every hand, IMU, airframe and detector
//! number is PLACEHOLDER.
//! Controls, checked before any detector row (mismatch: VOID, exit code 2): C1 truth reproduces E9-sim; C2 the
//! refactored pre-release path reproduces two session-06 rows of `bin/held_trigger`.
//! Since session 30 (#50) C1 and C2 compute their references at the commit this runs on, with `bin/throw`'s and
//! `bin/held_trigger`'s loops (`murmur_sim::refrows::e9`, `trigger`), not hard-coded.
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_sim::*;
use murmur_sim::exp::throw_detect::*;

fn main() {
    let qp = QuadParams::micro45();
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    println!(
        "E9-sim-detect | domain: (a)(b) IMU-model sim, PLACEHOLDER hand model; (c) estimated-attitude, ideal-position sim, \
         PLACEHOLDER hand model, heading at release = truth by construction | {}",
        provenance::line()
    );
    println!(
        "params: QuadParams::micro45 (PLACEHOLDER) mass {} kg, motor tau {} s | {g:?} | {pol:?} | {:?}",
        qp.af.mass, qp.motor_tau, murmur_core::gyrocal::CalParams::default()
    );
    println!("detector (PLACEHOLDER): D1 {:?}; D1-50 {:?}; armed in held mode; arm {ARM} s; budget latency <= {BUDGET_MS} ms", d1(), d1_50());
    println!(
        "IMU (PLACEHOLDER): gyro noise {GYRO_NOISE} rad/s, accel noise {ACCEL_NOISE} m/s^2; flight seeds 11 / {ACCEL_SEED}; pre-release \
         {PRE_GYRO_SEED} / {PRE_ACCEL_SEED}; bias dir {BIAS_DIR_SEED}, true bias {TRUE_BIAS} rad/s calibrated; hand dirs {HAND_DIR_SEED}, motion {MOTION_SEED}"
    );
    println!(
        "hand (PLACEHOLDER): table 10 s, pick-up 0.3 s, hold 2 s tremor; wind-up T_w {T_WS:?} x A {AS:?} g x Om {OMS:?}; release ramp T_r {T_RS:?} s; \
         pump fake brake T_b = T_w + 1 s tremor; carry 10 s 0.25 g 2 Hz vertical; set-down 0.6 s + 1 s still"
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
    println!("controls: C1 truth = E9-sim; C2 session 06 rows reproduced through the new pre-release path");

    let mut tconds = Vec::new();
    for &t_w in &T_WS {
        for &a in &AS {
            for &om in &OMS {
                for &t_r in &T_RS {
                    tconds.push((t_w, a, om, t_r));
                }
            }
        }
    }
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
        let th: Vec<_> = tconds.iter().map(|&(t_w, a, om, t_r)| { let qp = &qp; sc.spawn(move || throw_cond(qp, t_w, a, om, t_r)) }).collect();
        let nh: Vec<_> = nconds.iter().map(|&(_, c, _)| sc.spawn(move || norel_cond(c))).collect();
        (th.into_iter().map(|h| h.join().unwrap()).collect::<Vec<_>>(), nh.into_iter().map(|h| h.join().unwrap()).collect::<Vec<_>>())
    });

    println!("(a)(c) throw sequences: per condition, D1 and D1-50: early fires (before contact end), near misses (>= half the window, no fire),");
    println!("        missed (no fire within {MAX_AFTER} ms of release), latency ms p50/p95/max; (c) D1 flight: ok, crash; release tilt p95");
    println!("{:>4} {:>4} {:>2} {:>4} | {:>3} | {:>5} {:>4} {:>4} {:>13} | {:>5} {:>4} {:>4} {:>13} | {:>4} {:>5} | {:>6}",
        "T_w", "A", "Om", "T_r", "cal", "early", "near", "miss", "lat p50/95/mx", "early", "near", "miss", "lat p50/95/mx", "ok", "crash", "tlt95");
    let (mut a_pass, mut c_pass, mut early_total, mut early50_total) = (true, true, 0usize, 0usize);
    let mut all_lat = Vec::new();
    for (&(t_w, a, om, t_r), o) in tconds.iter().zip(&touts) {
        let lat = |d: &DetOut| if d.lat_ms.is_empty() { "-".to_string() } else { format!("{}/{}/{}", pct_u(&d.lat_ms, 50), pct_u(&d.lat_ms, 95), d.lat_ms.iter().max().unwrap()) };
        println!("{:>4} {:>4} {:>2} {:>4} | {:>3} | {:>5} {:>4} {:>4} {:>13} | {:>5} {:>4} {:>4} {:>13} | {:>4} {:>5} | {:>6.3}",
            t_w, a, om, t_r, o.accepted, o.d[0].early, o.d[0].near, o.d[0].missed, lat(&o.d[0]),
            o.d[1].early, o.d[1].near, o.d[1].missed, lat(&o.d[1]), o.ok, o.crash, pct_f(&o.tilt, 95));
        let max_lat = o.d[0].lat_ms.iter().max().copied().unwrap_or(usize::MAX);
        a_pass &= o.d[0].missed == 0 && max_lat <= BUDGET_MS;
        c_pass &= o.ok * 100 >= 95 * N;
        early_total += o.d[0].early;
        early50_total += o.d[1].early;
        all_lat.extend(o.d[0].lat_ms.iter().copied());
    }
    println!("(b) no-release sequences: fired (false trigger), near misses, longest armed sub-threshold run (samples), D1 | D1-50");
    let (mut b_fired, mut b50_fired, mut b_near) = (0usize, 0usize, 0usize);
    for ((label, _, main), o) in nconds.iter().zip(&nouts) {
        println!("{label:>32} | fired {:>3} near {:>3} max_run {:>4} | fired {:>3} near {:>3} max_run {:>4}", o.fired[0], o.near[0], o.max_run[0], o.fired[1], o.near[1], o.max_run[1]);
        if *main {
            b_fired += o.fired[0];
            b50_fired += o.fired[1];
            b_near += o.near[0];
        }
    }
    let b_pass = b_fired == 0 && early_total == 0;
    println!(
        "totals: D1 false triggers {b_fired} in 8,100 no-release + {early_total} early fires in 14,400 throws; D1 near misses (no-release) {b_near}; \
         D1-50 {b50_fired} + {early50_total}"
    );
    if !all_lat.is_empty() {
        println!("D1 latency over all detected throws: p50 {} p95 {} max {} ms (n {})", pct_u(&all_lat, 50), pct_u(&all_lat, 95), all_lat.iter().max().unwrap(), all_lat.len());
    }
    let pf = |b: bool| if b { "PASS" } else { "FAIL" };
    println!("registered pass lines: (a) every release detected, max latency <= {BUDGET_MS} ms in all 48: {}", pf(a_pass));
    println!("                       (b) zero D1 false triggers in 8,100 no-release and 14,400 throw sequences: {}", pf(b_pass));
    println!("                       (c) >= 95% success in all 48 throw conditions: {}", pf(c_pass));
}
