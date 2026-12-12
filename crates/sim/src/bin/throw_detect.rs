//! E9-sim-detect: the IMU-only release detector D1 (`murmur_core::detect`) in place of the arm-delay timer.
//! Registered in docs/EXPERIMENTS.md (commit 537808e) before this binary existed.
//! Domain: (a), (b) IMU-model sim, PLACEHOLDER hand model; (c) estimated-attitude, ideal-position sim, PLACEHOLDER hand
//! model, heading at release set to truth by construction (`heading_aligned`). Every hand, IMU, airframe and detector
//! number is PLACEHOLDER.
//! Controls, checked before any detector row (mismatch: VOID, exit code 2): C1 truth reproduces E9-sim; C2 the
//! refactored pre-release path reproduces two session-06 rows of `bin/held_trigger`.
//! Since session 30 (#50) C1 and C2 compute their references at the commit this runs on, with `bin/throw`'s and
//! `bin/held_trigger`'s loops (`murmur_sim::refrows::e9`, `trigger`), not hard-coded.
//! The library compiles this file a second time as `murmur_sim::exp::throw_detect` (session 31, #50): other binaries' controls
//! run its rows, so a change here changes their references too.
use murmur_core::detect::DetectParams;
use murmur_core::estimator::{HeldTrigger, MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

pub fn target(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.5) }
pub fn none(_t: f32) -> V3 { V3::ZERO }

pub const N: usize = 300;
pub const DELAYS: [f32; 3] = [0.05, 0.10, 0.15];
pub const GYRO_NOISE: f32 = 0.05; // rad/s, PLACEHOLDER
pub const ACCEL_NOISE: f32 = 0.05; // m/s^2, PLACEHOLDER
pub const ACCEL_SEED: u64 = 13; // flight
pub const BIAS_DIR_SEED: u64 = 7;
pub const HAND_DIR_SEED: u64 = 43;
pub const PRE_GYRO_SEED: u64 = 31;
pub const PRE_ACCEL_SEED: u64 = 37;
pub const MOTION_SEED: u64 = 53;
pub const TRUE_BIAS: f32 = 0.2; // rad/s, calibrated away
pub const T_WS: [f32; 3] = [0.15, 0.3, 0.5];
pub const AS: [f32; 4] = [0.25, 0.5, 1.0, 2.0];
pub const OMS: [f32; 2] = [0.0, 4.0];
pub const T_RS: [f32; 2] = [0.0, 0.020];
pub const ARM: f32 = 0.005; // s, PLACEHOLDER: detection to first motor command
pub const BUDGET_MS: usize = 125; // latency + ARM + 20 ms spin-up <= 150 ms
pub const MAX_AFTER: usize = 1000; // samples after release before "missed"

pub fn throw_state(rng: &mut Rng, max_spin: f32, max_speed: f32) -> State {
    let q = Quat { w: rng.gauss(), x: rng.gauss(), y: rng.gauss(), z: rng.gauss() }.normalized();
    let dir = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let w = dir * (max_spin * (0.5 + 0.5 * (rng.gauss() / 3.0).abs().min(1.0)));
    let vd = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let v = vd * (max_speed * ((rng.gauss() / 3.0).abs().min(1.0)));
    State { p: V3::new(0.0, 0.0, 2.0), v, q, w, thrust: [0.0; 4] }
}
pub fn copy(s: &State) -> State {
    State { p: s.p, v: s.v, q: s.q, w: s.w, thrust: s.thrust }
}
pub fn unit(rng: &mut Rng) -> V3 {
    V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized()
}
pub fn horizontal(rng: &mut Rng) -> V3 {
    V3::new(rng.gauss(), rng.gauss(), 0.0).normalized()
}
pub fn pct_f(v: &[f32], p: usize) -> f32 {
    let mut v = v.to_vec();
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v[(v.len() * p / 100).min(v.len() - 1)]
}
pub fn pct_u(v: &[usize], p: usize) -> usize {
    let mut v = v.to_vec();
    v.sort();
    v[(v.len() * p / 100).min(v.len() - 1)]
}
pub fn fly(qp: &QuadParams, s0: State, delay: f32, att: Attitude) -> (bool, bool) {
    let sc = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: GYRO_NOISE, seed: 11 };
    let (r, _) = simulate(qp, &sc, s0, delay, true, att);
    let crashed = r.min_z() < 0.05;
    (!crashed && r.rms(6.0, 8.0) < 0.10, crashed)
}
pub fn imu(bias: V3, seed: u64) -> ImuParams {
    ImuParams { gyro_bias: bias, accel_noise: ACCEL_NOISE, accel_seed: seed }
}
pub fn d1() -> DetectParams {
    DetectParams::default()
}
pub fn d1_50() -> DetectParams {
    DetectParams { samples: 50, ..DetectParams::default() }
}

/// One throw's draws, in session 06's order.
pub struct Draw {
    pub s0: State,
    pub bdir: V3,
    pub wind: HandParams,
    pub pp: PreReleaseParams,
}
pub fn draws(t_w: f32, swing: f32, wobble: f32) -> Vec<Draw> {
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut hrng = Rng::new(HAND_DIR_SEED);
    let mut mrng = Rng::new(MOTION_SEED);
    (0..N)
        .map(|_| {
            let s0 = throw_state(&mut rng, 8.0, 3.0);
            let bdir = unit(&mut brng);
            let (swing_dir, wobble_axis) = (unit(&mut hrng), unit(&mut hrng));
            let (pickup_axis, tremor_axis, tremor_dir, sway_dir) = (unit(&mut mrng), unit(&mut mrng), unit(&mut mrng), horizontal(&mut mrng));
            let wind = HandParams { duration: t_w, swing, wobble, swing_dir, wobble_axis };
            let pp = PreReleaseParams {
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
                pickup_axis,
                tremor_axis,
                tremor_dir,
                sway_dir,
            };
            Draw { s0, bdir, wind, pp }
        })
        .collect()
}

pub fn pre(path: &PreReleasePath, bdir: V3, dets: &mut [DetectTrace]) -> PreReleaseOutcome {
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    let i = imu(bdir * TRUE_BIAS, PRE_ACCEL_SEED);
    prerelease_detect(path, &i, GYRO_NOISE, PRE_GYRO_SEED, g, HeldTrigger::new(pol), PreReleaseRun::default(), dets)
}

/// C2: session 06's condition through the new path, flown on the timer without heading alignment.
pub fn c2(qp: &QuadParams, swing: f32) -> ([String; 3], [usize; 3], [usize; 3]) {
    let pol = ThrowAccelPolicy::default();
    let (mut tilt, mut ok, mut crash) = (Vec::new(), [0usize; 3], [0usize; 3]);
    for d in draws(0.5, swing, 4.0) {
        let path = release_ramp_path(&d.pp, &d.wind, 0.0, d.s0.q, d.s0.w, d.s0.v);
        let mut dets = [DetectTrace::new(d1())];
        let r = pre(&path, d.bdir, &mut dets);
        tilt.push(r.tilt_err);
        let Some(resid) = r.residual else { continue };
        for (i, &dl) in DELAYS.iter().enumerate() {
            let att = Attitude::EstimatedFromState { imu: imu(resid, ACCEL_SEED), policy: pol, start: r.est };
            let (good, crashed) = fly(qp, copy(&d.s0), dl, att);
            ok[i] += good as usize;
            crash[i] += crashed as usize;
        }
    }
    let f = |x: f32| format!("{x:.3}");
    ([f(pct_f(&tilt, 50)), f(pct_f(&tilt, 95)), f(tilt.iter().cloned().fold(0.0, f32::max))], ok, crash)
}

#[derive(Default, Clone)]
pub struct DetOut {
    pub early: usize,
    pub near: usize,
    pub missed: usize,
    pub lat_ms: Vec<usize>,
}
#[derive(Default, Clone)]
pub struct ThrowOut {
    pub accepted: usize,
    pub d: [DetOut; 2],
    pub ok: usize,
    pub crash: usize,
    pub tilt: Vec<f32>,
}

/// (a) and (c) for one throw condition: both detectors on the same pre-release; D1 alone drives the flight.
pub fn throw_cond(qp: &QuadParams, t_w: f32, swing: f32, wobble: f32, t_r: f32) -> ThrowOut {
    let pol = ThrowAccelPolicy::default();
    let mut o = ThrowOut::default();
    for d in draws(t_w, swing, wobble) {
        let path = release_ramp_path(&d.pp, &d.wind, t_r, d.s0.q, d.s0.w, d.s0.v);
        let mut dets = [DetectTrace::new(d1()), DetectTrace::new(d1_50())];
        let r = pre(&path, d.bdir, &mut dets);
        o.tilt.push(r.tilt_err);
        let accepted = r.residual.is_some();
        o.accepted += accepted as usize;
        let (s_al, _) = heading_aligned(&d.s0, r.est.q());
        let mut d1_lat = None;
        for (i, t) in dets.iter_mut().enumerate() {
            if t.fired_at.is_some() {
                o.d[i].early += 1;
                continue;
            }
            if t.max_run * 2 >= t.det.p.samples {
                o.d[i].near += 1;
            }
            let lat = if accepted { detect_after_release(qp, &s_al, t, ACCEL_NOISE, ACCEL_SEED, MAX_AFTER) } else { None };
            match lat {
                Some(k) => o.d[i].lat_ms.push(k + 1),
                None => o.d[i].missed += 1,
            }
            if i == 0 {
                d1_lat = lat;
            }
        }
        // (c): an early fire, a missed release or a refused calibration is a failed throw.
        if let (Some(k), Some(resid)) = (d1_lat, r.residual) {
            let att = Attitude::EstimatedFromState { imu: imu(resid, ACCEL_SEED), policy: pol, start: r.est };
            let (good, crashed) = fly(qp, s_al, (k + 1) as f32 * 0.001 + ARM, att);
            o.ok += good as usize;
            o.crash += crashed as usize;
        }
    }
    o
}

#[derive(Clone, Copy)]
pub enum NoRel {
    Pump { t_w: f32, swing: f32, wobble: f32 },
    Carry,
    SetDown(f32),
}
#[derive(Default, Clone, Copy)]
pub struct NoRelOut {
    pub fired: [usize; 2],
    pub near: [usize; 2],
    pub max_run: [u32; 2],
}
pub fn norel_cond(c: NoRel) -> NoRelOut {
    let (t_w, swing, wobble) = match c {
        NoRel::Pump { t_w, swing, wobble } => (t_w, swing, wobble),
        _ => (0.5, 0.25, 4.0),
    };
    let mut o = NoRelOut::default();
    for d in draws(t_w, swing, wobble) {
        let (q0, w0, v0) = (d.s0.q, d.s0.w, d.s0.v);
        let path = match c {
            NoRel::Pump { .. } => pump_fake_path(&d.pp, &d.wind, q0, w0, v0, 1.0),
            NoRel::Carry => {
                let pp = PreReleaseParams { hold: 10.0, sway: 0.25, sway_hz: 2.0, sway_dir: V3::new(0.0, 0.0, 1.0), ..d.pp };
                hold_only_path(&pp, &d.wind, q0, w0, v0)
            }
            NoRel::SetDown(a_d) => set_down_path(&d.pp, &d.wind, q0, w0, v0, a_d, 0.6, 1.0),
        };
        let mut dets = [DetectTrace::new(d1()), DetectTrace::new(d1_50())];
        pre(&path, d.bdir, &mut dets);
        for (i, t) in dets.iter().enumerate() {
            o.max_run[i] = o.max_run[i].max(t.max_run);
            if t.fired_at.is_some() {
                o.fired[i] += 1;
            } else if t.max_run * 2 >= t.det.p.samples {
                o.near[i] += 1;
            }
        }
    }
    o
}

/// The grid's conditions and outcomes: throw conditions, their outcomes, no-release conditions (label, kind, main), theirs.
pub type Grid = (Vec<(f32, f32, f32, f32)>, Vec<ThrowOut>, Vec<(String, NoRel, bool)>, Vec<NoRelOut>);
/// The 48 throw and 27 + 2 no-release conditions: main's condition lists and their parallel run, moved out of `main` unchanged in session 31 (#50) so that `murmur_sim::refrows` runs the grid main prints.
pub fn grid(qp: &QuadParams) -> Grid {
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
    (tconds, touts, nconds, nouts)
}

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

    let (tconds, touts, nconds, nouts) = grid(&qp);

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
