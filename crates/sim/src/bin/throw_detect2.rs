//! E9-sim-detect2: D2, D1's magnitude run plus a torque-free gyro check (`murmur_core::detect::TorqueFreeDetector`),
//! in place of D1. Registered in docs/EXPERIMENTS.md (commit cc5be9a) before this binary existed.
//! Domain: (a), (b) IMU-model sim, PLACEHOLDER hand model; (c) estimated-attitude, ideal-position sim, PLACEHOLDER hand
//! model, heading at release set to truth by construction (`heading_aligned`). Every hand, IMU, airframe and detector
//! number is PLACEHOLDER.
//! Controls (mismatch: VOID, exit code 2, before any D2 row): C1 truth reproduces E9-sim; C2 two session-06 rows; D1, on
//! the same sequences, reproduces session 08's E9-sim-detect totals.
//! Since session 30 (#50) C1 and C2 compute their references at the commit this runs on, with `bin/throw`'s and
//! `bin/held_trigger`'s loops (`murmur_sim::refrows::e9`, `trigger`), not hard-coded. Since session 31 (#50) D1 is computed too, by
//! `bin/throw_detect`'s harness (`murmur_sim::refrows::detect_d1`).
//! The library compiles this file a second time as `murmur_sim::exp::throw_detect2` (session 31, #50): other binaries' controls
//! run its rows, so a change here changes their references too.
use murmur_core::detect::{DetectParams, TorqueParams};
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
pub const POST_GYRO_SEED: u64 = 71; // D2's gyro after release
pub const LEVER_SEED: u64 = 73;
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
pub const BUDGET_MS: usize = 125;
pub const MAX_AFTER: usize = 1000;
pub const LEVERS_MM: [f32; 2] = [10.0, 30.0];
pub const LATE_FRAC: f32 = 0.2; // spin-up in the last 0.1 s of a 0.5 s wind-up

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
pub fn lat_str(v: &[usize]) -> String {
    if v.is_empty() { "-".to_string() } else { format!("{}/{}/{}", pct_u(v, 50), pct_u(v, 95), v.iter().max().unwrap()) }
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
/// D2 and its inertia stress variants: (label, detector inertia).
pub fn d2_variants() -> [(&'static str, TorqueParams); 4] {
    let t = TorqueParams::default();
    let j = t.inertia;
    [
        ("D2", t),
        ("Izz x0.9", TorqueParams { inertia: V3::new(j.x, j.y, j.z * 0.9), ..t }),
        ("Izz x1.1", TorqueParams { inertia: V3::new(j.x, j.y, j.z * 1.1), ..t }),
        ("J iso", TorqueParams { inertia: V3::new(j.x, j.x, j.x), ..t }),
    ]
}
pub fn d2_traces() -> Vec<Detect2Trace> {
    d2_variants().iter().map(|&(_, t)| Detect2Trace::new(d1(), t)).collect()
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

pub fn pre(path: &PreReleasePath, bdir: V3, dets: &mut [DetectTrace], dets2: &mut [Detect2Trace]) -> PreReleaseOutcome {
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    let i = imu(bdir * TRUE_BIAS, PRE_ACCEL_SEED);
    prerelease_detect2(path, &i, GYRO_NOISE, PRE_GYRO_SEED, g, HeldTrigger::new(pol), PreReleaseRun::default(), dets, dets2)
}

/// C2: session 06's condition through the pre-release path, flown on the timer without heading alignment.
pub fn c2(qp: &QuadParams, swing: f32) -> ([String; 3], [usize; 3], [usize; 3]) {
    let pol = ThrowAccelPolicy::default();
    let (mut tilt, mut ok, mut crash) = (Vec::new(), [0usize; 3], [0usize; 3]);
    for d in draws(0.5, swing, 4.0) {
        let path = release_ramp_path(&d.pp, &d.wind, 0.0, d.s0.q, d.s0.w, d.s0.v);
        let r = pre(&path, d.bdir, &mut [], &mut []);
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
/// Lever-arm outcome: D1, D2, and how many D1 / D2 latencies differ from r = 0's.
pub type LeverOut = (DetOut, DetOut, usize, usize);
#[derive(Default, Clone)]
pub struct ThrowOut {
    pub accepted: usize,
    pub d1: DetOut,
    pub d2: Vec<DetOut>, // per d2_variants()
    /// D2 throws (detected by both) whose latency differs from D1's.
    pub lat_diff: usize,
    /// Lever arm rows, per LEVERS_MM: (D1, D2) post-release outcomes, and the count whose latency differs from r = 0's.
    pub lever: Vec<LeverOut>,
    pub c1: (usize, usize), // D1 flight ok, crash (control)
    pub c2: (usize, usize), // D2 flight ok, crash
    pub tilt: Vec<f32>,
}

/// D2's post-release run for one detector state (a copy is consumed).
pub fn post_d2(qp: &QuadParams, s: &State, mut t: Detect2Trace, resid: V3, lever: V3) -> Option<usize> {
    free_flight_imu(qp, s, ACCEL_NOISE, ACCEL_SEED, lever, resid, GYRO_NOISE, POST_GYRO_SEED, MAX_AFTER, |a, g| t.det.update(true, a, g))
}
pub fn post_d1(qp: &QuadParams, s: &State, mut t: DetectTrace, lever: V3) -> Option<usize> {
    free_flight_imu(qp, s, ACCEL_NOISE, ACCEL_SEED, lever, V3::ZERO, GYRO_NOISE, POST_GYRO_SEED, MAX_AFTER, |a, _| t.det.update(true, a))
}
pub fn record(o: &mut DetOut, lat: Option<usize>) {
    match lat {
        Some(k) => o.lat_ms.push(k + 1),
        None => o.missed += 1,
    }
}

/// (a) and (c) for one throw condition. D1 (control, session 08's post-release function) and every D2 variant see the same
/// pre-release; D1 and D2 each drive their own flight. `late`: the late spin-up stress path instead of the ramp path.
pub fn throw_cond(qp: &QuadParams, t_w: f32, swing: f32, wobble: f32, t_r: f32, late: bool) -> ThrowOut {
    let pol = ThrowAccelPolicy::default();
    let nv = d2_variants().len();
    let mut o = ThrowOut { d2: vec![DetOut::default(); nv], lever: vec![Default::default(); LEVERS_MM.len()], ..Default::default() };
    let mut lrng = Rng::new(LEVER_SEED);
    for d in draws(t_w, swing, wobble) {
        let ldir = unit(&mut lrng);
        let path = if late {
            late_spin_path(&d.pp, &d.wind, d.s0.q, d.s0.w, d.s0.v, LATE_FRAC)
        } else {
            release_ramp_path(&d.pp, &d.wind, t_r, d.s0.q, d.s0.w, d.s0.v)
        };
        let mut dets = [DetectTrace::new(d1())];
        let mut dets2 = d2_traces();
        let r = pre(&path, d.bdir, &mut dets, &mut dets2);
        o.tilt.push(r.tilt_err);
        let accepted = r.residual.is_some();
        o.accepted += accepted as usize;
        let resid = r.residual.unwrap_or(V3::ZERO);
        let (s_al, _) = heading_aligned(&d.s0, r.est.q());
        // D1, exactly as session 08.
        let t1 = &mut dets[0];
        let d1_pre = *t1;
        let mut d1_lat = None;
        if t1.fired_at.is_some() {
            o.d1.early += 1;
        } else {
            if t1.max_run * 2 >= t1.det.p.samples {
                o.d1.near += 1;
            }
            d1_lat = if accepted { detect_after_release(qp, &s_al, t1, ACCEL_NOISE, ACCEL_SEED, MAX_AFTER) } else { None };
            record(&mut o.d1, d1_lat);
        }
        let mut d2_lat = None;
        for (i, t) in dets2.iter().enumerate() {
            if t.fired_at.is_some() {
                o.d2[i].early += 1;
                continue;
            }
            if t.max_run * 2 >= t.det.mag.samples {
                o.d2[i].near += 1;
            }
            let lat = if accepted { post_d2(qp, &s_al, *t, resid, V3::ZERO) } else { None };
            record(&mut o.d2[i], lat);
            if i == 0 {
                d2_lat = lat;
                if let (Some(a), Some(b)) = (d1_lat, lat) {
                    o.lat_diff += (a != b) as usize;
                }
                // Lever arm (stress, after release only), D1 and D2 from their pre-release states.
                if accepted && d1_pre.fired_at.is_none() {
                    for (li, &mm) in LEVERS_MM.iter().enumerate() {
                        let lever = ldir * (mm * 0.001);
                        let (l1, l2) = (post_d1(qp, &s_al, d1_pre, lever), post_d2(qp, &s_al, *t, resid, lever));
                        let e = &mut o.lever[li];
                        record(&mut e.0, l1);
                        record(&mut e.1, l2);
                        e.2 += (l1 != d1_lat) as usize;
                        e.3 += (l2 != lat) as usize;
                    }
                }
            }
        }
        if late {
            continue; // stress: no flights
        }
        // (c): an early fire, a missed release or a refused calibration is a failed throw.
        for (lat, out) in [(d1_lat, &mut o.c1), (d2_lat, &mut o.c2)] {
            if let (Some(k), Some(resid)) = (lat, r.residual) {
                let att = Attitude::EstimatedFromState { imu: imu(resid, ACCEL_SEED), policy: pol, start: r.est };
                let (good, crashed) = fly(qp, copy(&s_al), (k + 1) as f32 * 0.001 + ARM, att);
                out.0 += good as usize;
                out.1 += crashed as usize;
            }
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
#[derive(Default, Clone)]
pub struct NoRelOut {
    /// D1 then each D2 variant: fired, near, max_run.
    pub fired: Vec<usize>,
    pub near: Vec<usize>,
    pub max_run: Vec<u32>,
}
pub fn norel_cond(c: NoRel) -> NoRelOut {
    let (t_w, swing, wobble) = match c {
        NoRel::Pump { t_w, swing, wobble } => (t_w, swing, wobble),
        _ => (0.5, 0.25, 4.0),
    };
    let n = 1 + d2_variants().len();
    let mut o = NoRelOut { fired: vec![0; n], near: vec![0; n], max_run: vec![0; n] };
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
        let mut dets = [DetectTrace::new(d1())];
        let mut dets2 = d2_traces();
        pre(&path, d.bdir, &mut dets, &mut dets2);
        let traces = std::iter::once((dets[0].fired_at, dets[0].max_run, dets[0].det.p.samples))
            .chain(dets2.iter().map(|t| (t.fired_at, t.max_run, t.det.mag.samples)));
        for (i, (fired_at, max_run, samples)) in traces.enumerate() {
            o.max_run[i] = o.max_run[i].max(max_run);
            if fired_at.is_some() {
                o.fired[i] += 1;
            } else if max_run * 2 >= samples {
                o.near[i] += 1;
            }
        }
    }
    o
}

/// The grid's conditions and outcomes: throw conditions, their outcomes, no-release conditions (label, kind, main), theirs.
pub type Grid = (Vec<(f32, f32, f32, f32, bool)>, Vec<ThrowOut>, Vec<(String, NoRel, bool)>, Vec<NoRelOut>);
/// The 48 + 1 throw and 27 + 2 no-release conditions: main's condition lists and their parallel run, moved out of `main` unchanged in session 31 (#50) so that `murmur_sim::refrows` runs the grid main prints.
pub fn grid(qp: &QuadParams) -> Grid {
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
    (tconds, touts, nconds, nouts)
}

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

    let (tconds, touts, nconds, nouts) = grid(&qp);
    let main_t: Vec<_> = tconds.iter().zip(&touts).filter(|((.., late), _)| !late).collect();

    // D1 control, before any D2 row. Its reference is E9-sim-detect's D1, run by `bin/throw_detect`'s harness at this commit
    // (session 31, #50; until then pinned here).
    let r1 = refrows::detect_d1();
    let b1: usize = nconds.iter().zip(&nouts).filter(|((_, _, m), _)| *m).map(|(_, o)| o.fired[0]).sum();
    let n1: usize = nconds.iter().zip(&nouts).filter(|((_, _, m), _)| *m).map(|(_, o)| o.near[0]).sum();
    let e1: usize = main_t.iter().map(|(_, o)| o.d1.early).sum();
    let lat1: Vec<usize> = main_t.iter().flat_map(|(_, o)| o.d1.lat_ms.iter().copied()).collect();
    let l1 = (pct_u(&lat1, 50), pct_u(&lat1, 95), *lat1.iter().max().unwrap(), lat1.len());
    let c1 = (main_t.iter().map(|(_, o)| o.c1.0).sum::<usize>(), main_t.iter().map(|(_, o)| o.c1.0).min().unwrap(), main_t.iter().map(|(_, o)| o.c1.1).sum::<usize>());
    println!(
        "control D1: false {b1} early {e1} near(no-release) {n1}; latency p50/p95/max/n {l1:?}; (c) sum ok / lowest / sum crash {c1:?} \
         (session 08: {} {} {}; {:?}; {:?})",
        r1.false_trig, r1.early, r1.near, r1.lat, r1.c
    );
    if b1 != r1.false_trig || e1 != r1.early || n1 != r1.near || l1 != r1.lat || c1 != r1.c {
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
