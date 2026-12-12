//! E9-sim-hand: release tilt error from a PLACEHOLDER hand wind-up, and the throw end to end from the estimator
//! state it leaves. Registered in docs/EXPERIMENTS.md (commit d3ab269) before this binary existed.
//! Domains: release error is IMU-model sim, PLACEHOLDER hand model; end to end is estimated-attitude, ideal-position
//! sim, PLACEHOLDER hand model. Every hand, IMU and airframe parameter is PLACEHOLDER.
//! Controls run first; either mismatch voids the run (exit code 2) before any hand row prints: truth must
//! reproduce E9-sim and the start-from-state path, given an untouched estimator, must reproduce E9-sim-est2. Since
//! session 30 (#50) both references are computed at the commit this runs on, by `bin/throw`'s and `bin/throw_est2`'s
//! loops (`murmur_sim::refrows::e9`, `est2_policy`), not hard-coded, so a controller change that moves them does not
//! VOID this run; a harness here that drifts still does.
//! The library compiles this file a second time as `murmur_sim::exp::hand_throw` (session 31, #50): other binaries' controls
//! run its rows, so a change here changes their references too.
use murmur_core::estimator::{Mahony, MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

pub fn target(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.5) }
pub fn none(_t: f32) -> V3 { V3::ZERO }

pub const N: usize = 300;
pub const DELAYS: [f32; 3] = [0.05, 0.10, 0.15];
pub const BIASES: [f32; 2] = [0.0, 0.05];
pub const DURATIONS: [f32; 3] = [0.15, 0.30, 0.50]; // s, PLACEHOLDER
pub const SWINGS: [f32; 4] = [0.25, 0.5, 1.0, 2.0]; // g, PLACEHOLDER
pub const WOBBLES: [f32; 2] = [0.0, 4.0]; // rad/s, PLACEHOLDER
pub const GYRO_NOISE: f32 = 0.05; // rad/s, PLACEHOLDER (flight and hand)
pub const ACCEL_NOISE: f32 = 0.05; // m/s^2, PLACEHOLDER
pub const ACCEL_SEED: u64 = 13; // flight
pub const BIAS_DIR_SEED: u64 = 7;
pub const HAND_DIR_SEED: u64 = 43;
pub const HAND_GYRO_SEED: u64 = 31;
pub const HAND_ACCEL_SEED: u64 = 37;

/// The E9-sim initial-condition draw, in E9-sim's order (`bin/throw.rs`, copied unchanged from `bin/throw_est2`).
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

pub fn pct(v: &[f32], p: usize) -> f32 {
    let mut v = v.to_vec();
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v[(v.len() * p / 100).min(v.len() - 1)]
}
pub fn max(v: &[f32]) -> f32 {
    v.iter().cloned().fold(0.0, f32::max)
}

/// One throw of the E9-sim protocol with the given attitude; (success, crash).
pub fn fly(qp: &QuadParams, s0: State, delay: f32, att: Attitude) -> (bool, bool) {
    let sc = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: GYRO_NOISE, seed: 11 };
    let (r, _) = simulate(qp, &sc, s0, delay, true, att);
    let crashed = r.min_z() < 0.05;
    (!crashed && r.rms(6.0, 8.0) < 0.10, crashed)
}

pub fn imu(bias: V3, seed: u64) -> ImuParams {
    ImuParams { gyro_bias: bias, accel_noise: ACCEL_NOISE, accel_seed: seed }
}

/// Control rows: ok and crash per delay, for `att(state, bias dir)`.
pub fn control(qp: &QuadParams, att: &(dyn Fn(&State, V3) -> Attitude + Sync)) -> ([usize; 3], [usize; 3]) {
    let (mut ok, mut crash) = ([0usize; 3], [0usize; 3]);
    std::thread::scope(|sc| {
        let hs: Vec<_> = DELAYS
            .iter()
            .map(|&d| {
                sc.spawn(move || {
                    let mut rng = Rng::new(42);
                    let mut brng = Rng::new(BIAS_DIR_SEED);
                    let (mut o, mut c) = (0, 0);
                    for _ in 0..N {
                        let s0 = throw_state(&mut rng, 8.0, 3.0);
                        let bdir = unit(&mut brng);
                        let a = att(&s0, bdir);
                        let (good, crashed) = fly(qp, s0, d, a);
                        o += good as usize;
                        c += crashed as usize;
                    }
                    (o, c)
                })
            })
            .collect();
        for (i, h) in hs.into_iter().enumerate() {
            (ok[i], crash[i]) = h.join().unwrap();
        }
    });
    (ok, crash)
}

pub struct Cond {
    pub b: f32,
    pub tw: f32,
    pub a: f32,
    pub om: f32,
}
#[derive(Default)]
pub struct Out {
    /// Release tilt error per policy (gate, held, freeze), rad.
    pub tilt: [Vec<f32>; 3],
    pub bias: [Vec<f32>; 3],
    pub admit: [f32; 3],
    /// End to end: ok and crash per delay, for gate and held.
    pub ok: [[usize; 3]; 2],
    pub crash: [[usize; 3]; 2],
}

pub fn run_cond(qp: &QuadParams, c: &Cond) -> Out {
    let g = MahonyGains::default();
    let pol = ThrowAccelPolicy::default();
    let pols = [HandPolicy::Magnitude, HandPolicy::Held(pol), HandPolicy::Freeze];
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut hrng = Rng::new(HAND_DIR_SEED);
    let mut o = Out::default();
    for _ in 0..N {
        let s0 = throw_state(&mut rng, 8.0, 3.0);
        let bias = unit(&mut brng) * c.b;
        let swing_dir = unit(&mut hrng);
        let wobble_axis = unit(&mut hrng);
        let h = HandParams { duration: c.tw, swing: c.a, wobble: c.om, swing_dir, wobble_axis };
        let path = hand_path(&h, s0.q, s0.w, s0.v);
        let mut starts: [Option<Mahony>; 2] = [None, None];
        for (j, p) in pols.iter().enumerate() {
            let r = hand_phase(&path, &imu(bias, HAND_ACCEL_SEED), GYRO_NOISE, HAND_GYRO_SEED, g, *p);
            o.tilt[j].push(r.tilt_err);
            o.bias[j].push(r.bias_err);
            o.admit[j] += r.admit_frac / N as f32;
            if j < 2 {
                starts[j] = Some(r.est);
            }
        }
        for (j, st) in starts.iter().enumerate() {
            for (i, &d) in DELAYS.iter().enumerate() {
                let att = Attitude::EstimatedFromState { imu: imu(bias, ACCEL_SEED), policy: pol, start: st.unwrap() };
                let (good, crashed) = fly(qp, copy(&s0), d, att);
                o.ok[j][i] += good as usize;
                o.crash[j][i] += crashed as usize;
            }
        }
    }
    o
}

fn main() {
    let qp = QuadParams::micro45();
    let g = MahonyGains::default();
    let pol = ThrowAccelPolicy::default();
    println!(
        "E9-sim-hand | domain: release error IMU-model sim, PLACEHOLDER hand model; end to end estimated-attitude, \
         ideal-position sim, PLACEHOLDER hand model | {}",
        provenance::line()
    );
    println!(
        "params: QuadParams::micro45 (PLACEHOLDER) mass {} kg, max motor thrust {:.4} N, motor tau {} s | {g:?} | {pol:?}",
        qp.af.mass, qp.geom.max_thrust, qp.motor_tau
    );
    println!(
        "IMU (PLACEHOLDER): gyro noise {GYRO_NOISE} rad/s, accel noise {ACCEL_NOISE} m/s^2; flight seeds gyro 11 accel \
         {ACCEL_SEED}; hand seeds gyro {HAND_GYRO_SEED} accel {HAND_ACCEL_SEED}; bias dir seed {BIAS_DIR_SEED}, |bias| = b"
    );
    println!(
        "hand (PLACEHOLDER): T_w {DURATIONS:?} s, swing A {SWINGS:?} g, wobble {WOBBLES:?} rad/s, directions seed \
         {HAND_DIR_SEED}; estimator true at wind-up start, bias estimate 0"
    );
    println!("throws: n={N}, IC seed 42, spin <= 8 rad/s, speed <= 3 m/s, release 2.0 m, setpoint z 1.5 m, 8 s, delays {DELAYS:?} s");

    let mut void = Vec::new();
    let (ok, crash) = control(&qp, &|_, _| Attitude::Truth);
    let (want_ok, want_crash) = refrows::row3(|d| refrows::e9(&qp, d));
    println!("control truth: ok {ok:?} crash {crash:?} (E9-sim {want_ok:?} {want_crash:?})");
    if ok != want_ok || crash != want_crash {
        void.push("truth".to_string());
    }
    for &b in BIASES.iter() {
        let (ok, crash) = control(&qp, &|s, dir| Attitude::EstimatedFromState {
            imu: imu(dir * b, ACCEL_SEED),
            policy: pol,
            start: Mahony::new(g, s.q),
        });
        let (want_ok, want_crash) = refrows::row3(|d| refrows::est2_policy(&qp, g, pol, b, d));
        println!("control from-state b={b}: ok {ok:?} crash {crash:?} (E9-sim-est2 {want_ok:?} {want_crash:?})");
        if ok != want_ok || crash != want_crash {
            void.push(format!("from-state b={b}"));
        }
    }
    if !void.is_empty() {
        // Before any hand row runs: a void run shows no E9-sim-hand numbers.
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }
    println!("controls: truth reproduces E9-sim, from-state reproduces E9-sim-est2 (b = 0, 0.05), ok and crash");

    let mut conds = Vec::new();
    for &b in &BIASES {
        for &tw in &DURATIONS {
            for &a in &SWINGS {
                for &om in &WOBBLES {
                    conds.push(Cond { b, tw, a, om });
                }
            }
        }
    }
    let outs: Vec<Out> = std::thread::scope(|sc| {
        let hs: Vec<_> = conds.iter().map(|c| sc.spawn(|| run_cond(&qp, c))).collect();
        hs.into_iter().map(|h| h.join().unwrap()).collect()
    });

    println!(
        "{:>4} {:>4} {:>4} {:>3} | {:>5} {:>5} {:>5} {:>5} {:>4} | {:>5} {:>5} {:>5} {:>5} {:>4} | {:>5} {:>5} | {:>11} | {:>11} {:>8}",
        "b", "T_w", "A", "Om", "g_p50", "g_p95", "g_max", "gb95", "g_ad", "h_p50", "h_p95", "h_max", "hb95", "h_ad", "f_p95",
        "f_max", "gate ok", "held ok", "held cr"
    );
    let (mut pass_a, mut pass_b_rel, mut pass_b_e2e) = (true, true, true);
    let mut worst = [0.0f32; 3];
    for (c, o) in conds.iter().zip(&outs) {
        let p95: Vec<f32> = (0..3).map(|j| pct(&o.tilt[j], 95)).collect();
        for j in 0..3 {
            worst[j] = worst[j].max(p95[j]);
        }
        pass_a &= p95[0] <= 0.20;
        pass_b_rel &= p95[1] <= 0.20;
        pass_b_e2e &= o.ok[1].iter().all(|&k| (k as f32) >= 0.95 * N as f32);
        println!(
            "{:>4} {:>4} {:>4} {:>3} | {:>5.3} {:>5.3} {:>5.3} {:>5.3} {:>4.2} | {:>5.3} {:>5.3} {:>5.3} {:>5.3} {:>4.2} | {:>5.3} {:>5.3} | {:>3} {:>3} {:>3} | {:>3} {:>3} {:>3} {:>2} {:>2} {:>2}",
            c.b, c.tw, c.a, c.om,
            pct(&o.tilt[0], 50), p95[0], max(&o.tilt[0]), pct(&o.bias[0], 95), o.admit[0],
            pct(&o.tilt[1], 50), p95[1], max(&o.tilt[1]), pct(&o.bias[1], 95), o.admit[1],
            p95[2], max(&o.tilt[2]),
            o.ok[0][0], o.ok[0][1], o.ok[0][2], o.ok[1][0], o.ok[1][1], o.ok[1][2], o.crash[1][0], o.crash[1][1], o.crash[1][2]
        );
    }
    println!("columns: g_/h_/f_ = hand phase with magnitude gate / held policy / freeze; p50/p95/max = release tilt error rad;");
    println!("         gb95/hb95 = p95 |bias estimate - true bias| at release rad/s; _ad = mean fraction of wind-up steps accel used;");
    println!("         gate ok / held ok = throw successes of 300 at 50/100/150 ms from that release state; held cr = crashes");
    println!("worst release p95: gate {:.3} held {:.3} freeze {:.3} rad", worst[0], worst[1], worst[2]);
    println!(
        "registered pass line (a) (release p95 <= 0.20 rad, all 48 conditions, magnitude gate): {}",
        if pass_a { "PASS" } else { "FAIL" }
    );
    println!(
        "registered pass line (b) (held: release p95 <= 0.20 rad AND >= 95% at 50/100/150 ms, all 48 conditions): {} \
         (release {}, end to end {})",
        if pass_b_rel && pass_b_e2e { "PASS" } else { "FAIL" },
        if pass_b_rel { "pass" } else { "fail" },
        if pass_b_e2e { "pass" } else { "fail" }
    );
}
