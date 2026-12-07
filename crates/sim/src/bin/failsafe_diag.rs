//! DIAGNOSTIC, not registered: #71 (a), session 26 (forecast a1464b5, docs/sessions/26.md, written before this code).
//! How often `failsafe::evaluate` returns Land or Kill in the four throw experiments `refrows` rebuilds: E9-sim,
//! E9-sim-est's gate rows, E9-sim-est2's policy rows and E9-sim-est3, on their full grids. It counts before arming,
//! armed inside the throw window (t < arming + 2 s) and after it. Counts only: the loops do not act on Land, and
//! counting changes no run. Domain: ideal-state sim (E9-sim), estimated-attitude, ideal-position sim (the rest); every
//! parameter PLACEHOLDER.
//!
//! Controls, before any row (exit 2, no rows):
//! - K1: each condition's ok and crash counts equal `refrows`' at this commit (this file's loop is a copy).
//! - K2: they equal the record's constants (`bin/throw_est2`, `bin/throw_est3`, copied below).
//! - K3: the counter sees a Kill after the window in a run built to have one, and nothing in a level hover.
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::refrows::{self, Counts};
use murmur_sim::*;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

const N: usize = 300;
const DELAYS: [f32; 5] = [0.05, 0.10, 0.15, 0.20, 0.30];
const BIASES: [f32; 4] = [0.0, 0.01, 0.05, 0.2];
const BIASES3: [f32; 3] = [0.0, 0.01, 0.05];
const E0S: [f32; 7] = [0.0, 0.05, 0.10, 0.15, 0.20, 0.30, 0.50];
const ACCEL_NOISE: f32 = 0.05; // m/s^2, PLACEHOLDER (as refrows)
const ACCEL_SEED: u64 = 13;
const BIAS_DIR_SEED: u64 = 7;
const AXIS_SEED: u64 = 17;
// The record, copied from `bin/throw_est2` (E9-sim, E9-sim-est) and `bin/throw_est3` (E9-sim-est2, b = 0-0.05).
const E9_OK: [usize; 5] = [299, 298, 293, 283, 201];
const E9_CRASH: [usize; 5] = [1, 2, 7, 17, 99];
const EST_OK: [[usize; 5]; 4] =
    [[294, 289, 280, 268, 189], [294, 290, 280, 268, 189], [294, 291, 277, 268, 189], [140, 132, 127, 123, 80]];
const EST_CRASH: [[usize; 5]; 4] = [[1, 2, 7, 17, 98], [1, 2, 7, 17, 98], [1, 2, 7, 17, 98], [1, 2, 7, 17, 97]];
const EST2_OK: [[usize; 5]; 3] = [[299, 298, 293, 283, 201], [299, 298, 293, 283, 202], [299, 298, 293, 283, 202]];
const EST2_CRASH: [[usize; 5]; 3] = [[1, 2, 7, 17, 99], [1, 2, 7, 17, 98], [1, 2, 7, 17, 98]];

fn target(_t: f32) -> V3 {
    V3::new(0.0, 0.0, 1.5)
}
fn level(_t: f32) -> V3 {
    V3::new(0.0, 0.0, 1.0)
}
fn none(_t: f32) -> V3 {
    V3::ZERO
}
fn scenario() -> Scenario {
    Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 }
}
/// `refrows`' E9-sim draw.
fn throw_state(rng: &mut Rng) -> State {
    let (max_spin, max_speed) = (8.0f32, 3.0f32);
    let q = Quat { w: rng.gauss(), x: rng.gauss(), y: rng.gauss(), z: rng.gauss() }.normalized();
    let dir = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let w = dir * (max_spin * (0.5 + 0.5 * (rng.gauss() / 3.0).abs().min(1.0)));
    let vd = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let v = vd * (max_speed * ((rng.gauss() / 3.0).abs().min(1.0)));
    State { p: V3::new(0.0, 0.0, 2.0), v, q, w, thrust: [0.0; 4] }
}
fn imu(bias: V3) -> ImuParams {
    ImuParams { gyro_bias: bias, accel_noise: ACCEL_NOISE, accel_seed: ACCEL_SEED }
}

#[derive(Clone, Copy, Debug)]
enum Exp {
    E9,
    Gate(f32),
    Pol(f32),
    Est3 { b: f32, e0: f32, pol: bool },
}

#[derive(Clone, Copy, Debug, Default)]
struct Row {
    ok: usize,
    crash: usize,
    /// Throws with at least one such step.
    land_pre: usize,
    land_win: usize,
    kill_pre: usize,
    kill_win: usize,
    /// Throws with a Land or Kill step after the window, by class: ok, unsettled, crash.
    after: [usize; 3],
    /// Steps, summed over the throws.
    land_after_steps: u64,
    kill_after_steps: u64,
    /// FNV-1a over every trace sample's bits and the killed flag, throw by throw (E1-sim-land's C1, session 26).
    fp: u64,
}

fn fnv(h: u64, x: u32) -> u64 {
    (h ^ x as u64).wrapping_mul(0x100_0000_01b3)
}

/// One condition, in `refrows`' draw order: the throw's state, then (estimated rows) the bias direction, then (E9-sim-est3)
/// the error axis.
fn run(qp: &QuadParams, g: MahonyGains, pol: ThrowAccelPolicy, e: Exp, d: f32) -> Row {
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut arng = Rng::new(AXIS_SEED);
    let mut row = Row { fp: 0xcbf2_9ce4_8422_2325, ..Row::default() };
    for _ in 0..N {
        let s0 = throw_state(&mut rng);
        let att = match e {
            Exp::E9 => Attitude::Truth,
            Exp::Gate(b) | Exp::Pol(b) | Exp::Est3 { b, .. } => {
                let bdir = V3::new(brng.gauss(), brng.gauss(), brng.gauss()).normalized();
                match e {
                    Exp::Gate(_) => Attitude::Estimated { imu: imu(bdir * b), gains: g },
                    Exp::Pol(_) => Attitude::EstimatedThrowPolicy { imu: imu(bdir * b), gains: g, policy: pol },
                    Exp::Est3 { e0, pol: p, .. } => {
                        let axis = V3::new(arng.gauss(), arng.gauss(), 0.0);
                        let policy = if p { Some(pol) } else { None };
                        Attitude::EstimatedFrom { imu: imu(bdir * b), gains: g, policy, init_err: tilt_error(axis, e0) }
                    }
                    Exp::E9 => unreachable!(),
                }
            }
        };
        let (r, st) = simulate(qp, &scenario(), s0, d, true, att);
        for x in &r.trace {
            for v in [x.t, x.p.x, x.p.y, x.p.z, x.p_des.x, x.p_des.y, x.p_des.z, x.tilt] {
                row.fp = fnv(row.fp, v.to_bits());
            }
            row.fp = fnv(row.fp, x.sat as u32);
        }
        row.fp = fnv(row.fp, r.killed as u32);
        let crashed = r.min_z() < 0.05;
        let ok = !crashed && r.rms(6.0, 8.0) < 0.10;
        row.crash += crashed as usize;
        row.ok += ok as usize;
        let f = st.failsafe;
        row.land_pre += (f.land_pre > 0) as usize;
        row.land_win += (f.land_win > 0) as usize;
        row.kill_pre += (f.kill_pre > 0) as usize;
        row.kill_win += (f.kill_win > 0) as usize;
        if f.land_after > 0 || f.kill_after > 0 {
            row.after[if crashed { 2 } else if ok { 0 } else { 1 }] += 1;
        }
        row.land_after_steps += f.land_after as u64;
        row.kill_after_steps += f.kill_after as u64;
    }
    row
}

fn reference(qp: &QuadParams, g: MahonyGains, pol: ThrowAccelPolicy, e: Exp, d: f32) -> Counts {
    match e {
        Exp::E9 => refrows::e9(qp, d),
        Exp::Gate(b) => refrows::est_gate(qp, g, b, d),
        Exp::Pol(b) => refrows::est2_policy(qp, g, pol, b, d),
        Exp::Est3 { b, e0, pol: p } => refrows::est3(qp, g, if p { Some(pol) } else { None }, b, e0, d),
    }
}

/// The record's (ok, crash), where `bin/throw_est2` or `bin/throw_est3` holds it as a constant.
fn record(e: Exp, i: usize) -> Option<(usize, usize)> {
    let j = |b: f32, bs: &[f32]| bs.iter().position(|&x| x == b);
    match e {
        Exp::E9 => Some((E9_OK[i], E9_CRASH[i])),
        Exp::Gate(b) => j(b, &BIASES).map(|k| (EST_OK[k][i], EST_CRASH[k][i])),
        Exp::Pol(b) => j(b, &BIASES3).map(|k| (EST2_OK[k][i], EST2_CRASH[k][i])),
        Exp::Est3 { .. } => None,
    }
}

fn name(e: Exp) -> String {
    match e {
        Exp::E9 => "E9-sim truth".into(),
        Exp::Gate(b) => format!("E9-sim-est gate b={b}"),
        Exp::Pol(b) => format!("E9-sim-est2 pol b={b}"),
        Exp::Est3 { b, e0, pol } => format!("E9-sim-est3 {} b={b} e0={e0}", if pol { "pol" } else { "gate" }),
    }
}

/// Every job on every core, results in job order.
fn par<T: Send + Copy + Default>(jobs: &[(Exp, usize)], f: impl Fn(Exp, usize) -> T + Sync) -> Vec<T> {
    let next = AtomicUsize::new(0);
    let out = Mutex::new(vec![T::default(); jobs.len()]);
    let k = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(4);
    std::thread::scope(|s| {
        for _ in 0..k {
            s.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(&(e, di)) = jobs.get(i) else { break };
                let r = f(e, di);
                out.lock().unwrap()[i] = r;
            });
        }
    });
    out.into_inner().unwrap()
}

fn main() {
    let t0 = std::time::Instant::now();
    let (qp, g, pol) = (QuadParams::micro45(), MahonyGains::default(), ThrowAccelPolicy::default());
    println!(
        "DIAGNOSTIC #71 (a), not registered | domain: ideal-state sim (E9-sim), estimated-attitude, ideal-position sim (rest); \
         every parameter PLACEHOLDER | {}",
        provenance::line()
    );
    println!("throws: n={N}, IC seed 42, release 2.0 m, setpoint z 1.5 m, 8 s, throw mode | window: t < arming + 2 s | Limits {:?}", murmur_core::failsafe::Limits::default());
    let mut exps = vec![Exp::E9];
    exps.extend(BIASES.iter().map(|&b| Exp::Gate(b)));
    exps.extend(BIASES.iter().map(|&b| Exp::Pol(b)));
    for &b in &BIASES3 {
        for &e0 in &E0S {
            for p in [true, false] {
                exps.push(Exp::Est3 { b, e0, pol: p });
            }
        }
    }
    let jobs: Vec<(Exp, usize)> = exps.iter().flat_map(|&e| (0..DELAYS.len()).map(move |i| (e, i))).collect();

    // K3 first: it is cheap and it says whether the counter can see anything.
    let flip = State { p: V3::new(0.0, 0.0, 1.0), v: V3::ZERO, q: Quat { w: 0.0, x: 1.0, y: 0.0, z: 0.0 }, w: V3::ZERO, thrust: [0.0; 4] };
    let still = State { p: V3::new(0.0, 0.0, 1.0), v: V3::ZERO, q: Quat::IDENTITY, w: V3::ZERO, thrust: [0.0; 4] };
    let hover = Scenario { duration: 1.0, setpoint: level, yaw: 0.0, disturbance: none, gyro_noise: 0.0, seed: 2601 };
    let (_, kf) = simulate(&qp, &hover, flip, 0.0, false, Attitude::Truth);
    let (_, ks) = simulate(&qp, &hover, still, 0.0, false, Attitude::Truth);
    let k3 = kf.failsafe.kill_after > 0 && ks.failsafe == FailsafeCount::default();
    println!("K3 counter sees a Kill after the window when upside down, nothing in a level hover: {}", if k3 { "held" } else { "FAILED" });

    let rows = par(&jobs, |e, i| run(&qp, g, pol, e, DELAYS[i]));
    let refs = par(&jobs, |e, i| {
        let c = reference(&qp, g, pol, e, DELAYS[i]);
        (c.ok, c.crash)
    });
    let k1 = rows.iter().zip(&refs).all(|(r, c)| (r.ok, r.crash) == *c);
    let (mut k2n, mut k2) = (0usize, true);
    for (r, &(e, i)) in rows.iter().zip(&jobs) {
        if let Some(want) = record(e, i) {
            k2n += 1;
            k2 &= (r.ok, r.crash) == want;
        }
    }
    println!("K1 ok and crash equal refrows' in all {} conditions: {}", jobs.len(), if k1 { "held" } else { "FAILED" });
    println!("K2 ok and crash equal the record's constants in the {k2n} conditions that have one: {}", if k2 { "held" } else { "FAILED" });
    if !(k1 && k2 && k3) {
        println!("VOID: a control failed; no rows. {:.1} s", t0.elapsed().as_secs_f32());
        std::process::exit(2);
    }

    println!("Per condition: throws (of {N}) with a Land / Kill step before arming and armed in the window; throws with a Land or Kill step after the window, by class (ok / unsettled / crash); Land and Kill steps after the window, summed");
    println!("{:<34} {:>5} {:>4} {:>5} | {:>8} {:>8} {:>8} {:>8} | {:>14} | {:>10} {:>10}", "condition", "delay", "ok", "crash", "Land pre", "Land win", "Kill pre", "Kill win", "after o/u/c", "Land steps", "Kill steps");
    let mut tot = Row { fp: 0xcbf2_9ce4_8422_2325, ..Row::default() };
    let mut moved: Vec<String> = Vec::new();
    for (r, &(e, i)) in rows.iter().zip(&jobs) {
        println!(
            "{:<34} {:>4.0}ms {:>4} {:>5} | {:>8} {:>8} {:>8} {:>8} | {:>14} | {:>10} {:>10}",
            name(e), DELAYS[i] * 1000.0, r.ok, r.crash, r.land_pre, r.land_win, r.kill_pre, r.kill_win,
            format!("{}/{}/{}", r.after[0], r.after[1], r.after[2]), r.land_after_steps, r.kill_after_steps
        );
        if r.after[0] > 0 {
            moved.push(format!("{} {:.0} ms: {} ok throws", name(e), DELAYS[i] * 1000.0, r.after[0]));
        }
        tot.land_pre += r.land_pre;
        tot.land_win += r.land_win;
        tot.kill_pre += r.kill_pre;
        tot.kill_win += r.kill_win;
        for c in 0..3 {
            tot.after[c] += r.after[c];
        }
        tot.land_after_steps += r.land_after_steps;
        tot.fp = fnv(fnv(tot.fp, r.fp as u32), (r.fp >> 32) as u32);
        tot.kill_after_steps += r.kill_after_steps;
    }
    println!(
        "ALL {} conditions x {N} throws: Land pre {} | Land win {} | Kill pre {} | Kill win {} | after o/u/c {}/{}/{} | Land steps after {} | Kill steps after {}",
        jobs.len(), tot.land_pre, tot.land_win, tot.kill_pre, tot.kill_win, tot.after[0], tot.after[1], tot.after[2], tot.land_after_steps, tot.kill_after_steps
    );
    println!("ok throws with a Land or Kill step after the window (their ok count is what the decision could move): {}", if moved.is_empty() { "none".to_string() } else { moved.join("; ") });
    println!("fingerprint of every trace, all {} conditions in order: {:016x}", jobs.len(), tot.fp);
    println!("elapsed {:.1} s", t0.elapsed().as_secs_f32());
}
