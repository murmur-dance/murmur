//! E2-sim-bias-lo (session 24, #55): why bias mode's x-y bias estimate sits near 1.2 mrad/s at zero bias, and the gyro
//! bias above which bias mode beats tilt mode in an outage. Registered in docs/EXPERIMENTS.md (commit 6d5230c) before
//! this binary existed. Domain: closed loop estimated-state sim; IMU-, Lighthouse- and hand-model sim, every number
//! PLACEHOLDER. S1's still drone is a hand-made unit case (sweep noise only). Controls K0-K2: if any fails, exit 2
//! before any line or reading is printed. E2-sim-bias's H and C (`bin/pos_bias.rs`), closed loop only.
use std::collections::HashMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

use murmur_core::biaspos::{BiasPosEstimator, BiasPosParams};
use murmur_core::control::GRAVITY;
use murmur_core::estimator::{Mahony, MahonyGains, ThrowAccelPolicy};
use murmur_core::lighthouse::MAX_SENSORS;
use murmur_core::math::{Quat, V3};
use murmur_core::tiltpos::TiltPosParams;
use murmur_sim::*;

const SEEDS: u64 = 20;
const T_OUT: f32 = 12.0; // s, outage start
const LS: [f32; 2] = [1.0, 2.0];
const BS: [f32; 10] = [0.0, 0.0005, 0.001, 0.0015, 0.002, 0.003, 0.004, 0.005, 0.0075, 0.01]; // rad/s, G
const B2_B: f32 = 0.01;
const B2_LINE: f32 = 0.05; // m, E2-sim-bias's B2 (informational here)
const BIAS_DIR_SEED: u64 = 7;
const QA: f32 = 1e-4; // tilt and bias mode, as registered
const NOISE: f32 = 0.05; // gyro rad/s per step and accelerometer m/s^2 per step, e2_case's, PLACEHOLDER
const TS: [f32; 3] = [6.0, 12.0, 20.0]; // s; 20 s is the last trace sample (19.99 s)
const QB_V4: f32 = 1e-10;
const SD0_V5: f32 = 0.006;
const S1_B: f32 = 1e-3; // rad/s
const S1_T: f32 = 2e-3; // rad
const S1_HEADINGS: [f32; 2] = [2.5, 1.6];
const S1_BIAS: V3 = V3 { x: 0.015, y: -0.01, z: 0.0 };
const S1_LH_SEED: u64 = 2000;
/// E9-sim-cal A's residual |b_hat - b| after calibration, rad/s: p50, p95, max.
const CAL: (f32, f32, f32) = (0.0023, 0.0044, 0.0056);

#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
enum Scen {
    H,
    C,
}
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
enum Mode {
    Tilt,
    Bias,
}
/// V0 as registered; V1 gyro noise 0; V2 accelerometer noise 0; V3 both; V4 q_b 1e-10; V5 bias start sd 0.006.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
enum Var {
    V0,
    V1,
    V2,
    V3,
    V4,
    V5,
}
const SCENS: [Scen; 2] = [Scen::H, Scen::C];
const NOISE_VARS: [Var; 4] = [Var::V0, Var::V1, Var::V2, Var::V3];
const FILTER_VARS: [Var; 2] = [Var::V4, Var::V5];

fn setpoint(s: Scen) -> fn(f32) -> V3 {
    match s {
        Scen::H => e2_hover,
        Scen::C => e2_circle,
    }
}

fn unit(rng: &mut Rng) -> V3 {
    V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized()
}

/// The i-th bias direction of Rng(7) (seed index), as E2-sim-bias.
fn bias_dirs(n: usize) -> Vec<V3> {
    let mut r = Rng::new(BIAS_DIR_SEED);
    (0..n).map(|_| unit(&mut r)).collect()
}

/// Bias mode's parameters in variant `v`: E2-sim-bias's, with q_b (V4) or the bias start sd (V5) replaced.
fn bias_params(v: Var, sigma: f32) -> BiasPosParams {
    let d = BiasPosParams::default();
    BiasPosParams {
        sigma,
        accel_psd: QA,
        bias_psd: if v == Var::V4 { QB_V4 } else { d.bias_psd },
        bias0_sd: if v == Var::V5 { SD0_V5 } else { d.bias0_sd },
        ..d
    }
}

fn est_for(mode: Mode, v: Var, sigma: f32, p0: V3) -> OutState {
    match mode {
        Mode::Tilt => OutState::tilt(TiltPosParams { sigma, accel_psd: QA, ..TiltPosParams::default() }, p0),
        Mode::Bias => OutState::bias(bias_params(v, sigma), p0),
    }
}

/// The trace (t, p, p_des, tilt, saturation), the kill flag and the estimate (p_hat, v_hat) at every trace sample.
fn fingerprint(r: &Report, pt: &PosTrace) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for s in &r.trace {
        for b in [s.t, s.p.x, s.p.y, s.p.z, s.p_des.x, s.p_des.y, s.p_des.z, s.tilt, s.sat as u8 as f32].map(f32::to_bits) {
            h = (h ^ b as u64).wrapping_mul(0x100000001b3);
        }
    }
    for s in &pt.samples {
        for b in [s.p_hat.x, s.p_hat.y, s.p_hat.z, s.v_hat.x, s.v_hat.y, s.v_hat.z].map(f32::to_bits) {
            h = (h ^ b as u64).wrapping_mul(0x100000001b3);
        }
    }
    h ^ (r.killed as u64)
}

// ---------------------------------------------------------------------------------------------------------------------
// H and C, closed loop.

#[derive(Clone, Copy, PartialEq, Debug)]
struct Hc {
    s: Scen,
    mode: Mode,
    v: Var,
    l: Option<f32>,
    /// Gyro bias, rad/s, along the seed's direction (0: none).
    b: f32,
    /// K1: the unmodified E2 case (no noise switch applied).
    plain: bool,
    /// The diagnostic (unregistered, after the result, b8f9959): no sweep noise (`LhSim::sigma` 0).
    sweep_off: bool,
    /// The diagnostic: the position estimate starts at the truth, not `E2_P0_ERR` off.
    p0_truth: bool,
}

/// A registered row (the diagnostic's switches off).
fn hc(s: Scen, mode: Mode, v: Var, l: Option<f32>, b: f32, plain: bool) -> Hc {
    Hc { s, mode, v, l, b, plain, sweep_off: false, p0_truth: false }
}

struct One {
    fp: u64,
    killed: bool,
    max_out: f32,
    /// x-y bias-estimate error (Mahony's bias minus the truth) at `TS`, rad/s.
    bxy: [f32; 3],
    /// The filter's own x-y bias sd at the first trace sample and at 12 s, rad/s (NaN in tilt mode).
    sd0: f32,
    sd12: f32,
    t_end: f32,
}

fn idx_at(pt: &PosTrace, t: f32) -> usize {
    pt.samples.iter().position(|s| s.t >= t).unwrap_or(pt.samples.len() - 1)
}

fn run_hc(c: Hc, i: u64, dir: V3) -> One {
    let qp = QuadParams::micro45();
    let (mut sc, mut imu, start, mut lh) = e2_case(setpoint(c.s), i);
    if c.sweep_off {
        lh.sigma = 0.0;
    }
    if !c.plain {
        sc.gyro_noise = if matches!(c.v, Var::V1 | Var::V3) { 0.0 } else { NOISE };
        imu.accel_noise = if matches!(c.v, Var::V2 | Var::V3) { 0.0 } else { NOISE };
    }
    if c.b != 0.0 {
        imu.gyro_bias = dir * c.b;
    }
    let p0 = if c.p0_truth { e2_start().p } else { e2_start().p + E2_P0_ERR };
    let est = est_for(c.mode, c.v, lh.fix.sigma, p0);
    let outage = c.l.map(|l| (T_OUT, T_OUT + l));
    let run = OutRun::scenario(&lh, est, true, outage);
    let (r, _, pt, ot) = simulate_out(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &run);
    let l = c.l.unwrap_or(0.0);
    let bxy = TS.map(|t| {
        let e = ot.bias[idx_at(&pt, t)] - imu.gyro_bias;
        (e.x * e.x + e.y * e.y).sqrt()
    });
    One {
        fp: fingerprint(&r, &pt),
        killed: r.killed,
        max_out: pt.max_err(T_OUT, T_OUT + l + 1.0),
        bxy,
        sd0: ot.bias_sd[0],
        sd12: ot.bias_sd[idx_at(&pt, T_OUT)],
        t_end: pt.samples.last().map_or(f32::NAN, |s| s.t),
    }
}

fn run_row(c: Hc) -> Vec<One> {
    let dirs = bias_dirs(SEEDS as usize);
    (0..SEEDS).map(|i| run_hc(c, i, dirs[i as usize])).collect()
}

fn par_run(jobs: &[Hc]) -> Vec<Vec<One>> {
    let next = AtomicUsize::new(0);
    let out: Mutex<Vec<Option<Vec<One>>>> = Mutex::new((0..jobs.len()).map(|_| None).collect());
    let workers = std::thread::available_parallelism().map_or(4, |n| n.get());
    std::thread::scope(|sc| {
        for _ in 0..workers {
            sc.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                if i >= jobs.len() {
                    break;
                }
                let r = run_row(jobs[i]);
                out.lock().unwrap()[i] = Some(r);
            });
        }
    });
    out.into_inner().unwrap().into_iter().map(|r| r.expect("every job ran")).collect()
}

/// Largest value, NaN if any is NaN.
fn worst(v: impl Iterator<Item = f32>) -> f32 {
    v.fold(f32::NEG_INFINITY, |a, b| if a.is_nan() || b.is_nan() { f32::NAN } else { a.max(b) })
}
fn rms(v: impl Iterator<Item = f32>) -> f32 {
    let x: Vec<f32> = v.collect();
    (x.iter().map(|a| a * a).sum::<f32>() / x.len() as f32).sqrt()
}
fn median(v: impl Iterator<Item = f32>) -> f32 {
    let mut x: Vec<f32> = v.collect();
    if x.is_empty() || x.iter().any(|a| a.is_nan()) {
        return f32::NAN;
    }
    x.sort_by(f32::total_cmp);
    0.5 * (x[(x.len() - 1) / 2] + x[x.len() / 2])
}
fn mm(x: f32) -> f32 {
    x * 1000.0
}

// ---------------------------------------------------------------------------------------------------------------------
// S1: `bias_out.rs`'s still drone, with the parameters passed in.

fn up_err(a: Quat, b: Quat) -> f32 {
    let z = V3::new(0.0, 0.0, 1.0);
    a.rotate_inv(z).dot(b.rotate_inv(z)).clamp(-1.0, 1.0).acos()
}
fn yaw(a: f32) -> Quat {
    Quat { w: (0.5 * a).cos(), x: 0.0, y: 0.0, z: (0.5 * a).sin() }
}
fn xy(v: V3) -> f32 {
    (v.x * v.x + v.y * v.y).sqrt()
}

/// A still, level drone at `heading` with gyro bias `S1_BIAS`, Mahony on the gyro alone from the true attitude and zero
/// bias estimate, the filter reset into it after every sweep for 20 s. Returns the x-y bias error (rad/s) and the tilt
/// error (rad).
fn still_bias(g: BiasPosParams, heading: f32) -> (f32, f32) {
    let lh = LhSim { seed: S1_LH_SEED, ..LhSim::placeholder() };
    let q_true = yaw(heading);
    let p_true = V3::new(0.3, -0.2, 1.0);
    let mut m = Mahony::new(MahonyGains::default(), q_true);
    let mut e = BiasPosEstimator::new(g, p_true + V3::new(0.01, 0.0, -0.01), V3::ZERO);
    let mut rng = Rng::new(lh.seed);
    let f = q_true.rotate_inv(V3::new(0.0, 0.0, GRAVITY));
    for k in 0..20_000usize {
        for j in 0..2 {
            if k % lh.period == lh.offset[j] {
                let sw = lh_sweep(&lh, j, p_true, q_true, &[false; MAX_SENSORS], &mut rng);
                e.update_sweep(&lh.stations[j], &lh.rx, &sw, m.q());
                m.rotate_world(e.take_tilt());
                m.add_bias(e.take_bias());
            }
        }
        let q_k = m.q();
        m.update_with(S1_BIAS, f, 0.001, false);
        e.predict(f, q_k, 0.001);
    }
    (xy(m.bias() - S1_BIAS), up_err(m.q(), q_true))
}

/// S1's parameters for a bias-mode variant: `BiasPosParams::default()` (as the inherited test) with q_b or the start sd
/// replaced.
fn s1_params(v: Var) -> BiasPosParams {
    let d = BiasPosParams::default();
    BiasPosParams { bias_psd: if v == Var::V4 { QB_V4 } else { d.bias_psd }, bias0_sd: if v == Var::V5 { SD0_V5 } else { d.bias0_sd }, ..d }
}

// ---------------------------------------------------------------------------------------------------------------------
// Readings.

/// The crossover at one scenario and L: the bracket (lo, hi] in rad/s, `None` for "above 0.01", and whether it is single.
struct Cross {
    lo: f32,
    hi: Option<f32>,
    single: bool,
    flips: Vec<f32>,
}

fn crossover(bias_w: &[f32], tilt_w: &[f32]) -> Cross {
    let wins: Vec<bool> = bias_w.iter().zip(tilt_w).map(|(b, t)| b <= t).collect();
    // b*: the smallest index from which bias mode wins at every larger grid b.
    let j = (0..wins.len()).rev().take_while(|&k| wins[k]).last();
    let first = wins.iter().position(|&w| w);
    let flips: Vec<f32> = (1..wins.len()).filter(|&k| wins[k] != wins[k - 1]).map(|k| BS[k]).collect();
    let single = first == j;
    match j {
        Some(0) => Cross { lo: f32::NEG_INFINITY, hi: Some(BS[0]), single, flips },
        Some(k) => Cross { lo: BS[k - 1], hi: Some(BS[k]), single, flips },
        None => Cross { lo: BS[BS.len() - 1], hi: None, single, flips },
    }
}

fn bracket(c: &Cross) -> String {
    let hi = c.hi.map_or("above 0.01".to_string(), |h| format!("{h}]"));
    let s = if c.hi.is_none() { hi } else { format!("({}, {hi}", c.lo) };
    if c.single {
        s
    } else {
        format!("{s} NOT SINGLE (order flips at b = {:?})", c.flips)
    }
}

fn main() {
    let t_start = std::time::Instant::now();
    let (_, imu0, _, lh0) = e2_case(e2_hover, 0);
    println!(
        "E2-sim-bias-lo | domain: closed loop estimated-state sim; IMU-, Lighthouse- and hand-model sim; every parameter PLACEHOLDER; \
         S1 a hand-made still drone (sweep noise only) | {}",
        provenance::line()
    );
    println!(
        "tilt mode {:?} | bias mode {:?} | V4 q_b {QB_V4} | V5 bias start sd {SD0_V5} rad/s",
        TiltPosParams { sigma: lh0.fix.sigma, accel_psd: QA, ..TiltPosParams::default() },
        bias_params(Var::V0, lh0.fix.sigma),
    );
    println!(
        "Mahony {:?}; IMU noise gyro {NOISE} rad/s per 1 ms step, accel {} m/s^2 per step; start error {:?} m; H, C: seeds i = 0-{} \
         (gyro 1600 + i, accel 1700 + i, Lighthouse 1800 + i), 20 s, closed loop, outage over [{T_OUT}, {T_OUT} + L), L = {LS:?} s; \
         bias b along the i-th unit vector of Rng({BIAS_DIR_SEED}); G: b = {BS:?} rad/s; bias error at t = {TS:?} s (20 s: the last sample)",
        MahonyGains::default(),
        imu0.accel_noise,
        E2_P0_ERR,
        SEEDS - 1
    );

    if std::env::args().any(|a| a == "--diag") {
        diag();
        return;
    }

    // Jobs.
    let mut jobs: Vec<Hc> = Vec::new();
    let mut add = |c: Hc| {
        if !jobs.contains(&c) {
            jobs.push(c);
        }
    };
    for s in SCENS {
        for mode in [Mode::Tilt, Mode::Bias] {
            for l in LS {
                for b in BS {
                    add(hc(s, mode, Var::V0, Some(l), b, false));
                }
            }
            for v in NOISE_VARS {
                add(hc(s, mode, v, None, 0.0, false));
                for l in LS {
                    add(hc(s, mode, v, Some(l), 0.0, false));
                }
            }
            add(hc(s, mode, Var::V0, None, 0.0, true));
        }
        for v in FILTER_VARS {
            add(hc(s, Mode::Bias, v, None, 0.0, false));
            for l in LS {
                add(hc(s, Mode::Bias, v, Some(l), 0.0, false));
            }
            add(hc(s, Mode::Bias, v, Some(1.0), B2_B, false));
        }
    }
    let res = par_run(&jobs);
    let table: HashMap<String, &Vec<One>> = jobs.iter().zip(&res).map(|(c, r)| (format!("{c:?}"), r)).collect();
    let row = |s: Scen, mode: Mode, v: Var, l: Option<f32>, b: f32, plain: bool| -> &Vec<One> {
        table[&format!("{:?}", hc(s, mode, v, l, b, plain))]
    };
    let w_out = |r: &Vec<One>| worst(r.iter().map(|o| o.max_out));
    let kills: usize = res.iter().flatten().filter(|o| o.killed).count();
    println!("{} rows x {SEEDS} seeds; kills over all runs: {kills}", jobs.len());

    // G.
    println!("\nG: worst max |e| over [{T_OUT}, {T_OUT} + L + 1) over {SEEDS} seeds, closed loop, mm; seeds with bias mode below tilt mode");
    let mut cross: Vec<(Scen, f32, Cross)> = Vec::new();
    for s in SCENS {
        for l in LS {
            let (mut bw, mut tw) = (Vec::new(), Vec::new());
            for b in BS {
                let rb = row(s, Mode::Bias, Var::V0, Some(l), b, false);
                let rt = row(s, Mode::Tilt, Var::V0, Some(l), b, false);
                let below = rb.iter().zip(rt.iter()).filter(|(x, y)| x.max_out < y.max_out).count();
                println!(
                    "G {s:?} L={l} b={b} | bias mode worst {:.2} median {:.2} | tilt mode worst {:.2} median {:.2} | bias - tilt {:+.2} | bias mode below in {below} of {SEEDS}",
                    mm(w_out(rb)),
                    mm(median(rb.iter().map(|o| o.max_out))),
                    mm(w_out(rt)),
                    mm(median(rt.iter().map(|o| o.max_out))),
                    mm(w_out(rb) - w_out(rt)),
                );
                bw.push(w_out(rb));
                tw.push(w_out(rt));
            }
            cross.push((s, l, crossover(&bw, &tw)));
        }
    }

    // V.
    println!("\nV: b = 0, closed loop. x-y bias error worst / RMS over seeds at {TS:?} s (mrad/s), from the no-outage runs; filter sd sqrt(P_bx + P_by) at {T_OUT} s, RMS over seeds; zero-bias cost = bias mode's worst max |e| minus tilt mode's (mm)");
    let mut floor12: HashMap<(Scen, Var), f32> = HashMap::new();
    let mut floor20: HashMap<(Scen, Var), f32> = HashMap::new();
    let mut cost: HashMap<(Scen, Var, u32), f32> = HashMap::new();
    for s in SCENS {
        for v in NOISE_VARS.iter().chain(FILTER_VARS.iter()).copied() {
            let r = row(s, Mode::Bias, v, None, 0.0, false);
            let wt: Vec<String> = (0..3).map(|k| format!("{:.3} / {:.3}", mm(worst(r.iter().map(|o| o.bxy[k]))), mm(rms(r.iter().map(|o| o.bxy[k]))))).collect();
            let sd = rms(r.iter().map(|o| o.sd12));
            let act = rms(r.iter().map(|o| o.bxy[1]));
            floor12.insert((s, v), worst(r.iter().map(|o| o.bxy[1])));
            floor20.insert((s, v), worst(r.iter().map(|o| o.bxy[2])));
            let tv = if NOISE_VARS.contains(&v) { v } else { Var::V0 };
            let mut costs = Vec::new();
            for l in LS {
                let c = w_out(row(s, Mode::Bias, v, Some(l), 0.0, false)) - w_out(row(s, Mode::Tilt, tv, Some(l), 0.0, false));
                cost.insert((s, v, l as u32), c);
                costs.push(format!(
                    "L={l}: {:.2} - {:.2} = {:+.2}",
                    mm(w_out(row(s, Mode::Bias, v, Some(l), 0.0, false))),
                    mm(w_out(row(s, Mode::Tilt, tv, Some(l), 0.0, false))),
                    mm(c)
                ));
            }
            println!(
                "V {s:?} {v:?} | bias err at 6 s {} | 12 s {} | 20 s ({:.2} s) {} | filter sd {:.3}, over actual RMS {:.2} | zero-bias cost (tilt mode {tv:?}) {}",
                wt[0],
                wt[1],
                r[0].t_end,
                wt[2],
                mm(sd),
                sd / act,
                costs.join("; ")
            );
        }
        for v in FILTER_VARS {
            let r = row(s, Mode::Bias, v, Some(1.0), B2_B, false);
            println!("V {s:?} {v:?} B2 row (b = {B2_B}, L = 1.0, informational) | worst max |e| {:.2} mm (E2-sim-bias's B2 line {:.0} mm)", mm(w_out(r)), mm(B2_LINE));
        }
    }

    // S1.
    println!("\nS1: still drone, 20 s, x-y bias error (rad/s) and tilt error (rad)");
    let mut s1: HashMap<(Var, u32), (f32, f32)> = HashMap::new();
    for v in [Var::V0, Var::V4, Var::V5] {
        for h in S1_HEADINGS {
            let (b, t) = still_bias(s1_params(v), h);
            s1.insert((v, (h * 10.0) as u32), (b, t));
            println!("S1 {v:?} heading {h}: bias err {b:.6} rad/s, tilt err {t:.6} rad");
        }
    }

    // Controls.
    let mut ok = true;
    let mut check = |name: &str, pass: bool, detail: String| {
        println!("{name}: {} | {detail}", if pass { "ok" } else { "MISMATCH" });
        ok &= pass;
    };
    println!();
    // K0's references, computed at this commit by the code that printed them (session 31, #50; until then pinned here,
    // and repointed by hand in session 27, 850eb46): E2-sim-bias's rows (`bin/pos_bias`'s harness), E2-sim-out's L = 2
    // tilt rows (`bin/pos_out`'s), and #65's still-drone probe (`refrows::still_drone`, rebuilt from tests/bias_out.rs).
    let e2 = refrows::E2Rows::run(&refrows::E2Names {
        out_hc: &["O H closed L=2", "O C closed L=2"],
        bias_hc: &[
            "O H closed L=1", "O C closed L=1", "O H closed L=2", "O C closed L=2",
            "B b=0.005 H closed L=1", "B b=0.005 C closed L=1", "B b=0.01 H closed L=1", "B b=0.01 C closed L=1",
            "tilt mode b=0 H closed L=1", "tilt mode b=0 C closed L=1", "tilt mode b=0.005 H closed L=1", "tilt mode b=0.005 C closed L=1",
            "tilt mode b=0.01 H closed L=1", "tilt mode b=0.01 C closed L=1",
        ],
        ..Default::default()
    });
    let k0_hc = [
        (1.0f32, 0.0f32, e2.bias_max("O H closed L=1"), e2.bias_max("tilt mode b=0 H closed L=1"), e2.bias_max("O C closed L=1"), e2.bias_max("tilt mode b=0 C closed L=1")),
        (1.0, 0.005, e2.bias_max("B b=0.005 H closed L=1"), e2.bias_max("tilt mode b=0.005 H closed L=1"), e2.bias_max("B b=0.005 C closed L=1"), e2.bias_max("tilt mode b=0.005 C closed L=1")),
        (1.0, 0.01, e2.bias_max("B b=0.01 H closed L=1"), e2.bias_max("tilt mode b=0.01 H closed L=1"), e2.bias_max("B b=0.01 C closed L=1"), e2.bias_max("tilt mode b=0.01 C closed L=1")),
        (2.0, 0.0, e2.bias_max("O H closed L=2"), e2.out_max("O H closed L=2"), e2.bias_max("O C closed L=2"), e2.out_max("O C closed L=2")),
    ];
    let k0_bxy = (e2.bias_bxy("O H closed L=1"), e2.bias_bxy("O C closed L=1"));
    // K0 S1 is an unregistered tripwire, not a registered row (session 32): its reference is #65's still-drone probe
    // (session 23, one seed, estimated-state sim), which no registration covers. Its numbers were pinned here at 59b8c6c;
    // since session 31 `refrows::still_drone` recomputes them, rebuilt from tests/bias_out.rs's `still_bias(h, true)`. A
    // mismatch says S1's still drone no longer computes what that probe computes, not that a registered result moved.
    let k0_s1 = [2.5f32, 1.6].map(|h| { let (b, t) = refrows::still_drone(h); (h, b, t) });
    for (l, b, bh, th, bc, tc) in k0_hc {
        let got = |s: Scen, m: Mode| format!("{:.2}", mm(w_out(row(s, m, Var::V0, Some(l), b, false))));
        let g = [got(Scen::H, Mode::Bias), got(Scen::H, Mode::Tilt), got(Scen::C, Mode::Bias), got(Scen::C, Mode::Tilt)];
        check(&format!("K0 L={l} b={b}"), g == [bh.as_str(), th.as_str(), bc.as_str(), tc.as_str()], format!("bias / tilt mode H {} / {}, C {} / {} (want {bh} / {th}, {bc} / {tc})", g[0], g[1], g[2], g[3]));
    }
    let gb = |s: Scen| format!("{:.3}", mm(worst(row(s, Mode::Bias, Var::V0, Some(1.0), 0.0, false).iter().map(|o| o.bxy[1]))));
    check("K0 bias err at 12 s, b = 0, L = 1.0 rows", (gb(Scen::H), gb(Scen::C)) == k0_bxy, format!("H {} C {} mrad/s (want {} / {})", gb(Scen::H), gb(Scen::C), k0_bxy.0, k0_bxy.1));
    for (h, wb, wt) in k0_s1 {
        let (b, t) = s1[&(Var::V0, (h * 10.0) as u32)];
        let g = (format!("{b:.6}"), format!("{t:.6}"));
        check(&format!("K0 S1 V0 heading {h}"), g.0 == wb && g.1 == wt, format!("{} / {} (want {wb} / {wt})", g.0, g.1));
    }
    for s in SCENS {
        for mode in [Mode::Tilt, Mode::Bias] {
            let v0 = row(s, mode, Var::V0, None, 0.0, false);
            let plain = row(s, mode, Var::V0, None, 0.0, true);
            let same = v0.iter().zip(plain.iter()).filter(|(a, b)| a.fp == b.fp).count();
            check(&format!("K1 {s:?} {mode:?} V0 through the variant path = plain E2 case"), same == SEEDS as usize, format!("{same} of {SEEDS} bit-equal"));
            for v in [Var::V1, Var::V2, Var::V3] {
                let r = row(s, mode, v, None, 0.0, false);
                let diff = v0.iter().zip(r.iter()).filter(|(a, b)| a.fp != b.fp).count();
                check(&format!("K1 {s:?} {mode:?} {v:?} differs from V0"), diff == SEEDS as usize, format!("{diff} of {SEEDS} differ"));
            }
        }
        for (v, sd) in [(Var::V0, BiasPosParams::default().bias0_sd), (Var::V5, SD0_V5)] {
            let want = core::f32::consts::SQRT_2 * sd;
            let r = row(s, Mode::Bias, v, None, 0.0, false);
            let wr = worst(r.iter().map(|o| (o.sd0 / want - 1.0).abs()));
            check(&format!("K2 {s:?} {v:?} filter sd at the first sample"), wr < 0.01, format!("worst |sd0 / {want:.6} - 1| = {wr:.5}"));
        }
        let t = row(s, Mode::Tilt, Var::V0, None, 0.0, false);
        check(&format!("K2 {s:?} tilt mode prints no filter sd"), t.iter().all(|o| o.sd0.is_nan() && o.sd12.is_nan()), String::new());
    }
    if !ok {
        println!("\nE2-SIM-BIAS-LO VOID: a control failed; no line or reading is printed | elapsed {:.1} s", t_start.elapsed().as_secs_f32());
        std::process::exit(2);
    }

    // The line.
    println!();
    let mut s1_pass = true;
    for v in [Var::V0, Var::V4, Var::V5] {
        let p = S1_HEADINGS.iter().all(|&h| {
            let (b, t) = s1[&(v, (h * 10.0) as u32)];
            b < S1_B && t < S1_T
        });
        s1_pass &= p;
        println!("S1 {v:?}: {} (bias err < {S1_B} rad/s and tilt err < {S1_T} rad at both headings)", if p { "PASS" } else { "FAIL" });
    }
    println!("E2-SIM-BIAS-LO S1: {}", if s1_pass { "PASS" } else { "FAIL" });

    // Readings.
    println!("\nReading, crossover (smallest grid b from which bias mode's worst max |e| is at or below tilt mode's at every larger b):");
    for (s, l, c) in &cross {
        println!("  {s:?} L={l}: {}", bracket(c));
    }
    println!("Reading, floor (worst x-y bias error at 12 s, no-outage runs):");
    let ratio = |s: Scen, v: Var| floor12[&(s, v)] / floor12[&(s, Var::V0)];
    for s in SCENS {
        println!(
            "  {s:?}: V0 {:.3} mrad/s; V1 / V0 {:.3}; V2 / V0 {:.3}; V3 / V0 {:.3}; V4 / V0 {:.3}; V5 / V0 {:.3}; V0 at 20 s / 12 s {:.3}",
            mm(floor12[&(s, Var::V0)]),
            ratio(s, Var::V1),
            ratio(s, Var::V2),
            ratio(s, Var::V3),
            ratio(s, Var::V4),
            ratio(s, Var::V5),
            floor20[&(s, Var::V0)] / floor12[&(s, Var::V0)],
        );
    }
    let all = |f: &dyn Fn(Scen) -> bool| SCENS.iter().all(|&s| f(s));
    let h1 = all(&|s| ratio(s, Var::V1) <= 1.0 / 3.0) && all(&|s| (ratio(s, Var::V2) - 1.0).abs() <= 0.25) && all(&|s| floor20[&(s, Var::V0)] < floor12[&(s, Var::V0)]);
    let accel = all(&|s| ratio(s, Var::V2) <= 1.0 / 3.0);
    let v1_alone = all(&|s| ratio(s, Var::V1) <= 1.0 / 3.0);
    let v3 = all(&|s| ratio(s, Var::V3) <= 1.0 / 3.0);
    let (floor, source) = if h1 {
        ("gyro noise averaged since the start (H1)", Some(Var::V1))
    } else if accel {
        ("accelerometer noise", Some(Var::V2))
    } else if !v1_alone && v3 {
        ("both combined", Some(Var::V3))
    } else if !v3 {
        ("not the IMU's white noise", None)
    } else {
        ("none of the registered readings (gyro noise alone reaches 1/3 but H1's other terms fail)", None)
    };
    println!("  floor: {floor}");
    match source {
        Some(v) => {
            let (c0, cv) = (cost[&(Scen::H, Var::V0, 2)], cost[&(Scen::H, v, 2)]);
            println!(
                "Reading, zero-bias cost at L = 2, H: V0 {:+.2} mm, {v:?} {:+.2} mm, ratio {:.3}: {}",
                mm(c0),
                mm(cv),
                cv / c0,
                if cv <= c0 / 3.0 { "the cost follows the floor" } else { "the cost does not follow the floor" }
            );
        }
        None => println!("Reading, zero-bias cost: not tested (no registered source to switch off)"),
    }
    let tops_ok = cross.iter().all(|(_, _, c)| c.hi.is_some_and(|h| h <= CAL.0));
    let any_high = cross.iter().any(|(_, _, c)| c.lo >= CAL.1);
    let rec = if tops_ok {
        "bias mode for a calibrated drone"
    } else if any_high {
        "tilt mode"
    } else {
        "neither (the crossover sits inside E9-sim-cal's residual range)"
    };
    println!(
        "Reading, recommendation (E9-sim-cal A residual p50 {} / p95 {} / max {} rad/s): {rec}",
        CAL.0, CAL.1, CAL.2
    );
    println!("\nelapsed {:.1} s", t_start.elapsed().as_secs_f32());
}

/// DIAGNOSTIC (session 24, not registered; forecast b8f9959, written after the recorded result 786ba61). No line. The
/// floor's remainder with no IMU noise (V3): sweep noise off (D1), the position estimate starting at the truth (D2), both
/// (D3). b = 0, no outage, bias mode, H and C.
fn diag() {
    println!("E2-sim-bias-lo DIAGNOSTIC (not registered; no line) | x-y bias error worst / RMS over {SEEDS} seeds at {TS:?} s (mrad/s), b = 0, no outage, bias mode, V3 (no gyro or accel noise)");
    let rows: Vec<(&str, bool, bool)> = vec![("D0 V3", false, false), ("D1 V3, no sweep noise", true, false), ("D2 V3, p_hat starts at the truth", false, true), ("D3 V3, both", true, true)];
    let mut jobs = Vec::new();
    for s in SCENS {
        for &(_, sw, p0) in &rows {
            jobs.push(Hc { sweep_off: sw, p0_truth: p0, ..hc(s, Mode::Bias, Var::V3, None, 0.0, false) });
        }
    }
    let res = par_run(&jobs);
    let mut w12: HashMap<(Scen, usize), f32> = HashMap::new();
    for (k, (c, r)) in jobs.iter().zip(&res).enumerate() {
        let name = rows[k % rows.len()].0;
        let cells: Vec<String> = (0..3).map(|j| format!("{:.3} / {:.3}", mm(worst(r.iter().map(|o| o.bxy[j]))), mm(rms(r.iter().map(|o| o.bxy[j]))))).collect();
        w12.insert((c.s, k % rows.len()), worst(r.iter().map(|o| o.bxy[1])));
        println!("{:?} {name} | 6 s {} | 12 s {} | 20 s {} | kills {}", c.s, cells[0], cells[1], cells[2], r.iter().filter(|o| o.killed).count());
    }
    for s in SCENS {
        let d0 = w12[&(s, 0)];
        println!("{s:?} at 12 s over D0: D1 {:.3}, D2 {:.3}, D3 {:.3}", w12[&(s, 1)] / d0, w12[&(s, 2)] / d0, w12[&(s, 3)] / d0);
    }
}
