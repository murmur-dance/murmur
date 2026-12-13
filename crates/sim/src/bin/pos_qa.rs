//! E2-sim-qa (session 23, #58): the position filters' q_a. Registered in docs/EXPERIMENTS.md (commit 4cc2241) before
//! this binary existed. Domain: closed loop estimated-state sim; open-loop rows, p_ref and the controls fly the position
//! controller on the truth (attitude estimated). IMU-, Lighthouse- and hand-model sim, every number PLACEHOLDER.
//! Controls K0-K3 (mismatch: VOID, exit code 2, before any row or line is printed). E2-sim-out's and E2-sim-bias's H, C
//! and T (`bin/pos_out`, `bin/pos_bias`) and E9-sim-pos's D (`bin/throw_pos`), unchanged but for q_a.
use murmur_core::biaspos::BiasPosParams;
use murmur_core::estimator::{Mahony, MahonyGains, ThrowAccelPolicy};
use murmur_core::lighthouse::MAX_SENSORS;
use murmur_core::math::{Quat, V3};
use murmur_core::position::PosEstParams;
use murmur_core::qasched::QaSchedule;
use murmur_core::tiltpos::TiltPosParams;
use murmur_sim::*;
use std::collections::HashMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

const SEEDS: u64 = 20;
const W: (f32, f32) = (10.0, 20.0);
const L_STATIC: f32 = 0.03; // m, E2
const L_MOVING: f32 = 0.05; // m, E2; also B2's line
const L_E1: f32 = 0.10; // m, E1-sim; also the outage line
const MIN_SPEED: f32 = 0.8; // m/s
const T_OUT: f32 = 12.0; // s, outage start in H and C
const LS_HC: [f32; 4] = [0.25, 0.5, 1.0, 2.0]; // the last is informational
const LS_T: [f32; 4] = [0.0, 0.3, 0.5, 1.0]; // O3
const LS_D: [f32; 2] = [0.0, 1.0]; // flown twice (p_ref): P1, P2, N1
const BS: [f32; 3] = [0.005, 0.01, 0.02]; // rad/s, B1
const B2_B: f32 = 0.01;
const DELAYS: [f32; 3] = [0.05, 0.10, 0.15];
const N: usize = 300;
const LINE_OK: usize = 285;
const L_POS: f32 = 0.05; // m, E9-sim-pos's D line
const N1_X: f32 = 1.10;
const IC_SEED: u64 = 42;
const HAND_DIR_SEED: u64 = 43;
const COVER_SEED: u64 = 67;
const BIAS_DIR_SEED: u64 = 7;
const PRE_GYRO_SEED: u64 = 31;
const PRE_ACCEL_SEED: u64 = 37;
const LH_PRE_SEED: u64 = 79;
const LH_FLIGHT_SEED: u64 = 83;
const FLIGHT_GYRO_SEED: u64 = 11;
const FLIGHT_ACCEL_SEED: u64 = 13;
const NOISE: f32 = 0.05; // gyro rad/s and accelerometer m/s^2, PLACEHOLDER
const DROPOUT: f32 = 0.3; // s after release
const F_COVER: f32 = 0.25;
const QA_E2: f32 = 0.01;
const QA_BASE: f32 = 1e-4;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Cand {
    /// One q_a everywhere. `One(QA_BASE)` is the registered value (base, K0).
    One(f32),
    /// q_a by flight phase (`QaSchedule::default()`).
    S,
}
const BASE: Cand = Cand::One(QA_BASE);
const CANDS: [Cand; 6] = [BASE, Cand::One(3e-4), Cand::One(1e-3), Cand::One(3e-3), Cand::One(1e-2), Cand::S];

fn cname(c: Cand) -> String {
    match c {
        Cand::One(q) if q == QA_BASE => "base (q_a 1e-4)".to_string(),
        Cand::One(q) => format!("q_a {q:e}"),
        Cand::S => "S".to_string(),
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Filt {
    E2,
    Tilt,
    Bias,
}
#[derive(Clone, Copy, PartialEq, Debug)]
enum Scen {
    H,
    C,
}

fn setpoint(s: Scen) -> fn(f32) -> V3 {
    match s {
        Scen::H => e2_hover,
        Scen::C => e2_circle,
    }
}
fn tag(s: Scen) -> &'static str {
    match s {
        Scen::H => "H",
        Scen::C => "C",
    }
}

/// The q_a a filter is built with: the candidate's, or the schedule's low value (S).
fn qa_built(c: Cand) -> f32 {
    match c {
        Cand::One(q) => q,
        Cand::S => QaSchedule::default().low,
    }
}
fn sched_for(c: Cand) -> Option<QaSchedule> {
    match c {
        Cand::One(_) => None,
        Cand::S => Some(QaSchedule::default()),
    }
}

fn est_for(f: Filt, c: Cand, sigma: f32, p0: V3) -> OutState {
    match f {
        Filt::E2 => OutState::e2(PosEstParams { sigma, accel_psd: QA_E2, ..PosEstParams::default() }, p0),
        Filt::Tilt => OutState::tilt(TiltPosParams { sigma, accel_psd: qa_built(c), ..TiltPosParams::default() }, p0),
        Filt::Bias => OutState::bias(BiasPosParams { sigma, accel_psd: qa_built(c), ..BiasPosParams::default() }, p0),
    }
}

fn unit(rng: &mut Rng) -> V3 {
    V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized()
}

/// The i-th bias direction of Rng(7) (seed index).
fn bias_dirs(n: usize) -> Vec<V3> {
    let mut r = Rng::new(BIAS_DIR_SEED);
    (0..n).map(|_| unit(&mut r)).collect()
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
// H and C (E2-sim-out's and E2-sim-bias's).

#[derive(Clone, Copy, Debug)]
struct Hc {
    s: Scen,
    f: Filt,
    c: Cand,
    closed: bool,
    l: Option<f32>,
    /// Gyro bias, rad/s, along the seed's direction (0: none).
    b: f32,
}

struct OneHc {
    rms_e: f32,
    speed: f32,
    track: f32,
    killed: bool,
    fp: u64,
    max_out: f32,
    rms_after: f32,
    p: Vec<V3>,
}

fn run_hc(c: Hc, i: u64, bias_dir: V3) -> OneHc {
    let qp = QuadParams::micro45();
    let (sc, mut imu, start, lh) = e2_case(setpoint(c.s), i);
    if c.b != 0.0 {
        imu.gyro_bias = bias_dir * c.b;
    }
    let est = est_for(c.f, c.c, lh.fix.sigma, e2_start().p + E2_P0_ERR);
    let outage = c.l.map(|l| (T_OUT, T_OUT + l));
    let run = OutRun::scenario(&lh, est, c.closed, outage);
    let (r, _, pt, _) = simulate_out_qa(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &run, None, sched_for(c.c));
    let l = c.l.unwrap_or(0.0);
    OneHc {
        rms_e: pt.rms_err(W.0, W.1),
        speed: pt.mean_speed(W.0, W.1),
        track: r.rms(W.0, W.1),
        killed: r.killed,
        fp: fingerprint(&r, &pt),
        max_out: pt.max_err(T_OUT, T_OUT + l + 1.0),
        rms_after: pt.rms_err(T_OUT + l + 1.0, W.1),
        p: pt.samples.iter().map(|s| s.p).collect(),
    }
}

fn run_hc_row(c: Hc) -> Vec<OneHc> {
    let dirs = bias_dirs(SEEDS as usize);
    (0..SEEDS).map(|i| run_hc(c, i, dirs[i as usize])).collect()
}

/// Largest value, NaN if any is NaN.
fn worst(v: impl Iterator<Item = f32>) -> f32 {
    v.fold(f32::NEG_INFINITY, |a, b| if a.is_nan() || b.is_nan() { f32::NAN } else { a.max(b) })
}
fn lowest(v: impl Iterator<Item = f32>) -> f32 {
    v.fold(f32::INFINITY, |a, b| if a.is_nan() || b.is_nan() { f32::NAN } else { a.min(b) })
}
fn median(v: impl Iterator<Item = f32>) -> f32 {
    let mut x: Vec<f32> = v.collect();
    if x.is_empty() || x.iter().any(|a| a.is_nan()) {
        return f32::NAN;
    }
    x.sort_by(f32::total_cmp);
    0.5 * (x[(x.len() - 1) / 2] + x[x.len() / 2])
}

/// max |p - p_ref| over [T_OUT, T_OUT + l + 1) per seed, against the same seed's reference run (same sample instants).
fn departure_hc(r: &[OneHc], refs: &[OneHc], l: f32) -> Vec<f32> {
    let n0 = (T_OUT / 0.01).round() as usize;
    let n1 = ((T_OUT + l + 1.0) / 0.01).round() as usize;
    r.iter()
        .zip(refs)
        .map(|(a, b)| {
            let n1 = n1.min(a.p.len()).min(b.p.len());
            worst((n0..n1).map(|k| (a.p[k] - b.p[k]).norm()))
        })
        .collect()
}

fn mm(x: f32) -> f32 {
    x * 1000.0
}

fn every_below(r: &[OneHc], line: f32) -> bool {
    r.iter().all(|o| o.rms_e < line) // false for NaN
}

/// O1 / O2 / B1 at one L: every seed's max |e| and departure < 0.10 m, RMS_e after < `after`, not killed.
fn out_line(r: &[OneHc], dep: &[f32], after: f32) -> bool {
    r.iter().zip(dep).all(|(o, &d)| o.max_out < L_E1 && d < L_E1 && o.rms_after < after && !o.killed)
}

fn speed_ok(r: &[OneHc]) -> bool {
    r.iter().all(|o| o.speed >= MIN_SPEED)
}

// ---------------------------------------------------------------------------------------------------------------------
// Throws (E2-sim-out's, with E9-sim-pos's p_ref).

fn target(_t: f32) -> V3 {
    V3::new(0.0, 0.0, 1.5)
}
fn none(_t: f32) -> V3 {
    V3::ZERO
}

/// The E9-sim initial-condition draw, in E9-sim's order (`bin/throw.rs`).
fn throw_state(rng: &mut Rng) -> (Quat, V3, V3) {
    let (max_spin, max_speed) = (8.0f32, 3.0f32);
    let q = Quat { w: rng.gauss(), x: rng.gauss(), y: rng.gauss(), z: rng.gauss() }.normalized();
    let dir = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let w = dir * (max_spin * (0.5 + 0.5 * (rng.gauss() / 3.0).abs().min(1.0)));
    let vd = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let v = vd * (max_speed * ((rng.gauss() / 3.0).abs().min(1.0)));
    (q, w, v)
}

fn p_release() -> V3 {
    V3::new(0.0, 0.0, 2.0)
}

struct Draw {
    q: Quat,
    w: V3,
    v: V3,
    wind: HandParams,
    cover: [bool; MAX_SENSORS],
}

impl Draw {
    fn s0(&self) -> State {
        State { p: p_release(), v: self.v, q: self.q, w: self.w, thrust: [0.0; 4] }
    }
}

/// E9-sim-lh's cover: the `f` share of photodiodes with the lowest Rng(67) ranks.
fn covered(c: &[f32; MAX_SENSORS], f: f32) -> [bool; MAX_SENSORS] {
    let k = (f * MAX_SENSORS as f32).round() as usize;
    let mut out = [false; MAX_SENSORS];
    for i in 0..MAX_SENSORS {
        out[i] = c.iter().filter(|&&x| x < c[i]).count() < k;
    }
    out
}

fn draws() -> Vec<Draw> {
    let (mut rng, mut hrng, mut crng) = (Rng::new(IC_SEED), Rng::new(HAND_DIR_SEED), Rng::new(COVER_SEED));
    (0..N)
        .map(|_| {
            let (q, w, v) = throw_state(&mut rng);
            let (swing_dir, wobble_axis) = (unit(&mut hrng), unit(&mut hrng));
            let wind = HandParams { duration: 0.3, swing: 0.5, wobble: 4.0, swing_dir, wobble_axis };
            let c = [crng.uniform(), crng.uniform(), crng.uniform(), crng.uniform()];
            Draw { q, w, v, wind, cover: covered(&c, F_COVER) }
        })
        .collect()
}

fn lh_pre() -> LhSim {
    LhSim { seed: LH_PRE_SEED, rule: FitRule::Gated, ..LhSim::placeholder() }
}
fn lh_flight() -> LhSim {
    LhSim { seed: LH_FLIGHT_SEED, rule: FitRule::Gated, ..LhSim::placeholder() }
}
fn flight_sc() -> Scenario {
    Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: NOISE, seed: FLIGHT_GYRO_SEED }
}

/// One throw row: filter, candidate, cover L, and whether each throw is also flown on the truth (p_ref).
#[derive(Clone, Copy, Debug)]
struct Tc {
    f: Filt,
    c: Cand,
    l: f32,
    with_ref: bool,
}

#[derive(Default)]
struct TRow {
    ok: [usize; 3],
    crash: [usize; 3],
    ok_pos: [usize; 3],
    /// Over E9-ok throws: D, and D over [arm, arm + 2) and [arm + 2, 8).
    d_ok: [Vec<f32>; 3],
    d_early: [Vec<f32>; 3],
    d_late: [Vec<f32>; 3],
    /// Over all throws: |e| at arming, max |e| and max |v_hat - v| over [arm + 2, 8).
    e_arm: [Vec<f32>; 3],
    e_late: [Vec<f32>; 3],
    v_late: [Vec<f32>; 3],
    /// S: the time after arming at which q_a went back to low.
    switch: [Vec<Option<f32>>; 3],
    /// K2: the closed-loop flight's fingerprint at 100 ms, per throw.
    fp100: Vec<u64>,
}

fn imu_for(seed: u64) -> ImuParams {
    ImuParams { gyro_bias: V3::ZERO, accel_noise: NOISE, accel_seed: seed }
}

fn pre(d: &Draw, path: &PreReleasePath, truth: &[(V3, V3)], c: Tc) -> OutPre {
    let imu = imu_for(PRE_ACCEL_SEED);
    let lh = lh_pre();
    let n = path.samples.len();
    let all_from = n - ((c.l / path.dt).round() as usize).min(n);
    let est = est_for(c.f, c.c, lh.fix.sigma, truth[0].0 + E2_P0_ERR);
    let start = Mahony::new(MahonyGains::default(), path.samples[0].q);
    pre_out(path, truth, &imu, NOISE, PRE_GYRO_SEED, ThrowAccelPolicy::default(), start, &lh, d.cover, all_from, path.table_end, est)
}

fn flight(d: &Draw, p: &OutPre, c: Tc, delay: f32, closed: bool) -> (Report, PosTrace, OutTrace) {
    let qp = QuadParams::micro45();
    let lh = lh_flight();
    let run = OutRun {
        est: p.est,
        fw_stations: lh.stations,
        feedback: closed,
        fit_start_truth: false,
        outage: None,
        throw_mode: true,
        arm_delay: delay,
        dropout: DROPOUT,
    };
    let (r, _, pt, ot) = simulate_out_qa(&qp, &flight_sc(), d.s0(), imu_for(FLIGHT_ACCEL_SEED), ThrowAccelPolicy::default(), p.m, lh, &run, None, sched_for(c.c));
    (r, pt, ot)
}

/// max |p - p_ref| over the trace samples in [t0, t1). NaN if the traces' instants differ.
fn departure_in(r: &Report, rf: &Report, t0: f32, t1: f32) -> f32 {
    if r.trace.len() != rf.trace.len() || r.trace.iter().zip(&rf.trace).any(|(a, b)| a.t != b.t) {
        return f32::NAN;
    }
    worst(r.trace.iter().zip(&rf.trace).filter(|(a, _)| a.t >= t0 && a.t < t1).map(|(a, b)| (a.p - b.p).norm()))
}

/// max |v_hat - v| over the samples in [t0, t1); NaN if any is NaN or there is none.
fn max_verr(pt: &PosTrace, t0: f32, t1: f32) -> f32 {
    let v: Vec<f32> = pt.samples.iter().filter(|s| s.t >= t0 && s.t < t1).map(|s| (s.v_hat - s.v).norm()).collect();
    if v.is_empty() { f32::NAN } else { worst(v.into_iter()) }
}

fn run_t_row(c: Tc, ds: &[Draw]) -> TRow {
    let mut out = TRow::default();
    for d in ds {
        let path = out_path(&d.wind, d.q, d.w, d.v);
        let truth = hand_truth(&path, p_release(), d.v);
        let p = pre(d, &path, &truth, c);
        for (j, &delay) in DELAYS.iter().enumerate() {
            let (r, pt, ot) = flight(d, &p, c, delay, true);
            let crash = r.min_z() < 0.05;
            let ok = !crash && r.rms(6.0, 8.0) < 0.10;
            out.crash[j] += crash as usize;
            out.ok[j] += ok as usize;
            out.e_arm[j].push(pt.err_at(delay));
            out.e_late[j].push(pt.max_err(delay + 2.0, 8.0));
            out.v_late[j].push(max_verr(&pt, delay + 2.0, 8.0));
            out.switch[j].push(ot.qa_switch);
            if j == 1 {
                out.fp100.push(fingerprint(&r, &pt));
            }
            if c.with_ref {
                let (rf, _, _) = flight(d, &p, c, delay, false);
                let dd = departure_in(&r, &rf, delay, 8.0 + 1.0);
                if ok {
                    out.d_ok[j].push(dd);
                    out.d_early[j].push(departure_in(&r, &rf, delay, delay + 2.0));
                    out.d_late[j].push(departure_in(&r, &rf, delay + 2.0, 8.0 + 1.0));
                    out.ok_pos[j] += (dd < L_POS) as usize; // false for NaN
                }
            }
        }
    }
    out
}

fn p95(v: &[f32]) -> f32 {
    let mut x = v.to_vec();
    if x.is_empty() || x.iter().any(|a| a.is_nan()) {
        return f32::NAN;
    }
    x.sort_by(f32::total_cmp);
    x[(x.len() * 95 / 100).min(x.len() - 1)]
}
fn p95_mm(v: &[f32]) -> String {
    format!("{:.2}", mm(p95(v)))
}

// ---------------------------------------------------------------------------------------------------------------------
// Every row, run on a pool of threads; nothing is printed until the controls pass.

#[derive(Clone, Copy, Debug)]
enum Job {
    T(Tc),
    Hc(Hc),
}
enum Res {
    T(Box<TRow>),
    Hc(Vec<OneHc>),
}

fn par_run(jobs: &[Job], ds: &[Draw]) -> Vec<Res> {
    let next = AtomicUsize::new(0);
    let out: Mutex<Vec<Option<Res>>> = Mutex::new((0..jobs.len()).map(|_| None).collect());
    let workers = std::thread::available_parallelism().map_or(4, |n| n.get());
    std::thread::scope(|sc| {
        for _ in 0..workers {
            sc.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                if i >= jobs.len() {
                    break;
                }
                let r = match jobs[i] {
                    Job::T(c) => Res::T(Box::new(run_t_row(c, ds))),
                    Job::Hc(c) => Res::Hc(run_hc_row(c)),
                };
                out.lock().unwrap()[i] = Some(r);
            });
        }
    });
    out.into_inner().unwrap().into_iter().map(|r| r.expect("every job ran")).collect()
}

fn hc_key(c: Hc) -> String {
    format!("{c:?}")
}
fn t_key(c: Tc) -> String {
    format!("{c:?}")
}

fn hc_jobs(f: Filt, c: Cand) -> Vec<Hc> {
    let mut v = Vec::new();
    let h = |s, closed, l, b| Hc { s, f, c, closed, l, b };
    for s in [Scen::H, Scen::C] {
        v.push(h(s, false, None, 0.0));
        v.push(h(s, true, None, 0.0));
        for l in LS_HC {
            v.push(h(s, true, Some(l), 0.0));
        }
        if f == Filt::Bias {
            for b in BS {
                v.push(h(s, true, None, b));
                for l in &LS_HC[..3] {
                    v.push(h(s, true, Some(*l), b));
                }
            }
        }
    }
    v
}
fn t_jobs(f: Filt, c: Cand) -> Vec<Tc> {
    LS_T.iter().map(|&l| Tc { f, c, l, with_ref: LS_D.contains(&l) }).collect()
}

struct All {
    hc: HashMap<String, Vec<OneHc>>,
    t: HashMap<String, TRow>,
}
impl All {
    fn hc(&self, s: Scen, f: Filt, c: Cand, closed: bool, l: Option<f32>, b: f32) -> &[OneHc] {
        &self.hc[&hc_key(Hc { s, f, c, closed, l, b })]
    }
    fn t(&self, f: Filt, c: Cand, l: f32) -> &TRow {
        let c = if f == Filt::E2 { Cand::One(QA_E2) } else { c };
        &self.t[&t_key(Tc { f, c, l, with_ref: LS_D.contains(&l) })]
    }
    /// The outage rows' departures, against the same candidate, filter, scenario and bias with no outage.
    fn dep(&self, s: Scen, f: Filt, c: Cand, l: f32, b: f32) -> Vec<f32> {
        departure_hc(self.hc(s, f, c, true, Some(l), b), self.hc(s, f, c, true, None, b), l)
    }
}

fn print_hc_row(name: &str, r: &[OneHc], dep: Option<&[f32]>, l: Option<f32>) {
    match l {
        None => println!(
            "{name} | RMS_e over [{}, {}) worst {:.2} mm median {:.2} mm | speed min {:.3} m/s | track RMS worst {:.2} mm | kills {}",
            W.0,
            W.1,
            mm(worst(r.iter().map(|o| o.rms_e))),
            mm(median(r.iter().map(|o| o.rms_e))),
            lowest(r.iter().map(|o| o.speed)),
            mm(worst(r.iter().map(|o| o.track))),
            r.iter().filter(|o| o.killed).count()
        ),
        Some(l) => println!(
            "{name} | max |e| over [{T_OUT}, {}) worst {:.2} mm median {:.2} mm | max |p - p_ref| worst {:.2} mm | RMS_e after worst {:.2} mm | kills {} | speed min {:.3} m/s",
            T_OUT + l + 1.0,
            mm(worst(r.iter().map(|o| o.max_out))),
            mm(median(r.iter().map(|o| o.max_out))),
            mm(worst(dep.unwrap_or(&[]).iter().cloned())),
            mm(worst(r.iter().map(|o| o.rms_after))),
            r.iter().filter(|o| o.killed).count(),
            lowest(r.iter().map(|o| o.speed)),
        ),
    }
}

fn print_t_row(name: &str, r: &TRow, with_ref: bool, diag: bool) {
    for (j, &d) in DELAYS.iter().enumerate() {
        let mut s = format!("{name} | {:.0} ms | E9 ok {} (crash {}) | |e| at arming p95 {} mm", d * 1000.0, r.ok[j], r.crash[j], p95_mm(&r.e_arm[j]));
        if with_ref {
            s += &format!(" | ok_pos {} | D over ok throws p95 {} mm worst {:.2} mm", r.ok_pos[j], p95_mm(&r.d_ok[j]), mm(worst(r.d_ok[j].iter().cloned())));
        }
        if diag {
            s += &format!(
                " | D over [arm, arm + 2) p95 {} mm, over [arm + 2, 8) p95 {} mm | over [arm + 2, 8): max |e| p95 {} mm, max |v_hat - v| p95 {} mm/s",
                p95_mm(&r.d_early[j]),
                p95_mm(&r.d_late[j]),
                p95_mm(&r.e_late[j]),
                p95_mm(&r.v_late[j])
            );
        }
        let sw: Vec<f32> = r.switch[j].iter().flatten().cloned().collect();
        if !sw.is_empty() {
            s += &format!(" | S switched back in {} of {}, after arming median {:.2} s p95 {:.2} s", sw.len(), r.switch[j].len(), median(sw.iter().cloned()), p95(&sw));
        }
        println!("{s}");
    }
}

/// N1 at one delay: D p95 `x` <= 1.10 x E2 mode's `y`; false for NaN.
fn n1_cell(x: f32, y: f32) -> bool {
    x <= N1_X * y
}

/// The registered lines for one candidate and filter: (line, verdict shown, passed).
fn lines_for(a: &All, f: Filt, c: Cand) -> Vec<(String, String, bool)> {
    let mut v = Vec::new();
    let verdict = |ok: bool| if ok { "PASS" } else { "FAIL" }.to_string();
    let (r1, r2, r3, r4) = (a.hc(Scen::H, f, c, false, None, 0.0), a.hc(Scen::C, f, c, false, None, 0.0), a.hc(Scen::H, f, c, true, None, 0.0), a.hc(Scen::C, f, c, true, None, 0.0));
    let guard = |ok: bool, rs: &[&[OneHc]]| if rs.iter().all(|r| speed_ok(r)) { verdict(ok) } else { "VOID (speed guard)".to_string() };
    let l1 = every_below(r1, L_STATIC);
    let l2 = every_below(r2, L_MOVING) && speed_ok(r2);
    let l3 = every_below(r3, L_STATIC) && r3.iter().all(|o| !o.killed && o.track < L_E1);
    let l4 = every_below(r4, L_MOVING) && r4.iter().all(|o| !o.killed) && speed_ok(r4);
    v.push(("R1 open H, RMS_e < 30 mm every seed".to_string(), verdict(l1), l1));
    v.push(("R2 open C, RMS_e < 50 mm every seed, speed >= 0.8 m/s".to_string(), guard(l2, &[r2]), l2));
    v.push(("R3 closed H, RMS_e < 30 mm, not killed, track RMS < 100 mm, every seed".to_string(), verdict(l3), l3));
    v.push(("R4 closed C, RMS_e < 50 mm, not killed, speed >= 0.8 m/s, every seed".to_string(), guard(l4, &[r4]), l4));
    for (s, after, o) in [(Scen::H, L_STATIC, "O1"), (Scen::C, L_MOVING, "O2")] {
        for l in &LS_HC[..3] {
            let r = a.hc(s, f, c, true, Some(*l), 0.0);
            let mut ok = out_line(r, &a.dep(s, f, c, *l, 0.0), after);
            if s == Scen::C {
                ok &= speed_ok(r);
            }
            let shown = if s == Scen::C { guard(ok, &[r]) } else { verdict(ok) };
            v.push((format!("{o} closed {}, L = {l} s: max |e| and max |p - p_ref| < 100 mm, RMS_e after < {} mm, not killed, every seed", tag(s), mm(after)), shown, ok));
        }
    }
    for l in LS_T {
        let r = a.t(f, c, l);
        let ok = r.ok.iter().all(|&n| n >= LINE_OK);
        v.push((format!("O3 closed T, L = {l} s: ok {:?} of {N}, each >= {LINE_OK}", r.ok), verdict(ok), ok));
    }
    if f == Filt::Bias {
        for b in BS {
            for (s, after) in [(Scen::H, L_STATIC), (Scen::C, L_MOVING)] {
                let rr = a.hc(s, f, c, true, None, b);
                let ref_ok = every_below(rr, after) && rr.iter().all(|o| !o.killed);
                for l in &LS_HC[..3] {
                    let r = a.hc(s, f, c, true, Some(*l), b);
                    let mut ok = out_line(r, &a.dep(s, f, c, *l, b), after) && ref_ok;
                    let shown = if s == Scen::C {
                        ok &= speed_ok(r) && speed_ok(rr);
                        guard(ok, &[r, rr])
                    } else {
                        verdict(ok)
                    };
                    v.push((format!("B1 closed {}, b = {b} rad/s, L = {l} s: O's terms, and the no-outage run's RMS_e < {} mm, not killed, every seed", tag(s), mm(after)), shown, ok));
                }
            }
        }
        for s in [Scen::H, Scen::C] {
            let w = worst(a.hc(s, f, c, true, Some(1.0), B2_B).iter().map(|o| o.max_out));
            let ok = w < L_MOVING; // false for NaN
            v.push((format!("B2 closed {}, b = {B2_B} rad/s, L = 1.0 s: worst max |e| {:.2} mm < 50 mm", tag(s), mm(w)), verdict(ok), ok));
        }
    }
    let p = if f == Filt::Tilt { "P1" } else { "P2" };
    for l in LS_D {
        let r = a.t(f, c, l);
        let ok = r.ok_pos.iter().all(|&n| n >= LINE_OK);
        v.push((format!("{p} T, L = {l} s: ok_pos {:?} of {N}, each >= {LINE_OK}", r.ok_pos), verdict(ok), ok));
    }
    for l in LS_D {
        let (r, e2) = (a.t(f, c, l), a.t(Filt::E2, c, l));
        let mut ok = true;
        let mut cells = Vec::new();
        for j in 0..3 {
            let (x, y) = (p95(&r.d_ok[j]), p95(&e2.d_ok[j]));
            let cell = n1_cell(x, y);
            ok &= cell;
            cells.push(format!("{:.2} vs {:.2} x {N1_X} = {:.2}", mm(x), mm(y), mm(N1_X * y)));
        }
        v.push((format!("N1 T, L = {l} s: D p95 vs E2 mode's at {DELAYS:?} s: {}", cells.join("; ")), verdict(ok), ok));
    }
    v
}

fn main() {
    let t_start = std::time::Instant::now();
    let (_, imu0, _, lh0) = e2_case(e2_hover, 0);
    println!(
        "E2-sim-qa | domain: closed loop estimated-state sim; open-loop rows, p_ref and controls fly the position controller on the truth (attitude estimated); \
         IMU-, Lighthouse- and hand-model sim; every parameter PLACEHOLDER | {}",
        provenance::line()
    );
    println!(
        "tilt mode {:?} | bias mode {:?} | E2 mode {:?} | accel_psd (q_a) per candidate",
        TiltPosParams { sigma: lh0.fix.sigma, ..TiltPosParams::default() },
        BiasPosParams { sigma: lh0.fix.sigma, ..BiasPosParams::default() },
        PosEstParams { sigma: lh0.fix.sigma, accel_psd: QA_E2, ..PosEstParams::default() },
    );
    println!("candidates: {} | S = {:?} (throws only, from release)", CANDS.map(cname).join(", "), QaSchedule::default());
    println!(
        "Mahony {:?}; IMU noise gyro {NOISE} rad/s, accel {} m/s^2; start error {:?} m; H, C: seeds i = 0-{} (gyro 1600 + i, accel 1700 + i, Lighthouse 1800 + i), 20 s, \
         outage over [{T_OUT}, {T_OUT} + L), L = {LS_HC:?} s, bias b = {BS:?} rad/s along the i-th unit vector of Rng({BIAS_DIR_SEED})",
        MahonyGains::default(),
        imu0.accel_noise,
        E2_P0_ERR,
        SEEDS - 1
    );
    println!(
        "T: n={N}, IC seed {IC_SEED}, release {:?} m, setpoint z 1.5 m, 8 s, arm delays {DELAYS:?} s; hand (PLACEHOLDER) hold 3.0 s, turn 1.0 s, \
         wind-up T_w 0.3 s A 0.5 g Om 4 rad/s (dirs seed {HAND_DIR_SEED}); cover f {F_COVER} (seed {COVER_SEED}) and all over the last L = {LS_T:?} s; \
         seeds pre-release gyro {PRE_GYRO_SEED} accel {PRE_ACCEL_SEED} Lighthouse {LH_PRE_SEED}, flight gyro {FLIGHT_GYRO_SEED} accel {FLIGHT_ACCEL_SEED} \
         Lighthouse {LH_FLIGHT_SEED}, dropout {DROPOUT} s; p_ref at L = {LS_D:?} s; D = max |p - p_ref| from the arm delay to 8 s",
        p_release()
    );

    let mut jobs: Vec<Job> = Vec::new();
    for f in [Filt::Tilt, Filt::Bias] {
        for c in CANDS {
            jobs.extend(t_jobs(f, c).into_iter().map(Job::T));
        }
    }
    for l in LS_D {
        jobs.push(Job::T(Tc { f: Filt::E2, c: Cand::One(QA_E2), l, with_ref: true }));
    }
    for f in [Filt::Tilt, Filt::Bias] {
        for c in CANDS {
            jobs.extend(hc_jobs(f, c).into_iter().map(Job::Hc));
        }
    }
    let ds = draws();
    let res = par_run(&jobs, &ds);
    let mut all = All { hc: HashMap::new(), t: HashMap::new() };
    for (j, r) in jobs.iter().zip(res) {
        match (j, r) {
            (Job::T(c), Res::T(r)) => {
                all.t.insert(t_key(*c), *r);
            }
            (Job::Hc(c), Res::Hc(r)) => {
                all.hc.insert(hc_key(*c), r);
            }
            _ => unreachable!(),
        }
    }
    let a = &all;

    // ---- Controls.
    let mut void = Vec::new();
    println!("\ncontrols");
    let mut k0 = Vec::new();
    // K0's references, computed at this commit by the code that printed them (session 31, #50; until then pinned here,
    // three repointed by hand in session 27, f7757e6): E2-sim-out's rows (`bin/pos_out`'s harness), E2-sim-bias's
    // (`bin/pos_bias`'s), E9-sim-pos's (`bin/throw_pos`'s) and one row of `throw_pos --diag`.
    let e2 = refrows::E2Rows::run(&refrows::E2Names {
        out_hc: &[
            "R1 H open", "R2 C open", "R3 H closed", "R4 C closed", "O H closed L=1", "O C closed L=1",
            "A1 tilt q_a 0.01 H closed L=1", "A1 tilt q_a 0.01 C closed L=1",
        ],
        out_t: &["T tilt L=0", "T tilt L=0.3", "T tilt L=0.5", "T tilt L=1"],
        bias_hc: &["O H closed L=1", "O C closed L=1", "B b=0.01 H closed L=1", "B b=0.01 C closed L=1"],
        pos: &["tilt L=0", "bias L=0", "E2 L=0"],
        diag: &["D4 tilt q_a 0.01 L=0"],
        ..Default::default()
    });
    let f2 = |x: f32| format!("{:.2}", mm(x));
    let wmax = |r: &[OneHc]| f2(worst(r.iter().map(|o| o.max_out)));
    let wdep = |d: Vec<f32>| f2(worst(d.into_iter()));
    for (n, s, refn) in [("R1", (Scen::H, false), "R1 H open"), ("R2", (Scen::C, false), "R2 C open"), ("R3", (Scen::H, true), "R3 H closed"), ("R4", (Scen::C, true), "R4 C closed")] {
        k0.push((format!("base tilt {n} RMS_e worst"), f2(worst(a.hc(s.0, Filt::Tilt, BASE, s.1, None, 0.0).iter().map(|o| o.rms_e))), e2.out_rms(refn)));
    }
    k0.push(("base tilt R3 track RMS worst".to_string(), f2(worst(a.hc(Scen::H, Filt::Tilt, BASE, true, None, 0.0).iter().map(|o| o.track))), e2.out_track("R3 H closed")));
    for (s, o, refn) in [(Scen::H, "O H closed L=1", "R3 H closed"), (Scen::C, "O C closed L=1", "R4 C closed")] {
        k0.push((format!("base tilt {} L = 1.0 worst max |e|", tag(s)), wmax(a.hc(s, Filt::Tilt, BASE, true, Some(1.0), 0.0)), e2.out_max(o)));
        k0.push((format!("base tilt {} L = 1.0 worst departure", tag(s)), wdep(a.dep(s, Filt::Tilt, BASE, 1.0, 0.0)), e2.out_dep(o, refn, 1.0)));
    }
    for l in LS_T {
        k0.push((format!("base tilt T L = {l} ok"), format!("{:?}", a.t(Filt::Tilt, BASE, l).ok), format!("{:?}", e2.out_ok(&format!("T tilt L={l}")))));
    }
    let e_arm: Vec<String> = (0..3).map(|j| p95_mm(&a.t(Filt::Tilt, BASE, 0.0).e_arm[j])).collect();
    k0.push(("base tilt T L = 0 |e| at arming p95".to_string(), e_arm.join(" / "), e2.out_arm("T tilt L=0").join(" / ")));
    for (b, o_h, o_c) in [(0.0, "O H closed L=1", "O C closed L=1"), (0.01, "B b=0.01 H closed L=1", "B b=0.01 C closed L=1")] {
        for (s, o) in [(Scen::H, o_h), (Scen::C, o_c)] {
            k0.push((format!("base bias {} b = {b} L = 1.0 worst max |e|", tag(s)), wmax(a.hc(s, Filt::Bias, BASE, true, Some(1.0), b)), e2.bias_max(o)));
        }
    }
    let d_p95 = |f: Filt, c: Cand| (0..3).map(|j| p95_mm(&a.t(f, c, 0.0).d_ok[j])).collect::<Vec<_>>().join(" / ");
    k0.push(("base tilt T L = 0 D p95".to_string(), d_p95(Filt::Tilt, BASE), e2.pos_d("tilt L=0").join(" / ")));
    k0.push(("base bias T L = 0 D p95".to_string(), d_p95(Filt::Bias, BASE), e2.pos_d("bias L=0").join(" / ")));
    k0.push(("E2 mode T L = 0 D p95".to_string(), d_p95(Filt::E2, BASE), e2.pos_d("E2 L=0").join(" / ")));
    let q2 = Cand::One(1e-2);
    for (s, o) in [(Scen::H, "A1 tilt q_a 0.01 H closed L=1"), (Scen::C, "A1 tilt q_a 0.01 C closed L=1")] {
        k0.push((format!("q_a 1e-2 tilt {} L = 1.0 worst max |e|", tag(s)), wmax(a.hc(s, Filt::Tilt, q2, true, Some(1.0), 0.0)), e2.out_max(o)));
    }
    // This cell is an unregistered tripwire, not a registered row (session 32): its reference is `throw_pos --diag`'s D4
    // row, E9-sim-pos's unregistered diagnostic (session 21, 719a87d), which no registration covers. It was pinned here at
    // 42d7a1f as 28.30 / 28.34 / 27.69 mm; since session 31 it is recomputed by `bin/throw_pos`'s `diag_row`. A mismatch
    // says this binary's tilt-mode throws no longer match that diagnostic's, not that a registered result moved.
    k0.push(("q_a 1e-2 tilt T L = 0 D p95".to_string(), d_p95(Filt::Tilt, q2), e2.diag_d("D4 tilt q_a 0.01 L=0").join(" / ")));
    let mut k0_ok = true;
    for (n, got, want) in &k0 {
        let ok = got == want;
        k0_ok &= ok;
        println!("K0 {n}: {got} (printed {want}): {}", if ok { "ok" } else { "MISMATCH" });
    }
    if !k0_ok {
        void.push("K0");
    }
    let mut k1_ok = true;
    for f in [Filt::Tilt, Filt::Bias] {
        let n1 = lines_for(a, f, BASE).into_iter().find(|(n, _, _)| n.starts_with("N1 T, L = 0 s")).unwrap();
        let fails_every = (0..3).all(|j| !n1_cell(p95(&a.t(f, BASE, 0.0).d_ok[j]), p95(&a.t(Filt::E2, BASE, 0.0).d_ok[j])));
        k1_ok &= fails_every && !n1.2;
        println!("K1 base {f:?} mode fails N1 at L = 0 at every delay: {} ({}): {}", n1.1, n1.0, if fails_every && !n1.2 { "ok" } else { "MISMATCH" });
    }
    if !k1_ok {
        void.push("K1");
    }
    let mut k2_bad = Vec::new();
    let mut k2_rows = 0;
    for f in [Filt::Tilt, Filt::Bias] {
        for h in hc_jobs(f, Cand::S) {
            let (s, b) = (&a.hc[&hc_key(h)], &a.hc[&hc_key(Hc { c: BASE, ..h })]);
            k2_rows += 1;
            if s.iter().zip(b).any(|(x, y)| x.fp != y.fp) || s.len() != b.len() {
                k2_bad.push(hc_key(h));
            }
        }
    }
    let mut k2_t = Vec::new();
    for f in [Filt::Tilt, Filt::Bias] {
        let (s, b) = (&a.t(f, Cand::S, 0.0).fp100, &a.t(f, BASE, 0.0).fp100);
        let differ = s.iter().zip(b).filter(|(x, y)| x != y).count();
        if differ != N {
            k2_bad.push(format!("{f:?} T: {differ} of {N} differ"));
        }
        k2_t.push(format!("{f:?} {differ} of {N}"));
    }
    println!(
        "K2 S's H and C rows bit-equal to base's: {} of {k2_rows} rows; S's throws differ from base's at 100 ms, L = 0: {}: {}",
        k2_rows - k2_bad.iter().filter(|x| x.starts_with("Hc")).count(),
        k2_t.join(", "),
        if k2_bad.is_empty() { "ok".to_string() } else { format!("MISMATCH ({})", k2_bad.join("; ")) }
    );
    if !k2_bad.is_empty() {
        void.push("K2");
    }
    let mut k3_ok = true;
    for f in [Filt::Tilt, Filt::Bias] {
        let n: Vec<usize> = (0..3).map(|j| a.t(f, Cand::S, 0.0).switch[j].iter().filter(|x| x.is_some()).count()).collect();
        let ok = n.iter().all(|&x| x >= 1);
        k3_ok &= ok;
        println!("K3 S {f:?} mode, L = 0: throws whose q_a went back to low before 8 s {n:?} of {N}, each >= 1: {}", if ok { "ok" } else { "MISMATCH" });
    }
    if !k3_ok {
        void.push("K3");
    }
    if !void.is_empty() {
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }

    // ---- Rows.
    for f in [Filt::Tilt, Filt::Bias] {
        for c in CANDS {
            let name = format!("{f:?} {}", cname(c));
            println!("\nrows: {name} (H and C worst over {SEEDS} seeds; T {N} throws per cell)");
            for s in [Scen::H, Scen::C] {
                print_hc_row(&format!("{name} | {} open", tag(s)), a.hc(s, f, c, false, None, 0.0), None, None);
                print_hc_row(&format!("{name} | {} closed", tag(s)), a.hc(s, f, c, true, None, 0.0), None, None);
                for l in LS_HC {
                    print_hc_row(&format!("{name} | {} closed L={l}", tag(s)), a.hc(s, f, c, true, Some(l), 0.0), Some(&a.dep(s, f, c, l, 0.0)), Some(l));
                }
                if f == Filt::Bias {
                    for b in BS {
                        print_hc_row(&format!("{name} | {} closed b={b}", tag(s)), a.hc(s, f, c, true, None, b), None, None);
                        for l in &LS_HC[..3] {
                            print_hc_row(&format!("{name} | {} closed b={b} L={l}", tag(s)), a.hc(s, f, c, true, Some(*l), b), Some(&a.dep(s, f, c, *l, b)), Some(*l));
                        }
                    }
                }
            }
            for l in LS_T {
                print_t_row(&format!("{name} | T L={l}"), a.t(f, c, l), LS_D.contains(&l), l == 0.0);
            }
        }
    }
    println!("\nrows: E2 mode (E2-sim's filter, q_a {QA_E2}; the reference)");
    for l in LS_D {
        print_t_row(&format!("E2 mode | T L={l}"), a.t(Filt::E2, BASE, l), true, l == 0.0);
    }

    // ---- Lines.
    println!("\nlines (per candidate and filter; every recorded line and verdict stays as it is)");
    let mut verdicts: HashMap<String, bool> = HashMap::new();
    for f in [Filt::Tilt, Filt::Bias] {
        for c in CANDS {
            let ls = lines_for(a, f, c);
            let pass = ls.iter().all(|x| x.2);
            for (n, shown, _) in &ls {
                println!("{f:?} {} | {n}: {shown}", cname(c));
            }
            println!("{f:?} {}: {} ({} of {} lines PASS)", cname(c), if pass { "PASS" } else { "not PASS" }, ls.iter().filter(|x| x.2).count(), ls.len());
            verdicts.insert(format!("{f:?} {c:?}"), pass);
        }
    }
    println!("\nsummary");
    for f in [Filt::Tilt, Filt::Bias] {
        let row: Vec<String> = CANDS.iter().map(|&c| format!("{} {}", cname(c), if verdicts[&format!("{f:?} {c:?}")] { "PASS" } else { "not PASS" })).collect();
        println!("{f:?} mode: {}", row.join(" | "));
        let one = CANDS.iter().filter(|&&c| matches!(c, Cand::One(q) if q != QA_BASE)).find(|&&c| verdicts[&format!("{f:?} {c:?}")]);
        let reading = match one {
            Some(&c) => format!("one q_a serves both; the smallest passing value is {}", cname(c)),
            None if verdicts[&format!("{f:?} {:?}", Cand::S)] => "a q_a that changes after release (S) serves both; one q_a does not".to_string(),
            None => "neither one q_a nor S serves both".to_string(),
        };
        println!("{f:?} mode reading (registered rule): {reading}");
    }
    println!("elapsed {:.1} s", t_start.elapsed().as_secs_f64());
}
