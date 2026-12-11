//! `bin/pos_out`'s harness: its code outside `main`, moved here unchanged but for `pub` in session 31 (#50) so that
//! other binaries' controls can compute this experiment's rows at run time (`crate::refrows`).
use murmur_core::control::PositionGains;
use murmur_core::estimator::{Mahony, MahonyGains, ThrowAccelPolicy};
use murmur_core::lighthouse::MAX_SENSORS;
use murmur_core::math::{Quat, V3};
use murmur_core::position::{PosEstParams, PosEstimator};
use murmur_core::tiltpos::TiltPosParams;
use crate::*;

pub const SEEDS: u64 = 20;
pub const W: (f32, f32) = (10.0, 20.0);
pub const L_STATIC: f32 = 0.03; // m, E2
pub const L_MOVING: f32 = 0.05; // m, E2
pub const L_E1: f32 = 0.10; // m, E1-sim; also the outage line
pub const MIN_SPEED: f32 = 0.8; // m/s
pub const T_OUT: f32 = 12.0; // s, outage start in H and C
pub const LS_HC: [f32; 4] = [0.25, 0.5, 1.0, 2.0]; // the last is informational
pub const LS_T: [f32; 5] = [0.0, 0.3, 0.5, 1.0, 2.0]; // the last is informational
pub const DELAYS: [f32; 3] = [0.05, 0.10, 0.15];
pub const N: usize = 300;
pub const LINE_OK: usize = 285;
pub const IC_SEED: u64 = 42;
pub const HAND_DIR_SEED: u64 = 43;
pub const COVER_SEED: u64 = 67;
pub const BIAS_DIR_SEED: u64 = 7;
pub const PRE_GYRO_SEED: u64 = 31;
pub const PRE_ACCEL_SEED: u64 = 37;
pub const LH_PRE_SEED: u64 = 79;
pub const LH_FLIGHT_SEED: u64 = 83;
pub const FLIGHT_GYRO_SEED: u64 = 11;
pub const FLIGHT_ACCEL_SEED: u64 = 13;
pub const NOISE: f32 = 0.05; // gyro rad/s and accelerometer m/s^2, PLACEHOLDER
pub const DROPOUT: f32 = 0.3; // s after release
pub const F_COVER: f32 = 0.25;
pub const BIAS: f32 = 0.01; // rad/s, stress row
pub const QA_E2: f32 = 0.01;
pub const QA_TILT: f32 = 1e-4;

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Scen {
    H,
    C,
}
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Mode {
    E2,
    Tilt,
    /// `--diag` only: E2-sim's filter, Mahony's accelerometer off, no tilt correction.
    AccelOff,
}

pub fn setpoint(s: Scen) -> fn(f32) -> V3 {
    match s {
        Scen::H => e2_hover,
        Scen::C => e2_circle,
    }
}

pub fn unit(rng: &mut Rng) -> V3 {
    V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized()
}

/// The i-th bias direction of Rng(7) (seed index or throw index).
pub fn bias_dirs(n: usize) -> Vec<V3> {
    let mut r = Rng::new(BIAS_DIR_SEED);
    (0..n).map(|_| unit(&mut r)).collect()
}

pub fn est_for(mode: Mode, qa: f32, sigma: f32, p0: V3) -> OutState {
    match mode {
        Mode::E2 => OutState::e2(PosEstParams { sigma, accel_psd: qa, ..PosEstParams::default() }, p0),
        Mode::Tilt => OutState::tilt(TiltPosParams { sigma, accel_psd: qa, ..TiltPosParams::default() }, p0),
        Mode::AccelOff => OutState::E2AccelOff(PosEstimator::new(PosEstParams { sigma, accel_psd: qa, ..PosEstParams::default() }, p0, V3::ZERO)),
    }
}

pub fn fingerprint(r: &Report) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for s in &r.trace {
        for b in [s.t, s.p.x, s.p.y, s.p.z, s.p_des.x, s.p_des.y, s.p_des.z, s.tilt, s.sat as u8 as f32].map(f32::to_bits) {
            h = (h ^ b as u64).wrapping_mul(0x100000001b3);
        }
    }
    h ^ (r.killed as u64)
}

/// Bit-equal traces and kill flags.
pub fn same_report(a: &Report, b: &Report) -> bool {
    a.killed == b.killed && a.trace.len() == b.trace.len() && fingerprint(a) == fingerprint(b)
}

// ---------------------------------------------------------------------------------------------------------------------
// H and C.

#[derive(Clone, Copy, Debug)]
pub struct Hc {
    pub s: Scen,
    pub mode: Mode,
    pub qa: f32,
    pub closed: bool,
    pub l: Option<f32>,
    pub bias: bool,
}

pub struct OneHc {
    pub rms_e: f32,
    pub max_e: f32,
    pub speed: f32,
    pub track: f32,
    pub killed: bool,
    pub fp: u64,
    pub max_out: f32,
    pub e_end: f32,
    pub rms_after: f32,
    pub tilt12: f32,
    pub head12: f32,
    pub p: Vec<V3>,
}

pub fn run_hc(c: Hc, i: u64, bias_dir: V3) -> OneHc {
    let qp = QuadParams::micro45();
    let (sc, mut imu, start, lh) = e2_case(setpoint(c.s), i);
    if c.bias {
        imu.gyro_bias = bias_dir * BIAS;
    }
    let est = est_for(c.mode, c.qa, lh.fix.sigma, e2_start().p + E2_P0_ERR);
    let outage = c.l.map(|l| (T_OUT, T_OUT + l));
    let run = OutRun::scenario(&lh, est, c.closed, outage);
    let (r, _, pt, ot) = simulate_out(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &run);
    let l = c.l.unwrap_or(0.0);
    let k12 = pt.samples.iter().position(|s| s.t >= T_OUT).unwrap_or(0);
    OneHc {
        rms_e: pt.rms_err(W.0, W.1),
        max_e: pt.max_err(W.0, W.1),
        speed: pt.mean_speed(W.0, W.1),
        track: r.rms(W.0, W.1),
        killed: r.killed,
        fp: fingerprint(&r),
        max_out: pt.max_err(T_OUT, T_OUT + l + 1.0),
        e_end: pt.err_at(T_OUT + l),
        rms_after: pt.rms_err(T_OUT + l + 1.0, W.1),
        tilt12: ot.tilt_err[k12],
        head12: ot.head_err[k12],
        p: pt.samples.iter().map(|s| s.p).collect(),
    }
}

pub fn run_hc_row(c: Hc) -> Vec<OneHc> {
    let dirs = bias_dirs(SEEDS as usize);
    (0..SEEDS).map(|i| run_hc(c, i, dirs[i as usize])).collect()
}

/// Largest value, NaN if any is NaN.
pub fn worst(v: impl Iterator<Item = f32>) -> f32 {
    v.fold(f32::NEG_INFINITY, |a, b| if a.is_nan() || b.is_nan() { f32::NAN } else { a.max(b) })
}
pub fn lowest(v: impl Iterator<Item = f32>) -> f32 {
    v.fold(f32::INFINITY, |a, b| if a.is_nan() || b.is_nan() { f32::NAN } else { a.min(b) })
}
pub fn median(v: impl Iterator<Item = f32>) -> f32 {
    let mut x: Vec<f32> = v.collect();
    if x.iter().any(|a| a.is_nan()) {
        return f32::NAN;
    }
    x.sort_by(f32::total_cmp);
    0.5 * (x[(x.len() - 1) / 2] + x[x.len() / 2])
}

/// max |p - p_ref| over [T_OUT, T_OUT + l + 1) per seed, against the same seed's reference run (same sample instants).
pub fn departure(r: &[OneHc], refs: &[OneHc], l: f32) -> Vec<f32> {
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

pub fn mm(x: f32) -> f32 {
    x * 1000.0
}

pub fn print_main(name: &str, r: &[OneHc], closed: bool) {
    print!(
        "{name} | RMS_e worst {:.2} mm median {:.2} mm | max |e| {:.2} mm | speed min {:.3} m/s",
        mm(worst(r.iter().map(|o| o.rms_e))),
        mm(median(r.iter().map(|o| o.rms_e))),
        mm(worst(r.iter().map(|o| o.max_e))),
        lowest(r.iter().map(|o| o.speed)),
    );
    if closed {
        print!(" | track RMS worst {:.2} mm | kills {}", mm(worst(r.iter().map(|o| o.track))), r.iter().filter(|o| o.killed).count());
    }
    println!();
}

pub fn print_out(name: &str, r: &[OneHc], dep: Option<&[f32]>, l: f32) {
    print!(
        "{name} | max |e| over [{T_OUT}, {}) worst {:.2} mm median {:.2} mm | |e| at {} s worst {:.2} mm",
        T_OUT + l + 1.0,
        mm(worst(r.iter().map(|o| o.max_out))),
        mm(median(r.iter().map(|o| o.max_out))),
        T_OUT + l,
        mm(worst(r.iter().map(|o| o.e_end))),
    );
    if let Some(d) = dep {
        print!(" | max |p - p_ref| worst {:.2} mm", mm(worst(d.iter().cloned())));
    }
    println!(
        " | RMS_e over [{}, {}) worst {:.2} mm | kills {} | speed min {:.3} m/s | at {T_OUT} s tilt err worst {:.2} mrad, heading err worst {:.2} mrad",
        T_OUT + l + 1.0,
        W.1,
        mm(worst(r.iter().map(|o| o.rms_after))),
        r.iter().filter(|o| o.killed).count(),
        lowest(r.iter().map(|o| o.speed)),
        mm(worst(r.iter().map(|o| o.tilt12))),
        mm(worst(r.iter().map(|o| o.head12))),
    );
}

pub fn every_below(r: &[OneHc], line: f32) -> bool {
    r.iter().all(|o| o.rms_e < line) // false for NaN
}

/// O1 / O2 at one L: every seed's max |e| and departure < 0.10 m, RMS_e after < `after`, not killed.
pub fn out_line(r: &[OneHc], dep: &[f32], after: f32) -> bool {
    r.iter().zip(dep).all(|(o, &d)| o.max_out < L_E1 && d < L_E1 && o.rms_after < after && !o.killed)
}

// ---------------------------------------------------------------------------------------------------------------------
// Throws.

pub fn target(_t: f32) -> V3 {
    V3::new(0.0, 0.0, 1.5)
}
pub fn none(_t: f32) -> V3 {
    V3::ZERO
}

/// The E9-sim initial-condition draw, in E9-sim's order (`bin/throw.rs`).
pub fn throw_state(rng: &mut Rng) -> (Quat, V3, V3) {
    let (max_spin, max_speed) = (8.0f32, 3.0f32);
    let q = Quat { w: rng.gauss(), x: rng.gauss(), y: rng.gauss(), z: rng.gauss() }.normalized();
    let dir = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let w = dir * (max_spin * (0.5 + 0.5 * (rng.gauss() / 3.0).abs().min(1.0)));
    let vd = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let v = vd * (max_speed * ((rng.gauss() / 3.0).abs().min(1.0)));
    (q, w, v)
}

pub fn p_release() -> V3 {
    V3::new(0.0, 0.0, 2.0)
}

pub struct Draw {
    pub q: Quat,
    pub w: V3,
    pub v: V3,
    pub wind: HandParams,
    pub cover: [bool; MAX_SENSORS],
    pub bdir: V3,
}

impl Draw {
    pub fn s0(&self) -> State {
        State { p: p_release(), v: self.v, q: self.q, w: self.w, thrust: [0.0; 4] }
    }
}

/// E9-sim-lh's cover: the `f` share of photodiodes with the lowest Rng(67) ranks.
pub fn covered(c: &[f32; MAX_SENSORS], f: f32) -> [bool; MAX_SENSORS] {
    let k = (f * MAX_SENSORS as f32).round() as usize;
    let mut out = [false; MAX_SENSORS];
    for i in 0..MAX_SENSORS {
        out[i] = c.iter().filter(|&&x| x < c[i]).count() < k;
    }
    out
}

pub fn draws() -> Vec<Draw> {
    let (mut rng, mut hrng, mut crng) = (Rng::new(IC_SEED), Rng::new(HAND_DIR_SEED), Rng::new(COVER_SEED));
    let dirs = bias_dirs(N);
    (0..N)
        .map(|i| {
            let (q, w, v) = throw_state(&mut rng);
            let (swing_dir, wobble_axis) = (unit(&mut hrng), unit(&mut hrng));
            let wind = HandParams { duration: 0.3, swing: 0.5, wobble: 4.0, swing_dir, wobble_axis };
            let c = [crng.uniform(), crng.uniform(), crng.uniform(), crng.uniform()];
            Draw { q, w, v, wind, cover: covered(&c, F_COVER), bdir: dirs[i] }
        })
        .collect()
}

pub fn lh_pre() -> LhSim {
    LhSim { seed: LH_PRE_SEED, rule: FitRule::Gated, ..LhSim::placeholder() }
}
pub fn lh_flight() -> LhSim {
    LhSim { seed: LH_FLIGHT_SEED, rule: FitRule::Gated, ..LhSim::placeholder() }
}
pub fn flight_sc() -> Scenario {
    Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: NOISE, seed: FLIGHT_GYRO_SEED }
}

#[derive(Clone, Copy, Debug)]
pub struct Tc {
    pub mode: Mode,
    pub l: f32,
    pub bias: bool,
}

#[derive(Default, Clone, Copy)]
pub struct Cell {
    pub ok: usize,
    pub crash: usize,
    pub unsettled: usize,
    pub killed: usize,
}

#[derive(Default)]
pub struct TRow {
    pub cells: [Cell; 3],
    pub e_arm: [Vec<f32>; 3],
    pub e_2s: [Vec<f32>; 3],
    pub unfixed: usize,
    /// C4 (E2 mode, L = 0): throws where `simulate_out` open loop equals `simulate_split`, per delay.
    pub c4_equal: [usize; 3],
    /// C6 (tilt mode, L = 0): throws whose closed-loop trace differs from the open-loop one at 100 ms.
    pub c6_differ: usize,
}

pub fn pre(d: &Draw, path: &PreReleasePath, truth: &[(V3, V3)], c: Tc) -> OutPre {
    let bias = if c.bias { d.bdir * BIAS } else { V3::ZERO };
    let imu = ImuParams { gyro_bias: bias, accel_noise: NOISE, accel_seed: PRE_ACCEL_SEED };
    let lh = lh_pre();
    let n = path.samples.len();
    let all_from = n - ((c.l / path.dt).round() as usize).min(n);
    let est = est_for(c.mode, if c.mode == Mode::E2 { QA_E2 } else { QA_TILT }, lh.fix.sigma, truth[0].0 + E2_P0_ERR);
    let start = Mahony::new(MahonyGains::default(), path.samples[0].q);
    pre_out(path, truth, &imu, NOISE, PRE_GYRO_SEED, ThrowAccelPolicy::default(), start, &lh, d.cover, all_from, path.table_end, est)
}

pub fn flight(d: &Draw, p: &OutPre, c: Tc, delay: f32, closed: bool, fit_truth: bool) -> (Report, EstStats, PosTrace) {
    let qp = QuadParams::micro45();
    let bias = if c.bias { d.bdir * BIAS } else { V3::ZERO };
    let imu = ImuParams { gyro_bias: bias, accel_noise: NOISE, accel_seed: FLIGHT_ACCEL_SEED };
    let lh = lh_flight();
    let run = OutRun {
        est: p.est,
        fw_stations: lh.stations,
        feedback: closed,
        fit_start_truth: fit_truth,
        outage: None,
        throw_mode: true,
        arm_delay: delay,
        dropout: DROPOUT,
    };
    let (r, st, pt, _) = simulate_out(&qp, &flight_sc(), d.s0(), imu, ThrowAccelPolicy::default(), p.m, lh, &run);
    (r, st, pt)
}

pub fn run_t_row(c: Tc, ds: &[Draw]) -> TRow {
    let qp = QuadParams::micro45();
    let mut out = TRow::default();
    for d in ds {
        let path = out_path(&d.wind, d.q, d.w, d.v);
        let truth = hand_truth(&path, p_release(), d.v);
        let p = pre(d, &path, &truth, c);
        if p.hold_used == 0 {
            out.unfixed += 1;
        }
        for (j, &delay) in DELAYS.iter().enumerate() {
            let (r, _, pt) = flight(d, &p, c, delay, true, false);
            let cell = &mut out.cells[j];
            if r.min_z() < 0.05 {
                cell.crash += 1;
            } else if r.rms(6.0, 8.0) < 0.10 {
                cell.ok += 1;
            } else {
                cell.unsettled += 1;
            }
            cell.killed += r.killed as usize;
            out.e_arm[j].push(pt.err_at(delay));
            out.e_2s[j].push(pt.max_err(0.0, 2.0));
            if c.l == 0.0 && !c.bias && c.mode == Mode::E2 {
                let (ro, so, _) = flight(d, &p, c, delay, false, true);
                let imu = ImuParams { gyro_bias: V3::ZERO, accel_noise: NOISE, accel_seed: FLIGHT_ACCEL_SEED };
                let att = Attitude::EstimatedFromStateLh { imu, policy: ThrowAccelPolicy::default(), start: p.m, lh: lh_flight(), dropout: DROPOUT };
                let (rs, ss) = simulate_split(&qp, &qp, V3::ZERO, &flight_sc(), d.s0(), delay, true, att, PositionGains::default());
                if same_report(&ro, &rs) && format!("{so:?}") == format!("{ss:?}") {
                    out.c4_equal[j] += 1;
                }
            }
            if c.l == 0.0 && !c.bias && c.mode == Mode::Tilt && j == 1 {
                let (ro, _, _) = flight(d, &p, c, delay, false, false);
                if fingerprint(&ro) != fingerprint(&r) {
                    out.c6_differ += 1;
                }
            }
        }
    }
    out
}

pub fn p95(v: &[f32]) -> f32 {
    let mut x = v.to_vec();
    if x.is_empty() || x.iter().any(|a| a.is_nan()) {
        return f32::NAN;
    }
    x.sort_by(f32::total_cmp);
    x[(x.len() * 95 / 100).min(x.len() - 1)]
}

pub fn print_t(name: &str, r: &TRow) {
    for (j, &d) in DELAYS.iter().enumerate() {
        let c = r.cells[j];
        println!(
            "{name} | {:.0} ms | ok {} crash {} unsettled {} killed {} | |e| at arming p95 {:.2} mm | max |e| over [0, 2) s p95 {:.2} mm | no update in the hold {}",
            d * 1000.0,
            c.ok,
            c.crash,
            c.unsettled,
            c.killed,
            mm(p95(&r.e_arm[j])),
            mm(p95(&r.e_2s[j])),
            r.unfixed
        );
    }
}

// ---------------------------------------------------------------------------------------------------------------------

/// `--diag`: NOT registered, attribution only, written after the registered result was recorded (945f28f). Does the tilt
/// correction matter, or is it enough to turn Mahony's accelerometer off? E2-sim's 6-state filter with the accelerometer
/// off and no tilt correction, closed loop, L = 1.0, each row against its own no-outage run.
pub fn diag() {
    println!(
        "E2-sim-out DIAGNOSTIC (not registered; accelerometer off without the tilt correction; no pass line) | domain: closed loop estimated-state sim; \
         IMU- and Lighthouse-model sim, every parameter PLACEHOLDER | {}",
        provenance::line()
    );
    let rows: Vec<(String, Scen, f32, bool)> = [(Scen::H, "H"), (Scen::C, "C")]
        .iter()
        .flat_map(|&(s, tag)| {
            [
                (format!("D1 accel off, E2 filter q_a {QA_E2} {tag} closed L=1"), s, QA_E2, false),
                (format!("D2 accel off, E2 filter q_a {QA_TILT} {tag} closed L=1"), s, QA_TILT, false),
                (format!("D3 accel off, E2 filter q_a {QA_TILT}, bias {BIAS} {tag} closed L=1"), s, QA_TILT, true),
            ]
        })
        .collect();
    let out: Vec<(Vec<OneHc>, Vec<OneHc>)> = std::thread::scope(|sc| {
        let h: Vec<_> = rows
            .iter()
            .map(|&(_, s, qa, bias)| {
                sc.spawn(move || {
                    let c = Hc { s, mode: Mode::AccelOff, qa, closed: true, l: Some(1.0), bias };
                    (run_hc_row(c), run_hc_row(Hc { l: None, ..c }))
                })
            })
            .collect();
        h.into_iter().map(|x| x.join().unwrap()).collect()
    });
    for ((name, ..), (r, refs)) in rows.iter().zip(&out) {
        print_out(name, r, Some(&departure(r, refs, 1.0)), 1.0);
        println!("    no-outage run: RMS_e over [{}, {}) worst {:.2} mm, kills {}", W.0, W.1, mm(worst(refs.iter().map(|o| o.rms_e))), refs.iter().filter(|o| o.killed).count());
    }
}

/// The T rows: main's list, moved here unchanged in session 31 (#50) so that `crate::refrows` runs the rows main prints, by name.
pub fn t_list() -> Vec<(String, Tc)> {
    let mut v: Vec<(String, Tc)> = LS_T.iter().map(|&l| (format!("T tilt L={l}"), Tc { mode: Mode::Tilt, l, bias: false })).collect();
    v.push(("T E2 mode L=0".into(), Tc { mode: Mode::E2, l: 0.0, bias: false }));
    v.push(("T E2 mode L=1".into(), Tc { mode: Mode::E2, l: 1.0, bias: false }));
    v.push((format!("T bias {BIAS} tilt L=1"), Tc { mode: Mode::Tilt, l: 1.0, bias: true }));
    v
}

/// The H and C rows: main's list, moved here unchanged in session 31 (#50) so that `crate::refrows` runs the rows main prints, by name.
pub fn hc_list() -> Vec<(&'static str, Hc)> {
    let mut v = Vec::new();
    let t = |s, closed, l| Hc { s, mode: Mode::Tilt, qa: QA_TILT, closed, l, bias: false };
    v.push(("R1 H open", t(Scen::H, false, None)));
    v.push(("R2 C open", t(Scen::C, false, None)));
    v.push(("R3 H closed", t(Scen::H, true, None)));
    v.push(("R4 C closed", t(Scen::C, true, None)));
    for (s, tag) in [(Scen::H, "H"), (Scen::C, "C")] {
        for l in LS_HC {
            v.push((Box::leak(format!("O {tag} closed L={l}").into_boxed_str()), t(s, true, Some(l))));
        }
        v.push((Box::leak(format!("open {tag} L=1").into_boxed_str()), t(s, false, Some(1.0))));
        let e2 = |qa, closed| Hc { s, mode: Mode::E2, qa, closed, l: Some(1.0), bias: false };
        v.push((Box::leak(format!("A0 E2 mode {tag} closed L=1").into_boxed_str()), e2(QA_E2, true)));
        v.push((Box::leak(format!("A1 tilt q_a 0.01 {tag} closed L=1").into_boxed_str()), Hc { qa: QA_E2, ..t(s, true, Some(1.0)) }));
        v.push((Box::leak(format!("A2 E2 q_a 1e-4 {tag} closed L=1").into_boxed_str()), e2(QA_TILT, true)));
        v.push((Box::leak(format!("bias {BIAS} {tag} closed L=1").into_boxed_str()), Hc { bias: true, ..t(s, true, Some(1.0)) }));
        v.push((Box::leak(format!("C2 E2 mode {tag} open L=1").into_boxed_str()), e2(QA_E2, false)));
    }
    v
}
