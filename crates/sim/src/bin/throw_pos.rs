//! E9-sim-pos (session 21, #52): throw recovery that a position estimate can fail. Registered in docs/EXPERIMENTS.md
//! (commit f21d3cb) before this binary existed. Domain: closed loop estimated-state sim; reference and control runs fly
//! the position controller on the truth (attitude still estimated). IMU-, Lighthouse- and hand-model sim, every number
//! PLACEHOLDER. Controls K0-K4 (mismatch: VOID, exit code 2, before any row or line is printed). E2-sim-out's throws
//! (`bin/pos_out`, `bin/pos_bias`), unchanged; each is flown twice, on the estimate and on the truth (p_ref).
//! The library compiles this file a second time as `murmur_sim::exp::throw_pos` (session 31, #50): other binaries' controls
//! run its rows, so a change here changes their references too.
use murmur_core::biaspos::BiasPosParams;
use murmur_core::estimator::{Mahony, MahonyGains, ThrowAccelPolicy};
use murmur_core::lighthouse::MAX_SENSORS;
use murmur_core::math::{Quat, V3};
use murmur_core::position::PosEstParams;
use murmur_core::tiltpos::TiltPosParams;
use murmur_sim::*;

pub const DELAYS: [f32; 3] = [0.05, 0.10, 0.15];
pub const N: usize = 300;
pub const LINE_OK: usize = 285;
pub const L_POS: f32 = 0.05; // m, E2's moving line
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
pub const QA_E2: f32 = 0.01;
pub const QA: f32 = 1e-4; // tilt and bias mode

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Mode {
    E2,
    Tilt,
    Bias,
    /// `--diag` only: tilt mode with E2 mode's q_a (0.01).
    TiltQaE2,
}

pub fn unit(rng: &mut Rng) -> V3 {
    V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized()
}

/// The i-th bias direction of Rng(7) (throw index).
pub fn bias_dirs(n: usize) -> Vec<V3> {
    let mut r = Rng::new(BIAS_DIR_SEED);
    (0..n).map(|_| unit(&mut r)).collect()
}

pub fn est_for(mode: Mode, sigma: f32, p0: V3) -> OutState {
    match mode {
        Mode::E2 => OutState::e2(PosEstParams { sigma, accel_psd: QA_E2, ..PosEstParams::default() }, p0),
        Mode::Tilt => OutState::tilt(TiltPosParams { sigma, accel_psd: QA, ..TiltPosParams::default() }, p0),
        Mode::Bias => OutState::bias(BiasPosParams { sigma, accel_psd: QA, ..BiasPosParams::default() }, p0),
        Mode::TiltQaE2 => OutState::tilt(TiltPosParams { sigma, accel_psd: QA_E2, ..TiltPosParams::default() }, p0),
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

/// One row: estimator, cover L, gyro bias b, whether the tested run flies on the estimate (else on the truth), and its
/// feedback offset along x, m.
#[derive(Clone, Copy, Debug)]
pub struct Tc {
    pub mode: Mode,
    pub l: f32,
    pub b: f32,
    pub on_est: bool,
    pub off: f32,
}

pub fn imu_for(d: &Draw, c: Tc, seed: u64) -> ImuParams {
    let bias = if c.b != 0.0 { d.bdir * c.b } else { V3::ZERO };
    ImuParams { gyro_bias: bias, accel_noise: NOISE, accel_seed: seed }
}

pub fn pre(d: &Draw, path: &PreReleasePath, truth: &[(V3, V3)], c: Tc) -> OutPre {
    let imu = imu_for(d, c, PRE_ACCEL_SEED);
    let lh = lh_pre();
    let n = path.samples.len();
    let all_from = n - ((c.l / path.dt).round() as usize).min(n);
    let est = est_for(c.mode, lh.fix.sigma, truth[0].0 + E2_P0_ERR);
    let start = Mahony::new(MahonyGains::default(), path.samples[0].q);
    pre_out(path, truth, &imu, NOISE, PRE_GYRO_SEED, ThrowAccelPolicy::default(), start, &lh, d.cover, all_from, path.table_end, est)
}

pub fn flight(d: &Draw, p: &OutPre, c: Tc, delay: f32, closed: bool, off: Option<V3>) -> (Report, PosTrace) {
    let qp = QuadParams::micro45();
    let imu = imu_for(d, c, FLIGHT_ACCEL_SEED);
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
    let (r, _, pt, _) = simulate_out_fb(&qp, &flight_sc(), d.s0(), imu, ThrowAccelPolicy::default(), p.m, lh, &run, off);
    (r, pt)
}

/// D: max |p - p_ref| over the trace samples at t >= `delay`. NaN if the traces' instants differ.
pub fn departure(r: &Report, rf: &Report, delay: f32) -> f32 {
    if r.trace.len() != rf.trace.len() || r.trace.iter().zip(&rf.trace).any(|(a, b)| a.t != b.t) {
        return f32::NAN;
    }
    r.trace.iter().zip(&rf.trace).filter(|(a, _)| a.t >= delay).map(|(a, b)| (a.p - b.p).norm()).fold(0.0, |m, x| if m.is_nan() || x.is_nan() { f32::NAN } else { m.max(x) })
}

#[derive(Default)]
pub struct TRow {
    pub ok: [usize; 3],
    pub ok_pos: [usize; 3],
    pub crash: [usize; 3],
    /// D for E9-ok throws, per delay.
    pub d_ok: [Vec<f32>; 3],
    pub e_arm: [Vec<f32>; 3],
    pub e_2s: [Vec<f32>; 3],
    pub stray: [Vec<f32>; 3],
    pub unfixed: usize,
    /// K4: throws whose tested trace differs from p_ref's at 100 ms.
    pub differ: usize,
}

pub fn run_row(c: Tc, ds: &[Draw]) -> TRow {
    let mut out = TRow::default();
    let off = if c.off != 0.0 { Some(V3::new(c.off, 0.0, 0.0)) } else { None };
    for d in ds {
        let path = out_path(&d.wind, d.q, d.w, d.v);
        let truth = hand_truth(&path, p_release(), d.v);
        let p = pre(d, &path, &truth, c);
        if p.hold_used == 0 {
            out.unfixed += 1;
        }
        for (j, &delay) in DELAYS.iter().enumerate() {
            let (r, pt) = flight(d, &p, c, delay, c.on_est, off);
            let (rf, _) = flight(d, &p, c, delay, false, None);
            let crash = r.min_z() < 0.05;
            let ok = !crash && r.rms(6.0, 8.0) < 0.10;
            let dd = departure(&r, &rf, delay);
            out.crash[j] += crash as usize;
            if ok {
                out.ok[j] += 1;
                out.d_ok[j].push(dd);
                if dd < L_POS {
                    out.ok_pos[j] += 1;
                }
            }
            out.e_arm[j].push(pt.err_at(delay));
            out.e_2s[j].push(pt.max_err(0.0, 2.0));
            out.stray[j].push(r.max_err(delay + 2.0, 8.0));
            if j == 1 && fingerprint(&r) != fingerprint(&rf) {
                out.differ += 1;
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
pub fn worst(v: &[f32]) -> f32 {
    v.iter().fold(f32::NEG_INFINITY, |a, &b| if a.is_nan() || b.is_nan() { f32::NAN } else { a.max(b) })
}
pub fn mm(x: f32) -> f32 {
    x * 1000.0
}

pub fn print_row(name: &str, r: &TRow) {
    for (j, &d) in DELAYS.iter().enumerate() {
        println!(
            "{name} | {:.0} ms | E9 ok {} (crash {}) | ok_pos {} | D over ok throws p95 {:.2} mm worst {:.2} mm | |e| at arming p95 {:.2} mm | max |e| over [0, 2) s p95 {:.2} mm | max |p - p_des| over [arm + 2, 8) p95 {:.2} mm | no update in the hold {}",
            d * 1000.0,
            r.ok[j],
            r.crash[j],
            r.ok_pos[j],
            mm(p95(&r.d_ok[j])),
            mm(worst(&r.d_ok[j])),
            mm(p95(&r.e_arm[j])),
            mm(p95(&r.e_2s[j])),
            mm(p95(&r.stray[j])),
            r.unfixed
        );
    }
}

/// The rows: main's list, moved out of `main` unchanged in session 31 (#50) so that `murmur_sim::refrows` runs the rows main prints, by name.
pub fn list() -> Vec<(&'static str, Tc)> {
    let est = |mode, l, b| Tc { mode, l, b, on_est: true, off: 0.0 };
    let truth_off = |off| Tc { mode: Mode::Tilt, l: 0.0, b: 0.0, on_est: false, off };
    vec![
        ("tilt L=0", est(Mode::Tilt, 0.0, 0.0)),
        ("tilt L=1", est(Mode::Tilt, 1.0, 0.0)),
        ("bias L=0", est(Mode::Bias, 0.0, 0.0)),
        ("bias L=1", est(Mode::Bias, 1.0, 0.0)),
        ("E2 L=0", est(Mode::E2, 0.0, 0.0)),
        ("E2 L=1", est(Mode::E2, 1.0, 0.0)),
        ("tilt b=0.01 L=1", est(Mode::Tilt, 1.0, 0.01)),
        ("bias b=0.01 L=1", est(Mode::Bias, 1.0, 0.01)),
        ("tilt L=2", est(Mode::Tilt, 2.0, 0.0)),
        ("bias L=2", est(Mode::Bias, 2.0, 0.0)),
        ("K1 truth +0.02 m", truth_off(0.02)),
        ("K2 truth +0.08 m", truth_off(0.08)),
        ("truth +0.04 m", truth_off(0.04)),
        ("truth +0.06 m", truth_off(0.06)),
        ("K3 tilt +0.08 m", Tc { off: 0.08, ..est(Mode::Tilt, 0.0, 0.0) }),
    ]
}

fn main() {
    let t_start = std::time::Instant::now();
    if std::env::args().any(|a| a == "--diag") {
        diag();
        println!("elapsed {:.1} s", t_start.elapsed().as_secs_f64());
        return;
    }
    let lh0 = lh_flight();
    println!(
        "E9-sim-pos | domain: closed loop estimated-state sim; reference and control runs fly the position controller on the truth (attitude estimated); \
         IMU-, Lighthouse- and hand-model sim; every parameter PLACEHOLDER | {}",
        provenance::line()
    );
    println!(
        "tilt mode {:?} | bias mode {:?} | E2 mode {:?}",
        TiltPosParams { sigma: lh0.fix.sigma, accel_psd: QA, ..TiltPosParams::default() },
        BiasPosParams { sigma: lh0.fix.sigma, accel_psd: QA, ..BiasPosParams::default() },
        PosEstParams { sigma: lh0.fix.sigma, accel_psd: QA_E2, ..PosEstParams::default() },
    );
    println!(
        "T: n={N}, IC seed {IC_SEED}, release {:?} m, setpoint z 1.5 m, 8 s, arm delays {DELAYS:?} s; hand (PLACEHOLDER) hold 3.0 s, turn 1.0 s, \
         wind-up T_w 0.3 s A 0.5 g Om 4 rad/s (dirs seed {HAND_DIR_SEED}); cover f {F_COVER} (seed {COVER_SEED}) and all over the last L s; \
         seeds pre-release gyro {PRE_GYRO_SEED} accel {PRE_ACCEL_SEED} Lighthouse {LH_PRE_SEED}, flight gyro {FLIGHT_GYRO_SEED} accel {FLIGHT_ACCEL_SEED} \
         Lighthouse {LH_FLIGHT_SEED}, dropout {DROPOUT} s; bias along the throw's draw of Rng({BIAS_DIR_SEED}); IMU noise {NOISE}",
        p_release()
    );
    println!("D = max |p - p_ref| from the arm delay to 8 s, p_ref = the same throw with the controller on the true position; ok_pos = E9's ok and D < {} mm", mm(L_POS));

    let list: Vec<(&str, Tc)> = list();
    let ds = draws();
    let rows: Vec<TRow> = std::thread::scope(|sc| {
        let dsr = &ds;
        let h: Vec<_> = list.iter().map(|&(_, c)| sc.spawn(move || run_row(c, dsr))).collect();
        h.into_iter().map(|x| x.join().unwrap()).collect()
    });
    let row = |name: &str| &rows[list.iter().position(|(n, _)| *n == name).unwrap()];

    // ---- Controls.
    let mut void = Vec::new();
    println!("\ncontrols");
    let mut k0 = true;
    // K0's references: E2-sim-out's and E2-sim-bias's T rows, run by `bin/pos_out`'s and `bin/pos_bias`'s harnesses at
    // this commit (session 31, #50; until then the printed values were pinned here).
    let e2 = refrows::E2Rows::run(&refrows::E2Names {
        out_t: &["T tilt L=0", "T tilt L=1", "T E2 mode L=0"],
        bias_t: &["T bias mode L=0", "T bias mode L=1"],
        ..Default::default()
    });
    let k0_ref = [
        ("tilt L=0", e2.out_ok("T tilt L=0"), e2.out_arm("T tilt L=0")),
        ("tilt L=1", e2.out_ok("T tilt L=1"), e2.out_arm("T tilt L=1")),
        ("bias L=0", e2.bias_ok("T bias mode L=0"), e2.bias_arm("T bias mode L=0")),
        ("bias L=1", e2.bias_ok("T bias mode L=1"), e2.bias_arm("T bias mode L=1")),
        ("E2 L=0", e2.out_ok("T E2 mode L=0"), e2.out_arm("T E2 mode L=0")),
    ];
    for (name, want_ok, want) in k0_ref {
        let r = row(name);
        let got: Vec<String> = (0..3).map(|j| format!("{:.2}", mm(p95(&r.e_arm[j])))).collect();
        let ok = r.ok == want_ok && got.iter().zip(&want).all(|(g, w)| g == w);
        k0 &= ok;
        println!("K0 {name}: E9 ok {:?} (printed {want_ok:?}), |e| at arming p95 {got:?} mm (printed {want:?}): {}", r.ok, if ok { "ok" } else { "MISMATCH" });
    }
    if !k0 {
        void.push("K0");
    }
    let k1 = row("K1 truth +0.02 m").ok_pos;
    let k1_ok = k1.iter().all(|&n| n >= LINE_OK);
    println!("K1 truth + 0.02 m: ok_pos {k1:?}, each >= {LINE_OK}: {}", if k1_ok { "ok" } else { "MISMATCH" });
    if !k1_ok {
        void.push("K1");
    }
    let k2r = row("K2 truth +0.08 m");
    let k2_ok = k2r.ok_pos.iter().all(|&n| n < LINE_OK);
    println!("K2 truth + 0.08 m: ok_pos {:?}, each < {LINE_OK}: {} | E9's ok for the same runs {:?}", k2r.ok_pos, if k2_ok { "ok" } else { "MISMATCH" }, k2r.ok);
    if !k2_ok {
        void.push("K2");
    }
    let k3 = row("K3 tilt +0.08 m").ok_pos;
    let k3_ok = k3.iter().all(|&n| n < LINE_OK);
    println!("K3 tilt mode + 0.08 m: ok_pos {k3:?}, each < {LINE_OK}: {}", if k3_ok { "ok" } else { "MISMATCH" });
    if !k3_ok {
        void.push("K3");
    }
    let k4 = row("tilt L=0").differ;
    println!("K4 tilt mode L = 0 at 100 ms, closed loop differs from p_ref: {k4} of {N}: {}", if k4 == N { "ok" } else { "MISMATCH" });
    if k4 != N {
        void.push("K4");
    }
    if !void.is_empty() {
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }

    // ---- Rows.
    println!("\nrows ({N} throws per cell)");
    for (n, _) in &list {
        print_row(n, row(n));
    }

    // ---- Lines.
    println!("\nlines");
    let mut all = true;
    for (p, mode) in [("P1", "tilt"), ("P2", "bias")] {
        for l in ["0", "1"] {
            let r = row(&format!("{mode} L={l}"));
            let ok = r.ok_pos.iter().all(|&n| n >= LINE_OK);
            all &= ok;
            println!("{p} {mode} mode, zero bias, L = {l} s: ok_pos {:?} of {N} at {DELAYS:?} s, each >= {LINE_OK}: {}", r.ok_pos, if ok { "PASS" } else { "FAIL" });
        }
    }
    println!("E9-sim-pos: {}", if all { "PASS" } else { "not PASS" });
    println!("elapsed {:.1} s", t_start.elapsed().as_secs_f64());
}

/// max |p - p_ref| over the trace samples in [t0, t1). NaN if the traces' instants differ.
pub fn departure_in(r: &Report, rf: &Report, t0: f32, t1: f32) -> f32 {
    if r.trace.len() != rf.trace.len() || r.trace.iter().zip(&rf.trace).any(|(a, b)| a.t != b.t) {
        return f32::NAN;
    }
    r.trace.iter().zip(&rf.trace).filter(|(a, _)| a.t >= t0 && a.t < t1).map(|(a, b)| (a.p - b.p).norm()).fold(0.0, |m, x| if m.is_nan() || x.is_nan() { f32::NAN } else { m.max(x) })
}

/// `--diag`: NOT registered, no line, written after the registered result was recorded (24c72ae); forecast first
/// (8268709). Why does E2 mode depart less than tilt and bias mode? D split at arm + 2 s, and the estimate error late in
/// the flight, at L = 0, with tilt mode at E2 mode's q_a as the separating row.
pub fn diag() {
    println!(
        "E9-sim-pos DIAGNOSTIC (not registered; no pass line) | domain: closed loop estimated-state sim; p_ref flies the position controller on the truth; \
         IMU-, Lighthouse- and hand-model sim, every parameter PLACEHOLDER | {}",
        provenance::line()
    );
    let list = diag_list();
    let ds = draws();
    let out: Vec<[[Vec<f32>; 4]; 3]> = std::thread::scope(|sc| {
        let dsr = &ds;
        let h: Vec<_> = list.iter().map(|&(_, c)| sc.spawn(move || diag_row(c, dsr))).collect();
        h.into_iter().map(|x| x.join().unwrap()).collect()
    });
    for ((name, _), v) in list.iter().zip(&out) {
        for (j, &d) in DELAYS.iter().enumerate() {
            println!(
                "{name} | {:.0} ms | D p95 {:.2} mm | over [arm, arm + 2) p95 {:.2} mm | over [arm + 2, 8) p95 {:.2} mm | max |e| over [2, 8) s p95 {:.2} mm | ok throws {}",
                d * 1000.0,
                mm(p95(&v[j][0])),
                mm(p95(&v[j][1])),
                mm(p95(&v[j][2])),
                mm(p95(&v[j][3])),
                v[j][0].len()
            );
        }
    }
}

/// `--diag`'s rows: its list, moved out of `diag` unchanged in session 31 (#50).
pub fn diag_list() -> [(&'static str, Tc); 4] {
    let est = |mode| Tc { mode, l: 0.0, b: 0.0, on_est: true, off: 0.0 };
    [("D1 tilt L=0", est(Mode::Tilt)), ("D2 bias L=0", est(Mode::Bias)), ("D3 E2 L=0", est(Mode::E2)), ("D4 tilt q_a 0.01 L=0", est(Mode::TiltQaE2))]
}

/// One `--diag` row: per delay, D, D over [arm, arm + 2) and over [arm + 2, 8) for ok throws, and max |e| over [2, 8) s. The
/// body of `diag`'s per-row thread, moved out of `diag` unchanged in session 31 (#50) so that `murmur_sim::refrows` runs it.
pub fn diag_row(c: Tc, dsr: &[Draw]) -> [[Vec<f32>; 4]; 3] {
    let mut v: [[Vec<f32>; 4]; 3] = Default::default();
    for d in dsr {
        let path = out_path(&d.wind, d.q, d.w, d.v);
        let truth = hand_truth(&path, p_release(), d.v);
        let p = pre(d, &path, &truth, c);
        for (j, &delay) in DELAYS.iter().enumerate() {
            let (r, pt) = flight(d, &p, c, delay, true, None);
            let (rf, _) = flight(d, &p, c, delay, false, None);
            let ok = r.min_z() >= 0.05 && r.rms(6.0, 8.0) < 0.10;
            if ok {
                v[j][0].push(departure(&r, &rf, delay));
                v[j][1].push(departure_in(&r, &rf, delay, delay + 2.0));
                v[j][2].push(departure_in(&r, &rf, delay + 2.0, 8.0 + 1.0));
            }
            v[j][3].push(pt.max_err(2.0, 8.0));
        }
    }
    v
}
