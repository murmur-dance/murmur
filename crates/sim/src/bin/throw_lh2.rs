//! E9-sim-lh2 (session 13, #30): E9-sim-lh with the yaw fit's two defects fixed (`murmur_core::lighthouse::yaw_fix_gated`:
//! the sd gate at the prior point, failed-inverse and position gates). Registered in docs/EXPERIMENTS.md (commit 8e46f21)
//! before this binary existed. Built from bin/throw_lh (same draws, sequences, seeds and path).
//! Domain: (a) IMU- and Lighthouse-model sim; (b) estimated-attitude, ideal-position sim. Every hand, Lighthouse, IMU,
//! airframe and detector number is PLACEHOLDER.
//! Controls (mismatch: VOID, exit code 2, before any gated-fit row): C1-C6 as E9-sim-lh; C7 session 11's fit reproduces
//! E9-sim-lh's main row and its three missed stress rows.
//! Since session 30 (#50) C1 and C2 compute their references at the commit this runs on, with `bin/throw`'s and
//! `bin/held_trigger`'s loops (`murmur_sim::refrows::e9`, `trigger`), not hard-coded. Since session 31 (#50) C3 and C7 are computed too,
//! by `bin/throw_detect`'s, `bin/throw_detect3`'s and `bin/throw_lh`'s harnesses (`murmur_sim::refrows::detect_d1`,
//! `detect3_c3`, `lh_row`).
//! The library compiles this file a second time as `murmur_sim::exp::throw_lh2` (session 31, #50): other binaries' controls
//! run its rows, so a change here changes their references too.
use murmur_core::detect::{DetectParams, TorqueParams, D3_K_TOL};
use murmur_core::estimator::{HeldTrigger, MahonyGains, ThrowAccelPolicy};
use murmur_core::lighthouse::{FixParams, Receiver, MAX_SENSORS};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

pub fn target(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.5) }
pub fn none(_t: f32) -> V3 { V3::ZERO }

pub const N: usize = 300;
pub const DELAYS: [f32; 3] = [0.05, 0.10, 0.15];
/// C3: heading by construction, session 08 path: sum ok / lowest ok / sum crash over the 48 conditions.
/// C4: session 07 `bin/throw_heading` policy rows, tilt 0, at (psi0, b). Since session 30 (#50) their ok and crash at
/// 50/100/150 ms are computed at the commit this runs on, by throw_heading's loop (`murmur_sim::refrows::heading`).
pub const C4: [(f32, f32); 6] = [(0.0, 0.0), (0.0, 0.05), (0.1, 0.0), (0.1, 0.05), (0.2, 0.0), (0.2, 0.05)];
pub const GYRO_NOISE: f32 = 0.05; // rad/s, PLACEHOLDER
pub const ACCEL_NOISE: f32 = 0.05; // m/s^2, PLACEHOLDER
pub const ACCEL_SEED: u64 = 13; // flight
pub const POST_GYRO_SEED: u64 = 71; // D3's gyro after release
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
pub const MAX_AFTER: usize = 1000;
// E9-sim-lh (new, every number PLACEHOLDER).
pub const COVER_SEED: u64 = 67;
pub const BOOT_SEED: u64 = 73;
pub const LH_PRE_SEED: u64 = 79;
pub const LH_FLIGHT_SEED: u64 = 83;
pub const T_TURN: f32 = 1.0; // s
pub const F_MAIN: f32 = 0.25; // fraction of photodiodes the hand covers
pub const DROPOUT_MAIN: f32 = 0.3; // s after contact end
pub const DROPOUTS: [f32; 3] = [1.0, 2.0, 8.0];
pub const SPEC_HEADING: f32 = 0.1;
pub const SPEC_TILT: f32 = 0.2;
pub const LINE_OK: usize = 285; // 95% of 300
pub fn p_hand() -> V3 { V3::new(0.0, 0.0, 1.2) }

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
pub fn fly(qp: &QuadParams, s0: State, delay: f32, att: Attitude) -> (bool, bool, EstStats) {
    let sc = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: GYRO_NOISE, seed: 11 };
    let (r, st) = simulate(qp, &sc, s0, delay, true, att);
    let crashed = r.min_z() < 0.05;
    (!crashed && r.rms(6.0, 8.0) < 0.10, crashed, st)
}
pub fn imu(bias: V3, seed: u64) -> ImuParams {
    ImuParams { gyro_bias: bias, accel_noise: ACCEL_NOISE, accel_seed: seed }
}
pub fn d1() -> DetectParams {
    DetectParams::default()
}
pub fn d3() -> Detect3Trace {
    Detect3Trace::new(d1(), TorqueParams::default(), D3_K_TOL)
}

/// One throw's draws, in session 06's order, plus E9-sim-lh's cover ranks and boot heading (their own Rngs).
pub struct Draw {
    pub s0: State,
    pub bdir: V3,
    pub wind: HandParams,
    pub pp: PreReleaseParams,
    pub cover: [f32; MAX_SENSORS],
    pub boot: f32,
}
pub fn draws(t_w: f32, swing: f32, wobble: f32) -> Vec<Draw> {
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut hrng = Rng::new(HAND_DIR_SEED);
    let mut mrng = Rng::new(MOTION_SEED);
    let mut crng = Rng::new(COVER_SEED);
    let mut bt = Rng::new(BOOT_SEED);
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
            let cover = [crng.uniform(), crng.uniform(), crng.uniform(), crng.uniform()];
            let boot = (2.0 * bt.uniform() - 1.0) * std::f32::consts::PI;
            Draw { s0, bdir, wind, pp, cover, boot }
        })
        .collect()
}
/// The round(f n) photodiodes with the smallest cover draws are covered (nested in f: paired across rows).
pub fn covered(cover: &[f32; MAX_SENSORS], f: f32) -> [bool; MAX_SENSORS] {
    let k = (f * MAX_SENSORS as f32).round() as usize;
    let mut out = [false; MAX_SENSORS];
    for i in 0..MAX_SENSORS {
        let rank = cover.iter().filter(|&&c| c < cover[i]).count();
        out[i] = rank < k;
    }
    out
}

pub fn pre_old(path: &PreReleasePath, bdir: V3, dets: &mut [DetectTrace], dets3: &mut [Detect3Trace]) -> PreReleaseOutcome {
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    let i = imu(bdir * TRUE_BIAS, PRE_ACCEL_SEED);
    prerelease_detect3(path, &i, GYRO_NOISE, PRE_GYRO_SEED, g, HeldTrigger::new(pol), PreReleaseRun::default(), dets, &mut [], dets3)
}
pub fn pre_lh(path: &PreReleasePath, bdir: V3, dets: &mut [DetectTrace], dets3: &mut [Detect3Trace], lh: &LhPre) -> (PreReleaseOutcome, LhStats) {
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    let i = imu(bdir * TRUE_BIAS, PRE_ACCEL_SEED);
    prerelease_lh(path, &i, GYRO_NOISE, PRE_GYRO_SEED, g, HeldTrigger::new(pol), PreReleaseRun::default(), dets, dets3, lh)
}
pub fn post_d3(qp: &QuadParams, s: &State, mut t: Detect3Trace, resid: V3) -> Option<usize> {
    free_flight_imu(qp, s, ACCEL_NOISE, ACCEL_SEED, V3::ZERO, resid, GYRO_NOISE, POST_GYRO_SEED, MAX_AFTER, |a, g| t.det.update(true, a, g))
}

/// The Lighthouse settings of one row: before release, in flight, the hand's cover fraction, the boot heading switch, and
/// the hold time.
#[derive(Clone, Copy)]
pub struct LhRow {
    pub label: &'static str,
    pub pre: LhSim,
    pub flight: LhSim,
    pub f: f32,
    pub boot: bool,
    pub dropout: f32,
    pub hold: f32,
}
pub fn main_row() -> LhRow {
    let pre = LhSim { seed: LH_PRE_SEED, rule: FitRule::Gated, ..LhSim::placeholder() };
    LhRow { label: "main", pre, flight: LhSim { seed: LH_FLIGHT_SEED, ..pre }, f: F_MAIN, boot: false, dropout: DROPOUT_MAIN, hold: 2.0 }
}
/// `r` under session 11's fit, before release and in flight (C7).
pub fn s11(r: LhRow) -> LhRow {
    LhRow { pre: LhSim { rule: FitRule::Session11, ..r.pre }, flight: LhSim { rule: FitRule::Session11, ..r.flight }, ..r }
}
/// C7's rows: E9-sim-lh's main row and the three stress rows that missed (session 11, d00a4e4), by label.
pub const C7_ROWS: [&str; 4] = ["main", "sigma x4", "sigma x20", "rect /3 (10 x 5 mm)"];
pub fn with_lh(r: LhRow, label: &'static str, f: impl Fn(LhSim) -> LhSim) -> LhRow {
    LhRow { label, pre: f(r.pre), flight: f(r.flight), ..r }
}
pub fn noise(k: f32) -> impl Fn(LhSim) -> LhSim {
    move |l: LhSim| LhSim { sigma: l.sigma * k, fix: FixParams { sigma: l.fix.sigma * k, ..l.fix }, ..l }
}
pub fn rect(len: f32, wid: f32) -> impl Fn(LhSim) -> LhSim {
    move |l: LhSim| LhSim { rx: Receiver::rectangle(len, wid), ..l }
}
/// Stress rows that need their own pre-release (the dropout rows reuse the main pre-release).
pub fn stress_rows() -> Vec<LhRow> {
    let m = main_row();
    vec![
        with_lh(m, "sigma x4", noise(4.0)),
        with_lh(m, "sigma x20", noise(20.0)),
        with_lh(m, "rect /3 (10 x 5 mm)", rect(0.010, 0.005)),
        with_lh(m, "rect x2 (60 x 30 mm)", rect(0.060, 0.030)),
        LhRow { label: "cover f 0", f: 0.0, ..m },
        LhRow { label: "cover f 0.5", f: 0.5, ..m },
        LhRow { label: "cover f 1.0", f: 1.0, ..m },
        LhRow { label: "hold 10 s, f 0.5", f: 0.5, hold: 10.0, ..m },
        LhRow { label: "hold 30 s, f 0.5", f: 0.5, hold: 30.0, ..m },
        LhRow { label: "boot heading U(-pi, pi]", boot: true, ..m },
        with_lh(m, "one station (1 off)", |l| LhSim { on: [true, false], ..l }),
        with_lh(m, "m 2 (sigma x2)", noise(2.0)),
        with_lh(m, "m 3 (sigma x3)", noise(3.0)),
        with_lh(m, "m 5 (sigma x5)", noise(5.0)),
        with_lh(m, "m 6 (sigma x6)", noise(6.0)),
        with_lh(m, "m 8 (sigma x8)", noise(8.0)),
    ]
}
/// Session 11's rows for C7, by label.
pub fn c7_rows() -> Vec<LhRow> {
    let mut v = vec![s11(main_row())];
    v.extend(stress_rows().into_iter().filter(|r| C7_ROWS[1..].contains(&r.label)).map(s11));
    v
}

/// Per condition, one Lighthouse row: (a) and (b1), plus counts.
#[derive(Default, Clone)]
pub struct RowOut {
    pub heading: Vec<f32>,
    pub tilt: Vec<f32>,
    pub b1_ok: usize,
    pub b1_crash: usize,
    pub early: usize,
    pub missed: usize,
    pub fixes_table: u64,
    pub fixes_held: u64,
    pub fixes_flight: u64,
    pub heading_end: Vec<f32>,
    /// Table fixes: median predicted sd, RMS of delta minus the true turn.
    pub table_sd_med: f32,
    pub table_rms: f32,
    /// Sweeps rejected before release, by `Reject::index`; every sweep before release.
    pub rejects: [u64; 6],
    pub sweeps: u64,
    /// |heading error| after the last table step and after the last hold step, per throw.
    pub heading_table_end: Vec<f32>,
    pub heading_hold_end: Vec<f32>,
}
pub fn add_pre(o: &mut RowOut, st: &LhStats) {
    for (a, b) in o.rejects.iter_mut().zip(st.rejects) {
        *a += b as u64;
    }
    o.sweeps += st.sweeps as u64;
    o.heading_table_end.push(st.heading_table_end.abs());
    o.heading_hold_end.push(st.heading_hold_end.abs());
}
/// Per condition, the main grid.
#[derive(Default, Clone)]
pub struct MainOut {
    pub lh: RowOut,
    pub b2_ok: [usize; 3],
    pub b2_crash: [usize; 3],
    pub dropout_ok: [usize; 3],
    pub dropout_crash: [usize; 3],
    // Reported baselines on the level-table path (no Lighthouse).
    pub al_b1: (usize, usize),
    pub al_b2: ([usize; 3], [usize; 3]),
    pub off_b1: (usize, usize),
    pub off_b2_150: (usize, usize),
    pub off_heading: Vec<f32>,
    pub off_tilt: Vec<f32>,
    pub c6_mismatch: usize,
    pub accepted: usize,
}

pub fn lh_att(resid: V3, start: murmur_core::estimator::Mahony, lh: LhSim, dropout: f32) -> Attitude {
    Attitude::EstimatedFromStateLh { imu: imu(resid, ACCEL_SEED), policy: ThrowAccelPolicy::default(), start, lh, dropout }
}
pub fn plain_att(resid: V3, start: murmur_core::estimator::Mahony) -> Attitude {
    Attitude::EstimatedFromState { imu: imu(resid, ACCEL_SEED), policy: ThrowAccelPolicy::default(), start }
}
pub fn lh_pre_of(row: &LhRow, d: &Draw) -> LhPre {
    LhPre { lh: row.pre, p_hand: p_hand(), covered: covered(&d.cover, row.f), boot_heading: if row.boot { d.boot } else { 0.0 } }
}
pub fn finish_table(o: &mut RowOut, sds: &mut [f32], err2: f64, n: u64) {
    if !sds.is_empty() {
        sds.sort_by(|a, b| a.total_cmp(b));
        o.table_sd_med = sds[sds.len() / 2];
        o.table_rms = (err2 / n as f64).sqrt() as f32;
    }
}

#[derive(Clone, Copy)]
pub struct Cond {
    pub t_w: f32,
    pub swing: f32,
    pub wobble: f32,
    pub t_r: f32,
}
pub fn conds() -> Vec<Cond> {
    let mut v = Vec::new();
    for &t_w in &T_WS {
        for &swing in &AS {
            for &wobble in &OMS {
                for &t_r in &T_RS {
                    v.push(Cond { t_w, swing, wobble, t_r });
                }
            }
        }
    }
    v
}
pub fn par<T: Send>(cs: &[Cond], f: impl Fn(Cond) -> T + Sync) -> Vec<T> {
    std::thread::scope(|sc| {
        let f = &f;
        let hs: Vec<_> = cs.iter().map(|&c| sc.spawn(move || f(c))).collect();
        hs.into_iter().map(|h| h.join().unwrap()).collect()
    })
}

/// The main grid for one condition: no-Lighthouse and Lighthouse pre-releases of each throw, then every flight.
pub fn main_cond(qp: &QuadParams, c: Cond) -> MainOut {
    let row = main_row();
    let mut o = MainOut::default();
    let (mut sds, mut err2, mut nerr) = (Vec::new(), 0.0f64, 0u64);
    for d in draws(c.t_w, c.swing, c.wobble) {
        let path = level_table_path(&d.pp, &d.wind, c.t_r, T_TURN, d.s0.q, d.s0.w, d.s0.v);
        let (mut a1, mut a3) = ([DetectTrace::new(d1())], [d3()]);
        let r0 = pre_old(&path, d.bdir, &mut a1, &mut a3);
        let (mut b1, mut b3) = ([DetectTrace::new(d1())], [d3()]);
        let (r1, st) = pre_lh(&path, d.bdir, &mut b1, &mut b3, &lh_pre_of(&row, &d));
        o.c6_mismatch += (a1[0].fired_at != b1[0].fired_at || a1[0].max_run != b1[0].max_run || a3[0].fired_at != b3[0].fired_at || a3[0].max_run != b3[0].max_run) as usize;
        o.accepted += r1.residual.is_some() as usize;
        o.lh.heading.push(heading_turn(r1.est.q(), d.s0.q).abs());
        o.lh.tilt.push(r1.tilt_err);
        o.off_heading.push(heading_turn(r0.est.q(), d.s0.q).abs());
        o.off_tilt.push(r0.tilt_err);
        o.lh.fixes_table += st.fixes_table as u64;
        o.lh.fixes_held += st.fixes_held as u64;
        add_pre(&mut o.lh, &st);
        sds.extend_from_slice(&st.table_sd);
        err2 += st.table_err2;
        nerr += st.fixes_table as u64;
        let (Some(res1), Some(res0)) = (r1.residual, r0.residual) else {
            o.lh.missed += 1;
            continue;
        };
        // Lighthouse: D3 decides (b1); the timer (b2); the dropout stress rows (b1 with longer dropouts).
        if b3[0].fired_at.is_some() {
            o.lh.early += 1;
        } else if let Some(k) = post_d3(qp, &d.s0, b3[0], res1) {
            let delay = (k + 1) as f32 * 0.001 + ARM;
            let (g, cr, es) = fly(qp, copy(&d.s0), delay, lh_att(res1, r1.est, row.flight, row.dropout));
            o.lh.b1_ok += g as usize;
            o.lh.b1_crash += cr as usize;
            o.lh.fixes_flight += es.lh_fixes as u64;
            o.lh.heading_end.push(es.heading_err_end);
            for (i, &l) in DROPOUTS.iter().enumerate() {
                let (g, cr, _) = fly(qp, copy(&d.s0), delay, lh_att(res1, r1.est, row.flight, l));
                o.dropout_ok[i] += g as usize;
                o.dropout_crash[i] += cr as usize;
            }
        } else {
            o.lh.missed += 1;
        }
        for (i, &dl) in DELAYS.iter().enumerate() {
            let (g, cr, _) = fly(qp, copy(&d.s0), dl, lh_att(res1, r1.est, row.flight, row.dropout));
            o.b2_ok[i] += g as usize;
            o.b2_crash[i] += cr as usize;
        }
        // Baselines, no Lighthouse: heading by construction (`heading_aligned`), and as run.
        let (s_al, _) = heading_aligned(&d.s0, r0.est.q());
        if a3[0].fired_at.is_none() {
            if let Some(k) = post_d3(qp, &s_al, a3[0], res0) {
                let (g, cr, _) = fly(qp, copy(&s_al), (k + 1) as f32 * 0.001 + ARM, plain_att(res0, r0.est));
                o.al_b1.0 += g as usize;
                o.al_b1.1 += cr as usize;
            }
            if let Some(k) = post_d3(qp, &d.s0, a3[0], res0) {
                let (g, cr, _) = fly(qp, copy(&d.s0), (k + 1) as f32 * 0.001 + ARM, plain_att(res0, r0.est));
                o.off_b1.0 += g as usize;
                o.off_b1.1 += cr as usize;
            }
        }
        for (i, &dl) in DELAYS.iter().enumerate() {
            let (g, cr, _) = fly(qp, copy(&s_al), dl, plain_att(res0, r0.est));
            o.al_b2.0[i] += g as usize;
            o.al_b2.1[i] += cr as usize;
        }
        let (g, cr, _) = fly(qp, copy(&d.s0), DELAYS[2], plain_att(res0, r0.est));
        o.off_b2_150.0 += g as usize;
        o.off_b2_150.1 += cr as usize;
    }
    finish_table(&mut o.lh, &mut sds, err2, nerr);
    o
}

/// One stress row for one condition: its own Lighthouse pre-release, then (b1).
pub fn stress_cond(qp: &QuadParams, c: Cond, row: LhRow) -> RowOut {
    let mut o = RowOut::default();
    let (mut sds, mut err2, mut nerr) = (Vec::new(), 0.0f64, 0u64);
    for d in draws(c.t_w, c.swing, c.wobble) {
        let pp = PreReleaseParams { hold: row.hold, ..d.pp };
        let path = level_table_path(&pp, &d.wind, c.t_r, T_TURN, d.s0.q, d.s0.w, d.s0.v);
        let (mut b1, mut b3) = ([DetectTrace::new(d1())], [d3()]);
        let (r1, st) = pre_lh(&path, d.bdir, &mut b1, &mut b3, &lh_pre_of(&row, &d));
        o.heading.push(heading_turn(r1.est.q(), d.s0.q).abs());
        o.tilt.push(r1.tilt_err);
        o.fixes_table += st.fixes_table as u64;
        o.fixes_held += st.fixes_held as u64;
        add_pre(&mut o, &st);
        sds.extend_from_slice(&st.table_sd);
        err2 += st.table_err2;
        nerr += st.fixes_table as u64;
        let Some(res1) = r1.residual else {
            o.missed += 1;
            continue;
        };
        if b3[0].fired_at.is_some() {
            o.early += 1;
        } else if let Some(k) = post_d3(qp, &d.s0, b3[0], res1) {
            let (g, cr, es) = fly(qp, copy(&d.s0), (k + 1) as f32 * 0.001 + ARM, lh_att(res1, r1.est, row.flight, row.dropout));
            o.b1_ok += g as usize;
            o.b1_crash += cr as usize;
            o.fixes_flight += es.lh_fixes as u64;
            o.heading_end.push(es.heading_err_end);
        } else {
            o.missed += 1;
        }
    }
    finish_table(&mut o, &mut sds, err2, nerr);
    o
}

/// C2 (and, with `lh`, C5): session 06's condition through the session 08 path, flown on the timer without heading alignment.
pub fn c2(qp: &QuadParams, swing: f32, lh: Option<LhRow>) -> ([String; 3], [usize; 3], [usize; 3]) {
    let (mut tilt, mut ok, mut crash) = (Vec::new(), [0usize; 3], [0usize; 3]);
    for d in draws(0.5, swing, 4.0) {
        let path = release_ramp_path(&d.pp, &d.wind, 0.0, d.s0.q, d.s0.w, d.s0.v);
        let r = match lh {
            None => pre_old(&path, d.bdir, &mut [], &mut []),
            Some(row) => pre_lh(&path, d.bdir, &mut [], &mut [], &lh_pre_of(&row, &d)).0,
        };
        tilt.push(r.tilt_err);
        let Some(resid) = r.residual else { continue };
        for (i, &dl) in DELAYS.iter().enumerate() {
            let att = match lh {
                None => plain_att(resid, r.est),
                Some(row) => lh_att(resid, r.est, row.flight, row.dropout),
            };
            let (good, crashed, _) = fly(qp, copy(&d.s0), dl, att);
            ok[i] += good as usize;
            crash[i] += crashed as usize;
        }
    }
    let f = |x: f32| format!("{x:.3}");
    ([f(pct_f(&tilt, 50)), f(pct_f(&tilt, 95)), f(tilt.iter().cloned().fold(0.0, f32::max))], ok, crash)
}

/// C3 for one condition, session 08 path: (c) with heading by construction, D1 then D3 at s = 1: (ok, crash).
pub fn c3_cond(qp: &QuadParams, c: Cond) -> [(usize, usize); 2] {
    let mut out = [(0usize, 0usize); 2];
    for d in draws(c.t_w, c.swing, c.wobble) {
        let path = release_ramp_path(&d.pp, &d.wind, c.t_r, d.s0.q, d.s0.w, d.s0.v);
        let (mut a1, mut a3) = ([DetectTrace::new(d1())], [d3()]);
        let r = pre_old(&path, d.bdir, &mut a1, &mut a3);
        let accepted = r.residual.is_some();
        let resid = r.residual.unwrap_or(V3::ZERO);
        let (s_al, _) = heading_aligned(&d.s0, r.est.q());
        let t1 = &mut a1[0];
        let l1 = if t1.fired_at.is_none() && accepted { detect_after_release(qp, &s_al, t1, ACCEL_NOISE, ACCEL_SEED, MAX_AFTER) } else { None };
        let l3 = if a3[0].fired_at.is_none() && accepted { post_d3(qp, &s_al, a3[0], resid) } else { None };
        for (i, lat) in [l1, l3].into_iter().enumerate() {
            if let (Some(k), Some(res)) = (lat, r.residual) {
                let (g, cr, _) = fly(qp, copy(&s_al), (k + 1) as f32 * 0.001 + ARM, plain_att(res, r.est));
                out[i].0 += g as usize;
                out[i].1 += cr as usize;
            }
        }
    }
    out
}

/// C4: one session 07 policy row (tilt 0): ok and crash at 50 / 100 / 150 ms.
pub fn c4_row(qp: &QuadParams, psi: f32, b: f32) -> ([usize; 3], [usize; 3]) {
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    let (mut ok, mut crash) = ([0usize; 3], [0usize; 3]);
    for (i, &dl) in DELAYS.iter().enumerate() {
        let mut rng = Rng::new(42);
        let mut brng = Rng::new(7);
        let mut arng = Rng::new(17);
        let mut srng = Rng::new(61);
        for _ in 0..N {
            let s0 = throw_state(&mut rng, 8.0, 3.0);
            let bdir = V3::new(brng.gauss(), brng.gauss(), brng.gauss()).normalized();
            let axis = V3::new(arng.gauss(), arng.gauss(), 0.0);
            let sign = if srng.gauss() >= 0.0 { 1.0 } else { -1.0 };
            let att = Attitude::EstimatedFrom { imu: imu(bdir * b, ACCEL_SEED), gains: g, policy: Some(pol), init_err: release_error(axis, 0.0, sign * psi) };
            let (good, crashed, _) = fly(qp, s0, dl, att);
            ok[i] += good as usize;
            crash[i] += crashed as usize;
        }
    }
    (ok, crash)
}

pub fn cond_label(c: &Cond) -> String {
    format!("{:>4} {:>4} {:>2} {:>3}", c.t_w, c.swing, c.wobble, (c.t_r * 1000.0) as u32)
}
pub fn hp(v: &[f32]) -> String {
    if v.is_empty() { "-".into() } else { format!("{:.3}/{:.3}/{:.3}", pct_f(v, 50), pct_f(v, 95), v.iter().cloned().fold(0.0, f32::max)) }
}

fn main() {
    let qp = QuadParams::micro45();
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    let m = main_row();
    println!(
        "E9-sim-lh2 | domain: (a) IMU- and Lighthouse-model sim; (b) estimated-attitude, ideal-position sim; PLACEHOLDER hand, \
         Lighthouse, IMU, airframe and detector models | {}",
        provenance::line()
    );
    println!(
        "params: QuadParams::micro45 (PLACEHOLDER) mass {} kg, inertia {:?}, motor tau {} s | {g:?} | {pol:?} | {:?}",
        qp.af.mass, qp.af.inertia, qp.motor_tau, murmur_core::gyrocal::CalParams::default()
    );
    println!("detector (PLACEHOLDER): D3 {:?}, k_tol {D3_K_TOL}, armed in held mode; arm {ARM} s; D1 {:?} (control)", TorqueParams::default(), d1());
    println!(
        "Lighthouse (PLACEHOLDER): stations {:?} on {:?}; receiver {:?}; sigma {} rad; period {} ms offsets {:?}; sensor fov {:.4} rad; \
         station fov {:?} rad; fit {:?}; seeds pre {LH_PRE_SEED} flight {LH_FLIGHT_SEED}",
        m.pre.stations, m.pre.on, m.pre.rx, m.pre.sigma, m.pre.period, m.pre.offset, m.pre.sensor_fov, m.pre.station_fov, m.pre.fix
    );
    println!(
        "fit rule {:?} (yaw_fix_gated: sd gate at the prior point, inverse gate, position within MAX_JUMP {} m of the start, PLACEHOLDER); C7: {:?}",
        m.pre.rule, murmur_core::lighthouse::MAX_JUMP, FitRule::Session11
    );
    println!(
        "hand (PLACEHOLDER): level table 10 s, turn {T_TURN} s, pick-up 0.3 s, hold 2 s tremor; wind-up T_w {T_WS:?} x A {AS:?} g x Om {OMS:?}; \
         release ramp T_r {T_RS:?} s; position before release {:?} m; cover f {F_MAIN} (seed {COVER_SEED}); dropout after release {DROPOUT_MAIN} s; \
         boot heading 0 (stress: U(-pi, pi], seed {BOOT_SEED})",
        p_hand()
    );
    println!(
        "IMU (PLACEHOLDER): gyro noise {GYRO_NOISE} rad/s, accel noise {ACCEL_NOISE} m/s^2; flight seeds 11 / {ACCEL_SEED}; post-release gyro {POST_GYRO_SEED}; \
         pre-release {PRE_GYRO_SEED} / {PRE_ACCEL_SEED}; bias dir {BIAS_DIR_SEED}, true bias {TRUE_BIAS} rad/s calibrated; hand dirs {HAND_DIR_SEED}, motion {MOTION_SEED}"
    );
    println!("throws: n={N} per condition, IC seed 42, spin <= 8 rad/s, speed <= 3 m/s, release 2.0 m, setpoint z 1.5 m, 8 s");

    // ---- Controls. Nothing from a Lighthouse row is printed unless all pass.
    let mut void = Vec::new();
    let (mut ok, mut crash) = ([0usize; 3], [0usize; 3]);
    let mut rng = Rng::new(42);
    for _ in 0..N {
        let s0 = throw_state(&mut rng, 8.0, 3.0);
        for (i, &d) in DELAYS.iter().enumerate() {
            let (good, crashed, _) = fly(&qp, copy(&s0), d, Attitude::Truth);
            ok[i] += good as usize;
            crash[i] += crashed as usize;
        }
    }
    let (want_ok, want_crash) = refrows::row3(|d| refrows::e9(&qp, d));
    println!("control C1 truth: ok {ok:?} crash {crash:?} (E9-sim {want_ok:?} {want_crash:?})");
    if ok != want_ok || crash != want_crash {
        void.push("C1 truth".to_string());
    }
    let off = LhRow { pre: LhSim { on: [false, false], ..m.pre }, flight: LhSim { on: [false, false], ..m.flight }, ..m };
    for swing in [1.0f32, 0.25] {
        // Session 06's `bin/held_trigger` row "T1 cal 2 tremor A", computed by its loop at this commit.
        let refrows::HandRow { tilt: want_tilt, ok: want_ok, crash: want_crash } = refrows::trigger(&qp, false, 2.0, false, swing);
        let (tilt, ok, crash) = c2(&qp, swing, None);
        println!("control C2 A {swing}: tilt {tilt:?} ok {ok:?} crash {crash:?} (session 06 {want_tilt:?} {want_ok:?} {want_crash:?})");
        if tilt != want_tilt || ok != want_ok || crash != want_crash {
            void.push(format!("C2 A {swing}"));
        }
        let (tilt5, ok5, crash5) = c2(&qp, swing, Some(off));
        println!("control C5 A {swing}, Lighthouse paths, stations off: tilt {tilt5:?} ok {ok5:?} crash {crash5:?} (C2 {tilt:?} {ok:?} {crash:?})");
        if tilt5 != tilt || ok5 != ok || crash5 != crash {
            void.push(format!("C5 A {swing}"));
        }
    }
    let cs = conds();
    let c3 = par(&cs, |c| c3_cond(&qp, c));
    // C3's references: E9-sim-detect's D1 and E9-sim-detect3's D3 s=1 (c) totals, run by `bin/throw_detect`'s and
    // `bin/throw_detect3`'s harnesses at this commit (session 31, #50; until then pinned here).
    for (k, (name, want)) in [("D1", refrows::detect_d1().c), ("D3 s=1", refrows::detect3_c3())].into_iter().enumerate() {
        let got = (c3.iter().map(|x| x[k].0).sum::<usize>(), c3.iter().map(|x| x[k].0).min().unwrap(), c3.iter().map(|x| x[k].1).sum::<usize>());
        println!("control C3 {name}, heading by construction, session 08 path: sum ok / lowest / sum crash {got:?} (want {want:?})");
        if got != want {
            void.push(format!("C3 {name}"));
        }
    }
    let c4: Vec<_> = std::thread::scope(|sc| {
        let hs: Vec<_> = C4.iter().map(|&(psi, b)| sc.spawn(move || c4_row(&qp, psi, b))).collect();
        hs.into_iter().map(|h| h.join().unwrap()).collect()
    });
    for (&(psi, b), (ok, crash)) in C4.iter().zip(&c4) {
        let (want_ok, want_crash) = refrows::row3(|d| refrows::heading(&qp, g, Some(pol), b, 0.0, psi, d));
        println!("control C4 session 07 policy psi0 {psi} b {b}: ok {ok:?} crash {crash:?} (want {want_ok:?} {want_crash:?})");
        if *ok != want_ok || *crash != want_crash {
            void.push(format!("C4 psi0 {psi} b {b}"));
        }
    }
    // The main grid runs before C6 can be checked; its rows are printed only after.
    let main_out = par(&cs, |c| main_cond(&qp, c));
    let c6: usize = main_out.iter().map(|o| o.c6_mismatch).sum();
    println!("control C6 D1 and D3 with and without Lighthouse (fired_at, max_run), every throw sequence: {c6} mismatches (must be 0)");
    if c6 != 0 {
        void.push("C6".to_string());
    }
    let c7: Vec<Vec<RowOut>> = c7_rows().into_iter().map(|r| par(&cs, |c| stress_cond(&qp, c, r))).collect();
    // C7's reference: E9-sim-lh's rows, run by `bin/throw_lh`'s harness at this commit (session 31, #50; until then pinned).
    let c7_want: Vec<(String, usize, usize)> = C7_ROWS.iter().map(|l| refrows::lh_row(l)).collect();
    for ((label, (want_h, want_ok, want_crash)), outs) in C7_ROWS.iter().zip(&c7_want).zip(&c7) {
        let h = format!("{:.3}", outs.iter().map(|o| pct_f(&o.heading, 95)).fold(0.0f32, f32::max));
        let (ok, crash) = (outs.iter().map(|o| o.b1_ok).sum::<usize>(), outs.iter().map(|o| o.b1_crash).sum::<usize>());
        println!("control C7 session 11's fit, {label}: worst heading p95 {h}, (b1) sum ok {ok} crash {crash} (E9-sim-lh {want_h}, {want_ok}, {want_crash})");
        if h != *want_h || ok != *want_ok || crash != *want_crash {
            void.push(format!("C7 {label}"));
        }
    }
    if !void.is_empty() {
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }
    println!(
        "controls: C1 truth = E9-sim; C2 session 06 rows; C3 = sessions 08 and 10; C4 = session 07; C5 stations off = C2; C6 detectors unchanged; \
         C7 session 11's fit = E9-sim-lh"
    );

    // ---- (a) and (b), main grid.
    println!("main grid (cover f {F_MAIN}, dropout {DROPOUT_MAIN} s), per condition:");
    println!(
        "  (a) heading p50/p95/max rad | tilt p95 | (b1) D3 ok crash early missed | (b2) ok at 50/100/150 ms (crash) | fixes per throw table/held/flight | heading at 8 s p95"
    );
    let mut a_pass = true;
    let mut b_pass = true;
    for (c, o) in cs.iter().zip(&main_out) {
        let (h95, t95) = (pct_f(&o.lh.heading, 95), pct_f(&o.lh.tilt, 95));
        a_pass &= h95 <= SPEC_HEADING && t95 <= SPEC_TILT;
        b_pass &= o.lh.b1_ok >= LINE_OK && o.b2_ok.iter().all(|&k| k >= LINE_OK);
        println!(
            "  {} | cal {:>3} | {} | {:.3} | {:>3} {:>2} {:>2} {:>2} | {:?} ({:?}) | {:.0}/{:.0}/{:.0} | {:.3}",
            cond_label(c), o.accepted, hp(&o.lh.heading), t95, o.lh.b1_ok, o.lh.b1_crash, o.lh.early, o.lh.missed, o.b2_ok, o.b2_crash,
            o.lh.fixes_table as f32 / N as f32, o.lh.fixes_held as f32 / N as f32, o.lh.fixes_flight as f32 / N as f32,
            if o.lh.heading_end.is_empty() { f32::NAN } else { pct_f(&o.lh.heading_end, 95) }
        );
    }
    let worst_h = main_out.iter().map(|o| pct_f(&o.lh.heading, 95)).fold(0.0f32, f32::max);
    let worst_t = main_out.iter().map(|o| pct_f(&o.lh.tilt, 95)).fold(0.0f32, f32::max);
    let low_b1 = main_out.iter().map(|o| o.lh.b1_ok).min().unwrap();
    let low_b2: Vec<usize> = (0..3).map(|i| main_out.iter().map(|o| o.b2_ok[i]).min().unwrap()).collect();
    println!("(a) worst heading p95 {worst_h:.3} rad, worst tilt p95 {worst_t:.3} rad over 48 conditions");
    println!("(b) lowest (b1) {low_b1}; lowest (b2) at 50/100/150 ms {low_b2:?}; sum (b1) ok {} crash {}", main_out.iter().map(|o| o.lh.b1_ok).sum::<usize>(), main_out.iter().map(|o| o.lh.b1_crash).sum::<usize>());
    println!("registered pass line (a) heading p95 <= {SPEC_HEADING} and tilt p95 <= {SPEC_TILT} rad in all 48: {}", if a_pass { "PASS" } else { "FAIL" });
    println!("registered pass line (b) >= {LINE_OK}/300 in all 48, (b1) and each (b2) delay: {}", if b_pass { "PASS" } else { "FAIL" });

    // ---- Reported rows (no line).
    let sd_med: Vec<f32> = main_out.iter().map(|o| o.lh.table_sd_med).collect();
    let rms: Vec<f32> = main_out.iter().map(|o| o.lh.table_rms).collect();
    let ratio: Vec<f32> = sd_med.iter().zip(&rms).map(|(s, r)| r / s).collect();
    println!(
        "reported: table fixes, median predicted sd {:.4}..{:.4} rad, RMS of delta - true turn {:.4}..{:.4} rad, ratio {:.3}..{:.3} (over 48 conditions)",
        sd_med.iter().cloned().fold(f32::MAX, f32::min), sd_med.iter().cloned().fold(0.0, f32::max),
        rms.iter().cloned().fold(f32::MAX, f32::min), rms.iter().cloned().fold(0.0, f32::max),
        ratio.iter().cloned().fold(f32::MAX, f32::min), ratio.iter().cloned().fold(0.0, f32::max)
    );
    let al_b1_low = main_out.iter().map(|o| o.al_b1.0).min().unwrap();
    let al_b2_low: Vec<usize> = (0..3).map(|i| main_out.iter().map(|o| o.al_b2.0[i]).min().unwrap()).collect();
    let d_b1 = main_out.iter().map(|o| o.lh.b1_ok as i64 - o.al_b1.0 as i64).fold((i64::MAX, i64::MIN), |(l, h), x| (l.min(x), h.max(x)));
    let d_b2: Vec<(i64, i64)> = (0..3).map(|i| main_out.iter().map(|o| o.b2_ok[i] as i64 - o.al_b2.0[i] as i64).fold((i64::MAX, i64::MIN), |(l, h), x| (l.min(x), h.max(x)))).collect();
    println!(
        "reported: heading by construction (no Lighthouse), level-table path: (b1) D3 sum ok {} lowest {al_b1_low} sum crash {}; (b2) lowest {al_b2_low:?}; \
         Lighthouse minus it per condition: (b1) {d_b1:?}, (b2) {d_b2:?}",
        main_out.iter().map(|o| o.al_b1.0).sum::<usize>(), main_out.iter().map(|o| o.al_b1.1).sum::<usize>()
    );
    let d_c3 = main_out.iter().zip(&c3).map(|(o, c)| o.al_b1.0 as i64 - c[1].0 as i64).fold((i64::MAX, i64::MIN), |(l, h), x| (l.min(x), h.max(x)));
    println!("reported: heading by construction with D3, level-table path minus C3's D3 (session 08 path), per condition: {d_c3:?}");
    let offh: Vec<f32> = main_out.iter().map(|o| pct_f(&o.off_heading, 50)).collect();
    let offt: f32 = main_out.iter().map(|o| (pct_f(&o.lh.tilt, 95) - pct_f(&o.off_tilt, 95)).abs()).fold(0.0, f32::max);
    println!(
        "reported: Lighthouse off, level-table path: release heading p50 {:.3}..{:.3} rad; (b1) lowest {} highest {}; 150 ms lowest {} highest {}; \
         tilt p95 Lighthouse minus off, max |diff| {offt:.4} rad",
        offh.iter().cloned().fold(f32::MAX, f32::min), offh.iter().cloned().fold(0.0, f32::max),
        main_out.iter().map(|o| o.off_b1.0).min().unwrap(), main_out.iter().map(|o| o.off_b1.0).max().unwrap(),
        main_out.iter().map(|o| o.off_b2_150.0).min().unwrap(), main_out.iter().map(|o| o.off_b2_150.0).max().unwrap()
    );

    let dh = main_out.iter().zip(&c7[0]).map(|(o, s)| pct_f(&o.lh.heading, 95) - pct_f(&s.heading, 95)).fold((f32::MAX, f32::MIN), |(l, h), x| (l.min(x), h.max(x)));
    let db = main_out.iter().zip(&c7[0]).map(|(o, s)| o.lh.b1_ok as i64 - s.b1_ok as i64).fold((i64::MAX, i64::MIN), |(l, h), x| (l.min(x), h.max(x)));
    println!("reported: main, gated fit minus session 11's (C7), per condition: heading p95 ({:.4}, {:.4}) rad; (b1) ok {db:?}", dh.0, dh.1);

    // ---- Stress rows (no line), then the spec rows and sigma x 20's identity (lines).
    println!(
        "stress rows, over 48 conditions: (a) worst heading p95, worst tilt p95, conditions failing (a); (b1) lowest, sum ok, sum crash; fixes per throw \
         table/held/flight; table sd median range; worst heading p95 at table end / hold end; rejects per 1000 sweeps before release \
         (too few/prior sd/no fit/chi2/inverse/position)"
    );
    let row_line = |label: &str, outs: &[RowOut]| {
        let wh = outs.iter().map(|o| pct_f(&o.heading, 95)).fold(0.0f32, f32::max);
        let wt = outs.iter().map(|o| pct_f(&o.tilt, 95)).fold(0.0f32, f32::max);
        let fail = outs.iter().filter(|o| pct_f(&o.heading, 95) > SPEC_HEADING || pct_f(&o.tilt, 95) > SPEC_TILT).count();
        let n = (outs.len() * N) as f32;
        let sds: Vec<f32> = outs.iter().map(|o| o.table_sd_med).collect();
        let wte = outs.iter().map(|o| pct_f(&o.heading_table_end, 95)).fold(0.0f32, f32::max);
        let whe = outs.iter().map(|o| pct_f(&o.heading_hold_end, 95)).fold(0.0f32, f32::max);
        let sweeps = outs.iter().map(|o| o.sweeps).sum::<u64>() as f64;
        let rej: Vec<String> = (0..6).map(|i| format!("{:.1}", 1000.0 * outs.iter().map(|o| o.rejects[i]).sum::<u64>() as f64 / sweeps)).collect();
        println!(
            "  {label:>24}: (a) {wh:.3} {wt:.3} fail {fail:>2} | (b1) lowest {:>3} sum {:>5} crash {:>3} early {} missed {} | fixes {:.0}/{:.0}/{:.0} | sd {:.4}..{:.4} \
             | table/hold end {wte:.3}/{whe:.3} | rejects {}",
            outs.iter().map(|o| o.b1_ok).min().unwrap(), outs.iter().map(|o| o.b1_ok).sum::<usize>(), outs.iter().map(|o| o.b1_crash).sum::<usize>(),
            outs.iter().map(|o| o.early).sum::<usize>(), outs.iter().map(|o| o.missed).sum::<usize>(),
            outs.iter().map(|o| o.fixes_table).sum::<u64>() as f32 / n, outs.iter().map(|o| o.fixes_held).sum::<u64>() as f32 / n,
            outs.iter().map(|o| o.fixes_flight).sum::<u64>() as f32 / n,
            sds.iter().cloned().fold(f32::MAX, f32::min), sds.iter().cloned().fold(0.0, f32::max), rej.join("/")
        );
        fail
    };
    let main_rows: Vec<RowOut> = main_out.iter().map(|o| o.lh.clone()).collect();
    row_line("main", &main_rows);
    for (i, &l) in DROPOUTS.iter().enumerate() {
        println!(
            "  {:>24}: (a) = main | (b1) lowest {:>3} sum {:>5} crash {:>3} (main lowest {low_b1})",
            format!("dropout {l} s"), main_out.iter().map(|o| o.dropout_ok[i]).min().unwrap(),
            main_out.iter().map(|o| o.dropout_ok[i]).sum::<usize>(), main_out.iter().map(|o| o.dropout_crash[i]).sum::<usize>()
        );
    }
    let mut spec = Vec::new();
    let mut x20 = None;
    for row in stress_rows() {
        let outs = par(&cs, |c| stress_cond(&qp, c, row));
        let fail = row_line(row.label, &outs);
        if row.label == "sigma x4" || row.label == "rect /3 (10 x 5 mm)" {
            spec.push((row.label, fail));
        }
        if row.label == "sigma x20" {
            x20 = Some(outs);
        }
    }
    for (label, fail) in spec {
        println!("registered spec row {label}: (a)'s line (heading p95 <= {SPEC_HEADING}, tilt p95 <= {SPEC_TILT} rad) in all 48: {}", if fail == 0 { "PASS" } else { "FAIL" });
    }
    // Sigma x 20 against Lighthouse off on the same path: no fix anywhere; per throw, release heading and tilt bit-equal;
    // per condition, (b1) ok and crash equal.
    let x20 = x20.expect("sigma x20 row");
    let fixes: u64 = x20.iter().map(|o| o.fixes_table + o.fixes_held + o.fixes_flight).sum();
    let bits = |v: &[f32]| v.iter().map(|x| x.to_bits()).collect::<Vec<u32>>();
    let differ = x20
        .iter()
        .zip(&main_out)
        .filter(|(x, o)| bits(&x.heading) != bits(&o.off_heading) || bits(&x.tilt) != bits(&o.off_tilt) || (x.b1_ok, x.b1_crash) != o.off_b1)
        .count();
    println!(
        "registered line sigma x20 = Lighthouse off: fixes accepted {fixes} (must be 0); conditions differing from off (heading, tilt per throw; (b1) ok, crash) {differ} (must be 0): {}",
        if fixes == 0 && differ == 0 { "PASS" } else { "FAIL" }
    );
}
