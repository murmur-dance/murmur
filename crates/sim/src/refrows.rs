//! The reference rows other binaries' controls compare against (#40, session 18). Before this, `bin/gyro_cal` and
//! `bin/throw_heading` hard-coded the ok and crash counts that E9-sim, E9-sim-est, E9-sim-est2 and E9-sim-est3 printed at
//! the time, so any controller change that moved one of those rows VOIDed them even when every registered line still
//! held. Now a control computes its reference row at the commit it runs on, with the reference experiment's own harness.
//!
//! Each function is that experiment's per-condition loop, copied unchanged from its binary (which is not edited and keeps
//! its own copy): the same draws in the same order, the same scenario and the same classification. A control then
//! compares the binary's own harness against code that is not that harness, so a harness that drifts still VOIDs.
//! Session 30 (#50) adds `est` (`bin/throw_est`), `heading` (`bin/throw_heading`), `hand` (`bin/hand_throw`) and `trigger`
//! (`bin/held_trigger`), for the controls of eleven more binaries.
//! Domain: ideal-state sim (`e9`) and estimated-attitude, ideal-position sim (the rest). Every parameter is PLACEHOLDER.
use crate::{
    hand_path, hand_phase, prerelease_path, prerelease_phase, release_error, run_from, simulate, tilt_error, Attitude, HandParams,
    HandPolicy, ImuParams, PreReleaseParams, PreReleaseRun, QuadParams, Rng, Scenario, State,
};
use murmur_core::estimator::{HeldTrigger, Mahony, MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};

/// Out of `N` throws per condition: the successes (not crashed, RMS position error over 6-8 s under 0.10 m) and crashes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Counts {
    pub ok: usize,
    pub crash: usize,
}

pub const N: usize = 300;
const ACCEL_NOISE: f32 = 0.05; // m/s^2, PLACEHOLDER
const ACCEL_SEED: u64 = 13;
const BIAS_DIR_SEED: u64 = 7;
const AXIS_SEED: u64 = 17;

fn target(_t: f32) -> V3 {
    V3::new(0.0, 0.0, 1.5)
}
fn none(_t: f32) -> V3 {
    V3::ZERO
}

fn scenario() -> Scenario {
    Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 }
}

/// The E9-sim initial-condition draw (`bin/throw.rs`, spin <= 8 rad/s, speed <= 3 m/s).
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

/// E9-sim (`bin/throw.rs` at its default spin and speed): true attitude, through `run_from`.
pub fn e9(qp: &QuadParams, delay: f32) -> Counts {
    let mut rng = Rng::new(42);
    let (mut ok, mut crash) = (0usize, 0usize);
    for _ in 0..N {
        let s0 = throw_state(&mut rng);
        let r = run_from(qp, &scenario(), s0, delay, true);
        let crashed = r.min_z() < 0.05;
        if crashed {
            crash += 1;
        }
        if !crashed && r.rms(6.0, 8.0) < 0.10 {
            ok += 1;
        }
    }
    Counts { ok, crash }
}

/// `bin/throw_est2`'s condition loop: the bias direction drawn per throw from its own stream, after the throw's state.
fn est2_loop(qp: &QuadParams, delay: f32, attitude_for: &dyn Fn(V3) -> Attitude) -> Counts {
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let (mut ok, mut crash) = (0usize, 0usize);
    for _ in 0..N {
        let s0 = throw_state(&mut rng);
        let bdir = V3::new(brng.gauss(), brng.gauss(), brng.gauss()).normalized();
        let (r, _) = simulate(qp, &scenario(), s0, delay, true, attitude_for(bdir));
        let crashed = r.min_z() < 0.05;
        if crashed {
            crash += 1;
        } else if r.rms(6.0, 8.0) < 0.10 {
            ok += 1;
        }
    }
    Counts { ok, crash }
}

/// E9-sim-est (`bin/throw_est2`'s gate rows): the plain magnitude gate, gyro bias of size `b` in a random direction.
pub fn est_gate(qp: &QuadParams, gains: MahonyGains, b: f32, delay: f32) -> Counts {
    est2_loop(qp, delay, &|dir| Attitude::Estimated { imu: imu(dir * b), gains })
}

/// E9-sim-est2 (`bin/throw_est2`'s policy rows): the throw-mode accelerometer policy.
pub fn est2_policy(qp: &QuadParams, gains: MahonyGains, policy: ThrowAccelPolicy, b: f32, delay: f32) -> Counts {
    est2_loop(qp, delay, &|dir| Attitude::EstimatedThrowPolicy { imu: imu(dir * b), gains, policy })
}

/// E9-sim-est3 (`bin/throw_est3`'s rows): the estimate started off by a pure tilt error `e0` about a horizontal axis
/// drawn per throw from its own stream; `policy` None is the gate.
pub fn est3(qp: &QuadParams, gains: MahonyGains, policy: Option<ThrowAccelPolicy>, b: f32, e0: f32, delay: f32) -> Counts {
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut arng = Rng::new(AXIS_SEED);
    let (mut ok, mut crash) = (0usize, 0usize);
    for _ in 0..N {
        let s0 = throw_state(&mut rng);
        let bdir = V3::new(brng.gauss(), brng.gauss(), brng.gauss()).normalized();
        let axis = V3::new(arng.gauss(), arng.gauss(), 0.0);
        let att = Attitude::EstimatedFrom { imu: imu(bdir * b), gains, policy, init_err: tilt_error(axis, e0) };
        let (r, _) = simulate(qp, &scenario(), s0, delay, true, att);
        let crashed = r.min_z() < 0.05;
        if crashed {
            crash += 1;
        } else if r.rms(6.0, 8.0) < 0.10 {
            ok += 1;
        }
    }
    Counts { ok, crash }
}

// ---- Session 30 (#50): four more reference loops, each copied unchanged from its binary (which is not edited and
// keeps its own copy). `sim/tests/refrows_more.rs` holds each copy to the rows its binary prints.

/// E9-sim-est as `bin/throw_est` computes it (its `run_condition` with `est`): the plain magnitude gate, gyro bias of
/// size `b` in a random direction. The same protocol as `est_gate`, which is `bin/throw_est2`'s copy; this one is
/// throw_est's, so `bin/throw_est2`'s gate control compares its loop with another binary's.
pub fn est(qp: &QuadParams, gains: MahonyGains, b: f32, delay: f32) -> Counts {
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let (mut ok, mut crash) = (0usize, 0usize);
    for _ in 0..N {
        let s0 = throw_state(&mut rng);
        let bdir = V3::new(brng.gauss(), brng.gauss(), brng.gauss()).normalized();
        let sc = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
        let (r, _) = simulate(qp, &sc, s0, delay, true, Attitude::Estimated { imu: imu(bdir * b), gains });
        let crashed = r.min_z() < 0.05;
        if crashed {
            crash += 1;
        } else if r.rms(6.0, 8.0) < 0.10 {
            ok += 1;
        }
    }
    Counts { ok, crash }
}

const SIGN_SEED: u64 = 61;

/// E9-sim-heading (`bin/throw_heading`'s `run_condition` with its `est` closure): the estimate started off by
/// R_z(s psi0) T(axis, e_t), the tilt axis and the sign drawn per throw from their own streams; `policy` None is the gate.
pub fn heading(qp: &QuadParams, gains: MahonyGains, policy: Option<ThrowAccelPolicy>, b: f32, e_t: f32, psi: f32, delay: f32) -> Counts {
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut arng = Rng::new(AXIS_SEED);
    let mut srng = Rng::new(SIGN_SEED);
    let (mut ok, mut crash) = (0usize, 0usize);
    for _ in 0..N {
        let s0 = throw_state(&mut rng);
        let bdir = V3::new(brng.gauss(), brng.gauss(), brng.gauss()).normalized();
        let axis = V3::new(arng.gauss(), arng.gauss(), 0.0);
        let sign = if srng.gauss() >= 0.0 { 1.0 } else { -1.0 };
        let att = Attitude::EstimatedFrom { imu: imu(bdir * b), gains, policy, init_err: release_error(axis, e_t, sign * psi) };
        let (r, _) = simulate(qp, &scenario(), s0, delay, true, att);
        let crashed = r.min_z() < 0.05;
        if crashed {
            crash += 1;
        } else if r.rms(6.0, 8.0) < 0.10 {
            ok += 1;
        }
    }
    Counts { ok, crash }
}

/// The 50 / 100 / 150 ms delays of the hand and trigger experiments.
pub const HAND_DELAYS: [f32; 3] = [0.05, 0.10, 0.15];
const HAND_DIR_SEED: u64 = 43;
const HAND_GYRO_SEED: u64 = 31;
const HAND_ACCEL_SEED: u64 = 37;
const PRE_GYRO_SEED: u64 = 31; // held_trigger's names for the pre-release streams (the same values)
const PRE_ACCEL_SEED: u64 = 37;
const MOTION_SEED: u64 = 53;
const OFF_AXIS_SEED: u64 = 59;
const TRUE_BIAS: f32 = 0.2; // rad/s
const SPEC_RESIDUAL: f32 = 0.05; // rad/s

/// One hand or trigger row: release tilt error p50 / p95 / max as printed (`{:.3}`, rad), and ok and crash at
/// `HAND_DELAYS`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HandRow {
    pub tilt: [String; 3],
    pub ok: [usize; 3],
    pub crash: [usize; 3],
}

fn copy(s: &State) -> State {
    State { p: s.p, v: s.v, q: s.q, w: s.w, thrust: s.thrust }
}
fn unit(rng: &mut Rng) -> V3 {
    V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized()
}
fn horizontal(rng: &mut Rng) -> V3 {
    V3::new(rng.gauss(), rng.gauss(), 0.0).normalized()
}
fn pct(v: &[f32], p: usize) -> f32 {
    let mut v = v.to_vec();
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v[(v.len() * p / 100).min(v.len() - 1)]
}
fn max(v: &[f32]) -> f32 {
    v.iter().cloned().fold(0.0, f32::max)
}
/// One throw of the E9-sim protocol with the given attitude; (success, crash). `bin/hand_throw`'s and
/// `bin/held_trigger`'s `fly`.
fn fly(qp: &QuadParams, s0: State, delay: f32, att: Attitude) -> (bool, bool) {
    let (r, _) = simulate(qp, &scenario(), s0, delay, true, att);
    let crashed = r.min_z() < 0.05;
    (!crashed && r.rms(6.0, 8.0) < 0.10, crashed)
}
fn imu_seed(bias: V3, seed: u64) -> ImuParams {
    ImuParams { gyro_bias: bias, accel_noise: ACCEL_NOISE, accel_seed: seed }
}
fn tilt_row(tilt: &[f32]) -> [String; 3] {
    let f = |x: f32| format!("{x:.3}");
    [f(pct(tilt, 50)), f(pct(tilt, 95)), f(max(tilt))]
}

/// E9-sim-hand (`bin/hand_throw`'s `run_cond`, all three hand policies as it runs them): the condition (b, T_w, A, Om);
/// returns the row of hand policy `j` (0 the magnitude gate, 1 held; 2, freeze, is not flown).
pub fn hand(qp: &QuadParams, b: f32, tw: f32, a: f32, om: f32, j: usize) -> HandRow {
    assert!(j < 2, "freeze is not flown");
    let g = MahonyGains::default();
    let pol = ThrowAccelPolicy::default();
    let pols = [HandPolicy::Magnitude, HandPolicy::Held(pol), HandPolicy::Freeze];
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut hrng = Rng::new(HAND_DIR_SEED);
    let mut tilt: [Vec<f32>; 3] = Default::default();
    let (mut ok, mut crash) = ([[0usize; 3]; 2], [[0usize; 3]; 2]);
    for _ in 0..N {
        let s0 = throw_state(&mut rng);
        let bias = unit(&mut brng) * b;
        let swing_dir = unit(&mut hrng);
        let wobble_axis = unit(&mut hrng);
        let h = HandParams { duration: tw, swing: a, wobble: om, swing_dir, wobble_axis };
        let path = hand_path(&h, s0.q, s0.w, s0.v);
        let mut starts: [Option<Mahony>; 2] = [None, None];
        for (k, p) in pols.iter().enumerate() {
            let r = hand_phase(&path, &imu_seed(bias, HAND_ACCEL_SEED), 0.05, HAND_GYRO_SEED, g, *p);
            tilt[k].push(r.tilt_err);
            if k < 2 {
                starts[k] = Some(r.est);
            }
        }
        for (k, st) in starts.iter().enumerate() {
            for (i, &d) in HAND_DELAYS.iter().enumerate() {
                let att = Attitude::EstimatedFromState { imu: imu_seed(bias, ACCEL_SEED), policy: pol, start: st.unwrap() };
                let (good, crashed) = fly(qp, copy(&s0), d, att);
                ok[k][i] += good as usize;
                crash[k][i] += crashed as usize;
            }
        }
    }
    HandRow { tilt: tilt_row(&tilt[j]), ok: ok[j], crash: crash[j] }
}

/// E9-sim-trigger's main kind (`bin/held_trigger`'s `run_cond` with `Kind::Main`): table, pick-up, a hold of `hold` s
/// (tremor, plus sway if `sway`), the wind-up with swing `swing` g, the held policy entered by the stillness calibration;
/// the true bias calibrated away, or left at the spec residual if `spec`.
pub fn trigger(qp: &QuadParams, spec: bool, hold: f32, sway: bool, swing: f32) -> HandRow {
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut hrng = Rng::new(HAND_DIR_SEED);
    let mut mrng = Rng::new(MOTION_SEED);
    let mut orng = Rng::new(OFF_AXIS_SEED);
    let (mut tilt, mut ok, mut crash) = (Vec::new(), [0usize; 3], [0usize; 3]);
    for _ in 0..N {
        let s0 = throw_state(&mut rng);
        let bdir = unit(&mut brng);
        let (swing_dir, wobble_axis) = (unit(&mut hrng), unit(&mut hrng));
        let (pickup_axis, tremor_axis, tremor_dir, sway_dir) = (unit(&mut mrng), unit(&mut mrng), unit(&mut mrng), horizontal(&mut mrng));
        let _off_axis = horizontal(&mut orng); // drawn every throw, as held_trigger does; used only by its Off kind
        let wind = HandParams { duration: 0.5, swing, wobble: 4.0, swing_dir, wobble_axis };
        let pp = PreReleaseParams {
            table: 10.0,
            pickup: 0.3,
            pickup_rate: 1.5,
            pickup_lift: 3.0,
            hold,
            tremor_rate: 0.5,
            tremor_accel: 0.05,
            tremor_hz: 8.0,
            sway: if sway { 0.15 } else { 0.0 },
            sway_hz: 1.0,
            pickup_axis,
            tremor_axis,
            tremor_dir,
            sway_dir,
        };
        let path = prerelease_path(&pp, &wind, s0.q, s0.w, s0.v);
        let run = PreReleaseRun { residual: if spec { Some(bdir * SPEC_RESIDUAL) } else { None }, late: None, off: None, hold_gyro_only: false };
        let r = prerelease_phase(&path, &imu_seed(bdir * TRUE_BIAS, PRE_ACCEL_SEED), 0.05, PRE_GYRO_SEED, g, HeldTrigger::new(pol), run);
        tilt.push(r.tilt_err);
        let Some(resid) = r.residual else { continue }; // refused: the drone does not arm (a failed throw)
        for (i, &d) in HAND_DELAYS.iter().enumerate() {
            let att = Attitude::EstimatedFromState { imu: imu_seed(resid, ACCEL_SEED), policy: pol, start: r.est };
            let (good, crashed) = fly(qp, copy(&s0), d, att);
            ok[i] += good as usize;
            crash[i] += crashed as usize;
        }
    }
    HandRow { tilt: tilt_row(&tilt), ok, crash }
}

/// A reference row at `HAND_DELAYS` (50 / 100 / 150 ms), one thread per delay: (ok, crash).
pub fn row3(f: impl Fn(f32) -> Counts + Sync) -> ([usize; 3], [usize; 3]) {
    let c: Vec<Counts> = std::thread::scope(|s| {
        let f = &f;
        let hs: Vec<_> = HAND_DELAYS.iter().map(|&d| s.spawn(move || f(d))).collect();
        hs.into_iter().map(|h| h.join().unwrap()).collect()
    });
    ([c[0].ok, c[1].ok, c[2].ok], [c[0].crash, c[1].crash, c[2].crash])
}

// ---------------------------------------------------------------------------------------------------------------------
// Session 31 (#50): the E2 position rows. These are not copies: each row is run by the harness of the binary that prints
// it (`crate::exp`), looked up by the name that binary prints, and formatted as that binary prints it. Domain: closed
// loop estimated-state sim; IMU-, Lighthouse- and hand-model sim; every parameter PLACEHOLDER.
use crate::exp::{pos_bias, pos_out, throw_pos};

/// mm to two decimals, as `bin/pos_out`, `bin/pos_bias` and `bin/throw_pos` print them.
fn f2(x: f32) -> String {
    format!("{:.2}", x * 1000.0)
}
fn find<C: Copy, S: AsRef<str>>(list: &[(S, C)], name: &str, bin: &str) -> C {
    list.iter().find(|(n, _)| n.as_ref() == name).unwrap_or_else(|| panic!("bin/{bin} prints no row {name:?}")).1
}
fn get<'a, T>(rows: &'a [(String, T)], name: &str) -> &'a T {
    &rows.iter().find(|(n, _)| n == name).unwrap_or_else(|| panic!("row {name:?} was not requested")).1
}

/// Rows of `bin/pos_out`, `bin/pos_bias`, `bin/throw_pos` and `throw_pos --diag`, by printed name, all run in parallel.
#[derive(Default)]
pub struct E2Rows {
    out_hc: Vec<(String, Vec<pos_out::OneHc>)>,
    out_t: Vec<(String, pos_out::TRow)>,
    bias_hc: Vec<(String, Vec<pos_bias::OneHc>)>,
    bias_t: Vec<(String, pos_bias::TRow)>,
    pos: Vec<(String, throw_pos::TRow)>,
    diag: Vec<(String, [[Vec<f32>; 4]; 3])>,
}

/// The rows to run, by the names their binaries print.
#[derive(Default)]
pub struct E2Names<'a> {
    pub out_hc: &'a [&'a str],
    pub out_t: &'a [&'a str],
    pub bias_hc: &'a [&'a str],
    pub bias_t: &'a [&'a str],
    pub pos: &'a [&'a str],
    pub diag: &'a [&'a str],
}

impl E2Rows {
    pub fn run(w: &E2Names) -> E2Rows {
        let (ol, otl, bl, btl, pl, dl) = (pos_out::hc_list(), pos_out::t_list(), pos_bias::hc_list(), pos_bias::t_list(), throw_pos::list(), throw_pos::diag_list());
        let (od, bd, pd) = (pos_out::draws(), pos_bias::draws(), throw_pos::draws());
        let own = |v: &[&str]| v.iter().map(|n| n.to_string()).collect::<Vec<_>>();
        std::thread::scope(|s| {
            let (od, bd, pd) = (&od, &bd, &pd);
            let oh: Vec<_> = w.out_hc.iter().map(|&n| { let c = find(&ol, n, "pos_out"); s.spawn(move || pos_out::run_hc_row(c)) }).collect();
            let ot: Vec<_> = w.out_t.iter().map(|&n| { let c = find(&otl, n, "pos_out"); s.spawn(move || pos_out::run_t_row(c, od)) }).collect();
            let bh: Vec<_> = w.bias_hc.iter().map(|&n| { let c = find(&bl, n, "pos_bias"); s.spawn(move || pos_bias::run_hc_row(c)) }).collect();
            let bt: Vec<_> = w.bias_t.iter().map(|&n| { let c = find(&btl, n, "pos_bias"); s.spawn(move || pos_bias::run_t_row(c, bd)) }).collect();
            let ph: Vec<_> = w.pos.iter().map(|&n| { let c = find(&pl, n, "throw_pos"); s.spawn(move || throw_pos::run_row(c, pd)) }).collect();
            let dh: Vec<_> = w.diag.iter().map(|&n| { let c = find(&dl, n, "throw_pos --diag"); s.spawn(move || throw_pos::diag_row(c, pd)) }).collect();
            fn join<T>(n: Vec<String>, h: Vec<std::thread::ScopedJoinHandle<'_, T>>) -> Vec<(String, T)> {
                n.into_iter().zip(h).map(|(n, h)| (n, h.join().unwrap())).collect()
            }
            E2Rows {
                out_hc: join(own(w.out_hc), oh),
                out_t: join(own(w.out_t), ot),
                bias_hc: join(own(w.bias_hc), bh),
                bias_t: join(own(w.bias_t), bt),
                pos: join(own(w.pos), ph),
                diag: join(own(w.diag), dh),
            }
        })
    }
    /// `bin/pos_out`'s `print_main` "RMS_e worst" for H or C row `name`.
    pub fn out_rms(&self, name: &str) -> String {
        f2(pos_out::worst(get(&self.out_hc, name).iter().map(|o| o.rms_e)))
    }
    /// `bin/pos_out`'s `print_main` "track RMS worst".
    pub fn out_track(&self, name: &str) -> String {
        f2(pos_out::worst(get(&self.out_hc, name).iter().map(|o| o.track)))
    }
    /// `bin/pos_out`'s `print_out` "max |e| over [T_OUT, T_OUT + l + 1) worst".
    pub fn out_max(&self, name: &str) -> String {
        f2(pos_out::worst(get(&self.out_hc, name).iter().map(|o| o.max_out)))
    }
    /// `bin/pos_out`'s `print_out` "max |p - p_ref| worst", against its reference row `refn`, as its `main` calls it.
    pub fn out_dep(&self, name: &str, refn: &str, l: f32) -> String {
        f2(pos_out::worst(pos_out::departure(get(&self.out_hc, name), get(&self.out_hc, refn), l).into_iter()))
    }
    /// `bin/pos_out`'s `print_t` ok per delay for T row `name`.
    pub fn out_ok(&self, name: &str) -> [usize; 3] {
        get(&self.out_t, name).cells.map(|c| c.ok)
    }
    /// `bin/pos_out`'s `print_t` "|e| at arming p95" per delay.
    pub fn out_arm(&self, name: &str) -> [String; 3] {
        let r = get(&self.out_t, name);
        [0, 1, 2].map(|j| f2(pos_out::p95(&r.e_arm[j])))
    }
    /// `bin/pos_bias`'s `print_out` "max |e| over [T_OUT, T_OUT + l + 1) worst".
    pub fn bias_max(&self, name: &str) -> String {
        f2(pos_bias::worst(get(&self.bias_hc, name).iter().map(|o| o.max_out)))
    }
    /// `bin/pos_bias`'s `print_bias` "Mahony bias err worst x-y", mrad/s to three decimals.
    pub fn bias_bxy(&self, name: &str) -> String {
        format!("{:.3}", pos_bias::mm(pos_bias::worst(get(&self.bias_hc, name).iter().map(|o| o.bxy12))))
    }
    /// `bin/pos_bias`'s `print_t` ok per delay.
    pub fn bias_ok(&self, name: &str) -> [usize; 3] {
        get(&self.bias_t, name).cells.map(|c| c.ok)
    }
    /// `bin/pos_bias`'s `print_t` "|e| at arming p95" per delay.
    pub fn bias_arm(&self, name: &str) -> [String; 3] {
        let r = get(&self.bias_t, name);
        [0, 1, 2].map(|j| f2(pos_bias::p95(&r.e_arm[j])))
    }
    /// `bin/throw_pos`'s `print_row` "D over ok throws p95" per delay.
    pub fn pos_d(&self, name: &str) -> [String; 3] {
        let r = get(&self.pos, name);
        [0, 1, 2].map(|j| f2(throw_pos::p95(&r.d_ok[j])))
    }
    /// `throw_pos --diag`'s "D p95" per delay.
    pub fn diag_d(&self, name: &str) -> [String; 3] {
        let v = get(&self.diag, name);
        [0, 1, 2].map(|j| f2(throw_pos::p95(&v[j][0])))
    }
}

/// #65's still-drone probe (session 23, an untracked file in a scratch worktree at b34cd08): `tests/bias_out.rs`'s
/// `still_bias(heading, true)`, a private function of an inherited test, so copied here unchanged but for its return:
/// Mahony's x-y bias-estimate error (rad/s) and tilt error (rad) after 20 s, each to six decimals, as `bin/pos_bias_lo`'s
/// K0 prints them. Rebuilt in session 31 (#50). Domain: estimated-attitude sim of a still drone; Lighthouse-model sim.
pub fn still_drone(heading: f32) -> (String, String) {
    use crate::{lh_sweep, LhSim};
    use murmur_core::biaspos::{BiasPosEstimator, BiasPosParams};
    use murmur_core::control::GRAVITY;
    use murmur_core::lighthouse::MAX_SENSORS;
    const B: V3 = V3 { x: 0.015, y: -0.01, z: 0.0 };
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
    let add = true;
    let lh = LhSim { seed: 2000, ..LhSim::placeholder() };
    let q_true = yaw(heading);
    let p_true = V3::new(0.3, -0.2, 1.0);
    let mut m = Mahony::new(MahonyGains::default(), q_true);
    let mut e = BiasPosEstimator::new(BiasPosParams::default(), p_true + V3::new(0.01, 0.0, -0.01), V3::ZERO);
    let mut rng = Rng::new(lh.seed);
    let f = q_true.rotate_inv(V3::new(0.0, 0.0, GRAVITY));
    for k in 0..20_000usize {
        for j in 0..2 {
            if k % lh.period == lh.offset[j] {
                let sw = lh_sweep(&lh, j, p_true, q_true, &[false; MAX_SENSORS], &mut rng);
                e.update_sweep(&lh.stations[j], &lh.rx, &sw, m.q());
                m.rotate_world(e.take_tilt());
                let db = e.take_bias();
                if add {
                    m.add_bias(db);
                }
            }
        }
        let q_k = m.q();
        m.update_with(B, f, 0.001, false);
        e.predict(f, q_k, 0.001);
    }
    let (b, t) = (xy(m.bias() - B), up_err(m.q(), q_true));
    (format!("{b:.6}"), format!("{t:.6}"))
}

// ---------------------------------------------------------------------------------------------------------------------
// Session 31 (#50): the E9 release-detector and Lighthouse rows, run by the harnesses that print them (`crate::exp`),
// with the airframe their binaries' `main` uses (`QuadParams::micro45()`), not the caller's. Each total is computed as the
// binary's `main` computes the number it prints; where a person summed printed columns (D1's and D2's (c)), as stated.
// Domain: IMU-, hand- and Lighthouse-model sim; estimated-attitude, ideal-position sim; every parameter PLACEHOLDER.
use crate::exp::{throw_detect, throw_detect2, throw_detect3, throw_lh, throw_lh2, throw_sens};

/// E9-sim-detect's D1 totals (`bin/throw_detect`): false triggers and near misses in the main no-release sequences, early
/// fires in the 48 throw conditions, latency over every detected throw (p50, p95, max, n), as its "totals" and "D1
/// latency" lines print them; and (c), sum ok / lowest ok / sum crash over its 48 printed rows, a person's sum (session 09).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct D1Ref {
    pub false_trig: usize,
    pub early: usize,
    pub near: usize,
    pub lat: (usize, usize, usize, usize),
    pub c: (usize, usize, usize),
}
pub fn detect_d1() -> D1Ref {
    let (_, touts, nconds, nouts) = throw_detect::grid(&QuadParams::micro45());
    let main = || nconds.iter().zip(&nouts).filter(|((_, _, m), _)| *m).map(|(_, o)| o);
    let lat: Vec<usize> = touts.iter().flat_map(|o| o.d[0].lat_ms.iter().copied()).collect();
    D1Ref {
        false_trig: main().map(|o| o.fired[0]).sum(),
        early: touts.iter().map(|o| o.d[0].early).sum(),
        near: main().map(|o| o.near[0]).sum(),
        lat: (throw_detect::pct_u(&lat, 50), throw_detect::pct_u(&lat, 95), *lat.iter().max().unwrap(), lat.len()),
        c: (touts.iter().map(|o| o.ok).sum(), touts.iter().map(|o| o.ok).min().unwrap(), touts.iter().map(|o| o.crash).sum()),
    }
}

/// E9-sim-detect2's D2 totals (`bin/throw_detect2`), over its 48 main throw conditions: (no-release fired, early) and
/// latency as its "totals" and "D2 latency" lines print them; (c) sum ok / lowest / sum crash, a person's sum of its
/// printed column (session 09); the late spin-up's D2 early; and per stress variant 1 (Izz x0.9), 2 (Izz x1.1) and 3 (J
/// iso): missed, latencies over the budget and the max latency, as its "detector" lines print them.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct D2Ref {
    pub b: (usize, usize),
    pub lat: (usize, usize, usize, usize),
    pub c: (usize, usize, usize),
    pub late_early: usize,
    pub variants: Vec<(usize, usize, usize)>,
}
pub fn detect2_d2() -> D2Ref {
    let (tconds, touts, nconds, nouts) = throw_detect2::grid(&QuadParams::micro45());
    let main_t: Vec<_> = tconds.iter().zip(&touts).filter(|((.., late), _)| !late).map(|(_, o)| o).collect();
    let lat2: Vec<usize> = main_t.iter().flat_map(|o| o.d2[0].lat_ms.iter().copied()).collect();
    let b2: usize = nconds.iter().zip(&nouts).filter(|((_, _, m), _)| *m).map(|(_, o)| o.fired[1]).sum();
    let late = tconds.iter().zip(&touts).find(|((.., l), _)| *l).unwrap().1;
    let variants = (1..throw_detect2::d2_variants().len())
        .map(|i| {
            let lat: Vec<usize> = main_t.iter().flat_map(|o| o.d2[i].lat_ms.iter().copied()).collect();
            (main_t.iter().map(|o| o.d2[i].missed).sum(), lat.iter().filter(|&&l| l > throw_detect2::BUDGET_MS).count(), *lat.iter().max().unwrap())
        })
        .collect();
    D2Ref {
        b: (b2, main_t.iter().map(|o| o.d2[0].early).sum()),
        lat: (throw_detect2::pct_u(&lat2, 50), throw_detect2::pct_u(&lat2, 95), *lat2.iter().max().unwrap(), lat2.len()),
        c: (main_t.iter().map(|o| o.c2.0).sum(), main_t.iter().map(|o| o.c2.0).min().unwrap(), main_t.iter().map(|o| o.c2.1).sum()),
        late_early: late.d2[0].early,
        variants,
    }
}

/// E9-sim-detect3's "(c) D3 s=1" sum ok / lowest / sum crash over its 48 main throw conditions (`bin/throw_detect3`'s
/// `c3v`, printed directly).
pub fn detect3_c3() -> (usize, usize, usize) {
    let (tconds, touts, _, _) = throw_detect3::grid(&QuadParams::micro45());
    let main_t: Vec<_> = tconds.iter().zip(&touts).filter(|((.., late), _)| !late).map(|(_, o)| o).collect();
    (main_t.iter().map(|o| o.c3.0).sum(), main_t.iter().map(|o| o.c3.0).min().unwrap(), main_t.iter().map(|o| o.c3.1).sum())
}

/// An E9-sim-lh row (`bin/throw_lh`) as its `row_line` prints it: worst heading p95 over the 48 conditions ({:.3}), (b1)
/// sum ok and sum crash. "main" is its main grid (`main_cond`); any other label is one of its `stress_rows`.
pub fn lh_row(label: &str) -> (String, usize, usize) {
    let qp = QuadParams::micro45();
    let cs = throw_lh::conds();
    let outs: Vec<throw_lh::RowOut> = if label == "main" {
        throw_lh::par(&cs, |c| throw_lh::main_cond(&qp, c)).into_iter().map(|o| o.lh).collect()
    } else {
        let row = throw_lh::stress_rows().into_iter().find(|r| r.label == label).unwrap_or_else(|| panic!("bin/throw_lh prints no row {label:?}"));
        throw_lh::par(&cs, |c| throw_lh::stress_cond(&qp, c, row))
    };
    let wh = outs.iter().map(|o| throw_lh::pct_f(&o.heading, 95)).fold(0.0f32, f32::max);
    (format!("{wh:.3}"), outs.iter().map(|o| o.b1_ok).sum(), outs.iter().map(|o| o.b1_crash).sum())
}

/// An E9-sim-lh2 row (`bin/throw_lh2`) as its `row_line` prints it: worst heading p95 ({:.3}), (b1) lowest ok, sum ok and
/// sum crash. "main" is its main grid (`main_cond`); any other label is one of its `stress_rows`.
pub fn lh2_row(label: &str) -> (String, usize, usize, usize) {
    let qp = QuadParams::micro45();
    let cs = throw_lh2::conds();
    let outs: Vec<throw_lh2::RowOut> = if label == "main" {
        throw_lh2::par(&cs, |c| throw_lh2::main_cond(&qp, c)).into_iter().map(|o| o.lh).collect()
    } else {
        let row = throw_lh2::stress_rows().into_iter().find(|r| r.label == label).unwrap_or_else(|| panic!("bin/throw_lh2 prints no row {label:?}"));
        throw_lh2::par(&cs, |c| throw_lh2::stress_cond(&qp, c, row))
    };
    let wh = outs.iter().map(|o| throw_lh2::pct_f(&o.heading, 95)).fold(0.0f32, f32::max);
    (format!("{wh:.3}"), outs.iter().map(|o| o.b1_ok).min().unwrap(), outs.iter().map(|o| o.b1_ok).sum(), outs.iter().map(|o| o.b1_crash).sum())
}

/// An E9-sim-sens row (`bin/throw_sens`) as it prints it: heading and tilt ({:.3}), lowest ok, sum ok, sum crash. `None`
/// is its nominal row; `Some((id, x))` is parameter #id's row at x (its `params()`).
pub fn sens_row(p: Option<(usize, f64)>) -> (String, String, usize, usize, usize) {
    let r = match p {
        None => throw_sens::run_row(&throw_sens::nominal()),
        Some((id, x)) => {
            let ps = throw_sens::params();
            let k = ps.iter().find(|q| q.id == id).and_then(|q| q.rows.iter().find(|(v, _)| *v == x)).unwrap_or_else(|| panic!("bin/throw_sens prints no row #{id} at {x}")).1;
            throw_sens::run_row(&k)
        }
    };
    (format!("{:.3}", r.h), format!("{:.3}", r.t), r.b, r.sum_ok, r.sum_crash)
}

/// `n` with a comma every three digits, as `bin/throw_sens` writes its C1-C3 want counts ("14,304").
pub fn thousands(n: usize) -> String {
    let d = n.to_string();
    let mut out = String::new();
    for (i, ch) in d.chars().enumerate() {
        if i > 0 && (d.len() - i).is_multiple_of(3) {
            out.push(',');
        }
        out.push(ch);
    }
    out
}
