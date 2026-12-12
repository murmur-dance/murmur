//! E9-sim-trigger: the held policy entered by the IMU-only trigger (accepted stillness calibration) through table,
//! pick-up, hold and wind-up, instead of by fiat. Registered in docs/EXPERIMENTS.md (commit 76ce3de) before this binary
//! existed. Domains: release error is IMU-model sim, PLACEHOLDER hand model; end to end is estimated-attitude,
//! ideal-position sim, PLACEHOLDER hand model. Every hand, IMU and airframe parameter is PLACEHOLDER.
//! Controls run first; any mismatch voids the run (exit code 2) before any trigger row prints: truth reproduces E9-sim,
//! from-state reproduces E9-sim-est2, and the E9-sim-hand (b) path reproduces its session-05 row. Since session 30 (#50)
//! the three references are computed at the commit this runs on, by `bin/throw`'s, `bin/throw_est2`'s and
//! `bin/hand_throw`'s loops (`murmur_sim::refrows::e9`, `est2_policy`, `hand`), not hard-coded, so a controller change
//! that moves them does not VOID this run; a harness here that drifts still does.
//! The library compiles this file a second time as `murmur_sim::exp::held_trigger` (session 31, #50): other binaries' controls
//! run its rows, so a change here changes their references too.
use murmur_core::estimator::{HeldTrigger, Mahony, MahonyGains, ThrowAccelPolicy};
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
pub const OFF_AXIS_SEED: u64 = 59;
pub const TRUE_BIAS: f32 = 0.2; // rad/s, calibrated away ("cal")
pub const SPEC_RESIDUAL: f32 = 0.05; // rad/s ("spec")
pub const T_W: f32 = 0.5;
pub const WOBBLE: f32 = 4.0;

/// The E9-sim initial-condition draw, in E9-sim's order (copied unchanged from `bin/hand_throw`).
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
pub fn pct(v: &[f32], p: usize) -> f32 {
    let mut v = v.to_vec();
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v[(v.len() * p / 100).min(v.len() - 1)]
}
pub fn max(v: &[f32]) -> f32 {
    v.iter().cloned().fold(0.0, f32::max)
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
                        let a = att(&s0, unit(&mut brng));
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

/// Control 3: the session-05 E9-sim-hand (b) row, recomputed with `bin/hand_throw`'s exact calls.
pub fn hand_b_row(qp: &QuadParams) -> ([String; 3], [usize; 3], [usize; 3]) {
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut hrng = Rng::new(HAND_DIR_SEED);
    let (mut tilt, mut ok, mut crash) = (Vec::new(), [0usize; 3], [0usize; 3]);
    for _ in 0..N {
        let s0 = throw_state(&mut rng, 8.0, 3.0);
        let bias = unit(&mut brng) * 0.05;
        let (swing_dir, wobble_axis) = (unit(&mut hrng), unit(&mut hrng));
        let h = HandParams { duration: T_W, swing: 0.25, wobble: WOBBLE, swing_dir, wobble_axis };
        let path = hand_path(&h, s0.q, s0.w, s0.v);
        let r = hand_phase(&path, &imu(bias, PRE_ACCEL_SEED), GYRO_NOISE, PRE_GYRO_SEED, g, HandPolicy::Held(pol));
        tilt.push(r.tilt_err);
        for (i, &d) in DELAYS.iter().enumerate() {
            let att = Attitude::EstimatedFromState { imu: imu(bias, ACCEL_SEED), policy: pol, start: r.est };
            let (good, crashed) = fly(qp, copy(&s0), d, att);
            ok[i] += good as usize;
            crash[i] += crashed as usize;
        }
    }
    let f = |x: f32| format!("{x:.3}");
    ([f(pct(&tilt, 50)), f(pct(&tilt, 95)), f(max(&tilt))], ok, crash)
}

#[derive(Clone, Copy)]
pub enum Kind {
    Main,
    Late(f32),
    Off(f32),
    GyroOnly,
}
#[derive(Clone, Copy)]
pub struct Cond {
    pub kind: Kind,
    pub spec: bool,
    pub hold: f32,
    pub sway: bool,
    pub swing: f32,
}
impl Cond {
    pub fn label(&self) -> String {
        let k = match self.kind {
            Kind::Main => "T1".to_string(),
            Kind::Late(f) => format!("late {f}"),
            Kind::Off(e) => format!("off {e:.2}"),
            Kind::GyroOnly => "gyro-only".to_string(),
        };
        format!(
            "{k:>9} {:>4} {:>4} {:>6} {:>4}",
            if self.spec { "spec" } else { "cal" },
            self.hold,
            if self.sway { "sway" } else { "tremor" },
            self.swing
        )
    }
}
#[derive(Default)]
pub struct Out {
    pub tilt: Vec<f32>,
    pub entry: Vec<f32>,
    pub resid: Vec<f32>,
    pub hold_admit: f32,
    pub accepted: usize,
    pub ok: [usize; 3],
    pub crash: [usize; 3],
}

pub fn run_cond(qp: &QuadParams, c: &Cond) -> Out {
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut hrng = Rng::new(HAND_DIR_SEED);
    let mut mrng = Rng::new(MOTION_SEED);
    let mut orng = Rng::new(OFF_AXIS_SEED);
    let mut o = Out::default();
    for _ in 0..N {
        let s0 = throw_state(&mut rng, 8.0, 3.0);
        let bdir = unit(&mut brng);
        let (swing_dir, wobble_axis) = (unit(&mut hrng), unit(&mut hrng));
        let (pickup_axis, tremor_axis, tremor_dir, sway_dir) = (unit(&mut mrng), unit(&mut mrng), unit(&mut mrng), horizontal(&mut mrng));
        let off_axis = horizontal(&mut orng);
        let wind = HandParams { duration: T_W, swing: c.swing, wobble: WOBBLE, swing_dir, wobble_axis };
        let pp = PreReleaseParams {
            table: 10.0,
            pickup: 0.3,
            pickup_rate: 1.5,
            pickup_lift: 3.0,
            hold: c.hold,
            tremor_rate: 0.5,
            tremor_accel: 0.05,
            tremor_hz: 8.0,
            sway: if c.sway { 0.15 } else { 0.0 },
            sway_hz: 1.0,
            pickup_axis,
            tremor_axis,
            tremor_dir,
            sway_dir,
        };
        let path = prerelease_path(&pp, &wind, s0.q, s0.w, s0.v);
        let run = PreReleaseRun {
            residual: if c.spec { Some(bdir * SPEC_RESIDUAL) } else { None },
            late: if let Kind::Late(f) = c.kind { Some(f) } else { None },
            off: if let Kind::Off(e) = c.kind { Some((off_axis, e)) } else { None },
            hold_gyro_only: matches!(c.kind, Kind::GyroOnly),
        };
        let r = prerelease_phase(&path, &imu(bdir * TRUE_BIAS, PRE_ACCEL_SEED), GYRO_NOISE, PRE_GYRO_SEED, g, HeldTrigger::new(pol), run);
        o.tilt.push(r.tilt_err);
        o.hold_admit += r.hold_admit / N as f32;
        let Some(resid) = r.residual else { continue }; // refused: the drone does not arm (a failed throw)
        o.accepted += 1;
        o.entry.push(r.entry_err);
        o.resid.push(resid.norm());
        if matches!(c.kind, Kind::GyroOnly) {
            continue;
        }
        for (i, &d) in DELAYS.iter().enumerate() {
            let att = Attitude::EstimatedFromState { imu: imu(resid, ACCEL_SEED), policy: pol, start: r.est };
            let (good, crashed) = fly(qp, copy(&s0), d, att);
            o.ok[i] += good as usize;
            o.crash[i] += crashed as usize;
        }
    }
    o
}

fn main() {
    let qp = QuadParams::micro45();
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    println!(
        "E9-sim-trigger | domain: release error IMU-model sim, PLACEHOLDER hand model; end to end estimated-attitude, \
         ideal-position sim, PLACEHOLDER hand model | {}",
        provenance::line()
    );
    println!(
        "params: QuadParams::micro45 (PLACEHOLDER) mass {} kg, max motor thrust {:.4} N, motor tau {} s | {g:?} | {pol:?} | {:?}",
        qp.af.mass, qp.geom.max_thrust, qp.motor_tau, murmur_core::gyrocal::CalParams::default()
    );
    println!(
        "IMU (PLACEHOLDER): gyro noise {GYRO_NOISE} rad/s, accel noise {ACCEL_NOISE} m/s^2; flight seeds gyro 11 accel {ACCEL_SEED}; \
         pre-release seeds gyro {PRE_GYRO_SEED} accel {PRE_ACCEL_SEED}; bias dir seed {BIAS_DIR_SEED}; true bias {TRUE_BIAS} rad/s \
         (cal) or residual {SPEC_RESIDUAL} rad/s (spec)"
    );
    println!(
        "pre-release (PLACEHOLDER): table 10 s (calibration = last 1 s), pick-up 0.3 s (1.5 rad/s, 3 m/s^2), hold T_h with \
         tremor 8 Hz 0.5 rad/s 0.05 g [+ sway 1 Hz 0.15 g], wind-up T_w {T_W} s Om {WOBBLE} rad/s; seeds hand dirs \
         {HAND_DIR_SEED}, motion {MOTION_SEED}, off axis {OFF_AXIS_SEED}"
    );
    println!("throws: n={N}, IC seed 42, spin <= 8 rad/s, speed <= 3 m/s, release 2.0 m, setpoint z 1.5 m, 8 s, delays {DELAYS:?} s");

    let mut void = Vec::new();
    let (ok, crash) = control(&qp, &|_, _| Attitude::Truth);
    let (want_ok, want_crash) = refrows::row3(|d| refrows::e9(&qp, d));
    println!("control truth: ok {ok:?} crash {crash:?} (E9-sim {want_ok:?} {want_crash:?})");
    if ok != want_ok || crash != want_crash {
        void.push("truth".to_string());
    }
    for b in [0.0f32, 0.05] {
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
    let (rel, ok, crash) = hand_b_row(&qp);
    let want = refrows::hand(&qp, 0.05, T_W, 0.25, WOBBLE, 1);
    println!("control E9-sim-hand (b) row: release {rel:?} ok {ok:?} crash {crash:?} (session 05 {:?} {:?} {:?})", want.tilt, want.ok, want.crash);
    if rel != want.tilt || ok != want.ok || crash != want.crash {
        void.push("E9-sim-hand (b) row".to_string());
    }
    if !void.is_empty() {
        // Before any trigger row runs: a void run shows no E9-sim-trigger numbers.
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }
    println!("controls: truth = E9-sim, from-state = E9-sim-est2 (b = 0, 0.05), E9-sim-hand (b) row reproduced");

    let mut conds = Vec::new();
    for spec in [false, true] {
        for hold in [0.0f32, 2.0, 10.0, 30.0] {
            for sway in [false, true] {
                for swing in [0.25f32, 1.0] {
                    conds.push(Cond { kind: Kind::Main, spec, hold, sway, swing });
                }
            }
        }
    }
    let n_main = conds.len();
    for f in [0.25f32, 0.5] {
        for swing in [0.25f32, 1.0] {
            conds.push(Cond { kind: Kind::Late(f), spec: false, hold: 2.0, sway: false, swing });
        }
    }
    for e in [0.05f32, 0.10, 0.15, 0.20] {
        for hold in [0.0f32, 10.0] {
            conds.push(Cond { kind: Kind::Off(e), spec: false, hold, sway: false, swing: 0.25 });
        }
    }
    for spec in [false, true] {
        for hold in [2.0f32, 10.0, 30.0] {
            conds.push(Cond { kind: Kind::GyroOnly, spec, hold, sway: false, swing: 0.25 });
        }
    }
    let outs: Vec<Out> = std::thread::scope(|sc| {
        let hs: Vec<_> = conds.iter().map(|c| sc.spawn(|| run_cond(&qp, c))).collect();
        hs.into_iter().map(|h| h.join().unwrap()).collect()
    });

    println!(
        "{:>9} {:>4} {:>4} {:>6} {:>4} | {:>5} {:>5} {:>5} | {:>6} {:>7} {:>5} {:>4} | {:>11} {:>8}",
        "kind", "bias", "T_h", "hold", "A", "p50", "p95", "max", "ent95", "res95", "h_ad", "cal", "ok", "crash"
    );
    let mut pass = true;
    let mut worst = 0.0f32;
    for (i, (c, o)) in conds.iter().zip(&outs).enumerate() {
        let p95 = pct(&o.tilt, 95);
        let e2e = if matches!(c.kind, Kind::GyroOnly) {
            "          -        -".to_string()
        } else {
            format!("{:>3} {:>3} {:>3} {:>2} {:>2} {:>2}", o.ok[0], o.ok[1], o.ok[2], o.crash[0], o.crash[1], o.crash[2])
        };
        if i < n_main {
            worst = worst.max(p95);
            pass &= p95 <= 0.20 && o.ok.iter().all(|&k| (k as f32) >= 0.95 * N as f32);
        }
        let (ent, res) = if o.entry.is_empty() { (f32::NAN, f32::NAN) } else { (pct(&o.entry, 95), pct(&o.resid, 95)) };
        println!(
            "{} | {:>5.3} {:>5.3} {:>5.3} | {:>6.3} {:>7.4} {:>5.2} {:>4} | {e2e}",
            c.label(), pct(&o.tilt, 50), p95, max(&o.tilt), ent, res, o.hold_admit, o.accepted
        );
        if i + 1 == n_main {
            println!("---- stress rows (no pass line) ----");
        }
    }
    println!("columns: p50/p95/max = release tilt error rad; ent95 = p95 tilt error at held entry rad; res95 = p95 |residual gyro");
    println!("         bias| after calibration rad/s; h_ad = mean fraction of hold steps accel used; cal = calibrations accepted");
    println!("         of {N}; ok = throw successes of {N} at 50/100/150 ms, then crashes (gyro-only rows are not flown)");
    println!("worst main-grid release p95: {worst:.3} rad");
    println!(
        "registered pass line (T1, all {n_main} main conditions: release p95 <= 0.20 rad AND >= 95% at 50/100/150 ms): {}",
        if pass { "PASS" } else { "FAIL" }
    );
}
