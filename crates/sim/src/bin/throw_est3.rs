//! E9-sim-est3: release-estimate tolerance. The E9-sim-est2 Monte Carlo with the attitude estimate started off by a
//! pure tilt error e0 (world frame), for the throw-mode policy and the plain magnitude gate, paired.
//! Registered in docs/EXPERIMENTS.md (commit 8c60476) before this binary existed.
//! Domain: estimated-attitude, ideal-position sim. Every IMU and airframe parameter is PLACEHOLDER.
//! Controls, checked before any e0 > 0 row runs (mismatch: VOID, exit code 2): truth reproduces E9-sim; at e0 = 0,
//! through the new initial-error path, the policy reproduces E9-sim-est2 and the gate reproduces E9-sim-est. Since
//! session 30 (#50) the references are computed at the commit this runs on, by other binaries' loops, not hard-coded:
//! `bin/throw`'s (`murmur_sim::refrows::e9`) and `bin/throw_est2`'s (`refrows::est_gate`, `est2_policy`), never
//! `refrows::est3`, which runs this binary's own loop (a copy of it until session 31). A controller change that moves
//! them does not VOID this run; a harness here that drifts still does.
//! The library compiles this file a second time as `murmur_sim::exp::throw_est3` (session 31, #50): other binaries' controls
//! run its rows, so a change here changes their references too.
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

pub fn target(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.5) }
pub fn none(_t: f32) -> V3 { V3::ZERO }

pub const N: usize = 300;
pub const DELAYS: [f32; 5] = [0.05, 0.10, 0.15, 0.20, 0.30];
pub const BIASES: [f32; 3] = [0.0, 0.01, 0.05];
pub const E0S: [f32; 7] = [0.0, 0.05, 0.10, 0.15, 0.20, 0.30, 0.50];
pub const ACCEL_NOISE: f32 = 0.05; // m/s^2, PLACEHOLDER
pub const ACCEL_SEED: u64 = 13;
pub const BIAS_DIR_SEED: u64 = 7;
pub const AXIS_SEED: u64 = 17;

/// The E9-sim initial-condition draw, in E9-sim's order (`bin/throw.rs`, copied unchanged from `bin/throw_est`).
pub fn throw_state(rng: &mut Rng, max_spin: f32, max_speed: f32) -> State {
    let q = Quat { w: rng.gauss(), x: rng.gauss(), y: rng.gauss(), z: rng.gauss() }.normalized();
    let dir = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let w = dir * (max_spin * (0.5 + 0.5 * (rng.gauss() / 3.0).abs().min(1.0)));
    let vd = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let v = vd * (max_speed * ((rng.gauss() / 3.0).abs().min(1.0)));
    State { p: V3::new(0.0, 0.0, 2.0), v, q, w, thrust: [0.0; 4] }
}

pub fn pct(v: &mut [f32], p: usize) -> f32 {
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v[v.len() * p / 100]
}

pub struct Row { pub ok: usize, pub crash: usize }

/// `attitude_for(bias_dir, error_axis)`.
pub fn condition(qp: &QuadParams, label: &str, delay: f32, attitude_for: &dyn Fn(V3, V3) -> Attitude) -> (Row, String) {
    let (max_spin, max_speed) = (8.0f32, 3.0f32);
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut arng = Rng::new(AXIS_SEED);
    let (mut ok, mut crash, mut unsettled) = (0usize, 0usize, 0usize);
    let (mut drops, mut peak, mut end, mut tilt_end) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let mut bad = 0.0f32;
    for _ in 0..N {
        let s0 = throw_state(&mut rng, max_spin, max_speed);
        let bdir = V3::new(brng.gauss(), brng.gauss(), brng.gauss()).normalized();
        let axis = V3::new(arng.gauss(), arng.gauss(), 0.0);
        let sc = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
        let (r, st) = simulate(qp, &sc, s0, delay, true, attitude_for(bdir, axis));
        let crashed = r.min_z() < 0.05;
        drops.push(2.0 - r.min_z());
        if crashed {
            crash += 1;
        } else if r.rms(6.0, 8.0) < 0.10 {
            ok += 1;
        } else {
            unsettled += 1;
        }
        peak.push(st.peak_err_recovery);
        end.push(st.err_end);
        tilt_end.push(st.tilt_err_end);
        bad += st.bad_admit_frac;
    }
    let line = format!(
        "{:>16} {:>5.2}s {:>6.1}% {:>4} {:>6.2} {:>6.2} {:>6} {:>6} {:>8.3} {:>8.3} {:>8.3} {:>8.3} {:>8.3} {:>7.2}%",
        label, delay, 100.0 * ok as f32 / N as f32, ok, pct(&mut drops, 50), pct(&mut drops, 95), crash, unsettled,
        pct(&mut peak, 50), pct(&mut peak, 95), pct(&mut end, 50), pct(&mut end, 95), pct(&mut tilt_end, 95),
        100.0 * bad / N as f32
    );
    (Row { ok, crash }, line)
}
/// `condition`, printed. Until session 31 (#50) this was one function; the printing was split off, unchanged, so that
/// `murmur_sim::refrows` runs the condition without printing.
pub fn run_condition(qp: &QuadParams, label: &str, delay: f32, attitude_for: &dyn Fn(V3, V3) -> Attitude) -> Row {
    let (row, line) = condition(qp, label, delay, attitude_for);
    println!("{line}");
    row
}

/// `--diag`: NOT registered, attribution only, written after the registered result was recorded (bbf2ad9). Do the
/// throws that are unsettled at 6-8 s settle with more time, or stay stuck at a wrong tilt? Same throws, 20 s runs.
pub fn diag(qp: &QuadParams, g: MahonyGains, pol: ThrowAccelPolicy) {
    println!("DIAGNOSTIC (not registered; attribution of the E9-sim-est3 miss, no pass line): b = 0, delay 0.15 s, 20 s runs");
    println!("{:>16} {:>8} {:>8} {:>6} {:>9} {:>9} {:>9}", "cond", "ok@6-8s", "ok@18-20", "crash", "tlt8_p95", "tlt20_p50", "tlt20_p95");
    for e0 in [0.20f32, 0.30, 0.50] {
        for (name, policy) in [("pol", Some(pol)), ("gate", None)] {
            let mut rng = Rng::new(42);
            let mut brng = Rng::new(BIAS_DIR_SEED);
            let mut arng = Rng::new(AXIS_SEED);
            let (mut ok8, mut ok20, mut crash) = (0usize, 0usize, 0usize);
            let (mut t8, mut t20) = (Vec::new(), Vec::new());
            for _ in 0..N {
                let s0 = throw_state(&mut rng, 8.0, 3.0);
                let _bdir = V3::new(brng.gauss(), brng.gauss(), brng.gauss()).normalized();
                let axis = V3::new(arng.gauss(), arng.gauss(), 0.0);
                let att = Attitude::EstimatedFrom { imu: imu(V3::ZERO), gains: g, policy, init_err: tilt_error(axis, e0) };
                let short = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
                let long = Scenario { duration: 20.0, ..short };
                let s0b = State { p: s0.p, v: s0.v, q: s0.q, w: s0.w, thrust: s0.thrust };
                let (r8, st8) = simulate(qp, &short, s0b, 0.15, true, att);
                let (r20, st20) = simulate(qp, &long, s0, 0.15, true, att);
                let crashed = r20.min_z() < 0.05;
                crash += crashed as usize;
                let crashed8 = r8.min_z() < 0.05;
                ok8 += (!crashed8 && r8.rms(6.0, 8.0) < 0.10) as usize;
                ok20 += (!crashed && r20.rms(18.0, 20.0) < 0.10) as usize;
                t8.push(st8.tilt_err_end);
                t20.push(st20.tilt_err_end);
            }
            println!(
                "{:>16} {:>8} {:>8} {:>6} {:>9.3} {:>9.3} {:>9.3}",
                format!("{name} e0={e0}"), ok8, ok20, crash, pct(&mut t8, 95), pct(&mut t20, 50), pct(&mut t20, 95)
            );
        }
    }
}

pub fn imu(bias: V3) -> ImuParams {
    ImuParams { gyro_bias: bias, accel_noise: ACCEL_NOISE, accel_seed: ACCEL_SEED }
}

/// A row's attitude: gyro bias `b` along the throw's direction, the estimate started off by T(axis, e0); `policy` None is
/// the gate. main's `est` closure, its gains an argument, moved out of `main` in session 31 (#50) so that
/// `murmur_sim::refrows::est3` runs it.
pub fn release_est(g: MahonyGains, b: f32, e0: f32, policy: Option<ThrowAccelPolicy>) -> impl Fn(V3, V3) -> Attitude {
    move |dir: V3, axis: V3| Attitude::EstimatedFrom { imu: imu(dir * b), gains: g, policy, init_err: tilt_error(axis, e0) }
}

fn main() {
    let qp = QuadParams::micro45();
    let g = MahonyGains::default();
    let pol = ThrowAccelPolicy::default();
    println!("E9-sim-est3 | domain: estimated-attitude, ideal-position sim | {}", provenance::line());
    println!(
        "params: QuadParams::micro45 (PLACEHOLDER) mass {} kg, max motor thrust {:.4} N, motor tau {} s | {g:?} | {pol:?}",
        qp.af.mass, qp.geom.max_thrust, qp.motor_tau
    );
    println!(
        "IMU (PLACEHOLDER): gyro noise 0.05 rad/s seed 11, accel noise {ACCEL_NOISE} m/s^2 seed {ACCEL_SEED}, bias dir seed {BIAS_DIR_SEED}, |bias| = b"
    );
    println!("throws: n={N}, IC seed 42, spin <= 8 rad/s, speed <= 3 m/s, release 2.0 m, setpoint z 1.5 m, 8 s");
    println!("release error: pure tilt e0 about a horizontal world axis, axis seed {AXIS_SEED}, e0 = {E0S:?} rad");
    println!(
        "{:>16} {:>6} {:>7} {:>4} {:>6} {:>6} {:>6} {:>6} {:>8} {:>8} {:>8} {:>8} {:>8} {:>8}",
        "cond", "delay", "success", "ok", "p50_m", "p95_m", "crash", "unsetl", "pk_p50", "pk_p95", "end_p50", "end_p95",
        "tlt_p95", "badadm"
    );
    let est = |b: f32, e0: f32, policy: Option<ThrowAccelPolicy>| release_est(g, b, e0, policy);
    if std::env::args().any(|a| a == "--diag") {
        diag(&qp, g, pol);
        return;
    }
    // ok[estimator][e0][b][delay], estimator 0 = policy, 1 = gate.
    let mut ok = [[[[0usize; 5]; 3]; 7]; 2];
    let mut void = Vec::new();
    for &d in DELAYS.iter() {
        let r = run_condition(&qp, "truth", d, &|_, _| Attitude::Truth);
        let want = refrows::e9(&qp, d);
        if r.ok != want.ok || r.crash != want.crash {
            void.push(format!("truth {d}s"));
        }
    }
    for (k, &e0) in E0S.iter().enumerate() {
        for (m, (name, policy)) in [("pol", Some(pol)), ("gate", None)].into_iter().enumerate() {
            for (j, &b) in BIASES.iter().enumerate() {
                for (i, &d) in DELAYS.iter().enumerate() {
                    let r = run_condition(&qp, &format!("{name} e0={e0} b={b}"), d, &est(b, e0, policy));
                    ok[m][k][j][i] = r.ok;
                    if k == 0 {
                        let want = match policy {
                            Some(p) => refrows::est2_policy(&qp, g, p, b, d),
                            None => refrows::est_gate(&qp, g, b, d),
                        };
                        if r.ok != want.ok || r.crash != want.crash {
                            void.push(format!("{name} e0=0 b={b} {d}s"));
                        }
                    }
                }
            }
        }
        if k == 0 {
            if !void.is_empty() {
                // Before any e0 > 0 row runs: a void run shows no E9-sim-est3 numbers.
                println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
                std::process::exit(2);
            }
            println!("controls: truth = E9-sim; at e0 = 0 policy = E9-sim-est2 and gate = E9-sim-est (ok and crash, 3 b x 5 delays)");
        }
    }
    let holds = |m: usize, k: usize| (0..3).all(|j| (0..3).all(|i| ok[m][k][j][i] * 100 >= 95 * N));
    println!("columns: pk = peak attitude-estimate error in [arm, arm+1 s) rad (includes e0); end/tlt = total/tilt error at 8 s;");
    println!("         badadm = mean % of [arm, arm+1 s) steps where accel was used > 0.1 rad from true up");
    println!("line holds (>= 95% at every delay <= 150 ms, every b <= 0.05), by e0 = {E0S:?}:");
    for (m, name) in ["policy", "gate"].iter().enumerate() {
        let row: Vec<&str> = (0..E0S.len()).map(|k| if holds(m, k) { "yes" } else { "no" }).collect();
        let tol = (0..E0S.len()).take_while(|&k| holds(m, k)).last().map(|k| format!("{} rad", E0S[k]));
        println!("  {name:>6}: {} | tolerance: {}", row.join(" "), tol.unwrap_or_else(|| "none".into()));
    }
    let pass = (0..E0S.len()).filter(|&k| E0S[k] <= 0.10 + 1e-6).all(|k| holds(0, k));
    println!(
        "registered pass line (policy holds the E9-sim-est2 line at every e0 <= 0.10 rad): {}",
        if pass { "PASS" } else { "FAIL" }
    );
}
