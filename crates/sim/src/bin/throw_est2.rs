//! E9-sim-est2: the E9-sim-est Monte Carlo with the throw-mode accelerometer policy (`ThrowAccelPolicy`).
//! Registered in docs/EXPERIMENTS.md (commit e75d117) before this binary existed.
//! Domain: estimated-attitude, ideal-position sim. Every IMU and airframe parameter is PLACEHOLDER.
//! Two controls in the same binary, either mismatch voids the run (exit code 2): the truth column must
//! reproduce E9-sim and the magnitude-gate column must reproduce E9-sim-est, ok and crash counts per cell. Since session
//! 30 (#50) both references are computed at the commit this runs on, by other binaries' loops, not hard-coded: E9-sim by
//! `bin/throw`'s (`murmur_sim::refrows::e9`) and E9-sim-est by `bin/throw_est`'s (`refrows::est`), never by
//! `refrows::est_gate` or `est2_policy`, which run this binary's own loop (copies of it until session 31). A controller
//! change that moves them does not VOID this run; a harness here that drifts still does.
//! The library compiles this file a second time as `murmur_sim::exp::throw_est2` (session 31, #50): other binaries' controls
//! run its rows, so a change here changes their references too.
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

pub fn target(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.5) }
pub fn none(_t: f32) -> V3 { V3::ZERO }

pub const N: usize = 300;
pub const DELAYS: [f32; 5] = [0.05, 0.10, 0.15, 0.20, 0.30];
pub const BIASES: [f32; 4] = [0.0, 0.01, 0.05, 0.2];
pub const ACCEL_NOISE: f32 = 0.05; // m/s^2, PLACEHOLDER
pub const ACCEL_SEED: u64 = 13;
pub const BIAS_DIR_SEED: u64 = 7;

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

pub struct Row {
    pub ok: usize,
    pub crash: usize,
    /// Per-throw success, in draw order (conditions are paired).
    pub each: Vec<bool>,
}

pub fn run_condition(qp: &QuadParams, label: &str, delay: f32, attitude_for: &dyn Fn(V3) -> Attitude) -> (Row, String) {
    let (max_spin, max_speed) = (8.0f32, 3.0f32);
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let (mut ok, mut crash, mut unsettled) = (0usize, 0usize, 0usize);
    let (mut drops, mut peak, mut end, mut tilt_end) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let mut each = Vec::with_capacity(N);
    let mut bad = 0.0f32;
    for _ in 0..N {
        let s0 = throw_state(&mut rng, max_spin, max_speed);
        let bdir = V3::new(brng.gauss(), brng.gauss(), brng.gauss()).normalized();
        let sc = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
        let (r, st) = simulate(qp, &sc, s0, delay, true, attitude_for(bdir));
        let crashed = r.min_z() < 0.05;
        drops.push(2.0 - r.min_z());
        let success = !crashed && r.rms(6.0, 8.0) < 0.10;
        if crashed {
            crash += 1;
        } else if success {
            ok += 1;
        } else {
            unsettled += 1;
        }
        each.push(success);
        peak.push(st.peak_err_recovery);
        end.push(st.err_end);
        tilt_end.push(st.tilt_err_end);
        bad += st.bad_admit_frac;
    }
    let line = format!(
        "{:>10} {:>5.2}s {:>6.1}% {:>4} {:>6.2} {:>6.2} {:>6} {:>6} {:>8.3} {:>8.3} {:>8.3} {:>8.3} {:>8.3} {:>7.2}%",
        label, delay, 100.0 * ok as f32 / N as f32, ok, pct(&mut drops, 50), pct(&mut drops, 95), crash, unsettled,
        pct(&mut peak, 50), pct(&mut peak, 95), pct(&mut end, 50), pct(&mut end, 95), pct(&mut tilt_end, 95),
        100.0 * bad / N as f32
    );
    (Row { ok, crash, each }, line)
}

pub fn imu(bias: V3) -> ImuParams {
    ImuParams { gyro_bias: bias, accel_noise: ACCEL_NOISE, accel_seed: ACCEL_SEED }
}

fn main() {
    let qp = QuadParams::micro45();
    let g = MahonyGains::default();
    let pol = ThrowAccelPolicy::default();
    println!("E9-sim-est2 | domain: estimated-attitude, ideal-position sim | {}", provenance::line());
    println!(
        "params: QuadParams::micro45 (PLACEHOLDER) mass {} kg, max motor thrust {:.4} N, motor tau {} s | {g:?} | {pol:?}",
        qp.af.mass, qp.geom.max_thrust, qp.motor_tau
    );
    println!(
        "IMU (PLACEHOLDER): gyro noise 0.05 rad/s seed 11, accel noise {ACCEL_NOISE} m/s^2 seed {ACCEL_SEED}, bias dir seed {BIAS_DIR_SEED}, |bias| = b"
    );
    println!("throws: n={N}, IC seed 42, spin <= 8 rad/s, speed <= 3 m/s, release 2.0 m, setpoint z 1.5 m, 8 s");
    println!(
        "{:>10} {:>6} {:>7} {:>4} {:>6} {:>6} {:>6} {:>6} {:>8} {:>8} {:>8} {:>8} {:>8} {:>8} {:>9}",
        "cond", "delay", "success", "ok", "p50_m", "p95_m", "crash", "unsetl", "pk_p50", "pk_p95", "end_p50", "end_p95",
        "tlt_p95", "badadm", "vs gate"
    );
    let mut void = Vec::new();
    for &d in DELAYS.iter() {
        let (r, line) = run_condition(&qp, "truth", d, &|_| Attitude::Truth);
        println!("{line}");
        let want = refrows::e9(&qp, d);
        if r.ok != want.ok || r.crash != want.crash {
            void.push(format!("truth {d}s"));
        }
    }
    let mut gate_rows = Vec::new();
    for &b in BIASES.iter() {
        for &d in DELAYS.iter() {
            let (r, line) = run_condition(&qp, &format!("gate b={b}"), d, &|dir| Attitude::Estimated {
                imu: imu(dir * b),
                gains: g,
            });
            println!("{line}");
            let want = refrows::est(&qp, g, b, d);
            if r.ok != want.ok || r.crash != want.crash {
                void.push(format!("gate b={b} {d}s"));
            }
            gate_rows.push(r);
        }
    }
    if !void.is_empty() {
        // Before any policy row runs: a void run shows no E9-sim-est2 numbers.
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }
    println!("controls: truth reproduces E9-sim (5 delays); gate reproduces E9-sim-est (4 b x 5 delays), ok and crash");
    let mut pass = true;
    for (j, &b) in BIASES.iter().enumerate() {
        for (i, &d) in DELAYS.iter().enumerate() {
            let (r, line) = run_condition(&qp, &format!("pol b={b}"), d, &|dir| Attitude::EstimatedThrowPolicy {
                imu: imu(dir * b),
                gains: g,
                policy: pol,
            });
            let base = &gate_rows[j * DELAYS.len() + i];
            let fixed = r.each.iter().zip(&base.each).filter(|(p, g)| **p && !**g).count();
            let broke = r.each.iter().zip(&base.each).filter(|(p, g)| !**p && **g).count();
            println!("{line} {:>+4} {:>4}", fixed as i64, -(broke as i64));
            if b <= 0.05 && d <= 0.15 + 1e-6 && (r.ok as f32) < 0.95 * N as f32 {
                pass = false;
            }
        }
    }
    println!("columns: pk = peak attitude-estimate error in [arm, arm+1 s) rad; end/tlt = total/tilt error at 8 s rad;");
    println!("         badadm = mean % of [arm, arm+1 s) steps where accel was used > 0.1 rad from true up;");
    println!("         vs gate = throws the policy turns from fail to success / success to fail vs the gate row");
    println!(
        "registered pass line (>= 95% at every delay <= 150 ms, every b <= 0.05): {}",
        if pass { "PASS" } else { "FAIL" }
    );
}
