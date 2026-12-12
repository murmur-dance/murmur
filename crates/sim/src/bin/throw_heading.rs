//! E9-sim-heading: release heading tolerance. The E9-sim-est3 Monte Carlo with the attitude estimate started off by a
//! heading error psi0 about the world vertical (sign per throw), with no tilt error (main grid, policy and gate, paired)
//! and with the E9-sim-est3 tilt error at the 0.20 rad spec edge (combined grid, policy, reported).
//! Registered in docs/EXPERIMENTS.md (commit 3a93cc6) before this binary existed.
//! Domain: estimated-attitude, ideal-position sim. Every IMU and airframe parameter is PLACEHOLDER.
//! Controls, checked before any psi0 > 0 row runs (mismatch: VOID, exit code 2): truth reproduces E9-sim; at psi0 = 0,
//! through the new path, the policy reproduces E9-sim-est2 and the gate E9-sim-est (tilt 0), and the policy reproduces
//! E9-sim-est3's e0 = 0.20 rows (tilt 0.20). Since session 18 (#40) the reference rows are computed at the commit this
//! runs on, by those experiments' own harnesses (`murmur_sim::refrows`), not hard-coded, so a controller change that
//! moves them does not VOID this run; a harness here that drifts from theirs still does.
//! The library compiles this file a second time as `murmur_sim::exp::throw_heading` (session 31, #50): other binaries' controls
//! run its rows, so a change here changes their references too.
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

pub fn target(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.5) }
pub fn none(_t: f32) -> V3 { V3::ZERO }

pub const N: usize = 300;
pub const DELAYS: [f32; 5] = [0.05, 0.10, 0.15, 0.20, 0.30];
pub const BIASES: [f32; 3] = [0.0, 0.01, 0.05];
pub const PSIS: [f32; 9] = [0.0, 0.10, 0.20, 0.30, 0.40, 0.50, 0.75, 1.00, 1.50];
/// Main grid has no tilt error; the combined grid sits at the E9-sim-est3 / #13 spec edge.
pub const TILT_COMBINED: f32 = 0.20;
pub const ACCEL_NOISE: f32 = 0.05; // m/s^2, PLACEHOLDER
pub const ACCEL_SEED: u64 = 13;
pub const BIAS_DIR_SEED: u64 = 7;
pub const AXIS_SEED: u64 = 17;
pub const SIGN_SEED: u64 = 61;

/// The E9-sim initial-condition draw, in E9-sim's order (`bin/throw.rs`, copied unchanged from `bin/throw_est3`).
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

#[derive(Clone, Copy, Default)]
pub struct Row { pub ok: usize, pub crash: usize }

/// `attitude_for(bias_dir, tilt_axis, sign)`.
pub fn condition(qp: &QuadParams, label: &str, delay: f32, attitude_for: &dyn Fn(V3, V3, f32) -> Attitude) -> (Row, String) {
    let (max_spin, max_speed) = (8.0f32, 3.0f32);
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut arng = Rng::new(AXIS_SEED);
    let mut srng = Rng::new(SIGN_SEED);
    let (mut ok, mut crash, mut unsettled) = (0usize, 0usize, 0usize);
    let (mut drops, mut peak, mut end, mut tilt_end) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for _ in 0..N {
        let s0 = throw_state(&mut rng, max_spin, max_speed);
        let bdir = V3::new(brng.gauss(), brng.gauss(), brng.gauss()).normalized();
        let axis = V3::new(arng.gauss(), arng.gauss(), 0.0);
        let sign = if srng.gauss() >= 0.0 { 1.0 } else { -1.0 };
        let sc = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
        let (r, st) = simulate(qp, &sc, s0, delay, true, attitude_for(bdir, axis, sign));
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
    }
    let line = format!(
        "{:>22} {:>5.2}s {:>6.1}% {:>4} {:>6.2} {:>6.2} {:>6} {:>6} {:>8.3} {:>8.3} {:>8.3} {:>8.3} {:>8.3}",
        label, delay, 100.0 * ok as f32 / N as f32, ok, pct(&mut drops, 50), pct(&mut drops, 95), crash, unsettled,
        pct(&mut peak, 50), pct(&mut peak, 95), pct(&mut end, 50), pct(&mut end, 95), pct(&mut tilt_end, 95)
    );
    (Row { ok, crash }, line)
}
/// `condition`, printed. Until session 31 (#50) this was one function; the printing was split off, unchanged, so that
/// `murmur_sim::refrows` runs the condition without printing.
pub fn run_condition(qp: &QuadParams, label: &str, delay: f32, attitude_for: &dyn Fn(V3, V3, f32) -> Attitude) -> Row {
    let (row, line) = condition(qp, label, delay, attitude_for);
    println!("{line}");
    row
}

pub fn imu(bias: V3) -> ImuParams {
    ImuParams { gyro_bias: bias, accel_noise: ACCEL_NOISE, accel_seed: ACCEL_SEED }
}

/// The three grids: 0 = main policy, 1 = main gate (tilt 0), 2 = combined policy (tilt 0.20).
pub const GRIDS: [(&str, bool, f32); 3] = [("pol", true, 0.0), ("gate", false, 0.0), ("pol+tilt", true, TILT_COMBINED)];

/// A row's attitude: gyro bias `b` along the throw's direction, the estimate started off by R_z(s psi) T(axis, e_t);
/// `policy` None is the gate. main's `est` closure, its gains an argument, moved out of `main` in session 31 (#50) so
/// that `murmur_sim::refrows::heading` runs it.
pub fn release_est(g: MahonyGains, b: f32, e_t: f32, psi: f32, policy: Option<ThrowAccelPolicy>) -> impl Fn(V3, V3, f32) -> Attitude {
    move |dir: V3, axis: V3, sign: f32| Attitude::EstimatedFrom {
        imu: imu(dir * b),
        gains: g,
        policy,
        init_err: release_error(axis, e_t, sign * psi),
    }
}

fn main() {
    let qp = QuadParams::micro45();
    let g = MahonyGains::default();
    let pol = ThrowAccelPolicy::default();
    println!("E9-sim-heading | domain: estimated-attitude, ideal-position sim | {}", provenance::line());
    println!(
        "params: QuadParams::micro45 (PLACEHOLDER) mass {} kg, max motor thrust {:.4} N, motor tau {} s | {g:?} | {pol:?}",
        qp.af.mass, qp.geom.max_thrust, qp.motor_tau
    );
    println!(
        "IMU (PLACEHOLDER): gyro noise 0.05 rad/s seed 11, accel noise {ACCEL_NOISE} m/s^2 seed {ACCEL_SEED}, bias dir seed {BIAS_DIR_SEED}, |bias| = b"
    );
    println!("throws: n={N}, IC seed 42, spin <= 8 rad/s, speed <= 3 m/s, release 2.0 m, setpoint z 1.5 m, 8 s");
    println!(
        "release error: R_z(s psi0) * T(axis, e_t), sign seed {SIGN_SEED}, tilt axis seed {AXIS_SEED}; psi0 = {PSIS:?} rad; e_t = 0 (pol, gate) and {TILT_COMBINED} (pol+tilt)"
    );
    println!(
        "{:>22} {:>6} {:>7} {:>4} {:>6} {:>6} {:>6} {:>6} {:>8} {:>8} {:>8} {:>8} {:>8}",
        "cond", "delay", "success", "ok", "p50_m", "p95_m", "crash", "unsetl", "pk_p50", "pk_p95", "end_p50", "end_p95",
        "tlt_p95"
    );
    let est = |b: f32, e_t: f32, psi: f32, policy: Option<ThrowAccelPolicy>| release_est(g, b, e_t, psi, policy);
    // rows[grid][psi][b][delay]
    let mut rows = [[[[Row::default(); 5]; 3]; PSIS.len()]; 3];
    let mut void = Vec::new();
    let differs = |r: Row, want: refrows::Counts| r.ok != want.ok || r.crash != want.crash;
    for &d in DELAYS.iter() {
        let r = run_condition(&qp, "truth", d, &|_, _, _| Attitude::Truth);
        if differs(r, refrows::e9(&qp, d)) {
            void.push(format!("truth {d}s"));
        }
    }
    for (k, &psi) in PSIS.iter().enumerate() {
        for (m, &(name, use_pol, e_t)) in GRIDS.iter().enumerate() {
            let policy = if use_pol { Some(pol) } else { None };
            for (j, &b) in BIASES.iter().enumerate() {
                for (i, &d) in DELAYS.iter().enumerate() {
                    let r = run_condition(&qp, &format!("{name} psi={psi} b={b}"), d, &est(b, e_t, psi, policy));
                    rows[m][k][j][i] = r;
                    if k == 0 {
                        let want = match m {
                            0 => refrows::est2_policy(&qp, g, pol, b, d),
                            1 => refrows::est_gate(&qp, g, b, d),
                            _ => refrows::est3(&qp, g, Some(pol), b, e_t, d),
                        };
                        if differs(r, want) {
                            void.push(format!("{name} psi=0 b={b} {d}s"));
                        }
                    }
                }
            }
        }
        if k == 0 {
            if !void.is_empty() {
                // Before any psi0 > 0 row runs: a void run shows no E9-sim-heading numbers.
                println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
                std::process::exit(2);
            }
            println!(
                "controls: truth = E9-sim; at psi0 = 0 pol = E9-sim-est2, gate = E9-sim-est, pol+tilt = E9-sim-est3 e0 = 0.20 (ok and crash, 3 b x 5 delays)"
            );
        }
    }
    println!("columns: pk = peak attitude-estimate error in [arm, arm+1 s) rad (includes psi0 and e_t); end/tlt = total/tilt error at 8 s");
    let holds = |m: usize, k: usize| (0..3).all(|j| (0..3).all(|i| rows[m][k][j][i].ok * 100 >= 95 * N));
    // The lowest line cell (b <= 0.05, delay <= 150 ms) per psi0, and the crash change at <= 150 ms against psi0 = 0.
    let lowest = |m: usize, k: usize| (0..3).flat_map(|j| (0..3).map(move |i| (j, i))).map(|(j, i)| rows[m][k][j][i].ok).min().unwrap();
    let dcrash = |m: usize, k: usize| {
        (0..3).flat_map(|j| (0..3).map(move |i| (j, i)))
            .map(|(j, i)| rows[m][k][j][i].crash as i64 - rows[m][0][j][i].crash as i64)
            .fold((i64::MAX, i64::MIN), |(lo, hi), x| (lo.min(x), hi.max(x)))
    };
    println!("line holds (>= 95% at every delay <= 150 ms, every b <= 0.05), by psi0 = {PSIS:?}:");
    for (m, &(name, _, e_t)) in GRIDS.iter().enumerate() {
        let row: Vec<&str> = (0..PSIS.len()).map(|k| if holds(m, k) { "yes" } else { "no" }).collect();
        let tol = (0..PSIS.len()).take_while(|&k| holds(m, k)).last();
        let either_side = match tol {
            Some(k) if k + 1 < PSIS.len() => format!(
                "lowest line cell {} at {} rad, {} at {} rad",
                lowest(m, k), PSIS[k], lowest(m, k + 1), PSIS[k + 1]
            ),
            Some(k) => format!("lowest line cell {} at {} rad (end of grid)", lowest(m, k), PSIS[k]),
            None => format!("lowest line cell {} at 0 rad", lowest(m, 0)),
        };
        println!(
            "  {name:>8} (e_t {e_t}): {} | tolerance: {} | {either_side}",
            row.join(" "),
            tol.map(|k| format!("{} rad", PSIS[k])).unwrap_or_else(|| "none".into())
        );
        let lows: Vec<String> = (0..PSIS.len()).map(|k| lowest(m, k).to_string()).collect();
        let dc: Vec<String> = (0..PSIS.len()).map(|k| { let (lo, hi) = dcrash(m, k); format!("{lo:+}..{hi:+}") }).collect();
        println!("  {name:>8} lowest line cell (ok of {N}) by psi0: {}", lows.join(" "));
        println!("  {name:>8} crash change vs psi0 = 0, delays <= 150 ms, by psi0: {}", dc.join(" "));
    }
    let pass = (0..PSIS.len()).filter(|&k| PSIS[k] <= 0.20 + 1e-6).all(|k| holds(0, k));
    println!(
        "registered pass line (policy, tilt 0, holds the E9-sim-est2 line at every psi0 <= 0.20 rad): {}",
        if pass { "PASS" } else { "FAIL" }
    );
}
