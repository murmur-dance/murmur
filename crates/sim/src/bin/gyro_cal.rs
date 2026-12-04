//! E9-sim-cal: stationary gyro-bias calibration before pick-up. Registered in docs/EXPERIMENTS.md (commit 3399961)
//! before this binary existed. Parts A and B: IMU-model sim (prescribed motion, no flight). Part C: estimated-attitude,
//! ideal-position sim (E9-sim-est2 protocol). Every IMU, calibration and airframe number is PLACEHOLDER.
//! Part C controls, checked before any calibrated row (mismatch: VOID, exit code 2): truth reproduces E9-sim and the
//! uncalibrated policy at b = 0.05 and 0.2 reproduces E9-sim-est2.
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::gyrocal::{CalOutcome, CalParams};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn target(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.5) }
fn none(_t: f32) -> V3 { V3::ZERO }

const N: usize = 300;
const DELAYS: [f32; 5] = [0.05, 0.10, 0.15, 0.20, 0.30];
const GYRO_NOISE: f32 = 0.05; // rad/s, PLACEHOLDER
const ACCEL_NOISE: f32 = 0.05; // m/s^2, PLACEHOLDER
const ACCEL_SEED: u64 = 13;
const BIAS_DIR_SEED: u64 = 7;
const CAL_GYRO_SEED: u64 = 19;
const CAL_ACCEL_SEED: u64 = 23;
const MOTION_SEED: u64 = 29;
/// E9-sim: successes and crashes out of 300 per delay.
const E9_OK: [usize; 5] = [299, 298, 293, 283, 201];
const E9_CRASH: [usize; 5] = [1, 2, 7, 17, 99];
/// E9-sim-est2 policy rows at b = 0.05 and 0.2, as printed by `bin/throw_est2` at 33bb4b4 (session 02).
const EST2_OK: [[usize; 5]; 2] = [[299, 298, 293, 283, 202], [117, 115, 115, 111, 77]];
const EST2_CRASH: [[usize; 5]; 2] = [[1, 2, 7, 17, 98], [1, 2, 7, 18, 98]];

/// How a condition's bias is drawn from the unit direction `d` (from `Rng(7)`).
#[derive(Clone, Copy)]
enum Bias {
    Random(f32),
    ZOnly(f32),
}
impl Bias {
    fn of(self, d: V3) -> V3 {
        match self {
            Bias::Random(b) => d * b,
            Bias::ZOnly(b) => V3::new(0.0, 0.0, b),
        }
    }
    fn label(self) -> String {
        match self {
            Bias::Random(b) => format!("b={b}"),
            Bias::ZOnly(b) => format!("b={b}z"),
        }
    }
}

fn dir(r: &mut Rng) -> V3 {
    V3::new(r.gauss(), r.gauss(), r.gauss()).normalized()
}
fn pct(v: &mut [f32], p: usize) -> f32 {
    if v.is_empty() {
        return f32::NAN;
    }
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v[(v.len() * p / 100).min(v.len() - 1)]
}

/// Parts A and B: 300 windows; prints a row, returns (accepted, max residual over accepted windows).
fn windows(label: &str, bias: Bias, motion_for: &dyn Fn(&mut Rng) -> CalMotion) -> (usize, f32) {
    let (mut grng, mut arng, mut brng, mut mrng) =
        (Rng::new(CAL_GYRO_SEED), Rng::new(CAL_ACCEL_SEED), Rng::new(BIAS_DIR_SEED), Rng::new(MOTION_SEED));
    let (mut acc, mut gyro_ns, mut turned, mut not1g) = (0usize, 0usize, 0usize, 0usize);
    let mut res = Vec::new();
    for _ in 0..N {
        let b = bias.of(dir(&mut brng));
        let motion = motion_for(&mut mrng);
        match calibrate(CalParams::default(), motion, b, GYRO_NOISE, ACCEL_NOISE, &mut grng, &mut arng) {
            CalOutcome::Bias(bh) => {
                acc += 1;
                res.push((bh - b).norm());
            }
            CalOutcome::GyroNotStill => gyro_ns += 1,
            CalOutcome::AccelTurned => turned += 1,
            CalOutcome::AccelNotOneG => not1g += 1,
            CalOutcome::Incomplete => unreachable!("window always runs to completion"),
        }
    }
    let mut r2 = res.clone();
    let max = res.iter().cloned().fold(f32::NAN, f32::max);
    println!(
        "{label:>22} {:>9} {:>4} {:>8} {:>7} {:>6} {:>7} {:>9.4} {:>9.4} {:>9.4}",
        bias.label(), acc, gyro_ns, turned, not1g, N - acc, pct(&mut res, 50), pct(&mut r2, 95), max
    );
    (acc, max)
}

struct Row { ok: usize, crash: usize }

/// Part C: one E9-sim-est2 condition. `calibrated`: a window (motion `cal_motion`; `Still` in the registered part C)
/// before each throw; flight bias = b - b_hat.
fn throws(qp: &QuadParams, label: &str, delay: f32, bias: Option<Bias>, calibrated: bool, cal_motion: CalMotion) -> Row {
    let (mut rng, mut brng) = (Rng::new(42), Rng::new(BIAS_DIR_SEED));
    let (mut grng, mut arng) = (Rng::new(CAL_GYRO_SEED), Rng::new(CAL_ACCEL_SEED));
    let (mut ok, mut crash, mut unsettled, mut refused) = (0usize, 0usize, 0usize, 0usize);
    let (mut drops, mut resid) = (Vec::new(), Vec::new());
    for _ in 0..N {
        let s0 = throw_state(&mut rng);
        let d = dir(&mut brng);
        let att = match bias {
            None => Attitude::Truth,
            Some(bk) => {
                let b = bk.of(d);
                let flight_bias = if calibrated {
                    let out = calibrate(CalParams::default(), cal_motion, b, GYRO_NOISE, ACCEL_NOISE, &mut grng, &mut arng);
                    match calibrated_bias(b, out) {
                        Some(r) => r,
                        None => {
                            refused += 1;
                            continue;
                        }
                    }
                } else {
                    b
                };
                resid.push(flight_bias.norm());
                Attitude::EstimatedThrowPolicy {
                    imu: ImuParams { gyro_bias: flight_bias, accel_noise: ACCEL_NOISE, accel_seed: ACCEL_SEED },
                    gains: MahonyGains::default(),
                    policy: ThrowAccelPolicy::default(),
                }
            }
        };
        let sc = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: GYRO_NOISE, seed: 11 };
        let (r, _) = simulate(qp, &sc, s0, delay, true, att);
        drops.push(2.0 - r.min_z());
        if r.min_z() < 0.05 {
            crash += 1;
        } else if r.rms(6.0, 8.0) < 0.10 {
            ok += 1;
        } else {
            unsettled += 1;
        }
    }
    println!(
        "{label:>22} {:>5.2}s {:>6.1}% {:>4} {:>6} {:>6} {:>7} {:>6.2} {:>10.4}",
        delay, 100.0 * ok as f32 / N as f32, ok, crash, unsettled, refused, pct(&mut drops, 50), pct(&mut resid, 95)
    );
    Row { ok, crash }
}

/// The E9-sim initial-condition draw, in E9-sim's order (`bin/throw.rs`, copied unchanged from `bin/throw_est`).
fn throw_state(rng: &mut Rng) -> State {
    let (max_spin, max_speed) = (8.0f32, 3.0f32);
    let q = Quat { w: rng.gauss(), x: rng.gauss(), y: rng.gauss(), z: rng.gauss() }.normalized();
    let dir = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let w = dir * (max_spin * (0.5 + 0.5 * (rng.gauss() / 3.0).abs().min(1.0)));
    let vd = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let v = vd * (max_speed * ((rng.gauss() / 3.0).abs().min(1.0)));
    State { p: V3::new(0.0, 0.0, 2.0), v, q, w, thrust: [0.0; 4] }
}

/// `--diag`: NOT registered, attribution only, written after the registered result was recorded (609346e). What does the
/// yaw blind spot cost a throw? Calibrate while the drone turns slowly about vertical, then fly (b = 0.2 random direction).
fn diag(qp: &QuadParams) {
    println!("DIAGNOSTIC (not registered; cost of the yaw blind spot, no pass line). Domain: estimated-attitude, ideal-position sim");
    println!(
        "{:>22} {:>6} {:>7} {:>4} {:>6} {:>6} {:>7} {:>6} {:>10}",
        "diag", "delay", "success", "ok", "crash", "unsetl", "refused", "p50_m", "fbias_p95"
    );
    for w in [0.02f32, 0.05, 0.1] {
        for &d in DELAYS[..3].iter() {
            throws(qp, &format!("cal under yaw {w} rad/s"), d, Some(Bias::Random(0.2)), true, CalMotion::Rotate(V3::new(0.0, 0.0, w)));
        }
    }
}

fn main() {
    let qp = QuadParams::micro45();
    let cp = CalParams::default();
    println!("E9-sim-cal | {}", provenance::line());
    if std::env::args().any(|a| a == "--diag") {
        diag(&qp);
        return;
    }
    println!("calibration (PLACEHOLDER): {cp:?}");
    println!(
        "IMU (PLACEHOLDER): gyro noise {GYRO_NOISE} rad/s, accel noise {ACCEL_NOISE} m/s^2; window seeds gyro {CAL_GYRO_SEED} accel {CAL_ACCEL_SEED}, bias dir {BIAS_DIR_SEED}, motion {MOTION_SEED}"
    );

    println!("PART A (domain: IMU-model sim, prescribed motion, no flight): still windows, n={N}");
    let hdr = |first: &str| {
        println!(
            "{first:>22} {:>9} {:>4} {:>8} {:>7} {:>6} {:>7} {:>9} {:>9} {:>9}",
            "bias", "acc", "gyro_ns", "turned", "not1g", "refused", "res_p50", "res_p95", "res_max"
        )
    };
    hdr("part A");
    let still = |_: &mut Rng| CalMotion::Still;
    let a_conds = [Bias::Random(0.0), Bias::Random(0.05), Bias::Random(0.2), Bias::Random(0.5), Bias::ZOnly(0.2)];
    let mut a_pass = true;
    let mut a_max = Vec::new();
    for bk in a_conds {
        let (acc, worst) = windows("still", bk, &still);
        a_pass &= acc * 100 >= 99 * N && worst <= 0.05;
        a_max.push(worst);
    }

    println!("PART B (domain: IMU-model sim, prescribed motion, no flight): motion during the window, b = 0.2 random dir");
    hdr("part B");
    let b02 = Bias::Random(0.2);
    let tilt = |r: &mut Rng| CalMotion::Rotate(V3::new(r.gauss(), r.gauss(), 0.0).normalized() * 0.1);
    let pick = |r: &mut Rng| CalMotion::PickUp { at: 0.5, dur: 0.3, rate: dir(r) * 1.5, lift: 3.0 };
    let yaw = |_: &mut Rng| CalMotion::Rotate(V3::new(0.0, 0.0, 0.1));
    let (tilt_acc, _) = windows("tilt 0.1 rad/s", b02, &tilt);
    let (pick_acc, _) = windows("pick-up 1.5 rad/s, 3 m/s2", b02, &pick);
    windows("yaw 0.1 rad/s (info)", b02, &yaw);
    let b_pass = (N - tilt_acc) * 100 >= 99 * N && (N - pick_acc) * 100 >= 99 * N;

    println!("PART C (domain: estimated-attitude, ideal-position sim; E9-sim-est2 protocol), n={N} per delay");
    println!(
        "{:>22} {:>6} {:>7} {:>4} {:>6} {:>6} {:>7} {:>6} {:>10}",
        "part C", "delay", "success", "ok", "crash", "unsetl", "refused", "p50_m", "fbias_p95"
    );
    let mut void = Vec::new();
    for (i, &d) in DELAYS.iter().enumerate() {
        let r = throws(&qp, "truth", d, None, false, CalMotion::Still);
        if r.ok != E9_OK[i] || r.crash != E9_CRASH[i] {
            void.push(format!("truth {d}s"));
        }
    }
    for (j, bk) in [Bias::Random(0.05), Bias::Random(0.2)].into_iter().enumerate() {
        for (i, &d) in DELAYS.iter().enumerate() {
            let r = throws(&qp, &format!("uncal {}", bk.label()), d, Some(bk), false, CalMotion::Still);
            if r.ok != EST2_OK[j][i] || r.crash != EST2_CRASH[j][i] {
                void.push(format!("uncal {} {d}s", bk.label()));
            }
        }
    }
    if !void.is_empty() {
        // Before any calibrated row runs: a void run shows no part C result.
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }
    println!("controls: truth = E9-sim; uncalibrated policy at b = 0.05 and 0.2 = E9-sim-est2 (ok and crash, 5 delays)");
    for &d in DELAYS.iter() {
        throws(&qp, "uncal b=0.2z (info)", d, Some(Bias::ZOnly(0.2)), false, CalMotion::Still);
    }
    let mut c_pass = true;
    for bk in [Bias::Random(0.05), Bias::Random(0.2), Bias::ZOnly(0.2)] {
        for &d in DELAYS.iter() {
            let r = throws(&qp, &format!("cal {}", bk.label()), d, Some(bk), true, CalMotion::Still);
            if d <= 0.15 + 1e-6 && r.ok * 100 < 95 * N {
                c_pass = false;
            }
        }
    }
    println!("columns: res = |b_hat - b| rad/s over accepted windows; fbias = |bias the flight sees| rad/s");
    let verdict = |p: bool| if p { "PASS" } else { "FAIL" };
    println!("A max residual by condition (rad/s): {a_max:?}");
    println!("registered pass lines: A (every b: >= 99% accepted, max residual <= 0.05 rad/s): {}", verdict(a_pass));
    println!("                       B (tilt and pick-up >= 99% rejected): {}", verdict(b_pass));
    println!("                       C (calibrated, >= 95% at every delay <= 150 ms, b = 0.05, 0.2, 0.2z): {}", verdict(c_pass));
}
