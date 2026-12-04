//! DIAGNOSTIC, NOT REGISTERED (session 06, written after the registered E9-sim-trigger run at be0e22a FAILED end to end
//! with release tilt inside the spec). Question: is the failure the heading (yaw) estimate? Same draws and code path as
//! `bin/held_trigger` for six main-grid conditions. Per condition it re-prints the registered end-to-end counts (must
//! equal the registered rows), the heading error at release, and the counts when the release truth is turned about
//! vertical to the estimate's heading (`heading_aligned`; estimator untouched, remaining error pure tilt).
//! Domain: estimated-attitude, ideal-position sim, PLACEHOLDER hand model.
use murmur_core::estimator::{HeldTrigger, MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn target(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.5) }
fn none(_t: f32) -> V3 { V3::ZERO }

const N: usize = 300;
const DELAYS: [f32; 3] = [0.05, 0.10, 0.15];
const GYRO_NOISE: f32 = 0.05; // rad/s, PLACEHOLDER
const ACCEL_NOISE: f32 = 0.05; // m/s^2, PLACEHOLDER
const ACCEL_SEED: u64 = 13; // flight
const BIAS_DIR_SEED: u64 = 7;
const HAND_DIR_SEED: u64 = 43;
const PRE_GYRO_SEED: u64 = 31;
const PRE_ACCEL_SEED: u64 = 37;
const MOTION_SEED: u64 = 53;
const OFF_AXIS_SEED: u64 = 59;
const TRUE_BIAS: f32 = 0.2; // rad/s, calibrated away ("cal")
const SPEC_RESIDUAL: f32 = 0.05; // rad/s ("spec")
const T_W: f32 = 0.5;
const WOBBLE: f32 = 4.0;

/// The E9-sim initial-condition draw, in E9-sim's order (copied unchanged from `bin/hand_throw`).
fn throw_state(rng: &mut Rng, max_spin: f32, max_speed: f32) -> State {
    let q = Quat { w: rng.gauss(), x: rng.gauss(), y: rng.gauss(), z: rng.gauss() }.normalized();
    let dir = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let w = dir * (max_spin * (0.5 + 0.5 * (rng.gauss() / 3.0).abs().min(1.0)));
    let vd = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let v = vd * (max_speed * ((rng.gauss() / 3.0).abs().min(1.0)));
    State { p: V3::new(0.0, 0.0, 2.0), v, q, w, thrust: [0.0; 4] }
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
fn fly(qp: &QuadParams, s0: State, delay: f32, att: Attitude) -> (bool, bool) {
    let sc = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: GYRO_NOISE, seed: 11 };
    let (r, _) = simulate(qp, &sc, s0, delay, true, att);
    let crashed = r.min_z() < 0.05;
    (!crashed && r.rms(6.0, 8.0) < 0.10, crashed)
}
fn imu(bias: V3, seed: u64) -> ImuParams {
    ImuParams { gyro_bias: bias, accel_noise: ACCEL_NOISE, accel_seed: seed }
}

struct Cond {
    spec: bool,
    hold: f32,
    sway: bool,
}

fn run_cond(qp: &QuadParams, c: &Cond) -> (Vec<f32>, [[usize; 3]; 2]) {
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut hrng = Rng::new(HAND_DIR_SEED);
    let mut mrng = Rng::new(MOTION_SEED);
    let mut orng = Rng::new(OFF_AXIS_SEED);
    let (mut head_err, mut ok) = (Vec::new(), [[0usize; 3]; 2]);
    for _ in 0..N {
        let s0 = throw_state(&mut rng, 8.0, 3.0);
        let bdir = unit(&mut brng);
        let (swing_dir, wobble_axis) = (unit(&mut hrng), unit(&mut hrng));
        let (pickup_axis, tremor_axis, tremor_dir, sway_dir) = (unit(&mut mrng), unit(&mut mrng), unit(&mut mrng), horizontal(&mut mrng));
        let _off_axis = horizontal(&mut orng);
        let wind = HandParams { duration: T_W, swing: 0.25, wobble: WOBBLE, swing_dir, wobble_axis };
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
        let run = PreReleaseRun { residual: if c.spec { Some(bdir * SPEC_RESIDUAL) } else { None }, ..Default::default() };
        let r = prerelease_phase(&path, &imu(bdir * TRUE_BIAS, PRE_ACCEL_SEED), GYRO_NOISE, PRE_GYRO_SEED, g, HeldTrigger::new(pol), run);
        let Some(resid) = r.residual else { continue };
        let (aligned, ang) = heading_aligned(&s0, r.est.q());
        head_err.push(ang);
        for (i, &d) in DELAYS.iter().enumerate() {
            let att = Attitude::EstimatedFromState { imu: imu(resid, ACCEL_SEED), policy: pol, start: r.est };
            ok[0][i] += fly(qp, copy(&s0), d, att).0 as usize;
            ok[1][i] += fly(qp, copy(&aligned), d, att).0 as usize;
        }
    }
    (head_err, ok)
}

fn main() {
    let qp = QuadParams::micro45();
    println!("E9-sim-trigger heading DIAGNOSTIC (not registered) | domain: estimated-attitude, ideal-position sim, PLACEHOLDER hand model | {}", provenance::line());
    println!("same draws as bin/held_trigger; T1 entry; A {}; T_w {T_W} s; n={N}", 0.25);
    let conds = [
        Cond { spec: false, hold: 0.0, sway: false },
        Cond { spec: false, hold: 10.0, sway: false },
        Cond { spec: true, hold: 10.0, sway: false },
        Cond { spec: true, hold: 30.0, sway: false },
        Cond { spec: false, hold: 10.0, sway: true },
        Cond { spec: true, hold: 2.0, sway: true },
    ];
    let outs: Vec<_> = std::thread::scope(|sc| {
        let hs: Vec<_> = conds.iter().map(|c| sc.spawn(|| run_cond(&qp, c))).collect();
        hs.into_iter().map(|h| h.join().unwrap()).collect()
    });
    println!("{:>4} {:>4} {:>6} | {:>6} {:>6} {:>6} | {:>11} | {:>11}", "bias", "T_h", "hold", "hd_p50", "hd_p95", "hd_max", "as run ok", "aligned ok");
    for (c, (h, ok)) in conds.iter().zip(&outs) {
        println!(
            "{:>4} {:>4} {:>6} | {:>6.3} {:>6.3} {:>6.3} | {:>3} {:>3} {:>3} | {:>3} {:>3} {:>3}",
            if c.spec { "spec" } else { "cal" }, c.hold, if c.sway { "sway" } else { "tremor" },
            pct(h, 50), pct(h, 95), max(h), ok[0][0], ok[0][1], ok[0][2], ok[1][0], ok[1][1], ok[1][2]
        );
    }
    println!("columns: hd = heading (yaw) error of the estimate at release, rad; as run = the registered flight (must equal the");
    println!("         registered row); aligned = release truth turned about vertical to the estimate's heading, estimator untouched");
}
