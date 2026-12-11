//! DIAGNOSTIC for E9-sim-heading (session 07). NOT registered, no pass line, written after the registered result was
//! recorded (934d144). Question: is the E9-sim-heading cliff (0.4-0.5 rad, against about 0.9 from the linear analysis)
//! in the controller's rotated position loop, or in the estimator, whose tilt estimate the heading error corrupts?
//! Here the controller sees the true attitude through a fixed heading error, R_z(s psi0) * q_true: exact tilt, a heading
//! error that neither grows nor drifts, no estimator. Same throws and signs as `bin/throw_heading`.
//! Domain: ideal-state sim with a fixed heading error. Control (VOID, exit 2, before any psi0 > 0 row): psi0 = 0
//! reproduces E9-sim. Since session 30 (#50) the E9-sim row is computed at the commit this runs on, by E9-sim's own loop
//! (`murmur_sim::refrows::e9`), not hard-coded, so a controller change that moves it does not VOID this run.
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn target(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.5) }
fn none(_t: f32) -> V3 { V3::ZERO }

const N: usize = 300;
const DELAYS: [f32; 5] = [0.05, 0.10, 0.15, 0.20, 0.30];
const PSIS: [f32; 9] = [0.0, 0.10, 0.20, 0.30, 0.40, 0.50, 0.75, 1.00, 1.50];
const SIGN_SEED: u64 = 61;

/// The E9-sim initial-condition draw, in E9-sim's order (copied unchanged from `bin/throw_heading`).
fn throw_state(rng: &mut Rng, max_spin: f32, max_speed: f32) -> State {
    let q = Quat { w: rng.gauss(), x: rng.gauss(), y: rng.gauss(), z: rng.gauss() }.normalized();
    let dir = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let w = dir * (max_spin * (0.5 + 0.5 * (rng.gauss() / 3.0).abs().min(1.0)));
    let vd = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let v = vd * (max_speed * ((rng.gauss() / 3.0).abs().min(1.0)));
    State { p: V3::new(0.0, 0.0, 2.0), v, q, w, thrust: [0.0; 4] }
}

fn main() {
    let qp = QuadParams::micro45();
    println!("E9-sim-heading DIAGNOSTIC (not registered) | domain: ideal-state sim, fixed heading error | {}", provenance::line());
    println!("throws: n={N}, IC seed 42, spin <= 8 rad/s, speed <= 3 m/s, release 2.0 m, 8 s; sign seed {SIGN_SEED}; psi0 = {PSIS:?}");
    println!("{:>12} {:>6} {:>4} {:>6} {:>6} {:>8}", "psi0", "delay", "ok", "crash", "unsetl", "rms_p50");
    for (k, &psi) in PSIS.iter().enumerate() {
        for &d in DELAYS.iter() {
            let mut rng = Rng::new(42);
            let mut srng = Rng::new(SIGN_SEED);
            let (mut ok, mut crash, mut unsettled, mut rms) = (0usize, 0usize, 0usize, Vec::new());
            for _ in 0..N {
                let s0 = throw_state(&mut rng, 8.0, 3.0);
                let sign = if srng.gauss() >= 0.0 { 1.0 } else { -1.0 };
                let err = release_error(V3::new(1.0, 0.0, 0.0), 0.0, sign * psi);
                let sc = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
                let (r, _) = simulate(&qp, &sc, s0, d, true, Attitude::TruthRotated { err });
                if r.min_z() < 0.05 {
                    crash += 1;
                } else if r.rms(6.0, 8.0) < 0.10 {
                    ok += 1;
                } else {
                    unsettled += 1;
                }
                rms.push(r.rms(6.0, 8.0));
            }
            if k == 0 && refrows::e9(&qp, d) != (refrows::Counts { ok, crash }) {
                println!("CONTROL MISMATCH (psi0 = 0, {d}s: ok {ok} crash {crash}): this run is VOID");
                std::process::exit(2);
            }
            rms.sort_by(|a, b| a.partial_cmp(b).unwrap());
            println!("{:>12} {:>5.2}s {:>4} {:>6} {:>6} {:>8.3}", format!("psi={psi}"), d, ok, crash, unsettled, rms[N / 2]);
        }
        if k == 0 {
            println!("control: psi0 = 0 reproduces E9-sim (ok and crash, 5 delays)");
        }
    }
}
