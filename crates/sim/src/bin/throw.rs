//! E9-sim: hand-throw recovery Monte Carlo. Random orientation, spin and velocity at release;
//! motors start after `arm_delay` (throw detection + spin-up). Ideal state feedback (no estimator).
//! The library compiles this file a second time as `murmur_sim::exp::throw` (session 31, #50): other binaries' controls
//! run its rows, so a change here changes their references too.
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

pub fn target(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.5) }
pub fn none(_t: f32) -> V3 { V3::ZERO }

/// One arm delay's `n` throws: (success, crashes, drops sorted). main's loop body, moved out of `main` unchanged in
/// session 31 (#50) so that `murmur_sim::refrows::e9` runs it.
pub fn condition(qp: &QuadParams, delay: f32, n: usize, max_spin: f32, max_speed: f32) -> (usize, usize, Vec<f32>) {
    let mut rng = Rng::new(42);
    let (mut ok, mut crashes) = (0usize, 0usize);
    let mut drops = Vec::new();
    for _ in 0..n {
        let q = Quat { w: rng.gauss(), x: rng.gauss(), y: rng.gauss(), z: rng.gauss() }.normalized();
        let dir = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
        let w = dir * (max_spin * (0.5 + 0.5 * (rng.gauss() / 3.0).abs().min(1.0)));
        let vd = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
        let v = vd * (max_speed * ((rng.gauss() / 3.0).abs().min(1.0)));
        let s0 = State { p: V3::new(0.0, 0.0, 2.0), v, q, w, thrust: [0.0; 4] };
        let sc = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
        let r = run_from(qp, &sc, s0, delay, true);
        let crashed = r.min_z() < 0.05;
        drops.push(2.0 - r.min_z());
        if crashed { crashes += 1; }
        if !crashed && r.rms(6.0, 8.0) < 0.10 { ok += 1; }
    }
    drops.sort_by(|a, b| a.partial_cmp(b).unwrap());
    (ok, crashes, drops)
}

fn main() {
    let qp = QuadParams::micro45();
    let args: Vec<String> = std::env::args().collect();
    let n: usize = 300;
    let max_spin: f32 = args.get(1).and_then(|a| a.parse().ok()).unwrap_or(8.0);
    let max_speed: f32 = args.get(2).and_then(|a| a.parse().ok()).unwrap_or(3.0);
    println!("max_spin {max_spin} rad/s, max_speed {max_speed} m/s, n={n}, release height 2.0 m, setpoint z=1.5 m");
    println!("{:>10} {:>8} {:>10} {:>10} {:>10}", "arm_delay", "success", "p50_drop_m", "p95_drop_m", "crashes");
    for &delay in &[0.05f32, 0.10, 0.15, 0.20, 0.30] {
        let (ok, crashes, drops) = condition(&qp, delay, n, max_spin, max_speed);
        println!("{:>9.2}s {:>7.1}% {:>10.2} {:>10.2} {:>10}", delay, 100.0 * ok as f32 / n as f32, drops[n / 2], drops[n * 95 / 100], crashes);
    }
}
