use murmur_core::math::V3;
use murmur_sim::*;
use std::fs;

fn hover(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.0) }
fn step_x(t: f32) -> V3 { if t < 6.0 { V3::new(0.0, 0.0, 1.0) } else { V3::new(1.0, 0.0, 1.0) } }
fn none(_t: f32) -> V3 { V3::ZERO }
fn gust(t: f32) -> V3 { if (8.0..9.0).contains(&t) { V3::new(0.03, 0.0, 0.0) } else { V3::ZERO } }

fn main() {
    let qp = QuadParams::micro45();
    fs::create_dir_all("out").ok();
    let scenarios: [(&str, Scenario); 3] = [
        ("hover", Scenario { duration: 20.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.0, seed: 1 }),
        ("hover_noisy_gyro", Scenario { duration: 20.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 2 }),
        ("step_and_gust", Scenario { duration: 16.0, setpoint: step_x, yaw: 0.0, disturbance: gust, gyro_noise: 0.02, seed: 3 }),
    ];
    println!("{:<20} {:>12} {:>12} {:>9} {:>7}", "scenario", "rms_last5s_m", "max_err_m", "sat_frac", "killed");
    for (name, sc) in scenarios.iter() {
        let r = run(&qp, sc);
        let end = sc.duration;
        println!("{:<20} {:>12.4} {:>12.4} {:>9.4} {:>7}", name, r.rms(end - 5.0, end), r.max_err(end - 5.0, end), r.sat_fraction(), r.killed);
        fs::write(format!("out/{name}.csv"), r.csv()).ok();
    }
}
