//! Acceptance tests mirroring docs/EXPERIMENTS.md. Pass lines are the initial ones from the
//! architecture doc; they are ideal-state sim results, not flight results.
use murmur_core::math::V3;
use murmur_sim::*;

fn hover(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.0) }
fn none(_t: f32) -> V3 { V3::ZERO }

#[test]
fn e1_sim_hover_rms_under_10cm_with_gyro_noise() {
    let r = run(&QuadParams::micro45(), &Scenario { duration: 20.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 7 });
    assert!(!r.killed);
    assert!(r.rms(10.0, 20.0) < 0.10, "rms {}", r.rms(10.0, 20.0));
}

#[test]
fn takeoff_overshoot_under_10_percent() {
    let r = run(&QuadParams::micro45(), &Scenario { duration: 10.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.0, seed: 1 });
    let zmax = r.trace.iter().map(|s| s.p.z).fold(0.0, f32::max);
    assert!(zmax < 1.10, "zmax {zmax}");
}

#[test]
fn motors_do_not_saturate_in_hover() {
    let r = run(&QuadParams::micro45(), &Scenario { duration: 10.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 3 });
    assert!(r.sat_fraction() < 0.05);
}
