//! E9-sim-heading diagnostic plumbing (session 07, new file, not registered). Sim only: `Attitude::TruthRotated` with no
//! error is `Truth` exactly, and a heading error reaches the flight.
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn hover(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.0) }
fn none(_t: f32) -> V3 { V3::ZERO }
fn tumble() -> State {
    let q = Quat { w: 0.3, x: 0.8, y: -0.4, z: 0.2 }.normalized();
    State { p: V3::new(0.0, 0.0, 2.0), v: V3::new(0.5, 0.0, 0.0), q, w: V3::new(4.0, -3.0, 1.0), thrust: [0.0; 4] }
}
fn trace(att: Attitude) -> Vec<f32> {
    let sc = Scenario { duration: 3.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
    let (r, _) = simulate(&QuadParams::micro45(), &sc, tumble(), 0.1, true, att);
    r.trace.iter().flat_map(|s| [s.p.x, s.p.y, s.p.z]).collect()
}

#[test]
fn truth_rotated_by_nothing_is_truth_and_a_heading_error_reaches_the_flight() {
    assert_eq!(trace(Attitude::TruthRotated { err: Quat::IDENTITY }), trace(Attitude::Truth));
    let e = release_error(V3::new(1.0, 0.0, 0.0), 0.0, 0.5);
    assert_ne!(trace(Attitude::TruthRotated { err: e }), trace(Attitude::Truth));
}
