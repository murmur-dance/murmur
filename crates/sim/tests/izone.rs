//! E9-sim-izone L4 (session 15, new file; pass lines from docs/EXPERIMENTS.md, 'E9-sim-izone registration'). E1-sim's
//! hover and the takeoff line, applied to a plant 1.3x heavier than the firmware's mass. Ideal-state sim, every
//! parameter PLACEHOLDER. With the old rule the drone settles 0.37 m short and fails E1's line; with the stillness
//! rule the integrator closes the gap.
use murmur_core::control::PositionGains;
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn hover(_t: f32) -> V3 {
    V3::new(0.0, 0.0, 1.0)
}
fn none(_t: f32) -> V3 {
    V3::ZERO
}
fn ground() -> State {
    State { p: V3::ZERO, v: V3::ZERO, q: Quat::IDENTITY, w: V3::ZERO, thrust: [0.0; 4] }
}
fn e1() -> Scenario {
    Scenario { duration: 20.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 7 }
}
fn old() -> PositionGains {
    PositionGains { i_still_time: f32::INFINITY, ..PositionGains::default() }
}
fn heavy() -> QuadParams {
    let mut q = QuadParams::micro45();
    q.af.mass *= 1.3;
    q
}
fn fly(plant: &QuadParams, sc: &Scenario, g: PositionGains) -> Report {
    simulate_split(plant, &QuadParams::micro45(), V3::ZERO, sc, ground(), 0.0, false, Attitude::Truth, g).0
}
fn zmax(r: &Report) -> f32 {
    r.trace.iter().map(|s| s.p.z).fold(0.0, f32::max)
}

#[test]
fn l4_a_heavy_plant_hovers_inside_e1_line_with_the_fix() {
    let r = fly(&heavy(), &e1(), PositionGains::still_rule());
    assert!(!r.killed);
    let (rms, zm) = (r.rms(10.0, 20.0), zmax(&r));
    println!("izone L4 fix: rms 10-20 s {rms:.4} m, peak z {zm:.4} m (ideal-state sim, plant mass x 1.3, PLACEHOLDER)");
    assert!(rms < 0.10, "rms {rms}");
    assert!(zm < 1.10, "peak z {zm}");
}

#[test]
fn l4_control_the_old_rule_fails_e1_line_with_the_same_plant() {
    let r = fly(&heavy(), &e1(), old());
    let rms = r.rms(10.0, 20.0);
    println!("izone L4 old rule: rms 10-20 s {rms:.4} m (ideal-state sim, plant mass x 1.3, PLACEHOLDER)");
    assert!(!r.killed && rms >= 0.10, "rms {rms}: the test cannot tell the fix from no change");
}

#[test]
fn with_the_nominal_plant_the_fix_flies_exactly_the_old_rule() {
    // E1-sim's hover and the takeoff-overshoot scenario: nothing is still outside the zone, so the trace is bit-equal.
    let takeoff = Scenario { duration: 10.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.0, seed: 1 };
    for sc in [e1(), takeoff] {
        let n = QuadParams::micro45();
        let (a, b) = (fly(&n, &sc, PositionGains::still_rule()), fly(&n, &sc, old()));
        assert_eq!(a.trace.len(), b.trace.len());
        assert!(a.trace.iter().zip(&b.trace).all(|(x, y)| x.p.x == y.p.x && x.p.y == y.p.y && x.p.z == y.p.z && x.tilt == y.tilt));
    }
}
