//! E9-sim-izone2 (#37; new file, session 32): L4, a heavy plant on E1-sim's hover under the z rule, with the zone-only rule
//! as the control (ideal-state sim); and the plant/model split of `simulate_out_split` (estimated-state sim, closed
//! loop). Registered in docs/EXPERIMENTS.md ("E9-sim-izone2 registration" and its change to the split test). Every
//! parameter PLACEHOLDER.
use murmur_core::control::PositionGains;
use murmur_core::estimator::ThrowAccelPolicy;
use murmur_core::math::{Quat, V3};
use murmur_core::tiltpos::TiltPosParams;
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
fn zone() -> PositionGains {
    PositionGains { i_still_time: f32::INFINITY, i_still_z: false, ..PositionGains::default() }
}
fn plant(x: f32) -> QuadParams {
    let mut q = QuadParams::micro45();
    q.af.mass *= x;
    q
}
fn fly(x: f32, g: PositionGains) -> Report {
    simulate_split(&plant(x), &QuadParams::micro45(), V3::ZERO, &e1(), ground(), 0.0, false, Attitude::Truth, g).0
}
fn zmax(r: &Report) -> f32 {
    r.trace.iter().map(|s| s.p.z).fold(0.0, f32::max)
}

#[test]
fn l4_a_heavy_plant_hovers_inside_e1_line_with_the_z_rule() {
    let r = fly(1.3, PositionGains::z_rule());
    let (rms, zm) = (r.rms(10.0, 20.0), zmax(&r));
    println!("izone2 L4 z rule: rms 10-20 s {rms:.4} m, peak z {zm:.4} m (ideal-state sim, plant mass x 1.3, PLACEHOLDER)");
    assert!(!r.killed);
    assert!(rms < 0.10, "rms {rms}");
    assert!(zm < 1.10, "peak z {zm}");
}

#[test]
fn l4_control_the_zone_only_rule_fails_e1_line_with_the_same_plant() {
    let r = fly(1.3, zone());
    let rms = r.rms(10.0, 20.0);
    println!("izone2 L4 zone-only: rms 10-20 s {rms:.4} m (ideal-state sim, plant mass x 1.3, PLACEHOLDER)");
    assert!(!r.killed && rms >= 0.10, "rms {rms}: the test cannot tell the z rule from no change");
}

/// The closed loop of the Land rows' L3 (E1-sim-land2's), 12 s of hover: the mean true height error and the mean
/// estimate-minus-truth height over the last 2 s, and the mean commanded thrust over the model's m g there.
fn out_hover(x: f32, g: PositionGains) -> (f32, f32, f32) {
    let (mut sc, imu, start, lh) = e2_case(e2_hover, 1030);
    sc.duration = 12.0;
    let run = OutRun::scenario(&lh, OutState::tilt(TiltPosParams::default(), e2_start().p + E2_P0_ERR), true, None);
    let mut rec = Vec::new();
    let (r, _, pt, _) = simulate_out_split(&plant(x), &QuadParams::micro45(), g, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &run, None, None, Faults::default(), Some(&mut rec));
    assert!(!r.killed);
    let mean = |v: Vec<f32>| v.iter().sum::<f32>() / v.len() as f32;
    let low = mean(r.trace.iter().filter(|s| s.t >= 10.0).map(|s| s.p_des.z - s.p.z).collect());
    let est = mean(pt.samples.iter().filter(|s| s.t >= 10.0).map(|s| s.p_hat.z - s.p.z).collect());
    let ratio = mean(rec.iter().filter(|s| s.t >= 10.0).map(|s| s.thrust_ratio).collect());
    (low, est, ratio)
}

#[test]
fn simulate_out_split_flies_the_plant_and_controls_with_the_model() {
    // P alone holds a 1.3x plant (k - 1) g / kp_z = 0.368 m low, outside the zone, at 1.3 of the model's hover thrust.
    let (low, est, ratio) = out_hover(1.3, zone());
    println!("split: plant x 1.3, zone-only, closed loop: {low:.4} m low, estimate - truth {est:.5} m, thrust / model m g {ratio:.4} (estimated-state sim, PLACEHOLDER)");
    assert!((0.30..=0.45).contains(&low), "{low}");
    assert!((1.25..=1.35).contains(&ratio), "{ratio}");
    assert!(est.abs() < 0.01, "{est}");
}

#[test]
fn simulate_out_split_with_plant_equal_to_model_is_simulate_out_rec() {
    let (mut sc, imu, start, lh) = e2_case(e2_hover, 1030);
    sc.duration = 5.0;
    let run = OutRun::scenario(&lh, OutState::tilt(TiltPosParams::default(), e2_start().p + E2_P0_ERR), true, None);
    let q = QuadParams::micro45();
    let a = simulate_out_rec(&q, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &run, None, None, Faults::default(), None);
    let b = simulate_out_split(&q, &q, PositionGains::default(), &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &run, None, None, Faults::default(), None);
    assert_eq!(format!("{:?}", a.2), format!("{:?}", b.2));
    assert!(a.0.trace.iter().zip(&b.0.trace).all(|(x, y)| x.p.x.to_bits() == y.p.x.to_bits() && x.p.z.to_bits() == y.p.z.to_bits()));
}

#[test]
fn the_lander_reads_the_same_thrust_ratio_the_controller_recorded() {
    // A battery Land on the closed loop, 1.3x plant, both touchdown rules, floor on: the ratio the Lander read at
    // touchdown is the one recorded at the update before (the Lander reads the previous update's), to the bit. With the
    // hover test's ratio, this ties T2's input to the model's mass.
    let (mut sc, imu, start, lh) = e2_case(e2_hover, 1030);
    sc.duration = 25.0;
    let run = OutRun::scenario(&lh, OutState::tilt(TiltPosParams::default(), e2_start().p + E2_P0_ERR), true, None);
    let f = Faults { battery_low_from: Some(10.0), ..Faults::default() };
    let mut rec = Vec::new();
    let (_, st, _, _) = simulate_out_split(&plant(1.3), &QuadParams::micro45(), zone(), &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &run, None, None, f, Some(&mut rec));
    let td = st.land.touchdown_at.expect("a touchdown");
    let before = rec.iter().filter(|s| s.t < td).last().expect("an update before touchdown");
    println!("split: touchdown {td:.3} s, Lander's ratio {:.4}, recorded {:.4}", st.land.touchdown_thrust, before.thrust_ratio);
    assert_eq!(st.land.touchdown_thrust.to_bits(), before.thrust_ratio.to_bits());
}
