//! The stillness rule on z alone (`PositionGains::z_rule()`, E9-sim-izone2, #37; new file, session 32). Outside `i_zone`
//! only z integrates, on its own error, while |ep_z| >= `i_zone` and |v_z| has stayed under `i_still_speed` for
//! `i_still_time`; x and y integrate only inside the zone; with the switch off the controller is what it was.
use murmur_core::control::{Airframe, AttitudeTarget, PositionController, PositionGains};
use murmur_core::math::{Quat, V3};

const DT: f32 = 0.01;

fn af() -> Airframe {
    Airframe { mass: 0.045, inertia: V3::new(2.4e-5, 2.4e-5, 4e-5) }
}
fn zone() -> PositionGains {
    PositionGains { i_still_time: f32::INFINITY, ..PositionGains::default() }
}
/// Each step's (thrust, desired attitude) for (position, velocity), setpoint (0, 0, 1) m.
fn fly(g: PositionGains, steps: &[(V3, V3)]) -> Vec<AttitudeTarget> {
    let mut c = PositionController::new(g);
    steps.iter().map(|&(p, v)| c.update(&af(), p, v, Quat::IDENTITY, V3::new(0.0, 0.0, 1.0), V3::ZERO, 0.0, DT)).collect()
}
fn bits(t: &[AttitudeTarget]) -> Vec<[u32; 5]> {
    t.iter().map(|a| [a.thrust.to_bits(), a.q_des.w.to_bits(), a.q_des.x.to_bits(), a.q_des.y.to_bits(), a.q_des.z.to_bits()]).collect()
}
fn held(p: V3, v: V3, n: usize) -> Vec<(V3, V3)> {
    vec![(p, v); n]
}
fn integ(g: PositionGains, steps: &[(V3, V3)]) -> V3 {
    let mut c = PositionController::new(g);
    for &(p, v) in steps {
        c.update(&af(), p, v, Quat::IDENTITY, V3::new(0.0, 0.0, 1.0), V3::ZERO, 0.0, DT);
    }
    c.integ()
}

#[test]
fn an_x_y_error_outside_the_zone_never_integrates_however_long_the_drone_is_still() {
    // 0.5 m off in x, z on its setpoint, at rest for 10 s.
    let i = integ(PositionGains::z_rule(), &held(V3::new(0.5, 0.0, 1.0), V3::ZERO, 1000));
    assert_eq!((i.x, i.y, i.z), (0.0, 0.0, 0.0));
    // The stillness rule integrates it (ep_x = -0.5 m): the probe can see an x-y integration.
    assert!(integ(PositionGains::still_rule(), &held(V3::new(0.5, 0.0, 1.0), V3::ZERO, 1000)).x < 0.0);
}

#[test]
fn a_z_error_outside_the_zone_integrates_after_the_still_time_and_not_before() {
    // 0.5 m low, at rest: the P and D terms are constant, so a change in thrust is the integrator.
    let t: Vec<f32> = fly(PositionGains::z_rule(), &held(V3::new(0.0, 0.0, 0.5), V3::ZERO, 120)).iter().map(|a| a.thrust).collect();
    assert!(t[..45].iter().all(|&x| x == t[0]), "integrated before 0.5 s");
    assert!(t[60] > t[0] && t[119] > t[60], "did not integrate after 0.5 s: {} {} {}", t[0], t[60], t[119]);
    // Only z: x-y errors are zero here, and stay unintegrated with one present.
    let i = integ(PositionGains::z_rule(), &held(V3::new(0.2, 0.0, 0.5), V3::ZERO, 120));
    assert!(i.z > 0.0 && i.x == 0.0 && i.y == 0.0, "{i:?}");
}

#[test]
fn fast_x_y_motion_does_not_reset_the_z_timer_and_fast_z_motion_does() {
    // 0.5 m low, moving sideways at 1 m/s: the z timer runs (the stillness rule's would not).
    let side = held(V3::new(0.0, 0.0, 0.5), V3::new(1.0, 0.0, 0.0), 120);
    assert!(integ(PositionGains::z_rule(), &side).z > 0.0);
    assert_eq!(integ(PositionGains::still_rule(), &side).z, 0.0);
    // 0.4 s still, one sample at 0.31 m/s in z, 0.4 s still: never 0.5 s.
    let mut s = held(V3::new(0.0, 0.0, 0.5), V3::ZERO, 40);
    s.extend(held(V3::new(0.0, 0.0, 0.5), V3::new(0.0, 0.0, 0.31), 1));
    s.extend(held(V3::new(0.0, 0.0, 0.5), V3::ZERO, 40));
    assert_eq!(bits(&fly(PositionGains::z_rule(), &s)), bits(&fly(zone(), &s)));
}

#[test]
fn a_z_error_inside_the_zone_with_the_total_error_outside_it_does_not_integrate() {
    // |ep_z| 0.25 m < 0.3, |ep| 0.39 m > 0.3 (x 0.3 m off): neither the zone nor the z rule integrates.
    let i = integ(PositionGains::z_rule(), &held(V3::new(0.3, 0.0, 0.75), V3::ZERO, 300));
    assert_eq!((i.x, i.y, i.z), (0.0, 0.0, 0.0));
    // Inside the zone everything integrates at once, as before.
    let s = held(V3::new(0.1, 0.0, 0.9), V3::new(0.0, 0.0, 1.0), 5);
    assert_eq!(bits(&fly(PositionGains::z_rule(), &s)), bits(&fly(zone(), &s)));
}

#[test]
fn with_the_timer_off_the_z_rule_is_the_zone_only_rule() {
    // A path that visits the zone, the stillness timer and fast motion in every axis.
    let mut s = Vec::new();
    for k in 0..400 {
        let t = k as f32 * DT;
        let p = V3::new(0.4 * libm::cosf(t), 0.2 * libm::sinf(0.5 * t), 0.4 + 0.5 * libm::sinf(0.3 * t));
        let v = if k % 97 < 60 { V3::ZERO } else { V3::new(0.5, -0.2, 0.4) };
        s.push((p, v));
    }
    // The switch on with the timer off takes the z rule's code path (|v_z|, the z branch) and must fly the zone-only
    // rule. (That the switch off computes what the controller computed before it existed is R0's identity check.)
    assert_eq!(bits(&fly(PositionGains { i_still_time: f32::INFINITY, ..PositionGains::z_rule() }, &s)), bits(&fly(zone(), &s)));
    // The probe can see the switch: on, the same path flies differently.
    assert_ne!(bits(&fly(PositionGains::z_rule(), &s)), bits(&fly(PositionGains::still_rule(), &s)));
}

#[test]
fn z_rule_is_the_default_gains_with_the_still_time_and_the_switch() {
    let (d, z) = (PositionGains::default(), PositionGains::z_rule());
    assert!(!d.i_still_z && d.i_still_time.is_infinite());
    assert!(z.i_still_z && z.i_still_time == 0.5 && z.i_still_speed == 0.3 && z.i_zone == 0.3);
    assert!(d.kp_z == z.kp_z && d.kd_z == z.kd_z && d.ki_z == z.ki_z && d.i_limit == z.i_limit && d.kp_xy == z.kp_xy && d.ki_xy == z.ki_xy);
}
