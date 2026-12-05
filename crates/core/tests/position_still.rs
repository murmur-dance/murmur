//! The position integrator's stillness rule (E9-sim-izone, #37; new file, session 15). Outside `i_zone` the integrator
//! runs only once the speed has stayed under `i_still_speed` for `i_still_time`; inside the zone it runs as before; and
//! `i_still_time = INFINITY` is the zone-only rule of sessions 00-14.
use murmur_core::control::{Airframe, PositionController, PositionGains};
use murmur_core::math::{Quat, V3};

const DT: f32 = 0.01;

fn af() -> Airframe {
    Airframe { mass: 0.045, inertia: V3::new(2.4e-5, 2.4e-5, 4e-5) }
}
fn old() -> PositionGains {
    PositionGains { i_still_time: f32::INFINITY, ..PositionGains::default() }
}
/// Collective thrust for each step of (position, velocity), setpoint at 1 m, level attitude.
fn thrusts(g: PositionGains, steps: &[(V3, V3)]) -> Vec<f32> {
    let mut c = PositionController::new(g);
    steps.iter().map(|&(p, v)| c.update(&af(), p, v, Quat::IDENTITY, V3::new(0.0, 0.0, 1.0), V3::ZERO, 0.0, DT).thrust).collect()
}
fn held(z: f32, vz: f32, n: usize) -> Vec<(V3, V3)> {
    vec![(V3::new(0.0, 0.0, z), V3::new(0.0, 0.0, vz)); n]
}

#[test]
fn a_still_drone_outside_the_zone_integrates_after_the_still_time_and_not_before() {
    // 0.5 m short of the setpoint, at rest: the P and D terms are constant, so any change in thrust is the integrator.
    let t = thrusts(PositionGains::still_rule(), &held(0.5, 0.0, 120));
    assert!(t[..45].iter().all(|&x| x == t[0]), "integrated before 0.5 s");
    assert!(t[60] > t[0] && t[119] > t[60], "did not integrate after 0.5 s: {} {} {}", t[0], t[60], t[119]);
    // The old rule never integrates there.
    let o = thrusts(old(), &held(0.5, 0.0, 120));
    assert!(o.iter().all(|&x| x == o[0]));
    assert_eq!(t[0], o[0]);
}

#[test]
fn a_moving_drone_outside_the_zone_never_integrates() {
    // Faster than 0.3 m/s, the timer never runs: a takeoff or a throw recovery.
    let t = thrusts(PositionGains::still_rule(), &held(0.5, 0.31, 300));
    assert!(t.iter().all(|&x| x == t[0]));
    // One fast sample restarts the timer: 0.4 s still, a fast sample, 0.4 s still is never 0.5 s.
    let mut s = held(0.5, 0.0, 40);
    s.extend(held(0.5, 0.31, 1));
    s.extend(held(0.5, 0.0, 40));
    let t = thrusts(PositionGains::still_rule(), &s);
    let base = thrusts(old(), &s);
    assert_eq!(t, base);
}

#[test]
fn inside_the_zone_the_integrator_runs_at_once_whatever_the_speed() {
    let t = thrusts(PositionGains::still_rule(), &held(0.9, 1.0, 5));
    assert!(t[1] > t[0] && t[4] > t[1]);
    assert_eq!(t, thrusts(old(), &held(0.9, 1.0, 5)));
}

#[test]
fn reset_clears_the_still_timer() {
    let mut c = PositionController::new(PositionGains::still_rule());
    let up = |c: &mut PositionController| c.update(&af(), V3::new(0.0, 0.0, 0.5), V3::ZERO, Quat::IDENTITY, V3::new(0.0, 0.0, 1.0), V3::ZERO, 0.0, DT).thrust;
    let first = up(&mut c);
    for _ in 0..44 {
        up(&mut c);
    }
    c.reset();
    for _ in 0..10 {
        assert_eq!(up(&mut c), first, "the timer survived the reset");
    }
}

#[test]
fn the_default_is_the_zone_only_rule_and_still_rule_differs_only_in_the_still_time() {
    // E9-sim-izone failed L1 and L3, so the stillness rule is not the default (session 15).
    let (d, s) = (PositionGains::default(), PositionGains::still_rule());
    assert!(d.i_still_time.is_infinite() && s.i_still_time == 0.5 && s.i_still_speed == 0.3 && d.i_still_speed == 0.3);
    assert!(d.kp_z == s.kp_z && d.ki_z == s.ki_z && d.kd_z == s.kd_z && d.i_zone == s.i_zone && d.i_limit == s.i_limit && d.kp_xy == s.kp_xy && d.ki_xy == s.ki_xy);
    let t = thrusts(PositionGains::default(), &held(0.5, 0.0, 120));
    assert!(t.iter().all(|&x| x == t[0]), "the default integrates outside the zone");
}
