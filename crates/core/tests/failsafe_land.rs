//! `failsafe::evaluate_in`, `failsafe::Latch` and `land::Lander` (#71, session 26; new file, written after E1-sim-land's
//! registration, cfacffe, and before its run). Not a registered row.
use murmur_core::failsafe::{evaluate, evaluate_in, Action, Inputs, Latch, Limits};
use murmur_core::land::{LandParams, Lander};
use murmur_core::math::V3;

fn ok() -> Inputs {
    Inputs { tilt: 0.1, setpoint_age: 0.01, kill_switch: false, battery_low: false, outside_geofence: false }
}

#[test]
fn outside_the_window_it_is_evaluate() {
    let l = Limits::default();
    for tilt in [0.0f32, 1.0, 1.3, 2.5, 3.1] {
        for age in [0.0f32, 0.6] {
            for (ks, bat, geo) in [(false, false, false), (true, false, false), (false, true, false), (false, false, true)] {
                let i = Inputs { tilt, setpoint_age: age, kill_switch: ks, battery_low: bat, outside_geofence: geo };
                assert_eq!(evaluate_in(&l, &i, false), evaluate(&l, &i), "{i:?}");
            }
        }
    }
}

#[test]
fn in_the_window_no_tilt_test_is_made_and_every_other_test_is() {
    // A kill_tilt below pi, so the old 4.0 rad trick could not be what suspends it.
    let l = Limits::default();
    assert!(l.kill_tilt < core::f32::consts::PI);
    assert_eq!(evaluate_in(&l, &Inputs { tilt: 3.1, ..ok() }, true), Action::Continue);
    assert_eq!(evaluate_in(&l, &Inputs { tilt: 1.5, ..ok() }, true), Action::Continue);
    // The probe can fail: the same tilt outside the window.
    assert_eq!(evaluate_in(&l, &Inputs { tilt: 3.1, ..ok() }, false), Action::Kill);
    assert_eq!(evaluate_in(&l, &Inputs { tilt: 3.1, kill_switch: true, ..ok() }, true), Action::Kill);
    assert_eq!(evaluate_in(&l, &Inputs { setpoint_age: 0.6, ..ok() }, true), Action::Land);
    assert_eq!(evaluate_in(&l, &Inputs { battery_low: true, ..ok() }, true), Action::Land);
    assert_eq!(evaluate_in(&l, &Inputs { outside_geofence: true, ..ok() }, true), Action::Land);
}

#[test]
fn land_and_kill_latch_until_disarm_and_kill_wins() {
    let mut l = Latch::default();
    assert_eq!(l.update(Action::Continue), Action::Continue);
    assert_eq!(l.update(Action::Land), Action::Land);
    assert_eq!(l.update(Action::Continue), Action::Land);
    assert_eq!(l.update(Action::Kill), Action::Kill);
    assert_eq!(l.update(Action::Land), Action::Kill);
    assert_eq!(l.update(Action::Continue), Action::Kill);
    l.disarm();
    assert_eq!(l.action(), Action::Continue);
    // Kill alone latches too (mutant M5).
    let mut k = Latch::default();
    k.update(Action::Kill);
    assert_eq!(k.update(Action::Continue), Action::Kill);
}

#[test]
fn the_lander_holds_x_y_descends_at_its_rate_and_stops_at_z_min() {
    let p = LandParams::default();
    let mut d = Lander::new(p, V3::new(0.3, -0.2, 1.0));
    let (sp, vsp, down) = d.update(V3::new(0.5, 0.1, 1.0), V3::ZERO, 0.01);
    assert_eq!((sp.x, sp.y), (0.3, -0.2));
    assert!((sp.z - (1.0 - p.rate * 0.01)).abs() < 1e-6 && vsp.z == -p.rate && !down, "{sp:?} {vsp:?}");
    for _ in 0..1000 {
        d.update(V3::new(0.5, 0.1, 1.0), V3::ZERO, 0.01);
    }
    let (sp, vsp, down) = d.update(V3::new(0.5, 0.1, 1.0), V3::ZERO, 0.01);
    assert!(sp.z == p.z_min && vsp.z == 0.0, "{sp:?} {vsp:?}");
    // Still in the air at 1 m: no touchdown, however long.
    assert!(!down);
}

#[test]
fn touchdown_needs_the_floor_and_stillness_for_still_time() {
    let p = LandParams::default();
    let mut d = Lander::new(p, V3::new(0.0, 0.0, 0.5));
    let n = (p.still_time / 0.01).round() as usize;
    // On the floor but still descending: not yet.
    for _ in 0..3 * n {
        assert!(!d.update(V3::new(0.0, 0.0, 0.02), V3::new(0.0, 0.0, -0.2), 0.01).2);
    }
    // Still on the floor: touchdown after still_time (to within one update), then latched.
    let mut steps = 0;
    while !d.update(V3::new(0.0, 0.0, 0.0), V3::ZERO, 0.01).2 {
        steps += 1;
        assert!(steps <= n + 1, "no touchdown after {steps} still updates");
    }
    assert!(steps + 1 >= n - 1, "touchdown after {} updates, still_time is {n}", steps + 1);
    assert!(d.update(V3::new(0.0, 0.0, 0.5), V3::new(0.0, 0.0, 1.0), 0.01).2 && d.touched_down());
}
