//! The thrust touchdown rule (E1-sim-land2, #77, session 28; registered in docs/EXPERIMENTS.md before this code).
//! T1, T2 and T3 are each necessary, the run lasts `time`, and `update` without a thrust never fires the rule.
use murmur_core::land::{LandParams, LandRules, Lander, ThrustTouchParams, TouchRule};
use murmur_core::math::V3;

const DT: f32 = 0.01;

fn thrust_only() -> LandRules {
    LandRules { still: false, thrust: Some(ThrustTouchParams::default()) }
}

/// Updates at a fixed fed-back position and zero velocity with a fixed thrust ratio; the update count at touchdown.
fn until_down(d: &mut Lander, z: impl Fn(usize) -> f32, ratio: f32, n: usize) -> Option<usize> {
    (0..n).find(|&i| d.update_thrust(V3::new(0.0, 0.0, z(i)), V3::ZERO, ratio, DT).2)
}

/// Updates until the height setpoint sits at z_min (T1), from an entry at z.
fn updates_to_z_min(p: &LandParams, z: f32) -> usize {
    ((z - p.z_min) / (p.rate * DT)).ceil() as usize
}

#[test]
fn registered_values() {
    let tt = ThrustTouchParams::default();
    assert_eq!((tt.thrust_frac, tt.band, tt.time), (0.9, 0.05, 0.5));
    assert_eq!(LandRules::default(), LandRules { still: true, thrust: Some(tt) });
}

#[test]
fn without_a_thrust_the_rule_never_fires() {
    let mut d = Lander::with_rules(LandParams::default(), thrust_only(), V3::ZERO);
    for _ in 0..1000 {
        assert!(!d.update(V3::ZERO, V3::ZERO, DT).2);
    }
    // NaN, as `update` passes, the same.
    assert_eq!(until_down(&mut d, |_| 0.0, f32::NAN, 1000), None);
}

#[test]
fn fires_after_the_run_once_the_setpoint_is_at_z_min() {
    let p = LandParams::default();
    let mut d = Lander::with_rules(p, thrust_only(), V3::ZERO);
    let k1 = updates_to_z_min(&p, 0.0);
    let n = until_down(&mut d, |_| 0.0, 0.5, 1000).expect("touchdown");
    // T1 first holds at update k1 (the setpoint reached z_min in the update before), then a 0.5 s run.
    let run = (n + 1 - k1) as f32 * DT;
    assert!((0.5..=0.52).contains(&run), "k1 {k1}, touchdown at update {n}, run {run} s");
    assert_eq!(d.touched_by(), Some(TouchRule::Thrust));
}

#[test]
fn t1_is_necessary() {
    // Entered at 1 m, still and at low thrust: nothing until the setpoint reaches z_min, 3.67 s on.
    let p = LandParams::default();
    let mut d = Lander::with_rules(p, thrust_only(), V3::new(0.0, 0.0, 1.0));
    let k1 = updates_to_z_min(&p, 1.0);
    let n = until_down(&mut d, |_| 0.0, 0.5, 2000).expect("touchdown");
    assert!(n + 1 >= k1 + 50, "touchdown at update {n}, before T1 at {k1} plus the run");
}

#[test]
fn t2_is_necessary() {
    let p = LandParams::default();
    let mut d = Lander::with_rules(p, thrust_only(), V3::ZERO);
    // Just above 0.9 of hover: never.
    assert_eq!(until_down(&mut d, |_| 0.0, 0.9001, 2000), None);
    // At 0.9: yes.
    assert!(until_down(&mut d, |_| 0.0, 0.9, 2000).is_some());
    // A thrust that rises above 0.9 for one update restarts the run.
    let mut d = Lander::with_rules(p, thrust_only(), V3::ZERO);
    let k1 = updates_to_z_min(&p, 0.0);
    for i in 0..k1 + 40 {
        assert!(!d.update_thrust(V3::ZERO, V3::ZERO, 0.5, DT).2, "update {i}");
    }
    assert!(!d.update_thrust(V3::ZERO, V3::ZERO, 1.0, DT).2);
    let n = until_down(&mut d, |_| 0.0, 0.5, 1000).expect("touchdown");
    assert!(n + 1 >= 50, "the run restarted: {n}");
}

#[test]
fn t3_is_necessary() {
    let p = LandParams::default();
    // Still sinking at 0.3 m/s in the fed-back z (as in free air): never.
    let mut d = Lander::with_rules(p, thrust_only(), V3::ZERO);
    assert_eq!(until_down(&mut d, |i| -0.003 * i as f32, 0.5, 2000), None);
    // Wandering within +-0.04 m of where the run began: yes.
    let mut d = Lander::with_rules(p, thrust_only(), V3::ZERO);
    assert!(until_down(&mut d, |i| if i % 2 == 0 { 0.04 } else { -0.0 }, 0.5, 2000).is_some());
    // Stepping 0.06 m away every 30 updates: the run restarts each time, so never.
    let mut d = Lander::with_rules(p, thrust_only(), V3::ZERO);
    assert_eq!(until_down(&mut d, |i| 0.06 * (i / 30) as f32, 0.5, 2000), None);
}

#[test]
fn both_rules_the_existing_one_first_on_a_clean_floor() {
    // On the floor, still, low thrust: the existing rule fires after 0.2 s, before T1 even holds.
    let mut d = Lander::new(LandParams::default(), V3::ZERO);
    let n = until_down(&mut d, |_| 0.0, 0.5, 1000).expect("touchdown");
    assert_eq!(d.touched_by(), Some(TouchRule::Still));
    assert!(n < 25, "{n}");
    // The existing rule alone ignores the thrust: E1-sim-land's Lander.
    let mut d = Lander::with_rules(LandParams::default(), LandRules { still: true, thrust: None }, V3::ZERO);
    let m = until_down(&mut d, |_| 0.0, 0.5, 1000).expect("touchdown");
    assert_eq!((m, d.touched_by()), (n, Some(TouchRule::Still)));
}
