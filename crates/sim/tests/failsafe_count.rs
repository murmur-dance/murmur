//! The failsafe counter, `FailsafeCount` (#71's diagnostic, session 26; new file, written before the diagnostic ran).
//! Counting changes nothing that flies (the suite and the wasm identity check hold that); these tests hold the phase
//! split. Ideal-state sim, every parameter PLACEHOLDER. Not a registered row.
use murmur_core::control::PositionGains;
use murmur_core::math::{Quat, V3};
use murmur_sim::live::{e9_draw, Live, LiveAttitude, LiveConfig, DT};
use murmur_sim::*;

fn hover(_t: f32) -> V3 {
    V3::new(0.0, 0.0, 1.0)
}
fn none(_t: f32) -> V3 {
    V3::ZERO
}
fn sc() -> Scenario {
    Scenario { duration: 1.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.0, seed: 2600 }
}
fn at_1m(q: Quat) -> State {
    State { p: V3::new(0.0, 0.0, 1.0), v: V3::ZERO, q, w: V3::ZERO, thrust: [0.0; 4] }
}
/// Upside down: tilt pi, above kill_tilt 2.0 and below the throw window's 4.0.
const FLIP: Quat = Quat { w: 0.0, x: 1.0, y: 0.0, z: 0.0 };

#[test]
fn a_level_hover_counts_nothing() {
    let (_, st) = simulate(&QuadParams::micro45(), &sc(), at_1m(Quat::IDENTITY), 0.0, false, Attitude::Truth);
    assert_eq!(st.failsafe, FailsafeCount::default());
}

#[test]
fn upside_down_is_a_kill_after_arming_outside_throw_mode_and_never_a_kill_in_the_window() {
    let qp = QuadParams::micro45();
    // The probe can fail: outside throw mode every armed step is "after", and pi > 2.0 kills.
    let (_, st) = simulate(&qp, &sc(), at_1m(FLIP), 0.0, false, Attitude::Truth);
    let f = st.failsafe;
    assert!(f.kill_after > 0 && f.kill_pre == 0 && f.kill_win == 0 && f.land_pre == 0 && f.land_win == 0, "{f:?}");
    // Throw mode, armed at 0.1 s. Since #71 (`evaluate_in`, 5a457e4) no tilt test is made before arming or in the
    // window, so upside down counts nothing there. (Written at 62acb49 for the pre-#71 counting, which counted Land
    // there; changed with the registered decision, docs/sessions/26.md.)
    let (_, st) = simulate(&qp, &sc(), at_1m(FLIP), 0.1, true, Attitude::Truth);
    let f = st.failsafe;
    assert_eq!((f.land_pre, f.land_win, f.kill_pre, f.kill_win), (0, 0, 0, 0), "{f:?}");
    // The probe can fail: a low battery from t = 0 is tested in the window, and counts Land before arming and in it.
    let low = Faults { battery_low_from: Some(0.0), ..Faults::default() };
    let (_, st) = simulate_split_faults(&qp, &qp, V3::ZERO, &sc(), at_1m(FLIP), 0.1, true, Attitude::Truth, PositionGains::default(), low);
    let f = st.failsafe;
    assert!(f.land_pre > 0 && f.land_win > 0 && f.kill_pre == 0 && f.kill_win == 0, "{f:?}");
}

#[test]
fn live_counts_as_simulate_counts() {
    let qp = QuadParams::micro45();
    // E9-sim's throw 0 (seed 42), true attitude, armed at 0.15 s, the 8 s run.
    let mut l = Live::new(LiveConfig { attitude: LiveAttitude::Truth, ..LiveConfig::e9() });
    let steps = (8.0 / DT) as usize;
    for _ in 0..steps {
        l.step();
    }
    let sc9 = Scenario { duration: 8.0, setpoint: |_| V3::new(0.0, 0.0, 1.5), yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
    let (_, st) = simulate(&qp, &sc9, e9_draw(&mut Rng::new(42)), LiveConfig::e9().arm_delay, true, Attitude::Truth);
    assert_eq!(l.failsafe(), st.failsafe);
    // The probe can fail: a low battery from 3 s, after the window, counts Land after it, in both, equally. (Before #71
    // this test's probe was the throw's own tilt Land in the window, which the decision removes.)
    let low = Faults { battery_low_from: Some(3.0), ..Faults::default() };
    let mut l = Live::with_faults(LiveConfig { attitude: LiveAttitude::Truth, ..LiveConfig::e9() }, low);
    for _ in 0..steps {
        l.step();
    }
    let (_, st) = simulate_split_faults(&qp, &qp, V3::ZERO, &sc9, e9_draw(&mut Rng::new(42)), LiveConfig::e9().arm_delay, true, Attitude::Truth, PositionGains::default(), low);
    assert_eq!(l.failsafe(), st.failsafe);
    assert!(l.failsafe().land_after > 0, "{:?}", l.failsafe());
}
