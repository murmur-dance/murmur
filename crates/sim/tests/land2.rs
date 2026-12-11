//! E1-sim-land2's sim tests (#77, session 28; new file, written after the registration, ae48003, and before its run).
//! Each of the four Guard loops feeds the commanded thrust to the Lander: the thrust rule alone ends a battery Land in a
//! touchdown on the floor, so a loop without the feed never touches down. `Live` with the switches equals
//! `simulate_split_faults`, bit for bit. `accel_no_floor` gives the pre-#74 reading. Ideal-state, estimated-attitude and
//! estimated-state sim; every parameter PLACEHOLDER. Not registered rows.
use murmur_core::control::PositionGains;
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::land::{LandRules, ThrustTouchParams, TouchRule};
use murmur_core::math::{Quat, V3};
use murmur_core::tiltpos::TiltPosParams;
use murmur_sim::live::{Live, LiveAttitude, LiveConfig, ACCEL_NOISE, ACCEL_SEED, DT};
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
fn thrust_only(no_floor: bool) -> Faults {
    Faults {
        battery_low_from: Some(5.0),
        accel_no_floor: no_floor,
        land_rules: Some(LandRules { still: false, thrust: Some(ThrustTouchParams::default()) }),
        ..Faults::default()
    }
}
/// The thrust rule declared touchdown, on the floor, and the motors stayed off.
fn landed_by_thrust(what: &str, log: &LandLog) {
    assert_eq!(log.touchdown_by, Some(TouchRule::Thrust), "{what}: {log:?}");
    let (td, c) = (log.touchdown_at.unwrap(), log.contact_at.expect("contact"));
    assert!(td >= c && log.cmd_after_touchdown == 0, "{what}: {log:?}");
    assert!(log.touchdown_thrust <= 0.9, "{what}: {log:?}");
}

#[test]
fn simulate_split_feeds_the_thrust() {
    let qp = QuadParams::micro45();
    let sc = Scenario { duration: 15.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 7 };
    for no_floor in [false, true] {
        let (_, st) = simulate_split_faults(&qp, &qp, V3::ZERO, &sc, ground(), 0.0, false, Attitude::Truth, PositionGains::default(), thrust_only(no_floor));
        landed_by_thrust("split", &st.land);
    }
}

#[test]
fn simulate_pos_feeds_the_thrust() {
    let qp = QuadParams::micro45();
    let (mut sc, imu, start, lh) = e2_case(e2_hover, 1030);
    sc.duration = 15.0;
    let pr = PosRun::nominal(&lh, E2_P0_ERR, true);
    let (_, st, _) = simulate_pos_faults(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &pr, thrust_only(false));
    landed_by_thrust("pos", &st.land);
    // Faults::default() is simulate_pos.
    let (r0, s0, _) = simulate_pos(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &pr);
    let (r1, s1, _) = simulate_pos_faults(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &pr, Faults::default());
    assert_eq!(format!("{:?}", r0.trace.last().map(|x| x.p)), format!("{:?}", r1.trace.last().map(|x| x.p)));
    assert_eq!(format!("{s0:?}"), format!("{s1:?}"));
}

#[test]
fn simulate_out_feeds_the_thrust() {
    let qp = QuadParams::micro45();
    let (mut sc, imu, start, lh) = e2_case(e2_hover, 1030);
    sc.duration = 15.0;
    let run = OutRun::scenario(&lh, OutState::tilt(TiltPosParams::default(), e2_start().p + E2_P0_ERR), true, None);
    // Floor on only: the floor-off L3 case is the registered run's question, not this test's.
    let (_, st, _, _) = simulate_out_faults(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &run, None, None, thrust_only(false));
    landed_by_thrust("out", &st.land);
}

fn bits(t: &[Sample]) -> Vec<u32> {
    t.iter().flat_map(|s| [s.t, s.p.x, s.p.y, s.p.z, s.p_des.x, s.p_des.y, s.p_des.z, s.tilt, s.sat as u8 as f32].map(f32::to_bits)).collect()
}

#[test]
fn live_feeds_the_thrust_and_takes_the_switches_as_simulate_split() {
    for a in [LiveAttitude::Truth, LiveAttitude::Estimated] {
        for f in [thrust_only(false), thrust_only(true)] {
            let cfg = LiveConfig { attitude: a, ..LiveConfig::e1() };
            let mut l = Live::with_faults(cfg, f);
            let trace: Vec<Sample> = (0..(15.0 / DT) as usize).filter_map(|_| l.step()).collect();
            let att = match a {
                LiveAttitude::Truth => Attitude::Truth,
                LiveAttitude::Estimated => Attitude::EstimatedThrowPolicy {
                    imu: ImuParams { gyro_bias: V3::ZERO, accel_noise: ACCEL_NOISE, accel_seed: ACCEL_SEED },
                    gains: MahonyGains::default(),
                    policy: ThrowAccelPolicy::default(),
                },
            };
            let sc = Scenario { duration: 15.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: cfg.gyro_noise, seed: cfg.seed };
            let qp = QuadParams::micro45();
            let (r, st) = simulate_split_faults(&qp, &qp, V3::ZERO, &sc, ground(), 0.0, false, att, PositionGains::default(), f);
            assert_eq!(bits(&trace), bits(&r.trace), "{a:?} {f:?}: trace");
            assert_eq!(l.land_log(), st.land, "{a:?} {f:?}: land log");
            landed_by_thrust("live", &l.land_log());
        }
    }
}

#[test]
fn accel_no_floor_is_the_pre_74_reading() {
    let qp = QuadParams::micro45();
    let on = Faults::default();
    let off = Faults { accel_no_floor: true, ..Faults::default() };
    // On the floor, motors off: the floor model reads 1 g, the switch reads the old 0.
    let s = ground();
    assert!((on.accel(&qp, &s, V3::ZERO).z - 9.81).abs() < 1e-5);
    assert_eq!(off.accel(&qp, &s, V3::ZERO).z.to_bits(), specific_force_free(&qp, &s, V3::ZERO).z.to_bits());
    assert!(off.accel(&qp, &s, V3::ZERO).norm() < 1e-6);
    // In the air the two agree bit for bit.
    let air = State { p: V3::new(0.1, -0.2, 0.7), v: V3::new(0.3, 0.1, -0.4), q: Quat::IDENTITY, w: V3::ZERO, thrust: [0.1; 4] };
    let d = V3::new(0.01, 0.0, -0.02);
    assert_eq!(format!("{:?}", on.accel(&qp, &air, d)), format!("{:?}", off.accel(&qp, &air, d)));
}
