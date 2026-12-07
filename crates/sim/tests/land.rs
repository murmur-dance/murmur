//! E1-sim-land's C3 (#71, session 26; new file, written after the registration, cfacffe, and before its run): `Live`'s
//! Land and Kill paths against `simulate_split_faults`, bit for bit, in E1-sim's hover. Ideal-state sim (truth) and
//! estimated-attitude, ideal-position sim (estimated); every parameter PLACEHOLDER. Not a registered row.
use murmur_core::control::PositionGains;
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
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
fn attitude(a: LiveAttitude) -> Attitude {
    match a {
        LiveAttitude::Truth => Attitude::Truth,
        LiveAttitude::Estimated => Attitude::EstimatedThrowPolicy {
            imu: ImuParams { gyro_bias: V3::ZERO, accel_noise: ACCEL_NOISE, accel_seed: ACCEL_SEED },
            gains: MahonyGains::default(),
            policy: ThrowAccelPolicy::default(),
        },
    }
}

fn bits(t: &[Sample]) -> Vec<u32> {
    t.iter().flat_map(|s| [s.t, s.p.x, s.p.y, s.p.z, s.p_des.x, s.p_des.y, s.p_des.z, s.tilt, s.sat as u8 as f32].map(f32::to_bits)).collect()
}

/// The same 15 s hover both ways; returns `Live`'s land log after checking it equals the record's loop.
fn both(a: LiveAttitude, faults: Faults) -> (LandLog, bool) {
    let cfg = LiveConfig { attitude: a, ..LiveConfig::e1() };
    let mut l = Live::with_faults(cfg, faults);
    let steps = (15.0 / DT) as usize;
    let trace: Vec<Sample> = (0..steps).filter_map(|_| l.step()).collect();
    let sc = Scenario { duration: 15.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: cfg.gyro_noise, seed: cfg.seed };
    let qp = QuadParams::micro45();
    let (r, st) = simulate_split_faults(&qp, &qp, V3::ZERO, &sc, ground(), 0.0, false, attitude(a), PositionGains::default(), faults);
    assert_eq!(bits(&trace), bits(&r.trace), "{a:?} {faults:?}: trace");
    assert_eq!(l.killed(), r.killed, "{a:?} {faults:?}: killed");
    assert_eq!(l.failsafe(), st.failsafe, "{a:?} {faults:?}: failsafe count");
    assert_eq!(l.land_log(), st.land, "{a:?} {faults:?}: land log");
    (l.land_log(), l.killed())
}

#[test]
fn live_lands_as_simulate_lands() {
    for a in [LiveAttitude::Truth, LiveAttitude::Estimated] {
        for f in [
            Faults { battery_low_from: Some(5.0), ..Faults::default() },
            Faults { stale_from: Some(5.0), ..Faults::default() },
            Faults { geofence_from: Some(5.0), ..Faults::default() },
            Faults { knock: Some((5.0, 1.4)), ..Faults::default() },
        ] {
            let (log, killed) = both(a, f);
            // The probe can fail: the path was taken.
            assert!(log.land_at.is_some() && log.touchdown_at.is_some() && !killed, "{a:?} {f:?}: {log:?}");
            // Added after mutant M4 (no motor cut at touchdown) survived this file (session 26): it was killed only by
            // the registered rows' P6, which CI does not run.
            assert_eq!(log.cmd_after_touchdown, 0, "{a:?} {f:?}: motor commands after touchdown");
        }
    }
}

#[test]
fn live_kills_as_simulate_kills_and_the_kill_latches() {
    for a in [LiveAttitude::Truth, LiveAttitude::Estimated] {
        // A knock past kill_tilt (2.0 rad) outside throw mode.
        let (log, killed) = both(a, Faults { knock: Some((5.0, 3.0)), ..Faults::default() });
        assert!(killed && log.kill_at.is_some(), "{a:?}: {log:?}");
    }
    // No fault: nothing latches, and the two still agree.
    let (log, killed) = both(LiveAttitude::Truth, Faults::default());
    assert!(!killed && log == LandLog::default(), "{log:?}");
}
