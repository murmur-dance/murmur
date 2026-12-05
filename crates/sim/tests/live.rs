//! `live::Live` (session 22, #57; new file) against the record's simulator: bit for bit against `simulate` on the same
//! scenarios, and E9-sim's and E9-sim-est2's printed ok counts. Ideal-state sim (truth) and estimated-attitude,
//! ideal-position sim (estimated); every parameter PLACEHOLDER. Not a registered row.
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::live::{Live, LiveAttitude, LiveConfig, ACCEL_NOISE, ACCEL_SEED, DT};
use murmur_sim::*;

fn hover(_t: f32) -> V3 {
    V3::new(0.0, 0.0, 1.0)
}
fn target(_t: f32) -> V3 {
    V3::new(0.0, 0.0, 1.5)
}
fn none(_t: f32) -> V3 {
    V3::ZERO
}

/// E9-sim's draw, copied unchanged from `bin/throw.rs` (independent of `live::e9_draw`).
fn throw_draw(rng: &mut Rng) -> State {
    let (max_spin, max_speed) = (8.0f32, 3.0f32);
    let q = Quat { w: rng.gauss(), x: rng.gauss(), y: rng.gauss(), z: rng.gauss() }.normalized();
    let dir = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let w = dir * (max_spin * (0.5 + 0.5 * (rng.gauss() / 3.0).abs().min(1.0)));
    let vd = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let v = vd * (max_speed * ((rng.gauss() / 3.0).abs().min(1.0)));
    State { p: V3::new(0.0, 0.0, 2.0), v, q, w, thrust: [0.0; 4] }
}

fn estimated() -> Attitude {
    Attitude::EstimatedThrowPolicy {
        imu: ImuParams { gyro_bias: V3::ZERO, accel_noise: ACCEL_NOISE, accel_seed: ACCEL_SEED },
        gains: MahonyGains::default(),
        policy: ThrowAccelPolicy::default(),
    }
}

/// Live run for `duration` s, as `simulate` counts its steps; returns the trace as a `Report`.
fn live_report(cfg: LiveConfig, duration: f32) -> Report {
    let mut l = Live::new(cfg);
    let steps = (duration / DT) as usize;
    let trace: Vec<Sample> = (0..steps).filter_map(|_| l.step()).collect();
    Report { trace, killed: l.killed() }
}

fn bits(r: &Report) -> Vec<u32> {
    r.trace.iter().flat_map(|s| [s.t, s.p.x, s.p.y, s.p.z, s.p_des.x, s.p_des.y, s.p_des.z, s.tilt, s.sat as u8 as f32].map(f32::to_bits)).collect()
}

fn same(a: &Report, b: &Report) -> bool {
    a.killed == b.killed && a.trace.len() == b.trace.len() && bits(a) == bits(b)
}

fn e1_sc(seed: u64) -> Scenario {
    Scenario { duration: 20.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed }
}
fn e9_sc() -> Scenario {
    Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 }
}
fn ground() -> State {
    State { p: V3::ZERO, v: V3::ZERO, q: Quat::IDENTITY, w: V3::ZERO, thrust: [0.0; 4] }
}

#[test]
fn e1_hover_is_simulate_bit_for_bit() {
    let qp = QuadParams::micro45();
    for attitude in [LiveAttitude::Truth, LiveAttitude::Estimated] {
        for seed in [7, 1, 3] {
            let a = match attitude {
                LiveAttitude::Truth => Attitude::Truth,
                LiveAttitude::Estimated => estimated(),
            };
            let (want, _) = simulate(&qp, &e1_sc(seed), ground(), 0.0, false, a);
            let got = live_report(LiveConfig { seed, attitude, ..LiveConfig::e1() }, 20.0);
            assert!(same(&got, &want), "E1 {attitude:?} seed {seed}");
        }
    }
    // E1-sim's own number, through the live path: hover RMS over [10, 20) s, ideal state, seed 7.
    let r = live_report(LiveConfig::e1(), 20.0);
    assert!(!r.killed && r.rms(10.0, 20.0) < 0.10);
}

#[test]
fn e9_throws_are_simulate_bit_for_bit() {
    let qp = QuadParams::micro45();
    let mut rng = Rng::new(42);
    for i in 0..300u32 {
        let s0 = throw_draw(&mut rng);
        let s1 = State { p: s0.p, v: s0.v, q: s0.q, w: s0.w, thrust: s0.thrust };
        let (want, _) = simulate(&qp, &e9_sc(), s0, 0.15, true, Attitude::Truth);
        let got = live_report(LiveConfig { throw_index: i, arm_delay: 0.15, ..LiveConfig::e9() }, 8.0);
        assert!(same(&got, &want), "E9 truth throw {i}");
        if i < 30 {
            let (want, _) = simulate(&qp, &e9_sc(), s1, 0.15, true, estimated());
            let got = live_report(LiveConfig { throw_index: i, arm_delay: 0.15, attitude: LiveAttitude::Estimated, ..LiveConfig::e9() }, 8.0);
            assert!(same(&got, &want), "E9 estimated throw {i}");
        }
    }
}

/// ok counts at 50 / 100 / 150 ms over E9-sim's 300 throws: E9-sim (`bin/throw.rs`; EXPERIMENTS.md, 99.7 / 99.3 / 97.7%)
/// with the truth, E9-sim-est2 at b = 0 (33bb4b4, the same percentages) with the estimator.
#[test]
fn e9_counts_are_the_record() {
    for attitude in [LiveAttitude::Truth, LiveAttitude::Estimated] {
        let ok: Vec<usize> = [0.05f32, 0.10, 0.15]
            .iter()
            .map(|&d| {
                (0..300u32)
                    .filter(|&i| {
                        let r = live_report(LiveConfig { throw_index: i, arm_delay: d, attitude, ..LiveConfig::e9() }, 8.0);
                        r.min_z() >= 0.05 && r.rms(6.0, 8.0) < 0.10
                    })
                    .count()
            })
            .collect();
        assert_eq!(ok, [299, 298, 293], "{attitude:?}");
    }
}

#[test]
fn a_gain_changed_for_the_last_step_changes_the_state() {
    let run = |late: bool| {
        let mut l = Live::new(LiveConfig::e1());
        for k in 0..2000 {
            if late && k == 1999 {
                l.rate.kp = V3::new(26.0, 25.0, 12.0);
            }
            l.step();
        }
        let s = l.state();
        [s.w.x, s.w.y, s.w.z, s.thrust[0], s.thrust[1], s.thrust[2], s.thrust[3]].map(f32::to_bits)
    };
    assert_eq!(run(false), run(false));
    assert_ne!(run(false), run(true));
}
