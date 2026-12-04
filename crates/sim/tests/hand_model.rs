//! PLACEHOLDER hand wind-up model and hand-phase estimator mechanics (session 05, new file, E9-sim-hand).
//! These check the model's construction and the policies' mechanism, not any real throw: every hand parameter
//! is PLACEHOLDER. The E9-sim-hand numbers come from `bin/hand_throw`.
use murmur_core::control::GRAVITY;
use murmur_core::estimator::{Mahony, MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn hand(duration: f32, swing: f32, wobble: f32) -> HandParams {
    HandParams {
        duration,
        swing,
        wobble,
        swing_dir: V3::new(0.3, -0.8, 0.5).normalized(),
        wobble_axis: V3::new(-0.6, 0.2, 0.77).normalized(),
    }
}
fn release() -> (Quat, V3, V3) {
    let q0 = Quat { w: 0.3, x: -0.7, y: 0.5, z: 0.4 }.normalized();
    (q0, V3::new(3.0, -5.0, 2.5), V3::new(1.8, 0.9, 1.2))
}
fn imu(b: V3, seed: u64) -> ImuParams {
    ImuParams { gyro_bias: b, accel_noise: 0.05, accel_seed: seed }
}

#[test]
fn wind_up_starts_at_rest_and_ends_at_the_release_state() {
    // Fails on a sign or order error in the backward attitude integration (the forward pass would not land on
    // q0), on a wrong scale in the push term (the velocity would not reach v0), or on a swing with net velocity.
    let (q0, w0, v0) = release();
    for (d, a, om) in [(0.15, 0.25, 0.0), (0.30, 1.0, 4.0), (0.50, 2.0, 4.0)] {
        let h = hand(d, a, om);
        let hp = hand_path(&h, q0, w0, v0);
        let (path, dt) = (&hp.samples, hp.dt);
        assert_eq!(path.len(), (d * 1000.0f32).round() as usize);
        assert_eq!(dt, hand_dt(&h));
        assert!((dt - 0.001).abs() < 1e-7, "dt {dt}");
        assert!(path[0].w.norm() < 1e-6, "starts spinning: {:?}", path[0].w);
        assert!(path[0].a.norm() < 1e-6, "starts accelerating: {:?}", path[0].a);
        let mut v = V3::ZERO;
        let mut q = path[0].q;
        for x in path {
            v = v + x.a * dt;
            q = q.integrate(x.w, dt);
        }
        assert!((v - v0).norm() < 1e-3, "T={d} A={a}: release velocity {v:?} vs {v0:?}");
        assert!(quat_angle(q, q0) < 1e-3, "T={d}: forward pass ends {} rad from q0", quat_angle(q, q0));
        // The last sample's rate is one step short of w0.
        let wl = path[path.len() - 1].w;
        assert!((hand_rate(&h, w0, 1.0) - w0).norm() < 1e-5 && (wl - w0).norm() < 0.05 * w0.norm() + om * 0.02);
        // The path is not trivially q0: the drone turns during the wind-up.
        assert!(quat_angle(path[0].q, q0) > 0.1, "T={d}: wind-up does not turn the drone");
    }
}

#[test]
fn held_still_every_policy_stays_put() {
    // No hand motion, no bias: every policy ends at the truth and both accelerometer policies use the reading.
    // Fails if the hand-phase specific force is wrong (gravity sign or frame).
    let h = HandParams { duration: 0.5, swing: 0.0, wobble: 0.0, swing_dir: V3::new(1.0, 0.0, 0.0), wobble_axis: V3::new(0.0, 0.0, 1.0) };
    let q0 = Quat { w: 0.9, x: 0.3, y: -0.2, z: 0.1 }.normalized();
    let path = hand_path(&h, q0, V3::ZERO, V3::ZERO);
    for pol in [HandPolicy::Magnitude, HandPolicy::Held(ThrowAccelPolicy::default()), HandPolicy::Freeze] {
        let o = hand_phase(&path, &imu(V3::ZERO, 37), 0.05, 31, MahonyGains::default(), pol);
        assert!(o.tilt_err < 0.01, "{pol:?}: {}", o.tilt_err);
    }
    // Both accelerometer policies must use a still reading. Mahony's cross-product correction is zero for an
    // antiparallel reading, so a gravity-sign error leaves the estimate in place (session-05 probe M8 survived the
    // check above); the held policy's innovation check sees it as PI and rejects every sample.
    for pol in [HandPolicy::Magnitude, HandPolicy::Held(ThrowAccelPolicy::default())] {
        let o = hand_phase(&path, &imu(V3::ZERO, 37), 0.05, 31, MahonyGains::default(), pol);
        assert!(o.admit_frac > 0.99, "{pol:?} rejects a still reading: {}", o.admit_frac);
    }
}

#[test]
fn held_policy_rejects_a_slow_horizontal_push_the_gate_integrates() {
    // Mechanism of E9-sim-hand (a) vs (b): a 0.5 s push to 2 m/s horizontal, level, no rotation. Peak 0.64 g, but
    // most of the push is under 0.57 g and inside the magnitude gate. Fails if the hand phase ignores the policy
    // (same result for both), or if the gate path somehow rejects the push.
    let h = HandParams { duration: 0.5, swing: 0.0, wobble: 0.0, swing_dir: V3::new(1.0, 0.0, 0.0), wobble_axis: V3::new(0.0, 0.0, 1.0) };
    let path = hand_path(&h, Quat::IDENTITY, V3::ZERO, V3::new(2.0, 0.0, 0.0));
    let peak = path.samples.iter().map(|x| x.a.norm()).fold(0.0, f32::max) / GRAVITY;
    assert!((peak - 0.64).abs() < 0.01, "peak {peak} g");
    let run = |pol| hand_phase(&path, &imu(V3::ZERO, 37), 0.05, 31, MahonyGains::default(), pol);
    let gate = run(HandPolicy::Magnitude);
    let held = run(HandPolicy::Held(ThrowAccelPolicy::default()));
    let frz = run(HandPolicy::Freeze);
    assert!(gate.tilt_err > 0.15, "gate error {}", gate.tilt_err);
    assert!(held.tilt_err < 0.03, "held error {}", held.tilt_err);
    assert!(frz.tilt_err < 0.03 && frz.admit_frac == 0.0, "freeze {} {}", frz.tilt_err, frz.admit_frac);
    assert!(held.admit_frac < gate.admit_frac, "held {} gate {}", held.admit_frac, gate.admit_frac);
}

#[test]
fn bias_is_carried_and_measured() {
    // Freeze with a true bias: the estimate drifts by about |b| T and the bias estimate stays 0, so bias_err = |b|.
    // Fails if the hand phase drops the gyro bias or reports the wrong bias error.
    let h = hand(0.5, 0.0, 0.0);
    let path = hand_path(&h, Quat::IDENTITY, V3::ZERO, V3::ZERO);
    let b = V3::new(0.05, 0.0, 0.0);
    let o = hand_phase(&path, &imu(b, 37), 0.0, 31, MahonyGains::default(), HandPolicy::Freeze);
    assert!((o.tilt_err - 0.025).abs() < 0.002, "drift {}", o.tilt_err);
    assert!((o.bias_err - 0.05).abs() < 1e-6, "bias err {}", o.bias_err);
}

fn throw0() -> State {
    let (q0, w0, v0) = release();
    State { p: V3::new(0.0, 0.0, 2.0), v: v0, q: q0, w: w0, thrust: [0.0; 4] }
}
fn target(_t: f32) -> V3 {
    V3::new(0.0, 0.0, 1.5)
}
fn none(_t: f32) -> V3 {
    V3::ZERO
}

#[test]
fn from_state_with_a_fresh_estimator_is_the_throw_policy_exactly() {
    // The E9-sim-hand control, per throw: bit-identical traces. Fails if `EstimatedFromState` draws differently.
    let qp = QuadParams::micro45();
    let sc = Scenario { duration: 3.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
    let i = imu(V3::new(0.02, -0.03, 0.01), 13);
    let g = MahonyGains::default();
    let p = ThrowAccelPolicy::default();
    let (a, _) = simulate(&qp, &sc, throw0(), 0.1, true, Attitude::EstimatedThrowPolicy { imu: i, gains: g, policy: p });
    let start = Mahony::new(g, throw0().q);
    let (b, _) = simulate(&qp, &sc, throw0(), 0.1, true, Attitude::EstimatedFromState { imu: i, policy: p, start });
    assert_eq!(a.trace.len(), b.trace.len());
    for (x, y) in a.trace.iter().zip(&b.trace) {
        assert_eq!((x.p.x, x.p.y, x.p.z), (y.p.x, y.p.y, y.p.z), "t={}", x.t);
    }
}

#[test]
fn from_state_uses_the_start_estimate() {
    // A start estimate 0.4 rad off must change the flight. Fails if `start` is ignored (e.g. replaced by the truth),
    // which would make every E9-sim-hand end-to-end row equal the control.
    let qp = QuadParams::micro45();
    let sc = Scenario { duration: 3.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
    let i = imu(V3::ZERO, 13);
    let g = MahonyGains::default();
    let p = ThrowAccelPolicy::default();
    let q = throw0().q;
    let off = q.hamilton(Quat { w: 0.98007, x: 0.19867, y: 0.0, z: 0.0 }.normalized());
    let (a, _) = simulate(&qp, &sc, throw0(), 0.1, true, Attitude::EstimatedFromState { imu: i, policy: p, start: Mahony::new(g, q) });
    let (b, _) = simulate(&qp, &sc, throw0(), 0.1, true, Attitude::EstimatedFromState { imu: i, policy: p, start: Mahony::new(g, off) });
    let differs = a.trace.iter().zip(&b.trace).any(|(x, y)| (x.p - y.p).norm() > 1e-3);
    assert!(differs, "a 0.4 rad start error left the flight unchanged");
}
