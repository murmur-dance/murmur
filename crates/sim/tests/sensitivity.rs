//! E9-sim-sens plumbing (session 14, new file): the plant / model split in `simulate_split` and the accelerometer bias in
//! the flight, pre-release and post-release streams. The sweep varies the truth and leaves the firmware alone, so a site
//! that reads the wrong one, or a stream without the bias, would make a row measure something else.
use murmur_core::detect::{DetectParams, TorqueParams, D3_K_TOL};
use murmur_core::estimator::{HeldTrigger, Mahony, MahonyGains, ThrowAccelPolicy};
use murmur_core::lighthouse::MAX_SENSORS;
use murmur_core::math::{Quat, V3};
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
fn sc() -> Scenario {
    Scenario { duration: 3.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 1 }
}
fn same(a: &Report, b: &Report) -> bool {
    a.trace.len() == b.trace.len() && a.trace.iter().zip(&b.trace).all(|(x, y)| x.p.x == y.p.x && x.p.y == y.p.y && x.p.z == y.p.z && x.tilt == y.tilt)
}
fn split(plant: &QuadParams, model: &QuadParams, bias: V3, att: Attitude) -> (Report, EstStats) {
    simulate_split(plant, model, bias, &sc(), ground(), 0.0, false, att, murmur_core::control::PositionGains::default())
}
fn plain(qp: &QuadParams, att: Attitude) -> (Report, EstStats) {
    simulate(qp, &sc(), ground(), 0.0, false, att)
}

/// Each varied field, and whether the firmware side (controller, mixer, hover thrust) reads it.
fn variants() -> Vec<(&'static str, QuadParams, bool)> {
    let n = QuadParams::micro45();
    let mut v = Vec::new();
    let mut q = n;
    q.af.mass *= 1.3;
    v.push(("mass", q, true));
    let mut q = n;
    q.af.inertia = q.af.inertia * 1.5;
    v.push(("inertia", q, true));
    let mut q = n;
    q.geom.d *= 1.2;
    v.push(("arm length", q, true));
    let mut q = n;
    q.geom.k_yaw *= 2.0;
    v.push(("yaw coefficient", q, true));
    let mut q = n;
    q.geom.max_thrust *= 0.5;
    v.push(("max thrust", q, true));
    let mut q = n;
    q.motor_tau *= 2.0;
    v.push(("motor lag", q, false));
    let mut q = n;
    q.drag *= 30.0;
    v.push(("drag", q, false));
    v
}

#[test]
fn the_plant_sets_the_dynamics_and_the_model_sets_what_the_firmware_assumes() {
    let n = QuadParams::micro45();
    let base = plain(&n, Attitude::Truth).0;
    for (name, v, firmware_reads) in variants() {
        let truth_only = split(&v, &n, V3::ZERO, Attitude::Truth).0;
        // plant = model is `simulate` exactly.
        assert!(same(&split(&v, &v, V3::ZERO, Attitude::Truth).0, &plain(&v, Attitude::Truth).0), "{name}: split(v, v) != simulate(v)");
        // Every field reaches the dynamics.
        assert!(!same(&truth_only, &base), "{name}: the plant does not see it");
        let model_only = split(&n, &v, V3::ZERO, Attitude::Truth).0;
        if firmware_reads {
            assert!(!same(&model_only, &base), "{name}: the firmware side does not see it");
            assert!(!same(&truth_only, &plain(&v, Attitude::Truth).0), "{name}: the firmware side reads the plant");
        } else {
            assert!(same(&model_only, &base), "{name}: the firmware side reads a plant-only field");
            // With the estimator on, the accelerometer is read too: the model's copy of a plant-only field is unused, so
            // split(v, n) = split(v, v). If the specific force read the model, they would differ.
            let att = Attitude::EstimatedFromState { imu: ImuParams { gyro_bias: V3::ZERO, accel_noise: 0.05, accel_seed: 13 }, policy: ThrowAccelPolicy::default(), start: Mahony::new(MahonyGains::default(), Quat::IDENTITY) };
            let (a, sa) = split(&v, &n, V3::ZERO, att);
            let (b, sb) = split(&v, &v, V3::ZERO, att);
            assert!(same(&a, &b) && sa.tilt_err_end == sb.tilt_err_end, "{name}: the accelerometer reads the model");
        }
    }
}

#[test]
fn the_accelerometer_bias_reaches_the_flight_estimator_and_zero_bias_changes_nothing() {
    let n = QuadParams::micro45();
    let att = Attitude::EstimatedFromState { imu: ImuParams { gyro_bias: V3::ZERO, accel_noise: 0.05, accel_seed: 13 }, policy: ThrowAccelPolicy::default(), start: Mahony::new(MahonyGains::default(), Quat::IDENTITY) };
    let (r0, s0) = split(&n, &n, V3::ZERO, att);
    let (rp, sp) = plain(&n, att);
    assert!(same(&r0, &rp) && s0.tilt_err_end == sp.tilt_err_end);
    // A horizontal body bias b tilts the estimate's "up" by about b / g once the accelerometer pulls it in.
    let (_, sb) = split(&n, &n, V3::new(0.5, 0.0, 0.0), att);
    let want = (0.5f32 / 9.81).atan();
    assert!(s0.tilt_err_end < 0.01 && (sb.tilt_err_end - want).abs() < 0.015, "tilt at the end: {} without, {} with (want {want})", s0.tilt_err_end, sb.tilt_err_end);
}

fn params() -> PreReleaseParams {
    PreReleaseParams {
        table: 10.0,
        pickup: 0.3,
        pickup_rate: 1.5,
        pickup_lift: 3.0,
        hold: 2.0,
        tremor_rate: 0.5,
        tremor_accel: 0.05,
        tremor_hz: 8.0,
        sway: 0.0,
        sway_hz: 1.0,
        pickup_axis: V3::new(0.3, -0.9, 0.3).normalized(),
        tremor_axis: V3::new(-0.5, 0.2, 0.84).normalized(),
        tremor_dir: V3::new(0.6, 0.6, -0.53).normalized(),
        sway_dir: V3::new(0.8, -0.6, 0.0),
    }
}
fn pre(bias: Option<V3>) -> PreReleaseOutcome {
    let wind = HandParams { duration: 0.5, swing: 1.0, wobble: 4.0, swing_dir: V3::new(0.3, -0.8, 0.5).normalized(), wobble_axis: V3::new(0.0, 0.6, 0.8) };
    let q0 = Quat { w: 0.3, x: -0.7, y: 0.5, z: 0.4 }.normalized();
    let path = level_table_path(&params(), &wind, 0.02, 1.0, q0, V3::new(3.0, -5.0, 2.5), V3::new(1.8, 0.9, 1.2));
    let imu = ImuParams { gyro_bias: V3::new(0.12, -0.14, 0.06).normalized() * 0.2, accel_noise: 0.05, accel_seed: 37 };
    let lh = LhPre { lh: LhSim { rule: FitRule::Gated, ..LhSim::placeholder() }, p_hand: V3::new(0.0, 0.0, 1.2), covered: [false; MAX_SENSORS], boot_heading: 0.0 };
    let mut d1 = [DetectTrace::new(DetectParams::default())];
    let mut d3 = [Detect3Trace::new(DetectParams::default(), TorqueParams::default(), D3_K_TOL)];
    let (g, trig) = (MahonyGains::default(), HeldTrigger::new(ThrowAccelPolicy::default()));
    match bias {
        None => prerelease_lh(&path, &imu, 0.05, 31, g, trig, PreReleaseRun::default(), &mut d1, &mut d3, &lh).0,
        Some(b) => prerelease_lh_biased(&path, &imu, 0.05, 31, g, trig, PreReleaseRun::default(), &mut d1, &mut d3, &lh, b).0,
    }
}

#[test]
fn the_accelerometer_bias_reaches_the_pre_release_estimator_and_the_calibration() {
    let (a, z) = (pre(None), pre(Some(V3::ZERO)));
    let q = |o: &PreReleaseOutcome| o.est.q();
    assert!(q(&a).w == q(&z).w && q(&a).x == q(&z).x && q(&a).y == q(&z).y && q(&a).z == q(&z).z && a.tilt_err == z.tilt_err);
    // On the level table body z is up: a vertical bias of 0.6 m/s^2 puts | |mean a| - g | past the calibration's 0.05 g.
    assert!(a.residual.is_some() && pre(Some(V3::new(0.0, 0.0, 0.6))).residual.is_none());
    assert!(pre(Some(V3::new(0.0, 0.0, 0.4))).residual.is_some());
    // A horizontal one is accepted and moves the estimate.
    let h = pre(Some(V3::new(0.4, 0.0, 0.0)));
    assert!(h.residual.is_some() && h.tilt_err != a.tilt_err, "tilt at release {} with, {} without", h.tilt_err, a.tilt_err);
}

#[test]
fn the_accelerometer_bias_reaches_the_post_release_stream_that_d3_reads() {
    let n = QuadParams::micro45();
    let s0 = State { p: V3::new(0.0, 0.0, 2.0), v: V3::new(1.0, 0.0, 2.0), q: Quat { w: 0.9, x: 0.3, y: -0.2, z: 0.1 }.normalized(), w: V3::new(3.0, -2.0, 5.0), thrust: [0.0; 4] };
    let run = |bias: Option<V3>| {
        let mut v = Vec::new();
        let rec = |a: V3, g: V3| {
            v.push((a, g));
            false
        };
        match bias {
            None => free_flight_imu(&n, &s0, 0.05, 13, V3::ZERO, V3::ZERO, 0.05, 71, 50, rec),
            Some(b) => free_flight_imu_biased(&n, &s0, 0.05, 13, V3::ZERO, V3::ZERO, 0.05, 71, 50, b, rec),
        };
        v
    };
    let (a, z, b) = (run(None), run(Some(V3::ZERO)), run(Some(V3::new(0.3, -0.2, 0.5))));
    assert_eq!(a.len(), 50);
    for k in 0..50 {
        assert!(a[k].0.x == z[k].0.x && a[k].0.y == z[k].0.y && a[k].0.z == z[k].0.z && a[k].1.x == z[k].1.x);
        let d = b[k].0 - a[k].0;
        assert!((d.x - 0.3).abs() < 1e-5 && (d.y + 0.2).abs() < 1e-5 && (d.z - 0.5).abs() < 1e-5, "sample {k}: {d:?}");
        assert!(b[k].1.x == a[k].1.x && b[k].1.y == a[k].1.y && b[k].1.z == a[k].1.z, "the gyro moved");
    }
}
