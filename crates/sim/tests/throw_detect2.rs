//! E9-sim-detect2 plumbing (session 09, new file, #23): D2's gyro before and after release, the free-flight IMU with a
//! lever arm, the late spin-up path. Closed-form or still motion; no PLACEHOLDER hand result (that is `bin/throw_detect2`).
use murmur_core::control::GRAVITY;
use murmur_core::detect::{torque_free_step, DetectParams, TorqueParams};
use murmur_core::estimator::{HeldTrigger, MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn release() -> (Quat, V3, V3) {
    (Quat { w: 0.3, x: -0.7, y: 0.5, z: 0.4 }.normalized(), V3::new(3.0, -5.0, 2.5), V3::new(1.8, 0.9, 1.2))
}
fn released() -> State {
    let (q, w, v) = release();
    State { p: V3::new(0.0, 0.0, 2.0), v, q, w, thrust: [0.0; 4] }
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
fn wind() -> HandParams {
    HandParams { duration: 0.5, swing: 1.0, wobble: 4.0, swing_dir: V3::new(0.3, -0.8, 0.5).normalized(), wobble_axis: V3::new(0.0, 0.6, 0.8) }
}

#[test]
fn the_plant_with_motors_off_is_exactly_the_detectors_torque_free_step() {
    let qp = QuadParams::micro45();
    let mut s = released();
    for _ in 0..500 {
        let want = torque_free_step(s.w, qp.af.inertia, 0.001);
        plant_step(&qp, &mut s, &[0.0; 4], V3::ZERO, 0.001);
        assert_eq!((s.w.x, s.w.y, s.w.z), (want.x, want.y, want.z));
    }
}

#[test]
fn free_flight_imu_at_the_centre_is_session_08s_stream_and_d2_fires_100_samples_after_release() {
    let qp = QuadParams::micro45();
    let s0 = released();
    // D1 through the new function, lever 0, sees exactly detect_after_release's accelerometer stream.
    for seed in [13u64, 5, 99] {
        let mut a = DetectTrace::new(DetectParams::default());
        let old = detect_after_release(&qp, &s0, &mut a, 0.05, seed, 1000);
        let mut b = DetectTrace::new(DetectParams::default());
        let new = free_flight_imu(&qp, &s0, 0.05, seed, V3::ZERO, V3::ZERO, 0.05, 71, 1000, |acc, _| b.det.update(true, acc));
        assert_eq!(old, new);
    }
    // The accelerometer stream is bit-identical whatever the gyro noise or its seed (the gyro has its own Rng), and the
    // gyro noise is exactly Rng(gyro_seed)'s triplets: changing the gyro must not move a D1 row.
    let stream = |gn: f32, gs: u64| {
        let mut out = Vec::new();
        free_flight_imu(&qp, &s0, 0.05, 13, V3::ZERO, V3::ZERO, gn, gs, 300, |a, g| { out.push((a, g)); false });
        out
    };
    let (quiet, noisy, other) = (stream(0.0, 71), stream(0.05, 71), stream(0.05, 72));
    let mut grng = Rng::new(71);
    for k in 0..300 {
        assert!(quiet[k].0 == noisy[k].0 && noisy[k].0 == other[k].0, "accel sample {k} moved with the gyro noise");
        let n = V3::new(grng.gauss(), grng.gauss(), grng.gauss()) * 0.05;
        assert!((noisy[k].1 - quiet[k].1 - n).norm() < 1e-6, "gyro noise at {k} is not Rng(71)'s");
    }
    assert!((0..300).any(|k| noisy[k].1 != other[k].1), "gyro seed 72 gave seed 71's noise");
    // D2 with the plant's inertia fires on sample 99 (100 ms); with an isotropic inertia it never does: the gyro reaches it.
    let mut d = Detect2Trace::new(DetectParams::default(), TorqueParams::default());
    let resid = V3::new(0.003, -0.002, 0.004);
    assert_eq!(free_flight_imu(&qp, &s0, 0.05, 13, V3::ZERO, resid, 0.05, 71, 1000, |a, g| d.det.update(true, a, g)), Some(99));
    let iso = TorqueParams { inertia: V3::new(2.4e-5, 2.4e-5, 2.4e-5), ..TorqueParams::default() };
    let mut d = Detect2Trace::new(DetectParams::default(), iso);
    assert_eq!(free_flight_imu(&qp, &s0, 0.05, 13, V3::ZERO, resid, 0.05, 71, 1000, |a, g| d.det.update(true, a, g)), None);
}

#[test]
fn the_lever_arm_adds_exactly_the_rigid_body_terms() {
    let qp = QuadParams::micro45();
    let s0 = released();
    let r = V3::new(0.01, -0.02, 0.005);
    let (mut at0, mut atr) = (Vec::new(), Vec::new());
    free_flight_imu(&qp, &s0, 0.0, 13, V3::ZERO, V3::ZERO, 0.0, 71, 50, |a, _| { at0.push(a); false });
    let mut gyros = Vec::new();
    free_flight_imu(&qp, &s0, 0.0, 13, r, V3::ZERO, 0.0, 71, 50, |a, g| { atr.push(a); gyros.push(g); false });
    let mut s = released();
    for k in 0..50 {
        let wd = (torque_free_step(s.w, qp.af.inertia, 0.001) - s.w) * 1000.0;
        let want = wd.cross(r) + s.w.cross(s.w.cross(r));
        let got = atr[k] - at0[k];
        assert!((got - want).norm() < 1e-4, "sample {k}: {got:?} vs {want:?}");
        assert_eq!((gyros[k].x, gyros[k].y, gyros[k].z), (s.w.x, s.w.y, s.w.z));
        plant_step(&qp, &mut s, &[0.0; 4], V3::ZERO, 0.001);
    }
    // Size, with r perpendicular to w (w x r has no part along w): |w|^2 |r| = 40.25 x 0.0233 = 0.94 m/s^2, and w' x r is
    // about 0 here. Well inside D1's 2.94.
    let rp = V3::new(0.02, 0.012, 0.0);
    let mut first = Vec::new();
    free_flight_imu(&qp, &s0, 0.0, 13, rp, V3::ZERO, 0.0, 71, 1, |a, _| { first.push(a); false });
    let size = (first[0] - at0[0]).norm();
    assert!(size > 0.85 && size < 1.05, "lever-arm term {size} m/s^2");
    // The gyro after release is rate + bias + white noise from its own seed.
    let b = V3::new(0.004, -0.003, 0.002);
    let mut s = released();
    let (mut n, mut sq) = (0usize, 0.0f32);
    free_flight_imu(&qp, &s0, 0.05, 13, V3::ZERO, b, 0.0, 71, 200, |_, g| {
        assert!((g - b - s.w).norm() < 1e-6, "gyro {g:?} vs rate {:?} + bias", s.w);
        plant_step(&qp, &mut s, &[0.0; 4], V3::ZERO, 0.001);
        false
    });
    let mut s = released();
    free_flight_imu(&qp, &s0, 0.05, 13, V3::ZERO, b, 0.05, 71, 2000, |_, g| {
        let e = g - b - s.w;
        sq += e.dot(e);
        n += 3;
        plant_step(&qp, &mut s, &[0.0; 4], V3::ZERO, 0.001);
        false
    });
    let sd = (sq / n as f32).sqrt();
    assert!((sd - 0.05).abs() < 0.004, "gyro noise sd {sd}");
}

/// 10 s still on the table, then 300 samples with no contact force at constant rate `c` (attitude integrated forward).
fn fall_path(c: V3) -> PreReleasePath {
    let (q0, _, _) = release();
    let mut p = PreReleasePath { samples: vec![HandSample { q: q0, w: V3::ZERO, a: V3::ZERO }; 10_000], dt: 0.001, q_release: q0, table_end: 10_000, hold: 10_000..10_000, wind_start: 10_000 };
    append_forward(&mut p, q0, 300, |_, _| (c, V3::new(0.0, 0.0, -GRAVITY)));
    p
}

#[test]
fn d2_gets_the_bias_corrected_gyro_before_release() {
    let g = MahonyGains::default();
    let trig = || HeldTrigger::new(ThrowAccelPolicy::default());
    let bias = V3::new(0.12, -0.14, 0.06).normalized() * 0.2;
    let imu = ImuParams { gyro_bias: bias, accel_noise: 0.0, accel_seed: 37 };
    // No noise: the calibration removes the bias exactly. A constant spin in the body xy plane is torque-free for this
    // axisymmetric inertia, so the corrected gyro gives zero residual. The raw gyro (spin + bias) has a z part, so it
    // predicts a precession that never comes: 0.67 x 5 x 0.06 rad/s^2, 0.02 rad/s by 100 ms, over a 0.01 threshold.
    let tight = TorqueParams { max_residual: 0.01, ..TorqueParams::default() };
    let path = fall_path(V3::new(5.0, 0.0, 0.0));
    let mut d = [Detect2Trace::new(DetectParams::default(), tight)];
    let r = prerelease_detect2(&path, &imu, 0.0, 31, g, trig(), PreReleaseRun::default(), &mut [], &mut d);
    assert!(r.residual.is_some(), "calibration refused on a still table");
    assert_eq!(d[0].fired_at, Some(10_099));
    // The same detector fed the raw gyro by hand (what D2 must not get): it never reaches 100.
    let mut raw = murmur_core::detect::TorqueFreeDetector::new(DetectParams::default(), tight);
    let fired = path.samples[10_000..].iter().any(|x| raw.update(true, V3::ZERO, x.w + bias));
    assert!(!fired, "the raw gyro passes the tight check, so this test cannot tell them apart");
    // With noise and the registered threshold, D2 fires with D1 on the fall, and both stay quiet with no table time.
    let imu = ImuParams { accel_noise: 0.05, ..imu };
    let (mut d1, mut d2) = ([DetectTrace::new(DetectParams::default())], [Detect2Trace::new(DetectParams::default(), TorqueParams::default())]);
    prerelease_detect2(&path, &imu, 0.05, 31, g, trig(), PreReleaseRun::default(), &mut d1, &mut d2);
    assert_eq!((d1[0].fired_at, d2[0].fired_at, d2[0].max_run), (Some(10_099), Some(10_099), 100));
    let mut nohold = fall_path(V3::new(5.0, 0.0, 0.0));
    nohold.table_end = 0;
    let mut d2 = [Detect2Trace::new(DetectParams::default(), TorqueParams::default())];
    prerelease_detect2(&nohold, &imu, 0.05, 31, g, trig(), PreReleaseRun::default(), &mut [], &mut d2);
    assert_eq!((d2[0].fired_at, d2[0].max_run), (None, 0));
}

#[test]
fn late_spin_up_lands_on_the_release_state_with_no_rate_before_tau_08_and_the_same_accelerations() {
    let (q0, w0, v0) = release();
    let still = HandParams { wobble: 0.0, ..wind() };
    let base = prerelease_path(&params(), &still, q0, w0, v0);
    let late = late_spin_path(&params(), &still, q0, w0, v0, 0.2);
    assert_eq!(late.samples.len(), base.samples.len());
    assert!(late.q_release == q0 && base.q_release == q0, "q_release is not the release attitude");
    assert!(late.samples.iter().zip(&base.samples).all(|(a, b)| a.a == b.a), "accelerations differ");
    let n = late.samples.len() - late.wind_start;
    for (k, x) in late.samples[late.wind_start..].iter().enumerate() {
        if (k as f32) < 0.8 * n as f32 {
            assert_eq!(x.w.norm(), 0.0, "rate before tau 0.8 at wind-up step {k}");
        }
    }
    let mut q = late.samples[0].q;
    for x in &late.samples {
        q = q.integrate(x.w, late.dt);
    }
    assert!(quat_angle(q, q0) < 2e-3, "attitude at release {} rad from q0", quat_angle(q, q0));
    let last = late.samples.last().unwrap().w;
    assert!((last - w0).norm() < 0.05 * w0.norm(), "rate at release {last:?} vs {w0:?}");
    // frac 1 with no wobble is the linear spin-up over the whole wind-up: the session 05 path.
    let full = late_spin_path(&params(), &still, q0, w0, v0, 1.0);
    // Compared by component: quat_angle's f32 acos cannot resolve below about 7e-4 rad.
    let same_q = |a: Quat, b: Quat| (a.w - b.w).abs().max((a.x - b.x).abs()).max((a.y - b.y).abs()).max((a.z - b.z).abs()) < 1e-6;
    assert!(full.samples.iter().zip(&base.samples).all(|(a, b)| (a.w - b.w).norm() < 1e-6 && same_q(a.q, b.q)));
}
