//! Pre-release path and IMU-only held-mode trigger mechanics in sim (session 06, new file, E9-sim-trigger, #19).
//! These check construction and mechanism with still or closed-form motion, not any PLACEHOLDER hand result
//! (that is `bin/held_trigger`).
use murmur_core::control::GRAVITY;
use murmur_core::estimator::{HeldTrigger, MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn still_params(hold: f32) -> PreReleaseParams {
    PreReleaseParams {
        table: 10.0,
        pickup: 0.3,
        pickup_rate: 0.0,
        pickup_lift: 0.0,
        hold,
        tremor_rate: 0.0,
        tremor_accel: 0.0,
        tremor_hz: 8.0,
        sway: 0.0,
        sway_hz: 1.0,
        pickup_axis: V3::new(1.0, 0.0, 0.0),
        tremor_axis: V3::new(0.0, 1.0, 0.0),
        tremor_dir: V3::new(1.0, 0.0, 0.0),
        sway_dir: V3::new(0.0, 1.0, 0.0),
    }
}
fn moving_params(hold: f32) -> PreReleaseParams {
    PreReleaseParams {
        pickup_rate: 1.5,
        pickup_lift: 3.0,
        tremor_rate: 0.5,
        tremor_accel: 0.05,
        sway: 0.15,
        pickup_axis: V3::new(0.3, -0.9, 0.3).normalized(),
        tremor_axis: V3::new(-0.5, 0.2, 0.84).normalized(),
        tremor_dir: V3::new(0.6, 0.6, -0.53).normalized(),
        sway_dir: V3::new(0.8, -0.6, 0.0),
        ..still_params(hold)
    }
}
fn still_wind() -> HandParams {
    HandParams { duration: 0.5, swing: 0.0, wobble: 0.0, swing_dir: V3::new(1.0, 0.0, 0.0), wobble_axis: V3::new(0.0, 0.0, 1.0) }
}
fn imu(b: V3) -> ImuParams {
    ImuParams { gyro_bias: b, accel_noise: 0.05, accel_seed: 37 }
}
fn run(path: &PreReleasePath, b: V3, r: PreReleaseRun) -> PreReleaseOutcome {
    prerelease_phase(path, &imu(b), 0.05, 31, MahonyGains::default(), HeldTrigger::new(ThrowAccelPolicy::default()), r)
}
fn b02() -> V3 {
    V3::new(0.12, -0.14, 0.06).normalized() * 0.2
}

#[test]
fn phases_stitch_and_the_forward_pass_lands_on_the_release_state() {
    // Fails on a jump at a phase boundary (nonzero rate where phases meet), a wrong phase length, or a backward
    // integration error anywhere in the 10-40 s path.
    let q0 = Quat { w: 0.3, x: -0.7, y: 0.5, z: 0.4 }.normalized();
    let (w0, v0) = (V3::new(3.0, -5.0, 2.5), V3::new(1.8, 0.9, 1.2));
    let wind = HandParams { duration: 0.5, swing: 1.0, wobble: 4.0, swing_dir: V3::new(0.3, -0.8, 0.5).normalized(), wobble_axis: V3::new(0.0, 0.6, 0.8) };
    for hold in [0.0, 2.0] {
        let p = prerelease_path(&moving_params(hold), &wind, q0, w0, v0);
        assert_eq!(p.table_end, 10_000);
        assert_eq!(p.hold, 10_300..10_300 + (hold * 1000.0) as usize);
        assert_eq!(p.wind_start, p.hold.end);
        assert_eq!(p.samples.len(), p.wind_start + 500);
        assert!(p.samples[..p.table_end].iter().all(|x| x.w == V3::ZERO && x.a == V3::ZERO), "table not still");
        for k in [p.table_end, p.hold.start, p.wind_start] {
            assert!(p.samples[k].w.norm() < 1e-4, "rate {:?} at boundary {k}", p.samples[k].w);
        }
        let mut q = p.samples[0].q;
        for x in &p.samples {
            q = q.integrate(x.w, p.dt);
        }
        assert!(quat_angle(q, q0) < 2e-3, "T_h={hold}: forward pass ends {} rad from q0", quat_angle(q, q0));
        assert!(quat_angle(p.samples[p.hold.start].q, p.samples[p.wind_start].q) < 0.01, "hold has net rotation");
        // Every step: the stored attitude follows the stored rate (probe S2, a hold sign flip over whole tremor cycles,
        // survived the endpoint checks above).
        // Component distance, not `quat_angle`: f32 acos cannot resolve angles below about 7e-4 rad. A rate sign error
        // shows as about 2 |w| dt (1e-3 at the tremor peak); the backward/forward round trip is O((|w| dt)^2).
        let mut worst = 0.0f32;
        for k in 0..p.samples.len() - 1 {
            let (a, b) = (p.samples[k].q.integrate(p.samples[k].w, p.dt), p.samples[k + 1].q);
            let d = |s: f32| {
                let (w, x, y, z) = (a.w - s * b.w, a.x - s * b.x, a.y - s * b.y, a.z - s * b.z);
                (w * w + x * x + y * y + z * z).sqrt()
            };
            worst = worst.max(d(1.0).min(d(-1.0)));
        }
        assert!(worst < 5e-5, "T_h={hold}: attitude and rate disagree by up to {worst} (quaternion components)");
        // The pick-up lifts and the hold sways (probes S8, S9 survived without these).
        let pick = &p.samples[p.table_end..p.hold.start];
        let lift = pick.iter().map(|x| x.a.z).fold(0.0, f32::max);
        assert!((lift - 3.0).abs() < 0.01 && pick.iter().all(|x| x.a.x == 0.0 && x.a.y == 0.0), "pick-up lift {lift}");
        if hold > 0.0 {
            let peak = p.samples[p.hold.clone()].iter().map(|x| x.a.norm()).fold(0.0, f32::max) / GRAVITY;
            assert!(peak > 0.15 && peak < 0.21, "hold peak {peak} g (tremor 0.05 + sway 0.15)");
        }
        assert!(quat_angle(p.samples[p.table_end].q, p.samples[p.hold.start].q) > 0.1, "pick-up does not turn");
    }
}

#[test]
fn the_bias_is_removed_once() {
    // A still drone with 0.2 rad/s of true bias, calibrated, then straight to release. Fails if the estimator keeps its
    // learned bias estimate at entry (the bias is removed twice and the estimate drifts about 0.07 rad by release),
    // or if the calibrated bias is not subtracted.
    let p = prerelease_path(&still_params(0.0), &still_wind(), Quat::IDENTITY, V3::ZERO, V3::ZERO);
    let o = run(&p, b02(), PreReleaseRun::default());
    let r = o.residual.expect("still table: calibration accepted");
    assert!(r.norm() < 0.01, "residual {r:?}");
    assert!(o.entry_err < 0.01, "entry error {}", o.entry_err);
    assert!(o.tilt_err < 0.02, "release error {}", o.tilt_err);
}

#[test]
fn the_spec_residual_is_exact_and_a_short_table_never_enters() {
    // Fails if the residual override is applied with the wrong sign, or if an incomplete calibration starts held mode.
    let p = prerelease_path(&still_params(0.0), &still_wind(), Quat::IDENTITY, V3::ZERO, V3::ZERO);
    let r = V3::new(0.03, -0.04, 0.0);
    let o = run(&p, b02(), PreReleaseRun { residual: Some(r), ..Default::default() });
    assert!((o.residual.unwrap() - r).norm() < 1e-6, "{:?}", o.residual);
    let short = prerelease_path(&PreReleaseParams { table: 0.5, ..still_params(0.0) }, &still_wind(), Quat::IDENTITY, V3::ZERO, V3::ZERO);
    let o = run(&short, b02(), PreReleaseRun::default());
    assert!(o.residual.is_none() && o.entry_err.is_nan(), "entered on an incomplete window");
}

#[test]
fn a_late_trigger_lets_the_gate_integrate_the_first_part_of_the_push() {
    // Level, still, then a 0.5 s push to 2 m/s horizontal. Fails if `late` is ignored (late = T1) or if T1 does not hold
    // from calibration (it would integrate the push like the gate).
    let p = prerelease_path(&still_params(2.0), &still_wind(), Quat::IDENTITY, V3::ZERO, V3::new(2.0, 0.0, 0.0));
    let t1 = run(&p, V3::ZERO, PreReleaseRun::default());
    let half = run(&p, V3::ZERO, PreReleaseRun { late: Some(0.5), ..Default::default() });
    let never = run(&p, V3::ZERO, PreReleaseRun { late: Some(1.0), ..Default::default() });
    assert!(t1.tilt_err < 0.03, "T1 {}", t1.tilt_err);
    assert!(half.tilt_err > t1.tilt_err + 0.03, "late 0.5 {} vs T1 {}", half.tilt_err, t1.tilt_err);
    assert!(never.tilt_err > 0.15, "gate through the wind-up {}", never.tilt_err);
}

#[test]
fn an_estimate_off_by_more_than_the_gate_locks_out() {
    // Still hold of 10 s after an entry error e0. Below the 0.10 rad innovation limit the still reading is admitted and
    // the estimate converges; above it the correct reading is rejected forever. Fails if `off` is not applied or if
    // held mode admits a reading 0.2 rad from the estimate.
    let p = prerelease_path(&still_params(10.0), &still_wind(), Quat::IDENTITY, V3::ZERO, V3::ZERO);
    let axis = V3::new(0.6, 0.8, 0.0);
    let small = run(&p, V3::ZERO, PreReleaseRun { off: Some((axis, 0.05)), ..Default::default() });
    let big = run(&p, V3::ZERO, PreReleaseRun { off: Some((axis, 0.20)), ..Default::default() });
    assert!((small.entry_err - 0.05).abs() < 0.005 && (big.entry_err - 0.20).abs() < 0.005, "{} {}", small.entry_err, big.entry_err);
    assert!(small.tilt_err < 0.01, "0.05 rad entry did not converge: {}", small.tilt_err);
    assert!(big.tilt_err > 0.18 && big.hold_admit < 0.01, "0.20 rad entry: {} admitted {}", big.tilt_err, big.hold_admit);
}

#[test]
fn a_gyro_only_hold_drifts_at_the_residual() {
    // Level and still, residual 0.05 rad/s about body x: 10 s with no accelerometer drifts 0.5 rad, and the held
    // wind-up cannot pull it back. With the accelerometer, the same hold stays level. Fails if `hold_gyro_only` is
    // ignored or the residual is not what the flight-side gyro sees.
    let p = prerelease_path(&still_params(10.0), &still_wind(), Quat::IDENTITY, V3::ZERO, V3::ZERO);
    let r = Some(V3::new(0.05, 0.0, 0.0));
    let blind = run(&p, b02(), PreReleaseRun { residual: r, hold_gyro_only: true, ..Default::default() });
    let seeing = run(&p, b02(), PreReleaseRun { residual: r, ..Default::default() });
    assert!(blind.hold_admit == 0.0 && (blind.tilt_err - 0.5).abs() < 0.05, "blind {} {}", blind.tilt_err, blind.hold_admit);
    assert!(seeing.hold_admit > 0.99 && seeing.tilt_err < 0.03, "seeing {} {}", seeing.tilt_err, seeing.hold_admit);
}

#[test]
fn heading_alignment_removes_only_the_twist_about_vertical() {
    // Diagnostic helper (unregistered). Fails if the aligned state keeps a heading error, changes the tilt error, or
    // reports the wrong heading angle.
    let q = Quat { w: 0.3, x: -0.7, y: 0.5, z: 0.4 }.normalized();
    let yaw = Quat { w: (0.6f32).cos(), x: 0.0, y: 0.0, z: (0.6f32).sin() }; // 1.2 rad about world z
    let est = tilt_error(V3::new(0.6, 0.8, 0.0), 0.1).hamilton(yaw.hamilton(q));
    let s = State { p: V3::new(0.0, 0.0, 2.0), v: V3::new(1.0, 2.0, 0.5), q, w: V3::new(1.0, 0.0, 0.0), thrust: [0.0; 4] };
    let (a, ang) = heading_aligned(&s, est);
    assert!((ang - 1.2).abs() < 0.01, "heading removed {ang}");
    let up = V3::new(0.0, 0.0, 1.0);
    let tilt = |x: Quat, y: Quat| x.rotate_inv(up).dot(y.rotate_inv(up)).clamp(-1.0, 1.0).acos();
    assert!((tilt(est, a.q) - tilt(est, q)).abs() < 2e-3, "tilt error changed");
    assert!(quat_angle(est, a.q) < 0.1 + 2e-3, "heading left: {}", quat_angle(est, a.q));
    assert!((a.v.norm() - s.v.norm()).abs() < 1e-5 && (a.v.z - s.v.z).abs() < 1e-5 && a.p.z == 2.0);
}
