//! E9-sim-detect plumbing (session 08, new file, #23). Construction of the release ramp and the no-release paths, the
//! detector's arming inside the pre-release loop, and free flight before arming, with closed-form or still motion.
//! No PLACEHOLDER hand result (that is `bin/throw_detect`).
use murmur_core::control::GRAVITY;
use murmur_core::detect::DetectParams;
use murmur_core::estimator::{HeldTrigger, MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn params(hold: f32) -> PreReleaseParams {
    PreReleaseParams {
        table: 10.0,
        pickup: 0.3,
        pickup_rate: 1.5,
        pickup_lift: 3.0,
        hold,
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
fn release() -> (Quat, V3, V3) {
    (Quat { w: 0.3, x: -0.7, y: 0.5, z: 0.4 }.normalized(), V3::new(3.0, -5.0, 2.5), V3::new(1.8, 0.9, 1.2))
}
/// Largest quaternion component distance between each stored attitude and the previous one stepped by its rate.
fn worst_step(p: &PreReleasePath, from: usize) -> f32 {
    let mut worst = 0.0f32;
    for k in from..p.samples.len() - 1 {
        let (a, b) = (p.samples[k].q.integrate(p.samples[k].w, p.dt), p.samples[k + 1].q);
        let d = |s: f32| ((a.w - s * b.w).powi(2) + (a.x - s * b.x).powi(2) + (a.y - s * b.y).powi(2) + (a.z - s * b.z).powi(2)).sqrt();
        worst = worst.max(d(1.0).min(d(-1.0)));
    }
    worst
}
fn velocity_gain(p: &PreReleasePath, from: usize) -> V3 {
    p.samples[from..].iter().fold(V3::ZERO, |v, x| v + x.a * p.dt)
}
fn force_g(x: &HandSample) -> f32 {
    (x.a + V3::new(0.0, 0.0, GRAVITY)).norm() / GRAVITY
}

#[test]
fn release_ramp_lands_on_the_release_state_and_zero_ramp_is_the_session_06_path() {
    let (q0, w0, v0) = release();
    let base = prerelease_path(&params(2.0), &wind(), q0, w0, v0);
    let same = release_ramp_path(&params(2.0), &wind(), 0.0, q0, w0, v0);
    assert_eq!(same.samples.len(), base.samples.len());
    assert!(same.samples.iter().zip(&base.samples).all(|(a, b)| a.q == b.q && a.w == b.w && a.a == b.a));
    let p = release_ramp_path(&params(2.0), &wind(), 0.020, q0, w0, v0);
    assert_eq!(p.samples.len(), base.samples.len() + 20);
    // The forward pass from the wind-up start reaches v0 (from rest) and q0 at contact end.
    let dv = velocity_gain(&p, p.wind_start) - v0;
    assert!(dv.norm() < 1e-3, "velocity at contact end off by {dv:?}");
    let mut q = p.samples[0].q;
    for x in &p.samples {
        q = q.integrate(x.w, p.dt);
    }
    assert!(quat_angle(q, q0) < 2e-3, "attitude at contact end {} rad from q0", quat_angle(q, q0));
    assert!(worst_step(&p, p.wind_start) < 5e-5, "ramp attitude does not follow its rate");
    // The contact force falls from 1 g (the wind-up ends with zero hand acceleration) to 1/20 g on the last ramp step.
    let ramp = &p.samples[p.samples.len() - 20..];
    assert!((force_g(&ramp[0]) - 1.0).abs() < 1e-5 && (force_g(&ramp[19]) - 0.05).abs() < 1e-5);
    assert!(ramp.windows(2).all(|w| force_g(&w[1]) < force_g(&w[0])), "force does not fall monotonically");
    assert!(ramp.iter().all(|x| x.w == w0), "ramp rate is not the release spin");
}

#[test]
fn pump_fake_and_set_down_end_at_rest() {
    let (q0, w0, v0) = release();
    let p = pump_fake_path(&params(2.0), &wind(), q0, w0, v0, 1.0);
    assert_eq!(p.samples.len(), p.wind_start + 500 + 500 + 1000);
    assert!(velocity_gain(&p, p.wind_start).norm() < 1e-3, "pump fake does not brake to rest");
    let brake_start = p.wind_start + 500;
    assert!((p.samples[brake_start].w - w0).norm() < 1e-6 && p.samples[brake_start + 499].w.norm() < w0.norm() * 0.01);
    assert!(worst_step(&p, brake_start) < 5e-5, "brake attitude does not follow its rate");
    for a_d in [0.3f32, 0.9] {
        let s = set_down_path(&params(2.0), &wind(), q0, w0, v0, a_d, 0.6, 1.0);
        assert_eq!(s.samples.len(), s.wind_start + 600 + 1000);
        assert!(velocity_gain(&s, s.wind_start).norm() < 1e-3);
        let min = s.samples[s.wind_start..].iter().map(force_g).fold(f32::MAX, f32::min);
        assert!((min - (1.0 - a_d)).abs() < 1e-3, "set-down a_d {a_d}: minimum force {min} g");
    }
    let h = hold_only_path(&params(2.0), &wind(), q0, w0, v0);
    assert_eq!(h.samples.len(), h.wind_start);
}

fn imu() -> ImuParams {
    ImuParams { gyro_bias: V3::new(0.12, -0.14, 0.06).normalized() * 0.2, accel_noise: 0.05, accel_seed: 37 }
}
fn trig() -> HeldTrigger {
    HeldTrigger::new(ThrowAccelPolicy::default())
}

#[test]
fn detector_is_armed_from_held_mode_and_does_not_change_the_estimator() {
    let (q0, w0, v0) = release();
    let p = release_ramp_path(&params(2.0), &wind(), 0.020, q0, w0, v0);
    let g = MahonyGains::default();
    let plain = prerelease_phase(&p, &imu(), 0.05, 31, g, trig(), PreReleaseRun::default());
    let mut d = [DetectTrace::new(DetectParams::default())];
    let with = prerelease_detect(&p, &imu(), 0.05, 31, g, trig(), PreReleaseRun::default(), &mut d);
    let (a, b) = (plain.est.q(), with.est.q());
    assert_eq!((a.w, a.x, a.y, a.z), (b.w, b.x, b.y, b.z));
    assert_eq!(plain.tilt_err, with.tilt_err);
    // A path that is still on the table for 10 s and then falls: armed from the table end, fires 100 samples later.
    let still = |a: V3| HandSample { q: q0, w: V3::ZERO, a };
    let mut fall = PreReleasePath { samples: vec![still(V3::ZERO); 10_000], dt: 0.001, q_release: q0, table_end: 10_000, hold: 10_000..10_000, wind_start: 10_000 };
    fall.samples.extend(vec![still(V3::new(0.0, 0.0, -GRAVITY)); 300]);
    let mut d = [DetectTrace::new(DetectParams::default())];
    let r = prerelease_detect(&fall, &imu(), 0.05, 31, g, trig(), PreReleaseRun::default(), &mut d);
    assert!(r.residual.is_some(), "calibration refused on a still table");
    assert_eq!(d[0].fired_at, Some(10_099));
    assert_eq!(d[0].max_run, 100, "the near-miss record misses the run");
    // The same fall with no table time: the calibration never runs, held mode never starts, nothing fires.
    let mut nohold = fall;
    nohold.table_end = 0;
    let mut d = [DetectTrace::new(DetectParams::default())];
    prerelease_detect(&nohold, &imu(), 0.05, 31, g, trig(), PreReleaseRun::default(), &mut d);
    assert_eq!(d[0].fired_at, None);
    assert_eq!(d[0].max_run, 0);
}

#[test]
fn free_flight_fires_100_samples_after_release_and_continues_a_run_already_started() {
    let qp = QuadParams::micro45();
    let (q0, w0, v0) = release();
    let s0 = State { p: V3::new(0.0, 0.0, 2.0), v: v0, q: q0, w: w0, thrust: [0.0; 4] };
    let mut d = DetectTrace::new(DetectParams::default());
    assert_eq!(detect_after_release(&qp, &s0, &mut d, 0.05, 13, 1000), Some(99));
    // Six sub-threshold samples already counted (the end of a release ramp): fires six samples sooner.
    let mut d = DetectTrace::new(DetectParams::default());
    for _ in 0..6 {
        d.det.update(true, V3::ZERO);
    }
    assert_eq!(detect_after_release(&qp, &s0, &mut d, 0.05, 13, 1000), Some(93));
    // With a threshold no reading can be below (negative), it never fires.
    let mut d = DetectTrace::new(DetectParams { max_accel: -1.0, samples: 100 });
    assert_eq!(detect_after_release(&qp, &s0, &mut d, 0.05, 13, 1000), None);
}
