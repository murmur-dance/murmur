//! E9-sim-detect3 plumbing (session 10, new file, #25): D3 before and after release, and the asymmetric plant used by the
//! plant-asymmetry stress row. Closed-form or still motion; no PLACEHOLDER hand result (that is `bin/throw_detect3`).
use murmur_core::control::GRAVITY;
use murmur_core::detect::{DetectParams, TorqueParams, D3_K_TOL};
use murmur_core::estimator::{HeldTrigger, MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

fn q0() -> Quat {
    Quat { w: 0.3, x: -0.7, y: 0.5, z: 0.4 }.normalized()
}
/// A fast tumble at release: |w_xy| |w_z| = 28, so a 20% Izz error costs D2 its run.
fn released_fast() -> State {
    State { p: V3::new(0.0, 0.0, 2.0), v: V3::new(1.8, 0.9, 1.2), q: q0(), w: V3::new(4.0, -3.0, 5.6), thrust: [0.0; 4] }
}
fn izz(s: f32) -> TorqueParams {
    let t = TorqueParams::default();
    TorqueParams { inertia: V3::new(t.inertia.x, t.inertia.y, t.inertia.z * s), ..t }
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

#[test]
fn before_release_d3_with_no_band_is_d2_and_both_get_the_same_gyro() {
    let g = MahonyGains::default();
    let trig = || HeldTrigger::new(ThrowAccelPolicy::default());
    let imu = ImuParams { gyro_bias: V3::new(0.12, -0.14, 0.06).normalized() * 0.2, accel_noise: 0.05, accel_seed: 37 };
    // A swing that holds the drone near 0 g (A 1 g, vertical), with and without wobble, through the registered pre-release.
    for wobble in [0.0f32, 4.0] {
        let wind = HandParams { duration: 0.5, swing: 1.0, wobble, swing_dir: V3::new(0.0, 0.0, -1.0), wobble_axis: V3::new(0.0, 0.6, 0.8) };
        let path = release_ramp_path(&params(), &wind, 0.0, q0(), V3::new(3.0, -5.0, 2.5), V3::new(0.0, 0.0, -1.0));
        let mut d1 = [DetectTrace::new(DetectParams::default())];
        let mut d2 = [Detect2Trace::new(DetectParams::default(), TorqueParams::default())];
        let mut d3 = [Detect3Trace::new(DetectParams::default(), TorqueParams::default(), 0.0), Detect3Trace::new(DetectParams::default(), TorqueParams::default(), D3_K_TOL)];
        prerelease_detect3(&path, &imu, 0.05, 31, g, trig(), PreReleaseRun::default(), &mut d1, &mut d2, &mut d3);
        assert!(d1[0].max_run >= 100, "wobble {wobble}: the swing does not fool D1 ({}), so this test shows nothing", d1[0].max_run);
        assert_eq!((d3[0].fired_at, d3[0].max_run), (d2[0].fired_at, d2[0].max_run), "wobble {wobble}");
        assert!(d3[1].max_run >= d2[0].max_run && d3[1].max_run <= d1[0].max_run, "wobble {wobble}: D3 {}", d3[1].max_run);
        // prerelease_detect2 is unchanged by the new slice.
        let mut d2b = [Detect2Trace::new(DetectParams::default(), TorqueParams::default())];
        prerelease_detect2(&path, &imu, 0.05, 31, g, trig(), PreReleaseRun::default(), &mut [], &mut d2b);
        assert_eq!((d2b[0].fired_at, d2b[0].max_run), (d2[0].fired_at, d2[0].max_run));
    }
}

#[test]
fn after_release_a_20_percent_izz_error_costs_d2_and_not_d3() {
    let qp = QuadParams::micro45();
    let s0 = released_fast();
    let resid = V3::new(0.003, -0.002, 0.004);
    let run = |f: &mut dyn FnMut(V3, V3) -> bool| free_flight_imu(&qp, &s0, 0.05, 13, V3::ZERO, resid, 0.05, 71, 1000, f);
    for s in [0.8f32, 0.9, 1.0, 1.1, 1.2] {
        let mut d = Detect3Trace::new(DetectParams::default(), izz(s), D3_K_TOL);
        assert_eq!(run(&mut |a, g| d.det.update(true, a, g)), Some(99), "D3 at s {s}");
    }
    let mut d = Detect2Trace::new(DetectParams::default(), TorqueParams::default());
    assert_eq!(run(&mut |a, g| d.det.update(true, a, g)), Some(99), "D2 at s 1");
    for s in [0.8f32, 1.2] {
        let mut d = Detect2Trace::new(DetectParams::default(), izz(s));
        assert_eq!(run(&mut |a, g| d.det.update(true, a, g)), None, "D2 at s {s}");
    }
}

#[test]
fn the_asymmetric_plant_moves_w_z_and_the_axisymmetric_one_does_not() {
    let mut asym = QuadParams::micro45();
    asym.af.inertia = V3::new(asym.af.inertia.x * 1.1, asym.af.inertia.y, asym.af.inertia.z);
    let s0 = released_fast();
    for (qp, moves) in [(QuadParams::micro45(), false), (asym, true)] {
        let mut wz = Vec::new();
        free_flight_imu(&qp, &s0, 0.0, 13, V3::ZERO, V3::ZERO, 0.0, 71, 100, |_, g| { wz.push(g.z); false });
        let drift = wz.iter().map(|z| (z - s0.w.z).abs()).fold(0.0f32, f32::max);
        // Axisymmetric: w_z constant. Ixx x 1.1: w_z' = (Ixx - Iyy) / Izz w_x w_y = 0.06 x (-12) rad/s^2, 0.07 rad/s in 0.1 s.
        if moves {
            assert!(drift > 0.03 && drift < 0.2, "asymmetric w_z drift {drift}");
        } else {
            assert!(drift < 1e-4, "axisymmetric w_z drift {drift}");
        }
    }
}

#[test]
fn d3_is_armed_only_in_held_mode_before_release() {
    // 300 samples with no contact force and a constant spin. With 10 s on the table first, the calibration arms D2 and
    // D3 and both fire on the fall. With no table time the trigger never reaches held mode, and neither may start a run.
    let g = MahonyGains::default();
    let trig = || HeldTrigger::new(ThrowAccelPolicy::default());
    let imu = ImuParams { gyro_bias: V3::new(0.12, -0.14, 0.06).normalized() * 0.2, accel_noise: 0.05, accel_seed: 37 };
    for table in [10_000usize, 0] {
        let q = q0();
        let mut p = PreReleasePath { samples: vec![HandSample { q, w: V3::ZERO, a: V3::ZERO }; 10_000], dt: 0.001, q_release: q, table_end: table, hold: 10_000..10_000, wind_start: 10_000 };
        append_forward(&mut p, q, 300, |_, _| (V3::new(5.0, 0.0, 0.0), V3::new(0.0, 0.0, -GRAVITY)));
        let mut d2 = [Detect2Trace::new(DetectParams::default(), TorqueParams::default())];
        let mut d3 = [Detect3Trace::new(DetectParams::default(), TorqueParams::default(), D3_K_TOL)];
        prerelease_detect3(&p, &imu, 0.05, 31, g, trig(), PreReleaseRun::default(), &mut [], &mut d2, &mut d3);
        let want = if table > 0 { (Some(10_099), 100) } else { (None, 0) };
        assert_eq!((d2[0].fired_at, d2[0].max_run), want, "D2, table {table}");
        assert_eq!((d3[0].fired_at, d3[0].max_run), want, "D3, table {table}");
    }
}
