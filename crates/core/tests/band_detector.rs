//! E9-sim-detect3 (session 10, new file, #25): D3's precession-rate band. No hand model, no flight.
use murmur_core::control::GRAVITY;
use murmur_core::detect::{
    arc_residual, torque_free_step, DetectParams, ReleaseDetector, TorqueBandDetector, TorqueFreeDetector, TorqueParams, D3_K_TOL,
};
use murmur_core::math::V3;

fn zero_g() -> V3 {
    V3::new(0.01, -0.02, 0.03)
}
fn one_g() -> V3 {
    V3::new(0.0, 0.0, GRAVITY)
}
fn d3() -> TorqueBandDetector {
    TorqueBandDetector::new(DetectParams::default(), TorqueParams::default(), D3_K_TOL)
}
fn d2() -> TorqueFreeDetector {
    TorqueFreeDetector::new(DetectParams::default(), TorqueParams::default())
}
fn rot_z(v: V3, th: f32) -> V3 {
    let (s, c) = (th.sin(), th.cos());
    V3::new(c * v.x - s * v.y, s * v.x + c * v.y, v.z)
}
/// micro45 with its Izz scaled: the "true" airframe when the detector keeps the nominal inertia.
fn inertia_izz(s: f32) -> V3 {
    let j = TorqueParams::default().inertia;
    V3::new(j.x, j.y, j.z * s)
}

#[test]
fn defaults_are_the_registered_d3() {
    assert_eq!(D3_K_TOL, 0.35);
    let d = d3();
    assert_eq!((d.k_tol, d.tq.max_residual, d.mag.samples), (0.35, 0.5, 100));
    let j = d.tq.inertia;
    assert_eq!((j.x, j.y, j.z), (2.4e-5, 2.4e-5, 4.0e-5));
}

#[test]
fn the_arc_residual_is_exact_inside_the_band_and_measures_the_overshoot_outside_it_both_ways() {
    let p = V3::new(3.0, -4.0, 2.0);
    // theta_max 0: bit for bit |g - p|.
    for g in [V3::new(3.1, -3.7, 2.2), V3::new(-1.0, 0.5, 0.0), V3::ZERO, p] {
        assert_eq!(arc_residual(g, p, 0.0), (g - p).norm());
    }
    for sign in [1.0f32, -1.0] {
        // Inside the band: a pure turn about z costs nothing; only the change in z and |xy| remains.
        let g = rot_z(p, sign * 0.2) + V3::new(0.0, 0.0, 0.1);
        assert!((arc_residual(g, p, 0.3) - 0.1).abs() < 1e-5, "inside, sign {sign}");
        // Outside: a 0.5 rad turn with a 0.3 rad band leaves a 0.2 rad chord of the |p_xy| = 5 circle.
        let g = rot_z(p, sign * 0.5);
        let want = 2.0 * 5.0 * (0.1f32).sin();
        assert!((arc_residual(g, p, 0.3) - want).abs() < 1e-4, "outside, sign {sign}: {}", arc_residual(g, p, 0.3));
    }
    // A change in |p_xy| is not absorbed by any turn.
    let g = p * 1.1;
    assert!((arc_residual(g, p, 3.0) - (g - p).norm()).abs() < 1e-5);
}

#[test]
fn with_no_band_d3_is_d2_sample_for_sample() {
    let t = TorqueParams::default();
    let (mut a, mut b) = (TorqueBandDetector::new(DetectParams::default(), t, 0.0), d2());
    let mut w = V3::new(4.0, -3.0, 5.6);
    for k in 0..5000u32 {
        let acc = if (k / 137) % 3 == 2 { one_g() } else { zero_g() };
        let kick = if k % 211 == 0 { V3::new(0.0, 0.0, 0.7) } else if k % 97 == 0 { V3::new(0.3, 0.2, 0.0) } else { V3::ZERO };
        w = torque_free_step(w, inertia_izz(1.15), t.dt) + kick;
        let (fa, fb) = (a.update(true, acc, w), b.update(true, acc, w));
        assert_eq!((fa, a.run()), (fb, b.run()), "sample {k}");
        if fa {
            break;
        }
    }
}

#[test]
fn an_izz_error_of_20_percent_either_way_is_absorbed_and_d2_is_not() {
    let t = TorqueParams::default();
    // |w_xy| |w_z| = 28: D2's residual from a 20% Izz error passes 0.5 rad/s in about 54 ms.
    for s in [0.8f32, 1.2] {
        let truth = inertia_izz(1.0 / s); // the detector's Izz is s times the truth
        let (mut a, mut b) = (d3(), d2());
        let mut w = V3::new(4.0, -3.0, 5.6);
        let (mut longest2, mut fired_at) = (0, None);
        for k in 1..=300u32 {
            let fa = a.update(true, zero_g(), w);
            let _ = b.update(true, zero_g(), w);
            longest2 = longest2.max(b.run());
            if fa && fired_at.is_none() {
                fired_at = Some(k);
            }
            w = torque_free_step(w, truth, t.dt);
        }
        assert_eq!(fired_at, Some(100), "D3 at s {s}");
        assert!(longest2 < 70, "D2 at s {s}: longest run {longest2}");
    }
    // Beyond the band (dk = +-0.667) with |w_xy| |w_z| = 36: D3 never completes a run either.
    for k_true in [0.0f32, 1.333] {
        let j = TorqueParams::default().inertia;
        let truth = V3::new(j.x, j.y, j.x * (1.0 + k_true));
        let mut a = d3();
        let mut w = V3::new(6.0, 0.0, 6.0);
        for _ in 0..1000 {
            assert!(!a.update(true, zero_g(), w), "k_true {k_true}");
            w = torque_free_step(w, truth, t.dt);
        }
    }
}

#[test]
fn the_band_grows_from_the_runs_first_sample_exactly_k_tol_w_z_t() {
    // With a 1e-4 rad/s threshold only the band is tolerance. At sample n of the run (t = (n - 1) dt), a turn of 0.99 of
    // k_tol |w_z| t continues the run and 1.01 of it restarts it.
    let tight = TorqueParams { max_residual: 1e-4, ..TorqueParams::default() };
    let w0 = V3::new(10.0, 0.0, 5.0);
    for n in [2u32, 3, 10] {
        for (f, want) in [(0.99f32, n), (1.01, 1)] {
            let mut d = TorqueBandDetector::new(DetectParams::default(), tight, D3_K_TOL);
            let mut p = w0;
            d.update(true, zero_g(), w0);
            for _ in 2..n {
                p = torque_free_step(p, tight.inertia, tight.dt);
                d.update(true, zero_g(), p);
            }
            assert_eq!(d.run(), n - 1);
            p = torque_free_step(p, tight.inertia, tight.dt);
            let th = f * D3_K_TOL * 5.0 * (n - 1) as f32 * tight.dt;
            d.update(true, zero_g(), rot_z(p, th));
            assert_eq!(d.run(), want, "sample {n}, {f} of the band");
        }
    }
}

#[test]
fn the_hand_is_still_rejected_a_spin_up_never_fires_and_d3_never_fires_where_d1_would_not() {
    let t = TorqueParams::default();
    // The registered wind-up spin-up (8 rad/s^2 along w) on a tumble, and a spin-up along body z and in the xy plane:
    // R_z keeps |w_xy| and w_z, so none of it is absorbed.
    for dir in [V3::new(0.0, 0.6, 0.8), V3::new(0.0, 0.0, 1.0), V3::new(0.6, -0.8, 0.0)] {
        let mut d = d3();
        let mut w = dir * 2.0;
        let mut longest = 0;
        for _ in 0..1000 {
            assert!(!d.update(true, zero_g(), w), "dir {dir:?}");
            longest = longest.max(d.run());
            w = torque_free_step(w, t.inertia, t.dt) + w.normalized() * (8.0 * t.dt);
        }
        assert!(longest <= 64, "dir {dir:?}: longest run {longest}");
    }
    // Magnitude or disarm resets, as D1 and D2.
    let at = V3::new(0.0, 0.0, DetectParams::default().max_accel);
    for (armed, a) in [(true, one_g()), (true, at), (false, zero_g())] {
        let mut d = d3();
        for _ in 0..99 {
            d.update(true, zero_g(), V3::new(1.0, 2.0, 3.0));
        }
        assert!(!d.update(armed, a, V3::new(1.0, 2.0, 3.0)));
        assert_eq!(d.run(), 0);
    }
    // On a mixed stream D3's run never exceeds D1's.
    let (mut d1, mut d) = (ReleaseDetector::new(DetectParams::default()), d3());
    let mut w = V3::new(4.0, -3.0, 5.6);
    for k in 0..5000u32 {
        let a = if (k / 137) % 3 == 2 { one_g() } else { zero_g() };
        w = torque_free_step(w, t.inertia, t.dt) + if k % 211 == 0 { V3::new(0.0, 0.0, 0.7) } else { V3::ZERO };
        let (f1, f3) = (d1.update(true, a), d.update(true, a, w));
        assert!(!f3 || f1, "sample {k}");
        assert!(d.run() <= d1.run() || d1.fired(), "sample {k}");
        if f1 {
            break;
        }
    }
}
