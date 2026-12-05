//! The E2-sim position estimator (`murmur_core::position`, session 16; new file). Stations and receiver as E9-sim-lh's
//! PLACEHOLDER room: two stations at (-1.5, -1.5, 3) and (1.5, 1.5, 3) looking at (0, 0, 1.5), a 30 x 15 mm rectangle.
use murmur_core::control::GRAVITY;
use murmur_core::lighthouse::{Receiver, Station, Sweep, MAX_SENSORS};
use murmur_core::math::{Quat, V3};
use murmur_core::position::*;

fn stations() -> [Station; 2] {
    let aim = V3::new(0.0, 0.0, 1.5);
    [Station::looking_at(V3::new(-1.5, -1.5, 3.0), aim), Station::looking_at(V3::new(1.5, 1.5, 3.0), aim)]
}

fn rx() -> Receiver {
    Receiver::rectangle(0.030, 0.015)
}

/// A small deterministic noise source (xorshift), uniform in [-1, 1).
struct Noise(u64);
impl Noise {
    fn next(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 40) as f32) / ((1u64 << 23) as f32) - 1.0
    }
}

/// Station `st`'s sweep of the receiver at true `p`, `q`, every photodiode seen, angles plus `amp` times uniform noise.
fn sweep(st: &Station, p: V3, q: Quat, amp: f32, n: &mut Noise) -> Sweep {
    let r = rx();
    let mut sw = Sweep { angles: [(0.0, 0.0); MAX_SENSORS], seen: [false; MAX_SENSORS] };
    for i in 0..r.n {
        let (az, el) = st.angles(p + q.rotate(r.sensors[i]));
        sw.angles[i] = (az + amp * n.next(), el + amp * n.next());
        sw.seen[i] = true;
    }
    sw
}

fn tilted() -> Quat {
    // 0.3 rad about (1, 1, 0) / sqrt 2, then 0.7 rad of heading.
    let (s, c) = (0.15f32.sin(), 0.15f32.cos());
    let t = Quat { w: c, x: s / 2f32.sqrt(), y: s / 2f32.sqrt(), z: 0.0 };
    Quat { w: 0.35f32.cos(), x: 0.0, y: 0.0, z: 0.35f32.sin() }.hamilton(t)
}

#[test]
fn the_angle_gradients_match_a_finite_difference_and_the_angles_are_the_stations() {
    let h = 1e-3f32;
    for st in stations() {
        for w in [V3::new(0.0, 0.0, 1.0), V3::new(0.4, -0.3, 0.6), V3::new(-0.5, 0.5, 1.8)] {
            let ((az, el), (g_az, g_el)) = angle_gradients(&st, w).unwrap();
            assert_eq!((az, el), st.angles(w));
            for (k, e) in [V3::new(1.0, 0.0, 0.0), V3::new(0.0, 1.0, 0.0), V3::new(0.0, 0.0, 1.0)].iter().enumerate() {
                let (ap, ep) = st.angles(w + *e * h);
                let (am, em) = st.angles(w - *e * h);
                let (fd_az, fd_el) = ((ap - am) / (2.0 * h), (ep - em) / (2.0 * h));
                let (an_az, an_el) = ([g_az.x, g_az.y, g_az.z][k], [g_el.x, g_el.y, g_el.z][k]);
                assert!((fd_az - an_az).abs() < 2e-3, "az d/d{k} at {w:?}: fd {fd_az} analytic {an_az}");
                assert!((fd_el - an_el).abs() < 2e-3, "el d/d{k} at {w:?}: fd {fd_el} analytic {an_el}");
            }
            // Not degenerate: at 2-4 m every gradient is of order 1 / range.
            assert!(g_az.norm() > 0.1 && g_el.norm() > 0.1);
        }
        // Behind the station: none.
        assert!(angle_gradients(&st, st.origin + (st.origin - V3::new(0.0, 0.0, 1.5))).is_none());
    }
}

#[test]
fn noise_free_sweeps_from_both_stations_bring_a_037_m_start_onto_the_truth() {
    for q in [Quat::IDENTITY, tilted()] {
        let p_true = V3::new(0.3, -0.2, 1.1);
        let mut e = PosEstimator::new(PosEstParams::default(), p_true + V3::new(0.2, -0.3, 0.1), V3::ZERO);
        let mut n = Noise(1);
        for _ in 0..10 {
            for st in stations() {
                let u = e.update_sweep(&st, &rx(), &sweep(&st, p_true, q, 0.0, &mut n), q);
                assert_eq!(u, SweepUpdate { used: 8, skipped: 0 });
            }
        }
        assert!((e.p() - p_true).norm() < 1e-4, "{:?} vs {p_true:?}", e.p());
    }
}

#[test]
fn predict_integrates_the_world_acceleration_through_the_attitude() {
    // At attitude q the reading is R(q)^T (a + g z): the estimator must recover a.
    for q in [Quat::IDENTITY, tilted()] {
        let a = V3::new(0.5, -0.2, 0.3);
        let reading = q.rotate_inv(a + V3::new(0.0, 0.0, GRAVITY));
        let w = PosEstimator::world_accel(reading, q);
        assert!((w - a).norm() < 1e-5, "{w:?}");
        let mut e = PosEstimator::new(PosEstParams::default(), V3::ZERO, V3::new(0.1, 0.0, 0.0));
        for _ in 0..1000 {
            e.predict(reading, q, 0.001);
        }
        let want_p = V3::new(0.1, 0.0, 0.0) + a * 0.5;
        assert!((e.p() - want_p).norm() < 1e-4, "{:?} vs {want_p:?}", e.p());
        assert!((e.v() - (V3::new(0.1, 0.0, 0.0) + a)).norm() < 1e-4, "{:?}", e.v());
    }
    // The covariance grows as the white-acceleration model says: no update, 1 s, from P0.
    let g = PosEstParams::default();
    let mut e = PosEstimator::new(g, V3::ZERO, V3::ZERO);
    for _ in 0..1000 {
        e.predict(V3::new(0.0, 0.0, GRAVITY), Quat::IDENTITY, 0.001);
    }
    let (p0, v0, q, t) = (g.p0_sd * g.p0_sd, g.v0_sd * g.v0_sd, g.accel_psd, 1.0f32);
    let c = e.cov();
    for i in 0..3 {
        let want_pp = p0 + v0 * t * t + q * t * t * t / 3.0;
        assert!((c[i][i] - want_pp).abs() < 1e-3 * want_pp, "pp {} want {want_pp}", c[i][i]);
        assert!((c[i + 3][i + 3] - (v0 + q * t)).abs() < 1e-4, "vv {}", c[i + 3][i + 3]);
        assert!((c[i][i + 3] - (v0 * t + q * t * t / 2.0)).abs() < 1e-3, "pv {}", c[i][i + 3]);
    }
}

#[test]
fn the_covariance_stays_symmetric_and_positive_over_20000_steps_of_flight() {
    // A 1 m/s circle, 20 s at 1 kHz, sweeps every 10 ms alternating stations, noise of about the PLACEHOLDER sigma.
    let mut e = PosEstimator::new(PosEstParams::default(), V3::new(0.9, -0.3, 1.1), V3::ZERO);
    let mut n = Noise(7);
    let (r, w) = (0.5f32, 2.0f32);
    let mut worst = 0.0f32;
    for k in 0..20_000usize {
        let t = k as f32 * 0.001;
        let p = V3::new(r * (w * t).cos(), r * (w * t).sin(), 1.0);
        let a = V3::new(-r * w * w * (w * t).cos(), -r * w * w * (w * t).sin(), 0.0);
        if k % 10 == 0 {
            let st = stations()[(k / 10) % 2];
            e.update_sweep(&st, &rx(), &sweep(&st, p, Quat::IDENTITY, 8.7e-4, &mut n), Quat::IDENTITY);
            if t >= 10.0 {
                worst = worst.max((e.p() - p).norm());
            }
        }
        e.predict(a + V3::new(0.0, 0.0, GRAVITY), Quat::IDENTITY, 0.001);
        let c = e.cov();
        for i in 0..N {
            assert!(c[i][i] > 0.0 && c[i][i].is_finite(), "step {k}: P[{i}][{i}] = {}", c[i][i]);
            for j in 0..N {
                assert_eq!(c[i][j].to_bits(), c[j][i].to_bits(), "step {k}: P not symmetric at ({i}, {j})");
                assert!(c[i][j].abs() <= (c[i][i] * c[j][j]).sqrt() * 1.001, "step {k}: Cauchy-Schwarz fails at ({i}, {j})");
            }
        }
    }
    // It also tracks: the truth here has no unmodelled acceleration.
    assert!(worst < 0.005, "worst error after 10 s {worst}");
}

#[test]
fn unseen_photodiodes_are_ignored_whatever_their_angles() {
    let st = stations()[0];
    let p = V3::new(0.1, 0.1, 1.0);
    let start = PosEstimator::new(PosEstParams::default(), V3::new(0.3, -0.2, 1.1), V3::ZERO);
    let mut a = sweep(&st, p, Quat::IDENTITY, 0.0, &mut Noise(3));
    a.seen[2] = false;
    let mut b = a;
    b.angles[2] = (1.0, -1.0);
    let (mut ea, mut eb) = (start, start);
    assert_eq!(ea.update_sweep(&st, &rx(), &a, Quat::IDENTITY), SweepUpdate { used: 6, skipped: 0 });
    eb.update_sweep(&st, &rx(), &b, Quat::IDENTITY);
    assert_eq!(format!("{:?}", ea), format!("{:?}", eb));
    // And a seen photodiode with a wrong angle is not ignored.
    let mut c = a;
    c.seen[2] = true;
    c.angles[2] = (1.0, -1.0);
    let mut ec = start;
    ec.update_sweep(&st, &rx(), &c, Quat::IDENTITY);
    assert_ne!(format!("{:?}", ea), format!("{:?}", ec));
}

#[test]
fn one_station_cannot_range_and_the_second_station_fixes_it() {
    let p = V3::new(0.0, 0.0, 1.0);
    let run = |which: &[usize]| {
        let mut e = PosEstimator::new(PosEstParams::default(), p, V3::ZERO);
        let mut n = Noise(5);
        for k in 0..200 {
            let st = stations()[which[k % which.len()]];
            e.update_sweep(&st, &rx(), &sweep(&st, p, Quat::IDENTITY, 0.0, &mut n), Quat::IDENTITY);
            for _ in 0..10 {
                e.predict(V3::new(0.0, 0.0, GRAVITY), Quat::IDENTITY, 0.001);
            }
        }
        e.cov()
    };
    // Variance along station 0's ray, and across it (horizontal, perpendicular to the ray).
    let ray = (stations()[0].origin - p).normalized();
    let across = V3::new(0.0, 0.0, 1.0).cross(ray).normalized();
    let var = |c: &Mat, d: V3| {
        let d = [d.x, d.y, d.z];
        (0..3).map(|i| (0..3).map(|j| d[i] * c[i][j] * d[j]).sum::<f32>()).sum::<f32>()
    };
    let one = run(&[0]);
    let two = run(&[0, 1]);
    assert!(var(&one, ray) > 100.0 * var(&one, across), "one station: along {} across {}", var(&one, ray), var(&one, across));
    assert!(var(&two, ray) < 0.01 * var(&one, ray), "two stations along {} vs one {}", var(&two, ray), var(&one, ray));
}

#[test]
fn a_degenerate_update_changes_nothing() {
    let mut e = PosEstimator::new(PosEstParams::default(), V3::new(0.1, 0.2, 1.0), V3::ZERO);
    let before = format!("{:?}", e);
    assert!(!e.scalar_update(f32::NAN, V3::new(0.3, 0.0, 0.0), 2.5e-7));
    assert!(!e.scalar_update(0.01, V3::new(f32::NAN, 0.0, 0.0), 2.5e-7));
    assert_eq!(format!("{:?}", e), before);
    assert!(e.scalar_update(0.01, V3::new(0.3, 0.0, 0.0), 2.5e-7));
    assert_ne!(format!("{:?}", e), before);
}
