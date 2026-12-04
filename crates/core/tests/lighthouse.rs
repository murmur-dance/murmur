//! E9-sim-lh (session 11, new file, #29): the Lighthouse yaw fit and the heading turn. Closed-form geometry and
//! synthetic sweeps; no hand model, no flight (that is `bin/throw_lh`).
use murmur_core::estimator::{Mahony, MahonyGains};
use murmur_core::lighthouse::*;
use murmur_core::math::{Quat, V3};

fn station() -> Station {
    Station::looking_at(V3::new(-1.5, -1.5, 3.0), V3::new(0.0, 0.0, 1.5))
}
fn hand() -> V3 {
    V3::new(0.0, 0.0, 1.2)
}
fn rz(a: f32) -> Quat {
    Quat { w: (0.5 * a).cos(), x: 0.0, y: 0.0, z: (0.5 * a).sin() }
}
/// Heading of `a` relative to `b`: the angle of the turn about world vertical in a b^-1 (signed).
fn heading_of(a: Quat, b: Quat) -> f32 {
    let d = a.hamilton(b.conj());
    let t = Quat { w: d.w, x: 0.0, y: 0.0, z: d.z }.normalized();
    wrap(2.0 * t.z.atan2(t.w))
}
/// A tilted, turned attitude.
fn q_tilted(yaw: f32) -> Quat {
    rz(yaw).hamilton(Quat { w: 0.97, x: 0.18, y: -0.12, z: 0.0 }.normalized())
}
/// Noise-free sweep of the receiver at (p, q), every photodiode seen.
fn sweep(st: &Station, rx: &Receiver, p: V3, q: Quat) -> Sweep {
    let mut s = Sweep { angles: [(0.0, 0.0); MAX_SENSORS], seen: [false; MAX_SENSORS] };
    for i in 0..rx.n {
        s.angles[i] = st.angles(p + q.rotate(rx.sensors[i]));
        s.seen[i] = true;
    }
    s
}
/// xorshift64* + Box-Muller, for the noise test only.
struct G(u64);
impl G {
    fn u(&mut self) -> f32 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        ((self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 40) as f32 + 0.5) / (1u64 << 24) as f32
    }
    fn gauss(&mut self) -> f32 {
        let (a, b) = (self.u(), self.u());
        (-2.0 * a.ln()).sqrt() * (2.0 * std::f32::consts::PI * b).cos()
    }
}

#[test]
fn defaults_are_the_registered_values_and_the_rectangle_is_centred() {
    let f = FixParams::default();
    assert_eq!((f.sigma, f.min_sensors, f.max_sd, f.max_chi2, f.gain), (5e-4, 3, 0.3, 9.0, 0.05));
    let r = Receiver::rectangle(0.03, 0.015);
    assert_eq!(r.n, 4);
    let sum = r.sensors.iter().fold(V3::ZERO, |a, &b| a + b);
    assert!(sum.norm() < 1e-9);
    for s in r.sensors {
        assert_eq!((s.x.abs(), s.y.abs(), s.z), (0.015, 0.0075, 0.0));
    }
}

#[test]
fn the_station_frame_is_right_handed_with_z_at_the_aim_x_horizontal_and_angle_signs_as_documented() {
    let st = station();
    let (x, y, z) = (st.q.rotate(V3::new(1.0, 0.0, 0.0)), st.q.rotate(V3::new(0.0, 1.0, 0.0)), st.q.rotate(V3::new(0.0, 0.0, 1.0)));
    assert!((x.cross(y) - z).norm() < 1e-5, "left-handed station frame");
    let aim = (V3::new(0.0, 0.0, 1.5) - st.origin).normalized();
    assert!((z - aim).norm() < 1e-5 && x.z.abs() < 1e-6 && y.z > 0.0);
    let (a0, e0) = st.angles(V3::new(0.0, 0.0, 1.5));
    assert!(a0.abs() < 1e-5 && e0.abs() < 1e-5);
    // x is left, y is up: a point moved along x has positive azimuth, along world up positive elevation.
    let (a, _) = st.angles(V3::new(0.0, 0.0, 1.5) + x * 0.1);
    let (_, e) = st.angles(V3::new(0.0, 0.0, 1.6));
    assert!(a > 0.03 && e > 0.02, "azimuth {a}, elevation {e}");
}

#[test]
fn noise_free_the_fit_recovers_the_turn_at_any_angle_from_a_wrong_start_with_4_or_3_photodiodes_and_not_2() {
    let (st, rx, fp) = (station(), Receiver::rectangle(0.03, 0.015), FixParams::default());
    let p_true = hand() + V3::new(0.05, -0.04, 0.03);
    let p0 = hand() + V3::new(0.3, -0.2, 0.25);
    for yaw in [0.0f32, 1.0, 2.5, -2.0] {
        let q_est = q_tilted(yaw);
        for delta in [0.0f32, 0.3, -0.3, 1.5, -1.5, 3.0, -3.0] {
            let q_true = rz(delta).hamilton(q_est);
            let mut sw = sweep(&st, &rx, p_true, q_true);
            for drop in [None, Some(0usize), Some(3)] {
                if let Some(i) = drop {
                    sw.seen = [true; MAX_SENSORS];
                    sw.seen[i] = false;
                }
                let f = yaw_fix(&st, &rx, &sw, q_est, p0, &fp).unwrap_or_else(|| panic!("no fix: yaw {yaw} delta {delta} drop {drop:?}"));
                assert!(wrap(f.delta - delta).abs() < 2e-3, "yaw {yaw} delta {delta} drop {drop:?}: got {}", f.delta);
                assert!((f.p - p_true).norm() < 0.02, "position {:?}", f.p);
                assert_eq!(f.used, if drop.is_some() { 3 } else { 4 });
                assert!(f.chi2 < 1.0, "noise-free chi2 {}", f.chi2);
            }
            sw.seen = [true, true, false, false];
            assert!(yaw_fix(&st, &rx, &sw, q_est, p0, &fp).is_none(), "2 photodiodes gave a fix");
        }
    }
}

#[test]
fn a_fix_turns_the_estimate_toward_the_truth_and_the_turn_leaves_up_and_bias_alone() {
    let (st, rx, fp) = (station(), Receiver::rectangle(0.03, 0.015), FixParams::default());
    let mut m = Mahony::new(MahonyGains::default(), q_tilted(0.7));
    // Give the estimator a nonzero bias first, through its own accelerometer correction. The truth is then the estimate
    // turned by 0.4 rad about vertical, so the estimate's tilt is exact (a tilt error would alias into the fit).
    for _ in 0..200 {
        m.update(V3::new(0.01, -0.02, 0.03), V3::new(0.5, 0.3, 9.7), 0.001);
    }
    let q_true = rz(0.4).hamilton(m.q());
    let (up0, b0, h0) = (m.q().rotate_inv(V3::new(0.0, 0.0, 1.0)), m.bias(), heading_of(m.q(), q_true));
    let f = yaw_fix(&st, &rx, &sweep(&st, &rx, hand(), q_true), m.q(), hand(), &fp).unwrap();
    assert!((f.delta + h0).abs() < 2e-3, "fix {} vs heading error {h0}", f.delta);
    fuse(&mut m, &f, &fp);
    let up1 = m.q().rotate_inv(V3::new(0.0, 0.0, 1.0));
    assert!((up1 - up0).norm() < 1e-6, "the turn moved up by {}", (up1 - up0).norm());
    assert!(m.bias().x == b0.x && m.bias().y == b0.y && m.bias().z == b0.z);
    let h1 = heading_of(m.q(), q_true);
    assert!((h1 - h0 * (1.0 - fp.gain)).abs() < 2e-4, "heading {h0} -> {h1}, want x {}", 1.0 - fp.gain);
    // turn_heading by a on its own: heading moves by exactly a, up stays.
    let mut m2 = m;
    m2.turn_heading(0.25);
    assert!((heading_of(m2.q(), m.q()) - 0.25).abs() < 1e-5);
    assert!((m2.q().rotate_inv(V3::new(0.0, 0.0, 1.0)) - up1).norm() < 1e-6);
}

#[test]
fn with_noise_the_predicted_sd_matches_the_scatter_and_is_the_registered_physics() {
    let (st, rx, fp) = (station(), Receiver::rectangle(0.03, 0.015), FixParams::default());
    let mut g = G(0x9e37_79b9_7f4a_7c15);
    for yaw in [0.0f32, 0.8, 1.9] {
        let q = rz(yaw);
        let clean = sweep(&st, &rx, hand(), q);
        let (mut sq, mut chi, mut sds, mut n) = (0.0f64, 0.0f64, Vec::new(), 0);
        for _ in 0..2000 {
            let mut sw = clean;
            for a in sw.angles.iter_mut() {
                a.0 += g.gauss() * fp.sigma;
                a.1 += g.gauss() * fp.sigma;
            }
            let f = yaw_fix(&st, &rx, &sw, q, hand(), &fp).expect("nominal noise fix rejected");
            sq += (f.delta as f64).powi(2);
            chi += f.chi2 as f64;
            sds.push(f.sd);
            n += 1;
        }
        let rms = (sq / n as f64).sqrt() as f32;
        sds.sort_by(|a, b| a.total_cmp(b));
        let sd = sds[sds.len() / 2];
        // The fitted range moves by about 0.1-0.15 m along the line of sight from fix to fix, and the predicted sd with it.
        assert!(sds[0] > 0.65 * sd && sds[sds.len() - 1] < 1.35 * sd, "yaw {yaw}: predicted sd {}..{} around {sd}", sds[0], sds[sds.len() - 1]);
        // Registered: 0.044-0.057 rad at the hand; the scatter within 15% of the median prediction; chi2 per dof about 1.
        assert!(sd > 0.044 * 0.98 && sd < 0.057 * 1.02, "yaw {yaw}: median predicted sd {sd}");
        assert!((rms / sd - 1.0).abs() < 0.15, "yaw {yaw}: scatter {rms} vs predicted {sd}");
        let c = chi / n as f64;
        assert!(c > 0.85 && c < 1.15, "yaw {yaw}: mean chi2/dof {c}");
    }
}

#[test]
fn the_gates_reject_a_weak_fix_and_an_inconsistent_one() {
    let (st, rx) = (station(), Receiver::rectangle(0.03, 0.015));
    let q = rz(0.5);
    let clean = sweep(&st, &rx, hand(), q);
    // sigma x 20 (assumed x 20 too): consistent, but the predicted sd is about 1 rad > 0.3.
    let loud = FixParams { sigma: 1e-2, ..FixParams::default() };
    assert!(yaw_fix(&st, &rx, &clean, q, hand(), &loud).is_none());
    let lenient = FixParams { max_sd: 10.0, ..loud };
    let f = yaw_fix(&st, &rx, &clean, q, hand(), &lenient).unwrap();
    assert!(f.sd > 0.8 && f.sd < 1.3, "sd at sigma 1e-2: {}", f.sd);
    // One photodiode 10 sigma off: chi2 gate.
    let mut bad = clean;
    bad.angles[2].0 += 10.0 * FixParams::default().sigma;
    assert!(yaw_fix(&st, &rx, &bad, q, hand(), &FixParams::default()).is_none());
    let ok = FixParams { max_chi2: 1e6, ..FixParams::default() };
    assert!(yaw_fix(&st, &rx, &bad, q, hand(), &ok).is_some());
    // min_sensors 4 refuses 3.
    let mut three = clean;
    three.seen[1] = false;
    assert!(yaw_fix(&st, &rx, &three, q, hand(), &FixParams::default()).is_some());
    assert!(yaw_fix(&st, &rx, &three, q, hand(), &FixParams { min_sensors: 4, ..FixParams::default() }).is_none());
}

#[test]
fn wrap_is_onto_minus_pi_exclusive_to_pi() {
    use std::f32::consts::PI;
    for (a, w) in [(0.0f32, 0.0f32), (PI, PI), (-PI, PI), (3.0 * PI, PI), (0.5, 0.5), (-0.5, -0.5), (2.0 * PI + 0.1, 0.1), (-2.0 * PI - 0.1, -0.1)] {
        assert!((wrap(a) - w).abs() < 1e-5, "wrap({a}) = {}", wrap(a));
    }
}
