//! The floor's reaction in the specific force (#74 option 1, session 27; new file, written after the registration,
//! docs/EXPERIMENTS.md "Floor reaction registration", 5e41760, and before the model code or any run). F1-F4 as
//! registered. Domain: sim only. The floor model is PLACEHOLDER: a rigid point contact, vertical only, no impact.
use murmur_core::control::GRAVITY;
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

/// Today's formula (before #74), kept as the reference the change must equal off the floor.
fn old_sf(qp: &QuadParams, s: &State, dist: V3) -> V3 {
    let f: f32 = s.thrust.iter().sum();
    let ext = dist * (1.0 / qp.af.mass) - s.v * qp.drag;
    V3::new(0.0, 0.0, f / qp.af.mass) + s.q.rotate_inv(ext)
}
fn tilted(axis: V3, th: f32) -> Quat {
    let a = axis.normalized() * (th / 2.0).sin();
    Quat { w: (th / 2.0).cos(), x: a.x, y: a.y, z: a.z }
}
fn on_floor(q: Quat, v: V3, each: f32) -> State {
    State { p: V3::new(0.3, -0.2, 0.0), v, q, w: V3::ZERO, thrust: [each; 4] }
}
fn bits(a: V3) -> [u32; 3] {
    [a.x.to_bits(), a.y.to_bits(), a.z.to_bits()]
}

#[test]
fn f1_at_rest_on_the_floor_motors_off_reads_one_g_up() {
    let qp = QuadParams::micro45();
    for (axis, th) in [(V3::new(1.0, 0.0, 0.0), 0.0), (V3::new(1.0, 2.0, 0.0), 0.5), (V3::new(-1.0, 0.5, 0.3), 2.5)] {
        let s = on_floor(tilted(axis, th), V3::ZERO, 0.0);
        let a = specific_force(&qp, &s, V3::ZERO);
        let want = s.q.rotate_inv(V3::new(0.0, 0.0, GRAVITY));
        assert!((a - want).norm() < 1e-5, "tilt {th}: {a:?}, want {want:?}");
    }
}

#[test]
fn f2_on_the_floor_thrust_below_weight_reads_g_vertically_and_above_weight_is_unchanged() {
    let qp = QuadParams::micro45();
    let q = tilted(V3::new(0.0, 1.0, 0.0), 0.3);
    // Below weight: 4 x 0.05 N on 45 g. The floor makes up the vertical; the horizontal is today's.
    let s = on_floor(q, V3::new(0.4, -0.1, 0.0), 0.05);
    let dist = V3::new(0.01, -0.02, 0.003);
    let (a, a0) = (q.rotate(specific_force(&qp, &s, dist)), q.rotate(old_sf(&qp, &s, dist)));
    assert!(a0.z < GRAVITY - 1.0, "the probe needs thrust well below weight: {a0:?}");
    assert!((a.z - GRAVITY).abs() < 1e-5 && (a.x - a0.x).abs() < 1e-5 && (a.y - a0.y).abs() < 1e-5, "{a:?} vs today {a0:?}");
    // Above weight: no reaction, bit for bit.
    let s = on_floor(q, V3::ZERO, 0.15);
    assert!(q.rotate(old_sf(&qp, &s, V3::ZERO)).z > GRAVITY);
    assert_eq!(bits(specific_force(&qp, &s, V3::ZERO)), bits(old_sf(&qp, &s, V3::ZERO)));
}

#[test]
fn f3_off_the_floor_equals_todays_formula_bit_for_bit() {
    let qp = QuadParams::micro45();
    // The states of imu_estimator.rs (z = 5 m).
    let at5 = |q: Quat, v: V3, w: V3, each: f32| State { p: V3::new(0.0, 0.0, 5.0), v, q, w, thrust: [each; 4] };
    let mut states = vec![
        (at5(tilted(V3::new(1.0, 2.0, -1.0), 2.0), V3::ZERO, V3::new(3.0, -2.0, 1.0), 0.0), V3::ZERO),
        (at5(Quat::IDENTITY, V3::ZERO, V3::ZERO, qp.af.mass * GRAVITY / 4.0), V3::ZERO),
        (at5(tilted(V3::new(1.0, -0.5, 0.2), 0.7), V3::new(1.0, -2.0, 0.5), V3::ZERO, 0.09), V3::new(0.01, 0.02, -0.005)),
    ];
    for th in [0.0f32, 0.5, 1.0, 2.5] {
        states.push((at5(tilted(V3::new(0.0, 1.0, 0.0), th), V3::ZERO, V3::ZERO, 0.1), V3::ZERO));
    }
    // 1,000 seeded random states, z in (0, 3] m.
    let mut r = Rng::new(2701);
    let mut g3 = |k: f32| V3::new(r.gauss(), r.gauss(), r.gauss()) * k;
    for _ in 0..1000 {
        let (qv, v, w, d) = (g3(1.0), g3(2.0), g3(3.0), g3(0.02));
        let q = Quat { w: g3(1.0).x, x: qv.x, y: qv.y, z: qv.z }.normalized();
        let z = 3.0 * (1.0 - (g3(1.0).x.abs() * 0.3).min(0.999));
        let thrust = [g3(0.1).x.abs(), g3(0.1).y.abs(), g3(0.1).z.abs(), g3(0.1).x.abs()];
        states.push((State { p: V3::new(0.0, 0.0, z), v, q, w, thrust }, d));
    }
    assert!(states.iter().all(|(s, _)| s.p.z > 0.0));
    for (i, (s, d)) in states.iter().enumerate() {
        assert_eq!(bits(specific_force(&qp, s, *d)), bits(old_sf(&qp, s, *d)), "state {i}");
    }
}

#[test]
fn f4_at_rest_on_the_floor_the_reading_matches_the_plants_acceleration() {
    // As imu_estimator.rs' specific_force_matches_plant_acceleration, at z = 0 with thrust below weight: the plant's
    // finite-difference acceleration plus gravity, in the body frame, against the reading. Today's formula must fail it.
    let qp = QuadParams::micro45();
    let q = tilted(V3::new(1.0, -0.5, 0.2), 0.3);
    let each = 0.05;
    let mut s = on_floor(q, V3::ZERO, each);
    let (a_model, a_old) = (specific_force(&qp, &s, V3::ZERO), old_sf(&qp, &s, V3::ZERO));
    let v0 = s.v;
    let dt = 1e-4;
    plant_step(&qp, &mut s, &[each; 4], V3::ZERO, dt);
    assert_eq!(s.p.z, 0.0, "the plant must still hold the drone on the floor");
    let a_fd = q.rotate_inv((s.v - v0) * (1.0 / dt) + V3::new(0.0, 0.0, GRAVITY));
    assert!((a_fd - a_model).norm() < 1e-2, "fd {a_fd:?} model {a_model:?}");
    assert!((a_fd - a_old).norm() > 1.0, "the probe cannot tell: today's formula also matches ({a_old:?})");
}
