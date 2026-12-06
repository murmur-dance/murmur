//! E9-sim-pos's feedback offset (session 21, #52; new file, written before the registered run). Seed 2100, a 10 s
//! open-loop hover: not a registered row.
use murmur_core::estimator::ThrowAccelPolicy;
use murmur_core::math::V3;
use murmur_core::tiltpos::TiltPosParams;
use murmur_sim::*;

fn hover(off: Option<V3>) -> (Report, PosTrace) {
    let qp = QuadParams::micro45();
    let (mut sc, imu, start, lh) = e2_case(e2_hover, 2100);
    sc.duration = 10.0;
    let est = OutState::tilt(TiltPosParams::default(), e2_start().p + E2_P0_ERR);
    let (r, _, pt, _) = simulate_out_fb(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &OutRun::scenario(&lh, est, false, None), off);
    (r, pt)
}

fn bits(r: &Report) -> Vec<u32> {
    r.trace.iter().flat_map(|s| [s.t, s.p.x, s.p.y, s.p.z, s.tilt].map(f32::to_bits)).collect()
}

#[test]
fn a_zero_offset_is_no_offset() {
    let (a, pa) = hover(None);
    let (b, pb) = hover(Some(V3::ZERO));
    assert_eq!(bits(&a), bits(&b));
    assert_eq!(format!("{pa:?}"), format!("{pb:?}"));
}

#[test]
fn the_offset_moves_the_drone_and_not_the_estimate() {
    let d = V3::new(0.05, 0.0, 0.0);
    let (r, pt) = hover(Some(d));
    let (r0, _) = hover(None);
    let (end, end0) = (r.trace.last().unwrap(), r0.trace.last().unwrap());
    // Fed truth + d, the controller settles the drone d short of the setpoint.
    let off = end.p - end0.p;
    assert!((off + d).norm() < 0.005, "settled offset {off:?}, want {:?}", d * -1.0);
    // The estimator still tracks the truth: the offset is in the feedback only.
    let s = pt.samples.last().unwrap();
    assert!((s.p_hat - s.p).norm() < 0.005, "estimate error {} m", (s.p_hat - s.p).norm());
}
