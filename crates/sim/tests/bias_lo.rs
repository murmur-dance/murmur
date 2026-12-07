//! E2-sim-bias-lo's filter-sd column (session 24, #55; new file, written after the registration, 6d5230c, and before the
//! registered run). Seed 2400's hover, a short run: not a registered row.
use murmur_core::biaspos::BiasPosParams;
use murmur_core::estimator::ThrowAccelPolicy;
use murmur_core::tiltpos::TiltPosParams;
use murmur_sim::*;

fn hover(est: OutState) -> OutTrace {
    let qp = QuadParams::micro45();
    let (mut sc, imu, start, lh) = e2_case(e2_hover, 2400);
    sc.duration = 2.0;
    let (_, _, _, ot) = simulate_out(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &OutRun::scenario(&lh, est, true, None));
    ot
}

#[test]
fn the_bias_sd_column_reads_the_bias_block_and_only_in_bias_mode() {
    let p0 = e2_start().p + E2_P0_ERR;
    // A bias start sd unlike the tilt start sd (0.02 rad), so a column that read the tilt block would show it.
    let g = BiasPosParams { bias0_sd: 0.006, ..BiasPosParams::default() };
    assert_ne!(g.bias0_sd, g.tilt0_sd);
    let ot = hover(OutState::bias(g, p0));
    assert_eq!(ot.bias_sd.len(), ot.bias.len());
    let first = ot.bias_sd[0];
    let want = core::f32::consts::SQRT_2 * 0.006;
    assert!((first / want - 1.0).abs() < 0.01, "first sample {first} rad/s, want {want}");
    // It is a covariance: finite, and it does not grow in a hover with sweeps.
    let last = *ot.bias_sd.last().unwrap();
    assert!(last.is_finite() && last <= first, "first {first}, last {last}");
    // The probe can fail: tilt mode has no bias states.
    let ot = hover(OutState::tilt(TiltPosParams::default(), p0));
    assert!(ot.bias_sd.iter().all(|x| x.is_nan()), "tilt mode printed a bias sd");
}
