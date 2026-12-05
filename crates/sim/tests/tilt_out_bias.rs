//! E2-sim-out (session 19, #46; new file, written after the registered run): the tilt correction against a gyro bias.
//! Added because a mutant that never applies the correction to the attitude estimate (M3) passed `tilt_out.rs`: with zero
//! bias the gyro alone holds the attitude for the length of those tests. Seed 104, 8 s: not a registered row.
use murmur_core::estimator::ThrowAccelPolicy;
use murmur_core::math::V3;
use murmur_core::position::PosEstParams;
use murmur_core::tiltpos::TiltPosParams;
use murmur_sim::*;

/// The attitude estimate's tilt error at the end of an open-loop hover with gyro bias 0.02 rad/s about body x.
fn end_tilt(est: OutState) -> f32 {
    let qp = QuadParams::micro45();
    let (mut sc, mut imu, start, lh) = e2_case(e2_hover, 104);
    sc.duration = 8.0;
    imu.gyro_bias = V3::new(0.02, 0.0, 0.0);
    let (_, _, _, ot) = simulate_out(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &OutRun::scenario(&lh, est, false, None));
    *ot.tilt_err.last().unwrap()
}

#[test]
fn the_tilt_correction_holds_the_attitude_against_a_gyro_bias() {
    let p0 = e2_start().p + E2_P0_ERR;
    let tilt = end_tilt(OutState::tilt(TiltPosParams::default(), p0));
    assert!(tilt < 0.03, "tilt mode: {tilt} rad after 8 s");
    // The probe can fail: with the accelerometer off and no tilt correction the bias integrates (0.02 rad/s x 8 s).
    let off = end_tilt(OutState::E2AccelOff(murmur_core::position::PosEstimator::new(PosEstParams::default(), p0, V3::ZERO)));
    assert!(off > 0.1, "accelerometer off, no correction: {off} rad after 8 s");
}
