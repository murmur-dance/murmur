//! E2-sim-qa's q_a schedule in the flight loop (session 23, #58; new file, written after the registration, 4cc2241, and
//! before the registered run). One fixed throw (not an E9 draw) and seed 2300's hover: not registered rows.
use murmur_core::estimator::{Mahony, MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use murmur_core::qasched::QaSchedule;
use murmur_core::biaspos::BiasPosParams;
use murmur_core::position::PosEstParams;
use murmur_core::tiltpos::TiltPosParams;
use murmur_sim::*;

const ARM: f32 = 0.10;

fn target(_t: f32) -> V3 {
    V3::new(0.0, 0.0, 1.5)
}
fn none(_t: f32) -> V3 {
    V3::ZERO
}

/// A moderate throw, released at (0, 0, 2) m, flown closed loop in tilt mode with the filter built at `qa`.
fn throw(qa: f32, sched: Option<QaSchedule>) -> (Report, PosTrace, OutTrace) {
    throw_in(false, qa, sched)
}

/// The same throw in tilt mode, or in bias mode if `bias`.
fn throw_in(bias: bool, qa: f32, sched: Option<QaSchedule>) -> (Report, PosTrace, OutTrace) {
    let qp = QuadParams::micro45();
    let q = Quat { w: 0.95, x: 0.2, y: -0.15, z: 0.1 }.normalized();
    let s0 = State { p: V3::new(0.0, 0.0, 2.0), v: V3::new(1.0, 0.5, 0.5), q, w: V3::new(2.0, -1.0, 0.5), thrust: [0.0; 4] };
    let sc = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 11 };
    let imu = ImuParams { gyro_bias: V3::ZERO, accel_noise: 0.05, accel_seed: 13 };
    let lh = LhSim { seed: 83, rule: FitRule::Gated, ..LhSim::placeholder() };
    let est = if bias {
        OutState::bias(BiasPosParams { sigma: lh.fix.sigma, accel_psd: qa, ..BiasPosParams::default() }, s0.p)
    } else {
        OutState::tilt(TiltPosParams { sigma: lh.fix.sigma, accel_psd: qa, ..TiltPosParams::default() }, s0.p)
    };
    let run = OutRun { est, fw_stations: lh.stations, feedback: true, fit_start_truth: false, outage: None, throw_mode: true, arm_delay: ARM, dropout: 0.3 };
    let start = Mahony::new(MahonyGains::default(), q);
    let (r, _, pt, ot) = simulate_out_qa(&qp, &sc, s0, imu, ThrowAccelPolicy::default(), start, lh, &run, None, sched);
    (r, pt, ot)
}

fn hover(sched: Option<QaSchedule>) -> (Report, PosTrace, OutTrace) {
    let qp = QuadParams::micro45();
    let (mut sc, imu, start, lh) = e2_case(e2_hover, 2300);
    sc.duration = 10.0;
    let est = OutState::tilt(TiltPosParams { sigma: lh.fix.sigma, ..TiltPosParams::default() }, e2_start().p + E2_P0_ERR);
    let (r, _, pt, ot) = simulate_out_qa(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &OutRun::scenario(&lh, est, true, None), None, sched);
    (r, pt, ot)
}

/// Per trace sample: t, p, tilt, then p_hat and v_hat.
fn rows(r: &Report, pt: &PosTrace) -> Vec<Vec<u32>> {
    r.trace
        .iter()
        .zip(&pt.samples)
        .map(|(s, e)| [s.t, s.p.x, s.p.y, s.p.z, s.tilt, e.p_hat.x, e.p_hat.y, e.p_hat.z, e.v_hat.x, e.v_hat.y, e.v_hat.z].map(f32::to_bits).to_vec())
        .collect()
}

#[test]
fn outside_throws_the_schedule_does_nothing() {
    let (a, pa, oa) = hover(None);
    let (b, pb, ob) = hover(Some(QaSchedule::default()));
    assert_eq!(rows(&a, &pa), rows(&b, &pb));
    assert_eq!((oa.qa_switch, ob.qa_switch), (None, None));
}

#[test]
fn a_flat_schedule_is_no_schedule() {
    let flat = QaSchedule { high: 1e-4, low: 1e-4, ..QaSchedule::default() };
    let (a, pa, _) = throw(1e-4, None);
    let (b, pb, ob) = throw(1e-4, Some(flat));
    assert_eq!(rows(&a, &pa), rows(&b, &pb));
    assert!(ob.qa_switch.is_some(), "this throw should count as recovered under the default tolerances");
}

#[test]
fn never_recovered_is_one_qa_from_release() {
    let never = QaSchedule { after_arm: 100.0, ..QaSchedule::default() };
    let (a, pa, _) = throw(0.01, None);
    let (b, pb, ob) = throw(1e-4, Some(never));
    assert_eq!(rows(&a, &pa), rows(&b, &pb));
    assert_eq!(ob.qa_switch, None);
}

#[test]
fn the_switch_comes_after_the_window_and_only_then_changes_the_flight() {
    let never = QaSchedule { after_arm: 100.0, ..QaSchedule::default() };
    let (a, pa, _) = throw(1e-4, Some(never));
    let (b, pb, ob) = throw(1e-4, Some(QaSchedule::default()));
    let ts = ob.qa_switch.expect("recovered before 8 s");
    assert!((2.0..8.0 - ARM).contains(&ts), "switch at {ts} s after arming");
    let (ra, rb) = (rows(&a, &pa), rows(&b, &pb));
    let cut = a.trace.iter().position(|s| s.t > ARM + ts).unwrap();
    assert_eq!(ra[..cut], rb[..cut], "identical up to the switch");
    assert_ne!(ra[cut..], rb[cut..], "and different after it");
}

/// Added after mutant M4 (`set_qa` a no-op in bias mode) survived the tests above (session 23).
#[test]
fn set_qa_reaches_every_filter() {
    let p0 = V3::new(0.0, 0.0, 1.0);
    for mut e in [OutState::e2(PosEstParams::default(), p0), OutState::tilt(TiltPosParams::default(), p0), OutState::bias(BiasPosParams::default(), p0)] {
        e.set_qa(0.003);
        assert_eq!(e.qa(), 0.003, "{e:?}");
    }
    let never = QaSchedule { after_arm: 100.0, ..QaSchedule::default() };
    let (a, pa, _) = throw_in(true, 0.01, None);
    let (b, pb, _) = throw_in(true, 1e-4, Some(never));
    assert_eq!(rows(&a, &pa), rows(&b, &pb), "bias mode: never recovered is one q_a from release");
    let (c, pc, _) = throw_in(true, 1e-4, None);
    assert_ne!(rows(&b, &pb), rows(&c, &pc), "and differs from the low q_a");
}
