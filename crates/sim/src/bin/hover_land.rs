//! E1-sim-land (#71, session 26; registered in docs/EXPERIMENTS.md at cfacffe, before any Land code or this binary).
//! Each Land trigger in a hover (a knock, a stale setpoint, a low battery, the geofence) and no trigger, in three flight
//! loops: L1 `simulate_split` on the truth, L2 the same on E9-sim-est2's estimator, L3 `simulate_out` closed loop in tilt
//! mode. Pass lines P1-P6 on the 12 trigger rows, P7 on the 3 controls. Every parameter PLACEHOLDER, Land's included.
//! K0 (exit 2, no rows): the Land and failsafe parameters in the code are the registered ones.
use murmur_core::control::PositionGains;
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::failsafe::Limits;
use murmur_core::land::LandParams;
use murmur_core::math::{Quat, V3};
use murmur_core::tiltpos::TiltPosParams;
use murmur_sim::*;

const T0: f32 = 10.0;
const DURATION: f32 = 25.0;
const KNOCK: f32 = 1.4;
const SEED: u64 = 2630;
const ACCEL_SEED: u64 = 2631;
const E2_INDEX: u64 = 1030;

fn hover(_t: f32) -> V3 {
    V3::new(0.0, 0.0, 1.0)
}
fn none(_t: f32) -> V3 {
    V3::ZERO
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Case {
    Knock,
    Stale,
    Battery,
    Geofence,
    NoTrigger,
}

fn faults(c: Case) -> Faults {
    let f = Faults::default();
    match c {
        Case::Knock => Faults { knock: Some((T0, KNOCK)), ..f },
        Case::Stale => Faults { stale_from: Some(T0), ..f },
        Case::Battery => Faults { battery_low_from: Some(T0), ..f },
        Case::Geofence => Faults { geofence_from: Some(T0), ..f },
        Case::NoTrigger => f,
    }
}

/// One row: the land log, and the true |p - p_des| at the last trace sample.
fn row(l: usize, c: Case) -> (LandLog, f32) {
    let qp = QuadParams::micro45();
    let r = match l {
        1 | 2 => {
            let sc = Scenario { duration: DURATION, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: SEED };
            let att = if l == 1 {
                Attitude::Truth
            } else {
                Attitude::EstimatedThrowPolicy {
                    imu: ImuParams { gyro_bias: V3::ZERO, accel_noise: 0.05, accel_seed: ACCEL_SEED },
                    gains: MahonyGains::default(),
                    policy: ThrowAccelPolicy::default(),
                }
            };
            let ground = State { p: V3::ZERO, v: V3::ZERO, q: Quat::IDENTITY, w: V3::ZERO, thrust: [0.0; 4] };
            let (r, st) = simulate_split_faults(&qp, &qp, V3::ZERO, &sc, ground, 0.0, false, att, PositionGains::default(), faults(c));
            (r, st)
        }
        _ => {
            let (mut sc, imu, start, lh) = e2_case(e2_hover, E2_INDEX);
            sc.duration = DURATION;
            let run = OutRun::scenario(&lh, OutState::tilt(TiltPosParams::default(), e2_start().p + E2_P0_ERR), true, None);
            let (r, st, _, _) = simulate_out_faults(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &run, None, None, faults(c));
            (r, st)
        }
    };
    let (rep, st) = r;
    let last = rep.trace.last().expect("a trace");
    (st.land, (last.p - last.p_des).norm())
}

fn yes(b: bool) -> &'static str {
    if b { "PASS" } else { "FAIL" }
}
fn opt(x: Option<f32>) -> String {
    x.map_or("-".into(), |v| format!("{v:.3}"))
}


/// `--diag`: NOT registered, attribution only (forecast 49dd171, written after the recorded result d7ffda1). L3's
/// position-estimate trace (each 10 ms sample, after that step's prediction) from the first contact to the end.
fn diag() {
    println!("DIAGNOSTIC (not registered; attribution of E1-sim-land's L3 miss, no pass line) | {}", provenance::line());
    println!("{:<9} | {:>7} | {:>9} {:>9} | {:>10} | {:>10} {:>10} | {:>12}", "case", "samples", "z_hat p50", "z_hat max", "vz_hat p50", "vz<=-0.05", "z>0.05", "longest run");
    let qp = QuadParams::micro45();
    for c in [Case::Knock, Case::Stale, Case::Battery, Case::Geofence] {
        let (mut sc, imu, start, lh) = e2_case(e2_hover, E2_INDEX);
        sc.duration = DURATION;
        let run = OutRun::scenario(&lh, OutState::tilt(TiltPosParams::default(), e2_start().p + E2_P0_ERR), true, None);
        let (_, st, pt, _) = simulate_out_faults(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &run, None, None, faults(c));
        let Some(tc) = st.land.contact_at else {
            println!("{:<9} | no contact", format!("{c:?}"));
            continue;
        };
        let after: Vec<&PosSample> = pt.samples.iter().filter(|x| x.t >= tc).collect();
        let med = |mut v: Vec<f32>| {
            v.sort_by(|a, b| a.partial_cmp(b).unwrap());
            v[v.len() / 2]
        };
        let z: Vec<f32> = after.iter().map(|x| x.p_hat.z).collect();
        let vz: Vec<f32> = after.iter().map(|x| x.v_hat.z).collect();
        let n = after.len() as f32;
        let (mut run_n, mut best) = (0usize, 0usize);
        for x in &after {
            run_n = if x.p_hat.z <= 0.05 && x.v_hat.z > -0.05 { run_n + 1 } else { 0 };
            best = best.max(run_n);
        }
        println!(
            "{:<9} | {:>7} | {:>9.4} {:>9.4} | {:>10.4} | {:>10.3} {:>10.3} | {:>10.2} s",
            format!("{c:?}"), after.len(), med(z.clone()), z.iter().cloned().fold(f32::MIN, f32::max), med(vz.clone()),
            vz.iter().filter(|v| **v <= -0.05).count() as f32 / n, z.iter().filter(|v| **v > 0.05).count() as f32 / n, best as f32 * 0.01
        );
    }
}

fn main() {
    if std::env::args().any(|a| a == "--diag") {
        diag();
        return;
    }
    let t_start = std::time::Instant::now();
    println!(
        "E1-sim-land | domain: L1 ideal-state sim; L2 estimated-attitude, ideal-position sim; L3 estimated-state sim (closed \
         loop); every parameter PLACEHOLDER | {}",
        provenance::line()
    );
    let lp = LandParams::default();
    let lim = Limits::default();
    println!("Land {lp:?} | failsafe {lim:?} | triggers at t0 = {T0} s, knock {KNOCK} rad about world x | {DURATION} s | seeds L1/L2 {SEED} (accel {ACCEL_SEED}), L3 e2_case(e2_hover, {E2_INDEX})");
    // K0: the registered values (docs/EXPERIMENTS.md, "E1-sim-land registration").
    let k0 = lp == LandParams { rate: 0.3, z_min: -0.1, floor_z: 0.05, still_speed: 0.05, still_time: 0.2 }
        && (lim.max_tilt, lim.setpoint_timeout, lim.kill_tilt) == (1.2, 0.5, 2.0);
    println!("K0 Land and failsafe parameters are the registered ones: {}", if k0 { "held" } else { "FAILED" });
    if !k0 {
        println!("VOID: no rows.");
        std::process::exit(2);
    }
    let cases = [Case::Knock, Case::Stale, Case::Battery, Case::Geofence, Case::NoTrigger];
    let jobs: Vec<(usize, Case)> = [1usize, 2, 3].iter().flat_map(|&l| cases.iter().map(move |&c| (l, c))).collect();
    let res: Vec<(LandLog, f32)> = std::thread::scope(|s| {
        let hs: Vec<_> = jobs.iter().map(|&(l, c)| s.spawn(move || row(l, c))).collect();
        hs.into_iter().map(|h| h.join().unwrap()).collect()
    });
    println!(
        "{:<3} {:<9} | {:>7} {:>6} {:>9} {:>9} | {:>8} {:>8} {:>8} {:>8} {:>5} | P1   P2   P3   P4   P5   P6   | P7 (|p - p_des| at end)",
        "row", "case", "Land at", "Kill", "touchdown", "contact", "vz m/s", "tilt rad", "xy m", "z max", "cmds"
    );
    let (mut all_trig, mut all_ctrl) = (true, true);
    for (&(l, c), &(g, end_err)) in jobs.iter().zip(&res) {
        if c == Case::NoTrigger {
            let p7 = g.land_at.is_none() && g.kill_at.is_none() && end_err < 0.10;
            all_ctrl &= p7;
            println!(
                "L{l}  {:<9} | {:>7} {:>6} {:>9} {:>9} | {:>48} | P7 {} ({:.4} m)",
                format!("{c:?}"), opt(g.land_at), opt(g.kill_at), opt(g.touchdown_at), opt(g.contact_at), "", yes(p7), end_err
            );
            continue;
        }
        let xy = g.hold.map_or(f32::NAN, |h| ((g.contact_x - h.x).powi(2) + (g.contact_y - h.y).powi(2)).sqrt());
        let p1 = g.land_at.is_some_and(|t| t >= T0 && t - T0 <= 0.6) && g.kill_at.is_none();
        let p2 = g.touchdown_at.is_some();
        let p3 = g.contact_at.is_some() && g.contact_vz >= -0.5;
        let p4 = g.contact_at.is_some() && g.contact_tilt <= 0.2;
        let p5 = g.contact_at.is_some() && xy <= 0.15;
        let p6 = g.touchdown_at.is_some() && g.cmd_after_touchdown == 0 && g.contact_at.is_some() && g.z_max_after_contact <= 0.05;
        all_trig &= p1 && p2 && p3 && p4 && p5 && p6;
        println!(
            "L{l}  {:<9} | {:>7} {:>6} {:>9} {:>9} | {:>8.3} {:>8.3} {:>8.3} {:>8.4} {:>5} | {} {} {} {} {} {} |",
            format!("{c:?}"), opt(g.land_at), opt(g.kill_at), opt(g.touchdown_at), opt(g.contact_at), g.contact_vz, g.contact_tilt, xy,
            g.z_max_after_contact, g.cmd_after_touchdown, yes(p1), yes(p2), yes(p3), yes(p4), yes(p5), yes(p6)
        );
    }
    println!("P1-P6, all 12 trigger rows: {}", yes(all_trig));
    println!("P7, all 3 controls: {}", yes(all_ctrl));
    println!("elapsed {:.1} s", t_start.elapsed().as_secs_f32());
}
