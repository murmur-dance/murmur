//! E1-sim-land2 (#77, session 28; registered in docs/EXPERIMENTS.md at ae48003, before the thrust rule or this binary).
//! E1-sim-land's rows (hover_land: L1 `simulate_split` on the truth, L2 the same on E9-sim-est2's estimator, L3
//! `simulate_out` closed loop in tilt mode; four Land triggers at t0 = 10 s and no trigger; the same seeds), under the
//! Lander's rules {existing, thrust, both} x the floor's reaction in the accelerometer {on, off}: 90 rows. Pass lines
//! P1-P6, P8, P9 on the 48 trigger rows of the thrust and both sets, P7 on their 12 controls. The existing-rule rows
//! are controls (K2, by script against hover_land). Every parameter PLACEHOLDER, the rule's and the floor's included.
//! K0 (exit 2, no rows): the Land, failsafe and thrust-rule parameters in the code are the registered ones.
use murmur_core::control::{PositionGains, GRAVITY};
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::failsafe::Limits;
use murmur_core::land::{LandParams, LandRules, ThrustTouchParams, TouchRule};
use murmur_core::math::{Quat, V3};
use murmur_core::tiltpos::TiltPosParams;
use murmur_sim::*;

pub const T0: f32 = 10.0;
pub const DURATION: f32 = 25.0;
pub const KNOCK: f32 = 1.4;
pub const SEED: u64 = 2630;
pub const ACCEL_SEED: u64 = 2631;
pub const E2_INDEX: u64 = 1030;

pub fn hover(_t: f32) -> V3 {
    V3::new(0.0, 0.0, 1.0)
}
pub fn none(_t: f32) -> V3 {
    V3::ZERO
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Case {
    Knock,
    Stale,
    Battery,
    Geofence,
    NoTrigger,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Rules {
    Existing,
    Thrust,
    Both,
}

impl Rules {
    pub fn land_rules(self) -> Option<LandRules> {
        match self {
            Rules::Existing => Some(LandRules { still: true, thrust: None }),
            Rules::Thrust => Some(LandRules { still: false, thrust: Some(ThrustTouchParams::default()) }),
            Rules::Both => None,
        }
    }
}

pub fn faults(c: Case, rules: Rules, no_floor: bool) -> Faults {
    let f = Faults { land_rules: rules.land_rules(), accel_no_floor: no_floor, ..Faults::default() };
    match c {
        Case::Knock => Faults { knock: Some((T0, KNOCK)), ..f },
        Case::Stale => Faults { stale_from: Some(T0), ..f },
        Case::Battery => Faults { battery_low_from: Some(T0), ..f },
        Case::Geofence => Faults { geofence_from: Some(T0), ..f },
        Case::NoTrigger => f,
    }
}

/// One row: the land log, and the true |p - p_des| at the last trace sample.
pub fn row(l: usize, c: Case, rules: Rules, no_floor: bool) -> (LandLog, f32) {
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
            let (r, st) = simulate_split_faults(&qp, &qp, V3::ZERO, &sc, ground, 0.0, false, att, PositionGains::default(), faults(c, rules, no_floor));
            (r, st)
        }
        _ => {
            let (mut sc, imu, start, lh) = e2_case(e2_hover, E2_INDEX);
            sc.duration = DURATION;
            let run = OutRun::scenario(&lh, OutState::tilt(TiltPosParams::default(), e2_start().p + E2_P0_ERR), true, None);
            let (r, st, _, _) = simulate_out_faults(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &run, None, None, faults(c, rules, no_floor));
            (r, st)
        }
    };
    let (rep, st) = r;
    let last = rep.trace.last().expect("a trace");
    (st.land, (last.p - last.p_des).norm())
}

/// P7 on a no-trigger row (E1-sim-land's line): the latch stays Continue and the true |p - p_des| at the end is under
/// 0.10 m. Public for bin/izone2 (session 32), which scores its Land rows with these.
pub fn p7_line(g: &LandLog, end_err: f32) -> bool {
    g.land_at.is_none() && g.kill_at.is_none() && end_err < 0.10
}
/// A trigger row's x-y distance from the hold point at first contact, the time from first contact to touchdown, and
/// P1-P6, P8, P9 in that order (E1-sim-land's and E1-sim-land2's lines).
pub fn trigger_lines(g: &LandLog) -> (f32, Option<f32>, [bool; 8]) {
    let xy = g.hold.map_or(f32::NAN, |h| ((g.contact_x - h.x).powi(2) + (g.contact_y - h.y).powi(2)).sqrt());
    let p1 = g.land_at.is_some_and(|t| t >= T0 && t - T0 <= 0.6) && g.kill_at.is_none();
    let p2 = g.touchdown_at.is_some();
    let p3 = g.contact_at.is_some() && g.contact_vz >= -0.5;
    let p4 = g.contact_at.is_some() && g.contact_tilt <= 0.2;
    let p5 = g.contact_at.is_some() && xy <= 0.15;
    let p6 = g.touchdown_at.is_some() && g.cmd_after_touchdown == 0 && g.contact_at.is_some() && g.z_max_after_contact <= 0.05;
    let p8 = g.touchdown_at.is_none_or(|td| g.contact_at.is_some_and(|tc| td >= tc));
    let dt_c = match (g.touchdown_at, g.contact_at) {
        (Some(td), Some(tc)) => Some(td - tc),
        _ => None,
    };
    let p9 = dt_c.is_some_and(|d| d <= 2.0);
    (xy, dt_c, [p1, p2, p3, p4, p5, p6, p8, p9])
}

pub fn yes(b: bool) -> &'static str {
    if b { "PASS" } else { "FAIL" }
}
pub fn opt(x: Option<f32>) -> String {
    x.map_or("-".into(), |v| format!("{v:.3}"))
}


/// `--diag`: NOT registered, attribution only (forecast 9837c83, written after the recorded result ec2005d). L3 with the
/// thrust rule alone, floor off and on: the height controller's terms at every position update from first contact to
/// touchdown. Void unless P + D + I + g, times the body z's world z, over g, is the recorded thrust ratio within 1e-3.
fn diag() {
    println!("DIAGNOSTIC (not registered; attribution of E1-sim-land2's P9 miss, no pass line) | {}", provenance::line());
    let qp = QuadParams::micro45();
    let g = PositionGains::default();
    println!("gains kp_z {} kd_z {} ki_z {} | terms in m/s^2 | thrust/mg as commanded", g.kp_z, g.kd_z, g.ki_z);
    let mut worst = 0.0f32;
    for nf in [true, false] {
        for c in [Case::Knock, Case::Stale, Case::Battery, Case::Geofence] {
            let (mut sc, imu, start, lh) = e2_case(e2_hover, E2_INDEX);
            sc.duration = DURATION;
            let run = OutRun::scenario(&lh, OutState::tilt(TiltPosParams::default(), e2_start().p + E2_P0_ERR), true, None);
            let f = faults(c, Rules::Thrust, nf);
            let mut ctrl = Vec::new();
            let (_, st, _, _) = simulate_out_rec(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &run, None, None, f, Some(&mut ctrl));
            let (Some(tc), Some(td)) = (st.land.contact_at, st.land.touchdown_at) else {
                println!("floor {} {c:?}: no contact or no touchdown", if nf { "off" } else { "on" });
                continue;
            };
            let terms = |x: &CtrlSample| {
                let p = g.kp_z * (x.sp.z - x.p_fb.z);
                let d = g.kd_z * (x.vsp.z - x.v_fb.z);
                let i = g.ki_z * x.integ.z;
                (p, d, i)
            };
            let win: Vec<&CtrlSample> = ctrl.iter().filter(|x| x.t >= tc && x.t < td).collect();
            for x in &win {
                let (p, d, i) = terms(x);
                worst = worst.max(((p + d + i + GRAVITY) * x.zb.z / GRAVITY - x.thrust_ratio).abs());
            }
            println!("floor {} {c:?}: contact {tc:.3} s, touchdown {td:.3} s, {} updates", if nf { "off" } else { "on" }, win.len());
            println!("  {:>8} | {:>9} {:>8} {:>8} {:>8} | {:>8} {:>8}", "t - tc", "thrust/mg", "P", "D", "I", "z_hat", "vz_hat");
            let mut picks: Vec<&CtrlSample> = [0.5f32, 1.0, 2.0, 3.0, 4.0]
                .iter()
                .filter_map(|&dt| win.iter().find(|x| x.t >= tc + dt).copied())
                .collect();
            picks.extend(win.last().copied());
            for x in picks {
                let (p, d, i) = terms(x);
                println!("  {:>8.2} | {:>9.3} {:>8.3} {:>8.3} {:>8.3} | {:>8.4} {:>8.4}", x.t - tc, x.thrust_ratio, p, d, i, x.p_fb.z, x.v_fb.z);
            }
            let med = |mut v: Vec<f32>| {
                v.sort_by(|a, b| a.partial_cmp(b).unwrap());
                v[v.len() / 2]
            };
            let after: Vec<&CtrlSample> = win.iter().filter(|x| x.t >= tc + 0.5).copied().collect();
            println!(
                "  median from tc + 0.5 s: thrust/mg {:.3}, P {:.3}, D {:.3}, I {:.3}, z_hat {:.4}, vz_hat {:.4}",
                med(after.iter().map(|x| x.thrust_ratio).collect()),
                med(after.iter().map(|x| terms(x).0).collect()),
                med(after.iter().map(|x| terms(x).1).collect()),
                med(after.iter().map(|x| terms(x).2).collect()),
                med(after.iter().map(|x| x.p_fb.z).collect()),
                med(after.iter().map(|x| x.v_fb.z).collect())
            );
        }
    }
    println!("sum check: largest |(P + D + I + g) zb_z / g - thrust/mg| = {worst:.2e}: {}", if worst <= 1e-3 { "held" } else { "FAILED, VOID" });
}

fn main() {
    if std::env::args().any(|a| a == "--diag") {
        diag();
        return;
    }
    let t_start = std::time::Instant::now();
    println!(
        "E1-sim-land2 | domain: L1 ideal-state sim; L2 estimated-attitude, ideal-position sim; L3 estimated-state sim \
         (closed loop); every parameter PLACEHOLDER, the thrust rule's and the floor's included | {}",
        provenance::line()
    );
    let (lp, lim, tt) = (LandParams::default(), Limits::default(), ThrustTouchParams::default());
    println!("Land {lp:?} | failsafe {lim:?} | thrust rule {tt:?} | default rules {:?}", LandRules::default());
    println!("triggers at t0 = {T0} s, knock {KNOCK} rad about world x | {DURATION} s | seeds L1/L2 {SEED} (accel {ACCEL_SEED}), L3 e2_case(e2_hover, {E2_INDEX})");
    // K0: the registered values (docs/EXPERIMENTS.md, "E1-sim-land registration" and "E1-sim-land2 registration").
    let k0 = lp == LandParams { rate: 0.3, z_min: -0.1, floor_z: 0.05, still_speed: 0.05, still_time: 0.2 }
        && (lim.max_tilt, lim.setpoint_timeout, lim.kill_tilt) == (1.2, 0.5, 2.0)
        && tt == ThrustTouchParams { thrust_frac: 0.9, band: 0.05, time: 0.5 }
        && LandRules::default() == LandRules { still: true, thrust: Some(tt) };
    println!("K0 Land, failsafe and thrust-rule parameters are the registered ones: {}", if k0 { "held" } else { "FAILED" });
    if !k0 {
        println!("VOID: no rows.");
        std::process::exit(2);
    }
    let cases = [Case::Knock, Case::Stale, Case::Battery, Case::Geofence, Case::NoTrigger];
    let mut jobs: Vec<(Rules, bool, usize, Case)> = Vec::new();
    for r in [Rules::Existing, Rules::Thrust, Rules::Both] {
        for nf in [false, true] {
            for l in [1usize, 2, 3] {
                for c in cases {
                    jobs.push((r, nf, l, c));
                }
            }
        }
    }
    let res: Vec<(LandLog, f32)> = std::thread::scope(|s| {
        let hs: Vec<_> = jobs.iter().map(|&(r, nf, l, c)| s.spawn(move || row(l, c, r, nf))).collect();
        hs.into_iter().map(|h| h.join().unwrap()).collect()
    });
    println!(
        "{:<8} {:<5} {:<3} {:<9} | {:>7} {:>6} {:>9} {:>9} | {:>8} {:>8} {:>8} {:>8} {:>5} | P1   P2   P3   P4   P5   P6   | P8   P9   | by     td-contact thrust/mg | P7 (|p - p_des| at end)",
        "rules", "floor", "row", "case", "Land at", "Kill", "touchdown", "contact", "vz m/s", "tilt rad", "xy m", "z max", "cmds"
    );
    let (mut all_trig, mut all_ctrl, mut n_trig, mut n_ctrl) = (true, true, 0, 0);
    for (&(r, nf, l, c), &(g, end_err)) in jobs.iter().zip(&res) {
        let lead = format!("{:<8} {:<5} ", format!("{r:?}"), if nf { "off" } else { "on" });
        let scored = r != Rules::Existing;
        if c == Case::NoTrigger {
            let p7 = p7_line(&g, end_err);
            if scored {
                all_ctrl &= p7;
                n_ctrl += 1;
            }
            println!(
                "{lead}L{l}  {:<9} | {:>7} {:>6} {:>9} {:>9} | {:>48} | P7 {} ({:.4} m)",
                format!("{c:?}"), opt(g.land_at), opt(g.kill_at), opt(g.touchdown_at), opt(g.contact_at), "", yes(p7), end_err
            );
            continue;
        }
        let (xy, dt_c, [p1, p2, p3, p4, p5, p6, p8, p9]) = trigger_lines(&g);
        if scored {
            all_trig &= p1 && p2 && p3 && p4 && p5 && p6 && p8 && p9;
            n_trig += 1;
        }
        let by = match g.touchdown_by {
            Some(TouchRule::Still) => "still",
            Some(TouchRule::Thrust) => "thrust",
            None => "-",
        };
        let thr = if g.touchdown_at.is_some() { format!("{:.3}", g.touchdown_thrust) } else { "-".into() };
        println!(
            "{lead}L{l}  {:<9} | {:>7} {:>6} {:>9} {:>9} | {:>8.3} {:>8.3} {:>8.3} {:>8.4} {:>5} | {} {} {} {} {} {} | {} {} | {:<6} {:>10} {:>9} |",
            format!("{c:?}"), opt(g.land_at), opt(g.kill_at), opt(g.touchdown_at), opt(g.contact_at), g.contact_vz, g.contact_tilt, xy,
            g.z_max_after_contact, g.cmd_after_touchdown, yes(p1), yes(p2), yes(p3), yes(p4), yes(p5), yes(p6), yes(p8), yes(p9), by, opt(dt_c), thr
        );
    }
    // K3: L1 never reads the accelerometer, so its rows are the same with the floor on and off, in every rule set.
    let mut k3 = true;
    for (i, &(r, nf, l, c)) in jobs.iter().enumerate() {
        if l == 1 && !nf {
            let j = jobs.iter().position(|&x| x == (r, true, 1, c)).unwrap();
            k3 &= format!("{:?} {}", res[i].0, res[i].1.to_bits()) == format!("{:?} {}", res[j].0, res[j].1.to_bits());
        }
    }
    println!("K3 L1 rows equal with the floor on and off, every rule set: {}", if k3 { "held" } else { "FAILED" });
    println!("P1-P6, P8, P9, all {n_trig} trigger rows of the thrust and both sets: {}", yes(all_trig));
    println!("P7, all {n_ctrl} controls of the thrust and both sets: {}", yes(all_ctrl));
    println!("E1-sim-land2: {}", if !k3 { "VOID (K3 failed)" } else if all_trig && all_ctrl { "PASS" } else { "FAIL" });
    println!("elapsed {:.1} s", t_start.elapsed().as_secs_f32());
}
