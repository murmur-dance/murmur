//! E9-sim-izone2 (session 32, #37): the position integrator's stillness rule on z alone (`PositionGains::z_rule()`)
//! against a plant heavier or lighter than the firmware's mass, on throws and on Land. Registered in docs/EXPERIMENTS.md
//! (commit 0699601) before this binary or the rule existed. The throws are bin/throw_izone's harness (E9-sim-izone) and
//! the Land rows bin/hover_land2's (E1-sim-land2), both through `murmur_sim::exp`, with the plant's mass and the gains as
//! knobs. Domain: throws, release heading and tilt IMU- and Lighthouse-model sim, recovery estimated-attitude,
//! ideal-position sim; Land, L1 ideal-state, L2 estimated-attitude ideal-position, L3 estimated-state sim (closed loop).
//! Every number is PLACEHOLDER. Truth varies (plant mass, max thrust fixed); the firmware keeps micro45's mass.
//! Controls (mismatch: VOID, exit code 2): C1-C3 and C4 before any throw row, K1 before any Land row is scored.
use murmur_core::control::PositionGains;
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_core::land::TouchRule;
use murmur_core::math::{Quat, V3};
use murmur_core::tiltpos::TiltPosParams;
use murmur_sim::exp::hover_land2::{self as hl, Case, Rules};
use murmur_sim::exp::throw_izone::{self as ti, RowOut};
use murmur_sim::*;

/// The zone-only rule, named explicitly so it does not follow the default.
fn zone_only() -> PositionGains {
    PositionGains { i_still_time: f32::INFINITY, i_still_z: false, ..PositionGains::default() }
}
const LAND_MASSES: [f32; 7] = [0.7, 0.9, 1.0, 1.15, 1.2, 1.25, 1.3];
/// The masses the Land lines (L5, L6) score; x 0.7 and x 1.0 are reported.
const LINE_MASSES: [f32; 5] = [0.9, 1.15, 1.2, 1.25, 1.3];
const CASES: [Case; 5] = [Case::Knock, Case::Stale, Case::Battery, Case::Geofence, Case::NoTrigger];

fn line(name: &str, r: &RowOut) {
    println!(
        "{name} | H {:.3} T {:.3} B {} | sum {} / {} | refused {} early {} missed {} | conditions under 285 {} | M {:.3}",
        r.h, r.t, r.b, r.sum_ok, r.sum_crash, r.refused, r.early, r.missed, ti::failing(r), ti::margin(r.h, r.t, r.b)
    );
}

/// One Land row: bin/hover_land2's `row`, with the plant's mass x `x` (the model micro45) and the position gains `g`.
/// L3 flies `simulate_out_split`, which is `simulate_out_faults` when plant = model and `g` is the default.
fn land_row(l: usize, c: Case, rules: Rules, no_floor: bool, x: f32, g: PositionGains) -> (LandLog, f32) {
    let model = QuadParams::micro45();
    let mut plant = QuadParams::micro45();
    plant.af.mass *= x;
    let f = hl::faults(c, rules, no_floor);
    let (rep, st) = match l {
        1 | 2 => {
            let sc = Scenario { duration: hl::DURATION, setpoint: hl::hover, yaw: 0.0, disturbance: hl::none, gyro_noise: 0.05, seed: hl::SEED };
            let att = if l == 1 {
                Attitude::Truth
            } else {
                Attitude::EstimatedThrowPolicy {
                    imu: ImuParams { gyro_bias: V3::ZERO, accel_noise: 0.05, accel_seed: hl::ACCEL_SEED },
                    gains: MahonyGains::default(),
                    policy: ThrowAccelPolicy::default(),
                }
            };
            let ground = State { p: V3::ZERO, v: V3::ZERO, q: Quat::IDENTITY, w: V3::ZERO, thrust: [0.0; 4] };
            simulate_split_faults(&plant, &model, V3::ZERO, &sc, ground, 0.0, false, att, g, f)
        }
        _ => {
            let (mut sc, imu, start, lh) = e2_case(e2_hover, hl::E2_INDEX);
            sc.duration = hl::DURATION;
            let run = OutRun::scenario(&lh, OutState::tilt(TiltPosParams::default(), e2_start().p + E2_P0_ERR), true, None);
            let (r, st, _, _) = simulate_out_split(&plant, &model, g, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &run, None, None, f, None);
            (r, st)
        }
    };
    let last = rep.trace.last().expect("a trace");
    (st.land, (last.p - last.p_des).norm())
}

#[derive(Clone, Copy, PartialEq)]
struct Job {
    zrule: bool,
    x: f32,
    rules: Rules,
    nf: bool,
    l: usize,
    c: Case,
}
fn jobs() -> Vec<Job> {
    let mut v = Vec::new();
    for zrule in [false, true] {
        for x in LAND_MASSES {
            for rules in [Rules::Existing, Rules::Thrust, Rules::Both] {
                for nf in [false, true] {
                    for l in [1usize, 2, 3] {
                        for c in CASES {
                            v.push(Job { zrule, x, rules, nf, l, c });
                        }
                    }
                }
            }
        }
    }
    v
}
/// Field for field, the end error to the bit.
fn same(a: &(LandLog, f32), b: &(LandLog, f32)) -> bool {
    format!("{:?} {}", a.0, a.1.to_bits()) == format!("{:?} {}", b.0, b.1.to_bits())
}
/// A row's lines: P1-P6, P8, P9 on a trigger row, P7 alone on a no-trigger row.
fn lines(c: Case, r: &(LandLog, f32)) -> Vec<(&'static str, bool)> {
    if c == Case::NoTrigger {
        return vec![("P7", hl::p7_line(&r.0, r.1))];
    }
    let (_, _, p) = hl::trigger_lines(&r.0);
    ["P1", "P2", "P3", "P4", "P5", "P6", "P8", "P9"].into_iter().zip(p).collect()
}

fn main() {
    let t_start = std::time::Instant::now();
    let (cand, zone, still) = (PositionGains::z_rule(), zone_only(), PositionGains::still_rule());
    println!(
        "E9-sim-izone2 | domain: throws, heading/tilt IMU- and Lighthouse-model sim, recovery estimated-attitude, ideal-position sim; \
         Land L1 ideal-state, L2 estimated-attitude ideal-position, L3 estimated-state sim (closed loop); every parameter PLACEHOLDER; \
         plant mass varies, firmware mass nominal | {}",
        provenance::line()
    );
    println!("candidate (z rule) {cand:?}");
    println!("zone-only {zone:?}");
    println!("stillness rule (E9-sim-izone) {still:?}");
    println!(
        "seeds: throws as E9-sim-izone (bin/throw_izone: IC 42, bias dir {}, hand {}, motion {}, pre-release {} / {}, flight 11 / {}, post-release gyro {}, \
         cover {}, Lighthouse {} / {}, accel bias dir {}; n={} x 48 conditions); Land as E1-sim-land2 (L1/L2 {} accel {}, L3 e2_case(e2_hover, {}), t0 {} s, {} s)",
        ti::BIAS_DIR_SEED, ti::HAND_DIR_SEED, ti::MOTION_SEED, ti::PRE_GYRO_SEED, ti::PRE_ACCEL_SEED, ti::ACCEL_SEED, ti::POST_GYRO_SEED,
        ti::COVER_SEED, ti::LH_PRE_SEED, ti::LH_FLIGHT_SEED, ti::ACCEL_BIAS_SEED, ti::N, hl::SEED, hl::ACCEL_SEED, hl::E2_INDEX, hl::T0, hl::DURATION
    );
    let k = |g: PositionGains| ti::Knobs { gains: g, ..ti::nominal() };

    // ---- Throw controls C1-C4.
    let c1 = ti::run_row(&k(zone));
    let c2 = ti::run_row(&ti::heavy(1.3, zone));
    let c3 = ti::run_row(&ti::heavy(1.15, zone));
    let c4 = ti::run_row(&ti::heavy(1.3, still));
    let mut void = Vec::new();
    // C1-C3's references: E9-sim-sens's nominal row and its #9 rows at x 1.3 and 1.15, run by bin/throw_sens's harness at
    // this commit (as bin/throw_izone's C1-C3). C4's: E9-sim-izone's recorded "fix x 1.3" row (docs/EXPERIMENTS.md).
    let mut want: Vec<(String, String, usize, usize, usize)> = [None, Some((9, 1.3)), Some((9, 1.15))].map(refrows::sens_row).to_vec();
    want.push(("0.037".into(), "0.018".into(), 279, 13_393, 384));
    for ((name, r), (h, t, b, ok, cr)) in [("C1 zone-only nominal", &c1), ("C2 zone-only x 1.3", &c2), ("C3 zone-only x 1.15", &c3), ("C4 stillness rule x 1.3", &c4)].into_iter().zip(want) {
        let good = format!("{:.3}", r.h) == h && format!("{:.3}", r.t) == t && r.b == b && r.sum_ok == ok && r.sum_crash == cr;
        println!("{name}: H {:.3} T {:.3} B {} sum {} / {} (want {h}, {t}, {b}, {ok} / {cr}): {}", r.h, r.t, r.b, r.sum_ok, r.sum_crash, if good { "ok" } else { "MISMATCH" });
        if !good {
            void.push(name);
        }
    }
    if !void.is_empty() {
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }

    // ---- Throw rows.
    let nom = ti::run_row(&k(cand));
    let l1: Vec<(f32, RowOut)> = [0.9, 1.15, 1.2, 1.25, 1.3].iter().map(|&x| (x, ti::run_row(&ti::heavy(x, cand)))).collect();
    let z09 = ti::run_row(&ti::heavy(0.9, zone));
    let z12 = ti::run_row(&ti::heavy(1.2, zone));
    let z125 = ti::run_row(&ti::heavy(1.25, zone));
    let extra: Vec<(f32, RowOut)> = [0.7, 1.4, 1.5].iter().map(|&x| (x, ti::run_row(&ti::heavy(x, cand)))).collect();
    println!("\nthrow rows: name | H T B | sum ok / crash | refused early missed | conditions under 285 | M");
    line("candidate nominal", &nom);
    for (x, r) in &l1 {
        line(&format!("candidate x {x}"), r);
    }
    line("zone-only nominal (C1)", &c1);
    line("zone-only x 0.9", &z09);
    line("zone-only x 1.15 (C3)", &c3);
    line("zone-only x 1.2", &z12);
    line("zone-only x 1.25", &z125);
    line("zone-only x 1.3 (C2)", &c2);
    line("stillness rule x 1.3 (C4)", &c4);
    for (x, r) in &extra {
        line(&format!("candidate x {x} (reported)"), r);
    }
    let rows = std::iter::once(&nom).chain(l1.iter().map(|x| &x.1)).chain(extra.iter().map(|x| &x.1)).chain([&c2, &c3, &c4, &z09, &z12, &z125]);
    let a_all = rows.into_iter().all(|r| ti::a_equal(r, &c1));
    println!("info: every row's release heading and tilt bit-equal to C1 (plant-only rows): {}", if a_all { "yes" } else { "NO" });
    println!(
        "info: candidate bit-equal to zone-only, throw by throw: x 0.9 {}, x 1.15 {}, x 1.2 {}, x 1.25 {}, x 1.3 {}",
        ti::b_equal(&l1[0].1, &z09),
        ti::b_equal(&l1[1].1, &c3),
        ti::b_equal(&l1[2].1, &z12),
        ti::b_equal(&l1[3].1, &z125),
        ti::b_equal(&l1[4].1, &c2)
    );

    // ---- Land rows.
    let js = jobs();
    let mut res: Vec<(LandLog, f32)> = Vec::with_capacity(js.len());
    for chunk in js.chunks(90) {
        let out: Vec<(LandLog, f32)> = std::thread::scope(|s| {
            let hs: Vec<_> = chunk.iter().map(|&j| s.spawn(move || land_row(j.l, j.c, j.rules, j.nf, j.x, if j.zrule { cand } else { zone }))).collect();
            hs.into_iter().map(|h| h.join().unwrap()).collect()
        });
        res.extend(out);
    }
    let at = |j: Job| res[js.iter().position(|&x| x == j).unwrap()];
    // K1: at x 1.0 under the zone-only rule, every row equals bin/hover_land2's at this commit, field for field.
    let mut k1 = 0;
    for &j in js.iter().filter(|j| !j.zrule && j.x == 1.0) {
        k1 += same(&at(j), &hl::row(j.l, j.c, j.rules, j.nf)) as usize;
    }
    println!("\nK1 Land rows at x 1.0, zone-only, equal bin/hover_land2's field for field: {k1} of 90: {}", if k1 == 90 { "held" } else { "FAILED" });
    if k1 != 90 {
        println!("CONTROL MISMATCH (K1): the Land rows are VOID");
        std::process::exit(2);
    }
    println!("Land rows: rule mass rules floor loop case | Land at, touchdown, contact | lines | by, touchdown - contact, thrust / model m g | |p - p_des| at end");
    for (&j, r) in js.iter().zip(&res) {
        let g = &r.0;
        let ls: Vec<String> = lines(j.c, r).into_iter().map(|(n, ok)| format!("{n} {}", if ok { "ok" } else { "FAIL" })).collect();
        let (_, dt_c, _) = hl::trigger_lines(g);
        let by = match g.touchdown_by {
            Some(TouchRule::Still) => "still",
            Some(TouchRule::Thrust) => "thrust",
            None => "-",
        };
        let thr = if g.touchdown_at.is_some() { format!("{:.3}", g.touchdown_thrust) } else { "-".into() };
        println!(
            "{} x {} {:?} {} L{} {:?} | {} {} {} | {} | {} {} {} | {:.4}",
            if j.zrule { "candidate" } else { "zone-only" },
            j.x,
            j.rules,
            if j.nf { "off" } else { "on" },
            j.l,
            j.c,
            hl::opt(g.land_at),
            hl::opt(g.touchdown_at),
            hl::opt(g.contact_at),
            ls.join(" "),
            by,
            hl::opt(dt_c),
            thr,
            r.1
        );
    }

    // ---- Lines.
    let pf = |b: bool| if b { "PASS" } else { "FAIL" };
    let l1_ok = l1.iter().all(|(_, r)| r.b >= ti::LINE_OK && ti::margin(r.h, r.t, r.b) >= 0.0);
    println!("\nL1 (candidate: B >= 285 in all 48 and M >= 0 at x 0.9, 1.15, 1.2, 1.25, 1.3): {}", pf(l1_ok));
    let l2_throw = ti::b_equal(&nom, &c1) && nom.b == c1.b && nom.sum_ok == c1.sum_ok && nom.sum_crash == c1.sum_crash;
    let l2_land = js.iter().filter(|j| j.zrule && j.x == 1.0).filter(|&&j| same(&at(j), &at(Job { zrule: false, ..j }))).count();
    println!("L2 (candidate nominal throws bit-equal to zone-only: {}; Land rows at x 1.0 field for field: {l2_land} of 90): {}", l2_throw, pf(l2_throw && l2_land == 90));
    let scored = |j: &&Job| j.zrule && j.rules != Rules::Existing && LINE_MASSES.contains(&j.x);
    let (mut l5_n, mut l5_bad) = (0, Vec::new());
    let (mut l6_n, mut l6_bad) = (0, Vec::new());
    for &j in js.iter().filter(scored) {
        let (rc, rz) = (at(j), at(Job { zrule: false, ..j }));
        let tag = format!("x {} {:?} {} L{} {:?}", j.x, j.rules, if j.nf { "off" } else { "on" }, j.l, j.c);
        if j.c != Case::NoTrigger {
            l5_n += 1;
            if !hl::trigger_lines(&rc.0).2[6] {
                l5_bad.push(tag.clone());
            }
        }
        for ((n, okc), (_, okz)) in lines(j.c, &rc).into_iter().zip(lines(j.c, &rz)) {
            l6_n += 1;
            if okz && !okc {
                l6_bad.push(format!("{tag} {n}"));
            }
        }
    }
    println!("L5 (candidate: P8 in the {l5_n} trigger rows of the thrust and both sets at x 0.9-1.3): {} {:?}", pf(l5_bad.is_empty()), l5_bad);
    println!("L6 (no line that holds under zone-only fails under the candidate; {l6_n} row-lines): {} {:?}", pf(l6_bad.is_empty()), l6_bad);
    // Reported: per rule and mass, how many of the trigger rows of the thrust and both sets hold P8 and P9, and P7 on their
    // no-trigger rows; and the touchdown - contact range on the thrust-alone rows.
    println!("\nreported: rule mass | thrust and both sets: P8 / P9 of the 48 trigger rows, P7 of the 12 no-trigger rows | thrust alone: touchdown - contact min-max s");
    for zrule in [false, true] {
        for x in LAND_MASSES {
            let sel: Vec<(Job, (LandLog, f32))> = js.iter().zip(&res).filter(|(j, _)| j.zrule == zrule && j.x == x && j.rules != Rules::Existing).map(|(j, r)| (*j, *r)).collect();
            let trig: Vec<&(Job, (LandLog, f32))> = sel.iter().filter(|(j, _)| j.c != Case::NoTrigger).collect();
            let p8 = trig.iter().filter(|(_, r)| hl::trigger_lines(&r.0).2[6]).count();
            let p9 = trig.iter().filter(|(_, r)| hl::trigger_lines(&r.0).2[7]).count();
            let p7 = sel.iter().filter(|(j, r)| j.c == Case::NoTrigger && hl::p7_line(&r.0, r.1)).count();
            let d: Vec<f32> = trig.iter().filter(|(j, _)| j.rules == Rules::Thrust).filter_map(|(_, r)| hl::trigger_lines(&r.0).1).collect();
            let (lo, hi) = (d.iter().cloned().fold(f32::INFINITY, f32::min), d.iter().cloned().fold(f32::NEG_INFINITY, f32::max));
            println!(
                "{} x {x} | P8 {p8} / {} P9 {p9} / {} P7 {p7} / {} | thrust alone {:.3}-{:.3} s ({} of {} touched down)",
                if zrule { "candidate" } else { "zone-only" },
                trig.len(),
                trig.len(),
                sel.len() - trig.len(),
                lo,
                hi,
                d.len(),
                trig.iter().filter(|(j, _)| j.rules == Rules::Thrust).count()
            );
        }
    }
    let all = l1_ok && l2_throw && l2_land == 90 && l5_bad.is_empty() && l6_bad.is_empty();
    println!("\nL3 is the identity diff and L4 is sim/tests/izone2.rs (not this binary). L1, L2, L5, L6 together: {}", pf(all));
    println!("wall {:.0} s", t_start.elapsed().as_secs_f64());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_rules_are_the_registered_ones() {
        let (z, c, s) = (zone_only(), PositionGains::z_rule(), PositionGains::still_rule());
        assert!(z.i_still_time.is_infinite() && !z.i_still_z && z.i_zone == 0.3);
        assert!(c.i_still_time == 0.5 && c.i_still_speed == 0.3 && c.i_still_z && c.i_zone == 0.3);
        assert!(s.i_still_time == 0.5 && !s.i_still_z);
        assert!(z.kp_z == c.kp_z && z.ki_z == c.ki_z && z.i_limit == c.i_limit && z.kp_xy == c.kp_xy);
    }

    #[test]
    fn the_land_jobs_are_two_rules_by_seven_masses_by_ninety() {
        let js = jobs();
        assert_eq!(js.len(), 2 * 7 * 90);
        assert_eq!(js.iter().filter(|j| j.zrule && LINE_MASSES.contains(&j.x) && j.rules != Rules::Existing && j.c != Case::NoTrigger).count(), 240);
        assert_eq!(js.iter().filter(|j| j.zrule && LINE_MASSES.contains(&j.x) && j.rules != Rules::Existing && j.c == Case::NoTrigger).count(), 60);
    }
}
