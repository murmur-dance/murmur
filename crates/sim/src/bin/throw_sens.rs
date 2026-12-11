//! E9-sim-sens (session 14, #34): which PLACEHOLDER could break the throw line. Each of 32 parameters of the truth is
//! varied alone, the rest nominal, with the firmware (controller, mixer, estimator, calibration, D3, the gated fit) left at
//! its nominal values. Registered in docs/EXPERIMENTS.md (commit 86c748c) before this binary existed. The base is
//! E9-sim-lh2's main row (bin/throw_lh2: same draws, seeds and path; (a) and (b1)).
//! Domain: (a) IMU- and Lighthouse-model sim; (b1) estimated-attitude, ideal-position sim. Every number is PLACEHOLDER,
//! the plausible ranges included.
//! Controls (mismatch: VOID, exit code 2, before any sweep row): C1 nominal = E9-sim-lh2 main; C2 baseline / 3 = its
//! rectangle / 3; C3 cover f 0.5 = its f 0.5; C5 every plant-only row's (a) bit-equal to nominal. C4 is the identity diff.
use murmur_core::detect::{TorqueParams, D3_K_TOL};
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_sim::*;
use murmur_sim::exp::throw_sens::*;

fn main() {
    if std::env::args().any(|a| a == "--diag") {
        diag();
        return;
    }
    let t_start = std::time::Instant::now();
    let n = nominal();
    println!(
        "E9-sim-sens | domain: (a) IMU- and Lighthouse-model sim; (b1) estimated-attitude, ideal-position sim; every parameter and range PLACEHOLDER; \
         truth varies, firmware nominal | {}",
        provenance::line()
    );
    let l = lh_of(&n, LH_PRE_SEED);
    println!(
        "nominal = E9-sim-lh2 main: micro45 (PLACEHOLDER) mass {} kg inertia {:?} tau {} s max thrust {} N; {:?}; {:?}; {:?}; D3 {:?} k_tol {D3_K_TOL}; arm {ARM} s",
        n.plant.af.mass,
        n.plant.af.inertia,
        n.plant.motor_tau,
        n.plant.geom.max_thrust,
        MahonyGains::default(),
        ThrowAccelPolicy::default(),
        murmur_core::gyrocal::CalParams::default(),
        TorqueParams::default()
    );
    println!(
        "Lighthouse: rule {:?}, receiver {:?}, sigma {} (fit {}), period {} offsets {:?}, sensor fov {:.4} rad, station fov {:?}, fit {:?}; cover f {F_MAIN}, dropout {DROPOUT_MAIN} s",
        l.rule, l.rx, l.sigma, l.fix.sigma, l.period, l.offset, l.sensor_fov, l.station_fov, l.fix
    );
    println!(
        "seeds: IC 42, bias dir {BIAS_DIR_SEED}, hand {HAND_DIR_SEED}, motion {MOTION_SEED}, pre-release {PRE_GYRO_SEED} / {PRE_ACCEL_SEED}, flight 11 / {ACCEL_SEED}, \
         post-release gyro {POST_GYRO_SEED}, cover {COVER_SEED}, Lighthouse {LH_PRE_SEED} / {LH_FLIGHT_SEED}, accel bias dir {ACCEL_BIAS_SEED} (new); n={N} x 48 conditions"
    );
    println!("margin M = min(1 - H / {SPEC_HEADING}, 1 - T / {SPEC_TILT}, 1 - (300 - B) / 15); F = fraction of the plausible range with M < 0");

    // ---- Controls C1-C3 before any sweep row.
    let base = run_row(&n);
    let rect3 = run_row(&Knobs { rx: Some((0.010, 0.005)), ..n });
    let f05 = run_row(&Knobs { f: 0.5, ..n });
    let mut void = Vec::new();
    // C1-C3's references: E9-sim-lh2's main, "rect /3 (10 x 5 mm)" and "cover f 0.5" rows, run by `bin/throw_lh2`'s harness
    // at this commit (session 31, #50; until then pinned here).
    let want = ["main", "rect /3 (10 x 5 mm)", "cover f 0.5"].map(refrows::lh2_row);
    for ((name, r), (h, wb, wok, wcr)) in [("C1 nominal", &base), ("C2 baseline / 3", &rect3), ("C3 cover f 0.5", &f05)].into_iter().zip(want) {
        let ok = format!("{:.3}", r.h) == h && r.b == wb && r.sum_ok == wok && r.sum_crash == wcr;
        println!("{name}: H {:.3} (want {h}), B {}, sum {} / {} (want {wb}, {} / {}): {}", r.h, r.b, r.sum_ok, r.sum_crash, refrows::thousands(wok), refrows::thousands(wcr), if ok { "ok" } else { "MISMATCH" });
        if !ok {
            void.push(name);
        }
    }
    if !void.is_empty() {
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }
    let m0 = margin(base.h, base.t, base.b);

    // ---- Every row (C5 checked before any is printed).
    let ps = params();
    let mut outs: Vec<Vec<(f64, RowOut)>> = Vec::new();
    for p in &ps {
        let mut v = Vec::new();
        for (x, k) in &p.rows {
            v.push((*x, run_row(k)));
        }
        outs.push(v);
    }
    let c5: Vec<String> = ps
        .iter()
        .zip(&outs)
        .filter(|(p, _)| p.plant_only)
        .flat_map(|(p, v)| v.iter().filter(|(_, r)| !a_equal(r, &base)).map(move |(x, _)| format!("#{} at {x}", p.id)))
        .collect();
    println!("C5 plant-only rows with (a) bit-equal to nominal: {}", if c5.is_empty() { "all".to_string() } else { format!("MISMATCH {}", c5.join(", ")) });
    if !c5.is_empty() {
        println!("CONTROL MISMATCH (C5): this run is VOID");
        std::process::exit(2);
    }

    println!("\nrows: param | value | H T B | sum ok / crash | refused early missed | fixes table / held / flight per throw | M | (a) = nominal");
    println!(
        "nominal | - | {:.3} {:.3} {} | {} / {} | {} {} {} | {:.0} / {:.0} / {:.0} | {:.3} | -",
        base.h, base.t, base.b, base.sum_ok, base.sum_crash, base.refused, base.early, base.missed, base.fixes.0, base.fixes.1, base.fixes.2, m0
    );
    let mut summary = Vec::new();
    for (p, v) in ps.iter().zip(&outs) {
        let mut pts = vec![(p.x0, m0)];
        for (x, r) in v {
            let m = margin(r.h, r.t, r.b);
            pts.push((*x, m));
            println!(
                "#{} {} | {} | {:.3} {:.3} {} | {} / {} | {} {} {} | {:.0} / {:.0} / {:.0} | {:.3} | {}",
                p.id,
                p.name,
                x,
                r.h,
                r.t,
                r.b,
                r.sum_ok,
                r.sum_crash,
                r.refused,
                r.early,
                r.missed,
                r.fixes.0,
                r.fixes.1,
                r.fixes.2,
                m,
                if a_equal(r, &base) { "yes" } else { "no" }
            );
        }
        let in_plaus: Vec<f64> = pts.iter().filter(|q| q.0 >= p.lo - 1e-12 && q.0 <= p.hi + 1e-12).map(|q| q.1).collect();
        let m_hi = in_plaus.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        let (f, m_plaus, m_all, breaks) = rank_stats(&mut pts, p.lo, p.hi);
        summary.push((p.id, p.name, f, m_plaus, m_hi, m_all, breaks, p.lo, p.hi));
    }
    summary.sort_by(|a, b| b.2.partial_cmp(&a.2).unwrap().then(a.3.partial_cmp(&b.3).unwrap()).then(a.5.partial_cmp(&b.5).unwrap()));
    println!("\nranking: rank | # parameter | plausible | F | M_plaus (lowest) / highest in range | M_all | breaks (M = 0)");
    for (i, s) in summary.iter().enumerate() {
        let br: Vec<String> = s.6.iter().map(|b| format!("{b:.3}")).collect();
        println!("{} | #{} {} | {}-{} | {:.3} | {:.3} / {:.3} | {:.3} | {}", i + 1, s.0, s.1, s.7, s.8, s.2, s.3, s.4, s.5, if br.is_empty() { "-".into() } else { br.join(", ") });
    }
    let first: Vec<String> = summary.iter().filter(|s| s.2 > 0.0).map(|s| format!("#{} {}", s.0, s.1)).collect();
    let next: Vec<String> = summary.iter().filter(|s| s.2 == 0.0 && s.3 < 0.3).map(|s| format!("#{} {}", s.0, s.1)).collect();
    println!("\nmeasure these first (F > 0): {}", if first.is_empty() { "none".into() } else { first.join("; ") });
    println!("then (F = 0, M_plaus < 0.3): {}", if next.is_empty() { "none".into() } else { next.join("; ") });
    println!("M0 {m0:.3}; wall {:.0} s", t_start.elapsed().as_secs_f64());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_margin_is_the_least_room_left_on_any_line() {
        // Nominal E9-sim-lh2: heading sets it.
        assert!((margin(0.037, 0.018, 298) - 0.63).abs() < 1e-6);
        assert!(margin(0.1, 0.0, 300).abs() < 1e-6 && margin(0.0, 0.2, 300).abs() < 1e-6 && margin(0.0, 0.0, 285).abs() < 1e-12);
        assert!(margin(0.0, 0.0, 284) < 0.0 && margin(0.101, 0.0, 300) < 0.0 && margin(0.0, 0.201, 300) < 0.0);
    }

    #[test]
    fn f_is_the_failing_fraction_of_the_plausible_range_with_m_linear_between_points() {
        // M falls from 1 at x = 0 to -1 at x = 2: it crosses at 1. Over the range 0-2, half fails.
        let (f, mp, ma, br) = rank_stats(&mut [(0.0, 1.0), (2.0, -1.0)], 0.0, 2.0);
        assert!((f - 0.5).abs() < 1e-12 && mp == -1.0 && ma == -1.0 && br.len() == 1 && (br[0] - 1.0).abs() < 1e-12);
        // Only the part inside the range counts, and points outside it are not M_plaus. Unsorted input is sorted.
        let (f, mp, ma, br) = rank_stats(&mut [(4.0, -3.0), (0.0, 1.0), (2.0, 0.5)], 0.0, 2.0);
        assert!(f == 0.0 && mp == 0.5 && ma == -3.0 && br.len() == 1);
        // Range 1-3 of points 0..4 with M 1, 1, -1 (at 2), -1, 1: crossing at 1.5 and 3.5, so 1.5-3 fails: F = 0.75.
        let (f, _, _, br) = rank_stats(&mut [(0.0, 1.0), (1.0, 1.0), (2.0, -1.0), (3.0, -1.0), (4.0, 1.0)], 1.0, 3.0);
        assert!((f - 0.75).abs() < 1e-12 && br.len() == 2, "{f} {br:?}");
        // Nothing fails: F = 0.
        assert!(rank_stats(&mut [(0.0, 0.2), (1.0, 0.6)], 0.0, 1.0).0 == 0.0);
    }

    #[test]
    fn every_parameter_sweeps_both_ends_of_its_plausible_range_and_the_nominal_row_is_e9_sim_lh2_main() {
        let ps = params();
        assert_eq!(ps.len(), 32);
        for (i, p) in ps.iter().enumerate() {
            assert_eq!(p.id, i + 1);
            let has = |x: f64| (p.x0 - x).abs() < 1e-9 || p.rows.iter().any(|r| (r.0 - x).abs() < 1e-9);
            assert!(has(p.lo) && has(p.hi) && p.x0 >= p.lo - 1e-9 && p.x0 <= p.hi + 1e-9, "#{}", p.id);
        }
        let (n, l) = (nominal(), LhSim { seed: LH_PRE_SEED, rule: FitRule::Gated, ..LhSim::placeholder() });
        let m = lh_of(&n, LH_PRE_SEED);
        assert!(m.sigma == l.sigma && m.sensor_fov == l.sensor_fov && m.period == l.period && m.offset == l.offset && m.station_fov == l.station_fov);
        assert!(m.fix.sigma == l.fix.sigma && lh_of(&Knobs { sigma_k: 4.0, ..n }, 1).fix.sigma == l.fix.sigma, "the fit's sigma must not move");
    }
}
