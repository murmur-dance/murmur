//! The session 14 figure (`fig::MORE14`, sens-tornado; new file, session 14). The same duties as sim/tests/fig_more.rs:
//! meet the site's contract (murmur-dance/murmur.dance `editorial/FIGURES.md`) and plot exactly the recorded numbers. The
//! expected numbers are copied once from docs/EXPERIMENTS.md ('E9-sim-sens result', the ranking table); a figure that
//! disagrees with them is a bug.
use murmur_sim::fig::*;

const NAME: &str = "sens-tornado";

fn prov() -> Prov {
    Prov { sha: "0000000000000000000000000000000000000000".into(), tree: "clean".into() }
}

/// (rank, F, lowest M, highest M) for every rank in the record. The figure shows ranks 1-12: F > 0 or a lowest or highest M
/// more than 0.02 from the nominal 0.631, at most 12.
const RANKED: [(usize, f64, f64, f64); 32] = [
    (1, 0.391, -2.133, 0.631),
    (2, 0.375, -0.680, 0.867),
    (3, 0.364, -19.000, 0.631),
    (4, 0.162, -4.400, 0.631),
    (5, 0.138, -16.454, 0.633),
    (6, 0.0, 0.229, 0.792),
    (7, 0.0, 0.375, 0.631),
    (8, 0.0, 0.400, 0.631),
    (9, 0.0, 0.456, 0.685),
    (10, 0.0, 0.467, 0.631),
    (11, 0.0, 0.524, 0.706),
    (12, 0.0, 0.533, 0.631),
    (13, 0.0, 0.548, 0.631),
    (14, 0.0, 0.552, 0.666),
    (15, 0.0, 0.600, 0.631),
    (16, 0.0, 0.600, 0.631),
    (17, 0.0, 0.602, 0.631),
    (18, 0.0, 0.603, 0.636),
    (19, 0.0, 0.612, 0.631),
    (20, 0.0, 0.614, 0.631),
    (21, 0.0, 0.618, 0.631),
    (22, 0.0, 0.621, 0.631),
    (23, 0.0, 0.629, 0.635),
    (24, 0.0, 0.630, 0.632),
    (25, 0.0, 0.631, 0.635),
    (26, 0.0, 0.631, 0.631),
    (27, 0.0, 0.631, 0.631),
    (28, 0.0, 0.631, 0.631),
    (29, 0.0, 0.631, 0.631),
    (30, 0.0, 0.631, 0.631),
    (31, 0.0, 0.631, 0.631),
    (32, 0.0, 0.631, 0.631),
];

/// The plotted points: two per shown rank, x the rank, y its lowest then highest M.
fn expected(shown: usize) -> Vec<(f64, f64)> {
    RANKED[..shown].iter().flat_map(|&(r, _, lo, hi)| [(r as f64, lo), (r as f64, hi)]).collect()
}

fn disagreements(f: &Figure, shown: usize) -> Vec<String> {
    let want = expected(shown);
    let mut d = Vec::new();
    if f.points.len() != want.len() {
        d.push(format!("{} points, want {}", f.points.len(), want.len()));
    }
    for (p, w) in f.points.iter().zip(&want) {
        if (p.x - w.0).abs() > 1e-9 || (p.y - w.1).abs() > 1e-9 {
            d.push(format!("({}, {}) want {w:?}", p.x, p.y));
        }
    }
    d
}

fn ranking_row(rec: &str, rank: usize) -> &str {
    let s = section(rec, "E9-sim-sens result").unwrap();
    s.lines().find(|l| l.starts_with(&format!("| {rank} | #"))).unwrap_or_else(|| panic!("rank {rank}'s row"))
}

#[test]
fn the_figure_meets_the_site_contract_and_carries_its_provenance() {
    assert!(MORE14.iter().any(|d| d.name == NAME));
    let names: Vec<&str> = all_defs().map(|d| d.name).collect();
    for n in &names {
        assert_eq!(names.iter().filter(|m| *m == n).count(), 1, "{n} is registered twice");
    }
    let f = build(NAME, &prov()).unwrap();
    assert_eq!(contract_problems(NAME, &f.svg), Vec::<String>::new());
    assert!(f.svg.contains("at murmur 0000000000000000000000000000000000000000 (tree clean)"));
    assert!(f.svg.contains("Domain: ") && f.svg.contains("PLACEHOLDER"));
    // A break registers on this figure too (the checker's other directions are in fig_more.rs).
    let hex = f.svg.replacen("fill:var(--viz-s1,#257de0);fill-opacity", "fill:#257de0;fill-opacity", 1);
    assert_ne!(hex, f.svg);
    assert!(!contract_problems(NAME, &hex).is_empty());
}

#[test]
fn every_plotted_value_equals_the_recorded_number_and_the_table_has_every_rank() {
    let f = build(NAME, &prov()).unwrap();
    assert_eq!(disagreements(&f, 12), Vec::<String>::new());
    for &(r, fr, lo, hi) in RANKED.iter() {
        let line = f.table.lines().find(|l| l.starts_with(&format!("| {r} | #"))).unwrap_or_else(|| panic!("rank {r} missing from the table view"));
        assert!(line.ends_with(&format!("| {fr:.3} | {lo:.3} | {hi:.3} |")), "rank {r}: {line}");
    }
    // The nominal margin is the record's, and the clipped lows are labelled with their values.
    assert!(f.svg.contains(">nominal 0.63</text>"));
    for (fr, lo) in [("0.39", "-2.1"), ("0.36", "-19.0"), ("0.16", "-4.4"), ("0.14", "-16.5")] {
        assert!(f.svg.contains(&format!(">{fr} (M {lo})</text>")), "{fr} (M {lo})");
    }
    assert!(f.svg.contains(">0.38</text>"), "rank 2 is on the axis, not clipped");
    // Bars grow from the lowest to the highest M, 12 px thick.
    assert_eq!(f.svg.matches("height=\"12\" style=\"fill:var(--viz-s1,").count(), 12);
}

#[test]
fn a_figure_built_from_an_altered_record_follows_it_and_a_missing_row_is_an_error() {
    let rec = RECORD;
    let r2 = ranking_row(rec, 2);
    let altered = rec.replacen(r2, &r2.replacen("-0.680 / 0.867", "-0.690 / 0.867", 1), 1);
    assert_ne!(altered, rec);
    let f = build_from(NAME, &prov(), &altered).unwrap();
    assert_eq!(disagreements(&f, 12).len(), 1, "{:?}", disagreements(&f, 12));
    // Which ranks are shown is read from the record: rank 6 within 0.02 of nominal ends the figure at rank 5.
    let r6 = ranking_row(rec, 6);
    let short = rec.replacen(r6, &r6.replacen("0.229 / 0.792", "0.625 / 0.631", 1), 1);
    let f = build_from(NAME, &prov(), &short).unwrap();
    assert_eq!(f.points.len(), 10);
    assert_eq!(disagreements(&f, 5).len(), 0, "{:?}", disagreements(&f, 5));
    // The nominal margin is read from the record.
    let s = section(rec, "E9-sim-sens result").unwrap();
    let nom = s.lines().find(|l| l.starts_with("| nominal | - |")).expect("the nominal row");
    let f = build_from(NAME, &prov(), &rec.replacen(nom, &nom.replacen("| 0.631 |", "| 0.611 |", 1), 1)).unwrap();
    assert!(f.svg.contains(">nominal 0.61</text>"));
    // A missing rank, a malformed range or a missing nominal row is an error, not a shorter figure.
    let r7 = ranking_row(rec, 7);
    assert!(build_from(NAME, &prov(), &rec.replacen(r7, &r7.replacen("| 7 |", "| 7b |", 1), 1)).is_err());
    assert!(build_from(NAME, &prov(), &rec.replacen(r7, &r7.replacen("0.375 / 0.631", "0.375", 1), 1)).is_err());
    assert!(build_from(NAME, &prov(), &rec.replacen(nom, &nom.replacen("| nominal |", "| nominal row |", 1), 1)).is_err());
}

#[test]
fn the_same_commit_gives_the_same_bytes() {
    let (a, b) = (build(NAME, &prov()).unwrap(), build(NAME, &prov()).unwrap());
    assert_eq!(a.svg, b.svg);
    assert_eq!(a.table, b.table);
}

#[test]
fn the_seeds_in_the_description_are_the_registered_binary() {
    let src = include_str!("../src/bin/throw_sens.rs");
    let f = build(NAME, &prov()).unwrap();
    let d = &f.svg[f.svg.find("Seeds: ").unwrap() + 7..];
    let seeds = &d[..d.find(". Domain:").unwrap()];
    let ns = nums(seeds);
    assert_eq!(ns.len(), 13, "{seeds}");
    for n in ns {
        let n = n as u64;
        let pats = [format!("u64 = {n};"), format!("Rng::new({n})"), format!("seed: {n}")];
        assert!(pats.iter().any(|p| src.contains(p.as_str())), "seed {n} is not in throw_sens");
    }
}
