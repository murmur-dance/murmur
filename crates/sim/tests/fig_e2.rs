//! The session 17 figure (`fig::MORE17`, e2-noise-reach, for murmur.dance#34; new file, session 17). The same duties as
//! sim/tests/fig_more.rs: meet the site's contract (murmur-dance/murmur.dance `editorial/FIGURES.md`) and plot exactly the
//! recorded numbers. The expected numbers are copied once from docs/EXPERIMENTS.md ('E2-sim result', the main rows H open
//! and C open and the stress rows S1); a figure that disagrees with them is a bug.
use murmur_sim::fig::*;

const NAME: &str = "e2-noise-reach";

fn prov() -> Prov {
    Prov { sha: "0000000000000000000000000000000000000000".into(), tree: "clean".into() }
}

/// (series, multiplier, worst RMS_e mm): series 1 the hover, series 2 the circle, both open loop.
fn expected() -> Vec<(usize, f64, f64)> {
    let hover = [(1.0, 0.95), (4.0, 2.73), (16.0, 8.17), (64.0, 24.49), (256.0, 73.60)];
    let circle = [(1.0, 2.15), (4.0, 8.49), (16.0, 21.65), (64.0, 84.79), (256.0, 262.10)];
    hover.iter().map(|&(m, y)| (1, m, y)).chain(circle.iter().map(|&(m, y)| (2, m, y))).collect()
}

fn disagreements(f: &Figure) -> Vec<String> {
    let want = expected();
    let mut d = Vec::new();
    if f.points.len() != want.len() {
        d.push(format!("{} points, want {}", f.points.len(), want.len()));
    }
    for (p, w) in f.points.iter().zip(&want) {
        if p.series != w.0 || (p.x - w.1).abs() > 1e-9 || (p.y - w.2).abs() > 1e-9 {
            d.push(format!("({}, {}, {}) want {w:?}", p.series, p.x, p.y));
        }
    }
    d
}

fn row<'a>(rec: &'a str, starts: &str) -> &'a str {
    let s = section(rec, "E2-sim result").unwrap();
    s.lines().find(|l| l.starts_with(starts)).unwrap_or_else(|| panic!("the row {starts}"))
}

#[test]
fn the_figure_meets_the_site_contract_and_carries_its_provenance() {
    assert!(MORE17.iter().any(|d| d.name == NAME));
    let names: Vec<&str> = all_defs().map(|d| d.name).collect();
    assert_eq!(names.iter().filter(|n| **n == NAME).count(), 1);
    let f = build(NAME, &prov()).unwrap();
    assert_eq!(contract_problems(NAME, &f.svg), Vec::<String>::new());
    assert!(f.svg.contains("at murmur 0000000000000000000000000000000000000000 (tree clean)"));
    assert!(f.svg.contains("Domain: estimated-state sim") && f.svg.contains("PLACEHOLDER"));
    assert!(f.svg.contains("<title id=\"e2-noise-reach-t\">Estimated-state sim: "), "the title says it is sim");
    // A break registers on this figure too.
    let hex = f.svg.replacen("stroke:var(--viz-s2,#f47230)", "stroke:#f47230", 1);
    assert_ne!(hex, f.svg);
    assert!(!contract_problems(NAME, &hex).is_empty());
}

#[test]
fn every_plotted_value_equals_the_recorded_number() {
    let f = build(NAME, &prov()).unwrap();
    assert_eq!(disagreements(&f), Vec::<String>::new());
    for (_, m, y) in expected() {
        assert!(f.table.contains(&format!("| {m}x |")), "row {m}x missing from the table view");
        assert!(f.table.contains(&format!("{y:.2} mm")), "{y} missing from the table view");
    }
    // The lines are the record's, both dashed; the direct label is the circle's first level over its line.
    assert!(f.svg.contains(">circle line (L2): 50 mm</text>") && f.svg.contains(">hover line (L1): 30 mm</text>"));
    assert_eq!(f.svg.matches("stroke-dasharray:4 3").count(), 2);
    assert!(f.svg.contains(">84.79 mm</text>"));
    // The axis names the noise the multiplier scales, from the sim's PLACEHOLDER, not typed in.
    let sigma = murmur_sim::LhSim::placeholder().sigma;
    assert!(f.svg.contains(&format!("multiple of the PLACEHOLDER {sigma:e} rad")), "{sigma:e}");
}

#[test]
fn a_figure_built_from_an_altered_record_follows_it_and_a_bad_cell_is_an_error() {
    let rec = RECORD;
    let x64 = row(rec, "| S1 sigma x 64 |");
    // One value changed: one disagreement, and the label follows.
    let altered = rec.replacen(x64, &x64.replacen("84.79 / 80.03", "85.79 / 80.03", 1), 1);
    assert_ne!(altered, rec);
    let f = build_from(NAME, &prov(), &altered).unwrap();
    assert_eq!(disagreements(&f).len(), 1, "{:?}", disagreements(&f));
    assert!(f.svg.contains(">85.79 mm</text>"));
    // The circle under its line at 64x: the label moves to 256x.
    let under = rec.replacen(x64, &x64.replacen("84.79 / 80.03", "44.79 / 40.03", 1), 1);
    let f = build_from(NAME, &prov(), &under).unwrap();
    assert!(f.svg.contains(">262.10 mm</text>") && !f.svg.contains(">44.79 mm</text>"));
    // A changed line moves the reference line's label.
    let h = row(rec, "| H open |");
    let f = build_from(NAME, &prov(), &rec.replacen(h, &h.replacen("(< 30 mm)", "(< 35 mm)", 1), 1)).unwrap();
    assert!(f.svg.contains(">hover line (L1): 35 mm</text>"));
    // Fail closed: a row renamed, a cell without its median, a line cell of the wrong line.
    assert!(build_from(NAME, &prov(), &rec.replacen(x64, &x64.replacen("| S1 sigma x 64 |", "| S1 sigma x 65 |", 1), 1)).is_err());
    assert!(build_from(NAME, &prov(), &rec.replacen(x64, &x64.replacen("84.79 / 80.03", "84.79", 1), 1)).is_err());
    assert!(build_from(NAME, &prov(), &rec.replacen(h, &h.replacen("L1 PASS", "L3 PASS", 1), 1)).is_err());
}

#[test]
fn an_escaped_pipe_is_inside_a_cell_not_a_boundary() {
    // Found in session 17: the E2 tables' header `max \|e\|` split into three cells and shifted every column after it.
    let t = tables("| a | max \\|e\\| | b |\n|---|---|---|\n| 1 | 2 | 3 |\n");
    assert_eq!(t.len(), 1);
    assert_eq!(t[0].header, vec!["a", "max |e|", "b"]);
    assert_eq!(t[0].rows, vec![vec!["1", "2", "3"]]);
    // In the record: the column after the escaped one is found, and the escaped header itself.
    assert_eq!(cell(RECORD, "E2-sim result", "H open", "max |e|").unwrap(), "2.56 mm");
    assert_eq!(cell(RECORD, "E2-sim result", "H open", "lowest mean speed").unwrap(), "0.004 m/s");
    assert_eq!(cell(RECORD, "E2-sim result", "S1 sigma x 64", "C under 50 mm").unwrap(), "**no**");
    // A row without escapes splits as before.
    assert_eq!(tables("| x | y |\n|---|---|\n| 1 | 2 |\n")[0].rows, vec![vec!["1", "2"]]);
}

#[test]
fn the_same_commit_gives_the_same_bytes() {
    let (a, b) = (build(NAME, &prov()).unwrap(), build(NAME, &prov()).unwrap());
    assert_eq!(a.svg, b.svg);
    assert_eq!(a.table, b.table);
}

#[test]
fn the_seeds_in_the_description_are_the_registered_runs() {
    let bin = include_str!("../src/bin/pos_lh.rs");
    let lib = include_str!("../src/lib.rs");
    let f = build(NAME, &prov()).unwrap();
    let d = &f.svg[f.svg.find("Seeds: ").unwrap() + 7..];
    let seeds = &d[..d.find(". Domain:").unwrap()];
    assert_eq!(seeds, "i = 0-19: gyro 1600 + i, accel 1700 + i, Lighthouse 1800 + i");
    assert!(bin.contains("const SEEDS: u64 = 20;") && bin.contains("gyro 1600 + i, accel 1700 + i, Lighthouse 1800 + i"));
    for pat in ["seed: 1600 + i", "accel_seed: 1700 + i", "seed: 1800 + i"] {
        assert!(lib.contains(pat), "{pat} is not in e2_case");
    }
}
