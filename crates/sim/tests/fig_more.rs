//! The figures added after session 12 (`fig::MORE`; new file, session 13). The same two duties as sim/tests/fig.rs: meet
//! the site's contract (murmur-dance/murmur.dance `editorial/FIGURES.md`) and plot exactly the recorded numbers. The
//! expected numbers are copied once from docs/EXPERIMENTS.md ('E9-sim-lh result', 'E9-sim-lh2 result'); a figure that
//! disagrees with them is a bug.
use murmur_sim::fig::*;

fn prov() -> Prov {
    Prov { sha: "0000000000000000000000000000000000000000".into(), tree: "clean".into() }
}

/// (series, m, worst heading p95 rad): series 1 the gated fit (E9-sim-lh2's m table), series 2 session 11's fit.
fn expected() -> Vec<(usize, f64, f64)> {
    let gated = [(1.0, 0.037), (2.0, 0.074), (3.0, 0.078), (4.0, 0.081), (5.0, 0.089), (6.0, 1.531), (8.0, 1.915), (20.0, 1.915)];
    let s11 = [(1.0, 0.037), (3.0, 0.210), (4.0, 0.282), (20.0, 1.942)];
    gated.iter().map(|&(m, y)| (1, m, y)).chain(s11.iter().map(|&(m, y)| (2, m, y))).collect()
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

#[test]
fn every_added_figure_meets_the_site_contract_and_carries_its_provenance() {
    assert_eq!(MORE.len(), 1);
    for d in MORE.iter() {
        let f = build(d.name, &prov()).unwrap_or_else(|e| panic!("{}: {e}", d.name));
        assert_eq!(contract_problems(d.name, &f.svg), Vec::<String>::new(), "{}", d.name);
        assert!(f.svg.contains("at murmur 0000000000000000000000000000000000000000 (tree clean)"), "{}", d.name);
        assert!(f.svg.contains("Domain: ") && f.svg.contains("PLACEHOLDER"), "{}", d.name);
        assert!(!DEFS.iter().any(|e| e.name == d.name), "{} is in both registries", d.name);
    }
}

#[test]
fn the_library_contract_check_can_fail_in_each_direction() {
    // A break of each kind registers; the unbroken figure has no problems (checked above).
    let f = build("lh-noise-reach", &prov()).unwrap();
    let breaks: [(&str, String); 6] = [
        ("hex colour", f.svg.replacen("fill:var(--viz-s1,#257de0)", "fill:#257de0", 1)),
        ("unprefixed id", f.svg.replacen("id=\"lh-noise-reach-t\"", "id=\"t\"", 1)),
        ("marker without its group", f.svg.replacen("<g><title>", "<g><desc>", 1)),
        ("dashed line not ink-2", f.svg.replacen("stroke:var(--viz-ink-2,#5f6368);stroke-width:1;stroke-dasharray", "stroke:var(--viz-s1,#257de0);stroke-width:1;stroke-dasharray", 1)),
        ("width on the root", f.svg.replacen("<svg ", "<svg width=\"720\" ", 1)),
        ("script", f.svg.replacen("</svg>", "<script>x</script></svg>", 1)),
    ];
    for (what, svg) in breaks {
        assert_ne!(svg, f.svg, "{what}: the break did not apply");
        assert!(!contract_problems("lh-noise-reach", &svg).is_empty(), "{what}: not caught");
    }
}

#[test]
fn every_plotted_value_equals_the_recorded_number() {
    let f = build("lh-noise-reach", &prov()).unwrap();
    assert_eq!(disagreements(&f), Vec::<String>::new());
    // The table view carries every plotted value.
    for (_, m, y) in expected() {
        assert!(f.table.contains(&format!("| {m}x |")), "row {m}x missing from the table view");
        assert!(f.table.contains(&format!("{y:.3} rad")), "{y} missing from the table view");
    }
    // The direct label is the record's 5x value, not a typed-in one.
    assert!(f.svg.contains(">5x: 0.089</text>"));
}

#[test]
fn a_figure_built_from_an_altered_record_disagrees_and_a_missing_row_is_an_error() {
    let rec = RECORD;
    let s = section(rec, "E9-sim-lh2 result").unwrap();
    let row5 = s.lines().find(|l| l.starts_with("| 5 |")).expect("the m = 5 row");
    let altered = rec.replacen(row5, &row5.replacen("0.089", "0.091", 1), 1);
    assert_ne!(altered, rec);
    let f = build_from("lh-noise-reach", &prov(), &altered).unwrap();
    assert_eq!(disagreements(&f).len(), 1, "{:?}", disagreements(&f));
    assert!(f.svg.contains(">5x: 0.091</text>"));
    let gone = rec.replacen(row5, &row5.replacen("| 5 |", "| 5.5 |", 1), 1);
    assert!(build_from("lh-noise-reach", &prov(), &gone).is_err());
    let s11 = section(rec, "E9-sim-lh result").unwrap();
    let x4 = s11.lines().find(|l| l.starts_with("| sigma x 4 |")).expect("session 11's sigma x 4 row");
    assert!(build_from("lh-noise-reach", &prov(), &rec.replacen(x4, &x4.replacen("| sigma x 4 |", "| sigma x four |", 1), 1)).is_err());
}

#[test]
fn the_same_commit_gives_the_same_bytes() {
    let (a, b) = (build("lh-noise-reach", &prov()).unwrap(), build("lh-noise-reach", &prov()).unwrap());
    assert_eq!(a.svg, b.svg);
    assert_eq!(a.table, b.table);
}

#[test]
fn the_seeds_in_the_description_are_the_registered_binaries() {
    let src = concat!(include_str!("../src/bin/throw_lh.rs"), include_str!("../src/bin/throw_lh2.rs"));
    let lh2 = include_str!("../src/bin/throw_lh2.rs");
    let f = build("lh-noise-reach", &prov()).unwrap();
    let d = &f.svg[f.svg.find("Seeds: ").unwrap() + 7..];
    let seeds = &d[..d.find(". Domain:").unwrap()];
    let ns = nums(seeds);
    assert!(ns.len() >= 13, "{seeds}");
    for n in ns {
        let n = n as u64;
        let pats = [format!("u64 = {n};"), format!("Rng::new({n})"), format!("seed: {n}")];
        assert!(pats.iter().any(|p| src.contains(p.as_str())), "seed {n} is in neither binary");
        assert!(pats.iter().any(|p| lh2.contains(p.as_str())), "seed {n} is not in throw_lh2 (the m rows)");
    }
}
