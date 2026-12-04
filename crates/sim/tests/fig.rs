//! The figure generator (#32, session 12, new file). Two things every figure must do: meet the site's contract
//! (murmur-dance/murmur.dance `editorial/FIGURES.md`, the checks `scripts/check-figures.py` makes plus the marks, ids
//! and colour roles), and plot exactly the recorded numbers. The expected numbers below are copied once from
//! docs/EXPERIMENTS.md (and BUILDLOG for session 00's hover); a figure that disagrees with them is a bug.
use murmur_sim::fig::*;

fn prov() -> Prov {
    Prov { sha: "0000000000000000000000000000000000000000".into(), tree: "clean".into() }
}

fn all() -> Vec<Figure> {
    DEFS.iter().map(|d| build(d.name, &prov()).unwrap_or_else(|e| panic!("{}: {e}", d.name))).collect()
}

/// Every attribute value `attr="..."` in `s`.
fn attrs<'a>(s: &'a str, attr: &str) -> Vec<&'a str> {
    let pat = format!(" {attr}=\"");
    s.match_indices(&pat).map(|(i, _)| {
        let a = i + pat.len();
        &s[a..a + s[a..].find('"').unwrap()]
    }).collect()
}

/// The `var(--viz-…,#…)` uses in `s`, as (variable, fallback), and `s` with them removed.
fn vars(s: &str) -> (Vec<(String, String)>, String) {
    let mut out = Vec::new();
    let mut rest = String::new();
    let mut i = 0;
    while let Some(j) = s[i..].find("var(") {
        let a = i + j;
        rest.push_str(&s[i..a]);
        let b = a + s[a..].find(')').expect("unclosed var(");
        let inner = &s[a + 4..b];
        let (v, f) = inner.split_once(',').unwrap_or((inner, ""));
        out.push((v.trim().to_string(), f.trim().to_string()));
        i = b + 1;
    }
    rest.push_str(&s[i..]);
    (out, rest)
}

/// The contract problems in one figure's SVG (empty: it meets the contract).
fn contract(name: &str, svg: &str) -> Vec<String> {
    let mut p = Vec::new();
    let root_end = svg.find('>').unwrap_or(0);
    let root = &svg[..root_end];
    if !svg.starts_with("<svg ") {
        p.push("does not start with <svg (no XML prolog allowed)".into());
    }
    if !root.contains(" viewBox=\"") || root.contains(" width=") || root.contains(" height=") {
        p.push("root needs viewBox and no width/height".into());
    }
    if !root.contains(" role=\"img\"") || !root.contains(&format!(" aria-labelledby=\"{name}-t {name}-d\"")) {
        p.push("root needs role=img and aria-labelledby the title and desc".into());
    }
    if !root.contains(" font-family=\"") || !root.contains(" font-size=\"") {
        p.push("root needs font-family and font-size".into());
    }
    if !svg.contains(&format!("<title id=\"{name}-t\">")) || !svg.contains(&format!("<desc id=\"{name}-d\">")) {
        p.push("needs <title> and <desc> with the prefixed ids".into());
    }
    for id in attrs(svg, "id") {
        if !id.starts_with(&format!("{name}-")) {
            p.push(format!("id '{id}' is not prefixed with the figure name"));
        }
    }
    let lower = svg.to_lowercase();
    for bad in ["<script", "<foreignobject", "href=", "<?xml"] {
        if lower.contains(bad) {
            p.push(format!("has {bad}"));
        }
    }
    for (i, _) in svg.match_indices(" on") {
        let w: String = svg[i + 3..].chars().take_while(|c| c.is_ascii_alphabetic()).collect();
        if !w.is_empty() && svg[i + 3 + w.len()..].starts_with('=') {
            p.push(format!("has an on{w}= attribute"));
        }
    }
    // Colours: only the site's variables, each with its documented light fallback; nothing outside them.
    let table = [SERIES[0], SERIES[1], SERIES[2], INK, INK2, GRID, AXIS, SURFACE];
    let (used, rest) = vars(svg);
    for (v, f) in &used {
        match table.iter().find(|t| t.0 == v) {
            Some(t) if t.1 == f => {}
            Some(t) => p.push(format!("{v} has fallback {f}, want {}", t.1)),
            None => p.push(format!("unknown colour variable {v}")),
        }
    }
    if rest.contains("rgb(") || rest.contains("hsl(") || rest.contains("rgba(") {
        p.push("a colour function outside var()".into());
    }
    for (i, _) in rest.match_indices('#') {
        let before = rest[..i].trim_end();
        if before.ends_with(':') || before.ends_with("=\"") {
            p.push("a hex colour outside var()".into());
        }
    }
    for a in ["fill", "stroke"] {
        for val in attrs(&rest, a) {
            if val != "none" && val != "transparent" {
                p.push(format!("presentation attribute {a}=\"{val}\""));
            }
        }
    }
    // The series slots are a set used in order: s1, then s2, then s3; never a gap, never a fourth.
    let slots: Vec<usize> = (1..=3).filter(|k| svg.contains(&format!("--viz-s{k},"))).collect();
    if slots != (1..=slots.len()).collect::<Vec<_>>() {
        p.push(format!("series slots {slots:?} are not s1..sN in order"));
    }
    // Text in ink colours only.
    for t in svg.split("<text ").skip(1) {
        let style = attrs(&format!(" {}", &t[..t.find('>').unwrap()]), "style").join(";");
        if !(style.contains("fill:var(--viz-ink,") || style.contains("fill:var(--viz-ink-2,")) {
            p.push(format!("text not in an ink colour: {}", &t[..t.find('<').unwrap_or(t.len()).min(80)]));
        }
    }
    // Lines 2px round; reference lines 1px dashed in ink-2.
    for pl in svg.split("<polyline ").skip(1) {
        let st = &pl[..pl.find("/>").unwrap()];
        if !st.contains("stroke-width:2") || !st.contains("stroke-linejoin:round") || !st.contains("fill:none") {
            p.push("a polyline is not 2px, round-joined, unfilled".into());
        }
    }
    for l in svg.split("<line ").skip(1) {
        let st = &l[..l.find("/>").unwrap()];
        if st.contains("stroke-dasharray") && !(st.contains("stroke:var(--viz-ink-2,") && st.contains("stroke-width:1;")) {
            p.push("a dashed reference line is not 1px ink-2".into());
        }
    }
    // Markers: r 4 with a 2px surface ring, after a transparent r 10 hit circle, in a <g> whose <title> gives the value.
    let markers = svg.matches(" r=\"4\"").count();
    let groups = svg.matches("<g><title>").count();
    if markers != groups || svg.matches(" r=\"10\" style=\"fill:transparent\"").count() != markers {
        p.push(format!("{markers} markers, {groups} titled groups: each marker needs its group and hit circle"));
    }
    for g in svg.split("<g><title>").skip(1) {
        let g = &g[..g.find("</g>").unwrap()];
        let hit = g.find(" r=\"10\"");
        let mark = g.find(" r=\"4\"");
        if !(hit.is_some() && mark.is_some() && hit < mark) || !g.contains("stroke:var(--viz-surface,#fbfbf8);stroke-width:2") {
            p.push("a marker group is not title, hit circle, ringed marker".into());
        }
    }
    // Coordinates inside the viewBox.
    for a in ["cx", "cy", "x", "y", "x1", "x2", "y1", "y2"] {
        for v in attrs(svg, a) {
            let n: f64 = v.parse().unwrap_or(f64::NAN);
            if !(0.0..=720.0).contains(&n) {
                p.push(format!("{a}={v} outside the viewBox"));
            }
        }
    }
    p
}

#[test]
fn every_figure_meets_the_site_contract_and_carries_its_provenance() {
    assert_eq!(DEFS.len(), 7);
    for f in all() {
        let problems = contract(f.name, &f.svg);
        assert!(problems.is_empty(), "{}: {problems:#?}", f.name);
        let d = &f.svg[f.svg.find("<desc").unwrap()..f.svg.find("</desc>").unwrap()];
        for want in [format!("--bin fig -- {}", f.name), "at murmur 0000000000000000000000000000000000000000 (tree clean)".into(), "Seeds: ".into(), "Domain: ".into(), " sim".into()] {
            assert!(d.contains(&want), "{}: desc lacks '{want}': {d}", f.name);
        }
        assert!(!f.points.is_empty() && !f.table.is_empty(), "{}: no marks or no table view", f.name);
        for p in &f.points {
            assert!(f.svg.contains(&format!("<title>{}</title>", esc(&p.title))), "{}: mark '{}' has no title", f.name, p.title);
        }
    }
}

#[test]
fn the_contract_check_can_fail_in_each_direction() {
    // Probe the checker: each break must be reported, and an unbroken figure must not.
    let f = build("e9-arm-delay", &prov()).unwrap();
    assert!(contract(f.name, &f.svg).is_empty());
    let breaks = [
        f.svg.replace("var(--viz-s1,#257de0)", "#257de0"),
        f.svg.replacen("<polyline ", "<polyline stroke=\"red\" ", 1),
        f.svg.replace("var(--viz-s1,#257de0)", "var(--viz-s2,#f47230)"),
        f.svg.replacen(" viewBox=", " width=\"720\" viewBox=", 1),
        f.svg.replacen("<title id=\"e9-arm-delay-t\">", "<title id=\"t\">", 1),
        f.svg.replacen("<g>", "<g onclick=\"x()\">", 1),
        f.svg.replacen("fill:var(--viz-ink-2,#5f6368)", "fill:var(--viz-s1,#257de0)", 1),
        f.svg.replacen(" r=\"10\" style=\"fill:transparent\"", "", 1),
        format!("<?xml version=\"1.0\"?>{}", f.svg),
        f.svg.replacen("var(--viz-grid,#e7e7e2)", "var(--viz-grid,#eeeeee)", 1),
    ];
    for (i, b) in breaks.iter().enumerate() {
        assert!(!contract(f.name, b).is_empty(), "break {i} not reported");
    }
}

#[test]
fn the_same_commit_gives_the_same_bytes() {
    for d in DEFS.iter() {
        let a = build(d.name, &prov()).unwrap();
        let b = build(d.name, &prov()).unwrap();
        assert_eq!(a.svg, b.svg, "{}", d.name);
        assert_eq!(a.table, b.table, "{}", d.name);
    }
}

/// (series, x, y) the figure must plot, copied from docs/EXPERIMENTS.md.
fn expected(name: &str) -> Vec<(usize, f64, f64)> {
    let d = [50.0, 100.0, 150.0, 200.0, 300.0];
    let row = |s: usize, xs: &[f64], ys: &[f64]| -> Vec<(usize, f64, f64)> { xs.iter().zip(ys).map(|(&x, &y)| (s, x, y)).collect() };
    let truth = [99.7, 99.3, 97.7, 94.3, 67.0];
    match name {
        // E9-sim-est result, row truth (E9-sim).
        "e9-arm-delay" => row(1, &d, &truth),
        // E9-sim-est result rows truth and 0; E9-sim-est2 result row 0.
        "est-arm-delay" => [row(1, &d, &truth), row(2, &d, &[98.0, 96.3, 93.3, 89.3, 63.0]), row(3, &d, &[99.7, 99.3, 97.7, 94.3, 67.0])].concat(),
        // E9-sim-est3 result, policy b=0 and gate b=0.
        "est3-tilt-cliff" => {
            let e = [0.0, 0.05, 0.10, 0.15, 0.20, 0.30, 0.50];
            [row(1, &e, &[97.7, 97.7, 97.7, 97.3, 96.3, 73.3, 0.0]), row(2, &e, &[93.3, 93.7, 93.7, 89.7, 83.3, 63.7, 3.7])].concat()
        }
        // E9-sim-hand result, the A table (x is the category index).
        "hand-gate-amplitude" => row(1, &[0.0, 1.0, 2.0, 3.0], &[0.175, 0.178, 0.253, 0.152]),
        // E9-sim-trigger result, gyro-only hold stress rows.
        "hold-drift" => [row(1, &[2.0, 10.0, 30.0], &[0.017, 0.034, 0.098]), row(2, &[2.0, 10.0, 30.0], &[0.134, 0.528, 1.516])].concat(),
        // E9-sim-heading result: policy b=0, policy tilt 0.20 b=0, and the attribution's ok of 300 (as % of 300).
        "heading-cliff" => {
            let psi = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.75, 1.0, 1.5];
            let ctrl: Vec<f64> = [293.0, 293.0, 291.0, 288.0, 8.0, 0.0].iter().map(|n| n / 3.0).collect();
            [
                row(1, &psi, &[97.7, 97.7, 97.7, 97.7, 85.0, 1.3, 0.0, 0.0, 0.0]),
                row(2, &psi, &[96.3, 96.0, 95.7, 91.3, 80.0, 6.0, 0.0, 0.0, 0.0]),
                row(3, &[0.0, 0.3, 0.5, 0.75, 1.0, 1.5], &ctrl),
            ]
            .concat()
        }
        // BUILDLOG 2026-12-03: z peak 1.186 m before, 1.031 m after (the peak times are not recorded, so only z).
        "hover-integrator" => vec![(1, f64::NAN, 1.186), (2, f64::NAN, 1.031)],
        _ => panic!("no expected values for {name}"),
    }
}

/// Differences between a figure's marks and the record (empty: they agree).
fn disagreements(f: &Figure) -> Vec<String> {
    let want = expected(f.name);
    let mut out = Vec::new();
    if want.len() != f.points.len() {
        out.push(format!("{} marks, the record has {}", f.points.len(), want.len()));
    }
    for (w, p) in want.iter().zip(&f.points) {
        let tol = if f.name == "hover-integrator" { 5e-4 } else { 1e-9 };
        if w.0 != p.series || (!w.1.is_nan() && (w.1 - p.x).abs() > 1e-9) || (w.2 - p.y).abs() > tol {
            out.push(format!("mark {:?} vs record {w:?}", (p.series, p.x, p.y)));
        }
    }
    out
}

#[test]
fn every_plotted_value_equals_the_recorded_number() {
    for f in all() {
        let d = disagreements(&f);
        assert!(d.is_empty(), "{}: {d:#?}", f.name);
    }
    // The hover's record is BUILDLOG's session 00 entry, and the overshoot it states.
    assert!(BUILDLOG.contains("Takeoff overshoot **18.6%** (z peak 1.186 m)") && BUILDLOG.contains("overshoot **3.1%** (z peak 1.031 m)"));
    let h = build("hover-integrator", &prov()).unwrap();
    assert!(h.table.contains("| before | 1.186 m | 18.6% |") && h.table.contains("| after | 1.031 m | 3.1% |"), "{}", h.table);
}

#[test]
fn a_figure_built_from_an_altered_record_disagrees_and_a_missing_or_ambiguous_cell_is_an_error() {
    // The value test can fail: one recorded cell changed, the figure follows it, and the comparison reports it.
    let altered = RECORD.replacen("| truth (E9-sim) | 99.7% |", "| truth (E9-sim) | 99.6% |", 1);
    assert_ne!(altered, RECORD);
    let f = build_from("e9-arm-delay", &prov(), &altered).unwrap();
    assert_eq!(disagreements(&f).len(), 1, "{:?}", disagreements(&f));
    // A deleted row is an error, not a gap.
    let gone = RECORD.replacen("| 0.30 | 73.3% |", "| 0.31 | 73.3% |", 1);
    assert!(build_from("est3-tilt-cliff", &prov(), &gone).is_ok_and(|f| !disagreements(&f).is_empty()));
    assert!(build_from("heading-cliff", &prov(), &RECORD.replacen("| ok of 300, 150 ms |", "| ok, 150 ms |", 1)).is_err());
    // Section prefixes and exact row labels: "E9-sim-est" matches four sections; "0.0" is not the row "0".
    assert!(section(RECORD, "E9-sim-est").is_err());
    assert!(cell(RECORD, "E9-sim-est result", "0.0", "50 ms").is_err());
    assert_eq!(cell(RECORD, "E9-sim-est result", "0", "50 ms").unwrap(), "98.0%");
    assert_eq!(cell(RECORD, "E9-sim-est result", "0.01", "50 ms").unwrap(), "98.0%");
    assert_eq!(nums("0.017 / 0.034 / 0.098 rad"), vec![0.017, 0.034, 0.098]);
    assert!(num("97.7% / 97.7%").is_err());
    assert!(build("no-such-figure", &prov()).is_err());
}

#[test]
fn the_seeds_in_each_description_are_the_registered_binarys() {
    let bins: [(&str, &str); 7] = [
        ("e9-arm-delay", include_str!("../src/bin/throw.rs")),
        ("hover-integrator", include_str!("../src/main.rs")),
        ("est-arm-delay", concat!(include_str!("../src/bin/throw_est.rs"), include_str!("../src/bin/throw_est2.rs"))),
        ("est3-tilt-cliff", include_str!("../src/bin/throw_est3.rs")),
        ("hand-gate-amplitude", include_str!("../src/bin/hand_throw.rs")),
        ("hold-drift", include_str!("../src/bin/held_trigger.rs")),
        ("heading-cliff", include_str!("../src/bin/throw_heading.rs")),
    ];
    for (name, src) in bins {
        let f = build(name, &prov()).unwrap();
        let d = &f.svg[f.svg.find("Seeds: ").unwrap() + 7..];
        let seeds = &d[..d.find(". Domain:").unwrap()];
        for n in nums(seeds) {
            let n = n as u64;
            let found = [format!("u64 = {n};"), format!("Rng::new({n})"), format!("seed: {n}")].iter().any(|p| src.contains(p.as_str()));
            assert!(found, "{name}: seed {n} is not in the binary it names");
        }
    }
}
