//! Figure generator for the posts (#32). Each figure is an SVG written by hand, to the site's contract
//! (murmur-dance/murmur.dance `editorial/FIGURES.md`): `viewBox` only, a `<title>` and a `<desc>` with the provenance,
//! colours only through `var(--viz-..., #fallback)`, ids prefixed with the figure's name, no script.
//!
//! Plotted values come from the experiment record (`docs/EXPERIMENTS.md`, compiled in) or from the same sim functions
//! as the run they show. None is typed in here. A cell that is missing or matches twice is an error, not a guess.
//! The output depends only on the commit (and whether the tree is clean): no time, no paths, no randomness.
use crate::{simulate_with_gains, Attitude, QuadParams, Scenario, State};
use murmur_core::control::PositionGains;
use murmur_core::math::{Quat, V3};
use std::fmt::Write;

/// The experiment record, as of the commit this is built from.
pub const RECORD: &str = include_str!("../../../docs/EXPERIMENTS.md");
/// The build log (session 00's hover numbers live there, not in the record).
pub const BUILDLOG: &str = include_str!("../../../BUILDLOG.md");

// ---------------------------------------------------------------------------------------------------------------
// The record.

/// One Markdown table: header cells and body rows (separator row dropped), cells trimmed.
#[derive(Clone, Debug)]
pub struct Table {
    pub header: Vec<String>,
    pub rows: Vec<Vec<String>>,
}

/// The text of the `## ` section whose heading starts with `heading`, up to the next `## `. Exactly one must match.
pub fn section<'a>(record: &'a str, heading: &str) -> Result<&'a str, String> {
    let starts: Vec<usize> = record
        .match_indices("\n## ")
        .map(|(i, _)| i + 1)
        .filter(|&i| record[i + 3..].starts_with(heading))
        .collect();
    if starts.len() != 1 {
        return Err(format!("record: {} sections start with '## {heading}'", starts.len()));
    }
    let a = starts[0];
    let b = record[a + 3..].find("\n## ").map(|j| a + 3 + j + 1).unwrap_or(record.len());
    Ok(&record[a..b])
}

fn split_row(line: &str) -> Vec<String> {
    let t = line.trim();
    let t = t.strip_prefix('|').unwrap_or(t);
    let t = t.strip_suffix('|').unwrap_or(t);
    t.split('|').map(|c| c.trim().to_string()).collect()
}

/// Every table in a section, indented ones (inside a list) included.
pub fn tables(sec: &str) -> Vec<Table> {
    let mut out = Vec::new();
    let mut cur: Option<Table> = None;
    for line in sec.lines() {
        if line.trim_start().starts_with('|') {
            let cells = split_row(line);
            match cur.as_mut() {
                None => cur = Some(Table { header: cells, rows: Vec::new() }),
                Some(t) if cells.iter().all(|c| !c.is_empty() && c.chars().all(|ch| ch == '-' || ch == ':')) && t.rows.is_empty() => {}
                Some(t) => t.rows.push(cells),
            }
        } else if let Some(t) = cur.take() {
            out.push(t);
        }
    }
    if let Some(t) = cur {
        out.push(t);
    }
    out
}

/// The cell at (`row`, `col`) of the one table in section `heading` that has a column headed exactly `col` and a row
/// whose first cell is exactly `row`.
pub fn cell(record: &str, heading: &str, row: &str, col: &str) -> Result<String, String> {
    let sec = section(record, heading)?;
    let mut hits = Vec::new();
    for t in tables(sec) {
        if let Some(ci) = t.header.iter().position(|h| h == col) {
            for r in t.rows.iter().filter(|r| r.first().map(|c| c == row).unwrap_or(false)) {
                hits.push(r.get(ci).cloned().unwrap_or_default());
            }
        }
    }
    match hits.len() {
        1 => Ok(hits.remove(0)),
        n => Err(format!("record: '{heading}' row '{row}' column '{col}' matches {n} cells")),
    }
}

/// The one table in section `heading` with a row whose first cell is exactly `row`.
pub fn table_with_row(record: &str, heading: &str, row: &str) -> Result<Table, String> {
    let sec = section(record, heading)?;
    let mut hits: Vec<Table> = tables(sec).into_iter().filter(|t| t.rows.iter().any(|r| r.first().map(|c| c == row).unwrap_or(false))).collect();
    match hits.len() {
        1 => Ok(hits.remove(0)),
        n => Err(format!("record: '{heading}' has {n} tables with a row '{row}'")),
    }
}

/// Every number in a cell, in order ("0.017 / 0.034 / 0.098 rad" -> [0.017, 0.034, 0.098]; "97.7%" -> [97.7]).
pub fn nums(cell: &str) -> Vec<f64> {
    let mut out = Vec::new();
    let mut tok = String::new();
    for ch in cell.chars().chain(std::iter::once(' ')) {
        if ch.is_ascii_digit() || ch == '.' || (ch == '-' && tok.is_empty()) {
            tok.push(ch);
        } else {
            if let Ok(v) = tok.trim_end_matches('.').parse::<f64>() {
                out.push(v);
            }
            tok.clear();
        }
    }
    out
}

/// The single number in a cell; an error if there is not exactly one.
pub fn num(cell: &str) -> Result<f64, String> {
    let v = nums(cell);
    if v.len() == 1 {
        Ok(v[0])
    } else {
        Err(format!("record: cell '{cell}' holds {} numbers, want 1", v.len()))
    }
}

// ---------------------------------------------------------------------------------------------------------------
// The SVG.

/// The site's chart colours (FIGURES.md): variable and light fallback.
pub const SERIES: [(&str, &str); 3] = [("--viz-s1", "#257de0"), ("--viz-s2", "#f47230"), ("--viz-s3", "#00b894")];
pub const INK: (&str, &str) = ("--viz-ink", "#1b1d21");
pub const INK2: (&str, &str) = ("--viz-ink-2", "#5f6368");
pub const GRID: (&str, &str) = ("--viz-grid", "#e7e7e2");
pub const AXIS: (&str, &str) = ("--viz-axis", "#c2c2bc");
pub const SURFACE: (&str, &str) = ("--viz-surface", "#fbfbf8");

fn v(c: (&str, &str)) -> String {
    format!("var({},{})", c.0, c.1)
}

/// XML text escape.
pub fn esc(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;")
}

/// Who made the figure: the commit and whether the tree was clean. Nothing machine-specific, so a commit gives one output.
#[derive(Clone, Debug)]
pub struct Prov {
    pub sha: String,
    pub tree: String,
}

impl Prov {
    /// From the checkout this was built in. UNKNOWN when git cannot say.
    pub fn from_git() -> Prov {
        let git = |args: &[&str]| {
            std::process::Command::new("git")
                .args(args)
                .current_dir(env!("CARGO_MANIFEST_DIR"))
                .output()
                .ok()
                .filter(|o| o.status.success())
                .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        };
        let sha = git(&["rev-parse", "HEAD"]).unwrap_or_else(|| "UNKNOWN".into());
        let tree = match git(&["status", "--porcelain"]) {
            Some(s) if s.is_empty() => "clean".to_string(),
            Some(_) => "dirty".to_string(),
            None => "UNKNOWN".to_string(),
        };
        Prov { sha, tree }
    }
}

/// A plotted point: the series it belongs to (1-3), its x and y, and the text its marker's `<title>` gives.
#[derive(Clone, Debug)]
pub struct Point {
    pub series: usize,
    pub x: f64,
    pub y: f64,
    pub title: String,
}

/// A generated figure: the SVG, its table view (Markdown), and every value it marks.
#[derive(Clone, Debug)]
pub struct Figure {
    pub name: &'static str,
    pub svg: String,
    pub table: String,
    pub points: Vec<Point>,
}

const VW: f64 = 720.0;
const VH: f64 = 400.0;
const PX0: f64 = 64.0;
const PX1: f64 = 690.0;
const PY_TOP: f64 = 64.0;
const PY_BOT: f64 = 340.0;

struct Plot {
    name: &'static str,
    x: (f64, f64),
    y: (f64, f64),
    s: String,
    points: Vec<Point>,
}

impl Plot {
    fn new(name: &'static str, x: (f64, f64), y: (f64, f64), title: &str, desc: &str) -> Plot {
        let mut s = String::new();
        let _ = writeln!(
            s,
            "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {VW} {VH}\" role=\"img\" aria-labelledby=\"{name}-t {name}-d\" font-family=\"system-ui, -apple-system, Segoe UI, sans-serif\" font-size=\"13\">"
        );
        let _ = writeln!(s, "<title id=\"{name}-t\">{}</title>", esc(title));
        let _ = writeln!(s, "<desc id=\"{name}-d\">{}</desc>", esc(desc));
        Plot { name, x, y, s, points: Vec::new() }
    }
    fn sx(&self, x: f64) -> f64 {
        PX0 + (x - self.x.0) / (self.x.1 - self.x.0) * (PX1 - PX0)
    }
    fn sy(&self, y: f64) -> f64 {
        PY_BOT - (y - self.y.0) / (self.y.1 - self.y.0) * (PY_BOT - PY_TOP)
    }
    /// Horizontal gridlines with tick labels; the lowest is the baseline.
    fn y_ticks(&mut self, ticks: &[f64], dec: usize) {
        for (i, &t) in ticks.iter().enumerate() {
            let y = self.sy(t);
            let c = if i == 0 { AXIS } else { GRID };
            let _ = writeln!(self.s, "<line x1=\"{PX0}\" x2=\"{PX1}\" y1=\"{y:.1}\" y2=\"{y:.1}\" style=\"stroke:{};stroke-width:1\"/>", v(c));
            let _ = writeln!(
                self.s,
                "<text x=\"56\" y=\"{:.1}\" text-anchor=\"end\" style=\"fill:{};font-variant-numeric:tabular-nums\">{t:.dec$}</text>",
                y + 4.0,
                v(INK2)
            );
        }
    }
    fn x_ticks(&mut self, ticks: &[(f64, String)]) {
        for (t, label) in ticks {
            let x = self.sx(*t);
            let _ = writeln!(
                self.s,
                "<text x=\"{x:.1}\" y=\"360\" text-anchor=\"middle\" style=\"fill:{};font-variant-numeric:tabular-nums\">{}</text>",
                v(INK2),
                esc(label)
            );
        }
    }
    fn axis_titles(&mut self, x: &str, y: &str) {
        let _ = writeln!(self.s, "<text x=\"{:.1}\" y=\"384\" text-anchor=\"middle\" style=\"fill:{}\">{}</text>", (PX0 + PX1) / 2.0, v(INK2), esc(x));
        let _ = writeln!(self.s, "<text x=\"{PX0}\" y=\"40\" style=\"fill:{}\">{}</text>", v(INK2), esc(y));
    }
    /// A reference line (pass line, spec): 1px dashed in ink-2, from x `a` to `b`, labelled above its right end.
    fn reference(&mut self, y: f64, a: f64, b: f64, label: &str) {
        self.reference_at(y, a, b, label, false)
    }
    /// As `reference`, with the label below the line's left end when `below_left` (where a series crosses above it).
    fn reference_at(&mut self, y: f64, a: f64, b: f64, label: &str, below_left: bool) {
        let (xa, xb, yy) = (self.sx(a), self.sx(b), self.sy(y));
        let _ = writeln!(
            self.s,
            "<line x1=\"{xa:.1}\" x2=\"{xb:.1}\" y1=\"{yy:.1}\" y2=\"{yy:.1}\" style=\"stroke:{};stroke-width:1;stroke-dasharray:4 3\"/>",
            v(INK2)
        );
        let (tx, ty, anchor) = if below_left { (xa + 4.0, yy + 16.0, "start") } else { (xb, yy - 6.0, "end") };
        let _ = writeln!(
            self.s,
            "<text x=\"{tx:.1}\" y=\"{ty:.1}\" text-anchor=\"{anchor}\" style=\"fill:{};font-size:12px\">{}</text>",
            v(INK2),
            esc(label)
        );
    }
    fn polyline(&mut self, series: usize, pts: &[(f64, f64)]) {
        let p: Vec<String> = pts.iter().map(|&(x, y)| format!("{:.1},{:.1}", self.sx(x), self.sy(y))).collect();
        let _ = writeln!(
            self.s,
            "<polyline points=\"{}\" style=\"fill:none;stroke:{};stroke-width:2;stroke-linejoin:round;stroke-linecap:round\"/>",
            p.join(" "),
            v(SERIES[series - 1])
        );
    }
    /// A marker (r 4, 2px surface ring) and its transparent r 10 hit circle in one `<g>` with the exact value as `<title>`.
    fn marker(&mut self, series: usize, x: f64, y: f64, title: String) {
        let (cx, cy) = (self.sx(x), self.sy(y));
        let _ = writeln!(
            self.s,
            "<g><title>{}</title><circle cx=\"{cx:.1}\" cy=\"{cy:.1}\" r=\"10\" style=\"fill:transparent\"/><circle cx=\"{cx:.1}\" cy=\"{cy:.1}\" r=\"4\" style=\"fill:{};stroke:{};stroke-width:2\"/></g>",
            esc(&title),
            v(SERIES[series - 1]),
            v(SURFACE)
        );
        self.points.push(Point { series, x, y, title });
    }
    /// A line through the points, with a marker on each.
    fn series(&mut self, series: usize, pts: &[(f64, f64, String)]) {
        let xy: Vec<(f64, f64)> = pts.iter().map(|p| (p.0, p.1)).collect();
        self.polyline(series, &xy);
        for (x, y, t) in pts {
            self.marker(series, *x, *y, t.clone());
        }
    }
    /// A direct label in ink, never the series colour.
    fn label(&mut self, x: f64, y: f64, dx: f64, dy: f64, anchor: &str, text: &str) {
        let _ = writeln!(
            self.s,
            "<text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"{anchor}\" style=\"fill:{};font-size:12px\">{}</text>",
            self.sx(x) + dx,
            self.sy(y) + dy,
            v(INK),
            esc(text)
        );
    }
    /// The legend: a short line in the series colour beside ink text, top right.
    fn legend(&mut self, entries: &[&str], x: f64) {
        for (i, e) in entries.iter().enumerate() {
            let y = 14.0 + 16.0 * i as f64;
            let _ = writeln!(
                self.s,
                "<line x1=\"{x}\" x2=\"{}\" y1=\"{y}\" y2=\"{y}\" style=\"stroke:{};stroke-width:2;stroke-linecap:round\"/>",
                x + 18.0,
                v(SERIES[i])
            );
            let _ = writeln!(self.s, "<text x=\"{}\" y=\"{}\" style=\"fill:{};font-size:12px\">{}</text>", x + 24.0, y + 4.0, v(INK), esc(e));
        }
    }
    fn finish(mut self, table: String) -> Figure {
        self.s.push_str("</svg>\n");
        Figure { name: self.name, svg: self.s, table, points: self.points }
    }
}

fn desc(id: &str, name: &str, prov: &Prov, data: &str, seeds: &str, domain: &str) -> String {
    format!(
        "{id}. Generated by `cargo run --release -p murmur-sim --bin fig -- {name}` at murmur {} (tree {}). Data: {data}. Seeds: {seeds}. Domain: {domain}.",
        prov.sha, prov.tree
    )
}

fn md_table(header: &[&str], rows: &[Vec<String>]) -> String {
    let mut s = format!("| {} |\n|{}\n", header.join(" | "), "---|".repeat(header.len()));
    for r in rows {
        let _ = writeln!(s, "| {} |", r.join(" | "));
    }
    s
}

fn pct(v: f64) -> String {
    format!("{v:.1}%")
}

// ---------------------------------------------------------------------------------------------------------------
// The figures.

/// A figure the generator knows.
pub struct Def {
    pub name: &'static str,
    /// The post it is for, and what it shows.
    pub about: &'static str,
    pub build: fn(&Prov, &str) -> Result<Figure, String>,
}

pub const DEFS: [Def; 7] = [
    Def { name: "e9-arm-delay", about: "post 01: E9-sim, throws recovered against arm delay (ideal-state sim)", build: e9_arm_delay },
    Def { name: "hover-integrator", about: "post 01: takeoff to 1 m, before and after conditional integration (ideal-state sim)", build: hover_integrator },
    Def { name: "est-arm-delay", about: "post 2: truth, magnitude gate and throw rule against arm delay, gyro bias 0", build: est_arm_delay },
    Def { name: "est3-tilt-cliff", about: "post 2: E9-sim-est3, throws recovered at 150 ms against release tilt error", build: est3_tilt_cliff },
    Def { name: "hand-gate-amplitude", about: "post 4: E9-sim-hand (a), plain gate release tilt p95 against wind-up amplitude", build: hand_gate_amplitude },
    Def { name: "hold-drift", about: "post 4: E9-sim-trigger stress, gyro-only hold, release tilt p95 against hold time", build: hold_drift },
    Def { name: "heading-cliff", about: "post 5: E9-sim-heading, throws recovered at 150 ms against release heading error", build: heading_cliff },
];

/// Build one figure by name, from the compiled-in record.
pub fn build(name: &str, prov: &Prov) -> Result<Figure, String> {
    build_from(name, prov, RECORD)
}

/// Build one figure by name from the record text `rec` (a test can hand it an altered copy).
pub fn build_from(name: &str, prov: &Prov, rec: &str) -> Result<Figure, String> {
    let d = DEFS.iter().find(|d| d.name == name).ok_or_else(|| format!("no figure '{name}' (see --list)"))?;
    (d.build)(prov, rec)
}

const DELAYS: [(&str, f64); 5] = [("50 ms", 50.0), ("100 ms", 100.0), ("150 ms", 150.0), ("200 ms", 200.0), ("300 ms", 300.0)];
const EST1: &str = "E9-sim-est result";
const EST2: &str = "E9-sim-est2 result";
const EST3: &str = "E9-sim-est3 result";
const HAND: &str = "E9-sim-hand result";
const TRIG: &str = "E9-sim-trigger result";
const HEAD: &str = "E9-sim-heading result";

fn delay_row(rec: &str, heading: &str, row: &str) -> Result<Vec<(f64, f64)>, String> {
    DELAYS.iter().map(|&(c, x)| Ok((x, num(&cell(rec, heading, row, c)?)?))).collect()
}

fn delay_axes(p: &mut Plot) {
    p.x_ticks(&[50.0, 100.0, 150.0, 200.0, 250.0, 300.0].map(|t| (t, format!("{t:.0}"))));
    p.axis_titles("arm delay after release (ms)", "throws recovered, % of 300");
}

fn e9_arm_delay(prov: &Prov, rec: &str) -> Result<Figure, String> {
    let name = "e9-arm-delay";
    let truth = delay_row(rec, EST1, "truth (E9-sim)")?;
    let d = desc(
        "E9-sim",
        name,
        prov,
        "docs/EXPERIMENTS.md, 'E9-sim-est result', row 'truth (E9-sim)' (bin/throw's numbers, rerun as the control)",
        "initial conditions 42, gyro noise 11",
        "ideal-state sim, PLACEHOLDER airframe",
    );
    let mut p = Plot::new(name, (50.0, 300.0), (50.0, 100.0), "E9-sim, ideal-state sim: throws recovered against arm delay", &d);
    p.y_ticks(&[50.0, 60.0, 70.0, 80.0, 90.0, 100.0], 0);
    delay_axes(&mut p);
    p.reference_at(95.0, 50.0, 150.0, "pass line: 95% up to 150 ms", true);
    let pts: Vec<(f64, f64, String)> = truth.iter().map(|&(x, y)| (x, y, format!("true attitude: {} at {x:.0} ms", pct(y)))).collect();
    p.series(1, &pts);
    let last = truth[4];
    p.label(last.0, last.1, -10.0, 4.0, "end", &format!("{} at 300 ms", pct(last.1)));
    let table = md_table(&["arm delay", "success"], &truth.iter().map(|&(x, y)| vec![format!("{x:.0} ms"), pct(y)]).collect::<Vec<_>>());
    Ok(p.finish(table))
}

fn est_arm_delay(prov: &Prov, rec: &str) -> Result<Figure, String> {
    let name = "est-arm-delay";
    let truth = delay_row(rec, EST1, "truth (E9-sim)")?;
    let gate = delay_row(rec, EST1, "0")?;
    let rule = delay_row(rec, EST2, "0")?;
    let d = desc(
        "E9-sim-est and E9-sim-est2, gyro bias 0",
        name,
        prov,
        "docs/EXPERIMENTS.md, 'E9-sim-est result' rows 'truth (E9-sim)' and '0' (gate), 'E9-sim-est2 result' row '0' (rule)",
        "initial conditions 42, gyro noise 11, accelerometer noise 13, bias direction 7",
        "ideal-state sim (truth); estimated-attitude, ideal-position sim (gate, rule); PLACEHOLDER IMU and airframe",
    );
    let mut p = Plot::new(name, (50.0, 300.0), (50.0, 100.0), "Estimated-attitude, ideal-position sim: throws recovered against arm delay, gyro bias 0", &d);
    p.y_ticks(&[50.0, 60.0, 70.0, 80.0, 90.0, 100.0], 0);
    delay_axes(&mut p);
    p.reference_at(95.0, 50.0, 150.0, "pass line: 95% up to 150 ms", true);
    for (i, (label, row)) in [("true attitude", &truth), ("magnitude gate", &gate)].iter().enumerate() {
        let pts: Vec<(f64, f64, String)> = row.iter().map(|&(x, y)| (x, y, format!("{label}: {} at {x:.0} ms", pct(y)))).collect();
        p.series(i + 1, &pts);
    }
    // The rule's points lie on the true-attitude points, so it is drawn as markers only, over that line.
    for &(x, y) in &rule {
        p.marker(3, x, y, format!("throw rule: {} at {x:.0} ms", pct(y)));
    }
    p.legend(&["true attitude", "magnitude gate", "throw rule (dots, on the true-attitude line)"], 400.0);
    let rows: Vec<Vec<String>> = (0..5).map(|i| vec![format!("{:.0} ms", truth[i].0), pct(truth[i].1), pct(gate[i].1), pct(rule[i].1)]).collect();
    Ok(p.finish(md_table(&["arm delay", "true attitude", "gate, b = 0", "rule, b = 0"], &rows)))
}

fn est3_tilt_cliff(prov: &Prov, rec: &str) -> Result<Figure, String> {
    let name = "est3-tilt-cliff";
    let sec = section(rec, EST3)?;
    let t = tables(sec).into_iter().find(|t| t.header.first().map(|h| h == "e0 (rad)").unwrap_or(false)).ok_or("record: no e0 table in E9-sim-est3 result")?;
    let mut rows = Vec::new();
    for r in &t.rows {
        let e0 = num(&r[0])?;
        let pol = num(&cell(rec, EST3, &r[0], "policy b=0")?)?;
        let gate = num(&cell(rec, EST3, &r[0], "gate b=0")?)?;
        rows.push((e0, pol, gate));
    }
    let d = desc(
        "E9-sim-est3, 150 ms arm delay, gyro bias 0",
        name,
        prov,
        "docs/EXPERIMENTS.md, 'E9-sim-est3 result', columns 'policy b=0' and 'gate b=0'",
        "initial conditions 42, gyro noise 11, accelerometer noise 13, bias direction 7, tilt axis 17",
        "estimated-attitude, ideal-position sim; PLACEHOLDER IMU and airframe",
    );
    let mut p = Plot::new(name, (0.0, 0.5), (0.0, 100.0), "Estimated-attitude, ideal-position sim: throws recovered at 150 ms against release tilt error", &d);
    p.y_ticks(&[0.0, 20.0, 40.0, 60.0, 80.0, 100.0], 0);
    p.x_ticks(&[0.0, 0.1, 0.2, 0.3, 0.4, 0.5].map(|t| (t, format!("{t:.1}"))));
    p.axis_titles("release tilt error e0 (rad)", "throws recovered at 150 ms, % of 300");
    p.reference(95.0, 0.0, 0.5, "pass line: 95%");
    let pol: Vec<(f64, f64, String)> = rows.iter().map(|&(x, a, _)| (x, a, format!("throw rule: {} at {x:.2} rad", pct(a)))).collect();
    let gate: Vec<(f64, f64, String)> = rows.iter().map(|&(x, _, b)| (x, b, format!("magnitude gate: {} at {x:.2} rad", pct(b)))).collect();
    p.series(1, &pol);
    p.series(2, &gate);
    p.legend(&["throw rule", "magnitude gate"], 520.0);
    let r20 = rows.iter().find(|r| (r.0 - 0.2).abs() < 1e-9).ok_or("record: no e0 0.20 row")?;
    p.label(0.2, r20.1, 10.0, -10.0, "start", &format!("rule {} at 0.20 rad", pct(r20.1)));
    let tv: Vec<Vec<String>> = rows.iter().map(|r| vec![format!("{:.2} rad", r.0), pct(r.1), pct(r.2)]).collect();
    Ok(p.finish(md_table(&["e0", "rule, b = 0", "gate, b = 0"], &tv)))
}

fn hand_gate_amplitude(prov: &Prov, rec: &str) -> Result<Figure, String> {
    let name = "hand-gate-amplitude";
    let t = table_with_row(rec, HAND, "1 g")?;
    if t.header.first().map(|h| h != "A").unwrap_or(true) {
        return Err("record: the E9-sim-hand amplitude table is not headed 'A'".into());
    }
    let labels = ["0.25 g", "0.5 g", "1 g", "2 g"];
    let mut vals = Vec::new();
    for (i, l) in labels.iter().enumerate() {
        vals.push((i as f64, num(l)?, num(&cell(rec, HAND, l, "p95")?)?, num(&cell(rec, HAND, l, "fraction of wind-up steps admitted")?)?));
    }
    let d = desc(
        "E9-sim-hand (a), plain gate, T_w 0.50 s, b = 0, Omega 0",
        name,
        prov,
        "docs/EXPERIMENTS.md, 'E9-sim-hand result', the A table (columns 'p95' and 'fraction of wind-up steps admitted')",
        "initial conditions 42, gyro noise 11, accelerometer noise 13, bias direction 7, hand direction 43, hand gyro 31, hand accelerometer 37",
        "IMU-model sim, PLACEHOLDER hand model, IMU and airframe",
    );
    let mut p = Plot::new(name, (-0.4, 3.4), (0.0, 0.3), "IMU-model sim, PLACEHOLDER hand: release tilt error p95 against wind-up amplitude, plain gate", &d);
    p.y_ticks(&[0.0, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30], 2);
    p.x_ticks(&labels.iter().enumerate().map(|(i, l)| (i as f64, l.to_string())).collect::<Vec<_>>());
    p.axis_titles("wind-up amplitude A (T_w 0.50 s, no bias, no wobble)", "release tilt error, p95 over 300 throws (rad)");
    p.reference(0.20, -0.4, 3.4, "release spec: 0.20 rad");
    let pts: Vec<(f64, f64, String)> = vals.iter().map(|&(x, a, y, f)| (x, y, format!("A {a} g: p95 {y:.3} rad, {:.0}% of wind-up steps admitted", f * 100.0))).collect();
    p.series(1, &pts);
    p.label(2.0, vals[2].2, 0.0, -14.0, "middle", &format!("{:.3} rad at 1 g", vals[2].2));
    let tv: Vec<Vec<String>> = vals.iter().map(|&(_, a, y, f)| vec![format!("{a} g"), format!("{y:.3} rad"), format!("{:.0}%", f * 100.0)]).collect();
    Ok(p.finish(md_table(&["A", "release p95", "wind-up steps admitted"], &tv)))
}

fn hold_drift(prov: &Prov, rec: &str) -> Result<Figure, String> {
    let name = "hold-drift";
    let rows = [("cal residual", "gyro-only hold, cal residual, T_h 2 / 10 / 30 s"), ("spec residual", "gyro-only hold, spec residual, T_h 2 / 10 / 30 s")];
    let mut series = Vec::new();
    for (label, row) in rows {
        let th = nums(row.split("T_h").nth(1).ok_or("record: no T_h in the row label")?);
        let ys = nums(&cell(rec, TRIG, row, "release tilt p95")?);
        if th.len() != 3 || ys.len() != 3 {
            return Err(format!("record: '{row}' gives {} hold times and {} values, want 3 and 3", th.len(), ys.len()));
        }
        series.push((label, th.into_iter().zip(ys).collect::<Vec<(f64, f64)>>()));
    }
    let d = desc(
        "E9-sim-trigger stress rows, gyro-only hold (no accelerometer while held)",
        name,
        prov,
        "docs/EXPERIMENTS.md, 'E9-sim-trigger result', stress rows 'gyro-only hold, cal residual' and 'spec residual', column 'release tilt p95'",
        "initial conditions 42, gyro noise 11, accelerometer noise 13, bias direction 7, hand direction 43, motion 53, off-axis 59, pre-release gyro 31, pre-release accelerometer 37",
        "IMU-model sim, PLACEHOLDER hand model and IMU",
    );
    let mut p = Plot::new(name, (0.0, 30.0), (0.0, 1.6), "IMU-model sim, PLACEHOLDER hand: release tilt error p95 against hold time, gyro only while held", &d);
    p.y_ticks(&[0.0, 0.4, 0.8, 1.2, 1.6], 1);
    p.x_ticks(&[0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0].map(|t| (t, format!("{t:.0}"))));
    p.axis_titles("hold time T_h (s)", "release tilt error, p95 (rad)");
    p.reference(0.20, 0.0, 30.0, "release spec: 0.20 rad");
    for (i, (label, pts)) in series.iter().enumerate() {
        let what = if *label == "cal residual" { "bias residual after the 1 s calibration" } else { "bias residual at the 0.05 rad/s spec" };
        let m: Vec<(f64, f64, String)> = pts.iter().map(|&(x, y)| (x, y, format!("{what}: p95 {y:.3} rad after {x:.0} s"))).collect();
        p.series(i + 1, &m);
    }
    p.legend(&["residual after calibration", "residual at the 0.05 rad/s spec"], 430.0);
    let s = &series[1].1;
    p.label(s[2].0, s[2].1, -10.0, 4.0, "end", &format!("{:.3} rad after 30 s", s[2].1));
    let tv: Vec<Vec<String>> = (0..3).map(|i| vec![format!("{:.0} s", series[0].1[i].0), format!("{:.3} rad", series[0].1[i].1), format!("{:.3} rad", series[1].1[i].1)]).collect();
    Ok(p.finish(md_table(&["T_h", "cal residual", "spec residual"], &tv)))
}

fn heading_cliff(prov: &Prov, rec: &str) -> Result<Figure, String> {
    let name = "heading-cliff";
    let sec = section(rec, HEAD)?;
    let t = tables(sec).into_iter().find(|t| t.header.first().map(|h| h == "psi0 (rad)").unwrap_or(false) && t.header.iter().any(|h| h == "policy b=0")).ok_or("record: no psi0 grid in E9-sim-heading result")?;
    let mut tilt0 = Vec::new();
    let mut tilt20 = Vec::new();
    for r in &t.rows {
        let x = num(&r[0])?;
        tilt0.push((x, num(&cell(rec, HEAD, &r[0], "policy b=0")?)?));
        tilt20.push((x, num(&cell(rec, HEAD, &r[0], "policy, tilt 0.20, b=0")?)?));
    }
    let attr = table_with_row(rec, HEAD, "ok of 300, 150 ms")?;
    let mut ctrl = Vec::new();
    for h in attr.header.iter().skip(1) {
        let n = num(&cell(rec, HEAD, "ok of 300, 150 ms", h)?)?;
        ctrl.push((num(h)?, n));
    }
    let d = desc(
        "E9-sim-heading, 150 ms arm delay, gyro bias 0; and its attribution diagnostic",
        name,
        prov,
        "docs/EXPERIMENTS.md, 'E9-sim-heading result', columns 'policy b=0' and 'policy, tilt 0.20, b=0', and the attribution row 'ok of 300, 150 ms' (bin/throw_heading_diag, not registered)",
        "initial conditions 42, gyro noise 11, accelerometer noise 13, bias direction 7, tilt axis 17, heading sign 61",
        "estimated-attitude, ideal-position sim (the policy rows); ideal-state sim with a fixed heading error (controller alone); PLACEHOLDER IMU and airframe",
    );
    let mut p = Plot::new(name, (0.0, 1.5), (0.0, 100.0), "Estimated-attitude, ideal-position sim: throws recovered at 150 ms against release heading error", &d);
    p.y_ticks(&[0.0, 20.0, 40.0, 60.0, 80.0, 100.0], 0);
    p.x_ticks(&[0.0, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5].map(|t| (t, format!("{t:.2}"))));
    p.axis_titles("release heading error psi0 (rad)", "throws recovered at 150 ms, % of 300");
    p.reference(95.0, 0.0, 1.5, "pass line: 95%");
    let a: Vec<(f64, f64, String)> = tilt0.iter().map(|&(x, y)| (x, y, format!("policy, tilt 0: {} at {x:.2} rad", pct(y)))).collect();
    let b: Vec<(f64, f64, String)> = tilt20.iter().map(|&(x, y)| (x, y, format!("policy, tilt 0.20 rad: {} at {x:.2} rad", pct(y)))).collect();
    let c: Vec<(f64, f64, String)> = ctrl.iter().map(|&(x, n)| (x, n / 3.0, format!("controller alone: {n:.0} of 300 at {x:.2} rad"))).collect();
    p.series(1, &a);
    p.series(2, &b);
    p.series(3, &c);
    p.legend(&["policy, tilt error 0", "policy, tilt error 0.20 rad", "controller alone (true tilt, fixed heading error)"], 330.0);
    let mut tv = Vec::new();
    for &(x, y) in &tilt0 {
        let y2 = tilt20.iter().find(|r| r.0 == x).map(|r| pct(r.1)).unwrap_or_default();
        let c = ctrl.iter().find(|r| (r.0 - x).abs() < 1e-9).map(|r| format!("{:.0} of 300", r.1)).unwrap_or_default();
        tv.push(vec![format!("{x} rad"), pct(y), y2, c]);
    }
    for &(x, n) in &ctrl {
        if !tilt0.iter().any(|r| (r.0 - x).abs() < 1e-9) {
            tv.push(vec![format!("{x} rad"), String::new(), String::new(), format!("{n:.0} of 300")]);
        }
    }
    Ok(p.finish(md_table(&["psi0", "policy, tilt 0", "policy, tilt 0.20", "controller alone"], &tv)))
}

/// Session 00's takeoff: the `hover` scenario of `src/main.rs` (20 s, gyro noise 0, seed 1) from the ground, true state,
/// with the default gains ("after") and with `i_zone` so large the integrator never switches off ("before").
pub fn hover_traces() -> [(f32, Vec<(f32, f32)>); 2] {
    fn hover(_t: f32) -> V3 {
        V3::new(0.0, 0.0, 1.0)
    }
    fn none(_t: f32) -> V3 {
        V3::ZERO
    }
    let qp = QuadParams::micro45();
    let sc = Scenario { duration: 20.0, setpoint: hover, yaw: 0.0, disturbance: none, gyro_noise: 0.0, seed: 1 };
    let s0 = || State { p: V3::ZERO, v: V3::ZERO, q: Quat::IDENTITY, w: V3::ZERO, thrust: [0.0; 4] };
    let before = PositionGains { i_zone: 1e9, ..PositionGains::default() };
    [before, PositionGains::default()].map(|g| {
        let r = simulate_with_gains(&qp, &sc, s0(), 0.0, false, Attitude::Truth, g).0;
        (g.i_zone, r.trace.iter().map(|x| (x.t, x.p.z)).collect())
    })
}

/// Peak altitude and the time it was reached.
pub fn peak(trace: &[(f32, f32)]) -> (f32, f32) {
    trace.iter().fold((0.0, f32::MIN), |m, &(t, z)| if z > m.1 { (t, z) } else { m })
}

fn hover_integrator(prov: &Prov, _rec: &str) -> Result<Figure, String> {
    let name = "hover-integrator";
    let tr = hover_traces();
    let d = desc(
        "E1-sim takeoff (session 00, BUILDLOG 2026-12-03)",
        name,
        prov,
        "murmur_sim::simulate_with_gains, the `hover` scenario of src/main.rs, Attitude::Truth; 'before' is i_zone 1e9 (the integrator never switches off), 'after' the default i_zone 0.3 m",
        "gyro noise seed 1, with the noise off",
        "ideal-state sim, PLACEHOLDER airframe",
    );
    let mut p = Plot::new(name, (0.0, 8.0), (0.0, 1.25), "Ideal-state sim: takeoff from the ground to 1 m, before and after conditional integration", &d);
    p.y_ticks(&[0.0, 0.25, 0.5, 0.75, 1.0, 1.25], 2);
    p.x_ticks(&[0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0].map(|t| (t, format!("{t:.0}"))));
    p.axis_titles("time (s)", "altitude (m)");
    p.reference(1.0, 0.0, 8.0, "setpoint: 1 m");
    let mut rows = Vec::new();
    for (i, (label, (_, trace))) in [("before", &tr[0]), ("after", &tr[1])].iter().enumerate() {
        let pts: Vec<(f64, f64)> = trace.iter().step_by(2).filter(|x| x.0 <= 8.0 + 1e-4).map(|&(t, z)| (t as f64, z as f64)).collect();
        p.polyline(i + 1, &pts);
        let (tp, zp) = peak(trace);
        let over = (zp - 1.0) * 100.0;
        p.marker(i + 1, tp as f64, zp as f64, format!("{label}: peak {zp:.3} m at {tp:.2} s ({over:.1}% overshoot)"));
        rows.push(vec![label.to_string(), format!("{zp:.3} m"), format!("{over:.1}%"), format!("{tp:.2} s")]);
    }
    let (t0, z0) = peak(&tr[0].1);
    let (t1, z1) = peak(&tr[1].1);
    p.label(t0 as f64, z0 as f64, 10.0, -8.0, "start", &format!("before: peak {z0:.3} m"));
    p.label(t1 as f64, z1 as f64, 10.0, 18.0, "start", &format!("after: peak {z1:.3} m"));
    p.legend(&["before (integrator always on)", "after (i_zone 0.3 m)"], 440.0);
    Ok(p.finish(md_table(&["", "z peak", "overshoot", "at"], &rows)))
}
