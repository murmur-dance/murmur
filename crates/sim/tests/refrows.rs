//! `murmur_sim::refrows` (#40, session 18; new file): the reference rows the controls of `bin/gyro_cal` and
//! `bin/throw_heading` compute at run time. Each function is a copy of a reference binary's loop, and the binaries keep
//! their own copies, so these tests run the binaries at this commit and compare every row they print. That holds at any
//! controller: nothing here pins a count.
//!
//! Not covered: E9-sim-est3 at e0 > 0 against `bin/throw_est3` (its rows come after 135 of its conditions; too slow for
//! the suite). That copy is checked here at e0 = 0, and once at e0 = 0.20 by session 18's identity run.
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_sim::refrows::{self, Counts};
use murmur_sim::QuadParams;
use std::collections::HashMap;
use std::process::{Command, Stdio};

const DELAYS: [f32; 5] = [0.05, 0.10, 0.15, 0.20, 0.30];

/// Spawn a binary, run `work` while it runs, then return its stdout (it must exit 0).
fn alongside<T>(bin: &str, work: impl FnOnce() -> T) -> (String, T) {
    let child = Command::new(bin).stdout(Stdio::piped()).spawn().unwrap_or_else(|e| panic!("{bin}: {e}"));
    let mine = work();
    let out = child.wait_with_output().unwrap();
    assert!(out.status.success(), "{bin} exited {:?}", out.status);
    (String::from_utf8(out.stdout).unwrap(), mine)
}

/// Every condition at once, one thread each.
fn all<K: Copy + Send + Sync>(keys: &[K], f: impl Fn(K) -> Counts + Sync) -> Vec<Counts> {
    std::thread::scope(|s| {
        let f = &f;
        let hs: Vec<_> = keys.iter().map(|&k| s.spawn(move || f(k))).collect();
        hs.into_iter().map(|h| h.join().unwrap()).collect()
    })
}

#[test]
fn e9_is_what_bin_throw_prints() {
    let qp = QuadParams::micro45();
    let (text, mine) = alongside(env!("CARGO_BIN_EXE_throw"), || all(&DELAYS, |d| refrows::e9(&qp, d)));
    // `{delay}s {success}% {p50} {p95} {crashes}`; ok is success% x 3 (n = 300, printed to 0.1%).
    let rows: Vec<(f32, usize, usize)> = text
        .lines()
        .filter_map(|l| {
            let t: Vec<&str> = l.split_whitespace().collect();
            let d = t.first()?.strip_suffix('s')?.parse::<f32>().ok()?;
            let pct = t.get(1)?.strip_suffix('%')?.parse::<f32>().ok()?;
            Some((d, (pct * 3.0).round() as usize, t.get(4)?.parse().ok()?))
        })
        .collect();
    assert_eq!(rows.len(), 5, "{text}");
    for ((d, ok, crash), (want_d, m)) in rows.iter().zip(DELAYS.iter().zip(&mine)) {
        assert!((d - want_d).abs() < 1e-6, "delay {d}");
        assert_eq!((*ok, *crash), (m.ok, m.crash), "E9-sim at {d} s");
    }
}

/// `bin/throw_est2`'s rows by (label, delay): `{label} {delay}s {success}% {ok} {p50} {p95} {crash} ...`.
fn est2_rows(text: &str) -> HashMap<(String, String), Counts> {
    let mut m = HashMap::new();
    for l in text.lines() {
        let t: Vec<&str> = l.split_whitespace().collect();
        let Some(i) = t.iter().position(|s| s.strip_suffix('s').map(|d| d.parse::<f32>().is_ok()).unwrap_or(false)) else { continue };
        let (Some(ok), Some(crash)) = (t.get(i + 2).and_then(|s| s.parse().ok()), t.get(i + 5).and_then(|s| s.parse().ok())) else { continue };
        m.insert((t[..i].join(" "), t[i].to_string()), Counts { ok, crash });
    }
    m
}

#[test]
fn est_gate_and_est2_policy_are_what_bin_throw_est2_prints() {
    let (qp, g, pol) = (QuadParams::micro45(), MahonyGains::default(), ThrowAccelPolicy::default());
    let biases = [0.0f32, 0.01, 0.05, 0.2];
    let keys: Vec<(bool, f32, f32)> = [false, true].iter().flat_map(|&p| biases.iter().flat_map(move |&b| DELAYS.map(|d| (p, b, d)))).collect();
    let (text, mine) = alongside(env!("CARGO_BIN_EXE_throw_est2"), || {
        all(&keys, |(p, b, d)| if p { refrows::est2_policy(&qp, g, pol, b, d) } else { refrows::est_gate(&qp, g, b, d) })
    });
    let rows = est2_rows(&text);
    assert_eq!(rows.len(), 45, "5 truth, 20 gate and 20 policy rows:\n{text}");
    for (&(p, b, d), m) in keys.iter().zip(&mine) {
        let key = (format!("{} b={b}", if p { "pol" } else { "gate" }), format!("{d:.2}s"));
        assert_eq!(rows.get(&key), Some(m), "{key:?}");
    }
}

#[test]
fn est3_at_zero_tilt_error_is_est2_and_the_gate() {
    // bin/throw_est3's own control, at any gains: the initial-error path with no error is the policy and gate paths.
    let (qp, g, pol) = (QuadParams::micro45(), MahonyGains::default(), ThrowAccelPolicy::default());
    let keys: Vec<(bool, f32, f32)> = [false, true].iter().flat_map(|&p| [0.0f32, 0.05].iter().flat_map(move |&b| DELAYS.map(|d| (p, b, d)))).collect();
    let via3 = all(&keys, |(p, b, d)| refrows::est3(&qp, g, if p { Some(pol) } else { None }, b, 0.0, d));
    let via2 = all(&keys, |(p, b, d)| if p { refrows::est2_policy(&qp, g, pol, b, d) } else { refrows::est_gate(&qp, g, b, d) });
    assert_eq!(via3, via2);
    // And a tilt error does reach the rows (the e0 argument is not ignored).
    let tilted = all(&keys, |(p, b, d)| refrows::est3(&qp, g, if p { Some(pol) } else { None }, b, 0.5, d));
    assert_ne!(tilted, via3);
}
