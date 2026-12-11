//! `murmur_sim::refrows`' session 30 copies (#50; new file): `est`, `hand`, `trigger` and `heading`. Each is a copy of a
//! reference binary's loop, and the binaries keep their own, so these tests run the binaries at this commit and compare
//! the rows they print. That holds at any controller: nothing here pins a count.
//!
//! Not covered: `heading` at psi0 > 0 against `bin/throw_heading`, whose full grid takes minutes. It is checked here at
//! psi0 = 0 against the E9-sim-est and -est2 loops and is shown to read psi0; `bin/throw_lh`'s and `bin/throw_lh2`'s C4
//! compare their own loop with it at psi0 0.1 and 0.2 on every run.
use murmur_core::estimator::{MahonyGains, ThrowAccelPolicy};
use murmur_sim::refrows::{self, Counts, HandRow};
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

/// Every key at once, one thread each.
fn all<K: Copy + Send + Sync, V: Send>(keys: &[K], f: impl Fn(K) -> V + Sync) -> Vec<V> {
    std::thread::scope(|s| {
        let f = &f;
        let hs: Vec<_> = keys.iter().map(|&k| s.spawn(move || f(k))).collect();
        hs.into_iter().map(|h| h.join().unwrap()).collect()
    })
}

#[test]
fn est_is_what_bin_throw_est_prints() {
    let (qp, g) = (QuadParams::micro45(), MahonyGains::default());
    let biases = [0.0f32, 0.01, 0.05, 0.2];
    let keys: Vec<(f32, f32)> = biases.iter().flat_map(|&b| DELAYS.map(|d| (b, d))).collect();
    let (text, mine) = alongside(env!("CARGO_BIN_EXE_throw_est"), || all(&keys, |(b, d)| refrows::est(&qp, g, b, d)));
    // `{label} {delay}s {success}% {ok} {p50} {p95} {crash} ...`, the label `b={b}`.
    let mut rows = HashMap::new();
    for l in text.lines() {
        let t: Vec<&str> = l.split_whitespace().collect();
        if t.len() < 7 || !t[0].starts_with("b=") {
            continue;
        }
        let (Ok(ok), Ok(crash)) = (t[3].parse(), t[6].parse()) else { continue };
        rows.insert((t[0].to_string(), t[1].to_string()), Counts { ok, crash });
    }
    assert_eq!(rows.len(), 20, "20 gate rows:\n{text}");
    for (&(b, d), m) in keys.iter().zip(&mine) {
        let key = (format!("b={b}"), format!("{d:.2}s"));
        assert_eq!(rows.get(&key), Some(m), "{key:?}");
    }
}

#[test]
fn hand_is_what_bin_hand_throw_prints() {
    let qp = QuadParams::micro45();
    // (b, T_w, A, Om): the E9-sim-hand (b) row bin/held_trigger checks, and three corners of the grid.
    let conds = [(0.05f32, 0.5f32, 0.25f32, 4.0f32), (0.0, 0.15, 2.0, 0.0), (0.05, 0.3, 1.0, 0.0), (0.0, 0.5, 0.5, 4.0)];
    let (text, mine) = alongside(env!("CARGO_BIN_EXE_hand_throw"), || {
        all(&conds, |(b, tw, a, om)| [refrows::hand(&qp, b, tw, a, om, 0), refrows::hand(&qp, b, tw, a, om, 1)])
    });
    // `b T_w A Om | g_p50 g_p95 g_max gb95 g_ad | h_p50 h_p95 h_max hb95 h_ad | f_p95 f_max | gate ok x3 | held ok x3 held cr x3`
    let mut rows: HashMap<String, Vec<String>> = HashMap::new();
    for l in text.lines() {
        let parts: Vec<&str> = l.split('|').map(str::trim).collect();
        if parts.len() != 6 {
            continue;
        }
        let key: Vec<&str> = parts[0].split_whitespace().collect();
        if key.len() != 4 || key[0].parse::<f32>().is_err() {
            continue;
        }
        rows.insert(key.join(" "), parts[1..].iter().flat_map(|p| p.split_whitespace().map(String::from)).collect());
    }
    assert_eq!(rows.len(), 48, "48 conditions:\n{text}");
    for (&(b, tw, a, om), [gate, held]) in conds.iter().zip(&mine) {
        let key = format!("{b} {tw} {a} {om}");
        let r = rows.get(&key).unwrap_or_else(|| panic!("{key}"));
        let n = |i: usize| r[i].parse::<usize>().unwrap();
        // gate: p50 p95 max (0-2), ok (12-14); held: p50 p95 max (5-7), ok (15-17), crash (18-20).
        assert_eq!(gate.tilt, [r[0].clone(), r[1].clone(), r[2].clone()], "{key} gate tilt");
        assert_eq!(gate.ok, [n(12), n(13), n(14)], "{key} gate ok");
        let want = HandRow { tilt: [r[5].clone(), r[6].clone(), r[7].clone()], ok: [n(15), n(16), n(17)], crash: [n(18), n(19), n(20)] };
        assert_eq!(held, &want, "{key} held");
    }
}

#[test]
fn trigger_is_what_bin_held_trigger_prints() {
    let qp = QuadParams::micro45();
    // (spec, T_h, sway, A): the "T1 cal 2 tremor" rows the detect and Lighthouse binaries check, and two more.
    let conds = [(false, 2.0f32, false, 1.0f32), (false, 2.0, false, 0.25), (true, 10.0, true, 1.0), (false, 0.0, true, 0.25)];
    let (text, mine) = alongside(env!("CARGO_BIN_EXE_held_trigger"), || {
        all(&conds, |(spec, hold, sway, swing)| refrows::trigger(&qp, spec, hold, sway, swing))
    });
    // `T1 cal|spec T_h tremor|sway A | p50 p95 max | ent95 res95 h_ad cal | ok x3 crash x3`
    let mut rows: HashMap<String, Vec<String>> = HashMap::new();
    for l in text.lines() {
        let parts: Vec<&str> = l.split('|').map(str::trim).collect();
        if parts.len() != 4 || !parts[0].starts_with("T1 ") {
            continue;
        }
        let key = parts[0].split_whitespace().collect::<Vec<_>>().join(" ");
        rows.insert(key, [parts[1], parts[3]].iter().flat_map(|p| p.split_whitespace().map(String::from)).collect());
    }
    assert_eq!(rows.len(), 32, "32 main conditions:\n{text}");
    for (&(spec, hold, sway, swing), got) in conds.iter().zip(&mine) {
        let key = format!("T1 {} {hold} {} {swing}", if spec { "spec" } else { "cal" }, if sway { "sway" } else { "tremor" });
        let r = rows.get(&key).unwrap_or_else(|| panic!("{key}"));
        let n = |i: usize| r[i].parse::<usize>().unwrap();
        let want = HandRow { tilt: [r[0].clone(), r[1].clone(), r[2].clone()], ok: [n(3), n(4), n(5)], crash: [n(6), n(7), n(8)] };
        assert_eq!(got, &want, "{key}");
    }
}

#[test]
fn heading_at_zero_heading_error_is_the_est_loops_and_reads_psi() {
    let (qp, g, pol) = (QuadParams::micro45(), MahonyGains::default(), ThrowAccelPolicy::default());
    let keys: Vec<(bool, f32, f32)> = [false, true].iter().flat_map(|&p| [0.0f32, 0.05].iter().flat_map(move |&b| DELAYS.map(|d| (p, b, d)))).collect();
    let via_h = all(&keys, |(p, b, d)| refrows::heading(&qp, g, if p { Some(pol) } else { None }, b, 0.0, 0.0, d));
    let via_2 = all(&keys, |(p, b, d)| if p { refrows::est2_policy(&qp, g, pol, b, d) } else { refrows::est_gate(&qp, g, b, d) });
    assert_eq!(via_h, via_2);
    // With a tilt error and no heading error it is E9-sim-est3's row.
    let tilt_h = all(&keys, |(p, b, d)| refrows::heading(&qp, g, if p { Some(pol) } else { None }, b, 0.2, 0.0, d));
    let tilt_3 = all(&keys, |(p, b, d)| refrows::est3(&qp, g, if p { Some(pol) } else { None }, b, 0.2, d));
    assert_eq!(tilt_h, tilt_3);
    // And psi0 reaches the rows.
    let turned = all(&keys, |(p, b, d)| refrows::heading(&qp, g, if p { Some(pol) } else { None }, b, 0.0, 1.0, d));
    assert_ne!(turned, via_h);
}
