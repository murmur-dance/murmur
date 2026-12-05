//! The identity check's native side (#57). Drives the native build through the same exported calls as
//! `check/trace.mjs` drives the wasm build, and prints the same text: the provenance line, the case, then the state row
//! as f32 bits before the first step and after every step.
//!
//! Usage: `trace <scenario> <seed> <steps> [key=value ...] [@step:key=value ...]`. `key=value` is set before the
//! first step; `@step:key=value` once `step` steps have been taken. Keys are numbers (README, "Keys").
//! Exit 2 on a bad argument or a rejected `sim_set`. A live run, not a result of record.
use murmur_wasm::*;
use std::io::Write;

fn parse_set(s: &str) -> Option<(Option<u64>, u32, f64)> {
    let (at, kv) = match s.strip_prefix('@') {
        Some(r) => {
            let (a, kv) = r.split_once(':')?;
            (Some(a.parse().ok()?), kv)
        }
        None => (None, s),
    };
    let (k, v) = kv.split_once('=')?;
    Some((at, k.parse().ok()?, v.parse().ok()?))
}

fn die(msg: &str) -> ! {
    eprintln!("trace: {msg}");
    std::process::exit(2)
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() < 3 {
        die("usage: trace <scenario> <seed> <steps> [key=value ...] [@step:key=value ...]");
    }
    let num = |i: usize| a[i].parse::<u32>().unwrap_or_else(|_| die(&format!("not a u32: {}", a[i])));
    let (scenario, seed, steps) = (num(0), num(1), num(2));
    let sets: Vec<_> = a[3..].iter().map(|s| parse_set(s).unwrap_or_else(|| die(&format!("bad set: {s}")))).collect();
    let h = sim_new(scenario, seed);
    if h == 0 {
        die(&format!("unknown scenario {scenario}"));
    }
    let apply = |at: Option<u64>| {
        for &(when, k, v) in &sets {
            if when == at {
                let r = sim_set(h, k, v);
                if r != OK {
                    die(&format!("sim_set({k}, {v}) = {r}"));
                }
            }
        }
    };
    let out = std::io::stdout();
    let mut w = std::io::BufWriter::new(out.lock());
    writeln!(w, "{}", info()).unwrap();
    writeln!(w, "case {}", a.join(" ")).unwrap();
    apply(None);
    let mut buf = [0.0f32; STATE_LEN];
    let mut line = |w: &mut std::io::BufWriter<std::io::StdoutLock>, k: u64| {
        // SAFETY: `buf` holds STATE_LEN f32s.
        let n = unsafe { sim_state(h, buf.as_mut_ptr(), STATE_LEN as u32) };
        if n != STATE_LEN as i32 {
            die(&format!("sim_state = {n}"));
        }
        write!(w, "{k}").unwrap();
        for x in buf {
            write!(w, " {:08x}", x.to_bits()).unwrap();
        }
        writeln!(w).unwrap();
    };
    line(&mut w, 0);
    for k in 0..steps as u64 {
        apply(Some(k));
        if sim_step(h, 1) != 1 {
            die("sim_step failed");
        }
        line(&mut w, k + 1);
    }
    w.flush().unwrap();
}
