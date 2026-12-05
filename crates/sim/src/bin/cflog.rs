//! Crazyflie SD-deck logs (session 17, #42): decode, summarize, and run the registered REF-bench analyses
//! (docs/EXPERIMENTS.md, "REF-bench registration"). Domain of every number it prints from a real log: bench, reference
//! platform (Crazyflie 2.1 Brushless), not murmur's parts.
//!
//!   cflog summary <log> [--allow-truncated]
//!   cflog ref-imu-still <log>
//!   cflog ref-imu-faces +x=<log> -x=<log> +y=<log> -y=<log> +z=<log> -z=<log>
//!   cflog fixture <out>        (writes a synthetic fixture, marked as one, for checking the decoder against Bitcraze's)
//!   cflog dump <log> [--allow-truncated]   (every record, one line each, for that check)
use murmur_sim::cflog::*;
use murmur_sim::provenance;
use murmur_sim::refbench::*;
use std::process::exit;

fn read(path: &str, mode: ReadMode) -> Log {
    let bytes = std::fs::read(path).unwrap_or_else(|e| {
        eprintln!("cflog: cannot read {path}: {e}");
        exit(1)
    });
    parse(&bytes, mode).unwrap_or_else(|e| {
        println!("{path}: not decoded ({e}); VOID");
        exit(2)
    })
}

fn ident(path: &str, log: &Log) -> String {
    format!("log {path} | {} bytes | stored CRC {}", log.bytes, log.crc.map_or("none".into(), |c| format!("{c:08x}")))
}

fn axis_line(name: &str, unit: &str, a: &AxisStill) -> String {
    format!(
        "{name} | mean {:+.6} {unit} | sigma(0.1 s) {:.3e} sigma(1 s) {:.3e} slope {:+.3} | N {} | per 1 kHz sample {} | instability {:.3e} at {:.2} s",
        a.mean,
        a.density.sigma_01,
        a.density.sigma_1,
        a.density.slope,
        a.density.n.map_or("none (slope outside -0.5 +- 0.1)".into(), |n| format!("{n:.3e} {unit}/sqrt(Hz)")),
        a.per_sample.map_or("none".into(), |s| format!("{s:.4} {unit}")),
        a.instability.0,
        a.instability.1
    )
}

fn fixture() -> Vec<u8> {
    let v = |n: &str, ty| Var { name: n.into(), ty };
    let ff = EventType {
        id: 0xFFFF,
        name: "fixedFrequency".into(),
        vars: vec![v("acc.x", VarType::F32), v("gyro.z", VarType::F32), v("motor.m1", VarType::U16), v("motor.m1_rpm", VarType::U16), v("t8", VarType::I8), v("t32", VarType::I32), v("u8", VarType::U8), v("u32", VarType::U32), v("i16", VarType::I16)],
    };
    let ev = EventType { id: 7, name: "someEvent".into(), vars: vec![v("half", VarType::F16), v("acc.z", VarType::F32)] };
    let mut recs = Vec::new();
    for k in 0..50u64 {
        let x = k as f64;
        recs.push((0xFFFF, 1_000_000 + 1000 * k, vec![0.01 * x - 0.2, -1.5 + 0.03 * x, 100.0 * x, 65535.0 - x, -(x as i8 as f64), -70000.0 * x, 3.0 * x, 4_000_000_000.0 - x, -300.0 * x]));
        if k % 10 == 3 {
            recs.push((7, 1_000_000 + 1000 * k + 400, vec![0.5 + x * 0.25, 1.0 - 0.001 * x]));
        }
    }
    encode_fixture(2, &[ff, ev], &recs)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mode = if args.iter().any(|a| a == "--allow-truncated") { ReadMode::AllowTruncated } else { ReadMode::Strict };
    let pos: Vec<&String> = args.iter().filter(|a| !a.starts_with("--")).collect();
    println!("cflog | {}", provenance::line());
    match pos.first().map(|s| s.as_str()) {
        Some("summary") if pos.len() == 2 => {
            let log = read(pos[1], mode);
            println!("{}", ident(pos[1], &log));
            print!("{}", log.summary());
            for e in &log.events {
                if let Some(g) = log.gaps(&e.name, PERIOD_US, GAP_TOL) {
                    if e.name == EVENT {
                        println!("{} gaps at {} us: missing {} ({:.5}), max step {} us, backwards {}", e.name, PERIOD_US, g.missing, g.missing_share, g.max_step_us, g.backwards);
                    }
                }
            }
        }
        Some("dump") if pos.len() == 2 => {
            let log = read(pos[1], mode);
            for (e, s) in log.events.iter().zip(&log.data) {
                for (r, t) in s.t_us.iter().enumerate() {
                    let vals: Vec<String> = s.cols.iter().map(|c| format!("{:?}", c[r])).collect();
                    println!("{} {} {}", e.name, t, vals.join(" "));
                }
            }
        }
        Some("ref-imu-still") if pos.len() == 2 => {
            let log = read(pos[1], ReadMode::Strict);
            println!("REF-imu still | domain: bench, reference platform (Crazyflie 2.1 Brushless BMI088), not murmur's IMU | {}", ident(pos[1], &log));
            match imu_still(&log, false) {
                Err(v) => {
                    println!("VOID: {v:?}");
                    exit(2);
                }
                Ok(r) => {
                    println!("{} samples over {:.1} s; baro.temp {}", r.samples, r.seconds, r.temp.map_or("not logged".into(), |(a, b)| format!("{a:.2} to {b:.2} C")));
                    for (k, a) in ["x", "y", "z"].iter().zip(&r.gyro) {
                        println!("{}", axis_line(&format!("gyro.{k}"), "rad/s", a));
                    }
                    for (k, a) in ["x", "y", "z"].iter().zip(&r.acc) {
                        println!("{}", axis_line(&format!("acc.{k}"), "m/s^2", a));
                    }
                    println!("compare: gyro per-sample PLACEHOLDER 0.05 rad/s, accelerometer 0.05 m/s^2; gyro bias lines 0.05 and 0.2 rad/s");
                }
            }
        }
        Some("ref-imu-faces") if pos.len() == 7 => {
            let mut faces = [(f64::NAN, f64::NAN); 3];
            for spec in &pos[1..] {
                let (face, path) = spec.split_once('=').unwrap_or_else(|| {
                    eprintln!("cflog: face spec {spec} is not +x=<log>");
                    exit(1)
                });
                let k = match &face[1..] {
                    "x" => 0,
                    "y" => 1,
                    "z" => 2,
                    _ => {
                        eprintln!("cflog: face {face}");
                        exit(1)
                    }
                };
                let log = read(path, ReadMode::Strict);
                println!("{} {}", face, ident(path, &log));
                let m = mean_of(&log, ["acc.x", "acc.y", "acc.z"][k], false).unwrap_or_else(|v| {
                    println!("VOID ({face}): {v:?}");
                    exit(2)
                });
                if face.starts_with('+') {
                    faces[k].0 = m;
                } else {
                    faces[k].1 = m;
                }
            }
            if faces.iter().any(|(a, b)| a.is_nan() || b.is_nan()) {
                println!("VOID: each of +x -x +y -y +z -z needs one log");
                exit(2);
            }
            let b = accel_bias(faces);
            println!("REF-imu accelerometer bias | domain: bench, reference platform | x {:+.4} y {:+.4} z {:+.4} m/s^2 | compare: E9-sim-sens break 0.503 m/s^2", b[0], b[1], b[2]);
        }
        Some("fixture") if pos.len() == 2 => {
            let b = fixture();
            std::fs::write(pos[1], &b).unwrap_or_else(|e| {
                eprintln!("cflog: cannot write {}: {e}", pos[1]);
                exit(1)
            });
            println!("wrote a SYNTHETIC fixture ({} bytes, event type {SYNTHETIC}) to {}", b.len(), pos[1]);
        }
        _ => {
            eprintln!("usage: cflog summary|dump <log> [--allow-truncated] | ref-imu-still <log> | ref-imu-faces +x=<log> ... -z=<log> | fixture <out>");
            exit(1);
        }
    }
}
