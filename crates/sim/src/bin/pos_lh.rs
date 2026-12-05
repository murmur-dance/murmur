//! E2-sim (session 16): the Lighthouse + IMU position estimator against E2's line. Registered in docs/EXPERIMENTS.md
//! (commit 723dadc) before this binary existed. Domain: the estimate is estimated-state sim; open loop the controller flies
//! on the true position, closed loop on the estimate. IMU- and Lighthouse-model sim, every number PLACEHOLDER.
//! Controls (mismatch: VOID, exit code 2, before any row is printed): C1 `simulate_pos` with the fit at the truth equals
//! `simulate_split` bit for bit; C2 Lighthouse off fails the hover line in every seed; C3 closed loop H differs from open.
use murmur_core::control::PositionGains;
use murmur_core::estimator::ThrowAccelPolicy;
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

const SEEDS: u64 = 20;
const W: (f32, f32) = (10.0, 20.0);
const L_STATIC: f32 = 0.03; // m, E2
const L_MOVING: f32 = 0.05; // m, E2
const L_E1: f32 = 0.10; // m, E1-sim
const MIN_SPEED: f32 = 0.8; // m/s, the moving lines' guard
const OUTAGE: (f32, f32) = (12.0, 13.0);

#[derive(Clone, Copy, PartialEq)]
enum Scen {
    H,
    C,
}

#[derive(Clone, Copy)]
struct Knobs {
    sigma_x: f32,
    on: [bool; 2],
    outage: bool,
    pose_err: bool,
}

const NOMINAL: Knobs = Knobs { sigma_x: 1.0, on: [true, true], outage: false, pose_err: false };

struct One {
    rms_e: f32,
    max_e: f32,
    speed: f32,
    seen3: f32,
    fixes: u32,
    head_end: f32,
    track: f32,
    killed: bool,
    e13: f32,
    max_out: f32,
    settle: f32,
    fp: u64,
}

fn setpoint(s: Scen) -> fn(f32) -> V3 {
    match s {
        Scen::H => e2_hover,
        Scen::C => e2_circle,
    }
}

/// Turn `q` (station frame to world) by `angle` about the station's own `axis` (0 x, 1 y).
fn turned(q: Quat, axis: usize, angle: f32) -> Quat {
    let (s, c) = ((0.5 * angle).sin(), (0.5 * angle).cos());
    let r = if axis == 0 { Quat { w: c, x: s, y: 0.0, z: 0.0 } } else { Quat { w: c, x: 0.0, y: s, z: 0.0 } };
    q.hamilton(r).normalized()
}

fn fingerprint(r: &Report) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for s in &r.trace {
        for b in [s.t, s.p.x, s.p.y, s.p.z, s.p_des.x, s.p_des.y, s.p_des.z, s.tilt, s.sat as u8 as f32].map(f32::to_bits) {
            h = (h ^ b as u64).wrapping_mul(0x100000001b3);
        }
    }
    h
}

fn case(s: Scen, i: u64, closed: bool, k: Knobs) -> (Scenario, ImuParams, murmur_core::estimator::Mahony, LhSim, PosRun) {
    let (sc, imu, start, mut lh) = e2_case(setpoint(s), i);
    lh.sigma *= k.sigma_x;
    lh.fix.sigma *= k.sigma_x;
    lh.on = k.on;
    let mut pr = PosRun::nominal(&lh, e2_start().p + E2_P0_ERR, closed);
    if k.outage {
        pr.outage = Some(OUTAGE);
    }
    if k.pose_err {
        pr.fw_stations[0].origin = pr.fw_stations[0].origin + V3::new(0.02, 0.0, 0.0);
        pr.fw_stations[0].q = turned(pr.fw_stations[0].q, 1, 0.002);
        pr.fw_stations[1].origin = pr.fw_stations[1].origin + V3::new(0.0, -0.02, 0.0);
        pr.fw_stations[1].q = turned(pr.fw_stations[1].q, 0, 0.002);
    }
    (sc, imu, start, lh, pr)
}

fn run_one(s: Scen, i: u64, closed: bool, k: Knobs) -> One {
    let qp = QuadParams::micro45();
    let (sc, imu, start, lh, pr) = case(s, i, closed, k);
    let (r, st, pt) = simulate_pos(&qp, &sc, e2_start(), imu, ThrowAccelPolicy::default(), start, lh, &pr);
    One {
        rms_e: pt.rms_err(W.0, W.1),
        max_e: pt.max_err(W.0, W.1),
        speed: pt.mean_speed(W.0, W.1),
        seen3: if pt.sweeps > 0 { pt.sweeps_seen3 as f32 / pt.sweeps as f32 } else { f32::NAN },
        fixes: st.lh_fixes,
        head_end: st.heading_err_end,
        track: r.rms(W.0, W.1),
        killed: r.killed,
        e13: pt.err_at(OUTAGE.1),
        max_out: pt.max_err(OUTAGE.0, OUTAGE.1 + 1.0),
        settle: pt.settled_after(OUTAGE.1, 0.01) - OUTAGE.1,
        fp: fingerprint(&r),
    }
}

fn run_row(s: Scen, closed: bool, k: Knobs) -> Vec<One> {
    (0..SEEDS).map(|i| run_one(s, i, closed, k)).collect()
}

/// Largest value, NaN if any is NaN.
fn worst(v: impl Iterator<Item = f32>) -> f32 {
    v.fold(f32::NEG_INFINITY, |a, b| if a.is_nan() || b.is_nan() { f32::NAN } else { a.max(b) })
}

fn lowest(v: impl Iterator<Item = f32>) -> f32 {
    v.fold(f32::INFINITY, |a, b| if a.is_nan() || b.is_nan() { f32::NAN } else { a.min(b) })
}

fn median(v: impl Iterator<Item = f32>) -> f32 {
    let mut x: Vec<f32> = v.collect();
    if x.iter().any(|a| a.is_nan()) {
        return f32::NAN;
    }
    x.sort_by(f32::total_cmp);
    0.5 * (x[(x.len() - 1) / 2] + x[x.len() / 2])
}

fn print_row(name: &str, r: &[One], closed: bool) {
    let mm = |x: f32| x * 1000.0;
    print!(
        "{name} | RMS_e worst {:.2} mm median {:.2} mm | max |e| {:.2} mm | speed min {:.3} m/s | >=3 seen {:.3} | fixes min {} | heading end worst {:.4} rad",
        mm(worst(r.iter().map(|o| o.rms_e))),
        mm(median(r.iter().map(|o| o.rms_e))),
        mm(worst(r.iter().map(|o| o.max_e))),
        lowest(r.iter().map(|o| o.speed)),
        lowest(r.iter().map(|o| o.seen3)),
        r.iter().map(|o| o.fixes).min().unwrap_or(0),
        worst(r.iter().map(|o| o.head_end)),
    );
    if closed {
        print!(" | track RMS worst {:.2} mm | kills {}", mm(worst(r.iter().map(|o| o.track))), r.iter().filter(|o| o.killed).count());
    }
    println!();
}

fn every_below(r: &[One], line: f32) -> bool {
    r.iter().all(|o| o.rms_e < line) // false for NaN
}

fn main() {
    let t_start = std::time::Instant::now();
    let (_, imu0, _, lh0) = e2_case(e2_hover, 0);
    let pr0 = PosRun::nominal(&lh0, e2_start().p + E2_P0_ERR, false);
    println!(
        "E2-sim | domain: estimate estimated-state sim; open loop controller on true position, closed loop on the estimate; IMU- and Lighthouse-model sim; \
         every parameter PLACEHOLDER | {}",
        provenance::line()
    );
    println!("estimator {:?}; start error {:?} m", pr0.params, E2_P0_ERR);
    println!(
        "Lighthouse: sigma {} rad (fit {}), period {} ms, offsets {:?}, fit {:?}, stations at {:?} / {:?}; IMU gyro noise 0.05, accel noise {}, no bias",
        lh0.sigma, lh0.fix.sigma, lh0.period, lh0.offset, lh0.rule, lh0.stations[0].origin, lh0.stations[1].origin, imu0.accel_noise
    );
    println!("seeds i = 0-{}: gyro 1600 + i, accel 1700 + i, Lighthouse 1800 + i; 20 s; window [{}, {}) s; trace every 10 ms", SEEDS - 1, W.0, W.1);

    // ---- Controls.
    let mut void = Vec::new();
    let qp = QuadParams::micro45();
    for s in [Scen::H, Scen::C] {
        let (sc, imu, start, lh, pr) = case(s, 0, false, NOMINAL);
        let policy = ThrowAccelPolicy::default();
        let att = Attitude::EstimatedFromStateLh { imu, policy, start, lh, dropout: 0.0 };
        let (r0, s0) = simulate_split(&qp, &qp, V3::ZERO, &sc, e2_start(), 0.0, false, att, PositionGains::default());
        let (r1, s1, _) = simulate_pos(&qp, &sc, e2_start(), imu, policy, start, lh, &PosRun { fit_start_truth: true, ..pr });
        let same = fingerprint(&r0) == fingerprint(&r1) && r0.trace.len() == r1.trace.len() && r0.killed == r1.killed && format!("{s0:?}") == format!("{s1:?}");
        let name = if s == Scen::H { "C1 H" } else { "C1 C" };
        println!("{name}: simulate_pos (fit at truth) vs simulate_split, seed 0: {}", if same { "ok (bit-equal)" } else { "MISMATCH" });
        if !same {
            void.push(name);
        }
    }
    let c2 = run_row(Scen::H, false, Knobs { on: [false, false], ..NOMINAL });
    let c2_ok = c2.iter().all(|o| o.rms_e >= L_STATIC || o.rms_e.is_nan()); // NaN fails the line too
    println!(
        "C2 H open, both stations off: RMS_e lowest {:.1} mm, every seed >= {} mm: {}",
        lowest(c2.iter().map(|o| o.rms_e)) * 1000.0,
        L_STATIC * 1000.0,
        if c2_ok { "ok" } else { "MISMATCH" }
    );
    if !c2_ok {
        void.push("C2");
    }
    let h_open = run_row(Scen::H, false, NOMINAL);
    let h_closed = run_row(Scen::H, true, NOMINAL);
    let c3_ok = h_open.iter().zip(&h_closed).all(|(a, b)| a.fp != b.fp);
    println!("C3 closed H's trace differs from open H's in every seed: {}", if c3_ok { "ok" } else { "MISMATCH" });
    if !c3_ok {
        void.push("C3");
    }
    if !void.is_empty() {
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }

    // ---- Main rows.
    let c_open = run_row(Scen::C, false, NOMINAL);
    let c_closed = run_row(Scen::C, true, NOMINAL);
    println!("\nmain rows (20 seeds each; RMS_e and max |e| over the window)");
    print_row("H open", &h_open, false);
    print_row("C open", &c_open, false);
    print_row("H closed", &h_closed, true);
    print_row("C closed", &c_closed, true);

    // ---- Stress rows.
    println!("\nstress rows (open loop, informational)");
    for x in [4.0, 16.0, 64.0, 256.0] {
        for s in [Scen::H, Scen::C] {
            let r = run_row(s, false, Knobs { sigma_x: x, ..NOMINAL });
            let line = if s == Scen::H { L_STATIC } else { L_MOVING };
            print_row(&format!("S1 sigma x {x} {}", if s == Scen::H { "H" } else { "C" }), &r, false);
            println!("    under its line ({} mm) in every seed: {}", line * 1000.0, every_below(&r, line));
        }
    }
    for s in [Scen::H, Scen::C] {
        let tag = if s == Scen::H { "H" } else { "C" };
        let line = if s == Scen::H { L_STATIC } else { L_MOVING };
        let r = run_row(s, false, Knobs { on: [true, false], ..NOMINAL });
        print_row(&format!("S2 station 1 off {tag}"), &r, false);
        println!("    under its line ({} mm) in every seed: {}", line * 1000.0, every_below(&r, line));
        let r = run_row(s, false, Knobs { outage: true, ..NOMINAL });
        print_row(&format!("S3 outage [{}, {}) s {tag}", OUTAGE.0, OUTAGE.1), &r, false);
        println!(
            "    worst max |e| over [{}, {}) {:.2} mm | worst |e| at {} s {:.2} mm | worst time after {} s to stay under 1 cm {:.3} s",
            OUTAGE.0,
            OUTAGE.1 + 1.0,
            worst(r.iter().map(|o| o.max_out)) * 1000.0,
            OUTAGE.1,
            worst(r.iter().map(|o| o.e13)) * 1000.0,
            OUTAGE.1,
            worst(r.iter().map(|o| o.settle))
        );
        let r = run_row(s, false, Knobs { pose_err: true, ..NOMINAL });
        print_row(&format!("S4 firmware station poses 2 cm / 2 mrad off {tag}"), &r, false);
        println!("    under its line ({} mm) in every seed: {}", line * 1000.0, every_below(&r, line));
    }

    // ---- Lines.
    let speed_ok = |r: &[One]| r.iter().all(|o| o.speed >= MIN_SPEED);
    let l1 = every_below(&h_open, L_STATIC);
    let l2 = every_below(&c_open, L_MOVING);
    let l3 = every_below(&h_closed, L_STATIC) && h_closed.iter().all(|o| !o.killed && o.track < L_E1);
    let l4 = every_below(&c_closed, L_MOVING) && c_closed.iter().all(|o| !o.killed);
    let verdict = |ok: bool| if ok { "PASS" } else { "FAIL" };
    let guarded = |ok: bool, r: &[One]| if !speed_ok(r) { "VOID (speed guard)" } else { verdict(ok) };
    println!("\nlines");
    println!("L1 open H, RMS_e < {} mm every seed: {}", L_STATIC * 1000.0, verdict(l1));
    println!("L2 open C, RMS_e < {} mm every seed, speed >= {MIN_SPEED} m/s: {}", L_MOVING * 1000.0, guarded(l2, &c_open));
    println!("L3 closed H, RMS_e < {} mm, not killed, track RMS < {} mm, every seed: {}", L_STATIC * 1000.0, L_E1 * 1000.0, verdict(l3));
    println!("L4 closed C, RMS_e < {} mm, not killed, speed >= {MIN_SPEED} m/s, every seed: {}", L_MOVING * 1000.0, guarded(l4, &c_closed));
    let all = l1 && l2 && l3 && l4 && speed_ok(&c_open) && speed_ok(&c_closed);
    println!("E2-sim: {}", if all { "PASS" } else { "not PASS" });
    println!("elapsed {:.1} s", t_start.elapsed().as_secs_f64());
}
