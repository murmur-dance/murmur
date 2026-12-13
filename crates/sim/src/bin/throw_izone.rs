//! E9-sim-izone (session 15, #37): the position integrator's stillness rule against a plant heavier than the firmware's
//! mass. Registered in docs/EXPERIMENTS.md (commit e85ee3d) before this binary existed. The throw machinery is
//! bin/throw_sens's (E9-sim-sens), copied verbatim, with the position gains as a knob and each flown throw's outcome kept.
//! Domain: release heading and tilt, IMU- and Lighthouse-model sim; recovery, estimated-attitude, ideal-position sim.
//! Every number is PLACEHOLDER. Truth varies (plant mass, max thrust fixed); the firmware keeps micro45's mass.
//! Controls (mismatch: VOID, exit code 2, before any other row): the old rule (`i_still_time` infinite) reproduces
//! E9-sim-sens's nominal (C1), mass x 1.3 (C2) and mass x 1.15 (C3).
use murmur_core::control::PositionGains;
use murmur_core::detect::{DetectParams, TorqueParams, D3_K_TOL};
use murmur_core::estimator::{HeldTrigger, MahonyGains, ThrowAccelPolicy};
use murmur_core::lighthouse::{Receiver, MAX_SENSORS};
use murmur_core::math::{Quat, V3};
use murmur_sim::*;

pub fn target(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.5) }
pub fn none(_t: f32) -> V3 { V3::ZERO }

pub const N: usize = 300;
pub const GYRO_NOISE: f32 = 0.05; // rad/s, PLACEHOLDER
pub const ACCEL_NOISE: f32 = 0.05; // m/s^2, PLACEHOLDER
pub const ACCEL_SEED: u64 = 13; // flight
pub const POST_GYRO_SEED: u64 = 71; // D3's gyro after release
pub const BIAS_DIR_SEED: u64 = 7;
pub const HAND_DIR_SEED: u64 = 43;
pub const PRE_GYRO_SEED: u64 = 31;
pub const PRE_ACCEL_SEED: u64 = 37;
pub const MOTION_SEED: u64 = 53;
pub const TRUE_BIAS: f32 = 0.2; // rad/s, calibrated away
pub const T_WS: [f32; 3] = [0.15, 0.3, 0.5];
pub const AS: [f32; 4] = [0.25, 0.5, 1.0, 2.0];
pub const OMS: [f32; 2] = [0.0, 4.0];
pub const T_RS: [f32; 2] = [0.0, 0.020];
pub const ARM: f32 = 0.005; // s, PLACEHOLDER: detection to first motor command
pub const MAX_AFTER: usize = 1000;
pub const COVER_SEED: u64 = 67;
pub const LH_PRE_SEED: u64 = 79;
pub const LH_FLIGHT_SEED: u64 = 83;
pub const ACCEL_BIAS_SEED: u64 = 89; // new: the accelerometer bias direction, per throw
pub const T_TURN: f32 = 1.0; // s
pub const F_MAIN: f32 = 0.25;
pub const DROPOUT_MAIN: f32 = 0.3; // s after contact end
pub const SPEC_HEADING: f32 = 0.1;
pub const SPEC_TILT: f32 = 0.2;
pub const LINE_OK: usize = 285;
pub fn p_hand() -> V3 { V3::new(0.0, 0.0, 1.2) }

/// Everything a row may change. `nominal()` is E9-sim-lh2's main row.
#[derive(Clone, Copy)]
pub struct Knobs {
    pub gyro_off: f32,
    pub accel_off: f32,
    pub gyro_on: f32,
    pub accel_on: f32,
    pub gyro_bias: f32,
    pub accel_bias: f32,
    pub plant: QuadParams,
    pub arm: f32,
    pub sigma_k: f32,
    pub rx: Option<(f32, f32)>,
    pub sensor_fov_deg: f32,
    pub period: usize,
    pub station_fov_k: f32,
    pub f: f32,
    pub dropout: f32,
    pub table: f32,
    pub hold: f32,
    pub tremor_rate_k: f32,
    pub tremor_accel_k: f32,
    pub sway: f32,
    pub spin: f32,
    pub speed: f32,
    pub a_k: f32,
    pub om_k: f32,
    pub tr_k: f32,
    pub tw_k: f32,
    pub gains: PositionGains,
}
pub fn nominal() -> Knobs {
    Knobs {
        gyro_off: GYRO_NOISE,
        accel_off: ACCEL_NOISE,
        gyro_on: GYRO_NOISE,
        accel_on: ACCEL_NOISE,
        gyro_bias: TRUE_BIAS,
        accel_bias: 0.0,
        plant: QuadParams::micro45(),
        arm: ARM,
        sigma_k: 1.0,
        rx: None,
        sensor_fov_deg: 70.0,
        period: 20,
        station_fov_k: 1.0,
        f: F_MAIN,
        dropout: DROPOUT_MAIN,
        table: 10.0,
        hold: 2.0,
        tremor_rate_k: 1.0,
        tremor_accel_k: 1.0,
        sway: 0.0,
        spin: 8.0,
        speed: 3.0,
        a_k: 1.0,
        om_k: 1.0,
        tr_k: 1.0,
        tw_k: 1.0,
        gains: PositionGains::still_rule(),
    }
}
/// The truth's Lighthouse. The fit's assumptions (`fix`, including its sigma) are never changed; the receiver is a design
/// value both sides know.
pub fn lh_of(k: &Knobs, seed: u64) -> LhSim {
    let l = LhSim { seed, rule: FitRule::Gated, ..LhSim::placeholder() };
    let rx = match k.rx {
        None => l.rx,
        Some((len, wid)) => Receiver::rectangle(len, wid),
    };
    let offset = if k.period == l.period { l.offset } else { [0, k.period / 2] };
    let station_fov = if k.station_fov_k == 1.0 { l.station_fov } else { (l.station_fov.0 * k.station_fov_k, l.station_fov.1 * k.station_fov_k) };
    LhSim { sigma: l.sigma * k.sigma_k, rx, sensor_fov: k.sensor_fov_deg.to_radians(), period: k.period, offset, station_fov, ..l }
}

pub fn throw_state(rng: &mut Rng, max_spin: f32, max_speed: f32) -> State {
    let q = Quat { w: rng.gauss(), x: rng.gauss(), y: rng.gauss(), z: rng.gauss() }.normalized();
    let dir = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let w = dir * (max_spin * (0.5 + 0.5 * (rng.gauss() / 3.0).abs().min(1.0)));
    let vd = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let v = vd * (max_speed * ((rng.gauss() / 3.0).abs().min(1.0)));
    State { p: V3::new(0.0, 0.0, 2.0), v, q, w, thrust: [0.0; 4] }
}
pub fn copy(s: &State) -> State {
    State { p: s.p, v: s.v, q: s.q, w: s.w, thrust: s.thrust }
}
pub fn unit(rng: &mut Rng) -> V3 {
    V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized()
}
pub fn horizontal(rng: &mut Rng) -> V3 {
    V3::new(rng.gauss(), rng.gauss(), 0.0).normalized()
}
pub fn pct_f(v: &[f32], p: usize) -> f32 {
    let mut v = v.to_vec();
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v[(v.len() * p / 100).min(v.len() - 1)]
}
pub fn imu(bias: V3, seed: u64, accel_noise: f32) -> ImuParams {
    ImuParams { gyro_bias: bias, accel_noise, accel_seed: seed }
}
pub fn d1() -> DetectParams {
    DetectParams::default()
}
pub fn d3() -> Detect3Trace {
    Detect3Trace::new(d1(), TorqueParams::default(), D3_K_TOL)
}

/// One throw's draws, in E9-sim-lh's order, plus the accelerometer bias direction (its own Rng).
pub struct Draw {
    pub s0: State,
    pub bdir: V3,
    pub wind: HandParams,
    pub pp: PreReleaseParams,
    pub cover: [f32; MAX_SENSORS],
    pub adir: V3,
}
pub fn draws(c: Cond, k: &Knobs) -> Vec<Draw> {
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut hrng = Rng::new(HAND_DIR_SEED);
    let mut mrng = Rng::new(MOTION_SEED);
    let mut crng = Rng::new(COVER_SEED);
    let mut arng = Rng::new(ACCEL_BIAS_SEED);
    (0..N)
        .map(|_| {
            let s0 = throw_state(&mut rng, k.spin, k.speed);
            let bdir = unit(&mut brng);
            let (swing_dir, wobble_axis) = (unit(&mut hrng), unit(&mut hrng));
            let (pickup_axis, tremor_axis, tremor_dir, sway_dir) = (unit(&mut mrng), unit(&mut mrng), unit(&mut mrng), horizontal(&mut mrng));
            let wind = HandParams { duration: c.t_w, swing: c.swing, wobble: c.wobble, swing_dir, wobble_axis };
            let pp = PreReleaseParams {
                table: k.table,
                pickup: 0.3,
                pickup_rate: 1.5,
                pickup_lift: 3.0,
                hold: k.hold,
                tremor_rate: 0.5 * k.tremor_rate_k,
                tremor_accel: 0.05 * k.tremor_accel_k,
                tremor_hz: 8.0,
                sway: k.sway,
                sway_hz: 1.0,
                pickup_axis,
                tremor_axis,
                tremor_dir,
                sway_dir,
            };
            let cover = [crng.uniform(), crng.uniform(), crng.uniform(), crng.uniform()];
            let adir = unit(&mut arng);
            Draw { s0, bdir, wind, pp, cover, adir }
        })
        .collect()
}
/// The round(f n) photodiodes with the smallest cover draws are covered (as bin/throw_lh2).
pub fn covered(cover: &[f32; MAX_SENSORS], f: f32) -> [bool; MAX_SENSORS] {
    let n = (f * MAX_SENSORS as f32).round() as usize;
    let mut out = [false; MAX_SENSORS];
    for i in 0..MAX_SENSORS {
        out[i] = cover.iter().filter(|&&c| c < cover[i]).count() < n;
    }
    out
}

#[derive(Clone, Copy)]
pub struct Cond {
    pub t_w: f32,
    pub swing: f32,
    pub wobble: f32,
    pub t_r: f32,
}
pub fn conds(k: &Knobs) -> Vec<Cond> {
    let mut v = Vec::new();
    for &t_w in &T_WS {
        for &swing in &AS {
            for &wobble in &OMS {
                for &t_r in &T_RS {
                    v.push(Cond { t_w: t_w * k.tw_k, swing: swing * k.a_k, wobble: wobble * k.om_k, t_r: t_r * k.tr_k });
                }
            }
        }
    }
    v
}
pub fn par<T: Send>(cs: &[Cond], f: impl Fn(Cond) -> T + Sync) -> Vec<T> {
    std::thread::scope(|sc| {
        let f = &f;
        let hs: Vec<_> = cs.iter().map(|&c| sc.spawn(move || f(c))).collect();
        hs.into_iter().map(|h| h.join().unwrap()).collect()
    })
}

/// One condition of one row.
#[derive(Default, Clone)]
pub struct CondOut {
    pub heading: Vec<f32>,
    pub tilt: Vec<f32>,
    pub ok: usize,
    pub crash: usize,
    pub refused: usize,
    pub early: usize,
    pub missed: usize,
    pub fixes_table: u64,
    pub fixes_held: u64,
    pub fixes_flight: u64,
    /// Each flown throw, in draw order: (index, RMS over 6-8 s bits, crashed).
    pub flown: Vec<(usize, u32, bool)>,
}
pub fn run_cond(k: &Knobs, c: Cond) -> CondOut {
    let model = QuadParams::micro45();
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    let mut o = CondOut::default();
    for (j, d) in draws(c, k).into_iter().enumerate() {
        let path = level_table_path(&d.pp, &d.wind, c.t_r, T_TURN, d.s0.q, d.s0.w, d.s0.v);
        let (mut b1, mut b3) = ([DetectTrace::new(d1())], [d3()]);
        let ab = d.adir * k.accel_bias;
        let i = imu(d.bdir * k.gyro_bias, PRE_ACCEL_SEED, k.accel_off);
        let lhp = LhPre { lh: lh_of(k, LH_PRE_SEED), p_hand: p_hand(), covered: covered(&d.cover, k.f), boot_heading: 0.0 };
        let (r1, st) = prerelease_lh_biased(&path, &i, k.gyro_off, PRE_GYRO_SEED, g, HeldTrigger::new(pol), PreReleaseRun::default(), &mut b1, &mut b3, &lhp, ab);
        o.heading.push(heading_turn(r1.est.q(), d.s0.q).abs());
        o.tilt.push(r1.tilt_err);
        o.fixes_table += st.fixes_table as u64;
        o.fixes_held += st.fixes_held as u64;
        let Some(res1) = r1.residual else {
            o.refused += 1;
            o.missed += 1;
            continue;
        };
        if b3[0].fired_at.is_some() {
            o.early += 1;
            continue;
        }
        let mut t = b3[0];
        let lat = free_flight_imu_biased(&k.plant, &d.s0, k.accel_off, ACCEL_SEED, V3::ZERO, res1, k.gyro_off, POST_GYRO_SEED, MAX_AFTER, ab, |a, gy| t.det.update(true, a, gy));
        let Some(n) = lat else {
            o.missed += 1;
            continue;
        };
        let delay = (n + 1) as f32 * 0.001 + k.arm;
        let sc = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: k.gyro_on, seed: 11 };
        let att = Attitude::EstimatedFromStateLh { imu: imu(res1, ACCEL_SEED, k.accel_on), policy: pol, start: r1.est, lh: lh_of(k, LH_FLIGHT_SEED), dropout: k.dropout };
        let (r, es) = simulate_split(&k.plant, &model, ab, &sc, copy(&d.s0), delay, true, att, k.gains);
        let crashed = r.min_z() < 0.05;
        o.flown.push((j, r.rms(6.0, 8.0).to_bits(), crashed));
        o.ok += (!crashed && r.rms(6.0, 8.0) < 0.10) as usize;
        o.crash += crashed as usize;
        o.fixes_flight += es.lh_fixes as u64;
    }
    o
}

/// One row over the 48 conditions.
pub struct RowOut {
    pub h: f32,
    pub t: f32,
    pub b: usize,
    pub sum_ok: usize,
    pub sum_crash: usize,
    pub refused: usize,
    pub early: usize,
    pub missed: usize,
    pub fixes: (f64, f64, f64),
    pub per: Vec<CondOut>,
}
pub fn run_row(k: &Knobs) -> RowOut {
    let cs = conds(k);
    let per = par(&cs, |c| run_cond(k, c));
    let n = (cs.len() * N) as f64;
    RowOut {
        h: per.iter().map(|o| pct_f(&o.heading, 95)).fold(0.0, f32::max),
        t: per.iter().map(|o| pct_f(&o.tilt, 95)).fold(0.0, f32::max),
        b: per.iter().map(|o| o.ok).min().unwrap(),
        sum_ok: per.iter().map(|o| o.ok).sum(),
        sum_crash: per.iter().map(|o| o.crash).sum(),
        refused: per.iter().map(|o| o.refused).sum(),
        early: per.iter().map(|o| o.early).sum(),
        missed: per.iter().map(|o| o.missed).sum(),
        fixes: (
            per.iter().map(|o| o.fixes_table).sum::<u64>() as f64 / n,
            per.iter().map(|o| o.fixes_held).sum::<u64>() as f64 / n,
            per.iter().map(|o| o.fixes_flight).sum::<u64>() as f64 / n,
        ),
        per,
    }
}
/// The registered margin: the least fraction of a line's room left; < 0 fails a line.
pub fn margin(h: f32, t: f32, b: usize) -> f64 {
    let mh = 1.0 - h as f64 / SPEC_HEADING as f64;
    let mt = 1.0 - t as f64 / SPEC_TILT as f64;
    let mb = 1.0 - (N - b) as f64 / (N - LINE_OK) as f64;
    mh.min(mt).min(mb)
}
/// Release heading and tilt bit-equal to `base`'s, throw by throw, in every condition.
pub fn a_equal(r: &RowOut, base: &RowOut) -> bool {
    r.per.len() == base.per.len()
        && r.per.iter().zip(&base.per).all(|(x, y)| {
            x.heading.len() == y.heading.len() && x.heading.iter().zip(&y.heading).all(|(a, b)| a.to_bits() == b.to_bits()) && x.tilt.iter().zip(&y.tilt).all(|(a, b)| a.to_bits() == b.to_bits())
        })
}

/// Every flown throw's outcome (which throws flew, their RMS to the bit, crashed) equal to `base`'s, in every condition.
pub fn b_equal(r: &RowOut, base: &RowOut) -> bool {
    r.per.len() == base.per.len() && r.per.iter().zip(&base.per).all(|(x, y)| x.flown == y.flown)
}
/// Conditions where fewer than the line's 285 of 300 recovered.
pub fn failing(r: &RowOut) -> usize {
    r.per.iter().filter(|o| o.ok < LINE_OK).count()
}
pub fn old_rule(i_zone: f32) -> PositionGains {
    PositionGains { i_still_time: f32::INFINITY, i_zone, ..PositionGains::default() }
}
pub fn heavy(x: f32, gains: PositionGains) -> Knobs {
    let mut q = QuadParams::micro45();
    q.af.mass *= x;
    Knobs { plant: q, gains, ..nominal() }
}

fn main() {
    let t_start = std::time::Instant::now();
    let (fix, old) = (PositionGains::still_rule(), old_rule(0.3));
    println!(
        "E9-sim-izone | domain: heading/tilt IMU- and Lighthouse-model sim; recovery estimated-attitude, ideal-position sim; every parameter PLACEHOLDER; \
         plant mass varies, firmware mass nominal | {}",
        provenance::line()
    );
    println!("fix {fix:?}");
    println!("old rule {old:?}");
    println!(
        "seeds (E9-sim-sens): IC 42, bias dir {BIAS_DIR_SEED}, hand {HAND_DIR_SEED}, motion {MOTION_SEED}, pre-release {PRE_GYRO_SEED} / {PRE_ACCEL_SEED}, flight 11 / {ACCEL_SEED}, \
         post-release gyro {POST_GYRO_SEED}, cover {COVER_SEED}, Lighthouse {LH_PRE_SEED} / {LH_FLIGHT_SEED}, accel bias dir {ACCEL_BIAS_SEED}; n={N} x 48 conditions"
    );
    let line = |name: &str, r: &RowOut| {
        println!(
            "{name} | H {:.3} T {:.3} B {} | sum {} / {} | refused {} early {} missed {} | fixes {:.0} / {:.0} / {:.0} | failing conditions {} | M {:.3}",
            r.h, r.t, r.b, r.sum_ok, r.sum_crash, r.refused, r.early, r.missed, r.fixes.0, r.fixes.1, r.fixes.2, failing(r), margin(r.h, r.t, r.b)
        )
    };

    // ---- Controls C1-C3: the old rule reproduces E9-sim-sens.
    let c1 = run_row(&Knobs { gains: old, ..nominal() });
    let c2 = run_row(&heavy(1.3, old));
    let c3 = run_row(&heavy(1.15, old));
    let mut void = Vec::new();
    // C1-C3's references: E9-sim-sens's nominal row and its #9 rows at x 1.3 and 1.15, run by `bin/throw_sens`'s harness at
    // this commit (session 31, #50; until then pinned here).
    let want = [None, Some((9, 1.3)), Some((9, 1.15))].map(refrows::sens_row);
    for ((name, r), (h, t, b, ok, cr)) in [("C1 old nominal", &c1), ("C2 old mass x 1.3", &c2), ("C3 old mass x 1.15", &c3)].into_iter().zip(want) {
        let good = format!("{:.3}", r.h) == h && format!("{:.3}", r.t) == t && r.b == b && r.sum_ok == ok && r.sum_crash == cr;
        println!("{name}: H {:.3} T {:.3} B {} sum {} / {} (want {h}, {t}, {b}, {ok} / {cr}): {}", r.h, r.t, r.b, r.sum_ok, r.sum_crash, if good { "ok" } else { "MISMATCH" });
        if !good {
            void.push(name);
        }
    }
    if !void.is_empty() {
        println!("CONTROL MISMATCH ({}): this run is VOID", void.join(", "));
        std::process::exit(2);
    }

    // ---- Rows.
    let nom = run_row(&nominal());
    let l1: Vec<(f32, RowOut)> = [0.9, 1.15, 1.2, 1.25, 1.3].iter().map(|&x| (x, run_row(&heavy(x, fix)))).collect();
    let old09 = run_row(&heavy(0.9, old));
    let p_12 = run_row(&heavy(1.2, old));
    let p_z45 = run_row(&heavy(1.3, old_rule(0.45)));
    let p_z15 = run_row(&heavy(1.15, old_rule(0.15)));
    let p_07 = run_row(&heavy(0.7, old));
    let extra: Vec<(f32, RowOut)> = [0.7, 1.4, 1.5].iter().map(|&x| (x, run_row(&heavy(x, fix)))).collect();

    println!("\nrows: name | H T B | sum ok / crash | refused early missed | fixes table / held / flight per throw | conditions under 285 | M");
    line("fix nominal", &nom);
    for (x, r) in &l1 {
        line(&format!("fix mass x {x}"), r);
    }
    line("old mass x 0.9", &old09);
    line("old mass x 1.15 (C3)", &c3);
    line("old mass x 1.2", &p_12);
    line("old mass x 1.3 (C2)", &c2);
    line("old mass x 1.3, i_zone 0.45", &p_z45);
    line("old mass x 1.15, i_zone 0.15", &p_z15);
    line("old mass x 0.7", &p_07);
    for (x, r) in &extra {
        line(&format!("fix mass x {x}"), r);
    }
    let a_all = std::iter::once(&nom).chain(l1.iter().map(|x| &x.1)).chain(extra.iter().map(|x| &x.1)).chain([&old09, &c2, &c3, &p_12, &p_z45, &p_z15, &p_07]).all(|r| a_equal(r, &c1));
    println!("info: every row's release heading and tilt bit-equal to C1 (plant-only rows): {}", if a_all { "yes" } else { "NO" });

    // ---- Lines.
    let pf = |b: bool| if b { "PASS" } else { "FAIL" };
    let l1_ok = l1.iter().all(|(_, r)| r.b >= LINE_OK && margin(r.h, r.t, r.b) >= 0.0);
    println!("\nL1 (fix: B >= 285 in all 48 at x 0.9, 1.15, 1.2, 1.25, 1.3): {}", pf(l1_ok));
    let l2 = b_equal(&nom, &c1) && nom.b == c1.b && nom.sum_ok == c1.sum_ok && nom.sum_crash == c1.sum_crash;
    println!("L2 (fix nominal: every flown throw bit-equal to the old rule's): {}", pf(l2));
    println!("predicted bit-equal to the old rule (b): x 0.9 {}, x 1.15 {}, x 1.2 {}", b_equal(&l1[0].1, &old09), b_equal(&l1[1].1, &c3), b_equal(&l1[2].1, &p_12));
    println!(
        "mechanism (old rule): x 1.2 B >= 285 in all 48: {}; x 1.3 at i_zone 0.45 B >= 285 in all 48: {}; x 1.15 at i_zone 0.15 under 285 in >= 40 of 48: {} ({}); x 0.7 under 285 in >= 40 of 48: {} ({})",
        pf(p_12.b >= LINE_OK),
        pf(p_z45.b >= LINE_OK),
        pf(failing(&p_z15) >= 40),
        failing(&p_z15),
        pf(failing(&p_07) >= 40),
        failing(&p_07)
    );
    println!("L3 is the identity diff and L4 is sim/tests/izone.rs (not this binary). wall {:.0} s", t_start.elapsed().as_secs_f64());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_old_rule_is_the_zone_only_rule_and_the_fix_is_the_default() {
        let (o, f) = (old_rule(0.3), PositionGains::still_rule());
        assert!(o.i_still_time.is_infinite() && o.i_zone == f.i_zone && o.kp_z == f.kp_z && o.ki_z == f.ki_z && o.i_limit == f.i_limit);
        assert!(f.i_still_time == 0.5 && f.i_still_speed == 0.3);
        assert_eq!(old_rule(0.45).i_zone, 0.45);
        let h = heavy(1.3, f);
        assert!((h.plant.af.mass - 0.045 * 1.3).abs() < 1e-9 && h.plant.geom.max_thrust == QuadParams::micro45().geom.max_thrust);
    }

    #[test]
    fn b_equal_and_failing_see_one_throw() {
        let mk = |flown: Vec<(usize, u32, bool)>, ok| RowOut { h: 0.0, t: 0.0, b: ok, sum_ok: ok, sum_crash: 0, refused: 0, early: 0, missed: 0, fixes: (0.0, 0.0, 0.0), per: vec![CondOut { ok, flown, ..CondOut::default() }] };
        let a = mk(vec![(0, 1, false), (1, 2, false)], 290);
        assert!(b_equal(&a, &mk(vec![(0, 1, false), (1, 2, false)], 290)));
        assert!(!b_equal(&a, &mk(vec![(0, 1, false), (1, 3, false)], 290)));
        assert!(!b_equal(&a, &mk(vec![(0, 1, false), (1, 2, true)], 290)));
        assert_eq!(failing(&a), 0);
        assert_eq!(failing(&mk(vec![], 284)), 1);
    }
}
