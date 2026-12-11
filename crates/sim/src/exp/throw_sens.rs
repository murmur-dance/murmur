//! `bin/throw_sens`'s harness: its code outside `main`, moved here unchanged but for `pub` in session 31 (#50) so that
//! other binaries' controls can compute this experiment's rows at run time (`crate::refrows`).
use murmur_core::control::PositionGains;
use murmur_core::detect::{DetectParams, TorqueParams, D3_K_TOL};
use murmur_core::estimator::{HeldTrigger, MahonyGains, ThrowAccelPolicy};
use murmur_core::lighthouse::{Receiver, MAX_SENSORS};
use murmur_core::math::{Quat, V3};
use crate::*;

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
    /// Per flown throw (draw index, in-flight fixes, crashed, failsafe count): read only by `--diag` (session 26).
    pub throws: Vec<(usize, u32, bool, FailsafeCount)>,
}
pub fn run_cond(k: &Knobs, c: Cond) -> CondOut {
    let model = QuadParams::micro45();
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    let mut o = CondOut::default();
    for (di, d) in draws(c, k).into_iter().enumerate() {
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
        let (r, es) = simulate_split(&k.plant, &model, ab, &sc, copy(&d.s0), delay, true, att, PositionGains::default());
        let crashed = r.min_z() < 0.05;
        o.ok += (!crashed && r.rms(6.0, 8.0) < 0.10) as usize;
        o.crash += crashed as usize;
        o.fixes_flight += es.lh_fixes as u64;
        o.throws.push((di, es.lh_fixes, crashed, es.failsafe));
    }
    o
}

/// `--diag`: NOT registered (session 26; forecast 438cd65, written after the labelled re-run found this row moved). Row
/// #11 at 0.08 s, throw by throw, so that the run at the counter commit and at the #71 change can be joined.
pub fn diag() {
    println!("DIAGNOSTIC (not registered; attribution of the re-run's one moved row, no pass line) | {}", provenance::line());
    let k = params().into_iter().find(|p| p.id == 11).unwrap().rows.into_iter().find(|r| r.0 == 0.08).unwrap().1;
    let r = run_row(&k);
    println!("row #11 at 0.08: sum ok / crash {} / {} | fixes flight per throw {:.0} ({:.4}) | sum {}", r.sum_ok, r.sum_crash, r.fixes.2, r.fixes.2, r.per.iter().map(|o| o.fixes_flight).sum::<u64>());
    println!("cond draw fixes crashed land_pre kill_pre land_win kill_win land_after kill_after");
    for (ci, o) in r.per.iter().enumerate() {
        for (di, f, cr, fs) in &o.throws {
            println!("{ci} {di} {f} {} {} {} {} {} {} {}", *cr as u8, fs.land_pre, fs.kill_pre, fs.land_win, fs.kill_win, fs.land_after, fs.kill_after);
        }
    }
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

/// A registered parameter: number, name, unit, nominal value, plausible range, and whether the pre-release sees it (C5).
pub struct Param {
    pub id: usize,
    pub name: &'static str,
    pub x0: f64,
    pub lo: f64,
    pub hi: f64,
    pub plant_only: bool,
    pub rows: Vec<(f64, Knobs)>,
}
pub fn params() -> Vec<Param> {
    let n = nominal();
    let mut v = Vec::new();
    let mut p = |id, name, x0, lo, hi, plant_only, xs: &[f64], f: &dyn Fn(f64) -> Knobs| {
        v.push(Param { id, name, x0, lo, hi, plant_only, rows: xs.iter().map(|&x| (x, f(x))).collect() });
    };
    p(1, "gyro noise, motors off (rad/s)", 0.05, 0.003, 0.05, false, &[0.003, 0.01, 0.025, 0.075, 0.1, 0.15], &|x| Knobs { gyro_off: x as f32, ..n });
    p(2, "accel noise, motors off (m/s^2)", 0.05, 0.01, 0.1, false, &[0.01, 0.1, 0.2, 0.5], &|x| Knobs { accel_off: x as f32, ..n });
    p(3, "gyro bias, calibrated (rad/s)", 0.2, 0.01, 0.2, false, &[0.01, 0.05, 0.4, 0.8], &|x| Knobs { gyro_bias: x as f32, ..n });
    p(4, "accel bias (m/s^2)", 0.0, 0.0, 0.6, false, &[0.1, 0.25, 0.4, 0.5, 0.6, 1.0], &|x| Knobs { accel_bias: x as f32, ..n });
    p(5, "gyro noise, motors on (rad/s)", 0.05, 0.01, 0.3, true, &[0.01, 0.1, 0.2, 0.3, 0.5], &|x| Knobs { gyro_on: x as f32, ..n });
    p(6, "accel noise, motors on (m/s^2)", 0.05, 0.05, 2.0, true, &[0.2, 0.5, 1.0, 2.0, 4.0], &|x| Knobs { accel_on: x as f32, ..n });
    let plant = |f: &dyn Fn(&mut QuadParams)| {
        let mut q = QuadParams::micro45();
        f(&mut q);
        Knobs { plant: q, ..n }
    };
    p(7, "plant Izz / Ixx", 4.0 / 2.4, 1.2, 2.0, true, &[1.0, 1.2, 1.4, 1.9, 2.0, 2.2, 2.5], &|x| plant(&|q| q.af.inertia.z = q.af.inertia.x * x as f32));
    p(8, "plant inertia, x", 1.0, 0.6, 1.6, true, &[0.5, 0.6, 0.8, 1.25, 1.6, 2.0], &|x| plant(&|q| q.af.inertia = q.af.inertia * x as f32));
    p(9, "plant mass, x (thrust fixed)", 1.0, 0.9, 1.3, true, &[0.8, 0.9, 1.15, 1.3, 1.5], &|x| plant(&|q| q.af.mass *= x as f32));
    p(10, "plant max thrust, x", 1.0, 0.8, 1.2, true, &[0.7, 0.8, 1.2], &|x| plant(&|q| q.geom.max_thrust *= x as f32));
    p(11, "plant motor time constant (s)", 0.02, 0.01, 0.05, true, &[0.01, 0.03, 0.04, 0.05, 0.08], &|x| plant(&|q| q.motor_tau = x as f32));
    p(12, "arm latency (ms)", 5.0, 5.0, 150.0, true, &[20.0, 50.0, 80.0, 100.0, 120.0, 150.0, 200.0], &|x| Knobs { arm: (x * 1e-3) as f32, ..n });
    p(13, "plant drag, x", 1.0, 0.0, 30.0, true, &[0.0, 10.0, 30.0], &|x| plant(&|q| q.drag *= x as f32));
    p(14, "plant yaw coefficient, x", 1.0, 0.5, 2.0, true, &[0.5, 2.0], &|x| plant(&|q| q.geom.k_yaw *= x as f32));
    p(15, "true sweep noise, x (fit assumes 5e-4)", 1.0, 0.2, 4.0, false, &[0.2, 0.5, 2.0, 3.0, 4.0, 6.0], &|x| Knobs { sigma_k: x as f32, ..n });
    let rect = |x: f64| -> Option<(f32, f32)> {
        // The registered scales as exact dimensions (1/3 is session 11's 10 x 5 mm).
        let dims = [(0.5, (0.015, 0.0075)), (1.0 / 3.0, (0.010, 0.005)), (0.2, (0.006, 0.003)), (1.0 / 6.0, (0.005, 0.0025)), (2.0, (0.060, 0.030))];
        dims.iter().find(|d| d.0 == x).map(|d| d.1)
    };
    p(16, "receiver baseline, x (design)", 1.0, 1.0 / 3.0, 2.0, false, &[1.0 / 6.0, 0.2, 1.0 / 3.0, 0.5, 2.0], &|x| Knobs { rx: rect(x), ..n });
    p(17, "photodiode field of view (deg)", 70.0, 45.0, 80.0, false, &[45.0, 50.0, 55.0, 60.0, 80.0], &|x| Knobs { sensor_fov_deg: x as f32, ..n });
    p(18, "sweep period (ms)", 20.0, 20.0, 40.0, false, &[30.0, 40.0, 60.0], &|x| Knobs { period: x as usize, ..n });
    p(19, "hand cover fraction f", 0.25, 0.0, 0.5, false, &[0.0, 0.5, 0.75, 1.0], &|x| Knobs { f: x as f32, ..n });
    p(20, "Lighthouse dropout after release (s)", 0.3, 0.1, 2.0, true, &[0.1, 1.0, 2.0, 8.0], &|x| Knobs { dropout: x as f32, ..n });
    p(21, "station field of view, x", 1.0, 0.85, 1.0, false, &[0.7, 0.85], &|x| Knobs { station_fov_k: x as f32, ..n });
    p(22, "time on the table (s)", 10.0, 1.5, 30.0, false, &[1.5, 3.0, 30.0], &|x| Knobs { table: x as f32, ..n });
    p(23, "hold (s)", 2.0, 0.5, 10.0, false, &[0.5, 5.0, 10.0, 30.0], &|x| Knobs { hold: x as f32, ..n });
    p(24, "tremor rate, x", 1.0, 0.5, 2.0, false, &[0.0, 0.5, 2.0, 4.0], &|x| Knobs { tremor_rate_k: x as f32, ..n });
    p(25, "tremor acceleration, x", 1.0, 0.5, 2.0, false, &[0.0, 0.5, 2.0, 4.0], &|x| Knobs { tremor_accel_k: x as f32, ..n });
    p(26, "sway in the hold (g)", 0.0, 0.0, 0.15, false, &[0.05, 0.1, 0.15, 0.2], &|x| Knobs { sway: x as f32, ..n });
    p(27, "throw spin max (rad/s)", 8.0, 4.0, 12.0, false, &[4.0, 12.0, 16.0], &|x| Knobs { spin: x as f32, ..n });
    p(28, "throw speed max (m/s)", 3.0, 1.0, 5.0, false, &[1.0, 4.0, 5.0, 6.0], &|x| Knobs { speed: x as f32, ..n });
    p(29, "wind-up amplitude grid, x", 1.0, 1.0, 2.0, false, &[1.5, 2.0], &|x| Knobs { a_k: x as f32, ..n });
    p(30, "wind-up wobble grid, x", 1.0, 1.0, 2.0, false, &[2.0, 3.0], &|x| Knobs { om_k: x as f32, ..n });
    p(31, "release ramp grid, x", 1.0, 1.0, 2.5, false, &[2.5, 5.0], &|x| Knobs { tr_k: x as f32, ..n });
    p(32, "wind-up time grid, x", 1.0, 0.67, 1.0, false, &[0.67, 0.33], &|x| Knobs { tw_k: x as f32, ..n });
    v
}

/// F, M_plaus, M_all and the breaks, from the (x, M) points (nominal included), M linear between neighbours.
pub fn rank_stats(pts: &mut [(f64, f64)], lo: f64, hi: f64) -> (f64, f64, f64, Vec<f64>) {
    pts.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    let mut fail = 0.0;
    let mut breaks = Vec::new();
    for w in pts.windows(2) {
        let ((x0, m0), (x1, m1)) = (w[0], w[1]);
        if (m0 < 0.0) != (m1 < 0.0) {
            breaks.push(x0 + (0.0 - m0) * (x1 - x0) / (m1 - m0));
        }
        let (a, b) = (x0.max(lo), x1.min(hi));
        if b <= a {
            continue;
        }
        let at = |x: f64| m0 + (m1 - m0) * (x - x0) / (x1 - x0);
        let (ma, mb) = (at(a), at(b));
        fail += if ma < 0.0 && mb < 0.0 {
            b - a
        } else if ma < 0.0 || mb < 0.0 {
            let xc = a + (0.0 - ma) * (b - a) / (mb - ma);
            if ma < 0.0 { xc - a } else { b - xc }
        } else {
            0.0
        };
    }
    let m_plaus = pts.iter().filter(|p| p.0 >= lo - 1e-12 && p.0 <= hi + 1e-12).map(|p| p.1).fold(f64::INFINITY, f64::min);
    let m_all = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    (fail / (hi - lo), m_plaus, m_all, breaks)
}
