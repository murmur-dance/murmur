//! `bin/throw_detect3`'s harness: its code outside `main`, moved here unchanged but for `pub` in session 31 (#50) so that
//! other binaries' controls can compute this experiment's rows at run time (`crate::refrows`).
use murmur_core::detect::{DetectParams, TorqueParams, D3_K_TOL};
use murmur_core::estimator::{HeldTrigger, MahonyGains, ThrowAccelPolicy};
use murmur_core::math::{Quat, V3};
use crate::*;

pub fn target(_t: f32) -> V3 { V3::new(0.0, 0.0, 1.5) }
pub fn none(_t: f32) -> V3 { V3::ZERO }

pub const N: usize = 300;
pub const DELAYS: [f32; 3] = [0.05, 0.10, 0.15];
/// Session 08 E9-sim-detect, D1 (run at a597540; rerun identical at 832b6e3).
pub const D1_FALSE: usize = 30;
pub const D1_EARLY: usize = 44;
pub const D1_NEAR_NOREL: usize = 42;
pub const D1_LAT: (usize, usize, usize, usize) = (100, 100, 100, 14_356); // p50, p95, max, n detected
pub const D1_C: (usize, usize, usize) = (14_212, 285, 144); // sum ok, lowest ok, sum crash
/// Session 09 E9-sim-detect2, D2 (run at e364015).
pub const D2_B: (usize, usize) = (0, 0); // no-release fired, early
pub const D2_LAT: (usize, usize, usize, usize) = (100, 100, 100, 14_400);
pub const D2_C: (usize, usize, usize) = (14_256, 296, 144);
pub const D2_LATE: usize = 7;
pub const D2_IZZ: [(f32, usize, usize, usize); 2] = [(0.9, 0, 120, 194), (1.1, 0, 328, 250)]; // s, missed, over budget, max ms
/// D2 J iso missed. Session 09 printed 6,736 under the old specific force. Repointed (session 27, the floor reaction
/// registration's rule) to E9-sim-detect2 (floor), `bin/throw_detect2` at d6b782d: 6,960.
pub const D2_ISO_MISSED: usize = 6_960;
pub const D2_ISO_MISSED_S09: usize = 6_736;
pub const GYRO_NOISE: f32 = 0.05; // rad/s, PLACEHOLDER
pub const ACCEL_NOISE: f32 = 0.05; // m/s^2, PLACEHOLDER
pub const ACCEL_SEED: u64 = 13; // flight
pub const POST_GYRO_SEED: u64 = 71; // D2's gyro after release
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
pub const BUDGET_MS: usize = 125;
pub const MAX_AFTER: usize = 1000;
pub const LATE_FRAC: f32 = 0.2; // spin-up in the last 0.1 s of a 0.5 s wind-up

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
pub fn pct_u(v: &[usize], p: usize) -> usize {
    let mut v = v.to_vec();
    v.sort();
    v[(v.len() * p / 100).min(v.len() - 1)]
}
pub fn lat_str(v: &[usize]) -> String {
    if v.is_empty() { "-".to_string() } else { format!("{}/{}/{}", pct_u(v, 50), pct_u(v, 95), v.iter().max().unwrap()) }
}
pub fn fly(qp: &QuadParams, s0: State, delay: f32, att: Attitude) -> (bool, bool) {
    let sc = Scenario { duration: 8.0, setpoint: target, yaw: 0.0, disturbance: none, gyro_noise: GYRO_NOISE, seed: 11 };
    let (r, _) = simulate(qp, &sc, s0, delay, true, att);
    let crashed = r.min_z() < 0.05;
    (!crashed && r.rms(6.0, 8.0) < 0.10, crashed)
}
pub fn imu(bias: V3, seed: u64) -> ImuParams {
    ImuParams { gyro_bias: bias, accel_noise: ACCEL_NOISE, accel_seed: seed }
}
pub fn d1() -> DetectParams {
    DetectParams::default()
}
pub fn izz(s: f32) -> TorqueParams {
    let t = TorqueParams::default();
    TorqueParams { inertia: V3::new(t.inertia.x, t.inertia.y, t.inertia.z * s), ..t }
}
pub fn iso() -> TorqueParams {
    let t = TorqueParams::default();
    TorqueParams { inertia: V3::new(t.inertia.x, t.inertia.x, t.inertia.x), ..t }
}
/// D2 variants: 0-3 are the session 09 controls (s = 1, 0.9, 1.1, isotropic), 4-5 stress (s = 0.8, 1.2).
pub fn d2_variants() -> [(&'static str, TorqueParams); 6] {
    [("D2", izz(1.0)), ("D2 Izz x0.9", izz(0.9)), ("D2 Izz x1.1", izz(1.1)), ("D2 J iso", iso()), ("D2 Izz x0.8", izz(0.8)), ("D2 Izz x1.2", izz(1.2))]
}
/// D3 variants: 0-4 the pass-line scales (s = 0.8, 0.9, 1.0, 1.1, 1.2), 5-7 stress (0.7, 1.3, isotropic), 8 the control
/// with no band at s = 1.
pub const D3_LINES: [f32; 5] = [0.8, 0.9, 1.0, 1.1, 1.2];
pub const D3_NOM: usize = 2;
pub const D3_BETA0: usize = 8;
pub fn d3_variants() -> [(&'static str, TorqueParams, f32); 9] {
    let b = D3_K_TOL;
    [
        ("D3 Izz x0.8", izz(0.8), b),
        ("D3 Izz x0.9", izz(0.9), b),
        ("D3 Izz x1.0", izz(1.0), b),
        ("D3 Izz x1.1", izz(1.1), b),
        ("D3 Izz x1.2", izz(1.2), b),
        ("D3 Izz x0.7", izz(0.7), b),
        ("D3 Izz x1.3", izz(1.3), b),
        ("D3 J iso", iso(), b),
        ("D3 beta 0", izz(1.0), 0.0),
    ]
}
pub fn d2_traces() -> Vec<Detect2Trace> {
    d2_variants().iter().map(|&(_, t)| Detect2Trace::new(d1(), t)).collect()
}
pub fn d3_traces() -> Vec<Detect3Trace> {
    d3_variants().iter().map(|&(_, t, b)| Detect3Trace::new(d1(), t, b)).collect()
}
/// The plant-asymmetry stress row: micro45 with the true Ixx 1.1 times nominal (after release only).
pub fn asym(qp: &QuadParams) -> QuadParams {
    let mut a = *qp;
    a.af.inertia = V3::new(qp.af.inertia.x * 1.1, qp.af.inertia.y, qp.af.inertia.z);
    a
}

/// One throw's draws, in session 06's order.
pub struct Draw {
    pub s0: State,
    pub bdir: V3,
    pub wind: HandParams,
    pub pp: PreReleaseParams,
}
pub fn draws(t_w: f32, swing: f32, wobble: f32) -> Vec<Draw> {
    let mut rng = Rng::new(42);
    let mut brng = Rng::new(BIAS_DIR_SEED);
    let mut hrng = Rng::new(HAND_DIR_SEED);
    let mut mrng = Rng::new(MOTION_SEED);
    (0..N)
        .map(|_| {
            let s0 = throw_state(&mut rng, 8.0, 3.0);
            let bdir = unit(&mut brng);
            let (swing_dir, wobble_axis) = (unit(&mut hrng), unit(&mut hrng));
            let (pickup_axis, tremor_axis, tremor_dir, sway_dir) = (unit(&mut mrng), unit(&mut mrng), unit(&mut mrng), horizontal(&mut mrng));
            let wind = HandParams { duration: t_w, swing, wobble, swing_dir, wobble_axis };
            let pp = PreReleaseParams {
                table: 10.0,
                pickup: 0.3,
                pickup_rate: 1.5,
                pickup_lift: 3.0,
                hold: 2.0,
                tremor_rate: 0.5,
                tremor_accel: 0.05,
                tremor_hz: 8.0,
                sway: 0.0,
                sway_hz: 1.0,
                pickup_axis,
                tremor_axis,
                tremor_dir,
                sway_dir,
            };
            Draw { s0, bdir, wind, pp }
        })
        .collect()
}

pub fn pre(path: &PreReleasePath, bdir: V3, dets: &mut [DetectTrace], dets2: &mut [Detect2Trace], dets3: &mut [Detect3Trace]) -> PreReleaseOutcome {
    let (g, pol) = (MahonyGains::default(), ThrowAccelPolicy::default());
    let i = imu(bdir * TRUE_BIAS, PRE_ACCEL_SEED);
    prerelease_detect3(path, &i, GYRO_NOISE, PRE_GYRO_SEED, g, HeldTrigger::new(pol), PreReleaseRun::default(), dets, dets2, dets3)
}

/// C2: session 06's condition through the pre-release path, flown on the timer without heading alignment.
pub fn c2(qp: &QuadParams, swing: f32) -> ([String; 3], [usize; 3], [usize; 3]) {
    let pol = ThrowAccelPolicy::default();
    let (mut tilt, mut ok, mut crash) = (Vec::new(), [0usize; 3], [0usize; 3]);
    for d in draws(0.5, swing, 4.0) {
        let path = release_ramp_path(&d.pp, &d.wind, 0.0, d.s0.q, d.s0.w, d.s0.v);
        let r = pre(&path, d.bdir, &mut [], &mut [], &mut []);
        tilt.push(r.tilt_err);
        let Some(resid) = r.residual else { continue };
        for (i, &dl) in DELAYS.iter().enumerate() {
            let att = Attitude::EstimatedFromState { imu: imu(resid, ACCEL_SEED), policy: pol, start: r.est };
            let (good, crashed) = fly(qp, copy(&d.s0), dl, att);
            ok[i] += good as usize;
            crash[i] += crashed as usize;
        }
    }
    let f = |x: f32| format!("{x:.3}");
    ([f(pct_f(&tilt, 50)), f(pct_f(&tilt, 95)), f(tilt.iter().cloned().fold(0.0, f32::max))], ok, crash)
}

#[derive(Default, Clone)]
pub struct DetOut {
    pub early: usize,
    pub near: usize,
    pub missed: usize,
    pub lat_ms: Vec<usize>,
    /// Longest pre-release run over the condition's 300 sequences.
    pub max_run: u32,
}
#[derive(Default, Clone)]
pub struct ThrowOut {
    pub accepted: usize,
    pub d1: DetOut,
    pub d2: Vec<DetOut>, // per d2_variants()
    pub d3: Vec<DetOut>, // per d3_variants()
    /// Per D3 variant: throws whose post-release outcome (latency or miss) differs from D2's at s = 1, both not early.
    pub d3_vs_d2: Vec<usize>,
    /// D3 with no band vs D2 at s = 1: sequences whose pre-release fired_at or max_run, or post-release outcome, differ.
    pub beta0_mismatch: usize,
    /// For D2 at s = 0.9 and 1.1: the D3 latency (same s) of each throw D2 brought in past the budget (None: missed).
    pub restart_cases: [Vec<Option<usize>>; 2],
    /// Plant with Ixx x 1.1 after release: D2 and D3 at s = 1.
    pub asym: (DetOut, DetOut),
    pub c1: (usize, usize), // flights: D1 (control), D2 (control), D3 at s = 1
    pub c2: (usize, usize),
    pub c3: (usize, usize),
}

pub fn post_d2(qp: &QuadParams, s: &State, mut t: Detect2Trace, resid: V3) -> Option<usize> {
    free_flight_imu(qp, s, ACCEL_NOISE, ACCEL_SEED, V3::ZERO, resid, GYRO_NOISE, POST_GYRO_SEED, MAX_AFTER, |a, g| t.det.update(true, a, g))
}
pub fn post_d3(qp: &QuadParams, s: &State, mut t: Detect3Trace, resid: V3) -> Option<usize> {
    free_flight_imu(qp, s, ACCEL_NOISE, ACCEL_SEED, V3::ZERO, resid, GYRO_NOISE, POST_GYRO_SEED, MAX_AFTER, |a, g| t.det.update(true, a, g))
}
pub fn record(o: &mut DetOut, lat: Option<usize>) {
    match lat {
        Some(k) => o.lat_ms.push(k + 1),
        None => o.missed += 1,
    }
}
/// Pre-release bookkeeping for one detector; returns true if it fired early (then there is no post-release run).
pub fn pre_book(o: &mut DetOut, fired_at: Option<usize>, max_run: u32, samples: u32) -> bool {
    o.max_run = o.max_run.max(max_run);
    if fired_at.is_some() {
        o.early += 1;
        return true;
    }
    if max_run * 2 >= samples {
        o.near += 1;
    }
    false
}

/// (a) and (c) for one throw condition. D1 (control, session 08's post-release function), every D2 and every D3 variant see
/// the same pre-release. `late`: the late spin-up stress path instead of the ramp path.
pub fn throw_cond(qp: &QuadParams, t_w: f32, swing: f32, wobble: f32, t_r: f32, late: bool) -> ThrowOut {
    let pol = ThrowAccelPolicy::default();
    let (n2, n3) = (d2_variants().len(), d3_variants().len());
    let mut o = ThrowOut { d2: vec![DetOut::default(); n2], d3: vec![DetOut::default(); n3], d3_vs_d2: vec![0; n3], ..Default::default() };
    let qa = asym(qp);
    for d in draws(t_w, swing, wobble) {
        let path = if late {
            late_spin_path(&d.pp, &d.wind, d.s0.q, d.s0.w, d.s0.v, LATE_FRAC)
        } else {
            release_ramp_path(&d.pp, &d.wind, t_r, d.s0.q, d.s0.w, d.s0.v)
        };
        let mut dets = [DetectTrace::new(d1())];
        let mut dets2 = d2_traces();
        let mut dets3 = d3_traces();
        let r = pre(&path, d.bdir, &mut dets, &mut dets2, &mut dets3);
        let accepted = r.residual.is_some();
        o.accepted += accepted as usize;
        let resid = r.residual.unwrap_or(V3::ZERO);
        let (s_al, _) = heading_aligned(&d.s0, r.est.q());
        // D1, exactly as sessions 08 and 09.
        let t1 = &mut dets[0];
        let mut d1_lat = None;
        if !pre_book(&mut o.d1, t1.fired_at, t1.max_run, t1.det.p.samples) {
            d1_lat = if accepted { detect_after_release(qp, &s_al, t1, ACCEL_NOISE, ACCEL_SEED, MAX_AFTER) } else { None };
            record(&mut o.d1, d1_lat);
        }
        let mut lat2: Vec<Option<Option<usize>>> = Vec::new(); // None: early
        for (i, t) in dets2.iter().enumerate() {
            if pre_book(&mut o.d2[i], t.fired_at, t.max_run, t.det.mag.samples) {
                lat2.push(None);
                continue;
            }
            let lat = if accepted { post_d2(qp, &s_al, *t, resid) } else { None };
            record(&mut o.d2[i], lat);
            lat2.push(Some(lat));
        }
        let mut lat3: Vec<Option<Option<usize>>> = Vec::new();
        for (i, t) in dets3.iter().enumerate() {
            if pre_book(&mut o.d3[i], t.fired_at, t.max_run, t.det.mag.samples) {
                lat3.push(None);
                continue;
            }
            let lat = if accepted { post_d3(qp, &s_al, *t, resid) } else { None };
            record(&mut o.d3[i], lat);
            lat3.push(Some(lat));
            if let (Some(a), Some(b)) = (lat2[0], Some(lat)) {
                o.d3_vs_d2[i] += (a != b) as usize;
            }
        }
        let (t2, t3) = (&dets2[0], &dets3[D3_BETA0]);
        o.beta0_mismatch += (t2.fired_at != t3.fired_at || t2.max_run != t3.max_run || lat2[0] != lat3[D3_BETA0]) as usize;
        for (k, (i2, i3)) in [(1usize, 1usize), (2, 3)].into_iter().enumerate() {
            if let Some(Some(l)) = lat2[i2] {
                if l + 1 > BUDGET_MS {
                    o.restart_cases[k].push(lat3[i3].flatten().map(|x| x + 1));
                }
            }
        }
        // Plant asymmetry (stress, after release only), D2 and D3 at s = 1 from their pre-release states.
        if accepted && lat2[0].is_some() {
            record(&mut o.asym.0, post_d2(&qa, &s_al, dets2[0], resid));
        }
        if accepted && lat3[D3_NOM].is_some() {
            record(&mut o.asym.1, post_d3(&qa, &s_al, dets3[D3_NOM], resid));
        }
        if late {
            continue; // stress: no flights
        }
        // (c): an early fire, a missed release or a refused calibration is a failed throw.
        let fl = |l: Option<Option<usize>>| l.flatten();
        for (lat, out) in [(d1_lat, &mut o.c1), (fl(lat2[0]), &mut o.c2), (fl(lat3[D3_NOM]), &mut o.c3)] {
            if let (Some(k), Some(resid)) = (lat, r.residual) {
                let att = Attitude::EstimatedFromState { imu: imu(resid, ACCEL_SEED), policy: pol, start: r.est };
                let (good, crashed) = fly(qp, copy(&s_al), (k + 1) as f32 * 0.001 + ARM, att);
                out.0 += good as usize;
                out.1 += crashed as usize;
            }
        }
    }
    o
}

#[derive(Clone, Copy)]
pub enum NoRel {
    Pump { t_w: f32, swing: f32, wobble: f32 },
    Carry,
    SetDown(f32),
}
#[derive(Default, Clone)]
pub struct NoRelOut {
    /// D1, then each D2 variant, then each D3 variant: fired, near, max_run.
    pub fired: Vec<usize>,
    pub near: Vec<usize>,
    pub max_run: Vec<u32>,
    pub beta0_mismatch: usize,
}
pub fn norel_cond(c: NoRel) -> NoRelOut {
    let (t_w, swing, wobble) = match c {
        NoRel::Pump { t_w, swing, wobble } => (t_w, swing, wobble),
        _ => (0.5, 0.25, 4.0),
    };
    let n = 1 + d2_variants().len() + d3_variants().len();
    let mut o = NoRelOut { fired: vec![0; n], near: vec![0; n], max_run: vec![0; n], beta0_mismatch: 0 };
    for d in draws(t_w, swing, wobble) {
        let (q0, w0, v0) = (d.s0.q, d.s0.w, d.s0.v);
        let path = match c {
            NoRel::Pump { .. } => pump_fake_path(&d.pp, &d.wind, q0, w0, v0, 1.0),
            NoRel::Carry => {
                let pp = PreReleaseParams { hold: 10.0, sway: 0.25, sway_hz: 2.0, sway_dir: V3::new(0.0, 0.0, 1.0), ..d.pp };
                hold_only_path(&pp, &d.wind, q0, w0, v0)
            }
            NoRel::SetDown(a_d) => set_down_path(&d.pp, &d.wind, q0, w0, v0, a_d, 0.6, 1.0),
        };
        let mut dets = [DetectTrace::new(d1())];
        let mut dets2 = d2_traces();
        let mut dets3 = d3_traces();
        pre(&path, d.bdir, &mut dets, &mut dets2, &mut dets3);
        let (t2, t3) = (&dets2[0], &dets3[D3_BETA0]);
        o.beta0_mismatch += (t2.fired_at != t3.fired_at || t2.max_run != t3.max_run) as usize;
        let traces = std::iter::once((dets[0].fired_at, dets[0].max_run, dets[0].det.p.samples))
            .chain(dets2.iter().map(|t| (t.fired_at, t.max_run, t.det.mag.samples)))
            .chain(dets3.iter().map(|t| (t.fired_at, t.max_run, t.det.mag.samples)));
        for (i, (fired_at, max_run, samples)) in traces.enumerate() {
            o.max_run[i] = o.max_run[i].max(max_run);
            if fired_at.is_some() {
                o.fired[i] += 1;
            } else if max_run * 2 >= samples {
                o.near[i] += 1;
            }
        }
    }
    o
}

/// p50/p95/max, n, and the count over budget, of one variant's latencies over the 48 conditions.
pub fn lat_sum(v: &[usize]) -> (String, usize, usize) {
    (lat_str(v), v.len(), v.iter().filter(|&&l| l > BUDGET_MS).count())
}

/// The grid's conditions and outcomes: throw conditions, their outcomes, no-release conditions (label, kind, main), theirs.
pub type Grid = (Vec<(f32, f32, f32, f32, bool)>, Vec<ThrowOut>, Vec<(String, NoRel, bool)>, Vec<NoRelOut>);
/// The 48 + 1 throw and 27 + 2 no-release conditions: main's condition lists and their parallel run, moved here unchanged in session 31 (#50) so that `crate::refrows` runs the grid main prints.
pub fn grid(qp: &QuadParams) -> Grid {
    let mut tconds = Vec::new();
    for &t_w in &T_WS {
        for &a in &AS {
            for &om in &OMS {
                for &t_r in &T_RS {
                    tconds.push((t_w, a, om, t_r, false));
                }
            }
        }
    }
    tconds.push((0.5, 1.0, 0.0, 0.0, true)); // late spin-up (stress)
    let mut nconds: Vec<(String, NoRel, bool)> = Vec::new();
    for &t_w in &T_WS {
        for &a in &AS {
            for &om in &OMS {
                nconds.push((format!("pump T_w {t_w} A {a} Om {om}"), NoRel::Pump { t_w, swing: a, wobble: om }, true));
            }
        }
    }
    nconds.push(("carry 10 s".into(), NoRel::Carry, true));
    for (a_d, main) in [(0.3f32, true), (0.6, true), (0.8, false), (0.9, false)] {
        nconds.push((format!("set-down a_d {a_d}{}", if main { "" } else { " (stress)" }), NoRel::SetDown(a_d), main));
    }
    let (touts, nouts) = std::thread::scope(|sc| {
        let th: Vec<_> = tconds.iter().map(|&(t_w, a, om, t_r, late)| { let qp = &qp; sc.spawn(move || throw_cond(qp, t_w, a, om, t_r, late)) }).collect();
        let nh: Vec<_> = nconds.iter().map(|&(_, c, _)| sc.spawn(move || norel_cond(c))).collect();
        (th.into_iter().map(|h| h.join().unwrap()).collect::<Vec<_>>(), nh.into_iter().map(|h| h.join().unwrap()).collect::<Vec<_>>())
    });
    (tconds, touts, nconds, nouts)
}
