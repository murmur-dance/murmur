//! Rigid-body quadrotor simulation that runs the exact `murmur-core` controllers used on hardware.
//! Position and velocity feedback are always true state. Attitude feedback is either true state
//! (`Attitude::Truth`, ideal-state sim) or the `murmur-core` estimator fed by the IMU model below
//! (`Attitude::Estimated`, estimated-attitude ideal-position sim). See docs/EXPERIMENTS.md for what
//! each result does and does not show.

use murmur_core::control::*;
use murmur_core::estimator::{Mahony, MahonyGains, ThrowAccelPolicy};
use murmur_core::failsafe::{evaluate, Action, Inputs, Limits};
use murmur_core::math::{Quat, V3};
use murmur_core::mixer::*;

pub mod provenance;

#[derive(Clone, Copy)]
pub struct QuadParams {
    pub af: Airframe,
    pub geom: Geometry,
    pub motor_tau: f32,
    pub drag: f32,
}

impl QuadParams {
    /// 45 g class airframe, ~2.5:1 thrust-to-weight. Placeholder numbers until the first
    /// printed airframe is weighed and the motors are on a thrust stand.
    pub fn micro45() -> Self {
        let mass = 0.045;
        let max_thrust = mass * GRAVITY * 2.5 / 4.0;
        QuadParams {
            af: Airframe { mass, inertia: V3::new(2.4e-5, 2.4e-5, 4.0e-5) },
            geom: Geometry { d: 0.032, k_yaw: 0.01, max_thrust },
            motor_tau: 0.02,
            drag: 0.01,
        }
    }
}

pub struct State {
    pub p: V3,
    pub v: V3,
    pub q: Quat,
    pub w: V3,
    pub thrust: [f32; 4],
}

pub struct Rng(u64);
impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.max(1))
    }
    fn next(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 40) as f32) / ((1u64 << 24) as f32)
    }
    /// Approximately normal (sum of uniforms), unit variance.
    pub fn gauss(&mut self) -> f32 {
        let mut s = 0.0;
        for _ in 0..12 {
            s += self.next();
        }
        s - 6.0
    }
}

pub fn plant_step(qp: &QuadParams, s: &mut State, cmd: &[f32; 4], dist: V3, dt: f32) {
    let a = dt / (qp.motor_tau + dt);
    let mut f = 0.0;
    let (mut tx, mut ty, mut tz) = (0.0, 0.0, 0.0);
    for i in 0..4 {
        s.thrust[i] += (cmd[i] - s.thrust[i]) * a;
        f += s.thrust[i];
        tx += qp.geom.d * MOTOR_Y_SIGN[i] * s.thrust[i];
        ty -= qp.geom.d * MOTOR_X_SIGN[i] * s.thrust[i];
        tz += qp.geom.k_yaw * MOTOR_YAW_SIGN[i] * s.thrust[i];
    }
    let tq = V3::new(tx, ty, tz);
    let j = qp.af.inertia;
    let jw = s.w.hadamard(j);
    let gyro = s.w.cross(jw);
    let wd = V3::new((tq.x - gyro.x) / j.x, (tq.y - gyro.y) / j.y, (tq.z - gyro.z) / j.z);
    s.w = s.w + wd * dt;
    s.q = s.q.integrate(s.w, dt);
    let thrust_w = s.q.rotate(V3::new(0.0, 0.0, f));
    let acc = (thrust_w + dist) * (1.0 / qp.af.mass) + V3::new(0.0, 0.0, -GRAVITY) - s.v * qp.drag;
    s.v = s.v + acc * dt;
    s.p = s.p + s.v * dt;
    if s.p.z < 0.0 {
        s.p.z = 0.0;
        if s.v.z < 0.0 {
            s.v.z = 0.0;
        }
    }
}

pub struct Sample {
    pub t: f32,
    pub p: V3,
    pub p_des: V3,
    pub tilt: f32,
    pub sat: bool,
}

pub struct Scenario {
    pub duration: f32,
    pub setpoint: fn(f32) -> V3,
    pub yaw: f32,
    pub disturbance: fn(f32) -> V3,
    /// Gyro white noise standard deviation, rad/s per 1 kHz sample. PLACEHOLDER (not measured).
    pub gyro_noise: f32,
    pub seed: u64,
}

pub struct Report {
    pub trace: Vec<Sample>,
    pub killed: bool,
}

impl Report {
    /// RMS position error (m) over [t0, t1).
    pub fn rms(&self, t0: f32, t1: f32) -> f32 {
        let (mut s, mut n) = (0.0f64, 0u32);
        for x in self.trace.iter().filter(|x| x.t >= t0 && x.t < t1) {
            let e = x.p - x.p_des;
            s += (e.dot(e)) as f64;
            n += 1;
        }
        if n == 0 { f32::NAN } else { ((s / n as f64).sqrt()) as f32 }
    }
    pub fn max_err(&self, t0: f32, t1: f32) -> f32 {
        self.trace
            .iter()
            .filter(|x| x.t >= t0 && x.t < t1)
            .map(|x| (x.p - x.p_des).norm())
            .fold(0.0, f32::max)
    }
    pub fn min_z(&self) -> f32 {
        self.trace.iter().map(|x| x.p.z).fold(f32::INFINITY, f32::min)
    }
    pub fn sat_fraction(&self) -> f32 {
        self.trace.iter().filter(|x| x.sat).count() as f32 / self.trace.len().max(1) as f32
    }
    pub fn csv(&self) -> String {
        let mut s = String::from("t,x,y,z,xd,yd,zd,tilt,sat\n");
        for x in &self.trace {
            s += &format!(
                "{:.3},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{}\n",
                x.t, x.p.x, x.p.y, x.p.z, x.p_des.x, x.p_des.y, x.p_des.z, x.tilt, x.sat as u8
            );
        }
        s
    }
}

pub fn run(qp: &QuadParams, sc: &Scenario) -> Report {
    let s0 = State { p: V3::ZERO, v: V3::ZERO, q: Quat::IDENTITY, w: V3::ZERO, thrust: [0.0; 4] };
    run_from(qp, sc, s0, 0.0, false)
}

/// Run from an arbitrary initial state with true attitude feedback (ideal-state sim). Motors are off
/// until `arm_delay` (throw detection and spin-up), and with `throw_mode` the tilt-based kill is
/// suspended for 2 s after arming so a tumbling drone is not shut off by the normal flipped-over failsafe.
pub fn run_from(qp: &QuadParams, sc: &Scenario, s0: State, arm_delay: f32, throw_mode: bool) -> Report {
    simulate(qp, sc, s0, arm_delay, throw_mode, Attitude::Truth).0
}

/// IMU model beyond the white gyro noise in `Scenario::gyro_noise`. Every value is PLACEHOLDER until
/// measured on a real IMU. Not modeled: accelerometer bias, scale and misalignment, motor vibration,
/// sensor filtering and latency, gyro saturation, bias drift with temperature.
#[derive(Clone, Copy, Debug)]
pub struct ImuParams {
    /// Constant gyro bias, rad/s, body frame. PLACEHOLDER.
    pub gyro_bias: V3,
    /// Accelerometer white noise, m/s^2 per axis per 1 kHz sample. PLACEHOLDER.
    pub accel_noise: f32,
    /// Seed of the accelerometer noise stream (separate from the gyro stream `Scenario::seed`).
    pub accel_seed: u64,
}

/// Specific force, what an ideal accelerometer reads, in the body frame: R^T (a_world + g z).
/// About 0 in free fall; thrust/mass along body z under thrust, whatever the tilt. Uses the motor
/// thrust at the start of the step. Ground contact force is not modeled (contact is a crash here).
pub fn specific_force(qp: &QuadParams, s: &State, dist: V3) -> V3 {
    let f: f32 = s.thrust.iter().sum();
    let ext = dist * (1.0 / qp.af.mass) - s.v * qp.drag;
    V3::new(0.0, 0.0, f / qp.af.mass) + s.q.rotate_inv(ext)
}

/// Rotation angle between two attitudes, rad.
pub fn quat_angle(a: Quat, b: Quat) -> f32 {
    let d = (a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z).abs().min(1.0);
    2.0 * d.acos()
}
fn vec_angle(a: V3, b: V3) -> f32 {
    (a.normalized().dot(b.normalized())).clamp(-1.0, 1.0).acos()
}

/// Attitude and body-rate feedback for the controllers and the tilt failsafe.
#[derive(Clone, Copy, Debug)]
pub enum Attitude {
    /// True attitude and true rate + gyro noise (ideal-state sim; E1-sim, E9-sim).
    Truth,
    /// DIAGNOSTIC (E9-sim-heading, session 07, not registered): the true attitude seen through a fixed world-frame
    /// error, `err * q_true`, and the true rate + gyro noise. No estimator. With `err = Quat::IDENTITY` it is `Truth`.
    TruthRotated { err: Quat },
    /// `murmur-core` Mahony estimator fed by the IMU model, initialized to the true attitude at t = 0
    /// with zero bias estimate (estimated-attitude, ideal-position sim; E9-sim-est).
    Estimated { imu: ImuParams, gains: MahonyGains },
    /// Diagnostic only, not a design: as `Estimated`, but the accelerometer is used exactly when its
    /// direction is within 0.1 rad of true "up" and its magnitude is >= 0.5 g (a gate that knows the truth).
    /// Attributes failures to the gate.
    EstimatedOracleGate { imu: ImuParams, gains: MahonyGains },
    /// As `Estimated`, with the `murmur-core` throw-mode accelerometer policy deciding when the accelerometer is
    /// used (E9-sim-est2). Onboard inputs only. Throw mode applies only when `simulate` runs with `throw_mode`.
    EstimatedThrowPolicy { imu: ImuParams, gains: MahonyGains, policy: ThrowAccelPolicy },
    /// As `Estimated` (`policy: None`, magnitude gate) or `EstimatedThrowPolicy` (`Some`), but the estimate starts at
    /// `init_err * q_true` instead of the true attitude: an error applied in the world frame (E9-sim-est3).
    EstimatedFrom { imu: ImuParams, gains: MahonyGains, policy: Option<ThrowAccelPolicy>, init_err: Quat },
    /// As `EstimatedThrowPolicy`, but the estimator starts from `start` (attitude *and* bias estimate, gains
    /// included) instead of the true attitude with zero bias: the state left by a hand phase (E9-sim-hand).
    /// With `start = Mahony::new(gains, s0.q)` it is `EstimatedThrowPolicy` exactly.
    EstimatedFromState { imu: ImuParams, policy: ThrowAccelPolicy, start: Mahony },
}

/// A pure tilt error of `e0` rad about the horizontal world axis (`axis.x`, `axis.y`, 0): applied in the world frame
/// as `tilt_error(..) * q`, it moves "up" by exactly `e0` and adds no rotation about vertical. `e0 = 0` is exactly
/// `Quat::IDENTITY`.
pub fn tilt_error(axis: V3, e0: f32) -> Quat {
    let h = V3::new(axis.x, axis.y, 0.0).normalized();
    let (s, c) = ((0.5 * e0).sin(), (0.5 * e0).cos());
    Quat { w: c, x: h.x * s, y: h.y * s, z: 0.0 }
}

/// E9-sim-heading (session 07) release error: a rotation by `psi` about the world vertical composed with the E9-sim-est3
/// tilt error, R_z(psi) * T(axis, e_t). Through `estimate_start`, the estimate's "up" is off by exactly e_t (and is the
/// same body-frame vector at every psi), and its heading is off by exactly psi. At psi = 0 it is `tilt_error` exactly.
pub fn release_error(axis: V3, e_t: f32, psi: f32) -> Quat {
    let t = tilt_error(axis, e_t);
    if psi == 0.0 {
        return t;
    }
    let (s, c) = ((0.5 * psi).sin(), (0.5 * psi).cos());
    Quat { w: c, x: 0.0, y: 0.0, z: s }.hamilton(t)
}

/// Where `Attitude::EstimatedFrom` starts the estimate: `init_err` applied in the world frame to the true attitude.
pub fn estimate_start(init_err: Quat, q_true: Quat) -> Quat {
    init_err.hamilton(q_true)
}

/// Who decides whether the estimator uses an accelerometer sample.
#[derive(Clone, Copy)]
enum Gate {
    Magnitude,
    Oracle,
    Throw(ThrowAccelPolicy),
}

/// Estimator diagnostics. All zero for `Attitude::Truth`.
#[derive(Clone, Copy, Debug, Default)]
pub struct EstStats {
    /// Largest attitude-estimate error over [arm_delay, arm_delay + 1 s), rad.
    pub peak_err_recovery: f32,
    /// Attitude-estimate error at the end of the run, rad (includes yaw).
    pub err_end: f32,
    /// Tilt part of the end error (angle between estimated and true "up"), rad.
    pub tilt_err_end: f32,
    /// Fraction of steps in [arm_delay, arm_delay + 1 s) where the accelerometer was admitted although its
    /// direction was more than 0.1 rad from true "up" (thrust passing the gate as gravity).
    pub bad_admit_frac: f32,
}

/// The simulation loop shared by every scenario. With `Attitude::Truth` it is the E9-sim loop: the
/// gyro noise stream is drawn in the same order, so results are bit-identical to `run_from`'s history.
pub fn simulate(
    qp: &QuadParams,
    sc: &Scenario,
    s0: State,
    arm_delay: f32,
    throw_mode: bool,
    attitude: Attitude,
) -> (Report, EstStats) {
    const DT: f32 = 0.001;
    let mut s = s0;
    let mut pos = PositionController::new(PositionGains::default());
    let att = AttitudeController { kq: 15.0, max_rate: 12.0 };
    let mut rate = RateController::new(V3::new(25.0, 25.0, 12.0), V3::new(20.0, 20.0, 5.0));
    let mut rng = Rng::new(sc.seed);
    let mut est = match attitude {
        Attitude::Truth | Attitude::TruthRotated { .. } => None,
        Attitude::Estimated { imu, gains } => {
            Some((Mahony::new(gains, s.q), imu, Rng::new(imu.accel_seed), Gate::Magnitude))
        }
        Attitude::EstimatedOracleGate { imu, gains } => {
            Some((Mahony::new(gains, s.q), imu, Rng::new(imu.accel_seed), Gate::Oracle))
        }
        Attitude::EstimatedThrowPolicy { imu, gains, policy } => {
            Some((Mahony::new(gains, s.q), imu, Rng::new(imu.accel_seed), Gate::Throw(policy)))
        }
        Attitude::EstimatedFrom { imu, gains, policy, init_err } => {
            let gate = match policy {
                None => Gate::Magnitude,
                Some(p) => Gate::Throw(p),
            };
            Some((Mahony::new(gains, estimate_start(init_err, s.q)), imu, Rng::new(imu.accel_seed), gate))
        }
        Attitude::EstimatedFromState { imu, policy, start } => {
            Some((start, imu, Rng::new(imu.accel_seed), Gate::Throw(policy)))
        }
    };
    let fixed_err = if let Attitude::TruthRotated { err } = attitude { err } else { Quat::IDENTITY };
    let mut target = AttitudeTarget { q_des: Quat::IDENTITY, thrust: qp.af.mass * GRAVITY };
    let mut last_sat = false;
    let mut trace = Vec::new();
    let steps = (sc.duration / DT) as usize;
    let mut killed = false;
    let mut stats = EstStats::default();
    let (mut win_n, mut bad_n) = (0u32, 0u32);
    for k in 0..steps {
        let t = k as f32 * DT;
        let p_des = (sc.setpoint)(t);
        let gyro_noise = V3::new(rng.gauss(), rng.gauss(), rng.gauss()) * sc.gyro_noise;
        let (q_fb, rate_fb) = match est.as_mut() {
            None => (fixed_err.hamilton(s.q), s.w + gyro_noise),
            Some((m, imu, arng, gate)) => {
                let gyro = s.w + imu.gyro_bias + gyro_noise;
                let an = V3::new(arng.gauss(), arng.gauss(), arng.gauss()) * imu.accel_noise;
                let accel = specific_force(qp, &s, (sc.disturbance)(t)) + an;
                let up_true = s.q.rotate_inv(V3::new(0.0, 0.0, 1.0));
                let used = match *gate {
                    Gate::Magnitude => m.update(gyro, accel, DT),
                    Gate::Oracle => m.update_with(
                        gyro,
                        accel,
                        DT,
                        accel.norm() >= 0.5 * GRAVITY && vec_angle(accel, up_true) <= 0.1,
                    ),
                    Gate::Throw(p) => {
                        let admit = p.admit(m, accel, if throw_mode { Some(t - arm_delay) } else { None });
                        m.update_with(gyro, accel, DT, admit)
                    }
                };
                if t >= arm_delay && t < arm_delay + 1.0 {
                    win_n += 1;
                    stats.peak_err_recovery = stats.peak_err_recovery.max(quat_angle(m.q(), s.q));
                    if used && vec_angle(accel, up_true) > 0.1 {
                        bad_n += 1;
                    }
                }
                (m.q(), m.rate(gyro))
            }
        };
        if k % 10 == 0 {
            target = pos.update(&qp.af, s.p, s.v, q_fb, p_des, V3::ZERO, sc.yaw, 0.01);
        }
        let limits = if throw_mode && t < arm_delay + 2.0 { Limits { kill_tilt: 4.0, ..Limits::default() } } else { Limits::default() };
        let action = evaluate(
            &limits,
            &Inputs { tilt: q_fb.tilt(), setpoint_age: 0.0, kill_switch: false, battery_low: false, outside_geofence: false },
        );
        let cmd = if t < arm_delay {
            [0.0; 4]
        } else if action == Action::Kill {
            killed = true;
            [0.0; 4]
        } else {
            let wc = att.update(q_fb, target.q_des);
            let tq = rate.update(&qp.af, wc, rate_fb, DT, last_sat);
            let m = mix(&qp.geom, target.thrust, tq);
            last_sat = m.saturated;
            m.thrust
        };
        plant_step(qp, &mut s, &cmd, (sc.disturbance)(t), DT);
        if k % 10 == 0 {
            trace.push(Sample { t, p: s.p, p_des, tilt: s.q.tilt(), sat: last_sat });
        }
    }
    if let Some((m, _, _, _)) = est {
        stats.err_end = quat_angle(m.q(), s.q);
        stats.tilt_err_end = vec_angle(m.q().rotate_inv(V3::new(0.0, 0.0, 1.0)), s.q.rotate_inv(V3::new(0.0, 0.0, 1.0)));
        stats.bad_admit_frac = if win_n > 0 { bad_n as f32 / win_n as f32 } else { 0.0 };
    }
    (Report { trace, killed }, stats)
}

/// Motion of the drone during a calibration window (E9-sim-cal part B), world frame. PLACEHOLDER: no measured motion.
#[derive(Clone, Copy, Debug)]
pub enum CalMotion {
    /// Sitting still, level.
    Still,
    /// Constant world-frame rotation, rad/s.
    Rotate(V3),
    /// A pick-up: from `at` for `dur` s, a half-sine pulse of world rotation peaking at `rate` (rad/s) and of vertical
    /// acceleration peaking at `lift` (m/s^2).
    PickUp { at: f32, dur: f32, rate: V3, lift: f32 },
}

/// One calibration window at 1 kHz: the drone starts level and moves as `motion`. IMU model as in flight
/// (PLACEHOLDER): gyro = body rate + `bias` + white noise; accelerometer = specific force + white noise.
pub fn calibrate(
    p: murmur_core::gyrocal::CalParams,
    motion: CalMotion,
    bias: V3,
    gyro_noise: f32,
    accel_noise: f32,
    grng: &mut Rng,
    arng: &mut Rng,
) -> murmur_core::gyrocal::CalOutcome {
    const DT: f32 = 0.001;
    let mut q = Quat::IDENTITY;
    let mut cal = murmur_core::gyrocal::GyroCal::new(p);
    for k in 0..p.samples {
        let t = k as f32 * DT;
        let (w_world, a_world) = match motion {
            CalMotion::Still => (V3::ZERO, V3::ZERO),
            CalMotion::Rotate(w) => (w, V3::ZERO),
            CalMotion::PickUp { at, dur, rate, lift } => {
                if t >= at && t < at + dur {
                    let s = (core::f32::consts::PI * (t - at) / dur).sin();
                    (rate * s, V3::new(0.0, 0.0, lift * s))
                } else {
                    (V3::ZERO, V3::ZERO)
                }
            }
        };
        let w_body = q.rotate_inv(w_world);
        let gyro = w_body + bias + V3::new(grng.gauss(), grng.gauss(), grng.gauss()) * gyro_noise;
        let accel = q.rotate_inv(a_world + V3::new(0.0, 0.0, GRAVITY))
            + V3::new(arng.gauss(), arng.gauss(), arng.gauss()) * accel_noise;
        cal.push(gyro, accel);
        q = q.integrate(w_body, DT);
    }
    cal.outcome()
}

/// The gyro bias a flight sees after calibration: the true bias minus the estimate, since the estimate is subtracted
/// from every later reading. `None` if the calibration was refused (the drone does not arm).
pub fn calibrated_bias(true_bias: V3, outcome: murmur_core::gyrocal::CalOutcome) -> Option<V3> {
    match outcome {
        murmur_core::gyrocal::CalOutcome::Bias(b_hat) => Some(true_bias - b_hat),
        _ => None,
    }
}

// ---------------------------------------------------------------------------------------------------------
// E9-sim-hand (session 05): a PLACEHOLDER hand wind-up before release. Nothing here is measured; the shape,
// duration, swing, wobble and directions are guesses registered in docs/EXPERIMENTS.md before this code.

/// PLACEHOLDER hand wind-up. Every field is a guess, not a measurement of any real throw.
#[derive(Clone, Copy, Debug)]
pub struct HandParams {
    /// Wind-up duration T_w, s. PLACEHOLDER.
    pub duration: f32,
    /// Peak of the back-and-forth swing, in g. PLACEHOLDER.
    pub swing: f32,
    /// Peak hand wobble rate, rad/s. PLACEHOLDER.
    pub wobble: f32,
    /// Unit direction of the swing, world frame. PLACEHOLDER (drawn per throw).
    pub swing_dir: V3,
    /// Unit axis of the wobble, body frame. PLACEHOLDER (drawn per throw).
    pub wobble_axis: V3,
}

/// One step of the wind-up truth, taken at the start of the step: attitude, body rate, world acceleration.
#[derive(Clone, Copy, Debug)]
pub struct HandSample {
    pub q: Quat,
    pub w: V3,
    pub a: V3,
}

/// Wind-up steps (1 ms nominal).
pub fn hand_steps(h: &HandParams) -> usize {
    ((h.duration / 0.001).round() as usize).max(1)
}

/// Wind-up step, s: `duration / hand_steps` (1 ms for the registered durations).
pub fn hand_dt(h: &HandParams) -> f32 {
    h.duration / hand_steps(h) as f32
}

/// World hand acceleration at tau in [0, 1]: (pi v0 / 2T) sin(pi tau) brings the drone from rest to v0; the
/// swing A g d sin(2 pi tau) adds no net velocity.
pub fn hand_accel(h: &HandParams, v0: V3, tau: f32) -> V3 {
    let pi = core::f32::consts::PI;
    v0 * (pi / (2.0 * h.duration) * (pi * tau).sin()) + h.swing_dir * (h.swing * GRAVITY * (2.0 * pi * tau).sin())
}

/// Body rate at tau in [0, 1]: a spin-up w0 tau plus a wobble peaking at `wobble` about `wobble_axis`.
pub fn hand_rate(h: &HandParams, w0: V3, tau: f32) -> V3 {
    w0 * tau + h.wobble_axis * (h.wobble * (core::f32::consts::PI * tau).sin())
}

/// The wind-up truth: one sample per step of `dt`, then release at attitude `q_release`.
pub struct HandPath {
    pub samples: Vec<HandSample>,
    pub dt: f32,
    pub q_release: Quat,
}

/// The wind-up truth ending at the release state (q0, w0, v0): the step after the last sample is release.
/// The attitude is integrated backward from q0, so the forward pass lands on q0.
pub fn hand_path(h: &HandParams, q0: Quat, w0: V3, v0: V3) -> HandPath {
    let n = hand_steps(h);
    let dt = hand_dt(h);
    let mut out = vec![HandSample { q: q0, w: V3::ZERO, a: V3::ZERO }; n];
    let mut q = q0;
    for k in (0..n).rev() {
        let tau = k as f32 / n as f32;
        let w = hand_rate(h, w0, tau);
        // Forward step k is q_{k+1} = q_k.integrate(w_k, dt); invert it.
        q = q.integrate(-w, dt);
        out[k] = HandSample { q, w, a: hand_accel(h, v0, tau) };
    }
    HandPath { samples: out, dt, q_release: q0 }
}

/// Who decides accelerometer use in the hand phase.
#[derive(Clone, Copy, Debug)]
pub enum HandPolicy {
    /// The magnitude gate (`Mahony::update`): what the current code does before release.
    Magnitude,
    /// `ThrowAccelPolicy::admit_held` from the start of the wind-up (E9-sim-hand (b)).
    Held(ThrowAccelPolicy),
    /// No accelerometer (gyro only). Informational.
    Freeze,
}

/// Estimator state and errors at release.
#[derive(Clone, Copy, Debug)]
pub struct HandOutcome {
    pub est: Mahony,
    /// Angle between estimated and true "up" at release, rad.
    pub tilt_err: f32,
    /// |bias estimate - true gyro bias| at release, rad/s (z bias is unobservable from gravity).
    pub bias_err: f32,
    /// Fraction of wind-up steps where the accelerometer was used.
    pub admit_frac: f32,
}

/// Run the estimator through the wind-up `path`. Starts at the true attitude with zero bias estimate (a still
/// moment before the wind-up is assumed). IMU: true rate + `imu.gyro_bias` + white noise `gyro_noise` from
/// `Rng(gyro_seed)`; specific force R^T (a + g z) + white noise from `Rng(imu.accel_seed)`. Pass hand-phase
/// seeds, not the flight's.
pub fn hand_phase(
    path: &HandPath,
    imu: &ImuParams,
    gyro_noise: f32,
    gyro_seed: u64,
    gains: MahonyGains,
    policy: HandPolicy,
) -> HandOutcome {
    let (dt, n) = (path.dt, path.samples.len());
    let mut m = Mahony::new(gains, path.samples[0].q);
    let mut grng = Rng::new(gyro_seed);
    let mut arng = Rng::new(imu.accel_seed);
    let mut used_n = 0usize;
    for x in &path.samples {
        let gyro = x.w + imu.gyro_bias + V3::new(grng.gauss(), grng.gauss(), grng.gauss()) * gyro_noise;
        let an = V3::new(arng.gauss(), arng.gauss(), arng.gauss()) * imu.accel_noise;
        let accel = x.q.rotate_inv(x.a + V3::new(0.0, 0.0, GRAVITY)) + an;
        let used = match policy {
            HandPolicy::Magnitude => m.update(gyro, accel, dt),
            HandPolicy::Held(p) => {
                let admit = p.admit_held(&m, accel);
                m.update_with(gyro, accel, dt, admit)
            }
            HandPolicy::Freeze => m.update_with(gyro, accel, dt, false),
        };
        used_n += used as usize;
    }
    let up = V3::new(0.0, 0.0, 1.0);
    HandOutcome {
        est: m,
        tilt_err: vec_angle(m.q().rotate_inv(up), path.q_release.rotate_inv(up)),
        bias_err: (m.bias() - imu.gyro_bias).norm(),
        admit_frac: used_n as f32 / n as f32,
    }
}
