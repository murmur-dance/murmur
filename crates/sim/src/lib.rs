//! Rigid-body quadrotor simulation that runs the exact `murmur-core` controllers used on hardware.
//! Attitude feedback is either true state (`Attitude::Truth`, ideal-state sim) or the `murmur-core` estimator fed by
//! the IMU model below (`Attitude::Estimated*`, estimated-attitude, ideal-position sim). Position and velocity feedback
//! are true state in `simulate` and its variants. `simulate_pos` and `simulate_out` also run a `murmur-core` position
//! estimator on the IMU and Lighthouse models: with `feedback` the position controller flies on the estimate
//! (estimated-state sim); without it, it flies on the truth and only the estimate is estimated-state sim. See
//! docs/EXPERIMENTS.md for what each result does and does not show.

use murmur_core::control::*;
use murmur_core::detect::{torque_free_step, DetectParams, ReleaseDetector, TorqueBandDetector, TorqueFreeDetector, TorqueParams};
use murmur_core::estimator::{HeldTrigger, Mahony, MahonyGains, PreRelease, ThrowAccelPolicy};
use murmur_core::failsafe::Action;
use murmur_core::lighthouse::{fuse, wrap, yaw_fix, yaw_fix_gated, FixParams, Receiver, Station, Sweep, YawFix, MAX_SENSORS};
use murmur_core::math::{Quat, V3};
use murmur_core::mixer::*;
use murmur_core::position::{PosEstParams, PosEstimator, SweepUpdate};
use murmur_core::biaspos::{BiasPosEstimator, BiasPosParams};
use murmur_core::tiltpos::{TiltPosEstimator, TiltPosParams};
use murmur_core::qasched::{QaPhase, QaSchedule};

pub mod cflog;
pub mod fig;
pub mod live;
pub mod refbench;
pub mod refrows;
extern crate self as murmur_sim; // `murmur_sim::` in the binaries compiled into `exp`
pub mod exp;
pub mod provenance;
pub mod guard;
pub use guard::{Faults, Guard, LandLog};

#[derive(Clone, Copy)]
pub struct QuadParams {
    pub af: Airframe,
    pub geom: Geometry,
    pub motor_tau: f32,
    pub drag: f32,
}

impl QuadParams {
    /// 45 g class airframe, ~2.5:1 thrust-to-weight. PLACEHOLDER numbers until the first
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
    /// xorshift64, whose state cannot be 0, so `new` stores `seed.max(1)`: seeds 0 and 1 give the same stream (#70).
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
    /// Uniform in [0, 1) (E9-sim-lh). A separate method: drawing it does not change any `gauss` stream.
    pub fn uniform(&mut self) -> f32 {
        self.next()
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
/// thrust at the start of the step.
///
/// The floor (#74 option 1, session 27; registered in docs/EXPERIMENTS.md, "Floor reaction registration", before this
/// code). On the floor (`s.p.z == 0.0`, `plant_step`'s clamp), when thrust, disturbance and drag give a world vertical
/// specific force below g, the floor makes up the difference, as the clamp does for the motion. PLACEHOLDER: a rigid
/// point contact, vertical only. Not modelled: the impulse on the step that reaches the floor, friction, torque.
pub fn specific_force(qp: &QuadParams, s: &State, dist: V3) -> V3 {
    let free = specific_force_free(qp, s, dist);
    if s.p.z == 0.0 {
        let up = s.q.rotate(free).z;
        if up < GRAVITY {
            return free + s.q.rotate_inv(V3::new(0.0, 0.0, GRAVITY - up));
        }
    }
    free
}

/// The specific force without the floor's reaction: thrust, disturbance and drag only. This is `specific_force` before
/// #74 (session 27), kept for the sim-only `Faults::accel_no_floor` (E1-sim-land2, #77, session 28).
pub fn specific_force_free(qp: &QuadParams, s: &State, dist: V3) -> V3 {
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
    /// As `EstimatedFromState`, plus Lighthouse yaw fixes (E9-sim-lh, session 11) from sweeps of `lh` at the true
    /// position and attitude, none for the first `dropout` s (from release). Each station sweeps when
    /// k % period == offset (k the 1 ms step). With both stations off it is `EstimatedFromState` exactly.
    EstimatedFromStateLh { imu: ImuParams, policy: ThrowAccelPolicy, start: Mahony, lh: LhSim, dropout: f32 },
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
    /// Heading part of the end error (`heading_aligned`'s angle), rad.
    pub heading_err_end: f32,
    /// Lighthouse fixes accepted in flight (`Attitude::EstimatedFromStateLh`).
    pub lh_fixes: u32,
    /// What the failsafe returned, counted (#71's diagnostic, session 26). Counting changes nothing that flies.
    pub failsafe: FailsafeCount,
    /// What the failsafe did and what the drone did after it (E1-sim-land, #71, session 26).
    pub land: LandLog,
}

/// The steps on which the failsafe (`evaluate_in`, before the latch) returned Land or Kill (#71's diagnostic, session 26), by phase. The throw
/// window is throw mode and t < arming + 2 s. The loops count; they do not act on the count.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FailsafeCount {
    /// Before arming (motors off).
    pub land_pre: u32,
    pub kill_pre: u32,
    /// Armed, inside the throw window.
    pub land_win: u32,
    pub kill_win: u32,
    /// Armed, after the throw window, or any armed step outside throw mode.
    pub land_after: u32,
    pub kill_after: u32,
}

impl FailsafeCount {
    pub fn add(&mut self, action: Action, t: f32, arm_delay: f32, throw_mode: bool) {
        let (land, kill) = if t < arm_delay {
            (&mut self.land_pre, &mut self.kill_pre)
        } else if throw_mode && t < arm_delay + 2.0 {
            (&mut self.land_win, &mut self.kill_win)
        } else {
            (&mut self.land_after, &mut self.kill_after)
        };
        match action {
            Action::Land => *land += 1,
            Action::Kill => *kill += 1,
            Action::Continue => {}
        }
    }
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
    simulate_with_gains(qp, sc, s0, arm_delay, throw_mode, attitude, PositionGains::default())
}

/// `simulate` with the position controller's gains given (the figure generator's "before" row sets `i_zone` so the
/// integrator never switches off, as session 00 did by hand).
pub fn simulate_with_gains(
    qp: &QuadParams,
    sc: &Scenario,
    s0: State,
    arm_delay: f32,
    throw_mode: bool,
    attitude: Attitude,
    pos_gains: PositionGains,
) -> (Report, EstStats) {
    simulate_split(qp, qp, V3::ZERO, sc, s0, arm_delay, throw_mode, attitude, pos_gains)
}

/// `a + b`, and exactly `a` when `b` is zero (so a zero bias leaves every existing stream bit-identical).
fn plus_bias(a: V3, b: V3) -> V3 {
    if b.x == 0.0 && b.y == 0.0 && b.z == 0.0 { a } else { a + b }
}

/// E9-sim-sens (session 14): `simulate_with_gains` with the truth split from what the firmware assumes. `plant` sets the
/// dynamics and the specific force; `model` is what the position controller, rate controller, mixer and hover thrust
/// use (the firmware's airframe). `accel_bias` (body frame, m/s^2) is added to every accelerometer reading. With
/// `plant` = `model` and a zero bias it is `simulate_with_gains` exactly.
#[allow(clippy::too_many_arguments)]
pub fn simulate_split(
    plant: &QuadParams,
    model: &QuadParams,
    accel_bias: V3,
    sc: &Scenario,
    s0: State,
    arm_delay: f32,
    throw_mode: bool,
    attitude: Attitude,
    pos_gains: PositionGains,
) -> (Report, EstStats) {
    simulate_split_faults(plant, model, accel_bias, sc, s0, arm_delay, throw_mode, attitude, pos_gains, Faults::default())
}

/// `simulate_split` with the sim-only fault injection (E1-sim-land, #71, session 26; registered in docs/EXPERIMENTS.md
/// before this code). `Faults::default()` is `simulate_split`.
#[allow(clippy::too_many_arguments)]
pub fn simulate_split_faults(
    plant: &QuadParams,
    model: &QuadParams,
    accel_bias: V3,
    sc: &Scenario,
    s0: State,
    arm_delay: f32,
    throw_mode: bool,
    attitude: Attitude,
    pos_gains: PositionGains,
    faults: Faults,
) -> (Report, EstStats) {
    const DT: f32 = 0.001;
    let mut s = s0;
    let mut pos = PositionController::new(pos_gains);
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
        Attitude::EstimatedFromState { imu, policy, start } | Attitude::EstimatedFromStateLh { imu, policy, start, .. } => {
            Some((start, imu, Rng::new(imu.accel_seed), Gate::Throw(policy)))
        }
    };
    let mut lh_f = if let Attitude::EstimatedFromStateLh { lh, dropout, .. } = attitude { Some((lh, Rng::new(lh.seed), dropout)) } else { None };
    let fixed_err = if let Attitude::TruthRotated { err } = attitude { err } else { Quat::IDENTITY };
    let mut target = AttitudeTarget { q_des: Quat::IDENTITY, thrust: model.af.mass * GRAVITY };
    let mut last_sat = false;
    let mut trace = Vec::new();
    let steps = (sc.duration / DT) as usize;
    let mut killed = false;
    let mut guard = Guard::new(faults);
    let mut stats = EstStats::default();
    let (mut win_n, mut bad_n) = (0u32, 0u32);
    for k in 0..steps {
        let t = k as f32 * DT;
        faults.apply_knock(t, DT, &mut s, est.as_mut().map(|e| &mut e.0));
        let p_des = (sc.setpoint)(t);
        let gyro_noise = V3::new(rng.gauss(), rng.gauss(), rng.gauss()) * sc.gyro_noise;
        let (q_fb, rate_fb) = match est.as_mut() {
            None => (fixed_err.hamilton(s.q), s.w + gyro_noise),
            Some((m, imu, arng, gate)) => {
                if let Some((lh, lrng, dropout)) = lh_f.as_mut() {
                    if t >= *dropout {
                        for j in 0..2 {
                            if lh.on[j] && k % lh.period == lh.offset[j] {
                                let sw = lh_sweep(lh, j, s.p, s.q, &[false; MAX_SENSORS], lrng);
                                if let Some(f) = lh_fit(lh, j, &sw, m.q(), s.p, None) {
                                    fuse(m, &f, &lh.fix);
                                    stats.lh_fixes += 1;
                                }
                            }
                        }
                    }
                }
                let gyro = s.w + imu.gyro_bias + gyro_noise;
                let an = V3::new(arng.gauss(), arng.gauss(), arng.gauss()) * imu.accel_noise;
                let accel = plus_bias(faults.accel(plant, &s, (sc.disturbance)(t)) + an, accel_bias);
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
            let (sp, vsp) = guard.setpoint(t, s.p, s.v, p_des, 0.01);
            target = pos.update(&model.af, s.p, s.v, q_fb, sp, vsp, sc.yaw, 0.01);
            guard.commanded(target.thrust / (model.af.mass * GRAVITY));
        }
        let action = guard.step(t, q_fb.tilt(), arm_delay, throw_mode, &mut stats.failsafe);
        let cmd = if t < arm_delay {
            [0.0; 4]
        } else if guard.motors_off() {
            killed |= action == Action::Kill;
            [0.0; 4]
        } else {
            let wc = att.update(q_fb, target.q_des);
            let tq = rate.update(&model.af, wc, rate_fb, DT, last_sat);
            let m = mix(&model.geom, target.thrust, tq);
            last_sat = m.saturated;
            m.thrust
        };
        // The motors' own limit: the mixer clamps to the model's max thrust, a weaker plant saturates first. With
        // plant = model every command is already at most this, and `min` returns it unchanged.
        let cmd = cmd.map(|c| c.min(plant.geom.max_thrust));
        plant_step(plant, &mut s, &cmd, (sc.disturbance)(t), DT);
        guard.observe(t, &s, &cmd);
        if k % 10 == 0 {
            trace.push(Sample { t, p: s.p, p_des, tilt: s.q.tilt(), sat: last_sat });
        }
    }
    if let Some((m, _, _, _)) = est {
        stats.err_end = quat_angle(m.q(), s.q);
        stats.tilt_err_end = vec_angle(m.q().rotate_inv(V3::new(0.0, 0.0, 1.0)), s.q.rotate_inv(V3::new(0.0, 0.0, 1.0)));
        stats.bad_admit_frac = if win_n > 0 { bad_n as f32 / win_n as f32 } else { 0.0 };
        stats.heading_err_end = heading_aligned(&s, m.q()).1;
    }
    stats.land = guard.log;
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
    hand_path_rate(h, q0, v0, |tau| hand_rate(h, w0, tau))
}

/// `hand_path` with the body rate at tau given by `rate` instead of `hand_rate` (E9-sim-detect2's late spin-up).
pub fn hand_path_rate(h: &HandParams, q0: Quat, v0: V3, rate: impl Fn(f32) -> V3) -> HandPath {
    let n = hand_steps(h);
    let dt = hand_dt(h);
    let mut out = vec![HandSample { q: q0, w: V3::ZERO, a: V3::ZERO }; n];
    let mut q = q0;
    for k in (0..n).rev() {
        let tau = k as f32 / n as f32;
        let w = rate(tau);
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

// ---------------------------------------------------------------------------------------------------------
// E9-sim-trigger (session 06): the whole pre-release interval (table, pick-up, hold, wind-up) and the IMU-only
// held-mode trigger. Every motion parameter is PLACEHOLDER, registered in docs/EXPERIMENTS.md before this code.

/// PLACEHOLDER pre-release motion before the E9-sim-hand wind-up. Every field is a guess, not a measurement.
#[derive(Clone, Copy, Debug)]
pub struct PreReleaseParams {
    /// Time still on the table, s; the calibration window is its last `CalParams::samples` steps. PLACEHOLDER.
    pub table: f32,
    /// Pick-up duration, s; body rate `pickup_rate` sin(pi tau) about `pickup_axis`, vertical acceleration
    /// `pickup_lift` sin(pi tau) (the session-04 pick-up pulse). PLACEHOLDER.
    pub pickup: f32,
    pub pickup_rate: f32,
    pub pickup_lift: f32,
    /// Hold duration T_h, s (an integer number of tremor and sway cycles keeps the hold's net rotation zero).
    pub hold: f32,
    /// Tremor: body rate `tremor_rate` sin(2 pi f t) about `tremor_axis`, world acceleration `tremor_accel` g
    /// sin(2 pi f t) along `tremor_dir`, f = `tremor_hz`. PLACEHOLDER.
    pub tremor_rate: f32,
    pub tremor_accel: f32,
    pub tremor_hz: f32,
    /// Sway: world acceleration `sway` g sin(2 pi `sway_hz` t) along `sway_dir` (horizontal). 0 for none. PLACEHOLDER.
    pub sway: f32,
    pub sway_hz: f32,
    pub pickup_axis: V3,
    pub tremor_axis: V3,
    pub tremor_dir: V3,
    pub sway_dir: V3,
}

/// The pre-release truth, one sample per 1 ms step, then release at `q_release`. Index ranges of each phase.
pub struct PreReleasePath {
    pub samples: Vec<HandSample>,
    pub dt: f32,
    pub q_release: Quat,
    /// Table steps are `0..table_end`; the calibration window ends at `table_end`.
    pub table_end: usize,
    pub hold: core::ops::Range<usize>,
    pub wind_start: usize,
}

/// Table, pick-up, hold, then the E9-sim-hand wind-up `wind`, ending at the release state (q0, w0, v0). Each phase is
/// integrated backward from the start of the next, so the forward pass lands on q0 and every boundary has zero rate.
pub fn prerelease_path(p: &PreReleaseParams, wind: &HandParams, q0: Quat, w0: V3, v0: V3) -> PreReleasePath {
    prerelease_from(p, hand_path(wind, q0, w0, v0))
}

/// Table, pick-up and hold of `p` in front of the wind-up `w`, which ends at release (`w.q_release`).
pub fn prerelease_from(p: &PreReleaseParams, w: HandPath) -> PreReleasePath {
    let pi = core::f32::consts::PI;
    let q0 = w.q_release;
    let dt = w.dt;
    let steps = |t: f32| (t / dt).round() as usize;
    let (n_t, n_p, n_h) = (steps(p.table), steps(p.pickup), steps(p.hold));
    let mut hold = vec![HandSample { q: q0, w: V3::ZERO, a: V3::ZERO }; n_h];
    let mut q = w.samples[0].q;
    for k in (0..n_h).rev() {
        let t = k as f32 * dt;
        let s = (2.0 * pi * p.tremor_hz * t).sin();
        let r = p.tremor_axis * (p.tremor_rate * s);
        q = q.integrate(-r, dt);
        let a = p.tremor_dir * (p.tremor_accel * GRAVITY * s) + p.sway_dir * (p.sway * GRAVITY * (2.0 * pi * p.sway_hz * t).sin());
        hold[k] = HandSample { q, w: r, a };
    }
    let mut pick = vec![HandSample { q: q0, w: V3::ZERO, a: V3::ZERO }; n_p];
    for k in (0..n_p).rev() {
        let s = (pi * k as f32 / n_p as f32).sin();
        let r = p.pickup_axis * (p.pickup_rate * s);
        q = q.integrate(-r, dt);
        pick[k] = HandSample { q, w: r, a: V3::new(0.0, 0.0, p.pickup_lift * s) };
    }
    let mut samples = vec![HandSample { q, w: V3::ZERO, a: V3::ZERO }; n_t];
    samples.extend(pick);
    samples.extend(hold);
    let wind_start = samples.len();
    samples.extend(w.samples);
    PreReleasePath { samples, dt, q_release: q0, table_end: n_t, hold: n_t + n_p..n_t + n_p + n_h, wind_start }
}

/// How one pre-release run departs from the registered trigger T1 (all `None`/`false`: T1 itself).
#[derive(Clone, Copy, Debug, Default)]
pub struct PreReleaseRun {
    /// Replace the calibration's estimate so that the residual bias is exactly this (the 0.05 rad/s "spec" rows).
    pub residual: Option<V3>,
    /// A late trigger: the magnitude gate decides until this fraction of the wind-up, then held (bias as T1).
    pub late: Option<f32>,
    /// At entry, turn the estimate by a pure tilt of `.1` rad about horizontal axis `.0` (world frame).
    pub off: Option<(V3, f32)>,
    /// No accelerometer during the hold (the drift bound).
    pub hold_gyro_only: bool,
}

/// Estimator state and errors at release after a pre-release run.
#[derive(Clone, Copy, Debug)]
pub struct PreReleaseOutcome {
    pub est: Mahony,
    /// Angle between estimated and true "up" at release, rad.
    pub tilt_err: f32,
    /// Tilt error right after held-mode entry, rad (after any `off`); NaN if never entered.
    pub entry_err: f32,
    /// Gyro bias left after calibration (true bias minus the subtracted estimate); `None` if calibration was refused.
    pub residual: Option<V3>,
    /// Fraction of hold steps where the accelerometer was used.
    pub hold_admit: f32,
}

/// Run the onboard estimator and `HeldTrigger` through `path`. Raw gyro = rate + `imu.gyro_bias` (the true, uncalibrated
/// bias) + white noise `gyro_noise` from `Rng(gyro_seed)`; accelerometer = specific force + white noise from
/// `Rng(imu.accel_seed)`. The estimator starts at the true attitude with zero bias estimate.
pub fn prerelease_phase(
    path: &PreReleasePath,
    imu: &ImuParams,
    gyro_noise: f32,
    gyro_seed: u64,
    gains: MahonyGains,
    trigger: HeldTrigger,
    run: PreReleaseRun,
) -> PreReleaseOutcome {
    prerelease_impl(path, imu, gyro_noise, gyro_seed, gains, trigger, run, &mut [], &mut [], &mut [], None, &mut LhStats::default(), V3::ZERO)
}

/// A release detector run alongside the pre-release estimator (E9-sim-detect, session 08).
#[derive(Clone, Copy, Debug)]
pub struct DetectTrace {
    pub det: ReleaseDetector,
    /// Path index of the sample it fired on, if it fired before the end of the path.
    pub fired_at: Option<usize>,
    /// Longest armed sub-threshold run seen while not fired, samples.
    pub max_run: u32,
}

impl DetectTrace {
    pub fn new(p: DetectParams) -> Self {
        DetectTrace { det: ReleaseDetector::new(p), fired_at: None, max_run: 0 }
    }
}

/// As `prerelease_phase` (identical estimator and trigger), with each detector in `dets` fed the same accelerometer
/// sample and armed while the trigger is in held mode at the start of that sample, as firmware would.
#[allow(clippy::too_many_arguments)]
pub fn prerelease_detect(
    path: &PreReleasePath,
    imu: &ImuParams,
    gyro_noise: f32,
    gyro_seed: u64,
    gains: MahonyGains,
    trigger: HeldTrigger,
    run: PreReleaseRun,
    dets: &mut [DetectTrace],
) -> PreReleaseOutcome {
    prerelease_impl(path, imu, gyro_noise, gyro_seed, gains, trigger, run, dets, &mut [], &mut [], None, &mut LhStats::default(), V3::ZERO)
}

/// D2 (E9-sim-detect2, session 09) run alongside the pre-release estimator, as `DetectTrace` for D1.
#[derive(Clone, Copy, Debug)]
pub struct Detect2Trace {
    pub det: TorqueFreeDetector,
    pub fired_at: Option<usize>,
    pub max_run: u32,
}

impl Detect2Trace {
    pub fn new(mag: DetectParams, tq: TorqueParams) -> Self {
        Detect2Trace { det: TorqueFreeDetector::new(mag, tq), fired_at: None, max_run: 0 }
    }
}

/// As `prerelease_detect`, plus D2 detectors in `dets2`, fed the same accelerometer sample and the bias-corrected gyro
/// (raw minus the calibrated bias the trigger holds at the start of that sample: the gyro the estimator uses).
#[allow(clippy::too_many_arguments)]
pub fn prerelease_detect2(
    path: &PreReleasePath,
    imu: &ImuParams,
    gyro_noise: f32,
    gyro_seed: u64,
    gains: MahonyGains,
    trigger: HeldTrigger,
    run: PreReleaseRun,
    dets: &mut [DetectTrace],
    dets2: &mut [Detect2Trace],
) -> PreReleaseOutcome {
    prerelease_impl(path, imu, gyro_noise, gyro_seed, gains, trigger, run, dets, dets2, &mut [], None, &mut LhStats::default(), V3::ZERO)
}

/// D3 (E9-sim-detect3, session 10) run alongside the pre-release estimator, as `Detect2Trace` for D2.
#[derive(Clone, Copy, Debug)]
pub struct Detect3Trace {
    pub det: TorqueBandDetector,
    pub fired_at: Option<usize>,
    pub max_run: u32,
}

impl Detect3Trace {
    pub fn new(mag: DetectParams, tq: TorqueParams, k_tol: f32) -> Self {
        Detect3Trace { det: TorqueBandDetector::new(mag, tq, k_tol), fired_at: None, max_run: 0 }
    }
}

/// As `prerelease_detect2`, plus D3 detectors in `dets3`, fed the same samples and the same bias-corrected gyro as D2.
#[allow(clippy::too_many_arguments)]
pub fn prerelease_detect3(
    path: &PreReleasePath,
    imu: &ImuParams,
    gyro_noise: f32,
    gyro_seed: u64,
    gains: MahonyGains,
    trigger: HeldTrigger,
    run: PreReleaseRun,
    dets: &mut [DetectTrace],
    dets2: &mut [Detect2Trace],
    dets3: &mut [Detect3Trace],
) -> PreReleaseOutcome {
    prerelease_impl(path, imu, gyro_noise, gyro_seed, gains, trigger, run, dets, dets2, dets3, None, &mut LhStats::default(), V3::ZERO)
}

/// As `prerelease_detect3` (D1 in `dets`, D3 in `dets3`), plus Lighthouse yaw fixes from `lh` (E9-sim-lh, session 11).
/// Each station sweeps the receiver at `lh.p_hand` and the true attitude when k % period == offset, before the estimator
/// update of step k; the photodiodes in `lh.covered` are covered from `path.table_end` on. With both stations off and
/// `boot_heading` 0 it is `prerelease_detect3` exactly.
#[allow(clippy::too_many_arguments)]
pub fn prerelease_lh(
    path: &PreReleasePath,
    imu: &ImuParams,
    gyro_noise: f32,
    gyro_seed: u64,
    gains: MahonyGains,
    trigger: HeldTrigger,
    run: PreReleaseRun,
    dets: &mut [DetectTrace],
    dets3: &mut [Detect3Trace],
    lh: &LhPre,
) -> (PreReleaseOutcome, LhStats) {
    let mut st = LhStats::default();
    let o = prerelease_impl(path, imu, gyro_noise, gyro_seed, gains, trigger, run, dets, &mut [], dets3, Some(lh), &mut st, V3::ZERO);
    (o, st)
}

/// E9-sim-sens (session 14): `prerelease_lh` with `accel_bias` (body frame, m/s^2) added to every accelerometer reading,
/// the calibration window's included. With a zero bias it is `prerelease_lh` exactly.
#[allow(clippy::too_many_arguments)]
pub fn prerelease_lh_biased(
    path: &PreReleasePath,
    imu: &ImuParams,
    gyro_noise: f32,
    gyro_seed: u64,
    gains: MahonyGains,
    trigger: HeldTrigger,
    run: PreReleaseRun,
    dets: &mut [DetectTrace],
    dets3: &mut [Detect3Trace],
    lh: &LhPre,
    accel_bias: V3,
) -> (PreReleaseOutcome, LhStats) {
    let mut st = LhStats::default();
    let o = prerelease_impl(path, imu, gyro_noise, gyro_seed, gains, trigger, run, dets, &mut [], dets3, Some(lh), &mut st, accel_bias);
    (o, st)
}

#[allow(clippy::too_many_arguments)]
fn prerelease_impl(
    path: &PreReleasePath,
    imu: &ImuParams,
    gyro_noise: f32,
    gyro_seed: u64,
    gains: MahonyGains,
    trigger: HeldTrigger,
    run: PreReleaseRun,
    dets: &mut [DetectTrace],
    dets2: &mut [Detect2Trace],
    dets3: &mut [Detect3Trace],
    lh: Option<&LhPre>,
    lhs: &mut LhStats,
    accel_bias: V3,
) -> PreReleaseOutcome {
    use murmur_core::gyrocal::{CalOutcome, CalParams, GyroCal};
    let cp = CalParams::default();
    let true_bias = imu.gyro_bias;
    let cal_start = path.table_end.saturating_sub(cp.samples as usize);
    let late_at = run.late.map(|f| path.wind_start + (f * (path.samples.len() - path.wind_start) as f32) as usize);
    let q_boot = match lh {
        Some(l) if l.boot_heading != 0.0 => rot_z(l.boot_heading).hamilton(path.samples[0].q),
        _ => path.samples[0].q,
    };
    let mut m = Mahony::new(gains, q_boot);
    let mut lrng = Rng::new(lh.map_or(1, |l| l.lh.seed));
    let mut trig = trigger;
    let mut cal = GyroCal::new(cp);
    let mut grng = Rng::new(gyro_seed);
    let mut arng = Rng::new(imu.accel_seed);
    let up = V3::new(0.0, 0.0, 1.0);
    let (mut entry_err, mut entered, mut hold_used) = (f32::NAN, false, 0usize);
    for (k, x) in path.samples.iter().enumerate() {
        let raw = x.w + true_bias + V3::new(grng.gauss(), grng.gauss(), grng.gauss()) * gyro_noise;
        let accel = plus_bias(
            x.q.rotate_inv(x.a + V3::new(0.0, 0.0, GRAVITY)) + V3::new(arng.gauss(), arng.gauss(), arng.gauss()) * imu.accel_noise,
            accel_bias,
        );
        let held = trig.state() == PreRelease::Held;
        let gyro = raw - trig.gyro_bias();
        for d in dets.iter_mut() {
            if d.det.fired() {
                continue;
            }
            let fired = d.det.update(held, accel);
            d.max_run = d.max_run.max(d.det.run());
            if fired {
                d.fired_at = Some(k);
            }
        }
        for d in dets2.iter_mut() {
            if d.det.fired() {
                continue;
            }
            let fired = d.det.update(held, accel, gyro);
            d.max_run = d.max_run.max(d.det.run());
            if fired {
                d.fired_at = Some(k);
            }
        }
        for d in dets3.iter_mut() {
            if d.det.fired() {
                continue;
            }
            let fired = d.det.update(held, accel, gyro);
            d.max_run = d.max_run.max(d.det.run());
            if fired {
                d.fired_at = Some(k);
            }
        }
        if k >= cal_start && k < path.table_end {
            cal.push(raw, accel);
        }
        if let Some(l) = lh {
            for j in 0..2 {
                if l.lh.on[j] && k % l.lh.period == l.lh.offset[j] {
                    let covered = if k >= path.table_end { l.covered } else { [false; MAX_SENSORS] };
                    let sw = lh_sweep(&l.lh, j, l.p_hand, x.q, &covered, &mut lrng);
                    lhs.sweeps += 1;
                    if let Some(f) = lh_fit(&l.lh, j, &sw, m.q(), l.p_hand, Some(&mut lhs.rejects)) {
                        if k < path.table_end {
                            lhs.fixes_table += 1;
                            lhs.table_sd.push(f.sd);
                            let e = wrap(f.delta - heading_turn(m.q(), x.q)) as f64;
                            lhs.table_err2 += e * e;
                        } else {
                            lhs.fixes_held += 1;
                        }
                        fuse(&mut m, &f, &l.lh.fix);
                    }
                }
            }
        }
        let in_hold = path.hold.contains(&k);
        let admit = if run.hold_gyro_only && in_hold {
            false
        } else if late_at.is_some_and(|l| k < l) {
            m.accel_admitted(accel)
        } else {
            trig.admit(&m, accel)
        };
        let used = m.update_with(gyro, accel, path.dt, admit);
        if lh.is_some() {
            if k + 1 == path.table_end {
                lhs.heading_table_end = heading_turn(m.q(), x.q);
            }
            if k + 1 == path.hold.end {
                lhs.heading_hold_end = heading_turn(m.q(), x.q);
            }
        }
        if in_hold {
            hold_used += used as usize;
        }
        if k + 1 == path.table_end {
            let mut o = cal.outcome();
            if let (CalOutcome::Bias(_), Some(r)) = (o, run.residual) {
                o = CalOutcome::Bias(true_bias - r);
            }
            if trig.on_calibration(o, &mut m) {
                entered = true;
                if let Some((axis, e0)) = run.off {
                    m = Mahony::new(m.g, tilt_error(axis, e0).hamilton(m.q()));
                }
                let q_true = path.samples[(k + 1).min(path.samples.len() - 1)].q;
                entry_err = vec_angle(m.q().rotate_inv(up), q_true.rotate_inv(up));
            }
        }
    }
    PreReleaseOutcome {
        est: m,
        tilt_err: vec_angle(m.q().rotate_inv(up), path.q_release.rotate_inv(up)),
        entry_err,
        residual: if entered { Some(true_bias - trig.gyro_bias()) } else { None },
        hold_admit: if path.hold.is_empty() { 0.0 } else { hold_used as f32 / path.hold.len() as f32 },
    }
}

/// Diagnostic only (session 06, unregistered): the release state turned about world vertical so that its heading matches
/// the attitude estimate `est`. Attitude, velocity and position are rotated by the same twist; the body rate is
/// unchanged; the remaining estimate error is pure tilt. Returns the state and the heading error removed, rad.
/// Flying from it, with the estimator untouched, shows what a correct heading would have given.
pub fn heading_aligned(s: &State, est: Quat) -> (State, f32) {
    let d = est.hamilton(s.q.conj());
    let twist = Quat { w: d.w, x: 0.0, y: 0.0, z: d.z }.normalized();
    let angle = 2.0 * d.z.abs().atan2(d.w.abs());
    (State { p: twist.rotate(s.p), v: twist.rotate(s.v), q: twist.hamilton(s.q).normalized(), w: s.w, thrust: s.thrust }, angle)
}

// ---------------------------------------------------------------------------------------------------------
// E9-sim-detect (session 08): the release itself, handling with no release, and free flight before arming. Every
// motion parameter is PLACEHOLDER, registered in docs/EXPERIMENTS.md before this code.

/// The pre-release path with a release ramp: the contact force falls linearly to zero over `t_r` s, so the drone sags
/// (world acceleration -g k/n_r along z at ramp step k) with body rate w0. Built backward from (q0, w0, v0): the wind-up
/// ends at v0 + g dt (n_r - 1)/2 z, and the state after the last ramp step (contact end, true release) is the release
/// state. `t_r = 0` is `prerelease_path` exactly.
pub fn release_ramp_path(p: &PreReleaseParams, wind: &HandParams, t_r: f32, q0: Quat, w0: V3, v0: V3) -> PreReleasePath {
    let dt = hand_dt(wind);
    let n_r = (t_r / dt).round() as usize;
    if n_r == 0 {
        return prerelease_path(p, wind, q0, w0, v0);
    }
    let mut ramp = vec![HandSample { q: q0, w: w0, a: V3::ZERO }; n_r];
    let mut q = q0;
    for k in (0..n_r).rev() {
        q = q.integrate(-w0, dt);
        ramp[k] = HandSample { q, w: w0, a: V3::new(0.0, 0.0, -GRAVITY * k as f32 / n_r as f32) };
    }
    let v_wind = v0 + V3::new(0.0, 0.0, GRAVITY * dt * (n_r as f32 - 1.0) / 2.0);
    let mut path = prerelease_path(p, wind, q, w0, v_wind);
    path.samples.extend(ramp);
    path.q_release = q0;
    path
}

/// Append `n` forward-integrated samples starting at attitude `q`: step k has (rate, world acceleration) = `f(k, n)`.
/// Returns the attitude after the last appended step, which becomes `q_release` (no release: the end of the path).
pub fn append_forward(path: &mut PreReleasePath, mut q: Quat, n: usize, f: impl Fn(usize, usize) -> (V3, V3)) -> Quat {
    for k in 0..n {
        let (w, a) = f(k, n);
        path.samples.push(HandSample { q, w, a });
        q = q.integrate(w, path.dt);
    }
    path.q_release = q;
    q
}

/// Pump fake: the wind-up of a throw at (q0, w0, v0), then no release. The hand brakes the drone back to rest over
/// T_b = T_w (acceleration -(pi v0 / 2 T_b) sin(pi tau), rate w0 (1 - tau)), then holds it with the tremor of `p` for
/// `hold_after` s.
pub fn pump_fake_path(p: &PreReleaseParams, wind: &HandParams, q0: Quat, w0: V3, v0: V3, hold_after: f32) -> PreReleasePath {
    let pi = core::f32::consts::PI;
    let mut path = prerelease_path(p, wind, q0, w0, v0);
    let (dt, t_b) = (path.dt, wind.duration);
    let n_b = hand_steps(wind);
    let q = append_forward(&mut path, q0, n_b, |k, n| {
        let tau = k as f32 / n as f32;
        (w0 * (1.0 - tau), v0 * (-(pi / (2.0 * t_b)) * (pi * tau).sin()))
    });
    let n_h = (hold_after / dt).round() as usize;
    append_forward(&mut path, q, n_h, |k, _| {
        let s = (2.0 * pi * p.tremor_hz * k as f32 * dt).sin();
        (p.tremor_axis * (p.tremor_rate * s), p.tremor_dir * (p.tremor_accel * GRAVITY * s))
    });
    path
}

/// Table, pick-up and hold of `prerelease_path`, with the wind-up removed: the path ends where the wind-up would
/// have started (no release). `q_release` is that attitude.
pub fn hold_only_path(p: &PreReleaseParams, wind: &HandParams, q0: Quat, w0: V3, v0: V3) -> PreReleasePath {
    let mut path = prerelease_path(p, wind, q0, w0, v0);
    path.q_release = path.samples[path.wind_start].q;
    path.samples.truncate(path.wind_start);
    path
}

/// Set-down: `hold_only_path`, then a lowering of zero net velocity over `t_s` s (world acceleration
/// -a_d g sin(2 pi tau) along z, no rotation), then `still` s at rest.
#[allow(clippy::too_many_arguments)]
pub fn set_down_path(p: &PreReleaseParams, wind: &HandParams, q0: Quat, w0: V3, v0: V3, a_d: f32, t_s: f32, still: f32) -> PreReleasePath {
    let pi = core::f32::consts::PI;
    let mut path = hold_only_path(p, wind, q0, w0, v0);
    let q = path.q_release;
    let n_s = (t_s / path.dt).round() as usize;
    let q = append_forward(&mut path, q, n_s, |k, n| {
        (V3::ZERO, V3::new(0.0, 0.0, -a_d * GRAVITY * (2.0 * pi * k as f32 / n as f32).sin()))
    });
    let n_still = (still / path.dt).round() as usize;
    append_forward(&mut path, q, n_still, |_, _| (V3::ZERO, V3::ZERO));
    path
}

/// Free flight from release `s0` with the motors off (the sim's state before arming), feeding `d` (armed: held mode
/// lasts until release is detected). Accelerometer = specific force + white noise from `Rng(accel_seed)`, 1 kHz.
/// Returns the index k of the sample it fires on (latency (k + 1) ms), or `None` within `max_steps`.
pub fn detect_after_release(qp: &QuadParams, s0: &State, d: &mut DetectTrace, accel_noise: f32, accel_seed: u64, max_steps: usize) -> Option<usize> {
    const DT: f32 = 0.001;
    let mut s = State { p: s0.p, v: s0.v, q: s0.q, w: s0.w, thrust: s0.thrust };
    let mut arng = Rng::new(accel_seed);
    for k in 0..max_steps {
        let accel = specific_force(qp, &s, V3::ZERO) + V3::new(arng.gauss(), arng.gauss(), arng.gauss()) * accel_noise;
        if d.det.update(true, accel) {
            return Some(k);
        }
        plant_step(qp, &mut s, &[0.0; 4], V3::ZERO, DT);
    }
    None
}

// ---------------------------------------------------------------------------------------------------------
// E9-sim-detect2 (session 09): D2's gyro after release, the IMU lever arm, and a late spin-up. Every number is
// PLACEHOLDER, registered in docs/EXPERIMENTS.md before this code.

/// Free flight from release `s0` with the motors off (as `detect_after_release`), feeding `det(accel, gyro)` one 1 kHz
/// sample at a time until it returns true. Returns that sample's index k (latency (k + 1) ms), or `None` within
/// `max_steps`.
/// - Accelerometer: the specific force at the centre of mass, plus w' x r + w x (w x r) for an IMU at body offset `lever`
///   (`V3::ZERO`: at the centre of mass, `detect_after_release`'s stream exactly), plus white noise from
///   `Rng(accel_seed)`. With the motors off and no thrust, w' is the torque-free rate.
/// - Gyro: body rate + `gyro_bias` + white noise `gyro_noise` from `Rng(gyro_seed)`.
#[allow(clippy::too_many_arguments)]
pub fn free_flight_imu(
    qp: &QuadParams,
    s0: &State,
    accel_noise: f32,
    accel_seed: u64,
    lever: V3,
    gyro_bias: V3,
    gyro_noise: f32,
    gyro_seed: u64,
    max_steps: usize,
    det: impl FnMut(V3, V3) -> bool,
) -> Option<usize> {
    free_flight_imu_biased(qp, s0, accel_noise, accel_seed, lever, gyro_bias, gyro_noise, gyro_seed, max_steps, V3::ZERO, det)
}

/// E9-sim-sens (session 14): `free_flight_imu` with `accel_bias` (body frame, m/s^2) added to every accelerometer
/// reading. `qp` is the plant. With a zero bias it is `free_flight_imu` exactly.
#[allow(clippy::too_many_arguments)]
pub fn free_flight_imu_biased(
    qp: &QuadParams,
    s0: &State,
    accel_noise: f32,
    accel_seed: u64,
    lever: V3,
    gyro_bias: V3,
    gyro_noise: f32,
    gyro_seed: u64,
    max_steps: usize,
    accel_bias: V3,
    mut det: impl FnMut(V3, V3) -> bool,
) -> Option<usize> {
    const DT: f32 = 0.001;
    assert!(s0.thrust.iter().all(|&t| t == 0.0), "free_flight_imu: thrust at release must be zero");
    let mut s = State { p: s0.p, v: s0.v, q: s0.q, w: s0.w, thrust: s0.thrust };
    let mut arng = Rng::new(accel_seed);
    let mut grng = Rng::new(gyro_seed);
    for k in 0..max_steps {
        let wd = (torque_free_step(s.w, qp.af.inertia, DT) - s.w) * (1.0 / DT);
        let arm = wd.cross(lever) + s.w.cross(s.w.cross(lever));
        let accel = plus_bias(specific_force(qp, &s, V3::ZERO) + arm + V3::new(arng.gauss(), arng.gauss(), arng.gauss()) * accel_noise, accel_bias);
        let gyro = s.w + gyro_bias + V3::new(grng.gauss(), grng.gauss(), grng.gauss()) * gyro_noise;
        if det(accel, gyro) {
            return Some(k);
        }
        plant_step(qp, &mut s, &[0.0; 4], V3::ZERO, DT);
    }
    None
}

/// E9-sim-detect2's late spin-up (PLACEHOLDER): `prerelease_path`, but the wind-up's spin-up happens only in its last
/// `frac` of tau (rate 0 before 1 - frac, then linear to w0), plus the same wobble. The world acceleration, and so the
/// accelerometer magnitude, is unchanged; the path still lands on (q0, w0, v0).
pub fn late_spin_path(p: &PreReleaseParams, wind: &HandParams, q0: Quat, w0: V3, v0: V3, frac: f32) -> PreReleasePath {
    let pi = core::f32::consts::PI;
    let start = 1.0 - frac;
    let rate = |tau: f32| {
        let spin = if tau < start { V3::ZERO } else { w0 * ((tau - start) / frac) };
        spin + wind.wobble_axis * (wind.wobble * (pi * tau).sin())
    };
    prerelease_from(p, hand_path_rate(wind, q0, v0, rate))
}

// ---------------------------------------------------------------------------------------------------------
// E9-sim-lh (session 11, #29): the PLACEHOLDER Lighthouse measurement model and the level-table path. Every number is
// PLACEHOLDER, registered in docs/EXPERIMENTS.md before this code.

/// The Lighthouse measurement model (sim side) and the fit's parameters (firmware side, `fix`).
#[derive(Clone, Copy, Debug)]
pub struct LhSim {
    pub stations: [Station; 2],
    pub on: [bool; 2],
    pub rx: Receiver,
    /// True sweep-angle noise, rad (1 sd), drawn for every photodiode on every sweep, seen or not. PLACEHOLDER.
    pub sigma: f32,
    /// 1 ms steps between one station's sweeps, and each station's phase. PLACEHOLDER (50 Hz, offset 10 ms).
    pub period: usize,
    pub offset: [usize; 2],
    /// A photodiode sees a station within this angle of body +z, rad. PLACEHOLDER.
    pub sensor_fov: f32,
    /// Station field of view, half-angles (azimuth, elevation), rad. PLACEHOLDER.
    pub station_fov: (f32, f32),
    pub fix: FixParams,
    /// Seed of the angle-noise Rng.
    pub seed: u64,
    /// Which fit runs (before release and in flight). `placeholder()`: session 11's.
    pub rule: FitRule,
}

impl LhSim {
    /// The E9-sim-lh registration's model, seed 79 (the pre-release stream).
    pub fn placeholder() -> LhSim {
        let aim = V3::new(0.0, 0.0, 1.5);
        LhSim {
            stations: [Station::looking_at(V3::new(-1.5, -1.5, 3.0), aim), Station::looking_at(V3::new(1.5, 1.5, 3.0), aim)],
            on: [true, true],
            rx: Receiver::rectangle(0.030, 0.015),
            sigma: 5e-4,
            period: 20,
            offset: [0, 10],
            sensor_fov: 70f32.to_radians(),
            station_fov: (75f32.to_radians(), 55f32.to_radians()),
            fix: FixParams::default(),
            seed: 79,
            rule: FitRule::Session11,
        }
    }
}

/// The Lighthouse fit the sim runs (E9-sim-lh2, session 13, #30).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FitRule {
    /// Session 11's `yaw_fix` (E9-sim-lh), defects included: the control.
    Session11,
    /// Session 13's `yaw_fix_gated`: prior-point sd gate, failed-inverse and position gates.
    Gated,
}

/// One station's fix under `lh.rule`, from the fit's start `p0`. Under `FitRule::Gated`, a rejected sweep counts in
/// `rejects` by `Reject::index`.
pub fn lh_fit(lh: &LhSim, j: usize, sw: &Sweep, q_est: Quat, p0: V3, rejects: Option<&mut [u32; 6]>) -> Option<YawFix> {
    let st = &lh.stations[j];
    match lh.rule {
        FitRule::Session11 => yaw_fix(st, &lh.rx, sw, q_est, p0, &lh.fix),
        FitRule::Gated => match yaw_fix_gated(st, &lh.rx, sw, q_est, p0, &lh.fix) {
            Ok(f) => Some(f),
            Err(r) => {
                if let Some(c) = rejects {
                    c[r.index()] += 1;
                }
                None
            }
        },
    }
}

/// Lighthouse before release.
#[derive(Clone, Copy, Debug)]
pub struct LhPre {
    pub lh: LhSim,
    /// Receiver position for the whole pre-release (table and hand), world, m. PLACEHOLDER.
    pub p_hand: V3,
    /// Photodiodes the hand covers, from `table_end` to the end of the path.
    pub covered: [bool; MAX_SENSORS],
    /// The estimate boots turned by this about world vertical from the true attitude, rad (0: as sessions 06-10).
    pub boot_heading: f32,
}

/// Lighthouse counts from one pre-release run.
#[derive(Clone, Debug, Default)]
pub struct LhStats {
    pub sweeps: u32,
    pub fixes_table: u32,
    pub fixes_held: u32,
    /// Table fixes: predicted sd of each, and the sum of (delta - true turn)^2.
    pub table_sd: Vec<f32>,
    pub table_err2: f64,
    /// E9-sim-lh2: sweeps `yaw_fix_gated` rejected, by `Reject::index` (0 under session 11's fit).
    pub rejects: [u32; 6],
    /// Signed heading error (`heading_turn`) after the last table step and after the last hold step, rad.
    pub heading_table_end: f32,
    pub heading_hold_end: f32,
}

fn rot_z(a: f32) -> Quat {
    Quat { w: (0.5 * a).cos(), x: 0.0, y: 0.0, z: (0.5 * a).sin() }
}

/// The turn about world vertical that carries `est` toward `truth` (truth ~ R_z(turn) est), signed, rad: the twist part
/// of truth est^-1. Its magnitude is `heading_aligned`'s angle.
pub fn heading_turn(est: Quat, truth: Quat) -> f32 {
    let d = truth.hamilton(est.conj());
    let t = Quat { w: d.w, x: 0.0, y: 0.0, z: d.z }.normalized();
    wrap(2.0 * t.z.atan2(t.w))
}

/// One sweep by station `j` of the receiver at true position `p` and attitude `q`. A photodiode is seen when it is not
/// `covered`, the station is within `sensor_fov` of body +z, and it is inside the station's field of view. Noise from
/// `rng`: two draws per photodiode, seen or not.
pub fn lh_sweep(lh: &LhSim, j: usize, p: V3, q: Quat, covered: &[bool; MAX_SENSORS], rng: &mut Rng) -> Sweep {
    let st = &lh.stations[j];
    let normal = q.rotate(V3::new(0.0, 0.0, 1.0));
    let cos_fov = lh.sensor_fov.cos();
    let mut sw = Sweep { angles: [(0.0, 0.0); MAX_SENSORS], seen: [false; MAX_SENSORS] };
    let n = lh.rx.n.min(MAX_SENSORS);
    for (i, (&a, &cov)) in lh.rx.sensors[..n].iter().zip(&covered[..n]).enumerate() {
        let (na, ne) = (rng.gauss() * lh.sigma, rng.gauss() * lh.sigma);
        let w = p + q.rotate(a);
        let l = st.local(w);
        let (az, el) = st.angles(w);
        let in_view = l.z > 0.0 && az.abs() <= lh.station_fov.0 && el.abs() <= lh.station_fov.1;
        sw.seen[i] = !cov && normal.dot((st.origin - w).normalized()) >= cos_fov && in_view;
        sw.angles[i] = (az + na, el + ne);
    }
    sw
}

/// `release_ramp_path` with a level table (E9-sim-lh). The old table attitude q_t (the start of the pick-up) is S L, with
/// L level (same heading) and S the shortest turn from world up to q_t's body z. The table sits at L; a turn of `t_turn`
/// s about the fixed body axis L^-1(S's axis), half-sine rate profile, no acceleration, takes it to q_t; the pick-up on is
/// the ramp path unchanged. Built backward from q_t like the other phases, so the table is level to integration error.
#[allow(clippy::too_many_arguments)]
pub fn level_table_path(p: &PreReleaseParams, wind: &HandParams, t_r: f32, t_turn: f32, q0: Quat, w0: V3, v0: V3) -> PreReleasePath {
    let pi = core::f32::consts::PI;
    let base = release_ramp_path(p, wind, t_r, q0, w0, v0);
    let dt = base.dt;
    let q_t = base.samples[base.table_end].q;
    let up = V3::new(0.0, 0.0, 1.0);
    let zb = q_t.rotate(up);
    let ax = up.cross(zb);
    let s_axis = if ax.norm() > 1e-6 { ax.normalized() } else { V3::new(1.0, 0.0, 0.0) };
    let theta = zb.z.clamp(-1.0, 1.0).acos();
    let (sh, ch) = ((0.5 * theta).sin(), (0.5 * theta).cos());
    let l = Quat { w: ch, x: s_axis.x * sh, y: s_axis.y * sh, z: s_axis.z * sh }.conj().hamilton(q_t);
    let a_b = l.rotate_inv(s_axis);
    let n = (t_turn / dt).round() as usize;
    let mut turn = vec![HandSample { q: q_t, w: V3::ZERO, a: V3::ZERO }; n];
    let mut q = q_t;
    for k in (0..n).rev() {
        let r = a_b * (theta * pi / (2.0 * t_turn) * (pi * k as f32 / n as f32).sin());
        q = q.integrate(-r, dt);
        turn[k] = HandSample { q, w: r, a: V3::ZERO };
    }
    let mut samples = vec![HandSample { q, w: V3::ZERO, a: V3::ZERO }; base.table_end];
    samples.extend(turn);
    samples.extend_from_slice(&base.samples[base.table_end..]);
    PreReleasePath {
        samples,
        dt,
        q_release: base.q_release,
        table_end: base.table_end,
        hold: base.hold.start + n..base.hold.end + n,
        wind_start: base.wind_start + n,
    }
}

// ---------------------------------------------------------------------------------------------------------
// E2-sim (session 16): the position estimator in the loop. Registered in docs/EXPERIMENTS.md before this code. Every
// number is PLACEHOLDER.

/// How `simulate_pos` runs the position estimator.
#[derive(Clone, Copy, Debug)]
pub struct PosRun {
    pub params: PosEstParams,
    /// The estimate's start, world, m. Velocity starts at 0.
    pub p0: V3,
    /// The firmware's station poses, used by the yaw fit and the position update; the sim sweeps with `lh.stations`.
    pub fw_stations: [Station; 2],
    /// Closed loop: the controller flies on the estimate. Open loop: on the true position and velocity.
    pub feedback: bool,
    /// C1 only: start the yaw fit at the true position, as `simulate_split` does, instead of at the estimate.
    pub fit_start_truth: bool,
    /// Both stations off over [t0, t1) s. Their sweeps are still drawn, so the noise streams stay aligned.
    pub outage: Option<(f32, f32)>,
}

impl PosRun {
    /// The registration's estimator, started at `p0`, the firmware's stations equal to the sim's.
    pub fn nominal(lh: &LhSim, p0: V3, feedback: bool) -> PosRun {
        let params = PosEstParams { sigma: lh.fix.sigma, ..PosEstParams::default() };
        PosRun { params, p0, fw_stations: lh.stations, feedback, fit_start_truth: false, outage: None }
    }
}

/// The truth and the estimate, at the instants of `Report::trace`.
#[derive(Clone, Copy, Debug)]
pub struct PosSample {
    pub t: f32,
    pub p: V3,
    pub v: V3,
    pub p_hat: V3,
    pub v_hat: V3,
}

/// What `simulate_pos` records about the position estimate.
#[derive(Clone, Debug, Default)]
pub struct PosTrace {
    pub samples: Vec<PosSample>,
    /// Sweeps from stations that were on, outside an outage; of those, sweeps that saw at least 3 photodiodes.
    pub sweeps: u32,
    pub sweeps_seen3: u32,
    /// Scalar updates applied and skipped.
    pub used: u32,
    pub skipped: u32,
    /// Yaw-fit rejections by `Reject::index`.
    pub rejects: [u32; 6],
}

/// One position update, as the controller saw it (E1-sim-land2's diagnostic, session 29; `simulate_out_rec`).
#[derive(Clone, Copy, Debug)]
pub struct CtrlSample {
    pub t: f32,
    pub p_fb: V3,
    pub v_fb: V3,
    /// The setpoints the controller got (the Lander's in Land).
    pub sp: V3,
    pub vsp: V3,
    /// The commanded collective thrust over m g.
    pub thrust_ratio: f32,
    /// The integrator after this update.
    pub integ: V3,
    /// The body z axis in the world frame, from the attitude the controller flew on.
    pub zb: V3,
}

impl PosTrace {
    fn window(&self, t0: f32, t1: f32) -> impl Iterator<Item = &PosSample> {
        self.samples.iter().filter(move |s| s.t >= t0 && s.t < t1)
    }
    /// sqrt(mean |p_hat - p|^2) over [t0, t1), m. NaN if the window is empty or any sample is NaN.
    pub fn rms_err(&self, t0: f32, t1: f32) -> f32 {
        let (mut s, mut n) = (0.0f64, 0u32);
        for x in self.window(t0, t1) {
            let e = x.p_hat - x.p;
            s += e.dot(e) as f64;
            n += 1;
        }
        if n == 0 { f32::NAN } else { (s / n as f64).sqrt() as f32 }
    }
    /// Largest |p_hat - p| over [t0, t1), m. NaN if the window is empty or any sample is NaN.
    pub fn max_err(&self, t0: f32, t1: f32) -> f32 {
        let mut m: Option<f32> = None;
        for x in self.window(t0, t1) {
            let e = (x.p_hat - x.p).norm();
            m = Some(if e.is_nan() || m.is_some_and(f32::is_nan) { f32::NAN } else { m.map_or(e, |m| m.max(e)) });
        }
        m.unwrap_or(f32::NAN)
    }
    /// |p_hat - p| at the first sample with t >= `t`, m; NaN if there is none.
    pub fn err_at(&self, t: f32) -> f32 {
        self.samples.iter().find(|s| s.t >= t).map_or(f32::NAN, |s| (s.p_hat - s.p).norm())
    }
    /// The first sample time >= `t` from which |p_hat - p| stays below `tol` to the end of the run, s; NaN if never.
    pub fn settled_after(&self, t: f32, tol: f32) -> f32 {
        let mut since = f32::NAN;
        for s in self.samples.iter().filter(|s| s.t >= t) {
            let ok = (s.p_hat - s.p).norm() < tol; // false for NaN
            if !ok {
                since = f32::NAN;
            } else if since.is_nan() {
                since = s.t;
            }
        }
        since
    }
    /// Mean true speed over [t0, t1), m/s.
    pub fn mean_speed(&self, t0: f32, t1: f32) -> f32 {
        let (mut s, mut n) = (0.0f64, 0u32);
        for x in self.window(t0, t1) {
            s += x.v.norm() as f64;
            n += 1;
        }
        if n == 0 { f32::NAN } else { (s / n as f64) as f32 }
    }
}

/// E2-sim (session 16): `simulate_split` with `Attitude::EstimatedFromStateLh` (dropout 0), plant = model, no
/// accelerometer bias, default position gains, no throw (arm delay 0), plus the `murmur-core` position estimator. Each
/// sweep goes to the yaw fit (started at the estimate, unless `fit_start_truth`) and then to the position update, both
/// with the firmware's stations `pr.fw_stations`. The estimator predicts on every accelerometer reading with the
/// attitude estimate of that step. With `pr.feedback` the 100 Hz position controller gets (p_hat, v_hat) instead of the
/// truth. Open loop with `fit_start_truth` and the sim's stations, the trajectory is `simulate_split`'s bit for bit (C1).
#[allow(clippy::too_many_arguments)]
pub fn simulate_pos(
    qp: &QuadParams,
    sc: &Scenario,
    s0: State,
    imu: ImuParams,
    policy: ThrowAccelPolicy,
    start: Mahony,
    lh: LhSim,
    pr: &PosRun,
) -> (Report, EstStats, PosTrace) {
    simulate_pos_faults(qp, sc, s0, imu, policy, start, lh, pr, Faults::default())
}

/// `simulate_pos` with the sim-only fault injection and switches (E1-sim-land2, #77, session 28; registered in
/// docs/EXPERIMENTS.md before this code). `Faults::default()` is `simulate_pos`.
#[allow(clippy::too_many_arguments)]
pub fn simulate_pos_faults(
    qp: &QuadParams,
    sc: &Scenario,
    s0: State,
    imu: ImuParams,
    policy: ThrowAccelPolicy,
    start: Mahony,
    lh: LhSim,
    pr: &PosRun,
    faults: Faults,
) -> (Report, EstStats, PosTrace) {
    const DT: f32 = 0.001;
    let mut s = s0;
    let mut pos = PositionController::new(PositionGains::default());
    let att = AttitudeController { kq: 15.0, max_rate: 12.0 };
    let mut rate = RateController::new(V3::new(25.0, 25.0, 12.0), V3::new(20.0, 20.0, 5.0));
    let mut rng = Rng::new(sc.seed);
    let mut m = start;
    let mut arng = Rng::new(imu.accel_seed);
    let mut lrng = Rng::new(lh.seed);
    let lh_fw = LhSim { stations: pr.fw_stations, ..lh };
    let mut pe = PosEstimator::new(pr.params, pr.p0, V3::ZERO);
    let mut target = AttitudeTarget { q_des: Quat::IDENTITY, thrust: qp.af.mass * GRAVITY };
    let mut last_sat = false;
    let mut trace = Vec::new();
    let mut pt = PosTrace::default();
    let steps = (sc.duration / DT) as usize;
    let mut killed = false;
    let mut guard = Guard::new(faults);
    let mut stats = EstStats::default();
    let (mut win_n, mut bad_n) = (0u32, 0u32);
    for k in 0..steps {
        let t = k as f32 * DT;
        faults.apply_knock(t, DT, &mut s, Some(&mut m));
        let p_des = (sc.setpoint)(t);
        let gyro_noise = V3::new(rng.gauss(), rng.gauss(), rng.gauss()) * sc.gyro_noise;
        let out = pr.outage.is_some_and(|(a, b)| t >= a && t < b);
        for j in 0..2 {
            if lh.on[j] && k % lh.period == lh.offset[j] {
                let sw = lh_sweep(&lh, j, s.p, s.q, &[false; MAX_SENSORS], &mut lrng);
                if out {
                    continue;
                }
                pt.sweeps += 1;
                if sw.seen.iter().filter(|x| **x).count() >= 3 {
                    pt.sweeps_seen3 += 1;
                }
                let p_fit = if pr.fit_start_truth { s.p } else { pe.p() };
                if let Some(f) = lh_fit(&lh_fw, j, &sw, m.q(), p_fit, Some(&mut pt.rejects)) {
                    fuse(&mut m, &f, &lh.fix);
                    stats.lh_fixes += 1;
                }
                let u = pe.update_sweep(&lh_fw.stations[j], &lh.rx, &sw, m.q());
                pt.used += u.used;
                pt.skipped += u.skipped;
            }
        }
        let gyro = s.w + imu.gyro_bias + gyro_noise;
        let an = V3::new(arng.gauss(), arng.gauss(), arng.gauss()) * imu.accel_noise;
        let accel = faults.accel(qp, &s, (sc.disturbance)(t)) + an;
        let up_true = s.q.rotate_inv(V3::new(0.0, 0.0, 1.0));
        let q_k = m.q();
        let admit = policy.admit(&m, accel, None);
        let used = m.update_with(gyro, accel, DT, admit);
        if t < 1.0 {
            win_n += 1;
            stats.peak_err_recovery = stats.peak_err_recovery.max(quat_angle(m.q(), s.q));
            if used && vec_angle(accel, up_true) > 0.1 {
                bad_n += 1;
            }
        }
        let (q_fb, rate_fb) = (m.q(), m.rate(gyro));
        if k % 10 == 0 {
            let (p_fb, v_fb) = if pr.feedback { (pe.p(), pe.v()) } else { (s.p, s.v) };
            let (sp, vsp) = guard.setpoint(t, p_fb, v_fb, p_des, 0.01);
            target = pos.update(&qp.af, p_fb, v_fb, q_fb, sp, vsp, sc.yaw, 0.01);
            guard.commanded(target.thrust / (qp.af.mass * GRAVITY));
        }
        let action = guard.step(t, q_fb.tilt(), 0.0, false, &mut stats.failsafe);
        let cmd = if guard.motors_off() {
            killed |= action == Action::Kill;
            [0.0; 4]
        } else {
            let wc = att.update(q_fb, target.q_des);
            let tq = rate.update(&qp.af, wc, rate_fb, DT, last_sat);
            let mx = mix(&qp.geom, target.thrust, tq);
            last_sat = mx.saturated;
            mx.thrust
        };
        let cmd = cmd.map(|c| c.min(qp.geom.max_thrust));
        plant_step(qp, &mut s, &cmd, (sc.disturbance)(t), DT);
        guard.observe(t, &s, &cmd);
        pe.predict(accel, q_k, DT);
        if k % 10 == 0 {
            trace.push(Sample { t, p: s.p, p_des, tilt: s.q.tilt(), sat: last_sat });
            pt.samples.push(PosSample { t, p: s.p, v: s.v, p_hat: pe.p(), v_hat: pe.v() });
        }
    }
    stats.err_end = quat_angle(m.q(), s.q);
    stats.tilt_err_end = vec_angle(m.q().rotate_inv(V3::new(0.0, 0.0, 1.0)), s.q.rotate_inv(V3::new(0.0, 0.0, 1.0)));
    stats.bad_admit_frac = if win_n > 0 { bad_n as f32 / win_n as f32 } else { 0.0 };
    stats.heading_err_end = heading_aligned(&s, m.q()).1;
    stats.land = guard.log;
    (Report { trace, killed }, stats, pt)
}

/// E2-sim's scenario H setpoint: E1's hover.
pub fn e2_hover(_t: f32) -> V3 {
    V3::new(0.0, 0.0, 1.0)
}

/// E2-sim's scenario C setpoint: a 0.7 m circle at 2 rad/s, 1 m up (the drone lags inside it).
pub fn e2_circle(t: f32) -> V3 {
    V3::new(0.7 * (2.0 * t).cos(), 0.7 * (2.0 * t).sin(), 1.0)
}

/// E2-sim's start: on the ground at the origin, at rest, level, motors off.
pub fn e2_start() -> State {
    State { p: V3::ZERO, v: V3::ZERO, q: Quat::IDENTITY, w: V3::ZERO, thrust: [0.0; 4] }
}

/// E2-sim's start error of the position estimate, m: p_hat starts at the truth plus this.
pub const E2_P0_ERR: V3 = V3::new(0.2, -0.3, 0.1);

/// E2-sim's case for seed index `i` (the registration's rows use i = 0-19): the 20 s scenario on `setpoint` (gyro seed
/// 1600 + i), the IMU (accelerometer seed 1700 + i), the Mahony start, and the Lighthouse model with the gated fit
/// (seed 1800 + i). Every number PLACEHOLDER.
pub fn e2_case(setpoint: fn(f32) -> V3, i: u64) -> (Scenario, ImuParams, Mahony, LhSim) {
    fn none(_t: f32) -> V3 {
        V3::ZERO
    }
    let sc = Scenario { duration: 20.0, setpoint, yaw: 0.0, disturbance: none, gyro_noise: 0.05, seed: 1600 + i };
    let imu = ImuParams { gyro_bias: V3::ZERO, accel_noise: 0.05, accel_seed: 1700 + i };
    let start = Mahony::new(MahonyGains::default(), Quat::IDENTITY);
    let lh = LhSim { seed: 1800 + i, rule: FitRule::Gated, ..LhSim::placeholder() };
    (sc, imu, start, lh)
}

// ---------------------------------------------------------------------------------------------------------
// E2-sim-out (session 19, #46): position through a Lighthouse outage. Registered in docs/EXPERIMENTS.md (commit 8059205)
// before this code. Every number is PLACEHOLDER.

/// Which position estimator `simulate_out` and `pre_out` run, in which attitude mode. Kept `Copy` (runs copy the start
/// state), so the 11-state variant is not boxed.
#[derive(Clone, Copy, Debug)]
#[allow(clippy::large_enum_variant)]
pub enum OutState {
    /// E2-sim's 6-state filter; Mahony's accelerometer under the magnitude gate (throw policy in the throw window).
    E2(PosEstimator),
    /// The 8-state filter with tilt, reset into the attitude estimate after each sweep; Mahony's accelerometer off
    /// outside the throw window.
    Tilt(TiltPosEstimator),
    /// DIAGNOSTIC (session 19, not registered; written after the E2-sim-out result, 945f28f): E2-sim's 6-state filter
    /// with Mahony's accelerometer off outside the throw window, as in tilt mode, and no tilt correction. It separates
    /// turning the accelerometer off from correcting the tilt.
    E2AccelOff(PosEstimator),
    /// E2-sim-bias (session 20, #53): the 11-state filter with tilt and gyro-bias error, both reset into the attitude
    /// estimator after each sweep; Mahony's accelerometer off outside the throw window, as in tilt mode.
    Bias(BiasPosEstimator),
}

impl OutState {
    /// E2-sim's start: at `p0`, velocity 0.
    pub fn e2(params: PosEstParams, p0: V3) -> OutState {
        OutState::E2(PosEstimator::new(params, p0, V3::ZERO))
    }
    pub fn tilt(params: TiltPosParams, p0: V3) -> OutState {
        OutState::Tilt(TiltPosEstimator::new(params, p0, V3::ZERO))
    }
    pub fn bias(params: BiasPosParams, p0: V3) -> OutState {
        OutState::Bias(BiasPosEstimator::new(params, p0, V3::ZERO))
    }
    pub fn p(&self) -> V3 {
        match self {
            OutState::E2(e) | OutState::E2AccelOff(e) => e.p(),
            OutState::Tilt(e) => e.p(),
            OutState::Bias(e) => e.p(),
        }
    }
    pub fn v(&self) -> V3 {
        match self {
            OutState::E2(e) | OutState::E2AccelOff(e) => e.v(),
            OutState::Tilt(e) => e.v(),
            OutState::Bias(e) => e.v(),
        }
    }
    /// The white-acceleration process noise q_a in force, m^2/s^3.
    pub fn qa(&self) -> f32 {
        match self {
            OutState::E2(e) | OutState::E2AccelOff(e) => e.g.accel_psd,
            OutState::Tilt(e) => e.g.accel_psd,
            OutState::Bias(e) => e.g.accel_psd,
        }
    }
    /// Set q_a from now on (E2-sim-qa, session 23, #58): only the process noise added after this changes.
    pub fn set_qa(&mut self, q: f32) {
        match self {
            OutState::E2(e) | OutState::E2AccelOff(e) => e.g.accel_psd = q,
            OutState::Tilt(e) => e.g.accel_psd = q,
            OutState::Bias(e) => e.g.accel_psd = q,
        }
    }
    /// E2-sim-bias-lo (session 24, #55): bias mode's own x-y gyro-bias sd, sqrt(P_bx + P_by), rad/s (the db block of
    /// the covariance, body frame, indices 8 and 9). NaN in the other modes, which have no bias states.
    pub fn bias_sd_xy(&self) -> f32 {
        match self {
            OutState::Bias(e) => {
                let p = e.cov();
                (p[8][8] + p[9][9]).sqrt()
            }
            _ => f32::NAN,
        }
    }
    /// Mahony's accelerometer is off outside the throw window (tilt mode, bias mode and the diagnostic).
    pub fn accel_off(&self) -> bool {
        matches!(self, OutState::Tilt(_) | OutState::E2AccelOff(_) | OutState::Bias(_))
    }
    fn predict(&mut self, accel: V3, q: Quat, dt: f32) {
        match self {
            OutState::E2(e) | OutState::E2AccelOff(e) => e.predict(accel, q, dt),
            OutState::Tilt(e) => e.predict(accel, q, dt),
            OutState::Bias(e) => e.predict(accel, q, dt),
        }
    }
    /// One station's sweep at the attitude estimate `m`; in tilt mode, then the reset of the tilt correction into `m`; in
    /// bias mode, of the tilt correction and the bias error.
    fn sweep(&mut self, st: &Station, rx: &Receiver, sw: &Sweep, m: &mut Mahony) -> SweepUpdate {
        match self {
            OutState::E2(e) | OutState::E2AccelOff(e) => e.update_sweep(st, rx, sw, m.q()),
            OutState::Tilt(e) => {
                let u = e.update_sweep(st, rx, sw, m.q());
                m.rotate_world(e.take_tilt());
                u
            }
            OutState::Bias(e) => {
                let u = e.update_sweep(st, rx, sw, m.q());
                m.rotate_world(e.take_tilt());
                m.add_bias(e.take_bias());
                u
            }
        }
    }
}

/// How `simulate_out` runs (E2-sim-out). With `OutState::E2`, no throw and no dropout it is `simulate_pos` (C1); with
/// `OutState::E2`, a throw, open loop and `fit_start_truth` it is `simulate_split` with `Attitude::EstimatedFromStateLh` (C4).
#[derive(Clone, Copy, Debug)]
pub struct OutRun {
    /// The estimator at the start: fresh for H and C, the pre-release's at release for a throw.
    pub est: OutState,
    /// The firmware's station poses (yaw fit and position update); the sim sweeps with `lh.stations`.
    pub fw_stations: [Station; 2],
    /// Closed loop: the position controller flies on (p_hat, v_hat). Open loop: on the truth.
    pub feedback: bool,
    /// Start the yaw fit at the true position instead of the estimate (C1, C4).
    pub fit_start_truth: bool,
    /// Both stations off over [t0, t1) s. Their sweeps are still drawn, so the noise streams stay aligned.
    pub outage: Option<(f32, f32)>,
    /// Throw: motors off until `arm_delay`, throw-mode policy and tilt kill for 2 s after it.
    pub throw_mode: bool,
    pub arm_delay: f32,
    /// No sweep is drawn before this time, s (E9-sim-lh's tumble dropout after release; 0 for H and C).
    pub dropout: f32,
}

impl OutRun {
    /// H and C: fresh estimator `est`, firmware stations = the sim's, no throw.
    pub fn scenario(lh: &LhSim, est: OutState, feedback: bool, outage: Option<(f32, f32)>) -> OutRun {
        OutRun { est, fw_stations: lh.stations, feedback, fit_start_truth: false, outage, throw_mode: false, arm_delay: 0.0, dropout: 0.0 }
    }
}

/// What `simulate_out` records beyond `PosTrace`: the attitude estimate's tilt and heading error at each trace instant, rad;
/// and (E2-sim-bias) Mahony's gyro-bias estimate there, rad/s, body frame.
#[derive(Clone, Debug, Default)]
pub struct OutTrace {
    pub tilt_err: Vec<f32>,
    pub head_err: Vec<f32>,
    pub bias: Vec<V3>,
    /// E2-sim-bias-lo (session 24, #55): `OutState::bias_sd_xy` at each trace instant, rad/s (NaN outside bias mode).
    pub bias_sd: Vec<f32>,
    /// E2-sim-qa (session 23): with a q_a schedule in a throw, the time after arming at which q_a went back to low, s;
    /// `None` if it did not, or with no schedule.
    pub qa_switch: Option<f32>,
}

/// E2-sim-out's flight loop: `simulate_pos` generalized to a throw (`OutRun::throw_mode`) and to the tilt filter. In tilt
/// mode, Mahony uses the accelerometer only inside the throw window (the throw policy) and the filter's tilt correction
/// is applied after every sweep.
#[allow(clippy::too_many_arguments)]
pub fn simulate_out(
    qp: &QuadParams,
    sc: &Scenario,
    s0: State,
    imu: ImuParams,
    policy: ThrowAccelPolicy,
    start: Mahony,
    lh: LhSim,
    r: &OutRun,
) -> (Report, EstStats, PosTrace, OutTrace) {
    simulate_out_fb(qp, sc, s0, imu, policy, start, lh, r, None)
}

/// `simulate_out` with a feedback offset (E9-sim-pos, session 21, #52; controls only): the position controller is fed its
/// position (the estimate, or the truth in open loop) plus `fb_offset`. The estimator, the yaw fit and the trace are not
/// changed. `None` is `simulate_out`.
#[allow(clippy::too_many_arguments)]
pub fn simulate_out_fb(
    qp: &QuadParams,
    sc: &Scenario,
    s0: State,
    imu: ImuParams,
    policy: ThrowAccelPolicy,
    start: Mahony,
    lh: LhSim,
    r: &OutRun,
    fb_offset: Option<V3>,
) -> (Report, EstStats, PosTrace, OutTrace) {
    simulate_out_qa(qp, sc, s0, imu, policy, start, lh, r, fb_offset, None)
}

/// `simulate_out_fb` with a q_a schedule (E2-sim-qa's S, session 23, #58; registered in docs/EXPERIMENTS.md, 4cc2241,
/// before this code). In a throw (`OutRun::throw_mode`), at each position-controller update the filter's q_a is set to
/// `QaPhase::update`'s value, from release on. Outside throws the schedule does nothing, and the filter keeps the q_a
/// it was built with. `None` is `simulate_out_fb`.
#[allow(clippy::too_many_arguments)]
pub fn simulate_out_qa(
    qp: &QuadParams,
    sc: &Scenario,
    s0: State,
    imu: ImuParams,
    policy: ThrowAccelPolicy,
    start: Mahony,
    lh: LhSim,
    r: &OutRun,
    fb_offset: Option<V3>,
    sched: Option<QaSchedule>,
) -> (Report, EstStats, PosTrace, OutTrace) {
    simulate_out_faults(qp, sc, s0, imu, policy, start, lh, r, fb_offset, sched, Faults::default())
}

/// `simulate_out_qa` with the sim-only fault injection (E1-sim-land, #71, session 26; registered in docs/EXPERIMENTS.md
/// before this code). `Faults::default()` is `simulate_out_qa`.
#[allow(clippy::too_many_arguments)]
pub fn simulate_out_faults(
    qp: &QuadParams,
    sc: &Scenario,
    s0: State,
    imu: ImuParams,
    policy: ThrowAccelPolicy,
    start: Mahony,
    lh: LhSim,
    r: &OutRun,
    fb_offset: Option<V3>,
    sched: Option<QaSchedule>,
    faults: Faults,
) -> (Report, EstStats, PosTrace, OutTrace) {
    simulate_out_rec(qp, sc, s0, imu, policy, start, lh, r, fb_offset, sched, faults, None)
}

/// `simulate_out_faults`, also recording the height controller at every position update into `rec` when given
/// (E1-sim-land2's diagnostic, session 29). Recording changes nothing that flies, and nothing it returns.
#[allow(clippy::too_many_arguments)]
pub fn simulate_out_rec(
    qp: &QuadParams,
    sc: &Scenario,
    s0: State,
    imu: ImuParams,
    policy: ThrowAccelPolicy,
    start: Mahony,
    lh: LhSim,
    r: &OutRun,
    fb_offset: Option<V3>,
    sched: Option<QaSchedule>,
    faults: Faults,
    rec: Option<&mut Vec<CtrlSample>>,
) -> (Report, EstStats, PosTrace, OutTrace) {
    simulate_out_split(qp, qp, PositionGains::default(), sc, s0, imu, policy, start, lh, r, fb_offset, sched, faults, rec)
}

/// `simulate_out_rec` with the plant (dynamics, forces, motor limit) apart from the firmware's model (controllers,
/// mixer, the thrust ratio the Lander reads), as `simulate_split_faults` splits them, and the position gains as a
/// parameter (E9-sim-izone2's Land rows at the mass variants, session 32, #37). `simulate_out_rec` is
/// `simulate_out_split(qp, qp, PositionGains::default(), ..)`.
#[allow(clippy::too_many_arguments)]
pub fn simulate_out_split(
    plant: &QuadParams,
    model: &QuadParams,
    pos_gains: PositionGains,
    sc: &Scenario,
    s0: State,
    imu: ImuParams,
    policy: ThrowAccelPolicy,
    start: Mahony,
    lh: LhSim,
    r: &OutRun,
    fb_offset: Option<V3>,
    sched: Option<QaSchedule>,
    faults: Faults,
    mut rec: Option<&mut Vec<CtrlSample>>,
) -> (Report, EstStats, PosTrace, OutTrace) {
    const DT: f32 = 0.001;
    let mut phase = sched.filter(|_| r.throw_mode).map(QaPhase::new);
    let mut s = s0;
    let mut pos = PositionController::new(pos_gains);
    let att = AttitudeController { kq: 15.0, max_rate: 12.0 };
    let mut rate = RateController::new(V3::new(25.0, 25.0, 12.0), V3::new(20.0, 20.0, 5.0));
    let mut rng = Rng::new(sc.seed);
    let mut m = start;
    let mut arng = Rng::new(imu.accel_seed);
    let mut lrng = Rng::new(lh.seed);
    let lh_fw = LhSim { stations: r.fw_stations, ..lh };
    let mut pe = r.est;
    let mut target = AttitudeTarget { q_des: Quat::IDENTITY, thrust: model.af.mass * GRAVITY };
    let mut last_sat = false;
    let mut trace = Vec::new();
    let mut pt = PosTrace::default();
    let mut ot = OutTrace::default();
    let steps = (sc.duration / DT) as usize;
    let mut killed = false;
    let mut guard = Guard::new(faults);
    let mut stats = EstStats::default();
    let (mut win_n, mut bad_n) = (0u32, 0u32);
    let up = V3::new(0.0, 0.0, 1.0);
    for k in 0..steps {
        let t = k as f32 * DT;
        faults.apply_knock(t, DT, &mut s, Some(&mut m));
        let p_des = (sc.setpoint)(t);
        let gyro_noise = V3::new(rng.gauss(), rng.gauss(), rng.gauss()) * sc.gyro_noise;
        let out = r.outage.is_some_and(|(a, b)| t >= a && t < b);
        if t >= r.dropout {
            for j in 0..2 {
                if lh.on[j] && k % lh.period == lh.offset[j] {
                    let sw = lh_sweep(&lh, j, s.p, s.q, &[false; MAX_SENSORS], &mut lrng);
                    if out {
                        continue;
                    }
                    pt.sweeps += 1;
                    if sw.seen.iter().filter(|x| **x).count() >= 3 {
                        pt.sweeps_seen3 += 1;
                    }
                    let p_fit = if r.fit_start_truth { s.p } else { pe.p() };
                    if let Some(f) = lh_fit(&lh_fw, j, &sw, m.q(), p_fit, Some(&mut pt.rejects)) {
                        fuse(&mut m, &f, &lh.fix);
                        stats.lh_fixes += 1;
                    }
                    let u = pe.sweep(&lh_fw.stations[j], &lh.rx, &sw, &mut m);
                    pt.used += u.used;
                    pt.skipped += u.skipped;
                }
            }
        }
        let gyro = s.w + imu.gyro_bias + gyro_noise;
        let an = V3::new(arng.gauss(), arng.gauss(), arng.gauss()) * imu.accel_noise;
        let accel = faults.accel(plant, &s, (sc.disturbance)(t)) + an;
        let up_true = s.q.rotate_inv(up);
        let q_k = m.q();
        let since_arm = if r.throw_mode { Some(t - r.arm_delay) } else { None };
        let admit = if pe.accel_off() {
            since_arm.is_some_and(|x| x < policy.window) && policy.admit(&m, accel, since_arm)
        } else {
            policy.admit(&m, accel, since_arm)
        };
        let used = m.update_with(gyro, accel, DT, admit);
        if t >= r.arm_delay && t < r.arm_delay + 1.0 {
            win_n += 1;
            stats.peak_err_recovery = stats.peak_err_recovery.max(quat_angle(m.q(), s.q));
            if used && vec_angle(accel, up_true) > 0.1 {
                bad_n += 1;
            }
        }
        let (q_fb, rate_fb) = (m.q(), m.rate(gyro));
        if k % 10 == 0 {
            if let Some(ph) = phase.as_mut() {
                pe.set_qa(ph.update(t - r.arm_delay, pe.p(), pe.v(), p_des));
            }
            let (p_fb, v_fb) = if r.feedback { (pe.p(), pe.v()) } else { (s.p, s.v) };
            let p_fb = match fb_offset {
                Some(d) => p_fb + d,
                None => p_fb,
            };
            let (sp, vsp) = guard.setpoint(t, p_fb, v_fb, p_des, 0.01);
            target = pos.update(&model.af, p_fb, v_fb, q_fb, sp, vsp, sc.yaw, 0.01);
            guard.commanded(target.thrust / (model.af.mass * GRAVITY));
            if let Some(rec) = rec.as_deref_mut() {
                rec.push(CtrlSample {
                    t,
                    p_fb,
                    v_fb,
                    sp,
                    vsp,
                    thrust_ratio: target.thrust / (model.af.mass * GRAVITY),
                    integ: pos.integ(),
                    zb: q_fb.rotate(V3::new(0.0, 0.0, 1.0)),
                });
            }
        }
        let action = guard.step(t, q_fb.tilt(), r.arm_delay, r.throw_mode, &mut stats.failsafe);
        let cmd = if t < r.arm_delay {
            [0.0; 4]
        } else if guard.motors_off() {
            killed |= action == Action::Kill;
            [0.0; 4]
        } else {
            let wc = att.update(q_fb, target.q_des);
            let tq = rate.update(&model.af, wc, rate_fb, DT, last_sat);
            let mx = mix(&model.geom, target.thrust, tq);
            last_sat = mx.saturated;
            mx.thrust
        };
        let cmd = cmd.map(|c| c.min(plant.geom.max_thrust));
        plant_step(plant, &mut s, &cmd, (sc.disturbance)(t), DT);
        guard.observe(t, &s, &cmd);
        pe.predict(accel, q_k, DT);
        if k % 10 == 0 {
            trace.push(Sample { t, p: s.p, p_des, tilt: s.q.tilt(), sat: last_sat });
            pt.samples.push(PosSample { t, p: s.p, v: s.v, p_hat: pe.p(), v_hat: pe.v() });
            ot.tilt_err.push(vec_angle(m.q().rotate_inv(up), s.q.rotate_inv(up)));
            ot.head_err.push(heading_turn(m.q(), s.q).abs());
            ot.bias.push(m.bias());
            ot.bias_sd.push(pe.bias_sd_xy());
        }
    }
    stats.err_end = quat_angle(m.q(), s.q);
    stats.tilt_err_end = vec_angle(m.q().rotate_inv(up), s.q.rotate_inv(up));
    stats.bad_admit_frac = if win_n > 0 { bad_n as f32 / win_n as f32 } else { 0.0 };
    stats.heading_err_end = heading_aligned(&s, m.q()).1;
    ot.qa_switch = phase.and_then(|ph| ph.recovered_at());
    stats.land = guard.log;
    (Report { trace, killed }, stats, pt, ot)
}

/// The truth position and velocity at the start of each step of `path`, integrated backward from the release state
/// (`p_rel`, `v_rel`) through the samples' world acceleration: the forward step is p += v dt + a dt^2 / 2, v += a dt.
/// Element `path.samples.len()` is the release state itself.
pub fn hand_truth(path: &PreReleasePath, p_rel: V3, v_rel: V3) -> Vec<(V3, V3)> {
    let n = path.samples.len();
    let dt = path.dt;
    let mut out = vec![(p_rel, v_rel); n + 1];
    for k in (0..n).rev() {
        let a = path.samples[k].a;
        let v = out[k + 1].1 - a * dt;
        let p = out[k + 1].0 - v * dt - a * (0.5 * dt * dt);
        out[k] = (p, v);
    }
    out
}

/// The forward integration of `hand_truth`'s step from its first element: where it lands after the last sample (C5).
pub fn hand_truth_forward(path: &PreReleasePath, p0: V3, v0: V3) -> (V3, V3) {
    let dt = path.dt;
    let (mut p, mut v) = (p0, v0);
    for x in &path.samples {
        p = p + v * dt + x.a * (0.5 * dt * dt);
        v = v + x.a * dt;
    }
    (p, v)
}

/// E2-sim-out's throw before release, and what it hands to the flight.
#[derive(Clone, Copy, Debug)]
pub struct OutPre {
    pub m: Mahony,
    pub est: OutState,
    /// Scalar position updates applied over [0, `hold_end`) (the still hold), and yaw fixes over the whole pre-release.
    pub hold_used: u32,
    pub fixes: u32,
}

/// The pre-release of an E2-sim-out throw: the hand path `path` with truth (p, v) `truth` (`hand_truth`), the IMU
/// (gyro noise `gyro_noise` from `gyro_seed`, accelerometer from `imu`), Lighthouse sweeps of `lh` at the true position
/// with `cover` covered and, from step `all_from` on, every photodiode covered. Mahony uses `ThrowAccelPolicy::admit_held`
/// in both modes; the yaw fit starts at the estimate; in tilt mode each sweep's tilt correction goes into Mahony.
#[allow(clippy::too_many_arguments)]
pub fn pre_out(
    path: &PreReleasePath,
    truth: &[(V3, V3)],
    imu: &ImuParams,
    gyro_noise: f32,
    gyro_seed: u64,
    policy: ThrowAccelPolicy,
    start: Mahony,
    lh: &LhSim,
    cover: [bool; MAX_SENSORS],
    all_from: usize,
    hold_end: usize,
    est: OutState,
) -> OutPre {
    let mut m = start;
    let mut pe = est;
    let mut lrng = Rng::new(lh.seed);
    let mut grng = Rng::new(gyro_seed);
    let mut arng = Rng::new(imu.accel_seed);
    let (mut hold_used, mut fixes) = (0u32, 0u32);
    for (k, x) in path.samples.iter().enumerate() {
        let covered = if k >= all_from { [true; MAX_SENSORS] } else { cover };
        for j in 0..2 {
            if lh.on[j] && k % lh.period == lh.offset[j] {
                let sw = lh_sweep(lh, j, truth[k].0, x.q, &covered, &mut lrng);
                if let Some(f) = lh_fit(lh, j, &sw, m.q(), pe.p(), None) {
                    fuse(&mut m, &f, &lh.fix);
                    fixes += 1;
                }
                let u = pe.sweep(&lh.stations[j], &lh.rx, &sw, &mut m);
                if k < hold_end {
                    hold_used += u.used;
                }
            }
        }
        let gyro = x.w + imu.gyro_bias + V3::new(grng.gauss(), grng.gauss(), grng.gauss()) * gyro_noise;
        let accel = x.q.rotate_inv(x.a + V3::new(0.0, 0.0, GRAVITY)) + V3::new(arng.gauss(), arng.gauss(), arng.gauss()) * imu.accel_noise;
        let q_k = m.q();
        let admit = policy.admit_held(&m, accel);
        m.update_with(gyro, accel, path.dt, admit);
        pe.predict(accel, q_k, path.dt);
    }
    OutPre { m, est: pe, hold_used, fixes }
}

/// E2-sim-out's pre-release path: held level and still for 3.0 s (steps `0..table_end`), a 1.0 s turn to the wind-up's
/// start attitude, then the wind-up `wind` ending at release (q0, w0, v0). `level_table_path` with no pick-up, no hold
/// and no release ramp. PLACEHOLDER hand.
pub fn out_path(wind: &HandParams, q0: Quat, w0: V3, v0: V3) -> PreReleasePath {
    let z = V3::ZERO;
    let pp = PreReleaseParams {
        table: 3.0,
        pickup: 0.0,
        pickup_rate: 0.0,
        pickup_lift: 0.0,
        hold: 0.0,
        tremor_rate: 0.0,
        tremor_accel: 0.0,
        tremor_hz: 0.0,
        sway: 0.0,
        sway_hz: 0.0,
        pickup_axis: z,
        tremor_axis: z,
        tremor_dir: z,
        sway_dir: z,
    };
    level_table_path(&pp, wind, 0.0, 1.0, q0, w0, v0)
}
