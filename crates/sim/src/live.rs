//! Live runs (#57): a stepper for two of the record's scenarios, E1-sim's hover and one E9-sim throw, for the
//! WebAssembly build (`crates/wasm`) and its native twin. A live run is not a result of record.
//!
//! This is a second copy of `simulate_split`'s loop, not a refactor of it, so no registered binary's code path changes.
//! It is restricted to plant = model (`QuadParams::micro45`, PLACEHOLDER), no disturbance, no accelerometer bias and no
//! Lighthouse, with the attitude from the truth (E1-sim, E9-sim) or from the onboard estimator with the throw policy
//! (E9-sim-est2, b = 0). `sim/tests/live.rs` holds it to `simulate` bit for bit, and to E9-sim's and E9-sim-est2's
//! printed counts. Gains and the setpoint can change between steps; nothing else can.
use crate::{plant_step, FailsafeCount, Faults, Guard, ImuParams, LandLog, QuadParams, Rng, Sample, State};
use murmur_core::control::{AttitudeController, AttitudeTarget, PositionController, PositionGains, RateController, GRAVITY};
use murmur_core::estimator::{Mahony, MahonyGains, ThrowAccelPolicy};
use murmur_core::failsafe::Action;
use murmur_core::math::{Quat, V3};
use murmur_core::mixer::mix;

/// The loop's step, s (1 kHz), as in `simulate_split`.
pub const DT: f32 = 0.001;
/// E9-sim-est2's accelerometer noise (m/s^2, PLACEHOLDER) and its seed.
pub const ACCEL_NOISE: f32 = 0.05;
pub const ACCEL_SEED: u64 = 13;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LiveScenario {
    /// E1-sim: from rest on the ground at the origin, hover at (0, 0, 1) m. Motors on from t = 0.
    E1Hover,
    /// E9-sim: released at (0, 0, 2) m with a random attitude, spin (<= 8 rad/s) and speed (<= 3 m/s), motors off until
    /// the arm delay, throw mode (tilt kill suspended for 2 s after arming), then hover at (0, 0, 1.5) m.
    E9Throw,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LiveAttitude {
    /// True attitude, true rate + gyro noise (ideal-state sim).
    Truth,
    /// murmur-core's Mahony estimator (default gains) with the throw-mode accelerometer policy, IMU noise as E9-sim-est2
    /// at b = 0 (estimated-attitude, ideal-position sim). In the hover the policy is the magnitude gate alone.
    Estimated,
}

/// What a live run starts from. Fixed once the run has started.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LiveConfig {
    pub scenario: LiveScenario,
    /// E1: the gyro-noise seed (E1-sim: 7). E9: the initial-condition seed (E9-sim: 42).
    pub seed: u64,
    /// E9: which draw of the initial-condition stream (E9-sim's throws are draws 0-299). Not used by E1.
    pub throw_index: u32,
    /// E9: the gyro-noise seed (E9-sim: 11). Not used by E1, whose noise seed is `seed`.
    pub noise_seed: u64,
    /// E9: motors off until this time, s (E9-sim: 0.05-0.30). Not used by E1 (0).
    pub arm_delay: f32,
    pub attitude: LiveAttitude,
    /// Gyro white noise sd, rad/s per 1 kHz sample (E1-sim and E9-sim: 0.05, PLACEHOLDER).
    pub gyro_noise: f32,
}

impl LiveConfig {
    pub fn e1() -> Self {
        LiveConfig {
            scenario: LiveScenario::E1Hover,
            seed: 7,
            throw_index: 0,
            noise_seed: 11,
            arm_delay: 0.0,
            attitude: LiveAttitude::Truth,
            gyro_noise: 0.05,
        }
    }
    pub fn e9() -> Self {
        LiveConfig {
            scenario: LiveScenario::E9Throw,
            seed: 42,
            throw_index: 0,
            noise_seed: 11,
            arm_delay: 0.15,
            attitude: LiveAttitude::Truth,
            gyro_noise: 0.05,
        }
    }
}

/// The E9-sim initial-condition draw, in E9-sim's order (`bin/throw.rs`): attitude, spin, velocity.
pub fn e9_draw(rng: &mut Rng) -> State {
    let (max_spin, max_speed) = (8.0f32, 3.0f32);
    let q = Quat { w: rng.gauss(), x: rng.gauss(), y: rng.gauss(), z: rng.gauss() }.normalized();
    let dir = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let w = dir * (max_spin * (0.5 + 0.5 * (rng.gauss() / 3.0).abs().min(1.0)));
    let vd = V3::new(rng.gauss(), rng.gauss(), rng.gauss()).normalized();
    let v = vd * (max_speed * ((rng.gauss() / 3.0).abs().min(1.0)));
    State { p: V3::new(0.0, 0.0, 2.0), v, q, w, thrust: [0.0; 4] }
}

pub struct Live {
    cfg: LiveConfig,
    qp: QuadParams,
    s: State,
    pub pos: PositionController,
    pub att: AttitudeController,
    pub rate: RateController,
    /// The position setpoint, m (E1: (0, 0, 1); E9: (0, 0, 1.5)).
    pub p_des: V3,
    rng: Rng,
    est: Option<(Mahony, ImuParams, Rng, ThrowAccelPolicy)>,
    target: AttitudeTarget,
    throw_mode: bool,
    arm_delay: f32,
    last_sat: bool,
    killed: bool,
    fs: FailsafeCount,
    guard: Guard,
    q_fb: Quat,
    k: u64,
}

impl Live {
    pub fn new(cfg: LiveConfig) -> Self {
        let qp = QuadParams::micro45();
        let (s, p_des, noise_seed, throw_mode, arm_delay) = match cfg.scenario {
            LiveScenario::E1Hover => {
                let s = State { p: V3::ZERO, v: V3::ZERO, q: Quat::IDENTITY, w: V3::ZERO, thrust: [0.0; 4] };
                (s, V3::new(0.0, 0.0, 1.0), cfg.seed, false, 0.0)
            }
            LiveScenario::E9Throw => {
                let mut r = Rng::new(cfg.seed);
                let mut s = e9_draw(&mut r);
                for _ in 0..cfg.throw_index {
                    s = e9_draw(&mut r);
                }
                (s, V3::new(0.0, 0.0, 1.5), cfg.noise_seed, true, cfg.arm_delay)
            }
        };
        let est = match cfg.attitude {
            LiveAttitude::Truth => None,
            LiveAttitude::Estimated => {
                let imu = ImuParams { gyro_bias: V3::ZERO, accel_noise: ACCEL_NOISE, accel_seed: ACCEL_SEED };
                Some((Mahony::new(MahonyGains::default(), s.q), imu, Rng::new(imu.accel_seed), ThrowAccelPolicy::default()))
            }
        };
        Live {
            cfg,
            qp,
            q_fb: s.q,
            s,
            pos: PositionController::new(PositionGains::default()),
            att: AttitudeController { kq: 15.0, max_rate: 12.0 },
            rate: RateController::new(V3::new(25.0, 25.0, 12.0), V3::new(20.0, 20.0, 5.0)),
            p_des,
            rng: Rng::new(noise_seed),
            est,
            target: AttitudeTarget { q_des: Quat::IDENTITY, thrust: qp.af.mass * GRAVITY },
            throw_mode,
            arm_delay,
            last_sat: false,
            killed: false,
            fs: FailsafeCount::default(),
            guard: Guard::new(Faults::default()),
            k: 0,
        }
    }

    pub fn config(&self) -> LiveConfig {
        self.cfg
    }
    pub fn airframe(&self) -> &QuadParams {
        &self.qp
    }
    /// Steps taken.
    pub fn steps(&self) -> u64 {
        self.k
    }
    /// The simulated time of `state()`, s.
    pub fn time(&self) -> f32 {
        self.k as f32 * DT
    }
    /// The true state: position, velocity, attitude, body rate, motor pushes (N, motor order as `mixer.rs`).
    pub fn state(&self) -> &State {
        &self.s
    }
    /// The attitude the controller flew on in the last step: the truth, or the estimate.
    pub fn q_fb(&self) -> Quat {
        self.q_fb
    }
    /// The onboard estimate, if the run has one.
    pub fn estimate(&self) -> Option<&Mahony> {
        self.est.as_ref().map(|e| &e.0)
    }
    pub fn armed(&self) -> bool {
        self.k > 0 && (self.k - 1) as f32 * DT >= self.arm_delay
    }
    /// The mixer reported saturation in the last step.
    pub fn saturated(&self) -> bool {
        self.last_sat
    }
    /// The failsafe killed the motors in some step so far.
    pub fn killed(&self) -> bool {
        self.killed
    }
    /// What the failsafe returned so far, counted as `simulate_split` counts it (#71's diagnostic, session 26).
    pub fn failsafe(&self) -> FailsafeCount {
        self.fs
    }
    /// A run with the sim-only fault injection (E1-sim-land, #71, session 26). Not reachable from the wasm ABI.
    pub fn with_faults(cfg: LiveConfig, faults: Faults) -> Self {
        let mut l = Live::new(cfg);
        l.guard = Guard::new(faults);
        l
    }
    /// What the failsafe did and what the drone did after it, as `simulate_split` records it.
    pub fn land_log(&self) -> LandLog {
        self.guard.log
    }

    /// One 1 ms step, as one pass of `simulate_split`'s loop. Returns `simulate`'s trace sample on every 10th step.
    pub fn step(&mut self) -> Option<Sample> {
        let k = self.k;
        let t = k as f32 * DT;
        let f = self.guard.faults();
        f.apply_knock(t, DT, &mut self.s, self.est.as_mut().map(|e| &mut e.0));
        let p_des = self.p_des;
        let gyro_noise = V3::new(self.rng.gauss(), self.rng.gauss(), self.rng.gauss()) * self.cfg.gyro_noise;
        let (q_fb, rate_fb) = match self.est.as_mut() {
            None => (Quat::IDENTITY.hamilton(self.s.q), self.s.w + gyro_noise),
            Some((m, imu, arng, policy)) => {
                let gyro = self.s.w + imu.gyro_bias + gyro_noise;
                let an = V3::new(arng.gauss(), arng.gauss(), arng.gauss()) * imu.accel_noise;
                let accel = f.accel(&self.qp, &self.s, V3::ZERO) + an;
                let admit = policy.admit(m, accel, if self.throw_mode { Some(t - self.arm_delay) } else { None });
                m.update_with(gyro, accel, DT, admit);
                (m.q(), m.rate(gyro))
            }
        };
        if k.is_multiple_of(10) {
            let (sp, vsp) = self.guard.setpoint(t, self.s.p, self.s.v, p_des, 0.01);
            self.target = self.pos.update(&self.qp.af, self.s.p, self.s.v, q_fb, sp, vsp, 0.0, 0.01);
            self.guard.commanded(self.target.thrust / (self.qp.af.mass * GRAVITY));
        }
        let action = self.guard.step(t, q_fb.tilt(), self.arm_delay, self.throw_mode, &mut self.fs);
        let cmd = if t < self.arm_delay {
            [0.0; 4]
        } else if self.guard.motors_off() {
            self.killed |= action == Action::Kill;
            [0.0; 4]
        } else {
            let wc = self.att.update(q_fb, self.target.q_des);
            let tq = self.rate.update(&self.qp.af, wc, rate_fb, DT, self.last_sat);
            let m = mix(&self.qp.geom, self.target.thrust, tq);
            self.last_sat = m.saturated;
            m.thrust
        };
        let cmd = cmd.map(|c| c.min(self.qp.geom.max_thrust));
        plant_step(&self.qp, &mut self.s, &cmd, V3::ZERO, DT);
        self.guard.observe(t, &self.s, &cmd);
        self.q_fb = q_fb;
        self.k += 1;
        if k.is_multiple_of(10) {
            Some(Sample { t, p: self.s.p, p_des, tilt: self.s.q.tilt(), sat: self.last_sat })
        } else {
            None
        }
    }
}
