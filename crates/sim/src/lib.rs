//! Rigid-body quadrotor simulation that runs the exact `murmur-core` controllers used on hardware.
//! This is deliberately ideal-state (no estimator yet): it measures the controller and mixer
//! in isolation. See docs/EXPERIMENTS.md for what each result does and does not show.

use murmur_core::control::*;
use murmur_core::failsafe::{evaluate, Action, Inputs, Limits};
use murmur_core::math::{Quat, V3};
use murmur_core::mixer::*;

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
    /// Gyro noise standard deviation, rad/s.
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

/// Run from an arbitrary initial state. Motors are off until `arm_delay` (throw detection and
/// spin-up), and with `throw_mode` the tilt-based kill is suspended for 2 s after arming so a
/// tumbling drone is not shut off by the normal flipped-over failsafe.
pub fn run_from(qp: &QuadParams, sc: &Scenario, s0: State, arm_delay: f32, throw_mode: bool) -> Report {
    const DT: f32 = 0.001;
    let mut s = s0;
    let mut pos = PositionController::new(PositionGains::default());
    let att = AttitudeController { kq: 15.0, max_rate: 12.0 };
    let mut rate = RateController::new(V3::new(25.0, 25.0, 12.0), V3::new(20.0, 20.0, 5.0));
    let mut rng = Rng::new(sc.seed);
    let mut target = AttitudeTarget { q_des: Quat::IDENTITY, thrust: qp.af.mass * GRAVITY };
    let mut last_sat = false;
    let mut trace = Vec::new();
    let steps = (sc.duration / DT) as usize;
    let mut killed = false;
    for k in 0..steps {
        let t = k as f32 * DT;
        let p_des = (sc.setpoint)(t);
        if k % 10 == 0 {
            target = pos.update(&qp.af, s.p, s.v, s.q, p_des, V3::ZERO, sc.yaw, 0.01);
        }
        let limits = if throw_mode && t < arm_delay + 2.0 { Limits { kill_tilt: 4.0, ..Limits::default() } } else { Limits::default() };
        let gyro = s.w + V3::new(rng.gauss(), rng.gauss(), rng.gauss()) * sc.gyro_noise;
        let action = evaluate(
            &limits,
            &Inputs { tilt: s.q.tilt(), setpoint_age: 0.0, kill_switch: false, battery_low: false, outside_geofence: false },
        );
        let cmd = if t < arm_delay {
            [0.0; 4]
        } else if action == Action::Kill {
            killed = true;
            [0.0; 4]
        } else {
            let wc = att.update(s.q, target.q_des);
            let tq = rate.update(&qp.af, wc, gyro, DT, last_sat);
            let m = mix(&qp.geom, target.thrust, tq);
            last_sat = m.saturated;
            m.thrust
        };
        plant_step(qp, &mut s, &cmd, (sc.disturbance)(t), DT);
        if k % 10 == 0 {
            trace.push(Sample { t, p: s.p, p_des, tilt: s.q.tilt(), sat: last_sat });
        }
    }
    Report { trace, killed }
}
