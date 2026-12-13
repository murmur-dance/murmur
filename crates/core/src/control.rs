//! Cascaded controllers: position -> attitude -> body rate -> torque.
//! All gains are in physical units (1/s, 1/s^2) so they transfer across airframes once the
//! inertia and mass in `Airframe` are right.

use crate::math::{Quat, V3};

pub const GRAVITY: f32 = 9.81;

#[derive(Clone, Copy, Debug)]
pub struct Airframe {
    pub mass: f32,
    /// Diagonal of the body inertia tensor, kg*m^2.
    pub inertia: V3,
}

#[derive(Clone, Copy, Debug)]
pub struct PositionGains {
    pub kp_xy: f32,
    pub kd_xy: f32,
    pub ki_xy: f32,
    pub kp_z: f32,
    pub kd_z: f32,
    pub ki_z: f32,
    pub max_tilt: f32,
    pub max_accel_xy: f32,
    pub i_limit: f32,
    /// Integrate only when the position error norm is below this (m), or once the drone has been still (below).
    pub i_zone: f32,
    /// "Still": speed below this (m/s) on every update for at least `i_still_time` (s). Outside the zone the integrator
    /// runs only then, so a drone that settles short of the setpoint (a plant heavier than `Airframe::mass`) closes the
    /// gap, while a takeoff or a throw recovery, which moves while it is outside the zone, does not wind it up.
    /// The default, `i_still_time = f32::INFINITY`, is the zone-only rule of sessions 00-14. `still_rule()` is
    /// E9-sim-izone's rule (#37): not the default, because it failed that experiment's L1 and L3 (docs/EXPERIMENTS.md).
    pub i_still_speed: f32,
    pub i_still_time: f32,
    /// The stillness rule on z alone (`z_rule()`, E9-sim-izone2, #37): outside the zone only z integrates, on its own
    /// error, while |ep_z| >= `i_zone` and the vertical speed has stayed below `i_still_speed` for `i_still_time`; x and
    /// y integrate only inside the zone. Off (the default), the stillness test reads |v| and integrates every axis.
    pub i_still_z: bool,
}

impl Default for PositionGains {
    fn default() -> Self {
        PositionGains {
            kp_xy: 4.0,
            kd_xy: 3.2,
            ki_xy: 1.0,
            kp_z: 8.0,
            kd_z: 5.0,
            ki_z: 3.0,
            max_tilt: 0.52, // ~30 deg
            max_accel_xy: 4.0,
            i_limit: 2.0,
            i_zone: 0.3,
            i_still_speed: 0.3,
            // E9-sim-izone2's L3 probe (session 32): the z rule as the default, for the identity run only. The next commit
            // puts the zone-only rule back.
            i_still_time: 0.5,
            i_still_z: true,
        }
    }
}

impl PositionGains {
    /// E9-sim-izone's stillness rule: the default gains, plus integration outside the zone once |v| < 0.3 m/s for
    /// 0.5 s. Recorded in docs/EXPERIMENTS.md ("E9-sim-izone result"); not the default.
    pub fn still_rule() -> Self {
        PositionGains { i_still_time: 0.5, i_still_z: false, ..PositionGains::default() }
    }
    /// E9-sim-izone2's candidate (session 32, #37): the stillness rule on z alone, with session 15's values. Registered in
    /// docs/EXPERIMENTS.md ("E9-sim-izone2 registration") before this code; not the default.
    pub fn z_rule() -> Self {
        PositionGains { i_still_time: 0.5, i_still_z: true, ..PositionGains::default() }
    }
}

pub struct PositionController {
    pub g: PositionGains,
    integ: V3,
    /// Time the speed has been below `i_still_speed`, s.
    still: f32,
}

pub struct AttitudeTarget {
    pub q_des: Quat,
    /// Collective thrust, newtons.
    pub thrust: f32,
}

impl PositionController {
    pub fn new(g: PositionGains) -> Self {
        PositionController { g, integ: V3::ZERO, still: 0.0 }
    }
    pub fn reset(&mut self) {
        self.integ = V3::ZERO;
        self.still = 0.0;
    }
    /// The integrator as the last `update` left it (read-only; E1-sim-land2's diagnostic, session 29).
    pub fn integ(&self) -> V3 {
        self.integ
    }
    #[allow(clippy::too_many_arguments)]
    pub fn update(
        &mut self,
        af: &Airframe,
        p: V3,
        v: V3,
        q: Quat,
        p_des: V3,
        v_des: V3,
        yaw_des: f32,
        dt: f32,
    ) -> AttitudeTarget {
        let ep = p_des - p;
        let ev = v_des - v;
        // Conditional integration: only accumulate when close to the setpoint, so a takeoff from
        // the ground or a large step does not wind the integrator up (found in sim: 18.6% z
        // overshoot on takeoff before this change). With `still_rule()`, also outside the zone once the drone is still: a
        // heavy plant settles where P alone holds its extra weight, outside the zone above 1.245x (E9-sim-izone, #37).
        // With the default (`i_still_time` infinite) the second condition is never true. With `z_rule()` the stillness
        // test reads |v_z|, and outside the zone only z integrates, while z's own error is outside the zone.
        let speed = if self.g.i_still_z { libm::fabsf(v.z) } else { v.norm() };
        self.still = if speed < self.g.i_still_speed { self.still + dt } else { 0.0 };
        let held = self.still >= self.g.i_still_time;
        if ep.norm() < self.g.i_zone || (held && !self.g.i_still_z) {
            self.integ = self.integ + ep * dt;
        } else if held && libm::fabsf(ep.z) >= self.g.i_zone {
            self.integ.z += ep.z * dt;
        }
        self.integ.x = self.integ.x.clamp(-self.g.i_limit, self.g.i_limit);
        self.integ.y = self.integ.y.clamp(-self.g.i_limit, self.g.i_limit);
        self.integ.z = self.integ.z.clamp(-self.g.i_limit, self.g.i_limit);

        let mut a = V3::new(
            self.g.kp_xy * ep.x + self.g.kd_xy * ev.x + self.g.ki_xy * self.integ.x,
            self.g.kp_xy * ep.y + self.g.kd_xy * ev.y + self.g.ki_xy * self.integ.y,
            self.g.kp_z * ep.z + self.g.kd_z * ev.z + self.g.ki_z * self.integ.z,
        );
        let axy = libm::sqrtf(a.x * a.x + a.y * a.y);
        if axy > self.g.max_accel_xy {
            let s = self.g.max_accel_xy / axy;
            a.x *= s;
            a.y *= s;
        }
        // Total commanded acceleration includes gravity compensation.
        let mut f = a + V3::new(0.0, 0.0, GRAVITY);
        // Limit tilt: cap horizontal part relative to vertical part.
        let max_h = f.z.max(0.1) * libm::tanf(self.g.max_tilt);
        let h = libm::sqrtf(f.x * f.x + f.y * f.y);
        if h > max_h {
            let s = max_h / h;
            f.x *= s;
            f.y *= s;
        }
        f.z = f.z.max(0.1);

        let zb_des = f.normalized();
        let xc = V3::new(libm::cosf(yaw_des), libm::sinf(yaw_des), 0.0);
        let yb_des = zb_des.cross(xc).normalized();
        let xb_des = yb_des.cross(zb_des);
        let q_des = Quat::from_axes(xb_des, yb_des, zb_des);

        let zb = q.rotate(V3::new(0.0, 0.0, 1.0));
        let thrust = (af.mass * f.dot(zb)).max(0.0);
        AttitudeTarget { q_des, thrust }
    }
}

/// Quaternion attitude P controller producing a body-rate command.
pub struct AttitudeController {
    pub kq: f32,
    pub max_rate: f32,
}

impl AttitudeController {
    pub fn update(&self, q: Quat, q_des: Quat) -> V3 {
        let qe = q.conj().hamilton(q_des);
        let sign = if qe.w >= 0.0 { 1.0 } else { -1.0 };
        (qe.vec() * (2.0 * self.kq * sign)).clamp_norm(self.max_rate)
    }
}

/// Body-rate PI controller; output is torque (inertia-scaled angular acceleration command).
pub struct RateController {
    pub kp: V3,
    pub ki: V3,
    pub i_limit: f32,
    integ: V3,
}

impl RateController {
    pub fn new(kp: V3, ki: V3) -> Self {
        RateController { kp, ki, i_limit: 20.0, integ: V3::ZERO }
    }
    pub fn reset(&mut self) {
        self.integ = V3::ZERO;
    }
    pub fn update(&mut self, af: &Airframe, rate_cmd: V3, gyro: V3, dt: f32, saturated: bool) -> V3 {
        let e = rate_cmd - gyro;
        if !saturated {
            self.integ = self.integ + e * dt;
            self.integ.x = self.integ.x.clamp(-self.i_limit, self.i_limit);
            self.integ.y = self.integ.y.clamp(-self.i_limit, self.i_limit);
            self.integ.z = self.integ.z.clamp(-self.i_limit, self.i_limit);
        }
        let alpha = e.hadamard(self.kp) + self.integ.hadamard(self.ki);
        alpha.hadamard(af.inertia)
    }
}
