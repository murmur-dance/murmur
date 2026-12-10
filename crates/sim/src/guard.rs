//! The failsafe as every flight loop runs it (#71, session 26; E1-sim-land, registered in docs/EXPERIMENTS.md before
//! this code). `evaluate_in` with the throw window explicit (throw mode and t < arming + 2 s), the `Latch`, and
//! `land::Lander` at the position loop's rate. Plus the sim-only fault injection and the record E1-sim-land reads.
//! `Faults::default()` injects nothing. With nothing latched, the loops' commands are what they were before #71.
use crate::{specific_force, specific_force_free, tilt_error, FailsafeCount, QuadParams, State};
use murmur_core::estimator::Mahony;
use murmur_core::failsafe::{evaluate_in, Action, Inputs, Latch, Limits};
use murmur_core::land::{LandParams, LandRules, Lander, TouchRule};
use murmur_core::math::V3;

/// Sim-only fault injection (E1-sim-land). Each acts from its time t0, s, on.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Faults {
    /// The setpoint stops arriving at t0: its age is t - t0.
    pub stale_from: Option<f32>,
    pub battery_low_from: Option<f32>,
    pub geofence_from: Option<f32>,
    /// (t0, angle): on the first step at or after t0, the true attitude turns by `angle` rad about the world x axis,
    /// and so does the attitude estimate in the estimated loops.
    pub knock: Option<(f32, f32)>,
    /// E1-sim-land2 (#77, session 28): the estimator's accelerometer does not feel the floor (`specific_force_free`, the
    /// pre-#74 reading). The truth is unchanged.
    pub accel_no_floor: bool,
    /// E1-sim-land2: the Lander's touchdown rules. None is the firmware default, both.
    pub land_rules: Option<LandRules>,
}

fn from(t0: Option<f32>, t: f32) -> bool {
    t0.is_some_and(|t0| t >= t0)
}

impl Faults {
    /// What the estimator's accelerometer reads (before noise and bias): `specific_force`, or without the floor.
    pub fn accel(&self, qp: &QuadParams, s: &State, dist: V3) -> V3 {
        if self.accel_no_floor { specific_force_free(qp, s, dist) } else { specific_force(qp, s, dist) }
    }
    /// The knock, applied to the truth and (when there is one) the estimate, on the one step it is due.
    pub fn apply_knock(&self, t: f32, dt: f32, s: &mut State, est: Option<&mut Mahony>) {
        if let Some((t0, a)) = self.knock {
            if t >= t0 && t - dt < t0 {
                s.q = tilt_error(V3::new(1.0, 0.0, 0.0), a).hamilton(s.q);
                if let Some(m) = est {
                    m.rotate_world(V3::new(a, 0.0, 0.0));
                }
            }
        }
    }
}

/// What the failsafe did and what the drone did after it, true state (E1-sim-land's rows).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LandLog {
    pub land_at: Option<f32>,
    pub kill_at: Option<f32>,
    pub touchdown_at: Option<f32>,
    /// The Lander's hold point: the x-y fed back at entry, and the entry z.
    pub hold: Option<V3>,
    /// The first ground contact (true z = 0) after Land latched: when; the true vertical speed on the step before; the
    /// true tilt and x-y at it.
    pub contact_at: Option<f32>,
    pub contact_vz: f32,
    pub contact_tilt: f32,
    pub contact_x: f32,
    pub contact_y: f32,
    /// The highest true z from the first contact to the end, m.
    pub z_max_after_contact: f32,
    /// Steps from touchdown on with a motor command that is not 0.
    pub cmd_after_touchdown: u32,
    /// E1-sim-land2: the rule that declared touchdown, and the thrust ratio the Lander read at that update.
    pub touchdown_by: Option<TouchRule>,
    pub touchdown_thrust: f32,
}

pub struct Guard {
    limits: Limits,
    lp: LandParams,
    latch: Latch,
    lander: Option<Lander>,
    faults: Faults,
    pub log: LandLog,
    prev_vz: f32,
    /// The collective thrust commanded at the last position update over the model's hover thrust; NaN before one.
    thrust_ratio: f32,
}

impl Guard {
    pub fn new(faults: Faults) -> Self {
        Guard {
            limits: Limits::default(),
            lp: LandParams::default(),
            latch: Latch::default(),
            lander: None,
            faults,
            log: LandLog::default(),
            prev_vz: 0.0,
            thrust_ratio: f32::NAN,
        }
    }
    pub fn faults(&self) -> Faults {
        self.faults
    }
    /// Every step: the failsafe on this step's inputs, counted as returned and then latched. Returns the latched action.
    pub fn step(&mut self, t: f32, tilt: f32, arm_delay: f32, throw_mode: bool, count: &mut FailsafeCount) -> Action {
        let f = self.faults;
        let i = Inputs {
            tilt,
            setpoint_age: f.stale_from.map_or(0.0, |t0| (t - t0).max(0.0)),
            kill_switch: false,
            battery_low: from(f.battery_low_from, t),
            outside_geofence: from(f.geofence_from, t),
        };
        let raw = evaluate_in(&self.limits, &i, throw_mode && t < arm_delay + 2.0);
        count.add(raw, t, arm_delay, throw_mode);
        let a = self.latch.update(raw);
        if a == Action::Land && self.log.land_at.is_none() {
            self.log.land_at = Some(t);
        }
        if a == Action::Kill && self.log.kill_at.is_none() {
            self.log.kill_at = Some(t);
        }
        a
    }
    /// After each position-loop update: the collective thrust it commanded over the model's hover thrust (m g), for the
    /// Lander's thrust rule at the next update.
    pub fn commanded(&mut self, thrust_ratio: f32) {
        self.thrust_ratio = thrust_ratio;
    }
    /// At each position-loop update: the scenario's setpoint, or in Land the Lander's (entered on the first update in
    /// Land, at the position fed back then).
    pub fn setpoint(&mut self, t: f32, p_fb: V3, v_fb: V3, p_des: V3, dt: f32) -> (V3, V3) {
        if self.latch.action() != Action::Land {
            return (p_des, V3::ZERO);
        }
        let (lp, rules) = (self.lp, self.faults.land_rules.unwrap_or_default());
        let d = self.lander.get_or_insert_with(|| Lander::with_rules(lp, rules, p_fb));
        let (sp, vsp, down) = d.update_thrust(p_fb, v_fb, self.thrust_ratio, dt);
        self.log.hold.get_or_insert(d.hold());
        if down && self.log.touchdown_at.is_none() {
            self.log.touchdown_at = Some(t);
            self.log.touchdown_by = d.touched_by();
            self.log.touchdown_thrust = self.thrust_ratio;
        }
        (sp, vsp)
    }
    /// Motors off: Kill latched, or touched down in Land.
    pub fn motors_off(&self) -> bool {
        self.latch.action() == Action::Kill || self.lander.is_some_and(|d| d.touched_down())
    }
    /// After the plant step, from the true state and this step's motor command.
    pub fn observe(&mut self, t: f32, s: &State, cmd: &[f32; 4]) {
        let l = &mut self.log;
        if l.land_at.is_some() && l.contact_at.is_none() && s.p.z == 0.0 {
            l.contact_at = Some(t);
            l.contact_vz = self.prev_vz;
            l.contact_tilt = s.q.tilt();
            l.contact_x = s.p.x;
            l.contact_y = s.p.y;
        }
        if l.contact_at.is_some() {
            l.z_max_after_contact = l.z_max_after_contact.max(s.p.z);
        }
        if l.touchdown_at.is_some() && cmd.iter().any(|c| *c != 0.0) {
            l.cmd_after_touchdown += 1;
        }
        self.prev_vz = s.v.z;
    }
}
