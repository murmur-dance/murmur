//! The failsafe's Land (#71, session 26; E1-sim-land, registered in docs/EXPERIMENTS.md before this code). Hold the
//! x-y position fed back at entry, bring the height setpoint down at a slow fixed rate, and report touchdown so the
//! caller turns the motors off. The attitude and rate loops are the caller's, unchanged. Every parameter is PLACEHOLDER.
use crate::math::V3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LandParams {
    /// Descent rate of the height setpoint, m/s. PLACEHOLDER.
    pub rate: f32,
    /// The height setpoint stops here, m: below the floor, so the drone keeps pressing down until touchdown. PLACEHOLDER.
    pub z_min: f32,
    /// Touchdown: the fed-back z is at most this, m, ... PLACEHOLDER.
    pub floor_z: f32,
    /// ... and the fed-back vertical speed is above minus this, m/s, ... PLACEHOLDER.
    pub still_speed: f32,
    /// ... for this long, s. PLACEHOLDER.
    pub still_time: f32,
}

impl Default for LandParams {
    fn default() -> Self {
        LandParams { rate: 0.3, z_min: -0.1, floor_z: 0.05, still_speed: 0.05, still_time: 0.2 }
    }
}

/// The thrust touchdown rule (E1-sim-land2, #77, session 28; registered in docs/EXPERIMENTS.md before this code). At a
/// position update in Land: T1 the height setpoint already sits at `LandParams::z_min`; T2 the collective thrust
/// commanded at the previous update is at most `thrust_frac` of the model's hover thrust; T3 the fed-back z is within
/// `band` of its value at the run's first update. A run meeting T1-T3 for `time` declares touchdown. It reads neither
/// the velocity estimate nor the accelerometer. Every value PLACEHOLDER.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThrustTouchParams {
    /// T2: at most this fraction of the hover thrust (m g). PLACEHOLDER.
    pub thrust_frac: f32,
    /// T3: the fed-back z stays within this of its value at the run's first update, m. PLACEHOLDER.
    pub band: f32,
    /// The run's length, s. PLACEHOLDER.
    pub time: f32,
}

impl Default for ThrustTouchParams {
    fn default() -> Self {
        ThrustTouchParams { thrust_frac: 0.9, band: 0.05, time: 0.5 }
    }
}

/// Which touchdown rules a Lander runs. The firmware default is both; the others exist for E1-sim-land2's controls.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LandRules {
    /// The existing rule: fed-back z and vertical speed (`LandParams::floor_z`, `still_speed`, `still_time`).
    pub still: bool,
    /// The thrust rule, if run.
    pub thrust: Option<ThrustTouchParams>,
}

impl Default for LandRules {
    fn default() -> Self {
        LandRules { still: true, thrust: Some(ThrustTouchParams::default()) }
    }
}

/// The rule that declared touchdown. When both hold on the same update, `Still`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TouchRule {
    Still,
    Thrust,
}

#[derive(Clone, Copy, Debug)]
pub struct Lander {
    pub p: LandParams,
    pub rules: LandRules,
    hold: V3,
    z_sp: f32,
    still: f32,
    down: bool,
    /// The thrust rule's run: its length so far, s, and the fed-back z at its first update.
    run: f32,
    run_z: f32,
    by: Option<TouchRule>,
}

impl Lander {
    /// Enter Land at the fed-back position `at`: hold its x-y, and start the height setpoint at its z.
    pub fn new(p: LandParams, at: V3) -> Self {
        Lander::with_rules(p, LandRules::default(), at)
    }
    /// As `new`, with the touchdown rules chosen (E1-sim-land2's controls).
    pub fn with_rules(p: LandParams, rules: LandRules, at: V3) -> Self {
        Lander { p, rules, hold: at, z_sp: at.z, still: 0.0, down: false, run: 0.0, run_z: 0.0, by: None }
    }
    /// One position-loop update, with the fed-back position and velocity: the position and velocity setpoints for the
    /// position controller, and whether the drone has touched down (latched). No thrust is known, so the thrust rule
    /// cannot fire: this is the Lander of E1-sim-land.
    pub fn update(&mut self, p: V3, v: V3, dt: f32) -> (V3, V3, bool) {
        self.update_thrust(p, v, f32::NAN, dt)
    }
    /// As `update`, with `thrust_ratio`: the collective thrust commanded at the previous position update over the
    /// model's hover thrust (m g). NaN when unknown.
    pub fn update_thrust(&mut self, p: V3, v: V3, thrust_ratio: f32, dt: f32) -> (V3, V3, bool) {
        if !self.down {
            self.still = if p.z <= self.p.floor_z && v.z > -self.p.still_speed { self.still + dt } else { 0.0 };
            if self.rules.still && self.still >= self.p.still_time {
                self.down = true;
                self.by = Some(TouchRule::Still);
            }
            if let Some(tt) = self.rules.thrust {
                if self.z_sp <= self.p.z_min && thrust_ratio <= tt.thrust_frac {
                    if self.run > 0.0 && (p.z - self.run_z).abs() <= tt.band {
                        self.run += dt;
                    } else {
                        self.run = dt;
                        self.run_z = p.z;
                    }
                } else {
                    self.run = 0.0;
                }
                if !self.down && self.run >= tt.time {
                    self.down = true;
                    self.by = Some(TouchRule::Thrust);
                }
            }
        }
        let vz = if self.z_sp > self.p.z_min { -self.p.rate } else { 0.0 };
        self.z_sp = (self.z_sp - self.p.rate * dt).max(self.p.z_min);
        (V3::new(self.hold.x, self.hold.y, self.z_sp), V3::new(0.0, 0.0, vz), self.down)
    }
    /// The x-y held, with the entry z.
    pub fn hold(&self) -> V3 {
        self.hold
    }
    pub fn touched_down(&self) -> bool {
        self.down
    }
    /// The rule that declared touchdown, once it has.
    pub fn touched_by(&self) -> Option<TouchRule> {
        self.by
    }
}
