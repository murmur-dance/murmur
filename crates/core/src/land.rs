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

#[derive(Clone, Copy, Debug)]
pub struct Lander {
    pub p: LandParams,
    hold: V3,
    z_sp: f32,
    still: f32,
    down: bool,
}

impl Lander {
    /// Enter Land at the fed-back position `at`: hold its x-y, and start the height setpoint at its z.
    pub fn new(p: LandParams, at: V3) -> Self {
        Lander { p, hold: at, z_sp: at.z, still: 0.0, down: false }
    }
    /// One position-loop update, with the fed-back position and velocity: the position and velocity setpoints for the
    /// position controller, and whether the drone has touched down (latched).
    pub fn update(&mut self, p: V3, v: V3, dt: f32) -> (V3, V3, bool) {
        if !self.down {
            self.still = if p.z <= self.p.floor_z && v.z > -self.p.still_speed { self.still + dt } else { 0.0 };
            self.down = self.still >= self.p.still_time;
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
}
