//! Failsafe decision logic. Pure function of inputs so it is trivially testable and the same on
//! the bench, in the sim and in flight.

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Action {
    Continue,
    /// Command a slow controlled descent.
    Land,
    /// Cut motors immediately.
    Kill,
}

#[derive(Clone, Copy, Debug)]
pub struct Limits {
    pub max_tilt: f32,
    pub setpoint_timeout: f32,
    pub kill_tilt: f32,
}

impl Default for Limits {
    fn default() -> Self {
        Limits { max_tilt: 1.2, setpoint_timeout: 0.5, kill_tilt: 2.0 }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Inputs {
    pub tilt: f32,
    pub setpoint_age: f32,
    pub kill_switch: bool,
    pub battery_low: bool,
    pub outside_geofence: bool,
}

pub fn evaluate(l: &Limits, i: &Inputs) -> Action {
    if i.kill_switch || i.tilt > l.kill_tilt {
        Action::Kill
    } else if i.tilt > l.max_tilt || i.setpoint_age > l.setpoint_timeout || i.battery_low || i.outside_geofence {
        Action::Land
    } else {
        Action::Continue
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ok() -> Inputs {
        Inputs { tilt: 0.1, setpoint_age: 0.01, kill_switch: false, battery_low: false, outside_geofence: false }
    }

    #[test]
    fn nominal_continues() {
        assert_eq!(evaluate(&Limits::default(), &ok()), Action::Continue);
    }
    #[test]
    fn stale_setpoint_lands() {
        let i = Inputs { setpoint_age: 0.6, ..ok() };
        assert_eq!(evaluate(&Limits::default(), &i), Action::Land);
    }
    #[test]
    fn flipped_kills() {
        let i = Inputs { tilt: 2.5, ..ok() };
        assert_eq!(evaluate(&Limits::default(), &i), Action::Kill);
    }
    #[test]
    fn kill_switch_wins() {
        let i = Inputs { kill_switch: true, battery_low: true, ..ok() };
        assert_eq!(evaluate(&Limits::default(), &i), Action::Kill);
    }
}
