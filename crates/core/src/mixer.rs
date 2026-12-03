//! X-configuration motor mixer. Motor order: 0 front-right, 1 front-left, 2 rear-left, 3 rear-right.
//! Reaction-torque signs alternate (0:-, 1:+, 2:-, 3:+) about body +z.

use crate::math::V3;

pub const MOTOR_X_SIGN: [f32; 4] = [1.0, 1.0, -1.0, -1.0];
pub const MOTOR_Y_SIGN: [f32; 4] = [-1.0, 1.0, 1.0, -1.0];
pub const MOTOR_YAW_SIGN: [f32; 4] = [-1.0, 1.0, -1.0, 1.0];

#[derive(Clone, Copy, Debug)]
pub struct Geometry {
    /// Motor offset along each of x and y from the center of mass, meters.
    pub d: f32,
    /// Yaw reaction torque per unit thrust, meters.
    pub k_yaw: f32,
    /// Maximum thrust of one motor, newtons.
    pub max_thrust: f32,
}

pub struct MixOut {
    pub thrust: [f32; 4],
    /// True if the request could not be met without trading off attitude or collective.
    pub saturated: bool,
}

/// Convert collective thrust (N) and body torque (N*m) into per-motor thrust (N).
/// Attitude authority has priority over collective thrust when the motors saturate.
pub fn mix(g: &Geometry, collective: f32, torque: V3) -> MixOut {
    let mut dm = [0.0f32; 4];
    for i in 0..4 {
        dm[i] = torque.x * MOTOR_Y_SIGN[i] / (4.0 * g.d)
            - torque.y * MOTOR_X_SIGN[i] / (4.0 * g.d)
            + torque.z * MOTOR_YAW_SIGN[i] / (4.0 * g.k_yaw);
    }
    let mut saturated = false;
    let (mut dmax, mut dmin) = (dm[0], dm[0]);
    for &d in &dm {
        dmax = dmax.max(d);
        dmin = dmin.min(d);
    }
    if dmax - dmin > g.max_thrust {
        let s = g.max_thrust / (dmax - dmin);
        for d in dm.iter_mut() {
            *d *= s;
        }
        dmax *= s;
        dmin *= s;
        saturated = true;
    }
    let c_req = collective * 0.25;
    // When the differential span equals max_thrust, float rounding can leave lo a hair above hi;
    // `clamp` would panic (found by the throw-recovery Monte Carlo), so order the bounds first.
    let (lo, hi) = (-dmin, g.max_thrust - dmax);
    let c = if lo > hi { 0.5 * (lo + hi) } else { c_req.clamp(lo, hi) };
    if (c - c_req).abs() > 1e-6 {
        saturated = true;
    }
    let mut thrust = [0.0f32; 4];
    for i in 0..4 {
        thrust[i] = (c + dm[i]).clamp(0.0, g.max_thrust);
    }
    MixOut { thrust, saturated }
}

#[cfg(test)]
mod tests {
    use super::*;

    const G: Geometry = Geometry { d: 0.03, k_yaw: 0.01, max_thrust: 0.3 };

    #[test]
    fn pure_collective_is_even() {
        let o = mix(&G, 0.4, V3::ZERO);
        for t in o.thrust {
            assert!((t - 0.1).abs() < 1e-6);
        }
    }

    #[test]
    fn mixer_inverts_allocation() {
        let want = V3::new(0.001, -0.0007, 0.0002);
        let o = mix(&G, 0.4, want);
        let (mut tx, mut ty, mut tz, mut f) = (0.0, 0.0, 0.0, 0.0);
        for i in 0..4 {
            tx += G.d * MOTOR_Y_SIGN[i] * o.thrust[i];
            ty -= G.d * MOTOR_X_SIGN[i] * o.thrust[i];
            tz += G.k_yaw * MOTOR_YAW_SIGN[i] * o.thrust[i];
            f += o.thrust[i];
        }
        assert!((tx - want.x).abs() < 1e-6 && (ty - want.y).abs() < 1e-6 && (tz - want.z).abs() < 1e-6);
        assert!((f - 0.4).abs() < 1e-6);
        assert!(!o.saturated);
    }

    #[test]
    fn full_span_request_does_not_panic() {
        // Differential span exactly at max thrust: bounds meet and may cross by rounding.
        for k in 0..2000 {
            let t = 0.0005 * k as f32;
            let _ = mix(&G, 0.3, V3::new(t, -t * 0.7, t * 0.1));
        }
    }

    #[test]
    fn saturation_keeps_motors_in_range() {
        let o = mix(&G, 1.2, V3::new(0.05, 0.0, 0.0));
        assert!(o.saturated);
        for t in o.thrust {
            assert!((0.0..=G.max_thrust).contains(&t));
        }
    }
}
