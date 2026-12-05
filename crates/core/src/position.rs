//! Position estimator (E2-sim, session 16; registered in docs/EXPERIMENTS.md before this code existed): a linear Kalman
//! filter on position and velocity, world frame. The accelerometer, rotated by the attitude estimate, drives it; the
//! Lighthouse sweep angles correct it, one scalar update per angle, each linearized at the current estimate. Every number
//! is PLACEHOLDER until E2 runs on the bench.
//!
//! Not here: an innovation gate (the sim has no outliers; reflections are a bench question), accelerometer-bias states,
//! and LH2's two slanted planes and the time between them (the angle model is `lighthouse::Station::angles`, both angles
//! at one instant).
use crate::control::GRAVITY;
use crate::lighthouse::{wrap, Receiver, Station, Sweep, MAX_SENSORS};
use crate::math::{Quat, V3};

/// State size: position then velocity, world frame.
pub const N: usize = 6;
pub type Mat = [[f32; N]; N];

#[derive(Clone, Copy, Debug)]
pub struct PosEstParams {
    /// White-acceleration process noise per axis, m^2/s^3. PLACEHOLDER.
    pub accel_psd: f32,
    /// Sweep-angle noise the update assumes, rad (1 sd). PLACEHOLDER (the fit's `FixParams::sigma`).
    pub sigma: f32,
    /// Starting sd of each position axis, m.
    pub p0_sd: f32,
    /// Starting sd of each velocity axis, m/s.
    pub v0_sd: f32,
}

impl Default for PosEstParams {
    /// The E2-sim registration's values.
    fn default() -> Self {
        PosEstParams { accel_psd: 0.01, sigma: 5e-4, p0_sd: 1.0, v0_sd: 1.0 }
    }
}

/// Measurements from one sweep: applied, and skipped (the predicted point not in front of the station, or a degenerate
/// update).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SweepUpdate {
    pub used: u32,
    pub skipped: u32,
}

/// Station `st`'s predicted (azimuth, elevation) of world point `w`, rad, and the gradient of each with respect to `w`;
/// `None` if `w` is not in front of the station.
pub fn angle_gradients(st: &Station, w: V3) -> Option<((f32, f32), (V3, V3))> {
    let l = st.local(w);
    let in_front = l.z > 0.0; // false for NaN
    if !in_front {
        return None;
    }
    let gl_az = V3::new(l.z, 0.0, -l.x) * (1.0 / (l.x * l.x + l.z * l.z));
    let gl_el = V3::new(0.0, l.z, -l.y) * (1.0 / (l.y * l.y + l.z * l.z));
    let angles = (libm::atan2f(l.x, l.z), libm::atan2f(l.y, l.z));
    // l = R^T (w - o), so the gradient in world coordinates is R times the station-frame one.
    Some((angles, (st.q.rotate(gl_az), st.q.rotate(gl_el))))
}

#[derive(Clone, Copy, Debug)]
pub struct PosEstimator {
    pub g: PosEstParams,
    x: [f32; N],
    pm: Mat,
}

impl PosEstimator {
    pub fn new(g: PosEstParams, p0: V3, v0: V3) -> Self {
        let mut pm = [[0.0f32; N]; N];
        for i in 0..3 {
            pm[i][i] = g.p0_sd * g.p0_sd;
            pm[i + 3][i + 3] = g.v0_sd * g.v0_sd;
        }
        PosEstimator { g, x: [p0.x, p0.y, p0.z, v0.x, v0.y, v0.z], pm }
    }
    /// Estimated position (the body origin: IMU and centre of mass), world, m.
    pub fn p(&self) -> V3 {
        V3::new(self.x[0], self.x[1], self.x[2])
    }
    /// Estimated velocity, world, m/s.
    pub fn v(&self) -> V3 {
        V3::new(self.x[3], self.x[4], self.x[5])
    }
    /// The covariance, rows and columns in the order (p, v).
    pub fn cov(&self) -> Mat {
        self.pm
    }
    /// World acceleration from a specific-force reading `accel` (body frame) and attitude `q`: R(q) accel - g z.
    pub fn world_accel(accel: V3, q: Quat) -> V3 {
        q.rotate(accel) - V3::new(0.0, 0.0, GRAVITY)
    }
    /// Advance by `dt` on one accelerometer reading (body frame, m/s^2) taken at attitude estimate `q`.
    pub fn predict(&mut self, accel: V3, q: Quat, dt: f32) {
        let a = Self::world_accel(accel, q);
        let a = [a.x, a.y, a.z];
        for (i, ai) in a.iter().enumerate() {
            self.x[i] += self.x[i + 3] * dt + 0.5 * ai * dt * dt;
            self.x[i + 3] += ai * dt;
        }
        // P <- F P F^T + Q, F = [[I, dt I], [0, I]]. Each entry is a sum of the same terms as its mirror, so P stays
        // exactly symmetric.
        let p = self.pm;
        let mut n = p;
        for i in 0..3 {
            for j in 0..3 {
                n[i][j] = p[i][j] + dt * (p[i + 3][j] + p[i][j + 3]) + dt * dt * p[i + 3][j + 3];
                n[i][j + 3] = p[i][j + 3] + dt * p[i + 3][j + 3];
                n[i + 3][j] = p[i + 3][j] + dt * p[i + 3][j + 3];
            }
        }
        let q = self.g.accel_psd;
        for i in 0..3 {
            n[i][i] += q * dt * dt * dt / 3.0;
            n[i][i + 3] += q * dt * dt / 2.0;
            n[i + 3][i] += q * dt * dt / 2.0;
            n[i + 3][i + 3] += q * dt;
        }
        self.pm = n;
    }
    /// One scalar update: residual `resid` (measured - predicted) of a measurement whose gradient is `hp` in position
    /// and 0 in velocity, noise variance `r`. Joseph form. Returns false, changing nothing, if it is degenerate.
    #[allow(clippy::needless_range_loop)] // the mirror step reads n[i][j] and n[j][i] together
    pub fn scalar_update(&mut self, resid: f32, hp: V3, r: f32) -> bool {
        let h = [hp.x, hp.y, hp.z];
        let p = self.pm;
        let mut ph = [0.0f32; N];
        for (i, row) in p.iter().enumerate() {
            ph[i] = row[0] * h[0] + row[1] * h[1] + row[2] * h[2];
        }
        let s = h[0] * ph[0] + h[1] * ph[1] + h[2] * ph[2] + r;
        let ok = s > 0.0 && s.is_finite() && resid.is_finite(); // false for NaN
        if !ok {
            return false;
        }
        let k = ph.map(|v| v / s);
        for (xi, ki) in self.x.iter_mut().zip(&k) {
            *xi += ki * resid;
        }
        // A = I - k h^T. A P = P - k (P h)^T (P symmetric); then A P A^T = A P - (A P h) k^T; plus r k k^T.
        let mut ap = p;
        for (i, row) in ap.iter_mut().enumerate() {
            for (j, x) in row.iter_mut().enumerate() {
                *x -= k[i] * ph[j];
            }
        }
        let mut aph = [0.0f32; N];
        for (i, row) in ap.iter().enumerate() {
            aph[i] = row[0] * h[0] + row[1] * h[1] + row[2] * h[2];
        }
        let mut n = [[0.0f32; N]; N];
        for i in 0..N {
            for j in 0..N {
                n[i][j] = ap[i][j] - aph[i] * k[j] + r * k[i] * k[j];
            }
        }
        for i in 0..N {
            for j in i + 1..N {
                let m = 0.5 * (n[i][j] + n[j][i]);
                n[i][j] = m;
                n[j][i] = m;
            }
        }
        self.pm = n;
        true
    }
    /// Station `st`'s sweep `sw` of receiver `rx` at attitude estimate `q`: for every seen photodiode, its azimuth then
    /// its elevation, each a scalar update linearized at the estimate as it stands.
    pub fn update_sweep(&mut self, st: &Station, rx: &Receiver, sw: &Sweep, q: Quat) -> SweepUpdate {
        let r = self.g.sigma * self.g.sigma;
        let mut u = SweepUpdate::default();
        for i in 0..rx.n.min(MAX_SENSORS) {
            if !sw.seen[i] {
                continue;
            }
            let off = q.rotate(rx.sensors[i]);
            for axis in 0..2 {
                let applied = match angle_gradients(st, self.p() + off) {
                    Some(((az, el), (g_az, g_el))) => {
                        let (meas, pred, g) = if axis == 0 { (sw.angles[i].0, az, g_az) } else { (sw.angles[i].1, el, g_el) };
                        self.scalar_update(wrap(meas - pred), g, r)
                    }
                    None => false,
                };
                if applied {
                    u.used += 1;
                } else {
                    u.skipped += 1;
                }
            }
        }
        u
    }
}
