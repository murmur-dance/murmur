//! Position and tilt estimator (E2-sim-out, session 19, #46; registered in docs/EXPERIMENTS.md, commit 8059205, before
//! this code existed). E2-sim's linear Kalman filter on position and velocity (`crate::position`, unchanged), plus a
//! small world-frame tilt correction theta = (theta_x, theta_y) of the attitude estimate: the true attitude is about
//! R(theta) q_est. The accelerometer, rotated by the attitude estimate, drives it; the Lighthouse sweep angles correct all
//! eight states. After each station's sweep the caller turns the attitude estimate by `take_tilt` in the world frame
//! (`Mahony::rotate_world`), which zeroes theta: so the tilt error a sustained turn leaks into the attitude estimate is
//! corrected from the sweeps, and the accelerometer no longer has to supply "up" in flight. Every number is PLACEHOLDER.
//!
//! Not here: heading as a state (the Lighthouse yaw fix keeps it), gyro- or accelerometer-bias states, an innovation
//! gate, LH2's two slanted planes.
use crate::control::GRAVITY;
use crate::lighthouse::{wrap, Receiver, Station, Sweep, MAX_SENSORS};
use crate::math::{Quat, V3};
use crate::position::{angle_gradients, SweepUpdate};

/// State size: position, velocity (world frame), then the world-frame tilt correction about x and y.
pub const N: usize = 8;
pub type Mat = [[f32; N]; N];

#[derive(Clone, Copy, Debug)]
pub struct TiltPosParams {
    /// White-acceleration process noise per axis, m^2/s^3. PLACEHOLDER.
    pub accel_psd: f32,
    /// Tilt random walk per axis, rad^2/s. PLACEHOLDER (4x the sim gyro noise's angle random walk).
    pub tilt_psd: f32,
    /// Sweep-angle noise the update assumes, rad (1 sd). PLACEHOLDER (the fit's `FixParams::sigma`).
    pub sigma: f32,
    /// Starting sd of each position axis, m; each velocity axis, m/s; each tilt axis, rad.
    pub p0_sd: f32,
    pub v0_sd: f32,
    pub tilt0_sd: f32,
}

impl Default for TiltPosParams {
    /// The E2-sim-out registration's values.
    fn default() -> Self {
        TiltPosParams { accel_psd: 1e-4, tilt_psd: 1e-5, sigma: 5e-4, p0_sd: 1.0, v0_sd: 1.0, tilt0_sd: 0.02 }
    }
}

/// x cross v and y cross v: the derivative of theta cross v with respect to theta_x and theta_y.
fn tilt_jac(v: V3) -> (V3, V3) {
    (V3::new(0.0, -v.z, v.y), V3::new(v.z, 0.0, -v.x))
}

#[derive(Clone, Copy, Debug)]
pub struct TiltPosEstimator {
    pub g: TiltPosParams,
    x: [f32; N],
    pm: Mat,
}

impl TiltPosEstimator {
    /// Start at position `p0`, velocity `v0` and zero tilt correction.
    pub fn new(g: TiltPosParams, p0: V3, v0: V3) -> Self {
        let mut pm = [[0.0f32; N]; N];
        for i in 0..3 {
            pm[i][i] = g.p0_sd * g.p0_sd;
            pm[i + 3][i + 3] = g.v0_sd * g.v0_sd;
        }
        pm[6][6] = g.tilt0_sd * g.tilt0_sd;
        pm[7][7] = g.tilt0_sd * g.tilt0_sd;
        TiltPosEstimator { g, x: [p0.x, p0.y, p0.z, v0.x, v0.y, v0.z, 0.0, 0.0], pm }
    }
    /// Estimated position (the body origin: IMU and centre of mass), world, m.
    pub fn p(&self) -> V3 {
        V3::new(self.x[0], self.x[1], self.x[2])
    }
    /// Estimated velocity, world, m/s.
    pub fn v(&self) -> V3 {
        V3::new(self.x[3], self.x[4], self.x[5])
    }
    /// The tilt correction not yet applied to the attitude estimate, world frame, rad (z = 0).
    pub fn tilt(&self) -> V3 {
        V3::new(self.x[6], self.x[7], 0.0)
    }
    /// The covariance, rows and columns in the order (p, v, theta).
    pub fn cov(&self) -> Mat {
        self.pm
    }
    /// Hand the tilt correction to the attitude estimate: returns theta and sets it to zero. The caller turns the
    /// estimate by it in the world frame (`Mahony::rotate_world`). P is kept.
    pub fn take_tilt(&mut self) -> V3 {
        let t = self.tilt();
        self.x[6] = 0.0;
        self.x[7] = 0.0;
        t
    }
    /// Advance by `dt` on one accelerometer reading (body frame, m/s^2) taken at attitude estimate `q`. The world
    /// acceleration is (I + [theta]x) R(q) accel - g z.
    #[allow(clippy::needless_range_loop)]
    pub fn predict(&mut self, accel: V3, q: Quat, dt: f32) {
        let u = q.rotate(accel);
        let th = self.tilt();
        let a = u + th.cross(u) - V3::new(0.0, 0.0, GRAVITY);
        let a = [a.x, a.y, a.z];
        for (i, ai) in a.iter().enumerate() {
            self.x[i] += self.x[i + 3] * dt + 0.5 * ai * dt * dt;
            self.x[i + 3] += ai * dt;
        }
        // F = [[I, dt I, dt^2/2 G], [0, I, dt G], [0, 0, I]], G = [x cross u, y cross u].
        let (gx, gy) = tilt_jac(u);
        let g = [[gx.x, gy.x], [gx.y, gy.y], [gx.z, gy.z]];
        let mut f = [[0.0f32; N]; N];
        for i in 0..N {
            f[i][i] = 1.0;
        }
        for i in 0..3 {
            f[i][i + 3] = dt;
            for c in 0..2 {
                f[i][6 + c] = 0.5 * dt * dt * g[i][c];
                f[i + 3][6 + c] = dt * g[i][c];
            }
        }
        let p = self.pm;
        let mut fp = [[0.0f32; N]; N];
        for i in 0..N {
            for j in 0..N {
                let mut s = 0.0;
                for k in 0..N {
                    s += f[i][k] * p[k][j];
                }
                fp[i][j] = s;
            }
        }
        let mut n = [[0.0f32; N]; N];
        for i in 0..N {
            for j in 0..N {
                let mut s = 0.0;
                for k in 0..N {
                    s += fp[i][k] * f[j][k];
                }
                n[i][j] = s;
            }
        }
        let q = self.g.accel_psd;
        for i in 0..3 {
            n[i][i] += q * dt * dt * dt / 3.0;
            n[i][i + 3] += q * dt * dt / 2.0;
            n[i + 3][i] += q * dt * dt / 2.0;
            n[i + 3][i + 3] += q * dt;
        }
        n[6][6] += self.g.tilt_psd * dt;
        n[7][7] += self.g.tilt_psd * dt;
        for i in 0..N {
            for j in i + 1..N {
                let m = 0.5 * (n[i][j] + n[j][i]);
                n[i][j] = m;
                n[j][i] = m;
            }
        }
        self.pm = n;
    }
    /// One scalar update: residual `resid` (measured - predicted) of a measurement with gradient `h` over the state,
    /// noise variance `r`. Joseph form. Returns false, changing nothing, if it is degenerate.
    #[allow(clippy::needless_range_loop)]
    pub fn scalar_update(&mut self, resid: f32, h: [f32; N], r: f32) -> bool {
        let p = self.pm;
        let mut ph = [0.0f32; N];
        for i in 0..N {
            ph[i] = (0..N).map(|j| p[i][j] * h[j]).sum();
        }
        let s = (0..N).map(|i| h[i] * ph[i]).sum::<f32>() + r;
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
        for i in 0..N {
            for j in 0..N {
                ap[i][j] -= k[i] * ph[j];
            }
        }
        let mut aph = [0.0f32; N];
        for i in 0..N {
            aph[i] = (0..N).map(|j| ap[i][j] * h[j]).sum();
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
    /// its elevation, each a scalar update linearized at the estimate as it stands. The photodiode's world point is
    /// p + (I + [theta]x) R(q) s_i, so the gradient in theta is the lever arm.
    pub fn update_sweep(&mut self, st: &Station, rx: &Receiver, sw: &Sweep, q: Quat) -> SweepUpdate {
        let r = self.g.sigma * self.g.sigma;
        let mut u = SweepUpdate::default();
        for i in 0..rx.n.min(MAX_SENSORS) {
            if !sw.seen[i] {
                continue;
            }
            let off = q.rotate(rx.sensors[i]);
            let (dx, dy) = tilt_jac(off);
            for axis in 0..2 {
                let w = self.p() + off + self.tilt().cross(off);
                let applied = match angle_gradients(st, w) {
                    Some(((az, el), (g_az, g_el))) => {
                        let (meas, pred, g) = if axis == 0 { (sw.angles[i].0, az, g_az) } else { (sw.angles[i].1, el, g_el) };
                        let h = [g.x, g.y, g.z, 0.0, 0.0, 0.0, g.dot(dx), g.dot(dy)];
                        self.scalar_update(wrap(meas - pred), h, r)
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
