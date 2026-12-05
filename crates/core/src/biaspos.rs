//! Position, tilt and gyro-bias estimator (E2-sim-bias, session 20, #53; registered in docs/EXPERIMENTS.md, commit
//! 5a4e4f0, before this code existed). E2-sim-out's 8-state filter (`crate::tiltpos`, unchanged) plus db, the error of the
//! attitude estimator's gyro-bias estimate, body frame: x = (p, v, theta, db), 11 states. If the bias estimate is short of
//! the true bias by db, the attitude estimate turns by an extra db, so the tilt correction drifts as
//! theta_dot = -[R(q_est) db]_xy. The bias states have no measurement of their own: the sweeps correct theta, and db follows
//! through the covariance those dynamics build. After each station's sweep the caller turns the attitude estimate by
//! `take_tilt` (`Mahony::rotate_world`) and adds `take_bias` to its bias estimate (`Mahony::add_bias`). Every number is
//! PLACEHOLDER.
//!
//! Not here: heading as a state (the row of R(q_est) db about vertical is dropped; the yaw fix keeps heading),
//! accelerometer bias, an innovation gate.
use crate::control::GRAVITY;
use crate::lighthouse::{wrap, Receiver, Station, Sweep, MAX_SENSORS};
use crate::math::{Quat, V3};
use crate::position::{angle_gradients, SweepUpdate};

/// State size: position, velocity (world frame), the world-frame tilt correction about x and y, the gyro-bias error (body).
pub const N: usize = 11;
pub type Mat = [[f32; N]; N];

#[derive(Clone, Copy, Debug)]
pub struct BiasPosParams {
    /// White-acceleration process noise per axis, m^2/s^3. PLACEHOLDER.
    pub accel_psd: f32,
    /// Tilt random walk per axis, rad^2/s. PLACEHOLDER.
    pub tilt_psd: f32,
    /// Gyro-bias random walk per axis, rad^2/s^3. PLACEHOLDER.
    pub bias_psd: f32,
    /// Sweep-angle noise the update assumes, rad (1 sd). PLACEHOLDER.
    pub sigma: f32,
    /// Starting sd: position axis m, velocity axis m/s, tilt axis rad, bias axis rad/s.
    pub p0_sd: f32,
    pub v0_sd: f32,
    pub tilt0_sd: f32,
    pub bias0_sd: f32,
}

impl Default for BiasPosParams {
    /// The E2-sim-bias registration's values (E2-sim-out's, plus the bias states').
    fn default() -> Self {
        BiasPosParams { accel_psd: 1e-4, tilt_psd: 1e-5, bias_psd: 1e-8, sigma: 5e-4, p0_sd: 1.0, v0_sd: 1.0, tilt0_sd: 0.02, bias0_sd: 0.02 }
    }
}

/// x cross v and y cross v: the derivative of theta cross v with respect to theta_x and theta_y.
fn tilt_jac(v: V3) -> (V3, V3) {
    (V3::new(0.0, -v.z, v.y), V3::new(v.z, 0.0, -v.x))
}

/// The x and y rows of R(q) (body to world), 2 x 3.
fn xy_rows(q: Quat) -> [[f32; 3]; 2] {
    let (c0, c1, c2) = (q.rotate(V3::new(1.0, 0.0, 0.0)), q.rotate(V3::new(0.0, 1.0, 0.0)), q.rotate(V3::new(0.0, 0.0, 1.0)));
    [[c0.x, c1.x, c2.x], [c0.y, c1.y, c2.y]]
}

#[derive(Clone, Copy, Debug)]
pub struct BiasPosEstimator {
    pub g: BiasPosParams,
    x: [f32; N],
    pm: Mat,
}

impl BiasPosEstimator {
    /// Start at position `p0`, velocity `v0`, zero tilt correction and zero bias error.
    pub fn new(g: BiasPosParams, p0: V3, v0: V3) -> Self {
        let mut pm = [[0.0f32; N]; N];
        for i in 0..3 {
            pm[i][i] = g.p0_sd * g.p0_sd;
            pm[i + 3][i + 3] = g.v0_sd * g.v0_sd;
            pm[8 + i][8 + i] = g.bias0_sd * g.bias0_sd;
        }
        pm[6][6] = g.tilt0_sd * g.tilt0_sd;
        pm[7][7] = g.tilt0_sd * g.tilt0_sd;
        let mut x = [0.0f32; N];
        x[..6].copy_from_slice(&[p0.x, p0.y, p0.z, v0.x, v0.y, v0.z]);
        BiasPosEstimator { g, x, pm }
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
    /// The gyro-bias error not yet applied to the attitude estimator's bias, body frame, rad/s.
    pub fn bias_err(&self) -> V3 {
        V3::new(self.x[8], self.x[9], self.x[10])
    }
    /// The covariance, rows and columns in the order (p, v, theta, db).
    pub fn cov(&self) -> Mat {
        self.pm
    }
    /// Hand the tilt correction to the attitude estimate (`Mahony::rotate_world`): returns theta and zeroes it.
    pub fn take_tilt(&mut self) -> V3 {
        let t = self.tilt();
        self.x[6] = 0.0;
        self.x[7] = 0.0;
        t
    }
    /// Hand the bias error to the attitude estimator (`Mahony::add_bias`): returns db and zeroes it.
    pub fn take_bias(&mut self) -> V3 {
        let b = self.bias_err();
        self.x[8] = 0.0;
        self.x[9] = 0.0;
        self.x[10] = 0.0;
        b
    }
    /// Advance by `dt` on one accelerometer reading (body frame, m/s^2) taken at attitude estimate `q`.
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
        let b = xy_rows(q);
        let db = self.bias_err();
        for r in 0..2 {
            self.x[6 + r] -= dt * (b[r][0] * db.x + b[r][1] * db.y + b[r][2] * db.z);
        }
        // F: E2-sim-out's blocks, plus F[theta][db] = -dt B, F[v][db] = -dt^2/2 G B, F[p][db] = -dt^3/6 G B.
        let (gx, gy) = tilt_jac(u);
        let g = [[gx.x, gy.x], [gx.y, gy.y], [gx.z, gy.z]];
        let mut gb = [[0.0f32; 3]; 3];
        for i in 0..3 {
            for c in 0..3 {
                gb[i][c] = g[i][0] * b[0][c] + g[i][1] * b[1][c];
            }
        }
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
            for c in 0..3 {
                f[i][8 + c] = -dt * dt * dt / 6.0 * gb[i][c];
                f[i + 3][8 + c] = -0.5 * dt * dt * gb[i][c];
            }
        }
        for r in 0..2 {
            for c in 0..3 {
                f[6 + r][8 + c] = -dt * b[r][c];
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
            n[8 + i][8 + i] += self.g.bias_psd * dt;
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
    /// One scalar update: residual `resid` (measured - predicted), gradient `h` over the state, noise variance `r`.
    /// Joseph form. Returns false, changing nothing, if it is degenerate.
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
    /// Station `st`'s sweep `sw` of receiver `rx` at attitude estimate `q`: E2-sim-out's per-photodiode updates, with zero
    /// gradient in the bias states.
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
                        let h = [g.x, g.y, g.z, 0.0, 0.0, 0.0, g.dot(dx), g.dot(dy), 0.0, 0.0, 0.0];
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
