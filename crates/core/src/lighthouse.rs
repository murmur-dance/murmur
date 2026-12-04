//! Lighthouse yaw fix (E9-sim-lh, session 11, #29; registered in docs/EXPERIMENTS.md before this code existed): a heading
//! correction for the attitude estimator, from one base station's sweep of a receiver with spaced photodiodes. Every
//! number is PLACEHOLDER until E2 runs on the bench.
//!
//! The fit takes tilt from the estimate. To the sweep angles of the photodiodes the station saw, it fits the receiver
//! position (a nuisance, not used) and a turn of the estimate about world vertical: Gauss-Newton on 4 unknowns. It needs 3
//! photodiodes, so the fit has residual degrees of freedom to check. Angle model: two orthogonal sweep angles from one
//! point, taken at one instant, not LH2's two slanted planes and the time between them. The full pose (tilt from
//! Lighthouse) and the position estimator (E2) are not here.
use crate::estimator::Mahony;
use crate::math::{Quat, V3};
use core::f32::consts::{FRAC_PI_2, PI};

pub const MAX_SENSORS: usize = 4;
/// Gauss-Newton iterations per start.
pub const MAX_ITER: usize = 12;
/// Converged when the turn's step is below this, rad.
pub const STEP_TOL: f32 = 1e-5;
/// Starting turns, rad: 0 first; the rest only if 0 does not converge or fails the chi-square gate.
pub const STARTS: [f32; 4] = [0.0, FRAC_PI_2, PI, -FRAC_PI_2];

/// A base station.
#[derive(Clone, Copy, Debug)]
pub struct Station {
    pub origin: V3,
    /// Station frame to world. Station frame (right-handed): z toward the room, x left, y up.
    pub q: Quat,
}

impl Station {
    /// At `origin`, z axis toward `aim`, x axis horizontal. `aim` must not be straight above or below `origin`.
    pub fn looking_at(origin: V3, aim: V3) -> Station {
        let z = (aim - origin).normalized();
        let x = V3::new(0.0, 0.0, 1.0).cross(z).normalized();
        let y = z.cross(x);
        Station { origin, q: Quat::from_axes(x, y, z) }
    }
    /// World point `w` in the station frame.
    pub fn local(&self, w: V3) -> V3 {
        self.q.rotate_inv(w - self.origin)
    }
    /// Sweep angles of world point `w`: (azimuth atan2(x, z), elevation atan2(y, z)) in the station frame, rad.
    pub fn angles(&self, w: V3) -> (f32, f32) {
        let l = self.local(w);
        (libm::atan2f(l.x, l.z), libm::atan2f(l.y, l.z))
    }
}

/// The receiver: photodiode positions in the body frame, m. The first `n` exist.
#[derive(Clone, Copy, Debug)]
pub struct Receiver {
    pub sensors: [V3; MAX_SENSORS],
    pub n: usize,
}

impl Receiver {
    /// 4 photodiodes at the corners of a `len` (body x) by `wid` (body y) rectangle centred on the body origin.
    pub fn rectangle(len: f32, wid: f32) -> Receiver {
        let (a, b) = (0.5 * len, 0.5 * wid);
        Receiver { sensors: [V3::new(a, b, 0.0), V3::new(a, -b, 0.0), V3::new(-a, b, 0.0), V3::new(-a, -b, 0.0)], n: 4 }
    }
}

/// One station's sweep: each photodiode's angles (azimuth, elevation), rad, and whether the station saw it.
#[derive(Clone, Copy, Debug)]
pub struct Sweep {
    pub angles: [(f32, f32); MAX_SENSORS],
    pub seen: [bool; MAX_SENSORS],
}

/// The fit's and the fusion's parameters (firmware side).
#[derive(Clone, Copy, Debug)]
pub struct FixParams {
    /// Sweep-angle noise the fit assumes, rad (1 sd). PLACEHOLDER.
    pub sigma: f32,
    /// Fewest photodiodes a fix uses; at least 3 whatever this says. PLACEHOLDER.
    pub min_sensors: usize,
    /// Largest accepted predicted sd of the turn, rad. PLACEHOLDER.
    pub max_sd: f32,
    /// Largest accepted chi-square per residual degree of freedom (2n - 4). PLACEHOLDER.
    pub max_chi2: f32,
    /// Fraction of an accepted turn applied to the estimate, per fix. PLACEHOLDER.
    pub gain: f32,
}

impl Default for FixParams {
    /// The E9-sim-lh registration's values.
    fn default() -> Self {
        FixParams { sigma: 5e-4, min_sensors: 3, max_sd: 0.3, max_chi2: 9.0, gain: 0.05 }
    }
}

/// An accepted fix.
#[derive(Clone, Copy, Debug)]
pub struct YawFix {
    /// Turn about world vertical that carries the estimate onto the sweep (truth ~ R_z(delta) q_est), rad, in (-pi, pi].
    pub delta: f32,
    /// Predicted sd of `delta`, rad: sigma sqrt((J^T J)^-1)_dd.
    pub sd: f32,
    /// Chi-square per residual degree of freedom at the assumed sigma.
    pub chi2: f32,
    /// Photodiodes used.
    pub used: usize,
    /// Fitted receiver position (the nuisance), world, m.
    pub p: V3,
}

/// Angle wrapped to (-pi, pi].
pub fn wrap(a: f32) -> f32 {
    let t = 2.0 * PI;
    let mut r = a - t * libm::floorf(a / t);
    if r > PI {
        r -= t;
    }
    r
}

fn rot_z(v: V3, d: f32) -> V3 {
    let (s, c) = (libm::sinf(d), libm::cosf(d));
    V3::new(c * v.x - s * v.y, s * v.x + c * v.y, v.z)
}

/// Normal equations J^T J, J^T r and the residual sum of squares at (p, d). `c`: photodiode offsets, world, per the
/// estimate; `meas`: their measured angles.
fn normal_eq(st: &Station, c: &[V3], meas: &[(f32, f32)], p: V3, d: f32) -> ([[f32; 4]; 4], [f32; 4], f32) {
    let mut a = [[0.0f32; 4]; 4];
    let mut b = [0.0f32; 4];
    let mut sq = 0.0f32;
    for (ci, &(ma, me)) in c.iter().zip(meas) {
        let off = rot_z(*ci, d);
        let l = st.local(p + off);
        let (az, el) = (libm::atan2f(l.x, l.z), libm::atan2f(l.y, l.z));
        // Gradients of each angle with respect to the station-frame point, then the world point (grad_w = R grad_l).
        let gl_az = V3::new(l.z, 0.0, -l.x) * (1.0 / (l.x * l.x + l.z * l.z));
        let gl_el = V3::new(0.0, l.z, -l.y) * (1.0 / (l.y * l.y + l.z * l.z));
        let dw_dd = V3::new(-off.y, off.x, 0.0);
        for (gl, r) in [(gl_az, ma - az), (gl_el, me - el)] {
            let g = st.q.rotate(gl);
            let j = [g.x, g.y, g.z, g.dot(dw_dd)];
            for (u, ju) in j.iter().enumerate() {
                b[u] += ju * r;
                for (v, jv) in j.iter().enumerate() {
                    a[u][v] += ju * jv;
                }
            }
            sq += r * r;
        }
    }
    (a, b, sq)
}

/// Solve the 4 x 4 system by Gaussian elimination with partial pivoting; `None` if it is singular.
fn solve4(mut a: [[f32; 4]; 4], mut b: [f32; 4]) -> Option<[f32; 4]> {
    let scale = a.iter().flatten().fold(0.0f32, |m, x| m.max(libm::fabsf(*x)));
    if scale.is_nan() || scale <= 0.0 {
        return None;
    }
    for col in 0..4 {
        let piv = (col..4).max_by(|&i, &j| libm::fabsf(a[i][col]).total_cmp(&libm::fabsf(a[j][col])))?;
        let pv = libm::fabsf(a[piv][col]);
        if pv.is_nan() || pv <= 1e-12 * scale {
            return None;
        }
        a.swap(col, piv);
        b.swap(col, piv);
        for row in col + 1..4 {
            let f = a[row][col] / a[col][col];
            let pivot_row = a[col];
            for (x, p) in a[row][col..].iter_mut().zip(&pivot_row[col..]) {
                *x -= f * p;
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0f32; 4];
    for row in (0..4).rev() {
        let mut s = b[row];
        for k in row + 1..4 {
            s -= a[row][k] * x[k];
        }
        x[row] = s / a[row][row];
    }
    Some(x)
}

/// Gauss-Newton from (p0, d0): (p, d, residual sum of squares, (J^T J)^-1_dd) if the turn's step fell below `STEP_TOL`
/// within `MAX_ITER` iterations.
fn gauss_newton(st: &Station, c: &[V3], meas: &[(f32, f32)], p0: V3, d0: f32) -> Option<(V3, f32, f32, f32)> {
    let (mut p, mut d) = (p0, d0);
    for _ in 0..MAX_ITER {
        let (a, b, _) = normal_eq(st, c, meas, p, d);
        let dx = solve4(a, b)?;
        if !dx.iter().all(|x| x.is_finite()) {
            return None;
        }
        p = p + V3::new(dx[0], dx[1], dx[2]);
        d += dx[3];
        if libm::fabsf(dx[3]) < STEP_TOL {
            let (a, _, sq) = normal_eq(st, c, meas, p, d);
            let col = solve4(a, [0.0, 0.0, 0.0, 1.0])?;
            return Some((p, d, sq, col[3]));
        }
    }
    None
}

/// The heading fix from one station's sweep, or `None` if it saw too few photodiodes, the fit did not converge, or a
/// gate failed. Session 11's fit (E9-sim-lh), kept unchanged as the E9-sim-lh2 control. Its two defects (#30): a failed
/// inverse gets sd 0 and passes the sd gate, and the sd gate, evaluated at the fitted point, selects on the noise. See
/// `yaw_fix_gated`. `q_est`: the attitude estimate (its tilt is taken as true); `p0`: the starting position for the fit.
pub fn yaw_fix(st: &Station, rx: &Receiver, sw: &Sweep, q_est: Quat, p0: V3, fp: &FixParams) -> Option<YawFix> {
    let mut c = [V3::ZERO; MAX_SENSORS];
    let mut meas = [(0.0f32, 0.0f32); MAX_SENSORS];
    let mut m = 0;
    for i in 0..rx.n.min(MAX_SENSORS) {
        if sw.seen[i] {
            c[m] = q_est.rotate(rx.sensors[i]);
            meas[m] = sw.angles[i];
            m += 1;
        }
    }
    if m < fp.min_sensors.max(3) {
        return None;
    }
    let dof = (2 * m - 4) as f32;
    let mut best: Option<(V3, f32, f32, f32)> = None;
    for (k, &d0) in STARTS.iter().enumerate() {
        if let Some(sol) = gauss_newton(st, &c[..m], &meas[..m], p0, d0) {
            if best.is_none_or(|b| sol.2 < b.2) {
                best = Some(sol);
            }
        }
        let sigma2 = fp.sigma * fp.sigma;
        if k == 0 && best.is_some_and(|b| b.2 / sigma2 / dof <= fp.max_chi2) {
            break;
        }
    }
    let (p, d, sq, inv) = best?;
    let chi2 = sq / (fp.sigma * fp.sigma) / dof;
    let sd = fp.sigma * libm::sqrtf(inv.max(0.0));
    let pass = chi2 <= fp.max_chi2 && sd <= fp.max_sd; // false for NaN
    if !pass {
        return None;
    }
    Some(YawFix { delta: wrap(d), sd, chi2, used: m, p })
}

/// Largest accepted distance of the fitted position from the fit's start, m (E9-sim-lh2, #30). PLACEHOLDER: about 6 range
/// sd of one nominal sweep.
pub const MAX_JUMP: f32 = 1.0;

/// Why `yaw_fix_gated` rejected a sweep, in the order the gates run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reject {
    /// Fewer photodiodes seen than the fit needs.
    TooFew,
    /// The prior-point sd is not finite and positive, or above `max_sd`.
    PriorSd,
    /// No start converged.
    NoFit,
    /// Chi-square per residual degree of freedom above `max_chi2`.
    Chi2,
    /// (J^T J)^-1_dd at the solution is not finite and positive: the fit failed.
    Inverse,
    /// The fitted position is more than `MAX_JUMP` from the start.
    Position,
}

impl Reject {
    pub const ALL: [Reject; 6] = [Reject::TooFew, Reject::PriorSd, Reject::NoFit, Reject::Chi2, Reject::Inverse, Reject::Position];
    /// Position in `ALL`.
    pub fn index(self) -> usize {
        self as usize
    }
}

/// E9-sim-lh2 (session 13, #30; registered in docs/EXPERIMENTS.md before this code): `yaw_fix` with its two defects fixed.
/// - The sd gate is evaluated at the prior point: the start `p0` and the estimate's heading (turn 0), with the photodiodes
///   this sweep saw. J^T J does not depend on the measured angles, so the gate depends on the geometry and the estimate,
///   not on this sweep's noise, and cannot select on its error. (`yaw_fix` evaluates it at the fitted point.)
/// - A solution whose (J^T J)^-1_dd is not finite and positive is a failed fit and is rejected. (`yaw_fix` clamps it to 0,
///   which passes its sd gate.)
/// - A fitted position more than `MAX_JUMP` from `p0` is rejected.
///
/// The fit itself (unknowns, Gauss-Newton, starts, convergence and chi-square gate) is `yaw_fix`'s. The result's `sd` is the
/// prior-point sd.
pub fn yaw_fix_gated(st: &Station, rx: &Receiver, sw: &Sweep, q_est: Quat, p0: V3, fp: &FixParams) -> Result<YawFix, Reject> {
    let mut c = [V3::ZERO; MAX_SENSORS];
    let mut meas = [(0.0f32, 0.0f32); MAX_SENSORS];
    let mut m = 0;
    for i in 0..rx.n.min(MAX_SENSORS) {
        if sw.seen[i] {
            c[m] = q_est.rotate(rx.sensors[i]);
            meas[m] = sw.angles[i];
            m += 1;
        }
    }
    if m < fp.min_sensors.max(3) {
        return Err(Reject::TooFew);
    }
    let (a0, _, _) = normal_eq(st, &c[..m], &meas[..m], p0, 0.0);
    let inv0 = solve4(a0, [0.0, 0.0, 0.0, 1.0]).map_or(f32::NAN, |x| x[3]);
    if !(inv0 > 0.0 && inv0.is_finite()) {
        return Err(Reject::PriorSd);
    }
    let sd0 = fp.sigma * libm::sqrtf(inv0);
    let informative = sd0 <= fp.max_sd; // false for NaN
    if !informative {
        return Err(Reject::PriorSd);
    }
    let dof = (2 * m - 4) as f32;
    let sigma2 = fp.sigma * fp.sigma;
    let mut best: Option<(V3, f32, f32, f32)> = None;
    for (k, &d0) in STARTS.iter().enumerate() {
        if let Some(sol) = gauss_newton(st, &c[..m], &meas[..m], p0, d0) {
            if best.is_none_or(|b| sol.2 < b.2) {
                best = Some(sol);
            }
        }
        if k == 0 && best.is_some_and(|b| b.2 / sigma2 / dof <= fp.max_chi2) {
            break;
        }
    }
    let (p, d, sq, inv) = best.ok_or(Reject::NoFit)?;
    let chi2 = sq / sigma2 / dof;
    let consistent = chi2 <= fp.max_chi2; // false for NaN
    if !consistent {
        return Err(Reject::Chi2);
    }
    if !(inv > 0.0 && inv.is_finite()) {
        return Err(Reject::Inverse);
    }
    let near = (p - p0).norm() <= MAX_JUMP; // false for NaN
    if !near {
        return Err(Reject::Position);
    }
    Ok(YawFix { delta: wrap(d), sd: sd0, chi2, used: m, p })
}

/// Apply an accepted fix: turn the estimate about world vertical by `fp.gain * fix.delta`.
pub fn fuse(m: &mut Mahony, fix: &YawFix, fp: &FixParams) {
    m.turn_heading(fp.gain * fix.delta);
}
