//! REF-bench analyses (session 17, #42), registered in docs/EXPERIMENTS.md ("REF-bench registration", 7b205da) before
//! this code. They read reference-platform logs decoded by `cflog`. Domain: bench, reference platform (Crazyflie 2.1
//! Brushless): its parts, not murmur's. Nothing here has seen a real log yet.
use crate::cflog::Log;

/// g used to convert the Crazyflie's `acc.*` [g] to m/s^2.
pub const G: f64 = 9.81;
/// The registered logging rate.
pub const PERIOD_US: u64 = 1000;
/// A step over this many periods is a gap (1.5 ms at 1 kHz).
pub const GAP_TOL: f64 = 1.5;
/// More than this share of missing samples voids the log.
pub const MAX_MISSING: f64 = 0.001;
pub const EVENT: &str = "fixedFrequency";

/// Why a log cannot be used for a REF measurement.
#[derive(Clone, Debug, PartialEq)]
pub enum Void {
    /// The log is an in-memory test fixture and `allow_synthetic` was not set.
    Synthetic,
    Truncated,
    MissingEvent(&'static str),
    MissingVar(String),
    /// Share of samples missing, over `MAX_MISSING`.
    Gaps(f64),
    Backwards(usize),
    TooShort { samples: usize, need: usize },
}

/// The fail-closed checks every REF measurement runs: not a fixture (unless allowed), not truncated, the
/// `fixedFrequency` event present with every needed variable, at most 0.1% of samples missing, no timestamp going back.
pub fn check(log: &Log, vars: &[&str], allow_synthetic: bool) -> Result<(), Void> {
    if log.synthetic() && !allow_synthetic {
        return Err(Void::Synthetic);
    }
    if log.truncated {
        return Err(Void::Truncated);
    }
    if log.event(EVENT).is_none() {
        return Err(Void::MissingEvent(EVENT));
    }
    for v in vars {
        if log.column(EVENT, v).is_none() {
            return Err(Void::MissingVar(v.to_string()));
        }
    }
    let g = log.gaps(EVENT, PERIOD_US, GAP_TOL).expect("event checked above");
    if g.backwards > 0 {
        return Err(Void::Backwards(g.backwards));
    }
    let ok = g.missing_share <= MAX_MISSING; // false for NaN (no records)
    if !ok {
        return Err(Void::Gaps(g.missing_share));
    }
    Ok(())
}

/// Overlapping Allan deviation of rate samples `x` taken every `dt` s, at cluster size `m` (tau = m dt); NaN if there are
/// fewer than 2m + 1 samples. sigma^2 = sum_k (theta_{k+2m} - 2 theta_{k+m} + theta_k)^2 / (2 tau^2 (N - 2m)), with theta
/// the integrated signal (theta_0 = 0, theta_{k+1} = theta_k + x_k dt) and k = 0..N - 2m, N + 1 points of theta.
pub fn allan(x: &[f64], dt: f64, m: usize) -> f64 {
    let n = x.len();
    if m == 0 || n < 2 * m + 1 {
        return f64::NAN;
    }
    let mut theta = Vec::with_capacity(n + 1);
    theta.push(0.0f64);
    for v in x {
        theta.push(theta.last().unwrap() + v * dt);
    }
    let tau = m as f64 * dt;
    let terms = n + 1 - 2 * m;
    let mut s = 0.0f64;
    for k in 0..terms {
        let d = theta[k + 2 * m] - 2.0 * theta[k + m] + theta[k];
        s += d * d;
    }
    (s / (2.0 * tau * tau * terms as f64)).sqrt()
}

/// White-noise density from the Allan deviation, as registered: N = sigma(1 s), valid if the log-log slope between
/// tau = 0.1 s and 1 s is -0.5 +- 0.1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Density {
    pub sigma_01: f64,
    pub sigma_1: f64,
    pub slope: f64,
    /// N, in the signal's unit per sqrt(Hz); `None` if the slope is outside -0.5 +- 0.1.
    pub n: Option<f64>,
}

pub fn density(x: &[f64], dt: f64) -> Density {
    let (m01, m1) = ((0.1 / dt).round() as usize, (1.0 / dt).round() as usize);
    let (s01, s1) = (allan(x, dt, m01), allan(x, dt, m1));
    let slope = (s1 / s01).log10() / ((m1 as f64) / (m01 as f64)).log10();
    let white = (slope + 0.5).abs() <= 0.1; // false for NaN
    Density { sigma_01: s01, sigma_1: s1, slope, n: if white { Some(s1) } else { None } }
}

/// The Allan deviation's minimum over log-spaced tau from 10 dt to a tenth of the record (8 per decade), and its tau.
pub fn instability(x: &[f64], dt: f64) -> (f64, f64) {
    let (lo, hi) = (10usize, x.len() / 10);
    let mut best = (f64::NAN, f64::NAN);
    let mut k = 0;
    loop {
        let m = (lo as f64 * 10f64.powf(k as f64 / 8.0)).round() as usize;
        if m > hi {
            break;
        }
        let s = allan(x, dt, m);
        if best.0.is_nan() || s < best.0 {
            best = (s, m as f64 * dt);
        }
        k += 1;
    }
    best
}

/// One axis of the REF-imu still log, in rad/s (gyro) or m/s^2 (accelerometer).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxisStill {
    pub mean: f64,
    pub density: Density,
    /// Equivalent sd per 1 kHz sample, N sqrt(1000): what the sim's PLACEHOLDERs are.
    pub per_sample: Option<f64>,
    pub instability: (f64, f64),
}

#[derive(Clone, Debug, PartialEq)]
pub struct ImuStill {
    pub samples: usize,
    pub seconds: f64,
    pub gyro: [AxisStill; 3],
    pub acc: [AxisStill; 3],
    /// `baro.temp` min and max, if logged.
    pub temp: Option<(f64, f64)>,
}

pub const IMU_VARS: [&str; 6] = ["gyro.x", "gyro.y", "gyro.z", "acc.x", "acc.y", "acc.z"];

/// REF-imu, still log: per axis the mean, noise density, per-sample equivalent and bias instability. Units converted
/// from the Crazyflie's deg/s and g. The time step is the registered 1 ms (the gap check bounds the deviation from it).
pub fn imu_still(log: &Log, allow_synthetic: bool) -> Result<ImuStill, Void> {
    check(log, &IMU_VARS, allow_synthetic)?;
    let dt = PERIOD_US as f64 * 1e-6;
    let need = (20.0 / dt) as usize;
    let col = |v: &str| log.column(EVENT, v).unwrap();
    let (t, _) = col("gyro.x");
    if t.len() < need {
        return Err(Void::TooShort { samples: t.len(), need });
    }
    let axis = |v: &str, scale: f64| {
        let x: Vec<f64> = col(v).1.iter().map(|a| a * scale).collect();
        let mean = x.iter().sum::<f64>() / x.len() as f64;
        let d = density(&x, dt);
        AxisStill { mean, density: d, per_sample: d.n.map(|n| n * (1.0 / dt).sqrt()), instability: instability(&x, dt) }
    };
    let rad = std::f64::consts::PI / 180.0;
    let temp = log.column(EVENT, "baro.temp").map(|(_, v)| v.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(*x), b.max(*x))));
    Ok(ImuStill {
        samples: t.len(),
        seconds: (t[t.len() - 1] - t[0]) as f64 * 1e-6,
        gyro: [axis("gyro.x", rad), axis("gyro.y", rad), axis("gyro.z", rad)],
        acc: [axis("acc.x", G), axis("acc.y", G), axis("acc.z", G)],
        temp,
    })
}

/// REF-imu, six-face log: per axis, the accelerometer bias (m/s^2) as half the sum of the face-up and face-down means.
/// `faces[a]` = (mean of axis a's reading with that axis up, with it down), in g.
pub fn accel_bias(faces: [(f64, f64); 3]) -> [f64; 3] {
    faces.map(|(up, down)| 0.5 * (up + down) * G)
}

/// The mean of `var` over a log that passes `check`, in the log's units (for the six-face logs).
pub fn mean_of(log: &Log, var: &str, allow_synthetic: bool) -> Result<f64, Void> {
    check(log, &[var], allow_synthetic)?;
    let (_, v) = log.column(EVENT, var).unwrap();
    Ok(v.iter().sum::<f64>() / v.len() as f64)
}

