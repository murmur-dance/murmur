//! murmur-sim's live runs behind a hand-written C ABI (#57), for `wasm32-unknown-unknown`. The ABI is documented in
//! `crates/wasm/README.md`; this file and that one change together. The same functions are an ordinary Rust API on
//! the native target, which is how the identity check drives both builds through the same calls.
//!
//! Everything here runs `murmur_sim::live::Live`, held to the record's `simulate` by `sim/tests/live.rs`. A live run
//! is not a result of record.
use murmur_core::math::V3;
use murmur_sim::live::{Live, LiveAttitude, LiveConfig};
use std::sync::Mutex;

/// Bumped whenever an export, a key or the state row changes meaning.
pub const ABI_VERSION: u32 = 1;
/// f32s in a state row (`sim_state`).
pub const STATE_LEN: usize = 28;

pub const OK: i32 = 0;
pub const ERR_HANDLE: i32 = -1;
pub const ERR_KEY: i32 = -2;
pub const ERR_STARTED: i32 = -3;
pub const ERR_VALUE: i32 = -4;

/// Keys for `sim_set` / `sim_get`. 1-9 are fixed once the run has taken a step; 10 and up can change between steps.
pub mod key {
    pub const THROW_INDEX: u32 = 1;
    pub const NOISE_SEED: u32 = 2;
    pub const ARM_DELAY: u32 = 3;
    pub const ATTITUDE: u32 = 4;
    pub const GYRO_NOISE: u32 = 5;
    pub const KP_XY: u32 = 10;
    pub const KD_XY: u32 = 11;
    pub const KI_XY: u32 = 12;
    pub const KP_Z: u32 = 13;
    pub const KD_Z: u32 = 14;
    pub const KI_Z: u32 = 15;
    pub const MAX_TILT: u32 = 16;
    pub const MAX_ACCEL_XY: u32 = 17;
    pub const I_LIMIT: u32 = 18;
    pub const I_ZONE: u32 = 19;
    pub const KQ: u32 = 20;
    pub const MAX_RATE: u32 = 21;
    pub const RATE_KP_XY: u32 = 22;
    pub const RATE_KP_Z: u32 = 23;
    pub const RATE_KI_XY: u32 = 24;
    pub const RATE_KI_Z: u32 = 25;
    pub const SETPOINT_X: u32 = 30;
    pub const SETPOINT_Y: u32 = 31;
    pub const SETPOINT_Z: u32 = 32;
}

/// Largest accepted `THROW_INDEX` (each index is one more draw of the initial-condition stream at start).
pub const MAX_THROW_INDEX: u32 = 100_000;

static INFO: &str = concat!(
    "murmur-sim live run | sha=",
    env!("MURMUR_WASM_SHA"),
    " tree=",
    env!("MURMUR_WASM_TREE"),
    " rustc=",
    env!("MURMUR_WASM_RUSTC"),
    " | abi=1 | a live run of murmur-sim, not a result of record"
);

static SIMS: Mutex<Vec<Option<Live>>> = Mutex::new(Vec::new());

fn with<T>(h: u32, f: impl FnOnce(&mut Live) -> T) -> Option<T> {
    let mut sims = SIMS.lock().unwrap_or_else(|e| e.into_inner());
    let i = (h as usize).checked_sub(1)?;
    sims.get_mut(i)?.as_mut().map(f)
}

fn int(v: f64, max: f64) -> Option<u64> {
    (v.is_finite() && v >= 0.0 && v <= max && v.fract() == 0.0).then_some(v as u64)
}
fn gain(v: f64) -> Option<f32> {
    (v.is_finite() && (0.0..=1.0e6).contains(&v)).then_some(v as f32)
}

/// A start-fixed key: rebuild the run from its start with the new config, keeping the gains and the setpoint.
fn restart(l: &mut Live, cfg: LiveConfig) {
    let mut n = Live::new(cfg);
    n.pos.g = l.pos.g;
    n.att.kq = l.att.kq;
    n.att.max_rate = l.att.max_rate;
    n.rate.kp = l.rate.kp;
    n.rate.ki = l.rate.ki;
    n.p_des = l.p_des;
    *l = n;
}

fn set(l: &mut Live, k: u32, v: f64) -> i32 {
    if (1..10).contains(&k) {
        if l.steps() > 0 {
            return ERR_STARTED;
        }
        let mut c = l.config();
        let small = v.is_finite() && (0.0..=10.0).contains(&v);
        match k {
            key::THROW_INDEX => match int(v, MAX_THROW_INDEX as f64) {
                Some(x) => c.throw_index = x as u32,
                None => return ERR_VALUE,
            },
            key::NOISE_SEED => match int(v, u32::MAX as f64) {
                Some(x) => c.noise_seed = x,
                None => return ERR_VALUE,
            },
            key::ARM_DELAY if small => c.arm_delay = v as f32,
            key::ATTITUDE if v == 0.0 => c.attitude = LiveAttitude::Truth,
            key::ATTITUDE if v == 1.0 => c.attitude = LiveAttitude::Estimated,
            key::GYRO_NOISE if small => c.gyro_noise = v as f32,
            key::ARM_DELAY | key::ATTITUDE | key::GYRO_NOISE => return ERR_VALUE,
            _ => return ERR_KEY,
        }
        restart(l, c);
        return OK;
    }
    if (key::SETPOINT_X..=key::SETPOINT_Z).contains(&k) {
        if !(v.is_finite() && (-100.0..=100.0).contains(&v)) {
            return ERR_VALUE;
        }
        let p = l.p_des;
        l.p_des = match k {
            key::SETPOINT_X => V3::new(v as f32, p.y, p.z),
            key::SETPOINT_Y => V3::new(p.x, v as f32, p.z),
            _ => V3::new(p.x, p.y, v as f32),
        };
        return OK;
    }
    let Some(x) = gain(v) else {
        return if (10..=25).contains(&k) { ERR_VALUE } else { ERR_KEY };
    };
    let g = &mut l.pos.g;
    match k {
        key::KP_XY => g.kp_xy = x,
        key::KD_XY => g.kd_xy = x,
        key::KI_XY => g.ki_xy = x,
        key::KP_Z => g.kp_z = x,
        key::KD_Z => g.kd_z = x,
        key::KI_Z => g.ki_z = x,
        key::MAX_TILT => g.max_tilt = x,
        key::MAX_ACCEL_XY => g.max_accel_xy = x,
        key::I_LIMIT => g.i_limit = x,
        key::I_ZONE => g.i_zone = x,
        key::KQ => l.att.kq = x,
        key::MAX_RATE => l.att.max_rate = x,
        key::RATE_KP_XY => l.rate.kp = V3::new(x, x, l.rate.kp.z),
        key::RATE_KP_Z => l.rate.kp = V3::new(l.rate.kp.x, l.rate.kp.y, x),
        key::RATE_KI_XY => l.rate.ki = V3::new(x, x, l.rate.ki.z),
        key::RATE_KI_Z => l.rate.ki = V3::new(l.rate.ki.x, l.rate.ki.y, x),
        _ => return ERR_KEY,
    }
    OK
}

fn get(l: &Live, k: u32) -> f64 {
    let c = l.config();
    let g = &l.pos.g;
    let v: f32 = match k {
        key::THROW_INDEX => return c.throw_index as f64,
        key::NOISE_SEED => return c.noise_seed as f64,
        key::ARM_DELAY => c.arm_delay,
        key::ATTITUDE => return (c.attitude == LiveAttitude::Estimated) as u8 as f64,
        key::GYRO_NOISE => c.gyro_noise,
        key::KP_XY => g.kp_xy,
        key::KD_XY => g.kd_xy,
        key::KI_XY => g.ki_xy,
        key::KP_Z => g.kp_z,
        key::KD_Z => g.kd_z,
        key::KI_Z => g.ki_z,
        key::MAX_TILT => g.max_tilt,
        key::MAX_ACCEL_XY => g.max_accel_xy,
        key::I_LIMIT => g.i_limit,
        key::I_ZONE => g.i_zone,
        key::KQ => l.att.kq,
        key::MAX_RATE => l.att.max_rate,
        key::RATE_KP_XY => l.rate.kp.x,
        key::RATE_KP_Z => l.rate.kp.z,
        key::RATE_KI_XY => l.rate.ki.x,
        key::RATE_KI_Z => l.rate.ki.z,
        key::SETPOINT_X => l.p_des.x,
        key::SETPOINT_Y => l.p_des.y,
        key::SETPOINT_Z => l.p_des.z,
        _ => return f64::NAN,
    };
    v as f64
}

/// The state row (README, "State row").
pub fn row(l: &Live) -> [f32; STATE_LEN] {
    let s = l.state();
    let (q, f, p) = (l.q_fb(), l.p_des, s.p);
    let mut r = [
        l.time(),
        p.x,
        p.y,
        p.z,
        s.v.x,
        s.v.y,
        s.v.z,
        s.q.w,
        s.q.x,
        s.q.y,
        s.q.z,
        s.w.x,
        s.w.y,
        s.w.z,
        s.thrust[0],
        s.thrust[1],
        s.thrust[2],
        s.thrust[3],
        q.w,
        q.x,
        q.y,
        q.z,
        f.x,
        f.y,
        f.z,
        l.armed() as u8 as f32,
        l.saturated() as u8 as f32,
        l.killed() as u8 as f32,
    ];
    if cfg!(feature = "probe") && l.steps() == 10_000 {
        r[14] = f32::from_bits(r[14].to_bits() ^ 1);
    }
    r
}

#[no_mangle]
pub extern "C" fn sim_abi_version() -> u32 {
    ABI_VERSION
}

#[no_mangle]
pub extern "C" fn sim_info_ptr() -> *const u8 {
    INFO.as_ptr()
}

#[no_mangle]
pub extern "C" fn sim_info_len() -> u32 {
    INFO.len() as u32
}

/// The provenance string, for Rust callers.
pub fn info() -> &'static str {
    INFO
}

/// A new run: scenario 1 is E1-sim's hover, 2 an E9-sim throw. Returns a handle (>= 1), or 0 for an unknown scenario.
#[no_mangle]
pub extern "C" fn sim_new(scenario: u32, seed: u32) -> u32 {
    let base = match scenario {
        1 => LiveConfig::e1(),
        2 => LiveConfig::e9(),
        _ => return 0,
    };
    let live = Live::new(LiveConfig { seed: seed as u64, ..base });
    let mut sims = SIMS.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(i) = sims.iter().position(Option::is_none) {
        sims[i] = Some(live);
        (i + 1) as u32
    } else {
        sims.push(Some(live));
        sims.len() as u32
    }
}

#[no_mangle]
pub extern "C" fn sim_set(h: u32, key: u32, value: f64) -> i32 {
    with(h, |l| set(l, key, value)).unwrap_or(ERR_HANDLE)
}

/// A key's current value; NaN for a bad handle or key.
#[no_mangle]
pub extern "C" fn sim_get(h: u32, key: u32) -> f64 {
    with(h, |l| get(l, key)).unwrap_or(f64::NAN)
}

/// Take `n` steps of 1 ms. Returns `n`, or -1 for a bad handle.
#[no_mangle]
pub extern "C" fn sim_step(h: u32, n: u32) -> i32 {
    with(h, |l| {
        for _ in 0..n {
            l.step();
        }
        n.min(i32::MAX as u32) as i32
    })
    .unwrap_or(ERR_HANDLE)
}

/// Write the state row into `out`, at most `cap` f32s. Returns the row's full length (`STATE_LEN`), or -1 for a bad
/// handle.
///
/// # Safety
/// `out` must be valid for `cap` f32 writes (for example from `sim_alloc(cap)`), or `cap` must be 0.
#[no_mangle]
pub unsafe extern "C" fn sim_state(h: u32, out: *mut f32, cap: u32) -> i32 {
    let Some(r) = with(h, |l| row(l)) else {
        return ERR_HANDLE;
    };
    let n = (cap as usize).min(STATE_LEN);
    if n > 0 && !out.is_null() {
        // SAFETY: the caller guarantees `out` is valid for `cap` >= `n` writes.
        unsafe { core::ptr::copy_nonoverlapping(r.as_ptr(), out, n) };
    }
    STATE_LEN as i32
}

/// End a run and free its handle (it can be reused by a later `sim_new`). 0, or -1 for a bad handle.
#[no_mangle]
pub extern "C" fn sim_free(h: u32) -> i32 {
    let mut sims = SIMS.lock().unwrap_or_else(|e| e.into_inner());
    match (h as usize).checked_sub(1).and_then(|i| sims.get_mut(i)) {
        Some(slot @ Some(_)) => {
            *slot = None;
            OK
        }
        _ => ERR_HANDLE,
    }
}

/// `n` f32s of zeroed memory for `sim_state`, or null for n = 0. Free with `sim_dealloc(ptr, n)`.
#[no_mangle]
pub extern "C" fn sim_alloc(n: u32) -> *mut f32 {
    if n == 0 {
        return core::ptr::null_mut();
    }
    Box::into_raw(vec![0.0f32; n as usize].into_boxed_slice()) as *mut f32
}

/// Free memory from `sim_alloc`.
///
/// # Safety
/// `ptr` and `n` must come from one earlier `sim_alloc(n)` call, not yet freed.
#[no_mangle]
pub unsafe extern "C" fn sim_dealloc(ptr: *mut f32, n: u32) {
    if !ptr.is_null() && n > 0 {
        // SAFETY: the caller guarantees `ptr` is a boxed slice of `n` f32s from `sim_alloc`.
        drop(unsafe { Box::from_raw(core::ptr::slice_from_raw_parts_mut(ptr, n as usize)) });
    }
}
