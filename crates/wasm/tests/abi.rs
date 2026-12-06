//! The C ABI's contract (crates/wasm/README.md), on the native build. Session 22, #57; new file. Not a registered row.
use murmur_wasm::key::*;
use murmur_wasm::*;
use std::sync::{Mutex, MutexGuard};

/// Handles are global: the tests take turns, so one cannot reuse a handle another has just freed.
static TURN: Mutex<()> = Mutex::new(());
fn turn() -> MutexGuard<'static, ()> {
    TURN.lock().unwrap_or_else(|e| e.into_inner())
}

fn row(h: u32) -> [f32; STATE_LEN] {
    let mut r = [0.0f32; STATE_LEN];
    // SAFETY: `r` holds STATE_LEN f32s.
    assert_eq!(unsafe { sim_state(h, r.as_mut_ptr(), STATE_LEN as u32) }, STATE_LEN as i32);
    r
}

#[test]
fn version_and_info() {
    let _t = turn();
    assert_eq!(sim_abi_version(), 1);
    // SAFETY: the pointer and length describe a static str.
    let s = unsafe { std::slice::from_raw_parts(sim_info_ptr(), sim_info_len() as usize) };
    let s = std::str::from_utf8(s).unwrap();
    assert!(s.starts_with("murmur-sim live run | sha=") && s.contains(" tree=") && s.contains("not a result of record"), "{s}");
    assert!(!s.contains("sha=UNKNOWN"), "{s}");
}

#[test]
fn handles() {
    let _t = turn();
    assert_eq!(sim_new(0, 1), 0);
    assert_eq!(sim_new(3, 1), 0);
    for bad in [0, 99_999] {
        assert_eq!(sim_step(bad, 1), ERR_HANDLE);
        assert_eq!(sim_set(bad, KP_Z, 1.0), ERR_HANDLE);
        assert!(sim_get(bad, KP_Z).is_nan());
        // SAFETY: cap 0 writes nothing.
        assert_eq!(unsafe { sim_state(bad, std::ptr::null_mut(), 0) }, ERR_HANDLE);
        assert_eq!(sim_free(bad), ERR_HANDLE);
    }
    let h = sim_new(1, 7);
    assert!(h >= 1);
    assert_eq!(sim_free(h), OK);
    assert_eq!(sim_free(h), ERR_HANDLE);
    assert_eq!(sim_step(h, 1), ERR_HANDLE);
}

#[test]
fn keys_and_values() {
    let _t = turn();
    let h = sim_new(2, 42);
    assert_eq!(sim_get(h, KP_Z), 8.0);
    assert_eq!(sim_get(h, SETPOINT_Z), 1.5);
    assert_eq!(sim_get(h, ARM_DELAY), 0.15f32 as f64);
    assert_eq!(sim_set(h, 6, 1.0), ERR_KEY);
    assert_eq!(sim_set(h, 26, 1.0), ERR_KEY);
    assert!(sim_get(h, 6).is_nan());
    for (k, v) in [(KP_Z, f64::NAN), (KP_Z, -1.0), (KP_Z, f64::INFINITY), (THROW_INDEX, 0.5), (THROW_INDEX, 100_001.0), (ATTITUDE, 2.0), (ARM_DELAY, 11.0), (SETPOINT_X, 101.0)] {
        assert_eq!(sim_set(h, k, v), ERR_VALUE, "key {k} value {v}");
    }
    // A start-fixed key restarts the run and keeps a gain set before it.
    let r0 = row(h);
    assert_eq!(sim_set(h, KP_Z, 2.0), OK);
    assert_eq!(sim_set(h, THROW_INDEX, 5.0), OK);
    assert_eq!(sim_get(h, KP_Z), 2.0);
    assert_ne!(row(h)[7..11], r0[7..11], "throw 5 starts from a different attitude");
    assert_eq!(sim_step(h, 3), 3);
    assert_eq!(sim_set(h, THROW_INDEX, 6.0), ERR_STARTED);
    assert_eq!(sim_set(h, ATTITUDE, 1.0), ERR_STARTED);
    assert_eq!(sim_set(h, KP_Z, 9.0), OK, "gains change between steps");
    assert_eq!(sim_get(h, THROW_INDEX), 5.0);
    sim_free(h);
}

#[test]
fn state_row() {
    let _t = turn();
    let h = sim_new(1, 7);
    let r = row(h);
    assert_eq!(r[0], 0.0);
    assert_eq!(r[7..11], [1.0, 0.0, 0.0, 0.0]);
    assert_eq!(r[22..25], [0.0, 0.0, 1.0]);
    assert_eq!(sim_step(h, 1000), 1000);
    let r = row(h);
    assert_eq!(r[0], 1.0, "t after 1000 steps");
    assert_eq!(r[25], 1.0, "E1 arms at 0");
    assert!(r[3] > 0.5, "took off: z {}", r[3]);
    // A short buffer gets the first `cap` values; the length returned is still the full row.
    let mut short = [0.0f32; 3];
    // SAFETY: `short` holds 3 f32s.
    assert_eq!(unsafe { sim_state(h, short.as_mut_ptr(), 3) }, STATE_LEN as i32);
    assert_eq!(short, r[..3]);
    let p = sim_alloc(STATE_LEN as u32);
    // SAFETY: `p` is STATE_LEN f32s from sim_alloc, freed once.
    unsafe {
        assert_eq!(sim_state(h, p, STATE_LEN as u32), STATE_LEN as i32);
        assert_eq!(std::slice::from_raw_parts(p, STATE_LEN), &r[..]);
        sim_dealloc(p, STATE_LEN as u32);
    }
    assert!(sim_alloc(0).is_null());
    sim_free(h);
}

#[test]
fn e9_arms_at_the_delay() {
    let _t = turn();
    let h = sim_new(2, 42);
    assert_eq!(sim_set(h, ARM_DELAY, 0.05), OK);
    sim_step(h, 50);
    assert_eq!(row(h)[25], 0.0, "50 steps: the last was at t = 0.049");
    assert_eq!(row(h)[14..18], [0.0; 4]);
    sim_step(h, 1);
    assert_eq!(row(h)[25], 1.0);
    sim_free(h);
}
