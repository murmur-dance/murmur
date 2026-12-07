//! murmur-core: hardware-independent flight control logic.
//!
//! Everything here is `no_std`, allocation-free and free of hardware access, so the exact same
//! code runs in the simulator (`murmur-sim`) and on the flight MCU. Frame convention: world is
//! ENU-like with z up; body is x forward, y left, z up.
#![no_std]

pub mod control;
pub mod detect;
pub mod estimator;
pub mod failsafe;
pub mod gyrocal;
pub mod land;
pub mod lighthouse;
pub mod math;
pub mod mixer;
pub mod position;
pub mod biaspos;
pub mod tiltpos;
pub mod qasched;
