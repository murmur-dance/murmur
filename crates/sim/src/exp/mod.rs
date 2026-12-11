//! Experiment binaries whose rows other binaries' controls compute at run time (session 31, #50), through
//! `crate::refrows`, so a reference row is computed by the code that printed it. Each module is its binary's own file,
//! compiled here a second time: one source, no copy (`murmur_sim::` inside it names this crate). A binary's `main` and
//! anything only `main` uses are dead code here, hence the `allow`.
#[path = "../bin/pos_bias.rs"]
#[allow(dead_code)]
pub mod pos_bias;
#[path = "../bin/pos_out.rs"]
#[allow(dead_code)]
pub mod pos_out;
#[path = "../bin/throw_pos.rs"]
#[allow(dead_code)]
pub mod throw_pos;
pub mod throw_detect;
pub mod throw_detect2;
pub mod throw_detect3;
pub mod throw_lh;
pub mod throw_lh2;
pub mod throw_sens;
