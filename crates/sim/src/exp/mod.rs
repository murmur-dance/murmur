//! Experiment binaries whose rows other binaries' controls compute at run time (session 31, #50), through
//! `crate::refrows`, so a reference row is computed by the code that printed it. Each module is its binary's own file,
//! compiled here a second time: one source, no copy (`murmur_sim::` inside it names this crate). A binary's `main` and
//! anything only `main` uses are dead code here, hence the `allow`.
#[path = "../bin/hand_throw.rs"]
#[allow(dead_code)]
pub mod hand_throw;
#[path = "../bin/held_trigger.rs"]
#[allow(dead_code)]
pub mod held_trigger;
#[path = "../bin/hover_land2.rs"]
#[allow(dead_code)]
pub mod hover_land2;
#[path = "../bin/pos_bias.rs"]
#[allow(dead_code)]
pub mod pos_bias;
#[path = "../bin/pos_out.rs"]
#[allow(dead_code)]
pub mod pos_out;
#[path = "../bin/throw.rs"]
#[allow(dead_code)]
pub mod throw;
#[path = "../bin/throw_detect.rs"]
#[allow(dead_code)]
pub mod throw_detect;
#[path = "../bin/throw_detect2.rs"]
#[allow(dead_code)]
pub mod throw_detect2;
#[path = "../bin/throw_detect3.rs"]
#[allow(dead_code)]
pub mod throw_detect3;
#[path = "../bin/throw_est.rs"]
#[allow(dead_code)]
pub mod throw_est;
#[path = "../bin/throw_est2.rs"]
#[allow(dead_code)]
pub mod throw_est2;
#[path = "../bin/throw_est3.rs"]
#[allow(dead_code)]
pub mod throw_est3;
#[path = "../bin/throw_heading.rs"]
#[allow(dead_code)]
pub mod throw_heading;
#[path = "../bin/throw_izone.rs"]
#[allow(dead_code)]
pub mod throw_izone;
#[path = "../bin/throw_lh.rs"]
#[allow(dead_code)]
pub mod throw_lh;
#[path = "../bin/throw_lh2.rs"]
#[allow(dead_code)]
pub mod throw_lh2;
#[path = "../bin/throw_pos.rs"]
#[allow(dead_code)]
pub mod throw_pos;
#[path = "../bin/throw_sens.rs"]
#[allow(dead_code)]
pub mod throw_sens;
