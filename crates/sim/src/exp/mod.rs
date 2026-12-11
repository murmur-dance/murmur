//! Experiment harnesses moved out of their binaries (session 31, #50), one module per binary. Each is the binary's code
//! outside `main`, unchanged but for `pub`. The binary `use`s it, and other binaries' controls reach it through
//! `crate::refrows`, so a reference row is computed by the code that printed it.
pub mod pos_bias;
pub mod pos_out;
pub mod throw_pos;
