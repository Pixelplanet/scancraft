//! Checks a finished Feature or Color pass and refines the poses of its stored frames.

// Matrices are written by row and column number.
#![allow(clippy::needless_range_loop)]

pub mod frame;
pub mod graph;
pub mod holdout;
pub mod math;
pub mod pair;
mod refine;

pub use refine::{
    refine_pass, refine_pass_traced, Cancelled, Decision, Group, LinkCounts, Report, Settings,
    StoredFrame, Trace, Usual, Verdict,
};
