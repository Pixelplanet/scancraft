//! Checks a finished Feature or Color pass and refines the poses of its stored frames.
//!
//! [`refine_pass`] takes the stored frames of one pass and gives a [`Report`]; [`Report::apply`]
//! makes the new frames. Points are never touched, and nothing is decided without evidence:
//!
//! 1. **Links** ([`pair`]). Frames that share surface are registered to each other directly. A pair
//!    gives a link only if the residual, the share of the overlap that finds a partner, and free
//!    space both ways support it, and no other pose close by fits as well. A link says nothing in the
//!    directions its surface does not hold.
//! 2. **Solution** ([`graph`]). All links together place the frames; links that do not fit the
//!    others lose their weight. No axis, speed or smooth motion is assumed.
//! 3. **Groups.** Frames that hold on to each other form groups. The one with the most points is
//!    the main part. Another group is set aside only if the main part saw through it or the surface
//!    both saw does not fit, wherever the frames it was stored against now stand. Without evidence
//!    either way it keeps its place relative to those frames and is listed as not checked; when the
//!    evidence judges its stored place the best fit, it stays there and the report says so.
//! 4. **Proof** ([`holdout`]). New poses are kept only if they predict links they have not seen
//!    clearly better than the stored poses do. Otherwise every pose stays bit for bit. In a pass
//!    that is good but for a few frames only those frames may move.
//!
//! The check refuses, with one plain sentence, a pass with too few frames, one placed by markers or
//! laser lines, one stored without the free space its frames saw, one whose shape does not hold the
//! scan (a smooth round part can turn unseen), and one whose larger half would have to go. The first
//! frame of the main part that stands right among its neighbours keeps its pose, so the pass keeps its
//! coordinates. The same input gives the same bits for any number of threads.

// Matrices are written by row and column number.
#![allow(clippy::needless_range_loop)]

pub mod closure;
pub mod frame;
pub mod graph;
pub mod holdout;
pub mod math;
pub mod pair;
mod refine;

pub use closure::{
    close_pass, AfterPassReport, Closure, ClosureSettings, LoopReport, Outcome, Picture, Proof,
    Reason,
};
pub use refine::{
    refusal_facts, refine_pass, refine_pass_traced, refine_pass_with_progress, Cancelled, Decision,
    Group, LinkCounts, Progress, Report, Settings, StoredFrame, Trace, Usual, Verdict,
};
