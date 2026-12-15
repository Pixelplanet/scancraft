//! Plays back a recorded MetroX capture through the [`MetroxLink`] trait, with its recorded
//! timing, so the driver and the conformance kit can run on real frames without a scanner.
//!
//! Layout read (what Sirgio Datum's `metrox_cap` writes):
//! - frames `<dir>/in/f_<W>x<H>_<n>.y16` (or directly `<dir>/f_<W>x<H>_<n>.y16`), one raw Y16
//!   frame per file including the 16-byte header; `<n>` is a decimal counter of any width (3 to 6
//!   digits: sort numerically, not by name);
//! - optional `<dir>/cap.log` with lines `[<seconds>] frame <n> complete ...` (other lines are
//!   ignored): the host time of each frame. Without it frames are 200 ms apart.
//! - the calibration file is given separately (it is the scanner's, kept outside any repository).
//!
//! Recordings never go into the ScanCraft repository; tests find one through an environment
//! variable and skip without it (`tests/spec_replay.rs`).

use crate::frame::StreamMode;
use crate::link::{Control, ControlRange, LinkInfo, MetroxLink, RawFrame, CAMPARAM_PATH};
use std::io;
use std::path::{Path, PathBuf};
use std::time::Duration;

pub struct ReplayLink {
    // implementation state (free to change)
    dir: PathBuf,
    files: Vec<PathBuf>,
    times_ms: Vec<u64>,
    mode: StreamMode,
    camparam: Vec<u8>,
    exposure_us: u32,
    gain: u32,
    streaming: bool,
    next: usize,
    loops: bool,
    speed: f64,
}

impl ReplayLink {
    /// Opens the capture in `dir` with the calibration file `camparam` (read once, here).
    /// Errors: no `f_*.y16` frames (`NotFound`), frame names with different sizes or a size that
    /// is not one of the six modes (`InvalidData`), a frame file whose length is not
    /// `mode.frame_bytes()` (`InvalidData`, checked for the first file only here and for each file
    /// when it is played).
    pub fn open(dir: &Path, camparam: &Path) -> io::Result<ReplayLink> {
        todo!()
    }

    /// The recorded stream mode (from the frame file names).
    pub fn mode(&self) -> StreamMode {
        todo!()
    }

    /// Number of recorded frames.
    pub fn len(&self) -> usize {
        todo!()
    }

    /// Recorded host times in ms relative to the first frame (0 for the first), one per frame.
    pub fn times_ms(&self) -> &[u64] {
        todo!()
    }

    /// Whether playback starts again at the first frame after the last (default `true`).
    pub fn set_loop(&mut self, loops: bool) {
        todo!()
    }

    /// Playback speed: 1.0 = recorded timing (default), 4.0 = four times faster, 0.0 = no waiting.
    pub fn set_speed(&mut self, speed: f64) {
        todo!()
    }
}

impl MetroxLink for ReplayLink {
    /// description `replay <dir>`, serial `None`, firmware `None`.
    fn info(&self) -> LinkInfo {
        todo!()
    }

    /// `CAMPARAM_PATH` -> the calibration file's bytes; anything else -> `NotFound`.
    fn read_file(&mut self, path: &str) -> io::Result<Vec<u8>> {
        todo!()
    }

    /// Always 100 (1/100 mm, what every MetroX reports).
    fn depth_units_per_mm(&mut self) -> io::Result<u32> {
        todo!()
    }

    /// Emulated like the real device: exposure 1..=15000 (starts at 5007), gain 1..=15 (starts
    /// at 1). Values are stored only; they do not change the recorded frames.
    fn control_range(&mut self, control: Control) -> io::Result<ControlRange> {
        todo!()
    }

    /// Out of range -> `InvalidInput`.
    fn set_control(&mut self, control: Control, value: u32) -> io::Result<u32> {
        todo!()
    }

    /// `mode` must be the recorded one, else `InvalidInput` naming both. Playback restarts at the
    /// first frame.
    fn start_stream(&mut self, mode: StreamMode) -> io::Result<()> {
        todo!()
    }

    /// Not streaming -> `Err(NotConnected)`. Otherwise waits (scaled by the speed) until the next
    /// frame's recorded offset from the first frame of this playback is reached, measured from
    /// `start_stream`; returns `Ok(None)` if that is more than `timeout` away (waiting `timeout`).
    /// At the end: `Ok(None)` forever without looping, else start over from frame 0 one recorded
    /// frame interval later. `host_time_ms` = recorded offset + (loop count x (last offset + the
    /// median recorded frame interval)), so it is strictly increasing across loops.
    fn next_frame(&mut self, timeout: Duration) -> io::Result<Option<RawFrame>> {
        todo!()
    }

    fn stop_stream(&mut self) -> io::Result<()> {
        todo!()
    }
}
