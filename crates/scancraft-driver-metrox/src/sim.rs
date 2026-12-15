//! A synthetic MetroX for tests: no hardware, no recordings. It answers like the real link
//! (calibration file, depth unit, exposure / gain ranges, Y16 frames with the 16-byte header) so
//! the device logic and the conformance kit run anywhere.
//!
//! Scene: a plane at [`PLANE_MM`] with a centred square ([`BOX_MM`], the middle third of the
//! image in both directions) in front of it; every pixel measured. Frames come in pairs like the
//! real scanner's (two frames [`PAIR_GAP_MS`] apart, then [`PAIR_PERIOD_MS`] - [`PAIR_GAP_MS`]
//! until the next pair) unless the timing is changed with [`SimLink::with_timing`].

use crate::frame::StreamMode;
use crate::link::{Control, ControlRange, LinkInfo, MetroxLink, RawFrame, CAMPARAM_PATH};
use std::io;
use std::time::{Duration, Instant};

pub const PLANE_MM: f32 = 250.0;
pub const BOX_MM: f32 = 230.0;
/// Gap between the two frames of a pair, and the period of pairs (the real scanner: ~40 ms and
/// ~370 ms, about 2.7 pairs a second).
pub const PAIR_GAP_MS: u64 = 40;
pub const PAIR_PERIOD_MS: u64 = 370;
/// Simulated depth unit: 1/100 mm.
pub const UNITS_PER_MM: u32 = 100;
/// The simulator's `camparam.yaml`: a made-up camera (not any real device's calibration) with
/// `pL` = fx = fy = 2000, cx = 800, cy = 600 at 1600 x 1200, and `deviceID: "SIM-0000"`.
pub const SIM_CAMPARAM: &str = "%YAML:1.0\n---\ndeviceID: \"SIM-0000\"\nwidth: \"1600\"\nheight: \"1200\"\ncameraMatrixL: !!opencv-matrix\n   rows: 3\n   cols: 3\n   dt: d\n   data: [ 2000., 0., 800., 0., 2000., 600., 0., 0., 1. ]\npL: !!opencv-matrix\n   rows: 3\n   cols: 4\n   dt: d\n   data: [ 2000., 0., 800., 0., 0., 2000., 600., 0., 0., 0., 1.,\n       0. ]\n";

/// Exposure range 1..=15000 us (power-on 5007), gain 1..=15 (power-on 1), like the real device.
pub struct SimLink {
    // implementation state (free to change)
    exposure_us: u32,
    gain: u32,
    mode: Option<StreamMode>,
    started: Option<Instant>,
    sent: u64,
    first_frame_delay: Duration,
    gap_ms: u64,
    period_ms: u64,
    last_time_ms: u64,
}

impl SimLink {
    pub fn new() -> Self {
        todo!()
    }

    /// Changes the pair timing (`gap_ms` within a pair, `period_ms` between pair starts;
    /// `gap_ms == period_ms` gives evenly spaced single frames).
    pub fn with_timing(self, gap_ms: u64, period_ms: u64) -> Self {
        todo!()
    }

    /// Delay from `start_stream` to the first frame (the real device: 7-9 s). Default 0.
    pub fn with_first_frame_delay(self, delay: Duration) -> Self {
        todo!()
    }

    /// One synthetic frame in `mode` (header + depth, IR planes of stacked modes filled with a
    /// checkerboard of 80 / 200). `index` goes into the header's tag; key code 0.
    pub fn render(mode: StreamMode, index: u64) -> Vec<u8> {
        todo!()
    }
}

impl Default for SimLink {
    fn default() -> Self {
        Self::new()
    }
}

impl MetroxLink for SimLink {
    fn info(&self) -> LinkInfo {
        todo!("description \"simulator\", serial Some(\"SIM-0000\"), firmware Some(\"sim\")")
    }

    /// `CAMPARAM_PATH` -> `SIM_CAMPARAM`; any other path -> `NotFound`.
    fn read_file(&mut self, path: &str) -> io::Result<Vec<u8>> {
        todo!()
    }

    fn depth_units_per_mm(&mut self) -> io::Result<u32> {
        todo!()
    }

    fn control_range(&mut self, control: Control) -> io::Result<ControlRange> {
        todo!()
    }

    /// Out of range -> `InvalidInput`; else stores and returns the value.
    fn set_control(&mut self, control: Control, value: u32) -> io::Result<u32> {
        todo!()
    }

    /// Starting while streaming restarts the stream in the new mode.
    fn start_stream(&mut self, mode: StreamMode) -> io::Result<()> {
        todo!()
    }

    /// Not streaming -> `Err(NotConnected)`. Otherwise sleeps until the next frame is due (per the
    /// pair timing, counted from `start_stream` + the first-frame delay) and returns it, or
    /// returns `Ok(None)` after `timeout` if it is not due by then. `host_time_ms` = ms since
    /// `start_stream` at the frame's due time, strictly increasing across restarts.
    fn next_frame(&mut self, timeout: Duration) -> io::Result<Option<RawFrame>> {
        todo!()
    }

    fn stop_stream(&mut self) -> io::Result<()> {
        todo!()
    }
}
