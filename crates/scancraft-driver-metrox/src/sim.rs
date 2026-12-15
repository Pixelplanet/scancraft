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
        Self {
            exposure_us: 5007,
            gain: 1,
            mode: None,
            started: None,
            sent: 0,
            first_frame_delay: Duration::ZERO,
            gap_ms: PAIR_GAP_MS,
            period_ms: PAIR_PERIOD_MS,
            last_time_ms: 0,
        }
    }

    /// Changes the pair timing (`gap_ms` within a pair, `period_ms` between pair starts;
    /// `gap_ms == period_ms` gives evenly spaced single frames).
    pub fn with_timing(self, gap_ms: u64, period_ms: u64) -> Self {
        Self { gap_ms, period_ms, ..self }
    }

    /// Delay from `start_stream` to the first frame (the real device: 7-9 s). Default 0.
    pub fn with_first_frame_delay(self, delay: Duration) -> Self {
        Self { first_frame_delay: delay, ..self }
    }

    /// One synthetic frame in `mode` (header + depth, IR planes of stacked modes filled with a
    /// checkerboard of 80 / 200). `index` goes into the header's tag; key code 0.
    pub fn render(mode: StreamMode, index: u64) -> Vec<u8> {
        let w = mode.width as usize;
        let h = mode.height as usize;
        let mut buf = vec![0u8; w * h * 2];

        // Depth plane (depth_width x depth_height), LE u16, in units of 1/UNITS_PER_MM mm.
        let dw = mode.depth_width as usize;
        let dh = mode.depth_height as usize;
        let box_mm = BOX_MM as f32 * UNITS_PER_MM as f32;
        let plane_mm = PLANE_MM as f32 * UNITS_PER_MM as f32;
        // Middle third of the image in both directions.
        let x0 = dw / 3;
        let x1 = dw - dw / 3;
        let y0 = dh / 3;
        let y1 = dh - dh / 3;
        for y in 0..dh {
            for x in 0..dw {
                let v: u16 = if x >= x0 && x < x1 && y >= y0 && y < y1 { box_mm as u16 } else { plane_mm as u16 };
                let i = 2 * (y * dw + x);
                buf[i..i + 2].copy_from_slice(&v.to_le_bytes());
            }
        }

        // IR planes of stacked modes (left and right of each pair): checkerboard of 80 / 200.
        let planes = 2 * mode.ir_pairs as usize;
        let ir = &mut buf[dh * dw * 2..];
        for p in 0..planes {
            for y in 0..dh {
                for x in 0..dw {
                    ir[p * dh * dw + y * dw + x] = if ((x / 8) + (y / 8)) % 2 == 0 { 80 } else { 200 };
                }
            }
        }

        // Header: 'abcd', u32 LE tag @4, key code @8, level @9, u32 key time @12 (key fields 0).
        buf[0..4].copy_from_slice(b"abcd");
        buf[4..8].copy_from_slice(&(index as u32).to_le_bytes());
        buf
    }
}

impl Default for SimLink {
    fn default() -> Self {
        Self::new()
    }
}

impl MetroxLink for SimLink {
    fn info(&self) -> LinkInfo {
        LinkInfo {
            description: "simulator".to_string(),
            serial: Some("SIM-0000".to_string()),
            firmware: Some("sim".to_string()),
        }
    }

    /// `CAMPARAM_PATH` -> `SIM_CAMPARAM`; any other path -> `NotFound`.
    fn read_file(&mut self, path: &str) -> io::Result<Vec<u8>> {
        if path == CAMPARAM_PATH {
            Ok(SIM_CAMPARAM.as_bytes().to_vec())
        } else {
            Err(io::Error::new(io::ErrorKind::NotFound, "no such file"))
        }
    }

    fn depth_units_per_mm(&mut self) -> io::Result<u32> {
        Ok(UNITS_PER_MM)
    }

    fn control_range(&mut self, control: Control) -> io::Result<ControlRange> {
        match control {
            Control::ExposureUs => Ok(ControlRange { min: 1, max: 15000, current: self.exposure_us }),
            Control::Gain => Ok(ControlRange { min: 1, max: 15, current: self.gain }),
        }
    }

    /// Out of range -> `InvalidInput`; else stores and returns the value.
    fn set_control(&mut self, control: Control, value: u32) -> io::Result<u32> {
        let r = self.control_range(control)?;
        if !r.contains(value) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("{} {} out of range {}..={}", control.label(), value, r.min, r.max),
            ));
        }
        match control {
            Control::ExposureUs => self.exposure_us = value,
            Control::Gain => self.gain = value,
        }
        Ok(value)
    }

    /// Starting while streaming restarts the stream in the new mode.
    fn start_stream(&mut self, mode: StreamMode) -> io::Result<()> {
        self.mode = Some(mode);
        self.started = Some(Instant::now());
        self.sent = 0;
        Ok(())
    }

    /// Not streaming -> `Err(NotConnected)`. Otherwise sleeps until the next frame is due (per the
    /// pair timing, counted from `start_stream` + the first-frame delay) and returns it, or
    /// returns `Ok(None)` after `timeout` if it is not due by then. `host_time_ms` = ms since
    /// `start_stream` at the frame's due time, strictly increasing across restarts.
    fn next_frame(&mut self, timeout: Duration) -> io::Result<Option<RawFrame>> {
        let mode = match self.mode {
            Some(m) => m,
            None => return Err(io::Error::new(io::ErrorKind::NotConnected, "not streaming")),
        };
        let start = self.started.expect("started set when mode is");

        // Due time of frame `sent`: pairs — first at 0, second at gap_ms, then every period_ms.
        let due_ms = |n: u64| -> u64 {
            if n % 2 == 0 { (n / 2) * self.period_ms } else { (n / 2) * self.period_ms + self.gap_ms }
        };

        let delay = self.first_frame_delay;
        loop {
            let due_at = start + delay + Duration::from_millis(due_ms(self.sent));
            let now = Instant::now();
            if now >= due_at {
                break;
            }
            let wait = due_at - now;
            if wait > timeout {
                std::thread::sleep(timeout);
                return Ok(None);
            }
            std::thread::sleep(wait);
        }

        // host_time_ms: ms since start_stream at the frame's due time, strictly increasing.
        let mut t = delay.as_millis() as u64 + due_ms(self.sent);
        if t <= self.last_time_ms {
            t = self.last_time_ms + 1;
        }
        self.last_time_ms = t;

        let bytes = SimLink::render(mode, self.sent);
        self.sent += 1;
        Ok(Some(RawFrame { bytes, host_time_ms: t }))
    }

    fn stop_stream(&mut self) -> io::Result<()> {
        self.mode = None;
        self.started = None;
        Ok(())
    }
}