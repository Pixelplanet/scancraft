//! Plays back a recorded MetroX capture through the [`MetroxLink`] trait, with its recorded
//! timing, so the driver and the conformance kit can run on real frames without a scanner.
//!
//! Layout read (what Sirgio Datum's `metrox_cap` writes):
//! - frames `<dir>/in/f_<W>x<H>_<n>.y16` (or directly `<dir>/f_<W>x<H>_<n>.y16`), one raw Y16
//!   frame per file including the 16-byte header; `<n>` is a decimal counter of any width (3 to 6
//!   digits: sort numerically, not by name);
//! - optional `<dir>/cap.log` with lines `[<seconds>] frame <n> complete ...` (other lines are
//!   ignored): the host time of each frame, matched to the frame files by the frame number
//!   `<n>` (a log without frame numbers falls back to matching by position). Without it frames
//!   are 200 ms apart.
//! - the calibration file is given separately (it is the scanner's, kept outside any repository).
//!
//! Recordings never go into the ScanCraft repository; tests find one through an environment
//! variable and skip without it (`tests/spec_links.rs`, `tests/conformance.rs`).

use crate::frame::StreamMode;
use crate::link::{Control, ControlRange, LinkInfo, MetroxLink, RawFrame, CAMPARAM_PATH};
use std::io;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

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
    start_time: Option<Instant>,
    loop_count: u64,
}

impl ReplayLink {
    /// Opens the capture in `dir` with the calibration file `camparam` (read once, here).
    /// Errors: no `f_*.y16` frames (`NotFound`), frame names with different sizes or a size that
    /// is not one of the six modes (`InvalidData`), a frame file whose length is not
    /// `mode.frame_bytes()` (`InvalidData`, checked for the first file only here and for each file
    /// when it is played).
    pub fn open(dir: &Path, camparam: &Path) -> io::Result<ReplayLink> {
        let in_dir = dir.join("in");
        let search_dir = if in_dir.is_dir() { in_dir } else { dir.to_path_buf() };
        
        // Find all f_*.y16 files and sort numerically by counter
        let mut frames: Vec<PathBuf> = std::fs::read_dir(&search_dir)?
            .filter_map(|e| e.ok())
            .map(|e| e.path())
            .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("y16"))
            .collect();
        
        if frames.is_empty() {
            return Err(io::Error::new(ErrorKind::NotFound, "no f_*.y16 frames"));
        }
        
        // Sort by numeric counter extracted from filename
        frames.sort_by(|a, b| {
            let num_a = extract_counter(a);
            let num_b = extract_counter(b);
            num_a.cmp(&num_b).then_with(|| a.file_name().cmp(&b.file_name()))
        });
        
        // Parse mode from first frame name and validate all frames have same size
        let first_name = frames[0].file_name().and_then(|s| s.to_str()).unwrap_or("");
        let (w, h) = parse_size_from_name(first_name)?;
        let mode = StreamMode::from_frame_size(w, h).ok_or_else(|| {
            io::Error::new(ErrorKind::InvalidData, format!("unknown frame size {}x{}", w, h))
        })?;
        
        // Check all frames have the same dimensions in their names
        for f in &frames[1..] {
            let name = f.file_name().and_then(|s| s.to_str()).unwrap_or("");
            let (fw, fh) = parse_size_from_name(name)?;
            if fw != w || fh != h {
                return Err(io::Error::new(ErrorKind::InvalidData, "mixed frame sizes"));
            }
        }
        
        // Validate first frame file size
        let expected_bytes = mode.frame_bytes();
        let meta = std::fs::metadata(&frames[0])?;
        if meta.len() != expected_bytes as u64 {
            return Err(io::Error::new(ErrorKind::InvalidData, "first frame has wrong size"));
        }
        
        // Read calibration file
        let camparam_data = std::fs::read(camparam)?;
        
        // Parse cap.log for timestamps (or default to 200ms intervals)
        let times_ms = parse_cap_log(dir, &frames).unwrap_or_else(|| {
            if frames.len() <= 1 {
                vec![0u64; frames.len()]
            } else {
                // Default: evenly spaced at 200ms intervals
                (0..frames.len()).map(|i| i as u64 * 200).collect()
            }
        });
        
        Ok(Self {
            dir: dir.to_path_buf(),
            files: frames,
            times_ms,
            mode,
            camparam: camparam_data,
            exposure_us: 5007,
            gain: 1,
            streaming: false,
            next: 0,
            loops: true,
            speed: 1.0,
            start_time: None,
            loop_count: 0,
        })
    }

    /// The recorded stream mode (from the frame file names).
    pub fn mode(&self) -> StreamMode {
        self.mode
    }

    /// Number of recorded frames.
    pub fn len(&self) -> usize {
        self.files.len()
    }

    /// No recorded frames (never true for an opened link: `open` refuses an empty folder).
    pub fn is_empty(&self) -> bool {
        self.files.is_empty()
    }

    /// Recorded host times in ms relative to the first frame (0 for the first), one per frame.
    pub fn times_ms(&self) -> &[u64] {
        &self.times_ms
    }

    /// Whether playback starts again at the first frame after the last (default `true`).
    pub fn set_loop(&mut self, loops: bool) {
        self.loops = loops;
    }

    /// Playback speed: 1.0 = recorded timing (default), 4.0 = four times faster, 0.0 = no waiting.
    pub fn set_speed(&mut self, speed: f64) {
        self.speed = speed;
    }
}

impl MetroxLink for ReplayLink {
    /// description `replay <dir>`, serial `None`, firmware `None`.
    fn info(&self) -> LinkInfo {
        LinkInfo {
            description: format!("replay {}", self.dir.display()),
            ..Default::default()
        }
    }

    /// `CAMPARAM_PATH` -> the calibration file's bytes; anything else -> `NotFound`.
    fn read_file(&mut self, path: &str) -> io::Result<Vec<u8>> {
        if path == CAMPARAM_PATH {
            Ok(self.camparam.clone())
        } else {
            Err(io::Error::new(ErrorKind::NotFound, "file not found"))
        }
    }

    /// Always 100 (1/100 mm, what every MetroX reports).
    fn depth_units_per_mm(&mut self) -> io::Result<u32> {
        Ok(100)
    }

    /// Emulated like the real device: exposure 1..=15000 (starts at 5007), gain 1..=15 (starts
    /// at 1). Values are stored only; they do not change the recorded frames.
    fn control_range(&mut self, control: Control) -> io::Result<ControlRange> {
        match control {
            Control::ExposureUs => Ok(ControlRange { min: 1, max: 15000, current: self.exposure_us }),
            Control::Gain => Ok(ControlRange { min: 1, max: 15, current: self.gain }),
        }
    }

    /// Out of range -> `InvalidInput`.
    fn set_control(&mut self, control: Control, value: u32) -> io::Result<u32> {
        match control {
            Control::ExposureUs => {
                if !(1..=15000).contains(&value) {
                    return Err(io::Error::new(ErrorKind::InvalidInput, "exposure out of range"));
                }
                self.exposure_us = value;
                Ok(value)
            }
            Control::Gain => {
                if !(1..=15).contains(&value) {
                    return Err(io::Error::new(ErrorKind::InvalidInput, "gain out of range"));
                }
                self.gain = value;
                Ok(value)
            }
        }
    }

    /// `mode` must be the recorded one, else `InvalidInput` naming both. Playback restarts at the
    /// first frame.
    fn start_stream(&mut self, mode: StreamMode) -> io::Result<()> {
        if mode != self.mode {
            return Err(io::Error::new(
                ErrorKind::InvalidInput,
                format!("requested mode {} but recording is {}", mode.index, self.mode.index),
            ));
        }
        self.streaming = true;
        self.next = 0;
        self.loop_count = 0;
        self.start_time = Some(Instant::now());
        Ok(())
    }

    /// Not streaming -> `Err(NotConnected)`. Otherwise waits (scaled by the speed) until the next
    /// frame's recorded offset from the first frame of this playback is reached, measured from
    /// `start_stream`; returns `Ok(None)` if that is more than `timeout` away (waiting `timeout`).
    /// At the end: `Ok(None)` forever without looping, else start over from frame 0 one recorded
    /// frame interval later. `host_time_ms` = recorded offset + (loop count x (last offset + the
    /// median recorded frame interval)), so it is strictly increasing across loops.
    fn next_frame(&mut self, timeout: Duration) -> io::Result<Option<RawFrame>> {
        if !self.streaming {
            return Err(io::Error::new(ErrorKind::NotConnected, "not streaming"));
        }

        let start = self.start_time.unwrap();
        
        // Handle looping or end of playback
        if self.next >= self.files.len() {
            if !self.loops {
                return Ok(None);
            }
            // Start over from frame 0, one recorded interval later
            self.loop_count += 1;
            self.next = 0;
        }

        let idx = self.next;
        let offset_ms = self.times_ms[idx];
        
        // Recorded time of this frame across loops, then the wall-clock time it is due (scaled by
        // the speed; 0 = no waiting).
        let last_offset = *self.times_ms.last().unwrap_or(&0);
        let median_interval = calculate_median_interval(&self.times_ms);
        let recorded = offset_ms + self.loop_count * (last_offset + median_interval);
        let target_elapsed = if self.speed > 0.0 { (recorded as f64 / self.speed) as u64 } else { 0 };
        let now = start.elapsed();
        
        if now < Duration::from_millis(target_elapsed) {
            let wait_time = Duration::from_millis(target_elapsed) - now;
            if wait_time > timeout {
                std::thread::sleep(timeout);
                return Ok(None);
            }
            std::thread::sleep(wait_time);
        }

        // Read and validate frame file
        let path = &self.files[idx];
        let bytes = std::fs::read(path)?;
        
        if bytes.len() != self.mode.frame_bytes() {
            return Err(io::Error::new(ErrorKind::InvalidData, "frame has wrong size"));
        }

        let host_time = recorded;

        self.next += 1;
        
        Ok(Some(RawFrame { bytes, host_time_ms: host_time }))
    }

    fn stop_stream(&mut self) -> io::Result<()> {
        self.streaming = false;
        self.start_time = None;
        Ok(())
    }
}

// Helper functions

fn extract_counter(path: &Path) -> i64 {
    let name = path.file_name().and_then(|s| s.to_str()).unwrap_or("");
    // Extract number after last underscore before .y16
    if let Some(pos) = name.rfind('_') {
        let num_part = &name[pos + 1..];
        if let Some(dot_pos) = num_part.find('.') {
            return num_part[..dot_pos].parse().unwrap_or(-1);
        }
        return num_part.parse().unwrap_or(-1);
    }
    -1
}

fn parse_size_from_name(name: &str) -> io::Result<(u32, u32)> {
    // Format: f_<W>x<H>_<n>.y16
    let parts: Vec<&str> = name.split('_').collect();
    if parts.len() < 2 {
        return Err(io::Error::new(ErrorKind::InvalidData, "invalid frame name"));
    }
    
    let size_part = parts[1];
    let dims: Vec<&str> = size_part.split('x').collect();
    if dims.len() != 2 {
        return Err(io::Error::new(ErrorKind::InvalidData, "invalid dimensions in name"));
    }
    
    let w = dims[0].parse().map_err(|_| io::Error::new(ErrorKind::InvalidData, "invalid width"))?;
    let h = dims[1].parse().map_err(|_| io::Error::new(ErrorKind::InvalidData, "invalid height"))?;
    
    Ok((w, h))
}

fn parse_cap_log(dir: &Path, frames: &[PathBuf]) -> Option<Vec<u64>> {
    let log_path = dir.join("cap.log");
    if !log_path.is_file() {
        return None;
    }

    let content = std::fs::read_to_string(log_path).ok()?;
    // Only the frame completion lines ("[<seconds>] frame <n> complete ...") carry a time.
    let mut numbered: Vec<(i64, f64)> = Vec::new();
    let mut positional: Vec<f64> = Vec::new();
    for line in content.lines() {
        if !line.contains("frame") || !line.contains("complete") {
            continue;
        }
        let Some(bracket_start) = line.find('[') else { continue };
        let Some(bracket_end) = line[bracket_start..].find(']') else { continue };
        let time_str = &line[bracket_start + 1..bracket_start + bracket_end];
        // Remove a trailing 's' if present (e.g. "2.0s" -> "2.0")
        let Ok(t) = time_str.strip_suffix('s').unwrap_or(time_str).parse::<f64>() else { continue };
        // The completion line names its frame number (the first token after "frame ").
        let number = line
            .find("frame ")
            .and_then(|p| line[p + "frame ".len()..].split_whitespace().next())
            .and_then(|tok| tok.parse::<i64>().ok());
        match number {
            Some(n) => numbered.push((n, t)),
            None => positional.push(t),
        }
    }

    // The times are matched to the frame files by frame number, not by position (review point
    // 7): a deleted frame file or an extra log line must not shift every later frame's time.
    // Each file's counter looks up its own line; a frame with no line makes the whole timing
    // unknown (None -> the caller's even spacing). A log without any frame number keeps the
    // old positional matching.
    let times: Vec<f64> = if numbered.is_empty() {
        if positional.len() < frames.len() {
            return None;
        }
        positional.iter().take(frames.len()).copied().collect()
    } else {
        let mut by_number = std::collections::HashMap::new();
        for (n, t) in &numbered {
            by_number.insert(*n, *t); // a repeated number: the last line wins
        }
        let mut times = Vec::with_capacity(frames.len());
        for f in frames {
            times.push(*by_number.get(&extract_counter(f))?);
        }
        times
    };
    if times.is_empty() {
        return None;
    }

    // Milliseconds relative to the first frame's timestamp. A line earlier than the first
    // clamps to 0 (the float-to-int cast saturates), so out-of-order log lines cannot wrap
    // around.
    let base = times[0];
    Some(times.iter().map(|&t| ((t - base) * 1000.0).round() as u64).collect())
}

fn calculate_median_interval(times: &[u64]) -> u64 {
    if times.len() < 2 {
        return 200; // Default interval
    }

    // Out-of-order times (a cap.log line earlier than the one before it) must not underflow.
    let mut intervals: Vec<u64> = times.windows(2).map(|w| w[1].saturating_sub(w[0])).collect();
    intervals.sort_unstable();
    intervals[intervals.len() / 2]
}

use std::io::ErrorKind;