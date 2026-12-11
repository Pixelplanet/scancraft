//! Full-field HD exposure: image statistics of a frame and a draft host-side auto exposure.
//!
//! Over USB the Full-field preset's `0x911 3000` / gain 1 holds the whole pass (no auto exposure,
//! report `docs/reports/2026-12-11-usb-missing-modes.md` item 1). This module is the draft of an
//! auto exposure that steps `0x911` by the depth coverage it gets (IR saturation as a guard); it is **not wired** into any stream yet
//! and stays off until live exposure writes over HID (`SCANCRAFT_USB_LIVE_EXPOSURE`) have been
//! checked live. Limits come from the 2026-12-04 USB exposure table: above about 8 ms the frame
//! rate halves (15 ms: 6.7 fps) and the image does not get brighter, so the controller never
//! goes above [`FfAutoExposure::max_us`]. Its 1500-8000 µs limits are wider than what may go
//! into a running USB stream today ([`crate::control::USB_LIVE_EXPOSURE_US`], Revo's live
//! 3000-5100 µs): wiring it over USB needs a measured live step that widens that range first.

use scancraft_core::{DepthMap, RgbImage};

/// Brightness statistics of one IR image (sampled every 4th pixel).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct IrStats {
    /// Mean grey value 0..255.
    pub mean: f32,
    /// Share of pixels at or above [`SATURATED`].
    pub saturated: f32,
    /// Share of pixels below [`DARK`].
    pub dark: f32,
}

/// Grey value counted as saturated.
pub const SATURATED: u8 = 250;
/// Grey value counted as dark (no usable pattern contrast).
pub const DARK: u8 = 8;

/// [`IrStats`] of a grey image; all zero for an empty one.
pub fn ir_stats(img: &RgbImage) -> IrStats {
    let step = 4 * img.channels.max(1) as usize;
    let (mut sum, mut sat, mut dark, mut n) = (0u64, 0u32, 0u32, 0u32);
    for &v in img.data.iter().step_by(step) {
        sum += v as u64;
        sat += (v >= SATURATED) as u32;
        dark += (v < DARK) as u32;
        n += 1;
    }
    if n == 0 {
        return IrStats::default();
    }
    let n = n as f32;
    IrStats { mean: sum as f32 / n, saturated: sat as f32 / n, dark: dark as f32 / n }
}

/// Share of depth pixels with a value.
pub fn depth_coverage(depth: &DepthMap) -> f32 {
    if depth.data.is_empty() {
        return 0.0;
    }
    depth.valid_pixel_count() as f32 / depth.data.len() as f32
}

/// Draft auto exposure for Full-field HD. It steers by **depth coverage**, not by IR brightness:
/// on the user's 2026-12-11 USB pass with the room lights on, frames with a brighter IR image had
/// *less* depth (IR mean 20-40: median coverage 4.2 %, below 20: 14.1 %; correlation -0.70),
/// so more light from the room washes the pattern out and "brighter" is not "better". The
/// controller therefore probes one step, compares the mean coverage of a few frames before and
/// after, keeps the direction that gave more depth and turns round otherwise; saturation always
/// steps down. Pure: the caller feeds it one [`FrameStats`] per frame and sends what it returns.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FfAutoExposure {
    /// Lowest exposure, µs.
    pub min_us: u32,
    /// Highest exposure, µs: above about 8 ms the USB frame rate halves (2026-12-04 table).
    pub max_us: u32,
    /// Above this share of saturated IR pixels (either camera) the exposure goes down.
    pub max_saturated: f32,
    /// Factor of one step.
    pub step: f32,
    /// Frames ignored after a change (the DSP applies a new value a frame or two later).
    pub settle_frames: u32,
    /// Frames averaged per measurement once settled (coverage is noisy frame to frame).
    pub measure_frames: u32,
    /// A step counts as better / worse only beyond this relative change of mean coverage.
    pub min_gain: f32,
    /// Frames to stay at a value that neither step improved before probing again.
    pub hold_frames: u32,
}

impl Default for FfAutoExposure {
    fn default() -> Self {
        Self { min_us: 1500, max_us: 8000, max_saturated: 0.02, step: 1.3, settle_frames: 3, measure_frames: 6, min_gain: 0.05, hold_frames: 60 }
    }
}

/// What the controller needs of one frame.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FrameStats {
    pub left: IrStats,
    pub right: IrStats,
    /// [`depth_coverage`] of the frame.
    pub coverage: f32,
}

/// The controller's memory between frames ([`FfAutoExposure::next`]).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FfAeState {
    /// Frames since the last change (or since the start).
    since_change: u32,
    /// Coverage summed over the current measurement and its frame count.
    sum: f32,
    n: u32,
    /// Mean coverage measured at the exposure before the last probe step, and that exposure.
    before: Option<(u32, f32)>,
    /// +1 longer, -1 shorter: the direction of the next probe.
    direction: i8,
    /// Frames left to hold before the next probe.
    hold: u32,
}

impl FfAutoExposure {
    fn round(&self, us: f32) -> u32 {
        // Multiples of 100 µs, as Revo's slider sends them.
        (((us as u32) + 50) / 100 * 100).clamp(self.min_us, self.max_us)
    }

    fn stepped(&self, current: u32, direction: i8) -> u32 {
        let us = if direction >= 0 { current as f32 * self.step } else { current as f32 / self.step };
        self.round(us)
    }

    /// Feeds one frame at exposure `current_us`; returns the exposure to send, or `None` to keep
    /// it. A returned value resets the settle count, so the caller must send it.
    pub fn next(&self, state: &mut FfAeState, current_us: u32, frame: FrameStats) -> Option<u32> {
        if state.direction == 0 {
            state.direction = 1;
        }
        // Outside the limits (a user value such as 15 ms): back inside at once.
        let inside = current_us.clamp(self.min_us, self.max_us);
        if inside != current_us {
            return Some(self.change(state, inside, None));
        }
        state.since_change += 1;
        if frame.left.saturated.max(frame.right.saturated) > self.max_saturated && current_us > self.min_us {
            state.direction = -1;
            return Some(self.change(state, self.stepped(current_us, -1), None));
        }
        if state.since_change <= self.settle_frames {
            return None;
        }
        state.sum += frame.coverage;
        state.n += 1;
        if state.n < self.measure_frames {
            return None;
        }
        let mean = state.sum / state.n as f32;
        state.sum = 0.0;
        state.n = 0;
        if state.hold > 0 {
            state.hold = state.hold.saturating_sub(self.measure_frames);
            return None;
        }
        match state.before {
            // First measurement at this value: probe one step.
            None => {
                let next = self.stepped(current_us, state.direction);
                if next == current_us {
                    state.direction = -state.direction;
                    let back = self.stepped(current_us, state.direction);
                    return (back != current_us).then(|| self.change(state, back, Some((current_us, mean))));
                }
                Some(self.change(state, next, Some((current_us, mean))))
            }
            Some((before_us, before_mean)) => {
                if mean > before_mean * (1.0 + self.min_gain) + 1e-4 {
                    // Better: keep going the same way (and remember this value as the base).
                    let next = self.stepped(current_us, state.direction);
                    if next == current_us {
                        state.before = None;
                        state.hold = self.hold_frames;
                        return None;
                    }
                    Some(self.change(state, next, Some((current_us, mean))))
                } else {
                    // Worse, or no clear difference: back to the value before the probe, hold it a
                    // while, and probe the other way next time (no drift on a flat response).
                    state.direction = -state.direction;
                    let back = self.change(state, before_us, None);
                    state.hold = self.hold_frames;
                    Some(back)
                }
            }
        }
    }

    fn change(&self, state: &mut FfAeState, to: u32, before: Option<(u32, f32)>) -> u32 {
        state.since_change = 0;
        state.sum = 0.0;
        state.n = 0;
        state.before = before;
        to
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gray(values: impl Fn(usize) -> u8) -> RgbImage {
        RgbImage { width: 64, height: 32, channels: 1, data: (0..64 * 32).map(values).collect() }
    }

    fn frame(coverage: f32, saturated: f32) -> FrameStats {
        let ir = IrStats { mean: 30.0, saturated, dark: 0.0 };
        FrameStats { left: ir, right: ir, coverage }
    }

    /// Runs the controller on a scene whose coverage depends on the exposure only.
    /// Returns the exposure held most often over the last half of the frames, and every value sent.
    fn run(ae: &FfAutoExposure, start: u32, frames: usize, coverage_at: impl Fn(u32) -> f32) -> (u32, Vec<u32>) {
        let mut state = FfAeState::default();
        let mut us = start;
        let mut sent = Vec::new();
        let mut held = std::collections::BTreeMap::<u32, usize>::new();
        for i in 0..frames {
            if let Some(n) = ae.next(&mut state, us, frame(coverage_at(us), 0.0)) {
                us = n;
                sent.push(n);
            }
            if i >= frames / 2 {
                *held.entry(us).or_default() += 1;
            }
        }
        let most = held.into_iter().max_by_key(|&(_, n)| n).map(|(v, _)| v).unwrap();
        (most, sent)
    }

    #[test]
    fn statistics_count_saturated_and_dark_pixels() {
        let s = ir_stats(&gray(|i| if i % 2 == 0 { 255 } else { 0 }));
        // Every 4th pixel is sampled: all even, so all saturated.
        assert_eq!(s.saturated, 1.0);
        let s = ir_stats(&gray(|i| if (i / 4) % 4 == 0 { 255 } else { 2 }));
        assert!((s.saturated - 0.25).abs() < 1e-6 && (s.dark - 0.75).abs() < 1e-6, "{s:?}");
        assert!((s.mean - (255.0 + 3.0 * 2.0) / 4.0).abs() < 1e-3);
        assert_eq!(ir_stats(&RgbImage { width: 0, height: 0, channels: 1, data: vec![] }), IrStats::default());
        let mut d = DepthMap::new(4, 2, 0.01, vec![0; 8]);
        d.data[..2].fill(30_000);
        assert_eq!(depth_coverage(&d), 0.25);
    }

    #[test]
    fn climbs_towards_more_depth_in_either_direction() {
        let ae = FfAutoExposure::default();
        // A dark room: more exposure, more depth, up to the 8 ms limit.
        let (us, sent) = run(&ae, 3000, 400, |us| us as f32 / 10_000.0);
        assert_eq!(us, 8000, "{sent:?}");
        // Room light washing out the pattern: less exposure gives more depth.
        // (1800 -> 1500 gains under `min_gain` here, so either is the end.)
        let (us, sent) = run(&ae, 3000, 400, |us| 1.0 - us as f32 / 10_000.0);
        assert!(us <= 1800, "{us} {sent:?}");
        // A peak at about 4 ms: ends next to it, not at a limit.
        let (us, sent) = run(&ae, 2000, 600, |us| 1.0 - ((us as f32 - 4000.0) / 3000.0).abs());
        assert!((3000..=5200).contains(&us), "{us} {sent:?}");
        assert!(sent.iter().all(|&s| (1500..=8000).contains(&s)), "{sent:?}");
    }

    #[test]
    fn a_flat_response_holds_and_saturation_always_steps_down() {
        let ae = FfAutoExposure::default();
        let (us, sent) = run(&ae, 3000, 200, |_| 0.07);
        assert_eq!(us, 3000, "stays at the start on a flat response: {sent:?}");
        assert!(sent.len() <= 12, "a probe and back per hold period: {sent:?}");
        let mut state = FfAeState::default();
        assert_eq!(ae.next(&mut state, 3000, frame(0.2, 0.10)), Some(2300), "saturated: down at once");
        assert_eq!(ae.next(&mut state, 1500, frame(0.2, 0.10)), None, "not below the limit");
        // A user value outside the limits comes back inside at once.
        assert_eq!(ae.next(&mut FfAeState::default(), 15_000, frame(0.2, 0.0)), Some(8000));
        // Nothing is decided while settling or measuring.
        let mut state = FfAeState::default();
        for _ in 0..(ae.settle_frames + ae.measure_frames - 1) {
            assert_eq!(ae.next(&mut state, 3000, frame(0.1, 0.0)), None);
        }
        assert!(ae.next(&mut state, 3000, frame(0.1, 0.0)).is_some(), "first probe after one measurement");
    }
}
