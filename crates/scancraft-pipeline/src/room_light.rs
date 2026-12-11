//! Full-field HD under room light: the depth engine gives little depth while the IR image is
//! bright.
//!
//! In Full-field HD the scanner computes depth from its own projected pattern, and the IR image
//! that comes with each depth image shows the scene by the light around it (with the lights off
//! it is almost black: median 16, 99th percentile about 35 at 3000 us / gain 1). Room light
//! that reaches the camera drowns the pattern. Measured on a handheld recording of 2026-12-11
//! (docs/reports/2026-12-11-ff-few-points.md): with a ceiling lamp on, the IR image's 99th
//! percentile was 88-182 (5th-95th percentile of the frames) and the depth image covered 3.2 %
//! of the pixels (median); after the lamp was switched off, mid-pass at the same distance, the
//! 99th percentile was 33-47 and the coverage 12.7 %. A recording of another scene in the dark
//! stayed at 25-38 (7.1 % coverage). Not overexposure: under 0.2 % of the pixels were saturated
//! either way. [`RoomLight`] watches the last frames and says when the depth is thin while the
//! IR image is that bright, so the app can ask to dim the lights.

use scancraft_core::SensorFrame;
use std::collections::VecDeque;

/// Frames the decision looks back over (about 2 s of Full-field HD over USB).
pub const WINDOW: usize = 12;
/// Frames needed before anything is said.
pub const MIN_FRAMES: usize = 6;
/// IR 99th percentile (0-255) from which the room light is too bright: halfway between the
/// darkest lamp-lit frames (88) and the brightest dark ones (47) of the measurement.
pub const BRIGHT_P99: u8 = 64;
/// Share of the depth image with depth below which the depth counts as thin.
pub const THIN_COVERAGE: f32 = 0.08;
/// Every this many pixels is sampled.
const STEP: usize = 4;

/// The last frames' depth coverage and IR brightness.
#[derive(Debug, Clone, Default)]
pub struct RoomLight {
    window: VecDeque<(f32, u8)>,
}

impl RoomLight {
    /// Adds a frame with a depth image and an IR image (others are ignored).
    pub fn observe(&mut self, frame: &SensorFrame) {
        let (Some(depth), Some(ir)) = (frame.depth.as_ref(), frame.ir.as_ref()) else { return };
        let Some(p99) = ir_p99(&ir.left.data, ir.left.channels.max(1) as usize) else { return };
        let n = depth.data.len().div_ceil(STEP);
        if n == 0 {
            return;
        }
        let valid = depth.data.iter().step_by(STEP).filter(|&&raw| raw != 0).count();
        self.push(valid as f32 / n as f32, p99);
    }

    /// Adds one frame's depth coverage (0..=1) and IR 99th percentile.
    pub fn push(&mut self, coverage: f32, ir_p99: u8) {
        if self.window.len() == WINDOW {
            self.window.pop_front();
        }
        self.window.push_back((coverage, ir_p99));
    }

    /// The depth over the last frames is thin and the IR image bright: room light drowns the
    /// projected pattern (medians over the window, so single frames do not flip it).
    pub fn too_bright(&self) -> bool {
        if self.window.len() < MIN_FRAMES {
            return false;
        }
        let mut coverage: Vec<f32> = self.window.iter().map(|w| w.0).collect();
        let mut bright: Vec<u8> = self.window.iter().map(|w| w.1).collect();
        let mid = coverage.len() / 2;
        let coverage = *coverage.select_nth_unstable_by(mid, f32::total_cmp).1;
        let bright = *bright.select_nth_unstable(mid).1;
        bright >= BRIGHT_P99 && coverage < THIN_COVERAGE
    }

    /// Forgets the frames seen (a new pass, a pause).
    pub fn clear(&mut self) {
        self.window.clear();
    }
}

/// 99th percentile of the first channel of an image, sampled; `None` for an empty image.
fn ir_p99(data: &[u8], channels: usize) -> Option<u8> {
    let mut hist = [0u32; 256];
    let mut n = 0u32;
    for &b in data.iter().step_by(channels * STEP) {
        hist[b as usize] += 1;
        n += 1;
    }
    if n == 0 {
        return None;
    }
    let target = (n as f64 * 0.99).ceil() as u32;
    let mut acc = 0;
    for (value, &count) in hist.iter().enumerate() {
        acc += count;
        if acc >= target {
            return Some(value as u8);
        }
    }
    Some(255)
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_core::{DepthMap, IrImages, RgbImage};

    fn frame(depth_share: f32, lamp: bool) -> SensorFrame {
        let (w, h) = (64u32, 48u32);
        let n = (w * h) as usize;
        let valid = (n as f32 * depth_share) as usize;
        // `valid` pixels with depth, spread over the image (37 is coprime with 64 x 48).
        let data: Vec<u16> = (0..n).map(|i| if (i * 37) % n < valid { 3000 } else { 0 }).collect();
        let depth = DepthMap::new(w, h, 0.1, data);
        // Dark room: black level 16 with a faint pattern up to ~35. Lamp: a lit patch.
        let ir: Vec<u8> = (0..n).map(|i| if lamp && i % 20 == 0 { 150 } else if i % 50 == 0 { 35 } else { 16 }).collect();
        let mut f = SensorFrame::new(0, 0);
        f.depth = Some(depth);
        f.ir = Some(IrImages { left: RgbImage { width: w, height: h, channels: 1, data: ir }, right: None, rectified: false, rig: None });
        f
    }

    #[test]
    fn thin_depth_under_a_bright_ir_image_is_room_light() {
        let mut light = RoomLight::default();
        for _ in 0..MIN_FRAMES - 1 {
            light.observe(&frame(0.03, true));
        }
        assert!(!light.too_bright(), "not before {MIN_FRAMES} frames");
        light.observe(&frame(0.03, true));
        assert!(light.too_bright());
        // The lamp switched off: once most of the window is dark, the hint goes.
        for _ in 0..WINDOW / 2 + 1 {
            light.observe(&frame(0.13, false));
        }
        assert!(!light.too_bright());
    }

    #[test]
    fn a_dark_room_or_enough_depth_says_nothing() {
        let mut dark = RoomLight::default();
        let mut lit_but_fine = RoomLight::default();
        for _ in 0..WINDOW {
            dark.observe(&frame(0.02, false));
            lit_but_fine.observe(&frame(0.2, true));
        }
        assert!(!dark.too_bright(), "thin depth in the dark is not the room light");
        assert!(!lit_but_fine.too_bright(), "a bright image with plenty of depth needs no hint");
    }

    #[test]
    fn the_measured_frames_fall_on_the_right_side() {
        // Medians of the 2026-12-11 recordings: lamp on (3.2 %, p99 134), lamp off (12.7 %, 36),
        // the morning's dark scene (7.1 %, 31).
        for (coverage, p99, expected) in [(0.032, 134, true), (0.127, 36, false), (0.071, 31, false), (0.03, 88, true)] {
            let mut light = RoomLight::default();
            for _ in 0..WINDOW {
                light.push(coverage, p99);
            }
            assert_eq!(light.too_bright(), expected, "coverage {coverage}, p99 {p99}");
        }
    }
}
