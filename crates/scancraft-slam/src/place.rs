//! What a pass keeps to find the scanner's place again (Continue Pass) when its own frames cannot
//! say it. Cross Lines tracked on the dot pattern stores the laser lines, while the scanner is placed
//! by a second tracker on the dense dot depth. A thinned copy of that tracker's frames, each with the
//! features of its colour picture, stays with the pass's tracker ([`Tracker::set_place_frames`]).
//!
//! The place comes from the pictures ([`Tracker::begin_locating_at_hints`]): on a desk, what this mode
//! is for, the shape fits anywhere along itself. Measured on a recorded desk scan (2026-12-27,
//! docs/reports/2026-12-27-cross-lines-feature.md): located by shape, the dot tracker went on for 100
//! pictures without a place although it stood right on it.
//!
//! The frames are poses in the pass's own frame, so they are only as good as the pass's poses are the
//! ones they were found with. A tracker never moves its stored frames, and one made anew
//! ([`Tracker::from_keyframes`]: Track Again, Check Pass, a change of scale) has no place frames; whoever
//! saves them keeps [`poses_key`] beside them.

use super::*;

/// A feature of a colour picture that has a surface point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PictureFeature {
    /// Where in the picture, px.
    pub pixel: [u16; 2],
    /// Its point, in the frame of the depth it was read from, mm.
    pub point: Vec3,
    pub descriptor: [u64; 4],
}

/// A frame the scanner can be placed by: surface (without the points that are only fused) and picture.
#[derive(Debug, Clone)]
pub struct PlaceFrame {
    /// The id the pass's next stored frame was to get when this one was taken: it goes with that one.
    pub stored: u64,
    pub frame: KeyframeData,
    pub picture: std::sync::Arc<[PictureFeature]>,
}

/// Identifies the stored frames of a pass by their ids and poses (not by what was discarded). Place
/// frames read from a file belong to the pass only if this is what it was when they were written.
pub fn poses_key(frames: &[KeyframeData]) -> u64 {
    let mut key = 0xcbf2_9ce4_8422_2325_u64; // FNV-1a: the same in every version, it is saved.
    let mut add = |bytes: &[u8]| {
        for &b in bytes {
            key = (key ^ b as u64).wrapping_mul(0x0100_0000_01b3);
        }
    };
    for f in frames {
        add(&f.id.to_le_bytes());
        for v in f.pose.rotation.to_array().iter().chain(&f.pose.translation.to_array()) {
            add(&v.to_bits().to_le_bytes());
        }
    }
    key
}

/// The shape may move a pose found on a picture this far (mm at the surface, radians), and two
/// pictures must agree as well as this. Measured: 0.2-1.8 mm and up to 1.4 degrees.
const HINT_AGREES: (f32, f32) = (5.0, 3.0 * std::f32::consts::PI / 180.0);

/// Search radii for the fit that starts at a picture's pose: it is right to a millimetre or two.
const HINT_GATES_MM: [f32; 2] = [4.0, 2.0];

impl Tracker {
    /// Keeps `frames` (in this tracker's world) for the next time the scanner must find its place in
    /// this pass, instead of the ones it has.
    pub fn set_place_frames(&mut self, frames: Vec<PlaceFrame>) {
        self.place_frames = frames.into();
    }

    /// All that are kept, also those that do not count at the moment ([`is_place`](Self::is_place)):
    /// what a save writes and what the next capture hands on, because a discarded stretch can come back.
    pub fn place_frames(&self) -> &[PlaceFrame] {
        &self.place_frames
    }

    /// Whether the scanner can be placed by any of them.
    pub fn has_place_frames(&self) -> bool {
        self.place_frames.iter().any(|f| self.is_place(f))
    }

    /// Whether the scanner may be placed by this one: not while its stretch is discarded (an undone
    /// capture of a moved object, a slide).
    pub fn is_place(&self, frame: &PlaceFrame) -> bool {
        // (Stored in the order of their ids.)
        let next = self.keyframes.partition_point(|k| k.id < frame.stored);
        self.keyframes.get(next).or(self.keyframes.last()).is_some_and(|k| !k.discarded)
    }

    /// The id the next frame this tracker stores will get.
    pub fn next_frame_id(&self) -> u64 {
        self.next_keyframe_id
    }

    /// Like [`begin_locating`](Self::begin_locating), but the place comes from prior hints alone
    /// (poses found on pictures): the surface refines and checks them and never says a place itself.
    pub fn begin_locating_at_hints(&mut self) -> bool {
        self.located_by_hints = self.begin_locating();
        self.located_by_hints
    }

    /// One frame of such a search: the fit that locks it, or the best there is. A lock takes two hints
    /// that agree: the first is followed by the surface until the second comes.
    pub(super) fn locate_at_hint(&mut self, source: &[(Vec3, Vec3)], target: &PlaneTarget, depth: Option<(&DepthMap, PinholeIntrinsics)>) -> Located {
        let centre = source.iter().map(|(p, _)| *p).sum::<Vec3>() / source.len().max(1) as f32;
        let agree = |a: &Transform, b: &Transform| {
            a.transform_point3(centre).distance(b.transform_point3(centre)) <= HINT_AGREES.0 && a.rotation.angle_between(b.rotation) <= HINT_AGREES.1
        };
        let fit = |start: Transform, gates: &[f32]| {
            let r = align(source, target, start, gates, self.config.iterations_per_gate);
            let conflict = depth.map_or(0.0, |(d, k)| self.visibility_conflict(&r.pose, d, k));
            let fits = r.inliers >= self.registration_limit
                && r.inlier_ratio >= self.config.relocalize_min_inlier_ratio
                && r.rmse_mm <= self.config.max_rmse_mm
                && conflict <= self.config.relocalize_max_visibility_conflict;
            (fits, r, conflict)
        };
        let followed = self.locate_candidate.map(|p| fit(p, &self.config.gates_mm)).filter(|f| f.0);
        let hinted = self.hint.map(|h| (h.pose, fit(h.pose, &HINT_GATES_MM)));
        let placed = hinted.filter(|(pose, f)| f.0 && agree(pose, &f.1.pose)).map(|(_, f)| f);
        self.last_fit.loss_reason = match (&hinted, &placed) {
            (None, _) => None,
            (Some(_), None) => Some("residual"),
            (Some(_), Some(_)) => Some("confirming"),
        };
        match (placed, followed) {
            (Some((_, r, c)), Some((_, f, _))) if agree(&r.pose, &f.pose) => {
                self.last_fit.loss_reason = None;
                self.locate_candidate = None;
                Located::Lock(r, c)
            }
            (Some((_, r, c)), _) | (None, Some((_, r, c))) => {
                self.locate_candidate = Some(r.pose);
                Located::Candidate(r, c)
            }
            (None, None) => {
                self.locate_candidate = None;
                Located::Nothing(hinted.map(|(_, (_, r, c))| (r, c)))
            }
        }
    }
}
