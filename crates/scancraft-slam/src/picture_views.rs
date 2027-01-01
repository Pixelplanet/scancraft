//! The small pictures the picture search compares with (a lost Color scan, a continued Color pass).
//! One view belongs to one stored frame of the pass. It keeps no place of its own: where one is
//! needed, the frame's present pose is taken ([`Tracker::placed_views`]). So whatever moves,
//! discards or restores frames says it for the views too. The search itself is in `scancraft-color`.

use super::*;
use glam::Vec2;
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

/// The picture the search compares, grey, px.
pub const VIEW_SIZE: (usize, usize) = (320, 256);
/// At most this many views per pass.
pub const MAX_PICTURE_VIEWS: usize = 400;

const PIXEL_STEPS: f32 = 64.;
/// (The centre of a corner at the picture's edge can lie just outside it.)
const PIXEL_OFFSET: f32 = 1.;
const POINT_STEPS: f32 = 32.;

/// A corner of the picture with its measured surface point, quantised as it is saved.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ViewCorner {
    /// In the small picture, 1/64 px.
    pub pixel: [u16; 2],
    /// In the scanner's frame of the view's stored frame, 1/32 mm.
    pub point: [i16; 3],
}

impl ViewCorner {
    /// `None` if either does not fit.
    pub fn new(pixel: Vec2, point: Vec3) -> Option<Self> {
        let q = |v: f32, steps: f32| (v * steps).round();
        let (u, v) = (q(pixel.x + PIXEL_OFFSET, PIXEL_STEPS), q(pixel.y + PIXEL_OFFSET, PIXEL_STEPS));
        let p = point.to_array().map(|c| q(c, POINT_STEPS));
        let fits = |c: f32| c >= 0. && c <= u16::MAX as f32;
        (fits(u) && fits(v) && p.iter().all(|c| c.abs() <= i16::MAX as f32))
            .then(|| Self { pixel: [u as u16, v as u16], point: p.map(|c| c as i16) })
    }

    pub fn pixel(&self) -> Vec2 {
        Vec2::new(self.pixel[0] as f32, self.pixel[1] as f32) / PIXEL_STEPS - PIXEL_OFFSET
    }

    pub fn point(&self) -> Vec3 {
        Vec3::new(self.point[0] as f32, self.point[1] as f32, self.point[2] as f32) / POINT_STEPS
    }
}

#[derive(Debug, Default)]
pub struct PictureView {
    /// The id of the stored frame. (Frame numbers start over in every capture.)
    pub frame: u64,
    pub corners: Box<[ViewCorner]>,
    /// The grey picture until it is encoded.
    pub grey: Mutex<Vec<u8>>,
    /// The picture as it is kept, saved and searched.
    pub jpeg: OnceLock<Vec<u8>>,
    /// What the first sweep of the search compares, worked out from `jpeg`.
    pub thumb: Mutex<Option<Arc<[f32]>>>,
    /// Which measured points the frame had when the view was made ([`Keyframe::picture_mark`]),
    /// set by [`Tracker::add_picture_view`]. An older version that tracks the pass again leaves the
    /// saved views in place, and the new frames can have the same ids.
    pub mark: u64,
    /// What a later version saved with the view, carried along.
    pub extra: Vec<u8>,
}

impl Keyframe {
    /// A hash of the first measured points, which no pose changes (FNV-1a; the fill is not the
    /// same set before and after saving and is left out).
    fn picture_mark(&self) -> u64 {
        let measured = self.points.iter().filter(|p| !p.is_fill()).take(64);
        measured.flat_map(|p| p.p).flat_map(|c| c.to_bits().to_le_bytes()).fold(0xcbf2_9ce4_8422_2325, |h, b| (h ^ b as u64).wrapping_mul(0x100_0000_01b3))
    }
}

impl Tracker {
    /// Keeps `view` for the stored frame it names. `None` if there is no such frame, or if the views
    /// already cover its place well enough. Views of frames that place nothing now (discarded, of
    /// an earlier world) cover nothing: at the limit they make room first.
    pub fn add_picture_view(&mut self, mut view: PictureView) -> Option<Arc<PictureView>> {
        let frame = self.keyframes.iter().rev().find(|k| k.id == view.frame)?;
        let pose = frame.pose;
        view.mark = frame.picture_mark();
        if self.picture_views.len() >= MAX_PICTURE_VIEWS {
            // Evict the most redundant adjacent sample, keeping coverage of earlier sides even
            // over many turns.
            let poses: HashMap<u64, Transform> = self.keyframes.iter().map(|k| (k.id, k.pose)).collect();
            let placed = self.placed_frames();
            let distance = |a: Transform, b: Transform| {
                a.rotation.angle_between(b.rotation).to_degrees() + a.translation.distance(b.translation) / 6.
            };
            let (shown, hidden): (Vec<usize>, Vec<usize>) = (0..self.picture_views.len()).partition(|&i| placed.contains_key(&self.picture_views[i].frame));
            let group = if hidden.is_empty() { &shown } else { &hidden };
            let at = |i: usize| poses.get(&self.picture_views[i].frame).copied().unwrap_or_default();
            let closest = group.windows(2).map(|p| (p[1], distance(at(p[0]), at(p[1])))).min_by(|a, b| a.1.total_cmp(&b.1));
            let out = match closest {
                Some((i, d)) => {
                    if hidden.is_empty() && !group.iter().all(|&u| distance(at(u), pose) > d * 0.5) {
                        return None;
                    }
                    i
                }
                None => *group.first()?,
            };
            self.picture_views.remove(out);
        }
        let view = Arc::new(view);
        self.picture_views.push(view.clone());
        Some(view)
    }

    pub fn picture_views(&self) -> &[Arc<PictureView>] {
        &self.picture_views
    }

    /// Keeps the views of the same frames: saved ones, or those of another tracker (a rebuild with
    /// moved poses: Check Pass, Track Again). Those of frames this one does not have are left behind.
    pub fn set_picture_views(&mut self, views: Vec<Arc<PictureView>>) {
        let marks: HashMap<u64, u64> = self.keyframes.iter().map(|k| (k.id, k.picture_mark())).collect();
        self.picture_views = views.into_iter().filter(|v| marks.get(&v.frame) == Some(&v.mark)).collect();
    }

    /// Where each frame that may place a picture is now: kept, and of the present world (the
    /// poses of another one say nothing about the model).
    pub fn placed_frames(&self) -> HashMap<u64, Transform> {
        let present = self.world_start_keyframe_id;
        self.keyframes.iter().filter(|k| !k.discarded && self.world_of(k.id) == present).map(|k| (k.id, k.pose)).collect()
    }

    /// Those of `views` that can be searched, each with the present pose of its frame.
    pub fn placed_views(&self, views: &[Arc<PictureView>]) -> Vec<(Arc<PictureView>, Transform)> {
        let poses = self.placed_frames();
        views.iter().filter_map(|v| Some((v.clone(), *poses.get(&v.frame)?))).collect()
    }

    /// Goes up whenever frames are discarded, restored or removed, or a new world starts: what
    /// was concluded from them before no longer stands.
    pub fn frames_revision(&self) -> u64 {
        self.frames_revision
    }
}
