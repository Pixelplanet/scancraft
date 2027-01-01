//! The first answer is private to the search. Even after a good depth
//! check it never becomes a tracker hint or an input to the next solve.
use super::{FrameGeometry, SensorFrame, Tracker, TrackingState, TrackingStatus};
use rayon::prelude::*;
use scancraft_color::picture_return::{finish, neighbouring, view_of_picture, PictureSearch, Proposal};
use scancraft_color::RgbKeyframe;
use scancraft_core::Transform;
use scancraft_slam::{Keyframe, PictureView, MAX_PICTURE_VIEWS};
use std::collections::HashSet;
use std::sync::Arc;

/// A continued pass asks the pictures alone for this long. Without a proposal that passes the
/// surface check by then, the checked shape sweep runs on the same frames as well: the pictures
/// answer only near where one was taken, and a scanner that was moved is not near any.
const SHAPE_TOO_AFTER_MS: u64 = 3000;

/// A view made from a texture picture of frames that saved none.
struct Older {
    view: Arc<PictureView>,
    /// The stored frame it moves with, and where the picture was taken from, seen from there.
    anchor: u64,
    from_anchor: Transform,
    /// Searched only while all of these are kept: the frame the picture was taken at, or, if that
    /// one was not stored, every frame near it. (A discarded frame's picture keeps its place.)
    needs: Vec<u64>,
}

/// Works out what the search compares for all the pass's views at once, ahead of the first lost frame.
pub fn prepare(tracker: &Tracker) {
    tracker.picture_views().par_iter().for_each(|v| finish(v));
}

#[derive(Default)]
pub struct PictureReturn {
    /// Set only after a continued session has located in the kept model.
    pub continued: bool,
    pub search: PictureSearch,
    pub waiting: Option<Proposal>,
    /// [`Tracker::frames_revision`] when `waiting` was concluded.
    seen_revision: u64,
    older: Vec<Older>,
    /// The first picture asked since the last proposal that passed the surface check.
    unanswered_since: Option<u64>,
}

impl PictureReturn {
    /// What can be searched now: the pass's views, each where its frame is now.
    pub fn views(&self, tracker: &Tracker) -> Vec<(Arc<PictureView>, Transform)> {
        let mut views = tracker.placed_views(tracker.picture_views());
        if !self.older.is_empty() {
            let placed = tracker.placed_frames();
            views.extend(self.older.iter().filter(|o| o.needs.iter().all(|f| placed.contains_key(f))).filter_map(|o| {
                let at = *placed.get(&o.anchor)?;
                let pose = Transform::from_rotation_translation(at.rotation * o.from_anchor.rotation, at.transform_point3(o.from_anchor.translation));
                Some((o.view.clone(), pose))
            }));
        }
        views
    }

    /// Gets ready for a pass that is continued. Frames without a view of their own get one from the
    /// pass's texture pictures, if those say enough (an older version's pass).
    pub fn restore(&mut self, tracker: &Tracker, pictures: &[RgbKeyframe]) {
        self.clear();
        prepare(tracker);
        let own: HashSet<u64> = tracker.picture_views().iter().map(|v| v.frame).collect();
        let frames = tracker.keyframes();
        let mut older: Vec<Older> = pictures.par_iter().filter_map(|p| older_view(p, frames, &own)).collect();
        let room = MAX_PICTURE_VIEWS.saturating_sub(tracker.placed_views(tracker.picture_views()).len());
        if older.len() > room {
            let all = older.len();
            older = older.into_iter().enumerate().filter(|(i, _)| i * room / all != (i + 1) * room / all).map(|(_, o)| o).collect();
        }
        self.older = older;
    }

    /// Whether the pictures have been asked long enough in vain ([`SHAPE_TOO_AFTER_MS`]).
    pub fn shape_too(&self, time_ms: u64) -> bool {
        self.unanswered_since.is_some_and(|since| time_ms.saturating_sub(since) >= SHAPE_TOO_AFTER_MS)
    }

    pub fn clear(&mut self) {
        self.unanswered_since = None;
        self.waiting = None;
        self.search.clear_queries();
    }

    pub fn ask(
        &mut self,
        frame: &SensorFrame,
        geometry: &FrameGeometry,
        tracker: &mut Tracker,
        feature: bool,
    ) -> Option<TrackingStatus> {
        let _span = scancraft_core::prof::span("color.picture_return");
        let color = frame.color.as_ref();
        // A discard, a restore or a take-back since the first answer: ask again.
        if std::mem::replace(&mut self.seen_revision, tracker.frames_revision()) != tracker.frames_revision() {
            self.waiting = None;
        }
        if self
            .waiting
            .as_ref()
            .is_some_and(|p| p.expired(color.map_or(frame.timestamp_ms, |f| f.timestamp_ms)))
        {
            self.waiting = None;
        }
        let since = *self.unanswered_since.get_or_insert(frame.timestamp_ms);
        // (A clock that went back starts over.)
        self.unanswered_since = Some(since.min(frame.timestamp_ms));
        let views = self.views(tracker);
        let answer = self.search.find(color?, &views);
        if self.search.ambiguous() {
            // Another side looks the same: what was concluded before is in doubt too.
            self.waiting = None;
        }
        let answer = answer?;
        let confirmed = self
            .waiting
            .as_ref()
            .is_some_and(|first| answer.confirms(first));
        let status = if feature {
            tracker.register_feature_return(&geometry.cloud, geometry.depth.as_ref(), answer.pose, confirmed)
        } else {
            tracker.register_picture_return(&geometry.cloud, geometry.depth.as_ref(), Some(answer.pose), confirmed)
        };
        if status.state == TrackingState::Tracking {
            self.clear();
            return Some(status);
        }
        if status.relocalized {
            self.unanswered_since = None;
        }
        if status.relocalized && self.waiting.is_none() {
            self.waiting = Some(answer);
        }
        None
    }
}

fn older_view(picture: &RgbKeyframe, frames: &[Keyframe], own: &HashSet<u64>) -> Option<Older> {
    let pose = picture.sensor_pose;
    let off = |p: Transform| p.translation.distance(pose.translation) + 200. * p.rotation.angle_between(pose.rotation);
    let near: Vec<&Keyframe> = frames.iter().filter(|f| neighbouring(f.pose, pose)).collect();
    let anchor = *near.iter().min_by(|a, b| off(a.pose).total_cmp(&off(b.pose)))?;
    let exact = |f: &&Keyframe| f.pose.translation.distance(pose.translation) < 0.05 && f.pose.rotation.angle_between(pose.rotation) < 0.05f32.to_radians();
    let mut needs: Vec<u64> = near.iter().copied().filter(exact).map(|f| f.id).collect();
    if needs.is_empty() {
        needs = near.iter().map(|f| f.id).collect();
    }
    if needs.iter().any(|id| own.contains(id)) {
        return None;
    }
    let to_picture = pose.inverse();
    let surface = anchor.sensor_points().into_iter().map(|(p, _)| to_picture.transform_point3(anchor.pose.transform_point3(p)));
    let view = Arc::new(view_of_picture(anchor.id, picture, surface)?);
    finish(&view);
    let from_anchor = anchor.pose.inverse();
    let from_anchor = Transform::from_rotation_translation(from_anchor.rotation * pose.rotation, from_anchor.transform_point3(pose.translation));
    Some(Older { view, anchor: anchor.id, from_anchor, needs })
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Mat3, Vec3};
    use scancraft_core::{ColorCamera, ColorFrame, PinholeIntrinsics, RgbImage};
    use scancraft_slam::{KeyframeData, TrackerConfig};

    /// A stored frame of a flat wall with the scanner at `x`, and a texture picture taken there.
    fn scene() -> (impl Fn(u64, f32) -> Keyframe, impl Fn(f32) -> RgbKeyframe) {
        let frame = |id: u64, x: f32| {
            let points = (-40i32..=40).flat_map(|i| (-32i32..=32).map(move |k| ([i as f32 * 3., 300., k as f32 * 3.], [0i8, -127, 0]))).collect();
            let pose = Transform::from_translation(Vec3::new(x, 0., 0.));
            Keyframe::from_data(KeyframeData { id, pose, rmse_mm: 0., visibility_conflict: 0., new_points: 0, discarded: false, keyframe: true, imu: None, centroid: Vec3::new(0., 300., 0.), points, view: None, registration: Vec::new(), coarse_voxels: None, leave_out_still: false })
        };
        // (The scanner looks along +Y; the camera model turns into the optical frame itself.)
        let camera = Arc::new(ColorCamera {
            width: 320,
            height: 256,
            intrinsics: PinholeIntrinsics { fx: 300., fy: 300., cx: 160., cy: 128. },
            distortion: [0.; 5],
            rotation: Mat3::IDENTITY,
            translation: Vec3::ZERO,
        });
        let data = (0..256u32).flat_map(|y| (0..320u32).flat_map(move |x| [((x / 9 * 7919 + y / 9 * 104_729) % 251) as u8; 3])).collect();
        let color = ColorFrame { image: RgbImage { width: 320, height: 256, channels: 3, data }, jpeg: None, timestamp_ms: 0, camera: Some(camera.clone()) };
        let picture = move |x: f32| RgbKeyframe::new(0, &color, camera.clone(), Transform::from_translation(Vec3::new(x, 0., 0.)), 1., 1).unwrap();
        (frame, picture)
    }

    /// Views of discarded frames take no room from those the pictures give.
    #[test]
    fn hidden_views_leave_room_for_views_from_pictures() {
        let (frame, picture) = scene();
        let mut tracker = Tracker::from_keyframes(TrackerConfig::default(), vec![frame(0, 0.), frame(1, 600.)]);
        for _ in 0..MAX_PICTURE_VIEWS {
            let grey = std::sync::Mutex::new(vec![0; scancraft_slam::VIEW_SIZE.0 * scancraft_slam::VIEW_SIZE.1]);
            assert!(tracker.add_picture_view(PictureView { frame: 1, grey, ..Default::default() }).is_some());
        }
        tracker.set_discarded(1, true);
        let mut search = PictureReturn::default();
        search.restore(&tracker, &[picture(0.)]);
        assert_eq!(search.views(&tracker).len(), 1);
    }

    /// A picture keeps its place when frames are discarded. If the frame it was taken at was not
    /// stored, no one frame speaks for it: it is searched only while every frame near it is kept.
    #[test]
    fn a_picture_between_frames_needs_every_frame_near_it() {
        let (frame, picture) = scene();
        let tracker = Tracker::from_keyframes(TrackerConfig::default(), vec![frame(0, 0.), frame(1, 6.)]);
        let mut search = PictureReturn::default();
        search.restore(&tracker, &[picture(2.), picture(6.)]);
        let places = |tracker: &Tracker| -> Vec<f32> { search.views(tracker).iter().map(|v| v.1.translation.x.round()).collect() };
        assert_eq!(places(&tracker), [2., 6.]);
        for (discarded, left) in [(0, vec![6.]), (1, vec![])] {
            let mut t = Tracker::from_keyframes(TrackerConfig::default(), tracker.keyframes().to_vec());
            t.set_discarded(discarded, true);
            assert_eq!(places(&t), left, "without frame {discarded}");
        }
    }
}
