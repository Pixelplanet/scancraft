//! The 3D view during a capture: frames the first points of a scan and follows it while it grows,
//! but never moves a view the user has moved themselves.
//!
//! - From a capture's start to its end the app watches the camera. Any change it did not make
//!   itself (orbit, pan, zoom, a preset, Fit, a double-click, the F key) marks the view as the
//!   user's: nothing reframes it again until the next capture starts, and Stop leaves it alone.
//! - While the view is untouched it is framed on the first points and again when the scan has
//!   grown well past the view. The extent is a robust one ([`robust_extent`]): a few stray points
//!   or a misplaced frame far from the object cannot move the view.
//! - Every automatic reframe is eased in over [`EASE`] instead of jumping. Any camera input
//!   meanwhile cancels it.

use std::time::{Duration, Instant};

use glam::Vec3;
use scancraft_core::BoundingBox;

use super::ScanCraftApp;
use crate::model::union_bbox;

/// How long an automatic reframe takes.
pub(crate) const EASE: Duration = Duration::from_millis(350);
/// Points kept for the robust extent; a stride over all shown points.
const EXTENT_SAMPLES: usize = 8000;
/// Share of the points left out at each end of every axis.
const EXTENT_TAIL: f32 = 0.05;
/// The scan must reach this many shown points before it is framed.
const FRAME_AFTER_POINTS: usize = 500;
/// The view is framed again once the robust radius grows past this factor of the framed one.
const REFRAME_GROWTH: f32 = 1.6;

type Pose = (Vec3, Vec3, Vec3);

#[derive(Debug, Clone, Copy)]
struct Ease {
    from_target: Vec3,
    from_dist: f32,
    to_target: Vec3,
    to_dist: f32,
    start: Instant,
}

/// What the automatic framing knows about the view (see the module notes).
#[derive(Debug, Default)]
pub struct ViewFollow {
    /// A capture runs: camera changes the app did not make are the user's.
    watching: bool,
    /// The user moved the camera in this capture: no automatic reframe until the next one.
    pub(crate) touched: bool,
    /// The camera pose (eye, target, up) the automatic framing left. Another pose means the
    /// camera was moved by something else.
    set_pose: Option<Pose>,
    ease: Option<Ease>,
    /// Shown points when the extent was last measured.
    pub(crate) checked_at: usize,
}

impl ViewFollow {
    pub(crate) fn easing(&self) -> bool {
        self.ease.is_some()
    }

    /// Tests: when the running reframe started, so a test can step it by its own clock.
    #[cfg(test)]
    pub(crate) fn ease_start(&self) -> Option<Instant> {
        self.ease.map(|e| e.start)
    }
}

/// The box holding the bulk of `points`: per axis from the 5th to the 95th percentile, grown by
/// the share that cut leaves off an evenly filled box. Far strays and a misplaced patch of a few
/// percent of the points do not widen it. Below 20 points it is the plain box.
pub(crate) fn robust_extent(points: &[[f32; 3]]) -> Option<BoundingBox> {
    if points.is_empty() {
        return None;
    }
    if points.len() < 20 {
        let mut b = BoundingBox::new(Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for p in points {
            b.extend(Vec3::from(*p));
        }
        return Some(b);
    }
    let n = points.len();
    let lo_i = ((n as f32 * EXTENT_TAIL) as usize).min(n - 1);
    let hi_i = ((n as f32 * (1.0 - EXTENT_TAIL)) as usize).min(n - 1);
    let mut min = Vec3::ZERO;
    let mut max = Vec3::ZERO;
    let mut axis: Vec<f32> = Vec::with_capacity(n);
    for a in 0..3 {
        axis.clear();
        axis.extend(points.iter().map(|p| p[a]).filter(|v| v.is_finite()));
        if axis.is_empty() {
            return None;
        }
        let m = axis.len();
        let (lo_i, hi_i) = (lo_i.min(m - 1), hi_i.min(m - 1));
        let (_, lo, _) = axis.select_nth_unstable_by(lo_i, f32::total_cmp);
        let lo = *lo;
        let (_, hi, _) = axis.select_nth_unstable_by(hi_i, f32::total_cmp);
        let hi = *hi;
        // An even fill loses EXTENT_TAIL at each end: 0.05 / 0.9 of the kept span.
        let grow = (hi - lo) * EXTENT_TAIL / (1.0 - 2.0 * EXTENT_TAIL);
        min[a] = lo - grow;
        max[a] = hi + grow;
    }
    Some(BoundingBox::new(min, max))
}

impl ScanCraftApp {
    fn camera_pose(&self) -> Pose {
        (self.camera.eye, self.camera.target, self.camera.up)
    }

    /// A capture starts (a new pass or Continue; call it after the start hid what does not line
    /// up): the view is the app's to frame until the user moves it. When nothing is shown (a new
    /// pass in its own frame) it is framed on its first points. When something is (Continue, a
    /// Global Marker pass on a shared map) the view
    /// the user had is kept and only reframed once the scan grows well past what is shown now,
    /// so the start itself never moves the view.
    pub(crate) fn begin_view_follow(&mut self) {
        let shown = self.shown_points();
        self.view_follow = ViewFollow { watching: true, touched: false, set_pose: Some(self.camera_pose()), ease: None, checked_at: shown };
        self.framed_radius = self.robust_view_bbox().map_or(0.0, |b| b.radius().max(1.0));
    }

    /// Notices camera moves the automatic framing did not make: they cancel an ease and, during
    /// a capture, make the view the user's.
    pub(crate) fn note_camera_moves(&mut self) {
        let pose = self.camera_pose();
        let follow = &mut self.view_follow;
        if follow.set_pose.is_some_and(|p| p != pose) {
            follow.ease = None;
            follow.set_pose = None;
            if follow.watching {
                follow.touched = true;
            }
        } else if follow.set_pose.is_none() && follow.watching {
            follow.touched = true;
        }
    }

    /// The robust extent of everything shown: a stride sample of the visible passes and the
    /// visible merged model, plus the visible mesh's box.
    pub(crate) fn robust_view_bbox(&self) -> Option<BoundingBox> {
        let clouds: Vec<&scancraft_core::PointCloud> = self
            .passes
            .iter()
            .filter(|p| p.layer.visible && p.layer.len() > 0)
            .map(|p| &*p.layer.cloud)
            .chain(self.merged.as_ref().filter(|m| m.layer.visible && m.layer.len() > 0).map(|m| &*m.layer.cloud))
            .collect();
        let total: usize = clouds.iter().map(|c| c.points.len()).sum();
        let stride = total.div_ceil(EXTENT_SAMPLES).max(1);
        let mut sample = Vec::with_capacity(total / stride + clouds.len());
        let mut seen = 0usize;
        for cloud in clouds {
            let skip = (stride - seen % stride) % stride;
            sample.extend(cloud.points.iter().skip(skip).step_by(stride).map(|p| p.position));
            seen += cloud.points.len();
        }
        let points = robust_extent(&sample);
        let mesh = self.mesh.as_ref().filter(|m| m.visible).map(|m| m.mesh.bbox);
        union_bbox(points.iter().chain(mesh.iter()))
    }

    fn shown_points(&self) -> usize {
        let passes: usize = self.passes.iter().filter(|p| p.layer.visible).map(|p| p.layer.len()).sum();
        passes + self.merged.as_ref().filter(|m| m.layer.visible).map_or(0, |m| m.layer.len())
    }

    /// Starts easing the camera onto `bbox` (same view direction, the distance a fit gives).
    pub(crate) fn ease_camera_to(&mut self, bbox: &BoundingBox, now: Instant) {
        let mut goal = self.camera.clone();
        goal.fit_bounding_box(bbox);
        let from_dist = (self.camera.eye - self.camera.target).length();
        self.view_follow.ease = Some(Ease {
            from_target: self.camera.target,
            from_dist,
            to_target: goal.target,
            to_dist: (goal.eye - goal.target).length(),
            start: now,
        });
        self.view_follow.set_pose = Some(self.camera_pose());
    }

    /// Moves an eased reframe on to `now`. Called once per frame; a camera moved meanwhile by
    /// anything else ends the ease where it is.
    pub fn step_view_ease(&mut self, now: Instant) {
        self.note_camera_moves();
        let Some(e) = self.view_follow.ease else { return };
        let t = (now.saturating_duration_since(e.start).as_secs_f32() / EASE.as_secs_f32()).clamp(0.0, 1.0);
        let s = t * t * (3.0 - 2.0 * t);
        let target = e.from_target.lerp(e.to_target, s);
        let dist = e.from_dist + (e.to_dist - e.from_dist) * s;
        let mut dir = (self.camera.eye - self.camera.target).normalize_or_zero();
        if dir == Vec3::ZERO {
            dir = Vec3::new(0.0, -1.0, 0.4).normalize();
        }
        self.camera.target = target;
        self.camera.eye = target + dir * dist;
        self.view_follow.set_pose = Some(self.camera_pose());
        if t >= 1.0 {
            self.view_follow.ease = None;
        }
    }

    /// After new points of a capture: frames the first ones and reframes when the scan has grown
    /// well past the view, unless the user has moved the camera in this capture.
    pub(crate) fn auto_frame(&mut self, now: Instant) {
        self.note_camera_moves();
        if self.view_follow.touched || !self.view_follow.watching {
            return;
        }
        let shown = self.shown_points();
        if shown < FRAME_AFTER_POINTS {
            return;
        }
        // Measured again after 5 % (at least 1000 points) more: cheap at 100 frames a second.
        let checked = self.view_follow.checked_at;
        if self.framed_radius > 0.0 && shown < checked + (checked / 20).max(1000) {
            return;
        }
        self.view_follow.checked_at = shown;
        let Some(b) = self.robust_view_bbox() else { return };
        if self.framed_radius == 0.0 || b.radius() > self.framed_radius * REFRAME_GROWTH {
            self.ease_camera_to(&b, now);
            self.framed_radius = b.radius().max(1.0);
        }
    }

    /// A capture has ended: frames what is shown (robustly, eased) unless the user moved the
    /// view during the capture, which is kept as it is.
    pub(crate) fn view_after_capture(&mut self) {
        self.note_camera_moves();
        let touched = self.view_follow.touched;
        self.view_follow.watching = false;
        if !touched {
            if let Some(b) = self.robust_view_bbox() {
                self.ease_camera_to(&b, Instant::now());
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn blob(n: usize, centre: [f32; 3], half: f32) -> Vec<[f32; 3]> {
        // A deterministic even fill of a cube.
        let side = (n as f32).cbrt().ceil() as usize;
        let mut out = Vec::with_capacity(n);
        'outer: for i in 0..side {
            for j in 0..side {
                for k in 0..side {
                    if out.len() == n {
                        break 'outer;
                    }
                    let f = |v: usize| -half + 2.0 * half * (v as f32 + 0.5) / side as f32;
                    out.push([centre[0] + f(i), centre[1] + f(j), centre[2] + f(k)]);
                }
            }
        }
        out
    }

    #[test]
    fn the_robust_extent_of_a_blob_ignores_a_few_percent_of_outliers() {
        let mut points = blob(27_000, [10.0, -20.0, 30.0], 50.0);
        let clean = robust_extent(&points).unwrap();
        // 1 % far strays in every direction and a 3 % patch 400 mm out on +X.
        for i in 0..270 {
            let s = if i % 2 == 0 { 1.0 } else { -1.0 };
            points.push([10.0 + s * 1000.0, -20.0 + s * 700.0, 30.0 - s * 900.0]);
        }
        points.extend(blob(810, [450.0, -20.0, 30.0], 10.0));
        let b = robust_extent(&points).unwrap();
        for a in 0..3 {
            assert!((b.min[a] - (clean.min[a])).abs() < 6.0, "axis {a}: {:?} vs {:?}", b, clean);
            assert!((b.max[a] - (clean.max[a])).abs() < 6.0, "axis {a}: {:?} vs {:?}", b, clean);
        }
        // The clean extent is the blob's box.
        assert!((clean.min - Vec3::new(-40.0, -70.0, -20.0)).abs().max_element() < 2.0, "{clean:?}");
        assert!((clean.max - Vec3::new(60.0, 30.0, 80.0)).abs().max_element() < 2.0, "{clean:?}");
    }

    #[test]
    fn a_handful_of_points_gives_their_plain_box() {
        let b = robust_extent(&[[0.0, 0.0, 0.0], [10.0, 5.0, -2.0]]).unwrap();
        assert_eq!(b.min, Vec3::new(0.0, 0.0, -2.0));
        assert_eq!(b.max, Vec3::new(10.0, 5.0, 0.0));
        assert!(robust_extent(&[]).is_none());
    }
}
