//! Continue Pass on a turntable: what a support has to do before it may cut the continued session.
//!
//! The session searches for the platter again while it looks for its place, and a face of the part
//! can look like one. A support measured in the first session is trusted; one found now has to be
//! one that the pass can have stood on, or stand where that measured one stood.

use crate::TurntableRegion;
use glam::{IVec2, IVec3, Vec2, Vec3};
use std::collections::{HashMap, HashSet};

/// A support stands square to the pass's own axis within this. In the simulator the axis inferred
/// from a first session of 40 degrees is under 1 degree off and the sloped face of the test part
/// stands 22 degrees off; the tests allow a fitted platter 5.
const MAX_AXIS_TILT_DEG: f32 = 10.0;
/// Share of the pass's surface above the contact band that the support's volume may leave out, or
/// that may lie under its plane: noise and a few strays.
const MAX_LOST_SHARE: f32 = 0.05;
/// Share of the pass's surface that may lie in the plane itself, where the crop takes it away. The
/// foot of a part (and a bit of platter) does; a face taken for the support holds much more.
const MAX_BAND_SHARE: f32 = 0.35;
/// A support square to the axis that would cut no more than this of what the views saw may well be
/// the turntable: seen by a scanner that was moved a little since, it no longer fits them exactly.
const MAX_LIKELY_LOST_SHARE: f32 = 0.25;
/// Cells in which a frame's surface is compared with the pass's: points of a frame within one cell
/// of the pass's surface are the part's.
const CELL_MM: f32 = 10.0;
/// Fewer points than this say nothing.
const MIN_POINTS: usize = 100;
const SAMPLE: usize = 6000;

/// What the pass's views say about a support found before the place is ([`PassSurface::judge`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Fit {
    /// It cuts the frames that look for the place.
    Fits,
    /// Square to the axis with little of the pass under it: likely the turntable, above all if the
    /// first session took the desk under it for the support. It takes the first turn.
    Likely,
    /// A face of the part, or the platter seen by a scanner that was moved far. A later turn.
    Doubtful,
}

/// What the pass held when the session began to look for its place.
pub(crate) struct PassSurface {
    /// The pass's surface, pass frame.
    surface: Vec<Vec3>,
    near: HashSet<IVec3>,
    /// The same surface as the pass's views saw it, in their sensor frames. A scanner that stands
    /// still sees this session's in the same place.
    views: Vec<Vec3>,
    /// The turntable's axis in the pass frame and in the views' sensor frame, if the pass knows it.
    axis: Option<(Vec3, Vec3)>,
}

/// How a volume treats some points.
#[derive(Default, Debug)]
struct Cost {
    kept: usize,
    /// Under the plane or outside the cylinder.
    lost: usize,
    /// In the plane: cut with it.
    band: usize,
}

impl Cost {
    fn of(volume: &TurntableRegion, points: impl Iterator<Item = Vec3>) -> Self {
        let mut cost = Self::default();
        for p in points {
            if volume.contains(p) {
                cost.kept += 1;
            } else if volume.height_of(p).abs() <= volume.plane_margin_mm {
                cost.band += 1;
            } else {
                cost.lost += 1;
            }
        }
        cost
    }

    fn lost_share(&self) -> f32 {
        self.lost as f32 / (self.kept + self.lost).max(1) as f32
    }

    fn band_share(&self) -> f32 {
        self.band as f32 / (self.kept + self.lost + self.band).max(1) as f32
    }

    fn keeps_nearly_all(&self) -> bool {
        self.lost_share() <= MAX_LOST_SHARE && self.band_share() <= MAX_BAND_SHARE
    }
}

fn cell(p: Vec3) -> IVec3 {
    (p / CELL_MM).floor().as_ivec3()
}

fn around(c: IVec3) -> impl Iterator<Item = IVec3> {
    (-1..=1).flat_map(move |x| (-1..=1).flat_map(move |y| (-1..=1).map(move |z| c + IVec3::new(x, y, z))))
}

fn thinned(points: Vec<Vec3>) -> Vec<Vec3> {
    let step = points.len().div_ceil(SAMPLE).max(1);
    points.into_iter().step_by(step).collect()
}

impl PassSurface {
    /// `axis`: the turntable's axis in the pass frame, `None` if the pass cannot tell it.
    pub(crate) fn new(tracker: &scancraft_slam::Tracker, axis: Option<Vec3>) -> Option<Self> {
        let all: Vec<Vec3> = tracker.model_points().into_iter().map(|(p, _)| p).collect();
        if all.len() < MIN_POINTS {
            return None;
        }
        let near = all.iter().map(|p| cell(*p)).collect();
        let kfs: Vec<_> = tracker.keyframes().iter().filter(|k| !k.discarded && k.keyframe).collect();
        let step = kfs.len().div_ceil(32).max(1);
        let spread: Vec<_> = kfs.iter().step_by(step).collect();
        let views = thinned(spread.iter().flat_map(|k| thinned(k.sensor_points().into_iter().map(|(p, _)| p).collect())).collect());
        let axis = axis.and_then(|a| {
            let seen: Vec3 = spread.iter().map(|k| k.pose.rotation.inverse() * a).sum();
            seen.try_normalize().map(|s| (a, s))
        });
        Some(Self { surface: thinned(all), near, views, axis })
    }

    /// A pass that holds `points`, seen by a view at the pass's own frame.
    #[cfg(test)]
    pub(crate) fn of(points: Vec<Vec3>, axis: Option<Vec3>) -> Self {
        let near = points.iter().map(|p| cell(*p)).collect();
        Self { surface: points.clone(), near, views: points, axis: axis.map(|a| (a, a)) }
    }

    /// Whether `normal` (pass frame) stands square to the pass's axis.
    pub(crate) fn parallel(&self, normal: Vec3) -> bool {
        self.axis.is_none_or(|(axis, _)| normal.angle_between(axis).to_degrees() <= MAX_AXIS_TILT_DEG)
    }

    fn square(&self, normal: Vec3, axis: Vec3, when: &str) -> bool {
        let tilt = normal.angle_between(axis).to_degrees();
        if tilt > MAX_AXIS_TILT_DEG {
            log::info!("turntable: support not {when}, {tilt:.0} degrees off the pass's axis");
        }
        tilt <= MAX_AXIS_TILT_DEG
    }

    /// The check that is possible before the place is found, `region` in the sensor frame: size
    /// and tilt against what the pass's views saw. A real support fails it too once the scanner
    /// was moved, so a failure is no refusal: see `TurntableFilter::doubtful`.
    pub(crate) fn judge(&self, region: &TurntableRegion) -> Fit {
        if self.axis.is_some_and(|(_, seen)| !self.square(region.normal, seen, "used to find the place")) {
            return Fit::Doubtful;
        }
        let cost = Cost::of(region, self.views.iter().copied());
        if cost.keeps_nearly_all() {
            return Fit::Fits;
        }
        log::info!("turntable: support not sure yet, it would cut the pass's views ({:.0} % lost, {:.0} % in its plane)",
            100.0 * cost.lost_share(), 100.0 * cost.band_share());
        if cost.lost_share() <= MAX_LIKELY_LOST_SHARE { Fit::Likely } else { Fit::Doubtful }
    }

    /// The part in a placed frame (`points`: pass frame). The desk and the wall are not it.
    ///
    /// - what is near the pass's surface;
    /// - what hangs together with that above the support, such as a side turning into view;
    /// - what lies under the support's plane within the pass's footprint: under a platter that the
    ///   part stands on nothing can be seen there, under a part that was turned over its other side.
    fn part_of(&self, volume: &TurntableRegion, points: Vec<Vec3>) -> Vec<Vec3> {
        let u = volume.normal.any_orthonormal_vector();
        let v = volume.normal.cross(u);
        let flat = |p: Vec3| (Vec2::new(u.dot(p), v.dot(p)) / CELL_MM).floor().as_ivec2();
        let footprint: HashSet<IVec2> = self.surface.iter().map(|&p| flat(p)).collect();
        let near = |p: Vec3| around(cell(p)).any(|c| self.near.contains(&c));

        let mut part = Vec::new();
        let mut rest: HashMap<IVec3, Vec<Vec3>> = HashMap::new();
        let mut open = Vec::new();
        for p in points {
            let height = volume.height_of(p);
            if near(p) {
                part.push(p);
                open.push(cell(p));
            } else if height < -volume.plane_margin_mm {
                if footprint.contains(&flat(p)) {
                    part.push(p);
                }
            } else if height > volume.plane_margin_mm {
                rest.entry(cell(p)).or_default().push(p);
            }
        }
        while let Some(c) = open.pop() {
            for next in around(c) {
                if let Some(found) = rest.remove(&next) {
                    part.extend(found);
                    open.push(next);
                }
            }
        }
        part
    }

    /// Whether the volume keeps the part in the placed frame (`frame`: its points, pass frame).
    pub(crate) fn keeps_frame(&self, volume: &TurntableRegion, frame: impl Iterator<Item = Vec3>) -> bool {
        // Platter points beside the foot lie in the plane, so the band says nothing here.
        let part = Cost::of(volume, self.part_of(volume, frame.collect()).into_iter());
        let kept = part.kept + part.lost < MIN_POINTS || part.lost_share() <= MAX_LOST_SHARE;
        if !kept {
            log::info!("turntable: support not used, {:.0} % of this frame's part lost", 100.0 * part.lost_share());
        }
        kept
    }

    /// Whether the pass can have stood on this support: `volume` in the pass frame, `frame` the
    /// points of the placed frame there.
    pub(crate) fn carries(&self, volume: &TurntableRegion, frame: impl Iterator<Item = Vec3>) -> bool {
        if self.axis.is_some_and(|(axis, _)| !self.square(volume.normal, axis, "used")) {
            return false;
        }
        let surface = Cost::of(volume, self.surface.iter().copied());
        let carries = self.keeps_frame(volume, frame) && surface.keeps_nearly_all();
        log::info!(
            "turntable: support {}: of the pass's surface {:.0} % lost and {:.0} % in its plane",
            if carries { "carries the pass" } else { "not used" },
            100.0 * surface.lost_share(), 100.0 * surface.band_share()
        );
        carries
    }
}
