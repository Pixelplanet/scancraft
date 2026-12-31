//! The landmarks of the colour keyframes across the keyframes they were seen in, and what their
//! sightings say about their depth ([`scancraft_slam::landmark_depth`] holds the reasoning).
//!
//! A feature that is found again and becomes part of a new keyframe stays the same landmark. So a
//! frame sees many landmarks of a keyframe further back again, and the wider the angle between the two
//! the better they show their depths: 5 mm of depth are 0.3 px after one degree and 3 px after ten.
//! All are read against the same keyframe ([`View`]). Each keyframe's pose has its own error, and
//! landmarks taken from several would show those errors instead of their depths.

use glam::{Vec2, Vec3};
use scancraft_core::{ColorCamera, Transform};
use scancraft_slam::point_to_plane::PlaneTarget;
use scancraft_slam::{read_depths, surface_between, DepthSighting, LandmarkDepth, STILL_PX};
use std::collections::{HashMap, HashSet};

/// A new landmark this close to one that lies behind the surface belongs to the same shiny or clear
/// part, mm: it starts unsure.
const SAME_PART_MM: f32 = 5.0;

/// A landmark as one keyframe has it.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Landmark {
    track: u32,
    /// From how many keyframes it was handed on since it was first seen.
    links: u32,
    /// Its depth in this keyframe is unsure.
    unsure: bool,
    /// Its viewing ray in this keyframe: world motion per mm of depth.
    pub(crate) ray: Vec3,
    /// Where the point it was first seen at lies beside this keyframe's feature, full-resolution px. A
    /// corner is found up to a pixel off in the next keyframe; without this every hand-over would add
    /// that to the sightings.
    pub(crate) beside: Vec2,
}

#[cfg(test)]
impl Landmark {
    pub(crate) fn track(&self) -> u32 {
        self.track
    }
}

/// A match of a frame to a landmark.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Seen {
    pub(crate) query: usize,
    pub(crate) landmark: Landmark,
    /// Where its point is now, full-resolution px.
    pub(crate) at: Vec2,
}

/// The keyframe the sightings of a frame are read against: its landmarks, their surface points
/// (world) and pixels, and its whole surface (world).
pub(crate) struct View<'a> {
    pub(crate) landmarks: &'a [Landmark],
    pub(crate) world: &'a [Vec3],
    pub(crate) pixels: Vec<Vec2>,
    pub(crate) surface: Option<&'a PlaneTarget>,
}

/// With fewer landmarks in common a keyframe says little about the frame's pose.
const VIEW_MIN: usize = 12;

#[derive(Debug, Default)]
pub(crate) struct Landmarks {
    tracks: HashMap<u32, LandmarkDepth>,
    next: u32,
}

impl Landmarks {
    #[cfg(test)]
    pub(crate) fn len(&self) -> usize {
        self.tracks.len()
    }

    /// How far behind its surface point to take the landmark for, and the uncertainty, mm.
    pub(crate) fn belief(&self, l: &Landmark) -> (f32, f32) {
        let mut depth = self.tracks.get(&l.track).map_or(LandmarkDepth::new(true), |t| *t);
        depth.unsure |= l.unsure;
        depth.belief()
    }

    /// How well a keyframe with these `landmarks`, seen from `eye`, shows the depths of the landmarks a
    /// frame at `now` sees again: the more of them and the wider apart the two views, the better.
    pub(crate) fn worth(landmarks: &[Landmark], eye: Vec3, seen: &[Seen], now: Vec3) -> f32 {
        let tracks: HashSet<u32> = landmarks.iter().map(|l| l.track).collect();
        let shared = seen.iter().filter(|s| tracks.contains(&s.landmark.track)).count();
        if shared < VIEW_MIN { 0.0 } else { shared as f32 * eye.distance_squared(now) }
    }

    /// Takes in the sightings of a frame with the `surface` (scanner frame), placed at `pose`, read
    /// against `view`. Returns the features that turned out not to show the landmark they were
    /// matched to.
    pub(crate) fn read(&mut self, camera: &ColorCamera, pose: &Transform, surface: &[(Vec3, Vec3)], seen: &[Seen], view: &View) -> Vec<usize> {
        let of: HashMap<u32, usize> = view.landmarks.iter().enumerate().map(|(i, l)| (l.track, i)).collect();
        let k = camera.intrinsics;
        let (matched, sightings): (Vec<&Seen>, Vec<DepthSighting>) = seen
            .iter()
            .filter_map(|s| {
                let (depth, &i) = (self.tracks.get(&s.landmark.track)?, of.get(&s.landmark.track)?);
                let then = &view.landmarks[i];
                // The view's surface point is its feature's.
                let at = s.at - then.beside;
                // One that did not move in the image shows no depth.
                if at.distance(view.pixels[i]) < STILL_PX {
                    return None;
                }
                let (x, y) = camera.undistort((at.x - k.cx) / k.fx, (at.y - k.cy) / k.fy);
                let links = s.landmark.links.abs_diff(then.links);
                Some((s, DepthSighting { world: view.world[i], ray: then.ray, norm: Vec2::new(x, y), links, behind: depth.behind_share() }))
            })
            .unzip();
        let hold = view.surface.and_then(|then| surface_between(surface, then, pose));
        let mut wrong = Vec::new();
        for (s, reading) in matched.into_iter().zip(read_depths(camera, pose, hold.as_ref(), &sightings)) {
            let Some(r) = reading else {
                wrong.push(s.query);
                continue;
            };
            // Beside the line of its depths, or far out along it, it is another feature.
            if r.across > 3.0 || r.offset_mm.abs() > 10.0 + 3.0 * r.sigma_mm {
                wrong.push(s.query);
            } else if let Some(t) = self.tracks.get_mut(&s.landmark.track) {
                t.note(&r);
            }
        }
        wrong
    }

    /// The landmarks of a new keyframe seen from `eye` along the optical `axis`: its surface points
    /// `world`, which of them have an unsure depth, and the landmarks they are `known` to be.
    pub(crate) fn store(&mut self, eye: Vec3, axis: Vec3, world: &[Vec3], unsure: &[bool], known: &[Option<Landmark>]) -> Vec<Landmark> {
        let behind: Vec<Vec3> =
            world.iter().zip(known).filter(|(_, k)| k.is_some_and(|l| self.tracks.get(&l.track).is_some_and(LandmarkDepth::is_behind))).map(|(w, _)| *w).collect();
        world
            .iter()
            .zip(unsure)
            .zip(known)
            .map(|((&w, &unsure), known)| {
                let ray = (w - eye) / (w - eye).dot(axis).max(1.0);
                if let Some(l) = known {
                    return Landmark { track: l.track, links: l.links + 1, unsure, ray, beside: l.beside };
                }
                let unsure = unsure || behind.iter().any(|b| b.distance(w) < SAME_PART_MM);
                let track = self.next;
                self.next = self.next.wrapping_add(1);
                self.tracks.insert(track, LandmarkDepth::new(unsure));
                Landmark { track, links: 0, unsure, ray, beside: Vec2::ZERO }
            })
            .collect()
    }

    /// Forgets the landmarks no keyframe has any more.
    pub(crate) fn keep_only<'a>(&mut self, used: impl Iterator<Item = &'a Landmark>) {
        let used: HashSet<u32> = used.map(|l| l.track).collect();
        self.tracks.retain(|id, _| used.contains(id));
    }

    /// Prunes to the landmarks used by retained keyframes and clears their accumulated readings.
    /// A reading aggregate has no frame index, so a partial take-back cannot subtract only the
    /// forgotten suffix's sightings. Reinitialising from the track's original `unsure` flag keeps
    /// the retained views usable without letting a forgotten pose affect their depths. Track ids
    /// and the next-id counter are deliberately conserved.
    pub(crate) fn prune_and_reset_readings<'a>(&mut self, used: impl Iterator<Item = &'a Landmark>) {
        self.keep_only(used);
        for depth in self.tracks.values_mut() {
            *depth = LandmarkDepth::new(depth.unsure);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_slam::DepthReading;

    #[test]
    fn a_landmark_stays_the_same_from_keyframe_to_keyframe() {
        let mut l = Landmarks::default();
        let world = [Vec3::new(0.0, 300.0, 0.0), Vec3::new(20.0, 300.0, 0.0)];
        let first = l.store(Vec3::ZERO, Vec3::Y, &world, &[false, true], &[None, None]);
        assert_eq!(l.belief(&first[0]), LandmarkDepth::new(false).belief());
        assert_eq!(l.belief(&first[1]), LandmarkDepth::new(true).belief(), "a new landmark near a gap is unsure");
        assert!((first[1].ray - Vec3::new(20.0 / 300.0, 1.0, 0.0)).length() < 1e-5);
        for _ in 0..6 {
            l.tracks.get_mut(&first[0].track).unwrap().note(&DepthReading { offset_mm: 5.0, sigma_mm: 1.0, across: 0.0 });
        }
        // The next keyframe: the first landmark again, a new one beside it and a new one elsewhere.
        let world = [Vec3::new(1.0, 300.0, 0.0), Vec3::new(4.0, 300.0, 0.0), Vec3::new(-20.0, 300.0, 0.0)];
        let second = l.store(Vec3::ZERO, Vec3::Y, &world, &[false; 3], &[Some(Landmark { beside: Vec2::new(0.4, -0.2), ..first[0] }), None, None]);
        assert_eq!(second[0].beside, Vec2::new(0.4, -0.2), "where its first point lies beside the feature is kept");
        assert_eq!((second[0].track, second[0].links), (first[0].track, 1));
        assert!(l.belief(&second[0]).0 > 4.0, "what was learned is kept");
        assert_eq!(l.belief(&second[1]), LandmarkDepth::new(true).belief(), "new, on the same part");
        assert_eq!(l.belief(&second[2]), LandmarkDepth::new(false).belief(), "new, elsewhere");
        l.keep_only(second.iter());
        assert_eq!(l.tracks.len(), 3);
    }

    #[test]
    fn partial_forget_resets_readings_but_conserves_track_ids() {
        let mut l = Landmarks::default();
        let world = [Vec3::new(0.0, 300.0, 0.0), Vec3::new(20.0, 300.0, 0.0)];
        let retained = l.store(Vec3::ZERO, Vec3::Y, &world, &[false, true], &[None, None]);
        let dropped = l.store(Vec3::ZERO, Vec3::Y, &world[..1], &[false], &[None]);
        for _ in 0..6 {
            l.tracks.get_mut(&retained[0].track).unwrap().note(&DepthReading { offset_mm: 5.0, sigma_mm: 1.0, across: 0.0 });
        }
        assert!(l.belief(&retained[0]).0 > 4.0, "the fixture acquired a depth reading");
        let next = l.next;

        l.prune_and_reset_readings(retained.iter());

        assert_eq!(l.len(), 2);
        assert!(!l.tracks.contains_key(&dropped[0].track));
        assert_eq!(l.next, next);
        assert_eq!(l.belief(&retained[0]), LandmarkDepth::new(false).belief());
        assert_eq!(l.belief(&retained[1]), LandmarkDepth::new(true).belief(), "the original uncertainty is conserved");
        let new = l.store(Vec3::ZERO, Vec3::Y, &world[..1], &[false], &[None]);
        assert_eq!(new[0].track, next, "a forgotten track id is never reused");
    }

    fn turned(deg: f32) -> Transform {
        let (q, axis) = (glam::Quat::from_rotation_z(-deg.to_radians()), Vec3::new(0.0, 320.0, 0.0));
        Transform::from_rotation_translation(q, axis - q * axis)
    }

    /// 24 landmarks on a round part as a keyframe at the origin has them, and where a frame at `pose`
    /// sees them, the first one `beside` pixels off.
    fn frame(l: &mut Landmarks, pose: &Transform, beside: Vec2) -> (ColorCamera, Vec<Landmark>, Vec<Vec3>, Vec<Vec2>, Vec<Seen>) {
        let intrinsics = scancraft_core::PinholeIntrinsics { fx: 1000.0, fy: 1000.0, cx: 640.0, cy: 400.0 };
        let camera = ColorCamera { width: 1280, height: 800, intrinsics, distortion: [0.0; 5], rotation: glam::Mat3::IDENTITY, translation: Vec3::ZERO };
        let world: Vec<Vec3> = (0..24)
            .map(|i| {
                let a = ((i % 6) as f32 - 2.5) * 0.25;
                Vec3::new(40.0 * a.sin(), 320.0 - 40.0 * a.cos(), (i / 6) as f32 * 14.0 - 21.0)
            })
            .collect();
        let see = |pose: &Transform| -> Vec<Vec2> { world.iter().map(|w| camera.project_color(camera.sensor_to_color(pose.inverse().transform_point3(*w))).unwrap()).collect() };
        let landmarks = l.store(Vec3::ZERO, Vec3::Y, &world, &[false; 24], &[None; 24]);
        let mut seen: Vec<Seen> = see(pose).into_iter().zip(&landmarks).enumerate().map(|(query, (at, l))| Seen { query, landmark: *l, at }).collect();
        seen[0].at += beside;
        let pixels = see(&Transform::default());
        (camera, landmarks, world, pixels, seen)
    }

    /// A match beside every place its landmark can show is of another feature: it is handed back, and
    /// says nothing about the landmark's depth. The others are read.
    #[test]
    fn a_wrong_match_is_not_the_landmark() {
        for beside in [Vec2::new(0.0, 3.0), Vec2::new(0.0, 30.0)] {
            let mut l = Landmarks::default();
            let pose = turned(8.0);
            let (camera, landmarks, world, pixels, seen) = frame(&mut l, &pose, beside);
            let wrong = l.read(&camera, &pose, &[], &seen, &View { landmarks: &landmarks, world: &world, pixels, surface: None });
            assert_eq!(wrong, [0], "{beside}");
            let read = |i: usize| l.tracks[&landmarks[i].track].is_on_surface();
            assert!(!read(0) && (1..24).all(read), "{beside}");
        }
    }

    /// A feature that did not move in the image, as on the still desk, shows no depth: neither is it
    /// read, nor is it a wrong match.
    #[test]
    fn a_landmark_that_did_not_move_is_not_read() {
        let mut l = Landmarks::default();
        let pose = turned(8.0);
        let (camera, landmarks, world, pixels, mut seen) = frame(&mut l, &pose, Vec2::ZERO);
        seen[7].at = pixels[7] + Vec2::splat(0.3);
        assert!(l.read(&camera, &pose, &[], &seen, &View { landmarks: &landmarks, world: &world, pixels, surface: None }).is_empty());
        let read = |i: usize| l.tracks[&landmarks[i].track].is_on_surface();
        assert!(!read(7) && (0..24).filter(|&i| i != 7).all(read));
    }
}
