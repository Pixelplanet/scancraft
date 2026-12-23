//! The landmarks of the colour keyframes across the keyframes they were seen in, and what their
//! sightings say about their depth ([`scancraft_slam::landmark_depth`] holds the reasoning).
//!
//! A feature that is found again and becomes part of a new keyframe stays the same landmark. So its
//! sightings reach back to where it was first seen, and the wider the angle between them the better
//! they show its depth: 5 mm of depth are 0.3 px after one degree and 3 px after ten.

use glam::{Vec2, Vec3};
use scancraft_core::{ColorCamera, Transform};
use scancraft_slam::{read_depths, DepthSighting, LandmarkDepth, SurfaceHold};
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
}

#[derive(Debug, Clone)]
struct Track {
    /// Surface point and viewing ray of the first sighting.
    world: Vec3,
    ray: Vec3,
    depth: LandmarkDepth,
}

#[derive(Debug, Default)]
pub(crate) struct Landmarks {
    tracks: HashMap<u32, Track>,
    next: u32,
}

impl Landmarks {
    /// How far behind its surface point to take the landmark for, and the uncertainty, mm.
    pub(crate) fn belief(&self, l: &Landmark) -> (f32, f32) {
        let mut depth = self.tracks.get(&l.track).map_or(LandmarkDepth::new(true), |t| t.depth);
        depth.unsure |= l.unsure;
        depth.belief()
    }

    /// Takes in the sightings `seen` (feature, landmark, normalised image position) of a frame placed
    /// at `pose`, and returns those that really show their landmark.
    pub(crate) fn read(&mut self, camera: &ColorCamera, pose: &Transform, hold: Option<&SurfaceHold>, seen: &[(usize, Landmark, Vec2)]) -> Vec<(usize, Landmark)> {
        let seen: Vec<(usize, Landmark, DepthSighting)> = seen
            .iter()
            .filter_map(|&(query, l, norm)| {
                let t = self.tracks.get(&l.track)?;
                Some((query, l, DepthSighting { world: t.world, ray: t.ray, norm, links: l.links, behind: t.depth.behind_share() }))
            })
            .collect();
        let sightings: Vec<DepthSighting> = seen.iter().map(|s| s.2).collect();
        let readings = read_depths(camera, pose, hold, &sightings);
        let mut again = Vec::new();
        for ((query, l, _), reading) in seen.into_iter().zip(readings) {
            let Some(r) = reading else { continue };
            // Beside the line of its depths, or far out along it, it is another feature.
            if r.across > 3.0 || r.offset_mm.abs() > 10.0 + 3.0 * r.sigma_mm {
                continue;
            }
            if let Some(t) = self.tracks.get_mut(&l.track) {
                t.depth.note(&r);
                again.push((query, l));
            }
        }
        again
    }

    /// The landmarks of a new keyframe seen from `eye` along the optical `axis`: its surface points
    /// `world`, which of them have an unsure depth, and the landmarks they are `known` to be.
    pub(crate) fn store(&mut self, eye: Vec3, axis: Vec3, world: &[Vec3], unsure: &[bool], known: &[Option<Landmark>]) -> Vec<Landmark> {
        let behind: Vec<Vec3> =
            world.iter().zip(known).filter(|(_, k)| k.is_some_and(|l| self.tracks.get(&l.track).is_some_and(|t| t.depth.is_behind()))).map(|(w, _)| *w).collect();
        world
            .iter()
            .zip(unsure)
            .zip(known)
            .map(|((&w, &unsure), known)| {
                let ray = (w - eye) / (w - eye).dot(axis).max(1.0);
                if let Some(l) = known {
                    return Landmark { track: l.track, links: l.links + 1, unsure, ray };
                }
                let unsure = unsure || behind.iter().any(|b| b.distance(w) < SAME_PART_MM);
                let track = self.next;
                self.next = self.next.wrapping_add(1);
                self.tracks.insert(track, Track { world: w, ray, depth: LandmarkDepth::new(unsure) });
                Landmark { track, links: 0, unsure, ray }
            })
            .collect()
    }

    /// Forgets the landmarks no keyframe has any more.
    pub(crate) fn keep_only<'a>(&mut self, used: impl Iterator<Item = &'a Landmark>) {
        let used: HashSet<u32> = used.map(|l| l.track).collect();
        self.tracks.retain(|id, _| used.contains(id));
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
            l.tracks.get_mut(&first[0].track).unwrap().depth.note(&DepthReading { offset_mm: 5.0, sigma_mm: 1.0, across: 0.0 });
        }
        // The next keyframe: the first landmark again, a new one beside it and a new one elsewhere.
        let world = [Vec3::new(1.0, 300.0, 0.0), Vec3::new(4.0, 300.0, 0.0), Vec3::new(-20.0, 300.0, 0.0)];
        let second = l.store(Vec3::ZERO, Vec3::Y, &world, &[false; 3], &[Some(first[0]), None, None]);
        assert_eq!((second[0].track, second[0].links), (first[0].track, 1));
        assert!(l.belief(&second[0]).0 > 4.0, "what was learned is kept");
        assert_eq!(l.belief(&second[1]), LandmarkDepth::new(true).belief(), "new, on the same part");
        assert_eq!(l.belief(&second[2]), LandmarkDepth::new(false).belief(), "new, elsewhere");
        l.keep_only(second.iter());
        assert_eq!(l.tracks.len(), 3);
    }
}
