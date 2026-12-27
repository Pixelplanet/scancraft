//! The scanner's place, found by one colour picture among the pictures a pass has kept: where the
//! shape says nothing (a desk, a wall), its print and grain do.
//!
//! Each stored picture is asked on its own. Pooled, as the colour tracker does with its last three
//! keyframes, the right matches drown: with 48 to 89 stored pictures of a recorded desk scan not even
//! the picture taken next was placed. And matches that stand still in the picture are left out: they
//! are the scanner's own light on the desk, which moves with it and says "not moved" 20 to 120 mm away
//! from the place (up to 60 of them agreed on that; docs/reports/2026-12-27-cross-lines-feature.md).
//!
//! What this cannot know: a print that repeats (a second label of the same kind, wallpaper, a woven
//! mat) looks the same at both copies. When the pass has seen both, no picture is placed there
//! ([`RIVAL_SHARE`]). When it has seen only one and the scanner looks at the other, the place found is off
//! by the distance between them, and the surface check does not notice if the shape repeats too.

use crate::features::{match_features, Feature};
use crate::tracker::{fit_pose, reprojection, spatial_support, ColorTracker, ColorTrackerConfig, Corr};
use glam::Vec2;
use rayon::prelude::*;
use scancraft_core::{ColorCamera, ColorFrame, DepthMap, Transform};
use scancraft_slam::PictureFeature;

/// A match that moved less than this between two pictures may be the scanner's own light. (A real
/// one moves this far with 5 mm of the scanner's way at 400 mm.)
const MIN_MOVE_PX: f32 = 20.0;

/// Stored pictures asked for one new one. On a longer pass the next picture asks the next ones.
const ASKED_PER_PICTURE: usize = 96;

/// A second place that nearly as many matches agree on, farther than this from the best one: the print
/// repeats itself, and the picture places nothing.
const SAME_PLACE_MM: f32 = 10.0;
const RIVAL_SHARE: f32 = 0.7;

/// Fewer features with a surface point than this are no picture to find a place on.
pub const MIN_PLACE_FEATURES: usize = 30;

struct Stored {
    pose: Transform,
    features: Vec<Feature>,
    points: Vec<glam::Vec3>,
}

/// The pictures of a pass, each with the pose it was taken at.
pub struct PictureMap {
    tracker: ColorTracker,
    stored: Vec<Stored>,
    asked: usize,
}

fn camera_of(color: &ColorFrame) -> Option<ColorCamera> {
    let c = color.camera.as_deref()?;
    Some(if (c.width, c.height) == (color.image.width, color.image.height) { c.clone() } else { c.scaled(color.image.width, color.image.height) })
}

/// The features of a picture that lie on the surface `depth` shows, within its range.
pub fn picture_features(color: &ColorFrame, depth: &DepthMap, min_mm: f32, max_mm: f32) -> Vec<PictureFeature> {
    let Some(camera) = camera_of(color) else { return Vec::new() };
    let seen = tracker(min_mm, max_mm).observe(color, &camera, Some(depth), false, None);
    let of = |((f, px), p): ((&Feature, &Vec2), &Option<glam::Vec3>)| Some(PictureFeature { pixel: [px.x as u16, px.y as u16], point: (*p)?, descriptor: f.descriptor });
    seen.features.iter().zip(&seen.pixels).zip(&seen.points).filter_map(of).collect()
}

fn tracker(min_mm: f32, max_mm: f32) -> ColorTracker {
    ColorTracker::new(ColorTrackerConfig { min_depth_mm: min_mm, max_depth_mm: max_mm, ..ColorTrackerConfig::default() })
}

impl PictureMap {
    /// `min_mm` / `max_mm`: the depth range of a new picture's features.
    pub fn new(min_mm: f32, max_mm: f32) -> Self {
        Self { tracker: tracker(min_mm, max_mm), stored: Vec::new(), asked: 0 }
    }

    pub fn is_empty(&self) -> bool {
        self.stored.is_empty()
    }

    /// Adds a picture taken at `pose`.
    pub fn push(&mut self, pose: Transform, picture: &[PictureFeature]) {
        let features = picture.iter().map(|f| Feature { pos: Vec2::new(f.pixel[0] as f32, f.pixel[1] as f32), angle: 0.0, score: 0.0, descriptor: f.descriptor }).collect();
        self.stored.push(Stored { pose, features, points: picture.iter().map(|f| f.point).collect() });
    }

    /// Where the scanner stood when it took this picture, if one of the stored ones shows it.
    pub fn find(&mut self, color: &ColorFrame, depth: Option<&DepthMap>) -> Option<Transform> {
        let camera = camera_of(color)?;
        let seen = self.tracker.observe(color, &camera, depth, false, None);
        let count = self.stored.len();
        let first = self.asked;
        let asked = count.min(ASKED_PER_PICTURE);
        self.asked = if count == 0 { 0 } else { (first + asked) % count };
        let k = camera.intrinsics;
        let config = &self.tracker.config;
        let px_tol = config.inlier_px / k.fx;
        let place = |stored: &Stored| -> Option<(usize, Transform)> {
            let corrs: Vec<Corr> = match_features(&seen.features, &stored.features, config.max_hamming, config.ratio, |_, _| true)
                .into_iter()
                .filter(|&(q, t, _)| seen.pixels[q].distance(stored.features[t].pos) >= MIN_MOVE_PX)
                .map(|(q, t, _)| {
                    let px = seen.pixels[q];
                    let (x, y) = camera.undistort((px.x - k.cx) / k.fx, (px.y - k.cy) / k.fy);
                    Corr { norm: Vec2::new(x, y), sensor: seen.points[q], world: stored.pose.transform_point3(stored.points[t]), kf: 0 }
                })
                .collect();
            if corrs.len() < config.min_inliers {
                return None;
            }
            // (Without a guess: the depth of the matches must say the place by itself.)
            let pose = fit_pose(config, &corrs, &camera, None)?;
            let agreeing: Vec<Vec2> = corrs.iter().filter(|c| reprojection(&camera, &pose, c).is_some_and(|r| r.length() < px_tol)).map(|c| c.norm).collect();
            let enough = agreeing.len() >= config.min_inliers && agreeing.len() as f32 >= config.min_inlier_ratio * corrs.len() as f32;
            (enough && spatial_support(&agreeing)).then_some((agreeing.len(), pose))
        };
        let mut places: Vec<(usize, Transform)> = (0..asked).into_par_iter().filter_map(|i| place(&self.stored[(first + i) % count])).collect();
        places.sort_by_key(|p| std::cmp::Reverse(p.0));
        let &(most, best) = places.first()?;
        let points: Vec<glam::Vec3> = seen.points.iter().flatten().copied().collect();
        let centre = points.iter().sum::<glam::Vec3>() / points.len().max(1) as f32;
        let rival = places.iter().any(|(n, p)| *n as f32 >= RIVAL_SHARE * most as f32 && p.transform_point3(centre).distance(best.transform_point3(centre)) > SAME_PLACE_MM);
        (!rival).then_some(best)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Quat, Vec3};
    use scancraft_core::{PinholeIntrinsics, RgbImage};
    use std::sync::Arc;

    const W: u32 = 320;
    const H: u32 = 256;

    /// A flat print 400 mm in front of the first scanner (its y axis), seen from `pose`; `still` draws
    /// blotches that stand still in the picture on top of it (the scanner's own light). A colour camera
    /// in the scanner's place.
    fn view(pose: &Transform, still: bool, seed: u64) -> (ColorFrame, DepthMap) {
        let k = PinholeIntrinsics { fx: 300.0, fy: 300.0, cx: 160.0, cy: 128.0 };
        let camera = ColorCamera {
            width: W,
            height: H,
            intrinsics: k,
            distortion: [0.0; 5],
            rotation: glam::Mat3::IDENTITY,
            translation: Vec3::ZERO,
        };
        let blot = |x: i64, y: i64, seed: u64| -> f32 {
            let h = (x as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (y as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F) ^ seed;
            let h = (h ^ (h >> 31)).wrapping_mul(0x94D0_49BB_1331_11EB);
            ((h >> 40) & 0xff) as f32
        };
        let (mut rgb, mut depth) = (Vec::new(), Vec::new());
        for v in 0..H {
            for u in 0..W {
                let ray = Vec3::new((u as f32 - k.cx) / k.fx, 1.0, -(v as f32 - k.cy) / k.fy);
                let far = (400.0 - pose.translation.y) / (pose.rotation * ray).y;
                let p = pose.transform_point3(ray * far);
                let on_print = blot((p.x / 9.0).floor() as i64, (p.z / 9.0).floor() as i64, seed);
                let on_picture = blot(u as i64 / 7, v as i64 / 7, 99);
                let value = if still && (u / 80 + v / 64) % 2 == 0 { on_picture } else { on_print };
                rgb.extend([value as u8; 3]);
                depth.push((far * 10.0) as u16);
            }
        }
        let mut depth = DepthMap::new(W, H, 0.1, depth);
        depth.intrinsics = Some(k);
        (ColorFrame { timestamp_ms: 0, image: RgbImage { width: W, height: H, channels: 3, data: rgb }, jpeg: None, camera: Some(Arc::new(camera)) }, depth)
    }

    fn moved(x: f32, deg: f32) -> Transform {
        Transform::from_rotation_translation(Quat::from_rotation_y(deg.to_radians()), Vec3::new(x, 0.0, 0.0))
    }

    #[test]
    fn a_picture_is_placed_on_the_stored_one_that_shows_it() {
        let mut map = PictureMap::new(200.0, 600.0);
        for x in [0.0, 300.0] {
            let (color, depth) = view(&moved(x, 0.0), false, 1);
            let picture = picture_features(&color, &depth, 200.0, 600.0);
            assert!(picture.len() >= MIN_PLACE_FEATURES, "{}", picture.len());
            map.push(moved(x, 0.0), &picture);
        }
        let truth = moved(40.0, 6.0);
        let (color, depth) = view(&truth, false, 1);
        let found = map.find(&color, Some(&depth)).expect("the print is in the first picture");
        let at = Vec3::Y * 400.0;
        assert!(found.transform_point3(at).distance(truth.transform_point3(at)) < 1.0 && found.rotation.angle_between(truth.rotation).to_degrees() < 0.5, "{found:?}");
        // Another print: no place.
        let (color, depth) = view(&truth, false, 2);
        assert!(map.find(&color, Some(&depth)).is_none());
    }

    /// Light the scanner brings along is at the same pixels wherever it stands: it must not say that
    /// the scanner is where the stored picture was taken.
    #[test]
    fn what_stands_still_in_the_picture_places_nothing() {
        let mut map = PictureMap::new(200.0, 600.0);
        let (color, depth) = view(&moved(0.0, 0.0), true, 1);
        map.push(moved(0.0, 0.0), &picture_features(&color, &depth, 200.0, 600.0));
        let (color, depth) = view(&moved(100.0, 0.0), true, 2);
        let found = map.find(&color, Some(&depth));
        assert!(found.is_none(), "{found:?}");
    }
}
