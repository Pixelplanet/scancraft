//! Locating from archived RGB views. One feature set per picture.
use crate::features::{detect, match_features, Feature, FeatureConfig};
use crate::image_ops::{decode_jpeg, downsample2, to_gray};
use crate::RgbKeyframe;
use glam::{Mat3, Quat, Vec2, Vec3};
use rayon::prelude::*;
use scancraft_core::{ColorCamera, ColorFrame, PointCloud, RgbImage, Transform};

use std::sync::{mpsc, Arc, OnceLock};

const VIEWS: usize = 512;
const MATCHES: usize = 4;
const CORNERS: usize = 256;

#[derive(Clone, Debug, Default)]
pub struct PlaceFeatures(Arc<OnceLock<Option<View>>>);

impl PlaceFeatures {
    pub fn ready(&self) -> bool {
        self.0.get().is_some()
    }
}

type Job = Box<dyn FnOnce() + Send>;

// Never join this thread from the scanner. Queued work holds only weak references.
fn submit(job: Job) -> bool {
    static QUEUE: OnceLock<mpsc::SyncSender<Job>> = OnceLock::new();
    let queue = QUEUE.get_or_init(|| {
        let (tx, rx) = mpsc::sync_channel::<Job>(VIEWS);
        let _ = std::thread::Builder::new()
            .name("picture-index".into())
            .spawn(move || {
                for job in rx {
                    job();
                }
            });
        tx
    });
    queue.try_send(job).is_ok()
}

#[derive(Debug, Default)]
pub(crate) struct Index {
    scheduled: usize,
}

#[derive(Debug, Default)]
struct View {
    id: u64,
    pose: Transform,
    signature: [u64; 32],
    features: Vec<Feature>,
    points: Vec<Vec3>,
}

impl View {
    // Z-buffer only the registration surface. A corner outside the part
    // must not locate the pass from the stationary surroundings.
    fn project(
        image: &RgbImage,
        camera: &ColorCamera,
        points: impl Iterator<Item = (Vec3, Vec3)>,
        pose: Transform,
    ) -> Self {
        let gray = downsample2(&to_gray(image));
        let (gray, step) = if gray.width > 400 {
            (downsample2(&gray), 4.)
        } else {
            (gray, 2.)
        };
        let (w, h) = (gray.width, gray.height);
        let mut out = Self::default();
        if w < 48 || h < 48 || image.width != camera.width || image.height != camera.height {
            return out;
        }
        let mut z = vec![f32::INFINITY; w * h];
        out.pose = pose;
        let mut sample = Vec::new();
        let stride = points.size_hint().0.div_ceil(1000).max(1);
        for (i, (p, n)) in points.enumerate() {
            if i % stride == 0 && n.length_squared() > 0.5 {
                sample.push((p, n));
            }
            let Some((uv, d)) = camera.project_sensor(p) else {
                continue;
            };
            let x = (uv.x / step).floor() as i32;
            let y = (uv.y / step).floor() as i32;
            if x >= 0 && y >= 0 && x < w as i32 && y < h as i32 {
                let v = &mut z[y as usize * w + x as usize];
                *v = v.min(d);
            }
        }
        // The support can carry the strongest print in the entire image.
        let Some((origin, normal)) = scancraft_slam::largest_plane(&sample, 4.) else {
            return out;
        };
        let cfg = FeatureConfig {
            fast_threshold: 7,
            max_features: 600,
            ..Default::default()
        };
        for f in detect(&gray, &cfg) {
            let (x, y) = (f.pos.x as usize, f.pos.y as usize);
            let mut nearest = f32::INFINITY;
            let mut far = 0f32;
            let mut n = 0;
            for j in y - 2..=y + 2 {
                for &v in &z[j * w + x - 2..=j * w + x + 2] {
                    if v.is_finite() {
                        nearest = nearest.min(v);
                        far = far.max(v);
                        n += 1;
                    }
                }
            }
            if n < 3 || far - nearest > 4. {
                continue;
            }
            let q = camera.color_to_sensor(
                camera.unproject_color(f.pos * step + Vec2::splat((step - 1.) * 0.5), nearest),
            );
            if normal.dot(q - origin).abs() <= 4. {
                continue;
            }
            out.points.push(pose.transform_point3(q));
            for word in f.descriptor {
                let bit = word as usize & 2047;
                out.signature[bit / 64] |= 1 << (bit % 64);
            }
            out.features.push(f);
            if out.features.len() == CORNERS {
                break;
            }
        }
        out
    }

    fn against(&self, stored: &Self) -> Option<(usize, Transform, Vec3)> {
        let matches = match_features(&self.features, &stored.features, 64, 0.85, |_, _| true);
        if matches.len() < 12 {
            return None;
        }
        let pairs: Vec<_> = matches
            .iter()
            .map(|&(i, j, _)| (self.points[i], stored.points[j]))
            .collect();
        let (mut pose, votes) = crate::tracker::ransac_3d(&pairs, 128, 3.)?;
        if votes < 12 || votes * 2 < pairs.len() {
            return None;
        }
        // Refit on the 3D consensus about its centroid, so a planar
        // patch does not trade small tilts for a large camera translation.
        let mut centre = Vec3::ZERO;
        let mut count = 0;
        for i in 0..5 {
            let radius = if i < 2 { 3. } else { 1.5 };
            let good: Vec<_> = pairs
                .iter()
                .copied()
                .filter(|(p, q)| pose.transform_point3(*p).distance(*q) < radius)
                .collect();
            count = good.len();
            if count < 12 || count * 2 < pairs.len() {
                return None;
            }
            centre = good.iter().map(|p| p.0).sum::<Vec3>() / count as f32;
            let target = good.iter().map(|p| p.1).sum::<Vec3>() / count as f32;
            let mut a = Mat3::ZERO;
            let mut b = Vec3::ZERO;
            for (p, q) in good {
                let v = pose.rotation * (p - centre);
                a += Mat3::IDENTITY * v.length_squared()
                    - Mat3::from_cols(v * v.x, v * v.y, v * v.z);
                b += v.cross(q - target);
            }
            if !a.is_finite() || a.determinant() <= 0. {
                return None;
            }
            let inv = a.inverse();
            // Demand extent perpendicular to every rotation axis.
            if (inv.x_axis.x + inv.y_axis.y + inv.z_axis.z) * count as f32 > 0.08 {
                return None;
            }
            let rot = (Quat::from_scaled_axis(inv * b) * pose.rotation).normalize();
            pose = Transform::from_rotation_translation(rot, target - rot * centre);
        }
        Some((count, pose, centre))
    }
}

fn kept(
    model: &[scancraft_slam::Keyframe],
    id: u64,
    pose: Transform,
) -> Option<&scancraft_slam::Keyframe> {
    let k = &model[model.binary_search_by_key(&id, |k| k.id).ok()?];
    (k.is_keyframe() && !k.discarded && k.pose == pose).then_some(k)
}

impl Index {
    pub(crate) fn prepare(
        &mut self,
        archive: &[RgbKeyframe],
        stored: &[RgbKeyframe],
        model: &[scancraft_slam::Keyframe],
    ) -> bool {
        if archive.len() + stored.len() > VIEWS {
            return false;
        }
        let pictures = || archive.iter().chain(stored);
        for k in pictures().skip(self.scheduled) {
            if let Some(depth) = k
                .depth_keyframe_id
                .and_then(|id| kept(model, id, k.sensor_pose))
            {
                if k.place.0.get().is_none() {
                    let points = depth.deferred_points();
                    let (id, pose) = (depth.id, depth.pose);
                    let jpeg = Arc::downgrade(&k.jpeg);
                    let camera = Arc::downgrade(&k.camera);
                    let slot = Arc::downgrade(&k.place.0);
                    if !submit(Box::new(move || {
                        let Some(slot) = slot.upgrade() else { return };
                        slot.get_or_init(|| {
                            let image = decode_jpeg(jpeg.upgrade()?.as_slice())?;
                            let mut view = View::project(
                                &image,
                                camera.upgrade()?.as_ref(),
                                points()?.into_iter(),
                                pose,
                            );
                            view.id = id;
                            Some(view)
                        });
                    })) {
                        return false;
                    }
                }
            }
            self.scheduled += 1;
        }
        pictures().all(|k| {
            k.place.0.get().is_some()
                || k.depth_keyframe_id
                    .and_then(|id| kept(model, id, k.sensor_pose))
                    .is_none()
        })
    }

    pub(crate) fn find(
        &mut self,
        archive: &[RgbKeyframe],
        stored: &[RgbKeyframe],
        frame: &ColorFrame,
        cloud: &PointCloud,
        model: &[scancraft_slam::Keyframe],
    ) -> Option<scancraft_slam::PrintMatch> {
        if !self.prepare(archive, stored, model) {
            return None;
        }
        let mut views = Vec::new();
        for k in archive.iter().chain(stored) {
            let Some(id) = k.depth_keyframe_id else {
                continue;
            };
            if kept(model, id, k.sensor_pose).is_none() {
                continue;
            }
            let v = k.place.0.get()?.as_ref()?;
            if v.id == id && v.pose == k.sensor_pose && v.points.len() >= 12 {
                views.push(v);
            }
        }
        if views.is_empty() {
            return None;
        }
        let current = View::project(
            &frame.image,
            frame.camera.as_deref()?,
            cloud
                .points
                .iter()
                .map(|p| (p.position.into(), p.normal.into())),
            Transform::default(),
        );
        Self::choose(&current, views, frame.timestamp_ms)
    }

    fn choose(
        current: &View,
        mut views: Vec<&View>,
        rgb_ms: u64,
    ) -> Option<scancraft_slam::PrintMatch> {
        if current.points.len() < 20 {
            return None;
        }
        // A cheap descriptor histogram ranks views. A crowded shortlist
        // cannot rule out a repeat, even if its first match looks strong.
        let overlap = |v: &View| {
            current
                .signature
                .iter()
                .zip(v.signature)
                .map(|(a, b)| (a & b).count_ones())
                .sum::<u32>()
        };
        views.sort_by_cached_key(|v| std::cmp::Reverse(overlap(v)));
        if views.len() > MATCHES && overlap(views[MATCHES]) * 10 >= overlap(views[0]) * 9 {
            return None;
        }
        views.truncate(MATCHES);
        let mut hits: Vec<_> = views
            .par_iter()
            .filter_map(|v| current.against(v).map(|(n, p, c)| (n, p, c, v.pose)))
            .collect();
        hits.sort_by_key(|h| std::cmp::Reverse(h.0));
        let &(n, best, centre, stored) = hits.first()?;
        // Never allow more pictures of one side to outvote another side.
        if n < 20
            || hits.iter().any(|&(_, p, ..)| {
                p.rotation.angle_between(best.rotation) > 0.14
                    || p.transform_point3(centre)
                        .distance(best.transform_point3(centre))
                        > 4.
            })
        {
            return None;
        }
        Some(scancraft_slam::PrintMatch {
            rgb_ms,
            pose: best,
            stored,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::features::blob_texture;
    use scancraft_core::PinholeIntrinsics;

    fn patch(scale: f32) -> View {
        let mut v = View::default();
        for i in 0..36 {
            v.points.push(Vec3::new(
                (i % 6) as f32 * scale,
                270.,
                (i / 6) as f32 * scale,
            ));
            v.features.push(Feature {
                pos: Vec2::ZERO,
                angle: 0.,
                score: 1.,
                descriptor: [(i as u64).wrapping_mul(0x9e3779b97f4a7c15); 4],
            });
        }
        v
    }

    #[test]
    fn print_needs_extent_in_two_directions() {
        let small = patch(1.5);
        let large = patch(6.);
        assert!(large.against(&large).is_some());
        assert!(small.against(&small).is_none());
    }

    #[test]
    fn twelve_pairs_can_veto_but_twenty_are_needed_to_propose() {
        let current = patch(10.);
        let mut stored = patch(10.);
        for n in [20, 19, 12, 11] {
            stored.features.truncate(n);
            stored.points.truncate(n);
            assert_eq!(current.against(&stored).is_some(), n >= 12);
            assert_eq!(Index::choose(&current, vec![&stored], 1).is_some(), n >= 20);
        }
    }

    #[test]
    fn a_minority_of_matching_points_cannot_move_a_view() {
        let current = patch(10.);
        let mut stored = patch(10.);
        for i in 0..19 {
            stored.points[i].y += 100. * (i + 1) as f32;
            if i == 17 {
                assert!(current.against(&stored).is_some());
            }
        }
        assert!(current.against(&stored).is_none());
    }

    #[test]
    fn a_fifth_plausible_picture_blocks_the_shortlist() {
        let mut v = patch(10.);
        v.signature[0] = 1023;
        let mut fifth = patch(10.);
        fifth.signature[0] = 511;
        assert!(Index::choose(&v, vec![&v; 4], 1).is_some());
        assert!(Index::choose(&v, vec![&v, &v, &v, &v, &fifth], 1).is_none());
    }

    fn projected(step: usize) -> View {
        let camera = ColorCamera {
            width: 320,
            height: 256,
            intrinsics: PinholeIntrinsics {
                fx: 390.,
                fy: 390.,
                cx: 160.,
                cy: 128.,
            },
            rotation: Mat3::IDENTITY,
            translation: Vec3::ZERO,
            distortion: [0.; 5],
        };
        let image = RgbImage {
            width: 320,
            height: 256,
            channels: 1,
            data: blob_texture(320, 256, 5).data,
        };
        let points = (0..160 * 128).map(|i| {
            let (x, y) = (i % 160, i / 160);
            let d = if (40..120).contains(&x) && (30..98).contains(&y) && x % step == 0 {
                270.
            } else {
                300.
            };
            let uv = Vec2::new(2. * x as f32, 2. * y as f32) + Vec2::splat(0.5);
            (
                camera.color_to_sensor(camera.unproject_color(uv, d)),
                Vec3::NEG_Y,
            )
        });
        View::project(&image, &camera, points, Transform::default())
    }

    #[test]
    fn print_ignores_depth_edges() {
        assert!(projected(1).points.len() >= 20);
        assert!(projected(2).points.is_empty());
    }

    #[test]
    fn print_discards_support_corners_even_beside_a_part() {
        let view = projected(1);
        assert!(view.points.len() >= 20);
        assert!(view.points.iter().all(|p| p.y < 280.));
    }
}
