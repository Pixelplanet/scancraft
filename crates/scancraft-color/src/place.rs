//! Locating from archived RGB views. Built lazily, never updated by tentative poses.
use crate::features::{detect, match_features, Feature, FeatureConfig};
use crate::image_ops::{decode_jpeg, downsample2, to_gray};
use crate::RgbKeyframe;
use glam::{Mat3, Quat, Vec2, Vec3};
use rayon::prelude::*;
use scancraft_core::{ColorCamera, ColorFrame, PointCloud, RgbImage, Transform};

#[derive(Debug, Default)]
pub(crate) struct Index {
    views: Vec<View>,
    count: usize,
}

#[derive(Debug, Default)]
struct View {
    pose: Transform,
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
            let x = (uv.x * 0.5).floor() as i32;
            let y = (uv.y * 0.5).floor() as i32;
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
            max_features: 8000,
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
            let q = camera
                .color_to_sensor(camera.unproject_color(f.pos * 2. + Vec2::splat(0.5), nearest));
            if normal.dot(q - origin).abs() <= 4. {
                continue;
            }
            out.points.push(pose.transform_point3(q));
            out.features.push(f);
            if out.features.len() == 600 {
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

impl Index {
    pub(crate) fn find(
        &mut self,
        archive: &[RgbKeyframe],
        stored: &[RgbKeyframe],
        frame: &ColorFrame,
        cloud: &PointCloud,
        model: &[scancraft_slam::Keyframe],
    ) -> Option<scancraft_slam::PrintMatch> {
        let count = archive.len() + stored.len();
        if count == 0 {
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
        if current.points.len() < 20 {
            return None;
        }
        if self.count != count {
            self.views = archive
                .par_iter()
                .chain(stored.par_iter())
                .filter_map(|k| {
                    // Texture selection and depth storage have different
                    // cadences. Project the closest retained dense view into
                    // this camera. Coarse ICP voxels leave holes here.
                    let distance = |v: &scancraft_slam::Keyframe| {
                        v.pose.translation.distance(k.sensor_pose.translation)
                            + 200. * v.pose.rotation.angle_between(k.sensor_pose.rotation)
                    };
                    let depth = model
                        .iter()
                        .filter(|v| !v.discarded && v.is_keyframe())
                        .min_by(|a, b| distance(a).total_cmp(&distance(b)))?;
                    if depth.pose.rotation.angle_between(k.sensor_pose.rotation) > 0.15
                        || depth.pose.translation.distance(k.sensor_pose.translation) > 50.
                    {
                        return None;
                    }
                    let image = decode_jpeg(&k.jpeg)?;
                    let inv = k.sensor_pose.inverse();
                    let view = View::project(
                        &image,
                        &k.camera,
                        depth.sensor_points().into_iter().map(|(p, n)| {
                            (
                                inv.transform_point3(depth.pose.transform_point3(p)),
                                inv.rotation * depth.pose.rotation * n,
                            )
                        }),
                        k.sensor_pose,
                    );
                    (view.points.len() >= 12).then_some(view)
                })
                .collect();
            self.count = count;
        }
        let mut hits: Vec<_> = self
            .views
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
            rgb_ms: frame.timestamp_ms,
            pose: best,
            stored,
        })
    }
}
