//! View preparation for after-stop loop closure: pairing RGB pictures with stored frames,
//! thinning to at most 300 views, extracting half-resolution features with depth and ray
//! uncertainty from stored points, and skipping views whose print repeats.

use crate::closure::{ClosureSettings, Picture};
use crate::frame::Frame;
use crate::math::Pose;
use crate::{Cancelled, StoredFrame};
use glam::{DMat3, DQuat, DVec2, DVec3};
use rayon::prelude::*;
use scancraft_color::features::{detect, hamming, Feature, FeatureConfig};
use scancraft_color::image_ops::{align_patch, blur3, decode_jpeg, downsample2, to_gray, Gray};
use scancraft_core::ColorCamera;
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};

/// Exact `f64` colour camera model scaled to the picture's full resolution.
#[derive(Clone, Debug)]
pub struct CameraD {
    pub width: f64,
    pub height: f64,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub dist: [f64; 5],
    /// Scanner frame (+X right, +Y forward, +Z up) -> colour optical frame (+x right, +y down, +z forward).
    pub rot_s2c: DMat3,
    pub t_s2c: DVec3,
}

impl CameraD {
    pub fn from_color_camera(cam: &ColorCamera, width: u32, height: u32) -> Self {
        let scaled = if (cam.width, cam.height) == (width, height) {
            cam.clone()
        } else {
            cam.scaled(width, height)
        };
        // scanner (x, y, z) -> optical (x, -z, y)
        let r_s2o = DMat3::from_cols(
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(0.0, 0.0, 1.0),
            DVec3::new(0.0, -1.0, 0.0),
        );
        let r_cam = DMat3::from_cols(
            scaled.rotation.x_axis.as_dvec3(),
            scaled.rotation.y_axis.as_dvec3(),
            scaled.rotation.z_axis.as_dvec3(),
        );
        Self {
            width: scaled.width as f64,
            height: scaled.height as f64,
            fx: scaled.intrinsics.fx as f64,
            fy: scaled.intrinsics.fy as f64,
            cx: scaled.intrinsics.cx as f64,
            cy: scaled.intrinsics.cy as f64,
            dist: scaled.distortion.map(f64::from),
            rot_s2c: r_cam * r_s2o,
            t_s2c: scaled.translation.as_dvec3(),
        }
    }

    #[inline]
    pub fn sensor_to_color(&self, p: DVec3) -> DVec3 {
        self.rot_s2c * p + self.t_s2c
    }

    #[inline]
    pub fn sensor_to_color_dir(&self, v: DVec3) -> DVec3 {
        self.rot_s2c * v
    }

    #[inline]
    pub fn color_to_sensor(&self, c: DVec3) -> DVec3 {
        self.rot_s2c.transpose() * (c - self.t_s2c)
    }

    #[inline]
    pub fn distort(&self, x: f64, y: f64) -> (f64, f64) {
        let [k1, k2, p1, p2, k3] = self.dist;
        let r2 = x * x + y * y;
        let radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
        (
            x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x),
            y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y,
        )
    }

    /// Distorted normalised coordinates and their 2x2 Jacobian `d(xd, yd) / d(x, y)`.
    #[inline]
    pub fn distort_jac(&self, x: f64, y: f64) -> (f64, f64, [[f64; 2]; 2]) {
        let [k1, k2, p1, p2, k3] = self.dist;
        let r2 = x * x + y * y;
        let radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
        let dr = k1 + r2 * (2.0 * k2 + 3.0 * k3 * r2);
        let xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        let yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        let dxd_dx = radial + 2.0 * x * x * dr + 2.0 * p1 * y + 6.0 * p2 * x;
        let dxd_dy = 2.0 * x * y * dr + 2.0 * p1 * x + 2.0 * p2 * y;
        let dyd_dx = dxd_dy;
        let dyd_dy = radial + 2.0 * y * y * dr + 6.0 * p1 * y + 2.0 * p2 * x;
        (xd, yd, [[dxd_dx, dxd_dy], [dyd_dx, dyd_dy]])
    }

    pub fn undistort(&self, xd: f64, yd: f64) -> (f64, f64) {
        let (mut x, mut y) = (xd, yd);
        for _ in 0..10 {
            let (dx, dy) = self.distort(x, y);
            x += xd - dx;
            y += yd - dy;
        }
        (x, y)
    }

    /// Projects a colour-optical point into `[0, width) x [0, height)`.
    #[inline]
    pub fn project_color_in_bounds(&self, c: DVec3) -> Option<DVec2> {
        let px = self.project_color_unbounded(c)?;
        (px.x >= 0.0 && px.y >= 0.0 && px.x < self.width && px.y < self.height).then_some(px)
    }

    /// Projects a colour-optical point without strict border clipping (still guards fold-back).
    #[inline]
    pub fn project_color_unbounded(&self, c: DVec3) -> Option<DVec2> {
        if c.z <= 1.0 {
            return None;
        }
        let (x, y) = (c.x / c.z, c.y / c.z);
        let lim_x = 1.5 * self.width / self.fx;
        let lim_y = 1.5 * self.height / self.fy;
        if x.abs() > lim_x || y.abs() > lim_y {
            return None;
        }
        let (xd, yd) = self.distort(x, y);
        Some(DVec2::new(self.fx * xd + self.cx, self.fy * yd + self.cy))
    }

    /// Projects a sensor-frame point without strict border clipping.
    #[inline]
    pub fn project_sensor_unbounded(&self, p: DVec3) -> Option<DVec2> {
        self.project_color_unbounded(self.sensor_to_color(p))
    }

    /// Projects a colour-optical point and returns `(px, d(u, v) / d(cx, cy, cz))`.
    #[inline]
    pub fn project_color_with_jac(&self, c: DVec3) -> Option<(DVec2, [[f64; 3]; 2])> {
        if c.z <= 1.0 {
            return None;
        }
        let inv_z = 1.0 / c.z;
        let (x, y) = (c.x * inv_z, c.y * inv_z);
        let lim_x = 1.5 * self.width / self.fx;
        let lim_y = 1.5 * self.height / self.fy;
        if x.abs() > lim_x || y.abs() > lim_y {
            return None;
        }
        let (xd, yd, jd) = self.distort_jac(x, y);
        let px = DVec2::new(self.fx * xd + self.cx, self.fy * yd + self.cy);
        // J_norm = [[1/z, 0, -x/z], [0, 1/z, -y/z]]
        let j00 = self.fx * jd[0][0] * inv_z;
        let j01 = self.fx * jd[0][1] * inv_z;
        let j02 = -self.fx * (jd[0][0] * x + jd[0][1] * y) * inv_z;
        let j10 = self.fy * jd[1][0] * inv_z;
        let j11 = self.fy * jd[1][1] * inv_z;
        let j12 = -self.fy * (jd[1][0] * x + jd[1][1] * y) * inv_z;
        Some((px, [[j00, j01, j02], [j10, j11, j12]]))
    }

    /// Back-projects a full-resolution pixel at colour-optical depth `z_color` to sensor frame,
    /// returning `(point_sensor, unit_ray_sensor)`.
    pub fn unproject_sensor(&self, px: DVec2, z_color: f64) -> (DVec3, DVec3) {
        let (x, y) = self.undistort((px.x - self.cx) / self.fx, (px.y - self.cy) / self.fy);
        let c = DVec3::new(x * z_color, y * z_color, z_color);
        let p = self.color_to_sensor(c);
        let ray = (self.rot_s2c.transpose() * DVec3::new(x, y, 1.0)).normalize();
        (p, ray)
    }
}

/// One selected view ready for pairwise matching and pose-graph solving.
pub struct View<'a> {
    pub pic_idx: usize,
    pub stored_idx: usize,
    pub session: u32,
    pub time_ms: u64,
    /// Live pose of this picture (`world <- pic_sensor`).
    pub pose: Pose,
    /// Small motion `pic_sensor <- frame_sensor` when matched within 150 ms.
    pub frame_to_pic: Pose,
    /// Surface preparation of the matched stored frame (in `frame_sensor` coordinates).
    pub frame: Frame<'a>,
    /// Mean of the stored frame's surface points in `pic_sensor` coordinates.
    pub centre: DVec3,
    /// RMS radius of the stored frame's surface points about `centre`, mm (at least 10 mm).
    pub rms_radius: f64,
    pub camera: CameraD,
    /// Smoothed half-resolution grey image for `align_patch`.
    pub smooth: Gray,
    /// Features that received a valid depth (sorted deterministically as detected).
    pub features: Vec<Feature>,
    /// Full-size colour pixel position of each feature.
    pub px_full: Vec<DVec2>,
    /// 3D point of each feature in `pic_sensor` coordinates, mm.
    pub points: Vec<DVec3>,
    /// Colour-optical depth of each feature, mm.
    pub depths: Vec<f64>,
    /// Unit ray direction of each feature in `pic_sensor` coordinates.
    pub rays: Vec<DVec3>,
    /// Ray-direction depth uncertainty of each feature, mm (0.3 or 3.0).
    pub sigmas: Vec<f64>,
    /// Index of a nearby view (same session) whose live pose turns >= 3 deg from this view, if any.
    /// Used to identify static-background surface points even on 360-deg loops where `rel_live ~ 0`.
    pub turn_neighbour: Option<usize>,
}

struct Candidate {
    pic_idx: usize,
    stored_idx: usize,
    session: u32,
    time_ms: u64,
    pose: Pose,
    frame_to_pic: Pose,
    centre: DVec3,
    rms_radius: f64,
}

/// Computes the mean and RMS radius of a stored frame's points in the picture's sensor frame.
fn frame_centre_and_radius(data: &scancraft_slam::KeyframeData, frame_to_pic: &Pose) -> Option<(DVec3, f64)> {
    let raw = if !data.registration.is_empty() {
        &data.registration
    } else {
        &data.points
    };
    let mut sum = DVec3::ZERO;
    let mut count = 0usize;
    for (p, _) in raw {
        let v = DVec3::new(p[0] as f64, p[1] as f64, p[2] as f64);
        if v.is_finite() && v.y > 1.0 {
            sum += frame_to_pic.apply(v);
            count += 1;
        }
    }
    if count == 0 {
        return None;
    }
    let centre = sum / count as f64;
    let mut sq = 0.0f64;
    for (p, _) in raw {
        let v = DVec3::new(p[0] as f64, p[1] as f64, p[2] as f64);
        if v.is_finite() && v.y > 1.0 {
            sq += frame_to_pic.apply(v).distance_squared(centre);
        }
    }
    let rms = (sq / count as f64).sqrt().max(10.0);
    Some((centre, rms))
}

/// Pairs each picture with its stored, non-discarded frame of the same session (`depth_frame_index`,
/// else nearest within `max_dt_ms`; none if the picture's own frame was discarded), then thins to at most `max_views` by raising the angle and
/// shift limits together.
fn select_candidates(
    stored: &[StoredFrame],
    pictures: &[Picture],
    s: &ClosureSettings,
) -> Vec<Candidate> {
    // Index non-discarded stored frames by session for O(1) exact match and fast time lookup.
    let mut by_num: HashMap<(u32, u64), usize> = HashMap::new();
    let mut by_session: HashMap<u32, Vec<(u64, usize)>> = HashMap::new();
    let mut gone: Vec<&StoredFrame> = Vec::new();
    for (fi, sf) in stored.iter().enumerate() {
        if sf.data.discarded {
            gone.push(sf);
            continue;
        }
        by_num.entry((sf.session, sf.number)).or_insert(fi);
        by_session.entry(sf.session).or_default().push((sf.time_ms, fi));
    }

    let mut all = Vec::with_capacity(pictures.len());
    for (pi, pic) in pictures.iter().enumerate() {
        let number = pic.rgb.depth_frame_index;
        let exact = by_num.get(&(pic.session, number)).copied();
        // A picture of a discarded frame shows what was discarded, not what a neighbour saw.
        let own_gone = exact.is_none() && {
            let kept_dt = by_session
                .get(&pic.session)
                .and_then(|list| list.iter().map(|&(t, _)| t.abs_diff(pic.rgb.timestamp_ms)).min());
            gone.iter().filter(|g| g.session == pic.session).any(|g| {
                let dt = g.time_ms.abs_diff(pic.rgb.timestamp_ms);
                g.number == number
                    || (dt <= s.max_pair_dt_ms && kept_dt.is_none_or(|kept| dt < kept))
            })
        };
        if own_gone {
            continue;
        }
        let matched = exact
            .or_else(|| {
                let list = by_session.get(&pic.session)?;
                let mut best: Option<(u64, usize)> = None;
                for &(t, fi) in list {
                    let dt = t.abs_diff(pic.rgb.timestamp_ms);
                    if dt <= s.max_pair_dt_ms {
                        if best.is_none_or(|(bdt, bfi)| dt < bdt || (dt == bdt && fi < bfi)) {
                            best = Some((dt, fi));
                        }
                    }
                }
                best.map(|(_, fi)| fi)
            });
        let Some(fi) = matched else { continue };
        let pose = Pose::of(&pic.rgb.sensor_pose);
        let frame_pose = Pose::of(&stored[fi].data.pose);
        let frame_to_pic = pose.inverse().then(&frame_pose);
        let Some((centre, rms_radius)) = frame_centre_and_radius(stored[fi].data, &frame_to_pic)
        else {
            continue;
        };
        all.push(Candidate {
            pic_idx: pi,
            stored_idx: fi,
            session: pic.session,
            time_ms: pic.rgb.timestamp_ms,
            pose,
            frame_to_pic,
            centre,
            rms_radius,
        });
    }

    if all.is_empty() {
        return all;
    }

    let thin = |scale: f64| -> Vec<usize> {
        let deg_lim = s.view_min_deg * scale;
        let mm_lim = s.view_min_mm * scale;
        let mut kept = vec![0usize];
        for i in 1..all.len() {
            let prev = &all[*kept.last().unwrap()];
            let cur = &all[i];
            let ang = prev.pose.inverse().then(&cur.pose).angle_deg();
            let cam_mm = prev.pose.t.distance(cur.pose.t);
            let mid_mm = prev.pose.apply(prev.centre).distance(cur.pose.apply(cur.centre));
            if ang >= deg_lim || cam_mm >= mm_lim || mid_mm >= mm_lim {
                kept.push(i);
            }
        }
        kept
    };

    let mut chosen = thin(1.0);
    if chosen.len() > s.max_views {
        let mut lo = 1.0f64;
        let mut hi = 2.0f64;
        while thin(hi).len() > s.max_views && hi < 1e6 {
            lo = hi;
            hi *= 2.0;
        }
        for _ in 0..24 {
            let mid = 0.5 * (lo + hi);
            if thin(mid).len() > s.max_views {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        chosen = thin(hi);
        chosen.truncate(s.max_views);
    }

    let mut out = Vec::with_capacity(chosen.len());
    // Move out in increasing index order.
    let mut keep_mask = vec![false; all.len()];
    for idx in chosen {
        keep_mask[idx] = true;
    }
    for (c, keep) in all.into_iter().zip(keep_mask) {
        if keep {
            out.push(c);
        }
    }
    out
}

/// Assigns depth and ray uncertainty `sigma` to each feature from the stored frame's points.
/// Returns `(valid_features, px_full, points, depths, rays, sigmas)`.
pub(crate) fn assign_feature_depths(
    features: &[Feature],
    raw_points: &[([f32; 3], [i8; 3])],
    frame_to_pic: &Pose,
    camera: &CameraD,
) -> (
    Vec<Feature>,
    Vec<DVec2>,
    Vec<DVec3>,
    Vec<f64>,
    Vec<DVec3>,
    Vec<f64>,
) {
    const RADIUS_PX: f64 = 9.0;
    const NEAREST_MAX_PX: f64 = 4.0;
    const DEPTH_BAND_MM: f64 = 1.5;
    const SIGMA_PX: f64 = 3.0;
    const MAX_NEAR: usize = 12;
    const CELL: f64 = 9.0;

    let gx = ((camera.width / CELL).ceil() as usize).max(1);
    let gy = ((camera.height / CELL).ceil() as usize).max(1);
    let mut cells: Vec<Vec<(DVec2, f64, usize)>> = vec![Vec::new(); gx * gy];

    for (idx, (p, _)) in raw_points.iter().enumerate() {
        let v = DVec3::new(p[0] as f64, p[1] as f64, p[2] as f64);
        if !v.is_finite() || v.y <= 1.0 {
            continue;
        }
        let in_pic = frame_to_pic.apply(v);
        let c = camera.sensor_to_color(in_pic);
        if let Some(px) = camera.project_color_in_bounds(c) {
            let cx = ((px.x / CELL).floor() as usize).min(gx - 1);
            let cy = ((px.y / CELL).floor() as usize).min(gy - 1);
            cells[cy * gx + cx].push((px, c.z, idx));
        }
    }

    let r2_lim = RADIUS_PX * RADIUS_PX;
    let inv_sig2 = 1.0 / (SIGMA_PX * SIGMA_PX);
    let mut near: Vec<(f64, usize, DVec2, f64)> = Vec::with_capacity(64);

    let mut out_feat = Vec::with_capacity(features.len());
    let mut out_px = Vec::with_capacity(features.len());
    let mut out_pts = Vec::with_capacity(features.len());
    let mut out_depths = Vec::with_capacity(features.len());
    let mut out_rays = Vec::with_capacity(features.len());
    let mut out_sigmas = Vec::with_capacity(features.len());

    for &f in features {
        let u = DVec2::new(f.pos.x as f64 * 2.0 + 0.5, f.pos.y as f64 * 2.0 + 0.5);
        let cx = ((u.x / CELL).floor() as isize).clamp(0, gx as isize - 1);
        let cy = ((u.y / CELL).floor() as isize).clamp(0, gy as isize - 1);
        near.clear();
        for dy in -1..=1 {
            let yy = cy + dy;
            if yy < 0 || yy >= gy as isize {
                continue;
            }
            let row = yy as usize * gx;
            for dx in -1..=1 {
                let xx = cx + dx;
                if xx < 0 || xx >= gx as isize {
                    continue;
                }
                for &(px, z, idx) in &cells[row + xx as usize] {
                    let d2 = px.distance_squared(u);
                    if d2 <= r2_lim {
                        near.push((d2, idx, px, z));
                    }
                }
            }
        }
        if near.is_empty() {
            continue;
        }
        near.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
        if near[0].0 > NEAREST_MAX_PX * NEAREST_MAX_PX {
            continue;
        }
        near.truncate(MAX_NEAR);
        let z0 = near[0].3;
        let (mut w_sum, mut wz_sum) = (0.0f64, 0.0f64);
        let (mut z_min, mut z_max) = (f64::INFINITY, f64::NEG_INFINITY);
        let mut mean_px = DVec2::ZERO;
        for &(d2, _, px, z) in &near {
            z_min = z_min.min(z);
            z_max = z_max.max(z);
            mean_px += px;
            if (z - z0).abs() <= DEPTH_BAND_MM {
                let w = (-d2 * inv_sig2).exp();
                w_sum += w;
                wz_sum += w * z;
            }
        }
        if w_sum <= 0.0 {
            continue;
        }
        let z_mean = wz_sum / w_sum;
        mean_px /= near.len() as f64;
        let sigma = if (z_max - z_min) > 2.0 || near.len() < 8 || mean_px.distance(u) > 3.0 {
            3.0
        } else {
            0.3
        };
        let (pt, ray) = camera.unproject_sensor(u, z_mean);
        out_feat.push(f);
        out_px.push(u);
        out_pts.push(pt);
        out_depths.push(z_mean);
        out_rays.push(ray);
        out_sigmas.push(sigma);
    }

    (out_feat, out_px, out_pts, out_depths, out_rays, out_sigmas)
}

/// Exact rigid transform taking triangle `src` onto `dst` in `f64` (triad method).
pub(crate) fn triad_pose_d(src: [DVec3; 3], dst: [DVec3; 3]) -> Option<Pose> {
    let frame = |t: [DVec3; 3]| -> Option<DMat3> {
        let e1 = (t[1] - t[0]).try_normalize()?;
        let e3 = e1.cross(t[2] - t[0]).try_normalize()?;
        Some(DMat3::from_cols(e1, e3.cross(e1), e3))
    };
    let r = frame(dst)? * frame(src)?.transpose();
    let cs = (src[0] + src[1] + src[2]) / 3.0;
    let cd = (dst[0] + dst[1] + dst[2]) / 3.0;
    let q = DQuat::from_mat3(&r).normalize();
    Some(Pose { q, t: cd - q * cs })
}

/// Detects a repeating print inside one view: how far (mm) the view's features can be moved by
/// one rigid motion onto other, similar features near by. Same algorithm as
/// `scancraft-color`'s `repeat_distance`, implemented here in `f64` with a fixed seed so
/// `scancraft-color/src/tracker.rs` stays untouched.
pub fn repeat_distance(features: &[Feature], points: &[DVec3]) -> Option<f64> {
    const SIMILAR: u32 = 64;
    const NEAR_MM: f64 = 5.0;
    const FAR_MM: f64 = 50.0;
    const TOL_MM: f64 = 1.5;
    const LEAST: usize = 20;
    const TRIES: usize = 300;
    // Cap to the strongest features (already sorted by Harris score) so dense 2400-feature
    // views stay fast while keeping all features on typical object views.
    let n = features.len().min(points.len()).min(800);
    if n < LEAST {
        return None;
    }
    let feats = &features[..n];
    let pts = &points[..n];
    let mut pairs: Vec<(DVec3, DVec3, usize)> = Vec::new();
    let near2 = NEAR_MM * NEAR_MM;
    let far2 = FAR_MM * FAR_MM;
    let mid2 = 22.0 * 22.0;
    // Keep the lowest-Hamming partner per 8 angular octants x 2 distance rings (16 bins) around
    // each feature in the sensor X-Z plane: vertical non-repeat dots stay in the vertical bins
    // and never crowd out horizontal repeats on a cylinder, while keeping `pairs` small and fast.
    let mut bins = [(u32::MAX, usize::MAX); 16];
    for i in 0..n {
        bins.fill((u32::MAX, usize::MAX));
        for j in 0..n {
            if i == j {
                continue;
            }
            let diff = pts[j] - pts[i];
            let d = diff.length_squared();
            if d > near2 && d < far2 {
                let h = hamming(&feats[i].descriptor, &feats[j].descriptor);
                if h <= SIMILAR {
                    let ang = diff.z.atan2(diff.x); // [-pi, pi]
                    let oct = (((ang + std::f64::consts::PI) / (std::f64::consts::FRAC_PI_4))
                        .floor() as usize)
                        .min(7);
                    let ring = usize::from(d >= mid2);
                    let slot = ring * 8 + oct;
                    if h < bins[slot].0 {
                        bins[slot] = (h, j);
                    }
                }
            }
        }
        for &(h, j) in &bins {
            if h <= SIMILAR {
                pairs.push((pts[i], pts[j], i));
            }
        }
    }
    if pairs.len() < LEAST {
        return None;
    }
    let mut random = 0x9e37_79b9_7f4a_7c15u64 ^ pairs.len() as u64;
    let mut any = || {
        random ^= random << 13;
        random ^= random >> 7;
        random ^= random << 17;
        pairs[(random % pairs.len() as u64) as usize]
    };
    let alike = |p: &(DVec3, DVec3, usize), q: &(DVec3, DVec3, usize)| {
        let (before, after) = (p.0.distance(q.0), p.1.distance(q.1));
        before > 8.0 && (before - after).abs() < 1.0
    };
    let mut best = (0usize, 0.0f64);
    let mut hit = vec![usize::MAX; n];
    let tol2 = TOL_MM * TOL_MM;
    for t in 0..TRIES {
        let a = any();
        let Some(b) = (0..40).map(|_| any()).find(|b| alike(&a, b)) else {
            continue;
        };
        let wide = |c: &(DVec3, DVec3, usize)| (b.0 - a.0).cross(c.0 - a.0).length() > 50.0;
        let Some(c) = (0..80)
            .map(|_| any())
            .find(|c| alike(&a, c) && alike(&b, c) && wide(c))
        else {
            continue;
        };
        let Some(motion) = triad_pose_d([a.0, b.0, c.0], [a.1, b.1, c.1]) else {
            continue;
        };
        let (mut count, mut mm) = (0usize, 0.0f64);
        for &(from, to, i) in &pairs {
            if hit[i] != t && motion.apply(from).distance_squared(to) < tol2 {
                hit[i] = t;
                count += 1;
                mm += from.distance(to);
            }
        }
        if count > best.0 {
            best = (count, mm / count as f64);
        }
    }
    (best.0 >= LEAST.max(n / 14)).then_some(best.1)
}

/// Finds the nearest same-session view whose live pose turns at least 3 degrees from `idx`.
fn find_turn_neighbour(views: &[View], idx: usize) -> Option<usize> {
    let sess = views[idx].session;
    let p = views[idx].pose;
    for d in 1..=12usize {
        for cand in [idx + d, idx.wrapping_sub(d)] {
            if cand < views.len()
                && views[cand].session == sess
                && p.inverse().then(&views[cand].pose).angle_deg() >= 3.0
            {
                return Some(cand);
            }
        }
    }
    None
}

/// Builds all selected, non-repeating views in deterministic input order.
pub fn build_views<'a>(
    stored: &'a [StoredFrame<'a>],
    pictures: &'a [Picture<'a>],
    s: &ClosureSettings,
    cancel: &AtomicBool,
) -> Result<(Vec<View<'a>>, usize), Cancelled> {
    let candidates = select_candidates(stored, pictures, s);
    let built: Vec<Result<Option<View<'a>>, Cancelled>> = candidates
        .into_par_iter()
        .map(|cand| {
            if cancel.load(Ordering::Relaxed) {
                return Err(Cancelled);
            }
            let rgb = pictures[cand.pic_idx].rgb;
            let Some(img) = decode_jpeg(&rgb.jpeg) else {
                return Ok(None);
            };
            let half = downsample2(&to_gray(&img));
            let feat_cfg = FeatureConfig {
                max_features: s.max_features,
                ..FeatureConfig::default()
            };
            let detected = detect(&half, &feat_cfg);
            let smooth = blur3(&half);
            let camera = CameraD::from_color_camera(&rgb.camera, img.width, img.height);
            let data = stored[cand.stored_idx].data;
            let raw_pts = if !data.points.is_empty() {
                &data.points
            } else {
                &data.registration
            };
            let (features, px_full, points, depths, rays, sigmas) =
                assign_feature_depths(&detected, raw_pts, &cand.frame_to_pic, &camera);
            if features.len() < 10 {
                return Ok(None);
            }
            Ok(Some(View {
                pic_idx: cand.pic_idx,
                stored_idx: cand.stored_idx,
                session: cand.session,
                time_ms: cand.time_ms,
                pose: cand.pose,
                frame_to_pic: cand.frame_to_pic,
                frame: Frame::new(data),
                centre: cand.centre,
                rms_radius: cand.rms_radius,
                camera,
                smooth,
                features,
                px_full,
                points,
                depths,
                rays,
                sigmas,
                turn_neighbour: None,
            }))
        })
        .collect();

    let mut raw_views: Vec<View<'a>> = Vec::new();
    for item in built {
        if let Some(v) = item? {
            raw_views.push(v);
        }
    }

    // Remove static-background features (still desk / clutter) using a nearby view that turns
    // >= 3 degrees, BEFORE checking `repeat_distance` so static clutter cannot dilute a repeating
    // print on the turning part.
    let neighbours: Vec<Option<usize>> = (0..raw_views.len())
        .map(|i| find_turn_neighbour(&raw_views, i))
        .collect();
    if s.filter_still_pixels && raw_views.len() >= 2 {
        let filtered: Vec<Result<Vec<bool>, Cancelled>> = (0..raw_views.len())
            .into_par_iter()
            .map(|i| {
                if cancel.load(Ordering::Relaxed) {
                    return Err(Cancelled);
                }
                let Some(nb) = neighbours[i] else {
                    return Ok(vec![true; raw_views[i].features.len()]);
                };
                Ok(static_keep_mask(&raw_views[i], &raw_views[nb], s.max_hamming))
            })
            .collect();
        for (i, mask) in filtered.into_iter().enumerate() {
            let keep = mask?;
            let v = &mut raw_views[i];
            let mut k = 0usize;
            for j in 0..v.features.len() {
                if keep[j] {
                    v.features[k] = v.features[j];
                    v.px_full[k] = v.px_full[j];
                    v.points[k] = v.points[j];
                    v.depths[k] = v.depths[j];
                    v.rays[k] = v.rays[j];
                    v.sigmas[k] = v.sigmas[j];
                    k += 1;
                }
            }
            v.features.truncate(k);
            v.px_full.truncate(k);
            v.points.truncate(k);
            v.depths.truncate(k);
            v.rays.truncate(k);
            v.sigmas.truncate(k);
        }
    }

    // Check `repeat_distance` in parallel on the non-static features.
    let repeats: Vec<Result<bool, Cancelled>> = raw_views
        .par_iter()
        .map(|v| {
            if cancel.load(Ordering::Relaxed) {
                return Err(Cancelled);
            }
            if v.features.len() < 10 {
                return Ok(false);
            }
            Ok(s.check_repeat && repeat_distance(&v.features, &v.points).is_some())
        })
        .collect();

    let mut views = Vec::new();
    let mut skipped_repeat = 0usize;
    for (v, is_rep) in raw_views.into_iter().zip(repeats) {
        if is_rep? {
            skipped_repeat += 1;
        } else if v.features.len() >= 10 {
            views.push(v);
        }
    }
    for i in 0..views.len() {
        views[i].turn_neighbour = find_turn_neighbour(&views, i);
    }
    Ok((views, skipped_repeat))
}

/// Returns a `keep` mask (`true` = moving / kept, `false` = static background feature) for `v`
/// against a nearby view `u` whose pose turns by >= 3 degrees.
fn static_keep_mask(v: &View, u: &View, max_hamming: u32) -> Vec<bool> {
    let mut keep = vec![true; v.features.len()];
    if v.features.is_empty() || u.features.is_empty() {
        return keep;
    }
    const CELL: f64 = 6.0;
    let gx = ((u.camera.width / CELL).ceil() as usize).max(1);
    let gy = ((u.camera.height / CELL).ceil() as usize).max(1);
    let mut bins: Vec<Vec<usize>> = vec![Vec::new(); gx * gy];
    for (j, px) in u.px_full.iter().enumerate() {
        let cx = ((px.x / CELL).floor() as isize).clamp(0, gx as isize - 1) as usize;
        let cy = ((px.y / CELL).floor() as isize).clamp(0, gy as isize - 1) as usize;
        bins[cy * gx + cx].push(j);
    }
    for i in 0..v.features.len() {
        let pv = v.px_full[i];
        let cx = ((pv.x / CELL).floor() as isize).clamp(0, gx as isize - 1);
        let cy = ((pv.y / CELL).floor() as isize).clamp(0, gy as isize - 1);
        let fv = v.features[i];
        'search: for dy in -1..=1 {
            let yy = cy + dy;
            if yy < 0 || yy >= gy as isize {
                continue;
            }
            let row = yy as usize * gx;
            for dx in -1..=1 {
                let xx = cx + dx;
                if xx < 0 || xx >= gx as isize {
                    continue;
                }
                for &j in &bins[row + xx as usize] {
                    let pu = u.px_full[j];
                    if pv.distance_squared(pu) > 6.0 * 6.0 {
                        continue;
                    }
                    if hamming(&fv.descriptor, &u.features[j].descriptor) > max_hamming {
                        continue;
                    }
                    let pos_v = fv.pos;
                    let pos_u = u.features[j].pos;
                    let (moved_px, refined) =
                        if let Some(fine_u) = align_patch(&v.smooth, pos_v, &u.smooth, pos_u) {
                            (2.0 * (fine_u - pos_v).length() as f64, true)
                        } else {
                            (2.0 * (pos_u - pos_v).length() as f64, false)
                        };
                    if moved_px < if refined { 2.0 } else { 4.5 } {
                        keep[i] = false;
                        break 'search;
                    }
                }
            }
        }
    }
    keep
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Mat3, Vec2, Vec3};
    use scancraft_core::PinholeIntrinsics;
    use scancraft_color::RgbKeyframe;
    use scancraft_slam::KeyframeData;

    fn test_camera() -> ColorCamera {
        ColorCamera {
            width: 640,
            height: 512,
            intrinsics: PinholeIntrinsics {
                fx: 780.0,
                fy: 780.0,
                cx: 320.0,
                cy: 256.0,
            },
            distortion: [0.12, -0.35, 0.001, -0.0008, 0.2],
            rotation: Mat3::from_rotation_y(0.05),
            translation: Vec3::new(-24.0, 0.5, -2.0),
        }
    }

    #[test]
    fn a_picture_of_a_discarded_frame_is_not_paired_with_its_neighbour() {
        // Three frames 80 ms apart; the middle one is discarded and lies 2 mm off.
        let frame = |id: u64, discarded: bool, off: f32| KeyframeData {
            id,
            pose: scancraft_core::Transform {
                translation: Vec3::new(off, 0.0, 0.0),
                ..Default::default()
            },
            rmse_mm: 0.1,
            visibility_conflict: 0.0,
            new_points: 1,
            discarded,
            keyframe: true,
            imu: None,
            centroid: Vec3::new(0.0, 250.0, 0.0),
            points: vec![([-20.0, 250.0, 0.0], [0, -127, 0]), ([20.0, 250.0, 0.0], [0, -127, 0])],
            view: None,
            registration: Vec::new(),
            coarse_voxels: None,
            leave_out_still: false,
        };
        let data = [frame(10, false, 0.0), frame(11, true, 2.0), frame(12, false, 0.0)];
        let stored: Vec<StoredFrame> = data
            .iter()
            .enumerate()
            .map(|(i, data)| StoredFrame {
                data,
                session: 0,
                number: 100 + i as u64,
                time_ms: 1_000 + 80 * i as u64,
            })
            .collect();
        let paired = |number: u64, time_ms: u64| {
            let rgb = RgbKeyframe {
                id: 1,
                timestamp_ms: time_ms,
                jpeg: std::sync::Arc::new(Vec::new()),
                width: 640,
                height: 512,
                camera: std::sync::Arc::new(test_camera()),
                sensor_pose: Default::default(),
                camera_pose: Default::default(),
                sharpness: 1.0,
                depth_frame_index: number,
                object: None,
            };
            let pictures = [Picture { rgb: &rgb, session: 0 }];
            select_candidates(&stored, &pictures, &ClosureSettings::default())
                .first()
                .map(|c| c.stored_idx)
        };
        // Its number names the discarded frame.
        assert_eq!(paired(101, 1_080), None);
        // A frame the pass did not store, taken nearest the discarded one.
        assert_eq!(paired(999, 1_070), None);
        // A kept frame, and a frame the pass did not store beside a kept one.
        assert_eq!(paired(100, 1_000), Some(0));
        assert_eq!(paired(999, 1_150), Some(2));
    }

    #[test]
    fn analytic_projection_jacobian_matches_finite_differences() {
        let cam = CameraD::from_color_camera(&test_camera(), 640, 512);
        let pts = [
            DVec3::new(15.0, -25.0, 280.0),
            DVec3::new(-60.0, 45.0, 220.0),
            DVec3::new(0.0, 0.0, 310.0),
        ];
        let eps = 1e-6;
        for c in pts {
            let (px0, j) = cam.project_color_with_jac(c).expect("projects");
            for axis in 0..3 {
                let mut cp = c;
                let mut cm = c;
                cp[axis] += eps;
                cm[axis] -= eps;
                let pp = cam.project_color_unbounded(cp).unwrap();
                let pm = cam.project_color_unbounded(cm).unwrap();
                let fd = (pp - pm) / (2.0 * eps);
                assert!(
                    (j[0][axis] - fd.x).abs() < 1e-6 && (j[1][axis] - fd.y).abs() < 1e-6,
                    "axis {axis}: analytic [{}, {}] vs fd [{}, {}]",
                    j[0][axis],
                    j[1][axis],
                    fd.x,
                    fd.y
                );
            }
            let p_sens = cam.color_to_sensor(c);
            let (back, ray) = cam.unproject_sensor(px0, c.z);
            assert!(back.distance(p_sens) < 1e-5, "{back} vs {p_sens}");
            assert!((ray.length() - 1.0).abs() < 1e-12);
        }
    }

    #[test]
    fn feature_depth_and_sigma_distinguish_clean_surface_from_edges_and_sparse_patches() {
        let cam = CameraD::from_color_camera(
            &ColorCamera {
                width: 640,
                height: 512,
                intrinsics: PinholeIntrinsics {
                    fx: 600.0,
                    fy: 600.0,
                    cx: 320.0,
                    cy: 256.0,
                },
                distortion: [0.0; 5],
                rotation: Mat3::IDENTITY,
                translation: Vec3::ZERO,
            },
            640,
            512,
        );
        // 1) Dense clean flat patch around (320, 256) at z = 300 mm -> sigma = 0.3 mm.
        let mut pts = Vec::new();
        for dy in -4..=4 {
            for dx in -4..=4 {
                let (p, _) =
                    cam.unproject_sensor(DVec2::new(320.5 + dx as f64 * 1.5, 256.5 + dy as f64 * 1.5), 300.0);
                pts.push(([p.x as f32, p.y as f32, p.z as f32], [0, -127, 0]));
            }
        }
        // 2) Step edge around (200.5, 256.5): half at 300 mm, half at 310 mm -> sigma = 3.0 mm.
        for dy in -2..=2 {
            for dx in -2..=2 {
                let z = if dx < 0 { 300.0 } else { 310.0 };
                let (p, _) =
                    cam.unproject_sensor(DVec2::new(200.5 + dx as f64 * 2.0, 256.5 + dy as f64 * 2.0), z);
                pts.push(([p.x as f32, p.y as f32, p.z as f32], [0, -127, 0]));
            }
        }
        // 3) Sparse cluster (< 8 points) around (440.5, 256.5) -> sigma = 3.0 mm.
        for dx in -1..=1 {
            let (p, _) = cam.unproject_sensor(DVec2::new(440.5 + dx as f64 * 2.0, 256.5), 300.0);
            pts.push(([p.x as f32, p.y as f32, p.z as f32], [0, -127, 0]));
        }
        // 4) Off-centre cluster (middle > 3 px off) around (100.5, 256.5) -> sigma = 3.0 mm.
        for dy in -1..=1 {
            for dx in 0..=3 {
                let (p, _) =
                    cam.unproject_sensor(DVec2::new(100.5 + 3.2 + dx as f64 * 1.5, 256.5 + dy as f64 * 1.5), 300.0);
                pts.push(([p.x as f32, p.y as f32, p.z as f32], [0, -127, 0]));
            }
        }
        let mk = |u: f32, v: f32| Feature {
            pos: Vec2::new(u, v),
            angle: 0.0,
            score: 100.0,
            descriptor: [0; 4],
        };
        let feats = vec![
            mk(160.0, 128.0), // full px 320.5, 256.5 -> clean
            mk(100.0, 128.0), // full px 200.5, 256.5 -> edge
            mk(220.0, 128.0), // full px 440.5, 256.5 -> sparse
            mk(50.0, 128.0),  // full px 100.5, 256.5 -> off-centre
            mk(10.0, 10.0),   // full px 20.5, 20.5   -> no points within 4 px
        ];
        let (f, _, _, depths, _, sigmas) = assign_feature_depths(&feats, &pts, &Pose::IDENTITY, &cam);
        assert_eq!(f.len(), 4);
        assert!((depths[0] - 300.0).abs() < 1e-3);
        assert_eq!(sigmas, vec![0.3, 3.0, 3.0, 3.0]);
    }
}
