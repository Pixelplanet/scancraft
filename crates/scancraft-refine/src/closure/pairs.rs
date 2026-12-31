//! Pair selection, mutual feature matching with sub-pixel patch alignment, RANSAC, joint
//! print + surface Gauss-Newton fitting, and loop acceptance checks (drift bound, rival window
//! search, free-space conflict).

use crate::closure::view::{triad_pose_d, View};
use crate::closure::ClosureSettings;
use crate::graph::Link;
use crate::math::{add_outer, cholesky_solve, mirror, Pose, M6, V6};
use crate::pair::{look, PairSettings};
use crate::Cancelled;
use glam::{DMat3, DVec2, DVec3};
use rayon::prelude::*;
use scancraft_color::features::hamming;
use scancraft_color::image_ops::align_patch;
use std::sync::atomic::{AtomicBool, Ordering};

const COS_37_DEG: f64 = 0.798_635_510_047_292_8; // cos(37 deg)

/// Direct angular distance between two views: rotation angle plus view-middle shift as an angle
/// (`57.3 * mm / distance`), degrees.
pub fn direct_deg(a: &View, b: &View) -> f64 {
    let ang = a.pose.inverse().then(&b.pose).angle_deg();
    let mid_a = a.pose.apply(a.centre);
    let mid_b = b.pose.apply(b.centre);
    let dist = (0.5 * (a.centre.length() + b.centre.length())).max(1.0);
    ang + (180.0 / std::f64::consts::PI) * mid_a.distance(mid_b) / dist
}

/// Cumulative `way` along the views: `way[j] - way[i]` is the path travelled between `i` and `j`.
pub fn way_prefix(views: &[View]) -> Vec<f64> {
    let mut w = vec![0.0f64; views.len()];
    for k in 1..views.len() {
        w[k] = w[k - 1] + direct_deg(&views[k - 1], &views[k]);
    }
    w
}

/// `count` items spread evenly over `list`, preserving order.
fn spread<T: Copy>(list: &[T], count: usize) -> Vec<T> {
    if list.len() <= count {
        return list.to_vec();
    }
    (0..count)
        .map(|k| list[k * (list.len() - 1) / (count - 1).max(1)])
        .collect()
}

/// Chooses `(turn_pairs, loop_candidates)` as `(a, b, way_deg)` in deterministic `(a, b)` order.
pub fn select_pairs(
    views: &[View],
    s: &ClosureSettings,
) -> (Vec<(usize, usize, f64)>, Vec<(usize, usize, f64)>) {
    let n = views.len();
    let way = way_prefix(views);
    let mut turn = Vec::new();
    let mut loops = Vec::new();
    for i in 0..n {
        for &d in &[1usize, 2, 4, 6] {
            let j = i + d;
            if j < n && direct_deg(&views[i], &views[j]) <= s.max_direct_deg {
                turn.push((i, j, way[j] - way[i]));
            }
        }
        for j in (i + s.loop_min_gap_views + 1)..n {
            let dir = direct_deg(&views[i], &views[j]);
            let w = way[j] - way[i];
            if dir <= s.max_direct_deg
                && w >= s.loop_min_way_deg
                && w >= s.loop_way_over_direct * dir
            {
                loops.push((i, j, w));
            }
        }
    }
    let loops = spread(&loops, s.max_loop_candidates);
    (turn, loops)
}

#[derive(Clone, Copy, Debug)]
struct Match {
    px_a: DVec2,
    px_b: DVec2,
    p_a: DVec3,
    p_b: DVec3,
    ray_a: DVec3,
    ray_b: DVec3,
    sigma_a: f64,
    sigma_b: f64,
}

/// A fitted and checked pair, ready to enter the pose graph.
#[derive(Clone, Debug)]
pub struct FittedPair {
    pub a: usize,
    pub b: usize,
    pub is_loop: bool,
    pub way_deg: f64,
    pub link: Link,
    pub total_matches: usize,
    pub inliers_6px: usize,
    pub surface_compared: usize,
    pub surface_median_mm: f64,
    pub surface_share_05: f64,
    pub diff_deg: f64,
    pub diff_mm: f64,
    pub through: f64,
    pub rival_ratio: Option<f64>,
}

/// Spatial grid over 2D pixels for fast, deterministic window matching.
struct PixelGrid {
    gx: usize,
    gy: usize,
    cell: f64,
    bins: Vec<Vec<usize>>,
}

impl PixelGrid {
    fn new(pts: &[DVec2], width: f64, height: f64, cell: f64) -> Self {
        let cell = cell.max(1.0);
        let gx = ((width / cell).ceil() as usize).max(1);
        let gy = ((height / cell).ceil() as usize).max(1);
        let mut bins = vec![Vec::new(); gx * gy];
        for (idx, p) in pts.iter().enumerate() {
            let cx = ((p.x / cell).floor() as isize).clamp(0, gx as isize - 1) as usize;
            let cy = ((p.y / cell).floor() as isize).clamp(0, gy as isize - 1) as usize;
            bins[cy * gx + cx].push(idx);
        }
        Self { gx, gy, cell, bins }
    }

    fn query(&self, p: DVec2, radius: f64, mut f: impl FnMut(usize)) {
        let r = (radius / self.cell).ceil() as isize;
        let cx = (p.x / self.cell).floor() as isize;
        let cy = (p.y / self.cell).floor() as isize;
        let x0 = (cx - r).max(0);
        let x1 = (cx + r).min(self.gx as isize - 1);
        let y0 = (cy - r).max(0);
        let y1 = (cy + r).min(self.gy as isize - 1);
        if x0 > x1 || y0 > y1 {
            return;
        }
        for y in y0..=y1 {
            let row = y as usize * self.gx;
            for x in x0..=x1 {
                for &idx in &self.bins[row + x as usize] {
                    f(idx);
                }
            }
        }
    }
}

/// Mutual best Hamming matches (`<= max_hamming`, ratio `< ratio`) within `win_px` of `pred_b[i]`.
/// When `pred_a` is given, also requires `pred_a[j]` within `win_px` of `va.px_full[i]`.
/// When `exclude_near` is given (`(pred_rel_b, excl_px)`), pairs `(i, j)` whose `vb.px_full[j]`
/// lies within `excl_px` of `pred_rel_b[i]` are ignored (used to ensure rivals are distinct).
#[allow(clippy::too_many_arguments)]
fn match_window(
    va: &View,
    vb: &View,
    pred_b: &[Option<DVec2>],
    pred_a: Option<&[Option<DVec2>]>,
    grid_b: &PixelGrid,
    grid_a: Option<&PixelGrid>,
    win_px: f64,
    max_hamming: u32,
    ratio: f64,
    exclude_near: Option<(&[Option<DVec2>], f64)>,
) -> Vec<(usize, usize)> {
    let win2 = win_px * win_px;
    let na = va.features.len();
    let nb = vb.features.len();
    let excl2 = exclude_near.map(|(_, r)| r * r);

    let allowed = |i: usize, j: usize| -> bool {
        let Some(pb) = pred_b[i] else { return false };
        if pb.distance_squared(vb.px_full[j]) > win2 {
            return false;
        }
        if let Some(pa_all) = pred_a {
            let Some(pa) = pa_all[j] else { return false };
            if pa.distance_squared(va.px_full[i]) > win2 {
                return false;
            }
        }
        if let (Some((ref_b, _)), Some(e2)) = (exclude_near, excl2) {
            if let Some(rb) = ref_b[i] {
                if rb.distance_squared(vb.px_full[j]) <= e2 {
                    return false;
                }
            }
        }
        true
    };

    // Forward: for each i in a, best & second-best j in b.
    let mut fwd: Vec<Option<(usize, u32)>> = vec![None; na];
    let mut cand_b = Vec::with_capacity(64);
    for i in 0..na {
        let Some(pb) = pred_b[i] else { continue };
        cand_b.clear();
        grid_b.query(pb, win_px, |j| {
            if allowed(i, j) {
                cand_b.push(j);
            }
        });
        if cand_b.is_empty() {
            continue;
        }
        cand_b.sort_unstable();
        let da = &va.features[i].descriptor;
        let (mut best, mut second, mut best_j) = (u32::MAX, u32::MAX, usize::MAX);
        for &j in &cand_b {
            let d = hamming(da, &vb.features[j].descriptor);
            if d < best {
                second = best;
                best = d;
                best_j = j;
            } else if d < second {
                second = d;
            }
        }
        if best <= max_hamming && (second == u32::MAX || (best as f64) < ratio * second as f64) {
            fwd[i] = Some((best_j, best));
        }
    }

    // Backward: only need to evaluate j's that were actually picked as a forward best!
    let mut need_b = vec![false; nb];
    for &(j, _) in fwd.iter().flatten() {
        need_b[j] = true;
    }

    // Build reverse lookup: if grid_a + pred_a exist, query grid_a; otherwise collect i -> j
    // candidates directly from pred_b using a grid over pred_b.
    let mut bwd: Vec<Option<usize>> = vec![None; nb];
    if let (Some(pa_all), Some(ga)) = (pred_a, grid_a) {
        let mut cand_a = Vec::with_capacity(64);
        for j in 0..nb {
            if !need_b[j] {
                continue;
            }
            let Some(pa) = pa_all[j] else { continue };
            cand_a.clear();
            ga.query(pa, win_px, |i| {
                if allowed(i, j) {
                    cand_a.push(i);
                }
            });
            if cand_a.is_empty() {
                continue;
            }
            cand_a.sort_unstable();
            let db = &vb.features[j].descriptor;
            let (mut best, mut second, mut best_i) = (u32::MAX, u32::MAX, usize::MAX);
            for &i in &cand_a {
                let d = hamming(&va.features[i].descriptor, db);
                if d < best {
                    second = best;
                    best = d;
                    best_i = i;
                } else if d < second {
                    second = d;
                }
            }
            if best <= max_hamming && (second == u32::MAX || (best as f64) < ratio * second as f64)
            {
                bwd[j] = Some(best_i);
            }
        }
    } else {
        // Build a grid over valid pred_b points (shifted windows).
        let cell = win_px.max(1.0);
        let gx = ((vb.camera.width / cell).ceil() as usize).max(1);
        let gy = ((vb.camera.height / cell).ceil() as usize).max(1);
        let mut bins = vec![Vec::new(); gx * gy];
        for (i, pb) in pred_b.iter().enumerate() {
            if let Some(p) = *pb {
                let cx = ((p.x / cell).floor() as isize).clamp(0, gx as isize - 1) as usize;
                let cy = ((p.y / cell).floor() as isize).clamp(0, gy as isize - 1) as usize;
                bins[cy * gx + cx].push(i);
            }
        }
        let mut cand_a = Vec::with_capacity(64);
        for j in 0..nb {
            if !need_b[j] {
                continue;
            }
            let p = vb.px_full[j];
            let r = (win_px / cell).ceil() as isize;
            let cx = (p.x / cell).floor() as isize;
            let cy = (p.y / cell).floor() as isize;
            let x0 = (cx - r).max(0);
            let x1 = (cx + r).min(gx as isize - 1);
            let y0 = (cy - r).max(0);
            let y1 = (cy + r).min(gy as isize - 1);
            cand_a.clear();
            for y in y0..=y1 {
                let row = y as usize * gx;
                for x in x0..=x1 {
                    for &i in &bins[row + x as usize] {
                        if allowed(i, j) {
                            cand_a.push(i);
                        }
                    }
                }
            }
            if cand_a.is_empty() {
                continue;
            }
            cand_a.sort_unstable();
            let db = &vb.features[j].descriptor;
            let (mut best, mut second, mut best_i) = (u32::MAX, u32::MAX, usize::MAX);
            for &i in &cand_a {
                let d = hamming(&va.features[i].descriptor, db);
                if d < best {
                    second = best;
                    best = d;
                    best_i = i;
                } else if d < second {
                    second = d;
                }
            }
            if best <= max_hamming && (second == u32::MAX || (best as f64) < ratio * second as f64)
            {
                bwd[j] = Some(best_i);
            }
        }
    }

    let mut out = Vec::new();
    for (i, m) in fwd.iter().enumerate() {
        if let Some((j, _)) = *m {
            if bwd[j] == Some(i) {
                out.push((i, j));
            }
        }
    }
    out
}

/// Refines mutual matches with `align_patch` and applies the still-pixel filter when the poses
/// turn by at least 3 degrees.
fn refine_and_filter_matches(
    va: &View,
    vb: &View,
    raw: &[(usize, usize)],
    rel_live_deg: f64,
    filter_still: bool,
) -> Vec<Match> {
    let check_still = filter_still && rel_live_deg >= 3.0;
    let mut out = Vec::with_capacity(raw.len());
    for &(ia, ib) in raw {
        let pos_a = va.features[ia].pos;
        let pos_b = vb.features[ib].pos;
        let (px_b, p_b, ray_b, refined, moved_px) =
            if let Some(fine_b) = align_patch(&va.smooth, pos_a, &vb.smooth, pos_b) {
                let delta_full = DVec2::new(
                    2.0 * (fine_b.x as f64 - pos_b.x as f64),
                    2.0 * (fine_b.y as f64 - pos_b.y as f64),
                );
                let px_b = vb.px_full[ib] + delta_full;
                let (p_b, ray_b) = vb.camera.unproject_sensor(px_b, vb.depths[ib]);
                let moved = 2.0 * (fine_b - pos_a).length() as f64;
                (px_b, p_b, ray_b, true, moved)
            } else {
                let moved = 2.0 * (pos_b - pos_a).length() as f64;
                (vb.px_full[ib], vb.points[ib], vb.rays[ib], false, moved)
            };
        if check_still && moved_px < if refined { 2.0 } else { 4.5 } {
            continue;
        }
        out.push(Match {
            px_a: va.px_full[ia],
            px_b,
            p_a: va.points[ia],
            p_b,
            ray_a: va.rays[ia],
            ray_b,
            sigma_a: va.sigmas[ia],
            sigma_b: vb.sigmas[ib],
        });
    }
    out
}

/// Counts bidirectional reprojection inliers within `gate_px` and truncated squared error.
fn count_inliers(va: &View, vb: &View, matches: &[Match], rel: &Pose, gate_px: f64) -> (usize, f64) {
    let g2 = gate_px * gate_px;
    let back = rel.inverse();
    let mut count = 0usize;
    let mut cost = 0.0f64;
    for m in matches {
        let e_ab2 = vb
            .camera
            .project_sensor_unbounded(rel.apply(m.p_a))
            .map_or(g2 * 2.0, |p| p.distance_squared(m.px_b));
        let e_ba2 = va
            .camera
            .project_sensor_unbounded(back.apply(m.p_b))
            .map_or(g2 * 2.0, |p| p.distance_squared(m.px_a));
        if e_ab2 <= g2 && e_ba2 <= g2 {
            count += 1;
        }
        cost += e_ab2.min(g2) + e_ba2.min(g2);
    }
    (count, cost)
}

/// Deterministic RANSAC over rigid 3D triads scored by 6 px bidirectional reprojection.
/// When `avoid_pose` is `Some((avoid, min_deg, min_mm, pivot))`, hypotheses within that tolerance
/// of `avoid` are ignored (used by the rival check).
fn ransac_pair(
    va: &View,
    vb: &View,
    matches: &[Match],
    seed_pose: Option<&Pose>,
    avoid_pose: Option<(&Pose, f64, f64, DVec3)>,
    seed: u64,
    iterations: usize,
    gate_px: f64,
) -> Option<(Pose, usize)> {
    let n = matches.len();
    if n < 3 {
        return None;
    }
    let allowed_pose = |p: &Pose| -> bool {
        let Some((avoid, min_deg, min_mm, pivot)) = avoid_pose else {
            return true;
        };
        let d = p.then(&avoid.inverse());
        let deg = d.angle_deg();
        let mm = (d.apply(pivot) - pivot).length();
        deg >= min_deg || mm >= min_mm
    };

    let mut best: Option<(Pose, usize, f64)> = None;
    let mut consider = |pose: Pose| {
        if !allowed_pose(&pose) {
            return;
        }
        let (cnt, cost) = count_inliers(va, vb, matches, &pose, gate_px);
        let better = match best {
            None => true,
            Some((_, bcnt, bcost)) => cnt > bcnt || (cnt == bcnt && cost < bcost),
        };
        if better {
            best = Some((pose, cnt, cost));
        }
    };

    if let Some(&sp) = seed_pose {
        consider(sp);
    }

    let mut state = (seed ^ 0x9e37_79b9_7f4a_7c15) | 1;
    let mut rnd = |lim: usize| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state % lim as u64) as usize
    };

    for _ in 0..iterations {
        let i0 = rnd(n);
        let i1 = rnd(n);
        let i2 = rnd(n);
        if i0 == i1 || i1 == i2 || i0 == i2 {
            continue;
        }
        let (a0, a1, a2) = (matches[i0].p_a, matches[i1].p_a, matches[i2].p_a);
        if (a1 - a0).cross(a2 - a0).length() < 25.0 {
            continue;
        }
        let (b0, b1, b2) = (matches[i0].p_b, matches[i1].p_b, matches[i2].p_b);
        // Fast rigid-length consistency filter before triad solve.
        if (a1.distance(a0) - b1.distance(b0)).abs() > 6.0
            || (a2.distance(a0) - b2.distance(b0)).abs() > 6.0
            || (a2.distance(a1) - b2.distance(b1)).abs() > 6.0
        {
            continue;
        }
        if let Some(pose) = triad_pose_d([a0, a1, a2], [b0, b1, b2]) {
            consider(pose);
        }
    }

    best.map(|(p, c, _)| (p, c))
}

/// Returns true when raw sensor point `(p_raw, n_raw)` lies within 0.5 mm of `other.frame` with
/// no motion applied although `rel_other` moves `p_pic` by more than 2 mm.
fn is_still_against(
    p_raw: glam::Vec3,
    n_raw: glam::Vec3,
    p_pic: DVec3,
    other: &View,
    rel_other: &Pose,
) -> bool {
    if rel_other.apply(p_pic).distance(p_pic) <= 2.0 {
        return false;
    }
    let Some((_, j)) = other.frame.near.nearest(p_raw, 3.0) else {
        return false;
    };
    let m_raw = other.frame.normals[j];
    if (n_raw.dot(m_raw) as f64) < COS_37_DEG {
        return false;
    }
    let mean = (n_raw.as_dvec3() + m_raw.as_dvec3()).normalize();
    mean.dot(p_raw.as_dvec3() - other.frame.points[j].as_dvec3())
        .abs()
        <= 0.5
}

/// Samples up to `want` surface points from `v.frame`, transformed into `v`'s picture sensor
/// frame, leaving out points that lie within 0.5 mm of `other.frame` (or `v`'s turning neighbour
/// when `rel_live_for_this` is nearly zero, e.g. a 360-deg loop) with no motion applied although
/// the poses move them by more than 2 mm (still desk / walls).
fn sample_surface(
    views: &[View],
    v_idx: usize,
    other: &View,
    rel_live_for_this: &Pose,
    want: usize,
    filter_still: bool,
) -> Vec<(DVec3, DVec3)> {
    let v = &views[v_idx];
    let n = v.frame.points.len();
    if n == 0 {
        return Vec::new();
    }
    let turn_nb = v.turn_neighbour.map(|ni| {
        let nb = &views[ni];
        (nb, nb.pose.inverse().then(&v.pose))
    });
    let step = n.div_ceil(want.max(1)).max(1);
    let mut out = Vec::with_capacity(n / step + 1);
    for i in (0..n).step_by(step) {
        let p_raw = v.frame.points[i];
        let n_raw = v.frame.normals[i];
        let p_pic = v.frame_to_pic.apply(p_raw.as_dvec3());
        let n_pic = v.frame_to_pic.q * n_raw.as_dvec3();
        if filter_still {
            if is_still_against(p_raw, n_raw, p_pic, other, rel_live_for_this) {
                continue;
            }
            if let Some((nb, ref rel_nb)) = turn_nb {
                if is_still_against(p_raw, n_raw, p_pic, nb, rel_nb) {
                    continue;
                }
            }
        }
        out.push((p_pic, n_pic));
    }
    out
}

/// Evaluates the normal equations `(H, g)` of the joint print + surface objective at `rel` about
/// `pivot` in `b`'s frame for one gate `gate_px`.
#[allow(clippy::too_many_arguments)]
fn joint_normal_equations(
    va: &View,
    vb: &View,
    matches: &[Match],
    surf_a: &[(DVec3, DVec3)],
    surf_b: &[(DVec3, DVec3)],
    rel: &Pose,
    pivot: DVec3,
    gate_px: f64,
    use_surface: bool,
) -> (M6, V6, usize, usize) {
    let mut h: M6 = [[0.0; 6]; 6];
    let mut g_rhs: V6 = [0.0; 6];
    let mut print_used = 0usize;
    let mut surf_used = 0usize;

    let back = rel.inverse();
    let r_rel_t = DMat3::from_quat(rel.q.conjugate());
    let gate2 = gate_px * gate_px;
    const S2: f64 = 0.7 * 0.7;

    let add_print_obs = |h: &mut M6,
                         g_rhs: &mut V6,
                         r: DVec2,
                         g_ray: DVec2,
                         j_x: &[[f64; 6]; 2]| {
        let gg = g_ray.length_squared();
        let rg = r.dot(g_ray);
        let denom = S2 + gg;
        let chi2 = ((r.length_squared() - rg * rg / denom) / S2).max(0.0);
        let w = 0.5 / (1.0 + chi2 / 9.0).powi(2);
        // Sigma^-1 = (1/S2) * (I - g g^T / (S2 + g.g))
        let s00 = (1.0 - g_ray.x * g_ray.x / denom) / S2;
        let s01 = (-g_ray.x * g_ray.y / denom) / S2;
        let s11 = (1.0 - g_ray.y * g_ray.y / denom) / S2;
        let sr0 = s00 * r.x + s01 * r.y;
        let sr1 = s01 * r.x + s11 * r.y;
        for a in 0..6 {
            let ja0 = j_x[0][a];
            let ja1 = j_x[1][a];
            g_rhs[a] += w * (ja0 * sr0 + ja1 * sr1);
            let sja0 = s00 * ja0 + s01 * ja1;
            let sja1 = s01 * ja0 + s11 * ja1;
            for b in a..6 {
                h[a][b] += w * (sja0 * j_x[0][b] + sja1 * j_x[1][b]);
            }
        }
    };

    // Print term: both ways, half weight each.
    // a -> b
    let rot_b = vb.camera.rot_s2c;
    // b -> a: J_b_frame = -(J_proj * rot_s2c_a * R_rel^T)
    let rot_a_back = va.camera.rot_s2c * r_rel_t;

    for m in matches {
        // Direction a -> b
        let p_in_b = rel.apply(m.p_a);
        let c_b = vb.camera.sensor_to_color(p_in_b);
        if let Some((u_hat, j_proj)) = vb.camera.project_color_with_jac(c_b) {
            let r = u_hat - m.px_b;
            if r.length_squared() <= gate2 {
                let ray_c = vb.camera.sensor_to_color_dir(rel.q * m.ray_a) * m.sigma_a;
                let g_ray = DVec2::new(
                    j_proj[0][0] * ray_c.x + j_proj[0][1] * ray_c.y + j_proj[0][2] * ray_c.z,
                    j_proj[1][0] * ray_c.x + j_proj[1][1] * ray_c.y + j_proj[1][2] * ray_c.z,
                );
                // J_sens = j_proj (2x3) * rot_b (3x3)
                let js = mat2x3_mul_3x3(&j_proj, &rot_b);
                let dp = p_in_b - pivot;
                let j_x = sensor_jac_to_pose(&js, dp, 1.0);
                add_print_obs(&mut h, &mut g_rhs, r, g_ray, &j_x);
                print_used += 1;
            }
        }

        // Direction b -> a
        let q_in_a = back.apply(m.p_b);
        let c_a = va.camera.sensor_to_color(q_in_a);
        if let Some((u_hat, j_proj)) = va.camera.project_color_with_jac(c_a) {
            let r = u_hat - m.px_a;
            if r.length_squared() <= gate2 {
                let ray_c = va.camera.sensor_to_color_dir(rel.q.conjugate() * m.ray_b) * m.sigma_b;
                let g_ray = DVec2::new(
                    j_proj[0][0] * ray_c.x + j_proj[0][1] * ray_c.y + j_proj[0][2] * ray_c.z,
                    j_proj[1][0] * ray_c.x + j_proj[1][1] * ray_c.y + j_proj[1][2] * ray_c.z,
                );
                let js = mat2x3_mul_3x3(&j_proj, &rot_a_back);
                let dp = m.p_b - pivot;
                let j_x = sensor_jac_to_pose(&js, dp, -1.0);
                add_print_obs(&mut h, &mut g_rhs, r, g_ray, &j_x);
                print_used += 1;
            }
        }
    }

    // Surface term: both ways, half weight each.
    if use_surface {
        let reach = (if gate_px >= 20.0 {
            5.0
        } else {
            (gate_px / 4.0).max(1.0)
        }) as f32;
        let inv_s2 = 1.0 / (0.3 * 0.3);
        let b_pic_to_frame = vb.frame_to_pic.inverse();
        let a_pic_to_frame = va.frame_to_pic.inverse();

        // a -> b
        let mut rows_ab: Vec<(DVec3, DVec3, f64)> = Vec::with_capacity(surf_a.len());
        for &(p_a, n_a) in surf_a {
            let p_in_b = rel.apply(p_a);
            let p_in_fb = b_pic_to_frame.apply(p_in_b);
            let Some((_, j)) = vb.frame.near.nearest(p_in_fb.as_vec3(), reach) else {
                continue;
            };
            let q_b = vb.frame_to_pic.apply(vb.frame.points[j].as_dvec3());
            let n_b = vb.frame_to_pic.q * vb.frame.normals[j].as_dvec3();
            let n_a_b = rel.q * n_a;
            if n_a_b.dot(n_b) < COS_37_DEG {
                continue;
            }
            let n = (n_a_b + n_b).normalize();
            let r = n.dot(p_in_b - q_b);
            rows_ab.push(((p_in_b + q_b) * 0.5, n, r));
        }
        let used_ab = rows_ab.len();
        if used_ab > 0 {
            let scale = 0.5 * inv_s2 * (100.0 / used_ab as f64).min(1.0);
            for (mid, n, r) in rows_ab {
                let w = scale / (1.0 + (r / 0.9).powi(2)).powi(2);
                let c = (mid - pivot).cross(n);
                let j = [c.x, c.y, c.z, n.x, n.y, n.z];
                add_outer(&mut h, &j, w);
                for k in 0..6 {
                    g_rhs[k] += w * j[k] * r;
                }
            }
            surf_used += used_ab;
        }

        // b -> a
        let mut rows_ba: Vec<(DVec3, DVec3, f64)> = Vec::with_capacity(surf_b.len());
        for &(q_b, n_b) in surf_b {
            let q_in_a = back.apply(q_b);
            let q_in_fa = a_pic_to_frame.apply(q_in_a);
            let Some((_, i)) = va.frame.near.nearest(q_in_fa.as_vec3(), reach) else {
                continue;
            };
            let p_a = va.frame_to_pic.apply(va.frame.points[i].as_dvec3());
            let n_a = va.frame_to_pic.q * va.frame.normals[i].as_dvec3();
            let p_in_b = rel.apply(p_a);
            let n_a_b = rel.q * n_a;
            if n_a_b.dot(n_b) < COS_37_DEG {
                continue;
            }
            let n = (n_a_b + n_b).normalize();
            let r = n.dot(p_in_b - q_b);
            rows_ba.push(((p_in_b + q_b) * 0.5, n, r));
        }
        let used_ba = rows_ba.len();
        if used_ba > 0 {
            let scale = 0.5 * inv_s2 * (100.0 / used_ba as f64).min(1.0);
            for (mid, n, r) in rows_ba {
                let w = scale / (1.0 + (r / 0.9).powi(2)).powi(2);
                let c = (mid - pivot).cross(n);
                let j = [c.x, c.y, c.z, n.x, n.y, n.z];
                add_outer(&mut h, &j, w);
                for k in 0..6 {
                    g_rhs[k] += w * j[k] * r;
                }
            }
            surf_used += used_ba;
        }
    }

    mirror(&mut h);
    (h, g_rhs, print_used, surf_used)
}

#[inline]
fn mat2x3_mul_3x3(a: &[[f64; 3]; 2], b: &DMat3) -> [[f64; 3]; 2] {
    let cols = [b.x_axis, b.y_axis, b.z_axis];
    std::array::from_fn(|r| {
        std::array::from_fn(|c| a[r][0] * cols[c].x + a[r][1] * cols[c].y + a[r][2] * cols[c].z)
    })
}

/// Converts a `2 x 3` derivative w.r.t. a point `P` in `b`'s frame into a `2 x 6` derivative
/// w.r.t. `[w, v]` about `pivot` in `b`'s frame: `dP/dw_k = sign * (e_k x dp)`, `dP/dv_k = sign * e_k`.
#[inline]
fn sensor_jac_to_pose(js: &[[f64; 3]; 2], dp: DVec3, sign: f64) -> [[f64; 6]; 2] {
    // e_0 x dp = (0, -dp.z, dp.y)
    // e_1 x dp = (dp.z, 0, -dp.x)
    // e_2 x dp = (-dp.y, dp.x, 0)
    let w0 = DVec3::new(0.0, -dp.z, dp.y) * sign;
    let w1 = DVec3::new(dp.z, 0.0, -dp.x) * sign;
    let w2 = DVec3::new(-dp.y, dp.x, 0.0) * sign;
    std::array::from_fn(|r| {
        let j = DVec3::new(js[r][0], js[r][1], js[r][2]);
        [
            j.dot(w0),
            j.dot(w1),
            j.dot(w2),
            js[r][0] * sign,
            js[r][1] * sign,
            js[r][2] * sign,
        ]
    })
}

/// Measures the bidirectional point-to-plane surface gap at `rel` over all non-still sampled
/// points that find a nearest partner within 5 mm with normal within 37 deg (matching Step 4's
/// coarse surface radius; free-space occlusion is checked separately by `pair::look`).
/// Returns `(compared, median_mm, share_within_05)`.
fn measure_surface_gap(
    va: &View,
    vb: &View,
    surf_a: &[(DVec3, DVec3)],
    surf_b: &[(DVec3, DVec3)],
    rel: &Pose,
) -> (usize, f64, f64) {
    const REACH: f32 = 5.0;
    let back = rel.inverse();
    let b_pic_to_frame = vb.frame_to_pic.inverse();
    let a_pic_to_frame = va.frame_to_pic.inverse();
    let mut gaps = Vec::with_capacity(surf_a.len() + surf_b.len());

    for &(p_a, n_a) in surf_a {
        let p_in_b = rel.apply(p_a);
        let n_a_b = rel.q * n_a;
        let p_in_fb = b_pic_to_frame.apply(p_in_b).as_vec3();
        let Some((_, j)) = vb.frame.near.nearest(p_in_fb, REACH) else {
            continue;
        };
        let n_b = vb.frame_to_pic.q * vb.frame.normals[j].as_dvec3();
        if n_a_b.dot(n_b) < COS_37_DEG {
            continue;
        }
        let q_b = vb.frame_to_pic.apply(vb.frame.points[j].as_dvec3());
        let n = (n_a_b + n_b).normalize();
        gaps.push(n.dot(p_in_b - q_b).abs());
    }

    for &(q_b, n_b) in surf_b {
        let q_in_a = back.apply(q_b);
        let q_in_fa = a_pic_to_frame.apply(q_in_a).as_vec3();
        let Some((_, i)) = va.frame.near.nearest(q_in_fa, REACH) else {
            continue;
        };
        let n_a = va.frame_to_pic.q * va.frame.normals[i].as_dvec3();
        let n_a_b = rel.q * n_a;
        if n_a_b.dot(n_b) < COS_37_DEG {
            continue;
        }
        let p_a = va.frame_to_pic.apply(va.frame.points[i].as_dvec3());
        let p_in_b = rel.apply(p_a);
        let n = (n_a_b + n_b).normalize();
        gaps.push(n.dot(p_in_b - q_b).abs());
    }

    if gaps.is_empty() {
        return (0, f64::INFINITY, 0.0);
    }
    gaps.sort_by(f64::total_cmp);
    let median = gaps[gaps.len() / 2];
    let within_05 = gaps.iter().filter(|&&g| g <= 0.5).count();
    (gaps.len(), median, within_05 as f64 / gaps.len() as f64)
}

fn picture_matches(
    va: &View,
    vb: &View,
    rel_live: Pose,
    win_px: f64,
    s: &ClosureSettings,
) -> Vec<Match> {
    let rel_live_deg = rel_live.angle_deg();
    let pred_b: Vec<Option<DVec2>> = va
        .points
        .iter()
        .map(|&p| vb.camera.project_sensor_unbounded(rel_live.apply(p)))
        .collect();
    let back_live = rel_live.inverse();
    let pred_a: Vec<Option<DVec2>> = vb
        .points
        .iter()
        .map(|&p| va.camera.project_sensor_unbounded(back_live.apply(p)))
        .collect();
    let grid_b = PixelGrid::new(&vb.px_full, vb.camera.width, vb.camera.height, win_px);
    let grid_a = PixelGrid::new(&va.px_full, va.camera.width, va.camera.height, win_px);

    let raw = match_window(
        va,
        vb,
        &pred_b,
        Some(&pred_a),
        &grid_b,
        Some(&grid_a),
        win_px,
        s.max_hamming,
        s.match_ratio,
        None,
    );
    refine_and_filter_matches(va, vb, &raw, rel_live_deg, s.filter_still_pixels)
}

pub(super) fn picture_errors(
    va: &View,
    vb: &View,
    proposed: &[scancraft_core::Transform],
    s: &ClosureSettings,
) -> Option<[f64; 4]> {
    let rel = vb.pose.inverse().then(&va.pose);
    let matches = picture_matches(va, vb, rel, 60., s);
    if matches.len() < 8 {
        return None;
    }
    let calc = |x: Pose, y: Pose| {
        let mut e: Vec<_> = matches
            .iter()
            .map(|m| x.apply(m.p_a).distance(y.apply(m.p_b)))
            .collect();
        let k = e.len() / 2;
        *e.select_nth_unstable_by(k, f64::total_cmp).1
    };
    let before = calc(va.pose, vb.pose);
    if !before.is_finite() || before >= 8. {
        return None;
    }
    let pose = |v: &View| Pose::of(&proposed[v.stored_idx]).then(&v.frame_to_pic.inverse());
    let sa = pose(va);
    let sb = pose(vb);
    Some([before, calc(sa, sb), calc(sa, vb.pose), calc(va.pose, sb)])
}

/// Fits and validates one pair `(a, b)` starting from the live relative pose (or an explicit
/// `override_start` for unit tests of pairs started far off).
pub fn fit_pair_from(
    views: &[View],
    a: usize,
    b: usize,
    is_loop: bool,
    way_deg: f64,
    override_start: Option<Pose>,
    s: &ClosureSettings,
) -> Option<FittedPair> {
    fit_or_tell(views, a, b, is_loop, way_deg, override_start, s).ok()
}

/// [`fit_pair_from`], which on refusal tells the angle of a return that matched but lies
/// further off than the drift bound allows.
fn fit_or_tell(
    views: &[View],
    a: usize,
    b: usize,
    is_loop: bool,
    way_deg: f64,
    override_start: Option<Pose>,
    s: &ClosureSettings,
) -> Result<FittedPair, Option<f64>> {
    let (va, vb) = (&views[a], &views[b]);
    let rel_live = override_start.unwrap_or_else(|| vb.pose.inverse().then(&va.pose));
    let win_px = if is_loop {
        s.loop_window_px
    } else {
        s.turn_window_px
    };
    let min_matches = if is_loop {
        s.min_loop_matches
    } else {
        s.min_turn_matches
    };

    let matches = picture_matches(va, vb, rel_live, win_px, s);
    let total_matches = matches.len();
    if total_matches < min_matches {
        return Err(None);
    }

    let seed = ((a as u64).wrapping_mul(0x517cc1b727220a95))
        ^ ((b as u64).wrapping_mul(0x94d049bb133111eb))
        ^ (total_matches as u64);
    let (start_rel, ransac_inliers) = ransac_pair(
        va,
        vb,
        &matches,
        Some(&rel_live),
        None,
        seed,
        s.ransac_iterations,
        6.0,
    )
    .ok_or(None)?;
    if ransac_inliers < min_matches {
        return Err(None);
    }

    // Surface samples in picture sensor frame (still desk/walls filtered out).
    let surf_a = sample_surface(views, a, vb, &rel_live, s.surface_points, s.filter_still_surface);
    let surf_b = sample_surface(views, b, va, &rel_live.inverse(), s.surface_points, s.filter_still_surface);

    // Pivot: mean of matched points in b's frame (fallback to vb.centre).
    let mut pivot = DVec3::ZERO;
    let mut piv_n = 0usize;
    for m in &matches {
        if let Some(u) = vb.camera.project_sensor_unbounded(start_rel.apply(m.p_a)) {
            if u.distance(m.px_b) <= 6.0 {
                pivot += m.p_b;
                piv_n += 1;
            }
        }
    }
    let pivot = if piv_n > 0 {
        pivot / piv_n as f64
    } else {
        vb.centre
    };

    // Joint print + surface Gauss-Newton over shrinking gates.
    let mut rel = start_rel;
    const GATES: [f64; 6] = [30.0, 15.0, 8.0, 5.0, 4.0, 4.0];
    for (gi, &gate) in GATES.iter().enumerate() {
        let iters = if gi + 1 == GATES.len() { 6 } else { 4 };
        for _ in 0..iters {
            let (mut h, mut g_rhs, p_used, s_used) = joint_normal_equations(
                va,
                vb,
                &matches,
                &surf_a,
                &surf_b,
                &rel,
                pivot,
                gate,
                s.use_surface,
            );
            if p_used == 0 && s_used == 0 {
                return Err(None);
            }
            // Small LM damping on step only.
            let mut flat = [0.0f64; 36];
            for r in 0..6 {
                for c in 0..=r {
                    flat[r * 6 + c] = h[r][c];
                }
                flat[r * 6 + r] =
                    h[r][r] * (1.0 + 1e-6) + if r < 3 { 1e-2 } else { 1e-5 };
            }
            let mut step: [f64; 6] = std::array::from_fn(|k| -g_rhs[k]);
            if !cholesky_solve(&mut flat, &mut step, 6) {
                // Retry with heavier damping.
                for r in 0..6 {
                    for c in 0..=r {
                        flat[r * 6 + c] = h[r][c];
                    }
                    flat[r * 6 + r] = h[r][r] * 1.01 + if r < 3 { 10.0 } else { 1e-2 };
                }
                step = std::array::from_fn(|k| -g_rhs[k]);
                if !cholesky_solve(&mut flat, &mut step, 6) {
                    break;
                }
            }
            // Clamp huge single-step jumps.
            let rot_norm = DVec3::new(step[0], step[1], step[2]).length();
            let tr_norm = DVec3::new(step[3], step[4], step[5]).length();
            let scale = (0.3 / rot_norm.max(1e-12)).min(30.0 / tr_norm.max(1e-12)).min(1.0);
            if scale < 1.0 {
                for v in &mut step {
                    *v *= scale;
                }
            }
            rel = Pose::small(&step, pivot).then(&rel);
            let _ = &mut h;
            let _ = &mut g_rhs;
            if rot_norm * vb.rms_radius < 1e-3 && tr_norm < 1e-3 {
                break;
            }
        }
    }

    // Final un-damped normal equations for Link::info.
    let (info, _, p_used, _) = joint_normal_equations(
        va,
        vb,
        &matches,
        &surf_a,
        &surf_b,
        &rel,
        pivot,
        GATES[GATES.len() - 1],
        s.use_surface,
    );
    if p_used == 0 {
        return Err(None);
    }

    // Step 5: acceptance checks.
    let (inliers_6px, _) = count_inliers(va, vb, &matches, &rel, 6.0);
    if inliers_6px < min_matches || inliers_6px * 2 < total_matches {
        return Err(None);
    }

    let (surface_compared, surface_median_mm, surface_share_05) =
        measure_surface_gap(va, vb, &surf_a, &surf_b, &rel);
    if s.check_surface_gap {
        if surface_compared < 30
            || surface_median_mm > s.max_surface_median_mm
            || surface_share_05 < s.min_surface_share_05
        {
            return Err(None);
        }
    }

    // Drift bound about the middle of the part (vb.centre).
    let diff = rel.then(&rel_live.inverse());
    let diff_deg = diff.angle_deg();
    let diff_mm = (diff.apply(vb.centre) - vb.centre).length();
    if is_loop && s.check_drift_bound {
        let a_deg = (3.0 + 0.02 * way_deg).min(15.0);
        let a_mm = 5.0 + a_deg.to_radians() * vb.rms_radius;
        if diff_deg > a_deg || diff_mm > a_mm {
            return Err((diff_deg > a_deg).then_some(diff_deg));
        }
    }

    // Free-space conflict via `pair::look` in stored-frame coordinates.
    let rel_frames = vb.frame_to_pic.inverse().then(&rel).then(&va.frame_to_pic);
    let (lk, _) = look(&va.frame, &vb.frame, &rel_frames, &PairSettings::default());
    let through = lk.conflict();

    let link = Link {
        a,
        b,
        rel,
        pivot,
        lever: vb.rms_radius,
        info,
        loose_info: info,
        weakest_share: 0.1,
        firm: false,
    };

    Ok(FittedPair {
        a,
        b,
        is_loop,
        way_deg,
        link,
        total_matches,
        inliers_6px,
        surface_compared,
        surface_median_mm,
        surface_share_05,
        diff_deg,
        diff_mm,
        through,
        rival_ratio: None,
    })
}

/// Rival check for one loop:
/// 1) Moves the search window in `(a, b)` by 45, 90 and 150 px in 8 directions (catches small-to-
///    medium in-view repeats).
/// 2) Checks up to 12 other views `c` far in pose from both `a` and `b` (`direct >= 35 deg`) near
///    identity (catches large-step rotational repeats such as 45/60/90/180 deg on round/symmetric
///    parts even when directional lighting breaks within-view descriptor matching).
/// Returns `best_rival_inliers / pair.inliers_6px`. A ratio above `s.max_rival_ratio` (0.6)
/// indicates a rival match.
fn rival_ratio_for(views: &[View], pair: &FittedPair, s: &ClosureSettings) -> f64 {
    let (va, vb) = (&views[pair.a], &views[pair.b]);
    let rel = pair.link.rel;
    let rel_live_deg = vb.pose.inverse().then(&va.pose).angle_deg();
    let pred_rel_b: Vec<Option<DVec2>> = va
        .points
        .iter()
        .map(|&p| vb.camera.project_sensor_unbounded(rel.apply(p)))
        .collect();
    let win_px = 45.0;
    let grid_b = PixelGrid::new(&vb.px_full, vb.camera.width, vb.camera.height, win_px);

    const SQRT2_INV: f64 = std::f64::consts::FRAC_1_SQRT_2;
    const DIRS: [(f64, f64); 8] = [
        (1.0, 0.0),
        (SQRT2_INV, SQRT2_INV),
        (0.0, 1.0),
        (-SQRT2_INV, SQRT2_INV),
        (-1.0, 0.0),
        (-SQRT2_INV, -SQRT2_INV),
        (0.0, -1.0),
        (SQRT2_INV, -SQRT2_INV),
    ];
    const RADII: [f64; 3] = [45.0, 90.0, 150.0];

    let mut best_rival = 0usize;
    let mut shifted = vec![None; pred_rel_b.len()];
    for (ri, &rad) in RADII.iter().enumerate() {
        for (di, &(dx, dy)) in DIRS.iter().enumerate() {
            let shift = DVec2::new(dx * rad, dy * rad);
            for (dst, &src) in shifted.iter_mut().zip(&pred_rel_b) {
                *dst = src.map(|p| p + shift);
            }
            let raw = match_window(
                va,
                vb,
                &shifted,
                None,
                &grid_b,
                None,
                win_px,
                s.max_hamming,
                s.match_ratio,
                Some((&pred_rel_b, 8.0)),
            );
            if raw.len() <= best_rival {
                continue;
            }
            let matches =
                refine_and_filter_matches(va, vb, &raw, rel_live_deg, s.filter_still_pixels);
            if matches.len() <= best_rival {
                continue;
            }
            let seed = ((pair.a as u64) << 24)
                ^ ((pair.b as u64) << 12)
                ^ ((ri as u64) << 4)
                ^ (di as u64);
            if let Some((_, cnt)) = ransac_pair(
                va,
                vb,
                &matches,
                None,
                Some((&rel, 2.0, 3.0, vb.centre)),
                seed,
                180,
                6.0,
            ) {
                best_rival = best_rival.max(cnt);
            }
        }
    }

    // Cross-view rival check: does `a` look just as much like a far-away view `c` (direct >= 35 deg
    // from both `a` and `b`)? Uses a 60 px window around identity (same viewing angle / lighting).
    let far_views: Vec<usize> = (0..views.len())
        .filter(|&c| {
            c != pair.a
                && c != pair.b
                && direct_deg(va, &views[c]) >= 35.0
                && direct_deg(vb, &views[c]) >= 35.0
        })
        .collect();
    let far_sample = spread(&far_views, 24);
    if !far_sample.is_empty() {
        let win_far = 60.0;
        let pred_a_id: Vec<Option<DVec2>> = va.px_full.iter().copied().map(Some).collect();
        for &c in &far_sample {
            let vc = &views[c];
            let grid_c = PixelGrid::new(&vc.px_full, vc.camera.width, vc.camera.height, win_far);
            let raw = match_window(
                va,
                vc,
                &pred_a_id,
                None,
                &grid_c,
                None,
                win_far,
                s.max_hamming,
                s.match_ratio,
                None,
            );
            if raw.len() <= best_rival {
                continue;
            }
            // Static background was already stripped per view; a rotational repeat matches at
            // ~0 px image shift with identical viewing geometry and lighting.
            let matches = refine_and_filter_matches(va, vc, &raw, 0.0, false);
            if matches.len() <= best_rival {
                continue;
            }
            let seed = ((pair.a as u64) << 24) ^ ((c as u64) << 8) ^ 0xA5A5;
            if let Some((_, cnt)) = ransac_pair(
                va,
                vc,
                &matches,
                Some(&Pose::IDENTITY),
                None,
                seed,
                180,
                6.0,
            ) {
                best_rival = best_rival.max(cnt);
            }
        }
    }

    best_rival as f64 / pair.inliers_6px.max(1) as f64
}

/// Fits all turn pairs and loop candidates in parallel (deterministic order), then filters loops
/// by neighbour free-space conflict and the rival window test (on at most 60 loops).
pub fn fit_all_pairs(
    views: &[View],
    turn_cands: &[(usize, usize, f64)],
    loop_cands: &[(usize, usize, f64)],
    s: &ClosureSettings,
    cancel: &AtomicBool,
) -> Result<(Vec<FittedPair>, Vec<FittedPair>, f64), Cancelled> {
    let (turn, loops, usual_through, _) =
        fit_pairs_and_far(views, turn_cands, loop_cands, s, cancel)?;
    Ok((turn, loops, usual_through))
}

/// Turn pairs, loops, the usual free-space conflict, and the returns' angles beyond the bound.
type Fitted = (Vec<FittedPair>, Vec<FittedPair>, f64, Vec<f64>);

/// [`fit_all_pairs`], also with the angle (deg) of every return the drift bound refused.
pub(super) fn fit_pairs_and_far(
    views: &[View],
    turn_cands: &[(usize, usize, f64)],
    loop_cands: &[(usize, usize, f64)],
    s: &ClosureSettings,
    cancel: &AtomicBool,
) -> Result<Fitted, Cancelled> {
    let turn_res: Vec<Result<Option<FittedPair>, Cancelled>> = turn_cands
        .par_iter()
        .map(|&(a, b, way)| {
            if cancel.load(Ordering::Relaxed) {
                return Err(Cancelled);
            }
            Ok(fit_pair_from(views, a, b, false, way, None, s))
        })
        .collect();
    let mut turn_pairs = Vec::new();
    for item in turn_res {
        if let Some(p) = item? {
            turn_pairs.push(p);
        }
    }

    // Baseline neighbour free-space conflict (80th percentile over kept turn pairs, capped at 0.02).
    let mut neigh_through: Vec<f64> = turn_pairs.iter().map(|p| p.through).collect();
    neigh_through.sort_by(f64::total_cmp);
    let usual_through = if neigh_through.is_empty() {
        0.0
    } else {
        neigh_through[(neigh_through.len() as f64 * 0.8) as usize % neigh_through.len()].min(0.02)
    };
    let max_through = (2.0 * usual_through).max(s.min_through_limit);

    let loop_res: Vec<Result<Result<FittedPair, Option<f64>>, Cancelled>> = loop_cands
        .par_iter()
        .map(|&(a, b, way)| {
            if cancel.load(Ordering::Relaxed) {
                return Err(Cancelled);
            }
            let p = fit_or_tell(views, a, b, true, way, None, s);
            Ok(p.and_then(|p| {
                if s.check_free_space && p.through > max_through {
                    Err(None)
                } else {
                    Ok(p)
                }
            }))
        })
        .collect();
    let mut loops = Vec::new();
    let mut too_far = Vec::new();
    for item in loop_res {
        match item? {
            Ok(p) => loops.push(p),
            Err(deg) => too_far.extend(deg),
        }
    }

    // Rival check on at most `max_rival_checks` (60) loops: those with the fewest matches and
    // one in five of the others. If any sampled loop is rejected as a rival, check all remaining
    // loops as well so unchecked rivals cannot leak through.
    if s.check_rival && !loops.is_empty() {
        let mut check_mask = vec![false; loops.len()];
        if loops.len() <= s.max_rival_checks {
            check_mask.fill(true);
        } else {
            let mut checked = 0usize;
            for i in (0..loops.len()).step_by(5) {
                if checked < s.max_rival_checks {
                    check_mask[i] = true;
                    checked += 1;
                }
            }
            let mut by_matches: Vec<usize> = (0..loops.len()).collect();
            by_matches.sort_by_key(|&i| (loops[i].inliers_6px, i));
            for i in by_matches {
                if checked >= s.max_rival_checks {
                    break;
                }
                if !check_mask[i] {
                    check_mask[i] = true;
                    checked += 1;
                }
            }
        }
        let mut ratios: Vec<Option<f64>> = (0..loops.len())
            .into_par_iter()
            .map(|i| {
                if cancel.load(Ordering::Relaxed) {
                    return Err(Cancelled);
                }
                if !check_mask[i] {
                    return Ok(None);
                }
                Ok(Some(rival_ratio_for(views, &loops[i], s)))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let any_rival = ratios
            .iter()
            .any(|r| r.is_some_and(|x| x > s.max_rival_ratio));
        if any_rival && loops.len() > s.max_rival_checks {
            let rest: Vec<Option<f64>> = (0..loops.len())
                .into_par_iter()
                .map(|i| {
                    if cancel.load(Ordering::Relaxed) {
                        return Err(Cancelled);
                    }
                    if check_mask[i] {
                        return Ok(None);
                    }
                    Ok(Some(rival_ratio_for(views, &loops[i], s)))
                })
                .collect::<Result<Vec<_>, _>>()?;
            for (dst, src) in ratios.iter_mut().zip(rest) {
                if src.is_some() {
                    *dst = src;
                }
            }
        }
        let mut kept_loops = Vec::with_capacity(loops.len());
        for (mut lp, ratio) in loops.into_iter().zip(ratios) {
            lp.rival_ratio = ratio;
            if ratio.is_none_or(|x| x <= s.max_rival_ratio) {
                kept_loops.push(lp);
            }
        }
        loops = kept_loops;
    }

    Ok((turn_pairs, loops, usual_through, too_far))
}
