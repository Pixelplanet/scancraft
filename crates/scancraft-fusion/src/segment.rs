//! Geometric object isolation: splits a scan into the object, the support it stands on (table,
//! turntable disc) and everything else (background, walls, clutter, marker blocks, detached
//! fragments).
//!
//! 1. Support plane: RANSAC on a voxel subsample. With an `up` hint only planes facing up count;
//!    without one the largest plane. The normal points to the object side.
//! 2. Points within `plane_band_mm` of the plane are support, points further below are other.
//! 3. The points above are split into connected components on a voxel grid.
//! 4. The object is the largest component that is not plane-like, or the components holding
//!    positive seeds. Components holding negative seeds are never object. Components within about
//!    `join_gap_mm` of the object join it; anything further away is a detached fragment.
//! 5. Band points where the object reaches down to the plane go back to the object (the lowest
//!    rows of its walls), and so do band points facing down under it (its base, seen in a merged
//!    or flipped scan). Table seen under an overhang stays support.
//! 6. A support plane extends beyond the object and has (almost) nothing below it. If hardly any
//!    band points lie outside the object's silhouette, or many points lie below the plane, the
//!    plane is a face of the object (for example an already isolated scan): steps 3 to 5 run
//!    again without a plane.

use crate::cluster::{cell_components, principal_axes, principal_spread, usable, voxel_key};
use crate::plane::{fit_plane_lsq, ransac_plane, refine_plane, NormalOrientation, Plane, PlaneSearch};
use glam::{Vec2, Vec3};
use scancraft_core::PointCloud;
use std::collections::{HashMap, HashSet};

/// What a point belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SegmentLabel {
    Object,
    /// On the support plane (table, turntable).
    Support,
    /// Background, clutter, below the support, detached fragments.
    Other,
}

/// The plane the object stands on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SupportPlane {
    /// A point on the plane (centre of its inliers).
    pub point: Vec3,
    /// Unit normal, pointing to the object side.
    pub normal: Vec3,
}

impl SupportPlane {
    /// Signed height above the plane.
    pub fn height_of(&self, p: Vec3) -> f32 {
        self.normal.dot(p - self.point)
    }
}

/// Points the user marked: on the object (positive) or not on it (negative).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Seeds {
    pub positive: Vec<Vec3>,
    pub negative: Vec<Vec3>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SegmentConfig {
    /// Subsample grid of the plane search.
    pub plane_sample_mm: f32,
    pub ransac_iterations: usize,
    /// Inlier distance of the plane search.
    pub ransac_inlier_mm: f32,
    /// With normals: plane inliers need at least this |cos| between their normal and the plane's.
    pub normal_cos: f32,
    /// With an up hint: the support normal needs at least this component along it.
    pub min_up: f32,
    /// Points closer than this to the plane are support.
    pub plane_band_mm: f32,
    /// Grid of the connected-component search.
    pub cluster_voxel_mm: f32,
    /// Grid of the object footprint on the plane (step 5). Fine, so little table comes back.
    pub footprint_cell_mm: f32,
    /// Band points come back to the object where it reaches within this height of the plane.
    pub base_reach_mm: f32,
    /// Grid of the object silhouette on the plane (step 6).
    pub silhouette_cell_mm: f32,
    /// Smallest object component chosen without a seed.
    pub min_object_points: usize,
    /// A component is plane-like (a marker board, a wall patch) when its smallest spread is below
    /// max(`plane_like_ratio` * largest spread, `plane_like_mm`).
    pub plane_like_ratio: f32,
    pub plane_like_mm: f32,
    /// Components (not plane-like) within about this distance join the object; 0 disables.
    pub join_gap_mm: f32,
    /// [`segment_on_table`]: the join gap after a plane cut. Small, so a marker block a few mm
    /// from a part lying on the table is not taken with it.
    pub cut_join_gap_mm: f32,
    /// [`segment_on_table`]: points closer than this are one piece. A marker block 2 mm from the
    /// part stays apart; a part with scan gaps wider than this falls into pieces (fragments
    /// rejoin within `cut_join_gap_mm`).
    pub cut_link_mm: f32,
    /// A plane is a support only with at least this many band points outside the object's
    /// silhouette...
    pub min_support_points: usize,
    /// ...at least this share of all band points...
    pub min_support_share: f32,
    /// ...and at most this many points below the band per such band point.
    pub max_below_share: f32,
}

impl Default for SegmentConfig {
    fn default() -> Self {
        Self {
            plane_sample_mm: 3.0,
            ransac_iterations: 1500,
            ransac_inlier_mm: 1.0,
            normal_cos: 0.8,
            min_up: 0.5,
            plane_band_mm: 1.5,
            cluster_voxel_mm: 2.0,
            footprint_cell_mm: 1.5,
            base_reach_mm: 5.0,
            silhouette_cell_mm: 4.0,
            min_object_points: 200,
            plane_like_ratio: 0.02,
            plane_like_mm: 1.0,
            join_gap_mm: 6.0,
            cut_join_gap_mm: 2.0,
            cut_link_mm: 1.5,
            min_support_points: 100,
            min_support_share: 0.2,
            max_below_share: 0.25,
        }
    }
}

/// Result of [`segment_object`].
#[derive(Debug, Clone, PartialEq)]
pub struct Segmentation {
    /// One label per input point.
    pub labels: Vec<SegmentLabel>,
    /// The support plane, if the scan has one.
    pub support: Option<SupportPlane>,
}

impl Segmentation {
    pub fn count(&self, label: SegmentLabel) -> usize {
        self.labels.iter().filter(|l| **l == label).count()
    }

    /// The items (points, normals, colours, ...) whose point has `label`.
    pub fn select<T: Clone>(&self, items: &[T], label: SegmentLabel) -> Vec<T> {
        items.iter().zip(&self.labels).filter(|(_, l)| **l == label).map(|(t, _)| t.clone()).collect()
    }
}

/// Labels every point as object, support or other (see the module docs). `normals` (unit or
/// zero, any sign) improve the plane search and keep a downward-facing base; `up_hint` is a
/// rough "up" direction in the points' frame. Without an object found no point is labelled
/// object.
pub fn segment_object(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, seeds: Option<&Seeds>, up_hint: Option<Vec3>) -> Segmentation {
    let none = Seeds::default();
    let seeds = seeds.unwrap_or(&none);
    let normals = normals.filter(|n| n.len() == points.len());
    let up = up_hint.and_then(|u| u.try_normalize());
    if let Some(plane) = find_support(points, normals, cfg, up, seeds) {
        let split = split(points, normals, cfg, seeds, Some(plane));
        let outside = split.band_outside as f32;
        if split.band_outside >= cfg.min_support_points
            && outside >= cfg.min_support_share * split.band_points as f32
            && split.below_points as f32 <= cfg.max_below_share * outside
        {
            return split.segmentation;
        }
        log::debug!(
            "segment: plane is not a support ({} band points, {} outside the object, {} below)",
            split.band_points,
            split.band_outside,
            split.below_points
        );
    }
    split(points, normals, cfg, seeds, None).segmentation
}

/// [`segment_object`] on a point cloud, using its normals when they are set.
pub fn segment_cloud(cloud: &PointCloud, cfg: &SegmentConfig, seeds: Option<&Seeds>, up_hint: Option<Vec3>) -> Segmentation {
    let points: Vec<Vec3> = cloud.points.iter().map(|p| Vec3::from(p.position)).collect();
    let normals: Vec<Vec3> = cloud.points.iter().map(|p| Vec3::from(p.normal)).collect();
    let has_normals = normals.iter().any(|n| n.length_squared() > 0.25);
    segment_object(&points, has_normals.then_some(normals.as_slice()), cfg, seeds, up_hint)
}

/// Just the object points of `cloud` (see [`segment_object`]).
pub fn isolate_object(cloud: &PointCloud, cfg: &SegmentConfig, seeds: Option<&Seeds>, up_hint: Option<Vec3>) -> PointCloud {
    let seg = segment_cloud(cloud, cfg, seeds, up_hint);
    PointCloud::from_points(seg.select(&cloud.points, SegmentLabel::Object))
}

/// Where [`find_table`] found its plane.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TableSource {
    /// The largest plane (facing the up hint when there is one).
    Table,
    /// A flat surface below the largest plane: that plane was the top of a flat part lying on
    /// the table.
    Lowest,
}

/// The table [`find_table`] found.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TableFit {
    /// The table plane, normal towards what stands on it.
    pub plane: SupportPlane,
    /// Points within 1 mm of it facing its way (of the input points, not the search subsample).
    pub inliers: usize,
    pub source: TableSource,
    /// RMS distance of those points from the plane, mm.
    pub rms_mm: f32,
}

/// A table cut away by a plane: what stood on it is above `margin_mm` (the plane's normal
/// points to that side), everything at or below it is gone.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KnownTable {
    pub plane: SupportPlane,
    pub margin_mm: f32,
    /// Centre of the scan's footprint before the cut: pieces near it are preferred.
    pub centre: Vec3,
}

impl KnownTable {
    /// A table cut `plane` with `margin_mm`, centred on the footprint of `points` (the scan
    /// before the cut).
    pub fn around(plane: SupportPlane, margin_mm: f32, points: impl Iterator<Item = Vec3>) -> Self {
        KnownTable { plane, margin_mm, centre: footprint_centre(&plane, points) }
    }
}

/// Centre of the bounding rectangle of `points` seen along the plane's normal, on the plane
/// (the plane's point when there are none).
pub fn footprint_centre(plane: &SupportPlane, points: impl Iterator<Item = Vec3>) -> Vec3 {
    let n = plane.normal;
    let u = n.any_orthonormal_vector();
    let v = n.cross(u);
    let (mut lo, mut hi) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN));
    for p in points.filter(|p| usable(*p)) {
        let q = Vec2::new(u.dot(p - plane.point), v.dot(p - plane.point));
        lo = lo.min(q);
        hi = hi.max(q);
    }
    if lo.x > hi.x {
        return plane.point;
    }
    let c = 0.5 * (lo + hi);
    plane.point + u * c.x + v * c.y
}

/// Points this far below a table plane count against it being a table...
const BELOW_TABLE_MM: f32 = 2.0;
/// ...at most this share of the points may lie that far below (more only beside a flat plane,
/// within `FLAT_RMS_MM` of it, with at most `MAX_UNDER_TABLE` under it)...
const MAX_BELOW_TABLE: f32 = 0.25;
const FLAT_RMS_MM: f32 = 0.3;
const MAX_UNDER_TABLE: f32 = 0.05;
/// ...at least this share of the search sample must be on it...
const MIN_TABLE_SHARE: f32 = 0.10;
/// ...and at least this share of the points must stand more than 2 mm above it.
const MIN_ABOVE_TABLE: f32 = 0.01;
/// A lower flat surface replaces the plane found first when it lies more than `LOWER_GAP_MM`
/// below it and holds `LOWER_SHARE` of that plane's inliers, at least `LOWER_MIN_POINTS`.
const LOWER_GAP_MM: f32 = 1.5;
const LOWER_SHARE: f32 = 0.15;
const LOWER_MIN_POINTS: usize = 500;
/// How far below the plane found first a lower surface is looked for.
const LOWER_DEPTH_MM: f32 = 100.0;
/// Normals within 25 degrees of the table's face it (either sign).
const FACING_COS: f32 = 0.906;
/// At most this many points (a stride sample) take part in refining and the height histogram.
const DENSE_POINTS: usize = 400_000;

/// Finds the table (or turntable) a scan stands on: step 1 of [`segment_object`] made public,
/// plus "the lowest dominant plane". The largest plane is searched for; with `up_hint` planes
/// facing it are preferred unless one twice as large faces elsewhere. When a flat surface lies
/// more than 1.5 mm below that plane and reaches under it, and nothing tall (10 mm) stands on
/// the plane, the plane was the top of a flat part lying on the table, and the lowest such
/// surface is taken; with something standing on it the plane is a board or a turntable and
/// stays. `None` when the plane is no table: too small, much of the scan below it (under its own
/// footprint), nothing standing on it, or covered by what is above it (a face of an object
/// scanned without its table). The normal points along `up_hint` when the plane faces it, else
/// to the side holding more points over the plane.
pub fn find_table(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, up_hint: Option<Vec3>) -> Option<TableFit> {
    let normals = normals.filter(|n| n.len() == points.len());
    let picked = subsample(points, cfg.plane_sample_mm);
    if picked.len() < 50 {
        return None;
    }
    let sample: Vec<Vec3> = picked.iter().map(|&i| points[i]).collect();
    let sample_normals: Option<Vec<Vec3>> = normals.map(|n| picked.iter().map(|&i| n[i]).collect());
    let search = |up: Option<Vec3>| {
        let s = PlaneSearch {
            iterations: cfg.ransac_iterations,
            inlier_mm: cfg.ransac_inlier_mm,
            normal_cos: cfg.normal_cos,
            orientation: up.map_or(NormalOrientation::Free, NormalOrientation::Along),
            prefer: up.map(|u| (u, cfg.min_up)),
            ..PlaneSearch::default()
        };
        ransac_plane(&sample, sample_normals.as_deref(), &s).filter(|c| up.is_none() || c.preferred)
    };
    let free = search(None);
    let hinted = up_hint.and_then(|u| u.try_normalize()).and_then(|u| search(Some(u)));
    let found = match (hinted, free) {
        (Some(h), Some(f)) if f.inliers > 2 * h.inliers => f,
        (Some(h), _) => h,
        (None, Some(f)) => f,
        (None, None) => return None,
    };

    // Refining and the height histogram work on the points themselves (a stride sample).
    let stride = (points.len() / DENSE_POINTS).max(1);
    let dense: Vec<(Vec3, Vec3)> = (0..points.len()).step_by(stride).filter(|&i| usable(points[i])).map(|i| (points[i], normals.map_or(Vec3::ZERO, |n| n[i]))).collect();
    let on = |plane: &Plane| on_plane(&dense, *plane);
    let mut plane = refine_facing(&dense, refine_plane(&sample, found.plane, &[2.0, 1.5, 1.2]).unwrap_or(found.plane));
    // Which side is up: the hint's when the plane faces it, else the side holding more points
    // over the plane's own footprint (a desk or a turntable wall beside the plane says nothing
    // about what stands on it).
    let toward_up = up_hint.and_then(|u| u.try_normalize()).filter(|u| plane.normal.dot(*u).abs() >= cfg.min_up);
    let flip = match toward_up {
        Some(u) => plane.normal.dot(u) < 0.0,
        None => {
            let footprint = Footprint::new(&plane, on(&plane), cfg.silhouette_cell_mm);
            let over = |side: f32, inside: bool| dense.iter().filter(|(p, _)| plane.distance(*p) * side > 5.0 && (!inside || footprint.covers_inside(*p, 2))).count();
            let (above, below) = (over(1.0, true), over(-1.0, true));
            if above + below >= (dense.len() / 100).max(50) { below > above } else { over(-1.0, false) > over(1.0, false) }
        }
    };
    if flip {
        plane = Plane { normal: -plane.normal, d: -plane.d };
    }

    // The lowest dominant plane: a flat surface well below the one found, holding a fair share
    // of its inliers and reaching under its middle (a table round a part, not a slab beside it).
    // Not when something tall stands on the plane found: then it is a board or a turntable under
    // the object, not a flat part lying on the table.
    let mut source = TableSource::Table;
    let first: Vec<Vec3> = on(&plane).collect();
    let first_footprint = Footprint::new(&plane, first.iter().copied(), cfg.silhouette_cell_mm);
    let standing = dense.iter().filter(|(p, _)| plane.distance(*p) > STANDING_MM && first_footprint.covers_inside(*p, 1)).count();
    let supports = standing >= STANDING_MIN_POINTS && standing as f32 >= STANDING_SHARE * first.len() as f32;
    if supports {
        log::debug!("find_table: {standing} points stand on the plane found: it is the support");
    }
    if let Some(middle) = (!first.is_empty() && !supports).then(|| first.iter().sum::<Vec3>() / first.len() as f32) {
        let bin = 0.5f32;
        let bins = (LOWER_DEPTH_MM / bin) as usize;
        let mut histogram = vec![0usize; bins];
        for (p, n) in &dense {
            let depth = -plane.distance(*p);
            if depth >= LOWER_GAP_MM - bin && depth < LOWER_DEPTH_MM && facing(*n, &plane) {
                histogram[((depth / bin) as usize).min(bins - 1)] += 1;
            }
        }
        let window = |k: usize| histogram[k.saturating_sub(1)..(k + 2).min(bins)].iter().sum::<usize>();
        let need = ((LOWER_SHARE * first.len() as f32) as usize).max(LOWER_MIN_POINTS);
        let u = plane.normal.any_orthonormal_vector();
        let v = plane.normal.cross(u);
        let flat = |p: Vec3| Vec2::new(u.dot(p), v.dot(p));
        let start = (LOWER_GAP_MM / bin).ceil() as usize;
        for k in (start..bins).rev() {
            let w = window(k);
            if w < need || w < window(k + 1) || w < window(k - 1) {
                continue;
            }
            let lower = refine_facing(&dense, Plane { normal: plane.normal, d: plane.d + (k as f32 + 0.5) * bin });
            if lower.normal.dot(plane.normal) < FACING_COS {
                continue;
            }
            let (mut lo, mut hi, mut count) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN), 0usize);
            for p in on(&lower) {
                lo = lo.min(flat(p));
                hi = hi.max(flat(p));
                count += 1;
            }
            let m = flat(middle);
            if count >= need && m.cmpge(lo).all() && m.cmple(hi).all() {
                plane = lower;
                source = TableSource::Lowest;
                break;
            }
        }
    }

    // Is it a table? Much of the scan below it says no, unless the plane is flat and those
    // points lie beside it, not under it: the desk round a turntable and the turntable's side
    // wall are below its top, too. (A curved surface's best plane is not flat: its 1 mm band
    // holds points spread across it.)
    let n = dense.len().max(1) as f32;
    let near: Vec<Vec3> = on(&plane).collect();
    let rms = if near.is_empty() { 0.0 } else { (near.iter().map(|p| plane.distance(*p).powi(2)).sum::<f32>() / near.len() as f32).sqrt() };
    let footprint = Footprint::new(&plane, near.iter().copied(), cfg.silhouette_cell_mm);
    let below = dense.iter().filter(|(p, _)| plane.distance(*p) < -BELOW_TABLE_MM).count();
    let under = dense.iter().filter(|(p, _)| plane.distance(*p) < -BELOW_TABLE_MM && footprint.covers_inside(*p, 2)).count();
    let below_ok = below as f32 <= MAX_BELOW_TABLE * n || (rms <= FLAT_RMS_MM && under as f32 <= MAX_UNDER_TABLE * n);
    let above = dense.iter().filter(|(p, _)| plane.distance(*p) > BELOW_TABLE_MM).count();
    let on_sample = sample.iter().filter(|p| plane.abs_distance(**p) <= cfg.ransac_inlier_mm).count();
    if (on_sample as f32) < MIN_TABLE_SHARE * sample.len() as f32 || !below_ok || (above as f32) < MIN_ABOVE_TABLE * n {
        log::debug!("find_table: no table ({on_sample} of {} sample points on the plane, {below} below ({under} under it), {above} above, {rms:.2} mm RMS)", sample.len());
        return None;
    }
    // A table reaches beyond what stands on it.
    let u = plane.normal.any_orthonormal_vector();
    let v = plane.normal.cross(u);
    let cell = cfg.silhouette_cell_mm;
    let key = |p: Vec3| [(u.dot(p) / cell).floor() as i32, (v.dot(p) / cell).floor() as i32];
    let silhouette = filled_silhouette(sample.iter().filter(|p| plane.distance(**p) > cfg.plane_band_mm).map(|p| key(*p)).collect());
    let band: Vec<Vec3> = sample.iter().copied().filter(|p| plane.abs_distance(*p) <= cfg.plane_band_mm).collect();
    let outside = band.iter().filter(|p| !silhouette.contains(&key(**p))).count();
    if outside < cfg.min_support_points || (outside as f32) < cfg.min_support_share * band.len() as f32 {
        log::debug!("find_table: the plane does not reach beyond what stands on it ({outside} of {} band points outside)", band.len());
        return None;
    }

    let centre = if near.is_empty() { -plane.normal * plane.d } else { near.iter().sum::<Vec3>() / near.len() as f32 };
    Some(TableFit { plane: SupportPlane { point: centre - plane.normal * plane.distance(centre), normal: plane.normal }, inliers: near.len(), source, rms_mm: rms })
}

/// What stands more than this above a plane...
const STANDING_MM: f32 = 10.0;
/// ...over its footprint, at least this many points and this share of the plane's inliers, makes
/// the plane a support (a board, a turntable) rather than the top of a flat part.
const STANDING_MIN_POINTS: usize = 200;
const STANDING_SHARE: f32 = 0.05;

/// The cells a plane's inliers cover (grown by one cell, enclosed regions filled: what stands on
/// the plane hides part of it), seen along its normal.
struct Footprint {
    u: Vec3,
    v: Vec3,
    cell: f32,
    cells: HashSet<[i32; 2]>,
}

impl Footprint {
    fn new(plane: &Plane, inliers: impl Iterator<Item = Vec3>, cell: f32) -> Self {
        let u = plane.normal.any_orthonormal_vector();
        let v = plane.normal.cross(u);
        let mut f = Footprint { u, v, cell, cells: HashSet::new() };
        f.cells = filled_silhouette(inliers.map(|p| f.key(p)).collect());
        f
    }

    fn key(&self, p: Vec3) -> [i32; 2] {
        [(self.u.dot(p) / self.cell).floor() as i32, (self.v.dot(p) / self.cell).floor() as i32]
    }

    /// Over the footprint at least `depth` cells in from its edge.
    fn covers_inside(&self, p: Vec3, depth: i32) -> bool {
        let k = self.key(p);
        (-depth..=depth).all(|dx| (-depth..=depth).all(|dy| self.cells.contains(&[k[0] + dx, k[1] + dy])))
    }
}

/// Whether a point with normal `n` (zero: unknown) faces `plane`.
fn facing(n: Vec3, plane: &Plane) -> bool {
    n.length_squared() < 0.25 || n.dot(plane.normal).abs() >= FACING_COS
}

/// The points within 1 mm of `plane` that face it.
fn on_plane(points: &[(Vec3, Vec3)], plane: Plane) -> impl Iterator<Item = Vec3> + '_ {
    points.iter().filter(move |(p, n)| plane.abs_distance(*p) <= 1.0 && facing(*n, &plane)).map(|d| d.0)
}

/// Least-squares refit of `plane` on the points facing it, in narrowing bands, keeping the
/// normal's direction (a band holding too few points stops it).
fn refine_facing(points: &[(Vec3, Vec3)], plane: Plane) -> Plane {
    let mut plane = plane;
    for band in [1.5f32, 0.75, 0.4] {
        let inliers: Vec<Vec3> = points.iter().filter(|(p, n)| plane.abs_distance(*p) < band && facing(*n, &plane)).map(|d| d.0).collect();
        if inliers.len() < 20 {
            break;
        }
        let Some((n, c)) = fit_plane_lsq(&inliers) else { break };
        let normal = if n.dot(plane.normal) < 0.0 { -n } else { n };
        plane = Plane { normal, d: -normal.dot(c) };
    }
    plane
}

/// Object isolation after a plane cut (`table`): every point below `table.margin_mm` is
/// support (no band is given back: the cut took it), and the object is chosen among the pieces
/// above. A piece lying flat on the table (a plate) may be the object; the largest piece near
/// the scan's centre wins, and pieces join it only within `cut_join_gap_mm`. Seeds work as in
/// [`segment_object`]. `normals` are not needed (kept for the same call shape).
pub fn segment_on_table(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, seeds: Option<&Seeds>, table: &KnownTable) -> Segmentation {
    segment_on_table_with_margin(points, normals, cfg, seeds, table).0
}

/// [`segment_on_table`], and the winner's score over the runner-up's (infinite with one piece
/// or with seeds): below about 1.5 the choice is not sure.
pub fn segment_on_table_with_margin(points: &[Vec3], _normals: Option<&[Vec3]>, cfg: &SegmentConfig, seeds: Option<&Seeds>, table: &KnownTable) -> (Segmentation, f32) {
    let none = Seeds::default();
    let seeds = seeds.unwrap_or(&none);
    let mut labels = vec![SegmentLabel::Other; points.len()];
    let mut above = Vec::new();
    for (i, p) in points.iter().enumerate().filter(|(_, p)| usable(**p)) {
        if table.plane.height_of(*p) < table.margin_mm {
            labels[i] = SegmentLabel::Support;
        } else {
            above.push(i);
        }
    }
    let chosen = choose_on_table(points, &above, cfg, seeds, table);
    for &i in &chosen.object {
        labels[i] = SegmentLabel::Object;
    }
    (Segmentation { labels, support: Some(table.plane) }, chosen.margin)
}

/// Indices of the first point in every `cell` mm voxel, in input order.
fn subsample(points: &[Vec3], cell: f32) -> Vec<usize> {
    let mut seen = HashSet::new();
    (0..points.len()).filter(|&i| usable(points[i]) && seen.insert(voxel_key(points[i], cell))).collect()
}

/// Step 1: the support plane candidate, oriented to the object side.
fn find_support(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, up: Option<Vec3>, seeds: &Seeds) -> Option<SupportPlane> {
    let picked = subsample(points, cfg.plane_sample_mm);
    if picked.len() < 50 {
        return None;
    }
    let sample: Vec<Vec3> = picked.iter().map(|&i| points[i]).collect();
    let sample_normals: Option<Vec<Vec3>> = normals.map(|n| picked.iter().map(|&i| n[i]).collect());
    let search = PlaneSearch {
        iterations: cfg.ransac_iterations,
        inlier_mm: cfg.ransac_inlier_mm,
        normal_cos: cfg.normal_cos,
        orientation: up.map_or(NormalOrientation::Free, NormalOrientation::Along),
        prefer: up.map(|u| (u, cfg.min_up)),
        ..PlaneSearch::default()
    };
    let found = ransac_plane(&sample, sample_normals.as_deref(), &search)?;
    if up.is_some() && !found.preferred {
        return None;
    }
    let mut plane = refine_plane(&sample, found.plane, &[2.0, 1.5, 1.2]).unwrap_or(found.plane);
    let flip = if let Some(u) = up {
        plane.normal.dot(u) < 0.0
    } else if !seeds.positive.is_empty() {
        seeds.positive.iter().map(|p| plane.distance(*p)).sum::<f32>() < 0.0
    } else {
        // The object side holds more points well off the plane.
        let above = points.iter().filter(|p| usable(**p) && plane.distance(**p) > 5.0).count();
        let below = points.iter().filter(|p| usable(**p) && plane.distance(**p) < -5.0).count();
        below > above
    };
    if flip {
        plane = Plane { normal: -plane.normal, d: -plane.d };
    }
    let inliers: Vec<Vec3> = sample.iter().copied().filter(|p| plane.abs_distance(*p) <= cfg.plane_band_mm).collect();
    let centre = if inliers.is_empty() { -plane.normal * plane.d } else { inliers.iter().sum::<Vec3>() / inliers.len() as f32 };
    Some(SupportPlane { point: centre - plane.normal * plane.distance(centre), normal: plane.normal })
}

struct Split {
    segmentation: Segmentation,
    /// Points within the plane band.
    band_points: usize,
    /// Band points outside the object's silhouette.
    band_outside: usize,
    /// Points below the band.
    below_points: usize,
}

/// Steps 2 to 5 for one plane (or none).
fn split(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, seeds: &Seeds, plane: Option<SupportPlane>) -> Split {
    let mut labels = vec![SegmentLabel::Other; points.len()];
    let (mut above, mut band, mut below_points) = (Vec::new(), Vec::new(), 0);
    for (i, p) in points.iter().enumerate().filter(|(_, p)| usable(**p)) {
        let h = plane.map_or(f32::INFINITY, |pl| pl.height_of(*p));
        if h > cfg.plane_band_mm {
            above.push(i);
        } else if h >= -cfg.plane_band_mm {
            band.push(i);
        } else {
            below_points += 1;
        }
    }

    let object = choose_object(points, &above, cfg, seeds);
    for &i in &object {
        labels[i] = SegmentLabel::Object;
    }

    let mut band_outside = 0;
    if let Some(pl) = plane {
        let u = pl.normal.any_orthonormal_vector();
        let v = pl.normal.cross(u);
        let key = |p: Vec3, cell: f32| [(u.dot(p) / cell).floor() as i32, (v.dot(p) / cell).floor() as i32];
        let fc = cfg.footprint_cell_mm;
        let footprint = fill_pinholes(object.iter().map(|&i| key(points[i], fc)).collect());
        let low = object.iter().filter(|&&i| pl.height_of(points[i]) <= cfg.base_reach_mm);
        let grounded = fill_pinholes(low.map(|&i| key(points[i], fc)).collect());
        let silhouette = filled_silhouette(object.iter().map(|&i| key(points[i], cfg.silhouette_cell_mm)).collect());
        for &i in &band {
            let k = key(points[i], fc);
            let facing_down = normals.is_some_and(|n| n[i].dot(pl.normal) <= -0.5);
            labels[i] = if grounded.contains(&k) || (facing_down && footprint.contains(&k)) {
                SegmentLabel::Object
            } else {
                SegmentLabel::Support
            };
            if !silhouette.contains(&key(points[i], cfg.silhouette_cell_mm)) {
                band_outside += 1;
            }
        }
    }
    Split { segmentation: Segmentation { labels, support: plane }, band_points: band.len(), band_outside, below_points }
}

/// The occupied cells grown by one cell, with every region they enclose filled.
fn filled_silhouette(cells: HashSet<[i32; 2]>) -> HashSet<[i32; 2]> {
    if cells.is_empty() {
        return cells;
    }
    let grown: HashSet<[i32; 2]> =
        cells.iter().flat_map(|c| (-1..=1).flat_map(move |dx| (-1..=1).map(move |dy| [c[0] + dx, c[1] + dy]))).collect();
    let (mut lo, mut hi) = ([i32::MAX; 2], [i32::MIN; 2]);
    for c in &grown {
        for k in 0..2 {
            lo[k] = lo[k].min(c[k] - 1);
            hi[k] = hi[k].max(c[k] + 1);
        }
    }
    // Flood the free cells from a corner of the padded bounding box; the rest is inside.
    let mut outside: HashSet<[i32; 2]> = HashSet::from([lo]);
    let mut stack = vec![lo];
    while let Some(c) = stack.pop() {
        for n in [[c[0] + 1, c[1]], [c[0] - 1, c[1]], [c[0], c[1] + 1], [c[0], c[1] - 1]] {
            let in_box = (lo[0]..=hi[0]).contains(&n[0]) && (lo[1]..=hi[1]).contains(&n[1]);
            if in_box && !grown.contains(&n) && outside.insert(n) {
                stack.push(n);
            }
        }
    }
    (lo[0]..=hi[0]).flat_map(|x| (lo[1]..=hi[1]).map(move |y| [x, y])).filter(|c| !outside.contains(c)).collect()
}

/// Adds the empty cells with at least 5 of their 8 neighbours occupied (holes between sparse
/// samples), without growing straight edges.
fn fill_pinholes(cells: HashSet<[i32; 2]>) -> HashSet<[i32; 2]> {
    let ring = |c: [i32; 2]| (-1..=1).flat_map(move |dx| (-1..=1).map(move |dy| [c[0] + dx, c[1] + dy])).filter(move |n| *n != c);
    let candidates: HashSet<[i32; 2]> = cells.iter().flat_map(|c| ring(*c)).filter(|n| !cells.contains(n)).collect();
    let fill: Vec<[i32; 2]> = candidates.into_iter().filter(|c| ring(*c).filter(|n| cells.contains(n)).count() >= 5).collect();
    let mut out = cells;
    out.extend(fill);
    out
}

/// What [`choose_on_table`] found.
struct Chosen {
    /// Indices (into `points`) of the object.
    object: Vec<usize>,
    /// Without seeds: the winner's score over the runner-up's (infinite with one candidate).
    margin: f32,
}

/// Steps 3 and 4: indices (into `points`) of the object among the `above` points.
fn choose_object(points: &[Vec3], above: &[usize], cfg: &SegmentConfig, seeds: &Seeds) -> Vec<usize> {
    let cell = cfg.cluster_voxel_mm;
    let mut occupancy: HashMap<[i32; 3], usize> = HashMap::new();
    for &i in above {
        *occupancy.entry(voxel_key(points[i], cell)).or_default() += 1;
    }
    let comps = cell_components(&occupancy, 1, 1);
    let mut members: Vec<Vec<usize>> = vec![Vec::new(); comps.sizes.len()];
    for &i in above {
        members[comps.label[&voxel_key(points[i], cell)]].push(i);
    }
    let mut cells_of: Vec<Vec<[i32; 3]>> = vec![Vec::new(); comps.sizes.len()];
    for (c, &id) in &comps.label {
        cells_of[id].push(*c);
    }

    let seed_component = |s: &Vec3| nearest_component(&comps.label, *s, cell);
    let negative: HashSet<usize> = seeds.negative.iter().filter_map(seed_component).collect();
    let mut chosen: Vec<usize> = seeds.positive.iter().filter_map(seed_component).filter(|c| !negative.contains(c)).collect();
    chosen.sort_unstable();
    chosen.dedup();
    let plane_like = |c: usize| {
        let sd = principal_spread(members[c].iter().map(|&i| points[i]));
        sd[2] < (cfg.plane_like_ratio * sd[0]).max(cfg.plane_like_mm)
    };
    if chosen.is_empty() {
        let mut order: Vec<usize> = (0..comps.sizes.len()).collect();
        order.sort_by_key(|&c| (std::cmp::Reverse(comps.sizes[c]), c));
        chosen.extend(
            order
                .into_iter()
                .take_while(|&c| comps.sizes[c] >= cfg.min_object_points)
                .filter(|c| !negative.contains(c))
                .find(|&c| !plane_like(c)),
        );
    }
    if chosen.is_empty() {
        return Vec::new();
    }

    // Join nearby components: first on a coarse grid of the gap size, then cell by cell.
    if cfg.join_gap_mm > 0.0 {
        let reach = (cfg.join_gap_mm / cell).ceil() as i32;
        let coarse = cell * (2 * reach + 1) as f32;
        let to_coarse = |c: [i32; 3]| voxel_key((Vec3::new(c[0] as f32, c[1] as f32, c[2] as f32) + 0.5) * cell, coarse);
        let object_cells: HashSet<[i32; 3]> = chosen.iter().flat_map(|&c| cells_of[c].iter().copied()).collect();
        let object_coarse: HashSet<[i32; 3]> = object_cells.iter().map(|c| to_coarse(*c)).collect();
        let near = |c: [i32; 3], set: &HashSet<[i32; 3]>, r: i32| {
            (-r..=r).any(|dx| (-r..=r).any(|dy| (-r..=r).any(|dz| set.contains(&[c[0] + dx, c[1] + dy, c[2] + dz]))))
        };
        let joined: Vec<usize> = (0..comps.sizes.len())
            .filter(|c| !chosen.contains(c) && !negative.contains(c))
            .filter(|&c| cells_of[c].iter().any(|cc| near(to_coarse(*cc), &object_coarse, 1) && near(*cc, &object_cells, reach)))
            .filter(|&c| !plane_like(c))
            .collect();
        chosen.extend(joined);
    }
    chosen.iter().flat_map(|&c| members[c].iter().copied()).collect()
}

/// A piece lies flat on the table when its thinnest axis is within 25 degrees of the table
/// normal...
const LYING_FLAT_COS: f32 = 0.906;
/// ...and its lowest point is at most this far above the cut (a plate lying on the table, or
/// standing on bosses or ribs the scanner does not see from above).
const LYING_REACH_MM: f32 = 12.0;
/// After a cut a piece with points within this of the cut, at least `RESTING_POINTS` and
/// `RESTING_SHARE` of its points, stands on the table: it is another object (a marker block, a
/// can) and is never joined to the chosen one, however close. A piece that only dips to the
/// cut at a few points (a part resting on a contour, split from the rest by a scan gap) is a
/// fragment and joins within `cut_join_gap_mm`.
const RESTING_MM: f32 = 1.0;
const RESTING_POINTS: usize = 20;
const RESTING_SHARE: f32 = 0.002;
/// A seed picks the piece of the nearest point within this distance.
const SEED_REACH_MM: f32 = 3.0;

/// Steps 3 and 4 after a plane cut ([`segment_on_table`]). Pieces are points linked within
/// `cut_link_mm` (not grid cells: two pieces further apart never touch, however they are turned
/// against the grid). A piece lying flat on the table may be the object; without seeds the best
/// [`table_score`] wins. Pieces that do not stand on the table (fragments) join it within
/// `cut_join_gap_mm`.
fn choose_on_table(points: &[Vec3], above: &[usize], cfg: &SegmentConfig, seeds: &Seeds, table: &KnownTable) -> Chosen {
    let link = cfg.cut_link_mm.max(0.05);
    let (label, sizes) = linked_pieces(points, above, link);
    let mut members: Vec<Vec<usize>> = vec![Vec::new(); sizes.len()];
    let mut piece_of: HashMap<usize, usize> = HashMap::with_capacity(above.len());
    for (k, &i) in above.iter().enumerate() {
        members[label[k]].push(i);
        piece_of.insert(i, label[k]);
    }
    let grid = PointGrid::new(points, above.iter().copied(), link.max(1.0));
    let piece_at = |s: &Vec3| grid.nearest(points, *s, SEED_REACH_MM).and_then(|i| piece_of.get(&i).copied());
    let negative: HashSet<usize> = seeds.negative.iter().filter_map(piece_at).collect();
    let mut chosen: Vec<usize> = seeds.positive.iter().filter_map(piece_at).filter(|c| !negative.contains(c)).collect();
    chosen.sort_unstable();
    chosen.dedup();

    let lowest = |c: usize| members[c].iter().map(|&i| table.plane.height_of(points[i])).fold(f32::INFINITY, f32::min);
    let resting = |c: usize| {
        let foot = members[c].iter().filter(|&&i| table.plane.height_of(points[i]) < table.margin_mm + RESTING_MM).count();
        foot >= RESTING_POINTS && foot as f32 >= RESTING_SHARE * members[c].len() as f32
    };
    // Plane-like (a marker board, a wall patch) is no object, unless it lies flat on the table.
    let plane_like = |c: usize| {
        let Some((sd, axes)) = principal_axes(members[c].iter().map(|&i| points[i])) else { return true };
        let thin = sd[2] < (cfg.plane_like_ratio * sd[0]).max(cfg.plane_like_mm);
        let lying = axes[2].dot(table.plane.normal).abs() >= LYING_FLAT_COS && lowest(c) <= table.margin_mm + LYING_REACH_MM;
        thin && !lying
    };
    let mut ranked: Vec<(f32, usize)> = Vec::new();
    if chosen.is_empty() {
        let score = table_score(points, &members, table);
        ranked = (0..sizes.len()).filter(|&c| sizes[c] >= cfg.min_object_points && !negative.contains(&c) && !plane_like(c)).map(|c| (score(c), c)).collect();
        ranked.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        chosen.extend(ranked.first().map(|r| r.1));
    }
    if chosen.is_empty() {
        return Chosen { object: Vec::new(), margin: f32::INFINITY };
    }

    // Fragments (not standing on the table) close to the object join it, flat ones too (a face
    // of the part split off by a scan gap: what stands on the table never joins).
    let gap = cfg.cut_join_gap_mm;
    if gap > 0.0 {
        let object = PointGrid::new(points, chosen.iter().flat_map(|&c| members[c].iter().copied()), gap);
        let joined: Vec<usize> = (0..sizes.len())
            .filter(|c| !chosen.contains(c) && !negative.contains(c))
            .filter(|&c| !resting(c))
            .filter(|&c| members[c].iter().any(|&i| object.nearest(points, points[i], gap).is_some()))
            .collect();
        chosen.extend(joined);
    }
    // How sure: the winner against the best piece left out (a piece that joined it is no rival).
    let margin = match (ranked.first(), ranked.iter().find(|r| !chosen.contains(&r.1))) {
        (Some(&(best, _)), Some(&(second, _))) => best / second.max(1e-6),
        _ => f32::INFINITY,
    };
    let mut object: Vec<usize> = chosen.iter().flat_map(|&c| members[c].iter().copied()).collect();
    object.sort_unstable();
    Chosen { object, margin }
}

/// Connected pieces of the points `subset` (indices into `points`): points closer than `link`
/// are linked. Returns each subset point's piece id (ids in order of their first point) and the
/// pieces' sizes.
fn linked_pieces(points: &[Vec3], subset: &[usize], link: f32) -> (Vec<usize>, Vec<usize>) {
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let n = subset.len();
    let mut parent: Vec<usize> = (0..n).collect();
    let mut cells: HashMap<[i32; 3], Vec<usize>> = HashMap::new();
    for (k, &i) in subset.iter().enumerate() {
        cells.entry(voxel_key(points[i], link)).or_default().push(k);
    }
    let r2 = link * link;
    for (k, &i) in subset.iter().enumerate() {
        let p = points[i];
        let c = voxel_key(p, link);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let Some(list) = cells.get(&[c[0].saturating_add(dx), c[1].saturating_add(dy), c[2].saturating_add(dz)]) else { continue };
                    for &m in list.iter().filter(|&&m| m > k) {
                        if points[subset[m]].distance_squared(p) < r2 {
                            let (a, b) = (root(&mut parent, k), root(&mut parent, m));
                            if a != b {
                                parent[a.max(b)] = a.min(b);
                            }
                        }
                    }
                }
            }
        }
    }
    let mut id: HashMap<usize, usize> = HashMap::new();
    let mut label = vec![0usize; n];
    let mut sizes = Vec::new();
    for (k, l) in label.iter_mut().enumerate() {
        let r = root(&mut parent, k);
        let next = id.len();
        let piece = *id.entry(r).or_insert(next);
        if piece == sizes.len() {
            sizes.push(0);
        }
        sizes[piece] += 1;
        *l = piece;
    }
    (label, sizes)
}

/// Points hashed on a grid, for "the nearest point within r".
struct PointGrid {
    cell: f32,
    cells: HashMap<[i32; 3], Vec<usize>>,
}

impl PointGrid {
    fn new(points: &[Vec3], indices: impl Iterator<Item = usize>, cell: f32) -> Self {
        let mut cells: HashMap<[i32; 3], Vec<usize>> = HashMap::new();
        for i in indices.filter(|&i| usable(points[i])) {
            cells.entry(voxel_key(points[i], cell)).or_default().push(i);
        }
        PointGrid { cell, cells }
    }

    /// The nearest indexed point to `p` within `r`.
    fn nearest(&self, points: &[Vec3], p: Vec3, r: f32) -> Option<usize> {
        if !usable(p) {
            return None;
        }
        let reach = (r / self.cell).ceil() as i32;
        let c = voxel_key(p, self.cell);
        let mut best: Option<(f32, usize)> = None;
        for dx in -reach..=reach {
            for dy in -reach..=reach {
                for dz in -reach..=reach {
                    for &i in self.cells.get(&[c[0].saturating_add(dx), c[1].saturating_add(dy), c[2].saturating_add(dz)]).into_iter().flatten() {
                        let d = points[i].distance_squared(p);
                        if d <= r * r && best.is_none_or(|(d0, _)| d < d0) {
                            best = Some((d, i));
                        }
                    }
                }
            }
        }
        best.map(|(_, i)| i)
    }
}

/// [`choose_on_table`]: a piece's score, points x 1 / (1 + (d / R)^2), with d its centroid's
/// distance in the table plane from the scan's centre and R = max(30 mm, half the half-diagonal
/// of the pieces' footprint on the table). The largest piece near the middle wins.
fn table_score<'a>(points: &'a [Vec3], members: &'a [Vec<usize>], table: &'a KnownTable) -> impl Fn(usize) -> f32 + 'a {
    let n = table.plane.normal;
    let u = n.any_orthonormal_vector();
    let v = n.cross(u);
    let flat = move |p: Vec3| Vec2::new(u.dot(p), v.dot(p));
    let (mut lo, mut hi) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN));
    for &i in members.iter().flatten() {
        lo = lo.min(flat(points[i]));
        hi = hi.max(flat(points[i]));
    }
    let half_diagonal = if lo.x <= hi.x { 0.5 * (hi - lo).length() } else { 0.0 };
    let r = (0.5 * half_diagonal).max(30.0);
    let centre = flat(table.centre);
    move |c: usize| {
        let m = &members[c];
        if m.is_empty() {
            return 0.0;
        }
        let mean = m.iter().map(|&i| points[i]).sum::<Vec3>() / m.len() as f32;
        let d = flat(mean).distance(centre);
        m.len() as f32 / (1.0 + (d / r).powi(2))
    }
}

/// Component of the labelled cell nearest to `p`, searching up to two cells away.
fn nearest_component(label: &HashMap<[i32; 3], usize>, p: Vec3, cell: f32) -> Option<usize> {
    let k = voxel_key(p, cell);
    let mut best: Option<(f32, usize)> = None;
    for dx in -2..=2 {
        for dy in -2..=2 {
            for dz in -2..=2 {
                let c = [k[0].saturating_add(dx), k[1].saturating_add(dy), k[2].saturating_add(dz)];
                if let Some(&id) = label.get(&c) {
                    let centre = (Vec3::new(c[0] as f32, c[1] as f32, c[2] as f32) + 0.5) * cell;
                    let d = centre.distance_squared(p);
                    if best.is_none_or(|(d0, _)| d < d0) {
                        best = Some((d, id));
                    }
                }
            }
        }
    }
    best.map(|(_, id)| id)
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Quat;

    /// Deterministic noise in [-1, 1).
    struct Lcg(u64);
    impl Lcg {
        fn next(&mut self) -> f32 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((self.0 >> 40) as f32 / (1u64 << 24) as f32) * 2.0 - 1.0
        }
    }

    #[derive(Clone, Copy, PartialEq, Debug)]
    enum Part {
        Object,
        Base,
        Table,
        Wall,
        Marker,
        Board,
        Clutter,
        Noise,
    }

    #[derive(Default)]
    struct Scene {
        points: Vec<Vec3>,
        normals: Vec<Vec3>,
        parts: Vec<Part>,
    }

    impl Scene {
        fn add(&mut self, part: Part, p: Vec3, n: Vec3) {
            self.points.push(p);
            self.normals.push(n);
            self.parts.push(part);
        }

        /// Rectangle `origin + s * a + t * b` (s, t in [0, 1]) sampled every `step` mm, with
        /// 0.2 mm noise along its normal; `skip` drops points (occlusion).
        #[allow(clippy::too_many_arguments)]
        fn rect(&mut self, part: Part, origin: Vec3, a: Vec3, b: Vec3, step: f32, rng: &mut Lcg, skip: impl Fn(Vec3) -> bool) {
            let n = a.cross(b).normalize();
            let (na, nb) = ((a.length() / step) as usize, (b.length() / step) as usize);
            for i in 0..=na {
                for j in 0..=nb {
                    let p = origin + a * (i as f32 / na as f32) + b * (j as f32 / nb as f32) + n * 0.2 * rng.next();
                    if !skip(p) {
                        self.add(part, p, n);
                    }
                }
            }
        }

        /// Open box (no bottom face) with its lowest corner at `min`.
        fn block(&mut self, part: Part, min: Vec3, size: Vec3, step: f32, rng: &mut Lcg) {
            let (x, y, z) = (Vec3::X * size.x, Vec3::Y * size.y, Vec3::Z * size.z);
            self.rect(part, min + z, x, y, step, rng, |_| false);
            self.rect(part, min, x, z, step, rng, |_| false);
            self.rect(part, min + y, x, z, step, rng, |_| false);
            self.rect(part, min, y, z, step, rng, |_| false);
            self.rect(part, min + x, y, z, step, rng, |_| false);
        }

        fn kept(&self, seg: &Segmentation, part: Part) -> f32 {
            let total = self.parts.iter().filter(|p| **p == part).count();
            let kept = self.parts.iter().zip(&seg.labels).filter(|(p, l)| **p == part && **l == SegmentLabel::Object).count();
            kept as f32 / total.max(1) as f32
        }

        fn transformed(mut self, r: Quat, t: Vec3) -> Self {
            for (p, n) in self.points.iter_mut().zip(self.normals.iter_mut()) {
                *p = r * *p + t;
                *n = r * *n;
            }
            self
        }
    }

    /// Dome object (half ellipsoid 80 x 60 x 50 mm) on a table (z = 0) in front of a wall, with a
    /// second small object, marker blocks, a marker board and floating noise around it.
    fn scene() -> Scene {
        let mut rng = Lcg(7);
        let mut s = Scene::default();
        let (rx, ry, rz) = (80.0f32, 60.0f32, 50.0f32);
        let under_dome = |p: Vec3| (p.x / rx).powi(2) + (p.y / ry).powi(2) < 1.0;
        s.rect(Part::Table, Vec3::new(-250.0, -250.0, 0.0), Vec3::X * 500.0, Vec3::Y * 450.0, 2.0, &mut rng, under_dome);
        s.rect(Part::Wall, Vec3::new(-250.0, 200.0, 0.0), Vec3::X * 500.0, Vec3::Z * 200.0, 2.0, &mut rng, |_| false);
        for i in 0..200 {
            let theta = (i as f32 + 0.5) / 200.0 * std::f32::consts::FRAC_PI_2; // from the top to the table
            for j in 0..400 {
                let phi = j as f32 / 400.0 * std::f32::consts::TAU;
                let dir = Vec3::new(theta.sin() * phi.cos(), theta.sin() * phi.sin(), theta.cos());
                let p = Vec3::new(rx * dir.x, ry * dir.y, rz * dir.z);
                let n = Vec3::new(dir.x / rx, dir.y / ry, dir.z / rz).normalize();
                if (i * 400 + j) % 3 == 0 {
                    s.add(Part::Object, p + n * 0.2 * rng.next(), n);
                }
            }
        }
        // Clutter object: a 30 x 30 x 40 mm block, and four 20 mm marker blocks.
        s.block(Part::Clutter, Vec3::new(140.0, -170.0, 0.0), Vec3::new(30.0, 30.0, 40.0), 1.0, &mut rng);
        for c in [Vec3::new(-130.0, 90.0, 0.0), Vec3::new(110.0, 90.0, 0.0), Vec3::new(-140.0, -120.0, 0.0), Vec3::new(30.0, -100.0, 0.0)] {
            s.block(Part::Marker, c, Vec3::splat(20.0), 1.0, &mut rng);
        }
        // A marker board lying on the table, 4 mm thick.
        s.rect(Part::Board, Vec3::new(-200.0, -40.0, 4.0), Vec3::X * 60.0, Vec3::Y * 80.0, 1.0, &mut rng, |_| false);
        for _ in 0..400 {
            let p = Vec3::new(rng.next() * 240.0, rng.next() * 190.0, 60.0 + rng.next().abs() * 100.0);
            s.add(Part::Noise, p, Vec3::Z);
        }
        s
    }

    fn assert_object_only(s: &Scene, seg: &Segmentation) {
        assert!(s.kept(seg, Part::Object) >= 0.98, "object kept {}", s.kept(seg, Part::Object));
        assert!(s.kept(seg, Part::Table) <= 0.01, "table kept {}", s.kept(seg, Part::Table));
        for part in [Part::Wall, Part::Marker, Part::Board, Part::Clutter] {
            assert_eq!(s.kept(seg, part), 0.0, "{part:?} kept");
        }
    }

    #[test]
    fn isolates_the_object_with_an_up_hint() {
        let s = scene();
        let seg = segment_object(&s.points, Some(&s.normals), &SegmentConfig::default(), None, Some(Vec3::Z));
        assert_object_only(&s, &seg);
        let support = seg.support.expect("table found");
        assert!(support.normal.dot(Vec3::Z) > 0.999, "{support:?}");
        assert!(support.height_of(Vec3::ZERO).abs() < 0.2, "{support:?}");
        // The table is support, the wall is other.
        let table_support = s.parts.iter().zip(&seg.labels).filter(|(p, l)| **p == Part::Table && **l == SegmentLabel::Support).count();
        assert!(table_support as f32 > 0.98 * s.parts.iter().filter(|p| **p == Part::Table).count() as f32);
    }

    #[test]
    fn isolates_the_object_in_any_frame_without_hints() {
        // Scanner coordinates: arbitrary rotation and offset, no normals, no up hint.
        let r = Quat::from_axis_angle(Vec3::new(0.3, -0.8, 0.5).normalize(), 2.1);
        let s = scene().transformed(r, Vec3::new(120.0, -40.0, 450.0));
        let seg = segment_object(&s.points, None, &SegmentConfig::default(), None, None);
        assert_object_only(&s, &seg);
        assert!(seg.support.unwrap().normal.dot(r * Vec3::Z) > 0.999);
    }

    #[test]
    fn invalid_point_markers_are_ignored() {
        // Some files mark invalid samples with FLT_MAX coordinates.
        let mut s = scene();
        let marker = s.points.len();
        for k in 0..50 {
            s.add(Part::Noise, Vec3::new(f32::MAX, if k % 2 == 0 { f32::MAX } else { -f32::MAX }, f32::MAX), Vec3::Z);
        }
        let seeds = Seeds { positive: vec![Vec3::splat(f32::MAX)], negative: vec![Vec3::new(-f32::MAX, 0.0, 0.0)] };
        let seg = segment_object(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(&seeds), Some(Vec3::Z));
        assert!(seg.labels[marker..].iter().all(|l| *l == SegmentLabel::Other));
        assert_object_only(&s, &seg);
    }

    #[test]
    fn seeds_select_another_object() {
        let s = scene();
        let cfg = SegmentConfig::default();
        let seeds = Seeds { positive: vec![Vec3::new(155.0, -155.0, 40.0)], negative: Vec::new() };
        let seg = segment_object(&s.points, Some(&s.normals), &cfg, Some(&seeds), Some(Vec3::Z));
        assert!(s.kept(&seg, Part::Clutter) >= 0.98, "clutter kept {}", s.kept(&seg, Part::Clutter));
        assert_eq!(s.kept(&seg, Part::Object), 0.0);
        assert_eq!(s.kept(&seg, Part::Marker), 0.0);

        // A negative seed on the dome: the next largest object is taken instead.
        let seeds = Seeds { positive: Vec::new(), negative: vec![Vec3::new(0.0, 0.0, 50.0)] };
        let seg = segment_object(&s.points, Some(&s.normals), &cfg, Some(&seeds), Some(Vec3::Z));
        assert_eq!(s.kept(&seg, Part::Object), 0.0);
        assert!(s.kept(&seg, Part::Clutter) >= 0.98, "clutter kept {}", s.kept(&seg, Part::Clutter));
    }

    #[test]
    fn keeps_a_flat_base_on_the_table() {
        // A 60 x 40 x 30 mm box with its bottom face scanned (for example from a flipped pass)
        // lying flat on the table; the table is hidden under it.
        let mut rng = Lcg(3);
        let mut s = Scene::default();
        let inside = |p: Vec3| (0.0..=60.0).contains(&p.x) && (0.0..=40.0).contains(&p.y);
        s.rect(Part::Table, Vec3::new(-150.0, -150.0, 0.0), Vec3::X * 360.0, Vec3::Y * 340.0, 2.0, &mut rng, inside);
        s.block(Part::Object, Vec3::ZERO, Vec3::new(60.0, 40.0, 30.0), 1.0, &mut rng);
        s.rect(Part::Base, Vec3::new(0.0, 40.0, 0.0), Vec3::X * 60.0, -Vec3::Y * 40.0, 1.0, &mut rng, |_| false);
        let seg = segment_object(&s.points, Some(&s.normals), &SegmentConfig::default(), None, None);
        assert!(s.kept(&seg, Part::Base) >= 0.98, "base kept {}", s.kept(&seg, Part::Base));
        assert!(s.kept(&seg, Part::Object) >= 0.99, "box kept {}", s.kept(&seg, Part::Object));
        // Including the lowest rows of the walls, inside the plane band.
        let low = s.parts.iter().zip(&s.points).zip(&seg.labels).filter(|((p, q), _)| **p == Part::Object && q.z < 1.5);
        let (n, kept) = low.fold((0, 0), |(n, k), (_, l)| (n + 1, k + (*l == SegmentLabel::Object) as usize));
        assert!(n > 100 && kept as f32 >= 0.98 * n as f32, "{kept} of {n} wall-foot points kept");
        assert!(s.kept(&seg, Part::Table) <= 0.01, "table kept {}", s.kept(&seg, Part::Table));
    }

    #[test]
    fn table_under_an_overhang_stays_support() {
        // An L-shaped object: a post with an arm 40 mm above the table; the table shows under it.
        let mut rng = Lcg(9);
        let mut s = Scene::default();
        let under_post = |p: Vec3| (0.0..=20.0).contains(&p.x) && (0.0..=20.0).contains(&p.y);
        s.rect(Part::Table, Vec3::new(-150.0, -150.0, 0.0), Vec3::X * 360.0, Vec3::Y * 320.0, 2.0, &mut rng, under_post);
        s.block(Part::Object, Vec3::ZERO, Vec3::new(20.0, 20.0, 60.0), 1.0, &mut rng);
        s.block(Part::Object, Vec3::new(20.0, 0.0, 40.0), Vec3::new(80.0, 20.0, 10.0), 1.0, &mut rng);
        let seg = segment_object(&s.points, Some(&s.normals), &SegmentConfig::default(), None, None);
        assert!(s.kept(&seg, Part::Object) >= 0.98, "object kept {}", s.kept(&seg, Part::Object));
        assert!(s.kept(&seg, Part::Table) <= 0.01, "table kept {}", s.kept(&seg, Part::Table));
        let under_arm = s.points.iter().zip(&s.parts).zip(&seg.labels).filter(|((p, part), _)| {
            **part == Part::Table && (25.0..100.0).contains(&p.x) && (0.0..20.0).contains(&p.y)
        });
        let (n, support) = under_arm.fold((0, 0), |(n, k), (_, l)| (n + 1, k + (*l == SegmentLabel::Support) as usize));
        assert!(n > 300 && support == n, "{support} of {n} table points under the arm are support");
    }

    #[test]
    fn an_isolated_object_is_not_cut_by_its_own_face() {
        // An already cleaned scan: a box without any table. Its largest face is a plane, but not a
        // support.
        let mut rng = Lcg(5);
        let mut s = Scene::default();
        s.block(Part::Object, Vec3::ZERO, Vec3::new(80.0, 60.0, 30.0), 1.0, &mut rng);
        s.rect(Part::Object, Vec3::new(0.0, 60.0, 0.0), Vec3::X * 80.0, -Vec3::Y * 60.0, 1.0, &mut rng, |_| false);
        let seg = segment_object(&s.points, None, &SegmentConfig::default(), None, None);
        assert!(seg.support.is_none(), "{:?}", seg.support);
        assert_eq!(s.kept(&seg, Part::Object), 1.0);
    }

    #[test]
    fn detached_fragments_are_dropped_and_close_ones_joined() {
        let mut s = scene();
        let mut rng = Lcg(11);
        // A 10 mm piece 5 mm above the dome top (split off by a scan gap) and one 40 mm above
        // it (a ghost fragment).
        s.block(Part::Object, Vec3::new(-5.0, -5.0, 55.0), Vec3::splat(10.0), 0.5, &mut rng);
        s.block(Part::Noise, Vec3::new(-5.0, -5.0, 90.0), Vec3::splat(10.0), 0.5, &mut rng);
        let seg = segment_object(&s.points, None, &SegmentConfig::default(), None, Some(Vec3::Z));
        let piece = |z: f32| s.points.iter().zip(&seg.labels).filter(|(p, l)| p.z >= z && p.z < z + 11.0 && p.x.abs() < 6.0 && **l == SegmentLabel::Object).count();
        assert!(piece(54.0) > 400, "close piece joined: {}", piece(54.0));
        assert_eq!(piece(89.0), 0, "ghost fragment dropped");
        assert!(s.kept(&seg, Part::Object) >= 0.98);
        // Without joining, only the dome is kept.
        let cfg = SegmentConfig { join_gap_mm: 0.0, ..SegmentConfig::default() };
        let seg = segment_object(&s.points, None, &cfg, None, Some(Vec3::Z));
        let close = s.points.iter().zip(&seg.labels).filter(|(p, l)| p.z >= 54.0 && **l == SegmentLabel::Object).count();
        assert_eq!(close, 0);
    }

    /// A z = 0 table with an 80 x 60 x 2 mm plate lying on it (the object), a can (R 25, 60 mm
    /// high), a 30 x 30 x 20 mm marker block starting at x = `block_x` (the plate ends at 40) and
    /// a 200 x 60 mm board standing on edge 10 mm behind the plate.
    fn cut_scene(block_x: f32) -> Scene {
        let mut rng = Lcg(21);
        let mut s = Scene::default();
        let can = Vec3::new(-90.0, -50.0, 0.0);
        let under = move |p: Vec3| {
            (p.x.abs() <= 40.0 && p.y.abs() <= 30.0)
                || ((block_x..=block_x + 30.0).contains(&p.x) && p.y.abs() <= 15.0)
                || (p - can).truncate().length() <= 25.0
                || (p.y - 40.0).abs() < 0.5
        };
        s.rect(Part::Table, Vec3::new(-150.0, -120.0, 0.0), Vec3::X * 300.0, Vec3::Y * 240.0, 2.0, &mut rng, under);
        s.rect(Part::Object, Vec3::new(-40.0, -30.0, 2.0), Vec3::X * 80.0, Vec3::Y * 60.0, 0.5, &mut rng, |_| false);
        for (o, a) in [(Vec3::new(-40.0, -30.0, 0.0), Vec3::X * 80.0), (Vec3::new(40.0, 30.0, 0.0), -Vec3::X * 80.0), (Vec3::new(40.0, -30.0, 0.0), Vec3::Y * 60.0), (Vec3::new(-40.0, 30.0, 0.0), -Vec3::Y * 60.0)] {
            s.rect(Part::Object, o, a, Vec3::Z * 2.0, 0.5, &mut rng, |_| false);
        }
        for k in 0..157 {
            let a = k as f32 / 157.0 * std::f32::consts::TAU;
            let n = Vec3::new(a.cos(), a.sin(), 0.0);
            for z in 0..=60 {
                s.add(Part::Clutter, can + n * 25.0 + Vec3::Z * z as f32, n);
            }
        }
        s.block(Part::Marker, Vec3::new(block_x, -15.0, 0.0), Vec3::new(30.0, 30.0, 20.0), 1.0, &mut rng);
        s.rect(Part::Board, Vec3::new(-100.0, 40.0, 0.0), Vec3::X * 200.0, Vec3::Z * 60.0, 0.5, &mut rng, |_| false);
        s
    }

    fn cut_at(s: &Scene, margin: f32) -> KnownTable {
        let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("a table");
        KnownTable::around(fit.plane, margin, s.points.iter().copied())
    }

    #[test]
    fn find_table_takes_the_table_under_a_plate_not_its_top() {
        // The scene's table is the largest plane.
        let s = cut_scene(44.0);
        let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("table");
        assert_eq!(fit.source, TableSource::Table);
        assert!(fit.plane.normal.dot(Vec3::Z) > 0.9999 && fit.plane.height_of(Vec3::ZERO).abs() < 0.05, "{fit:?}");
        // A plate larger than the table round it: RANSAC finds the plate's top first, and the
        // table below it is taken.
        let mut rng = Lcg(4);
        let mut big = Scene::default();
        let under = |p: Vec3| p.x.abs() <= 100.0 && p.y.abs() <= 75.0;
        big.rect(Part::Table, Vec3::new(-120.0, -95.0, 0.0), Vec3::X * 240.0, Vec3::Y * 190.0, 1.0, &mut rng, under);
        big.rect(Part::Object, Vec3::new(-100.0, -75.0, 3.0), Vec3::X * 200.0, Vec3::Y * 150.0, 1.0, &mut rng, |_| false);
        // A low pad on the plate (relief, a boss) does not make it a board.
        big.block(Part::Object, Vec3::new(-20.0, -20.0, 3.0), Vec3::new(40.0, 40.0, 4.0), 1.0, &mut rng);
        let fit = find_table(&big.points, Some(&big.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("table");
        assert_eq!(fit.source, TableSource::Lowest, "{fit:?}");
        assert!(fit.plane.normal.dot(Vec3::Z) > 0.9999 && fit.plane.height_of(Vec3::ZERO).abs() < 0.05, "{fit:?}");
        // With a 25 mm block standing on it the plate is a board under an object: its top stays.
        big.block(Part::Clutter, Vec3::new(-20.0, -20.0, 7.0), Vec3::new(40.0, 40.0, 21.0), 1.0, &mut rng);
        let fit = find_table(&big.points, Some(&big.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("board");
        assert_eq!(fit.source, TableSource::Table, "{fit:?}");
        assert!(fit.plane.normal.dot(Vec3::Z) > 0.9999 && fit.plane.height_of(Vec3::new(0.0, 0.0, 3.0)).abs() < 0.05, "{fit:?}");
        // In any frame and without normals.
        let r = Quat::from_axis_angle(Vec3::new(0.2, 0.9, -0.3).normalize(), 2.4);
        let turned = cut_scene(44.0).transformed(r, Vec3::new(50.0, 300.0, -20.0));
        let fit = find_table(&turned.points, None, &SegmentConfig::default(), None).expect("table");
        assert!(fit.plane.normal.dot(r * Vec3::Z) > 0.9999, "the normal points to what stands on the table: {fit:?}");
    }

    #[test]
    fn find_table_finds_none_without_a_table() {
        // A closed box scanned on its own: its largest face is no table (what is above covers it).
        let mut rng = Lcg(5);
        let mut s = Scene::default();
        s.block(Part::Object, Vec3::ZERO, Vec3::new(80.0, 60.0, 30.0), 1.0, &mut rng);
        s.rect(Part::Object, Vec3::new(0.0, 60.0, 0.0), Vec3::X * 80.0, -Vec3::Y * 60.0, 1.0, &mut rng, |_| false);
        assert_eq!(find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)), None);
        // A plate with nothing on it.
        let mut flat = Scene::default();
        flat.rect(Part::Object, Vec3::ZERO, Vec3::X * 100.0, Vec3::Y * 80.0, 0.5, &mut rng, |_| false);
        assert_eq!(find_table(&flat.points, Some(&flat.normals), &SegmentConfig::default(), Some(Vec3::Z)), None);
        // The dome scene's own table is one.
        assert!(find_table(&scene().points, None, &SegmentConfig::default(), None).is_some());
    }

    #[test]
    fn after_a_cut_the_flat_plate_is_the_object() {
        let s = cut_scene(44.0);
        let table = cut_at(&s, 0.5);
        let (seg, margin) = segment_on_table_with_margin(&s.points, Some(&s.normals), &SegmentConfig::default(), None, &table);
        let plate_above = s.parts.iter().zip(&s.points).filter(|(p, q)| **p == Part::Object && table.plane.height_of(**q) >= 0.5).count();
        let kept = s.parts.iter().zip(&seg.labels).filter(|(p, l)| **p == Part::Object && **l == SegmentLabel::Object).count();
        assert!(kept as f32 >= 0.98 * plate_above as f32, "{kept} of {plate_above}");
        for part in [Part::Table, Part::Clutter, Part::Marker, Part::Board] {
            assert_eq!(s.kept(&seg, part), 0.0, "{part:?} kept");
        }
        assert!(margin > 1.5, "the plate wins clearly: {margin}");
        // The board standing on edge would win on size and place, were it allowed.
        let board = s.parts.iter().filter(|p| **p == Part::Board).count();
        assert!(board > kept, "{board} board points");
        // No contact ring: support is exactly what is below the margin, the object all above it.
        for ((q, l), p) in s.points.iter().zip(&seg.labels).zip(&s.parts) {
            let h = table.plane.height_of(*q);
            assert_eq!(*l == SegmentLabel::Support, h < 0.5, "{p:?} at {h}");
        }
        assert_eq!(seg.support, Some(table.plane));
    }

    #[test]
    fn after_a_cut_the_choice_does_not_depend_on_where_the_clutter_stands() {
        for block_x in [42.0, 44.0, 48.0] {
            let s = cut_scene(block_x);
            let table = cut_at(&s, 0.5);
            let seg = segment_on_table(&s.points, None, &SegmentConfig::default(), None, &table);
            assert_eq!(s.kept(&seg, Part::Marker), 0.0, "block at {block_x} joined the plate");
            assert!(s.kept(&seg, Part::Object) > 0.95, "block at {block_x}: plate kept {}", s.kept(&seg, Part::Object));
        }
        // Seeds still choose: a click on the can keeps the can.
        let s = cut_scene(44.0);
        let table = cut_at(&s, 0.5);
        let seeds = Seeds { positive: vec![Vec3::new(-90.0, -25.0, 30.0)], negative: Vec::new() };
        let seg = segment_on_table(&s.points, None, &SegmentConfig::default(), Some(&seeds), &table);
        assert!(s.kept(&seg, Part::Clutter) > 0.98 && s.kept(&seg, Part::Object) == 0.0);
    }

    /// Points every `step` mm on the ring r0..=r1 round (cx, cy) at height z, normal +Z; with
    /// `front` only the half y < cy (what a scanner in front sees of a desk).
    #[allow(clippy::too_many_arguments)]
    fn ring(s: &mut Scene, part: Part, c: Vec2, r0: f32, r1: f32, z: f32, step: f32, front: bool, skip: impl Fn(Vec3) -> bool) {
        let n = (r1 / step).ceil() as i32;
        for i in -n..=n {
            for j in -n..=n {
                let q = Vec2::new(i as f32, j as f32) * step;
                let p = Vec3::new(c.x + q.x, c.y + q.y, z);
                if (r0..=r1).contains(&q.length()) && (!front || q.y < 0.0) && !skip(p) {
                    s.add(part, p, Vec3::Z);
                }
            }
        }
    }

    /// The side of a cylinder of radius `r` round (cx, cy) from `z0` to `z1`, normals out,
    /// about `step` mm apart; with `front` only the half y < cy.
    #[allow(clippy::too_many_arguments)]
    fn side(s: &mut Scene, part: Part, c: Vec2, r: f32, z0: f32, z1: f32, step: f32, front: bool) {
        let around = (std::f32::consts::TAU * r / step).ceil() as usize;
        let up = ((z1 - z0) / step).ceil() as usize;
        for k in 0..around {
            let a = k as f32 / around as f32 * std::f32::consts::TAU;
            let n = Vec3::new(a.cos(), a.sin(), 0.0);
            if front && n.y >= 0.0 {
                continue;
            }
            for h in 0..=up {
                s.add(part, Vec3::new(c.x, c.y, 0.0) + n * r + Vec3::Z * (z0 + (z1 - z0) * h as f32 / up as f32), n);
            }
        }
    }

    /// A turntable (radius `tr`, top at z = 30) on a desk (z = 0), seen from the front: the front
    /// half of its side wall and of the desk out to `desk`; a cylinder (radius `r`, `h` high)
    /// stands in its middle.
    fn turntable(tr: f32, desk: f32, r: f32, h: f32) -> Scene {
        let mut s = Scene::default();
        let o = Vec2::ZERO;
        ring(&mut s, Part::Table, o, tr, desk, 0.0, 1.0, true, |_| false);
        side(&mut s, Part::Board, o, tr, 0.0, 30.0, 1.0, true);
        ring(&mut s, Part::Board, o, 0.0, tr, 30.0, 1.0, false, |p| p.truncate().length() < r);
        side(&mut s, Part::Object, o, r, 30.0, 30.0 + h, 1.0, false);
        ring(&mut s, Part::Object, o, 0.0, r, 30.0 + h, 1.0, false, |_| false);
        s
    }

    /// What the cut keeps of `part` (share of its points above the margin) after isolation.
    fn kept_after_cut(s: &Scene, fit: &TableFit, part: Part) -> f32 {
        let table = KnownTable::around(fit.plane, 0.5, s.points.iter().copied());
        let seg = segment_on_table(&s.points, Some(&s.normals), &SegmentConfig::default(), None, &table);
        let above = |p: &Vec3| table.plane.height_of(*p) >= 0.5;
        let total = s.parts.iter().zip(&s.points).filter(|(q, p)| **q == part && above(p)).count();
        let kept = s.parts.iter().zip(&seg.labels).filter(|(q, l)| **q == part && **l == SegmentLabel::Object).count();
        kept as f32 / total.max(1) as f32
    }

    #[test]
    fn a_turntable_top_stays_up_with_the_desk_and_its_wall_in_view() {
        // The desk and the turntable's wall below its top outnumber the object on it; the up hint
        // (and the points over the turntable) still say which way is up.
        for (tr, desk, r, h) in [(60.0, 90.0, 20.0, 40.0), (100.0, 130.0, 25.0, 50.0), (100.0, 130.0, 40.0, 80.0)] {
            let s = turntable(tr, desk, r, h);
            let below = s.parts.iter().filter(|p| **p == Part::Table).count() + s.points.iter().zip(&s.parts).filter(|(p, q)| **q == Part::Board && p.z < 25.0).count();
            let above = s.parts.iter().filter(|p| **p == Part::Object).count();
            if r < 30.0 {
                assert!(below > above, "the scene has more points below the turntable top ({below}) than above ({above})");
            }
            for hint in [Some(Vec3::Z), None] {
                let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), hint).unwrap_or_else(|| panic!("tr {tr}, hint {hint:?}: no table"));
                assert!(fit.plane.normal.dot(Vec3::Z) > 0.999 && fit.plane.height_of(Vec3::new(0.0, 0.0, 30.0)).abs() < 0.05, "tr {tr}, hint {hint:?}: {fit:?}");
                assert_eq!(fit.source, TableSource::Table);
                assert!(kept_after_cut(&s, &fit, Part::Object) >= 0.98, "tr {tr}: the object is kept");
                assert_eq!(kept_after_cut(&s, &fit, Part::Board), 0.0, "tr {tr}: the turntable goes");
            }
        }
    }

    #[test]
    fn a_board_or_turntable_under_the_object_is_the_table() {
        // A disc (R 100, top at h) on the table with only a 20 mm ring of table round it, and a
        // 40 mm box standing on the disc: the disc's top is the table, not the table below it.
        for h in [2.0f32, 3.0, 6.0, 25.0] {
            let mut rng = Lcg(17);
            let mut s = Scene::default();
            ring(&mut s, Part::Table, Vec2::ZERO, 100.5, 120.0, 0.0, 1.0, false, |_| false);
            side(&mut s, Part::Board, Vec2::ZERO, 100.0, 0.0, h, 1.0, false);
            let under_box = |p: Vec3| (-20.0..=20.0).contains(&p.x) && (-20.0..=20.0).contains(&p.y);
            ring(&mut s, Part::Board, Vec2::ZERO, 0.0, 100.0, h, 1.0, false, under_box);
            s.block(Part::Object, Vec3::new(-20.0, -20.0, h), Vec3::splat(40.0), 1.0, &mut rng);
            let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).unwrap_or_else(|| panic!("h {h}: no table"));
            assert_eq!(fit.source, TableSource::Table, "h {h}: {fit:?}");
            assert!(fit.plane.normal.dot(Vec3::Z) > 0.999 && fit.plane.height_of(Vec3::new(0.0, 0.0, h)).abs() < 0.1, "h {h}: {fit:?}");
            assert!(kept_after_cut(&s, &fit, Part::Object) >= 0.98, "h {h}: the box is kept");
            assert_eq!(kept_after_cut(&s, &fit, Part::Board), 0.0, "h {h}: the disc goes");
            assert_eq!(kept_after_cut(&s, &fit, Part::Table), 0.0, "h {h}: the table goes");
        }
    }

    #[test]
    fn after_a_cut_a_part_split_by_a_scan_gap_stays_whole() {
        // A box (60 x 10 x 40 mm) on the table and a curved sheet hanging from 1.8 mm beyond its
        // back top edge down to a tip 1.2 mm above the table: one part with a scan gap wider than
        // the link distance; the sheet's tip dips to the cut at a single point. A marker block
        // stands 1.95 mm in front of the box: another object.
        let mut rng = Lcg(31);
        let mut s = Scene::default();
        let block_y = -1.95;
        let under = |p: Vec3| ((-15.0..=15.0).contains(&p.x) && (block_y - 30.0..=block_y).contains(&p.y)) || ((0.0..=10.0).contains(&p.y) && p.x.abs() <= 30.0);
        s.rect(Part::Table, Vec3::new(-100.0, -100.0, 0.0), Vec3::X * 200.0, Vec3::Y * 200.0, 2.0, &mut rng, under);
        s.block(Part::Object, Vec3::new(-30.0, 0.0, 0.0), Vec3::new(60.0, 10.0, 40.0), 1.0, &mut rng);
        // The sheet: a quarter cylinder (R 38.8 about the x axis through y = 11.8, z = 1.2),
        // narrowing from 60 mm at the top to a tip at the bottom.
        let (axis, r) = (Vec3::new(0.0, 11.8, 1.2), 38.8f32);
        let rows = (std::f32::consts::FRAC_PI_2 * r / 0.5) as usize;
        for k in 0..=rows {
            let t = k as f32 / rows as f32;
            let a = t * std::f32::consts::FRAC_PI_2;
            let normal = Vec3::new(0.0, a.sin(), a.cos());
            let half = 30.0 * (1.0 - t);
            for i in 0..=((2.0 * half / 0.5) as usize) {
                s.add(Part::Base, axis + normal * r + Vec3::X * (-half + 0.5 * i as f32), normal);
            }
        }
        s.block(Part::Marker, Vec3::new(-15.0, block_y - 30.0, 0.0), Vec3::new(30.0, 30.0, 20.0), 1.0, &mut rng);
        let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("table");
        assert!(kept_after_cut(&s, &fit, Part::Object) >= 0.98, "the box is kept: {}", kept_after_cut(&s, &fit, Part::Object));
        assert!(kept_after_cut(&s, &fit, Part::Base) >= 0.98, "the hanging sheet joins it: {}", kept_after_cut(&s, &fit, Part::Base));
        assert_eq!(kept_after_cut(&s, &fit, Part::Marker), 0.0, "the block standing 1.95 mm away stays apart");
    }

    #[test]
    fn select_and_isolate_return_object_points() {
        let s = scene();
        let cloud = PointCloud::from_points(
            s.points.iter().zip(&s.normals).map(|(p, n)| scancraft_core::Point3D::new(p.to_array()).with_normal(n.to_array())).collect(),
        );
        let object = isolate_object(&cloud, &SegmentConfig::default(), None, Some(Vec3::Z));
        let expected = segment_object(&s.points, Some(&s.normals), &SegmentConfig::default(), None, Some(Vec3::Z));
        assert_eq!(object.len(), expected.count(SegmentLabel::Object));
        assert_eq!(expected.select(&s.parts, SegmentLabel::Object).len(), object.len());
    }
}
