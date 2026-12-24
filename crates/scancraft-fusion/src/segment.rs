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
//!    again without a plane. So does a plane that is not flat (its band is spread over the whole
//!    band: a tangent or chord of a dome, cylinder or ball) or that has a wall under its
//!    boundary (the side of a plate whose face it is): [`segment_object_checked`].
//! 7. [`segment_object_checked`] also says when the plane taken for a table may still be the part's
//!    own face ([`Unsure`]): a plate's side shows under the plane, or the part is under a third
//!    of the pass and the plane does not reach beyond the part's convex hull. The app can show
//!    it before the choice is used.
//!
//! [`segment_object_checked`] first looks for a **clear table** (the module `clear_table`): the plane
//! [`find_table`] gives, when it is flat, has no wall under its edge and is seen all round beyond
//! what stands on it. Then the pass is split as after a Plane Cut, 0.5 mm above the table, and the
//! part's lowest rows are given back. A raised plate (a turntable or a board over the table) is
//! kept with the part and named ([`Unsure::RaisedPlate`]); an exclude click on it removes it. The
//! steps above decide only where that finds no clear table.
//!
//! In step 4 a flat piece lying on the support plane (a plate on the table) can be the object, as
//! it can after a Plane Cut ([`segment_on_table`]).

use crate::cluster::{cell_components, principal_axes, principal_spread, usable, voxel_key};
use crate::plane::{fit_plane_lsq, ransac_plane, refine_plane, NormalOrientation, Plane, PlaneSearch};
use glam::{Vec2, Vec3};
use scancraft_core::PointCloud;
use std::collections::{HashMap, HashSet};
use std::hash::{BuildHasher, Hasher};

mod clear_table;
mod gaps;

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
    /// [`segment_on_table`] takes a link this long only between points that both stand above the
    /// cut band (`margin + RESTING_MM`), and never for a fragment whose close approach reaches
    /// down to the band.
    pub join_gap_mm: f32,
    /// [`segment_on_table`]: the join gap near the cut plane after a plane cut. Small, so a
    /// marker block or table speckle near the cut is not taken with the part; a fragment that
    /// comes down to the cut joins within this, however high the rest of it stands.
    pub cut_join_gap_mm: f32,
    /// [`segment_on_table`]: points closer than this are one piece. A marker block 2 mm from the
    /// part stays apart; a part with scan gaps wider than this falls into pieces (fragments
    /// rejoin within `cut_join_gap_mm` near the cut, or transitively within `join_gap_mm` above).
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
    segment_object_checked(points, normals, cfg, seeds, up_hint).segmentation
}

/// What [`segment_object_checked`] found out about the plane it tried first.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PlaneEvidence {
    /// Points within the band round the plane.
    pub band_points: usize,
    /// ...of them outside the silhouette of what stands on it.
    pub band_outside: usize,
    /// ...of them outside the convex hull of what stands on it (a part with features spread over
    /// a plate has the plate inside its hull; a table reaches beyond it).
    pub band_outside_hull: usize,
    /// Points below the band.
    pub below_points: usize,
    /// Share of the band points within 0.5 mm of the plane (a curved part's chord band is
    /// spread over the whole band, a table is not).
    pub flat_share: f32,
    /// Share of the band's outer boundary with a wall under it (a plate's side, which a table
    /// has not).
    pub walled: f32,
    /// Boundary cells of the band region (what `walled` is a share of).
    pub boundary_cells: usize,
    /// The plane tried.
    pub plane: Option<SupportPlane>,
}

impl PlaneEvidence {
    /// Share of the band outside the convex hull of what stands on the plane: near 1 for a table
    /// (it reaches far beyond the object), low for the face of a plate or base (the band lies
    /// under the part, whose features are spread over it). The hull, not the silhouette: sparse
    /// bosses at the corners of a plate leave most of its face outside their silhouette.
    pub fn outside_share(&self) -> f32 {
        self.band_outside_hull as f32 / self.band_points.max(1) as f32
    }
}

/// Why [`segment_object_checked`] could not be sure it took the right plane for a table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsure {
    /// The plane's boundary has a wall under it on a good part of its length: the plane may be the
    /// face of a plate, not a table.
    PlateEdge,
    /// The plane's band lies mostly under the kept piece's convex hull (it does not reach beyond
    /// the part) and the part is under a third of the pass: a plate or base with no table
    /// under it looks the same as a table.
    OnlyThePlane,
    /// Another piece was nearly as good a choice for the object (without seeds): a clean part
    /// of several pieces, or a second object on the table. Also when no table was found and more
    /// than `UNSURE_LEFT_OUT` of the pass was left out all the same.
    CloseCall,
    /// A flat piece lying on the table was taken for the object (a plate), and a piece that is not
    /// flat was left out: a mat or board beside the part looks the same.
    LyingFlat,
    /// The object stands on a raised plate (a turntable, a board) that is kept with it: a flange
    /// with a hub looks the same, so only the user can say that the plate goes. Not a doubt about
    /// the table, so [`whole_by_default`] does not count it.
    RaisedPlate,
    /// The object was cut from a plane no larger than a part, and nothing says that it is a table: a
    /// table with one part on it, or a plate with a hub whose side was not seen.
    /// [`whole_by_default`] does not count it.
    BareTable,
    /// A piece across a strip that was not seen was kept with the object, because the surface goes
    /// on in it: a part crossed by a dark line, or another object of the same height beside it.
    /// [`whole_by_default`] does not count it.
    Joined,
}

/// Result of [`segment_object_checked`].
#[derive(Debug, Clone, PartialEq)]
pub struct Checked {
    pub segmentation: Segmentation,
    /// Evidence of the plane tried first, if one was found.
    pub plane: Option<PlaneEvidence>,
    /// Set when the plane taken as a support may be a face of the object.
    pub unsure: Option<Unsure>,
}

/// A support plane is flat: at least this share of its band lies within one slice of `FLAT_SLICE_MM`. A
/// chord or tangent band of a curved part (dome, cylinder, ball) is spread over the whole band.
pub const MIN_FLAT_SHARE: f32 = 0.6;
/// A plane whose band boundary is walled on at least this share of its length (and has at least
/// `MIN_WALL_CELLS` boundary cells) is the face of a plate (a plate's side shows under its
/// edge), not a table...
pub const MAX_WALLED: f32 = 0.5;
pub const MIN_WALL_CELLS: usize = 8;
/// ...and from this share on the plane is taken for a table, but marked unsure.
pub const UNSURE_WALLED: f32 = 0.4;
/// The best piece must beat the best piece left out by this factor in size for the choice to be
/// sure (a size ratio; the app's `isolation::UNSURE_MARGIN` is a score ratio after a cut).
const CLOSE_CALL_SIZE_RATIO: f32 = 1.5;
/// Without a table the largest piece is a guess: with more than this share of the points outside it
/// (a second object, or a table that could not be told from one) it is not taken silently.
const UNSURE_LEFT_OUT: f32 = 0.25;
/// ...and when a piece with at least this share of its points stands inside it (`left_inside`), by at least
/// this share of its size from every side, the pass stays whole.
const INSIDE_SHARE: f32 = 0.01;
const INSIDE_DEPTH: f32 = 0.15;
/// A flat piece lying on the support plane is taken as the object (a plate on the table), but
/// marked unsure when a piece that is not flat and not part of it has at least this share of its
/// size: it may be the part, and the flat piece a mat or board beside it.
const LYING_RIVAL_SHARE: f32 = 0.2;
/// The same on a clear table ([`clear_table`]), where the plate is seen whole: a marker block
/// beside a small plate has about 20 % of its points and is no rival.
const CUT_RIVAL_SHARE: f32 = 0.4;
/// Taking nothing but a plane away from a pass is unsure when it keeps less than this share...
pub const UNSURE_KEPT_SHARE: f32 = 0.3;
/// ...unless the plane is a table: a table reaches far beyond what stands on it, so at least this
/// share of its band lies outside the convex hull of the kept piece (measured on the 33 synthetic
/// scenes, where the part is under 30 %: tables 0.84 where they are seen only 28 mm round the
/// part, 0.93 and more beside a dome, a real table more; the face of a plate or base 0.39 for the
/// perforated grille, 0 for features spread over the plate: it lies under the part and hardly
/// extends beyond it; tables of passes that keep 30 % or more are 0.67-0.76 and not asked).
/// Clutter on the table is no evidence: a part alone on an empty desk has none.
pub const TABLE_OUTSIDE_SHARE: f32 = 0.75;
/// With an unsure plane (`Unsure::OnlyThePlane`, `Unsure::PlateEdge`) that keeps less than this
/// share of the pass, the default is the whole pass ([`whole_by_default`]): cutting away most of
/// a pass on a doubtful plane loses the part when the plane is the part's own face.
pub const WHOLE_BELOW_SHARE: f32 = 0.5;

/// Whether the safe default for an unsure choice is to keep the whole pass: the plane taken for a
/// table may be the part's own face (`OnlyThePlane`, `PlateEdge`) and most of the pass would go.
/// Keeping too much costs the user one cut (Plane Cut, Isolate Object); losing the part costs the
/// scan. The other doubts (`CloseCall`, `LyingFlat`) already took the larger choice.
pub fn whole_by_default(unsure: Option<Unsure>, kept: usize, total: usize) -> bool {
    matches!(unsure, Some(Unsure::OnlyThePlane | Unsure::PlateEdge)) && (kept as f32) < WHOLE_BELOW_SHARE * total as f32
}

/// [`segment_object`], and how sure it is: a plane is taken for a support only when it is flat,
/// reaches beyond what stands on it, has little below it and no wall under its edge. Passes
/// that hold only the object (already cleaned, a Revo Fused export) have no such plane and are
/// kept whole; where the plane may still be a plate (`Unsure`), the labels are the same as with
/// a table but the result says so.
pub fn segment_object_checked(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, seeds: Option<&Seeds>, up_hint: Option<Vec3>) -> Checked {
    let none = Seeds::default();
    let seeds = seeds.unwrap_or(&none);
    let found = checked(points, normals, cfg, seeds, up_hint);
    // "Not this" is not "nothing", and "this" is something.
    if !(seeds.positive.is_empty() && seeds.negative.is_empty()) && found.segmentation.count(SegmentLabel::Object) == 0 {
        return clear_table::pieces_clicked(points, cfg, seeds).unwrap_or(found);
    }
    found
}

fn checked(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, seeds: &Seeds, up_hint: Option<Vec3>) -> Checked {
    let normals = normals.filter(|n| n.len() == points.len());
    let up = up_hint.and_then(|u| u.try_normalize());
    let clear = clear_table::find(points, normals, cfg, up);
    if seeds.positive.is_empty() && seeds.negative.is_empty() {
        match clear {
            clear_table::Verdict::Table(t) => return clear_table::isolate(points, normals, cfg, seeds, t),
            clear_table::Verdict::Whole(e, why, _) => return keep_whole(points, Some(e), why),
            clear_table::Verdict::Plate(e) => {
                // The plane is the part's own face, so nothing is cut; but the pass does not hold
                // the part alone: loose clutter beside it stays out ([`clear_table::plate_pieces`]).
                return clear_table::plate_pieces(points, normals, cfg, e).unwrap_or_else(|| Checked { unsure: None, ..keep_whole(points, Some(e), Unsure::PlateEdge) });
            }
            clear_table::Verdict::Unclear => {}
        }
    } else if let Some(c) = clear_table::with_clicks(points, normals, cfg, seeds, clear) {
        return c;
    }
    let mut evidence = None;
    if let Some(plane) = find_support(points, normals, cfg, up, seeds) {
        let split = split(points, normals, cfg, seeds, Some(plane));
        let outside = split.band_outside as f32;
        let e = PlaneEvidence { band_points: split.band_points, band_outside: split.band_outside, band_outside_hull: split.band_outside_hull, below_points: split.below_points, flat_share: split.flat_share, walled: split.walled, boundary_cells: split.boundary_cells, plane: Some(plane) };
        evidence = Some(e);
        let all_round = |labels: &[SegmentLabel]| e.outside_share() >= TABLE_OUTSIDE_SHARE && clear_table::seen_all_round(points, &plane, labels, cfg.plane_band_mm, cfg.silhouette_cell_mm);
        // Seeds are the user's say on what the object is: the plane is then judged as before
        // (a table with its edge showing still is one), only the automatic choice is conservative.
        let seeded = !seeds.positive.is_empty() || !seeds.negative.is_empty();
        let walled = !seeded && e.boundary_cells >= MIN_WALL_CELLS && e.walled >= MAX_WALLED;
        let curved = !seeded && e.flat_share < MIN_FLAT_SHARE;
        if split.band_outside >= cfg.min_support_points
            && outside >= cfg.min_support_share * split.band_points as f32
            && split.below_points as f32 <= cfg.max_below_share * outside
            && !curved
            && !walled
        {
            let unsure = unsure_support(&split.segmentation, &e)
                .or(split.joined.then_some(Unsure::Joined))
                .or(split.flat_rival.then_some(Unsure::LyingFlat))
                .or((split.margin < CLOSE_CALL_SIZE_RATIO).then_some(Unsure::CloseCall))
                // The clear-table search did not confirm this plane: unless it is seen all round what
                // stands on it, the cut is not silent.
                .or((!seeded && split.segmentation.count(SegmentLabel::Object) > 0 && !all_round(&split.segmentation.labels)).then_some(Unsure::OnlyThePlane));
            return Checked { segmentation: split.segmentation, plane: evidence, unsure };
        }
        // Refused, but not because it looks like the part's own face: it reaches far beyond what
        // stands on it and has no wall under its edge (a table that is not flat, for example).
        // Then the table is still in the pass, and the result says so.
        if !seeded && e.walled < UNSURE_WALLED && e.boundary_cells >= MIN_WALL_CELLS && 5 * split.band_points >= points.len() && all_round(&split.segmentation.labels) {
            return keep_whole(points, evidence, Unsure::OnlyThePlane);
        }
        log::debug!(
            "segment: plane is not a support ({} band points, {} outside the object, {} below, flat {:.2}, walled {:.2})",
            split.band_points,
            split.band_outside,
            split.below_points,
            e.flat_share,
            e.walled
        );
    }
    let whole = split(points, normals, cfg, seeds, None);
    let clicked = !seeds.positive.is_empty() || !seeds.negative.is_empty();
    if !clicked && left_inside(points, &whole.segmentation.labels, cfg) {
        return keep_whole(points, evidence, Unsure::CloseCall);
    }
    let (kept, seen) = (whole.segmentation.count(SegmentLabel::Object), points.iter().filter(|p| usable(**p)).count());
    let much_left_out = !clicked && kept > 0 && ((seen - kept) as f32) > UNSURE_LEFT_OUT * seen as f32;
    let unsure = (whole.margin < CLOSE_CALL_SIZE_RATIO || much_left_out).then_some(Unsure::CloseCall).or(whole.joined.then_some(Unsure::Joined));
    Checked { segmentation: whole.segmentation, plane: evidence, unsure }
}

/// Whether a piece that was left out stands inside the kept one. In a turntable pass the still surroundings
/// are smeared to a ring with far more points than the object in its middle.
fn left_inside(points: &[Vec3], labels: &[SegmentLabel], cfg: &SegmentConfig) -> bool {
    let axes: Vec<Vec3> = (0..27).map(|k| Vec3::new((k / 9 - 1) as f32, (k / 3 % 3 - 1) as f32, (k % 3 - 1) as f32)).skip(14).map(Vec3::normalize).collect();
    let mut reach = vec![(f32::INFINITY, f32::NEG_INFINITY); axes.len()];
    let (mut kept, mut out) = (0, Vec::new());
    for (i, p) in points.iter().enumerate().filter(|(_, p)| usable(**p)) {
        if labels[i] != SegmentLabel::Object {
            out.push(i);
            continue;
        }
        kept += 1;
        for (r, a) in reach.iter_mut().zip(&axes) {
            let h = a.dot(*p);
            *r = (r.0.min(h), r.1.max(h));
        }
    }
    let (label, sizes) = linked_pieces(points, &out, cfg.cut_link_mm.max(0.05));
    let mut centre = vec![Vec3::ZERO; sizes.len()];
    out.iter().zip(&label).for_each(|(&i, &c)| centre[c] += points[i] / sizes[c] as f32);
    let least = cfg.min_object_points.max((INSIDE_SHARE * kept as f32) as usize);
    // Well inside: not beside a flat face, where a slab of a few directions reaches past the surface.
    let inside = |c: Vec3| axes.iter().zip(&reach).all(|(a, r)| (a.dot(c) - r.0).min(r.1 - a.dot(c)) > INSIDE_DEPTH * (r.1 - r.0));
    (0..sizes.len()).any(|c| sizes[c] >= least && inside(centre[c]))
}

/// The whole pass as the object, with the reason.
fn keep_whole(points: &[Vec3], plane: Option<PlaneEvidence>, why: Unsure) -> Checked {
    let labels = points.iter().map(|p| if usable(*p) { SegmentLabel::Object } else { SegmentLabel::Other }).collect();
    Checked { segmentation: Segmentation { labels, support: None }, plane, unsure: Some(why) }
}

/// Whether taking `seg`'s plane for a table is unsure (see [`Unsure`]).
fn unsure_support(seg: &Segmentation, e: &PlaneEvidence) -> Option<Unsure> {
    if e.boundary_cells >= MIN_WALL_CELLS && e.walled >= UNSURE_WALLED {
        return Some(Unsure::PlateEdge);
    }
    seg.support?;
    let total = seg.labels.len().max(1) as f32;
    let kept = seg.count(SegmentLabel::Object) as f32;
    (kept < UNSURE_KEPT_SHARE * total && e.outside_share() < TABLE_OUTSIDE_SHARE).then_some(Unsure::OnlyThePlane)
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
/// With the "more may lie beside it" exception at least this share of the points below the plane
/// must lie outside its footprint: the desk round a turntable or board reaches beside the top,
/// while the body below the top face of an object scanned without a table projects onto that
/// face's own outline.
const MIN_BESIDE_SHARE: f32 = 0.25;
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
/// facing it are preferred unless one twice as large faces elsewhere (and if the preferred plane
/// is no table, the other candidate is tried too). When a flat surface lies more than 1.5 mm below
/// that plane and reaches under it, and nothing tall (10 mm) stands on the plane, the plane was
/// the top of a flat part lying on the table, and the lowest such surface is taken; with something
/// standing on it the plane is a board or a turntable and stays. `None` when the plane is no table:
/// too small, much of the scan below it (unless that lies beside the plane's footprint, not under
/// it: the desk round a turntable, a face of the object itself has its body under its own
/// outline), nothing (or only a small minority of the points off the plane) standing on it, or
/// covered by what is above it (a face of an object scanned without its table). The normal points
/// to the side holding what stands over the plane's own footprint, else along `up_hint` when the
/// plane faces it, else to the side holding more points over the plane.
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
    let up = up_hint.and_then(|u| u.try_normalize());
    let free = search(None);
    let hinted = up.and_then(|u| search(Some(u)));
    let mut candidates: Vec<Plane> = match (hinted, free) {
        (Some(h), Some(f)) if f.inliers > 2 * h.inliers => vec![f.plane, h.plane],
        (Some(h), Some(f)) => vec![h.plane, f.plane],
        (Some(h), None) => vec![h.plane],
        (None, Some(f)) => vec![f.plane],
        (None, None) => return None,
    };
    let centroid = sample.iter().copied().sum::<Vec3>() / sample.len() as f32;
    if candidates.len() == 2 && same_plane(candidates[0], candidates[1], centroid) {
        candidates.pop();
    }

    // Refining and the height histogram work on the points themselves (a stride sample).
    let stride = (points.len() / DENSE_POINTS).max(1);
    let dense: Vec<(Vec3, Vec3)> = (0..points.len()).step_by(stride).filter(|&i| usable(points[i])).map(|i| (points[i], normals.map_or(Vec3::ZERO, |n| n[i]))).collect();
    candidates.into_iter().enumerate().find_map(|(idx, candidate)| {
        let fit = evaluate_table_candidate(candidate, &sample, &dense, cfg, up)?;
        if idx > 0 && up.is_some_and(|u| fit.plane.normal.dot(u).abs() < cfg.min_up) && fit.source == TableSource::Table && !is_clear_table(&fit.plane, &sample, &dense, cfg) {
            return None;
        }
        Some(fit)
    })
}

/// A safety net for Plane Cut: the cut at `margin_mm` through `plane` would delete more than this
/// share of `points`...
pub const FACE_DELETED_SHARE: f32 = 0.5;
/// ...and more than this share of what it deletes is the scan's own body below the plane: points
/// more than [`FACE_DEEP_MM`] down, and not part of a surface parallel to the plane (see
/// [`FACE_FLAT_COS`]).
pub const FACE_DEEP_SHARE: f32 = 0.6;
pub const FACE_DEEP_MM: f32 = 3.0;
/// A point more than [`FACE_DEEP_MM`] below the plane whose normal points this nearly along it
/// (|cos|, 25.8°) belongs to a surface lying under the plane, parallel to it: the desk round a
/// turntable, a board on a table. That is another support, not the body of the face: the cut
/// deletes the desk with the turntable, as the user wants, so those points do not count as the
/// body. A body's sides are not parallel (a tapered body's walls are near-vertical, their |cos|
/// well below this).
pub const FACE_FLAT_COS: f32 = 0.9;

/// Whether the cut at `margin_mm` through `plane` would take the scan's own body with it: more
/// than [`FACE_DELETED_SHARE`] of `points` go, and more than [`FACE_DEEP_SHARE`] of those are
/// body: more than [`FACE_DEEP_MM`] below the plane and not a surface parallel to it
/// ([`FACE_FLAT_COS`]; `normals` in the same order as `points`, none of them parallel when
/// `None`). Plane Cut's safety net: [`find_table`]'s heuristics can still take the flat top of an
/// object whose body widens below it for a table, and the cut would then delete most of the
/// object (measured 78 % body deep on that shape). A table's own points are the surface and its
/// noise, near the plane; the desk round a turntable (or a board's table) is more than 3 mm down,
/// but parallel to the plane, so a turntable's top stays a table however much desk is in view
/// (measured 17-32 % body deep, against 60 % when every deep point counted).
pub fn cut_deletes_its_body(points: &[Vec3], normals: Option<&[Vec3]>, plane: &SupportPlane, margin_mm: f32) -> bool {
    let normals = normals.filter(|n| n.len() == points.len());
    let (mut deleted, mut body) = (0usize, 0usize);
    for (i, p) in points.iter().enumerate() {
        let h = plane.height_of(*p);
        if h < margin_mm {
            deleted += 1;
            if h < -FACE_DEEP_MM {
                let flat = normals.is_some_and(|n| {
                    let n = n[i];
                    let len = n.length();
                    len > 1e-6 && n.dot(plane.normal).abs() >= FACE_FLAT_COS * len
                });
                body += (!flat) as usize;
            }
        }
    }
    deleted as f32 > FACE_DELETED_SHARE * points.len() as f32 && body as f32 > FACE_DEEP_SHARE * deleted as f32
}

fn negate_plane(plane: Plane) -> Plane {
    Plane { normal: -plane.normal, d: -plane.d }
}

fn same_plane(a: Plane, b: Plane, at: Vec3) -> bool {
    let dot = a.normal.dot(b.normal);
    dot.abs() > 0.995 && b.abs_distance(at - a.normal * a.distance(at)) < 2.0
}

/// Refines a RANSAC candidate, chooses which side faces the object, and validates it as a table.
fn evaluate_table_candidate(candidate: Plane, sample: &[Vec3], dense: &[(Vec3, Vec3)], cfg: &SegmentConfig, up: Option<Vec3>) -> Option<TableFit> {
    let mut plane = refine_facing(dense, refine_plane(sample, candidate, &[2.0, 1.5, 1.2]).unwrap_or(candidate));
    // Which side is up: when enough points stand clearly (> 5 mm) inside the plane's own
    // footprint (a desk or a turntable wall beside the plane says nothing), keep that side even if
    // the table is tilted past 90 degrees against `up` (requiring > 2:1 when overriding `up`);
    // otherwise keep `up`'s side when the plane faces it.
    let toward_up = up.filter(|u| plane.normal.dot(*u).abs() >= cfg.min_up);
    if let Some(u) = toward_up {
        if plane.normal.dot(u) < 0.0 {
            plane = negate_plane(plane);
        }
    }
    let footprint = Footprint::new(&plane, on_plane(dense, plane), cfg.silhouette_cell_mm);
    let over = |side: f32, inside: bool, min_dist: f32| {
        dense.iter().filter(|(p, _)| plane.distance(*p) * side > min_dist && (!inside || footprint.covers_inside(*p, 3))).count()
    };
    let min_over = (dense.len() / 100).max(50);
    let (mut above_in, mut below_in) = (over(1.0, true, 5.0), over(-1.0, true, 5.0));
    if toward_up.is_none() && above_in + below_in < min_over {
        (above_in, below_in) = (over(1.0, true, cfg.plane_band_mm), over(-1.0, true, cfg.plane_band_mm));
    }
    let decided_inside = above_in + below_in >= min_over && (toward_up.is_none() || below_in > 2 * above_in || above_in > 2 * below_in);
    let flip = if decided_inside {
        below_in > above_in
    } else if toward_up.is_some() {
        false
    } else {
        let (a, b) = (over(1.0, false, 5.0), over(-1.0, false, 5.0));
        if a + b > 0 { b > a } else { over(-1.0, false, cfg.plane_band_mm) > over(1.0, false, cfg.plane_band_mm) }
    };
    if flip {
        plane = negate_plane(plane);
    }

    if let Some(fit) = validate_oriented_table(plane, sample, dense, cfg) {
        return Some(fit);
    }
    // If `up` picked the side of a flat plate's top that happens to face away from the table
    // underneath (no points stood inside its footprint), check the opposite side only for a
    // lower table surface reaching under it.
    if toward_up.is_some() && !decided_inside {
        return validate_oriented_table(negate_plane(plane), sample, dense, cfg).filter(|f| f.source == TableSource::Lowest);
    }
    None
}

/// Extra table-vs-part-face check for a second-candidate fallback that does not face `up_hint`
/// and is not `TableSource::Lowest`: flat, without a wall under its boundary, and reaching well
/// beyond the convex hull of what stands on it.
fn is_clear_table(plane: &SupportPlane, sample: &[Vec3], dense: &[(Vec3, Vec3)], cfg: &SegmentConfig) -> bool {
    let cell = cfg.silhouette_cell_mm;
    let u = plane.normal.any_orthonormal_vector();
    let v = plane.normal.cross(u);
    let key = |p: Vec3| [(u.dot(p) / cell).floor() as i32, (v.dot(p) / cell).floor() as i32];
    let band: Vec<Vec3> = sample.iter().copied().filter(|p| plane.height_of(*p).abs() <= cfg.plane_band_mm).collect();
    if band.is_empty() {
        return false;
    }
    if flat_share_of(band.iter().map(|p| plane.height_of(*p)), cfg.plane_band_mm) < MIN_FLAT_SHARE {
        return false;
    }
    let above: Vec<Vec3> = sample.iter().copied().filter(|p| plane.height_of(*p) > cfg.plane_band_mm).collect();
    let silhouette = filled_silhouette(above.iter().map(|p| key(*p)).collect());
    let region: HashSet<[i32; 2]> = band.iter().map(|p| key(*p)).collect();
    let wall: HashSet<[i32; 2]> = dense.iter().filter(|(p, _)| (-WALL_DEPTH_MM..-cfg.plane_band_mm).contains(&plane.height_of(*p))).map(|(p, _)| key(*p)).collect();
    let around = |c: [i32; 2]| (-1..=1).flat_map(move |dx| (-1..=1).map(move |dy| [c[0] + dx, c[1] + dy]));
    let boundary: Vec<[i32; 2]> = region.iter().copied().filter(|&c| around(c).any(|n| !region.contains(&n) && !silhouette.contains(&n))).collect();
    if boundary.len() >= MIN_WALL_CELLS && (boundary.iter().filter(|&&c| around(c).any(|n| wall.contains(&n))).count() as f32 / boundary.len() as f32) >= MAX_WALLED {
        return false;
    }
    let hull = convex_hull_2d(above.iter().map(|p| (u.dot(*p), v.dot(*p))).collect());
    let outside_hull = band.iter().filter(|p| !inside_hull(&hull, (u.dot(**p), v.dot(**p)), cell)).count();
    outside_hull as f32 / band.len() as f32 >= TABLE_OUTSIDE_SHARE
}

/// Checks an already-oriented candidate plane (including the lower-surface search under a flat
/// plate) and returns its [`TableFit`] when it passes all table checks.
fn validate_oriented_table(mut plane: Plane, sample: &[Vec3], dense: &[(Vec3, Vec3)], cfg: &SegmentConfig) -> Option<TableFit> {
    let on = |pl: &Plane| on_plane(dense, *pl);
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
        for (p, n) in dense {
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
            let lower = refine_facing(dense, Plane { normal: plane.normal, d: plane.d + (k as f32 + 0.5) * bin });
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
    let above = dense.iter().filter(|(p, _)| plane.distance(*p) > BELOW_TABLE_MM).count();
    // What lies below must lie beside the plane, not under it: the desk round a turntable (or
    // the table round a plate) reaches beyond the plane's footprint, while the sides of the
    // object whose top face this is project onto that face's own outline. Without this the flat
    // "beside it" exception let the face pass as a table and Plane Cut deleted nearly the whole
    // scan (43.1 k of 46.7 k points of the demo project's block). A bump standing on the face
    // can leave more than 15 % of the points off the plane on the kept side, so counting the
    // kept side alone did not tell that face from a table. Measured beside shares: demo block
    // 18 %, turntable with the desk and its wall in view 44 %, plate on a table 34 %.
    let beside = dense
        .iter()
        .filter(|(p, _)| plane.distance(*p) < -BELOW_TABLE_MM && !footprint.contains(*p))
        .count();
    let below_ok = below as f32 <= MAX_BELOW_TABLE * n
        || (rms <= FLAT_RMS_MM && under as f32 <= MAX_UNDER_TABLE * n && beside as f32 >= MIN_BESIDE_SHARE * below.max(1) as f32);
    let above_tall = dense.iter().any(|(p, _)| plane.distance(*p) > 5.0);
    let above_inside = dense.iter().filter(|(p, _)| plane.distance(*p) > BELOW_TABLE_MM && footprint.covers_inside(*p, 3)).count();
    let above_ok = (above as f32) >= MIN_ABOVE_TABLE * n && (above_tall || (above_inside as f32) >= MIN_ABOVE_TABLE * n);
    let on_sample = sample.iter().filter(|p| plane.abs_distance(**p) <= cfg.ransac_inlier_mm).count();
    if (on_sample as f32) < MIN_TABLE_SHARE * sample.len() as f32 || !below_ok || !above_ok {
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

    /// Whether `p`, seen along the plane's normal, projects into the footprint.
    fn contains(&self, p: Vec3) -> bool {
        self.cells.contains(&self.key(p))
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
/// the scan's centre wins, fragments near the cut join within `cut_join_gap_mm`, and non-resting
/// fragments above the cut band rejoin transitively within `join_gap_mm`. Seeds work as in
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
    let chosen = choose_on_table(points, &above, cfg, seeds, table, None);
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
    /// Band points outside the convex hull of the object.
    band_outside_hull: usize,
    /// Points below the band.
    below_points: usize,
    flat_share: f32,
    walled: f32,
    boundary_cells: usize,
    /// The chosen object's size over the best piece left out (infinite with seeds, or none left).
    margin: f32,
    /// A flat piece lying on the plane was chosen and a piece that is not flat was left out.
    flat_rival: bool,
    /// See [`Chosen::joined`].
    joined: bool,
}

/// A plane is flat when this share of its band lies within a slice of this width (the slice may
/// sit anywhere in the band: the fitted plane is a little off the surface when other points
/// are in the band).
const FLAT_SLICE_MM: f32 = 0.625;

/// The largest share of `heights` (all within `band` of the plane) in one slice of
/// [`FLAT_SLICE_MM`].
fn flat_share_of(heights: impl Iterator<Item = f32>, band: f32) -> f32 {
    const BINS: usize = 24;
    let mut hist = [0usize; BINS];
    let mut n = 0usize;
    for h in heights {
        hist[(((h + band) / (2.0 * band) * BINS as f32) as usize).min(BINS - 1)] += 1;
        n += 1;
    }
    let width = ((FLAT_SLICE_MM / (2.0 * band) * BINS as f32).round() as usize).clamp(1, BINS);
    let best = (0..=BINS - width).map(|k| hist[k..k + width].iter().sum::<usize>()).max().unwrap_or(0);
    best as f32 / n.max(1) as f32
}
/// Walls under a band's boundary are looked for this far below the band.
const WALL_DEPTH_MM: f32 = 12.0;

/// Steps 2 to 5 for one plane (or none).
fn split(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, seeds: &Seeds, plane: Option<SupportPlane>) -> Split {
    let mut labels = vec![SegmentLabel::Other; points.len()];
    let (mut above, mut band, mut below_points, mut below_near) = (Vec::new(), Vec::new(), 0, Vec::new());
    for (i, p) in points.iter().enumerate().filter(|(_, p)| usable(**p)) {
        let h = plane.map_or(f32::INFINITY, |pl| pl.height_of(*p));
        if h > cfg.plane_band_mm {
            above.push(i);
        } else if h >= -cfg.plane_band_mm {
            band.push(i);
        } else {
            below_points += 1;
            if h >= -WALL_DEPTH_MM {
                below_near.push(i);
            }
        }
    }

    let (object, margin, flat_rival, joined) = choose_object(points, &above, cfg, seeds, plane.as_ref(), &gaps::Gaps::new(normals, plane));
    for &i in &object {
        labels[i] = SegmentLabel::Object;
    }

    let (mut band_outside, mut band_outside_hull, mut flat_share, mut walled, mut boundary_cells) = (0, 0, 0.0, 0.0, 0);
    if let Some(pl) = plane {
        let u = pl.normal.any_orthonormal_vector();
        let v = pl.normal.cross(u);
        let key = |p: Vec3, cell: f32| [(u.dot(p) / cell).floor() as i32, (v.dot(p) / cell).floor() as i32];
        let fc = cfg.footprint_cell_mm;
        let footprint = fill_pinholes(object.iter().map(|&i| key(points[i], fc)).collect());
        let low = object.iter().filter(|&&i| pl.height_of(points[i]) <= cfg.base_reach_mm);
        let grounded = fill_pinholes(low.map(|&i| key(points[i], fc)).collect());
        let silhouette = filled_silhouette(object.iter().map(|&i| key(points[i], cfg.silhouette_cell_mm)).collect());
        let hull = convex_hull_2d(object.iter().map(|&i| (u.dot(points[i]), v.dot(points[i]))).collect());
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
            if !inside_hull(&hull, (u.dot(points[i]), v.dot(points[i])), cfg.silhouette_cell_mm) {
                band_outside_hull += 1;
            }
        }
        flat_share = flat_share_of(band.iter().map(|&i| pl.height_of(points[i])), cfg.plane_band_mm);
        let cell = cfg.silhouette_cell_mm;
        let region: HashSet<[i32; 2]> = band.iter().map(|&i| key(points[i], cell)).collect();
        let wall: HashSet<[i32; 2]> = below_near.iter().map(|&i| key(points[i], cell)).collect();
        let around = |c: [i32; 2]| (-1..=1).flat_map(move |dx| (-1..=1).map(move |dy| [c[0] + dx, c[1] + dy]));
        let boundary: Vec<[i32; 2]> = region.iter().copied().filter(|&c| around(c).any(|n| !region.contains(&n) && !silhouette.contains(&n))).collect();
        boundary_cells = boundary.len();
        walled = boundary.iter().filter(|&&c| around(c).any(|n| wall.contains(&n))).count() as f32 / boundary.len().max(1) as f32;
    }
    Split { segmentation: Segmentation { labels, support: plane }, band_points: band.len(), band_outside, band_outside_hull, below_points, flat_share, walled, boundary_cells, margin, flat_rival, joined }
}

/// Convex hull of 2D points (counter-clockwise, Andrew's monotone chain); fewer than 3 points give
/// them back.
fn convex_hull_2d(mut p: Vec<(f32, f32)>) -> Vec<(f32, f32)> {
    p.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    p.dedup();
    if p.len() < 3 {
        return p;
    }
    let cross = |o: (f32, f32), a: (f32, f32), b: (f32, f32)| (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0);
    let mut h: Vec<(f32, f32)> = Vec::with_capacity(p.len());
    for pass in 0..2 {
        let start = h.len();
        let it: Box<dyn Iterator<Item = &(f32, f32)>> = if pass == 0 { Box::new(p.iter()) } else { Box::new(p.iter().rev()) };
        for &q in it {
            while h.len() >= start + 2 && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
                h.pop();
            }
            h.push(q);
        }
        h.pop();
    }
    h
}

/// Whether `q` lies inside the convex `hull` (counter-clockwise) or within `slack` of its edges
/// (one silhouette cell: the points are sampled, not exact).
fn inside_hull(hull: &[(f32, f32)], q: (f32, f32), slack: f32) -> bool {
    match hull.len() {
        0 => false,
        1 => (q.0 - hull[0].0).hypot(q.1 - hull[0].1) <= slack,
        _ => (0..hull.len()).all(|k| {
            let (a, b) = (hull[k], hull[(k + 1) % hull.len()]);
            let (ex, ey) = (b.0 - a.0, b.1 - a.1);
            let len = ex.hypot(ey).max(1e-6);
            // Signed distance to the left of the edge; a 2-point hull is a segment, both sides count.
            let d = (ex * (q.1 - a.1) - ey * (q.0 - a.0)) / len;
            if hull.len() == 2 { d.abs() <= slack } else { d >= -slack }
        }),
    }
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
#[derive(Clone)]
struct Chosen {
    /// Indices (into `points`) of the object.
    object: Vec<usize>,
    /// Without seeds: the winner's score over the runner-up's (infinite with one candidate).
    margin: f32,
    /// Without seeds: one point (an index) of each piece that may be the object as well, the winner
    /// first: its score is within `CLOSE_CALL_SIZE_RATIO` of the winner's, or both are solid (not
    /// like a sheet) and it has at least `CUT_RIVAL_SHARE` of the winner's points.
    close: Vec<usize>,
    /// A thin piece lying flat was chosen and a piece that is not thin and has at least
    /// `CUT_RIVAL_SHARE` of its size was left out.
    flat_rival: bool,
    /// A piece across a strip that was not seen was taken with it ([`Unsure::Joined`]).
    joined: bool,
}

/// Steps 3 and 4: indices (into `points`) of the object among the `above` points, and how clearly
/// it beat the best piece left out (its size over that piece's; infinite with seeds). With a
/// support `plane`, a flat piece lying on it (a plate, a flat part on the table) may be the object.
fn choose_object(points: &[Vec3], above: &[usize], cfg: &SegmentConfig, seeds: &Seeds, plane: Option<&SupportPlane>, gaps: &gaps::Gaps) -> (Vec<usize>, f32, bool, bool) {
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
    // A flat piece lying on the support plane is a plate or a flat part, not a marker board or a
    // wall patch (those stand off the plane or on edge).
    let lying_flat = |c: usize| {
        let Some(pl) = plane else { return false };
        let Some((_, axes)) = principal_axes(members[c].iter().map(|&i| points[i])) else { return false };
        let lowest = members[c].iter().map(|&i| pl.height_of(points[i])).fold(f32::INFINITY, f32::min);
        if axes[2].dot(pl.normal).abs() < LYING_FLAT_COS || lowest > LYING_REACH_MM {
            return false;
        }
        // A plate is filled when seen along the normal; a ring of wall seen from the side (the
        // edge of a plate whose face is the plane) is not.
        let (u, v) = (pl.normal.any_orthonormal_vector(), pl.normal.cross(pl.normal.any_orthonormal_vector()));
        let cell = cfg.silhouette_cell_mm;
        let occupied: HashSet<[i32; 2]> = members[c].iter().map(|&i| [(u.dot(points[i]) / cell).floor() as i32, (v.dot(points[i]) / cell).floor() as i32]).collect();
        let filled = filled_silhouette(occupied.clone());
        occupied.len() as f32 >= LYING_FILL * filled.len() as f32
    };
    let candidate = |c: usize| comps.sizes[c] >= cfg.min_object_points && !negative.contains(&c) && (!plane_like(c) || lying_flat(c));
    let mut ranked: Vec<usize> = Vec::new();
    if chosen.is_empty() {
        ranked = (0..comps.sizes.len()).filter(|&c| candidate(c)).collect();
        ranked.sort_by_key(|&c| (std::cmp::Reverse(comps.sizes[c]), c));
        chosen.extend(ranked.first().copied());
    }
    if chosen.is_empty() {
        return (Vec::new(), f32::INFINITY, false, false);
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
    let joined = gaps.join(points, &members, &mut chosen, &negative) >= gaps::NAMED;
    let margin = match (ranked.first(), ranked.iter().find(|c| !chosen.contains(c))) {
        (Some(&best), Some(&second)) => comps.sizes[best] as f32 / comps.sizes[second].max(1) as f32,
        _ => f32::INFINITY,
    };
    // A flat piece taken as the object, with a piece that is not flat left out beside it.
    let flat_rival = match ranked.first() {
        Some(&best) if plane_like(best) => {
            ranked.iter().any(|&c| !chosen.contains(&c) && !plane_like(c) && comps.sizes[c] as f32 >= LYING_RIVAL_SHARE * comps.sizes[best] as f32)
        }
        _ => false,
    };
    (chosen.iter().flat_map(|&c| members[c].iter().copied()).collect(), margin, flat_rival, joined)
}

/// A piece lies flat on the table when its thinnest axis is within 25 degrees of the table
/// normal...
const LYING_FLAT_COS: f32 = 0.906;
/// A fragment within 5 degrees of the table is level (the flat top of a block; a shell curves).
const LEVEL_COS: f32 = 0.996;
/// ...and its lowest point is at most this far above the cut (a plate lying on the table, or
/// standing on bosses or ribs the scanner does not see from above).
const LYING_REACH_MM: f32 = 12.0;
/// ...and ([`choose_object`]) it covers at least this share of its filled footprint.
const LYING_FILL: f32 = 0.5;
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
/// [`table_score`] wins. Pieces that do not stand on the table (fragments) join transitively:
/// within `cut_join_gap_mm` near the cut, and within `join_gap_mm` only where both the fragment
/// and the chosen point stand above the cut band (`margin + RESTING_MM`), never for a fragment
/// whose close approach reaches down to the band. With `gaps`, pieces standing on the table join as
/// well where the chosen surface goes on in them across a strip that was not seen.
fn choose_on_table(points: &[Vec3], above: &[usize], cfg: &SegmentConfig, seeds: &Seeds, table: &KnownTable, gaps: Option<&gaps::Gaps>) -> Chosen {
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

    let lowest_of: Vec<f32> = (0..sizes.len())
        .map(|c| members[c].iter().map(|&i| table.plane.height_of(points[i])).fold(f32::INFINITY, f32::min))
        .collect();
    let resting = |c: usize| {
        let foot = members[c].iter().filter(|&&i| table.plane.height_of(points[i]) < table.margin_mm + RESTING_MM).count();
        foot >= RESTING_POINTS && foot as f32 >= RESTING_SHARE * members[c].len() as f32
    };
    // Thin like a sheet (the same rule as `plane_like`).
    let thin = |c: usize| {
        principal_axes(members[c].iter().map(|&i| points[i]))
            .is_none_or(|(sd, _)| sd[2] < (cfg.plane_like_ratio * sd[0]).max(cfg.plane_like_mm))
    };
    // Lying flat at the cut: its thinnest axis points up and its lowest point is near the cut.
    let lying = |c: usize| {
        principal_axes(members[c].iter().map(|&i| points[i]))
            .is_some_and(|(_, axes)| axes[2].dot(table.plane.normal).abs() >= LYING_FLAT_COS && lowest_of[c] <= table.margin_mm + LYING_REACH_MM)
    };
    // A sheet parallel to the table, at any height.
    let level = |c: usize| {
        principal_axes(members[c].iter().map(|&i| points[i]))
            .is_some_and(|(sd, axes)| sd[2] < cfg.plane_like_ratio * sd[0].max(1.0) + 0.3 && axes[2].dot(table.plane.normal).abs() >= LEVEL_COS)
    };
    // Plane-like (a marker board, a wall patch) is no object, unless it lies flat on the table.
    let plane_like = |c: usize| thin(c) && !lying(c);
    let mut ranked: Vec<(f32, usize)> = Vec::new();
    if chosen.is_empty() {
        let score = table_score(points, &members, table);
        ranked = (0..sizes.len()).filter(|&c| sizes[c] >= cfg.min_object_points && !negative.contains(&c) && !plane_like(c)).map(|c| (score(c), c)).collect();
        ranked.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        chosen.extend(ranked.first().map(|r| r.1));
    }
    if chosen.is_empty() {
        return Chosen { object: Vec::new(), margin: f32::INFINITY, close: Vec::new(), flat_rival: false, joined: false };
    }
    let mut across_gap = gaps.is_some_and(|g| g.join(points, &members, &mut chosen, &negative) >= gaps::NAMED);
    let joined: usize = chosen.iter().map(|&c| sizes[c]).sum();
    let standing = chosen.len();

    // Fragments (not standing on the table) rejoin transitively across sparse/thin scan gaps:
    // keep the tight `cut_join_gap_mm` near the cut plane and allow `join_gap_mm` well above it.
    let near_gap = cfg.cut_join_gap_mm;
    if near_gap > 0.0 {
        let far_gap = if cfg.join_gap_mm > 0.0 { cfg.join_gap_mm.max(near_gap) } else { near_gap };
        // The band round the cut: a fragment that comes down towards it must be within the tight
        // gap, even if the rest of it stands high (table residue beside the object's foot, a
        // curled edge, a cable). The wide gap is for the sparse upper shell only.
        let band = table.margin_mm + RESTING_MM;
        // Pieces that guard fragments from attaching: user-marked (negative) pieces, and pieces
        // standing on the table that are a real object: big enough, and not a flat sheet at the
        // cut (indistinguishable from table residue). A thin piece standing on the table (the
        // edge of a plate, a bracket) is a real object and still guards.
        let real = |c: usize| sizes[c] >= cfg.min_object_points && !(thin(c) && lying(c));
        let blocker_pts: Vec<usize> = (0..sizes.len())
            .filter(|&c| !chosen.contains(&c) && (negative.contains(&c) || (resting(c) && real(c))))
            .flat_map(|c| members[c].iter().copied())
            .collect();
        let blockers = (!blocker_pts.is_empty()).then(|| ProximityGrid::new(points, blocker_pts.into_iter(), far_gap));
        let mut remaining: Vec<usize> = (0..sizes.len())
            .filter(|c| !chosen.contains(c) && !negative.contains(c) && !resting(*c))
            .collect();
        let mut frontier = chosen.clone();
        // One growing grid over the chosen points, not a new one per round (the frontier only
        // ever gains pieces, and building a grid over ~10^5 points is the expensive part).
        let mut pgrid = ProximityGrid::new(points, frontier.iter().flat_map(|&c| members[c].iter().copied()), far_gap);
        while !frontier.is_empty() && !remaining.is_empty() {
            let mut next_frontier = Vec::new();
            let mut next_remaining = Vec::with_capacity(remaining.len());
            for c in remaining {
                // Distance to the chosen points. The wide gap is only for a fragment that stays
                // above the cut band where it comes close, and only between points that both
                // stand above the band: one that reaches down to the cut (table residue beside
                // the object's foot, a curled edge, a cable) or floats over a low part of the
                // object must be within the tight gap however high the rest of it stands.
                let mut d_chosen = f32::INFINITY;
                let mut high_link = false;
                let mut reaches_down = false;
                for &i in &members[c] {
                    if let Some((d, j)) = pgrid.nearest_within(points, points[i], far_gap) {
                        d_chosen = d_chosen.min(d);
                        let (hi, hj) = (table.plane.height_of(points[i]), table.plane.height_of(points[j]));
                        reaches_down |= hi <= band;
                        high_link |= hi > band && hj > band;
                    }
                }
                let joined = (d_chosen <= near_gap || (!reaches_down && high_link))
                    && !blockers.as_ref().is_some_and(|b| members[c].iter().any(|&i| b.has_within(points, points[i], d_chosen)));
                if joined {
                    chosen.push(c);
                    next_frontier.push(c);
                } else {
                    next_remaining.push(c);
                }
            }
            if next_frontier.is_empty() {
                break;
            }
            for &c in &next_frontier {
                pgrid.insert(points, members[c].iter().copied());
            }
            frontier = next_frontier;
            remaining = next_remaining;
        }
    }
    // A flat, level fragment beside the object may be the top of another one whose sides were not seen.
    if gaps.is_some() && !across_gap {
        let named: Vec<usize> = chosen[standing..].iter().copied().filter(|&c| sizes[c] >= gaps::NAMED && level(c)).collect();
        if !named.is_empty() {
            let outline = gaps::Outline::new(points, chosen[..standing].iter().flat_map(|&c| members[c].iter().copied()), &table.plane);
            across_gap = named.iter().any(|&c| outline.leaves_out(points, &members[c]));
        }
    }
    // How sure: the winner against the best piece left out (a piece that joined it is no rival).
    let margin = match (ranked.first(), ranked.iter().find(|r| !chosen.contains(&r.1))) {
        (Some(&(best, _)), Some(&(second, _))) => best / second.max(1e-6),
        _ => f32::INFINITY,
    };
    let left_out = |c: usize| !chosen.contains(&c);
    let solid_rival = |c: usize| left_out(c) && sizes[c] as f32 >= CUT_RIVAL_SHARE * joined as f32 && !thin(c);
    let close = match ranked.first() {
        Some(&(score, best)) => {
            let solid = !thin(best);
            let as_good = |r: &&(f32, usize)| left_out(r.1) && score < CLOSE_CALL_SIZE_RATIO * r.0 || solid && solid_rival(r.1);
            std::iter::once(best).chain(ranked.iter().skip(1).filter(as_good).map(|r| r.1)).map(|c| members[c][0]).collect()
        }
        None => Vec::new(),
    };
    let flat_rival = ranked.first().is_some_and(|&(_, best)| thin(best) && ranked.iter().any(|r| solid_rival(r.1)));
    let mut object: Vec<usize> = chosen.iter().flat_map(|&c| members[c].iter().copied()).collect();
    object.sort_unstable();
    Chosen { object, margin, close, flat_rival, joined: across_gap }
}

/// Connected pieces of the points `subset` (indices into `points`): points closer than `link`
/// are linked. Returns each subset point's piece id (ids in order of their first point) and the
/// pieces' sizes.
///
/// The points are sorted by cell and neighbouring cells found by walking that order: a pass of a few million
/// points spent a minute on looking up the 62 neighbours of every cell in a hash map.
fn linked_pieces(points: &[Vec3], subset: &[usize], link: f32) -> (Vec<usize>, Vec<usize>) {
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    // Cells whose diagonal is just under `link`: all points of a cell are one piece, and two cells
    // are linked by the first pair found.
    let cell = link * 0.577;
    let mut order: Vec<([i32; 3], usize)> = subset.iter().enumerate().map(|(k, &i)| (voxel_key(points[i], cell), k)).collect();
    order.sort_unstable();
    let sorted: Vec<Vec3> = order.iter().map(|&(_, k)| points[subset[k]]).collect();
    // Per cell its key and where its points start in `sorted`; per subset point its cell.
    let mut cells: Vec<([i32; 3], usize)> = Vec::new();
    let mut cell_of = vec![0usize; subset.len()];
    for (at, &(key, k)) in order.iter().enumerate() {
        if cells.last().is_none_or(|c| c.0 != key) {
            cells.push((key, at));
        }
        cell_of[k] = cells.len() - 1;
    }
    let inside = |c: usize| &sorted[cells[c].1..cells.get(c + 1).map_or(sorted.len(), |next| next.1)];
    let mut parent: Vec<usize> = (0..cells.len()).collect();
    let r2 = link * link;
    // Half of the neighbours (the other half sees this cell as its neighbour), the nearest columns first: they
    // link most cells, and linked ones need no look at their points.
    let mut columns: Vec<[i32; 2]> = (0..=2).flat_map(|x| (-2..=2).map(move |y| [x, y])).filter(|c| *c >= [0, 0]).collect();
    columns.sort_by_key(|c| c[0] * c[0] + c[1] * c[1]);
    for [dx, dy] in columns {
        let from = if [dx, dy] == [0, 0] { 1 } else { -2 };
        let mut next = 0;
        for c in 0..cells.len() {
            let [x, y, z] = cells[c].0;
            let (column, lowest, highest) = ([x.saturating_add(dx), y.saturating_add(dy)], z.saturating_add(from), z.saturating_add(2));
            while next < cells.len() && cells[next].0 < [column[0], column[1], lowest] {
                next += 1;
            }
            for (o, _) in cells[next..].iter().enumerate().take_while(|(_, (k, _))| [k[0], k[1]] == column && k[2] <= highest) {
                let (a, b) = (root(&mut parent, c), root(&mut parent, next + o));
                if a != b && inside(c).iter().any(|p| inside(next + o).iter().any(|q| p.distance_squared(*q) < r2)) {
                    parent[a.max(b)] = a.min(b);
                }
            }
        }
    }
    let mut id: Vec<usize> = vec![usize::MAX; cells.len()];
    let mut sizes = Vec::new();
    let label = cell_of
        .into_iter()
        .map(|c| {
            let r = root(&mut parent, c);
            if id[r] == usize::MAX {
                id[r] = sizes.len();
                sizes.push(0);
            }
            sizes[id[r]] += 1;
            id[r]
        })
        .collect();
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

/// FNV-1a over the voxel keys of [`ProximityGrid`]: the BFS hashes a key per point and per cell,
/// where SipHash (the default) costs more than the distance check itself.
#[derive(Clone, Copy)]
struct VoxelHasher(u64);

impl Default for VoxelHasher {
    fn default() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }
}

impl Hasher for VoxelHasher {
    fn finish(&self) -> u64 {
        self.0
    }

    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0 ^ b as u64).wrapping_mul(0x0000_0100_0000_01b3);
        }
    }
}

#[derive(Default, Clone, Copy)]
struct VoxelBuildHasher;

impl BuildHasher for VoxelBuildHasher {
    type Hasher = VoxelHasher;

    fn build_hasher(&self) -> VoxelHasher {
        VoxelHasher(0xcbf2_9ce4_8422_2325)
    }
}

type VoxelMap<V> = HashMap<[i32; 3], V, VoxelBuildHasher>;
type VoxelSet = HashSet<[i32; 3], VoxelBuildHasher>;

/// Two-level voxel grid for fast exact `has_within(..., r)` checks during BFS fragment joining.
struct ProximityGrid {
    fine_cell: f32,
    coarse_cell: f32,
    coarse: VoxelSet,
    /// Coarse cells that hold indexed points themselves; their 27 neighbours go into `coarse`
    /// once per cell, not once per point in it.
    raw: VoxelSet,
    fine: VoxelMap<Vec<usize>>,
}

impl ProximityGrid {
    fn new(points: &[Vec3], indices: impl Iterator<Item = usize>, max_gap: f32) -> Self {
        let mut grid = ProximityGrid {
            fine_cell: max_gap.min(2.0).max(0.5),
            coarse_cell: max_gap.max(0.5),
            coarse: VoxelSet::default(),
            raw: VoxelSet::default(),
            fine: VoxelMap::default(),
        };
        grid.insert(points, indices);
        grid
    }

    /// Adds points to the grid (the BFS frontier grows round by round; the grid grows with it).
    fn insert(&mut self, points: &[Vec3], indices: impl Iterator<Item = usize>) {
        let (fine_cell, coarse_cell) = (self.fine_cell, self.coarse_cell);
        for i in indices.filter(|&i| usable(points[i])) {
            let p = points[i];
            self.fine.entry(voxel_key(p, fine_cell)).or_default().push(i);
            let c = voxel_key(p, coarse_cell);
            if !self.raw.insert(c) {
                continue;
            }
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        self.coarse.insert([c[0].saturating_add(dx), c[1].saturating_add(dy), c[2].saturating_add(dz)]);
                    }
                }
            }
        }
    }

    /// Whether any indexed point lies within `r` of `p`.
    fn has_within(&self, points: &[Vec3], p: Vec3, r: f32) -> bool {
        self.search_within(points, p, r, true).is_some()
    }

    /// The closest indexed point within `r` of `p`: its distance, and its index.
    fn nearest_within(&self, points: &[Vec3], p: Vec3, r: f32) -> Option<(f32, usize)> {
        self.search_within(points, p, r, false).map(|(d2, i)| (f32::sqrt(d2), i))
    }

    fn search_within(&self, points: &[Vec3], p: Vec3, r: f32, any: bool) -> Option<(f32, usize)> {
        if !r.is_finite() || r <= 0.0 || !usable(p) || !self.coarse.contains(&voxel_key(p, self.coarse_cell)) {
            return None;
        }
        let r = r.min(self.coarse_cell);
        let reach = (r / self.fine_cell).ceil() as i32;
        let c = voxel_key(p, self.fine_cell);
        let r2 = r * r;
        let mut best: Option<(f32, usize)> = None;
        let half = 0.867 * self.fine_cell;
        let cell_bound2 = (r + half).powi(2);
        for dx in -reach..=reach {
            for dy in -reach..=reach {
                for dz in -reach..=reach {
                    let nc = [c[0].saturating_add(dx), c[1].saturating_add(dy), c[2].saturating_add(dz)];
                    let Some(list) = self.fine.get(&nc) else { continue };
                    let center = Vec3::new(nc[0] as f32 + 0.5, nc[1] as f32 + 0.5, nc[2] as f32 + 0.5) * self.fine_cell;
                    let center_d2 = p.distance_squared(center);
                    if center_d2 > cell_bound2 {
                        continue;
                    }
                    // No point of the cell can beat the best found so far: skip it.
                    if let Some((best_d2, _)) = best {
                        if center_d2 > (f32::sqrt(best_d2) + half).powi(2) {
                            continue;
                        }
                    }
                    for &i in list {
                        let d2 = points[i].distance_squared(p);
                        if d2 <= r2 && best.is_none_or(|(best_d2, _)| d2 < best_d2) {
                            if any {
                                return Some((d2, i));
                            }
                            best = Some((d2, i));
                        }
                    }
                }
            }
        }
        best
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

    mod clear;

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
    fn find_table_refuses_an_object_face_with_its_own_body_below_it() {
        // A block scanned on its own with a bump on its top: the top face is the largest plane and
        // the block's body (the four sides) lies below it. The sides project onto that face's own
        // footprint, so the flat "beside it" exception let the face pass as a table and Plane Cut
        // deleted nearly the whole scan (the demo project's block: 43.1 k of 46.7 k points). A
        // table has its object on one side and what is below beside it, not under its outline.
        // 90 x 60 is the demo object's top face; its cell alignment is also the case where the
        // sides are not "under" the footprint by the eroded count, and a large bump puts well
        // over 15 % of the points off the plane on the kept side, so neither older check caught it.
        for (bump_w, bump_h, kept_side_is_a_minority) in [(20.0f32, 20.0f32, true), (30.0, 40.0, false), (40.0, 40.0, false), (50.0, 60.0, false)] {
            let mut rng = Lcg(6);
            let mut s = Scene::default();
            s.block(Part::Object, Vec3::new(-45.0, -30.0, -60.0), Vec3::new(90.0, 60.0, 60.0), 1.0, &mut rng);
            s.block(Part::Object, Vec3::new(-bump_w / 2.0, -bump_w / 2.0, 0.0), Vec3::new(bump_w, bump_w, bump_h), 1.0, &mut rng);
            let above = s.points.iter().filter(|p| p.z > 2.0).count();
            let below = s.points.iter().filter(|p| p.z < -2.0).count();
            assert!(below > above, "the scene has its body below the top face ({above} above, {below} below)");
            if kept_side_is_a_minority {
                assert!((above as f32) < 0.15 * (above + below) as f32, "{bump_w} x {bump_h}: kept side {above} of {} is not a minority", above + below);
            } else {
                // The bump alone stands on enough points that a kept-share rule would accept the
                // face; the body under the face must still refuse it.
                assert!(above as f32 >= 0.15 * (above + below) as f32, "{bump_w} x {bump_h} bump: kept side {above} of {}", above + below);
            }
            for hint in [Some(Vec3::Z), None] {
                assert_eq!(find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), hint), None, "{bump_w} x {bump_h}, hint {hint:?}");
            }
            // The same block on a desk is fine: the desk reaches beside the block, not under it.
            s.rect(Part::Table, Vec3::new(-120.0, -100.0, -60.0), Vec3::X * 240.0, Vec3::Y * 200.0, 1.0, &mut rng, |_| false);
            let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("the desk");
            assert!(fit.plane.normal.dot(Vec3::Z) > 0.9999 && fit.plane.height_of(Vec3::new(0.0, 0.0, -60.0)).abs() < 0.05, "{bump_w} x {bump_h}: {fit:?}");
        }
    }

    /// The review's table-less object: a 90 x 60 top face at z = 60, a body widening to 110 x 80
    /// at z = 0 (four slanted sides, no bottom), and a 30 x 30 x 40 bump on the top.
    fn frustum_with_bump() -> Scene {
        let mut rng = Lcg(6);
        let mut s = Scene::default();
        let bump_foot = |p: Vec3| (-15.0..=15.0).contains(&p.x) && (-15.0..=15.0).contains(&p.y);
        s.rect(Part::Object, Vec3::new(-45.0, -30.0, 60.0), Vec3::X * 90.0, Vec3::Y * 60.0, 1.0, &mut rng, bump_foot);
        for (o, a, b) in [
            (Vec3::new(55.0, -40.0, 0.0), Vec3::Y * 80.0, Vec3::new(-10.0, 10.0, 60.0)),
            (Vec3::new(-55.0, 40.0, 0.0), -Vec3::Y * 80.0, Vec3::new(10.0, -10.0, 60.0)),
            (Vec3::new(55.0, 40.0, 0.0), -Vec3::X * 110.0, Vec3::new(-10.0, -10.0, 60.0)),
            (Vec3::new(-55.0, -40.0, 0.0), Vec3::X * 110.0, Vec3::new(10.0, 10.0, 60.0)),
        ] {
            s.rect(Part::Object, o, a, b, 1.0, &mut rng, |_| false);
        }
        s.block(Part::Object, Vec3::new(-15.0, -15.0, 60.0), Vec3::new(30.0, 30.0, 40.0), 1.0, &mut rng);
        s
    }

    #[test]
    fn the_plane_cut_safety_net_tells_an_object_face_from_a_table() {
        // The review's tapered object: `find_table` takes its top for a table (the sides project
        // beside the face), and the cut at 0.5 mm deletes 81 % of the scan, 77 % of that more than
        // 3 mm below the plane: its own body.
        let s = frustum_with_bump();
        let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("the face passes find_table");
        assert!(cut_deletes_its_body(&s.points, Some(&s.normals), &fit.plane, 0.5), "{fit:?}");
        // A table may hold most of a scan and lose most of its points to the 0.5 mm margin, but
        // they are its own surface and noise, not points clearly below the plane.
        let mut rng = Lcg(23);
        let mut big = Scene::default();
        big.rect(Part::Table, Vec3::new(-200.0, -200.0, 0.0), Vec3::X * 400.0, Vec3::Y * 400.0, 1.0, &mut rng, |_| false);
        big.block(Part::Object, Vec3::new(-10.0, -10.0, 0.0), Vec3::splat(20.0), 1.0, &mut rng);
        let fit = find_table(&big.points, Some(&big.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("the table");
        let deleted = big.points.iter().filter(|p| fit.plane.height_of(**p) < 0.5).count();
        assert!(deleted as f32 > 0.5 * big.points.len() as f32, "the margin takes most of the table's own points ({deleted} of {})", big.points.len());
        assert!(!cut_deletes_its_body(&big.points, Some(&big.normals), &fit.plane, 0.5), "not refused: the deleted points are the table itself");
        // A turntable's desk lies 30 mm below its top. With only the front half of the desk in
        // view it is 20-50 % of what the cut deletes and the top stays a table (those points are
        // the turntable's wall and the desk below it).
        for (tr, desk, r, h) in [(100.0, 130.0, 25.0, 10.0), (60.0, 90.0, 10.0, 30.0)] {
            let tt = turntable(tr, desk, r, h);
            let fit = find_table(&tt.points, Some(&tt.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("turntable");
            assert!(!cut_deletes_its_body(&tt.points, Some(&tt.normals), &fit.plane, 0.5), "tr {tr}: the turntable stays a table");
        }
        // With the desk all round, more than 60 % of what such a cut deletes is more than 3 mm
        // down (the review's case: the old, purely geometric rule refused this turntable and the
        // plane started at the grid). The desk is parallel to the turntable's top, though: another
        // support, not the top's body, so only the wall and the top's rim count and it stays a
        // table.
        let tt = turntable_all_round(60.0, 80.0, 10.0, 30.0);
        let fit = find_table(&tt.points, Some(&tt.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("the turntable");
        assert!((fit.plane.height_of(Vec3::ZERO) + 30.0).abs() < 0.1, "the turntable's top: {fit:?}");
        let deleted = tt.points.iter().filter(|p| fit.plane.height_of(**p) < 0.5).count();
        let deep = tt.points.iter().filter(|p| fit.plane.height_of(**p) < -FACE_DEEP_MM).count();
        assert!(deleted as f32 > FACE_DELETED_SHARE * tt.points.len() as f32 && deep as f32 > FACE_DEEP_SHARE * deleted as f32, "the case the old rule refused: {deep} of {deleted} deep");
        assert!(!cut_deletes_its_body(&tt.points, Some(&tt.normals), &fit.plane, 0.5), "the desk all round is no body under the top");
    }

    #[test]
    fn a_turntable_with_only_a_10_to_15_mm_desk_ring_is_refused_the_small_desk_ring_trade_off() {
        // The beside rule needs at least 25 % of the points below a turntable's top to lie beyond
        // its footprint. That is the desk round it: with 10-15 mm of desk in view the turntable's
        // own side wall outnumbers it, the top is refused, and Plane Cut starts at the grid
        // (which deletes only the desk's lowest surface, none of the part), so the user picks the
        // top with Pick Surface. A 20 mm ring is accepted (beside 30 %), and so is a 5 mm one: then the desk
        // and wall are under 25 % of the scan, and the main "much of the scan below" rule does
        // not need the beside exception. Documented in docs/architecture/clean-step.md §3.5 and
        // docs/reports/2026-12-02-integration-review-fixes.md.
        for desk in [110.0f32, 115.0] {
            let tt = turntable(100.0, desk, 25.0, 10.0);
            assert_eq!(find_table(&tt.points, Some(&tt.normals), &SegmentConfig::default(), Some(Vec3::Z)), None, "a {:.0} mm desk ring", desk - 100.0);
        }
        for desk in [120.0f32, 105.0] {
            let tt = turntable(100.0, desk, 25.0, 10.0);
            let fit = find_table(&tt.points, Some(&tt.normals), &SegmentConfig::default(), Some(Vec3::Z)).unwrap_or_else(|| panic!("a {:.0} mm ring is accepted", desk - 100.0));
            assert!(fit.plane.normal.dot(Vec3::Z) > 0.999);
        }
    }

    #[test]
    fn find_table_finds_a_tilted_table_whose_normal_opposes_the_up_hint() {
        let cfg = SegmentConfig::default();
        let orientations = [
            ("s2", Vec3::new(-0.25, -0.78, -0.58).normalize()),
            ("s3", Vec3::new(-0.25, -0.85, -0.46).normalize()),
            ("upside_down", Vec3::NEG_Z),
        ];
        for (label, target_up) in orientations {
            let r = Quat::from_rotation_arc(Vec3::Z, target_up);
            let t = Vec3::new(120.0, -40.0, 450.0);

            // Dome + wall + markers + clutter on a table, with +Z as the app's up hint.
            let dome = scene().transformed(r, t);
            let fit = find_table(&dome.points, Some(&dome.normals), &cfg, Some(Vec3::Z))
                .unwrap_or_else(|| panic!("{label} dome: no table"));
            assert!(fit.plane.normal.dot(target_up) > 0.999, "{label} dome normal {:?}", fit.plane.normal);
            assert!(fit.plane.height_of(t).abs() < 0.05, "{label} dome offset {}", fit.plane.height_of(t));
            assert!(kept_after_cut(&dome, &fit, Part::Object) >= 0.98, "{label} dome object");
            assert_eq!(kept_after_cut(&dome, &fit, Part::Table), 0.0, "{label} dome table");
            assert_eq!(kept_after_cut(&dome, &fit, Part::Marker), 0.0, "{label} dome marker");

            if label == "s2" {
                let fit_no_n = find_table(&dome.points, None, &cfg, Some(Vec3::Z)).expect("s2 dome without normals");
                assert!(fit_no_n.plane.normal.dot(target_up) > 0.999);
                assert!(kept_after_cut(&dome, &fit_no_n, Part::Object) >= 0.98);
            }

            // 2 mm flat plate + can + marker block + board on a tilted table.
            let plate = cut_scene(44.0).transformed(r, t);
            let fit = find_table(&plate.points, Some(&plate.normals), &cfg, Some(Vec3::Z))
                .unwrap_or_else(|| panic!("{label} cut_scene: no table"));
            assert!(fit.plane.normal.dot(target_up) > 0.999, "{label} cut_scene normal {:?}", fit.plane.normal);
            assert!(fit.plane.height_of(t).abs() < 0.05, "{label} cut_scene offset {}", fit.plane.height_of(t));
            assert!(kept_after_cut(&plate, &fit, Part::Object) >= 0.98, "{label} cut_scene object");
            assert_eq!(kept_after_cut(&plate, &fit, Part::Table), 0.0, "{label} cut_scene table");
            assert_eq!(kept_after_cut(&plate, &fit, Part::Marker), 0.0, "{label} cut_scene marker");
        }

        // Turntable on a desk rotated to S2's orientation with up hint +Z.
        let s2_up = Vec3::new(-0.25, -0.78, -0.58).normalize();
        let r_s2 = Quat::from_rotation_arc(Vec3::Z, s2_up);
        let t_s2 = Vec3::new(80.0, -30.0, 400.0);
        let tt = turntable(100.0, 130.0, 25.0, 50.0).transformed(r_s2, t_s2);
        let fit = find_table(&tt.points, Some(&tt.normals), &cfg, Some(Vec3::Z)).expect("s2 turntable");
        assert_eq!(fit.source, TableSource::Table);
        assert!(fit.plane.normal.dot(s2_up) > 0.999, "turntable normal {:?}", fit.plane.normal);
        assert!(fit.plane.height_of(t_s2 + s2_up * 30.0).abs() < 0.05);
        assert!(kept_after_cut(&tt, &fit, Part::Object) >= 0.98);
        assert_eq!(kept_after_cut(&tt, &fit, Part::Board), 0.0);

        // Large plate lying on a smaller table, rotated to S2's orientation (RANSAC hits the plate's top first).
        let mut rng = Lcg(4);
        let mut big = Scene::default();
        let under = |p: Vec3| p.x.abs() <= 100.0 && p.y.abs() <= 75.0;
        big.rect(Part::Table, Vec3::new(-120.0, -95.0, 0.0), Vec3::X * 240.0, Vec3::Y * 190.0, 1.0, &mut rng, under);
        big.rect(Part::Object, Vec3::new(-100.0, -75.0, 3.0), Vec3::X * 200.0, Vec3::Y * 150.0, 1.0, &mut rng, |_| false);
        big.block(Part::Object, Vec3::new(-20.0, -20.0, 3.0), Vec3::new(40.0, 40.0, 4.0), 1.0, &mut rng);
        let big_s2 = big.transformed(r_s2, t_s2);
        let fit = find_table(&big_s2.points, Some(&big_s2.normals), &cfg, Some(Vec3::Z)).expect("s2 big plate");
        assert_eq!(fit.source, TableSource::Lowest, "{fit:?}");
        assert!(fit.plane.normal.dot(s2_up) > 0.999, "{fit:?}");
        assert!(fit.plane.height_of(t_s2).abs() < 0.05, "{fit:?}");

        // Tilted table (|n.z| < 0.5) with a smaller non-table plane facing +Z (> half the table's inliers):
        // the +Z candidate is rejected, and the fallback to the free candidate finds the tilted table.
        let tilted_up = Vec3::new(0.0, -0.95, 0.312).normalize();
        let r_tilt = Quat::from_rotation_arc(Vec3::Z, tilted_up);
        let mut tilted_with_wall = Scene::default();
        let under_box = |p: Vec3| p.x.abs() <= 40.0 && p.y.abs() <= 40.0;
        tilted_with_wall.rect(Part::Table, Vec3::new(-110.0, -110.0, 0.0), Vec3::X * 220.0, Vec3::Y * 220.0, 2.0, &mut rng, under_box);
        tilted_with_wall.block(Part::Object, Vec3::new(-40.0, -40.0, 0.0), Vec3::new(80.0, 80.0, 50.0), 1.5, &mut rng);
        let mut tilted_with_wall = tilted_with_wall.transformed(r_tilt, Vec3::ZERO);
        // Add an upright floating plate facing +Z whose points lie below/outside any valid table footprint
        // and with 0 points above it (not a table), sized > half of the table sample so `free` <= 2 * `hinted`.
        tilted_with_wall.rect(Part::Board, Vec3::new(-100.0, 80.0, 200.0), Vec3::X * 200.0, Vec3::Y * 160.0, 2.0, &mut rng, |_| false);
        let picked = subsample(&tilted_with_wall.points, cfg.plane_sample_mm);
        let sample: Vec<Vec3> = picked.iter().map(|&i| tilted_with_wall.points[i]).collect();
        let sample_normals: Vec<Vec3> = picked.iter().map(|&i| tilted_with_wall.normals[i]).collect();
        let hinted = ransac_plane(&sample, Some(&sample_normals), &PlaneSearch {
            iterations: cfg.ransac_iterations,
            inlier_mm: cfg.ransac_inlier_mm,
            normal_cos: cfg.normal_cos,
            orientation: NormalOrientation::Along(Vec3::Z),
            prefer: Some((Vec3::Z, cfg.min_up)),
            ..PlaneSearch::default()
        }).expect("hinted picks the floating board");
        let free = ransac_plane(&sample, Some(&sample_normals), &PlaneSearch {
            iterations: cfg.ransac_iterations,
            inlier_mm: cfg.ransac_inlier_mm,
            normal_cos: cfg.normal_cos,
            ..PlaneSearch::default()
        }).expect("free picks the tilted table");
        assert!(hinted.preferred && hinted.plane.normal.dot(Vec3::Z) > 0.99, "{hinted:?}");
        assert!(free.inliers <= 2 * hinted.inliers, "free {} vs hinted {}", free.inliers, hinted.inliers);
        let fit = find_table(&tilted_with_wall.points, Some(&tilted_with_wall.normals), &cfg, Some(Vec3::Z))
            .expect("tilted table found via free fallback");
        assert_eq!(fit.source, TableSource::Table, "{fit:?}");
        assert!(fit.plane.normal.dot(tilted_up) > 0.99, "{fit:?}");

        // Upright table with a larger wall (within 2x) still prefers the upright table.
        let mut upright_wall = Scene::default();
        upright_wall.rect(Part::Table, Vec3::new(-80.0, -80.0, 0.0), Vec3::X * 160.0, Vec3::Y * 160.0, 2.0, &mut rng, |p| p.x.abs() <= 15.0 && p.y.abs() <= 15.0);
        upright_wall.block(Part::Object, Vec3::new(-15.0, -15.0, 0.0), Vec3::new(30.0, 30.0, 35.0), 1.0, &mut rng);
        upright_wall.rect(Part::Wall, Vec3::new(-100.0, 90.0, 0.0), Vec3::X * 200.0, Vec3::Z * 180.0, 2.0, &mut rng, |_| false);
        let fit = find_table(&upright_wall.points, Some(&upright_wall.normals), &cfg, Some(Vec3::Z)).expect("upright table");
        assert!(fit.plane.normal.dot(Vec3::Z) > 0.999, "upright table preferred over wall: {fit:?}");

        // No-table scenes (closed box, flat plate, partial 3-sided plate) still return None when tilted.
        let mut closed_box = Scene::default();
        closed_box.block(Part::Object, Vec3::ZERO, Vec3::new(80.0, 60.0, 30.0), 1.0, &mut rng);
        closed_box.rect(Part::Object, Vec3::new(0.0, 60.0, 0.0), Vec3::X * 80.0, -Vec3::Y * 60.0, 1.0, &mut rng, |_| false);
        assert_eq!(find_table(&closed_box.transformed(r_s2, t_s2).points, None, &cfg, Some(Vec3::Z)), None);

        let mut flat_plate = Scene::default();
        flat_plate.rect(Part::Object, Vec3::ZERO, Vec3::X * 100.0, Vec3::Y * 80.0, 0.5, &mut rng, |_| false);
        let flat_s2 = flat_plate.transformed(r_s2, t_s2);
        assert_eq!(find_table(&flat_s2.points, Some(&flat_s2.normals), &cfg, Some(Vec3::Z)), None);

        // Open 3-sided plate (top + two sides, like a partial scan of a plate with no table).
        let mut open_plate = Scene::default();
        open_plate.rect(Part::Object, Vec3::new(-50.0, -40.0, 4.0), Vec3::X * 100.0, Vec3::Y * 80.0, 0.5, &mut rng, |_| false);
        open_plate.rect(Part::Object, Vec3::new(-50.0, -40.0, 0.0), Vec3::X * 100.0, Vec3::Z * 4.0, 0.5, &mut rng, |_| false);
        open_plate.rect(Part::Object, Vec3::new(-50.0, -40.0, 0.0), Vec3::Y * 80.0, Vec3::Z * 4.0, 0.5, &mut rng, |_| false);
        assert_eq!(find_table(&open_plate.points, Some(&open_plate.normals), &cfg, Some(Vec3::Z)), None);
        let open_s2 = open_plate.transformed(r_s2, t_s2);
        assert_eq!(find_table(&open_s2.points, Some(&open_s2.normals), &cfg, Some(Vec3::Z)), None);
    }

    #[test]
    fn find_table_hint_does_not_flip_on_sub_5mm_points() {
        // Review item 1: a perforated plate (top at z = 4 mm, holes exposing a 4 mm-below table)
        // scanned upright with up_hint = +Z. With no points > 5 mm off the plate's top, the 1.5 mm
        // interior check must not flip the plate's top against the up hint to -Z (which would keep
        // the table and delete the plate). Instead it keeps +Z and finds the Lowest table at z = 0.
        let mut rng = Lcg(61);
        let mut s = Scene::default();
        let hole = |p: Vec3| ((p.x + 12.0).rem_euclid(32.0) < 10.0) && ((p.y + 12.0).rem_euclid(32.0) < 10.0);
        // Plate top at z = 4 mm (160 x 140 mm, perforated); table at z = 0 mm visible through the
        // holes and in a 10 mm border around the plate, sampled coarser so RANSAC hits z = 4 mm first.
        s.rect(Part::Object, Vec3::new(-80.0, -70.0, 4.0), Vec3::X * 160.0, Vec3::Y * 140.0, 1.0, &mut rng, hole);
        let under_plate = |p: Vec3| p.x.abs() <= 80.0 && p.y.abs() <= 70.0 && !hole(p);
        s.rect(Part::Table, Vec3::new(-90.0, -80.0, 0.0), Vec3::X * 180.0, Vec3::Y * 160.0, 1.5, &mut rng, under_plate);
        let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("table under perforated plate");
        assert!(fit.plane.normal.dot(Vec3::Z) > 0.999, "must not flip against up hint: {fit:?}");
        assert_eq!(fit.source, TableSource::Lowest, "{fit:?}");
        assert!(fit.plane.height_of(Vec3::ZERO).abs() < 0.2, "{fit:?}");
    }

    #[test]
    fn find_table_fallback_rejects_a_ribbed_side_face_without_a_table() {
        // Review item 2: in a scan without a table, a large ribbed side face (|n.z| < min_up,
        // f.inliers <= 2 * h.inliers) must not be accepted via the second-candidate fallback after
        // the +Z candidate is rejected.
        let mut rng = Lcg(62);
        let tilted_side = Vec3::new(0.0, -0.93, 0.367).normalize();
        let r = Quat::from_rotation_arc(Vec3::Z, tilted_side);
        let mut part = Scene::default();
        // 140 x 140 x 3 mm ribbed side face with all four side walls (walled, no table).
        part.rect(Part::Base, Vec3::new(-70.0, -70.0, 3.0), Vec3::X * 140.0, Vec3::Y * 140.0, 1.5, &mut rng, |_| false);
        let (x, y, z) = (Vec3::X * 140.0, Vec3::Y * 140.0, Vec3::Z * 3.0);
        for (o, a) in [(Vec3::new(-70.0, -70.0, 0.0), x), (Vec3::new(-70.0, 70.0, 0.0), x), (Vec3::new(-70.0, -70.0, 0.0), y), (Vec3::new(70.0, -70.0, 0.0), y)] {
            part.rect(Part::Base, o, a, z, 1.0, &mut rng, |_| false);
        }
        for (c, size) in [(Vec3::new(-30.0, -25.0, 3.0), Vec3::new(6.0, 50.0, 8.0)), (Vec3::new(24.0, -25.0, 3.0), Vec3::new(6.0, 50.0, 8.0)), (Vec3::new(-24.0, -3.0, 3.0), Vec3::new(48.0, 6.0, 8.0))] {
            part.block(Part::Object, c, size, 1.2, &mut rng);
        }
        let mut s = part.transformed(r, Vec3::ZERO);
        // A +Z-facing top flange larger than half the ribbed face (on its +normal side, with no
        // points above it so `hinted` rejects it, leaving `f` as the second-candidate fallback).
        s.rect(Part::Object, Vec3::new(-60.0, -140.0, 120.0), Vec3::X * 120.0, Vec3::Y * 100.0, 1.5, &mut rng, |_| false);
        assert_eq!(find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)), None);
    }

    #[test]
    fn find_table_same_plane_keeps_distinct_nearby_tilted_table() {
        // Review item 3: two planes ~6.3 degrees apart (dot ~ 0.9939, > 0.98 and < 0.995) passing
        // through the origin: the +Z-eligible non-table plane (|n.z| = 0.527) and the tilted table
        // (|n.z| = 0.430) must not be collapsed by `same_plane`.
        let mut rng = Lcg(63);
        let table_up = Vec3::new(0.0, -0.903_f32, 0.430).normalize();
        let r_table = Quat::from_rotation_arc(Vec3::Z, table_up);
        let mut s = Scene::default();
        s.rect(Part::Table, Vec3::new(-110.0, -110.0, 0.0), Vec3::X * 220.0, Vec3::Y * 220.0, 2.0, &mut rng, |p| p.x.abs() <= 40.0 && p.y.abs() <= 40.0);
        s.block(Part::Object, Vec3::new(-40.0, -40.0, 0.0), Vec3::new(80.0, 80.0, 50.0), 1.5, &mut rng);
        let mut s = s.transformed(r_table, Vec3::ZERO);

        // Non-table floating board through the origin (shifted along its X axis, keeping d = 0),
        // ~6.3 deg from table_up with |n.z| = 0.527.
        let board_up = Vec3::new(0.0, -0.850_f32, 0.527).normalize();
        let r_board = Quat::from_rotation_arc(Vec3::Z, board_up);
        let mut board = Scene::default();
        board.rect(Part::Board, Vec3::new(140.0, -80.0, 0.0), Vec3::X * 200.0, Vec3::Y * 160.0, 2.0, &mut rng, |_| false);
        let board = board.transformed(r_board, Vec3::ZERO);
        s.points.extend(board.points);
        s.normals.extend(board.normals);
        s.parts.extend(board.parts);

        let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("tilted table not deduplicated away");
        assert_eq!(fit.source, TableSource::Table, "{fit:?}");
        assert!(fit.plane.normal.dot(table_up) > 0.99, "{fit:?}");

        // Direct check on `same_plane`: 6.3 deg through origin is distinct (< 0.995), while
        // 2 deg around a distant centroid (500, 0, 0) is the same plane despite large `d` diff.
        let p_a = Plane { normal: board_up, d: 0.0 };
        let p_b = Plane { normal: table_up, d: 0.0 };
        assert!(!same_plane(p_a, p_b, Vec3::ZERO));

        let c = Vec3::new(500.0, 0.0, 0.0);
        let tilt2 = Quat::from_rotation_y(2.0_f32.to_radians()) * Vec3::Z;
        let p_flat = Plane { normal: Vec3::Z, d: 0.0 };
        let p_tilt = Plane { normal: tilt2, d: -tilt2.dot(c) };
        assert!(same_plane(p_flat, p_tilt, c));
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

    /// [`turntable`] with the desk all round (a scanner above it sees that): the desk and the
    /// turntable's wall all the way round, not just in front.
    fn turntable_all_round(tr: f32, desk: f32, r: f32, h: f32) -> Scene {
        let mut s = Scene::default();
        let o = Vec2::ZERO;
        ring(&mut s, Part::Table, o, tr, desk, 0.0, 1.0, false, |_| false);
        side(&mut s, Part::Board, o, tr, 0.0, 30.0, 1.0, false);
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
        // (and the points over the turntable) still say which way is up. The last two turntables
        // carry a small part, so the kept side is a minority of the points off the top; the desk
        // beside the turntable is what tells it from an object's own face.
        for (tr, desk, r, h) in [(60.0, 90.0, 20.0, 40.0), (100.0, 130.0, 25.0, 50.0), (100.0, 130.0, 40.0, 80.0), (100.0, 130.0, 25.0, 10.0), (60.0, 90.0, 10.0, 30.0)] {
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
    fn after_a_cut_upper_fragments_join_across_sparse_gaps_while_clutter_stays_out() {
        // Mirror S2's upper-shell structure: main body on the table, upper shell walls connected
        // transitively across 3.5-5.2 mm sparse gaps well above the cut, plus a resting marker
        // block 1.95 mm away, a near-cut table speckle 3.0 mm away, and a 10 mm detached ghost.
        let mut rng = Lcg(37);
        let mut s = Scene::default();
        let under = |p: Vec3| ((-30.0..=30.0).contains(&p.x) && (-20.0..=20.0).contains(&p.y)) || ((-10.0..=10.0).contains(&p.x) && (-41.95..=-21.95).contains(&p.y));
        s.rect(Part::Table, Vec3::new(-120.0, -120.0, 0.0), Vec3::X * 240.0, Vec3::Y * 240.0, 2.0, &mut rng, under);
        // Main object on the table: 60 x 40 x 35 mm.
        s.block(Part::Object, Vec3::new(-30.0, -20.0, 0.0), Vec3::new(60.0, 40.0, 35.0), 1.0, &mut rng);
        // Upper shell fragments well above the table, chained across 4.0 -> 3.5 -> 5.2 mm gaps:
        s.block(Part::Base, Vec3::new(-15.0, -5.0, 39.0), Vec3::new(30.0, 10.0, 6.0), 1.0, &mut rng);
        s.block(Part::Base, Vec3::new(-25.0, -5.0, 48.5), Vec3::new(50.0, 10.0, 31.5), 1.0, &mut rng);
        s.block(Part::Base, Vec3::new(-15.0, -5.0, 85.2), Vec3::new(30.0, 10.0, 19.8), 1.0, &mut rng);
        // Clutter 1: resting marker block 1.95 mm in front of the box, plus splinters of that block
        // 1.75 mm off its +X side and 3.0 mm from the box (closer to the marker block than the box).
        s.block(Part::Marker, Vec3::new(-10.0, -41.95, 0.0), Vec3::new(20.0, 20.0, 20.0), 1.0, &mut rng);
        for k in 0..3 {
            s.add(Part::Marker, Vec3::new(11.75, -23.0, 15.0 + 0.2 * k as f32), Vec3::Z);
        }
        // Clutter 2: small near-cut speckle 3.0 mm from the box (not resting, but < margin + 1.0 mm).
        for k in 0..10 {
            s.add(Part::Noise, Vec3::new(33.0 + 0.2 * k as f32, 0.0, 0.7 + 0.02 * k as f32), Vec3::Z);
        }
        // Clutter 3: detached ghost fragment 10 mm above the second upper lobe.
        s.block(Part::Clutter, Vec3::new(-6.0, -6.0, 115.0), Vec3::splat(12.0), 1.0, &mut rng);
        // Clutter 4: a 3 mm tall speckle 5 mm from the box's +X wall, its lowest point 0.2 mm
        // below the cut band (margin 0.5 + RESTING_MM), so it is clearly not a float comparison
        // that keeps it out: it reaches down to the band and gets only the tight gap.
        let probe = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("table");
        let anchor = Vec3::new(35.0, 0.0, 0.0);
        let band_above_anchor = 0.5 + RESTING_MM - probe.plane.height_of(anchor);
        let base = anchor + probe.plane.normal * (band_above_anchor - 0.2);
        for k in 0..7 {
            s.add(Part::Noise, base + probe.plane.normal * (0.5 * k as f32), probe.plane.normal);
        }

        let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("table");
        assert!(kept_after_cut(&s, &fit, Part::Object) >= 0.98);
        assert!(kept_after_cut(&s, &fit, Part::Base) >= 0.98, "upper fragments joined: {}", kept_after_cut(&s, &fit, Part::Base));
        for part in [Part::Table, Part::Marker, Part::Noise, Part::Clutter] {
            assert_eq!(kept_after_cut(&s, &fit, part), 0.0, "{part:?} must stay out");
        }

        // A negative seed on the bridge blocks the upper fragments behind it from joining.
        let table = KnownTable::around(fit.plane, 0.5, s.points.iter().copied());
        let seeds = Seeds { positive: Vec::new(), negative: vec![Vec3::new(0.0, 5.0, 42.0)] };
        let seg = segment_on_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(&seeds), &table);
        let obj_above = s.parts.iter().zip(&s.points).filter(|(q, p)| **q == Part::Object && table.plane.height_of(**p) >= 0.5).count();
        let obj_kept = s.parts.iter().zip(&seg.labels).filter(|(q, l)| **q == Part::Object && **l == SegmentLabel::Object).count();
        assert!(obj_kept as f32 >= 0.98 * obj_above as f32, "{obj_kept} of {obj_above}");
        assert_eq!(s.kept(&seg, Part::Base), 0.0);
    }

    #[test]
    fn a_tiny_table_remnant_does_not_block_a_fragment() {
        // A 40 x 40 x 30 mm box with a 10 x 10 x 8 mm shell fragment 4 mm off its +X side, well
        // above the cut band, and a 25-point remnant of table (a `resting` piece) between them and
        // within the fragment's distance to the box. The remnant is too small to be an object, so
        // it must not guard the fragment away: before, every resting piece was a blocker.
        let mut rng = Lcg(43);
        let mut s = Scene::default();
        s.rect(Part::Table, Vec3::new(-80.0, -80.0, 0.0), Vec3::X * 160.0, Vec3::Y * 160.0, 2.0, &mut rng, |_| false);
        s.block(Part::Object, Vec3::new(-20.0, -20.0, 0.0), Vec3::new(40.0, 40.0, 30.0), 1.0, &mut rng);
        s.block(Part::Base, Vec3::new(24.0, -5.0, 1.6), Vec3::new(10.0, 10.0, 8.0), 1.0, &mut rng);
        for k in 0..25 {
            s.add(Part::Noise, Vec3::new(21.8, -1.0 + 0.2 * k as f32, 1.0), Vec3::Z);
        }
        let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("table");
        assert!(kept_after_cut(&s, &fit, Part::Object) >= 0.98);
        assert!(kept_after_cut(&s, &fit, Part::Base) >= 0.98, "the fragment joins: {}", kept_after_cut(&s, &fit, Part::Base));
        assert_eq!(kept_after_cut(&s, &fit, Part::Noise), 0.0, "the remnant stays out");
    }

    #[test]
    fn a_negative_seed_piece_guards_fragments_near_it() {
        // Two floating pieces beside the box, above the cut band: the nearer one is a fragment
        // 4 mm from the box, the farther one is 2.5 mm from the fragment and 11.5 mm from the box.
        // A negative seed on the farther piece says it is not the object, so the fragment next to
        // it must not attach either. Before, only resting pieces guarded, and both float.
        let mut rng = Lcg(47);
        let mut s = Scene::default();
        s.rect(Part::Table, Vec3::new(-80.0, -80.0, 0.0), Vec3::X * 160.0, Vec3::Y * 160.0, 2.0, &mut rng, |_| false);
        s.block(Part::Object, Vec3::new(-20.0, -20.0, 0.0), Vec3::new(40.0, 40.0, 30.0), 1.0, &mut rng);
        s.block(Part::Base, Vec3::new(24.0, -5.0, 2.0), Vec3::new(5.0, 10.0, 8.0), 1.0, &mut rng);
        s.block(Part::Clutter, Vec3::new(31.5, -5.0, 2.0), Vec3::new(5.0, 10.0, 8.0), 1.0, &mut rng);
        let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("table");
        let table = KnownTable::around(fit.plane, 0.5, s.points.iter().copied());
        // Without the seed the fragment joins the box.
        let seg = segment_on_table(&s.points, Some(&s.normals), &SegmentConfig::default(), None, &table);
        assert!(s.kept(&seg, Part::Base) >= 0.98, "the fragment joins: {}", s.kept(&seg, Part::Base));
        // With a negative seed on the farther piece, neither the piece nor the fragment joins.
        let seeds = Seeds { positive: Vec::new(), negative: vec![Vec3::new(34.0, 0.0, 6.0)] };
        let seg = segment_on_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(&seeds), &table);
        assert_eq!(s.kept(&seg, Part::Clutter), 0.0, "the marked piece stays out");
        assert_eq!(s.kept(&seg, Part::Base), 0.0, "the fragment next to it stays out too");
        assert!(s.kept(&seg, Part::Object) >= 0.9, "the box is still the object");
    }

    #[test]
    fn floating_clutter_over_a_low_part_uses_the_tight_gap() {
        // A 60 x 60 x 1.4 mm plate lying on the table (its top below the cut band) with a 10 mm
        // boss, and a speckle floating 3 mm above its rim. The wide gap must not reach from the
        // plate's low top to the speckle: both ends of the closest approach have to stand above
        // the band.
        let mut rng = Lcg(53);
        let mut s = Scene::default();
        s.rect(Part::Table, Vec3::new(-100.0, -100.0, 0.0), Vec3::X * 200.0, Vec3::Y * 200.0, 2.0, &mut rng, |_| false);
        s.rect(Part::Object, Vec3::new(0.0, 0.0, 1.4), Vec3::X * 60.0, Vec3::Y * 60.0, 1.0, &mut rng, |_| false);
        s.block(Part::Object, Vec3::new(25.0, 25.0, 1.4), Vec3::new(10.0, 10.0, 8.0), 1.0, &mut rng);
        for k in 0..6 {
            s.add(Part::Noise, Vec3::new(63.0, 30.0, 2.0 + 0.4 * k as f32), Vec3::Z);
        }
        let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("table");
        assert!(kept_after_cut(&s, &fit, Part::Object) >= 0.98, "the plate is kept: {}", kept_after_cut(&s, &fit, Part::Object));
        assert_eq!(kept_after_cut(&s, &fit, Part::Noise), 0.0, "the speckle stays out");
    }

    #[test]
    fn a_speckle_clearly_above_the_band_still_joins_across_the_wide_gap() {
        // Known limit (see the report's open points): the wide gap is not gated by size or shape,
        // so a small fragment that stays clear of the cut band and comes within `join_gap_mm` of
        // an above-band chosen point joins, as if it were a sparse part of the shell. Pinned as a
        // test so a deliberate change shows up; the lowest point is 0.5 mm above the band, well
        // clear of float rounding.
        let mut rng = Lcg(59);
        let mut s = Scene::default();
        s.rect(Part::Table, Vec3::new(-80.0, -80.0, 0.0), Vec3::X * 160.0, Vec3::Y * 160.0, 2.0, &mut rng, |_| false);
        s.block(Part::Object, Vec3::new(-20.0, -20.0, 0.0), Vec3::new(40.0, 40.0, 30.0), 1.0, &mut rng);
        // 5 mm off the +X wall, from 2.0 mm up in 0.5 mm steps (the cut band is at 1.5 mm).
        for k in 0..6 {
            s.add(Part::Base, Vec3::new(25.0, 0.0, 2.0 + 0.5 * k as f32), Vec3::X);
        }
        let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("table");
        assert!(kept_after_cut(&s, &fit, Part::Object) >= 0.98);
        assert_eq!(kept_after_cut(&s, &fit, Part::Base), 1.0, "the speckle joins across the wide gap");
    }

    #[test]
    fn a_flat_table_sheet_at_the_cut_does_not_guard_but_a_thin_standing_plate_does() {
        // A flat sheet at the cut is table residue and must not block a fragment that is closer
        // to it than to the box; a thin plate standing on the table is a real object and still
        // keeps the fragment away.
        let mut rng = Lcg(61);
        let mut s = Scene::default();
        s.rect(Part::Table, Vec3::new(-80.0, -80.0, 0.0), Vec3::X * 160.0, Vec3::Y * 160.0, 2.0, &mut rng, |_| false);
        s.block(Part::Object, Vec3::new(-20.0, -20.0, 0.0), Vec3::new(40.0, 40.0, 30.0), 1.0, &mut rng);
        // The sheet: 40 x 40 mm at z = 1.2 mm, 4 mm off the box. The fragment is 5 mm off the
        // box, 1.9 mm above the sheet and well above the cut band: on the wide-gap path.
        s.rect(Part::Noise, Vec3::new(24.0, -20.0, 1.2), Vec3::X * 40.0, Vec3::Y * 40.0, 1.0, &mut rng, |_| false);
        s.block(Part::Base, Vec3::new(25.0, 0.0, 3.5), Vec3::new(5.0, 5.0, 5.0), 1.0, &mut rng);
        let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("table");
        assert!(kept_after_cut(&s, &fit, Part::Object) >= 0.98);
        assert!(kept_after_cut(&s, &fit, Part::Base) >= 0.98, "the fragment joins: {}", kept_after_cut(&s, &fit, Part::Base));
        assert_eq!(kept_after_cut(&s, &fit, Part::Noise), 0.0, "the sheet stays out");

        // The standing plate: 2 mm thick, 30 x 30 mm, 11 mm off the box. The fragment is 4 mm off
        // the box and 2 mm off the plate, so only the guard keeps it out.
        let mut rng = Lcg(67);
        let mut s = Scene::default();
        s.rect(Part::Table, Vec3::new(-80.0, -80.0, 0.0), Vec3::X * 160.0, Vec3::Y * 160.0, 2.0, &mut rng, |_| false);
        s.block(Part::Object, Vec3::new(-20.0, -20.0, 0.0), Vec3::new(40.0, 40.0, 30.0), 1.0, &mut rng);
        s.block(Part::Noise, Vec3::new(31.0, -15.0, 0.0), Vec3::new(2.0, 30.0, 30.0), 1.0, &mut rng);
        s.block(Part::Base, Vec3::new(24.0, 0.0, 2.0), Vec3::new(5.0, 5.0, 5.0), 1.0, &mut rng);
        let fit = find_table(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(Vec3::Z)).expect("table");
        assert!(kept_after_cut(&s, &fit, Part::Object) >= 0.98);
        assert_eq!(kept_after_cut(&s, &fit, Part::Base), 0.0, "the fragment next to the thin standing plate stays out");
        assert_eq!(kept_after_cut(&s, &fit, Part::Noise), 0.0, "the plate stays out");
    }

    /// An 80 x 80 x 3 mm plate (top at z = 3) with an H of 6 mm high ribs on it; `sides` lists
    /// which of its four side faces were scanned (a scan from above often sees none). No table.
    fn plate_with_bosses(sides: [bool; 4]) -> Scene {
        let mut rng = Lcg(41);
        let mut s = Scene::default();
        s.rect(Part::Base, Vec3::new(0.0, 0.0, 3.0), Vec3::X * 80.0, Vec3::Y * 80.0, 1.0, &mut rng, |_| false);
        let (x, y, z) = (Vec3::X * 80.0, Vec3::Y * 80.0, Vec3::Z * 3.0);
        for (k, (o, a)) in [(Vec3::ZERO, x), (Vec3::new(0.0, 80.0, 0.0), x), (Vec3::ZERO, y), (Vec3::new(80.0, 0.0, 0.0), y)].into_iter().enumerate() {
            if sides[k] {
                s.rect(Part::Base, o, a, z, 1.0, &mut rng, |_| false);
            }
        }
        // An H of ribs: two long ones joined by a cross rib (one piece).
        for (c, size) in [(Vec3::new(20.0, 25.0, 3.0), Vec3::new(4.0, 30.0, 6.0)), (Vec3::new(56.0, 25.0, 3.0), Vec3::new(4.0, 30.0, 6.0)), (Vec3::new(24.0, 38.0, 3.0), Vec3::new(32.0, 4.0, 6.0))] {
            s.block(Part::Object, c, size, 1.2, &mut rng);
        }
        s
    }

    fn kept_all(s: &Scene, seg: &Segmentation) -> f32 {
        seg.count(SegmentLabel::Object) as f32 / s.points.len() as f32
    }

    #[test]
    fn a_plate_with_bosses_and_no_table_is_kept_whole() {
        // Its top is the largest plane, but the plate's sides show under its edge: a face of the
        // part, not a table. Before, only the bosses (about a fifth) were kept.
        let s = plate_with_bosses([true; 4]);
        let c = segment_object_checked(&s.points, Some(&s.normals), &SegmentConfig::default(), None, None);
        assert!(kept_all(&s, &c.segmentation) >= 0.98, "kept {}", kept_all(&s, &c.segmentation));
        assert!(c.segmentation.support.is_none());
        assert!(c.plane.is_some_and(|e| e.walled >= MAX_WALLED && e.boundary_cells >= MIN_WALL_CELLS), "{:?}", c.plane);
        // Turned over (its underside up, the bosses facing up from a plane): the same.
        let flipped = plate_with_bosses([true; 4]).transformed(Quat::from_rotation_x(2.1), Vec3::new(5.0, -20.0, 80.0));
        let c = segment_object_checked(&flipped.points, Some(&flipped.normals), &SegmentConfig::default(), None, None);
        assert!(kept_all(&flipped, &c.segmentation) >= 0.98, "turned: kept {}", kept_all(&flipped, &c.segmentation));
    }

    #[test]
    fn a_plate_whose_sides_are_not_seen_is_unsure_not_silently_cut() {
        // Scanned from above: no wall under the plate's edge, nothing but the plane to leave out.
        // It cannot be told from a table with four boxes on it, so it is marked.
        let s = plate_with_bosses([false; 4]);
        let c = segment_object_checked(&s.points, Some(&s.normals), &SegmentConfig::default(), None, None);
        assert!(c.segmentation.support.is_some(), "taken for a table");
        assert_eq!(c.unsure, Some(Unsure::OnlyThePlane), "{:?}", c.plane);
        // With clutter standing about (a marker block, a can) the table is believed.
        let table = scene();
        let c = segment_object_checked(&table.points, Some(&table.normals), &SegmentConfig::default(), None, Some(Vec3::Z));
        assert_eq!(c.unsure, None);
        assert!(c.segmentation.support.is_some());
        // A wall under about 45 % of the edge (one side and most of another) is mixed evidence:
        // the plane stays a support, marked unsure.
        let mut part = plate_with_bosses([true, false, true, false]);
        let keep: Vec<bool> = part.points.iter().map(|p| !(p.x < 0.5 && p.y > 62.0 && p.z < 3.0)).collect();
        let mut k = keep.iter();
        part.points.retain(|_| *k.next().unwrap());
        let mut k = keep.iter();
        part.normals.retain(|_| *k.next().unwrap());
        let mut k = keep.iter();
        part.parts.retain(|_| *k.next().unwrap());
        let c = segment_object_checked(&part.points, Some(&part.normals), &SegmentConfig::default(), None, None);
        let e = c.plane.expect("plane");
        assert!(e.walled >= UNSURE_WALLED && e.walled < MAX_WALLED, "{e:?}");
        assert!(c.segmentation.support.is_some());
        assert_eq!(c.unsure, Some(Unsure::PlateEdge));
    }

    /// A half ellipsoid 80 x 60 x 50 mm (a third of the points are kept, as in `scene()`) on a bare
    /// table, `table` mm across (square, 1 mm grid, hidden under the dome), and nothing else:
    /// no marker block, can or wall. With `table` = 300 it is about 70 % of the points.
    fn dome_on_bare_table(table: f32) -> Scene {
        let mut rng = Lcg(5);
        let mut s = Scene::default();
        let (rx, ry, rz) = (80.0f32, 60.0f32, 50.0f32);
        let under_dome = |p: Vec3| (p.x / rx).powi(2) + (p.y / ry).powi(2) < 1.0;
        s.rect(Part::Table, Vec3::new(-0.5 * table, -0.5 * table, 0.0), Vec3::X * table, Vec3::Y * table, 1.0, &mut rng, under_dome);
        for i in 0..200 {
            let theta = (i as f32 + 0.5) / 200.0 * std::f32::consts::FRAC_PI_2;
            for j in 0..400 {
                let phi = j as f32 / 400.0 * std::f32::consts::TAU;
                let dir = Vec3::new(theta.sin() * phi.cos(), theta.sin() * phi.sin(), theta.cos());
                let n = Vec3::new(dir.x / rx, dir.y / ry, dir.z / rz).normalize();
                if (i * 400 + j) % 3 == 0 {
                    s.add(Part::Object, Vec3::new(rx * dir.x, ry * dir.y, rz * dir.z) + n * 0.2 * rng.next(), n);
                }
            }
        }
        s
    }

    #[test]
    fn a_part_alone_on_a_bare_table_is_not_unsure() {
        // The raw pass of a real part on an empty desk: the table is about 70 % of the points, the
        // part about 27 %, nothing else. Before, "only a plane is left out" fired on it (the check
        // counted what else was left out, and a bare table has nothing else), and Clean offered to
        // keep the whole pass, table included.
        let s = dome_on_bare_table(300.0);
        let table_share = s.parts.iter().filter(|p| **p == Part::Table).count() as f32 / s.points.len() as f32;
        assert!((0.6..0.8).contains(&table_share), "the table is {table_share} of the pass");
        for up in [None, Some(Vec3::Z)] {
            let c = segment_object_checked(&s.points, Some(&s.normals), &SegmentConfig::default(), None, up);
            assert!(s.kept(&c.segmentation, Part::Object) >= 0.98, "dome kept {}", s.kept(&c.segmentation, Part::Object));
            assert!(s.kept(&c.segmentation, Part::Table) <= 0.01, "table kept {}", s.kept(&c.segmentation, Part::Table));
            assert!(kept_all(&s, &c.segmentation) < UNSURE_KEPT_SHARE, "the part is under the share that used to be checked");
            let e = c.plane.expect("the plane");
            assert!(e.outside_share() >= TABLE_OUTSIDE_SHARE, "outside {:?}", e);
            assert_eq!(c.unsure, None, "{e:?}");
        }
        // A narrower table (a third of the width round the dome) is still a table.
        let c = segment_object_checked(&dome_on_bare_table(220.0).points, None, &SegmentConfig::default(), None, None);
        assert_eq!(c.unsure, None, "{:?}", c.plane);
    }

    #[test]
    fn the_same_ribs_on_a_plate_without_a_table_stay_unsure() {
        // The pair of the test above: ribs 40 mm across on a plate that hardly reaches beyond
        // them (outside share 0.68) are doubtful; the same ribs on a 240 mm table are not.
        let plate = plate_with_bosses([false; 4]);
        let c = segment_object_checked(&plate.points, Some(&plate.normals), &SegmentConfig::default(), None, None);
        assert_eq!(c.unsure, Some(Unsure::OnlyThePlane), "{:?}", c.plane);
        assert!(c.plane.is_some_and(|e| e.outside_share() < TABLE_OUTSIDE_SHARE));
        let mut rng = Lcg(3);
        let mut on_table = plate_with_bosses([false; 4]);
        on_table.parts.iter_mut().for_each(|p| if *p == Part::Base { *p = Part::Table });
        on_table.rect(Part::Table, Vec3::new(-80.0, -80.0, 3.0), Vec3::X * 240.0, Vec3::Y * 240.0, 1.0, &mut rng, |p| (0.0..=80.0).contains(&p.x) && (0.0..=80.0).contains(&p.y));
        let c = segment_object_checked(&on_table.points, Some(&on_table.normals), &SegmentConfig::default(), None, None);
        assert!(on_table.kept(&c.segmentation, Part::Object) >= 0.98);
        assert_eq!(c.unsure, None, "{:?}", c.plane);
    }

    /// A 400 x 400 x 3 mm plate (top at z = 3) with a Z of 4 x 6 mm ribs (along two edges and the
    /// diagonal between them): one piece that covers under a fifth of the face (its silhouette
    /// included) but spreads over all of it, as a bracket's stiffening web does. No table.
    fn plate_with_web() -> Scene {
        let mut rng = Lcg(23);
        let mut s = Scene::default();
        s.rect(Part::Base, Vec3::new(0.0, 0.0, 3.0), Vec3::X * 400.0, Vec3::Y * 400.0, 1.5, &mut rng, |_| false);
        for k in 0..100 {
            let t = 4.0 * k as f32;
            s.block(Part::Object, Vec3::new(t, 396.0, 3.0), Vec3::new(4.0, 4.0, 6.0), 1.5, &mut rng);
            s.block(Part::Object, Vec3::new(t, 0.0, 3.0), Vec3::new(4.0, 4.0, 6.0), 1.5, &mut rng);
            s.block(Part::Object, Vec3::new(396.0 - t, t, 3.0), Vec3::new(4.0, 4.0, 6.0), 1.5, &mut rng);
        }
        s
    }

    #[test]
    fn a_web_spread_over_a_plate_keeps_it_unsure_and_the_same_web_on_a_table_does_not() {
        // The web covers little of the face, so most of the band lies outside its silhouette (the
        // old measure said "table" and the plate was cut to the web without a flag); its hull is
        // the whole plate. The same part on a 1100 mm table reaches far beyond the hull.
        let plate = plate_with_web();
        let c = segment_object_checked(&plate.points, Some(&plate.normals), &SegmentConfig::default(), None, None);
        let e = c.plane.expect("the plane");
        assert!(e.band_outside as f32 / e.band_points as f32 >= TABLE_OUTSIDE_SHARE, "the silhouette alone would call it a table: {e:?}");
        assert!(e.outside_share() < TABLE_OUTSIDE_SHARE, "hull: {e:?}");
        assert!(plate.kept(&c.segmentation, Part::Object) >= 0.98 && c.segmentation.support.is_some());
        assert_eq!(c.unsure, Some(Unsure::OnlyThePlane), "{e:?}");
        let mut rng = Lcg(3);
        let mut on_table = plate_with_web();
        on_table.parts.iter_mut().for_each(|p| if *p == Part::Base { *p = Part::Table });
        on_table.rect(Part::Table, Vec3::new(-350.0, -350.0, 3.0), Vec3::X * 1100.0, Vec3::Y * 1100.0, 1.5, &mut rng, |p| (0.0..=400.0).contains(&p.x) && (0.0..=400.0).contains(&p.y));
        let c = segment_object_checked(&on_table.points, Some(&on_table.normals), &SegmentConfig::default(), None, None);
        assert!(on_table.kept(&c.segmentation, Part::Object) >= 0.98);
        assert_eq!(c.unsure, None, "{:?}", c.plane);
    }

    #[test]
    fn the_table_decision_follows_the_hull_share_near_the_line() {
        // The dome on tables of growing width: the outside share grows through the line and the
        // verdict flips exactly where it crosses (a boundary test, so a change of the rule or of
        // the measure shows).
        let mut last = None;
        let mut flips = 0;
        for table in [170.0f32, 190.0, 210.0, 230.0, 250.0, 300.0] {
            let s = dome_on_bare_table(table);
            let c = segment_object_checked(&s.points, Some(&s.normals), &SegmentConfig::default(), None, None);
            let e = c.plane.expect("the plane");
            let kept = kept_all(&s, &c.segmentation);
            let unsure = c.unsure == Some(Unsure::OnlyThePlane);
            assert_eq!(unsure, kept < UNSURE_KEPT_SHARE && e.outside_share() < TABLE_OUTSIDE_SHARE, "table {table}: kept {kept}, {e:?}");
            if last.is_some_and(|l| l != unsure) {
                flips += 1;
            }
            last = Some(unsure);
        }
        assert!(flips <= 1, "one flip at most, from unsure (narrow) to sure (wide)");
        assert_eq!(last, Some(false), "the 300 mm table is sure");
    }

    #[test]
    fn an_unsure_plane_that_would_take_most_of_the_pass_keeps_the_whole_pass_by_default() {
        assert!(whole_by_default(Some(Unsure::OnlyThePlane), 7_594, 27_446));
        assert!(whole_by_default(Some(Unsure::PlateEdge), 40, 100));
        assert!(!whole_by_default(Some(Unsure::PlateEdge), 60, 100), "most of the pass is kept anyway");
        // The other doubts already took the larger choice.
        assert!(!whole_by_default(Some(Unsure::CloseCall), 10, 100));
        assert!(!whole_by_default(Some(Unsure::LyingFlat), 10, 100));
        assert!(!whole_by_default(None, 10, 100));
    }

    /// A spherical cap (radius 60, 20 mm high, so a base 90 mm across) seen from above as a point
    /// cloud: `spacing(p)` mm apart at p (0.15 at the finest), noise `noise` mm along the normal.
    fn dome(spacing: impl Fn(Vec3) -> f32, noise: f32) -> Scene {
        let mut rng = Lcg(77);
        let mut s = Scene::default();
        let (r, h) = (60.0f32, 20.0f32);
        let top = Vec3::new(0.0, 0.0, r - h);
        let max_polar = ((r - h) / r).acos();
        let rings = (r * max_polar / 0.15) as usize;
        for i in 0..rings {
            let polar = (i as f32 + 0.5) / rings as f32 * max_polar;
            let ring_len = std::f32::consts::TAU * r * polar.sin();
            let n_ring = (ring_len / 0.15).max(1.0) as usize;
            for j in 0..n_ring {
                let az = j as f32 / n_ring as f32 * std::f32::consts::TAU;
                let n = Vec3::new(polar.sin() * az.cos(), polar.sin() * az.sin(), polar.cos());
                let p = n * r - top;
                // Thin out by the local spacing (a deterministic pick, 0.25 mm is the finest).
                let keep = (0.15 / spacing(p)).powi(2);
                if (rng.next() * 0.5 + 0.5) < keep {
                    s.add(Part::Object, p + n * noise * rng.next(), n);
                }
            }
        }
        s
    }

    // A regression guard only: it also passes on the old code (RANSAC takes the ring round this dome,
    // which "below" rejects). The tangent-plane failure is `a_dome_flank_scanned_alone_is_kept_whole`.
    #[test]
    fn a_dome_alone_is_kept_whole_whatever_its_density_and_noise() {
        // A chord or tangent plane of a curved part holds a band spread over its whole height:
        // no table. Before, the plane found round the dome's top took a quarter of it as support.
        // Dense on one flank (a density step, as where passes of other density were fused): the
        // best plane is then a tangent patch there, not the ring round the dome.
        let steps = |p: Vec3| if p.x < -15.0 { 0.15 } else if p.x > 15.0 { 0.8 } else { 0.5 };
        for (name, s) in [("density steps", dome(steps, 0.025)), ("noise 0.1", dome(|_| 0.4, 0.1)), ("plain", dome(|_| 0.4, 0.025)), ("dense flank", dome(|p| if (p - Vec3::new(-26.0, 19.0, 10.0)).length() < 14.0 { 0.1 } else { 0.5 }, 0.025))] {
            for hint in [None, Some(Vec3::Z)] {
                let c = segment_object_checked(&s.points, Some(&s.normals), &SegmentConfig::default(), None, hint);
                let seg = c.segmentation;
                assert!(kept_all(&s, &seg) >= 0.98, "{name} {hint:?}: kept {}", kept_all(&s, &seg));
            }
        }
    }

    #[test]
    fn a_dome_flank_scanned_alone_is_kept_whole() {
        // The side of a dome (sphere R 60, polar angle 25 to 50 degrees, 100 degrees of azimuth),
        // as seen from one side: its best plane is a band tangent to it, whose band lies on the
        // outline of the part. Not a table; before, the plane took the middle of the flank.
        let mut rng = Lcg(13);
        let mut s = Scene::default();
        let r = 60.0f32;
        for i in 0..170 {
            let polar = (25.0 + 25.0 * (i as f32 + 0.5) / 170.0).to_radians();
            let n_ring = (r * polar.sin() * 100.0f32.to_radians() / 0.4) as usize;
            for j in 0..n_ring {
                let az = (-50.0 + 100.0 * (j as f32 + 0.5) / n_ring as f32).to_radians();
                let n = Vec3::new(polar.sin() * az.cos(), polar.sin() * az.sin(), polar.cos());
                s.add(Part::Object, n * r + n * 0.05 * rng.next(), n);
            }
        }
        for hint in [None, Some(Vec3::Z)] {
            let c = segment_object_checked(&s.points, Some(&s.normals), &SegmentConfig::default(), None, hint);
            assert!(kept_all(&s, &c.segmentation) >= 0.98, "{hint:?}: kept {}", kept_all(&s, &c.segmentation));
        }
    }

    #[test]
    fn a_cylinder_lying_alone_is_kept_whole() {
        // R 30, 100 mm long, the top seen from above up to 82 degrees, the flanks thinning out,
        // with the point spacing changing along its length (0.5 / 0.8 / 1.3 mm). Its best plane
        // is a band of its flank, spread over the whole band: no table. Before, a third of the
        // pass was taken for the object only.
        for (name, spacing) in [("plain", [0.5f32, 0.5, 0.5]), ("density steps", [0.5, 0.8, 1.3])] {
            let mut rng = Lcg(5);
            let mut s = Scene::default();
            for i in 0..160 {
                let a = (i as f32 + 0.5) / 160.0 * 164.0f32.to_radians() - 82.0f32.to_radians();
                let n = Vec3::new(0.0, a.sin(), a.cos());
                for part in 0..3 {
                    let (x0, x1) = (-50.0 + 100.0 * part as f32 / 3.0, -50.0 + 100.0 * (part + 1) as f32 / 3.0);
                    let per_row = ((x1 - x0) / spacing[part] * a.cos().max(0.2)) as usize;
                    for j in 0..per_row {
                        let x = x0 + (x1 - x0) * (j as f32 + 0.5) / per_row as f32;
                        s.add(Part::Object, Vec3::new(x, 0.0, 30.0) + n * 30.0 + n * 0.1 * rng.next(), n);
                    }
                }
            }
            let seg = segment_object(&s.points, Some(&s.normals), &SegmentConfig::default(), None, None);
            assert!(kept_all(&s, &seg) >= 0.98, "{name}: kept {}", kept_all(&s, &seg));
        }
    }

    #[test]
    fn a_flat_plate_lying_on_the_table_is_the_object() {
        // A 90 x 60 x 3 mm plate (its top and sides scanned) on a table, a can and a marker block
        // beside it. The plate is thinner than a plane-like piece may be, but lies flat on the
        // table: it is the object, as it is after a Plane Cut. Before, the can was chosen.
        let mut rng = Lcg(23);
        let mut s = Scene::default();
        let can = Vec3::new(-90.0, -50.0, 0.0);
        let under = move |p: Vec3| (p.x.abs() <= 45.0 && p.y.abs() <= 30.0) || (p - can).truncate().length() <= 18.0 || ((70.0..=90.0).contains(&p.x) && p.y.abs() <= 10.0);
        s.rect(Part::Table, Vec3::new(-150.0, -100.0, 0.0), Vec3::X * 300.0, Vec3::Y * 200.0, 2.0, &mut rng, under);
        s.rect(Part::Object, Vec3::new(-45.0, -30.0, 3.0), Vec3::X * 90.0, Vec3::Y * 60.0, 0.7, &mut rng, |_| false);
        for (o, a) in [(Vec3::new(-45.0, -30.0, 0.0), Vec3::X * 90.0), (Vec3::new(-45.0, 30.0, 0.0), Vec3::X * 90.0), (Vec3::new(-45.0, -30.0, 0.0), Vec3::Y * 60.0), (Vec3::new(45.0, -30.0, 0.0), Vec3::Y * 60.0)] {
            s.rect(Part::Object, o, a, Vec3::Z * 3.0, 0.7, &mut rng, |_| false);
        }
        for k in 0..114 {
            let a = k as f32 / 114.0 * std::f32::consts::TAU;
            let n = Vec3::new(a.cos(), a.sin(), 0.0);
            for z in 0..=12 {
                s.add(Part::Clutter, can + n * 18.0 + Vec3::Z * z as f32, n);
            }
        }
        s.block(Part::Marker, Vec3::new(70.0, -10.0, 0.0), Vec3::new(20.0, 20.0, 12.0), 1.0, &mut rng);
        let c = segment_object_checked(&s.points, Some(&s.normals), &SegmentConfig::default(), None, Some(Vec3::Z));
        assert!(c.segmentation.support.is_some(), "the table is found");
        assert!(s.kept(&c.segmentation, Part::Object) >= 0.98, "plate kept {}", s.kept(&c.segmentation, Part::Object));
        for part in [Part::Table, Part::Clutter, Part::Marker] {
            assert!(s.kept(&c.segmentation, part) <= 0.01, "{part:?} kept {}", s.kept(&c.segmentation, part));
        }
        // The can is small beside the plate: a sure choice.
        assert_eq!(c.unsure, None, "the plate is clearly the largest piece");
        // A marker board standing on edge (not lying) is never taken for a plate.
        let mut with_board = plate_free(&s);
        with_board.rect(Part::Board, Vec3::new(-100.0, 45.0, 0.0), Vec3::X * 200.0, Vec3::Z * 60.0, 0.7, &mut rng, |_| false);
        let c = segment_object_checked(&with_board.points, Some(&with_board.normals), &SegmentConfig::default(), None, Some(Vec3::Z));
        assert_eq!(with_board.kept(&c.segmentation, Part::Board), 0.0);
    }

    /// A copy of `s`.
    fn plate_free(s: &Scene) -> Scene {
        Scene { points: s.points.clone(), normals: s.normals.clone(), parts: s.parts.clone() }
    }

    #[test]
    fn a_flat_mat_beside_the_part_is_taken_but_marked_unsure() {
        // A 120 x 100 x 4 mm mat (top and sides scanned) and a 40 mm box 25 mm away from it, on a
        // table. The mat lies flat on the table and is the larger piece, so it is taken; the box
        // (two thirds of its size, not flat) could be the part, so the choice says it is not sure.
        let mut rng = Lcg(29);
        let mut s = Scene::default();
        let under = |p: Vec3| (p.x.abs() <= 60.0 && p.y.abs() <= 50.0) || ((85.0..=125.0).contains(&p.x) && p.y.abs() <= 20.0);
        s.rect(Part::Table, Vec3::new(-160.0, -110.0, 0.0), Vec3::X * 320.0, Vec3::Y * 220.0, 2.0, &mut rng, under);
        s.rect(Part::Object, Vec3::new(-60.0, -50.0, 4.0), Vec3::X * 120.0, Vec3::Y * 100.0, 0.7, &mut rng, |_| false);
        for (o, a) in [(Vec3::new(-60.0, -50.0, 0.0), Vec3::X * 120.0), (Vec3::new(-60.0, 50.0, 0.0), Vec3::X * 120.0), (Vec3::new(-60.0, -50.0, 0.0), Vec3::Y * 100.0), (Vec3::new(60.0, -50.0, 0.0), Vec3::Y * 100.0)] {
            s.rect(Part::Object, o, a, Vec3::Z * 4.0, 0.7, &mut rng, |_| false);
        }
        s.block(Part::Marker, Vec3::new(85.0, -20.0, 0.0), Vec3::new(40.0, 40.0, 40.0), 0.7, &mut rng);
        let c = segment_object_checked(&s.points, Some(&s.normals), &SegmentConfig::default(), None, Some(Vec3::Z));
        assert!(c.segmentation.support.is_some(), "the table is found");
        assert!(s.kept(&c.segmentation, Part::Object) >= 0.98, "the mat is the larger piece");
        assert_eq!(c.unsure, Some(Unsure::LyingFlat));
        // A click on the box decides: nothing is unsure about it.
        let seeds = Seeds { positive: vec![Vec3::new(105.0, -20.0, 40.0)], negative: Vec::new() };
        let c = segment_object_checked(&s.points, Some(&s.normals), &SegmentConfig::default(), Some(&seeds), Some(Vec3::Z));
        assert!(s.kept(&c.segmentation, Part::Marker) >= 0.98 && s.kept(&c.segmentation, Part::Object) == 0.0);
    }

    #[test]
    fn a_click_keeps_a_table_whose_edge_shows_as_a_table() {
        // A 200 x 200 mm slab (its 5 mm sides scanned all round) with a box on it: without a click
        // the walled plane may be a plate and is not cut; with a click on the box the user has said
        // what the object is, and the slab is the support as it always was.
        let mut rng = Lcg(31);
        let mut s = Scene::default();
        let under = |p: Vec3| p.x.abs() <= 15.0 && p.y.abs() <= 15.0;
        s.rect(Part::Table, Vec3::new(-100.0, -100.0, 0.0), Vec3::X * 200.0, Vec3::Y * 200.0, 1.5, &mut rng, under);
        for (o, a) in [(Vec3::new(-100.0, -100.0, -5.0), Vec3::X * 200.0), (Vec3::new(-100.0, 100.0, -5.0), Vec3::X * 200.0), (Vec3::new(-100.0, -100.0, -5.0), Vec3::Y * 200.0), (Vec3::new(100.0, -100.0, -5.0), Vec3::Y * 200.0)] {
            s.rect(Part::Table, o, a, Vec3::Z * 5.0, 1.0, &mut rng, |_| false);
        }
        s.block(Part::Object, Vec3::new(-15.0, -15.0, 0.0), Vec3::new(30.0, 30.0, 30.0), 1.0, &mut rng);
        let cfg = SegmentConfig::default();
        let auto = segment_object_checked(&s.points, Some(&s.normals), &cfg, None, Some(Vec3::Z));
        assert!(auto.segmentation.support.is_none(), "walled: {:?}", auto.plane);
        let seeds = Seeds { positive: vec![Vec3::new(0.0, -15.0, 15.0)], negative: Vec::new() };
        let seeded = segment_object_checked(&s.points, Some(&s.normals), &cfg, Some(&seeds), Some(Vec3::Z));
        assert!(seeded.segmentation.support.is_some(), "{:?}", seeded.plane);
        assert!(s.kept(&seeded.segmentation, Part::Object) >= 0.98);
        assert!(s.kept(&seeded.segmentation, Part::Table) <= 0.01, "table kept {}", s.kept(&seeded.segmentation, Part::Table));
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
