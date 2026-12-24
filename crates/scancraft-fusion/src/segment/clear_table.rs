//! The clear-table route of [`segment_object_checked`](super::segment_object_checked): when a pass
//! clearly has a table, everything at the table goes and the object is chosen among the pieces
//! standing on it, as after a Plane Cut ([`choose_on_table`]). The band of the older route (1.5 mm
//! to both sides of the plane) swallows a 2 mm plate and joins clutter 6 mm away; this one does not.
//!
//! 1. [`find_table`] gives a plane. That alone proves nothing: it also takes a flat face of a part
//!    scanned without a table.
//! 2. A lower parallel surface beside it means the plane is a raised plate (a turntable, a board,
//!    a flange): the lower surface is the table then. When it cannot be confirmed the pass is
//!    kept whole and says so ([`Unsure::RaisedPlate`]): a turntable with a part and a flange with a
//!    hub are the same shape, so a raised plate is never cut away without the user.
//! 3. The plane is a table only when it is flat and level, has no wall under its edge, and is mostly
//!    seen beyond the convex hull of the piece chosen on it, in many directions: a part's own face
//!    lies under the part's features (10 % of the plane beyond them for the ice scraper's face,
//!    0 % for plates; 67 % and more for every real or synthetic table). With a wall under most of
//!    its edge it is the face of a plate scanned alone, and the pass stays whole.
//! 4. A plate with a boss whose side was not scanned passes all of that. Where the plane is no larger
//!    than a part and hardly anything stands on it, the pass stays whole and says so; with a single
//!    larger object on it the cut is made and noted ([`only_the_plane`]).
//! 5. The part's lowest rows come back ([`give_back`]), and pieces across a strip that was not seen
//!    (the module `gaps`).
//! 6. A flat face above the table with something standing on it is kept, with the note.
//!
//! Anything else is left to the older route.

use super::gaps::Gaps;
use super::*;
use std::collections::BTreeMap;

/// Points the plane search looks at.
const SEARCH_POINTS: usize = 200_000;
/// Height of the cut above the table (Plane Cut's own default).
const MARGIN_MM: f32 = 0.5;
/// Half width of the band the evidence is measured in: a 1 mm plate on the table stays out of it.
const BAND_MM: f32 = 0.5;
/// Share of the points on the plane that must lie outside the convex hull of the chosen piece
/// (`TABLE_OUTSIDE_SHARE` when that piece is under `UNSURE_KEPT_SHARE` of the pass: ribs on a plate
/// leave 68 % of it outside)...
const MIN_OUTSIDE: f32 = 0.5;
/// ...in at least this many of 16 directions from the piece's middle, with at least
/// `SECTOR_POINTS` points each.
const MIN_SECTORS: usize = 6;
const SECTOR_POINTS: usize = 10;
/// ...and nearly all round is this many.
const ALL_ROUND_SECTORS: usize = 12;
/// A table is flat: of the points facing its way from 1.5 mm under it to `BAND_MM` over it, this
/// share lies within `FLAT_MM` of it. A tangent or chord plane of a curved part has them spread
/// over the whole range.
const MIN_FLAT: f32 = 0.78;
const FLAT_MM: f32 = 0.35;
/// ...and it does not slope: between neighbouring `TILT_CELL_MM` cells less than this at the median
/// (the strip a tangent plane touches on a cylinder of radius 30 mm slopes 8 degrees).
const MAX_TILT_DEG: f32 = 3.0;
const TILT_CELL_MM: f32 = 4.0;
/// From this share of the plane's outer edge with a wall under it on it may be the face of a plate:
/// the pass is kept whole and says so ([`Unsure::PlateEdge`]). (A real table fades out up to 1.5 mm low
/// at the border of the scan: what faces up there is no wall.) From `PLATE_WALLED` on it is taken
/// for one (plates scanned alone show 84 % and more, a slab with parts of its edge in view 57 %).
const MAX_EDGE_WALLED: f32 = 0.4;
const PLATE_WALLED: f32 = 0.7;
/// A lower parallel surface: this deep under the plane found, this many points.
const LOWER_FROM_MM: f32 = 3.0;
const LOWER_TO_MM: f32 = 150.0;
const LOWER_POINTS: usize = 150;
/// Give-back: points of the part's lowest rows lie this near to a kept point...
const NEAR_MM: f32 = 1.6;
/// ...and face less up than this and lie above the table's plane, or stand well above its noise.
const ROW_MAX_UP: f32 = 0.8;
/// In the lower half of the noise only a point that faces sideways and lies on the wall above it
/// comes back: the normals of the table itself lean over at the foot of a wall.
const WALL_MAX_UP: f32 = 0.6;
const WALL_NOISE: f32 = 3.0;
const ROW_NOISE: f32 = 4.0;
const ROW_MIN_MM: f32 = 0.15;
/// How far below the table's plane the part's rows and underside may lie.
const ROW_BELOW_MM: f32 = 1.5;
/// A raised plate: a flat face at least this high above the table, this large...
const PLATE_HEIGHT_MM: f32 = 3.0;
/// Scanned without a table: from this height of its side on a plate is taken for a turntable or a board
/// (the ice scraper, cropped to itself, has 12 mm).
const DEEP_PLATE_MM: f32 = 15.0;
const PLATE_AREA_MM2: f32 = 1500.0;
/// (Clicked: this much of it in view. A part may hide most of its plate, or a strip cut it.)
const CLICKED_AREA_MM2: f32 = 300.0;
/// ...with something on it that covers this much and stands more than `PLATE_STANDING_MM` over it.
const PLATE_STANDING_MM: f32 = 0.8;
const PLATE_STANDING_MM2: f32 = 80.0;
/// ...and one connected thing on a plate lower than `MID_PLATE_MM` this much: a plate with several
/// bosses or ribs is a part.
const MID_PLATE_MM: f32 = 15.0;
const MID_PLATE_STANDING_MM2: f32 = 400.0;
/// ...on one lower than `LOW_PLATE_MM` this much, and the plate is larger than most parts: a thin plate
/// with a hub is a part.
const LOW_PLATE_MM: f32 = 9.0;
const LOW_PLATE_STANDING_MM2: f32 = 900.0;
const LOW_PLATE_AREA_MM2: f32 = 10_000.0;
const PLATE_CELL_MM: f32 = 3.0;
/// ...and seen beyond that, as a table is: this share of the face outside the hull of what stands on
/// it, in `MIN_SECTORS` directions. The floor of a tray or shell has its walls round it.
const PLATE_MIN_OUTSIDE: f32 = 0.25;

/// A plane in view over this area is taken for a table whatever stands on it (the app's tests hold a
/// 140 x 140 mm one with a part of 6 % of the points for sure)...
const SURE_AREA_MM2: f32 = 18_000.0;
/// ...a smaller one with less than this share of the pass standing on it may be: the pass stays
/// whole (a boss or hub on a plate leaves 6-19 %, the parts of the catalogue 24 % and more)...
const BARE_ABOVE_SHARE: f32 = 0.2;
/// ...and so may one with a single object on it and fewer points beside it than this: cut, with a note.
const ANOTHER_POINTS: usize = 200;

/// A plane taken for the table, with what stands on it.
#[derive(Clone)]
pub(super) struct ClearTable {
    pub table: KnownTable,
    pub evidence: PlaneEvidence,
    /// Standard deviation of the table's points about its plane (robust).
    noise: f32,
    /// +1 when the table's normals point up, -1 when the scan's normals are the other way round.
    sign: f32,
    /// Nothing but the plane itself says that it is a table ([`only_the_plane`]).
    doubt: Option<Unsure>,
    /// What stands above the cut, and the choice among it without clicks.
    above: Vec<usize>,
    chosen: Chosen,
}

pub(super) enum Verdict {
    Table(ClearTable),
    /// Nothing may be cut, and the pass says why: the plane found has another surface beside and
    /// below it that cannot be confirmed as a table ([`Unsure::RaisedPlate`]), or a wall under part of
    /// its edge ([`Unsure::PlateEdge`]).
    /// With the surface below it, if one is seen.
    Whole(PlaneEvidence, Unsure, Option<SupportPlane>),
    /// The plane found is the face of a plate, its side in view all round: the pass holds the part
    /// alone and stays whole.
    Plate(PlaneEvidence),
    /// No clear table.
    Unclear,
}

/// Coordinates on a plane.
struct OnPlane {
    plane: SupportPlane,
    u: Vec3,
    v: Vec3,
}

impl OnPlane {
    fn new(plane: SupportPlane) -> Self {
        let u = plane.normal.any_orthonormal_vector();
        OnPlane { plane, u, v: plane.normal.cross(u) }
    }

    fn at(&self, p: Vec3) -> Vec2 {
        Vec2::new(self.u.dot(p - self.plane.point), self.v.dot(p - self.plane.point))
    }

    fn cell(&self, p: Vec3, size: f32) -> [i32; 2] {
        (self.at(p) / size).floor().as_ivec2().to_array()
    }
}

/// How much of a surface is seen beyond what stands on it: the points of `on` outside the convex
/// `hull` (with `slack`), and in how many of 16 directions from `middle`.
fn beyond(on: impl Iterator<Item = Vec2>, hull: &[(f32, f32)], middle: Vec2, slack: f32) -> (usize, usize) {
    let mut sector = [0usize; 16];
    for q in on.filter(|q| !inside_hull(hull, (q.x, q.y), slack)) {
        let turn = (q - middle).to_angle() / std::f32::consts::TAU + 0.5;
        sector[((turn * 16.0) as usize).min(15)] += 1;
    }
    (sector.iter().sum(), sector.iter().filter(|n| **n >= SECTOR_POINTS).count())
}

/// The outline (convex) and the middle of points on a plane; `cell` thins them.
fn outline(q: impl Iterator<Item = Vec2>, cell: f32) -> (Vec<(f32, f32)>, Vec2) {
    let (mut cells, mut sum, mut n): (HashSet<[i32; 2]>, Vec2, usize) = (HashSet::new(), Vec2::ZERO, 0);
    for q in q {
        cells.insert((q / cell).floor().as_ivec2().to_array());
        sum += q;
        n += 1;
    }
    (convex_hull_2d(cells.iter().map(|c| ((c[0] as f32 + 0.5) * cell, (c[1] as f32 + 0.5) * cell)).collect()), sum / n.max(1) as f32)
}

/// Whether the points within `band` of `plane` are seen beyond the labelled object nearly all
/// round, as a table is (a flank of the object itself is seen to one side).
pub(super) fn seen_all_round(points: &[Vec3], plane: &SupportPlane, labels: &[SegmentLabel], band: f32, slack: f32) -> bool {
    let flat = OnPlane::new(*plane);
    let (hull, middle) = outline(points.iter().zip(labels).filter(|(p, l)| **l == SegmentLabel::Object && usable(**p)).map(|(p, _)| flat.at(*p)), 1.0);
    let on = points.iter().filter(|p| usable(**p) && plane.height_of(**p).abs() <= band).map(|p| flat.at(*p));
    // Nothing kept at all: nothing stands on it either.
    !hull.is_empty() && beyond(on, &hull, middle, slack).1 >= ALL_ROUND_SECTORS
}

/// Whether normal `n` (zero: unknown) is within 25 degrees of `up`, either way.
fn faces(n: Vec3, up: Vec3) -> bool {
    n.length_squared() < 0.25 || n.dot(up).abs() >= FACING_COS
}

fn ring(c: [i32; 2]) -> impl Iterator<Item = [i32; 2]> {
    (-1..=1).flat_map(move |x| (-1..=1).map(move |y| [c[0] + x, c[1] + y]))
}

/// Looks for a clear table under the scan (see the module docs): first as [`find_table`] sees it,
/// then, when that is not clear, with the side the largest plane's own normals face as "up". A
/// plate that hides more table than is seen round it is taken face down without that, because
/// more points lie on the table under it than stand above it.
pub(super) fn find(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, up: Option<Vec3>) -> Verdict {
    // A big pass: every nth point is enough to find a plane (Plane Cut does the same).
    let stride = (points.len() / SEARCH_POINTS).max(1);
    let every = |v: &[Vec3]| v.iter().step_by(stride).copied().collect::<Vec<_>>();
    let (sample, sample_normals) = (every(points), normals.map(every));
    let mut tried: Option<SupportPlane> = None;
    let mut attempt = |up: Option<Vec3>| {
        let Some(fit) = find_table(&sample, sample_normals.as_deref(), cfg, up) else { return Verdict::Unclear };
        if tried.is_some_and(|t| t.normal.dot(fit.plane.normal) > 0.999 && t.height_of(fit.plane.point).abs() < 0.2) {
            return Verdict::Unclear;
        }
        tried = Some(fit.plane);
        verdict(points, normals, cfg, fit.plane)
    };
    let first = attempt(up);
    if up.is_some() || !matches!(first, Verdict::Unclear | Verdict::Plate(_)) {
        return first;
    }
    let Some(plane) = sample_normals.as_deref().and_then(|n| largest_plane_facing(&sample, n, cfg)) else { return first };
    match attempt(Some(plane.normal)) {
        // `find_table` refuses a disc with a narrow strip of desk round it and its side in view
        // (too much right under its edge). The strip, seen all round, still says what it is.
        Verdict::Unclear if skirted(points, normals, plane) => verdict(points, normals, cfg, plane),
        // Nor does it take a turntable or board without a desk, its side in view.
        Verdict::Unclear => match verdict(points, normals, cfg, plane) {
            v @ Verdict::Whole(_, Unsure::RaisedPlate, _) => v,
            _ => first,
        },
        v => v,
    }
}

/// Of the points facing along `plane` from 1.5 mm under it to `BAND_MM` over it, the share within
/// `FLAT_MM` of it.
fn flatness(points: &[Vec3], normals: Option<&[Vec3]>, plane: &SupportPlane) -> f32 {
    let (mut near, mut all) = (0usize, 0usize);
    for (i, p) in points.iter().enumerate().filter(|(_, p)| usable(**p)) {
        let h = plane.height_of(*p);
        if h > -3.0 * BAND_MM && h <= BAND_MM && faces(normals.map_or(Vec3::ZERO, |n| n[i]), plane.normal) {
            all += 1;
            near += (h.abs() <= FLAT_MM) as usize;
        }
    }
    near as f32 / all.max(1) as f32
}

/// Median slope in degrees of the surface through the points `on` a plane, from the mean heights
/// of neighbouring `TILT_CELL_MM` cells.
fn tilt(points: &[Vec3], flat: &OnPlane, on: &[usize]) -> f32 {
    let mut cells: HashMap<[i32; 2], (f32, usize)> = HashMap::new();
    for &i in on {
        let c = cells.entry(flat.cell(points[i], TILT_CELL_MM)).or_default();
        c.0 += flat.plane.height_of(points[i]);
        c.1 += 1;
    }
    let height = |c: [i32; 2]| cells.get(&c).filter(|c| c.1 >= 5).map(|c| c.0 / c.1 as f32);
    let slope = |c: [i32; 2]| Some(Vec2::new(height([c[0] + 1, c[1]])?, height([c[0], c[1] + 1])?) - height(c)?);
    let mut slopes: Vec<f32> = cells.keys().filter_map(|&c| slope(c)).map(|d| (d.length() / TILT_CELL_MM).atan().to_degrees()).collect();
    if slopes.is_empty() {
        return 0.0;
    }
    let mid = slopes.len() / 2;
    *slopes.select_nth_unstable_by(mid, f32::total_cmp).1
}

/// Whether a flat, lower parallel surface shows nearly all round the points on `plane`.
fn skirted(points: &[Vec3], normals: Option<&[Vec3]>, plane: SupportPlane) -> bool {
    let Some(lower) = lower_surface(points, normals, plane) else { return false };
    if [plane, lower].iter().any(|s| flatness(points, normals, s) < MIN_FLAT) {
        return false;
    }
    let flat = OnPlane::new(plane);
    let within = |s: SupportPlane| points.iter().filter(move |p| usable(**p) && s.height_of(**p).abs() <= BAND_MM).map(|p| flat.at(*p));
    let (hull, middle) = outline(within(plane), 1.0);
    beyond(within(lower), &hull, middle, 0.0).1 >= ALL_ROUND_SECTORS
}

/// The largest plane, its normal to the side its points face by their normals (a scanner's face it).
fn largest_plane_facing(points: &[Vec3], normals: &[Vec3], cfg: &SegmentConfig) -> Option<SupportPlane> {
    let plane = find_support(points, Some(normals), cfg, None, &Seeds::default())?;
    let sum: f32 = points.iter().zip(normals).filter(|(p, _)| usable(**p) && plane.height_of(**p).abs() <= BAND_MM).map(|(_, n)| n.dot(plane.normal)).sum();
    (sum != 0.0).then(|| SupportPlane { normal: plane.normal * sum.signum(), ..plane })
}

/// Is `plane` the table, or a raised plate with a table beside and below it?
fn verdict(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, plane: SupportPlane) -> Verdict {
    let upper = judge(points, normals, cfg, plane);
    let Some(lower) = lower_surface(points, normals, plane) else {
        return match upper {
            Ok(t) if t.doubt == Some(Unsure::OnlyThePlane) => Verdict::Whole(t.evidence, Unsure::OnlyThePlane, None),
            Ok(t) => Verdict::Table(t),
            Err(r) if r.edge_only => Verdict::Whole(r.evidence, Unsure::PlateEdge, None),
            Err(r) if r.plate && r.evidence.outside_share() >= MIN_OUTSIDE && deep_plate(points, normals, &plane) => Verdict::Whole(r.evidence, Unsure::RaisedPlate, None),
            Err(r) if r.plate => Verdict::Plate(r.evidence),
            Err(_) => Verdict::Unclear,
        };
    };
    match (judge(points, normals, cfg, lower), upper) {
        // A raised plate over it confirms the table.
        (Ok(t), _) => Verdict::Table(ClearTable { doubt: None, ..t }),
        (Err(_), Ok(t)) => Verdict::Whole(t.evidence, Unsure::RaisedPlate, Some(lower)),
        // The plane found is no table for another reason. A wall under its edge is what a raised
        // plate with its side in view has.
        (Err(_), Err(Refused { evidence: e, .. })) if e.boundary_cells >= MIN_WALL_CELLS && e.walled >= MAX_EDGE_WALLED && e.outside_share() >= MIN_OUTSIDE => {
            // (What shows under the edge of a curved table is the table.)
            let desk = flatness(points, normals, &lower) >= MIN_FLAT;
            Verdict::Whole(e, if desk { Unsure::RaisedPlate } else { Unsure::OnlyThePlane }, Some(lower))
        }
        _ => Verdict::Unclear,
    }
}

/// Whether the plate with its top on `plane` and nothing under it is one a part would be put on: its
/// side reaches `DEEP_PLATE_MM` down, and something stands on it with the plate in view round it.
fn deep_plate(points: &[Vec3], normals: Option<&[Vec3]>, plane: &SupportPlane) -> bool {
    let mut depth: Vec<f32> = points.iter().filter(|p| usable(**p)).map(|p| -plane.height_of(*p)).collect();
    let k = depth.len() / 100;
    // (The deepest points but 1 %: strays.)
    let Some(deep) = (!depth.is_empty()).then(|| *depth.select_nth_unstable_by(k, |a, b| b.total_cmp(a)).1) else { return false };
    let foot = SupportPlane { point: plane.point - plane.normal * deep, ..*plane };
    deep >= DEEP_PLATE_MM && raised_plate(points, normals, &vec![SegmentLabel::Object; points.len()], &foot, None).is_some_and(|p| plane.height_of(p.point).abs() <= 1.0)
}

/// The lowest flat surface parallel to `plane` and well below it, if one is seen beside it.
fn lower_surface(points: &[Vec3], normals: Option<&[Vec3]>, plane: SupportPlane) -> Option<SupportPlane> {
    const BIN: f32 = 0.5;
    let bins = (LOWER_TO_MM / BIN) as usize;
    let mut slices = vec![0usize; bins];
    let normal = |i: usize| normals.map_or(Vec3::ZERO, |n| n[i]);
    let mut below: Vec<(Vec3, Vec3)> = Vec::new();
    for (i, p) in points.iter().enumerate().filter(|(_, p)| usable(**p)) {
        let depth = -plane.height_of(*p);
        if (LOWER_FROM_MM..LOWER_TO_MM).contains(&depth) && faces(normal(i), plane.normal) {
            slices[((depth / BIN) as usize).min(bins - 1)] += 1;
            below.push((*p, normal(i)));
        }
    }
    let window = |k: usize| slices[k.saturating_sub(1)..(k + 2).min(bins)].iter().sum::<usize>();
    // The lowest slice that holds a surface: the peak at or above the first one with enough points.
    let first = (0..bins).rev().find(|&k| window(k) >= LOWER_POINTS)?;
    let peak = (first.saturating_sub(4)..=first).max_by_key(|&k| window(k))?;
    let at = Plane { normal: plane.normal, d: -plane.normal.dot(plane.point) + (peak as f32 + 0.5) * BIN };
    let fitted = refine_facing(&below, at);
    if fitted.normal.dot(plane.normal) < FACING_COS {
        return None;
    }
    let near: Vec<Vec3> = below.iter().map(|b| b.0).filter(|p| fitted.abs_distance(*p) <= BAND_MM).collect();
    if near.len() < LOWER_POINTS {
        return None;
    }
    let centre = near.iter().sum::<Vec3>() / near.len() as f32;
    Some(SupportPlane { point: centre - fitted.normal * fitted.distance(centre), normal: fitted.normal })
}

/// Why a plane is no clear table.
struct Refused {
    evidence: PlaneEvidence,
    /// Only because a part of its edge is walled: a slab in view to its edge, or a plate.
    edge_only: bool,
    /// Flat, with a wall under most of its edge.
    plate: bool,
}

/// Is `plane` a table? Its evidence either way.
fn judge(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, plane: SupportPlane) -> Result<ClearTable, Refused> {
    let table = KnownTable::around(plane, MARGIN_MM, points.iter().copied());
    let above: Vec<usize> = (0..points.len()).filter(|&i| usable(points[i]) && plane.height_of(points[i]) >= MARGIN_MM).collect();
    let gaps = Gaps::new(normals, Some(plane));
    let chosen = choose_on_table(points, &above, cfg, &Seeds::default(), &table, Some(&gaps));
    let (up, flat) = (plane.normal, OnPlane::new(plane));
    let normal = |i: usize| normals.map_or(Vec3::ZERO, |n| n[i]);
    let size = cfg.silhouette_cell_mm;
    let mut e = PlaneEvidence { plane: Some(plane), ..Default::default() };
    let mut on: Vec<usize> = Vec::new();
    // (`side`: the wall without what may be the table itself, sagging at its edge.)
    let [mut covered, mut wall, mut side]: [HashSet<[i32; 2]>; 3] = Default::default();
    let (mut in_range, mut close) = (0usize, 0usize);
    for (i, p) in points.iter().enumerate().filter(|(_, p)| usable(**p)) {
        let h = plane.height_of(*p);
        if h > -3.0 * BAND_MM && h <= BAND_MM && faces(normal(i), up) {
            in_range += 1;
            close += (h.abs() <= FLAT_MM) as usize;
        }
        if h.abs() <= BAND_MM {
            if faces(normal(i), up) {
                on.push(i);
            }
        } else if h > 0.0 {
            covered.insert(flat.cell(*p, size));
        } else {
            if h > -WALL_DEPTH_MM {
                let cell = flat.cell(*p, size);
                wall.insert(cell);
                if h <= -cfg.plane_band_mm || normal(i).length_squared() < 0.25 || !faces(normal(i), up) {
                    side.insert(cell);
                }
            }
            e.below_points += (h < -cfg.plane_band_mm) as usize;
        }
    }
    let kept = chosen.object.len();
    e.band_points = on.len();
    e.flat_share = close as f32 / in_range.max(1) as f32;
    if kept == 0 || on.is_empty() {
        return Err(Refused { evidence: e, edge_only: false, plate: false });
    }
    let (hull, middle) = outline(chosen.object.iter().map(|&i| flat.at(points[i])), 1.0);
    let (outside, sectors) = beyond(on.iter().map(|&i| flat.at(points[i])), &hull, middle, size);
    e.band_outside_hull = outside;
    e.band_outside = e.band_outside_hull;
    let region: HashSet<[i32; 2]> = on.iter().map(|&i| flat.cell(points[i], size)).collect();
    let edge: Vec<[i32; 2]> = region.iter().copied().filter(|&c| ring(c).any(|n| !region.contains(&n) && !covered.contains(&n))).collect();
    e.boundary_cells = edge.len();
    let share = |of: &HashSet<[i32; 2]>| edge.iter().filter(|&&c| ring(c).any(|n| of.contains(&n))).count() as f32 / edge.len().max(1) as f32;
    e.walled = share(&wall);
    let sided = share(&side);
    let level = e.flat_share >= MIN_FLAT && tilt(points, &flat, &on) < MAX_TILT_DEG;
    let clear = level
        && on.len() >= cfg.min_support_points
        && e.outside_share() >= if (kept as f32) < UNSURE_KEPT_SHARE * points.len() as f32 { TABLE_OUTSIDE_SHARE } else { MIN_OUTSIDE }
        && sectors >= MIN_SECTORS
        && !cut_deletes_its_body(points, normals, &plane, MARGIN_MM);
    log::debug!(
        "clear table: {} ({} points on it, {:.2} beyond the piece in {sectors} of 16 directions, flat {:.2}, walled {:.2} ({sided:.2} without the table's own edge) of {} cells, {kept} kept)",
        if clear { "yes" } else { "no" },
        on.len(),
        e.outside_share(),
        e.flat_share,
        e.walled,
        e.boundary_cells
    );
    let walled = |share: f32| e.boundary_cells >= MIN_WALL_CELLS && e.walled >= share;
    if !clear || walled(MAX_EDGE_WALLED) && sided >= MAX_EDGE_WALLED {
        return Err(Refused { edge_only: clear && e.walled < PLATE_WALLED, plate: level && walled(PLATE_WALLED), evidence: e });
    }
    let (noise, sign) = noise_and_sign(points, normals, &plane, &on);
    let area = region.len() as f32 * size * size;
    let doubt = only_the_plane(points.len(), above.len(), kept, area);
    log::debug!("clear table: {:.0} mm2 of it in view, {} of {} points stand on it: {doubt:?}", area, above.len(), points.len());
    Ok(ClearTable { table, evidence: e, noise, sign, doubt, above, chosen })
}

/// A plate with a boss scanned without its side is a level plane seen all round what stands on it,
/// as a table is. More than a part's worth of plane is a table; a smaller one with little on it is
/// not cut, and one with a single object on it is cut with a note.
fn only_the_plane(points: usize, above: usize, kept: usize, area: f32) -> Option<Unsure> {
    if area >= SURE_AREA_MM2 {
        None
    } else if (above as f32) < BARE_ABOVE_SHARE * points as f32 {
        Some(Unsure::OnlyThePlane)
    } else {
        (above - kept < ANOTHER_POINTS).then_some(Unsure::BareTable)
    }
}

/// The noise of the points `on` a table about its plane (robust), and +1 when their normals point
/// up, -1 when the scan's normals are the other way round.
fn noise_and_sign(points: &[Vec3], normals: Option<&[Vec3]>, plane: &SupportPlane, on: &[usize]) -> (f32, f32) {
    let mut heights: Vec<f32> = on.iter().map(|&i| plane.height_of(points[i]).abs()).collect();
    if heights.is_empty() {
        return (0.0, 1.0);
    }
    let mid = heights.len() / 2;
    let noise = 1.4826 * *heights.select_nth_unstable_by(mid, f32::total_cmp).1;
    let facing_up: f32 = normals.map_or(0.0, |n| on.iter().map(|&i| n[i].dot(plane.normal)).sum());
    (noise, if facing_up < 0.0 { -1.0 } else { 1.0 })
}

/// What the user's clicks make of a clear table ([`segment_object_checked`] with seeds).
///
/// - An exclude click on the face or side of a raised plate takes that face for the table: what lies at
///   or below it goes, and the object is what stands on it. That holds for the connected piece
///   clicked, and what stands on it; every other piece of the object stays as it was.
/// - An exclude click on something that stands on a raised plate takes that thing alone (a second part on
///   the turntable); the plate and what else stands on it stay.
/// - An exclude click on the table itself says nothing new (the table is gone anyway).
/// - A keep click on something the table takes away says the table is wrong: `None`, the older
///   route decides.
pub(super) fn with_clicks(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, seeds: &Seeds, verdict: Verdict) -> Option<Checked> {
    let grid = PointGrid::new(points, 0..points.len(), 1.5);
    let hit = |s: &Vec3| grid.nearest(points, *s, SEED_REACH_MM);
    let (auto, table, foot) = match verdict {
        Verdict::Table(t) => (isolate(points, normals, cfg, &Seeds::default(), t.clone()), Some(t.clone()), Some(t.table.plane)),
        Verdict::Whole(e, why, lower) => (keep_whole(points, Some(e), why), None, lower),
        // A click on that plate or on what stands on it says that it is no part: a board without its desk.
        Verdict::Plate(e) => match plate_with_clicks(points, cfg, seeds, e) {
            Some(c) => return Some(c),
            None => (keep_whole(points, Some(e), Unsure::RaisedPlate), None, None),
        },
        Verdict::Unclear => return None,
    };
    let evidence = auto.plane?;
    let base = table.as_ref().map(|t| t.table.plane).or(evidence.plane)?;
    let pieces = Pieces::new(points, &auto.segmentation.labels, cfg, foot, base);
    let mut rest = Seeds { positive: seeds.positive.clone(), negative: Vec::new() };
    // Per clicked piece: what is clicked with it, and the lowest face clicked (the one everything on it
    // stands on; the others go with it).
    let mut plates: BTreeMap<usize, (Vec<usize>, SupportPlane)> = BTreeMap::new();
    // What goes of the things clicked that stand on a raised plate.
    let mut gone = vec![false; points.len()];
    for s in &seeds.negative {
        let on_object = hit(s).filter(|&i| auto.segmentation.labels[i] == SegmentLabel::Object);
        // A thing on the turntable goes alone: the turntable connects it with the part, whose own height says
        // nothing about it.
        let raised = auto.unsure == Some(Unsure::RaisedPlate);
        if let Some(thing) = on_object.filter(|_| raised).and_then(|i| pieces.on_plate(points, normals, cfg, i, table.is_none().then_some(base), foot)) {
            for i in thing {
                gone[i] = true;
            }
            continue;
        }
        let face = on_object.and_then(|i| {
            let (h, flat) = (base.height_of(points[i]), normals.is_none_or(|n| faces(n[i], base.normal)));
            let piece = pieces.at(points, i)?;
            let stack = pieces.stack(piece, h);
            // No table was confirmed below: the plane found is the raised plate.
            let found = (table.is_none() && (h.abs() <= 1.0 || h < 0.0 && !flat)).then_some(base);
            let face = found.or_else(|| {
                let ground = foot?;
                let h = ground.height_of(points[i]);
                let labels = pieces.labels(points.len(), &stack);
                // A click on the plate's side means the plate too.
                let named = || auto.unsure == Some(Unsure::RaisedPlate) || named_plate(points, normals, &labels, &ground).is_some();
                let side = || lowest_plate(points, normals, &labels, &ground, true).filter(|f| h < ground.height_of(f.point) + MARGIN_MM && named());
                if flat { raised_plate(points, normals, &labels, &ground, Some(h)).or_else(side) } else { side() }
            })?;
            Some((piece, stack, face))
        });
        match face {
            Some((piece, stack, face)) => {
                let plate = plates.entry(piece).or_insert_with(|| (stack.clone(), face));
                if plate.1.height_of(face.point) < 0.0 {
                    *plate = (stack, face);
                }
            }
            None if on_object.is_some() || hit(s).is_none_or(|i| auto.segmentation.labels[i] == SegmentLabel::Other) => rest.negative.push(*s),
            None => {}
        }
    }
    // "Not this" where nothing else is left of the object: the next one on the table.
    let finish = |mut c: Checked, gone: &[bool]| {
        for (l, _) in c.segmentation.labels.iter_mut().zip(gone).filter(|(_, g)| **g) {
            *l = SegmentLabel::Other;
        }
        match &table {
            Some(clear) if seeds.positive.is_empty() && c.segmentation.count(SegmentLabel::Object) == 0 => isolate(points, normals, cfg, seeds, clear.clone()),
            _ => c,
        }
    };
    // Keep clicks: on the part's lowest rows or right beside it they mean the part; on what goes
    // with the table they say the table is wrong.
    let table_wrong = |clear: &ClearTable, stays: &dyn Fn(usize) -> bool| {
        let kept = PointGrid::new(points, clear.above.iter().copied(), NEAR_MM);
        let at_table = |i: usize| !stays(i) && clear.table.plane.height_of(points[i]) < MARGIN_MM && !low_row(points, normals, i, clear);
        rest.positive.iter().any(|s| hit(s).is_none_or(at_table) && kept.nearest(points, *s, NEAR_MM).is_none())
    };
    if let (true, Some(clear)) = (plates.is_empty(), &table) {
        return (!table_wrong(clear, &|_| false)).then(|| finish(isolate(points, normals, cfg, &rest, clear.clone()), &gone));
    }
    // The pieces no click touched stay, whatever was clicked beside them.
    let excluded: HashSet<usize> = rest.negative.iter().filter_map(|s| pieces.at(points, hit(s)?)).collect();
    let clicked: HashSet<usize> = plates.values().flat_map(|(stack, face)| stack.iter().copied().chain(pieces.under(points, stack, face))).collect();
    let stays: Vec<bool> = (0..pieces.members.len()).map(|c| !clicked.contains(&c) && !excluded.contains(&c) && (table.is_some() || pieces.is_object(points, c, foot, cfg))).collect();
    let stay_at = |i: usize| auto.segmentation.labels[i] == SegmentLabel::Object && pieces.at(points, i).is_some_and(|c| stays[c]);
    // Without a table and a plate the pieces clicked go; where that is everything the older route decides.
    // (Keep clicks alone choose, which is for the older route as well; beside a thing that goes they agree with what stays.)
    let mut out = (plates.is_empty() && (rest.positive.is_empty() || gone.contains(&true)) && stays.contains(&true)).then(|| Checked { segmentation: Segmentation { labels: vec![SegmentLabel::Other; points.len()], support: None }, plane: Some(evidence), unsure: auto.unsure });
    for (stack, face) in plates.into_values() {
        // On this plate: the object but for the pieces that stay and the other plates clicked. What was left
        // out of the object at first comes in only with a keep click.
        let mine: HashSet<usize> = stack.into_iter().collect();
        // The things clicked go when something else stands there; the only one is the part, whatever of it was clicked.
        let standing: Vec<usize> = (0..points.len()).filter(|&i| pieces.of[i].is_some_and(|c| mine.contains(&c)) && face.height_of(points[i]) >= MARGIN_MM).collect();
        if standing.iter().any(|&i| gone[i]) {
            let (thing, sizes) = linked_pieces(points, &standing, cfg.cut_link_mm.max(0.05));
            let clicked: HashSet<usize> = standing.iter().zip(&thing).filter(|(i, _)| gone[**i]).map(|(_, t)| *t).collect();
            if !(0..sizes.len()).any(|t| !clicked.contains(&t) && sizes[t] >= cfg.min_object_points) {
                standing.iter().for_each(|&i| gone[i] = false);
            }
        }
        let not_here = |i: usize| pieces.of[i].map_or(rest.positive.is_empty(), |c| stays[c] || clicked.contains(&c) && !mine.contains(&c));
        let above: Vec<usize> = (0..points.len()).filter(|&i| usable(points[i]) && !gone[i] && face.height_of(points[i]) >= MARGIN_MM && !not_here(i)).collect();
        let on: Vec<usize> = (0..points.len()).filter(|&i| usable(points[i]) && face.height_of(points[i]).abs() <= BAND_MM && !not_here(i) && normals.is_none_or(|n| faces(n[i], face.normal))).collect();
        let (noise, sign) = noise_and_sign(points, normals, &face, &on);
        let table = KnownTable::around(face, MARGIN_MM, on.iter().map(|&i| points[i]));
        let chosen = choose_on_table(points, &above, cfg, &Seeds::default(), &table, Some(&Gaps::new(normals, Some(face))));
        let clear = ClearTable { table, evidence: PlaneEvidence { plane: Some(face), ..evidence }, noise, sign, doubt: None, above, chosen };
        if table_wrong(&clear, &stay_at) {
            return None;
        }
        // (A keep click elsewhere says nothing about what stands on this plate.)
        let here = PointGrid::new(points, clear.above.iter().copied(), NEAR_MM);
        let on_plate = |s: &Vec3| here.nearest(points, *s, SEED_REACH_MM).is_some();
        let own = Seeds { positive: rest.positive.iter().filter(|s| on_plate(s)).copied().collect(), negative: rest.negative.iter().filter(|s| on_plate(s)).copied().collect() };
        let one = if stays.contains(&true) && own.positive.is_empty() {
            // With other pieces kept there is no choice to make here: it could drop the half of a part that
            // a strip crosses. All that stands on the plate stays, but for what was clicked.
            let (piece, _) = linked_pieces(points, &clear.above, cfg.cut_link_mm.max(0.05));
            let out: HashSet<usize> = own.negative.iter().filter_map(|s| here.nearest(points, *s, SEED_REACH_MM)).filter_map(|i| clear.above.binary_search(&i).ok()).map(|k| piece[k]).collect();
            let object = clear.above.iter().zip(&piece).filter(|(i, c)| pieces.of[**i].is_some() && !out.contains(c)).map(|(i, _)| *i).collect();
            let chosen = Chosen { object, margin: f32::INFINITY, close: Vec::new(), flat_rival: false, joined: false };
            isolate(points, normals, cfg, &Seeds::default(), ClearTable { chosen, ..clear })
        } else {
            isolate(points, normals, cfg, &own, clear)
        };
        out = Some(match out {
            None => one,
            Some(mut all) => {
                for (l, o) in all.segmentation.labels.iter_mut().zip(&one.segmentation.labels) {
                    if *o == SegmentLabel::Object {
                        *l = SegmentLabel::Object;
                    }
                }
                all.unsure = all.unsure.or(one.unsure);
                all
            }
        });
    }
    let mut out = out?;
    if stays.contains(&true) {
        for (i, l) in out.segmentation.labels.iter_mut().enumerate() {
            if stay_at(i) {
                *l = SegmentLabel::Object;
            }
        }
        // The table under all of them, when it is known.
        out.segmentation.support = table.as_ref().map(|t| t.table.plane);
    }
    Some(finish(out, &gone))
}

/// Clicks never empty a pass: the connected pieces with a keep click, or without one every piece but the
/// ones excluded. `None` when that leaves nothing. (Two plates scanned without a table: their common
/// top is no table.)
pub(super) fn pieces_clicked(points: &[Vec3], cfg: &SegmentConfig, seeds: &Seeds) -> Option<Checked> {
    let all: Vec<usize> = (0..points.len()).filter(|&i| usable(points[i])).collect();
    let (piece, _) = linked_pieces(points, &all, cfg.cut_link_mm.max(0.05));
    let grid = PointGrid::new(points, all.iter().copied(), 1.5);
    let hit = |s: &[Vec3]| s.iter().filter_map(|s| all.binary_search(&grid.nearest(points, *s, SEED_REACH_MM)?).ok()).map(|k| piece[k]).collect::<HashSet<usize>>();
    let out = hit(&seeds.negative);
    // A piece that was excluded too says nothing about the others.
    let keep: HashSet<usize> = hit(&seeds.positive).difference(&out).copied().collect();
    let mut labels = vec![SegmentLabel::Other; points.len()];
    let mut kept = 0;
    for (&i, _) in all.iter().zip(&piece).filter(|(_, c)| !out.contains(c) && (keep.is_empty() || keep.contains(c))) {
        labels[i] = SegmentLabel::Object;
        kept += 1;
    }
    (kept >= cfg.min_object_points).then_some(Checked { segmentation: Segmentation { labels, support: None }, plane: None, unsure: None })
}

/// Outline on the base plane, middle there, and lowest height over it (but for 1 %).
type Shape = (Vec<(f32, f32)>, Vec2, f32);

/// The connected pieces of the kept object above the surface it stands on.
struct Pieces {
    members: Vec<Vec<usize>>,
    /// The piece of every point of theirs.
    of: Vec<Option<usize>>,
    near: PointGrid,
    shape: Vec<Shape>,
    flat: OnPlane,
}

impl Pieces {
    fn new(points: &[Vec3], labels: &[SegmentLabel], cfg: &SegmentConfig, foot: Option<SupportPlane>, base: SupportPlane) -> Self {
        let object: Vec<usize> = (0..points.len()).filter(|&i| labels[i] == SegmentLabel::Object && foot.is_none_or(|f| f.height_of(points[i]) >= MARGIN_MM)).collect();
        let (label, sizes) = linked_pieces(points, &object, cfg.cut_link_mm.max(0.05));
        let mut members = vec![Vec::new(); sizes.len()];
        let mut of = vec![None; points.len()];
        for (&i, &c) in object.iter().zip(&label) {
            members[c].push(i);
            of[i] = Some(c);
        }
        let flat = OnPlane::new(base);
        let shape = members
            .iter()
            .map(|m| {
                let (hull, middle) = outline(m.iter().map(|&i| flat.at(points[i])), 1.0);
                let mut h: Vec<f32> = m.iter().map(|&i| base.height_of(points[i])).collect();
                let k = h.len() / 100;
                (hull, middle, *h.select_nth_unstable_by(k, f32::total_cmp).1)
            })
            .collect();
        Pieces { members, of, near: PointGrid::new(points, object.into_iter(), 1.5), shape, flat }
    }

    /// The piece of object point `i`; one of the lowest rows, given back, belongs to the piece above it.
    fn at(&self, points: &[Vec3], i: usize) -> Option<usize> {
        self.of[i].or_else(|| self.near.nearest(points, points[i], SEED_REACH_MM).and_then(|j| self.of[j]))
    }

    /// Piece `c`, clicked at height `h` over the base, with what stands on it but is not connected
    /// with it (a part whose foot the scanner did not see).
    fn stack(&self, c: usize, h: f32) -> Vec<usize> {
        let on = |k: usize| k == c || self.shape[k].2 >= h - 1.5 && inside_hull(&self.shape[c].0, self.shape[k].1.into(), 0.0);
        (0..self.members.len()).filter(|&k| on(k)).collect()
    }

    /// The pieces that are nothing but parts of the plate with its top on `face`: below it and within
    /// the outline of the `stack` clicked (a side the scanner saw apart from the top).
    fn under(&self, points: &[Vec3], stack: &[usize], face: &SupportPlane) -> Vec<usize> {
        let part_of = |i: usize| face.height_of(points[i]) < MARGIN_MM && stack.iter().any(|&s| inside_hull(&self.shape[s].0, self.flat.at(points[i]).into(), NEAR_MM));
        (0..self.members.len()).filter(|c| !stack.contains(c) && 20 * self.members[*c].iter().filter(|&&i| part_of(i)).count() >= 19 * self.members[*c].len()).collect()
    }

    /// What a click on point `i` takes away when `i` stands on a raised plate of its piece (`plate` when that is
    /// known, else the lowest one): the points connected with `i` above that plate, or, where `i` is the
    /// face or side of a smaller plate with something on it, those up to its face.
    fn on_plate(&self, points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, i: usize, plate: Option<SupportPlane>, foot: Option<SupportPlane>) -> Option<Vec<usize>> {
        let c = self.of[i]?;
        let mut labels = self.labels(points.len(), &[c]);
        let plate = plate.or_else(|| lowest_plate(points, normals, &labels, &foot?, false).or_else(|| raised_plate(points, normals, &labels, &foot?, None)))?;
        let above: Vec<usize> = self.members[c].iter().copied().filter(|&k| plate.height_of(points[k]) >= MARGIN_MM).collect();
        let (label, _) = linked_pieces(points, &above, cfg.cut_link_mm.max(0.05));
        let clicked = label[above.binary_search(&i).ok()?];
        let thing: Vec<usize> = above.into_iter().zip(label).filter(|(_, l)| *l == clicked).map(|(k, _)| k).collect();
        labels.fill(SegmentLabel::Other);
        thing.iter().for_each(|&k| labels[k] = SegmentLabel::Object);
        let h = plate.height_of(points[i]);
        let side = || lowest_plate(points, normals, &labels, &plate, true).filter(|f| h < plate.height_of(f.point) + MARGIN_MM);
        let flat = normals.is_none_or(|n| faces(n[i], plate.normal));
        let face = if flat { raised_plate(points, normals, &labels, &plate, Some(h)).or_else(side) } else { side() };
        Some(thing.into_iter().filter(|&k| face.is_none_or(|f| f.height_of(points[k]) < MARGIN_MM)).collect())
    }

    /// Without a confirmed table: whether piece `c` is an object, not a crumb or a strip of that table.
    fn is_object(&self, points: &[Vec3], c: usize, foot: Option<SupportPlane>, cfg: &SegmentConfig) -> bool {
        let m = &self.members[c];
        m.len() >= cfg.min_object_points && foot.is_none_or(|f| m.iter().filter(|&&i| f.height_of(points[i]) > 2.0).count() >= cfg.min_object_points / 4)
    }

    fn labels(&self, points: usize, pieces: &[usize]) -> Vec<SegmentLabel> {
        let mut labels = vec![SegmentLabel::Other; points];
        for &i in pieces.iter().flat_map(|&c| &self.members[c]) {
            labels[i] = SegmentLabel::Object;
        }
        labels
    }
}

/// A pass that holds a plate alone ([`Verdict::Plate`]: the plane is its face, its side in view
/// all round), without the loose clutter beside it: the plate's own piece and what belongs to it.
/// Before, the whole pass was kept without a note, and loose points tens of millimetres beside
/// the part stayed in (R2 of `revo-scraper-v1` kept 23 418 instead of 22 828 points, which turned
/// Align round by 177 degrees and read Good).
///
/// Pieces are found over all points, the plane's included, so the plate is never cut
/// ([`linked_pieces`], as in [`plate_with_clicks`]); the plate is the piece with the most points
/// on the plane. A piece beside it is clutter only when it is **small** against the plate (under
/// `LYING_RIVAL_SHARE` of its points, the share at which the lying-flat rule takes a piece for
/// possibly the part), **clearly apart** (further than `cfg.cut_join_gap_mm`, the tight gap the
/// module keeps near a cut plane so a marker block or table speckle is not taken with the part)
/// and **off the plane** (no point within `BAND_MM` facing the plane's way: a patch of the part's
/// own face or a sticker on it stays, the side of a block that only crosses the plane's height
/// does not). A near piece joins silently, as pieces within the join gap do elsewhere in the
/// module; a large piece (a second part, or a patch of the part scanned separately) stays with
/// the `CloseCall` note. `None` when no piece lies on the
/// plane, and the pass is kept whole as before.
pub(super) fn plate_pieces(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, e: PlaneEvidence) -> Option<Checked> {
    let plane = e.plane?;
    let all: Vec<usize> = (0..points.len()).filter(|&i| usable(points[i])).collect();
    let (piece, sizes) = linked_pieces(points, &all, cfg.cut_link_mm.max(0.05));
    let mut members: Vec<Vec<usize>> = vec![Vec::new(); sizes.len()];
    let mut on = vec![0usize; sizes.len()];
    for (k, &i) in all.iter().enumerate() {
        members[piece[k]].push(i);
        on[piece[k]] += (plane.height_of(points[i]).abs() <= BAND_MM && faces(normals.map_or(Vec3::ZERO, |n| n[i]), plane.normal)) as usize;
    }
    let plate = (0..sizes.len()).max_by_key(|&c| on[c])?;
    (on[plate] > 0).then_some(())?;
    // Near: within `cut_join_gap_mm` of the plate's points — the tight gap the module uses near a
    // cut plane, so a marker block or table speckle beside the part is not taken with it. The
    // grid's cell is that reach, so one ring of cells covers it; with the gap 0 nothing is near.
    let reach = cfg.cut_join_gap_mm.max(0.0);
    let near = PointGrid::new(points, members[plate].iter().copied(), reach.max(0.05));
    let mut labels = vec![SegmentLabel::Other; points.len()];
    let mut large = false;
    let (mut dropped, mut dropped_points) = (0usize, 0usize);
    for c in 0..sizes.len() {
        let keep = c == plate
            || on[c] > 0
            || {
                if sizes[c] as f32 >= LYING_RIVAL_SHARE * sizes[plate] as f32 {
                    large = true;
                    true
                } else {
                    // Small and off the plane: clutter only when clearly apart.
                    let apart = reach <= 0.0 || !members[c].iter().any(|&i| near.nearest(points, points[i], reach).is_some());
                    if apart {
                        dropped += 1;
                        dropped_points += sizes[c];
                    }
                    !apart
                }
            };
        if keep {
            for &i in &members[c] {
                labels[i] = SegmentLabel::Object;
            }
        }
    }
    log::debug!(
        "plate pass: {} pieces, the plate's {} points, {} on the plane; dropped {dropped} pieces / {dropped_points} points; large piece kept: {large}",
        sizes.len(),
        sizes[plate],
        on[plate]
    );
    Some(Checked { segmentation: Segmentation { labels, support: None }, plane: Some(e), unsure: large.then_some(Unsure::CloseCall) })
}

/// Clicks on a pass that holds a plate alone: everything stays but the loose pieces excluded. `None`
/// when a click excludes the plate itself or something on it, or keeps something that stands on it.
fn plate_with_clicks(points: &[Vec3], cfg: &SegmentConfig, seeds: &Seeds, e: PlaneEvidence) -> Option<Checked> {
    let plane = e.plane?;
    let all: Vec<usize> = (0..points.len()).filter(|&i| usable(points[i])).collect();
    let (piece, sizes) = linked_pieces(points, &all, cfg.cut_link_mm.max(0.05));
    let grid = PointGrid::new(points, all.iter().copied(), 1.5);
    let hit = |s: &Vec3| grid.nearest(points, *s, SEED_REACH_MM).and_then(|i| all.binary_search(&i).ok());
    let mut on = vec![0usize; sizes.len()];
    for (k, &i) in all.iter().enumerate() {
        on[piece[k]] += (plane.height_of(points[i]).abs() <= BAND_MM) as usize;
    }
    let plate = (0..sizes.len()).max_by_key(|&c| on[c])?;
    if !seeds.positive.iter().all(|s| hit(s).is_some_and(|k| piece[k] == plate && plane.height_of(points[all[k]]) <= BAND_MM)) {
        return None;
    }
    let out: HashSet<usize> = seeds.negative.iter().filter_map(hit).map(|k| piece[k]).collect();
    if out.contains(&plate) {
        return None;
    }
    let mut labels = vec![SegmentLabel::Other; points.len()];
    for (&i, c) in all.iter().zip(&piece) {
        if !out.contains(c) {
            labels[i] = SegmentLabel::Object;
        }
    }
    Some(Checked { segmentation: Segmentation { labels, support: None }, plane: Some(e), unsure: None })
}

/// Whether point `i`, below the cut, looks like a part's lowest row rather than the table.
fn low_row(points: &[Vec3], normals: Option<&[Vec3]>, i: usize, clear: &ClearTable) -> bool {
    let h = clear.table.plane.height_of(points[i]);
    let up = normals.map(|n| n[i]).filter(|n| n.length_squared() > 0.25).map(|n| clear.sign * n.dot(clear.table.plane.normal));
    h >= -ROW_BELOW_MM && (h > (ROW_NOISE * clear.noise).max(ROW_MIN_MM) || up.is_some_and(|u| u < ROW_MAX_UP))
}

/// The object on a clear table: the pieces standing on it chosen as after a Plane Cut (with the
/// user's `seeds`), every one that may be it when others are close, with the part's lowest rows given back.
pub(super) fn isolate(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, seeds: &Seeds, clear: ClearTable) -> Checked {
    let ClearTable { table, evidence, noise, sign, doubt, above, mut chosen } = clear;
    // (Clicks are the user's say.)
    let mut unsure = doubt.filter(|_| seeds.positive.is_empty() && seeds.negative.is_empty());
    let gaps = Gaps::new(normals, Some(table.plane));
    // Every piece that may be the object: chosen again with a point of each, as clicks would.
    let several = Seeds { positive: chosen.close.iter().map(|&i| points[i]).collect(), negative: seeds.negative.clone() };
    if !seeds.positive.is_empty() || !seeds.negative.is_empty() {
        // An exclude click on one of them leaves the others.
        let rest = seeds.positive.is_empty() && several.positive.len() > 1;
        chosen = choose_on_table(points, &above, cfg, if rest { &several } else { seeds }, &table, Some(&gaps));
        // "Not this": the next object, not the marker board beside it.
        if seeds.positive.is_empty() && chosen.flat_rival {
            let mut also = seeds.clone();
            also.negative.push(points[chosen.object[0]]);
            chosen = choose_on_table(points, &above, cfg, &also, &table, Some(&gaps));
        }
    } else if chosen.close.len() > 1 {
        unsure = Some(Unsure::CloseCall);
        chosen = choose_on_table(points, &above, cfg, &several, &table, Some(&gaps));
    } else if !chosen.joined && chosen.flat_rival {
        unsure = Some(Unsure::LyingFlat);
    }
    if chosen.joined && unsure != Some(Unsure::CloseCall) {
        unsure = Some(Unsure::Joined);
    }
    let mut labels = vec![SegmentLabel::Other; points.len()];
    for (i, p) in points.iter().enumerate() {
        if usable(*p) && table.plane.height_of(*p) < table.margin_mm {
            labels[i] = SegmentLabel::Support;
        }
    }
    for &i in &chosen.object {
        labels[i] = SegmentLabel::Object;
    }
    give_back(points, normals, &mut labels, &chosen.object, &table, noise, sign);
    if named_plate(points, normals, &labels, &table.plane).is_some() {
        unsure = Some(Unsure::RaisedPlate);
    }
    Checked { segmentation: Segmentation { labels, support: Some(table.plane) }, plane: Some(evidence), unsure }
}

/// The part's lowest rows, which the cut took with the table: points right beside a kept one
/// that do not face up like the table, or stand clear of its noise; and an underside (facing
/// down, under the object). Table beside the part or in its holes faces up at table height: it
/// stays out. Right at the foot of a wall the table's normals lean over: such a point comes back
/// only when it lies above the plane or on the wall itself.
fn give_back(points: &[Vec3], normals: Option<&[Vec3]>, labels: &mut [SegmentLabel], object: &[usize], table: &KnownTable, noise: f32, sign: f32) {
    let plane = &table.plane;
    let flat = OnPlane::new(*plane);
    let low: Vec<usize> = object.iter().copied().filter(|&i| plane.height_of(points[i]) < table.margin_mm + NEAR_MM).collect();
    let upness = |i: usize| normals.map(|n| n[i]).filter(|n| n.length_squared() > 0.25).map(|n| sign * n.dot(plane.normal));
    let sides = ProximityGrid::new(points, low.iter().copied().filter(|&i| upness(i).is_some_and(|u| u.abs() < ROW_MAX_UP)), NEAR_MM);
    let near = ProximityGrid::new(points, low.into_iter(), NEAR_MM);
    let on_wall = |i: usize| match (normals, sides.nearest_within(points, points[i], NEAR_MM)) {
        (Some(n), Some((_, q))) => (points[i] - points[q]).dot(n[q].normalize_or_zero()).abs() <= WALL_NOISE * noise,
        _ => false,
    };
    let footprint: HashSet<[i32; 2]> = object.iter().map(|&i| flat.cell(points[i], 1.5)).collect();
    let clear_of_noise = (ROW_NOISE * noise).max(ROW_MIN_MM);
    let back: Vec<usize> = (0..points.len())
        .filter(|&i| labels[i] == SegmentLabel::Support)
        .filter(|&i| {
            let h = plane.height_of(points[i]);
            if h < -ROW_BELOW_MM {
                return false;
            }
            let up = upness(i);
            if up.is_some_and(|u| u <= -0.5) && footprint.contains(&flat.cell(points[i], 1.5)) {
                return true;
            }
            (h > clear_of_noise || up.is_some_and(|u| u < ROW_MAX_UP && (h > 0.0 || u < WALL_MAX_UP && on_wall(i)))) && near.has_within(points, points[i], NEAR_MM)
        })
        .collect();
    for i in back {
        labels[i] = SegmentLabel::Object;
    }
}

/// Cells of the largest connected patch.
fn largest_patch(cells: &HashSet<[i32; 2]>) -> usize {
    let mut left = cells.clone();
    let mut largest = 0;
    while let Some(&c) = left.iter().next() {
        left.remove(&c);
        let (mut open, mut n) = (vec![c], 0);
        while let Some(c) = open.pop() {
            n += 1;
            open.extend(ring(c).filter(|k| left.remove(k)));
        }
        largest = largest.max(n);
    }
    largest
}

/// The raised plate the note is about, if the kept object has one.
fn named_plate(points: &[Vec3], normals: Option<&[Vec3]>, labels: &[SegmentLabel], table: &SupportPlane) -> Option<SupportPlane> {
    raised_plate(points, normals, labels, table, None).or_else(|| lowest_plate(points, normals, labels, table, false))
}

/// The lowest raised plate of the kept object: what everything else stands on. (The largest one may be the
/// part's own top.)
fn lowest_plate(points: &[Vec3], normals: Option<&[Vec3]>, labels: &[SegmentLabel], table: &SupportPlane, clicked: bool) -> Option<SupportPlane> {
    const BIN: f32 = 0.5;
    const TRIES: usize = 12;
    let mut slices: BTreeMap<i32, usize> = BTreeMap::new();
    for (i, p) in points.iter().enumerate().filter(|(i, _)| labels[*i] == SegmentLabel::Object) {
        let h = table.height_of(*p);
        if h >= PLATE_HEIGHT_MM && faces(normals.map_or(Vec3::ZERO, |n| n[i]), table.normal) {
            *slices.entry((h / BIN) as i32).or_default() += 1;
        }
    }
    // A plate's slice holds a good part of what the fullest one does.
    let most = slices.values().copied().max()?;
    let full = slices.iter().filter(|(_, &n)| 10 * n >= most).map(|(&k, _)| k);
    full.take(TRIES).find_map(|k| plate_at(points, normals, labels, table, Some((k as f32 + 0.5) * BIN), clicked))
}

/// A flat face of the kept object, parallel to the table and well above it, with something
/// standing on it: a turntable or a board under the part, or a flange with a hub. The largest such
/// face, or the one clicked at height `at` above the table.
fn raised_plate(points: &[Vec3], normals: Option<&[Vec3]>, labels: &[SegmentLabel], table: &SupportPlane, at: Option<f32>) -> Option<SupportPlane> {
    plate_at(points, normals, labels, table, at, at.is_some())
}

/// [`raised_plate`]; `clicked`: the user said that the face goes, so it need not look like a plate as much.
fn plate_at(points: &[Vec3], normals: Option<&[Vec3]>, labels: &[SegmentLabel], table: &SupportPlane, at: Option<f32>, clicked: bool) -> Option<SupportPlane> {
    const BIN: f32 = 0.5;
    let flat = OnPlane::new(*table);
    let normal = |i: usize| normals.map_or(Vec3::ZERO, |n| n[i]);
    let high: Vec<(usize, f32)> = (0..points.len()).filter(|&i| labels[i] == SegmentLabel::Object).map(|i| (i, table.height_of(points[i]))).filter(|(_, h)| *h >= PLATE_HEIGHT_MM).collect();
    let mut slices: HashMap<i32, usize> = HashMap::new();
    for (_, h) in high.iter().filter(|(i, _)| faces(normal(*i), table.normal)) {
        *slices.entry((h / BIN) as i32).or_default() += 1;
    }
    let window = |k: i32| (k - 1..=k + 1).map(|j| slices.get(&j).copied().unwrap_or(0)).sum::<usize>();
    let level = match at {
        Some(h) => h,
        None => (slices.keys().copied().max_by_key(|&k| (window(k), -k))? as f32 + 0.5) * BIN,
    };
    // (Asked for one height: a thin part on the plate must not tilt it.)
    let reach = if at.is_some() { 1.0 } else { 3.0 };
    let near: Vec<(Vec3, Vec3)> = high.iter().filter(|(_, h)| (h - level).abs() < reach).map(|(i, _)| (points[*i], normal(*i))).collect();
    let face = refine_facing(&near, Plane { normal: table.normal, d: -table.normal.dot(table.point) - level });
    if face.normal.dot(table.normal) < FACING_COS {
        return None;
    }
    let facing: Vec<Vec3> = near.iter().filter(|(p, n)| (-3.0 * BAND_MM..=BAND_MM).contains(&face.distance(*p)) && faces(*n, face.normal)).map(|d| d.0).collect();
    let in_range = facing.len();
    let on: Vec<Vec3> = facing.into_iter().filter(|p| face.abs_distance(*p) <= FLAT_MM).collect();
    if (on.len() as f32) < MIN_FLAT * in_range as f32 {
        return None;
    }
    let cells: HashSet<[i32; 2]> = on.iter().map(|p| flat.cell(*p, PLATE_CELL_MM)).collect();
    let area = PLATE_CELL_MM * PLATE_CELL_MM;
    if on.is_empty() || (cells.len() as f32) * area < if clicked { CLICKED_AREA_MM2 } else { PLATE_AREA_MM2 } {
        return None;
    }
    let footprint = filled_silhouette(cells);
    let standing: HashSet<[i32; 2]> = high.iter().map(|(i, _)| points[*i]).filter(|p| face.distance(*p) > PLATE_STANDING_MM).map(|p| flat.cell(p, PLATE_CELL_MM)).filter(|c| footprint.contains(c)).collect();
    if (standing.len() as f32) * area < PLATE_STANDING_MM2 {
        return None;
    }
    if !clicked && level < MID_PLATE_MM {
        let largest = largest_patch(&standing) as f32 * area;
        let low = level < LOW_PLATE_MM;
        if largest < if low { LOW_PLATE_STANDING_MM2 } else { MID_PLATE_STANDING_MM2 } || low && (footprint.len() as f32) * area < LOW_PLATE_AREA_MM2 {
            return None;
        }
    }
    // Its outline, one cell wider: the cells next to it are its foot and its shadow.
    let (hull, middle) = outline(standing.iter().flat_map(|c| ring(*c)).map(|c| (Vec2::new(c[0] as f32, c[1] as f32) + 0.5) * PLATE_CELL_MM), PLATE_CELL_MM);
    let (beyond, sectors) = beyond(on.iter().map(|p| flat.at(*p)), &hull, middle, 0.0);
    log::debug!("raised plate? {:.1} mm up, {:.2} of it beyond what stands on it in {sectors} directions", table.height_of(on[0]), beyond as f32 / on.len() as f32);
    // (A click on it says enough: a part may cover most of its disc.)
    if !clicked && ((beyond as f32) < PLATE_MIN_OUTSIDE * on.len() as f32 || sectors < MIN_SECTORS) {
        return None;
    }
    let centre = on.iter().sum::<Vec3>() / on.len() as f32;
    Some(SupportPlane { point: centre - face.normal * face.distance(centre), normal: face.normal })
}
