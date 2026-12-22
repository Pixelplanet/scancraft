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
//! 3. The plane is a table only when it is flat, has no wall under its edge, and is mostly seen
//!    beyond the convex hull of the piece chosen on it, in many directions: a part's own face lies
//!    under the part's features (10 % of the plane beyond them for the ice scraper's face, 0 % for
//!    plates; 67 % and more for every real or synthetic table).
//! 4. The part's lowest rows come back ([`give_back`]).
//! 5. A flat face high above the table with something standing on it is kept, with the note.
//!
//! Anything else is left to the older route, unchanged.

use super::*;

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
/// A table is flat: of the points facing its way from 1.5 mm under it to `BAND_MM` over it, this
/// share lies within `FLAT_MM` of it. A tangent or chord plane of a curved part has them spread
/// over the whole range.
const MIN_FLAT: f32 = 0.78;
const FLAT_MM: f32 = 0.35;
/// A sheet-like piece left out that has at least this share of the chosen piece's points: the other
/// flank of a part cut by a chord plane, not something beside the part.
const MAX_SHEET_LEFT: f32 = 0.5;
/// From this share of the plane's outer edge with a wall under it on it is no table.
const MAX_EDGE_WALLED: f32 = 0.4;
/// A lower parallel surface: this deep under the plane found, this many points.
const LOWER_FROM_MM: f32 = 3.0;
const LOWER_TO_MM: f32 = 150.0;
const LOWER_POINTS: usize = 150;
/// Give-back: points of the part's lowest rows lie this near to a kept point...
const NEAR_MM: f32 = 1.6;
/// ...and face less up than this, or stand this many times the table's noise above it.
const ROW_MAX_UP: f32 = 0.8;
const ROW_NOISE: f32 = 4.0;
const ROW_MIN_MM: f32 = 0.15;
/// How far below the table's plane the part's rows and underside may lie.
const ROW_BELOW_MM: f32 = 1.5;
/// A raised plate: a flat face at least this high above the table, this large...
const PLATE_HEIGHT_MM: f32 = 9.0;
const PLATE_AREA_MM2: f32 = 1500.0;
/// ...with something on it that covers this much and stands more than `PLATE_STANDING_MM` over it.
const PLATE_STANDING_MM: f32 = 0.8;
const PLATE_STANDING_MM2: f32 = 80.0;
const PLATE_CELL_MM: f32 = 3.0;
/// ...and seen beyond that, as a table is: this share of the face outside the hull of what stands on
/// it, in `MIN_SECTORS` directions. The floor of a tray or shell has its walls round it.
const PLATE_MIN_OUTSIDE: f32 = 0.25;

/// A plane taken for the table, with what stands on it.
pub(super) struct ClearTable {
    pub table: KnownTable,
    pub evidence: PlaneEvidence,
    /// Standard deviation of the table's points about its plane (robust).
    noise: f32,
    /// +1 when the table's normals point up, -1 when the scan's normals are the other way round.
    sign: f32,
    /// What stands above the cut, and the choice among it without clicks.
    above: Vec<usize>,
    chosen: Chosen,
}

pub(super) enum Verdict {
    Table(ClearTable),
    /// The plane found has another surface beside and below it, which cannot be confirmed as a
    /// table: a raised plate, nothing may be cut.
    RaisedPlate(PlaneEvidence),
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

/// Whether normal `n` (zero: unknown) is within 25 degrees of `up`, either way.
fn faces(n: Vec3, up: Vec3) -> bool {
    n.length_squared() < 0.25 || n.dot(up).abs() >= FACING_COS
}

fn ring(c: [i32; 2]) -> impl Iterator<Item = [i32; 2]> {
    (-1..=1).flat_map(move |x| (-1..=1).map(move |y| [c[0] + x, c[1] + y]))
}

/// Looks for a clear table under the scan (see the module docs).
pub(super) fn find(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, up: Option<Vec3>) -> Verdict {
    // A big pass: every nth point is enough to find a plane (Plane Cut does the same).
    let stride = (points.len() / SEARCH_POINTS).max(1);
    let fit = if stride == 1 {
        find_table(points, normals, cfg, up)
    } else {
        let every = |v: &[Vec3]| v.iter().step_by(stride).copied().collect::<Vec<_>>();
        find_table(&every(points), normals.map(every).as_deref(), cfg, up)
    };
    let Some(fit) = fit else { return Verdict::Unclear };
    let upper = judge(points, normals, cfg, fit.plane);
    let Some(lower) = lower_surface(points, normals, fit.plane) else {
        return match upper {
            Ok(t) => Verdict::Table(t),
            Err(_) => Verdict::Unclear,
        };
    };
    match (judge(points, normals, cfg, lower), upper) {
        (Ok(t), _) => Verdict::Table(t),
        (Err(_), Ok(t)) => Verdict::RaisedPlate(t.evidence),
        // The plane found is no table for another reason. A wall under its edge is what a raised
        // plate with its side in view has.
        (Err(_), Err(e)) if e.boundary_cells >= MIN_WALL_CELLS && e.walled >= MAX_EDGE_WALLED && e.outside_share() >= MIN_OUTSIDE => Verdict::RaisedPlate(e),
        _ => Verdict::Unclear,
    }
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

/// Is `plane` a table? Its evidence either way.
fn judge(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, plane: SupportPlane) -> Result<ClearTable, PlaneEvidence> {
    let table = KnownTable::around(plane, MARGIN_MM, points.iter().copied());
    let above: Vec<usize> = (0..points.len()).filter(|&i| usable(points[i]) && plane.height_of(points[i]) >= MARGIN_MM).collect();
    let chosen = choose_on_table(points, &above, cfg, &Seeds::default(), &table);
    let (up, flat) = (plane.normal, OnPlane::new(plane));
    let normal = |i: usize| normals.map_or(Vec3::ZERO, |n| n[i]);
    let size = cfg.silhouette_cell_mm;
    let mut e = PlaneEvidence { plane: Some(plane), ..Default::default() };
    let mut on: Vec<usize> = Vec::new();
    // The piece's outline from its extreme points per cell row would do; cells keep it small.
    let mut piece: HashSet<[i32; 2]> = HashSet::new();
    let (mut covered, mut wall): (HashSet<[i32; 2]>, HashSet<[i32; 2]>) = (HashSet::new(), HashSet::new());
    let (mut in_range, mut close, mut middle, mut kept) = (0usize, 0usize, Vec2::ZERO, 0usize);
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
                wall.insert(flat.cell(*p, size));
            }
            e.below_points += (h < -cfg.plane_band_mm) as usize;
        }
    }
    for &i in &chosen.object {
        piece.insert(flat.cell(points[i], 1.0));
        middle += flat.at(points[i]);
        kept += 1;
    }
    e.band_points = on.len();
    e.flat_share = close as f32 / in_range.max(1) as f32;
    if kept == 0 || on.is_empty() {
        return Err(e);
    }
    middle /= kept as f32;
    let hull = convex_hull_2d(piece.iter().map(|c| (c[0] as f32 + 0.5, c[1] as f32 + 0.5)).collect());
    let mut sector = [0usize; 16];
    for &i in &on {
        let q = flat.at(points[i]);
        if !inside_hull(&hull, (q.x, q.y), size) {
            e.band_outside_hull += 1;
            let turn = (q - middle).to_angle() / std::f32::consts::TAU + 0.5;
            sector[((turn * 16.0) as usize).min(15)] += 1;
        }
    }
    e.band_outside = e.band_outside_hull;
    let region: HashSet<[i32; 2]> = on.iter().map(|&i| flat.cell(points[i], size)).collect();
    let edge: Vec<[i32; 2]> = region.iter().copied().filter(|&c| ring(c).any(|n| !region.contains(&n) && !covered.contains(&n))).collect();
    e.boundary_cells = edge.len();
    e.walled = edge.iter().filter(|&&c| ring(c).any(|n| wall.contains(&n))).count() as f32 / edge.len().max(1) as f32;
    let sectors = sector.iter().filter(|n| **n >= SECTOR_POINTS).count();
    let clear = on.len() >= cfg.min_support_points
        && e.outside_share() >= if (kept as f32) < UNSURE_KEPT_SHARE * points.len() as f32 { TABLE_OUTSIDE_SHARE } else { MIN_OUTSIDE }
        && sectors >= MIN_SECTORS
        && e.flat_share >= MIN_FLAT
        && !(e.boundary_cells >= MIN_WALL_CELLS && e.walled >= MAX_EDGE_WALLED)
        && chosen.sheet_left < MAX_SHEET_LEFT
        && !cut_deletes_its_body(points, normals, &plane, MARGIN_MM);
    log::debug!(
        "clear table: {} ({} points on it, {:.2} beyond the piece in {sectors} of 16 directions, flat {:.2}, walled {:.2} of {} cells, {kept} kept)",
        if clear { "yes" } else { "no" },
        on.len(),
        e.outside_share(),
        e.flat_share,
        e.walled,
        e.boundary_cells
    );
    if !clear {
        return Err(e);
    }
    let mut heights: Vec<f32> = on.iter().map(|&i| plane.height_of(points[i]).abs()).collect();
    let mid = heights.len() / 2;
    let noise = 1.4826 * *heights.select_nth_unstable_by(mid, f32::total_cmp).1;
    let facing_up: f32 = on.iter().map(|&i| normal(i).dot(up)).sum();
    Ok(ClearTable { table, evidence: e, noise, sign: if facing_up < 0.0 { -1.0 } else { 1.0 }, above, chosen })
}

/// The object on a clear table: the pieces standing on it chosen as after a Plane Cut (with the
/// user's `seeds`), both when the best two are close, with the part's lowest rows given back.
pub(super) fn isolate(points: &[Vec3], normals: Option<&[Vec3]>, cfg: &SegmentConfig, seeds: &Seeds, clear: ClearTable) -> Checked {
    let ClearTable { table, evidence, noise, sign, above, mut chosen } = clear;
    let mut unsure = None;
    if !seeds.positive.is_empty() || !seeds.negative.is_empty() {
        chosen = choose_on_table(points, &above, cfg, seeds, &table);
    } else if chosen.margin < CLOSE_CALL_SIZE_RATIO {
        unsure = Some(Unsure::CloseCall);
        // Both: chosen again with a point of each, as the user's clicks would.
        let both = Seeds { positive: chosen.close.iter().map(|&i| points[i]).collect(), negative: Vec::new() };
        chosen = choose_on_table(points, &above, cfg, &both, &table);
    } else if chosen.flat_rival {
        unsure = Some(Unsure::LyingFlat);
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
    if raised_plate(points, normals, &labels, &table.plane).is_some() {
        unsure = Some(Unsure::RaisedPlate);
    }
    Checked { segmentation: Segmentation { labels, support: Some(table.plane) }, plane: Some(evidence), unsure }
}

/// The part's lowest rows, which the cut took with the table: points right beside a kept one
/// that do not face up like the table, or stand clear of its noise; and an underside (facing
/// down, under the object). Table beside the part or in its holes faces up at table height: it
/// stays out.
fn give_back(points: &[Vec3], normals: Option<&[Vec3]>, labels: &mut [SegmentLabel], object: &[usize], table: &KnownTable, noise: f32, sign: f32) {
    let plane = &table.plane;
    let flat = OnPlane::new(*plane);
    let low: Vec<usize> = object.iter().copied().filter(|&i| plane.height_of(points[i]) < table.margin_mm + NEAR_MM).collect();
    let near = ProximityGrid::new(points, low.into_iter(), NEAR_MM);
    let footprint: HashSet<[i32; 2]> = object.iter().map(|&i| flat.cell(points[i], 1.5)).collect();
    let clear_of_noise = (ROW_NOISE * noise).max(ROW_MIN_MM);
    let back: Vec<usize> = (0..points.len())
        .filter(|&i| labels[i] == SegmentLabel::Support)
        .filter(|&i| {
            let h = plane.height_of(points[i]);
            if h < -ROW_BELOW_MM {
                return false;
            }
            let up = normals.map(|n| n[i]).filter(|n| n.length_squared() > 0.25).map(|n| sign * n.dot(plane.normal));
            if up.is_some_and(|u| u <= -0.5) && footprint.contains(&flat.cell(points[i], 1.5)) {
                return true;
            }
            (h > clear_of_noise || up.is_some_and(|u| u < ROW_MAX_UP)) && near.has_within(points, points[i], NEAR_MM)
        })
        .collect();
    for i in back {
        labels[i] = SegmentLabel::Object;
    }
}

/// A flat face of the kept object, parallel to the table and well above it, with something
/// standing on it: a turntable or a board under the part, or a flange with a hub.
pub(super) fn raised_plate(points: &[Vec3], normals: Option<&[Vec3]>, labels: &[SegmentLabel], table: &SupportPlane) -> Option<SupportPlane> {
    const BIN: f32 = 0.5;
    let flat = OnPlane::new(*table);
    let normal = |i: usize| normals.map_or(Vec3::ZERO, |n| n[i]);
    let high: Vec<(usize, f32)> = (0..points.len()).filter(|&i| labels[i] == SegmentLabel::Object).map(|i| (i, table.height_of(points[i]))).filter(|(_, h)| *h >= PLATE_HEIGHT_MM).collect();
    let mut slices: HashMap<i32, usize> = HashMap::new();
    for (_, h) in high.iter().filter(|(i, _)| faces(normal(*i), table.normal)) {
        *slices.entry((h / BIN) as i32).or_default() += 1;
    }
    let window = |k: i32| (k - 1..=k + 1).map(|j| slices.get(&j).copied().unwrap_or(0)).sum::<usize>();
    let peak = slices.keys().copied().max_by_key(|&k| (window(k), -k))?;
    let level = (peak as f32 + 0.5) * BIN;
    let near: Vec<(Vec3, Vec3)> = high.iter().filter(|(_, h)| (h - level).abs() < 3.0).map(|(i, _)| (points[*i], normal(*i))).collect();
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
    if on.is_empty() || (cells.len() as f32) * area < PLATE_AREA_MM2 {
        return None;
    }
    let footprint = filled_silhouette(cells);
    let standing: HashSet<[i32; 2]> = high.iter().map(|(i, _)| points[*i]).filter(|p| face.distance(*p) > PLATE_STANDING_MM).map(|p| flat.cell(p, PLATE_CELL_MM)).filter(|c| footprint.contains(c)).collect();
    if (standing.len() as f32) * area < PLATE_STANDING_MM2 {
        return None;
    }
    let middle = standing.iter().map(|c| Vec2::new(c[0] as f32 + 0.5, c[1] as f32 + 0.5)).sum::<Vec2>() / standing.len() as f32 * PLATE_CELL_MM;
    let hull = convex_hull_2d(standing.iter().flat_map(|c| ring(*c)).map(|c| (c[0] as f32 * PLATE_CELL_MM, c[1] as f32 * PLATE_CELL_MM)).collect());
    let mut sector = [0usize; 16];
    let mut beyond = 0usize;
    for p in &on {
        let q = flat.at(*p);
        if !inside_hull(&hull, (q.x, q.y), 0.0) {
            beyond += 1;
            let turn = (q - middle).to_angle() / std::f32::consts::TAU + 0.5;
            sector[((turn * 16.0) as usize).min(15)] += 1;
        }
    }
    let sectors = sector.iter().filter(|n| **n >= SECTOR_POINTS).count();
    log::debug!("raised plate? {:.1} mm up, {:.2} of it beyond what stands on it in {sectors} directions", table.height_of(on[0]), beyond as f32 / on.len() as f32);
    if (beyond as f32) < PLATE_MIN_OUTSIDE * on.len() as f32 || sectors < MIN_SECTORS {
        return None;
    }
    let centre = on.iter().sum::<Vec3>() / on.len() as f32;
    Some(SupportPlane { point: centre - face.normal * face.distance(centre), normal: face.normal })
}
