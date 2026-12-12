//! The fused output surface: one surfel per occupied fusion voxel, with a confidence per surfel.
//!
//! One observation creates a surfel, so without further care every stray measurement becomes a
//! permanent point. Each surfel therefore carries a confidence (observations weighted by how
//! squarely the sensor saw the surface, times how well their normals agree), and only surfels that
//! are either confident on their own or *supported* by confident neighbours are part of the output.
//! A surface seen once is kept because its neighbours vouch for it; an isolated point is not.
//! Surfels that a later view sees through (free-space carving) are removed.
//!
//! Support is evaluated on a coarse grid (`coarse_voxels` fusion voxels per cell): a surfel's
//! support is the summed confidence of the 3 x 3 x 3 coarse cells around it. Visibility is kept up
//! to date incrementally: only cells whose content changed (and their neighbours) are re-evaluated.
//!
//! Pose-led passes (laser lines) additionally require the surfel's **own** observations to come
//! from spread-out viewpoints ([`SurfaceFilter::min_view_spread_mm`]): a wrong line pairing makes
//! a *dense* sheet from a single viewpoint, which passes the support rule on its own, and
//! repeating it over a short run of frames at a similar pose adds nothing new. A real surface
//! stays put in the world while the scanner moves, so its own observations spread out. The spread
//! is the farthest scanner position from the first one plus `R` times the largest change of the
//! viewing direction (`VIEW_ROTATION_MM_PER_RAD`), so rotation counts as well. It is tracked per
//! surfel, not over the neighbourhood: real surface next to a stray sheet vouches for itself
//! only, not for the sheet.

use crate::voxel_map::Surfel;
use glam::Vec3;
use std::collections::{HashMap, HashSet};

/// Output filtering of the fused surface (see the module docs).
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceFilter {
    /// `false` outputs every surfel that has not been carved away.
    pub enabled: bool,
    /// Confidence at which a surfel is output regardless of its neighbours (about the number of
    /// consistent, head-on observations).
    pub min_confidence: f32,
    /// Summed confidence of the 3 x 3 x 3 coarse-cell neighbourhood at which a surfel is output.
    /// A flat patch seen once head-on fills that neighbourhood with ~140 surfels of confidence ~1.
    pub min_support: f32,
    /// Fusion voxels per coarse cell edge.
    pub coarse_voxels: i32,
    /// Spread (mm) a surfel's **own** observations must reach for it to be output, *in addition
    /// to* confidence or support: the farthest scanner position from the first one plus
    /// [`VIEW_ROTATION_MM_PER_RAD`] times the largest change of viewing direction. `0` disables
    /// the rule, which is what dense depth sources (Full-field HD, VCSEL, Hybrid) use; pose-led
    /// passes (laser lines) set it so that a dense sheet from one viewpoint is not confirmed by
    /// its own observations, however many of them there are — nor by real surface next to it.
    pub min_view_spread_mm: f32,
    /// Merge an observation into an existing surfel up to this far *along that surfel's normal*
    /// (and within one fusion voxel across it), instead of only within one voxel in 3D. `0`
    /// keeps the plain voxel merge. Dense depth placed by marker poses (no ICP) sets it: the
    /// frames of one surface then scatter by a few tenths of a millimetre along the normal, and
    /// the plain merge stacked them as separate layers, a band about 1 mm thick
    /// (`Tracker::use_dense_marker_fusion`). Averaging along the normal makes one layer whose
    /// noise falls with every frame, like a TSDF does.
    ///
    /// With it on, the observation joins the surfel that is **laterally nearest** among those
    /// whose height is within a band of it ([`MERGE_BAND_FRACTION`] of this distance, widened to
    /// [`MERGE_SLACK_MM`] beyond the surfel nearest in height), *before* any nearest-in-3D rule.
    /// The 3D rule first sorted observations by height into surfels a fraction of a millimetre
    /// apart (each new observation joins the surfel its own noise put it nearest to), so the
    /// surfels kept a scatter of 0.1 mm however many frames they had seen (2026-12-12:
    /// `tests/fine_relief_fusion.rs`, 0.16 mm relief, depth/noise 1.4 against 11 for the plain mean
    /// of the same points; now about 6).
    pub merge_along_normal_mm: f32,
    /// A surfel is output only once this many observations merged into it (`0` or `1`: off),
    /// *in addition to* confidence or support. Dense marker-placed depth sets it so that a
    /// stray patch one frame saw is not kept as surface.
    pub min_observations: u32,
}

impl Default for SurfaceFilter {
    fn default() -> Self {
        Self {
            enabled: true,
            min_confidence: 2.5,
            min_support: 24.0,
            coarse_voxels: 4,
            min_view_spread_mm: 0.0,
            merge_along_normal_mm: 0.0,
            min_observations: 0,
        }
    }
}

/// Share of the merge distance within which the height of a surfel does not matter when an
/// observation picks its surfel: inside the band the laterally nearest one wins, so the frames of
/// one piece of surface average into it, instead of being sorted by height into stacked surfels.
pub const MERGE_BAND_FRACTION: f32 = 0.35;
/// An observation further from every surfel than the band still joins the sheet it belongs to:
/// all surfels within this much (mm) of the one nearest in height compete laterally.
pub const MERGE_SLACK_MM: f32 = 0.4;

/// Working distance (mm) behind the rotation term of the pose-spread rule: a change of the
/// scanner's viewing direction by `θ` counts as `R * θ` mm of spread. 300 mm is the POP 4's
/// typical working distance. A wrong pairing's sheet moves with the scanner under rotation, so
/// it cannot gather observations from widely different directions; real surface can.
pub const VIEW_ROTATION_MM_PER_RAD: f32 = 300.0;

/// Where an observation was made from, world frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct View {
    /// The scanner position at the observation.
    pub position: Vec3,
    /// The scanner's viewing direction (sensor +Y), unit length.
    pub forward: Vec3,
}

#[derive(Debug, Clone, Copy)]
struct Info {
    /// Sum of |cos| of the angle between surface normal and viewing ray over all observations.
    view_weight: f32,
    /// Sum of the (sign-aligned) observed unit normals.
    normal_sum: Vec3,
    misses: u32,
    /// Confidence currently counted in the coarse cell.
    confidence: f32,
    key: [i32; 3],
    coarse: [i32; 3],
    carved: bool,
    visible: bool,
    reported: bool,
}

/// The spread of one surfel's own observation viewpoints (pose-led passes only; the parallel
/// vector [`SurfaceModel::views`] is absent while the rule is off, so dense depth models keep
/// their old size). 32 bytes per surfel.
#[derive(Debug, Clone, Copy)]
struct ViewSpread {
    /// The scanner position of the first observation.
    first_position: Vec3,
    /// Its viewing direction.
    first_forward: Vec3,
    /// Farthest scanner position from `first_position` over all observations, mm; negative while
    /// no observation carried a viewpoint.
    farthest_mm: f32,
    /// Smallest dot product of an observation's viewing direction with `first_forward` (the
    /// largest direction change is `acos` of this).
    min_forward_dot: f32,
}

impl Default for ViewSpread {
    fn default() -> Self {
        Self { first_position: Vec3::ZERO, first_forward: Vec3::Y, farthest_mm: -1.0, min_forward_dot: 1.0 }
    }
}

impl ViewSpread {
    /// Merges one observation's viewpoint into the spread.
    fn note(&mut self, view: View) {
        let forward = view.forward.normalize_or(Vec3::Y);
        if self.farthest_mm < 0.0 {
            self.first_position = view.position;
            self.first_forward = forward;
            self.farthest_mm = 0.0;
            self.min_forward_dot = 1.0;
            return;
        }
        self.farthest_mm = self.farthest_mm.max(self.first_position.distance(view.position));
        self.min_forward_dot = self.min_forward_dot.min(self.first_forward.dot(forward));
    }

    /// How spread out the surfel's own observations are, mm: the farthest scanner position from
    /// the first one plus [`VIEW_ROTATION_MM_PER_RAD`] times the largest viewing-direction change.
    fn spread_mm(&self) -> f32 {
        if self.farthest_mm < 0.0 {
            return 0.0;
        }
        let angle = self.min_forward_dot.clamp(-1.0, 1.0).acos();
        self.farthest_mm + VIEW_ROTATION_MM_PER_RAD * angle
    }
}

#[derive(Debug, Clone, Default)]
struct Coarse {
    members: Vec<u32>,
    confidence: f32,
}

/// What changed in the output surface since the consumer last asked
/// ([`Tracker::take_update`](crate::Tracker::take_update)).
#[derive(Debug, Clone)]
pub enum SurfaceUpdate {
    /// New points to add to the consumer's copy.
    Append(Vec<scancraft_core::Point3D>),
    /// Points were removed (noise carving, keyframe discard): replace the copy with these.
    Replace(Vec<scancraft_core::Point3D>),
}

#[derive(Debug, Clone)]
pub struct SurfaceModel {
    voxel_mm: f32,
    filter: SurfaceFilter,
    surfels: Vec<Surfel>,
    info: Vec<Info>,
    /// Per-surfel viewpoint spread, one entry per surfel, allocated only once an observation
    /// carries a [`View`] (pose-led passes). `None` otherwise: dense depth models pay nothing.
    views: Option<Vec<ViewSpread>>,
    cells: HashMap<[i32; 3], u32>,
    coarse: HashMap<[i32; 3], Coarse>,
    dirty: HashSet<[i32; 3]>,
    /// Surfels that became visible and were not handed out yet.
    unreported: Vec<u32>,
    visible: usize,
    /// Increases whenever handed-out points are withdrawn or the model is cleared.
    revision: u64,
    /// `revision` at the last [`take_update`](Self::take_update).
    update_revision: u64,
    /// Handed-out points withdrawn since the consumer last took a full copy.
    withdrawn_pending: usize,
}

impl SurfaceModel {
    pub fn new(voxel_mm: f32, filter: SurfaceFilter) -> Self {
        Self {
            voxel_mm: voxel_mm.max(1e-3),
            filter,
            surfels: Vec::new(),
            info: Vec::new(),
            views: None,
            cells: HashMap::new(),
            coarse: HashMap::new(),
            dirty: HashSet::new(),
            unreported: Vec::new(),
            visible: 0,
            revision: 0,
            update_revision: 0,
            withdrawn_pending: 0,
        }
    }

    /// Points handed out (by [`take_new`](Self::take_new)) that have since been removed from the
    /// output, counted since the last full copy ([`take_update`](Self::take_update) returning
    /// `Replace`, or [`mark_all_reported`](Self::mark_all_reported)). Lets a consumer that shows
    /// the model live decide when a full refresh is worth it (e.g. above 1 % of its points, or
    /// when the user pauses). A cleared model counts as `usize::MAX`.
    pub fn withdrawn_pending(&self) -> usize {
        self.withdrawn_pending
    }

    /// Output surfels (visible after the last [`refresh`](Self::refresh)).
    pub fn len(&self) -> usize {
        self.visible
    }

    pub fn is_empty(&self) -> bool {
        self.visible == 0
    }

    /// All surfels ever created, carved and filtered ones included.
    pub fn stored(&self) -> usize {
        self.surfels.len()
    }

    pub fn revision(&self) -> u64 {
        self.revision
    }

    pub fn filter(&self) -> &SurfaceFilter {
        &self.filter
    }

    /// Turns the pose-spread requirement on (`mm` > 0) or off (`0`), and re-evaluates every
    /// stored cell (the rule applies to surfels already fused, not only to new ones).
    pub fn set_min_view_spread_mm(&mut self, mm: f32) {
        let mm = if mm.is_finite() && mm > 0.0 { mm } else { 0.0 };
        if self.filter.min_view_spread_mm == mm {
            return;
        }
        self.filter.min_view_spread_mm = mm;
        self.dirty.extend(self.coarse.keys().copied());
        self.refresh();
    }

    /// Sets the merge-along-normal distance and the observation minimum
    /// ([`SurfaceFilter::merge_along_normal_mm`], [`SurfaceFilter::min_observations`]) and
    /// re-evaluates every stored cell. The merge distance applies to what is inserted from now
    /// on; the minimum also to surfels already fused.
    pub fn set_dense_rules(&mut self, merge_along_normal_mm: f32, min_observations: u32) {
        let merge = if merge_along_normal_mm.is_finite() && merge_along_normal_mm > 0.0 { merge_along_normal_mm } else { 0.0 };
        if self.filter.merge_along_normal_mm == merge && self.filter.min_observations == min_observations {
            return;
        }
        self.filter.merge_along_normal_mm = merge;
        self.filter.min_observations = min_observations;
        self.dirty.extend(self.coarse.keys().copied());
        self.refresh();
    }

    /// Removes everything. Points handed out so far are withdrawn (the revision increases) and
    /// what is fused next counts as already handed out until [`mark_all_reported`] says otherwise.
    /// Adapts the support neighbourhood to the sampling density of the source: coarse cells become
    /// at least four point spacings wide, so a sparsely sampled surface (low resolution, far away)
    /// finds as many neighbours as a densely sampled one. Ignored once surfels exist.
    pub fn set_point_spacing(&mut self, spacing_mm: f32) {
        if !self.surfels.is_empty() || !(spacing_mm > 0.0 && spacing_mm.is_finite()) {
            return;
        }
        let needed = (4.0 * spacing_mm / self.voxel_mm).ceil().min(64.0) as i32;
        self.filter.coarse_voxels = self.filter.coarse_voxels.max(needed);
    }

    pub fn clear(&mut self) {
        let filter = self.filter.clone();
        let (revision, update_revision) = (self.revision + 1, self.update_revision);
        *self = Self::new(self.voxel_mm, filter);
        self.revision = revision;
        self.update_revision = update_revision;
        self.withdrawn_pending = usize::MAX;
    }

    fn key(&self, p: Vec3) -> [i32; 3] {
        let k = (p / self.voxel_mm).floor();
        [k.x as i32, k.y as i32, k.z as i32]
    }

    fn coarse_key(&self, k: [i32; 3]) -> [i32; 3] {
        let c = self.filter.coarse_voxels.max(1);
        [k[0].div_euclid(c), k[1].div_euclid(c), k[2].div_euclid(c)]
    }

    /// Adds one observation (world frame); `view_cos` is |cos| of the angle between the observed
    /// normal and the viewing ray. Merges into the nearest surfel within one voxel size (with
    /// [`SurfaceFilter::merge_along_normal_mm`] on: into the surfel its column rule picks). Returns
    /// the index of a newly created surfel.
    pub fn insert(&mut self, position: Vec3, normal: Vec3, view_cos: f32) -> Option<usize> {
        self.insert_observed(position, normal, view_cos, None)
    }

    /// [`insert`](Self::insert) with where the observation was made from (world frame). The
    /// viewpoint feeds the surfel's own spread ([`SurfaceFilter::min_view_spread_mm`]); `None`
    /// behaves exactly like [`insert`](Self::insert) (dense depth sources do not need the rule).
    pub fn insert_observed(&mut self, position: Vec3, normal: Vec3, view_cos: f32, view: Option<View>) -> Option<usize> {
        let key = self.key(position);
        let target = if self.filter.merge_along_normal_mm > 0.0 {
            // Dense marker-placed depth: the column rule decides first, so frames are averaged
            // instead of being sorted by height (see `merge_along_normal`).
            self.merge_along_normal(position, normal).or_else(|| self.cells.get(&key).copied())
        } else {
            self.nearest_within_voxel(position, key).or_else(|| self.cells.get(&key).copied())
        };
        if let Some(i) = target {
            self.merge(i as usize, position, normal, view_cos, view);
            return None;
        }
        let i = self.surfels.len();
        let coarse = self.coarse_key(key);
        self.cells.insert(key, i as u32);
        self.surfels.push(Surfel { position, normal, count: 1 });
        self.info.push(Info {
            view_weight: view_cos,
            normal_sum: normal,
            misses: 0,
            confidence: 0.0,
            key,
            coarse,
            carved: false,
            visible: false,
            reported: false,
        });
        // The spread vector appears with the first viewpoint (pose-led passes); `i` is the new
        // surfel, so `views` first gets one default per surfel already present.
        if view.is_some() && self.views.is_none() {
            self.views = Some(vec![ViewSpread::default(); i]);
        }
        if let Some(views) = self.views.as_mut() {
            views.push(ViewSpread::default());
            if let Some(view) = view {
                views[i].note(view);
            }
        }
        self.coarse.entry(coarse).or_default().members.push(i as u32);
        self.update_confidence(i);
        Some(i)
    }

    /// The nearest surfel within one voxel size (3D) of `position`.
    fn nearest_within_voxel(&self, position: Vec3, key: [i32; 3]) -> Option<u32> {
        let [kx, ky, kz] = key;
        let mut best: Option<(f32, u32)> = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(&i) = self.cells.get(&[kx + dx, ky + dy, kz + dz]) {
                        let d = self.surfels[i as usize].position.distance_squared(position);
                        if best.is_none_or(|(bd, _)| d < bd) {
                            best = Some((d, i));
                        }
                    }
                }
            }
        }
        best.filter(|&(d, _)| d <= self.voxel_mm * self.voxel_mm).map(|(_, i)| i)
    }

    /// The surfel an observation belongs to under [`SurfaceFilter::merge_along_normal_mm`]: one
    /// facing the same way (normals within 60 degrees), at most the merge distance from the
    /// observation along the surfel's normal and at most one voxel across it. Among those, the
    /// one **laterally** nearest wins when its height is within the band (a share of the merge
    /// distance, [`MERGE_BAND_FRACTION`], or [`MERGE_SLACK_MM`] beyond the candidate nearest in
    /// height); surfels beyond that are other layers and are only used when nothing is in the
    /// band. `None` with the rule off or nothing in reach.
    ///
    /// Searches the 3 x 3 x 3 voxels around the observation (a second ring if they hold no
    /// surfel), then the 7-voxel crosses around the points one voxel apart along the normal of the
    /// nearest surfel found there (the observed normal only when there is none: it is noisy),
    /// first out to the band, and on to the merge distance only when nothing is inside it.
    fn merge_along_normal(&self, position: Vec3, normal: Vec3) -> Option<u32> {
        let reach = self.filter.merge_along_normal_mm;
        if reach <= 0.0 {
            return None;
        }
        let n = normal.normalize_or_zero();
        if n == Vec3::ZERO {
            return None;
        }
        let steps = (reach / self.voxel_mm).ceil() as i32;
        let across_max = self.voxel_mm * self.voxel_mm;
        let band = MERGE_BAND_FRACTION * reach;
        let mut found: Vec<(f32, f32, u32)> = Vec::new(); // (across^2, |along|, surfel)
        let consider = |i: u32, found: &mut Vec<(f32, f32, u32)>| {
            let s = &self.surfels[i as usize];
            if s.normal.dot(n) < 0.5 {
                return;
            }
            let d = position - s.position;
            let along = d.dot(s.normal);
            if along.abs() > reach {
                return;
            }
            let across = (d.length_squared() - along * along).max(0.0);
            if across > across_max {
                return;
            }
            if !found.iter().any(|f| f.2 == i) {
                found.push((across, along.abs(), i));
            }
        };
        const CROSS: [[i32; 3]; 7] = [[0, 0, 0], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];
        // The voxels around the observation first. The probes further out then follow the normal
        // of the nearest surfel found there: an observed normal is noisy (about 17 degrees on
        // Full-field depth), a probe line along it leaves the surface's column a few tenths of a
        // millimetre off after two voxels, misses the surfel there and starts a layer of its own.
        let [kx, ky, kz] = self.key(position);
        let mut nearest: Option<(f32, Vec3)> = None;
        for ring in 1..=2i32 {
            for dx in -ring..=ring {
                for dy in -ring..=ring {
                    for dz in -ring..=ring {
                        if ring == 2 && dx.abs() < 2 && dy.abs() < 2 && dz.abs() < 2 {
                            continue;
                        }
                        if let Some(&i) = self.cells.get(&[kx + dx, ky + dy, kz + dz]) {
                            consider(i, &mut found);
                            let s = &self.surfels[i as usize];
                            let d = s.position.distance_squared(position);
                            if s.normal.dot(n) >= 0.5 && nearest.is_none_or(|(b, _)| d < b) {
                                nearest = Some((d, s.normal));
                            }
                        }
                    }
                }
            }
            if nearest.is_some() {
                break; // the second ring only when the first held nothing to steer by
            }
        }
        let axis = match nearest {
            Some((_, sn)) => if sn.dot(n) < 0.0 { -sn } else { sn },
            None => n,
        };
        // Out to the band and the slack first: a surfel inside the band settles the choice
        // (nothing further out can beat it), which is almost always the case.
        let near_steps = (((band + MERGE_SLACK_MM) / self.voxel_mm).ceil() as i32).min(steps);
        for k in 1..=steps {
            if k == near_steps + 1 && found.iter().any(|f| f.1 <= band) {
                break;
            }
            for sign in [-1, 1] {
                let [kx, ky, kz] = self.key(position + axis * ((sign * k) as f32 * self.voxel_mm));
                for [dx, dy, dz] in CROSS {
                    if let Some(&i) = self.cells.get(&[kx + dx, ky + dy, kz + dz]) {
                        consider(i, &mut found);
                    }
                }
            }
        }
        // Inside the band (or within `MERGE_SLACK_MM` of the surfel nearest in height, when the
        // whole sheet lies off the observation) only the lateral distance counts, so the frames
        // of one piece of surface average into it. Surfels further off in height are other layers.
        let nearest_height = found.iter().map(|f| f.1).fold(f32::INFINITY, f32::min);
        let limit = band.max(nearest_height + MERGE_SLACK_MM);
        found.iter().filter(|f| f.1 <= limit).min_by(|a, b| a.0.total_cmp(&b.0)).map(|f| f.2)
    }

    fn merge(&mut self, i: usize, position: Vec3, normal: Vec3, view_cos: f32, view: Option<View>) {
        let s = &mut self.surfels[i];
        s.count += 1;
        let w = 1.0 / s.count as f32;
        s.position += (position - s.position) * w;
        let n = if normal.dot(s.normal) < 0.0 { -normal } else { normal };
        s.normal = (s.normal + (n - s.normal) * w).normalize_or(s.normal);
        let info = &mut self.info[i];
        info.view_weight += view_cos;
        info.normal_sum += n;
        if let (Some(views), Some(view)) = (self.views.as_mut(), view) {
            views[i].note(view);
        }
        self.update_confidence(i);
    }

    /// Observations weighted by viewing angle, times normal agreement (1 when all observations
    /// agree, towards 0 for scattered normals as noise produces).
    fn confidence_of(&self, i: usize) -> f32 {
        let info = &self.info[i];
        if info.carved {
            return 0.0;
        }
        let agreement = info.normal_sum.length() / self.surfels[i].count as f32;
        info.view_weight * agreement
    }

    fn update_confidence(&mut self, i: usize) {
        let c = self.confidence_of(i);
        let info = &mut self.info[i];
        let delta = c - info.confidence;
        info.confidence = c;
        let coarse = info.coarse;
        if let Some(cell) = self.coarse.get_mut(&coarse) {
            cell.confidence += delta;
        }
        self.dirty.insert(coarse);
    }

    /// Free-space carving with one view: surfels for which `seen_through` holds collect a miss and
    /// are removed once the misses reach their confidence (at least one). Returns the number
    /// removed.
    pub fn carve(&mut self, seen_through: impl FnMut(Vec3) -> bool) -> usize {
        self.carve_indices(0..self.surfels.len(), seen_through)
    }

    /// [`carve`](Self::carve) limited to surfels whose coarse cell overlaps the box `[min, max]`
    /// (e.g. the space one view saw). Equivalent to `carve` when nothing outside the box can be
    /// seen through, but costs only the surfels near the view instead of the whole model.
    pub fn carve_within(&mut self, min: Vec3, max: Vec3, seen_through: impl FnMut(Vec3) -> bool) -> usize {
        let size = self.voxel_mm * self.filter.coarse_voxels.max(1) as f32;
        let lo = (min / size).floor();
        let hi = (max / size).floor();
        let inside = |k: &[i32; 3]| {
            (0..3).all(|a| (k[a] as f32) >= lo[a] && (k[a] as f32) <= hi[a])
        };
        let mut indices: Vec<usize> =
            self.coarse.iter().filter(|(k, _)| inside(k)).flat_map(|(_, c)| c.members.iter().map(|&i| i as usize)).collect();
        indices.sort_unstable();
        self.carve_indices(indices.into_iter(), seen_through)
    }

    fn carve_indices(&mut self, indices: impl Iterator<Item = usize>, mut seen_through: impl FnMut(Vec3) -> bool) -> usize {
        let mut removed = 0;
        for i in indices {
            if self.info[i].carved || !seen_through(self.surfels[i].position) {
                continue;
            }
            self.info[i].misses += 1;
            if self.info[i].misses as f32 >= self.info[i].confidence.max(1.0) {
                self.info[i].carved = true;
                let key = self.info[i].key;
                if self.cells.get(&key) == Some(&(i as u32)) {
                    self.cells.remove(&key);
                }
                self.update_confidence(i);
                removed += 1;
            }
        }
        removed
    }

    /// Re-evaluates visibility where anything changed since the last call.
    pub fn refresh(&mut self) {
        if self.dirty.is_empty() {
            return;
        }
        let mut region: HashSet<[i32; 3]> = HashSet::with_capacity(self.dirty.len() * 4);
        for c in self.dirty.drain() {
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let n = [c[0] + dx, c[1] + dy, c[2] + dz];
                        if self.coarse.contains_key(&n) {
                            region.insert(n);
                        }
                    }
                }
            }
        }
        let min_spread = self.filter.min_view_spread_mm;
        let min_observations = self.filter.min_observations;
        let mut withdrawn = false;
        for c in region {
            let mut support = 0.0;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(cell) = self.coarse.get(&[c[0] + dx, c[1] + dy, c[2] + dz]) {
                            support += cell.confidence;
                        }
                    }
                }
            }
            let cell = &self.coarse[&c];
            for &i in &cell.members {
                let info = &mut self.info[i as usize];
                // The spread is the surfel's own (real surface next to a sheet does not vouch
                // for it); support stays a neighbourhood matter as before.
                let spread_ok = min_spread <= 0.0
                    || self.views.as_ref().is_some_and(|views| views[i as usize].spread_mm() >= min_spread);
                // With the observation minimum (dense marker-placed depth) a surfel also needs
                // neighbours: many frames repeat the same stray pixel, so confidence alone does
                // not make an isolated surfel surface.
                let (observed_ok, alone_ok) = if min_observations > 1 {
                    (self.surfels[i as usize].count >= min_observations, false)
                } else {
                    (true, info.confidence >= self.filter.min_confidence)
                };
                let show = !info.carved
                    && (!self.filter.enabled || (spread_ok && observed_ok && (alone_ok || support >= self.filter.min_support)));
                if show && !info.visible {
                    info.visible = true;
                    self.visible += 1;
                    if !info.reported {
                        self.unreported.push(i);
                    }
                } else if !show && info.visible {
                    info.visible = false;
                    self.visible -= 1;
                    // Stays `reported`: the consumer still holds it until it takes a full copy, so
                    // should it come back it must not be handed out twice.
                    if info.reported {
                        withdrawn = true;
                        self.withdrawn_pending = self.withdrawn_pending.saturating_add(1);
                    }
                }
            }
        }
        if withdrawn {
            self.revision += 1;
        }
    }

    /// The output surface (as of the last [`refresh`](Self::refresh)).
    pub fn points(&self) -> Vec<scancraft_core::Point3D> {
        self.surfels.iter().zip(&self.info).filter(|(_, i)| i.visible).map(|(s, _)| crate::surfel_point(s)).collect()
    }

    /// The output surfels with their observation counts (as of the last [`refresh`](Self::refresh)).
    pub fn output_surfels(&self) -> Vec<Surfel> {
        self.surfels.iter().zip(&self.info).filter(|(_, i)| i.visible).map(|(s, _)| *s).collect()
    }

    /// Output points not handed out yet; marks them handed out.
    pub fn take_new(&mut self) -> Vec<scancraft_core::Point3D> {
        let mut out = Vec::with_capacity(self.unreported.len());
        for i in self.unreported.drain(..) {
            let info = &mut self.info[i as usize];
            if info.visible && !info.reported {
                info.reported = true;
                out.push(crate::surfel_point(&self.surfels[i as usize]));
            }
        }
        out
    }

    /// Counts every current output point as handed out (after the consumer took a full copy).
    pub fn mark_all_reported(&mut self) {
        self.unreported.clear();
        self.withdrawn_pending = 0;
        for info in &mut self.info {
            info.reported = info.visible;
        }
    }

    /// Additions since the last call, or a full replacement if points were withdrawn meanwhile.
    pub fn take_update(&mut self) -> SurfaceUpdate {
        if self.revision != self.update_revision {
            self.update_revision = self.revision;
            self.mark_all_reported();
            SurfaceUpdate::Replace(self.points())
        } else {
            SurfaceUpdate::Append(self.take_new())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn patch(model: &mut SurfaceModel, origin: Vec3, n: i32, pitch: f32) {
        for i in 0..n {
            for j in 0..n {
                model.insert(origin + Vec3::new(i as f32 * pitch, 0.0, j as f32 * pitch), -Vec3::Y, 1.0);
            }
        }
    }

    /// The same patch, with where each observation was made from; the viewing direction points
    /// along +Y unless told otherwise.
    fn patch_seen_from(model: &mut SurfaceModel, origin: Vec3, n: i32, pitch: f32, view: View) {
        for i in 0..n {
            for j in 0..n {
                model.insert_observed(origin + Vec3::new(i as f32 * pitch, 0.0, j as f32 * pitch), -Vec3::Y, 1.0, Some(view));
            }
        }
    }

    /// A viewpoint at `position`, looking along +Y.
    fn view_at(position: Vec3) -> View {
        View { position, forward: Vec3::Y }
    }

    fn spread_filter() -> SurfaceFilter {
        SurfaceFilter { min_view_spread_mm: 4.0, ..SurfaceFilter::default() }
    }

    #[test]
    fn the_per_surfel_view_spread_keeps_its_documented_size() {
        // 32 bytes per surfel, allocated only while the pose-spread rule is on (see the module
        // docs and result notes); dense depth models do not carry it at all.
        assert_eq!(std::mem::size_of::<ViewSpread>(), 32);
        assert_eq!(std::mem::size_of::<Info>(), 52, "the dense-source per-surfel state is unchanged");
    }

    #[test]
    fn isolated_single_observations_are_hidden_supported_ones_shown() {
        let mut m = SurfaceModel::new(0.5, SurfaceFilter::default());
        patch(&mut m, Vec3::new(0.0, 100.0, 0.0), 30, 0.6); // a surface seen once
        m.insert(Vec3::new(40.0, 80.0, 40.0), Vec3::X, 1.0); // a stray point
        m.insert(Vec3::new(-30.0, 120.0, 10.0), Vec3::Z, 0.7);
        m.refresh();
        assert_eq!(m.len(), 900, "the patch is shown, the strays are not");
        assert_eq!(m.take_new().len(), 900);

        // A stray point observed consistently several times becomes confident on its own.
        for _ in 0..3 {
            m.insert(Vec3::new(40.0, 80.0, 40.0), Vec3::X, 1.0);
        }
        m.refresh();
        assert_eq!(m.len(), 901);
        assert_eq!(m.take_new().len(), 1);
        assert_eq!(m.revision(), 0, "nothing handed out was withdrawn");
    }

    #[test]
    fn scattered_normals_lower_confidence() {
        let mut m = SurfaceModel::new(0.5, SurfaceFilter::default());
        for n in [Vec3::X, Vec3::Y, Vec3::Z] {
            m.insert(Vec3::new(1.1, 1.1, 1.1), n, 1.0);
        }
        m.refresh();
        assert_eq!(m.len(), 0, "three disagreeing observations are not a confident surface");
        for _ in 0..3 {
            m.insert(Vec3::new(5.1, 1.1, 1.1), Vec3::X, 1.0);
        }
        m.refresh();
        assert_eq!(m.len(), 1, "three agreeing ones are");
    }

    #[test]
    fn pose_led_output_needs_observations_from_spread_out_scanner_positions() {
        let mut m = SurfaceModel::new(0.5, spread_filter());
        // A real plane, seen while the scanner moved 8 mm.
        patch_seen_from(&mut m, Vec3::new(0.0, 100.0, 0.0), 30, 0.6, view_at(Vec3::new(0.0, 0.0, 0.0)));
        patch_seen_from(&mut m, Vec3::new(0.0, 100.0, 0.0), 30, 0.6, view_at(Vec3::new(8.0, 0.0, 0.0)));
        // A stray sheet: dense enough to be supported on its own, but seen over three consecutive
        // frames from nearly the same place; the sheet moves with the scanner (a wrong depth moves
        // the world point with the viewpoint), so it stays in the same neighbourhood.
        for view in [Vec3::ZERO, Vec3::new(0.3, 0.0, 0.0), Vec3::new(0.0, 0.3, 0.0)] {
            patch_seen_from(&mut m, Vec3::new(0.0, 50.0, 0.0) + view, 30, 0.6, view_at(view));
        }
        m.refresh();
        assert_eq!(m.len(), 900, "the plane is output, the single-view sheet is not");
    }

    #[test]
    fn a_dense_stray_sheet_held_still_never_becomes_confirmed_surface() {
        let mut m = SurfaceModel::new(0.5, spread_filter());
        // 50 frames from one place: the confidence path alone would show this sheet long before.
        for _ in 0..50 {
            patch_seen_from(&mut m, Vec3::new(0.0, 50.0, 0.0), 30, 0.6, view_at(Vec3::ZERO));
        }
        m.refresh();
        assert_eq!(m.len(), 0, "a still scanner repeats the same wrong pairing: no confirmation");
    }

    #[test]
    fn a_real_surface_seen_briefly_from_two_far_apart_positions_is_output() {
        let mut m = SurfaceModel::new(0.5, spread_filter());
        patch_seen_from(&mut m, Vec3::new(0.0, 100.0, 0.0), 30, 0.6, view_at(Vec3::new(0.0, 0.0, 0.0)));
        patch_seen_from(&mut m, Vec3::new(0.0, 100.0, 0.0), 30, 0.6, view_at(Vec3::new(-8.0, 0.0, 0.0)));
        m.refresh();
        assert_eq!(m.len(), 900, "two spread-out views are enough");
    }

    #[test]
    fn a_stray_sheet_beside_well_observed_surface_is_removed() {
        let mut m = SurfaceModel::new(0.5, spread_filter());
        // Real surface, seen while the scanner moved 8 mm: it fills the coarse neighbourhood
        // around the stray sheet below with high support and a wide spread.
        patch_seen_from(&mut m, Vec3::new(0.0, 100.0, 0.0), 30, 0.6, view_at(Vec3::ZERO));
        patch_seen_from(&mut m, Vec3::new(0.0, 100.0, 0.0), 30, 0.6, view_at(Vec3::new(8.0, 0.0, 0.0)));
        // A dense stray sheet 3 mm above it (in the same 3 x 3 x 3 coarse neighbourhood), seen
        // from one viewpoint only: the neighbourhood's spread must not confirm it.
        patch_seen_from(&mut m, Vec3::new(0.0, 103.0, 0.0), 30, 0.6, view_at(Vec3::ZERO));
        m.refresh();
        assert_eq!(m.len(), 900, "the sheet is not confirmed by the real surface next to it");
    }

    #[test]
    fn a_change_of_viewing_direction_counts_as_spread() {
        use glam::Quat;
        // 2 degrees at a 300 mm working distance is 10.5 mm of equivalent spread, with the
        // scanner standing still.
        let mut turned = SurfaceModel::new(0.5, spread_filter());
        let origin = Vec3::new(0.0, 100.0, 0.0);
        patch_seen_from(&mut turned, origin, 30, 0.6, view_at(Vec3::ZERO));
        let two_deg = Quat::from_rotation_x(2.0f32.to_radians());
        patch_seen_from(&mut turned, origin, 30, 0.6, View { position: Vec3::ZERO, forward: two_deg * Vec3::Y });
        turned.refresh();
        assert_eq!(turned.len(), 900, "a viewing-direction change is spread too");

        // 0.2 degrees is 1.0 mm: not enough on its own.
        let mut barely = SurfaceModel::new(0.5, spread_filter());
        patch_seen_from(&mut barely, origin, 30, 0.6, view_at(Vec3::ZERO));
        let fifth_deg = Quat::from_rotation_x(0.2f32.to_radians());
        patch_seen_from(&mut barely, origin, 30, 0.6, View { position: Vec3::ZERO, forward: fifth_deg * Vec3::Y });
        barely.refresh();
        assert_eq!(barely.len(), 0, "a tiny turn is not spread");
    }

    #[test]
    fn without_the_spread_rule_the_scanner_position_changes_nothing() {
        // Dense depth sources (full-field, VCSEL, Hybrid) keep the exact output they had: the
        // pose record is only read when `min_view_spread_mm` is set.
        let mut plain = SurfaceModel::new(0.5, SurfaceFilter::default());
        let mut with_views = SurfaceModel::new(0.5, SurfaceFilter::default());
        for (k, view) in [Vec3::ZERO, Vec3::new(3.0, 0.0, 0.0), Vec3::new(-4.0, 2.0, 0.0)].into_iter().enumerate() {
            let origin = Vec3::new(k as f32, 100.0, 0.0);
            patch(&mut plain, origin, 30, 0.6);
            patch_seen_from(&mut with_views, origin, 30, 0.6, view_at(view));
        }
        plain.refresh();
        with_views.refresh();
        assert_eq!(plain.points(), with_views.points());
        assert_eq!(with_views.filter().min_view_spread_mm, 0.0);
    }

    #[test]
    fn turning_the_spread_rule_on_hides_surface_already_fused() {
        let mut m = SurfaceModel::new(0.5, SurfaceFilter::default());
        patch_seen_from(&mut m, Vec3::new(0.0, 100.0, 0.0), 30, 0.6, view_at(Vec3::ZERO));
        m.refresh();
        assert_eq!(m.take_new().len(), 900, "handed out while the rule is off");
        m.set_min_view_spread_mm(4.0);
        assert_eq!(m.len(), 0, "one viewpoint does not confirm a surface once the rule is on");
        assert_eq!(m.revision(), 1, "the withdrawn points are reported");
        m.set_min_view_spread_mm(0.0);
        assert_eq!(m.len(), 900, "and turning it off restores them");
    }

    fn dense_rules(merge_mm: f32, min_observations: u32) -> SurfaceFilter {
        SurfaceFilter { merge_along_normal_mm: merge_mm, min_observations, ..SurfaceFilter::default() }
    }

    #[test]
    fn merging_along_the_normal_averages_offset_frames_into_one_layer() {
        // Three frames of one plane, 0.8 mm apart along its normal (pose errors of marker-placed
        // depth): the voxel merge keeps them as three layers, the normal merge as one at the mean.
        let mut plain = SurfaceModel::new(0.5, SurfaceFilter::default());
        let mut merged = SurfaceModel::new(0.5, dense_rules(2.0, 0));
        for dy in [0.0, 0.8, -0.8] {
            patch(&mut plain, Vec3::new(0.0, 100.0 + dy, 0.0), 30, 0.6);
            patch(&mut merged, Vec3::new(0.0, 100.0 + dy, 0.0), 30, 0.6);
        }
        plain.refresh();
        merged.refresh();
        let layers = |m: &SurfaceModel| {
            let mut ys: Vec<i32> = m.points().iter().map(|p| (p.position[1] * 10.0).round() as i32).collect();
            ys.sort_unstable();
            ys.dedup();
            ys
        };
        assert!(layers(&plain).len() >= 3, "voxel merge: {:?}", layers(&plain));
        assert_eq!(merged.len(), 900, "one surfel per patch point");
        assert_eq!(layers(&merged), vec![1000], "one layer at the mean depth");
        assert!(merged.output_surfels().iter().all(|s| s.count == 3));
    }

    #[test]
    fn merging_along_the_normal_keeps_the_two_sides_of_a_thin_wall_apart() {
        let mut m = SurfaceModel::new(0.5, dense_rules(2.0, 0));
        patch(&mut m, Vec3::new(0.0, 100.0, 0.0), 30, 0.6);
        // The other side, 1 mm behind, facing the other way.
        for i in 0..30 {
            for j in 0..30 {
                m.insert(Vec3::new(i as f32 * 0.6, 101.0, j as f32 * 0.6), Vec3::Y, 1.0);
            }
        }
        m.refresh();
        assert_eq!(m.len(), 1800, "both sides stay");
        // Beyond the merge distance along the normal, a layer stays a layer of its own.
        let mut far = SurfaceModel::new(0.5, dense_rules(2.0, 0));
        patch(&mut far, Vec3::new(0.0, 100.0, 0.0), 30, 0.6);
        patch(&mut far, Vec3::new(0.0, 102.6, 0.0), 30, 0.6);
        far.refresh();
        assert_eq!(far.len(), 1800);
    }

    /// Frames of two same-facing sheets `gap` mm apart, each pixel with `noise` mm of height
    /// scatter and each frame with `offset` mm of common height error (cheap xorshift noise).
    /// Returns the output surfels' (mean height, count) of the lower and the upper sheet.
    fn two_noisy_sheets(merge_mm: f32, gap: f32, noise: f32, offset: f32, frames: usize) -> [(f32, usize); 2] {
        let mut state = 0x2545_F491_4F6C_DD1Du64;
        let mut gauss = move || {
            let mut u = || {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                ((state >> 11) as f64 / (1u64 << 53) as f64) as f32
            };
            let (a, b) = (u().max(1e-9), u());
            (-2.0 * a.ln()).sqrt() * (std::f32::consts::TAU * b).cos()
        };
        let mut m = SurfaceModel::new(0.3, dense_rules(merge_mm, 3));
        for f in 0..frames {
            let common = gauss() * offset;
            for i in 0..40 {
                for j in 0..40 {
                    // a frame-specific lateral sampling of both sheets
                    let (x, z) = (i as f32 * 0.3 + (f % 7) as f32 * 0.043, j as f32 * 0.3 + (f % 5) as f32 * 0.051);
                    for (layer, y0) in [100.0, 100.0 + gap].into_iter().enumerate() {
                        let _ = layer;
                        m.insert(Vec3::new(x, y0 + common + gauss() * noise, z), -Vec3::Y, 1.0);
                    }
                }
            }
        }
        m.refresh();
        let out = m.output_surfels();
        let mid = 100.0 + gap / 2.0;
        let stat = |upper: bool| {
            let v: Vec<f32> = out.iter().filter(|s| (s.position.y > mid) == upper).map(|s| s.position.y).collect();
            (v.iter().sum::<f32>() / v.len().max(1) as f32, v.len())
        };
        [stat(false), stat(true)]
    }

    #[test]
    fn noisy_frames_average_and_layers_beyond_the_merge_distance_stay_apart() {
        // Pixel scatter 0.25 mm, frame pose error 0.2 mm: the measured Full-field figures. (Layers
        // closer than the merge distance (2 mm) are one layer by design, as before: frames of one
        // surface may be a millimetre off each other.)
        for gap in [2.6f32, 3.5] {
            let [(low, n_low), (high, n_high)] = two_noisy_sheets(2.0, gap, 0.25, 0.2, 40);
            assert!((low - 100.0).abs() < 0.08, "gap {gap}: lower sheet at {low}");
            assert!((high - (100.0 + gap)).abs() < 0.08, "gap {gap}: upper sheet at {high}");
            assert!(n_low > 1000 && n_high > 1000, "gap {gap}: both sheets stay ({n_low}, {n_high})");
            assert!((n_low as f32 / n_high as f32 - 1.0).abs() < 0.25, "gap {gap}: {n_low} vs {n_high}");
        }
    }

    #[test]
    fn surface_placed_wrongly_is_still_carved_with_the_dense_rules() {
        // The real plane, seen five times; a wrong sheet 4 mm in front of it (a frame with a bad
        // pose), seen three times. Later views see through the wrong sheet but not through the
        // plane: the sheet goes after as many views as it has confidence, the plane stays.
        let mut m = SurfaceModel::new(0.5, dense_rules(2.0, 3));
        for _ in 0..5 {
            patch(&mut m, Vec3::new(0.0, 100.0, 0.0), 30, 0.6);
        }
        for _ in 0..3 {
            patch(&mut m, Vec3::new(0.0, 96.0, 0.0), 30, 0.6);
        }
        m.refresh();
        assert_eq!(m.len(), 1800, "both sheets are output before the carve");
        let mut removed = 0;
        for _ in 0..3 {
            removed += m.carve(|p| p.y < 98.0);
            m.refresh();
        }
        assert_eq!(removed, 900, "the wrong sheet is carved");
        assert_eq!(m.len(), 900, "the plane stays");
        assert!(m.points().iter().all(|p| p.position[1] > 99.0));
    }

    #[test]
    fn surface_seen_fewer_times_than_the_minimum_is_not_output() {
        let mut m = SurfaceModel::new(0.5, dense_rules(2.0, 3));
        patch(&mut m, Vec3::new(0.0, 100.0, 0.0), 30, 0.6);
        patch(&mut m, Vec3::new(0.0, 100.0, 0.0), 30, 0.6);
        // A stray patch one frame saw, dense enough to be supported on its own.
        patch(&mut m, Vec3::new(0.0, 60.0, 0.0), 30, 0.6);
        m.refresh();
        assert_eq!(m.len(), 0, "two observations are not enough");
        patch(&mut m, Vec3::new(0.0, 100.0, 0.0), 30, 0.6);
        m.refresh();
        assert_eq!(m.len(), 900, "the third frame confirms the plane, not the stray patch");
        // Turning the rules off shows the stray patch again (the minimum is an output rule).
        m.set_dense_rules(0.0, 0);
        assert_eq!(m.len(), 1800);
    }

    #[test]
    fn carving_withdraws_points_and_bumps_the_revision() {
        let mut m = SurfaceModel::new(0.5, SurfaceFilter::default());
        patch(&mut m, Vec3::new(0.0, 100.0, 0.0), 30, 0.6);
        m.refresh();
        assert!(matches!(m.take_update(), SurfaceUpdate::Append(p) if p.len() == 900));
        // A view sees through the left third of the patch.
        let removed = m.carve(|p| p.x < 5.9);
        m.refresh();
        assert_eq!(removed, 300);
        assert_eq!(m.len(), 600);
        assert_eq!(m.revision(), 1);
        match m.take_update() {
            SurfaceUpdate::Replace(p) => assert_eq!(p.len(), 600),
            other => panic!("expected a replacement, got {other:?}"),
        }
        assert!(matches!(m.take_update(), SurfaceUpdate::Append(p) if p.is_empty()));
        // The carved space can be observed again.
        assert!(m.insert(Vec3::new(1.0, 100.0, 1.0), -Vec3::Y, 1.0).is_some());
    }
}
