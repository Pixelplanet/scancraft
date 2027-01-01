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

use crate::voxel_index::{CellMap, Reader, VoxelIndex};
use crate::fusion::on_carve_threads;
use crate::still::{PartWindow, StillLimit, StillOut, StillThings};
use crate::voxel_map::Surfel;
use glam::Vec3;
use rayon::prelude::*;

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
    pub merge_along_normal_mm: f32,
    /// With [`merge_along_normal_mm`](Self::merge_along_normal_mm): which of the surfels in reach
    /// an observation joins. `false` takes the nearest one, so an observation above the surface
    /// joins a surfel above it and one below a surfel below it: once two layers exist they stay
    /// apart, each averaging its own half of the noise. `true` takes the one nearest *across* the
    /// surface whatever its height, so every surfel averages the whole spread and the layers meet.
    pub merge_by_column: bool,
    /// With `merge_by_column`: hide a surfel when another one in its column (two voxels across the
    /// surface, the merge distance along it, not facing the other way) has more than this many
    /// times its observations (by weight). Those are strays beside a well-observed surface; a surfel with
    /// nothing better in its column, such as at the rim of what was scanned, stays. `0` turns it
    /// off.
    pub column_dominance: f32,
    /// With `merge_by_column`: what an observation of a frame's fill counts in the average of a
    /// surfel and against others in its column ([`SurfaceModel::insert_fill`]); any other counts 1.
    pub fill_weight: f32,
    /// A surfel is output only once this many observations merged into it (`0` or `1`: off),
    /// *in addition to* confidence or support. Dense marker-placed depth sets it so that a
    /// stray patch one frame saw is not kept as surface. With `merge_by_column` the minimum is
    /// lower where the neighbourhood was not seen often either: surface seen once, by a scanner
    /// held still at the start or at the rim of the scan, is output until it is known better.
    pub min_observations: u32,
}

impl SurfaceFilter {
    /// The rules that average the frames of one surface into one layer, for dense depth whose
    /// poses come from aligning it (Hybrid HD with Feature or Color tracking). Measured on
    /// handheld recordings of 2026-12-26 (`docs/reports/2026-12-26-hybrid-quality.md`): single
    /// frames scatter by 0.2-0.25 mm and agree with each other to 0.1 mm, but the plain voxel
    /// merge spread the finished cloud by 0.4-0.5 mm, because it keeps every observation more
    /// than a voxel off the surface as a point of its own.
    pub fn one_layer(self) -> Self {
        Self { merge_along_normal_mm: 2.0, merge_by_column: true, column_dominance: 5.0, fill_weight: 0.1, min_observations: 3, ..self }
    }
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
            merge_by_column: false,
            column_dominance: 0.0,
            fill_weight: 1.0,
            min_observations: 0,
        }
    }
}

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
    /// Sum of the observations' weights: their number, unless some came as fill.
    weight: f32,
    /// Sum of the (sign-aligned) observed unit normals.
    normal_sum: Vec3,
    misses: u16,
    /// Confidence currently counted in the coarse cell.
    confidence: f32,
    key: [i32; 3],
    /// Index of its coarse cell in [`SurfaceModel::coarse`].
    cell: u32,
    carved: bool,
    visible: bool,
    reported: bool,
    /// Seen at least once other than as a frame's fill.
    measured: bool,
    /// The stand of the scanner it was seen from while still things are left out
    /// ([`StillThings`]); 0: it is always shown.
    stand: u8,
    /// Would be output, but stands still beside the part.
    left_out: bool,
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

/// One occupied cell of the coarse support grid.
#[derive(Debug, Clone)]
struct Coarse {
    members: Vec<u32>,
    /// Most observations any member ever had.
    most: u32,
    /// The largest weight any member ever had, and that member's index (with
    /// [`SurfaceFilter::column_dominance`]).
    heaviest: (f32, u32),
    confidence: f32,
    /// Indices of the 3 x 3 x 3 cells around this one (itself in the middle) in x, y, z order,
    /// [`NO_CELL`] where nothing was ever stored. Kept as links so that [`SurfaceModel::refresh`]
    /// needs no lookups.
    around: [u32; 27],
    /// Something about a member changed since the last refresh.
    dirty: bool,
    /// Listed for evaluation by the refresh in progress.
    listed: bool,
    /// The neighbourhood had [`SurfaceFilter::min_support`] when it was last evaluated.
    supported: bool,
    /// Observations a member needed to be output when it was last evaluated.
    needed: u32,
}

const NO_CELL: u32 = u32::MAX;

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
    // Bounds of consecutive insertion-order blocks in coarse-key space.
    // Membership is fixed even if the surfel moves or is carved.
    carve_blocks: Vec<([i32; 3], [i32; 3])>,
    /// Per-surfel viewpoint spread, one entry per surfel, allocated only once an observation
    /// carries a [`View`] (pose-led passes). `None` otherwise: dense depth models pay nothing.
    views: Option<Vec<ViewSpread>>,
    /// What the last fills saw ([`fusion`](crate::fusion)), oldest first: from the world to the sensor, and its view.
    pub(crate) fill_views: std::collections::VecDeque<(glam::Mat4, crate::FreeSpaceView)>,
    cells: VoxelIndex,
    coarse: Vec<Coarse>,
    coarse_index: CellMap<u32>,
    /// The cells with [`Coarse::dirty`] set.
    dirty: Vec<u32>,
    /// Surfels that became visible and were not handed out yet.
    unreported: Vec<u32>,
    visible: usize,
    /// Increases whenever handed-out points are withdrawn or the model is cleared.
    revision: u64,
    /// `revision` at the last [`take_update`](Self::take_update).
    update_revision: u64,
    /// Handed-out points withdrawn since the consumer last took a full copy.
    withdrawn_pending: usize,
    /// Which surfels stand still beside a part on a turntable, and are therefore not output.
    still: StillThings,
    /// [`Info::stand`] of what is inserted now.
    stand: u8,
    left_out: usize,
    new_limit: Option<StillLimit>,
    /// Frames without the rule were inserted; the model holds points of more than one stand, or of such frames too.
    plain_frames: bool,
    stands_mixed: bool,
}

const CARVE_BLOCK: usize = 256;

/// Observations whose surfels are looked up together ([`SurfaceModel::insert_frame`]). A frame
/// inserted in pieces of a multiple of this gives the same model as one inserted whole.
pub(crate) const LOOKUP_BLOCK: usize = 4096;

/// How far across the surface a better observed surfel hides a stray one, in voxels
/// ([`SurfaceFilter::column_dominance`]).
const DOMINANCE_ACROSS_VOXELS: f32 = 2.0;

/// How much sooner a surfel made of fill alone gives way ([`SurfaceFilter::fill_weight`]).
const FILL_DOMINANCE: f32 = 0.6;
/// How many times the observations of other surface it needs to be shown at all, once the
/// neighbourhood has been seen that often.
const FILL_OBSERVATIONS: u32 = 3;


impl SurfaceModel {
    pub fn new(voxel_mm: f32, filter: SurfaceFilter) -> Self {
        Self {
            voxel_mm: voxel_mm.max(1e-3),
            filter,
            surfels: Vec::new(),
            info: Vec::new(),
            carve_blocks: Vec::new(),
            views: None,
            fill_views: Default::default(),
            cells: VoxelIndex::default(),
            coarse: Vec::new(),
            coarse_index: CellMap::default(),
            dirty: Vec::new(),
            unreported: Vec::new(),
            visible: 0,
            revision: 0,
            update_revision: 0,
            withdrawn_pending: 0,
            still: StillThings::default(),
            stand: 0,
            left_out: 0,
            new_limit: None,
            plain_frames: false,
            stands_mixed: false,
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

    /// The next frame to be inserted ([`insert_frame`](Self::insert_frame)) was made at `pose` (its
    /// points and the fill in the sensor frame). `leave_out_still`: of a part on a turntable, without what
    /// stands still around it.
    pub(crate) fn next_frame(&mut self, leave_out_still: bool, pose: &scancraft_core::Transform, points: [&[(Vec3, Vec3)]; 2]) {
        self.stand = 0;
        if !leave_out_still {
            self.stands_mixed |= self.still.any();
            self.plain_frames = true;
            if self.stands_mixed {
                self.new_limit = None;
            }
            return;
        }
        let _s = scancraft_core::prof::span("fusion.still");
        let (stand, changed) = self.still.observe(pose, points);
        self.stand = stand;
        self.stands_mixed |= stand != 1 || self.plain_frames;
        if self.stands_mixed {
            self.new_limit = None;
        }
        if !changed {
            return;
        }
        // (A live view has no stands: it can only be told of a limit that holds for all it shows.)
        self.new_limit = self.still.limit(stand).filter(|_| !self.stands_mixed).cloned();
        // A new limit is rare, and the axis itself may have shifted or tilted across heights: mark every
        // coarse cell dirty so no surfel stays hidden after moving inside the new limit.
        self.mark_all_dirty();
    }

    /// Read the current stand without consuming a pending live-view update.
    pub(crate) fn still_limit(&self) -> Option<&StillLimit> {
        self.still.limit(self.stand)
    }

    pub(crate) fn stands_mixed(&self) -> bool {
        self.stands_mixed
    }

    /// The limit of the part, when it is a new one since the last call and holds for all that was handed out.
    pub(crate) fn take_new_limit(&mut self) -> Option<StillLimit> {
        self.new_limit.take()
    }

    /// What the pass says about the depth window ([`StillThings::part_window`]), as of the last
    /// frame inserted with the rule: how far the turntable's axis stands from the scanner and how
    /// far out the part was seen about it, for the hint while the pass runs.
    pub(crate) fn part_window(&self) -> Option<PartWindow> {
        self.still.part_window(self.stand)
    }

    /// Whether what stands still is left out where the scanner stood in the last inserted frame.
    pub(crate) fn still_out(&self) -> StillOut {
        match self.still.limit(self.stand) {
            None => StillOut::Stays,
            Some(_) if self.stands_mixed => StillOut::LeftOutAtTheEnd,
            Some(_) => StillOut::LeftOut,
        }
    }

    /// Surfels not output because they stand still beside the part (as of the last [`refresh`](Self::refresh)).
    pub fn left_out(&self) -> usize {
        self.left_out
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
        self.mark_all_dirty();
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
        self.mark_all_dirty();
        self.refresh();
    }

    fn mark_dirty(&mut self, cell: u32) {
        let c = &mut self.coarse[cell as usize];
        if !c.dirty {
            c.dirty = true;
            self.dirty.push(cell);
        }
    }

    fn mark_all_dirty(&mut self) {
        for cell in 0..self.coarse.len() as u32 {
            self.mark_dirty(cell);
        }
    }

    /// The coarse cell at `key`, created and linked to its neighbours if it is new.
    fn coarse_cell(&mut self, key: [i32; 3]) -> u32 {
        if let Some(&cell) = self.coarse_index.get(&key) {
            return cell;
        }
        let cell = self.coarse.len() as u32;
        self.coarse_index.insert(key, cell);
        let mut around = [NO_CELL; 27];
        for (n, slot) in around.iter_mut().enumerate() {
            let d = n as i32;
            if let Some(&other) = self.coarse_index.get(&[key[0] + d / 9 - 1, key[1] + d / 3 % 3 - 1, key[2] + d % 3 - 1]) {
                *slot = other;
                if other != cell {
                    // Seen from there this cell lies the opposite way.
                    self.coarse[other as usize].around[26 - n] = cell;
                }
            }
        }
        self.coarse.push(Coarse { members: Vec::new(), most: 0, heaviest: (0.0, 0), confidence: 0.0, around, dirty: false, listed: false, supported: false, needed: 0 });
        cell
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
    /// normal and the viewing ray. Merges into the nearest surfel within one voxel size. Returns
    /// the index of a newly created surfel.
    pub fn insert(&mut self, position: Vec3, normal: Vec3, view_cos: f32) -> Option<usize> {
        self.insert_observed(position, normal, view_cos, None)
    }

    /// [`insert`](Self::insert) with where the observation was made from (world frame). The
    /// viewpoint feeds the surfel's own spread ([`SurfaceFilter::min_view_spread_mm`]); `None`
    /// behaves exactly like [`insert`](Self::insert) (dense depth sources do not need the rule).
    pub fn insert_observed(&mut self, position: Vec3, normal: Vec3, view_cos: f32, view: Option<View>) -> Option<usize> {
        self.insert_one(position, normal, view_cos, view, false)
    }

    fn insert_one(&mut self, position: Vec3, normal: Vec3, view_cos: f32, view: Option<View>, fill: bool) -> Option<usize> {
        let key = self.key(position);
        let column = if self.filter.merge_by_column { self.merge_along_normal(&mut self.cells.reader(), position, normal) } else { None };
        let target = column.or_else(|| {
            let mut best: Option<(f32, u32)> = None;
            for i in self.cells.reader().around(key).into_iter().flatten() {
                let d = self.surfels[i as usize].position.distance_squared(position);
                if best.is_none_or(|(bd, _)| d < bd) {
                    best = Some((d, i));
                }
            }
            match best {
                Some((d, i)) if d <= self.voxel_mm * self.voxel_mm => Some(i),
                _ if self.filter.merge_by_column => self.cells.get(key),
                _ => self.merge_along_normal(&mut self.cells.reader(), position, normal).or_else(|| self.cells.get(key)),
            }
        });
        if let Some(i) = target {
            self.merge(i as usize, position, normal, view_cos, view, fill);
            return None;
        }
        let i = self.surfels.len();
        let coarse = self.coarse_key(key);
        if i % CARVE_BLOCK == 0 {
            self.carve_blocks.push((coarse, coarse));
        } else {
            let (lo, hi) = self.carve_blocks.last_mut().unwrap();
            for a in 0..3 {
                lo[a] = lo[a].min(coarse[a]);
                hi[a] = hi[a].max(coarse[a]);
            }
        }
        self.cells.insert(key, i as u32);
        let cell = self.coarse_cell(coarse);
        self.surfels.push(Surfel { position, normal, count: 1 });
        let weight = self.weight(fill);
        self.info.push(Info {
            view_weight: view_cos,
            weight,
            normal_sum: normal,
            misses: 0,
            confidence: 0.0,
            key,
            cell,
            carved: false,
            visible: false,
            reported: false,
            measured: !fill,
            stand: self.stand,
            left_out: false,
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
        self.coarse[cell as usize].members.push(i as u32);
        self.update_confidence(i);
        Some(i)
    }

    /// Adds one frame's observations (position, normal, `view_cos` as for
    /// [`insert`](Self::insert)). Returns the number of new surfels. With
    /// [`SurfaceFilter::merge_by_column`] the surfel each one joins is looked up in parallel, in
    /// the model as it was before the block of [`LOOKUP_BLOCK`]; otherwise this is [`insert_observed`](Self::insert_observed)
    /// one after the other.
    pub fn insert_frame(&mut self, points: &[(Vec3, Vec3, f32)], view: Option<View>) -> usize {
        self.insert_all(points, view, false)
    }

    /// [`insert_frame`](Self::insert_frame) for the frame's fill: surface it measured less well
    /// than the rest ([`SurfaceFilter::fill_weight`]). It closes what nothing else measured and
    /// hardly moves what something else did.
    pub fn insert_fill(&mut self, points: &[(Vec3, Vec3, f32)], view: Option<View>) -> usize {
        self.insert_all(points, view, true)
    }

    fn insert_all(&mut self, points: &[(Vec3, Vec3, f32)], view: Option<View>, fill: bool) -> usize {
        let before = self.surfels.len();
        if !self.filter.merge_by_column {
            for &(position, normal, view_cos) in points {
                self.insert_one(position, normal, view_cos, view, fill);
            }
            return self.surfels.len() - before;
        }
        for block in points.chunks(LOOKUP_BLOCK) {
            let this = &*self;
            let targets: Vec<Option<u32>> = on_carve_threads(|| {
                block.par_iter().with_min_len(256).map_init(|| this.cells.reader(), |cells, &(position, normal, _)| this.merge_along_normal(cells, position, normal)).collect()
            });
            for (&(position, normal, view_cos), target) in block.iter().zip(targets) {
                match target {
                    // One absorbed by another surfel since the lookup is looked up again.
                    Some(i) if !self.info[i as usize].carved => self.merge(i as usize, position, normal, view_cos, view, fill),
                    _ => {
                        self.insert_one(position, normal, view_cos, view, fill);
                    }
                }
            }
        }
        self.surfels.len() - before
    }

    /// The surfel an observation belongs to under [`SurfaceFilter::merge_along_normal_mm`]: one
    /// facing the same way (normals within 60 degrees), at most the merge distance from the
    /// observation along its own normal and at most one voxel across it; the closest by
    /// `across^2 + (along * voxel / distance)^2`. `None` with the rule off or nothing in reach.
    /// Searches the 3 x 3 x 3 voxels around the observation and the 7-voxel crosses around the
    /// points one voxel apart along the observed normal, out to the merge distance.
    fn merge_along_normal(&self, cells: &mut Reader, position: Vec3, normal: Vec3) -> Option<u32> {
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
        let along_scale = if self.filter.merge_by_column { 0.0 } else { self.voxel_mm / reach };
        let mut best: Option<(f32, u32)> = None;
        let consider = |i: u32, best: &mut Option<(f32, u32)>| {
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
            let score = across + (along * along_scale).powi(2);
            if best.is_none_or(|(b, _)| score < b) {
                *best = Some((score, i));
            }
        };
        for k in -steps..=steps {
            let key = self.key(position + n * (k as f32 * self.voxel_mm));
            if k == 0 {
                for i in cells.around(key).into_iter().flatten() {
                    consider(i, &mut best);
                }
            } else {
                cells.for_cross(key, |i| consider(i, &mut best));
            }
        }
        best.map(|(_, i)| i)
    }

    /// The weight of one observation.
    fn weight(&self, fill: bool) -> f32 {
        if fill && self.filter.merge_by_column { self.filter.fill_weight } else { 1.0 }
    }

    /// Whether surfel `i` was seen (nearly) only as a frame's fill.
    fn only_fill(&self, i: usize) -> bool {
        self.info[i].weight < 0.5 * self.surfels[i].count as f32
    }

    /// Whether another surfel in the column of surfel `i` has more than `times` its weight
    /// ([`SurfaceFilter::column_dominance`]). `heaviest`: weight and index of the best surfel in the
    /// cells around it. Looked for along the surfel's own normal and, because a stray's normal is
    /// unreliable, along that of the best one; there one that faces another way is left alone (the
    /// wall below a rim), unless only fill made it.
    fn dominated(&self, cells: &mut Reader, i: u32, times: f32, heaviest: (f32, u32)) -> bool {
        let s = &self.surfels[i as usize];
        let only_fill = self.only_fill(i as usize);
        let times = if only_fill { times * FILL_DOMINANCE } else { times };
        if self.info[i as usize].weight * times >= heaviest.0 {
            return false;
        }
        // At most two coarse cells away: a change farther off would not evaluate this surfel again.
        let near = (2 * self.filter.coarse_voxels.max(1) - 1) as f32 * self.voxel_mm;
        let (reach, needed) = (self.filter.merge_along_normal_mm.min(near), self.info[i as usize].weight * times);
        let across = DOMINANCE_ACROSS_VOXELS * self.voxel_mm;
        let better = |j: u32| {
            let o = &self.surfels[j as usize];
            if j == i || self.info[j as usize].weight <= needed || self.info[j as usize].carved || o.normal.dot(s.normal) < -0.2 {
                return false;
            }
            // Along the better one's normal: a stray's own normal is unreliable.
            let d = s.position - o.position;
            let along = d.dot(o.normal);
            along.abs() <= reach && d.length_squared() - along * along <= across * across
        };
        let steps = (reach / self.voxel_mm).ceil() as i32;
        let mut along = |n: Vec3| {
            (0..=2 * steps).any(|k| {
                // 0, 1, -1, 2, -2, ...: the better surfel is mostly close by.
                let k = if k % 2 == 0 { -(k / 2) } else { k / 2 + 1 };
                cells.cross(self.key(s.position + n * (k as f32 * self.voxel_mm))).into_iter().flatten().any(better)
            })
        };
        let up = self.surfels[heaviest.1 as usize].normal;
        let agree = up.dot(s.normal);
        // (Nearly the same line is not walked twice.)
        (agree < 0.98 && (agree > 0.5 || only_fill) && along(up)) || along(s.normal)
    }

    fn merge(&mut self, i: usize, position: Vec3, normal: Vec3, view_cos: f32, view: Option<View>, fill: bool) {
        let weight = self.weight(fill);
        let (s, info) = (&mut self.surfels[i], &mut self.info[i]);
        s.count += 1;
        info.weight += weight;
        info.measured |= !fill;
        info.stand = if self.stand == 0 { 0 } else { info.stand };
        let w = weight / info.weight;
        s.position += (position - s.position) * w;
        let n = if normal.dot(s.normal) < 0.0 { -normal } else { normal };
        s.normal = (s.normal + (n - s.normal) * w).normalize_or(s.normal);
        info.view_weight += view_cos;
        info.normal_sum += n;
        if let (Some(views), Some(view)) = (self.views.as_mut(), view) {
            views[i].note(view);
        }
        self.update_confidence(i);
        if self.filter.merge_by_column {
            self.settle(i);
        }
    }

    /// Files surfel `i` under the voxel its mean has moved to. With
    /// [`SurfaceFilter::merge_by_column`] the mean travels up to the merge distance: filed under
    /// the voxel of its first observation it would not be found where it is. Two surfels that meet
    /// in one voxel and face the same way have measured the same spot: the one of less weight is
    /// absorbed by the other.
    fn settle(&mut self, i: usize) {
        let key = self.key(self.surfels[i].position);
        let old = self.info[i].key;
        if key == old {
            return;
        }
        if let Some(j) = self.cells.get(key) {
            let j = j as usize;
            if self.surfels[j].normal.dot(self.surfels[i].normal) < 0.5 {
                return;
            }
            let (from, into) = if self.info[j].weight > self.info[i].weight { (i, j) } else { (j, i) };
            self.absorb(from, into);
            if into == j {
                return;
            }
        }
        if self.cells.get(old) == Some(i as u32) {
            self.cells.remove(old);
        }
        self.cells.insert(key, i as u32);
        self.info[i].key = key;
        let coarse = self.coarse_key(key);
        if coarse == self.coarse_key(old) {
            return;
        }
        let (lo, hi) = &mut self.carve_blocks[i / CARVE_BLOCK];
        for a in 0..3 {
            lo[a] = lo[a].min(coarse[a]);
            hi[a] = hi[a].max(coarse[a]);
        }
        let (from, to) = (self.info[i].cell, self.coarse_cell(coarse));
        let confidence = self.info[i].confidence;
        let cell = &mut self.coarse[from as usize];
        cell.confidence -= confidence;
        cell.members.retain(|&m| m != i as u32);
        let cell = &mut self.coarse[to as usize];
        cell.confidence += confidence;
        cell.members.push(i as u32);
        cell.most = cell.most.max(self.surfels[i].count);
        if self.info[i].weight > cell.heaviest.0 {
            cell.heaviest = (self.info[i].weight, i as u32);
        }
        self.info[i].cell = to;
        self.mark_dirty(from);
        self.mark_dirty(to);
    }

    /// Adds the observations of surfel `from` to `into` and removes `from` like a carved one.
    fn absorb(&mut self, from: usize, into: usize) {
        let (a, b) = (self.surfels[from], self.surfels[into]);
        let weight = self.info[from].weight + self.info[into].weight;
        let w = self.info[from].weight / weight;
        let s = &mut self.surfels[into];
        s.count = a.count + b.count;
        s.position += (a.position - b.position) * w;
        s.normal = (b.normal + (a.normal - b.normal) * w).normalize_or(b.normal);
        let (view_weight, normal_sum, misses, measured) = (self.info[from].view_weight, self.info[from].normal_sum, self.info[from].misses, self.info[from].measured);
        let stand = self.info[from].stand;
        let info = &mut self.info[into];
        info.weight = weight;
        info.measured |= measured;
        info.stand = if stand == 0 { 0 } else { info.stand };
        info.view_weight += view_weight;
        info.normal_sum += normal_sum;
        info.misses = info.misses.saturating_add(misses);
        self.info[from].carved = true;
        let key = self.info[from].key;
        if self.cells.get(key) == Some(from as u32) {
            self.cells.remove(key);
        }
        self.update_confidence(from);
        self.update_confidence(into);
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
        let cell = info.cell;
        let count = self.surfels[i].count;
        let coarse = &mut self.coarse[cell as usize];
        coarse.confidence += delta;
        coarse.most = coarse.most.max(count);
        if info.weight > coarse.heaviest.0 {
            coarse.heaviest = (info.weight, i as u32);
        }
        self.mark_dirty(cell);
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
    pub fn carve_within(&mut self, min: Vec3, max: Vec3, seen_through: impl Fn(Vec3) -> bool + Sync) -> usize {
        self.carve_with_fill(min, max, seen_through, |_| false)
    }

    /// [`carve_within`](Self::carve_within) with what the frame's fill saw as well: it is worth less
    /// than what was measured, so it only takes away what nothing but fill saw either.
    pub(crate) fn carve_with_fill(&mut self, min: Vec3, max: Vec3, seen_through: impl Fn(Vec3) -> bool + Sync, fill_sees_through: impl Fn(Vec3) -> bool + Sync) -> usize {
        let size = self.voxel_mm * self.filter.coarse_voxels.max(1) as f32;
        let lo = (min / size).floor();
        let hi = (max / size).floor();
        let inside = |k: &[i32; 3]| {
            (0..3).all(|a| (k[a] as f32) >= lo[a] && (k[a] as f32) <= hi[a])
        };
        // Blocks wholly outside are skipped, and only blocks across the border look at each
        // surfel's own cell (its original one, never the moving mean).
        let blocks: Vec<(usize, bool)> = self
            .carve_blocks
            .iter()
            .enumerate()
            .filter(|(_, (first, last))| !(0..3).any(|a| (first[a] as f32) > hi[a] || (last[a] as f32) < lo[a]))
            .map(|(block, (first, last))| (block, inside(first) && inside(last)))
            .collect();
        // Testing the surfels reads only what carving another one leaves alone (position, own
        // state), so it runs in parallel; the misses are counted one by one in insertion order.
        let this = &*self;
        let hits: Vec<usize> = blocks
            .par_iter()
            .with_min_len(16)
            .flat_map_iter(|&(block, whole)| {
                let start = block * CARVE_BLOCK;
                let end = (start + CARVE_BLOCK).min(this.info.len());
                let (inside, seen_through, fill_sees_through) = (&inside, &seen_through, &fill_sees_through);
                (start..end).filter(move |&i| {
                    let (info, at) = (&this.info[i], this.surfels[i].position);
                    !info.carved && (whole || inside(&this.coarse_key(info.key))) && (seen_through(at) || !info.measured && fill_sees_through(at))
                })
            })
            .collect();
        self.carve_indices(hits.into_iter(), |_| true)
    }

    fn carve_indices(&mut self, indices: impl Iterator<Item = usize>, mut seen_through: impl FnMut(Vec3) -> bool) -> usize {
        let mut removed = 0;
        for i in indices {
            if self.info[i].carved || !seen_through(self.surfels[i].position) {
                continue;
            }
            self.info[i].misses = self.info[i].misses.saturating_add(1);
            if self.info[i].misses as f32 >= self.info[i].confidence.max(1.0) {
                self.info[i].carved = true;
                let key = self.info[i].key;
                if self.cells.get(key) == Some(i as u32) {
                    self.cells.remove(key);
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
        // The changed cells and their neighbours: a cell's support is its neighbourhood's.
        let mut region: Vec<u32> = Vec::with_capacity(self.dirty.len() * 2);
        for &c in &self.dirty {
            for n in self.coarse[c as usize].around {
                if n != NO_CELL && !std::mem::replace(&mut self.coarse[n as usize].listed, true) {
                    region.push(n);
                }
            }
        }
        if self.filter.merge_by_column && self.filter.column_dominance > 0.0 {
            // Who is dominated depends on surfels up to two cells away.
            for k in 0..region.len() {
                for n in self.coarse[region[k] as usize].around {
                    if n != NO_CELL && !std::mem::replace(&mut self.coarse[n as usize].listed, true) {
                        region.push(n);
                    }
                }
            }
        }
        self.dirty.clear();
        // Working out who is output only reads the model, so it runs in parallel; the changes are
        // then made one by one in the order of the cells.
        let this = &*self;
        let evaluated: Vec<(bool, u32, Vec<(u32, bool, bool)>)> =
            on_carve_threads(|| region.par_iter().with_min_len(64).map_init(|| this.cells.reader(), |cells, &c| this.evaluate(cells, c)).collect());
        let mut withdrawn = false;
        for (c, (supported, needed, changes)) in region.into_iter().zip(evaluated) {
            let cell = &mut self.coarse[c as usize];
            cell.listed = false;
            cell.dirty = false;
            cell.supported = supported;
            cell.needed = needed;
            for (i, show, left_out) in changes {
                let info = &mut self.info[i as usize];
                self.left_out = self.left_out + left_out as usize - info.left_out as usize;
                info.left_out = left_out;
                if info.visible == show {
                    continue;
                }
                info.visible = show;
                if show {
                    self.visible += 1;
                    if !info.reported {
                        self.unreported.push(i);
                    }
                } else {
                    self.visible -= 1;
                    // Stays `reported`: the consumer still holds it until it takes a full copy, so
                    // should it come back it must not be handed out twice.
                    if info.reported {
                        withdrawn = true;
                        self.withdrawn_pending = self.withdrawn_pending.saturating_add(1);
                        // (Not what a new limit takes away: the consumer drops that itself ([`take_new_limit`]
                        // (Self::take_new_limit)), and gets it again should the limit widen.)
                        info.reported = !left_out || self.stands_mixed;
                    }
                }
            }
        }
        if withdrawn {
            self.revision += 1;
        }
    }

    /// What a refresh finds for coarse cell `c`: whether its neighbourhood has the support, the
    /// observations a member needs, and the members that change (whether each is output, whether it is left out).
    fn evaluate(&self, cells: &mut Reader, c: u32) -> (bool, u32, Vec<(u32, bool, bool)>) {
        let f = &self.filter;
        let cell = &self.coarse[c as usize];
        let (mut support, mut most, mut heaviest) = (0.0, 0, (0.0f32, 0));
        for n in cell.around {
            if n != NO_CELL {
                support += self.coarse[n as usize].confidence;
                most = most.max(self.coarse[n as usize].most);
                if self.coarse[n as usize].heaviest.0 > heaviest.0 {
                    heaviest = self.coarse[n as usize].heaviest;
                }
            }
        }
        let supported = support >= f.min_support;
        // Merging by column the minimum follows what the neighbourhood has: surface seen once
        // (a scanner held still at the start, the rim of the scan) is shown until its surroundings
        // are known better.
        let needed = if f.merge_by_column { f.min_observations.min(1 + most / 4) } else { f.min_observations };
        let fill_needed = if f.merge_by_column { (FILL_OBSERVATIONS * f.min_observations).min(1 + most / 4) } else { needed };
        let dominance = if f.merge_by_column { f.column_dominance } else { 0.0 };
        // Nothing about the members changed, and the neighbourhood still says the same: neither
        // can their visibility. (A better surfel in the column may lie in a neighbouring cell.)
        if !cell.dirty && cell.supported == supported && cell.needed == needed && dominance <= 0.0 {
            return (supported, needed, Vec::new());
        }
        let mut changes = Vec::new();
        for &i in &cell.members {
            let (info, count) = (&self.info[i as usize], self.surfels[i as usize].count);
            // With the observation minimum (dense marker-placed depth) a surfel also needs
            // neighbours: many frames repeat the same stray pixel, so confidence alone does
            // not make an isolated surfel surface.
            let needed = if self.only_fill(i as usize) { fill_needed } else { needed };
            let (observed_ok, alone_ok) =
                if f.min_observations > 1 { (count >= needed, false) } else { (true, info.confidence >= f.min_confidence) };
            // The spread is the surfel's own (real surface next to a sheet does not vouch
            // for it); support stays a neighbourhood matter as before.
            let spread_ok = || {
                f.min_view_spread_mm <= 0.0
                    || self.views.as_ref().is_some_and(|views| views[i as usize].spread_mm() >= f.min_view_spread_mm)
            };
            let mut dominated = || dominance > 0.0 && self.dominated(cells, i, dominance, heaviest);
            let show = !info.carved && (!f.enabled || (observed_ok && (alone_ok || supported) && spread_ok())) && !dominated();
            let left_out = show && info.stand != 0 && !self.still.keeps(info.stand, self.surfels[i as usize].position);
            let show = show && !left_out;
            if show != info.visible || left_out != info.left_out {
                changes.push((i, show, left_out));
            }
        }
        (supported, needed, changes)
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
    use std::collections::HashMap;

    #[test]
    fn carving_visits_exactly_the_coarse_members() {
        for size in [0, 1, 255, 256, 257, 12000] {
            let mut model = SurfaceModel::new(0.5, SurfaceFilter::default());
            let mut seed = 43u32;
            let mut coord = || {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed % 120) as f32 - 60.0
            };
            for _ in 0..size {
                let p = Vec3::new(coord(), coord(), coord());
                model.insert(p, Vec3::Y, 1.);
                model.insert(p, Vec3::Y, 1.);
            }
            for b in [10.0f32, 25., 70.] {
                let width = model.voxel_mm * model.filter.coarse_voxels as f32;
                let mut sorted: Vec<_> = model.coarse_index.iter().map(|(k, &c)| (k, &model.coarse[c as usize]))
                    .filter(|(k,_)| k.iter().all(|&x| ((-b/width).floor()..=(b/width).floor()).contains(&(x as f32))))
                    .flat_map(|(_,c)| c.members.iter().map(|&i| i as usize)).collect();
                sorted.sort_unstable();
                let bits = |p: Vec3| p.to_array().map(f32::to_bits);
                let mut expected: Vec<_> = sorted.into_iter().filter(|&i| !model.info[i].carved)
                    .map(|i| bits(model.surfels[i].position)).collect();
                expected.sort_unstable();
                let visited = std::sync::Mutex::new(Vec::new());
                model.carve_within(Vec3::splat(-b), Vec3::splat(b), |p| { visited.lock().unwrap().push(bits(p)); p.x > 0. });
                let mut visited = visited.into_inner().unwrap();
                visited.sort_unstable();
                assert_eq!(visited, expected);
            }
        }
    }

    /// The model's rules without its shortcuts: one hash map entry per voxel, every surfel looked
    /// at by every carve, every surfel's visibility worked out afresh at every refresh.
    struct Plain {
        voxel_mm: f32,
        filter: SurfaceFilter,
        surfels: Vec<(Surfel, Info)>,
        cells: HashMap<[i32; 3], usize>,
        support: HashMap<[i32; 3], f32>,
        shown: Vec<bool>,
    }

    impl Plain {
        fn new(voxel_mm: f32, filter: SurfaceFilter) -> Self {
            Self { voxel_mm, filter, surfels: Vec::new(), cells: HashMap::new(), support: HashMap::new(), shown: Vec::new() }
        }

        fn note_confidence(&mut self, i: usize) {
            let (s, info) = &mut self.surfels[i];
            let c = if info.carved { 0.0 } else { info.view_weight * (info.normal_sum.length() / s.count as f32) };
            *self.support.entry(info.key.map(|v| v.div_euclid(self.filter.coarse_voxels))).or_default() += c - info.confidence;
            info.confidence = c;
        }

        fn insert(&mut self, p: Vec3, n: Vec3, view_cos: f32) {
            let k = (p / self.voxel_mm).floor();
            let key = [k.x as i32, k.y as i32, k.z as i32];
            let mut best: Option<(f32, usize)> = None;
            for i in neighbours(key).filter_map(|k| self.cells.get(&k).copied()) {
                let d = self.surfels[i].0.position.distance_squared(p);
                if best.is_none_or(|(b, _)| d < b) {
                    best = Some((d, i));
                }
            }
            let near = best.filter(|&(d, _)| d <= self.voxel_mm * self.voxel_mm).map(|(_, i)| i);
            let i = if let Some(i) = near.or_else(|| self.cells.get(&key).copied()) {
                let (s, info) = &mut self.surfels[i];
                s.count += 1;
                let w = 1.0 / s.count as f32;
                s.position += (p - s.position) * w;
                let n = if n.dot(s.normal) < 0.0 { -n } else { n };
                s.normal = (s.normal + (n - s.normal) * w).normalize_or(s.normal);
                info.view_weight += view_cos;
                info.normal_sum += n;
                i
            } else {
                let info = Info { view_weight: view_cos, weight: 1.0, normal_sum: n, misses: 0, confidence: 0.0, key, cell: 0, carved: false, visible: false, reported: false, measured: true, stand: 0, left_out: false };
                self.surfels.push((Surfel { position: p, normal: n, count: 1 }, info));
                self.cells.insert(key, self.surfels.len() - 1);
                self.surfels.len() - 1
            };
            self.note_confidence(i);
        }

        fn carve_within(&mut self, min: Vec3, max: Vec3, seen_through: impl Fn(Vec3) -> bool) -> usize {
            let size = self.voxel_mm * self.filter.coarse_voxels as f32;
            let (lo, hi) = ((min / size).floor(), (max / size).floor());
            let mut removed = 0;
            for i in 0..self.surfels.len() {
                let (s, info) = &mut self.surfels[i];
                let coarse = info.key.map(|v| v.div_euclid(self.filter.coarse_voxels));
                if info.carved || (0..3).any(|a| (coarse[a] as f32) < lo[a] || coarse[a] as f32 > hi[a]) || !seen_through(s.position) {
                    continue;
                }
                info.misses += 1;
                if info.misses as f32 >= info.confidence.max(1.0) {
                    info.carved = true;
                    if self.cells.get(&info.key) == Some(&i) {
                        self.cells.remove(&info.key);
                    }
                    self.note_confidence(i);
                    removed += 1;
                }
            }
            removed
        }

        fn refresh(&mut self) {
            let f = &self.filter;
            self.shown = self.surfels.iter().map(|(s, info)| {
                let mut support = 0.0;
                for c in neighbours(info.key.map(|v| v.div_euclid(f.coarse_voxels))).filter_map(|k| self.support.get(&k)) {
                    support += c;
                }
                let (seen_enough, alone) = if f.min_observations > 1 { (s.count >= f.min_observations, false) } else { (true, info.confidence >= f.min_confidence) };
                !info.carved && seen_enough && (alone || support >= f.min_support)
            }).collect();
        }

        fn points(&self) -> Vec<scancraft_core::Point3D> {
            self.surfels.iter().zip(&self.shown).filter(|(_, &shown)| shown).map(|((s, _), _)| crate::surfel_point(s)).collect()
        }
    }

    fn neighbours(k: [i32; 3]) -> impl Iterator<Item = [i32; 3]> {
        (0..27).map(move |n| [k[0] + n / 9 - 1, k[1] + n / 3 % 3 - 1, k[2] + n % 3 - 1])
    }

    #[test]
    fn the_surface_is_that_of_the_plain_rules_through_merging_carving_clearing_and_wider_cells() {
        let mut seed = 11u32;
        let mut next = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            (seed >> 8) as f32 / (1u32 << 24) as f32
        };
        let same = |model: &SurfaceModel, plain: &Plain, step: usize| {
            let bits = |points: Vec<scancraft_core::Point3D>| -> Vec<[u32; 6]> {
                points.iter().map(|p| { let (a, n) = (p.position, p.normal); [a[0], a[1], a[2], n[0], n[1], n[2]].map(f32::to_bits) }).collect()
            };
            let (a, b) = (bits(model.points()), bits(plain.points()));
            assert_eq!((a.len(), model.len()), (b.len(), b.len()), "step {step}");
            assert!(a == b, "step {step}: the points differ");
        };
        let (mut carved, mut shown) = (0, 0);
        for round in 0..6 {
            let filter = SurfaceFilter { min_observations: if round % 3 == 2 { 2 } else { 0 }, ..SurfaceFilter::default() };
            let mut model = SurfaceModel::new(0.5, filter.clone());
            let mut plain = Plain::new(0.5, filter);
            for step in 0..40 {
                if step == 20 {
                    // A cleared model starts over, here with wider support cells.
                    model.clear();
                    model.set_point_spacing(0.5 + round as f32 * 0.3);
                    plain = Plain::new(0.5, model.filter().clone());
                }
                // One view of a wavy sheet, off by up to half a voxel: surfels drift as they merge.
                let (ox, oz) = (next() * 16.0 - 10.0, next() * 16.0 - 10.0);
                let off = next() * 0.5 - 0.25;
                for i in 0..400 {
                    let (x, z) = (ox + (i % 20) as f32 * 0.4 + next() * 0.1, oz + (i / 20) as f32 * 0.4 + next() * 0.1);
                    let p = Vec3::new(x, (x * 0.4).sin() + off + if i % 37 == 0 { next() * 8.0 } else { 0.0 }, z);
                    let n = Vec3::new(next() * 0.4 - 0.2, -1.0, next() * 0.4 - 0.2).normalize();
                    let cos = 0.4 + next() * 0.6;
                    model.insert(p, n, cos);
                    plain.insert(p, n, cos);
                }
                let centre = Vec3::new(next() * 20.0 - 10.0, next() * 4.0, next() * 20.0 - 10.0);
                let reach = Vec3::splat(2.0 + next() * 9.0);
                let front = next() * 3.0 - 1.0;
                let through = |p: Vec3| p.y > front + 0.05 * p.x;
                let removed = model.carve_within(centre - reach, centre + reach, through);
                assert_eq!(removed, plain.carve_within(centre - reach, centre + reach, through), "step {step}");
                carved += removed;
                model.refresh();
                plain.refresh();
                same(&model, &plain, step);
                shown += model.len();
            }
        }
        assert!(carved > 1000 && shown > 10_000, "the test must carve and show surface: {carved}, {shown}");
    }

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
        assert_eq!(std::mem::size_of::<Info>(), 48, "the dense-source per-surfel state");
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

    /// Uniform numbers in 0..1 and, from them, normally distributed ones.
    struct Noise(u32);

    impl Noise {
        fn uniform(&mut self) -> f32 {
            self.0 = self.0.wrapping_mul(1664525).wrapping_add(1013904223);
            (self.0 >> 8) as f32 / (1u32 << 24) as f32
        }

        fn normal(&mut self) -> f32 {
            (-2.0 * self.uniform().max(1e-7).ln()).sqrt() * (std::f32::consts::TAU * self.uniform()).cos()
        }
    }

    /// One frame of the surface `y = height(x)` (facing -Y), 24 x 24 mm: pixels 0.4 mm apart in a
    /// random raster position, 0.22 mm noise per pixel, the whole frame 0.1 mm off, normals 10
    /// degrees off, one pixel in 25 a stray up to 1.8 mm away (what lies farther off is left to
    /// free-space carving).
    fn noisy_frame(noise: &mut Noise, height: impl Fn(f32) -> f32) -> Vec<(Vec3, Vec3, f32)> {
        let (ox, oz, off) = (noise.uniform() * 0.4, noise.uniform() * 0.4, noise.normal() * 0.1);
        let mut out = Vec::new();
        for i in 0..60 {
            for j in 0..60 {
                let (x, z) = (i as f32 * 0.4 + ox, j as f32 * 0.4 + oz);
                let stray = if noise.uniform() < 0.04 { (noise.uniform() - 0.5) * 3.6 } else { 0.0 };
                let y = height(x) + off + noise.normal() * 0.22 + stray;
                let n = Vec3::new(noise.normal() * 0.17, -1.0, noise.normal() * 0.17).normalize();
                out.push((Vec3::new(x, 100.0 + y, z), n, 1.0));
            }
        }
        out
    }

    /// Spread of the output around `y = 100 + height(x)`, away from the border: (rms, share more
    /// than 0.5 mm off).
    fn spread(m: &SurfaceModel, height: impl Fn(f32) -> f32) -> (f32, f32) {
        let inner = |p: &Vec3| (2.0..22.0).contains(&p.x) && (2.0..22.0).contains(&p.z);
        let d: Vec<f32> = m.output_surfels().iter().map(|s| s.position).filter(inner).map(|p| p.y - 100.0 - height(p.x)).collect();
        ((d.iter().map(|v| v * v).sum::<f32>() / d.len() as f32).sqrt(), d.iter().filter(|v| v.abs() > 0.5).count() as f32 / d.len() as f32)
    }

    /// Everything the model keeps up to date step by step agrees with working it out afresh.
    fn assert_consistent(m: &mut SurfaceModel) {
        m.refresh();
        let shown: Vec<bool> = m.info.iter().map(|i| i.visible).collect();
        let mut members = vec![0; m.surfels.len()];
        for (c, cell) in m.coarse.iter().enumerate() {
            let sum: f32 = cell.members.iter().map(|&i| m.info[i as usize].confidence).sum();
            assert!((sum - cell.confidence).abs() < 0.01 * sum.max(1.0), "cell {c}: {} for {sum}", cell.confidence);
            for &i in &cell.members {
                members[i as usize] += 1;
                assert_eq!(m.info[i as usize].cell, c as u32);
            }
        }
        assert!(members.iter().all(|&n| n == 1), "every surfel is in one coarse cell");
        for (i, info) in m.info.iter().enumerate().filter(|(_, info)| !info.carved) {
            assert_eq!(m.cells.get(info.key), Some(i as u32), "found where it is filed");
            assert_eq!(m.coarse_index[&m.coarse_key(info.key)], info.cell);
            let (lo, hi) = m.carve_blocks[i / CARVE_BLOCK];
            let k = m.coarse_key(info.key);
            assert!((0..3).all(|a| lo[a] <= k[a] && k[a] <= hi[a]), "inside its carve block");
        }
        assert_eq!(m.visible, shown.iter().filter(|&&v| v).count());
        m.mark_all_dirty();
        m.refresh();
        assert_eq!(shown, m.info.iter().map(|i| i.visible).collect::<Vec<_>>(), "a full evaluation shows the same surfels");
    }

    #[test]
    fn one_layer_fusion_averages_noisy_frames_of_a_surface_that_the_voxel_merge_stacks() {
        let flat = |_: f32| 0.0;
        let mut plain = SurfaceModel::new(0.3, SurfaceFilter::default());
        let mut layer = SurfaceModel::new(0.3, SurfaceFilter::default().one_layer());
        let mut noise = Noise(5);
        for _ in 0..60 {
            let frame = noisy_frame(&mut noise, flat);
            plain.insert_frame(&frame, None);
            layer.insert_frame(&frame, None);
            plain.refresh();
            layer.refresh();
        }
        let (stacked, averaged) = (spread(&plain, flat), spread(&layer, flat));
        assert!(stacked.0 > 0.4, "the voxel merge keeps the scatter and the strays: {stacked:?}");
        assert!(averaged.0 < 0.1 && averaged.1 < 0.005, "one layer at the mean: {averaged:?}");
        // No holes: every square millimetre of the surface has a point.
        let mut seen = vec![false; 400];
        for s in layer.output_surfels() {
            let (x, z) = (s.position.x - 2.0, s.position.z - 2.0);
            if (0.0..20.0).contains(&x) && (0.0..20.0).contains(&z) {
                seen[x as usize * 20 + z as usize] = true;
            }
        }
        assert!(seen.iter().all(|&s| s));
        assert_consistent(&mut layer);
    }

    #[test]
    fn one_layer_fusion_keeps_a_step_and_both_sides_of_a_thin_wall() {
        // A 1 mm step, less than the merge distance: each level keeps its height.
        let step = |x: f32| if x < 12.0 { 0.0 } else { 1.0 };
        let mut m = SurfaceModel::new(0.3, SurfaceFilter::default().one_layer());
        let mut noise = Noise(9);
        for _ in 0..60 {
            m.insert_frame(&noisy_frame(&mut noise, step), None);
        }
        m.refresh();
        let near: Vec<Surfel> = m.output_surfels().into_iter().filter(|s| (s.position.x - 12.0).abs() < 6.0).collect();
        for (side, level) in [(-1.0, 100.0), (1.0, 101.0)] {
            // From one millimetre beside the edge on.
            let d: Vec<f32> =
                near.iter().filter(|s| (s.position.x - 12.0) * side > 1.0).map(|s| s.position.y - level).collect();
            let mean = d.iter().sum::<f32>() / d.len() as f32;
            assert!(d.len() > 100 && mean.abs() < 0.08, "level {level}: {mean} from {}", d.len());
        }
        // The other side of a wall 1 mm thick, seen in fewer frames, faces the other way and stays.
        let mut wall = SurfaceModel::new(0.3, SurfaceFilter::default().one_layer());
        for k in 0..60 {
            wall.insert_frame(&noisy_frame(&mut noise, |_| 0.0), None);
            if k % 10 == 0 {
                let back: Vec<_> = noisy_frame(&mut noise, |_| 1.0).into_iter().map(|(p, n, c)| (p, -n, c)).collect();
                wall.insert_frame(&back, None);
            }
        }
        wall.refresh();
        let back = wall.output_surfels().iter().filter(|s| s.normal.y > 0.5 && (s.position.y - 101.0).abs() < 0.4).count();
        assert!(back > 2000, "{back} points of the back");
        assert_consistent(&mut wall);
    }

    #[test]
    fn one_layer_fusion_shows_surface_seen_once_and_drops_strays_once_it_is_known_better() {
        let mut m = SurfaceModel::new(0.3, SurfaceFilter::default().one_layer());
        let mut noise = Noise(3);
        m.insert_frame(&noisy_frame(&mut noise, |_| 0.0), None);
        m.refresh();
        assert!(m.len() > 2500, "a scanner held still at the start shows what it sees: {}", m.len());
        for _ in 0..30 {
            m.insert_frame(&noisy_frame(&mut noise, |_| 0.0), None);
            m.refresh();
        }
        let off = m.output_surfels().iter().filter(|s| (s.position.y - 100.0).abs() > 0.6).count();
        assert!(off < m.len() / 100, "{off} strays of {}", m.len());
        assert_consistent(&mut m);
    }

    #[test]
    fn a_frames_fill_closes_gaps_and_hardly_moves_what_was_measured_well() {
        let flat = |_: f32| 0.0;
        // The fill lies 0.4 mm behind the surface and scatters twice as much (its strays within the
        // merge distance; what lies farther off is left to free-space carving).
        let coarse = |noise: &mut Noise| -> Vec<(Vec3, Vec3, f32)> {
            noisy_frame(noise, flat).into_iter().map(|(p, n, c)| (Vec3::new(p.x, 100.4 + ((p.y - 100.0) * 2.0).clamp(-1.4, 1.4), p.z), n, c)).collect()
        };
        let model = || SurfaceModel::new(0.3, SurfaceFilter::default().one_layer());
        let (mut without, mut with, mut equal) = (model(), model(), model());
        let mut noise = Noise(17);
        for _ in 0..60 {
            // Measured well everywhere but in a strip.
            let good: Vec<_> = noisy_frame(&mut noise, flat).into_iter().filter(|(p, ..)| !(9.0..15.0).contains(&p.x)).collect();
            let fill = coarse(&mut noise);
            for m in [&mut without, &mut with, &mut equal] {
                m.insert_frame(&good, None);
            }
            with.insert_fill(&fill, None);
            equal.insert_frame(&fill, None);
        }
        let rms = |m: &mut SurfaceModel, x: std::ops::Range<f32>| {
            m.refresh();
            let d: Vec<f32> = m.output_surfels().iter().map(|s| s.position).filter(|p| x.contains(&p.x) && (2.0..22.0).contains(&p.z)).map(|p| p.y - 100.0).collect();
            (d.len(), (d.iter().map(|v| v * v).sum::<f32>() / d.len().max(1) as f32).sqrt())
        };
        let (alone, filled, mixed) = (rms(&mut without, 2.0..8.0), rms(&mut with, 2.0..8.0), rms(&mut equal, 2.0..8.0));
        assert!(filled.1 < alone.1 + 0.05, "beside the gap: {filled:?}, without fill {alone:?}");
        assert!(mixed.1 > 0.15, "with the same weight the fill pulls it off: {mixed:?}");
        assert_eq!(rms(&mut without, 10.0..14.0).0, 0, "nothing measured there");
        let gap = rms(&mut with, 10.0..14.0);
        assert!(gap.0 > 500, "the fill closes the gap: {gap:?}");
        println!("beside the gap: alone {alone:?}, with fill {filled:?}, fill of full weight {mixed:?}; in the gap {gap:?}");
        assert_consistent(&mut with);
    }

    #[test]
    fn one_layer_fusion_gives_the_same_model_in_pieces_of_whole_lookup_blocks_and_through_carving() {
        let filter = SurfaceFilter::default().one_layer();
        let (mut whole, mut pieces) = (SurfaceModel::new(0.3, filter.clone()), SurfaceModel::new(0.3, filter));
        let mut noise = Noise(21);
        for k in 0..12 {
            // Four frames at once: more points than one lookup block.
            let frame: Vec<_> = (0..4).flat_map(|_| noisy_frame(&mut noise, |x| 0.02 * (x - 12.0).powi(2))).collect();
            assert!(frame.len() > 3 * LOOKUP_BLOCK);
            whole.insert_frame(&frame, None);
            for piece in frame.chunks(2 * LOOKUP_BLOCK) {
                pieces.insert_frame(piece, None);
            }
            if k % 3 == 2 {
                let seen = |p: Vec3| (p.x - 6.0).abs() < 2.0 && p.y > 100.3;
                let (lo, hi) = (Vec3::new(0.0, 95.0, 0.0), Vec3::new(24.0, 105.0, 24.0));
                assert_eq!(whole.carve_within(lo, hi, seen), pieces.carve_within(lo, hi, seen));
            }
            whole.refresh();
            pieces.refresh();
        }
        let points = |m: &SurfaceModel| m.points().iter().map(|p| p.position.map(f32::to_bits)).collect::<Vec<_>>();
        assert!(whole.len() > 2500);
        assert_eq!(points(&whole), points(&pieces));
        assert_consistent(&mut whole);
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

    /// One test per rule of the one-layer surface (`SurfaceFilter::one_layer`), each on a shape
    /// where the rule decides what is surface and what is not.

    #[test]
    fn one_layer_finds_a_column_where_its_mean_has_drifted() {
        // A column of observations that walks 1.9 mm ahead of its own running mean every frame
        // (the mean follows by 1.9/k): after two dozen frames it has moved ten voxels from where
        // it was first filed. Filed there it would not be found any more and every few frames
        // would start a new surfel; re-filed under its mean, every observation still joins it.
        let mut m = SurfaceModel::new(0.5, SurfaceFilter::default().one_layer());
        let mut finals = Vec::new();
        for x in [0.0f32, 0.6] {
            let mut mean = 100.0f32;
            for k in 1..=24u32 {
                let y = if k == 1 { mean } else { mean + 1.9 };
                m.insert(Vec3::new(x, y, 0.0), Vec3::Y, 1.0);
                mean += (y - mean) / k as f32;
            }
            finals.push(mean);
        }
        println!("the columns drifted to {:?}, filed at 100.0", finals);
        assert_eq!(m.stored(), 2, "two columns, not a new surfel every few frames");
        for (x, mean) in [0.0f32, 0.6].into_iter().zip(&finals) {
            m.insert(Vec3::new(x, *mean, 0.0), Vec3::Y, 1.0);
        }
        assert_eq!(m.stored(), 2, "an observation where the mean is still joins its column");
        assert_consistent(&mut m);
    }

    #[test]
    fn one_layer_absorbs_two_columns_that_meet_in_one_voxel() {
        // Two columns of one surface, 2.5 mm apart along the normal (beyond the merge distance):
        // separate surfels. Observations between them pull the upper one down (the search walks
        // against the normal first, so ties go to the upper one); once its mean enters the lower
        // one's voxel they have measured the same spot, and the lighter is absorbed.
        let mut m = SurfaceModel::new(0.5, SurfaceFilter::default().one_layer());
        let down = -Vec3::Y;
        m.insert(Vec3::new(0.0, 100.0, 0.0), down, 1.0);
        m.insert(Vec3::new(0.0, 102.5, 0.0), down, 1.0);
        assert_eq!(m.stored(), 2, "out of reach along the normal: two columns");
        for _ in 0..6 {
            m.insert(Vec3::new(0.0, 101.5, 0.0), down, 1.0);
        }
        for _ in 0..30 {
            m.insert(Vec3::new(0.0, 100.2, 0.0), down, 1.0);
        }
        let alive: Vec<usize> = m.info.iter().enumerate().filter(|(_, i)| !i.carved).map(|(i, _)| i).collect();
        println!("alive surfels: {:?} at {:?}", alive, alive.iter().map(|&i| m.surfels[i].position).collect::<Vec<_>>());
        assert_eq!(alive.len(), 1, "the two columns met in one voxel and became one");
        assert_eq!(m.surfels[alive[0]].count, 38, "every observation is in the survivor");
        assert_consistent(&mut m);
    }

    #[test]
    fn a_fills_view_leaves_a_surfel_that_was_measured_even_once() {
        let down = -Vec3::Y;
        let one = |m: &mut SurfaceModel, x: f32, fill: bool| {
            let points = [(Vec3::new(x, 300.1, 0.1), down, 1.0)];
            if fill { m.insert_fill(&points, None) } else { m.insert_frame(&points, None) };
        };
        // How many surfels are left after many fills looked through all of it.
        let left = |m: &mut SurfaceModel| {
            let all = Vec3::splat(1000.0);
            (0..50).for_each(|_| { m.carve_with_fill(-all, all, |_| false, |_| true); });
            m.info.iter().filter(|i| !i.carved).count()
        };
        let model = || SurfaceModel::new(0.5, SurfaceFilter::default().one_layer());
        for (measured, expected) in [(None, 0), (Some(0), 1), (Some(19), 1)] {
            let mut m = model();
            (0..20).for_each(|k| one(&mut m, 0.1, Some(k) != measured));
            assert_eq!(left(&mut m), expected, "measured at {measured:?} of 20");
        }
        // The same if the measured one is absorbed by a filled one of more weight.
        let mut m = model();
        one(&mut m, 0.1, false);
        (0..20).for_each(|_| one(&mut m, 5.1, true));
        m.absorb(0, 1);
        assert_eq!(left(&mut m), 1, "absorbed");
    }

    #[test]
    fn one_layer_dominance_looks_along_the_better_surfels_normal() {
        // A fill-only stray above a well-observed patch, its own normal tilted 70 degrees away:
        // its observations never merge into the patch (normals more than 60 degrees apart), and
        // a walk along its own normal misses the patch below. The patch is found along the
        // patch's own normal instead, because a stray's normal is unreliable.
        let mut m = SurfaceModel::new(0.3, SurfaceFilter::default().one_layer());
        let down = -Vec3::Y;
        for _ in 0..20 {
            for i in -2..=2 {
                for j in -2..=2 {
                    m.insert(Vec3::new(i as f32 * 0.6, 100.0, j as f32 * 0.6), down, 1.0);
                }
            }
        }
        let tilted = Vec3::new(70.0f32.to_radians().sin(), -70.0f32.to_radians().cos(), 0.0);
        let stray = Vec3::new(0.0, 101.5, 0.0);
        for _ in 0..8 {
            m.insert_fill(&[(stray, tilted, 1.0)], None);
        }
        m.refresh();
        let near = |m: &SurfaceModel, p: Vec3| m.output_surfels().iter().filter(|s| (s.position - p).length() < 0.3).count();
        assert_eq!(near(&m, stray), 0, "the stray is dominated by the patch below it");
        assert!(m.output_surfels().len() >= 25, "the patch is surface");
        assert_consistent(&mut m);
    }

    #[test]
    fn one_layer_re_evaluates_two_cells_away_when_a_column_changes() {
        // A stray S in one coarse cell and a heavy column M in the next cell over (M makes the
        // neighbourhood known better but is not in S's column). Then a heavy column H two cells
        // away, in S's column along the normal: who is dominated depends on surfels up to two
        // cells away, so H's arrival must re-evaluate S's cell.
        let mut m = SurfaceModel::new(0.3, SurfaceFilter::default().one_layer());
        let down = -Vec3::Y;
        let (s, h) = (Vec3::new(0.0, 100.79, 0.0), Vec3::new(0.35, 102.01, 0.0));
        for _ in 0..3 {
            m.insert(s, down, 1.0);
        }
        for _ in 0..30 {
            m.insert(Vec3::new(1.0, 101.4, 0.0), down, 1.0);
        }
        m.refresh();
        let near = |m: &SurfaceModel, p: Vec3| m.output_surfels().iter().filter(|s| (s.position - p).length() < 0.3).count();
        assert_eq!(near(&m, s), 1, "S is surface while nothing better is in its column");
        for _ in 0..20 {
            m.insert(h, down, 1.0);
        }
        m.refresh();
        assert_eq!(near(&m, s), 0, "H dominates S from two cells away");
        assert_eq!(near(&m, h), 1, "H itself is surface");
        assert_consistent(&mut m);
    }

    #[test]
    fn one_layer_fill_needs_more_observations_than_surface() {
        // Beside a well-observed patch, a patch seen only as fill: surface needs min_observations
        // (3 here), fill needs FILL_OBSERVATIONS times that (9 here), both lowered by what the
        // neighbourhood has seen.
        let mut m = SurfaceModel::new(0.3, SurfaceFilter::default().one_layer());
        let down = -Vec3::Y;
        for _ in 0..40 {
            for i in -2..=2 {
                for j in -2..=2 {
                    m.insert(Vec3::new(i as f32 * 0.6, 100.0, j as f32 * 0.6), down, 1.0);
                }
            }
        }
        let fill_at = Vec3::new(2.0, 100.0, 0.0);
        for _ in 0..3 {
            m.insert_fill(&[(fill_at, down, 1.0)], None);
        }
        m.refresh();
        let near = |m: &SurfaceModel, p: Vec3| m.output_surfels().iter().filter(|s| (s.position - p).length() < 0.3).count();
        assert_eq!(near(&m, fill_at), 0, "three fill observations are not surface yet");
        for _ in 0..6 {
            m.insert_fill(&[(fill_at, down, 1.0)], None);
        }
        m.refresh();
        assert_eq!(near(&m, fill_at), 1, "nine fill observations are");
        assert_consistent(&mut m);
    }

    #[test]
    fn one_layer_fill_gives_way_sooner_in_its_column() {
        // A fill-only stray and a normally observed surfel in one column, 0.35 mm across (no
        // merge, within the dominance reach): the stray gives way once the other has more than
        // FILL_DOMINANCE times the column dominance of the stray's weight (3.0 against 4.0
        // here); without the fill rule it would need 5.0 and the stray would stay.
        let mut m = SurfaceModel::new(0.3, SurfaceFilter::default().one_layer());
        let down = -Vec3::Y;
        let (stray, other) = (Vec3::new(0.0, 100.0, 0.0), Vec3::new(0.35, 100.0, 0.0));
        for _ in 0..10 {
            m.insert_fill(&[(stray, down, 1.0)], None);
        }
        for _ in 0..4 {
            m.insert(other, down, 1.0);
        }
        for _ in 0..40 {
            m.insert(Vec3::new(2.0, 100.0, 0.0), down, 1.0);
        }
        m.refresh();
        let near = |m: &SurfaceModel, p: Vec3| m.output_surfels().iter().filter(|s| (s.position - p).length() < 0.2).count();
        assert_eq!(near(&m, other), 1, "the normally observed surfel is surface");
        assert_eq!(near(&m, stray), 0, "the fill stray gives way to it");
        assert_consistent(&mut m);
    }
}
