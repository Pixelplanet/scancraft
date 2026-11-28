//! The Clean stage's Plane Cut: a plane the user places and moves (it starts on the table the
//! scan stands on); everything below it is shown red in the view and deleted on Apply. What
//! stood on the table then comes apart into separate pieces, and Isolate Object keeps the part
//! (`scancraft_fusion::segment_on_table`); the cut is remembered with each pass (pass frame) so
//! later isolation knows the table.
//!
//! The plane lives in the project frame and applies to every shown pass where it is shown (each
//! pass's points placed by its own transform) and to the shown merged model.

use std::sync::Arc;

use glam::{Quat, Vec2, Vec3};
use rayon::prelude::*;
use scancraft_align::{FitConfig, Primitive, Surface};
use scancraft_core::{Point3D, PointCloud, Transform};
use scancraft_fusion::{find_table, footprint_centre, KnownTable, SegmentConfig, SupportPlane, TableSource};

use crate::app::{ScanCraftApp, Tone};
use crate::isolation;
use crate::model::{thousands, CleanTarget, JobResult, Tool};
use crate::project::{self, PassSource};

/// Points the table search and the live counts look at (a stride sample of the shown points).
pub const SAMPLE_POINTS: usize = 400_000;
/// Points Pick Surface fits on (as Orient by Datums).
pub const SURFACE_POINTS: usize = 600_000;
/// Click candidates for Pick Surface.
const PICK_POINTS: usize = 150_000;
/// Kept points this close above the cut (beyond the margin) are tinted amber: table speckle
/// left over, or the part's lowest rows.
pub const NEAR_BAND_MM: f32 = 1.0;
pub const OFFSET_LIMIT_MM: f32 = 50.0;
pub const TILT_LIMIT_DEG: f32 = 30.0;
/// Two passes stand on different tables when their own table fits differ by more than this...
const SAME_TABLE_DEG: f32 = 3.0;
/// ...or by more than this at the footprint centre.
const SAME_TABLE_MM: f32 = 2.0;
/// Pick Surface's fit (the Orient by Datums plane fit with a tight tolerance).
const PICK_FIT: FitConfig = FitConfig { tolerance_mm: 0.3, normal_deg: 25.0 };
/// A picked plane must pass this close to the clicked point.
const PICK_REACH_MM: f32 = 2.0;
/// Below this many pixels of arrow on screen (looking along the normal) a drag moves the plane
/// by the vertical mouse movement instead.
pub const MIN_ARROW_PX: f32 = 8.0;

/// Where the plane was put.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlaneSource {
    /// On the table found in the points.
    Table,
    /// On the lowest flat surface (the largest plane was the top of a flat part).
    Lowest,
    /// No table found: at the grid (the lowest point, normal +Z).
    Grid,
    /// On a surface the user clicked.
    Picked,
}

impl PlaneSource {
    pub fn label(self) -> &'static str {
        match self {
            PlaneSource::Table => "Table found",
            PlaneSource::Lowest => "Lowest flat surface",
            PlaneSource::Grid => "Grid (no table found)",
            PlaneSource::Picked => "Picked surface",
        }
    }
}

/// The untilted plane: a point on it (the footprint centre), its normal towards what stands on
/// it and two in-plane axes (u, v = n x u).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Basis {
    pub origin: Vec3,
    pub n: Vec3,
    pub u: Vec3,
    pub v: Vec3,
}

impl Basis {
    pub fn new(origin: Vec3, normal: Vec3) -> Self {
        let n = normal.try_normalize().unwrap_or(Vec3::Z);
        let u = n.any_orthonormal_vector();
        Basis { origin, n, u, v: n.cross(u) }
    }
}

/// A part of the plane the user can drag.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Handle {
    /// The arrow along the normal: moves the plane.
    Offset,
    /// The ring at the +u edge: turns the plane about v.
    TiltU,
    /// The ring at the +v edge: turns the plane about u.
    TiltV,
}

/// Where the handles are (project frame).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HandleGeometry {
    pub pivot: Vec3,
    /// The arrow's tip, `arrow_mm` along the (kept-side) normal.
    pub tip: Vec3,
    pub arrow_mm: f32,
    pub normal: Vec3,
    /// The tilt rings at the midpoints of the +u and +v edges, and their distance from the pivot.
    pub ring_u: Vec3,
    pub ring_v: Vec3,
    pub reach_u: f32,
    pub reach_v: f32,
}

/// What the "Finding the table" job hands the tool.
pub struct PlaneStart {
    pub base: Basis,
    pub source: PlaneSource,
    pub fit_rms_mm: Option<f32>,
    /// The shown points (project frame), at most [`SAMPLE_POINTS`].
    pub sample: Arc<Vec<Vec3>>,
    /// Points that total the sample stands for.
    pub total: usize,
    pub surface: Option<Arc<Surface>>,
    pub targets: Arc<Vec<Vec3>>,
    /// Each target's own table fit (project frame), for the "different tables" warning.
    pub per_target: Vec<(CleanTarget, Option<SupportPlane>)>,
}

/// The Plane Cut tool's state while its card is open.
pub struct PlaneCutState {
    pub base: Basis,
    pub source: PlaneSource,
    pub fit_rms_mm: Option<f32>,
    /// Along the kept-side normal; + deletes more.
    pub offset_mm: f32,
    /// Turns about the plane's own u and v axes, degrees.
    pub tilt_u_deg: f32,
    pub tilt_v_deg: f32,
    /// Delete what is above the plane instead.
    pub flipped: bool,
    pub sample: Arc<Vec<Vec3>>,
    pub total: usize,
    pub surface: Option<Arc<Surface>>,
    pub targets: Arc<Vec<Vec3>>,
    pub per_target: Vec<(CleanTarget, Option<SupportPlane>)>,
    /// Pick Surface is on: the next click in the view puts the plane on that surface.
    pub picking: bool,
    /// The handle being dragged.
    pub drag: Option<Handle>,
    /// The last exact count: (plane and margin it was made for, points deleted, points shown).
    exact: Option<([u32; 5], usize, usize)>,
}

impl PlaneCutState {
    pub fn new(start: PlaneStart) -> Self {
        PlaneCutState {
            base: start.base,
            source: start.source,
            fit_rms_mm: start.fit_rms_mm,
            offset_mm: 0.0,
            tilt_u_deg: 0.0,
            tilt_v_deg: 0.0,
            flipped: false,
            sample: start.sample,
            total: start.total,
            surface: start.surface,
            targets: start.targets,
            per_target: start.per_target,
            picking: false,
            drag: None,
            exact: None,
        }
    }

    /// +1, or -1 when flipped: the base normal turned to the kept side.
    fn side(&self) -> f32 {
        if self.flipped { -1.0 } else { 1.0 }
    }

    fn rotation(&self) -> Quat {
        Quat::from_axis_angle(self.base.v, self.tilt_v_deg.to_radians()) * Quat::from_axis_angle(self.base.u, self.tilt_u_deg.to_radians())
    }

    /// The plane's normal towards the kept side.
    pub fn normal(&self) -> Vec3 {
        (self.rotation() * (self.base.n * self.side())).normalize()
    }

    /// The point the plane turns about: the footprint centre moved by the offset.
    pub fn pivot(&self) -> Vec3 {
        self.base.origin + self.base.n * self.side() * self.offset_mm
    }

    /// (n, d) with n towards the kept side: a point p is deleted when n . p + d < margin.
    pub fn plane(&self) -> (Vec3, f32) {
        let n = self.normal();
        (n, -n.dot(self.pivot()))
    }

    /// The plane's in-plane axes, turned with it.
    fn axes(&self) -> (Vec3, Vec3) {
        let r = self.rotation();
        ((r * self.base.u).normalize(), (r * self.base.v).normalize())
    }

    /// The footprint of the sample on the plane, 10 % larger: four corners (project frame).
    pub fn quad(&self) -> [Vec3; 4] {
        let pivot = self.pivot();
        let (u, v) = self.axes();
        let (mut lo, mut hi) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN));
        let stride = (self.sample.len() / 20_000).max(1);
        for p in self.sample.iter().step_by(stride) {
            let q = Vec2::new(u.dot(*p - pivot), v.dot(*p - pivot));
            lo = lo.min(q);
            hi = hi.max(q);
        }
        if lo.x > hi.x {
            lo = Vec2::splat(-50.0);
            hi = Vec2::splat(50.0);
        }
        let grow = (hi - lo) * 0.05 + Vec2::splat(1.0);
        let (lo, hi) = (lo - grow, hi + grow);
        let at = |a: f32, b: f32| pivot + u * a + v * b;
        [at(lo.x, lo.y), at(hi.x, lo.y), at(hi.x, hi.y), at(lo.x, hi.y)]
    }

    /// The arrow and the tilt rings. The arrow is max(10 mm, 0.15 x the footprint radius) long;
    /// the rings sit at the midpoints of the quad's +u and +v edges.
    pub fn handles(&self) -> HandleGeometry {
        let q = self.quad();
        let pivot = self.pivot();
        let n = self.normal();
        let (u, v) = self.axes();
        let radius = 0.5 * (q[2] - q[0]).length();
        let arrow_mm = (0.15 * radius).max(10.0);
        // Quad corners: 0 (lo, lo), 1 (hi, lo), 2 (hi, hi), 3 (lo, hi).
        let ring_u = pivot + u * u.dot(0.5 * (q[1] + q[2]) - pivot);
        let ring_v = pivot + v * v.dot(0.5 * (q[2] + q[3]) - pivot);
        HandleGeometry { pivot, tip: pivot + n * arrow_mm, arrow_mm, normal: n, ring_u, ring_v, reach_u: (ring_u - pivot).length().max(1.0), reach_v: (ring_v - pivot).length().max(1.0) }
    }

    /// Moves a handle by `along_mm` along the plane's normal: the arrow moves the plane, a ring
    /// raises its edge (the plane turns about the other axis through the pivot).
    pub fn drag_handle(&mut self, handle: Handle, along_mm: f32) {
        let h = self.handles();
        match handle {
            Handle::Offset => self.offset_mm = (self.offset_mm + along_mm).clamp(-OFFSET_LIMIT_MM, OFFSET_LIMIT_MM),
            // Raising the +u edge turns the normal towards -u: a negative turn about v (and the
            // other way round on the flipped side).
            Handle::TiltU => self.tilt_v_deg = (self.tilt_v_deg - self.side() * (along_mm / h.reach_u).atan().to_degrees()).clamp(-TILT_LIMIT_DEG, TILT_LIMIT_DEG),
            Handle::TiltV => self.tilt_u_deg = (self.tilt_u_deg + self.side() * (along_mm / h.reach_v).atan().to_degrees()).clamp(-TILT_LIMIT_DEG, TILT_LIMIT_DEG),
        }
    }

    /// Delete the other side; the plane stays where it is.
    pub fn flip(&mut self) {
        self.flipped = !self.flipped;
        self.offset_mm = -self.offset_mm;
    }

    /// Puts the plane on `plane` (offset and tilt back to 0).
    pub fn place_on(&mut self, origin: Vec3, normal: Vec3, source: PlaneSource) {
        self.base = Basis::new(origin, normal);
        self.offset_mm = 0.0;
        self.tilt_u_deg = 0.0;
        self.tilt_v_deg = 0.0;
        self.flipped = false;
        self.source = source;
    }

    /// The shown points the cut deletes, estimated from the sample: (deleted, shown).
    pub fn estimate(&self, margin: f32) -> (usize, usize) {
        let (n, d) = self.plane();
        let removed = self.sample.par_iter().filter(|p| n.dot(**p) + d < margin).count();
        let scale = self.total as f64 / self.sample.len().max(1) as f64;
        (((removed as f64) * scale).round() as usize, self.total)
    }

    /// The key an exact count is kept under.
    fn key(&self, margin: f32) -> [u32; 5] {
        let (n, d) = self.plane();
        [n.x.to_bits(), n.y.to_bits(), n.z.to_bits(), d.to_bits(), margin.to_bits()]
    }

    /// The exact count when one was made for the plane as it is now.
    pub fn exact(&self, margin: f32) -> Option<(usize, usize)> {
        self.exact.filter(|(k, ..)| *k == self.key(margin)).map(|(_, r, t)| (r, t))
    }

    /// The table this cut leaves (project frame), centred on the sample's footprint.
    pub fn known_table(&self, margin: f32) -> KnownTable {
        let (n, d) = self.plane();
        let plane = SupportPlane { point: -n * d, normal: n };
        let point = footprint_centre(&plane, self.sample.iter().copied());
        KnownTable { plane: SupportPlane { point, normal: n }, margin_mm: margin, centre: point }
    }

    /// Whether the shown passes' own table fits disagree (they stood on different tables).
    pub fn different_tables(&self) -> bool {
        different_tables(&self.per_target, self.base.origin)
    }
}

/// Whether any two of the targets' own table fits differ by more than 3 degrees or 2 mm (at
/// `at`, the footprint centre).
pub fn different_tables(per_target: &[(CleanTarget, Option<SupportPlane>)], at: Vec3) -> bool {
    let fits: Vec<SupportPlane> = per_target.iter().filter_map(|(_, p)| *p).collect();
    fits.iter().enumerate().any(|(i, a)| {
        fits[i + 1..].iter().any(|b| {
            let angle = a.normal.dot(b.normal).abs().clamp(-1.0, 1.0).acos().to_degrees();
            let gap = (a.height_of(at) - b.height_of(at) * a.normal.dot(b.normal).signum()).abs();
            angle > SAME_TABLE_DEG || gap > SAME_TABLE_MM
        })
    })
}

/// Apply's filter: the points with n . p + d >= margin (n towards the kept side).
pub fn keep_above(cloud: &PointCloud, n: Vec3, d: f32, margin: f32) -> PointCloud {
    PointCloud::from_points(cloud.points.iter().filter(|p| n.dot(Vec3::from(p.position)) + d >= margin).copied().collect())
}

/// How many of `points` the cut deletes.
pub fn removed_count(points: &[Point3D], n: Vec3, d: f32, margin: f32) -> usize {
    points.par_iter().filter(|p| n.dot(Vec3::from(p.position)) + d < margin).count()
}

/// The table under `points` (project frame) as the tool starts on it: `find_table` with an up
/// hint of +Z on a stride sample with real normals. `None` when there is none.
pub fn find_start(points: &[Point3D]) -> Option<scancraft_fusion::TableFit> {
    let positions: Vec<Vec3> = points.iter().map(|p| Vec3::from(p.position)).collect();
    let normals: Vec<Vec3> = points.iter().map(|p| Vec3::from(p.normal).normalize_or_zero()).collect();
    find_table(&positions, Some(&normals), &SegmentConfig::default(), Some(Vec3::Z))
}

/// A stride sample of at most `max` of `points`.
fn sample_of(points: impl ExactSizeIterator<Item = Point3D> + Clone, max: usize) -> Vec<Point3D> {
    let stride = (points.len() / max.max(1)).max(1);
    points.step_by(stride).collect()
}

/// The "Finding the table" job: the table under all `targets` together (and under each on its
/// own), the sample for counting and (with `pickable`) the surface for Pick Surface. `grid_z`:
/// where the plane starts without a table.
pub fn start(targets: Vec<(CleanTarget, Arc<PointCloud>)>, grid_z: f32, pickable: bool) -> PlaneStart {
    let total: usize = targets.iter().map(|(_, c)| c.len()).sum();
    let all = || targets.iter().flat_map(|(_, c)| c.points.iter().copied());
    let stride = (total / SAMPLE_POINTS).max(1);
    let picked: Vec<Point3D> = all().step_by(stride).collect();
    let picked = crate::app::with_real_normals(picked);
    let fit = find_start(&picked);
    let per_target = if targets.len() > 1 {
        targets.iter().map(|(t, c)| (*t, find_start(&crate::app::with_real_normals(sample_of(c.points.iter().copied(), SAMPLE_POINTS / targets.len()))).map(|f| f.plane))).collect()
    } else {
        targets.iter().map(|(t, _)| (*t, fit.map(|f| f.plane))).collect()
    };
    let sample: Vec<Vec3> = picked.iter().map(|p| Vec3::from(p.position)).collect();
    let (plane, source) = match fit {
        Some(f) => (f.plane, if f.source == TableSource::Lowest { PlaneSource::Lowest } else { PlaneSource::Table }),
        None => {
            let c = sample.iter().sum::<Vec3>() / sample.len().max(1) as f32;
            (SupportPlane { point: Vec3::new(c.x, c.y, grid_z), normal: Vec3::Z }, PlaneSource::Grid)
        }
    };
    let origin = footprint_centre(&plane, sample.iter().copied());
    let surface_stride = (picked.len() / SURFACE_POINTS).max(1);
    let surface = pickable.then(|| Arc::new(Surface::new(picked.iter().step_by(surface_stride).map(|p| (Vec3::from(p.position), Vec3::from(p.normal).normalize_or_zero())).collect())));
    let pick_stride = (sample.len() / PICK_POINTS).max(1);
    let targets_for_clicks = sample.iter().step_by(pick_stride).copied().collect();
    PlaneStart {
        base: Basis::new(origin, plane.normal),
        source,
        fit_rms_mm: fit.map(|f| f.rms_mm),
        sample: Arc::new(sample),
        total,
        surface,
        targets: Arc::new(targets_for_clicks),
        per_target,
    }
}

/// Moves a screen-space drag onto a direction drawn on screen: `drag` (pixels) projected onto
/// `screen` (the pixels `length` mm of that direction cover). `None` when the direction is
/// shorter than [`MIN_ARROW_PX`] on screen (seen end-on).
pub fn along_screen(drag: Vec2, screen: Vec2, length: f32) -> Option<f32> {
    let l2 = screen.length_squared();
    (l2 >= MIN_ARROW_PX * MIN_ARROW_PX).then(|| drag.dot(screen) / l2 * length)
}

/// A table cut in the project frame, as a pass whose points are placed by `t` (project <- pass)
/// keeps it: in the pass frame.
pub fn table_into_pass(table: &KnownTable, t: &Transform) -> KnownTable {
    let inv = t.inverse();
    let m = inv.to_mat4();
    KnownTable {
        plane: SupportPlane { point: m.transform_point3(table.plane.point), normal: (inv.rotation * table.plane.normal).normalize() },
        margin_mm: table.margin_mm,
        centre: m.transform_point3(table.centre),
    }
}

/// A pass's table cut (pass frame) placed into the project frame by `t`.
pub fn table_into_project(table: &KnownTable, t: &Transform) -> KnownTable {
    let m = t.to_mat4();
    KnownTable {
        plane: SupportPlane { point: m.transform_point3(table.plane.point), normal: (t.rotation * table.plane.normal).normalize() },
        margin_mm: table.margin_mm,
        centre: m.transform_point3(table.centre),
    }
}

/// One target of the cut, as the job reads it.
enum CutInput {
    /// (id, name, surface source, project <- pass).
    Pass(u32, String, PassSource, Transform),
    Merged(PointCloud),
}

/// What the job did to one target.
struct CutOutcome {
    target: CleanTarget,
    name: String,
    before: usize,
    /// The cut surface (own frame) and the cut (own frame), or `None` when nothing was below.
    cut: Option<(PointCloud, KnownTable)>,
    /// The isolated object (own frame) when isolation found one, and whether it was sure.
    isolated: Option<(PointCloud, bool)>,
}

impl ScanCraftApp {
    /// Opens Plane Cut: finds the table under the shown passes in a job ("Finding the table").
    pub(crate) fn start_plane_cut(&mut self) -> bool {
        if self.plane_cut.is_some() {
            return true;
        }
        let targets: Vec<(CleanTarget, Arc<PointCloud>)> = self
            .clean_targets()
            .into_iter()
            .filter_map(|t| match t {
                CleanTarget::Pass(id) => self.passes.iter().find(|p| p.id == id).map(|p| (t, Arc::clone(&p.layer.cloud))),
                CleanTarget::Merged => self.merged.as_ref().map(|m| (t, Arc::clone(&m.layer.cloud))),
            })
            .collect();
        if targets.is_empty() || self.busy.is_some() {
            return false;
        }
        let grid_z = self.data_bbox().map_or(0.0, |b| b.min.z);
        self.spawn_job("Finding the table", move || JobResult::PlaneCutReady(Box::new(start(targets, grid_z, true))));
        true
    }

    /// The job found where the plane starts.
    pub(crate) fn plane_cut_ready(&mut self, start: PlaneStart) {
        if self.tool != Some(Tool::PlaneCut) {
            return;
        }
        let state = PlaneCutState::new(start);
        let message = match state.source {
            PlaneSource::Grid => "No table found: the plane starts at the grid".to_string(),
            PlaneSource::Lowest => "Lowest flat surface found: drag the arrow to move the plane".to_string(),
            _ => "Table found: drag the arrow to move the plane".to_string(),
        };
        let tone = if state.source == PlaneSource::Grid { Tone::Warning } else { Tone::Normal };
        self.plane_cut = Some(state);
        self.refresh_plane_count();
        self.say(tone, message);
    }

    /// Find Table: fits the plane to the table again.
    pub fn plane_find_table(&mut self) {
        if self.busy.is_some() {
            return;
        }
        self.plane_cut = None;
        self.start_plane_cut();
    }

    /// Pick Surface's click: puts the plane on the flat area around `p` (project frame).
    pub fn plane_pick(&mut self, p: Vec3) {
        let Some(state) = self.plane_cut.as_mut() else { return };
        state.picking = false;
        let Some(surface) = state.surface.clone() else { return };
        // A fit counts when it passes the click (the nearest surface is taken otherwise).
        let plane = surface.fit_plane(p, &PICK_FIT).and_then(|f| match f.primitive {
            Primitive::Plane { point, normal } if normal.dot(p - point).abs() <= PICK_REACH_MM => Some((point, normal, f.rms_mm, f.inliers.len())),
            _ => None,
        });
        let Some((point, normal, rms, inliers)) = plane else {
            self.say(Tone::Warning, "No flat spot there: click on the table or another flat area");
            return;
        };
        let Some(state) = self.plane_cut.as_mut() else { return };
        // The normal keeps pointing the way the current plane's does.
        let normal = if normal.dot(state.normal()) < 0.0 { -normal } else { normal };
        let origin = footprint_centre(&SupportPlane { point, normal }, state.sample.iter().copied());
        state.place_on(origin, normal, PlaneSource::Picked);
        self.refresh_plane_count();
        self.say(Tone::Normal, format!("Plane put on the picked surface ({rms:.2} mm RMS, {} points)", thousands(inliers)));
    }

    /// Arrow keys: moves the plane by `mm` along its normal.
    pub fn nudge_plane(&mut self, mm: f32) {
        if let Some(s) = self.plane_cut.as_mut() {
            s.drag_handle(Handle::Offset, mm);
            self.refresh_plane_count();
        }
    }

    /// Counts exactly what the cut deletes of the shown points (after a drag, a nudge, a new
    /// setting): a few ms per million points.
    pub fn refresh_plane_count(&mut self) {
        let margin = self.settings.plane_margin_mm;
        let Some(state) = self.plane_cut.as_ref() else { return };
        if state.exact(margin).is_some() {
            return;
        }
        let (n, d) = state.plane();
        let key = state.key(margin);
        let clouds: Vec<Arc<PointCloud>> = self.clean_targets().into_iter().filter_map(|t| self.target_cloud_arc(t)).collect();
        let total: usize = clouds.iter().map(|c| c.len()).sum();
        let removed: usize = clouds.iter().map(|c| removed_count(&c.points, n, d, margin)).sum();
        if let Some(s) = self.plane_cut.as_mut() {
            s.exact = Some((key, removed, total));
        }
    }

    /// The card's "Deletes" figure: exact once counted, else the sample's estimate. (deleted,
    /// shown, estimated)
    pub fn plane_counts(&self) -> Option<(usize, usize, bool)> {
        let s = self.plane_cut.as_ref()?;
        let margin = self.settings.plane_margin_mm;
        match s.exact(margin).filter(|_| s.drag.is_none()) {
            Some((r, t)) => Some((r, t, false)),
            None => {
                let (r, t) = s.estimate(margin);
                Some((r, t, true))
            }
        }
    }

    /// Why Apply cannot run now (the card's footer), `None` when it can.
    pub fn plane_apply_blocked(&self) -> Option<&'static str> {
        let Some(_) = self.plane_cut.as_ref() else { return Some("Finding the table…") };
        let (removed, total, _) = self.plane_counts()?;
        if removed == 0 {
            Some("Nothing is below the plane: move it up")
        } else if removed >= total {
            Some("Everything is below the plane: move it down or flip it")
        } else {
            None
        }
    }

    /// Apply: the cut as placed, or (no card state: scripts, tests) at the table found in the job.
    pub(crate) fn run_plane_cut(&mut self) {
        let margin = self.settings.plane_margin_mm;
        let isolate = self.settings.plane_isolate;
        let plane = self.plane_cut.as_ref().map(|s| (s.plane(), s.known_table(margin)));
        self.spawn_plane_cut(plane, margin, isolate);
    }

    /// The Plane Cut job on every shown target (`clean_targets`). `plane`: the plane in the
    /// project frame and the table it leaves; `None` finds the table in the job (on all targets
    /// together, as the tool's start does). Then, with `isolate`, Isolate Object on each cut
    /// target.
    fn spawn_plane_cut(&mut self, plane: Option<((Vec3, f32), KnownTable)>, margin: f32, isolate: bool) {
        let targets = self.clean_targets();
        if targets.is_empty() {
            self.say(Tone::Warning, "Nothing shown to clean: show the passes to work on");
            return;
        }
        let inputs: Vec<CutInput> = targets
            .iter()
            .filter_map(|t| match *t {
                CleanTarget::Pass(id) => self.passes.iter().find(|p| p.id == id).map(|p| CutInput::Pass(id, p.name.clone(), p.source(), p.meta.transform)),
                CleanTarget::Merged => self.merged.as_ref().map(|m| CutInput::Merged((*m.layer.cloud).clone())),
            })
            .collect();
        let shown: Vec<Arc<PointCloud>> = targets.iter().filter_map(|t| self.target_cloud_arc(*t)).collect();
        let grid_z = self.data_bbox().map_or(0.0, |b| b.min.z);
        let one = targets.len() == 1;
        self.spawn_undoable("Cutting below the plane", "Plane Cut", move || {
            let ((n, d), table) = match plane {
                Some(p) => p,
                None => {
                    let state = PlaneCutState::new(start(shown.iter().enumerate().map(|(i, c)| (CleanTarget::Pass(i as u32), Arc::clone(c))).collect(), grid_z, false));
                    (state.plane(), state.known_table(margin))
                }
            };
            let outcomes: Vec<Result<CutOutcome, String>> = inputs
                .into_par_iter()
                .map(|input| {
                    let (target, name, own, t) = match input {
                        CutInput::Pass(id, name, source, t) => (CleanTarget::Pass(id), name, source.editable()?, Some(t)),
                        CutInput::Merged(cloud) => (CleanTarget::Merged, "Merged model".to_string(), cloud, None),
                    };
                    let before = own.len();
                    let placed = match &t {
                        Some(t) => PointCloud::from_points(project::place(own.points.clone(), t)),
                        None => own.clone(),
                    };
                    let kept = keep_above(&placed, n, d, margin);
                    if kept.len() == before {
                        return Ok(CutOutcome { target, name, before, cut: None, isolated: None });
                    }
                    let (cut, own_table) = match &t {
                        Some(t) => (PointCloud::from_points(project::place(kept.points, &t.inverse())), table_into_pass(&table, t)),
                        None => (kept, table),
                    };
                    let isolated = isolate.then(|| {
                        let (mask, sure) = isolation::segment_with_margin(&project::fixed_cloud(&cut).points, Some(&own_table));
                        (!mask.fallback && mask.kept < cut.len()).then(|| (PointCloud::from_points(mask.keep(cut.points.iter().copied())), sure >= isolation::UNSURE_MARGIN))
                    });
                    Ok(CutOutcome { target, name, before, cut: Some((cut, own_table)), isolated: isolated.flatten() })
                })
                .collect();
            let mut cut = Vec::new();
            let mut isolated = Vec::new();
            let (mut changed, mut unchanged) = (Vec::new(), Vec::new());
            let (mut before_total, mut after_total, mut kept_total) = (0usize, 0usize, 0usize);
            let mut unsure = false;
            for o in outcomes {
                let o = match o {
                    Ok(o) => o,
                    Err(e) => return JobResult::Failed(e),
                };
                match o.cut {
                    Some((cloud, table)) => {
                        before_total += o.before;
                        after_total += cloud.len();
                        changed.push(o.name);
                        if let Some((object, sure)) = o.isolated {
                            kept_total += object.len();
                            unsure |= !sure;
                            isolated.push((o.target, object));
                        }
                        cut.push((o.target, cloud, table));
                    }
                    None => unchanged.push(o.name),
                }
            }
            if changed.is_empty() {
                return JobResult::NoChange(format!("Nothing is below the plane in {}: move it up", unchanged.join(", ")));
            }
            let mut message = format!(
                "{}: {} points below the plane removed ({} → {})",
                changed.join(", "),
                thousands(before_total - after_total),
                thousands(before_total),
                thousands(after_total)
            );
            if isolate {
                if isolated.is_empty() {
                    message.push_str(" · Isolate Object found no single piece: everything above the plane is kept");
                } else {
                    message.push_str(&format!(" · Isolate Object kept {} points", thousands(kept_total)));
                    if unsure {
                        message.push_str(" · not sure which piece is the part: check it");
                    }
                }
            }
            if !unchanged.is_empty() {
                message.push_str(&format!(" · nothing below the plane in {}", unchanged.join(", ")));
            }
            let choose = (one && isolated.len() == 1).then(|| isolated[0].0);
            JobResult::PlaneCut { cut, isolated, message, choose }
        });
    }

    /// Puts the cut in place: each pass gets its cut surface and remembers the cut (pass frame),
    /// the merged model its cut cloud (and the cut, project frame).
    pub(crate) fn apply_cleaned_with_cut(&mut self, cut: Vec<(CleanTarget, PointCloud, KnownTable)>) {
        let mut passes = Vec::new();
        let mut merged = None;
        let mut tables = Vec::new();
        for (target, cloud, table) in cut {
            match target {
                CleanTarget::Pass(id) => {
                    passes.push((id, cloud));
                    tables.push((id, table));
                }
                CleanTarget::Merged => merged = Some((cloud, table)),
            }
        }
        for (id, table) in tables {
            if let Some(p) = self.passes.iter_mut().find(|p| p.id == id) {
                p.meta.table_cut = Some(table);
            }
        }
        let merged_table = merged.as_ref().map(|(_, t)| *t);
        self.apply_cleaned(passes, merged.map(|(c, _)| c));
        if let (Some(table), Some(m)) = (merged_table, self.merged.as_mut()) {
            m.table_cut = Some(table);
        }
    }

    /// The Plane Cut job's result: the cut as one history step ("Plane Cut", recorded when the
    /// job started), then the isolation as a second one ("Isolate Object").
    pub(crate) fn finish_plane_cut(&mut self, cut: Vec<(CleanTarget, PointCloud, KnownTable)>, isolated: Vec<(CleanTarget, PointCloud)>, message: String, choose: Option<CleanTarget>) {
        let before = self.toast.as_ref().map(|(m, _)| m.clone());
        self.toast = None;
        self.apply_cleaned_with_cut(cut);
        let dropped = self.current_toast().map(str::to_string);
        if !isolated.is_empty() {
            self.record_step("Isolate Object");
            let mut passes = Vec::new();
            let mut merged = None;
            for (target, cloud) in isolated {
                match target {
                    CleanTarget::Pass(id) => passes.push((id, cloud)),
                    CleanTarget::Merged => merged = Some(cloud),
                }
            }
            self.apply_cleaned(passes, merged);
        }
        self.plane_cut = None;
        self.tool = None;
        self.say(Tone::Success, message.clone());
        let toast = match dropped {
            Some(d) if Some(&d) != before.as_ref() => format!("{message} · {d}"),
            _ => message,
        };
        match choose {
            Some(target) => self.show_choice_toast(toast, crate::app::ToastAction::ChooseObject(target)),
            None => self.show_toast(toast),
        }
    }

    /// The toast's Choose Object: undoes the isolation and opens Isolate Object on the cut pass,
    /// so a click picks another piece.
    pub(crate) fn choose_object_after_cut(&mut self, target: CleanTarget) {
        if self.history.undo_label() == Some("Isolate Object") {
            self.undo();
        }
        let shown = self.clean_targets();
        if shown != vec![target] {
            self.say(Tone::Warning, "Show only the cut pass to choose its object");
            return;
        }
        self.open_tool(Tool::IsolateObject);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn state(origin: Vec3, normal: Vec3, sample: Vec<Vec3>) -> PlaneCutState {
        let n = sample.len();
        PlaneCutState::new(PlaneStart {
            base: Basis::new(origin, normal),
            source: PlaneSource::Table,
            fit_rms_mm: None,
            sample: Arc::new(sample),
            total: n,
            surface: None,
            targets: Arc::new(Vec::new()),
            per_target: Vec::new(),
        })
    }

    /// A 100 x 60 grid of points on z = 0 and the same raised by 5 mm.
    fn grid() -> Vec<Vec3> {
        (0..=100).flat_map(|i| (0..=60).flat_map(move |j| [Vec3::new(i as f32 - 50.0, j as f32 - 30.0, 0.0), Vec3::new(i as f32 - 50.0, j as f32 - 30.0, 5.0)])).collect()
    }

    #[test]
    fn the_plane_moves_turns_and_flips() {
        let mut s = state(Vec3::new(0.0, 0.0, 0.0), Vec3::Z, grid());
        let (n, d) = s.plane();
        assert!(n.dot(Vec3::Z) > 0.9999 && d.abs() < 1e-5);
        s.drag_handle(Handle::Offset, 2.0);
        let (n, d) = s.plane();
        assert!((n.dot(Vec3::new(3.0, 4.0, 2.0)) + d).abs() < 1e-4, "the plane is at z = 2");
        // Raising the +u edge by h tilts the plane so that edge is h higher.
        let before = s.handles();
        s.drag_handle(Handle::TiltU, 3.0);
        let (n, d) = s.plane();
        let height = |p: Vec3| (n.dot(p) + d) / n.dot(Vec3::Z);
        let above_ring = before.ring_u + Vec3::Z * 3.0;
        assert!(height(above_ring).abs() < 1e-3, "the +u ring followed the drag: {}", height(above_ring));
        assert!(height(before.pivot).abs() < 1e-4, "the pivot stays");
        s.drag_handle(Handle::TiltV, -2.0);
        let (n, d) = s.plane();
        let height = |p: Vec3| (n.dot(p) + d) / n.dot(Vec3::Z);
        assert!((height(before.ring_v - Vec3::Z * 2.0)).abs() < 0.05, "the +v ring followed: {}", height(before.ring_v - Vec3::Z * 2.0));
        // Flipping keeps the plane and turns the kept side.
        let (n0, d0) = s.plane();
        s.flip();
        let (n1, d1) = s.plane();
        assert!((n0 + n1).length() < 1e-5 && (d0 + d1).abs() < 1e-4, "{n0} {d0} / {n1} {d1}");
        s.flip();
        let (n2, d2) = s.plane();
        assert!((n0 - n2).length() < 1e-5 && (d0 - d2).abs() < 1e-4);
        // Limits.
        s.drag_handle(Handle::Offset, 500.0);
        assert_eq!(s.offset_mm, OFFSET_LIMIT_MM);
    }

    #[test]
    fn plus_offset_deletes_more_on_either_side() {
        let mut s = state(Vec3::ZERO, Vec3::Z, grid());
        let (low, total) = s.estimate(0.5);
        assert_eq!((low, total), (101 * 61, 2 * 101 * 61), "only the lower layer is below 0.5 mm");
        s.drag_handle(Handle::Offset, 6.0);
        assert_eq!(s.estimate(0.5).0, 2 * 101 * 61, "both layers are below");
        let mut f = state(Vec3::new(0.0, 0.0, 2.5), Vec3::Z, grid());
        f.flip();
        assert_eq!(f.estimate(0.0).0, 101 * 61, "flipped: the upper layer goes");
        f.drag_handle(Handle::Offset, 3.0);
        assert_eq!(f.estimate(0.0).0, 2 * 101 * 61, "+ deletes more when flipped too");
    }

    #[test]
    fn the_quad_covers_the_footprint_and_the_handles_sit_on_it() {
        let s = state(Vec3::ZERO, Vec3::Z, grid());
        let q = s.quad();
        let (lo, hi) = (q.iter().copied().reduce(Vec3::min).unwrap(), q.iter().copied().reduce(Vec3::max).unwrap());
        assert!(lo.x <= -52.0 && hi.x >= 52.0 && lo.y <= -31.0 && hi.y >= 31.0, "{lo} {hi}");
        assert!(lo.x > -60.0 && hi.y < 36.0, "about 10 % larger: {lo} {hi}");
        assert!(q.iter().all(|c| c.z.abs() < 1e-4));
        let h = s.handles();
        assert!((h.tip - h.pivot).length() >= 10.0);
        assert!(h.ring_u.z.abs() < 1e-4 && h.ring_v.z.abs() < 1e-4);
        assert!((h.ring_u - h.pivot).dot(h.ring_v - h.pivot).abs() < 1e-3, "the rings are on two perpendicular edges");
    }

    #[test]
    fn screen_drags_map_onto_the_arrow() {
        // The arrow covers 40 px to the right for 10 mm: 20 px right is 5 mm, 20 px up is none.
        assert!((along_screen(Vec2::new(20.0, 0.0), Vec2::new(40.0, 0.0), 10.0).unwrap() - 5.0).abs() < 1e-5);
        assert!(along_screen(Vec2::new(0.0, 20.0), Vec2::new(40.0, 0.0), 10.0).unwrap().abs() < 1e-5);
        assert!(along_screen(Vec2::new(10.0, 0.0), Vec2::new(3.0, 2.0), 10.0).is_none(), "seen end-on");
    }

    #[test]
    fn cuts_move_with_their_pass_and_tables_are_compared() {
        let t = Transform { rotation: Quat::from_rotation_x(0.4), translation: Vec3::new(5.0, -3.0, 20.0), scale: Vec3::ONE };
        let table = KnownTable { plane: SupportPlane { point: Vec3::new(1.0, 2.0, 3.0), normal: Vec3::Z }, margin_mm: 0.5, centre: Vec3::new(4.0, 5.0, 3.0) };
        let back = table_into_project(&table_into_pass(&table, &t), &t);
        assert!((back.plane.point - table.plane.point).length() < 1e-4 && (back.plane.normal - table.plane.normal).length() < 1e-5 && (back.centre - table.centre).length() < 1e-4);
        let a = SupportPlane { point: Vec3::ZERO, normal: Vec3::Z };
        let b = SupportPlane { point: Vec3::new(0.0, 0.0, 1.0), normal: Vec3::Z };
        let c = SupportPlane { point: Vec3::new(0.0, 0.0, 3.0), normal: Vec3::Z };
        let tilted = SupportPlane { point: Vec3::ZERO, normal: Vec3::new(0.1, 0.0, 1.0).normalize() };
        let pair = |x: SupportPlane, y: SupportPlane| vec![(CleanTarget::Pass(1), Some(x)), (CleanTarget::Pass(2), Some(y))];
        assert!(!different_tables(&pair(a, b), Vec3::ZERO), "1 mm apart is the same table");
        assert!(different_tables(&pair(a, c), Vec3::ZERO), "3 mm apart");
        assert!(different_tables(&pair(a, tilted), Vec3::ZERO), "5.7 degrees");
        assert!(!different_tables(&[(CleanTarget::Pass(1), Some(a)), (CleanTarget::Pass(2), None)], Vec3::ZERO));
        // keep_above keeps n . p + d >= margin.
        let cloud = PointCloud::from_points(vec![Point3D::new([0.0, 0.0, 0.4]), Point3D::new([0.0, 0.0, 0.6]), Point3D::new([0.0, 0.0, -1.0])]);
        let kept = keep_above(&cloud, Vec3::Z, 0.0, 0.5);
        assert_eq!(kept.len(), 1);
        assert_eq!(removed_count(&cloud.points, Vec3::Z, 0.0, 0.5), 2);
    }
}
