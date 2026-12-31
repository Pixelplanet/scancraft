//! The Select Points tool in the app: the marks, the view cache a stroke reads, the strokes
//! themselves (some in background jobs), their undo, and Apply. The geometry is in
//! `crate::select`; the red preview and the count come from the shared Clean proposal
//! (`crate::removal`, `Spec::Select`), so what Apply deletes is exactly what the preview shows.
//!
//! Marks are one bit per point of each shown target, in the target's own point order (the order
//! `removal::decide` reads the surface in, the same invariant the other Clean tools rely on).
//! They survive turning the view (the cache is rebuilt, the marks are not) and go when the shown
//! targets change. While the tool is open, Ctrl+Z takes back the last stroke; leaving the tool
//! drops the marks without touching a point.

use std::hash::{Hash, Hasher};
use std::sync::{Arc, mpsc::Receiver};
use std::time::{Duration, Instant};

use glam::Vec3;
use scancraft_core::PointCloud;

use crate::app::{ScanCraftApp, Tone};
use crate::model::{CleanTarget, JobResult, Tool};
use crate::removal::{self, Goes, SelectMarks, Spec};
use crate::select::{self, FrontInput, ScreenMask, StrokeChange, TargetView, View};

/// How a stroke marks points.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MarkMode {
    /// Round, the size set on the card, shown at the pointer; a drag paints dabs along the way.
    Brush,
    /// A free line, closed by itself when the drag ends.
    Lasso,
    /// The rectangle between the drag's start and end.
    Rectangle,
    /// A click marks the connected piece under the cursor (points linked within 1.5 mm, as in
    /// `segment_on_table`; the table itself is not part of a piece).
    Piece,
}

impl MarkMode {
    pub const ALL: [MarkMode; 4] = [MarkMode::Brush, MarkMode::Lasso, MarkMode::Rectangle, MarkMode::Piece];

    pub fn name(self) -> &'static str {
        match self {
            MarkMode::Brush => "Brush",
            MarkMode::Lasso => "Lasso",
            MarkMode::Rectangle => "Rectangle",
            MarkMode::Piece => "Piece",
        }
    }
}

/// The marks of one shown target, in its own point order.
pub struct TargetMarks {
    pub target: CleanTarget,
    pub marks: Arc<Vec<u8>>,
}

/// One mark change to take back while the tool is open.
pub enum Stroke {
    /// The indices a stroke marked or unmarked, per target.
    Changes(Vec<(CleanTarget, StrokeChange)>),
    /// Every mark flipped; taking it back flips them again.
    Invert,
    /// All marks cleared; taking it back restores these.
    Clear(Vec<(CleanTarget, Arc<Vec<u8>>)>),
}

/// A stroke in progress.
pub enum Drag {
    /// Brush: dabs along the drag, accumulated into one undo step.
    Brush { erase: bool, last: [f32; 2], changes: Vec<(CleanTarget, StrokeChange)> },
    /// Lasso: the path so far.
    Lasso { erase: bool, path: Vec<[f32; 2]> },
    /// Rectangle: from, to.
    Rectangle { erase: bool, from: [f32; 2], to: [f32; 2] },
}

/// The camera and targets a view cache was built for.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct CacheKey {
    pub targets: u64,
    pub vp: [u32; 16],
    pub rect: [u32; 4],
    pub point_px: u32,
    pub depth_mm: u32,
}

/// Every shown target's points as one camera sees them (the front test's result).
pub struct ViewCache {
    pub key: CacheKey,
    pub views: Vec<(CleanTarget, Arc<TargetView>)>,
}

impl ViewCache {
    pub fn view(&self, target: CleanTarget) -> Option<&Arc<TargetView>> {
        self.views.iter().find(|(t, _)| *t == target).map(|(_, v)| v)
    }
}

/// The Select Points tool's state while its card is open.
pub struct SelectState {
    pub mode: MarkMode,
    /// Brush radius on screen, points.
    pub brush_px: f32,
    /// Front only (default) or Through.
    pub front_only: bool,
    /// Front only: how deep the front surface is taken, mm.
    pub depth_mm: f32,
    /// What Apply deletes.
    pub goes: Goes,
    /// What Apply does with the marks.
    pub action: crate::removal::SelectAction,
    /// Flatten: the surface to fit.
    pub surface: scancraft_align::repair::FlatSurface,
    /// Smooth: the strength, 1-6.
    pub strength: u32,
    /// Fill: the widest gap to fill, mm.
    pub widest_mm: f32,
    /// One entry per shown target, in the target's own point order.
    pub marks: Vec<TargetMarks>,
    /// Changes with every stroke; the proposal's key hashes it.
    pub marks_version: u64,
    /// The strokes to take back (Ctrl+Z), oldest first.
    pub strokes: Vec<Stroke>,
    /// The shown targets the marks belong to.
    pub targets_key: u64,
    /// The viewport rect (points) the last update used.
    pub rect: [f32; 4],
    /// The cache a stroke reads, and the job building the next one.
    pub cache: Option<Arc<ViewCache>>,
    pub cache_job: Option<(CacheKey, Receiver<Result<Arc<ViewCache>, String>>)>,
    /// The key last asked for and when it last changed (the rebuild waits until the camera rests).
    last_key: CacheKey,
    last_change: Instant,
    /// The stroke in progress, and the background job finishing one.
    pub drag: Option<Drag>,
    pub stroke_job: Option<Receiver<Result<Vec<(CleanTarget, StrokeChange)>, String>>>,
    /// A background job failed; said once in the card.
    pub error: Option<String>,
    /// Filled points (confidence 0) painted teal, kept per shown target so they stay visible
    /// while the tool is open even when no preview shows them (after Apply cleared the marks):
    /// (target, the layer generation and point count it was built for, the layer, or None when
    /// the target has no filled points).
    pub teal: Vec<(CleanTarget, u64, usize, Option<Arc<Vec<scancraft_render::GpuPoint>>>)>,
}

/// How long the camera must rest before the view cache is rebuilt.
const REBUILD_DELAY: Duration = Duration::from_millis(150);
/// The generation flag of a Select Points teal layer (bits 56-62 carry the other layers' flags;
/// 57 is free), so the renderer re-uploads when the teal layer replaces a target's own.
const TEAL_GENERATION_BIT: u64 = 1 << 57;
/// A click picks the piece of the point this close to the cursor (points), the app's pick radius.
const PICK_PX: f32 = 6.0;
/// Points within this height of the target's table are the support, not part of a piece (mm).
const PIECE_MARGIN_MM: f32 = 0.5;
/// The most stroke undo steps kept.
const MAX_STROKES: usize = 64;

/// The next marks version. The proposal's key hashes it instead of the marks themselves, so it
/// must never repeat, not even when the tool is closed and reopened (a fresh `SelectState`
/// counting from 0 would make an old proposal of the same targets and settings count as current,
/// and Apply would delete the old marks).
fn next_marks_version() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

impl SelectState {
    fn new(targets: &[(CleanTarget, usize)], targets_key: u64, key: CacheKey, brush_px: f32) -> Self {
        SelectState {
            mode: MarkMode::Brush,
            brush_px,
            front_only: true,
            depth_mm: select::LAYER_MM,
            goes: Goes::Marked,
            action: crate::removal::SelectAction::Delete,
            surface: scancraft_align::repair::FlatSurface::Auto,
            strength: 3,
            widest_mm: 20.0,
            marks: targets.iter().map(|(t, n)| TargetMarks { target: *t, marks: Arc::new(vec![0; *n]) }).collect(),
            marks_version: next_marks_version(),
            strokes: Vec::new(),
            targets_key,
            rect: [0.0, 0.0, 1.0, 1.0],
            cache: None,
            cache_job: None,
            last_key: key,
            last_change: Instant::now(),
            drag: None,
            stroke_job: None,
            error: None,
            teal: Vec::new(),
        }
    }

    /// The proposal spec the current marks make.
    pub fn spec(&self) -> Spec {
        Spec::Select {
            marks: Arc::new(SelectMarks {
                version: self.marks_version,
                goes: self.goes,
                action: self.action,
                surface: self.surface,
                strength: self.strength,
                widest_mm: self.widest_mm,
                entries: self.marks.iter().map(|m| (m.target, Arc::clone(&m.marks))).collect(),
            }),
        }
    }

    /// How many points are marked (over all targets).
    pub fn marked(&self) -> usize {
        self.marks.iter().map(|m| m.marks.iter().filter(|b| **b != 0).count()).sum()
    }

    fn marks_mut(&mut self, target: CleanTarget) -> Option<&mut Vec<u8>> {
        self.marks.iter_mut().find(|m| m.target == target).map(|m| Arc::make_mut(&mut m.marks))
    }

    fn push_stroke(&mut self, stroke: Stroke) {
        if self.strokes.len() >= MAX_STROKES {
            self.strokes.remove(0);
        }
        self.strokes.push(stroke);
        self.marks_version = next_marks_version();
    }

    /// Applies a finished stroke job's changes to the marks and records them for undo. A job
    /// reports every point it touched (a Piece reports the whole piece), so first each change is
    /// reduced to the indices whose mark really differs; undoing it then restores exactly what
    /// it changed and nothing else — a taken-back Shift+click must not flip the marks a brush
    /// had made before it. When nothing is left, no stroke is recorded.
    fn apply_changes(&mut self, changes: Vec<(CleanTarget, StrokeChange)>) {
        if changes.iter().all(|(_, c)| c.is_empty()) {
            return;
        }
        let reduced: Vec<(CleanTarget, StrokeChange)> = changes
            .into_iter()
            .filter_map(|(target, c)| {
                let marks = self.marks.iter().find(|m| m.target == target).map(|m| m.marks.as_ref())?;
                let marked: Vec<u32> = c.marked.into_iter().filter(|&i| marks[i as usize] == 0).collect();
                let unmarked: Vec<u32> = c.unmarked.into_iter().filter(|&i| marks[i as usize] != 0).collect();
                let change = StrokeChange { marked, unmarked };
                (!change.is_empty()).then_some((target, change))
            })
            .collect();
        if reduced.iter().all(|(_, c)| c.is_empty()) {
            return;
        }
        for (target, change) in &reduced {
            if let Some(marks) = self.marks_mut(*target) {
                for &i in &change.marked {
                    marks[i as usize] = 1;
                }
                for &i in &change.unmarked {
                    marks[i as usize] = 0;
                }
            }
        }
        self.push_stroke(Stroke::Changes(reduced));
    }
}

impl ScanCraftApp {
    /// Opens the tool: the marks start empty, one entry per shown target. The brush size is the
    /// session's (`ScanCraftApp::select_brush_px`), not reset with the tool.
    pub fn start_select(&mut self) {
        let targets = self.clean_targets();
        let lens = self.select_targets();
        let targets_key = self.select_targets_key(&targets, &lens);
        let key = self.select_cache_key(&targets, [0.0; 4]);
        self.select = Some(SelectState::new(&lens, targets_key, key, self.select_brush_px));
    }

    /// The shown targets and their point counts.
    fn select_targets(&self) -> Vec<(CleanTarget, usize)> {
        self.clean_targets().iter().map(|t| (*t, self.target_cloud(*t).map_or(0, |c| c.len()))).collect()
    }

    /// What identifies the shown targets' content: target, layer generation, point count.
    fn select_targets_key(&self, targets: &[CleanTarget], lens: &[(CleanTarget, usize)]) -> u64 {
        let mut h = std::collections::hash_map::DefaultHasher::new();
        for (t, (_, n)) in targets.iter().zip(lens) {
            t.hash(&mut h);
            let generation = match t {
                CleanTarget::Pass(id) => self.passes.iter().find(|p| p.id == *id).map(|p| p.layer.generation),
                CleanTarget::Merged => self.merged.as_ref().map(|m| m.layer.generation),
            };
            (generation, n).hash(&mut h);
        }
        h.finish()
    }

    /// The cache key for the current camera over `rect` (left, top, width, height, points).
    fn select_cache_key(&self, targets: &[CleanTarget], rect: [f32; 4]) -> CacheKey {
        let lens = self.select_targets();
        let vp = self.camera.view_projection().to_cols_array().map(f32::to_bits);
        CacheKey { targets: self.select_targets_key(targets, &lens), vp, rect: rect.map(f32::to_bits), point_px: self.point_size.to_bits(), depth_mm: self.select_depth().to_bits() }
    }

    /// How deep Front only takes the front surface, mm.
    fn select_depth(&self) -> f32 {
        self.select.as_ref().map_or(select::LAYER_MM, |s| s.depth_mm)
    }

    /// The camera as the geometry reads it, over `rect`.
    pub fn select_view(&self, rect: [f32; 4]) -> View {
        View { vp: self.camera.view_projection(), rect, scale: 2.0 * (self.camera.fov_y_rad * 0.5).tan() / rect[3].max(1.0), near: self.camera.z_near, far: self.camera.z_far }
    }

    /// Keeps the teal layers of the shown targets in step with their surfaces: a target whose
    /// points or colours changed gets its filled points (confidence 0) painted teal, so
    /// they stay visible while the tool is open even when no preview shows them (after Apply
    /// cleared the marks). Called every frame from `update_select`; the scan runs only for a
    /// target whose surface changed.
    fn refresh_teal_layers(&mut self, lens: &[(CleanTarget, usize)]) {
        // Collect first: the layers are read here, the state written afterwards.
        let mut wanted: Vec<(CleanTarget, u64, usize, Arc<PointCloud>, Arc<Vec<scancraft_render::GpuPoint>>)> = Vec::new();
        for (t, _) in lens {
            if let Some(l) = self.target_layer(*t) {
                wanted.push((*t, l.drawn_generation(), l.len(), Arc::clone(&l.cloud), Arc::clone(&l.gpu)));
            }
        }
        let Some(s) = self.select.as_mut() else { return };
        s.teal.retain(|(t, ..)| wanted.iter().any(|(w, ..)| w == t));
        for (t, generation, len, cloud, gpu) in wanted {
            if s.teal.iter().any(|(et, eg, el, _)| *et == t && *eg == generation && *el == len) {
                continue;
            }
            let layer = if cloud.points.iter().any(|p| p.confidence == 0.0) {
                // The GPU copy is built from the cloud in its order (a tinted copy too); rebuild
                // it from the cloud only if a layer ever diverges.
                let mut v: Vec<scancraft_render::GpuPoint> = if gpu.len() == cloud.points.len() {
                    gpu.as_ref().clone()
                } else {
                    scancraft_render::gpu_points(&cloud)
                };
                for (p, g) in cloud.points.iter().zip(v.iter_mut()) {
                    if p.confidence == 0.0 {
                        g.color = removal::FILLED_COLOUR;
                    }
                }
                Some(Arc::new(v))
            } else {
                None
            };
            match s.teal.iter_mut().find(|(et, ..)| *et == t) {
                Some(e) => *e = (t, generation, len, layer),
                None => s.teal.push((t, generation, len, layer)),
            }
        }
    }

    /// The layer that draws a shown target's filled points teal while Select Points is open and
    /// no preview covers the target: (generation, points). None when the tool is closed, the
    /// target has no filled points, or its surface changed since the layer was built.
    pub fn select_teal_layer(&self, target: CleanTarget, generation: u64, len: usize) -> Option<(u64, Arc<Vec<scancraft_render::GpuPoint>>)> {
        if self.tool != Some(Tool::SelectPoints) {
            return None;
        }
        let s = self.select.as_ref()?;
        let (_, g, n, layer) = s.teal.iter().find(|(t, ..)| *t == target)?;
        let now = self.target_layer(target).filter(|l| l.generation == generation)?.drawn_generation();
        if *g != now || *n != len {
            return None;
        }
        layer.as_ref().map(|l| (now | TEAL_GENERATION_BIT, Arc::clone(l)))
    }

    /// Keeps the tool's state in step with the camera and the shown targets, and finishes
    /// background work. Called every frame from the viewport with its rect (points).
    pub fn update_select(&mut self, rect: [f32; 4]) {
        if self.tool != Some(Tool::SelectPoints) {
            return;
        }
        let targets = self.clean_targets();
        let lens = self.select_targets();
        self.refresh_teal_layers(&lens);
        let targets_key = self.select_targets_key(&targets, &lens);
        let key = self.select_cache_key(&targets, rect);
        let now = Instant::now();

        // Finish the cache job, if one is running (before taking the state borrow).
        let mut cache_result: Option<(CacheKey, Result<Arc<ViewCache>, String>)> = None;
        let mut cache_job_done = false;
        if let Some(s) = self.select.as_mut() {
            if let Some((job_key, rx)) = &s.cache_job {
                match rx.try_recv() {
                    Ok(r) => {
                        cache_result = Some((*job_key, r));
                        cache_job_done = true;
                    }
                    Err(std::sync::mpsc::TryRecvError::Empty) => {}
                    Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                        cache_result = Some((*job_key, Err("The view could not be updated".to_string())));
                        cache_job_done = true;
                    }
                }
            }
        }
        // Finish a stroke job.
        let mut stroke_result: Option<Result<Vec<(CleanTarget, StrokeChange)>, String>> = None;
        if let Some(s) = self.select.as_mut() {
            if let Some(rx) = &s.stroke_job {
                match rx.try_recv() {
                    Ok(r) => stroke_result = Some(r),
                    Err(std::sync::mpsc::TryRecvError::Empty) => {}
                    Err(std::sync::mpsc::TryRecvError::Disconnected) => stroke_result = Some(Err("The stroke could not be finished".to_string())),
                }
            }
        }

        let Some(s) = self.select.as_mut() else { return };
        s.rect = rect;
        let targets_changed = s.targets_key != targets_key;
        if targets_changed {
            // The shown passes changed: the marks go (the card says so), the cache is rebuilt.
            // A stroke job still running read the old targets' points, so its indices belong to
            // them: drop it rather than apply it to the new marks (it could panic on the length
            // or mark the wrong points — review finding 4).
            s.marks = lens.iter().map(|(t, n)| TargetMarks { target: *t, marks: Arc::new(vec![0; *n]) }).collect();
            s.strokes.clear();
            s.drag = None;
            s.cache = None;
            s.cache_job = None;
            s.stroke_job = None;
            s.targets_key = targets_key;
            s.marks_version = next_marks_version();
        }
        if key != s.last_key {
            s.last_key = key;
            s.last_change = now;
        }
        if cache_job_done {
            s.cache_job = None;
        }
        if let Some((job_key, r)) = cache_result {
            match r {
                Ok(cache) if job_key == key && cache.key == key => s.cache = Some(cache),
                Ok(_) => {} // Superseded by a newer camera; the next job builds it.
                Err(e) => s.error = Some(e),
            }
        }
        if s.stroke_job.is_some() && stroke_result.is_some() {
            s.stroke_job = None;
        }
        // A result read in the same frame the targets changed belongs to the old targets (see
        // above): never apply it to the new marks.
        if let Some(r) = stroke_result.filter(|_| !targets_changed) {
            match r {
                Ok(changes) => s.apply_changes(changes),
                Err(e) => s.error = Some(e),
            }
        }

        // Start the next cache job once the camera has rested.
        let stale = s.cache.as_ref().is_none_or(|c| c.key != key);
        let can_start = stale && s.cache_job.is_none() && now.duration_since(s.last_change) >= REBUILD_DELAY;
        if !can_start {
            return;
        }
        let clouds: Vec<(CleanTarget, Arc<PointCloud>)> = targets.iter().filter_map(|t| self.target_cloud_arc(*t).map(|c| (*t, c))).collect();
        if clouds.is_empty() {
            return;
        }
        let view = self.select_view(rect);
        let point_radius = self.point_size * 0.5;
        let depth = self.select_depth();
        let (tx, rx) = std::sync::mpsc::channel();
        let Some(s) = self.select.as_mut() else { return };
        s.cache_job = Some((key, rx));
        self.rt.spawn_blocking(move || {
            let owned: Vec<(Vec<Vec3>, Vec<Vec3>)> = clouds
                .iter()
                .map(|(_, c)| (c.points.iter().map(|p| Vec3::from(p.position)).collect(), c.points.iter().map(|p| Vec3::from(p.normal)).collect()))
                .collect();
            let inputs: Vec<FrontInput> = owned.iter().map(|(p, n)| FrontInput { points: p, normals: n }).collect();
            let views = select::front_test(&inputs, &view, point_radius, depth);
            let cache = ViewCache { key, views: clouds.iter().zip(views).map(|((t, _), v)| (*t, Arc::new(v))).collect() };
            let _ = tx.send(Ok(Arc::new(cache)));
        });
    }

    /// Why a stroke cannot start now, for the card and the viewport pill.
    pub fn select_waiting_reason(&self) -> Option<&'static str> {
        let s = self.select.as_ref()?;
        if s.stroke_job.is_some() {
            Some("Finishing the last stroke…")
        } else if !self.select_ready() {
            Some("Updating the view…")
        } else {
            None
        }
    }

    /// Whether a stroke can start now: no stroke job runs and the view cache is current for the
    /// camera over the last viewport rect.
    pub fn select_ready(&self) -> bool {
        let Some(s) = self.select.as_ref() else { return false };
        if s.stroke_job.is_some() {
            return false;
        }
        let Some(cache) = &s.cache else { return false };
        let key = self.select_cache_key(&self.clean_targets(), s.rect);
        cache.key == key
    }

    /// Begins a drag stroke at `pos` (viewport points). `erase` takes marks away instead of
    /// adding them. Piece ignores drags (it works on clicks).
    pub fn select_begin_drag(&mut self, pos: [f32; 2], erase: bool) {
        if !self.select_ready() {
            return;
        }
        let mode = self.select.as_ref().map(|s| s.mode);
        let Some(mode) = mode else { return };
        match mode {
            MarkMode::Brush => {
                if let Some(s) = self.select.as_mut() {
                    s.drag = Some(Drag::Brush { erase, last: pos, changes: Vec::new() });
                    s.error = None;
                }
                let first = self.select_dab(pos, erase);
                if let Some(s) = self.select.as_mut() {
                    if let Some(Drag::Brush { changes, .. }) = &mut s.drag {
                        for c in first {
                            merge_change(changes, c);
                        }
                    }
                }
            }
            MarkMode::Lasso => {
                if let Some(s) = self.select.as_mut() {
                    s.drag = Some(Drag::Lasso { erase, path: vec![pos] });
                    s.error = None;
                }
            }
            MarkMode::Rectangle => {
                if let Some(s) = self.select.as_mut() {
                    s.drag = Some(Drag::Rectangle { erase, from: pos, to: pos });
                    s.error = None;
                }
            }
            MarkMode::Piece => {}
        }
    }

    /// Continues the drag at `pos`.
    pub fn select_drag_to(&mut self, pos: [f32; 2]) {
        // The camera moved under the drag (the wheel zooms): end the stroke rather than mark
        // with a stale view.
        if !self.select_ready() {
            self.select_end_drag();
            return;
        }
        // Take the drag out to avoid borrowing the state across the dab calls.
        let taken = self.select.as_mut().and_then(|s| s.drag.take());
        let Some(drag) = taken else { return };
        match drag {
            Drag::Brush { erase, last, changes } => {
                let brush_px = self.select.as_ref().map_or(20.0, |s| s.brush_px);
                let dist = ((pos[0] - last[0]).powi(2) + (pos[1] - last[1]).powi(2)).sqrt();
                let steps = (dist / (brush_px * 0.5).max(1.0)).ceil().max(1.0) as usize;
                let mut changes = changes;
                for k in 1..=steps {
                    let t = k as f32 / steps as f32;
                    let at = [last[0] + (pos[0] - last[0]) * t, last[1] + (pos[1] - last[1]) * t];
                    for c in self.select_dab(at, erase) {
                        merge_change(&mut changes, c);
                    }
                }
                if let Some(s) = self.select.as_mut() {
                    s.drag = Some(Drag::Brush { erase, last: pos, changes });
                }
            }
            Drag::Lasso { erase, mut path } => {
                path.push(pos);
                if let Some(s) = self.select.as_mut() {
                    s.drag = Some(Drag::Lasso { erase, path });
                }
            }
            Drag::Rectangle { erase, from, .. } => {
                if let Some(s) = self.select.as_mut() {
                    s.drag = Some(Drag::Rectangle { erase, from, to: pos });
                }
            }
        }
    }

    /// One brush dab at `pos` (viewport points); returns the changes per target touched.
    fn select_dab(&mut self, pos: [f32; 2], erase: bool) -> Vec<(CleanTarget, StrokeChange)> {
        let (cache, front_only, brush_px) = {
            let Some(s) = self.select.as_ref() else { return Vec::new() };
            let Some(cache) = s.cache.clone() else { return Vec::new() };
            (cache, s.front_only, s.brush_px)
        };
        let mut out: Vec<(CleanTarget, StrokeChange)> = Vec::new();
        if let Some(s) = self.select.as_mut() {
            for m in &mut s.marks {
                let Some(tv) = cache.view(m.target) else { continue };
                let marks = Arc::make_mut(&mut m.marks);
                let change = select::apply_circle(tv, pos[0], pos[1], brush_px, marks, front_only, !erase);
                if !change.is_empty() {
                    out.push((m.target, change));
                }
            }
            if !out.is_empty() {
                s.marks_version = next_marks_version();
            }
        }
        out
    }

    /// Ends the drag: Brush records one undo step; Lasso and Rectangle run as a background job.
    pub fn select_end_drag(&mut self) {
        let taken = self.select.as_mut().and_then(|s| s.drag.take());
        let Some(drag) = taken else { return };
        match drag {
            Drag::Brush { changes, .. } => {
                if let Some(s) = self.select.as_mut() {
                    if !changes.is_empty() {
                        s.push_stroke(Stroke::Changes(changes));
                    }
                }
            }
            Drag::Lasso { erase, path } => {
                if path.len() >= 3 {
                    self.select_mask_job(&path, erase, true);
                }
            }
            Drag::Rectangle { erase, from, to } => {
                if (to[0] - from[0]).abs() >= 2.0 || (to[1] - from[1]).abs() >= 2.0 {
                    self.select_rect_job(from, to, erase);
                }
            }
        }
    }

    /// Runs a lasso stroke (the path, closed by itself) as a background job.
    fn select_mask_job(&mut self, path: &[[f32; 2]], erase: bool, polygon: bool) {
        let rect = self.select.as_ref().map_or([0.0, 0.0, 1.0, 1.0], |s| s.rect);
        let view = self.select_view(rect);
        let mut mask = ScreenMask::new(&view);
        if polygon {
            mask.polygon(path);
        } else {
            let (from, to) = (path[0], path[2]);
            mask.rectangle(from[0], from[1], to[0], to[1]);
        }
        if !mask.any() {
            return;
        }
        self.select_mask_job_with(mask, erase);
    }

    /// Runs a rectangle stroke as a background job.
    fn select_rect_job(&mut self, from: [f32; 2], to: [f32; 2], erase: bool) {
        let rect = self.select.as_ref().map_or([0.0, 0.0, 1.0, 1.0], |s| s.rect);
        let view = self.select_view(rect);
        let mut mask = ScreenMask::new(&view);
        mask.rectangle(from[0], from[1], to[0], to[1]);
        if !mask.any() {
            return;
        }
        self.select_mask_job_with(mask, erase);
    }

    /// Runs a mask stroke as a background job over snapshots of the marks.
    fn select_mask_job_with(&mut self, mask: ScreenMask, erase: bool) {
        let Some(s) = self.select.as_mut() else { return };
        if s.stroke_job.is_some() {
            return;
        }
        let Some(cache) = s.cache.clone() else { return };
        let front_only = s.front_only;
        let snapshots: Vec<(CleanTarget, Arc<TargetView>, Vec<u8>)> =
            s.marks.iter().filter_map(|m| cache.view(m.target).map(|tv| (m.target, Arc::clone(tv), (*m.marks).clone()))).collect();
        let (tx, rx) = std::sync::mpsc::channel();
        s.stroke_job = Some(rx);
        s.error = None;
        self.rt.spawn_blocking(move || {
            let mut changes = Vec::new();
            for (target, tv, mut marks) in snapshots {
                let change = select::apply_mask(&tv, &mask, &mut marks, front_only, !erase);
                if !change.is_empty() {
                    changes.push((target, change));
                }
            }
            let _ = tx.send(Ok(changes));
        });
    }

    /// A click without a drag: Brush dabs once, Piece marks the connected piece under the cursor.
    pub fn select_click(&mut self, pos: [f32; 2], erase: bool) {
        let mode = self.select.as_ref().map(|s| s.mode);
        match mode {
            Some(MarkMode::Brush) => {
                self.select_begin_drag(pos, erase);
                self.select_end_drag();
            }
            Some(MarkMode::Piece) => self.select_piece(pos, erase),
            _ => {}
        }
    }

    /// Piece: marks the connected piece of the point nearest the click (front-most within the
    /// pick radius), links within 1.5 mm, the table itself excluded. Runs as a background job.
    fn select_piece(&mut self, pos: [f32; 2], erase: bool) {
        if !self.select_ready() {
            return;
        }
        let (cache, front_only) = {
            let Some(s) = self.select.as_ref() else { return };
            (s.cache.clone(), s.front_only)
        };
        let Some(cache) = cache else { return };
        // The seed: the front-most markable point within the pick radius, over all targets.
        let mut seed: Option<(CleanTarget, usize, f32)> = None;
        for (target, tv) in &cache.views {
            if let Some((i, depth)) = select::nearest_markable(tv, pos[0], pos[1], PICK_PX, front_only) {
                if seed.is_none_or(|(_, _, d)| depth < d) {
                    seed = Some((*target, i, depth));
                }
            }
        }
        let Some((target, index, _)) = seed else {
            self.say(Tone::Warning, "No point under the cursor");
            return;
        };
        let Some(cloud) = self.target_cloud_arc(target) else { return };
        let (tx, rx) = std::sync::mpsc::channel();
        let Some(s) = self.select.as_mut() else { return };
        if s.stroke_job.is_some() {
            return;
        }
        s.stroke_job = Some(rx);
        s.error = None;
        self.rt.spawn_blocking(move || {
            let positions: Vec<Vec3> = cloud.points.iter().map(|p| Vec3::from(p.position)).collect();
            let normals: Vec<Vec3> = cloud.points.iter().map(|p| Vec3::from(p.normal)).collect();
            // The piece is among the points above the target's table (as in segment_on_table);
            // with no table found, all points are candidates.
            let table = scancraft_fusion::find_table(&positions, Some(&normals), &scancraft_fusion::SegmentConfig::default(), Some(Vec3::Z));
            let member: Vec<bool> = match &table {
                Some(t) => positions.iter().map(|p| t.plane.height_of(*p) >= PIECE_MARGIN_MM).collect(),
                None => vec![true; positions.len()],
            };
            if !member[index] {
                let _ = tx.send(Err("Click a point above the table".to_string()));
                return;
            }
            let grid = select::NeighbourGrid::new(&positions, select::LINK_MM);
            let piece = select::connected_piece(&positions, &member, index, select::LINK_MM, &grid);
            let change = StrokeChange { marked: if erase { Vec::new() } else { piece.clone() }, unmarked: if erase { piece } else { Vec::new() } };
            let _ = tx.send(Ok(vec![(target, change)]));
        });
    }

    /// Grow: every unmarked point within 1.5 mm of a marked one becomes marked (background job).
    pub fn select_grow(&mut self) {
        self.select_grow_shrink(true);
    }

    /// Shrink: every marked point with an unmarked point within 1.5 mm becomes unmarked (job).
    pub fn select_shrink(&mut self) {
        self.select_grow_shrink(false);
    }

    fn select_grow_shrink(&mut self, grow: bool) {
        // Collect what the job needs first, so the borrow of self.select ends before the clouds
        // are fetched and the job is registered.
        let prep: Vec<(CleanTarget, Vec<u8>)> = {
            let Some(s) = self.select.as_mut() else { return };
            if s.stroke_job.is_some() {
                return;
            }
            if s.marked() == 0 {
                s.error = Some("No points marked".to_string());
                return;
            }
            s.error = None;
            s.marks.iter().map(|m| (m.target, (*m.marks).clone())).collect()
        };
        let clouds: Vec<(CleanTarget, Arc<PointCloud>, Vec<u8>)> =
            prep.into_iter().filter_map(|(t, bits)| self.target_cloud_arc(t).map(|c| (t, c, bits))).collect();
        let (tx, rx) = std::sync::mpsc::channel();
        if let Some(s) = self.select.as_mut() {
            s.stroke_job = Some(rx);
        }
        self.rt.spawn_blocking(move || {
            let mut changes = Vec::new();
            for (target, cloud, mut marks) in clouds {
                let positions: Vec<Vec3> = cloud.points.iter().map(|p| Vec3::from(p.position)).collect();
                let grid = select::NeighbourGrid::new(&positions, select::LINK_MM);
                let changed = if grow {
                    StrokeChange { marked: select::grow_marks(&positions, &mut marks, select::LINK_MM, &grid), unmarked: Vec::new() }
                } else {
                    StrokeChange { marked: Vec::new(), unmarked: select::shrink_marks(&positions, &mut marks, select::LINK_MM, &grid) }
                };
                if !changed.is_empty() {
                    changes.push((target, changed));
                }
            }
            let _ = tx.send(Ok(changes));
        });
    }

    /// Invert: every mark flips, per target.
    pub fn select_invert(&mut self) {
        let Some(s) = self.select.as_mut() else { return };
        for m in &mut s.marks {
            for b in Arc::make_mut(&mut m.marks).iter_mut() {
                *b = (*b == 0) as u8;
            }
        }
        s.push_stroke(Stroke::Invert);
    }

    /// Clear: all marks go (one undo step restores them).
    pub fn select_clear(&mut self) {
        let Some(s) = self.select.as_mut() else { return };
        if s.marked() == 0 {
            return;
        }
        let previous: Vec<(CleanTarget, Arc<Vec<u8>>)> = s.marks.iter().map(|m| (m.target, Arc::clone(&m.marks))).collect();
        for m in &mut s.marks {
            for b in Arc::make_mut(&mut m.marks).iter_mut() {
                *b = 0;
            }
        }
        s.push_stroke(Stroke::Clear(previous));
    }

    /// Takes back the last stroke. Returns false when there is none (Undo works as before then).
    pub fn select_undo_stroke(&mut self) -> bool {
        let Some(s) = self.select.as_mut() else { return false };
        let Some(stroke) = s.strokes.pop() else { return false };
        match stroke {
            Stroke::Changes(changes) => {
                for (target, change) in &changes {
                    if let Some(marks) = s.marks_mut(*target) {
                        for &i in &change.marked {
                            marks[i as usize] = 0;
                        }
                        for &i in &change.unmarked {
                            marks[i as usize] = 1;
                        }
                    }
                }
            }
            Stroke::Invert => {
                for m in &mut s.marks {
                    for b in Arc::make_mut(&mut m.marks).iter_mut() {
                        *b = (*b == 0) as u8;
                    }
                }
            }
            Stroke::Clear(previous) => {
                for (target, marks) in previous {
                    if let Some(m) = s.marks.iter_mut().find(|m| m.target == target) {
                        m.marks = marks;
                    }
                }
            }
        }
        s.marks_version = next_marks_version();
        true
    }

    /// Ctrl+Z while the tool is open takes back the last stroke; otherwise Undo works as before.
    /// While a stroke job runs or a drag is in progress the marks are in flight: Ctrl+Z does
    /// nothing then, rather than undoing a project step under the running stroke (review
    /// finding 5).
    pub fn undo_or_stroke(&mut self) {
        if self.tool == Some(Tool::SelectPoints) {
            if let Some(s) = self.select.as_ref() {
                if s.stroke_job.is_some() || s.drag.is_some() {
                    return;
                }
                if !s.strokes.is_empty() {
                    self.select_undo_stroke();
                    return;
                }
            }
        }
        self.undo();
    }

    /// Whether Undo (the app bar's button, Ctrl+Z) would take back a Select Points stroke now.
    pub fn stroke_to_undo(&self) -> bool {
        self.tool == Some(Tool::SelectPoints) && self.select.as_ref().is_some_and(|s| !s.strokes.is_empty())
    }

    /// Whether a drag stroke is in progress (the viewport keeps sending it moves).
    pub fn select_dragging(&self) -> bool {
        self.select.as_ref().is_some_and(|s| s.drag.is_some())
    }

    /// The lasso path or rectangle of the drag in progress, for the viewport to draw.
    pub fn select_drag_shape(&self) -> Option<(MarkMode, Vec<[f32; 2]>)> {
        let s = self.select.as_ref()?;
        match &s.drag {
            Some(Drag::Lasso { path, .. }) => Some((MarkMode::Lasso, path.clone())),
            Some(Drag::Rectangle { from, to, .. }) => Some((MarkMode::Rectangle, vec![*from, *to])),
            _ => None,
        }
    }

    /// Sets the brush size (points) in the tool and in the session's memory of it.
    pub fn set_select_brush_px(&mut self, px: f32) {
        self.select_brush_px = px.clamp(4.0, 100.0);
        if let Some(s) = self.select.as_mut() {
            s.brush_px = self.select_brush_px;
        }
    }

    /// After a successful Apply: the tool stays open with an empty selection (the brief), the
    /// marks rebuilt for the surfaces as they are now. "What goes" returns to The marked points:
    /// with Everything else and no marks the next preview would paint every point red.
    pub fn select_applied(&mut self) {
        let targets = self.clean_targets();
        let lens = self.select_targets();
        let targets_key = self.select_targets_key(&targets, &lens);
        let key = self.select_cache_key(&targets, [0.0; 4]);
        let Some(s) = self.select.as_mut() else { return };
        s.marks = lens.iter().map(|(t, n)| TargetMarks { target: *t, marks: Arc::new(vec![0; *n]) }).collect();
        s.strokes.clear();
        s.drag = None;
        s.cache = None;
        s.cache_job = None;
        s.stroke_job = None;
        s.targets_key = targets_key;
        s.last_key = key;
        s.goes = Goes::Marked;
        s.marks_version = next_marks_version();
    }

    /// Apply: deletes what the preview shows, as one undo step. Refused when a target would be
    /// left with no points. Only "Everything else" sets the passes' object (`PassMeta::object_set`).
    pub fn apply_select(&mut self) {
        if self.busy.is_some() {
            return;
        }
        let Some(spec) = self.tool_spec(Tool::SelectPoints) else { return };
        if self.clean_targets().is_empty() {
            self.say(Tone::Warning, "Nothing shown to clean: show the passes to work on");
            return;
        }
        let (goes, action) = match &spec {
            Spec::Select { marks } => (marks.goes, marks.action),
            _ => return,
        };
        let current = self.current_proposal(&spec);
        let inputs = if current.is_some() { Vec::new() } else { self.proposal_inputs(&spec) };
        let (label, undo_label, _) = spec.labels();
        self.spawn_undoable(label, undo_label, move || {
            let proposal = match current {
                Some(p) => p,
                None => match removal::compute(spec, inputs) {
                    Ok(p) => Arc::new(p),
                    Err(e) => return JobResult::Failed(e),
                },
            };
            for part in &proposal.parts {
                if part.changes() && part.after() == 0 {
                    return JobResult::NoChange(format!("Nothing would be left in {}: mark the points to keep, or set What goes to The marked points", part.name));
                }
            }
            match removal::apply_result_for(&proposal, None) {
                Ok((passes, merged, message)) => JobResult::Cleaned {
                    passes,
                    merged,
                    message,
                    decides_object: action == crate::removal::SelectAction::Delete && goes == Goes::EverythingElse,
                },
                Err(why) => JobResult::NoChange(why),
            }
        });
    }
}

/// Merges one target's change into a drag's accumulated changes.
fn merge_change(acc: &mut Vec<(CleanTarget, StrokeChange)>, (target, change): (CleanTarget, StrokeChange)) {
    match acc.iter_mut().find(|(t, _)| *t == target) {
        Some((_, c)) => {
            c.marked.extend(change.marked);
            c.unmarked.extend(change.unmarked);
        }
        None => acc.push((target, change)),
    }
}

#[cfg(test)]
impl ScanCraftApp {
    /// Runs `update_select` until the view cache is current for `rect` (tests).
    pub fn wait_for_select_cache(&mut self, rect: [f32; 4], limit: Duration) -> bool {
        let t0 = Instant::now();
        loop {
            self.update_select(rect);
            if self.select_ready() {
                return true;
            }
            if t0.elapsed() > limit {
                return false;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    /// Runs `update_select` until no stroke job runs (tests).
    pub fn wait_for_select_stroke(&mut self, rect: [f32; 4], limit: Duration) -> bool {
        let t0 = Instant::now();
        loop {
            self.update_select(rect);
            if self.select.as_ref().is_some_and(|s| s.stroke_job.is_none()) {
                return true;
            }
            if t0.elapsed() > limit {
                return false;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
    }
}
