//! The Select Points tool's geometry: what a stroke marks, the front test, connected pieces,
//! grow and shrink. No egui in this module: the camera is a [`View`] (a projection and the
//! viewport), strokes are screen shapes on the view's cell grid, and every function here is
//! tested against the synthetic scenes in `select_tests.rs`.
//!
//! The front test ("Front only"): a point counts when nothing shown lies clearly in front of it
//! in the picture. Every shown point is splatted into one depth buffer over the viewport, each
//! with a disc whose radius follows its own spacing on screen, so the back side cannot shine
//! through the gaps between the front points, also zoomed in far; a point just outside the
//! viewport splats too when its disc reaches in. The buffer keeps the closest point per cell. A
//! point counts when that one is itself, or no more than [`FRONT_BASE_MM`] closer, or part of the
//! same surface: facing the same way and within the set depth ([`LAYER_MM`]) of its plane, or of
//! what is shown around it (the closest point of a real scan is often a loose speck facing
//! anywhere). That last rule keeps a slanted surface from hiding itself, and takes a real surface,
//! which is a layer of points and not a skin, through its depth. Hidden passes are never inputs, so they neither
//! count nor hide anything.

use glam::{Mat4, Vec3, Vec4};
use rayon::prelude::*;

/// One depth-buffer and mask cell, in screen points.
pub const CELL_PX: f32 = 2.0;
/// "Clearly in front": this much closer (mm) to the eye than the point itself.
pub const FRONT_BASE_MM: f32 = 0.3;
/// A splat disc is at least this many points in radius.
pub const R_MIN_PX: f32 = 1.5;
/// ... and at most this many. Zoomed far in the radius grows without bound in points (the world
/// radius stays 0.75 x the spacing), and the points on screen fall as the square of the radius,
/// so the splat cost stays bounded; the cap only guards a pathological spacing estimate.
pub const R_MAX_PX: f32 = 1024.0;
/// A point's spacing for its disc radius is capped at this multiple of its target's median, so
/// one loose point does not splat a huge disc.
pub const SPACING_CAP: f32 = 8.0;
/// How deep Front only takes the front surface (mm), unless the user sets another depth: a point
/// this far under the surface in front of it still belongs to that surface when it faces the same
/// way. A real pass is a few points deep (a handheld Hybrid HD scan: half its points lie 0.6-3 mm
/// under the skin), so a stroke that took only the skin left most of the surface standing.
pub const LAYER_MM: f32 = 3.0;
/// The depths the user can set.
pub const LAYER_RANGE_MM: std::ops::RangeInclusive<f32> = FRONT_BASE_MM..=10.0;
/// "Faces the same way": the cosine between a point's normal and the surface's in front of it (60
/// degrees). The far side of a thin wall and the sides of a box do not.
const LAYER_FACING: f32 = 0.5;
/// Neighbours whose normals are averaged may differ more (70 degrees: both are noisy), but the next
/// face past an edge is not one of them.
const SAME_FACE: f32 = 0.35;
/// A surface seen this close to edge-on has no layer under it (the cosine to the view ray, 80
/// degrees from face-on).
const EDGE_ON: f32 = 0.17;
/// How far around a point its surface is looked for: 5 x 5 places this many disc radii apart, so
/// that one loose speck in front does not fill them all.
const AROUND: f32 = 1.5;
/// The share of those places that must show a surface facing as the point does.
const AROUND_SHARE: f32 = 0.35;
/// What covers the point itself lies no more than this (mm) over the layer: a wall or a pin in front of
/// the point is higher (the surface beside it lies in the hidden one's plane, too).
const OVER_LAYER: f32 = 1.5;
/// A point is a loose speck at this many times the usual spacing of its scan. One may cover the layer at
/// any height, and it covers much of it: its disc is large.
const LOOSE: f32 = 2.0;

/// Points are linked within this distance for Piece, Grow and Shrink (`segment_on_table`'s link).
pub const LINK_MM: f32 = 1.5;

/// The camera as the geometry sees it.
#[derive(Clone, Copy, Debug)]
pub struct View {
    /// World -> clip (the camera's view_projection).
    pub vp: Mat4,
    /// The viewport in points: left, top, width, height.
    pub rect: [f32; 4],
    /// World mm per screen point, per mm of view depth: mm_per_px(d) = d * scale.
    pub scale: f32,
    /// The camera's near plane, mm: what it draws begins here.
    pub near: f32,
    /// The camera's far plane, mm: what it draws ends here.
    pub far: f32,
}

impl View {
    /// Screen position (points, absolute) and view depth (mm) of `p`; `None` behind the camera
    /// or outside the camera's near and far planes: the camera draws none of those, so they are
    /// neither markable nor occluders. Points outside the viewport still project (a splat may
    /// reach in).
    pub fn project(&self, p: Vec3) -> Option<(f32, f32, f32)> {
        let c = self.vp * p.extend(1.0);
        if c.w <= 1e-3 || c.w < self.near || c.w > self.far {
            return None;
        }
        let n = c.truncate() / c.w;
        Some((
            self.rect[0] + (n.x + 1.0) * 0.5 * self.rect[2],
            self.rect[1] + (1.0 - n.y) * 0.5 * self.rect[3],
            c.w,
        ))
    }

    /// Where the camera stands: what every view ray passes through.
    fn eye(&self) -> Vec3 {
        let e = self.vp.inverse() * Vec4::Z;
        e.truncate() / e.w
    }

    /// Whether the screen position is inside the viewport.
    pub fn inside(&self, x: f32, y: f32) -> bool {
        x >= self.rect[0] && x < self.rect[0] + self.rect[2] && y >= self.rect[1] && y < self.rect[1] + self.rect[3]
    }

    /// World mm per screen point at view depth `d`.
    pub fn mm_per_px(&self, d: f32) -> f32 {
        (d * self.scale).max(1e-6)
    }

    /// The cell grid over the viewport: (columns, rows).
    pub fn grid(&self) -> (usize, usize) {
        ((self.rect[2] / CELL_PX).ceil().max(1.0) as usize, (self.rect[3] / CELL_PX).ceil().max(1.0) as usize)
    }
}

/// The thread count the parallel loops use.
fn threads() -> usize {
    std::thread::available_parallelism().map(|t| t.get()).unwrap_or(1).clamp(1, 8)
}

/// Runs `f(index, item)` over `items` on several threads, each thread writing its own slice.
fn par_each<T: Send>(items: &mut [T], f: impl Fn(usize, &mut T) + Sync) {
    let n = items.len();
    let threads = threads();
    if n == 0 {
        return;
    }
    if threads == 1 || n < 1024 {
        for (i, item) in items.iter_mut().enumerate() {
            f(i, item);
        }
        return;
    }
    let chunk = n.div_ceil(threads);
    std::thread::scope(|s| {
        for (t, part) in items.chunks_mut(chunk).enumerate() {
            let f = &f;
            let offset = t * chunk;
            s.spawn(move || {
                for (k, item) in part.iter_mut().enumerate() {
                    f(offset + k, item);
                }
            });
        }
    });
}

/// A uniform grid over `points` for neighbour queries. Queries always check the exact distance,
/// so a cell larger than the query radius only costs candidates, never correctness.
pub struct NeighbourGrid {
    cell: f32,
    origin: Vec3,
    dims: [usize; 3],
    head: Vec<u32>,
    next: Vec<u32>,
}

impl NeighbourGrid {
    /// A grid over `points` with cells of `cell` mm (grown until the grid fits in memory).
    pub fn new(points: &[Vec3], cell: f32) -> Self {
        let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for p in points {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        if !lo.is_finite() {
            lo = Vec3::ZERO;
            hi = Vec3::ZERO;
        }
        let mut cell = cell.max(1e-3);
        let dims = loop {
            let d = [
                ((hi.x - lo.x) / cell).floor() as usize + 1,
                ((hi.y - lo.y) / cell).floor() as usize + 1,
                ((hi.z - lo.z) / cell).floor() as usize + 1,
            ];
            let total = d[0].saturating_mul(d[1]).saturating_mul(d[2]);
            if total <= 1 << 24 || cell > 1e6 {
                break d;
            }
            cell *= 2.0;
        };
        let total = dims[0] * dims[1] * dims[2];
        let mut head = vec![u32::MAX; total];
        let mut next = vec![u32::MAX; points.len()];
        for (i, p) in points.iter().enumerate() {
            let k = Self::flat(&dims, Self::cell_of(lo, cell, *p));
            next[i] = head[k];
            head[k] = i as u32;
        }
        NeighbourGrid { cell, origin: lo, dims, head, next }
    }

    /// The grid's cell size (mm).
    pub fn cell(&self) -> f32 {
        self.cell
    }

    fn cell_of(origin: Vec3, cell: f32, p: Vec3) -> [usize; 3] {
        [
            ((p.x - origin.x) / cell).floor().max(0.0) as usize,
            ((p.y - origin.y) / cell).floor().max(0.0) as usize,
            ((p.z - origin.z) / cell).floor().max(0.0) as usize,
        ]
    }

    fn flat(dims: &[usize; 3], c: [usize; 3]) -> usize {
        let c = [c[0].min(dims[0] - 1), c[1].min(dims[1] - 1), c[2].min(dims[2] - 1)];
        (c[2] * dims[1] + c[1]) * dims[0] + c[0]
    }

    /// Every point within `r` mm of `p` (exact distance checked), via `f`.
    pub fn for_each_within(&self, points: &[Vec3], p: Vec3, r: f32, mut f: impl FnMut(usize)) {
        let reach = (r / self.cell).ceil() as isize;
        let c = Self::cell_of(self.origin, self.cell, p);
        let r2 = r * r;
        for dz in -reach..=reach {
            let z = c[2] as isize + dz;
            if z < 0 || z >= self.dims[2] as isize {
                continue;
            }
            for dy in -reach..=reach {
                let y = c[1] as isize + dy;
                if y < 0 || y >= self.dims[1] as isize {
                    continue;
                }
                for dx in -reach..=reach {
                    let x = c[0] as isize + dx;
                    if x < 0 || x >= self.dims[0] as isize {
                        continue;
                    }
                    let mut k = self.head[(z as usize * self.dims[1] + y as usize) * self.dims[0] + x as usize];
                    while k != u32::MAX {
                        let i = k as usize;
                        if points[i].distance_squared(p) <= r2 {
                            f(i);
                        }
                        k = self.next[i];
                    }
                }
            }
        }
    }

    /// The nearest point within `r` mm of `p`, excluding index `skip`: (distance, index).
    pub fn nearest_other(&self, points: &[Vec3], p: Vec3, r: f32, skip: usize) -> Option<(f32, usize)> {
        let mut best: Option<(f32, usize)> = None;
        self.for_each_within(points, p, r, |i| {
            if i == skip {
                return;
            }
            let d = points[i].distance(p);
            if best.is_none_or(|(b, _)| d < b) {
                best = Some((d, i));
            }
        });
        best
    }
}

/// The target's typical point spacing (mm), estimated on a stride sample and corrected for the
/// thinning (a sample `stride` times thinner spaces points about cbrt(stride) times wider).
fn estimate_spacing(points: &[Vec3]) -> f32 {
    let n = points.len();
    if n < 2 {
        return 1.0;
    }
    let stride = (n / 4096).max(1);
    let sample: Vec<Vec3> = points.iter().step_by(stride).copied().collect();
    let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
    for p in &sample {
        lo = lo.min(*p);
        hi = hi.max(*p);
    }
    let diag = (hi - lo).length().max(1e-3);
    let grid = NeighbourGrid::new(&sample, (diag / 16.0).max(1e-3));
    let reach = diag / 8.0;
    let mut ds: Vec<f32> = (0..sample.len()).filter_map(|i| grid.nearest_other(&sample, sample[i], reach, i).map(|(d, _)| d)).collect();
    if ds.is_empty() {
        return (diag / 16.0).max(0.05);
    }
    ds.sort_by(f32::total_cmp);
    ds[ds.len() / 2] / (stride as f32).cbrt().max(1.0)
}

/// A point's local spacing (mm): the exact nearest-neighbour distance, searched first within one
/// cell (cheap, covers the typical case) and then wider for sparse points, capped at `cap`.
fn local_spacing(points: &[Vec3], grid: &NeighbourGrid, i: usize, cap: f32) -> f32 {
    let cell = grid.cell();
    let p = points[i];
    let near = grid.nearest_other(points, p, cell, i);
    let s = match near {
        Some((d, _)) => d,
        None => grid.nearest_other(points, p, 8.0 * cell, i).map(|(d, _)| d).unwrap_or(8.0 * cell),
    };
    s.clamp(1e-3, cap)
}

/// One target's points as the front test reads them (placed, project frame).
pub struct FrontInput<'a> {
    pub points: &'a [Vec3],
    pub normals: &'a [Vec3],
}

/// One point's cached view.
#[derive(Clone, Copy, Debug, Default)]
pub struct PointView {
    /// Screen x (points); NaN when the point is behind the camera or outside the viewport.
    pub x: f32,
    /// Screen y (points).
    pub y: f32,
    /// View depth (mm).
    pub depth: f32,
    /// The front test: nothing shown lies clearly in front of this point.
    pub visible: bool,
}

/// One target's cached view, per point in the target's own order.
pub struct TargetView {
    pub points: Vec<PointView>,
}

/// Per-point preparation the splat and the visibility pass share.
#[derive(Clone, Copy, Default)]
struct Prep {
    x: f32,
    y: f32,
    depth: f32,
    r_px: f32,
    /// Stands alone ([`LOOSE`]).
    loose: bool,
    /// Scratch for the visibility pass.
    vis: bool,
}

/// One depth-buffer cell: the closest point whose disc covers it, and its depth.
#[derive(Clone, Copy)]
struct Cell {
    d: f32,
    /// Counted over all targets.
    point: u32,
}

impl Cell {
    const FAR: Cell = Cell { d: f32::INFINITY, point: u32::MAX };
}

/// Projects every point of every target, splats them into one depth buffer (each with its own
/// disc radius from its local spacing) and flags the points nothing shown lies clearly in front of.
/// `point_radius_px` is the drawn point size, added to every disc; `layer_mm` is how deep the front
/// surface is taken.
pub fn front_test(inputs: &[FrontInput], view: &View, point_radius_px: f32, layer_mm: f32) -> Vec<TargetView> {
    let (cols, rows) = view.grid();
    let n_cells = cols * rows;
    let rect = view.rect;

    // Phase A, per target: project, local spacing, disc radius.
    let preps: Vec<Vec<Prep>> = inputs
        .iter()
        .map(|inp| {
            let n = inp.points.len();
            let mut prep = vec![Prep { r_px: R_MIN_PX, ..Default::default() }; n];
            par_each(&mut prep, |i, p| {
                // Points outside the viewport keep their projection: their splat discs can reach
                // into the view and hide what lies behind them there (review finding 8). They
                // stay unmarkable (phase C).
                if let Some((x, y, d)) = view.project(inp.points[i]) {
                    p.x = x;
                    p.y = y;
                    p.depth = d;
                } else {
                    p.depth = f32::NAN;
                }
            });
            // Local spacing from a grid over the target's own points (other targets must not
            // shrink a target's discs: two passes of one surface would see each other).
            let med = estimate_spacing(inp.points);
            let cell = (2.0 * med).clamp(0.2, 50.0);
            let grid = NeighbourGrid::new(inp.points, cell);
            let cap = (SPACING_CAP * med).max(cell);
            // Points of a real scan lie strewn, not on a grid: the gaps between them are up to
            // twice as wide as the way to the nearest one. (Twice hides more of the layer.)
            let mut sample: Vec<f32> = (0..n).step_by((n / 4096).max(1)).map(|i| local_spacing(inp.points, &grid, i, cap)).collect();
            sample.sort_by(f32::total_cmp);
            let gaps = sample.get(sample.len() / 2).map_or(0.0, |s| (1.5 * s).min(cap));
            par_each(&mut prep, |i, p| {
                if p.depth.is_nan() {
                    p.x = f32::NAN;
                    return;
                }
                // A point whose disc cannot reach the viewport is neither splatted nor markable;
                // the bound uses the spacing cap, an upper bound of every local spacing, so no
                // disc that could reach in is skipped.
                let reach = (0.75 * cap / view.mm_per_px(p.depth) + point_radius_px).min(R_MAX_PX);
                if p.x < rect[0] - reach || p.x > rect[0] + rect[2] + reach || p.y < rect[1] - reach || p.y > rect[1] + rect[3] + reach {
                    p.depth = f32::NAN;
                    p.x = f32::NAN;
                    return;
                }
                let s = local_spacing(inp.points, &grid, i, cap).max(gaps);
                p.r_px = (0.75 * s / view.mm_per_px(p.depth) + point_radius_px).clamp(R_MIN_PX, R_MAX_PX);
                p.loose = s >= LOOSE * gaps;
            });
            prep
        })
        .collect();

    // Phase B: splat every point into one shared depth buffer (per-thread buffers, then min).
    let offsets: Vec<usize> = {
        let mut o = Vec::with_capacity(inputs.len() + 1);
        let mut acc = 0;
        for inp in inputs {
            o.push(acc);
            acc += inp.points.len();
        }
        o.push(acc);
        o
    };
    let total = offsets[inputs.len()];
    let n_threads = threads();
    let mut bufs: Vec<Vec<Cell>> = (0..n_threads).map(|_| vec![Cell::FAR; n_cells]).collect();
    if total > 0 && !inputs.is_empty() {
        let chunk = total.div_ceil(n_threads);
        std::thread::scope(|s| {
            for (t, buf) in bufs.iter_mut().enumerate() {
                let lo = t * chunk;
                let hi = (lo + chunk).min(total);
                if lo >= hi {
                    continue;
                }
                let preps = &preps;
                let offsets = &offsets;
                s.spawn(move || {
                    for gi in lo..hi {
                        let ti = offsets.partition_point(|&o| o <= gi).saturating_sub(1).min(preps.len() - 1);
                        let i = gi - offsets[ti];
                        let p = &preps[ti][i];
                        if p.depth.is_nan() {
                            continue;
                        }
                        splat_disc(buf, cols, rows, rect, p.x, p.y, p.r_px, Cell { d: p.depth, point: gi as u32 });
                    }
                });
            }
        });
    }
    let mut buf = bufs.pop().unwrap_or_else(|| vec![Cell::FAR; n_cells]);
    for b in &bufs {
        for k in 0..n_cells {
            if b[k].d < buf[k].d {
                buf[k] = b[k];
            }
        }
    }

    // The splatted point behind a cell: its target, its index there.
    let owner = |c: &Cell| {
        let t = offsets.partition_point(|&o| o <= c.point as usize) - 1;
        (t, c.point as usize - offsets[t])
    };
    // The normal of the surface shown at a cell, averaged with the cells around it that show the
    // same face (not the next one, past an edge): a single normal of a real pass is often tens of
    // degrees off.
    let facing = |cx: usize, cy: usize, at: Vec3, own: Vec3| {
        let mut n = Vec3::ZERO;
        for row in cy.saturating_sub(1)..=(cy + 1).min(rows - 1) {
            for col in cx.saturating_sub(1)..=(cx + 1).min(cols - 1) {
                let c = &buf[row * cols + col];
                if c.point != u32::MAX {
                    let (t, i) = owner(c);
                    if inputs[t].points[i].distance(at) <= LAYER_MM && inputs[t].normals[i].dot(own) >= SAME_FACE {
                        n += inputs[t].normals[i];
                    }
                }
            }
        }
        n.normalize_or_zero()
    };

    let eye = view.eye();
    // Whether the hidden point `p` belongs to the layer of the surface shown around it: enough of it
    // faces as `p` does, looks at the eye, and lies no more than `layer_mm` over `p` (the median, along
    // the mean normal). The closest point alone is no judge on a real scan: it is often a loose speck
    // over the surface, and its normal can point anywhere. What is no loose speck must be close over
    // the layer, and small, so that the places right beside it show the layer again.
    let loose: Vec<Vec<bool>> = preps.iter().map(|prep| prep.iter().map(|p| p.loose).collect()).collect();
    let in_shown_layer = |cx: usize, cy: usize, p: Vec3, normal: Vec3, r_px: f32| {
        let step = (AROUND * r_px / CELL_PX).round().max(1.0) as isize;
        let (mut shown, mut alike, mut at, mut mean) = (0usize, 0usize, [Vec3::ZERO; 25], Vec3::ZERO);
        let (mut beside, mut beside_alike) = (0usize, 0usize);
        for row in -2..=2isize {
            for col in -2..=2isize {
                let (x, y) = (cx as isize + col * step, cy as isize + row * step);
                if x < 0 || y < 0 || x >= cols as isize || y >= rows as isize {
                    continue;
                }
                let c = &buf[y as usize * cols + x as usize];
                if c.point == u32::MAX {
                    continue;
                }
                let (t, i) = owner(c);
                let next = usize::from(row.abs() <= 1 && col.abs() <= 1);
                shown += 1;
                beside += next;
                if inputs[t].normals[i].dot(normal) >= LAYER_FACING {
                    beside_alike += next;
                    at[alike] = inputs[t].points[i];
                    mean += inputs[t].normals[i];
                    alike += 1;
                }
            }
        }
        if alike == 0 || (alike as f32) < AROUND_SHARE * shown as f32 {
            return false;
        }
        let mean = mean.normalize_or_zero();
        if mean.dot(eye - p) < EDGE_ON * p.distance(eye) {
            return false;
        }
        let mut over = at.map(|q| (q - p).dot(mean));
        let over = &mut over[..alike];
        over.sort_by(f32::total_cmp);
        let layer = over[alike / 2];
        let (t, i) = owner(&buf[cy * cols + cx]);
        let speck = loose[t][i] || ((beside_alike as f32) >= AROUND_SHARE * beside as f32 && (inputs[t].points[i] - p).dot(mean) - layer <= OVER_LAYER);
        speck && layer.abs() <= layer_mm
    };

    // Phase C: the visibility flag per point.
    preps
        .into_iter()
        .zip(inputs)
        .map(|(mut prep, own)| {
            par_each(&mut prep, |i, p| {
                if p.depth.is_nan() {
                    return;
                }
                if !view.inside(p.x, p.y) {
                    // Splatted (its disc reached in), but never markable: strokes work on what is
                    // on screen.
                    p.x = f32::NAN;
                    p.y = f32::NAN;
                    return;
                }
                let cx = (((p.x - rect[0]) / CELL_PX) as usize).min(cols - 1);
                let cy = (((p.y - rect[1]) / CELL_PX) as usize).min(rows - 1);
                // Hidden by a surface more than FRONT_BASE_MM in front, unless the point is part of
                // that surface's own layer.
                let c = &buf[cy * cols + cx];
                if c.point == u32::MAX {
                    p.vis = true;
                    return;
                }
                p.vis = c.d >= p.depth - FRONT_BASE_MM || in_shown_layer(cx, cy, own.points[i], own.normals[i], p.r_px) || {
                    let (t, front) = owner(c);
                    let skin = inputs[t].points[front];
                    let n = facing(cx, cy, skin, inputs[t].normals[front]);
                    // (A face seen edge-on would count as its own layer all the way back.)
                    let across = |q: Vec3| (skin - q).dot(n).abs();
                    n.dot(own.normals[i]) >= LAYER_FACING && across(own.points[i]) <= layer_mm && across(eye) >= EDGE_ON * skin.distance(eye)
                };
            });
            let points = prep
                .into_iter()
                .map(|p| PointView { x: p.x, y: p.y, depth: p.depth, visible: p.vis })
                .collect();
            TargetView { points }
        })
        .collect()
}

/// Splats one point's disc (radius `r_px` around x, y) into the cell buffer.
fn splat_disc(buf: &mut [Cell], cols: usize, rows: usize, rect: [f32; 4], x: f32, y: f32, r_px: f32, point: Cell) {
    let rc = r_px / CELL_PX;
    let cx = (x - rect[0]) / CELL_PX;
    let cy = (y - rect[1]) / CELL_PX;
    let x0 = (cx - rc).floor().max(0.0) as usize;
    let x1 = (cx + rc).ceil().min(cols as f32 - 1.0).max(0.0) as usize;
    let y0 = (cy - rc).floor().max(0.0) as usize;
    let y1 = (cy + rc).ceil().min(rows as f32 - 1.0).max(0.0) as usize;
    let r2 = r_px * r_px;
    for row in y0..=y1 {
        let dy = rect[1] + (row as f32 + 0.5) * CELL_PX - y;
        for col in x0..=x1 {
            let dx = rect[0] + (col as f32 + 0.5) * CELL_PX - x;
            if dx * dx + dy * dy <= r2 {
                let k = row * cols + col;
                if point.d < buf[k].d {
                    buf[k] = point;
                }
            }
        }
    }
}

/// A stroke's screen shape, rasterised on the view's cell grid.
pub struct ScreenMask {
    cols: usize,
    rows: usize,
    left: f32,
    top: f32,
    bits: Vec<u64>,
}

impl ScreenMask {
    /// An empty mask over the view's cell grid.
    pub fn new(view: &View) -> Self {
        let (cols, rows) = view.grid();
        ScreenMask { cols, rows, left: view.rect[0], top: view.rect[1], bits: vec![0; (cols * rows + 63) / 64] }
    }

    fn set(&mut self, cx: usize, cy: usize) {
        if cx < self.cols && cy < self.rows {
            let k = cy * self.cols + cx;
            self.bits[k / 64] |= 1 << (k % 64);
        }
    }

    /// Whether the screen position is inside the mask.
    pub fn contains(&self, x: f32, y: f32) -> bool {
        if x < self.left || y < self.top {
            return false;
        }
        let cx = ((x - self.left) / CELL_PX) as usize;
        let cy = ((y - self.top) / CELL_PX) as usize;
        if cx >= self.cols || cy >= self.rows {
            return false;
        }
        let k = cy * self.cols + cx;
        self.bits[k / 64] >> (k % 64) & 1 == 1
    }

    /// Whether the mask marks any cell.
    pub fn any(&self) -> bool {
        self.bits.iter().any(|b| *b != 0)
    }

    /// A filled rectangle between two corners (either order).
    pub fn rectangle(&mut self, x0: f32, y0: f32, x1: f32, y1: f32) {
        let (lo_x, hi_x) = (x0.min(x1), x0.max(x1));
        let (lo_y, hi_y) = (y0.min(y1), y0.max(y1));
        let gx0 = ((lo_x - self.left) / CELL_PX).floor().max(0.0) as usize;
        let gx1 = ((hi_x - self.left) / CELL_PX).ceil().min(self.cols as f32 - 1.0).max(0.0) as usize;
        let gy0 = ((lo_y - self.top) / CELL_PX).floor().max(0.0) as usize;
        let gy1 = ((hi_y - self.top) / CELL_PX).ceil().min(self.rows as f32 - 1.0).max(0.0) as usize;
        for gy in gy0..=gy1 {
            let y = self.top + (gy as f32 + 0.5) * CELL_PX;
            if y < lo_y || y > hi_y {
                continue;
            }
            for gx in gx0..=gx1 {
                let x = self.left + (gx as f32 + 0.5) * CELL_PX;
                if x >= lo_x && x <= hi_x {
                    self.set(gx, gy);
                }
            }
        }
    }

    /// A filled polygon, closed by itself (the last point connects to the first), even-odd rule.
    pub fn polygon(&mut self, pts: &[[f32; 2]]) {
        if pts.len() < 3 {
            return;
        }
        for gy in 0..self.rows {
            let y = self.top + (gy as f32 + 0.5) * CELL_PX;
            let mut xs: Vec<f32> = Vec::new();
            for k in 0..pts.len() {
                let a = pts[k];
                let b = pts[(k + 1) % pts.len()];
                if (a[1] <= y) == (b[1] <= y) {
                    continue;
                }
                let t = (y - a[1]) / (b[1] - a[1]);
                xs.push(a[0] + t * (b[0] - a[0]));
            }
            xs.sort_by(f32::total_cmp);
            for pair in xs.chunks_exact(2) {
                let (lo, hi) = (pair[0], pair[1]);
                let gx0 = ((lo - self.left) / CELL_PX).ceil().max(0.0) as usize;
                let gx1 = ((hi - self.left) / CELL_PX).floor().min(self.cols as f32 - 1.0).max(0.0) as usize;
                for gx in gx0..=gx1 {
                    let x = self.left + (gx as f32 + 0.5) * CELL_PX;
                    if x >= lo && x <= hi {
                        self.set(gx, gy);
                    }
                }
            }
        }
    }
}

/// The indices one stroke changes on one target.
#[derive(Default, Clone, Debug)]
pub struct StrokeChange {
    /// Indices that became marked.
    pub marked: Vec<u32>,
    /// Indices that became unmarked.
    pub unmarked: Vec<u32>,
}

impl StrokeChange {
    pub fn is_empty(&self) -> bool {
        self.marked.is_empty() && self.unmarked.is_empty()
    }
}

/// Applies a screen mask to one target: marks (`add`) or unmarks the points inside it, at Front
/// only skipping the points the front test hid. Returns what changed (for the stroke's undo).
pub fn apply_mask(tv: &TargetView, mask: &ScreenMask, marks: &mut [u8], front_only: bool, add: bool) -> StrokeChange {
    let n = marks.len();
    let marks_ref: &[u8] = marks;
    let pts = &tv.points;
    let hits: Vec<u32> = (0..n)
        .into_par_iter()
        .filter_map(|i| {
            let p = &pts[i];
            if p.x.is_nan() {
                return None;
            }
            if front_only && !p.visible {
                return None;
            }
            if !mask.contains(p.x, p.y) {
                return None;
            }
            if (marks_ref[i] != 0) == add {
                return None;
            }
            Some(i as u32)
        })
        .collect();
    for &i in &hits {
        marks[i as usize] = add as u8;
    }
    if add {
        StrokeChange { marked: hits, unmarked: Vec::new() }
    } else {
        StrokeChange { marked: Vec::new(), unmarked: hits }
    }
}

/// The brush's fast path: marks (or unmarks) the points inside a circle at (cx, cy) with radius
/// `r` points, without rasterising a mask. Same rules as [`apply_mask`].
pub fn apply_circle(tv: &TargetView, cx: f32, cy: f32, r: f32, marks: &mut [u8], front_only: bool, add: bool) -> StrokeChange {
    let n = marks.len();
    let marks_ref: &[u8] = marks;
    let pts = &tv.points;
    let r2 = r * r;
    let hits: Vec<u32> = (0..n)
        .into_par_iter()
        .filter_map(|i| {
            let p = &pts[i];
            if p.x.is_nan() {
                return None;
            }
            if front_only && !p.visible {
                return None;
            }
            let dx = p.x - cx;
            let dy = p.y - cy;
            if dx * dx + dy * dy > r2 {
                return None;
            }
            if (marks_ref[i] != 0) == add {
                return None;
            }
            Some(i as u32)
        })
        .collect();
    for &i in &hits {
        marks[i as usize] = add as u8;
    }
    if add {
        StrokeChange { marked: hits, unmarked: Vec::new() }
    } else {
        StrokeChange { marked: Vec::new(), unmarked: hits }
    }
}

/// The markable point nearest to the eye among those within `max_px` points of (x, y): its index
/// and view depth (the app's pick rule: within the radius, the front-most point wins). At Front
/// only, hidden points are not candidates.
pub fn nearest_markable(tv: &TargetView, x: f32, y: f32, max_px: f32, front_only: bool) -> Option<(usize, f32)> {
    let max2 = max_px * max_px;
    let mut best: Option<(usize, f32)> = None;
    for (i, p) in tv.points.iter().enumerate() {
        if p.x.is_nan() || (front_only && !p.visible) {
            continue;
        }
        let dx = p.x - x;
        let dy = p.y - y;
        if dx * dx + dy * dy > max2 {
            continue;
        }
        if best.is_none_or(|(_, bd)| p.depth < bd) {
            best = Some((i, p.depth));
        }
    }
    best
}

/// The connected piece containing `seed` among the points `member` marks as candidates, links
/// within `link_mm` (breadth-first over the grid; only the piece is visited).
pub fn connected_piece(points: &[Vec3], member: &[bool], seed: usize, link_mm: f32, grid: &NeighbourGrid) -> Vec<u32> {
    let n = points.len();
    if seed >= n || !member[seed] {
        return Vec::new();
    }
    let mut visited = vec![false; n];
    let mut stack = vec![seed];
    visited[seed] = true;
    let mut piece = Vec::new();
    while let Some(i) = stack.pop() {
        piece.push(i as u32);
        grid.for_each_within(points, points[i], link_mm, |j| {
            if member[j] && !visited[j] {
                visited[j] = true;
                stack.push(j);
            }
        });
    }
    piece
}

/// Grow: every unmarked point within `link_mm` of a marked point becomes marked. One step per
/// call. Returns the newly marked indices.
pub fn grow_marks(points: &[Vec3], marks: &mut [u8], link_mm: f32, grid: &NeighbourGrid) -> Vec<u32> {
    let marked: Vec<usize> = marks.iter().enumerate().filter(|(_, m)| **m != 0).map(|(i, _)| i).collect();
    let marks_ref: &[u8] = marks;
    let mut found: Vec<Vec<u32>> = (0..threads()).map(|_| Vec::new()).collect();
    let chunk = marked.len().div_ceil(found.len().max(1)).max(1);
    std::thread::scope(|s| {
        for (t, out) in found.iter_mut().enumerate() {
            let lo = t * chunk;
            let hi = (lo + chunk).min(marked.len());
            if lo >= hi {
                continue;
            }
            let marked = &marked;
            s.spawn(move || {
                for &i in &marked[lo..hi] {
                    grid.for_each_within(points, points[i], link_mm, |j| {
                        if marks_ref[j] == 0 {
                            out.push(j as u32);
                        }
                    });
                }
            });
        }
    });
    let mut newly: Vec<u32> = found.into_iter().flatten().collect();
    newly.sort_unstable();
    newly.dedup();
    for &i in &newly {
        marks[i as usize] = 1;
    }
    newly
}

/// Shrink: every marked point with an unmarked point within `link_mm` becomes unmarked (the
/// boundary layer comes off). One step per call. Returns the newly unmarked indices.
pub fn shrink_marks(points: &[Vec3], marks: &mut [u8], link_mm: f32, grid: &NeighbourGrid) -> Vec<u32> {
    let marked: Vec<usize> = marks.iter().enumerate().filter(|(_, m)| **m != 0).map(|(i, _)| i).collect();
    let marks_ref: &[u8] = marks;
    let mut found: Vec<Vec<u32>> = (0..threads()).map(|_| Vec::new()).collect();
    let chunk = marked.len().div_ceil(found.len().max(1)).max(1);
    std::thread::scope(|s| {
        for (t, out) in found.iter_mut().enumerate() {
            let lo = t * chunk;
            let hi = (lo + chunk).min(marked.len());
            if lo >= hi {
                continue;
            }
            let marked = &marked;
            s.spawn(move || {
                for &i in &marked[lo..hi] {
                    let mut edge = false;
                    grid.for_each_within(points, points[i], link_mm, |j| {
                        if marks_ref[j] == 0 {
                            edge = true;
                        }
                    });
                    if edge {
                        out.push(i as u32);
                    }
                }
            });
        }
    });
    let mut lost: Vec<u32> = found.into_iter().flatten().collect();
    lost.sort_unstable();
    lost.dedup();
    for &i in &lost {
        marks[i as usize] = 0;
    }
    lost
}
