//! Surface reconstruction with a robust implicit moving-least-squares surface (RIMLS, Öztireli,
//! Guennebaud and Gross 2009, "Feature preserving point set surfaces based on non-linear kernel
//! regression").
//!
//! Why not the plain tangent-plane field of [`crate::MarchingCubes`]: a merged scan carries
//! sensor noise, small residual misalignment between passes and noisy per-point normals. A
//! narrow plane-distance average turns all three into bumps, and marching cubes adds its own
//! faceting on top. Here:
//!
//! 1. Sparse layers of points stacked on a denser one (ink marks, glints) are dropped. Each
//!    point's normal is re-fitted from the positions around it and smoothed with its neighbours
//!    of similar orientation (bilateral in normal space), which removes normal noise without
//!    rounding edges; then single points far off the surface their neighbours define go.
//! 2. The field at `x` is the RIMLS potential over all points within the support radius `h`
//!    (a multiple of the point spacing, the "detail" setting), iterated with robust weights that
//!    discount points whose plane disagrees with the local fit (sharp edges, a stray pass) or whose
//!    normal disagrees with the field's gradient. Points facing the other way than the nearest
//!    point never take part, so the two sides of a thin wall stay apart. Where the points facing
//!    like the surface stand in layers (relief narrower than `h`: embossed strokes, engravings),
//!    the field is the one over a smaller kernel ([`SurfaceConfig::relief_kernel`]).
//! 3. Corners far from every point along the surface stay unknown, so open scans give open
//!    patches (filled later on request by [`crate::holes`]) instead of invented sheets ("far" is
//!    1.5 spacings, or 1.5 local pitches round the points of a clearly sparser face). Corners
//!    further than `h` from every point but beside the surface get a wider kernel: left
//!    unknown they would punch holes into steps and relief. Past a convex edge a corner is
//!    outside when the field over the sharp normals or the one over the blended normals says so
//!    (no lip of the denser face's plane with an open end).
//! 4. Marching cubes on the known cells, welded by grid edge.
//! 5. Every vertex is projected onto the implicit surface along its gradient, which removes the
//!    cell-sized faceting of marching cubes; the vertex normal is the field gradient there.
//! 6. Tiny disconnected fragments are dropped. Skin that curls under past the last points of an open
//!    rim is cut off ([`SurfaceConfig::peel_rims`]), and the open edges, which follow the voxel grid
//!    in stairs, are rounded.
//! 7. Edges whose midpoint lies clearly off the surface (relief, fillets, steps: features of a
//!    cell or two) are split and the new vertices put onto the surface
//!    ([`SurfaceConfig::refine_levels`]), so the smoothing that follows in the app does not flatten
//!    what a 0.7 mm triangle cannot hold.
//!
//! Normal convention as in [`crate::marching_cubes`]: normals face away from the interior.

use crate::marching_cubes::{filter_components, CORNERS, EDGES};
use crate::solid::prep::{behind_strays, layer_gap, sheet_noise_range};
use crate::solid::trace;
use crate::tables::{EDGE_TABLE, TRI_TABLE};
use glam::{IVec3, Vec3};
use rayon::prelude::*;
use scancraft_core::{ColorRgba, Mesh, Point3D, PointCloud, Triangle};
use std::collections::{HashMap, HashSet};

/// Settings of [`reconstruct`].
#[derive(Debug, Clone)]
pub struct SurfaceConfig {
    /// Marching-cubes cell (mm): the triangle size. Detail finer than the support radius is not
    /// there to resolve, so a cell much below `detail × spacing / 3` only adds triangles.
    pub cell_mm: f32,
    /// Support radius in point spacings. Larger is smoother (noise and pass misalignment are
    /// averaged over a wider area), smaller keeps finer detail. 2–5 is useful.
    pub detail: f32,
    /// Robust refits per field evaluation (0 = plain IMLS).
    pub robust_iterations: usize,
    /// Projection steps per output vertex.
    pub projection_steps: usize,
    /// Re-estimate the input normals from the point positions first (see `refit_normals`).
    pub refit_normals: bool,
    /// Normal smoothing passes over the input (bilateral in normal space).
    pub normal_passes: usize,
    /// Input points further off the fitted surface than this many noise deviations are dropped
    /// before meshing (0 keeps all).
    pub outlier_sigma: f32,
    /// Connected pieces with fewer triangles than this are discarded.
    pub min_component_triangles: usize,
    /// Connected pieces smaller than this fraction of the largest are discarded (before
    /// [`SurfaceConfig::peel_rims`]: a piece that cut leaves loose may be smaller).
    pub min_component_fraction: f32,
    /// Keep openings whose walls were scanned open: a grid corner the field puts inside a sheet
    /// but that lies in front of the points of a wall standing behind that sheet (a bore, the
    /// side face past a convex edge) is outside ([`Field::free_space`]). Without it the sheet's
    /// surface is extrapolated across every opening narrower than about the support radius.
    pub free_space: bool,
    /// Close convex edges: a grid corner is outside when the field over the sharp normals or the
    /// field over the blended normals says so ([`Field::rounded`]). Without it a face beside a
    /// sparsely scanned side face is continued past the edge and the mesh gets pinholes along
    /// plate rims, box edges and the tops of thin walls. The blended field uses its own smoothed
    /// copy of the blended normals (`PointGrid::nb`); the normals of the tangential test
    /// (`PointGrid::nt`) are not changed by this setting, so which corners are *known* does not
    /// depend on it (only their values, and so the surface, do).
    pub round_convex_edges: bool,
    /// Mesh sparsely sampled faces: a corner further from the points along their tangent planes
    /// than the common limit (1.5 spacings) is still known where two points of one sheet (blended
    /// normals within about 37°) that are *clearly* sparser than the rest of the cloud (their third
    /// neighbour 1.6 times further than typical: the narrow top of a thin wall scanned at a grazing
    /// angle) lie within 1.5 of their own pitches, at most twice the common limit. A sparse sheet
    /// is thus continued 1.5 of its pitches past its border points, as a dense one is 1.5 of its
    /// spacings; a gap in a dense sheet (borders of scan fragments, holes and slots without a
    /// scanned wall) is not bridged any further than without the setting. At an open rim
    /// [`SurfaceConfig::peel_rims`] takes it back to 2 common spacings.
    pub sparse_faces: bool,
    /// Keep relief narrower than the support radius: where the points within `h` that face like
    /// the surface stand in layers spread wider than [`RELIEF_SPREAD_NOISE`] times the surface's own
    /// roughness ([`PointGrid::noise`]; at least [`RELIEF_SPREAD_MIN`] mm), the field is
    /// blended towards the field over a kernel of `relief_kernel × h`, fully at twice that
    /// spread. The outlier pass measures a point beyond its limit again with that field before it
    /// drops it. 0 = off. A raised stroke 0.8 mm wide covers less than half of a 2 mm kernel, so
    /// the plain field puts its top at the mean of the stroke and the plate around it, and the
    /// outlier pass dropped the floors of engravings. Noise and a smooth curved surface do not
    /// stand in layers (only points facing within ~14° of the gradient are compared, and the
    /// spread must stand clearly above the roughness), so the wide kernel stays on them; nor do
    /// laser strays behind a surface ([`stacked_layers`]). The relief
    /// field runs over the input normals (smoothed among similar ones, [`PointGrid::nr`]), not the
    /// refitted ones, whose plane fit straddles the relief's levels.
    ///
    /// Off, whatever the value, when `outlier_sigma` is 0 (the noise it needs is measured by the
    /// outlier pass), when that pass finds no noise (a noiseless cloud or one of 100 points or
    /// fewer), and where the kernel `relief_kernel × h` holds fewer than 3 points (a spacing below
    /// about `0.5 × cell`, where `h` has its floor of `1.5 × cell`: denser data than the app's
    /// merge). The absolute lengths ([`STACK_GAP`], [`RELIEF_SPREAD_MIN`]) are tuned to the Revo
    /// laser-stray lattice and a 0.5 mm merge.
    pub relief_kernel: f32,
    /// Times every edge whose midpoint lies more than [`REFINE_TOLERANCE`] cells off the surface,
    /// between vertex normals more than [`REFINE_ANGLE_DEG`] apart, is split, the new vertex put onto
    /// the surface ([`refine_curved_edges`]); only if it ends within [`REFINE_ON_SURFACE`] × that of
    /// the field (a vertex the arc limit stopped short of the surface is not placed). Growth is capped at [`REFINE_MAX_GROWTH`]
    /// times the triangles. Marching cubes at 0.7 mm put a 0.8 mm stroke, a 0.5 mm
    /// fillet or a step's concave corner on one or two chords; the app's feature smoother then
    /// treats the chord's tilted faces as noise and flattens them (synthetic `box_edges`, after the
    /// smoothing: the 0.5 mm fillet's radius 1.13 -> 0.60 mm, the step's bead 0.39 -> 0.04 mm). Flat
    /// and gently curved areas keep their triangles. 0 = off.
    pub refine_levels: usize,
    /// Cut off the skin that curls under at open rims ([`peel_curled_rims`]), and what goes on past
    /// the last points by more than 2 spacings. Not done for a cloud without real normals.
    pub peel_rims: bool,
    /// Drop the points 0.4-1.6 mm behind the surface of a rough cloud (laser strays, the stray
    /// pass of [`field_points`]; [`SurfaceStats::dropped_strays`]). The app ties it to "Suppress
    /// scan artefacts": off, a narrow groove's floor in a rough cloud is not taken for a stray.
    pub drop_strays: bool,
}

impl Default for SurfaceConfig {
    fn default() -> Self {
        SurfaceConfig {
            cell_mm: 0.7,
            detail: 3.0,
            robust_iterations: 3,
            projection_steps: 2,
            refit_normals: true,
            normal_passes: 1,
            outlier_sigma: 4.0,
            min_component_triangles: 24,
            min_component_fraction: 0.002,
            free_space: true,
            round_convex_edges: true,
            sparse_faces: true,
            relief_kernel: 0.4,
            refine_levels: 2,
            peel_rims: true,
            drop_strays: true,
        }
    }
}

/// [`SurfaceConfig::relief_kernel`]: the layers must spread this many times [`PointGrid::noise`] ...
const RELIEF_SPREAD_NOISE: f32 = 3.0;
/// ... and at least this much (mm), for the smaller kernel to take over (fully at twice that).
const RELIEF_SPREAD_MIN: f32 = 0.02;
/// The relief field is looked at only where the plain field is within this many kernel radii of 0.
const RELIEF_NEAR: f32 = 0.35;
/// [`PointGrid::nr`]: the input normals are smoothed over this many spacings.
const RELIEF_NORMAL_RADIUS: f32 = 1.5;
/// Points facing within this cosine of the field's gradient count as layers of one surface in the
/// relief test (about 14°): a smooth curved surface's points within `h` face further apart than
/// that, the top and the floor of relief face the same way.
const LAYER_FACING: f32 = 0.97;
/// [`SurfaceConfig::refine_levels`]: an edge is split when its midpoint lies more than this many
/// cells off the surface (0.02 mm at the app's 0.7 mm cell) ...
const REFINE_TOLERANCE: f32 = 0.03;
/// The new vertex must end within this many times the split tolerance of the zero level set (0.06 mm
/// at 0.7 mm): the arc limit can stop the Newton steps short of it.
const REFINE_ON_SURFACE: f32 = 3.0;
/// A level of refinement is not run when the triangles would grow beyond this factor of the
/// marching-cubes mesh (a part full of sub-3 mm radii).
const REFINE_MAX_GROWTH: f32 = 4.0;
/// ... and its end normals are more than this many degrees apart (noise on a flat area tilts them
/// by a few degrees; a 0.7 mm edge on a sphere of R 15 by 2.7°).
const REFINE_ANGLE_DEG: f32 = 15.0;
/// The new vertex moves at most this many times the sag of a circular arc through the edge's ends.
const REFINE_ARC: f32 = 2.0;

/// Facts about a reconstruction, for diagnostics.
#[derive(Debug, Clone, Default)]
pub struct SurfaceStats {
    pub input_points: usize,
    pub point_spacing_mm: f32,
    pub support_radius_mm: f32,
    pub evaluated_corners: usize,
    pub known_corners: usize,
    pub dropped_components: usize,
    pub removed_outliers: usize,
    /// Of [`Self::removed_outliers`], the points the stray pass took (0.4-1.6 mm behind a rough
    /// surface; they are counted in the total as well).
    pub dropped_strays: usize,
    /// Triangles cut off at open rims because no point faces their way, and the crumbs that left.
    pub peeled_triangles: usize,
    /// How rough the input is (mm; what the layer filter's distances follow, 0 = not measured).
    pub layer_noise_mm: f32,
}

/// Oriented points sorted into a uniform grid of side `cell` for radius queries.
struct PointGrid {
    cell: f32,
    /// Sorted by cell: positions, normals, weights.
    p: Vec<Vec3>,
    n: Vec<Vec3>,
    w: Vec<f32>,
    /// Normals for the "near the sampled surface" test of the field (`Field::tangential`):
    /// fitted over every neighbour facing the same half-space, so they blend across edges, where
    /// `n` stays sharp ([`refit_normals`]). The same as `n` until the refit.
    nt: Vec<Vec3>,
    /// The blended normals smoothed like `n` (bilateral in normal space), for the blended field of
    /// [`Field::rounded`]; empty = `nt`. Separate from `nt`, which the tangential test keeps.
    nb: Vec<Vec3>,
    /// Per-point tangential limit (mm) of the field's "near the sampled surface" test, at least
    /// [`Field::tangential`]; empty = that one for every point ([`local_tangential`]).
    tan: Vec<f32>,
    /// What the relief test compares layer spreads with (mm): the larger of the points' noise
    /// deviation about the field (outlier pass) and the median layer spread over the cloud
    /// ([`typical_layer_spread`]: correlated noise, hatching and curvature, which the first does
    /// not see); 0 = not measured (then [`SurfaceConfig::relief_kernel`] is off).
    noise: f32,
    /// Per point: another layer of points facing the same way lies right in front of or behind
    /// it ([`stacked_layers`]); empty = none marked. The relief field stays off there.
    stacked: Vec<bool>,
    /// Normals of the relief field ([`SurfaceConfig::relief_kernel`]): the input normals before
    /// the refit, smoothed bilaterally over [`RELIEF_NORMAL_RADIUS`] spacings; empty = `n`.
    nr: Vec<Vec3>,
    /// Cell -> range into the arrays.
    ranges: HashMap<IVec3, (u32, u32)>,
}

impl PointGrid {
    fn new(points: Vec<(Vec3, Vec3, f32)>, cell: f32) -> Self {
        Self::with_tangent_normals(points.into_iter().map(|(p, n, w)| (p, n, w, n)).collect(), cell)
    }

    /// Points with their tangent-test normals ([`PointGrid::nt`]).
    fn with_tangent_normals(points: Vec<(Vec3, Vec3, f32, Vec3)>, cell: f32) -> Self {
        let mut keyed: Vec<(IVec3, (Vec3, Vec3, f32, Vec3))> = points.into_par_iter().map(|e| ((e.0 / cell).floor().as_ivec3(), e)).collect();
        keyed.par_sort_unstable_by_key(|(k, _)| (k.x, k.y, k.z));
        let mut ranges = HashMap::new();
        let mut s = 0;
        while s < keyed.len() {
            let mut e = s + 1;
            while e < keyed.len() && keyed[e].0 == keyed[s].0 {
                e += 1;
            }
            ranges.insert(keyed[s].0, (s as u32, e as u32));
            s = e;
        }
        let p = keyed.iter().map(|(_, e)| e.0).collect();
        let n = keyed.iter().map(|(_, e)| e.1).collect();
        let w = keyed.iter().map(|(_, e)| e.2).collect();
        let nt = keyed.iter().map(|(_, e)| e.3).collect();
        PointGrid { cell, p, n, w, nt, nb: Vec::new(), tan: Vec::new(), noise: 0.0, stacked: Vec::new(), nr: Vec::new(), ranges }
    }

    /// The points whose `keep` flag is set, in a new grid of side `cell`.
    fn subset(&self, keep: impl Fn(usize) -> bool, cell: f32) -> Self {
        let mut g = Self::with_tangent_normals((0..self.p.len()).filter(|&i| keep(i)).map(|i| (self.p[i], self.n[i], self.w[i], self.nt[i])).collect(), cell);
        if !self.nr.is_empty() {
            // The new grid is sorted by cell: carry the relief normals over by position.
            let by_position: HashMap<[u32; 3], Vec3> = (0..self.p.len()).filter(|&i| keep(i)).map(|i| (self.p[i].to_array().map(f32::to_bits), self.nr[i])).collect();
            g.nr = g.p.iter().zip(&g.n).map(|(p, n)| by_position.get(&p.to_array().map(f32::to_bits)).copied().unwrap_or(*n)).collect();
        }
        g
    }

    /// Calls `f(index)` for every point in the cells overlapping the cube of half-side `r`.
    #[inline]
    fn around(&self, x: Vec3, r: f32, mut f: impl FnMut(usize)) {
        let lo = ((x - Vec3::splat(r)) / self.cell).floor().as_ivec3();
        let hi = ((x + Vec3::splat(r)) / self.cell).floor().as_ivec3();
        for z in lo.z..=hi.z {
            for y in lo.y..=hi.y {
                for xx in lo.x..=hi.x {
                    if let Some(&(s, e)) = self.ranges.get(&IVec3::new(xx, y, z)) {
                        for i in s..e {
                            f(i as usize);
                        }
                    }
                }
            }
        }
    }
}

/// The RIMLS field over a point grid.
struct Field<'a> {
    grid: &'a PointGrid,
    h: f32,
    /// Robust weight scales: residual (mm) and normal difference.
    sigma_r: f32,
    sigma_n: f32,
    iterations: usize,
    /// A corner is known only if some point lies within this distance of it along that point's
    /// tangent plane.
    tangential: f32,
    /// The side of a thin wall is the common normal of the points within this distance beyond
    /// the nearest one.
    side_vote: f32,
    /// Check corners inside a sheet against the free space in front of cross-facing points
    /// ([`Field::free_space`]).
    free_space_test: bool,
    /// How far (mm) in front of a cross-facing point the sheet is looked for
    /// ([`Field::sheet_goes_on`]); 0 = not at all.
    goes_on_reach: f32,
    /// At corners, take the larger of the field over the sharp normals and the field over the
    /// blended ones ([`PointGrid::nb`], [`Field::rounded`]). Vertices are still projected onto the
    /// field over the sharp normals, which keeps the edges sharp.
    round_convex: bool,
    /// Kernel radius of the relief field ([`SurfaceConfig::relief_kernel`]); 0 = off.
    fine_h: f32,
    /// Layer spread (mm) above which the relief field takes over (fully at twice this).
    fine_spread: f32,
}

impl<'a> Field<'a> {
    /// Reconstruct's field over `grid` (point spacing `spacing`, support radius `h`).
    fn for_reconstruct(grid: &'a PointGrid, spacing: f32, h: f32, config: &SurfaceConfig) -> Self {
        Field {
            grid,
            h,
            sigma_r: 0.5 * h,
            sigma_n: 0.8,
            iterations: config.robust_iterations,
            tangential: (1.5 * spacing).max(1.3 * config.cell_mm),
            side_vote: spacing,
            free_space_test: config.free_space,
            goes_on_reach: if trace::skipped("field: closed sheets") { 0.0 } else { GOES_ON_REACH * spacing },
            round_convex: config.round_convex_edges,
            fine_h: if grid.noise > 0.0 { config.relief_kernel.max(0.0) * h } else { 0.0 },
            fine_spread: relief_spread(grid.noise),
        }
    }

    /// (value, gradient) at `x`, or `None` where the surface is not defined (no points around, or
    /// all of them far off along their tangent planes).
    fn eval(&self, x: Vec3, check_tangential: bool) -> Option<(f32, Vec3)> {
        self.eval_excluding(x, check_tangential, usize::MAX)
    }

    /// [`eval`](Self::eval) without the point at grid index `skip`: a point's own offset from
    /// the surface its neighbours define. Counting the point itself (offset 0, full weight, its
    /// own normal for the side test) would pull the measured offset of a stray point towards 0,
    /// the more so the further off it is.
    fn eval_excluding(&self, x: Vec3, check_tangential: bool, skip: usize) -> Option<(f32, Vec3)> {
        self.eval_within(x, check_tangential, skip, self.h, None)
    }

    /// The larger of `sharp` (the field over the sharp normals at `x`, kernel `h`) and the field
    /// over the blended normals there, with its gradient.
    ///
    /// The sharp normals keep the wall of a bore or slot where it is, but past a convex edge they
    /// leave the field to whichever face has more points within the kernel: the face beside a
    /// sparsely scanned side face (a plate's rim, a box edge, the top of a cup's wall) is
    /// continued past the edge as a plane, its value there is about 0 instead of the distance to
    /// the side face, and the corners a little further out are unknown, so the mesh gets a lip
    /// with an open end (a pinhole along the edge). The blended normals turn towards the side
    /// face near the edge and round it off, as before the sharp refit; at a bore's wall they put
    /// the wall into the opening (inside, a smaller value), and the sharp field's value stays.
    /// So a corner is outside when either field says so; at a concave edge the blended field
    /// fills the corner (smaller again) and the sharp edge stays as well.
    ///
    /// The price: where the blended surface lies below the sharp one on a narrow convex feature
    /// (a thin fin's top, a rim, a curved ridge) the corner flips outside and the edge comes out
    /// rounder by up to a cell before the vertices are projected back onto the sharp field (two
    /// steps, at most 0.9 cell). Measured on the synthetic scenes (docs/reports/2026-11-29-mesh-
    /// edge-holes.md): the edge distance of a 1 mm fin's top 0.26 -> 0.39 mm, of a cylinder R 15
    /// 0.17 -> 0.26 mm, of the partly scanned cup's rim 0.20 -> 0.26 mm; the mean over the 41
    /// edge features improves 0.277 -> 0.268 mm (lips closed, fewer pinholes).
    fn rounded(&self, x: Vec3, h: f32, sharp: (f32, Vec3)) -> (f32, Vec3) {
        // A corner clearly outside (more than about a cell from the surface) stays so, and the
        // marching cubes only use its sign and an interpolation weight: skip the second field.
        if !self.round_convex || sharp.0 > ROUNDED_SKIP * h {
            return sharp;
        }
        let nb = if self.grid.nb.is_empty() { &self.grid.nt } else { &self.grid.nb };
        match self.eval_with(x, false, usize::MAX, h, None, nb) {
            Some(blended) if blended.0 > sharp.0 => blended,
            _ => sharp,
        }
    }

    /// The field at a grid corner. A cell the surface crosses has corners up to √3 cells from
    /// it, and where the surface steps (the flank of a raised letter, sampled only at its foot
    /// and its top) further than that from every point: beyond the support radius. Such a corner
    /// only has to tell marching cubes which side it is on, so it is evaluated with a wider
    /// kernel instead of being left unknown, which would cut a hole into the surface.
    ///
    /// A corner the field puts inside a sheet is checked against the free space in front of the
    /// points facing across it ([`Self::free_space`]): there it takes the value of those points'
    /// surface, so the sheet's extrapolation does not cap a hole whose bore was scanned.
    fn eval_corner(&self, x: Vec3) -> Option<(f32, Vec3)> {
        let (h, (f, g)) = [1.0, 1.5, 2.25].iter().find_map(|s| self.eval_within(x, true, usize::MAX, self.h * s, None).map(|r| (self.h * s, r)))?;
        let (fr, gr) = self.rounded(x, h, (f, g));
        if fr >= 0.0 || !self.free_space_test {
            return Some((fr, gr));
        }
        let Some(wall) = self.free_space(x, f, g) else { return Some((fr, gr)) };
        // Outside, at about its distance from the wall that sees it.
        let fw = self.eval_within(x, false, usize::MAX, self.h, Some(wall)).map_or(0.0, |(fw, _)| fw);
        Some((fw.max(0.05 * self.h), wall))
    }

    /// Whether the sheet facing `s` carries on in front of the cross-facing point `i` (normal `n`):
    /// at least [`GOES_ON_POINTS`] of its points, seen along `s`, lie in the disk that touches the
    /// point from the front and is [`Field::goes_on_reach`] across. That disk fits into every round
    /// hole at least as wide, so in front of the wall of such a hole, or of a side face, it is empty.
    /// A few tilted points of a rough scan under a closed face have the face in front of them as well
    /// as behind them. A wall that leans under the sheet starts further ahead at its rim: the disk
    /// moves there with it.
    fn sheet_goes_on(&self, i: usize, n: Vec3, s: Vec3) -> bool {
        let reach = self.goes_on_reach;
        let p = self.grid.p[i];
        let ahead = (n - s * n.dot(s)).normalize_or_zero();
        let lean = (-n.dot(s)).max(0.0) / (1.0 - n.dot(s).powi(2)).max(0.25).sqrt();
        let margin = 0.25 * self.side_vote;
        let mut found = 0u32;
        self.grid.around(p, (reach + self.h * lean).max(self.h), |j| {
            let d = self.grid.p[j] - p;
            let up = d.dot(s);
            if found >= GOES_ON_POINTS || up <= margin || up >= self.h || self.grid.n[j].dot(s) <= 0.5 {
                return;
            }
            let along = d - s * up - ahead * (up * lean);
            let a = along.dot(ahead);
            if a > margin && along.length_squared() < reach * a {
                found += 1;
            }
        });
        found >= GOES_ON_POINTS
    }

    /// Whether the corner `x`, which the field (`f` < 0, gradient `g`) puts inside the sheet it
    /// belongs to, lies in the free space in front of points facing across that sheet that stand
    /// behind its surface (the bore of a hole through it, the side face beyond a convex edge):
    /// among the points about as near as the nearest one, at least two facing across the sheet
    /// have `x` more than `0.25 × spacing` in front of their tangent plane while lying more than
    /// that behind the sheet's surface, and one of them sees `x` within [`FREE_SPACE_CONE`] of its
    /// normal. Then the sheet ends before `x` and its extrapolation over the opening is wrong.
    ///
    /// The sheet's own points must stop more than a quarter spacing short of `x` along the sheet
    /// (over an opening, past an edge), not lie beside it (inside a fin, under a scanned face).
    /// Not counted: the wall of a concave corner (it rises in front of the floor, not behind
    /// it); the far wall of a hole seen from the web beside it (not among the nearest points: the
    /// near wall is, and `x` is behind that); and, when `x` lies inside a thin wall (behind the
    /// wall's opposite face too), anything beyond that opposite face (the floor on the other side
    /// of a fin: its free space ends at the fin); and points under a sheet that carries on in
    /// front of them ([`Self::sheet_goes_on`]): strays, no wall. Returns the normal of the nearest
    /// counted point.
    fn free_space(&self, x: Vec3, f: f32, g: Vec3) -> Option<Vec3> {
        let gl = g.length();
        if gl < 1e-6 {
            return None;
        }
        let s = g / gl;
        // Foot point on the sheet's surface.
        let q = x - s * (f / gl);
        let grid = self.grid;
        let h2 = self.h * self.h;
        let mut nearest = f32::MAX;
        // The opposite face of a thin wall `x` is inside of: the nearest opposite-facing point
        // with `x` behind it.
        let mut opposite: Option<(f32, Vec3, Vec3)> = None;
        // How far `x` lies off the sheet's own points, along the sheet.
        let mut off_sheet = f32::MAX;
        grid.around(x, self.h, |i| {
            let d = x - grid.p[i];
            let d2 = d.length_squared();
            if d2 >= h2 {
                return;
            }
            nearest = nearest.min(d2);
            let n = grid.n[i];
            if n.dot(s) > 0.5 {
                let along = d.dot(s);
                off_sheet = off_sheet.min(d2 - along * along);
            }
            if n.dot(s) < -0.5 && d.dot(n) < 0.0 && opposite.is_none_or(|o| d2 < o.0) {
                opposite = Some((d2, grid.p[i], n));
            }
        });
        // Over an opening or past an edge the sheet's points stop short of `x`; inside a wall
        // (a fin, under a scanned face) they lie right beside it.
        let off = 0.25 * self.side_vote;
        if nearest == f32::MAX || off_sheet < off * off {
            return None;
        }
        let reach = nearest.sqrt() + self.side_vote;
        let margin = 0.25 * self.side_vote;
        let (mut seen, mut count, mut best) = (0u32, 0u32, (f32::MAX, Vec3::ZERO));
        grid.around(x, reach, |i| {
            let p = grid.p[i];
            let n = grid.n[i];
            let d = x - p;
            let d2 = d.length_squared();
            if d2 > reach * reach || n.dot(s).abs() >= 0.5 {
                return;
            }
            let a = d.dot(n);
            if a <= margin || (p - q).dot(s) >= -margin {
                return;
            }
            // Inside a thin wall only what lies clearly between its faces counts (the floor
            // hugging the foot of a fin on its other side does not).
            if let Some((_, b, nb)) = opposite {
                if (p - b).dot(nb) > -margin {
                    return;
                }
            }
            if self.goes_on_reach > 0.0 && self.sheet_goes_on(i, n, s) {
                return;
            }
            count += 1;
            if (d - n * a).length() < FREE_SPACE_CONE * a {
                seen += 1;
            }
            if d2 < best.0 {
                best = (d2, n);
            }
        });
        (seen >= 1 && count >= 2).then_some(best.1)
    }

    fn eval_within(&self, x: Vec3, check_tangential: bool, skip: usize, h: f32, forced_side: Option<Vec3>) -> Option<(f32, Vec3)> {
        self.eval_with(x, check_tangential, skip, h, forced_side, &self.grid.n)
    }

    /// [`eval_within`](Self::eval_within) over the given normals (one per grid point: the sharp
    /// field normals [`PointGrid::n`] or the blended [`PointGrid::nt`]).
    fn eval_with(&self, x: Vec3, check_tangential: bool, skip: usize, h: f32, forced_side: Option<Vec3>, normals: &[Vec3]) -> Option<(f32, Vec3)> {
        let h2 = h * h;
        let g = self.grid;
        // Which side of a thin wall `x` belongs to: the nearest point's.
        let mut nearest = (f32::MAX, Vec3::ZERO);
        let mut tangential_ok = false;
        // Blended normals of the points within their own (local) limit but beyond the common one
        // ([`local_tangential`]).
        let mut beyond: Vec<Vec3> = Vec::new();
        let mut idx: smallvec_like::Buf = smallvec_like::Buf::new();
        g.around(x, h, |i| {
            let d = x - g.p[i];
            let d2 = d.length_squared();
            if d2 < h2 && i != skip {
                idx.push(i as u32);
                if d2 < nearest.0 {
                    nearest = (d2, normals[i]);
                }
                if check_tangential && !tangential_ok {
                    let s = d.dot(g.nt[i]);
                    let lateral2 = d2 - s * s;
                    tangential_ok = lateral2 <= self.tangential * self.tangential;
                    if !tangential_ok && !g.tan.is_empty() && lateral2 <= g.tan[i] * g.tan[i] && beyond.len() < BEYOND_MAX {
                        // Two such points of one sheet make the corner known.
                        tangential_ok = beyond.iter().any(|n| n.dot(g.nt[i]) >= SAME_SHEET);
                        beyond.push(g.nt[i]);
                    }
                }
            }
        });
        if idx.len() < 3 || (check_tangential && !tangential_ok) {
            return None;
        }
        // Its normal alone is a poor judge on real scans: one tilted normal (a steep flank, a
        // stray point) shuts out the surface around it, the field there comes from a point or
        // two, and the cell gets a pinhole. So the points about as near as the nearest one
        // decide together when they agree; between the faces of a thin wall they do not, and
        // the nearest point decides alone.
        let mut side = nearest.1;
        if let Some(fs) = forced_side {
            side = fs;
        } else {
            let reach = nearest.0.sqrt() + self.side_vote;
            let (mut sum, mut count) = (Vec3::ZERO, 0u32);
            for &i in idx.as_slice() {
                if (x - g.p[i as usize]).length_squared() <= reach * reach {
                    sum += normals[i as usize];
                    count += 1;
                }
            }
            if sum.length() > 0.6 * count as f32 {
                side = sum.normalize();
            }
        }
        let mut f = 0.0f32;
        let mut grad = Vec3::ZERO;
        let inv_h2 = 1.0 / h2;
        for it in 0..=self.iterations {
            let (mut sw, mut sf) = (0.0f32, 0.0f32);
            let (mut sgw, mut sgf, mut sn) = (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
            for &i in idx.as_slice() {
                let i = i as usize;
                let n = normals[i];
                // The other side of a thin wall.
                if n.dot(side) < 0.2 {
                    continue;
                }
                let d = x - g.p[i];
                let t = 1.0 - d.length_squared() * inv_h2;
                if t <= 0.0 {
                    continue;
                }
                let fx = d.dot(n);
                let mut alpha = g.w[i];
                if it > 0 {
                    let r = (fx - f) / self.sigma_r;
                    let dn = (n - grad).length() / self.sigma_n;
                    alpha *= (-r * r).exp() * (-dn * dn).exp();
                }
                // Wendland-like weight (1 - d²/h²)^4 and its gradient.
                let t3 = t * t * t;
                let w = alpha * t3 * t;
                let gw = d * (alpha * -8.0 * inv_h2 * t3);
                sw += w;
                sf += w * fx;
                sgw += gw;
                sgf += gw * fx;
                sn += w * n;
            }
            if sw < 1e-12 {
                return None;
            }
            let nf = sf / sw;
            let ng = (sgf - nf * sgw + sn) / sw;
            let converged = it > 0 && (nf - f).abs() < 1e-4 * self.h;
            f = nf;
            grad = ng;
            if converged {
                break;
            }
        }
        // Far from the surface (corners a cell or more away) only the sign and a weight matter, and
        // the relief changes the value by at most its height: skip the second look there.
        if self.fine_h > 0.0 && h > 1.01 * self.fine_h && f.abs() < RELIEF_NEAR * h {
            // Relief: the points facing like the surface here stand in layers (a stroke's top and
            // the plate round it). Their spread about their mean offset decides how far the field
            // over the smaller kernel takes over; the same side of a thin wall is kept.
            let gn = grad.normalize_or_zero();
            if let Some(spread) = layer_spread(g, x, gn, h, idx.as_slice().iter().map(|&i| i as usize), normals) {
                let blend = (spread / self.fine_spread - 1.0).clamp(0.0, 1.0);
                if blend > 0.0 {
                    // Over the relief normals in place of the sharp ones (the blended field of
                    // `rounded` keeps its own).
                    let fine_normals = if !g.nr.is_empty() && std::ptr::eq(normals.as_ptr(), g.n.as_ptr()) { &g.nr[..] } else { normals };
                    if let Some((ff, fg)) = self.eval_with(x, false, skip, self.fine_h, Some(side), fine_normals) {
                        f += blend * (ff - f);
                        grad += blend * (fg - grad);
                    }
                }
            }
        }
        Some((f, grad))
    }
}

/// A growable index buffer that avoids heap allocation for the usual neighbour counts.
mod smallvec_like {
    pub struct Buf {
        inline: [u32; 256],
        len: usize,
        heap: Vec<u32>,
    }
    impl Buf {
        #[inline]
        pub fn new() -> Self {
            Buf { inline: [0; 256], len: 0, heap: Vec::new() }
        }
        #[inline]
        pub fn push(&mut self, v: u32) {
            if self.len < 256 {
                self.inline[self.len] = v;
            } else {
                if self.heap.is_empty() {
                    self.heap.extend_from_slice(&self.inline);
                }
                self.heap.push(v);
            }
            self.len += 1;
        }
        #[inline]
        pub fn len(&self) -> usize {
            self.len
        }
        #[inline]
        pub fn as_slice(&self) -> &[u32] {
            if self.len <= 256 { &self.inline[..self.len] } else { &self.heap }
        }
    }
}

/// The sampling pitch: the side of the square each point stands for on its surface, median over
/// a sample of the grid's points. Measured from the number of points on the same side of the
/// surface within a few nearest-neighbour distances, not from the nearest-neighbour distance
/// itself: that one is the pitch on a regular grid (a merged scan), but well below it on
/// irregular samples (0.39 for a 0.5 mm grid jittered by ±0.15 mm), and every radius here is a
/// multiple of the spacing.
///
/// Every point counts (up to [`SPACING_SAMPLES`]) and the figure is the mean of the middle fifth
/// of the per-point values, not one median of a step sample: where passes overlap the cloud has
/// two densities, the median of a sample sits between their modes, and a few points more or less
/// moved it by 1-2 % (0.65 to 0.64 mm on the Revo scans with 64 marker-fill points fewer of
/// 310 000), which flipped the stray suppression of the laser-line lattice (radius 2.0 to 1.9 mm).
fn point_spacing(grid: &PointGrid) -> f32 {
    let step = grid.p.len().div_ceil(SPACING_SAMPLES).max(1);
    let nearest = nearest_neighbour_distance(grid, step);
    let r = 4.0 * nearest;
    let mut d: Vec<f32> = (0..grid.p.len())
        .into_par_iter()
        .step_by(step)
        .map(|i| {
            let (x, n) = (grid.p[i], grid.n[i]);
            let mut count = 0u32;
            grid.around(x, r, |j| {
                if grid.p[j].distance_squared(x) < r * r && grid.n[j].dot(n) > 0.0 {
                    count += 1;
                }
            });
            (std::f32::consts::PI * r * r / count.max(1) as f32).sqrt()
        })
        .collect();
    if d.is_empty() {
        return nearest;
    }
    // Never above the nearest-neighbour figure by more than the two can differ on real samples.
    central_mean(&mut d).clamp(nearest, 2.0 * nearest)
}

/// Points of the sparse sheets kept per corner (a corner has a handful: only the points between
/// the common limit and their own larger one).
const BEYOND_MAX: usize = 64;

/// Two blended normals belong to one sheet when they are this close (cosine, about 37°): the
/// points either side of an edge, or on the far side of a curved surface, do not make a corner
/// known together.
const SAME_SHEET: f32 = 0.8;

/// [`Field::rounded`] keeps the sharp value of a corner further outside than this many kernel radii.
const ROUNDED_SKIP: f32 = 0.35;

/// A point is sparsely sampled when its third neighbour is this many times further than typical.
const SPARSE_RATIO: f32 = 1.6;

/// Per-point tangential limits: 1.5 times the local sampling pitch round each point, at least
/// `base` and at most `2 × base`.
///
/// The pitch is read from the distance to the third nearest same-facing point, relative to the
/// middle fifth of the same figure over the cloud (which is what `spacing` stands for). Not from
/// the number of neighbours in a disc: a point on the border of a scan or beside a gap has half
/// of them, and would come out twice as sparse exactly where a limit larger than the common one
/// bridges a gap; on a straight border the third nearest neighbour is still at the pitch.
fn local_tangential(grid: &PointGrid, spacing: f32, base: f32) -> Vec<f32> {
    let r = 4.0 * spacing;
    let third: Vec<f32> = (0..grid.p.len())
        .into_par_iter()
        .map(|i| {
            let (x, n) = (grid.p[i], grid.n[i]);
            let mut best = [f32::MAX; 3];
            grid.around(x, r, |j| {
                let d2 = grid.p[j].distance_squared(x);
                if j != i && d2 < r * r && d2 > 1e-10 && grid.n[j].dot(n) > 0.5 {
                    // Keep the three smallest, in order.
                    if d2 < best[2] {
                        best[2] = d2;
                        best.sort_by(|a, b| a.total_cmp(b));
                    }
                }
            });
            best[2].sqrt().min(r)
        })
        .collect();
    let mut sample: Vec<f32> = third.iter().copied().step_by(third.len().div_ceil(SPACING_SAMPLES).max(1)).collect();
    if sample.is_empty() {
        return Vec::new();
    }
    let reference = central_mean(&mut sample).max(1e-6);
    third
        .iter()
        .map(|d| {
            let ratio = d / reference;
            // The third neighbour of a jittered grid is at 0.8-1.3 pitches; only a clearly coarser
            // sampling than the rest of the cloud counts as sparse.
            if ratio < SPARSE_RATIO { base } else { (1.5 * spacing * ratio).clamp(base, 2.0 * base) }
        })
        .collect()
}

/// Points sampled for the spacing estimate (all of them in a smaller cloud).
const SPACING_SAMPLES: usize = 400_000;

/// Mean of the middle fifth (40-60 %) of `d`: the median's value, but continuous in the data (a
/// value or two more or less moves it by a fraction of a value's share, never by the gap between
/// two modes).
fn central_mean(d: &mut [f32]) -> f32 {
    d.sort_unstable_by(|a, b| a.total_cmp(b));
    let n = d.len();
    let (lo, hi) = (2 * n / 5, (3 * n / 5).max(2 * n / 5 + 1).min(n));
    d[lo..hi].iter().map(|&v| v as f64).sum::<f64>() as f32 / (hi - lo) as f32
}

/// Nearest-neighbour distance over every `step`-th point of the grid ([`central_mean`]).
fn nearest_neighbour_distance(grid: &PointGrid, step: usize) -> f32 {
    let mut d: Vec<f32> = (0..grid.p.len())
        .into_par_iter()
        .step_by(step)
        .map(|i| {
            let x = grid.p[i];
            let mut best = f32::MAX;
            grid.around(x, grid.cell, |j| {
                if j != i {
                    let d2 = grid.p[j].distance_squared(x);
                    if d2 > 1e-12 && d2 < best {
                        best = d2;
                    }
                }
            });
            if best == f32::MAX { grid.cell } else { best.sqrt() }
        })
        .collect();
    if d.is_empty() {
        return 1.0;
    }
    central_mean(&mut d)
}

/// Re-estimates every normal from the positions around it (weighted PCA over `radius`), oriented
/// like the given normal. A merged scan's points are far more accurate than its per-point
/// normals (measured on real data: ~0.03 mm plane residual, but normals ~10–13° off the local
/// plane), and the implicit surface is only as smooth as the normals. Neighbours facing the other
/// way (the far side of a thin wall) are left out; a point with too few neighbours keeps its
/// normal.
fn refit_normals(grid: &mut PointGrid, radius: f32) {
    let r2 = radius * radius;
    let new: Vec<(Vec3, Vec3)> = (0..grid.p.len())
        .into_par_iter()
        .map(|i| {
            let x = grid.p[i];
            // Orientation from the neighbourhood, not the point alone: on dark or shiny spots
            // single normals come out flipped, and a flipped normal punches a tunnel into the
            // surface. Within this small radius the far side of a thin wall is not reached.
            let mut vote = Vec3::ZERO;
            grid.around(x, radius, |j| {
                let d2 = grid.p[j].distance_squared(x);
                if d2 < r2 {
                    vote += grid.n[j] * (1.0 - d2 / r2);
                }
            });
            let own = grid.n[i];
            let n0 = if vote.dot(own) < 0.0 && vote.length() > 1.0 { vote.normalize() } else { own };
            // Two fits: over every neighbour facing the same half-space (blends across edges:
            // the tangent test's normal) and over those facing within 60° (the field's normal).
            // The wide one tilts the wall of a narrow bore or slot towards the face it meets (25-45°
            // on the synthetic grille), and the field then puts the wall up to 0.25 mm into the
            // opening.
            let mut near: smallvec_like::Buf = smallvec_like::Buf::new();
            grid.around(x, radius, |j| {
                if grid.p[j].distance_squared(x) < r2 && grid.n[j].dot(n0) > 0.0 {
                    near.push(j as u32);
                }
            });
            let fit = |min_dot: f32| {
                let (mut sw, mut sp, mut k) = (0.0f32, Vec3::ZERO, 0usize);
                for &j in near.as_slice() {
                    let j = j as usize;
                    if grid.n[j].dot(n0) > min_dot {
                        let w = (1.0 - grid.p[j].distance_squared(x) / r2).powi(2);
                        sw += w;
                        sp += grid.p[j] * w;
                        k += 1;
                    }
                }
                if k < 6 || sw <= 0.0 {
                    return n0;
                }
                let c = sp / sw;
                let mut cov = glam::Mat3::ZERO;
                for &j in near.as_slice() {
                    let j = j as usize;
                    if grid.n[j].dot(n0) > min_dot {
                        let d = grid.p[j] - c;
                        let w = (1.0 - grid.p[j].distance_squared(x) / r2).powi(2);
                        cov += glam::Mat3::from_cols(d * (d.x * w), d * (d.y * w), d * (d.z * w));
                    }
                }
                let n = crate::normals::compute_normal_from_covariance(cov);
                if !n.is_finite() || n == Vec3::ZERO {
                    return n0;
                }
                if n.dot(n0) < 0.0 { -n } else { n }
            };
            (fit(REFIT_FACING), fit(0.0))
        })
        .collect();
    grid.n = new.iter().map(|e| e.0).collect();
    grid.nt = new.iter().map(|e| e.1).collect();
}

/// A cross-facing point sees a corner of [`Field::free_space`] when the corner's offset across its
/// normal is at most this many times its distance in front (about 70°).
const FREE_SPACE_CONE: f32 = 3.0;

/// [`Field::goes_on_reach`] in point spacings: the narrowest hole whose wall is sure to be left alone.
/// Smaller leaves pits in rough flat faces, larger closes holes (synthetic grille, 1.5 mm holes in
/// clouds of 0.5-0.65 mm spacing: the first of 258 probes is lost at 2.2).
const GOES_ON_REACH: f32 = 2.1;

/// Points of the sheet needed in that disk, where a closed one has 3 to 4: one or two may be strays
/// themselves, or the rounded rim of a real wall (with 2 the outside of `own_ff_shell` gets worse).
const GOES_ON_POINTS: u32 = 3;

/// Neighbours facing within this cosine of a point's normal take part in its refit.
const REFIT_FACING: f32 = 0.5;

/// Marks the points of a sparse layer stacked on a denser one. Dark ink, glints and edges of
/// depth frames leave thin scatters of points a millimetre in front of or behind the surface,
/// facing either way. They sit inside the support radius of the real surface: the field then
/// switches between the two layers from corner to corner, which tears the surface into flaps,
/// pits and holes. A point goes when, within `radius` along the surface, the sheet it lies on
/// has at most `STRAY_LAYER_RATIO` as many points as the layer right above or below it within
/// `reach`. Both faces of a thin wall are equally dense and stay; so does relief, whose points
/// have the rest of the surface beside them, not above or below. Returns one flag per point: keep.
///
/// A sheet is as thick as its noise: where [`layer_gap`] of the cloud's `noise` is longer than the
/// distances below (0.4 and 0.6 spacings), it takes their place. With them alone a Full-field cloud
/// (0.23 mm noise, 0.65 mm spacing) counted the outer points of a point's own sheet as another
/// layer, and a third of a 2 mm plate went. In such a cloud another layer also counts for no more
/// points than a sheet of the cloud's own density has: the 0.3 mm lattice that fills a removed
/// sticker is five times as dense as a Full-field scan, and took the plate's other face with it.
fn dense_layers(grid: &PointGrid, radius: f32, reach: f32, spacing: f32, noise: f32) -> Vec<bool> {
    let same_sheet = layer_gap(0.4 * spacing, noise);
    let other_layer = layer_gap(0.6 * spacing, noise);
    let rough = other_layer > 0.6 * spacing;
    let full_sheet = if rough { std::f32::consts::PI * (radius / spacing).powi(2) } else { f32::INFINITY };
    let off_sheet = (0.6 * spacing).max(OFF_SHEET_NOISE * noise);
    let mut keep = vec![true; grid.p.len()];
    for _ in 0..2 {
        let next: Vec<bool> = (0..grid.p.len())
            .into_par_iter()
            .map(|i| {
                if !keep[i] {
                    return false;
                }
                let (x, n) = (grid.p[i], grid.n[i]);
                // The direction the layers here are stacked along: the common axis of the
                // normals around, whichever way they face. Not the point's own normal: a stray
                // point's normal is often tilted far off, and so is that of a point on a steep
                // flank, for which the top and the foot of the step are no layers.
                let mut axis = n;
                for _ in 0..2 {
                    let mut sum = Vec3::ZERO;
                    grid.around(x, reach, |j| {
                        if keep[j] && grid.p[j].distance_squared(x) < reach * reach {
                            sum += grid.n[j] * grid.n[j].dot(axis).signum();
                        }
                    });
                    axis = sum.normalize_or(n);
                }
                // A point facing across the stacking axis on a sheet of its own (the wall of a
                // bore or slot, the side face of a step, seen between the faces it joins) is no
                // layer of that stack: it stays when enough neighbours share its plane and facing.
                // A stray's normal is tilted at random and its neighbours do not agree.
                if n.dot(axis).abs() < 0.5 && wall_sheet(grid, &keep, i, radius, spacing) {
                    return true;
                }
                if rough && hangs_off_a_sheet(grid, &keep, (x, n), axis, (radius, reach), (same_sheet, off_sheet, full_sheet), spacing) {
                    return false;
                }
                // What is stacked in front of (0) and behind (1) the point: count and summed
                // offset along the surface. Only sheets facing along the axis are layers; the
                // points of a wall between two faces are not.
                let (mut own, mut other) = (0u32, [(0u32, Vec3::ZERO); 2]);
                grid.around(x, reach, |j| {
                    if !keep[j] {
                        return;
                    }
                    let d = grid.p[j] - x;
                    let s = d.dot(axis);
                    let lateral2 = d.length_squared() - s * s;
                    if lateral2 > radius * radius || s.abs() > reach {
                        return;
                    }
                    // The same sheet: near the tangent plane (slopes up to 1:2 count) and
                    // facing the same way.
                    if s.abs() < same_sheet.max(0.5 * lateral2.max(0.0).sqrt()) && grid.n[j].dot(n) > 0.3 {
                        own += 1;
                    } else if s.abs() > other_layer && grid.n[j].dot(axis).abs() >= 0.5 {
                        let o = &mut other[(s < 0.0) as usize];
                        o.0 += 1;
                        o.1 += d - axis * s;
                    }
                });
                let (count, offset) = if other[0].0 >= other[1].0 { other[0] } else { other[1] };
                !(right_above(count, offset, radius) && own as f32 <= STRAY_LAYER_RATIO * (count as f32).min(full_sheet))
            })
            .collect();
        if next == keep {
            break;
        }
        keep = next;
    }
    keep
}

/// A layer goes when it has at most this share of the points of the layer above or below it.
const STRAY_LAYER_RATIO: f32 = 0.6;

/// A point this many noise deviations from the centre of a sheet is no point of it. With 3.0 the
/// test drops 2 % of a plate as rough as a Full-field scan.
const OFF_SHEET_NOISE: f32 = 3.5;

/// Whether the point `(x, n)` of a rough cloud hangs off a sheet that faces its way. The distances
/// of [`dense_layers`] reach so far there that a stray 0.5-1 mm behind the surface finds the near
/// fringe of that surface within them and counts it as a sheet of its own: lines of laser strays
/// stayed, and the mesh went down to them in pits. The noise does not blur the middle of a sheet:
/// where the points facing the same way, on the side of the point that has more of them, have their
/// middle more than `off_sheet` away, only what lies nearer to the point than to that middle is the
/// point's own sheet.
fn hangs_off_a_sheet(grid: &PointGrid, keep: &[bool], (x, n): (Vec3, Vec3), axis: Vec3, (radius, reach): (f32, f32), (same_sheet, off_sheet, full_sheet): (f32, f32, f32), spacing: f32) -> bool {
    // Height along the axis and offset across it.
    let mut near: Vec<(f32, Vec3)> = Vec::new();
    let (mut front, mut behind): (Vec<f32>, Vec<f32>) = (Vec::new(), Vec::new());
    grid.around(x, reach, |j| {
        if !keep[j] || grid.n[j].dot(n) <= 0.3 {
            return;
        }
        let d = grid.p[j] - x;
        let s = d.dot(axis);
        let flat = d - axis * s;
        if flat.length_squared() > radius * radius || s.abs() > reach {
            return;
        }
        near.push((s, flat));
        if s > 0.4 * spacing {
            front.push(s);
        } else if s < -0.4 * spacing {
            behind.push(s);
        }
    });
    let side = if front.len() >= behind.len() { &mut front } else { &mut behind };
    if side.len() < 4 {
        return false;
    }
    let mid = side.len() / 2;
    let centre = *side.select_nth_unstable_by(mid, f32::total_cmp).1;
    if centre.abs() <= off_sheet {
        return false;
    }
    let half = 0.5 * centre.abs();
    let own = near.iter().filter(|(s, flat)| s.abs() < same_sheet.min(half).max(0.5 * flat.length())).count();
    let (mut count, mut offset) = (0u32, Vec3::ZERO);
    for (_, flat) in near.iter().filter(|(s, _)| (s - centre).abs() <= half) {
        count += 1;
        offset += *flat;
    }
    right_above(count, offset, radius) && own as f32 <= STRAY_LAYER_RATIO * (count as f32).min(full_sheet)
}

/// Whether a layer of `count` points with the summed `offset` along the surface lies right above or
/// below the point: it surrounds the point's position; the foot or the top of a step next to it lies
/// to one side (a half disc: 0.42 radius off).
fn right_above(count: u32, offset: Vec3, radius: f32) -> bool {
    count >= 4 && (offset / count as f32).length() < 0.35 * radius
}

/// Whether point `i` lies on a sheet of its own: at least [`WALL_SHEET_MIN`] kept neighbours
/// within `radius` facing within ~50° of it and within `0.5 × spacing` of its tangent plane (a
/// bore of 1.5 mm curves away by 0.1 mm over a millimetre).
fn wall_sheet(grid: &PointGrid, keep: &[bool], i: usize, radius: f32, spacing: f32) -> bool {
    let (x, n) = (grid.p[i], grid.n[i]);
    let mut count = 0u32;
    grid.around(x, radius, |j| {
        if j == i || !keep[j] {
            return;
        }
        let d = grid.p[j] - x;
        if d.length_squared() < radius * radius && grid.n[j].dot(n) > 0.6 && d.dot(n).abs() < 0.5 * spacing {
            count += 1;
        }
    });
    count >= WALL_SHEET_MIN
}

/// Neighbours a wall point needs on its own sheet ([`wall_sheet`]).
const WALL_SHEET_MIN: u32 = 2;

/// Smooths normals with neighbours of similar orientation (bilateral in normal space), keeping
/// creases: a neighbour across an edge (normals > ~40° apart) barely counts.
fn smooth_normals(grid: &mut PointGrid, radius: f32) {
    grid.n = smoothed_from(grid, &grid.n, radius);
}

/// `normals` (one per grid point) smoothed bilaterally over `radius` (see [`smooth_normals`]).
fn smoothed_from(grid: &PointGrid, normals: &[Vec3], radius: f32) -> Vec<Vec3> {
    let r2 = radius * radius;
    (0..grid.p.len())
        .into_par_iter()
        .map(|i| {
            let (x, n0) = (grid.p[i], normals[i]);
            let mut sum = Vec3::ZERO;
            grid.around(x, radius, |j| {
                let d2 = grid.p[j].distance_squared(x);
                if d2 < r2 {
                    let c = normals[j].dot(n0);
                    if c > 0.5 {
                        let s = 1.0 - d2 / r2;
                        let a = (c - 0.5) * 2.0;
                        sum += normals[j] * (s * a * a * grid.w[j]);
                    }
                }
            });
            let s = sum.normalize_or_zero();
            if s == Vec3::ZERO { n0 } else { s }
        })
        .collect()
}

/// [`peel_curled_rims`]: points within this many spacings of a triangle speak for it ...
const CURLED_REACH: f32 = 2.0;
/// ... when they face its way within this cosine (about 78°).
const CURLED_FACING: f32 = 0.2;
/// Smallest piece the cut may leave, in squared point spacings: less is what one or two strays hold.
const PIECE_AREA: f32 = 20.0;

/// The oriented points as they came in, for [`peel_curled_rims`]: also those the layer and outlier
/// filters dropped, with the normals they had before the refit. Both speak for surface the scan has.
fn input_points(cloud: &PointCloud, spacing: f32) -> PointGrid {
    let oriented = |q: &Point3D| {
        let (p, n) = (Vec3::from(q.position), Vec3::from(q.normal).normalize_or_zero());
        (p.is_finite() && n != Vec3::ZERO).then_some((p, n, 1.0))
    };
    PointGrid::new(cloud.points.par_iter().filter_map(oriented).collect(), CURLED_REACH * spacing)
}

/// Whether nearly all normals are the `[0, 0, 1]` a file without normals is read with. The refit copes with
/// that (it needs only the side), but such points cannot say which way a triangle should face.
fn placeholder_normals(cloud: &PointCloud) -> bool {
    let up = cloud.points.par_iter().filter(|q| q.normal == [0.0, 0.0, 1.0]).count();
    up * 20 >= cloud.len() * 19
}

/// [`peel_curled_rims`], then the crumbs go: pieces under `min_triangles` or [`PIECE_AREA`]. A larger piece
/// that hung on curled skin alone is scanned surface: it stays, however small beside the rest.
fn without_curled_rims(vertices: Vec<Vec3>, tris: Vec<[u32; 3]>, points: &PointGrid, spacing: f32, min_triangles: usize) -> (Vec<Vec3>, Vec<[u32; 3]>) {
    let mut tris = peel_curled_rims(&vertices, tris, points, CURLED_REACH * spacing);
    let mut parent: Vec<u32> = (0..vertices.len() as u32).collect();
    fn piece(parent: &mut [u32], mut v: u32) -> u32 {
        while parent[v as usize] != v {
            parent[v as usize] = parent[parent[v as usize] as usize];
            v = parent[v as usize];
        }
        v
    }
    for t in &tris {
        for &v in &t[1..] {
            let (a, b) = (piece(&mut parent, t[0]), piece(&mut parent, v));
            parent[a.max(b) as usize] = a.min(b);
        }
    }
    let mut area = vec![0.0f32; vertices.len()];
    for t in &tris {
        let [a, b, c] = t.map(|i| vertices[i as usize]);
        area[piece(&mut parent, t[0]) as usize] += 0.5 * (b - a).cross(c - a).length();
    }
    let least = area.iter().copied().fold(0.0, f32::max).min(PIECE_AREA * spacing * spacing);
    tris.retain(|t| area[piece(&mut parent, t[0]) as usize] >= least);
    let (vertices, tris, _) = filter_components(vertices, tris, min_triangles, 0.0);
    (vertices, tris)
}

/// Cuts off the skin that curls under at open rims. The field goes on for a spacing or two past the
/// last points of a sheet, and where their normals lean outwards (a rounded edge, noise) its surface
/// turns round there and runs back under the sheet. No point within `reach` faces the way of such a
/// triangle. Where there is no point at all that near, the mesh may as well bridge a gap between points:
/// it stays when points facing its way lie round it a little further out, not all to one side. Of the
/// curled triangles only those connected to an open edge through others like them go, so nothing is opened
/// that was closed (the wall of a pit, the far side of a thin wall), and the cut leaves no nicks.
fn peel_curled_rims(vertices: &[Vec3], tris: Vec<[u32; 3]>, points: &PointGrid, reach: f32) -> Vec<[u32; 3]> {
    let curled: Vec<u32> = (0..tris.len() as u32)
        .into_par_iter()
        .filter(|&t| {
            let [a, b, c] = tris[t as usize].map(|i| vertices[i as usize]);
            let (n, x) = ((b - a).cross(c - a).normalize_or_zero(), (a + b + c) / 3.0);
            let (mut near, mut facing) = (false, false);
            points.around(x, reach, |i| {
                if (points.p[i] - x).length_squared() < reach * reach {
                    near = true;
                    facing = facing || points.n[i].dot(n) > CURLED_FACING;
                }
            });
            if near {
                return !facing;
            }
            let (mut count, mut sum, mut length, wide) = (0, Vec3::ZERO, 0.0, 1.5 * reach);
            points.around(x, wide, |i| {
                let d = points.p[i] - x;
                if points.n[i].dot(n) > CURLED_FACING && d.length_squared() < wide * wide {
                    count += 1;
                    sum += d;
                    length += d.length();
                }
            });
            count < 2 || sum.length() >= 0.7 * length
        })
        .collect();
    let edges = |t: [u32; 3]| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])];
    // Which triangle lies across each edge of a curled one.
    let mut across: HashMap<(u32, u32), Option<u32>> = curled.iter().flat_map(|&t| edges(tris[t as usize])).map(|(a, b)| ((b, a), None)).collect();
    for (t, tri) in tris.iter().enumerate() {
        for e in edges(*tri) {
            if let Some(slot) = across.get_mut(&e) {
                *slot = Some(t as u32);
            }
        }
    }
    let neighbours = |t: u32| edges(tris[t as usize]).map(|(a, b)| across.get(&(b, a)).copied().flatten());
    // What of `set` hangs on an open edge.
    let from_rim = |set: &HashSet<u32>| -> HashSet<u32> {
        let mut reached = HashSet::new();
        let mut queue: Vec<u32> = set.iter().copied().filter(|&t| neighbours(t).contains(&None)).collect();
        while let Some(t) = queue.pop() {
            if reached.insert(t) {
                queue.extend(neighbours(t).into_iter().flatten().filter(|n| set.contains(n) && !reached.contains(n)));
            }
        }
        reached
    };
    let mut gone = from_rim(&curled.iter().copied().collect());
    // The triangles round every vertex the cut can touch.
    let touched: HashSet<u32> = gone.iter().flat_map(|&t| tris[t as usize]).collect();
    let ring: Vec<u32> = (0..tris.len() as u32).into_par_iter().filter(|&t| tris[t as usize].iter().any(|v| touched.contains(v))).collect();
    // No nicks: a triangle two of whose neighbours stay is put back, and so is everything round a vertex
    // where two rims would touch. What then no longer hangs on the rim would be a hole: put back too.
    loop {
        let kept: HashSet<(u32, u32)> = ring.iter().filter(|t| !gone.contains(t)).flat_map(|&t| edges(tris[t as usize])).collect();
        let mut rims: HashMap<u32, u32> = HashMap::new();
        for &(a, b) in &kept {
            if touched.contains(&a) && !kept.contains(&(b, a)) {
                *rims.entry(a).or_default() += 1;
            }
        }
        let stay: HashSet<u32> = gone
            .iter()
            .copied()
            .filter(|&t| {
                let beside = neighbours(t).iter().flatten().filter(|n| !gone.contains(n)).count();
                beside < 2 && !tris[t as usize].iter().any(|v| rims.get(v).is_some_and(|&n| n > 1))
            })
            .collect();
        let next = from_rim(&stay);
        if next.len() == gone.len() {
            break;
        }
        gone = next;
    }
    tris.into_iter().enumerate().filter(|(t, _)| !gone.contains(&(*t as u32))).map(|(_, t)| t).collect()
}

/// Rounds the open edges. Marching cubes only meshes cells whose corners are all known, so the
/// rim of an open surface follows the voxel grid in cell-sized stairs, and a small hole is a
/// square. Every rim vertex is moved towards the middle of its two neighbours along the rim (a
/// few passes), never more than `max_move` in total, which turns the stairs into the line they
/// approximate without moving the rim as a whole.
fn round_open_edges(vertices: &mut [Point3D], tris: &[[u32; 3]], max_move: f32) {
    let mut directed: HashMap<(u32, u32), ()> = HashMap::with_capacity(tris.len() * 3);
    for t in tris {
        for k in 0..3 {
            directed.insert((t[k], t[(k + 1) % 3]), ());
        }
    }
    // Rim edge a -> b: next[a] = b, prev[b] = a. A vertex where two rims touch is left alone.
    let (mut next, mut prev): (HashMap<u32, u32>, HashMap<u32, u32>) = (HashMap::new(), HashMap::new());
    let mut shared: Vec<u32> = Vec::new();
    for &(a, b) in directed.keys() {
        if !directed.contains_key(&(b, a)) {
            if next.insert(a, b).is_some() {
                shared.push(a);
            }
            if prev.insert(b, a).is_some() {
                shared.push(b);
            }
        }
    }
    let rim: Vec<(u32, u32, u32)> = next.iter().filter(|(a, _)| !shared.contains(a)).filter_map(|(&a, &b)| prev.get(&a).map(|&p| (a, p, b))).collect();
    let start: Vec<Vec3> = rim.iter().map(|r| Vec3::from_array(vertices[r.0 as usize].position)).collect();
    for _ in 0..4 {
        let moved: Vec<Vec3> = rim
            .iter()
            .zip(&start)
            .map(|(&(a, p, b), &s)| {
                let at = |i: u32| Vec3::from_array(vertices[i as usize].position);
                let target = at(a) + 0.5 * ((at(p) + at(b)) * 0.5 - at(a));
                s + (target - s).clamp_length_max(max_move)
            })
            .collect();
        for (r, m) in rim.iter().zip(moved) {
            vertices[r.0 as usize].position = m.to_array();
        }
    }
}

/// The RIMLS surface of an oriented point set on its own, for projecting another mesh's vertices
/// onto the data (Make Solid: the Poisson solve blurs the normal field, which pulls the walls of
/// small holes and slots into the opening and rounds relief; its measured vertices are put back
/// onto this surface). Normals are re-fitted and smoothed as in [`reconstruct`]; the points are
/// taken as clean (no outlier passes).
pub(crate) struct DataSurface {
    grid: PointGrid,
    pub(crate) spacing: f32,
    pub(crate) h: f32,
}

impl DataSurface {
    /// `detail`: support radius in point spacings, at least `min_h` mm.
    pub(crate) fn new(points: &[(Vec3, Vec3)], detail: f32, min_h: f32) -> Option<Self> {
        let pts: Vec<(Vec3, Vec3, f32)> = points.iter().filter(|(p, n)| p.is_finite() && n.is_finite() && n.length() > 1e-3).map(|&(p, n)| (p, n.normalize(), 1.0)).collect();
        if pts.len() < 10 {
            return None;
        }
        let probe_cell = {
            let (mn, mx) = pts.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(a, b), e| (a.min(e.0), b.max(e.0)));
            let e = mx - mn;
            ((2.0 * (e.x * e.y + e.y * e.z + e.z * e.x)) / pts.len() as f32).sqrt().max(1e-3) * 4.0
        };
        let spacing = point_spacing(&PointGrid::new(pts.clone(), probe_cell));
        let h = (detail * spacing).max(min_h).max(1e-3);
        let mut grid = PointGrid::new(pts, h);
        refit_normals(&mut grid, 2.5 * spacing);
        smooth_normals(&mut grid, h * 0.75);
        Some(DataSurface { grid, spacing, h })
    }

    fn field(&self) -> Field<'_> {
        Field { grid: &self.grid, h: self.h, sigma_r: 0.5 * self.h, sigma_n: 0.8, iterations: 3, tangential: f32::MAX, side_vote: self.spacing, free_space_test: false, goes_on_reach: 0.0, round_convex: false, fine_h: 0.0, fine_spread: 0.0 }
    }

    /// `x` moved onto the surface along the field gradient (`steps` Newton steps), with the
    /// scatter of the data there ([`Self::scatter`], mm); `None` where the surface is not defined,
    /// the move would exceed `max_move`, the surface there faces away from `normal` by more than
    /// about 60° (another sheet), or the data scatters by more than `max_rms` (noisier than the
    /// solve).
    pub(crate) fn project(&self, x: Vec3, normal: Vec3, steps: usize, max_move: f32, max_rms: f32) -> Option<(Vec3, f32)> {
        let field = self.field();
        let mut y = x;
        for _ in 0..steps.max(1) {
            let (f, g) = field.eval(y, false)?;
            let gl2 = g.length_squared();
            if gl2 < 1e-8 {
                return None;
            }
            if normal != Vec3::ZERO && g.dot(normal) < 0.5 * gl2.sqrt() * normal.length() {
                return None;
            }
            y -= g * (f / gl2);
        }
        if y.distance(x) > max_move {
            return None;
        }
        let rms = self.scatter(y, normal);
        (rms <= max_rms).then_some((y, rms))
    }

    /// Weighted RMS residual (mm) of the same-facing points within the support radius of `x`
    /// about a quadric height field over the tangent plane at `x` (`normal`), weighted as the
    /// field weighs them: the noise of the data there, without its curvature (a 1.5 mm bore is
    /// curved, not noisy). 0 with too few points for the fit.
    fn scatter(&self, x: Vec3, normal: Vec3) -> f32 {
        let g = &self.grid;
        let h2 = self.h * self.h;
        let n = normal.normalize_or_zero();
        if n == Vec3::ZERO {
            return f32::MAX;
        }
        let (eu, ev) = n.any_orthonormal_pair();
        // Weighted normal equations of the fit z = c · (u², uv, v², u, v, 1), and Σ w z²: the
        // residual follows from them without keeping the rows.
        let mut ata = [[0f64; 6]; 6];
        let mut atb = [0f64; 6];
        let (mut zz, mut sw, mut rows) = (0f64, 0f64, 0usize);
        g.around(x, self.h, |i| {
            let d = g.p[i] - x;
            let d2 = d.length_squared();
            if d2 < h2 && g.n[i].dot(n) > 0.5 {
                let t = 1.0 - d2 / h2;
                let w = (t * t * t * t) as f64;
                let (u, v, z) = (d.dot(eu) as f64, d.dot(ev) as f64, d.dot(n) as f64);
                let a = [u * u, u * v, v * v, u, v, 1.0];
                for r in 0..6 {
                    atb[r] += w * a[r] * z;
                    for c in 0..6 {
                        ata[r][c] += w * a[r] * a[c];
                    }
                }
                zz += w * z * z;
                sw += w;
                rows += 1;
            }
        });
        // Too few points to tell noise from shape (a sparse bore wall): no evidence against it.
        if rows < 7 || sw <= 0.0 {
            return 0.0;
        }
        // A small Tikhonov term on every coefficient so a strip of points along one direction stays
        // solvable (its residual is then taken as it comes).
        let mut reg = ata;
        for (r, row) in reg.iter_mut().enumerate() {
            row[r] += 1e-9 * (1.0 + ata[r][r]);
        }
        let Some(c) = solve6(reg, atb) else { return 0.0 };
        // Σ w (z - a·c)² = Σ w z² - 2 c·(Aᵀ W z) + cᵀ (Aᵀ W A) c.
        let mut quad = 0f64;
        for r in 0..6 {
            for k in 0..6 {
                quad += c[r] * ata[r][k] * c[k];
            }
        }
        let lin: f64 = c.iter().zip(&atb).map(|(a, b)| a * b).sum();
        ((zz - 2.0 * lin + quad).max(0.0) / sw).sqrt() as f32
    }
}

/// Solves the 6 x 6 system `a x = b` (Gaussian elimination with partial pivoting).
fn solve6(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for col in 0..6 {
        let piv = (col..6).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[piv][col].abs() < 1e-14 {
            return None;
        }
        a.swap(col, piv);
        b.swap(col, piv);
        for r in col + 1..6 {
            let f = a[r][col] / a[col][col];
            for c in col..6 {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = [0f64; 6];
    for r in (0..6).rev() {
        let s: f64 = (r + 1..6).map(|c| a[r][c] * x[c]).sum();
        x[r] = (b[r] - s) / a[r][r];
    }
    Some(x)
}

/// Reconstructs a welded triangle mesh from an oriented point cloud (see the module docs).
/// Points without a usable normal are ignored; `confidence` (observation count) weights them.
pub fn reconstruct(cloud: &PointCloud, config: &SurfaceConfig) -> (Mesh, SurfaceStats) {
    let mut stats = SurfaceStats { input_points: cloud.len(), ..Default::default() };
    let Some((grid, spacing, h)) = field_points(cloud, config, &mut stats) else { return (Mesh::new(), stats) };
    let field = Field::for_reconstruct(&grid, spacing, h, config);
    let lookup = corner_values(&field, config.cell_mm, spacing, &mut stats);
    let c = config.cell_mm;
    // ---- marching cubes over cells whose 8 corners are all known.
    let cells: Vec<IVec3> = {
        let mut v: Vec<IVec3> = lookup.keys().copied().collect();
        v.par_sort_unstable_by_key(|k| (k.x, k.y, k.z));
        v
    };
    let per_cell: Vec<(Vec<(IVec3, u8, Vec3)>, Vec<[(IVec3, u8); 3]>)> = cells
        .par_chunks(4096)
        .map(|chunk| {
            let mut verts = Vec::new();
            let mut tris = Vec::new();
            for &cell in chunk {
                let mut v = [0f32; 8];
                let mut idx = 0usize;
                let mut known = true;
                for (i, o) in CORNERS.iter().enumerate() {
                    match lookup.get(&(cell + IVec3::from_array(*o))) {
                        Some(&val) => {
                            v[i] = val;
                            if val < 0.0 {
                                idx |= 1 << i;
                            }
                        }
                        None => {
                            known = false;
                            break;
                        }
                    }
                }
                if !known || EDGE_TABLE[idx] == 0 {
                    continue;
                }
                let mut ek = [(IVec3::ZERO, 0u8); 12];
                for (e, &(a, b, axis)) in EDGES.iter().enumerate() {
                    if EDGE_TABLE[idx] & (1 << e) == 0 {
                        continue;
                    }
                    let ca = cell + IVec3::from_array(CORNERS[a]);
                    ek[e] = (ca, axis as u8);
                    // Each grid edge is emitted by the cell that owns its lower corner's... any
                    // cell: duplicates are welded below.
                    let (va, vb) = (v[a], v[b]);
                    let t = (va / (va - vb)).clamp(1e-3, 1.0 - 1e-3);
                    let mut p = ca.as_vec3();
                    p[axis as usize] += t;
                    verts.push((ca, axis as u8, p * c));
                }
                let row = &TRI_TABLE[idx];
                let mut t = 0;
                while t < 16 && row[t] >= 0 {
                    tris.push([ek[row[t] as usize], ek[row[t + 2] as usize], ek[row[t + 1] as usize]]);
                    t += 3;
                }
            }
            (verts, tris)
        })
        .collect();

    // ---- weld by grid edge.
    let mut verts: Vec<(IVec3, u8, Vec3)> = Vec::new();
    let mut tri_keys = Vec::new();
    for (v, t) in per_cell {
        verts.extend(v);
        tri_keys.extend(t);
    }
    let key = |k: &(IVec3, u8)| (k.0.x, k.0.y, k.0.z, k.1);
    verts.par_sort_unstable_by_key(|e| (e.0.x, e.0.y, e.0.z, e.1));
    verts.dedup_by_key(|e| (e.0.x, e.0.y, e.0.z, e.1));
    let find = |k: &(IVec3, u8)| verts.binary_search_by_key(&key(k), |e| (e.0.x, e.0.y, e.0.z, e.1)).expect("edge vertex") as u32;
    let tris: Vec<[u32; 3]> = tri_keys.par_iter().map(|t| [find(&t[0]), find(&t[1]), find(&t[2])]).filter(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2]).collect();

    // ---- project vertices onto the surface; the gradient there is the vertex normal.
    let max_move = 0.9 * c;
    let projected: Vec<(Vec3, Vec3)> = verts
        .par_iter()
        .map(|&(_, _, start)| {
            let mut x = start;
            let mut normal = Vec3::ZERO;
            for _ in 0..config.projection_steps {
                let Some((f, g)) = field.eval(x, false) else { break };
                let gl2 = g.length_squared();
                if gl2 < 1e-8 {
                    break;
                }
                normal = g / gl2.sqrt();
                let next = x - g * (f / gl2);
                // Stay near the cell the vertex came from (no jumping across thin walls).
                x = start + (next - start).clamp_length_max(max_move);
            }
            if normal == Vec3::ZERO {
                if let Some((_, g)) = field.eval(x, false) {
                    normal = g.normalize_or_zero();
                }
            }
            (x, normal)
        })
        .collect();

    let positions: Vec<Vec3> = projected.iter().map(|p| p.0).collect();
    let normals_by_old: Vec<Vec3> = projected.iter().map(|p| p.1).collect();
    // filter_components renumbers vertices; carry the normals through by position order.
    let (mut positions_kept, mut tris, dropped) = filter_components(positions.clone(), tris, config.min_component_triangles, config.min_component_fraction);
    stats.dropped_components = dropped;
    if config.peel_rims && !placeholder_normals(cloud) {
        let marched = tris.len();
        (positions_kept, tris) = without_curled_rims(positions_kept, tris, &input_points(cloud, spacing), spacing, config.min_component_triangles);
        stats.peeled_triangles = marched - tris.len();
    }
    let color = ColorRgba::new(210, 215, 225, 255);
    // Map kept positions back to their normals (filter_components keeps first-use order of the
    // surviving vertices, so a lookup by exact position is unambiguous enough; ties share normals).
    let index: HashMap<[u32; 3], usize> = positions.iter().enumerate().map(|(i, p)| (p.to_array().map(f32::to_bits), i)).collect();
    let vertices: Vec<Point3D> = positions_kept
        .into_iter()
        .map(|p| {
            let n = index.get(&p.to_array().map(f32::to_bits)).map(|&i| normals_by_old[i]).unwrap_or(Vec3::Z);
            Point3D { position: p.to_array(), normal: n.to_array(), color, confidence: 1.0 }
        })
        .collect();
    let mut vertices = vertices;
    round_open_edges(&mut vertices, &tris, 0.6 * c);
    let mut tris = tris;
    let original = tris.len();
    for _ in 0..config.refine_levels {
        let before = tris.len();
        if before as f32 > REFINE_MAX_GROWTH / 2.0 * original as f32 {
            break;
        }
        tris = refine_curved_edges(&mut vertices, &tris, &field, REFINE_TOLERANCE * c, REFINE_ANGLE_DEG.to_radians().cos());
        if tris.len() == before {
            break;
        }
    }
    let triangles = tris.into_iter().map(|t| Triangle::new(t[0], t[1], t[2])).collect();
    let mut mesh = Mesh::from_geometry(vertices, triangles);
    mesh.update_bbox();
    (mesh, stats)
}

/// Marks the points with another layer facing the same way right in front of or behind them:
/// a point of it within half a spacing of the line along the normal, [`STACK_GAP`] away. Laser-line
/// strays (0.6-1.0 mm behind the surface) and ghost layers are such layers, relief is not: its top
/// and its floor lie side by side, at most [`STACK_GAP`]`.0` apart where a flank has no points.
fn stacked_layers(grid: &PointGrid, spacing: f32) -> Vec<bool> {
    if trace::skipped("field: stacked layers") {
        return vec![false; grid.p.len()];
    }
    let lateral = 0.5 * spacing;
    (0..grid.p.len())
        .into_par_iter()
        .map(|i| {
            let (x, n) = (grid.p[i], grid.n[i]);
            let mut found = false;
            grid.around(x, STACK_GAP.1, |j| {
                if found || j == i || grid.n[j].dot(n) < 0.7 {
                    return;
                }
                let d = grid.p[j] - x;
                let along = d.dot(n);
                if along.abs() >= STACK_GAP.0 && along.abs() <= STACK_GAP.1 && d.length_squared() - along * along < lateral * lateral {
                    found = true;
                }
            });
            found
        })
        .collect()
}

/// Layers this far apart (mm) count as stacked ([`stacked_layers`]).
const STACK_GAP: (f32, f32) = (0.5, 1.6);

/// The weighted spread (mm) of the plane offsets `(x - p)·n` of the points `candidates` within `h`
/// of `x` that face within [`LAYER_FACING`] of `gn`: the layers of relief stand apart, the points
/// of a plain or gently curved surface agree. `None` without such points or where one of them is
/// marked as stacked ([`stacked_layers`]).
fn layer_spread(g: &PointGrid, x: Vec3, gn: Vec3, h: f32, candidates: impl Iterator<Item = usize>, normals: &[Vec3]) -> Option<f32> {
    let inv_h2 = 1.0 / (h * h);
    let (mut sw, mut s1, mut s2) = (0.0f32, 0.0f32, 0.0f32);
    for i in candidates {
        let n = normals[i];
        if n.dot(gn) < LAYER_FACING {
            continue;
        }
        let d = x - g.p[i];
        let t = 1.0 - d.length_squared() * inv_h2;
        if t <= 0.0 {
            continue;
        }
        if g.stacked.get(i).copied().unwrap_or(false) {
            return None;
        }
        let w = g.w[i] * t * t * t * t;
        let fx = d.dot(n);
        sw += w;
        s1 += w * fx;
        s2 += w * fx * fx;
    }
    (sw > 1e-12).then(|| {
        let mean = s1 / sw;
        (s2 / sw - mean * mean).max(0.0).sqrt()
    })
}

/// The median [`layer_spread`] at the cloud's own points (up to 20 000 of them, each with its own
/// normal): how far the layers of this surface spread where it has no relief. On the synthetic
/// domes with 0.05 / 0.1 mm noise it is twice the noise deviation the outlier pass measures
/// (correlated noise: a point's neighbours share most of its offset), and the relief test fired
/// at a third of all evaluations there; on the relief plate it is about the noise deviation.
fn typical_layer_spread(grid: &PointGrid, h: f32) -> f32 {
    let step = grid.p.len().div_ceil(20_000).max(1);
    let mut v: Vec<f32> = (0..grid.p.len())
        .into_par_iter()
        .step_by(step)
        .filter_map(|i| {
            let x = grid.p[i];
            let mut near = Vec::new();
            grid.around(x, h, |j| near.push(j));
            layer_spread(grid, x, grid.n[i], h, near.into_iter(), &grid.n)
        })
        .collect();
    if v.is_empty() {
        return 0.0;
    }
    let mid = v.len() / 2;
    v.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
    v[mid]
}

/// [`Field::fine_spread`] for the comparison scale `noise` (mm, [`PointGrid::noise`]).
fn relief_spread(noise: f32) -> f32 {
    (RELIEF_SPREAD_NOISE * noise).max(RELIEF_SPREAD_MIN)
}

/// Splits every edge whose vertex normals are further apart than the angle whose cosine is
/// `min_cos` and whose midpoint lies more than `tol` (mm) off the implicit surface; the new vertex
/// goes onto the surface (Newton steps along the gradient, no further from the midpoint than
/// [`REFINE_ARC`] times the sag of a circular arc through the ends with their normals, nor than
/// half the edge, facing like the edge's ends) and each triangle is split by the number of its split
/// edges (two halves, a triangle and a quad cut along its shorter diagonal, or four). Boundary
/// edges are split like any other: the rim keeps its loop, only with more vertices. Returns the
/// new triangles; the new vertices are appended to `vertices`.
fn refine_curved_edges(vertices: &mut Vec<Point3D>, tris: &[[u32; 3]], field: &Field, tol: f32, min_cos: f32) -> Vec<[u32; 3]> {
    let key = |a: u32, b: u32| if a < b { (a, b) } else { (b, a) };
    let mut edges: Vec<(u32, u32)> = tris.iter().flat_map(|t| [key(t[0], t[1]), key(t[1], t[2]), key(t[2], t[0])]).collect();
    edges.par_sort_unstable();
    edges.dedup();
    let at = |i: u32| Vec3::from_array(vertices[i as usize].position);
    let nrm = |i: u32| Vec3::from_array(vertices[i as usize].normal);
    let split: Vec<Option<(Vec3, Vec3)>> = edges
        .par_iter()
        .map(|&(a, b)| {
            let (na, nb) = (nrm(a), nrm(b));
            if na.dot(nb) > min_cos {
                return None;
            }
            let (pa, pb) = (at(a), at(b));
            let m = 0.5 * (pa + pb);
            // At most REFINE_ARC times the sag of a circular arc through both ends with their normals
            // (a smooth surface between them lies about that far off the chord), and at most half
            // the edge: a field's dip at the foot of a step (0.15 mm on the synthetic ribs) is not
            // sampled into a pit.
            let half = 0.5 * pa.distance(pb);
            let limit = (REFINE_ARC * half * (0.25 * na.dot(nb).clamp(-1.0, 1.0).acos()).tan()).min(half);
            let mut y = m;
            for _ in 0..3 {
                let (f, g) = field.eval(y, false)?;
                let gl2 = g.length_squared();
                if gl2 < 1e-8 {
                    return None;
                }
                y = m + (y - g * (f / gl2) - m).clamp_length_max(limit);
            }
            // The vertex must end on the surface: the last update has not been evaluated yet, and
            // a vertex the arc limit stopped short of the zero level set lies neither on the chord
            // nor on the field (measured: on bore walls, pilot recesses and louvres it widened the
            // openings by 0.1-0.5 mm and capped a louvre; with this check they are back at the old
            // widths).
            let (f, g) = field.eval(y, false)?;
            let gl = g.length();
            if gl < 1e-4 || (f / gl).abs() > REFINE_ON_SURFACE * tol {
                return None;
            }
            let normal = g / gl;
            if normal.dot(na + nb) <= 0.0 || y.distance(m) <= tol {
                return None;
            }
            Some((y, normal))
        })
        .collect();
    let color = vertices.first().map_or(ColorRgba::new(210, 215, 225, 255), |v| v.color);
    let mut index: HashMap<(u32, u32), u32> = HashMap::new();
    for (e, s) in edges.iter().zip(&split) {
        if let Some((p, n)) = s {
            index.insert(*e, vertices.len() as u32);
            vertices.push(Point3D { position: p.to_array(), normal: n.to_array(), color, confidence: 1.0 });
        }
    }
    if index.is_empty() {
        return tris.to_vec();
    }
    let pos = |i: u32| Vec3::from_array(vertices[i as usize].position);
    let mut out = Vec::with_capacity(tris.len() + 3 * index.len());
    for t in tris {
        let m: [Option<u32>; 3] = [0, 1, 2].map(|k| index.get(&key(t[k], t[(k + 1) % 3])).copied());
        match m {
            [None, None, None] => out.push(*t),
            [Some(ab), Some(bc), Some(ca)] => out.extend([[t[0], ab, ca], [ab, t[1], bc], [ca, bc, t[2]], [ab, bc, ca]]),
            _ => {
                let count = m.iter().flatten().count();
                if count == 1 {
                    // Rotated so the split edge is (a, b): two halves, same winding.
                    let k = m.iter().position(Option::is_some).expect("one split edge");
                    let (a, b, c, s) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3], m[k].expect("split"));
                    out.extend([[a, s, c], [s, b, c]]);
                } else {
                    // Rotated so the split edges are (a, b) and (b, c): the corner triangle at b and
                    // the quad a, s1, s2, c along its shorter diagonal.
                    let k = (0..3).find(|&k| m[k].is_some() && m[(k + 1) % 3].is_some()).expect("two adjacent split edges");
                    let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
                    let (s1, s2) = (m[k].expect("split"), m[(k + 1) % 3].expect("split"));
                    out.push([s1, b, s2]);
                    if pos(a).distance_squared(pos(s2)) <= pos(s1).distance_squared(pos(c)) {
                        out.extend([[a, s1, s2], [a, s2, c]]);
                    } else {
                        out.extend([[a, s1, c], [s1, s2, c]]);
                    }
                }
            }
        }
    }
    out
}

/// The support radius is at least this many times the noise of the cloud's smoother part
/// ([`sheet_noise_range`]): a point's own error has to average out over the points within it. In a
/// Standard Full-field cloud (0.25 mm noise, spacing ~0.6 mm) 2.65 mm instead of 1.85; no change
/// below 0.1 mm of noise.
const SUPPORT_NOISE: f32 = 14.0;
/// ... but at most this many times the radius the point spacing asks for: a High Detail Full-field
/// scan is dense and rough, and 14 times its noise flattens curves and pushes the surface outwards.
/// A compromise (docs/reports/2026-12-23-mesh-own-recordings.md, "Review"): on two such scans with a
/// laser scan of the same part as the reference the surface lies nowhere too far in or out at 2.1;
/// 1.85 leaves more pits, 2.5 costs more surface at the rims and lies 0.005 mm further out.
const MAX_SUPPORT_REACH: f32 = 2.1;

/// How far behind the surface (mm, from and to) [`behind_strays`] looks for strays, as in Make Solid.
const STRAY_MM: (f32, f32) = (0.4, 1.6);

/// The oriented points the field is built over (layer filter, normal refit and smoothing, outlier
/// passes), with the point spacing and the support radius; `None` with too few usable points.
fn field_points(cloud: &PointCloud, config: &SurfaceConfig, stats: &mut SurfaceStats) -> Option<(PointGrid, f32, f32)> {
    let pts: Vec<(Vec3, Vec3, f32)> = cloud
        .points
        .par_iter()
        .filter_map(|p| {
            let pos = Vec3::from_array(p.position);
            let n = Vec3::from_array(p.normal);
            let len = n.length();
            let w = if p.confidence.is_finite() && p.confidence > 0.0 { p.confidence.min(9.0).sqrt() } else { 1.0 };
            (pos.is_finite() && n.is_finite() && len > 1e-3).then(|| (pos, n / len, w))
        })
        .collect();
    if pts.len() < 10 || !(config.cell_mm > 0.0) {
        return None;
    }
    // A first grid only to measure the spacing.
    let probe_cell = {
        let (mn, mx) = pts.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(a, b), e| (a.min(e.0), b.max(e.0)));
        // About 4 points per cell for a surface: area / n per point.
        let area = {
            let e = mx - mn;
            2.0 * (e.x * e.y + e.y * e.z + e.z * e.x)
        };
        (area / pts.len() as f32).sqrt().max(1e-3) * 4.0
    };
    let spacing = point_spacing(&PointGrid::new(pts.clone(), probe_cell));
    stats.point_spacing_mm = spacing;
    let reach = (config.detail * spacing).max(1.5 * config.cell_mm).max(1e-3);
    let (smooth_noise, layer_noise) = {
        let (pos, normals): (Vec<Vec3>, Vec<Vec3>) = pts.iter().map(|p| (p.0, p.1)).unzip();
        sheet_noise_range(&pos, &normals)
    };
    let h = if trace::skipped("field: support radius") { reach } else { reach.max((SUPPORT_NOISE * smooth_noise).min(MAX_SUPPORT_REACH * reach)) };
    stats.layer_noise_mm = layer_noise;
    stats.support_radius_mm = h;
    let mut grid = PointGrid::new(pts, h);
    let given = grid.p.len();
    if config.outlier_sigma > 0.0 {
        trace::step("field: input", || grid.p.iter().copied().zip(grid.n.iter().copied()));
        // In a rough cloud the layer filter's distances grow past the strays closest behind the
        // surface: the stray test, which knows the noise, takes those.
        if config.drop_strays && layer_gap(STRAY_MM.0, layer_noise) > STRAY_MM.0 && !trace::skipped("field: strays") {
            let points: Vec<(Vec3, Vec3)> = grid.p.iter().copied().zip(grid.n.iter().copied()).collect();
            let stray = behind_strays(&points, 2.0, STRAY_MM.0, STRAY_MM.1);
            stats.dropped_strays = stray.iter().filter(|s| **s).count();
            if stray.contains(&true) {
                grid = grid.subset(|i| !stray[i], h);
            }
            trace::step("field: strays", || grid.p.iter().copied().zip(grid.n.iter().copied()));
        }
        let keep = if trace::skipped("field: dense layers") { vec![true; grid.p.len()] } else { dense_layers(&grid, 1.5 * spacing, 1.25 * reach, spacing, layer_noise) };
        let kept: Vec<(Vec3, Vec3, f32)> = (0..grid.p.len()).filter(|&i| keep[i]).map(|i| (grid.p[i], grid.n[i], grid.w[i])).collect();
        stats.removed_outliers = given - kept.len();
        if kept.len() < grid.p.len() {
            grid = PointGrid::new(kept, h);
        }
        trace::step("field: dense layers", || grid.p.iter().copied().zip(grid.n.iter().copied()));
    }
    if config.relief_kernel > 0.0 && config.outlier_sigma > 0.0 {
        // The refit fits a plane over 2.5 spacings, which straddles the levels of relief narrower
        // than that and tilts the normals at a stroke's edges towards the plate; the input normals
        // keep the step (30-50° at the edges of the synthetic strokes). Smoothed only among similar
        // ones, they keep it and lose most of their noise.
        grid.nr = smoothed_from(&grid, &grid.n, RELIEF_NORMAL_RADIUS * spacing);
    }
    if config.refit_normals {
        refit_normals(&mut grid, 2.5 * spacing);
    }
    for _ in 0..config.normal_passes {
        smooth_normals(&mut grid, h * 0.75);
    }
    // Points far off the surface their neighbours agree on (dark ink, glints: scattered depth)
    // fold the mesh into small tunnels; drop them and refit.
    let mut noise = 0.0;
    if config.relief_kernel > 0.0 && config.outlier_sigma > 0.0 {
        // For the outlier pass's second look with the relief field.
        grid.stacked = stacked_layers(&grid, spacing);
    }
    // The relief test compares with the larger of the noise and the typical layer spread (below).
    let typical_before = if config.relief_kernel > 0.0 && config.outlier_sigma > 0.0 { typical_layer_spread(&grid, h) } else { 0.0 };
    if config.outlier_sigma > 0.0 {
        let probe = Field { grid: &grid, h, sigma_r: 0.5 * h, sigma_n: 0.8, iterations: config.robust_iterations, tangential: f32::MAX, side_vote: spacing, free_space_test: false, goes_on_reach: 0.0, round_convex: false, fine_h: 0.0, fine_spread: 0.0 };
        let mut offs: Vec<f32> = grid.p.par_iter().enumerate().map(|(i, &p)| probe.eval_excluding(p, false, i).map_or(f32::MAX, |(f, _)| f.abs())).collect();
        let mut sorted: Vec<f32> = offs.iter().copied().filter(|v| v.is_finite() && *v < f32::MAX).collect();
        if sorted.len() > 100 {
            let mid = sorted.len() / 2;
            sorted.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
            // 1.4826 × median |offset| estimates the standard deviation of the noise.
            noise = 1.4826 * sorted[mid];
            let limit = if trace::skipped("field: outliers") { f32::INFINITY } else { (config.outlier_sigma * noise).max(0.25 * spacing) };
            // A point of relief narrower than the kernel (the floor of an engraving, the top of a
            // stroke) lies off the plain field by a good part of the relief's height: measured
            // again with the relief field, it is on its surface. A point off on its own (a stray,
            // a glint) has no layer of its own around it and stays off.
            if config.relief_kernel > 0.0 {
                let fine = Field { fine_h: config.relief_kernel * h, fine_spread: relief_spread(noise.max(typical_before)), ..probe };
                offs = offs.par_iter().enumerate().map(|(i, &o)| if o > limit && o < f32::MAX { fine.eval_excluding(grid.p[i], false, i).map_or(o, |(f, _)| f.abs()) } else { o }).collect();
            }
            let removed = offs.iter().filter(|&&o| o > limit).count();
            stats.removed_outliers += removed;
            if removed > 0 {
                grid = grid.subset(|i| offs[i] <= limit, h);
            }
        }
        trace::step("field: outliers", || grid.p.iter().copied().zip(grid.n.iter().copied()));
    }
    grid.noise = noise;
    if config.relief_kernel > 0.0 && noise > 0.0 {
        grid.stacked = stacked_layers(&grid, spacing);
        grid.noise = noise.max(typical_layer_spread(&grid, h));
    }
    if config.round_convex_edges {
        let mut nb = grid.nt.clone();
        for _ in 0..config.normal_passes {
            nb = smoothed_from(&grid, &nb, h * 0.75);
        }
        grid.nb = nb;
    }
    if config.sparse_faces {
        grid.tan = local_tangential(&grid, spacing, Field::for_reconstruct(&grid, spacing, h, config).tangential);
    }
    Some((grid, spacing, h))
}

/// The field's value at every grid corner (side `cell`) a crossing cell near the points can need;
/// corners where the surface is not defined are left out.
fn corner_values(field: &Field, cell: f32, spacing: f32, stats: &mut SurfaceStats) -> HashMap<IVec3, f32> {
    let corners = band_corners(field.grid, cell, spacing);
    stats.evaluated_corners = corners.len();
    let values: Vec<f32> = corners.par_iter().map(|k| field.eval_corner(k.as_vec3() * cell).map_or(f32::NAN, |(f, _)| f)).collect();
    stats.known_corners = values.iter().filter(|v| !v.is_nan()).count();
    corners.into_iter().zip(values).filter(|(_, v)| !v.is_nan()).collect()
}

/// The grid corners (side `cell`) around every point, within the band a crossing cell can need,
/// sorted.
fn band_corners(grid: &PointGrid, cell: f32, spacing: f32) -> Vec<IVec3> {
    let c = cell;
    let band = (2.0f32).max(1.0 + spacing / c).ceil() as i32;
    let mut corners: Vec<IVec3> = grid
        .p
        .par_iter()
        .flat_map_iter(|p| {
            let base = (*p / c).floor().as_ivec3();
            (-band + 1..=band).flat_map(move |z| (-band + 1..=band).flat_map(move |y| (-band + 1..=band).map(move |x| base + IVec3::new(x, y, z))))
        })
        .collect();
    corners.par_sort_unstable_by_key(|k| (k.x, k.y, k.z));
    corners.dedup();
    corners
}

#[cfg(test)]
#[path = "implicit_tests.rs"]
mod implicit_tests;

#[cfg(test)]
mod spacing_tests {
    use super::*;

    /// A plane sampled at two densities, half of the points each (pitch 0.5 mm for x < 0, 0.4 mm
    /// beyond, jittered by ±0.1 mm), like a merged model where two passes overlap.
    fn two_density_plane() -> Vec<(Vec3, Vec3, f32)> {
        let jitter = |i: i32, j: i32, k: i32| ((((i * 7919 + j * 104_729 + k * 15_485_863) as f32).sin() * 43_758.545).fract() - 0.5) * 0.2;
        let mut pts = Vec::new();
        for (pitch, cols, rows, x0) in [(0.5f32, 150, 240, -75.0f32), (0.4, 120, 300, 0.0)] {
            for i in 0..cols {
                for j in 0..rows {
                    let (x, y) = (x0 + i as f32 * pitch + jitter(i, j, 1), j as f32 * pitch + jitter(i, j, 2));
                    pts.push((Vec3::new(x, y, 0.0), Vec3::Z, 1.0));
                }
            }
        }
        pts
    }

    #[test]
    fn spacing_does_not_jump_when_a_few_points_go() {
        // The Revo scans' merged model gave 0.65 mm, and 0.64 mm with 64 marker-fill points fewer
        // (of 310 000): the support radius went from 2.0 to 1.9 mm and the laser-line lattice
        // suppression flipped. A step sample's median sits between the two densities' modes there.
        let pts = two_density_plane();
        let spacing = |p: &[(Vec3, Vec3, f32)]| point_spacing(&PointGrid::new(p.to_vec(), 2.0));
        let all = spacing(&pts);
        let mut worst = 0f32;
        for drop in [16usize, 64, 200] {
            for from in [0usize, pts.len() / 3, pts.len() - drop] {
                let mut fewer = pts.clone();
                fewer.drain(from..from + drop);
                let s = spacing(&fewer);
                worst = worst.max((s / all - 1.0).abs());
            }
        }
        eprintln!("spacing {all:.4} mm, worst change {:.3} % with a few points fewer", 100.0 * worst);
        assert!(worst < 0.002, "spacing {all} moves by {:.2} % when a few of {} points go", 100.0 * worst, pts.len());
        assert!((0.4..0.5).contains(&all), "spacing {all}");
    }
}

