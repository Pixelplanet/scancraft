//! Removal of small handles after extraction: cut the surface around a handle and cap the holes.
//!
//! Make Solid's solve invents tunnels where the data stops (the rim lip, the flank of a boss).
//! They are handles of a few millimetres, and no choice of solve parameters removes them without
//! wrecking measured detail. This module finds them on the extracted mesh and removes them
//! topologically:
//!
//! 1. A small ball around a vertex is tested for *local* genus: the triangles with all vertices
//!    inside it form a patch whose Euler characteristic and boundary loops give
//!    `g = (2 − χ − b) / 2`. A patch with `g > 0` contains a handle.
//! 2. At such a place the triangles inside the ball are removed and every boundary loop is capped.
//!    Removing a handle's ball leaves an annulus, so the caps close the tunnel's two mouths and the
//!    genus drops by one; a piece of a plain sheet leaves a disk whose cap restores it. The caps
//!    are a **minimum-weight triangulation** of the loop (the same Liepa dynamic programme the
//!    hole filler uses, [`crate::holes::dp_triangulate`]), not a centroid fan: the fan folded on a
//!    concave loop. The patch is tested against the surface around it and the cut is refused if it
//!    would pass through it. On a loop that is not planar the minimum-weight triangulation can
//!    still fold over itself (or the two mouths' caps can cross); those touches lie inside the
//!    closed surface and the finish stage's relaxer removes them. Measured: refusing folded caps
//!    would lose four of the five tunnels the surgery closes on the real shell.
//! 3. The operation is kept only when the whole mesh's genus drops, no component is separated and
//!    the result stays watertight and manifold — watertightness by construction (every boundary
//!    edge is capped exactly once and a loop vertex on two loops is refused), manifoldness on a
//!    local fan check at the loop vertices — and only when the removed surface is mostly
//!    *unmeasured* (the solve's own invention), so a real bore that the scanner saw stays open.
//!    A bore the user marked to keep open is unmeasured too (its wall is the solve's), so every
//!    cut that would reach a kept-open site is skipped as well.
//!
//! A handle longer than the first patch ball (a tunnel along a rim) never shows its genus inside
//! it, so later rounds re-detect with `wide_patch_radius_mm` (8 mm, the first round 4.5 mm). Each
//! round ranks its candidate clusters by the share of mesh vertices around them that lies on
//! measured surface before any ball is cut: with the wide patch the hopeless boss sites are found
//! first otherwise and eat the attempt budget before the rim slits are reached.
//!
//! **Cost:** an attempt only looks at the ball's neighbourhood. The triangle centroid grid, the
//! edge index and the measured-sample grid are built once per run; a cut removes the triangles the
//! grid reports, reads the boundary from the edge index and measures χ on the local patch. The
//! global component check runs only for a cut that already lowers the genus and passes the share
//! guard. On the real input the surgery adds a few seconds instead of half a minute.

use super::cleanup;
use super::grid::{cell_key, FxMap, PointGrid};
use super::holes::KeepOpenSite;
use crate::holes::{dp_triangulate, DP_MAX_EDGES};
use glam::{DVec3, IVec3, Vec3};
use rayon::prelude::*;
use std::collections::{HashMap, HashSet};

#[derive(Clone, Debug)]
pub struct SurgeryConfig {
    /// Radius of the local-genus test (mm); a handle has to fit inside the ball.
    pub patch_radius_mm: f32,
    /// Radius of the local-genus test in every round after the first (mm). A handle longer than
    /// the first ball only shows its genus in a wider one; 0 keeps `patch_radius_mm`.
    pub wide_patch_radius_mm: f32,
    /// Test every `stride`-th vertex.
    pub stride: usize,
    /// Radii of the cut ball tried at a handle, in order (mm).
    pub cut_radii_mm: Vec<f32>,
    /// A cut is refused when more than this share of the removed vertices lies on measured
    /// surface (nearest measured sample within `measured_mm`). On the real shell the invented
    /// tunnels the surgery removes have a share of 0.12-0.25; the lowest share of a real
    /// through-hole cut on the synthetic scenes is 0.34 (a plate scanned from one side, where
    /// the bore wall is not seen) and 0.44 from two sides. 0.30 sits between, so the rule is
    /// learned from both the real scans and the synthetic through-hole scenes, not fitted to one.
    pub max_measured_share: f32,
    /// Distance from a vertex to a measured sample that counts as measured surface (mm).
    pub measured_mm: f32,
    /// Stop after this many ball cuts (kept or refused).
    pub max_attempts: usize,
    /// Components of at most this many triangles left by a cut are dropped like
    /// `topo::filter_components` drops fragments; a cut that leaves a bigger second component is
    /// refused.
    pub max_fragment_triangles: usize,
    /// Stop when the total genus is at most this.
    pub target_genus: i64,
    /// Detection rounds: after the first batch of cuts the surface is tested again.
    pub rounds: usize,
}

impl Default for SurgeryConfig {
    fn default() -> Self {
        Self {
            patch_radius_mm: 4.5,
            wide_patch_radius_mm: 8.0,
            stride: 120,
            cut_radii_mm: vec![4.0, 5.0, 6.0, 8.0],
            max_measured_share: 0.30,
            measured_mm: 0.6,
            max_attempts: 120,
            max_fragment_triangles: 1000,
            target_genus: 3,
            rounds: 2,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct SurgeryReport {
    /// Vertices tested by the local-genus detector, and how many showed a handle.
    pub seeds: usize,
    pub handle_seeds: usize,
    /// Cut centres tried (handle seeds at least 2.5 mm apart; a handle gives several).
    pub clusters: usize,
    pub attempts: usize,
    pub kept: usize,
    /// Refusals by the check that refused: the cut does not lower the genus, removes too much
    /// measured surface, separates a component or breaks watertightness/manifoldness.
    pub refused_genus: usize,
    pub refused_share: usize,
    pub refused_component: usize,
    pub refused_topology: usize,
    /// Cuts that could not be capped at all: the removed ball leaves a boundary that is not a
    /// clean set of loops (a non-manifold edge, a vertex on two loops, a loop of under 3 vertices),
    /// no triangulation of a loop exists, or the ball held no triangle.
    pub refused_cap: usize,
    /// Cuts refused because a boundary loop is longer than `DP_MAX_EDGES` (the cap programme is
    /// O(n³)). Frequent at a small solve cell: the surgery then closes nothing and spends its
    /// attempts on these.
    pub refused_loop_cap: usize,
    /// The cuts kept: centre and ball radius (mm).
    pub cuts: Vec<(Vec3, f32)>,
    /// Every ball cut tried (centre, radius), kept or refused, in the order tried.
    pub attempted: Vec<(Vec3, f32)>,
    /// Candidates skipped because the cut would reach a kept-open site (a bore the user marked
    /// to stay open is unmeasured, so the measured-share guard alone would not save it).
    pub skipped_keep_open: usize,
    pub genus_before: i64,
    pub genus_after: i64,
    pub removed_triangles: usize,
    pub capped_loops: usize,
    /// Triangles of tiny components a kept cut freed and dropped.
    pub dropped_fragments: usize,
    /// Share of measured surface among the vertices of the last kept cut.
    pub kept_measured_share: f32,
    /// Seconds spent.
    pub seconds: f64,
}

#[inline]
fn edge_key(a: u32, b: u32) -> u64 {
    ((a.min(b) as u64) << 32) | a.max(b) as u64
}

#[inline]
fn centroid(pos: &[Vec3], t: &[u32; 3]) -> Vec3 {
    (pos[t[0] as usize] + pos[t[1] as usize] + pos[t[2] as usize]) / 3.0
}

/// Unit normal of a triangle, the direction its winding gives (zero for a degenerate one).
fn face_normal_d(pos: &[Vec3], t: &[u32; 3]) -> DVec3 {
    let (a, b, c) = (pos[t[0] as usize].as_dvec3(), pos[t[1] as usize].as_dvec3(), pos[t[2] as usize].as_dvec3());
    (b - a).cross(c - a).normalize_or_zero()
}

/// Whether triangle `t` uses the unordered edge `{a, b}`.
#[inline]
fn tri_has_edge(t: &[u32; 3], a: u32, b: u32) -> bool {
    (0..3).any(|k| {
        let (x, y) = (t[k], t[(k + 1) % 3]);
        (x == a && y == b) || (x == b && y == a)
    })
}

/// Alive triangles bucketed by centroid. Built once; caps are inserted as they are added and
/// stale entries are filtered by `alive` (and by the distance test) on every query.
struct TriGrid {
    inv: f32,
    cells: FxMap<u64, Vec<u32>>,
}

impl TriGrid {
    fn new(pos: &[Vec3], tris: &[[u32; 3]], alive: &[bool], cell_mm: f32) -> Self {
        let inv = 1.0 / cell_mm.max(1e-3);
        let mut cells: FxMap<u64, Vec<u32>> = FxMap::default();
        for (i, t) in tris.iter().enumerate() {
            if !alive[i] {
                continue;
            }
            let c = centroid(pos, t);
            cells.entry(cell_key((c * inv).floor().as_ivec3())).or_default().push(i as u32);
        }
        Self { inv, cells }
    }

    fn insert(&mut self, pos: &[Vec3], t: &[u32; 3], id: u32) {
        let c = centroid(pos, t);
        self.cells.entry(cell_key((c * self.inv).floor().as_ivec3())).or_default().push(id);
    }

    /// Calls `f` for every alive triangle whose centroid lies within `r` of `c`.
    fn for_each_within(&self, pos: &[Vec3], tris: &[[u32; 3]], alive: &[bool], c: Vec3, r: f32, mut f: impl FnMut(u32)) {
        let lo = ((c - Vec3::splat(r)) * self.inv).floor().as_ivec3();
        let hi = ((c + Vec3::splat(r)) * self.inv).floor().as_ivec3();
        let r2 = r * r;
        for z in lo.z..=hi.z {
            for y in lo.y..=hi.y {
                for x in lo.x..=hi.x {
                    let Some(v) = self.cells.get(&cell_key(IVec3::new(x, y, z))) else { continue };
                    for &t in v {
                        let t = t as usize;
                        if t >= alive.len() || !alive[t] {
                            continue;
                        }
                        let cc = centroid(pos, &tris[t]);
                        if cc.distance_squared(c) <= r2 {
                            f(t as u32);
                        }
                    }
                }
            }
        }
    }
}

/// Memoised "is this vertex within `r` of a measured sample" test. The same vertices recur
/// across attempts, and the measured grid holds millions of samples, so each vertex is looked up
/// once per run.
struct MeasuredNear<'a> {
    grid: &'a PointGrid,
    samples: &'a [Vec3],
    r: f32,
    cache: Vec<Option<bool>>,
}

impl<'a> MeasuredNear<'a> {
    fn new(grid: &'a PointGrid, samples: &'a [Vec3], r: f32, vertices: usize) -> Self {
        Self { grid, samples, r, cache: vec![None; vertices] }
    }

    fn at(&mut self, p: Vec3, vertex: u32) -> bool {
        let i = vertex as usize;
        if let Some(v) = self.cache.get(i).copied().flatten() {
            return v;
        }
        let mut near = false;
        self.grid.for_each_within(self.samples, p, self.r, |_, _| near = true);
        if i < self.cache.len() {
            self.cache[i] = Some(near);
        }
        near
    }
}

/// Every triangle's edges, sorted by undirected key. The caps added by earlier cuts are kept in a
/// small side map: a lookup merges both and filters dead triangles, and a candidate from the side
/// map is re-checked against the triangle's own edges so a reused id can never match a stale entry.
struct EdgeIndex {
    keys: Vec<u64>,
    tris: Vec<u32>,
    cap: FxMap<u64, Vec<u32>>,
}

impl EdgeIndex {
    fn new(tris: &[[u32; 3]]) -> Self {
        let mut keyed: Vec<(u64, u32)> = Vec::with_capacity(tris.len() * 3);
        for (i, t) in tris.iter().enumerate() {
            for k in 0..3 {
                keyed.push((edge_key(t[k], t[(k + 1) % 3]), i as u32));
            }
        }
        keyed.par_sort_unstable();
        let mut keys = Vec::with_capacity(keyed.len());
        let mut ids = Vec::with_capacity(keyed.len());
        for (k, i) in keyed {
            keys.push(k);
            ids.push(i);
        }
        Self { keys, tris: ids, cap: FxMap::default() }
    }

    fn add_cap(&mut self, t: &[u32; 3], id: u32) {
        for k in 0..3 {
            self.cap.entry(edge_key(t[k], t[(k + 1) % 3])).or_default().push(id);
        }
    }

    /// Ids of the alive triangles using the unordered edge `{a, b}`.
    fn users(&self, a: u32, b: u32, tris: &[[u32; 3]], alive: &[bool]) -> Vec<u32> {
        let key = edge_key(a, b);
        let mut out = Vec::new();
        let lo = self.keys.partition_point(|&k| k < key);
        let mut i = lo;
        while i < self.keys.len() && self.keys[i] == key {
            let t = self.tris[i] as usize;
            if t < alive.len() && alive[t] {
                out.push(t as u32);
            }
            i += 1;
        }
        if let Some(v) = self.cap.get(&key) {
            for &t in v {
                let ti = t as usize;
                if ti < tris.len() && ti < alive.len() && alive[ti] && tri_has_edge(&tris[ti], a, b) {
                    out.push(t);
                }
            }
        }
        out
    }

    fn edge_exists(&self, a: u32, b: u32, tris: &[[u32; 3]], alive: &[bool]) -> bool {
        !self.users(a, b, tris, alive).is_empty()
    }
}

/// Chains directed boundary edges into closed loops. `None` when a vertex has two outgoing edges
/// (a pinch) or the edges do not close.
fn boundary_loops(edges: &[(u32, u32)]) -> Option<Vec<Vec<u32>>> {
    let mut next: HashMap<u32, u32> = HashMap::with_capacity(edges.len());
    for &(a, b) in edges {
        if next.insert(a, b).is_some() {
            return None;
        }
    }
    let mut seen: HashSet<u32> = HashSet::new();
    let mut loops = Vec::new();
    for &(a, _) in edges {
        if seen.contains(&a) {
            continue;
        }
        let mut loop_v = Vec::new();
        let mut v = a;
        loop {
            if !seen.insert(v) {
                return None;
            }
            loop_v.push(v);
            v = *next.get(&v)?;
            if v == a {
                break;
            }
        }
        loops.push(loop_v);
    }
    Some(loops)
}

/// Total genus of the alive triangles: `components − χ / 2`, χ from referenced vertices, unique
/// edges and faces.
fn genus_fast(pos: &[Vec3], tris: &[[u32; 3]], alive: &[bool]) -> i64 {
    let mut used = vec![false; pos.len()];
    let mut edges: Vec<u64> = Vec::with_capacity(tris.len() * 3);
    let mut f = 0i64;
    for (t, tri) in tris.iter().enumerate() {
        if !alive[t] {
            continue;
        }
        f += 1;
        for k in 0..3 {
            used[tri[k] as usize] = true;
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            edges.push(edge_key(a, b));
        }
    }
    edges.par_sort_unstable();
    edges.dedup();
    let v = used.iter().filter(|u| **u).count() as i64;
    let e = edges.len() as i64;
    let nv = pos.len();
    let mut parent: Vec<u32> = (0..nv as u32).collect();
    fn find(p: &mut [u32], mut i: u32) -> u32 {
        while p[i as usize] != i {
            p[i as usize] = p[p[i as usize] as usize];
            i = p[i as usize];
        }
        i
    }
    for (t, tri) in tris.iter().enumerate() {
        if !alive[t] {
            continue;
        }
        let (a, b, c) = (tri[0], tri[1], tri[2]);
        let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
        if ra != rb {
            parent[ra as usize] = rb;
        }
        let (ra, rc) = (find(&mut parent, a), find(&mut parent, c));
        if ra != rc {
            parent[ra as usize] = rc;
        }
    }
    let mut roots: Vec<u32> = (0..nv as u32).filter(|&i| used[i as usize]).map(|i| find(&mut parent, i)).collect();
    roots.sort_unstable();
    roots.dedup();
    let comps = roots.len() as i64;
    comps - (v - e + f) / 2
}

/// Euler characteristic of the alive triangles whose centroid lies within `radius` of `centre`.
/// The outer boundary of such a patch is unchanged by a cut inside a smaller ball, so the
/// difference of two calls is the exact change of χ of the whole mesh.
fn local_chi(pos: &[Vec3], tris: &[[u32; 3]], alive: &[bool], grid: &TriGrid, centre: Vec3, radius: f32) -> i64 {
    // Sorted vectors rather than hash sets: the patch is a few thousand triangles and sorting is
    // faster than hashing the same edges twice per attempt.
    let mut vs: Vec<u32> = Vec::new();
    let mut es: Vec<u64> = Vec::new();
    let mut f = 0i64;
    grid.for_each_within(pos, tris, alive, centre, radius, |t| {
        f += 1;
        let tri = &tris[t as usize];
        for k in 0..3 {
            vs.push(tri[k]);
            es.push(edge_key(tri[k], tri[(k + 1) % 3]));
        }
    });
    vs.sort_unstable();
    vs.dedup();
    es.sort_unstable();
    es.dedup();
    vs.len() as i64 - es.len() as i64 + f
}

/// Drops every component of the alive triangles with at most `max_fragment` triangles. Returns
/// `None` when a second component is bigger than that (the cut separated a real piece), else the
/// ids of the dropped triangles.
fn drop_small_components(pos: &[Vec3], tris: &[[u32; 3]], alive: &mut [bool], max_fragment: usize) -> Option<Vec<u32>> {
    let nv = pos.len();
    let mut parent: Vec<u32> = (0..nv as u32).collect();
    fn find(p: &mut [u32], mut i: u32) -> u32 {
        while p[i as usize] != i {
            p[i as usize] = p[p[i as usize] as usize];
            i = p[i as usize];
        }
        i
    }
    for (t, tri) in tris.iter().enumerate() {
        if !alive[t] {
            continue;
        }
        let (ra, rb) = (find(&mut parent, tri[0]), find(&mut parent, tri[1]));
        if ra != rb {
            parent[ra as usize] = rb;
        }
        let (ra, rc) = (find(&mut parent, tri[0]), find(&mut parent, tri[2]));
        if ra != rc {
            parent[ra as usize] = rc;
        }
    }
    let mut count: std::collections::HashMap<u32, usize> = std::collections::HashMap::new();
    for (t, tri) in tris.iter().enumerate() {
        if alive[t] {
            *count.entry(find(&mut parent, tri[0])).or_insert(0) += 1;
        }
    }
    if count.len() <= 1 {
        return Some(Vec::new());
    }
    let largest = count.values().copied().max().unwrap_or(0);
    if count.values().any(|&c| c < largest && c > max_fragment) {
        return None;
    }
    let mut dropped = Vec::new();
    for (t, tri) in tris.iter().enumerate() {
        if alive[t] {
            let root = find(&mut parent, tri[0]);
            if count.get(&root).copied().unwrap_or(0) < largest {
                alive[t] = false;
                dropped.push(t as u32);
            }
        }
    }
    Some(dropped)
}

/// Triangles with all three vertices within `radius` of `p`: the local patch.
fn patch_at(pos: &[Vec3], tris: &[[u32; 3]], alive: &[bool], cells: &HashMap<(i32, i32, i32), Vec<u32>>, inv: f32, p: Vec3, radius: f32) -> Vec<u32> {
    let c = ((p.x * inv).floor() as i32, (p.y * inv).floor() as i32, (p.z * inv).floor() as i32);
    let r2 = radius * radius;
    let mut out = Vec::new();
    for dx in -1..=1 {
        for dy in -1..=1 {
            for dz in -1..=1 {
                if let Some(v) = cells.get(&(c.0 + dx, c.1 + dy, c.2 + dz)) {
                    for &t in v {
                        if !alive[t as usize] {
                            continue;
                        }
                        let q = &tris[t as usize];
                        if q.iter().all(|&k| pos[k as usize].distance_squared(p) <= r2) {
                            out.push(t);
                        }
                    }
                }
            }
        }
    }
    out
}

/// Handle seeds: vertices whose local patch has genus > 0. Returns (vertices tested, seeds).
fn handle_centres(pos: &[Vec3], tris: &[[u32; 3]], alive: &[bool], cfg: &SurgeryConfig) -> (usize, Vec<Vec3>) {
    let inv = 1.0 / cfg.patch_radius_mm;
    let mut cells: HashMap<(i32, i32, i32), Vec<u32>> = HashMap::new();
    for (i, t) in tris.iter().enumerate() {
        if !alive[i] {
            continue;
        }
        let c = centroid(pos, t);
        cells.entry(((c.x * inv).floor() as i32, (c.y * inv).floor() as i32, (c.z * inv).floor() as i32)).or_default().push(i as u32);
    }
    let seeds: Vec<Vec3> = (0..pos.len())
        .into_par_iter()
        .step_by(cfg.stride)
        .filter(|&i| {
            let p = pos[i];
            let patch = patch_at(pos, tris, alive, &cells, inv, p, cfg.patch_radius_mm);
            if patch.len() < 12 {
                return false;
            }
            let mut vs: HashMap<u32, u32> = HashMap::new();
            let mut es: HashMap<(u32, u32), u32> = HashMap::new();
            let mut f = 0i64;
            for &t in &patch {
                f += 1;
                for k in 0..3 {
                    vs.insert(tris[t as usize][k], 0);
                    let (a, b) = (tris[t as usize][k], tris[t as usize][(k + 1) % 3]);
                    *es.entry((a.min(b), a.max(b))).or_insert(0) += 1;
                }
            }
            if es.values().any(|&c| c > 2) {
                return false;
            }
            let bedges: Vec<(u32, u32)> = es.iter().filter(|(_, &c)| c == 1).map(|(&e, _)| e).collect();
            if bedges.is_empty() {
                return false;
            }
            let mut parent: HashMap<u32, u32> = HashMap::new();
            fn fnd(p: &mut HashMap<u32, u32>, mut i: u32) -> u32 {
                let mut root = i;
                while let Some(&n) = p.get(&root) {
                    if n == root {
                        break;
                    }
                    root = n;
                }
                while let Some(&n) = p.get(&i) {
                    if n == i {
                        break;
                    }
                    p.insert(i, root);
                    i = n;
                }
                root
            }
            for &(a, b) in &bedges {
                parent.entry(a).or_insert(a);
                parent.entry(b).or_insert(b);
                let (ra, rb) = (fnd(&mut parent, a), fnd(&mut parent, b));
                if ra != rb {
                    parent.insert(ra, rb);
                }
            }
            let mut roots: Vec<u32> = bedges.iter().map(|&(a, _)| fnd(&mut parent, a)).collect();
            roots.sort_unstable();
            roots.dedup();
            let loops = roots.len() as i64;
            let v = vs.len() as i64;
            let e = es.len() as i64;
            let g = (2 - (v - e + f) - loops) / 2;
            g > 0
        })
        .map(|i| pos[i])
        .collect();
    let n = seeds.len();
    (n, seeds)
}

/// The pieces a cut removed and how it was capped, for the checks after it.
struct Cut {
    removed: Vec<u32>,
    loops: Vec<Vec<u32>>,
    caps: usize,
}

/// Why a cut could not be capped (the mesh is restored in every case).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CapRefusal {
    /// No triangle in the ball, the boundary is not a clean set of loops (non-manifold edge, a
    /// vertex on two loops, a loop of under 3 vertices) or a loop has no triangulation.
    Uncappable,
    /// A boundary loop is longer than `DP_MAX_EDGES`.
    LoopTooLong,
}

/// Removes the triangles whose centroid is within `radius` of `centre`, then caps every boundary
/// loop with a minimum-weight triangulation. Returns the reason (with the mesh restored) when the
/// boundary is not a clean set of loops, a loop is too long for the programme, or a loop has no
/// triangulation (a forbidden edge or only degenerate triangles). A capped loop can still fold
/// where it is not planar: the programme does not prevent that and this function does not check.
fn cut_and_cap(
    pos: &[Vec3],
    tris: &mut Vec<[u32; 3]>,
    alive: &mut Vec<bool>,
    grid: &mut TriGrid,
    edges: &mut EdgeIndex,
    centre: Vec3,
    radius: f32,
) -> Result<Cut, CapRefusal> {
    // Caps are appended and never truncated: a refused cut leaves its cap triangles in place but
    // dead, so a triangle id is never reused (a reused id would make a stale grid or edge entry
    // point at another triangle). `compact` drops them at the end.
    let mut removed = Vec::new();
    grid.for_each_within(pos, tris, alive, centre, radius, |t| removed.push(t));
    if removed.is_empty() {
        return Err(CapRefusal::Uncappable);
    }
    removed.sort_unstable();
    removed.dedup();
    for &t in &removed {
        alive[t as usize] = false;
    }
    let restore = |alive: &mut Vec<bool>| {
        for &t in &removed {
            alive[t as usize] = true;
        }
    };

    // Boundary: every edge of a removed triangle whose other user is still alive. The edge is
    // recorded in the direction that kept triangle uses, so the cap closes it with the opposite.
    let mut kept: HashMap<(u32, u32), u32> = HashMap::new();
    let mut dirs: Vec<(u32, u32)> = Vec::new();
    let mut seen: HashSet<u64> = HashSet::new();
    for &t in &removed {
        let tri = tris[t as usize];
        for k in 0..3 {
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            if !seen.insert(edge_key(a, b)) {
                continue;
            }
            let users = edges.users(a, b, tris, alive);
            if users.len() > 1 {
                // A non-manifold edge: the cut cannot be capped cleanly.
                restore(alive);
                return Err(CapRefusal::Uncappable);
            }
            if let Some(&u) = users.first() {
                let ut = tris[u as usize];
                let mut found = false;
                for j in 0..3 {
                    let (x, y) = (ut[j], ut[(j + 1) % 3]);
                    if (x == a && y == b) || (x == b && y == a) {
                        dirs.push((x, y));
                        kept.insert((x, y), u);
                        found = true;
                        break;
                    }
                }
                if !found {
                    restore(alive);
                    return Err(CapRefusal::Uncappable);
                }
            }
            // No user at all: an edge between two removed triangles (interior) or a pre-existing
            // boundary edge. Both need no cap on this side.
        }
    }
    dirs.sort_unstable();
    let Some(loops) = boundary_loops(&dirs) else {
        restore(alive);
        return Err(CapRefusal::Uncappable);
    };
    // A vertex on two loops would become a pinch once both are capped.
    let mut on_a_loop: HashSet<u32> = HashSet::new();
    for l in &loops {
        for &v in l {
            if !on_a_loop.insert(v) {
                restore(alive);
                return Err(CapRefusal::Uncappable);
            }
        }
    }
    // `dp_triangulate` is O(n³) time and O(n²) memory; the hole filler runs it only on loops of up
    // to `DP_MAX_EDGES` edges and subdivides longer ones. A ball cut through fine geometry (a
    // small solve cell, ragged marching-cubes surface) can leave a loop of thousands of vertices,
    // and 120 attempts x 4 radii of them would hang or exhaust memory. Such a cut is refused.
    if loops.iter().any(|l| l.len() > DP_MAX_EDGES) {
        restore(alive);
        return Err(CapRefusal::LoopTooLong);
    }

    let mut caps = 0usize;
    let mut added: Vec<u32> = Vec::new();
    for l in &loops {
        let n = l.len();
        if n < 3 {
            for &t in &added {
                alive[t as usize] = false;
            }
            restore(alive);
            return Err(CapRefusal::Uncappable);
        }
        let local_pos: Vec<DVec3> = l.iter().map(|&v| pos[v as usize].as_dvec3()).collect();
        let opp: Vec<Option<DVec3>> = (0..n)
            .map(|i| {
                let (a, b) = (l[i], l[(i + 1) % n]);
                kept.get(&(a, b)).map(|&t| face_normal_d(pos, &tris[t as usize]))
            })
            .collect();
        let poly: Vec<u32> = (0..n as u32).collect();
        let forb = |i: u32, j: u32| edges.edge_exists(l[i as usize], l[j as usize], tris, alive);
        let mut out: Vec<[u32; 3]> = Vec::new();
        if !dp_triangulate(&local_pos, &poly, &opp, &forb, &mut out) {
            // A loop the dynamic programme cannot triangulate: leave the handle alone.
            for &t in &added {
                alive[t as usize] = false;
            }
            restore(alive);
            return Err(CapRefusal::Uncappable);
        }
        for t in out {
            // `dp_triangulate` emits the patch opposite to a hole loop; our loop is the *kept*
            // triangles' direction, so reversing the triangle keeps the surface consistently
            // wound across every boundary edge.
            let g = [l[t[2] as usize], l[t[1] as usize], l[t[0] as usize]];
            let id = tris.len() as u32;
            tris.push(g);
            alive.push(true);
            grid.insert(pos, &g, id);
            edges.add_cap(&g, id);
            added.push(id);
            caps += 1;
        }
    }
    Ok(Cut { removed, loops, caps })
}

/// Whether any cap triangle of the cut passes through the surface around it.
///
/// Cap and surface triangles are rejected by their bounding boxes first: a cap is at most a few
/// millimetres across, so the segment tests run only for the pairs whose boxes overlap. The seam
/// ring (triangles that meet a loop vertex) is skipped: the cut boundary straddles the ball
/// boundary at the pixel level, so a cap meeting it is the seam, not a fold.
///
/// A cap triangle can still fold over another triangle of the *same* cap where the loop is not
/// planar (measured on the real shell's ragged rim slits) or over a cap of the tunnel's other
/// mouth; both are self-intersections inside the closed surface and the finish stage's relaxer
/// removes them (0 after repair). Refusing such cuts instead costs four of the shell's five kept
/// tunnels, so the fold is not a refusal criterion.
fn caps_hit_surface(
    pos: &[Vec3],
    tris: &[[u32; 3]],
    alive: &[bool],
    grid: &TriGrid,
    caps: &[u32],
    affected: &HashSet<u32>,
    centre: Vec3,
    radius: f32,
) -> bool {
    let bbox = |t: &[u32; 3]| {
        let (a, b, c) = (pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]);
        (a.min(b).min(c), a.max(b).max(c))
    };
    let mut near: Vec<(u32, Vec3, Vec3)> = Vec::new();
    grid.for_each_within(pos, tris, alive, centre, radius, |t| {
        let tt = &tris[t as usize];
        if tt.iter().any(|v| affected.contains(v)) {
            return;
        }
        let (lo, hi) = bbox(tt);
        near.push((t, lo, hi));
    });
    let debug = std::env::var_os("SCANCRAFT_SURGERY_DEBUG").is_some();
    for &c in caps {
        if c as usize >= tris.len() {
            return true;
        }
        let ct = tris[c as usize];
        let (clo, chi) = bbox(&ct);
        let ct3 = [pos[ct[0] as usize].as_dvec3(), pos[ct[1] as usize].as_dvec3(), pos[ct[2] as usize].as_dvec3()];
        for &(t, lo, hi) in &near {
            if t == c {
                continue;
            }
            if lo.x > chi.x || hi.x < clo.x || lo.y > chi.y || hi.y < clo.y || lo.z > chi.z || hi.z < clo.z {
                continue;
            }
            let tt = tris[t as usize];
            if tt.iter().any(|v| ct.contains(v)) {
                continue;
            }
            let tt3 = [pos[tt[0] as usize].as_dvec3(), pos[tt[1] as usize].as_dvec3(), pos[tt[2] as usize].as_dvec3()];
            if cleanup::triangles_intersect(ct3, tt3) {
                if debug {
                    let dc = centroid(pos, &tt).distance(centre);
                    eprintln!("cap {c} hits tri {t} at {dc:.2} mm from centre (cap verts {ct:?})");
                }
                return true;
            }
        }
    }
    false
}

/// Whether every loop vertex's incident triangles form one closed fan after the cut.
fn local_manifold(
    pos: &[Vec3],
    tris: &[[u32; 3]],
    alive: &[bool],
    grid: &TriGrid,
    centre: Vec3,
    radius: f32,
    affected: &HashSet<u32>,
) -> bool {
    let mut near: Vec<u32> = Vec::new();
    grid.for_each_within(pos, tris, alive, centre, radius, |t| near.push(t));
    let mut inc: HashMap<u32, Vec<u32>> = HashMap::new();
    for &t in &near {
        for &v in &tris[t as usize] {
            if affected.contains(&v) {
                inc.entry(v).or_default().push(t);
            }
        }
    }
    for &v in affected {
        let Some(ts) = inc.get(&v) else { return false };
        if ts.is_empty() {
            return false;
        }
        // Each edge from `v` must be used by exactly two of its triangles, and those triangles
        // must form one cycle.
        let mut by_edge: HashMap<u32, Vec<u32>> = HashMap::new();
        for &t in ts {
            let tri = tris[t as usize];
            for &u in &tri {
                if u != v {
                    by_edge.entry(u).or_default().push(t);
                }
            }
        }
        for (_, list) in by_edge.iter() {
            if list.len() != 2 {
                return false;
            }
        }
        let mut idx: HashMap<u32, usize> = HashMap::new();
        for (i, &t) in ts.iter().enumerate() {
            idx.insert(t, i);
        }
        let mut parent: Vec<usize> = (0..ts.len()).collect();
        fn find(p: &mut [usize], mut i: usize) -> usize {
            while p[i] != i {
                p[i] = p[p[i]];
                i = p[i];
            }
            i
        }
        for list in by_edge.values() {
            let (a, b) = (idx[&list[0]], idx[&list[1]]);
            let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
            if ra != rb {
                parent[ra] = rb;
            }
        }
        let root = find(&mut parent, 0);
        for i in 1..ts.len() {
            if find(&mut parent, i) != root {
                return false;
            }
        }
    }
    true
}

/// Removes small handles from `pos`/`tris` in place. `measured`: positions of the measured scan
/// samples. `keep_open`: places the user marked to stay open, with `keep_half_len_mm` either side
/// of each centre along its axis and `keep_margin_mm` around it; no cut that would reach one is
/// attempted (a kept bore is unmeasured surface the solve invented, which the measured-share
/// guard would let through). The margin must cover how far the extracted bore surface can lie
/// outside the nominal cylinder — about one band cell — so `KEEP_OPEN_MARGIN_MM` is only its
/// floor. Returns what was done.
pub fn reduce_genus(
    pos: &mut Vec<Vec3>,
    tris: &mut Vec<[u32; 3]>,
    measured: &[Vec3],
    keep_open: &[KeepOpenSite],
    keep_half_len_mm: f32,
    keep_margin_mm: f32,
    cfg: &SurgeryConfig,
) -> SurgeryReport {
    let t0 = std::time::Instant::now();
    // `stride` goes straight to `step_by`, which panics on 0, and `patch_radius_mm` is inverted
    // for the grid: clamp both so a bad environment value or API caller cannot take Make Solid
    // down. The radius floor is small enough to stay useful and still above zero.
    let mut cfg = cfg.clone();
    cfg.stride = cfg.stride.max(1);
    cfg.patch_radius_mm = cfg.patch_radius_mm.max(0.1);
    let cfg = &cfg;
    let mut rep = SurgeryReport::default();
    let mut alive = vec![true; tris.len()];
    rep.genus_before = genus_fast(pos, tris, &alive);
    rep.genus_after = rep.genus_before;
    if rep.genus_before <= cfg.target_genus {
        rep.seconds = t0.elapsed().as_secs_f64();
        return rep;
    }
    rep.seeds = (pos.len() + cfg.stride - 1) / cfg.stride;
    let mg = PointGrid::new(measured, cfg.measured_mm.max(0.01));
    let debug = std::env::var_os("SCANCRAFT_SURGERY_DEBUG").is_some();
    let widest = cfg.cut_radii_mm.iter().copied().fold(0.0f32, f32::max).max(1.0);
    // One spatial index for every attempt: the ball is looked up by centroid, the boundary from
    // the edge index, χ on the local patch. The sample grid gives the measured share.
    let grid_cell = widest.max(cfg.patch_radius_mm * 2.0).max(1.0);
    let mut grid = TriGrid::new(pos, tris, &alive, grid_cell);
    let mut edges = EdgeIndex::new(tris);
    let vgrid = PointGrid::new(pos, widest);
    // The longest edge decides how far past a loop vertex its triangles can reach. It starts as
    // the input mesh's and grows with every kept cut: a Liepa cap has chords up to the loop's
    // diameter (several mm), far longer than a solve cell, and a later ball can remove them.
    let mut max_edge = tris.iter().map(|t| {
        let (a, b, c) = (pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]);
        a.distance(b).max(b.distance(c)).max(c.distance(a))
    }).fold(0.0f32, f32::max);

    // Share of the removed vertices that lies on measured surface (near a measured sample).
    let mut near = MeasuredNear::new(&mg, measured, cfg.measured_mm, pos.len());
    let measured_share = |removed: &[u32], tris: &[[u32; 3]], pos: &[Vec3], near: &mut MeasuredNear| -> f32 {
        if measured.is_empty() {
            return 0.0;
        }
        let (mut n, mut m) = (0usize, 0usize);
        for &t in removed {
            for &v in &tris[t as usize] {
                n += 1;
                if near.at(pos[v as usize], v) {
                    m += 1;
                }
            }
        }
        if n == 0 {
            1.0
        } else {
            m as f32 / n as f32
        }
    };

    let mut kept_centres: Vec<Vec3> = Vec::new();
    for round in 0..cfg.rounds.max(1) {
        if rep.genus_after <= cfg.target_genus || rep.attempts >= cfg.max_attempts {
            break;
        }
        // The first round uses the narrow patch; later rounds a wider one, so a handle longer
        // than the first ball (a tunnel along a rim) still shows its genus.
        let patch = if round == 0 || cfg.wide_patch_radius_mm <= 0.0 { cfg.patch_radius_mm } else { cfg.wide_patch_radius_mm };
        let rcfg = SurgeryConfig { patch_radius_mm: patch, ..cfg.clone() };
        let (n_seeds, seeds) = handle_centres(pos, tris, &alive, &rcfg);
        rep.handle_seeds += n_seeds;
        // A cut centre on the surface itself (a handle seed): averaging a ring of seeds would put
        // the centre in the hole. Seeds of one handle are kept ~2.5 mm apart.
        let mut centres: Vec<Vec3> = Vec::new();
        for p in seeds {
            if centres.iter().all(|q: &Vec3| q.distance(p) > 2.5) {
                centres.push(p);
            }
        }
        // A cheap ranking before the expensive attempts: the share of the mesh vertices around the
        // centre that lies on measured surface, for the radius that removes fewest. Clusters that
        // certainly fail the measured-share guard therefore go last instead of eating the attempt
        // budget first (with a wide patch the hopeless boss sites are otherwise found before the
        // rim slits).
        let approx_share = |c: Vec3, r: f32, near: &mut MeasuredNear| -> f32 {
            let mut n = 0usize;
            vgrid.for_each_within(pos, c, r, |_, _| n += 1);
            if n == 0 {
                return 1.0;
            }
            let mut m = 0usize;
            vgrid.for_each_within(pos, c, r, |i, _| {
                if near.at(pos[i as usize], i) {
                    m += 1;
                }
            });
            m as f32 / n as f32
        };
        let mut scored: Vec<(f32, Vec3)> = centres
            .into_iter()
            .map(|c| (cfg.cut_radii_mm.iter().map(|&r| approx_share(c, r, &mut near)).fold(1.0f32, f32::min), c))
            .collect();
        scored.sort_by(|a, b| a.0.total_cmp(&b.0));
        if debug && !scored.is_empty() {
            let s: Vec<String> = scored.iter().take(8).map(|(s, c)| format!("({:.1},{:.1},{:.1}) {s:.2}", c.x, c.y, c.z)).collect();
            eprintln!("round {round} patch {patch} mm: {} clusters, best {:?}", scored.len(), s);
        }
        let centres: Vec<Vec3> = scored.into_iter().map(|(_, c)| c).collect();
        rep.clusters += centres.len();
        for c in centres {
            if rep.attempts >= cfg.max_attempts || rep.genus_after <= cfg.target_genus {
                break;
            }
            if kept_centres.iter().any(|k| k.distance(c) < 4.0) {
                continue;
            }
            for &r in &cfg.cut_radii_mm {
                if rep.attempts >= cfg.max_attempts || rep.genus_after <= cfg.target_genus {
                    break;
                }
                // A bore the user marked to stay open is an unmeasured tunnel to this detector
                // (its wall is the solve's invention), so leave every cut that would reach it.
                if keep_open.iter().any(|s| s.cut_reaches(c, r, keep_half_len_mm, keep_margin_mm)) {
                    rep.skipped_keep_open += 1;
                    continue;
                }
                rep.attempts += 1;
                rep.attempted.push((c, r));
                // The χ patch has to reach past every triangle the cut touches: a removed triangle
                // has its centroid within `r`, but its vertices and the cap triangles span up to
                // one edge (`max_edge`) further, so `r + 2` alone is only exact while edges stay
                // under 2 mm. With `max_edge` included (grown with every kept cap) the patch
                // boundary is the same before and after the cut, which is what makes the χ
                // difference the genus change. It is a local estimate: the keep decision below
                // checks the whole mesh's genus again, so a wrong estimate costs a refused or
                // unneeded attempt, never a wrong report.
                let patch_r = r + 2.0 + max_edge;
                let chi0 = local_chi(pos, tris, &alive, &grid, c, patch_r);
                let caps_start = tris.len();
                let cut = match cut_and_cap(pos, tris, &mut alive, &mut grid, &mut edges, c, r) {
                    Ok(cut) => cut,
                    Err(why) => {
                        match why {
                            CapRefusal::Uncappable => rep.refused_cap += 1,
                            CapRefusal::LoopTooLong => rep.refused_loop_cap += 1,
                        }
                        if debug {
                            eprintln!("cut at ({:.1},{:.1},{:.1}) r {r}: refused, {why:?}", c.x, c.y, c.z);
                        }
                        continue;
                    }
                };
                let chi1 = local_chi(pos, tris, &alive, &grid, c, patch_r);
                let dgenus = (chi0 - chi1) / 2;
                let g = rep.genus_after + dgenus; // the local estimate, for the debug line only
                let share = measured_share(&cut.removed, tris, pos, &mut near);
                // Share of the cut's own seam (the boundary loops the caps close) that lies on
                // measured surface. A real bore's mouth is measured right up to the seam; an
                // invented tunnel mouth is completed surface, so this is the sharper
                // discriminator; it is reported for tuning.
                let (mut ln, mut lm) = (0usize, 0usize);
                for l in &cut.loops {
                    for &v in l {
                        ln += 1;
                        if !measured.is_empty() {
                            if near.at(pos[v as usize], v) {
                                lm += 1;
                            }
                        }
                    }
                }
                let loop_share = if ln == 0 { 1.0 } else { lm as f32 / ln as f32 };
                if debug {
                    eprintln!(
                        "cut at ({:.1},{:.1},{:.1}) r {r}: genus {} -> {g} (dchi {}), measured share {share:.2}, seam {loop_share:.2} ({} loops)",
                        c.x,
                        c.y,
                        c.z,
                        rep.genus_after,
                        chi1 - chi0,
                        cut.loops.len()
                    );
                }
                let mut why = String::new();
                let mut ok = true;
                if dgenus >= 0 {
                    rep.refused_genus += 1;
                    why = format!("genus change {dgenus}");
                    ok = false;
                } else if share > cfg.max_measured_share {
                    rep.refused_share += 1;
                    why = format!("measured share {share:.2} > {:.2}", cfg.max_measured_share);
                    ok = false;
                } else if {
                    let affected: HashSet<u32> = cut.loops.iter().flatten().copied().collect();
                    let caps: Vec<u32> = (caps_start..tris.len()).map(|t| t as u32).collect();
                    caps_hit_surface(pos, tris, &alive, &grid, &caps, &affected, c, r + 3.0 + max_edge)
                } {
                    rep.refused_topology += 1;
                    why = "the cap passes through the surface".into();
                    ok = false;
                }
                let mut dropped: Vec<u32> = Vec::new();
                let mut genus_now = rep.genus_after;
                if ok {
                    match drop_small_components(pos, tris, &mut alive, cfg.max_fragment_triangles) {
                        None => {
                            rep.refused_component += 1;
                            why = format!("the cut separated a component larger than {} triangles", cfg.max_fragment_triangles);
                            ok = false;
                        }
                        Some(d) => {
                            dropped = d;
                        }
                    }
                }
                if ok {
                    // A loop vertex whose triangles were all dropped with a freed fragment is
                    // gone from the mesh, not a pinch (its fan no longer exists to be checked).
                    let gone: HashSet<u32> = dropped.iter().flat_map(|&t| tris[t as usize]).collect();
                    let affected: HashSet<u32> = cut.loops.iter().flatten().copied().filter(|v| !gone.contains(v)).collect();
                    if !local_manifold(pos, tris, &alive, &grid, c, r + 4.0 + max_edge, &affected) {
                        rep.refused_topology += 1;
                        why = "topology: a cap vertex is not a single closed fan".into();
                        ok = false;
                    }
                }
                if ok {
                    // The whole mesh's genus decides, not the local χ: a freed fragment changes the
                    // component count, which χ alone does not see (a dropped sphere-like piece
                    // makes the true change one more than `dgenus`), and the local patch is only
                    // exact while it covers every triangle the cut touched. The sum is what is
                    // reported, so `genus_after` always is the mesh's genus.
                    let after = genus_fast(pos, tris, &alive);
                    let dg = after - rep.genus_after;
                    if dg >= 0 {
                        rep.refused_genus += 1;
                        why = format!("genus change {dg} after the cut (local estimate {dgenus})");
                        ok = false;
                    } else {
                        genus_now = after;
                    }
                }
                if ok {
                    rep.genus_after = genus_now;
                    rep.kept += 1;
                    rep.dropped_fragments += dropped.len();
                    rep.capped_loops += cut.caps;
                    rep.kept_measured_share = share;
                    rep.removed_triangles += cut.removed.len() + dropped.len();
                    rep.cuts.push((c, r));
                    kept_centres.push(c);
                    max_edge = max_edge.max(longest_edge(pos, tris, &alive, caps_start..tris.len()));
                    break;
                }
                if debug && !why.is_empty() {
                    eprintln!("  refused: {why}");
                }
                // Undo: the cap triangles stay in the array but dead (ids are never reused); the
                // removed and dropped triangles become alive again.
                for t in caps_start..tris.len() {
                    alive[t] = false;
                }
                // Revive what the cut removed and what the fragment filter dropped, but never a
                // cap triangle this cut added: those did not exist before it (reviving one made
                // it a live, orphaned cap far from the cut and broke the next cuts).
                for &t in cut.removed.iter().chain(dropped.iter()) {
                    if (t as usize) < caps_start {
                        alive[t as usize] = true;
                    }
                }
            }
        }
    }

    // Refused attempts leave their cap triangles in the array but dead (`cut_and_cap` never
    // truncates, so ids stay unique); drop them, and any vertex they alone referenced, only when
    // something is dead. With no dead triangle the input mesh is returned untouched.
    if alive.iter().any(|a| !*a) {
        let (p2, t2) = compact(pos, tris, &alive);
        *pos = p2;
        *tris = t2;
    }
    rep.seconds = t0.elapsed().as_secs_f64();
    rep
}

/// Longest edge of the alive triangles with ids in `ids`.
fn longest_edge(pos: &[Vec3], tris: &[[u32; 3]], alive: &[bool], ids: std::ops::Range<usize>) -> f32 {
    ids.filter(|&t| alive[t])
        .map(|t| {
            let (a, b, c) = (pos[tris[t][0] as usize], pos[tris[t][1] as usize], pos[tris[t][2] as usize]);
            a.distance(b).max(b.distance(c)).max(c.distance(a))
        })
        .fold(0.0f32, f32::max)
}

/// Compact copy of the alive triangles, dropping unreferenced vertices.
fn compact(pos: &[Vec3], tris: &[[u32; 3]], alive: &[bool]) -> (Vec<Vec3>, Vec<[u32; 3]>) {
    let mut remap = vec![u32::MAX; pos.len()];
    let mut out_pos = Vec::new();
    let mut out_tris = Vec::new();
    for (t, tri) in tris.iter().enumerate() {
        if !alive[t] {
            continue;
        }
        let mut nt = [0u32; 3];
        for k in 0..3 {
            let v = tri[k] as usize;
            if remap[v] == u32::MAX {
                remap[v] = out_pos.len() as u32;
                out_pos.push(pos[v]);
            }
            nt[k] = remap[v];
        }
        out_tris.push(nt);
    }
    (out_pos, out_tris)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::solid::topo;

    /// A torus (handle radius `r`, ring radius `big`) in the XY plane, outward winding.
    fn torus(big: f32, r: f32, nu: usize, nv: usize) -> (Vec<Vec3>, Vec<[u32; 3]>) {
        let mut pos = Vec::with_capacity(nu * nv);
        for i in 0..nu {
            let u = i as f32 / nu as f32 * std::f32::consts::TAU;
            for j in 0..nv {
                let v = j as f32 / nv as f32 * std::f32::consts::TAU;
                let (cu, su, cv, sv) = (u.cos(), u.sin(), v.cos(), v.sin());
                pos.push(Vec3::new((big + r * cv) * cu, (big + r * cv) * su, r * sv));
            }
        }
        let idx = |i: usize, j: usize| ((i % nu) * nv + (j % nv)) as u32;
        let mut tris = Vec::with_capacity(nu * nv * 2);
        for i in 0..nu {
            for j in 0..nv {
                let (a, b, c, d) = (idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1));
                tris.push([a, b, c]);
                tris.push([a, c, d]);
            }
        }
        (pos, tris)
    }

    fn topology(pos: &[Vec3], tris: &[[u32; 3]]) -> topo::TopologyStats {
        topo::analyze(pos, tris)
    }

    #[test]
    fn a_small_handle_is_cut_and_capped() {
        // A ring of tube radius 0.6 mm: its hole is a handle of the surface. The patch ball
        // (5.5 mm) sees the hole's genus; the cut ball (3.5 mm) cuts an arc out of the tube and
        // the caps close the two ends.
        let (mut pos, mut tris) = torus(2.5, 0.6, 80, 24);
        let t0 = topology(&pos, &tris);
        assert_eq!(t0.genus_total(), 1);
        let cfg = SurgeryConfig {
            patch_radius_mm: 5.5,
            wide_patch_radius_mm: 0.0,
            stride: 10,
            cut_radii_mm: vec![3.5],
            measured_mm: 0.6,
            max_measured_share: 0.35,
            max_attempts: 40,
            max_fragment_triangles: 1000,
            target_genus: 0,
            rounds: 1,
        };
        let rep = reduce_genus(&mut pos, &mut tris, &[], &[], 0.0, 0.0, &cfg);
        let t = topology(&pos, &tris);
        eprintln!("surgery on a torus: {rep:?}, topology {t:?}");
        assert!(rep.handle_seeds > 0, "the detector found no handle: {rep:?}");
        assert!(rep.kept >= 1, "no cut was kept: {rep:?}");
        assert_eq!(t.genus_total(), 0, "{t:?}");
        assert_eq!(rep.genus_after, t.genus_total(), "the incremental genus disagrees with the mesh: {rep:?}");
        assert!(t.watertight && t.manifold, "{t:?}");
        assert_eq!(t.components.len(), 1);
    }

    /// The ring of `torus(big, r, nu, nv)` with a thin closed finger `len` mm long standing on the
    /// vertex `(i, j)`: the vertex's fan is replaced by a tube of six-sided rings along the
    /// outward normal, closed by an apex. A ball cut that removes the finger's root leaves its
    /// far end as a closed sphere-like component.
    fn torus_with_finger(big: f32, r: f32, nu: usize, nv: usize, i: usize, j: usize, len: f32) -> (Vec<Vec3>, Vec<[u32; 3]>) {
        let (mut pos, tris) = torus(big, r, nu, nv);
        let v0 = ((i % nu) * nv + (j % nv)) as u32;
        let (fan, rest): (Vec<&[u32; 3]>, Vec<&[u32; 3]>) = tris.iter().partition(|t| t.contains(&v0));
        assert_eq!(fan.len(), 6);
        // The fan's rim in the direction the kept triangles use: every fan edge opposite `v0`
        // belongs to one fan triangle, and the triangle winds `v0, x, y`, so the rim runs x -> y.
        let next: std::collections::HashMap<u32, u32> = fan
            .iter()
            .map(|t| {
                let k = t.iter().position(|&v| v == v0).unwrap();
                (t[(k + 1) % 3], t[(k + 2) % 3])
            })
            .collect();
        let mut ring = vec![*next.keys().next().unwrap()];
        while next[ring.last().unwrap()] != ring[0] {
            ring.push(next[ring.last().unwrap()]);
        }
        assert_eq!(ring.len(), 6);
        let u = i as f32 / nu as f32 * std::f32::consts::TAU;
        let v = j as f32 / nv as f32 * std::f32::consts::TAU;
        let up = Vec3::new(v.cos() * u.cos(), v.cos() * u.sin(), v.sin());
        let centre = pos[v0 as usize];
        let step = 0.5f32;
        let n_rings = (len / step) as usize;
        let mut tris: Vec<[u32; 3]> = rest.into_iter().copied().collect();
        let mut prev = ring.clone();
        for k in 1..=n_rings {
            let cur: Vec<u32> = ring
                .iter()
                .map(|&q| {
                    pos.push(centre + (pos[q as usize] - centre) * 0.4 + up * (k as f32 * step));
                    (pos.len() - 1) as u32
                })
                .collect();
            for m in 0..6 {
                let (a, b) = (prev[m], prev[(m + 1) % 6]);
                let (a2, b2) = (cur[m], cur[(m + 1) % 6]);
                tris.push([a, b, b2]);
                tris.push([a, b2, a2]);
            }
            prev = cur;
        }
        pos.push(centre + up * (n_rings as f32 * step + step));
        let apex = (pos.len() - 1) as u32;
        for m in 0..6 {
            tris.push([prev[m], prev[(m + 1) % 6], apex]);
        }
        (pos, tris)
    }

    #[test]
    fn a_cut_that_frees_a_fragment_reports_the_meshs_genus() {
        // A thin finger stands on the ring. The cut that closes the ring's handle also removes
        // the finger's root and frees its far end as a closed sphere-like piece, which is dropped.
        // The local χ over the cut sees that piece as +2 until it is dropped, so it reports one
        // genus too many removed: `genus_after` went to -1 on a mesh of genus 0, and the rounds
        // and attempts that stop at `target_genus` stopped on a wrong number.
        let (mut pos, mut tris) = torus_with_finger(2.5, 0.6, 80, 24, 0, 2, 7.0);
        let t0 = topology(&pos, &tris);
        assert!(t0.watertight && t0.manifold, "{t0:?}");
        assert_eq!(t0.genus_total(), 1, "{t0:?}");
        assert_eq!(t0.components.len(), 1);
        let cfg = SurgeryConfig {
            patch_radius_mm: 5.5,
            wide_patch_radius_mm: 0.0,
            stride: 10,
            cut_radii_mm: vec![3.5],
            max_measured_share: 1.0,
            max_attempts: 40,
            target_genus: 0,
            rounds: 1,
            ..SurgeryConfig::default()
        };
        let rep = reduce_genus(&mut pos, &mut tris, &[], &[], 0.0, 0.0, &cfg);
        let t = topology(&pos, &tris);
        eprintln!("{rep:?} {t:?}");
        assert!(rep.kept >= 1, "{rep:?}");
        assert!(rep.dropped_fragments > 0, "the cut did not free the finger's end: {rep:?}");
        assert_eq!(t.genus_total(), 0, "{t:?}");
        assert_eq!(rep.genus_after, t.genus_total(), "the reported genus is not the mesh's: {rep:?}");
        assert!(t.watertight && t.manifold && t.components.len() == 1, "{t:?}");
    }

    #[test]
    fn a_handle_of_measured_surface_is_left_alone() {
        // The same ring, but every vertex lies on measured surface: the cut would remove scanned
        // detail (a real opening), so it is refused.
        let (mut pos, mut tris) = torus(2.5, 0.6, 80, 24);
        let measured = pos.clone();
        let cfg = SurgeryConfig {
            patch_radius_mm: 5.5,
            wide_patch_radius_mm: 0.0,
            stride: 10,
            cut_radii_mm: vec![3.5],
            measured_mm: 0.6,
            max_measured_share: 0.35,
            max_attempts: 40,
            max_fragment_triangles: 1000,
            target_genus: 0,
            rounds: 1,
        };
        let rep = reduce_genus(&mut pos, &mut tris, &measured, &[], 0.0, 0.0, &cfg);
        let t = topology(&pos, &tris);
        assert!(rep.handle_seeds > 0, "the detector found no handle: {rep:?}");
        assert!(rep.attempts > 0, "no cut was tried: {rep:?}");
        assert_eq!(rep.kept, 0, "a measured handle was cut: {rep:?}");
        assert_eq!(t.genus_total(), 1, "{t:?}");
        // The refusal is the measured-share guard, not a lucky threshold: the synthetic through-
        // hole scenes are fully measured (share 1.0 on every removed vertex), so any guard below
        // 1 keeps them open. Prove the same ring is refused well above the 0.30 default as well.
        let (mut pos3, mut tris3) = torus(2.5, 0.6, 80, 24);
        let measured3 = pos3.clone();
        let cfg3 = SurgeryConfig { max_measured_share: 0.6, ..cfg.clone() };
        let rep3 = reduce_genus(&mut pos3, &mut tris3, &measured3, &[], 0.0, 0.0, &cfg3);
        assert_eq!(rep3.kept, 0, "a measured handle was cut at a 0.6 guard: {rep3:?}");
        assert_eq!(topology(&pos3, &tris3).genus_total(), 1);
        // Lifting only the measured-share guard on the same ring lets the same cut through, so
        // the refusal above is that guard and not a missing handle or a cut that fails on its
        // own (the empty-measured case is `a_small_handle_is_cut_and_capped`).
        let (mut pos2, mut tris2) = torus(2.5, 0.6, 80, 24);
        let measured2 = pos2.clone();
        let cfg2 = SurgeryConfig { max_measured_share: 1.0, ..cfg.clone() };
        let rep2 = reduce_genus(&mut pos2, &mut tris2, &measured2, &[], 0.0, 0.0, &cfg2);
        let t2 = topology(&pos2, &tris2);
        assert!(rep2.kept >= 1, "the unguarded cut was refused: {rep2:?}");
        assert_eq!(t2.genus_total(), 0, "{t2:?}");
        assert!(t2.watertight && t2.manifold, "{t2:?}");
        assert_eq!(t2.components.len(), 1);
    }

    #[test]
    fn a_wide_patch_finds_a_handle_the_narrow_one_misses() {
        // Ring radius 3.5 mm: its hole (7 mm across) is longer than the 4.5 mm patch ball at any
        // seed, so the narrow detector never sees the genus; the 8 mm patch of the second round
        // does, and the cut closes the ring. No measured samples are passed, so `measured_share`
        // is 0.0 and the share guard passes; the guard is lifted to 1.0 as well, so this measures
        // the detector, not the guard (the ranking is a no-op here too).
        let (mut pos, mut tris) = torus(3.5, 0.6, 96, 24);
        let cfg = SurgeryConfig {
            patch_radius_mm: 4.5,
            wide_patch_radius_mm: 8.0,
            stride: 10,
            cut_radii_mm: vec![3.5, 4.0, 5.0, 6.0, 8.0],
            max_measured_share: 1.0,
            measured_mm: 0.6,
            max_attempts: 120,
            target_genus: 0,
            rounds: 2,
            ..SurgeryConfig::default()
        };
        // The narrow round alone finds nothing (the old behaviour: stride 10, patch 4.5).
        let narrow = SurgeryConfig { rounds: 1, ..cfg.clone() };
        let (mut p1, mut t1) = torus(3.5, 0.6, 96, 24);
        let rep1 = reduce_genus(&mut p1, &mut t1, &[], &[], 0.0, 0.0, &narrow);
        assert_eq!(rep1.handle_seeds, 0, "the narrow patch saw a handle: {rep1:?}");
        assert_eq!(topology(&p1, &t1).genus_total(), 1);
        // The second round's wide patch finds it and cuts it.
        let rep = reduce_genus(&mut pos, &mut tris, &[], &[], 0.0, 0.0, &cfg);
        let t = topology(&pos, &tris);
        eprintln!("surgery with a wide patch on a 3.5 mm ring: {rep:?}, topology {t:?}");
        assert!(rep.handle_seeds > 0, "the wide patch saw no handle: {rep:?}");
        assert!(rep.kept >= 1, "no cut was kept: {rep:?}");
        assert_eq!(t.genus_total(), 0, "{t:?}");
        assert!(t.watertight && t.manifold, "{t:?}");
        assert_eq!(t.components.len(), 1);
    }

    #[test]
    fn cluster_ranking_tries_the_unmeasured_ring_first() {
        // Two handles in one mesh: one ring's every vertex is measured surface, the other ring
        // lies in empty space. With a budget for one attempt only, that attempt must be on the
        // unmeasured ring: the ranking is what keeps a real-opening cluster (or a hopeless boss
        // site, in the real scans) from using the attempt budget up before the artefact tunnels
        // are reached. Vertex order puts the measured ring first, so without the ranking the
        // first attempt would be there.
        let (mut pa, mut ta) = torus(2.5, 0.6, 80, 24);
        let (pb, tb) = torus(2.5, 0.6, 80, 24);
        let base = pa.len() as u32;
        pa.extend(pb.iter().map(|p| *p + Vec3::new(20.0, 0.0, 0.0)));
        ta.extend(tb.iter().map(|t| [t[0] + base, t[1] + base, t[2] + base]));
        // The first ring (x around 0) is measured, the second (x around 20) is not.
        let measured: Vec<Vec3> = pa[..base as usize].to_vec();
        let cfg = SurgeryConfig {
            patch_radius_mm: 5.5,
            wide_patch_radius_mm: 0.0,
            stride: 10,
            cut_radii_mm: vec![3.5],
            max_measured_share: 0.35,
            measured_mm: 0.6,
            max_attempts: 1,
            target_genus: 0,
            rounds: 1,
            ..SurgeryConfig::default()
        };
        let rep = reduce_genus(&mut pa, &mut ta, &measured, &[], 0.0, 0.0, &cfg);
        assert_eq!(rep.attempts, 1, "{rep:?}");
        assert!(rep.attempted[0].0.x > 10.0, "the one attempt must be on the unmeasured ring: {rep:?}");
        assert!(rep.cuts.iter().all(|(c, _)| c.x > 10.0), "nothing was cut on the measured ring: {rep:?}");
        assert_eq!(rep.refused_share, 0, "the measured ring was never put to the guard: {rep:?}");
    }

    #[test]
    fn a_zero_stride_and_patch_radius_are_clamped() {
        // `stride` used to go straight into `step_by` (panic on 0) and `patch_radius_mm` into a
        // reciprocal (`inf`): bad environment values such as `SURGERY_STRIDE=0` took Make Solid
        // down. The clamps make the call return, finding no handle at the clamped 0.1 mm patch.
        let (mut pos, mut tris) = torus(2.5, 0.6, 40, 12);
        let cfg = SurgeryConfig {
            patch_radius_mm: 0.0,
            wide_patch_radius_mm: 0.0,
            stride: 0,
            cut_radii_mm: vec![3.5],
            target_genus: 0,
            rounds: 1,
            ..SurgeryConfig::default()
        };
        let rep = reduce_genus(&mut pos, &mut tris, &[], &[], 0.0, 0.0, &cfg);
        assert_eq!(rep.kept, 0, "{rep:?}");
        assert_eq!(topology(&pos, &tris).genus_total(), 1);
    }

    #[test]
    fn a_cut_whose_boundary_loop_is_too_long_is_refused() {
        // `dp_triangulate` is O(n^3) time and O(n^2) memory (about 44 B per cell); the hole filler
        // only runs it on loops of up to DP_MAX_EDGES edges and subdivides longer ones. A ball cut
        // through fine geometry can leave a far longer loop, and 120 attempts x 4 radii of those
        // would hang or exhaust memory. Such a cut must be refused. Same geometry at two pitches:
        // at 0.2 mm the loop is a few dozen edges and caps, at 0.05 mm it is over the limit.
        fn sheet(n: usize, h: f32) -> (Vec<Vec3>, Vec<[u32; 3]>) {
            let mut pos = Vec::with_capacity((n + 1) * (n + 1));
            for i in 0..=n {
                for j in 0..=n {
                    pos.push(Vec3::new(i as f32 * h, j as f32 * h, 0.0));
                }
            }
            let idx = |i: usize, j: usize| (i * (n + 1) + j) as u32;
            let mut tris = Vec::with_capacity(n * n * 2);
            for i in 0..n {
                for j in 0..n {
                    let (a, b, c, d) = (idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1));
                    tris.push([a, b, c]);
                    tris.push([a, c, d]);
                }
            }
            (pos, tris)
        }
        let run = |n: usize, h: f32| {
            let (pos, mut tris) = sheet(n, h);
            let mut alive = vec![true; tris.len()];
            let mut grid = TriGrid::new(&pos, &tris, &alive, 4.0);
            let mut edges = EdgeIndex::new(&tris);
            let c = Vec3::new(n as f32 * h * 0.5, n as f32 * h * 0.5, 0.0);
            cut_and_cap(&pos, &mut tris, &mut alive, &mut grid, &mut edges, c, 2.0)
        };
        assert!(run(100, 0.2).is_ok(), "the coarse cut's loop should be capped");
        assert_eq!(run(400, 0.05).err(), Some(CapRefusal::LoopTooLong), "a loop over DP_MAX_EDGES must be refused");
    }

    #[test]
    fn a_handle_whose_cut_loops_are_too_long_is_counted_not_silently_dropped() {
        // The same ring at a pitch of 0.016 mm: every cut leaves cross-section loops of over
        // 200 edges (`DP_MAX_EDGES`), so nothing can be capped. The surgery has to say why it
        // closed nothing: `refused_loop_cap` counts those attempts (they also use the budget).
        let (mut pos, mut tris) = torus(2.5, 0.6, 400, 240);
        let cfg = SurgeryConfig {
            patch_radius_mm: 5.5,
            wide_patch_radius_mm: 0.0,
            stride: 2000,
            cut_radii_mm: vec![3.5],
            max_measured_share: 1.0,
            max_attempts: 3,
            target_genus: 0,
            rounds: 1,
            ..SurgeryConfig::default()
        };
        let rep = reduce_genus(&mut pos, &mut tris, &[], &[], 0.0, 0.0, &cfg);
        assert!(rep.attempts > 0, "{rep:?}");
        assert_eq!(rep.kept, 0, "{rep:?}");
        assert_eq!(rep.refused_loop_cap, rep.attempts, "every attempt should be a loop-cap refusal: {rep:?}");
        assert_eq!(rep.genus_after, 1);
        assert_eq!(topology(&pos, &tris).genus_total(), 1);
    }

    #[test]
    fn kept_caps_widen_the_longest_edge() {
        // A Liepa cap on a loop several mm across has chords far longer than the mesh's own edges,
        // so `max_edge` (the margin of the local χ patch) has to grow after a kept cut.
        let (pos, mut tris) = torus(2.5, 0.6, 80, 24);
        let before = tris.iter().map(|t| pos[t[0] as usize].distance(pos[t[1] as usize])).fold(0.0f32, f32::max);
        let mut alive = vec![true; tris.len()];
        let mut grid = TriGrid::new(&pos, &tris, &alive, 4.0);
        let mut edges = EdgeIndex::new(&tris);
        let start = tris.len();
        let cut = cut_and_cap(&pos, &mut tris, &mut alive, &mut grid, &mut edges, Vec3::new(3.1, 0.0, 0.0), 3.5);
        assert!(cut.is_ok());
        let caps = longest_edge(&pos, &tris, &alive, start..tris.len());
        assert!(caps > 2.0 * before, "cap chords {caps} mm vs mesh edges {before} mm");
    }

    #[test]
    fn a_cut_just_above_the_default_measured_share_is_refused() {
        // The 0.30 default sits between the invented tunnels of the real shell (0.12-0.25) and
        // the one-sided through-hole cut (0.34). A test that sets 0.30 explicitly would stay green
        // if the default went back to 0.35, so this uses the default and a cut whose removed
        // surface is 30-35 % measured: the default refuses it, 0.35 keeps it.
        let torus_cut = |share: Option<f32>| SurgeryConfig {
            patch_radius_mm: 5.5,
            wide_patch_radius_mm: 0.0,
            stride: 10,
            cut_radii_mm: vec![3.5],
            measured_mm: 0.02,
            max_attempts: 40,
            target_genus: 0,
            rounds: 1,
            max_measured_share: share.unwrap_or(SurgeryConfig::default().max_measured_share),
            ..SurgeryConfig::default()
        };
        // Measured samples on 32 % of the vertices, exactly (measured_mm, 0.02 mm, is far below the
        // 0.075-0.12 mm vertex spacing of this torus, so only a selected vertex counts).
        let measured_of = |pos: &[Vec3]| -> Vec<Vec3> {
            pos.iter()
                .enumerate()
                .filter(|(i, _)| {
                    let h = (*i as u64).wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
                    (h >> 33) % 100 < 32
                })
                .map(|(_, p)| *p)
                .collect()
        };
        let (mut pos, mut tris) = torus(2.5, 0.6, 160, 48);
        let measured = measured_of(&pos);
        let rep = reduce_genus(&mut pos, &mut tris, &measured, &[], 0.0, 0.0, &torus_cut(None));
        assert_eq!(rep.kept, 0, "the default guard kept a ~32 % measured cut: {rep:?}");
        assert!(rep.refused_share > 0, "the cut never reached the share guard: {rep:?}");
        assert_eq!(topology(&pos, &tris).genus_total(), 1);
        let (mut pos2, mut tris2) = torus(2.5, 0.6, 160, 48);
        let measured2 = measured_of(&pos2);
        let rep2 = reduce_genus(&mut pos2, &mut tris2, &measured2, &[], 0.0, 0.0, &torus_cut(Some(0.35)));
        assert!(rep2.kept >= 1, "the 0.35 guard refused the same cut: {rep2:?}");
        assert!(
            rep2.kept_measured_share > SurgeryConfig::default().max_measured_share && rep2.kept_measured_share < 0.35,
            "the kept cut's share {} is not between the default and 0.35: {rep2:?}",
            rep2.kept_measured_share
        );
    }
}

#[cfg(test)]
mod fragment_tests {
    use super::*;

    fn tetra(offset: f32) -> (Vec<Vec3>, Vec<[u32; 3]>) {
        let o = Vec3::splat(offset);
        let pos = vec![o, o + Vec3::X, o + Vec3::Y, o + Vec3::Z];
        let tris = vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];
        (pos, tris)
    }

    fn octa(offset: f32) -> (Vec<Vec3>, Vec<[u32; 3]>) {
        let o = Vec3::splat(offset);
        let pos = vec![o + Vec3::X, o - Vec3::X, o + Vec3::Y, o - Vec3::Y, o + Vec3::Z, o - Vec3::Z];
        let tris = vec![[0, 2, 4], [2, 1, 4], [1, 3, 4], [3, 0, 4], [2, 0, 5], [1, 2, 5], [3, 1, 5], [0, 3, 5]];
        (pos, tris)
    }

    /// A 4-triangle tetrahedron plus an 8-triangle octahedron far away: two components of 4 and
    /// 8 triangles.
    fn two_components() -> (Vec<Vec3>, Vec<[u32; 3]>) {
        let (mut pos, mut tris) = tetra(0.0);
        let (p2, t2) = octa(10.0);
        let base = pos.len() as u32;
        pos.extend(p2);
        tris.extend(t2.iter().map(|t| [t[0] + base, t[1] + base, t[2] + base]));
        (pos, tris)
    }

    #[test]
    fn tiny_components_are_dropped_and_a_real_piece_is_refused() {
        let (pos, tris) = two_components();
        // The 4-triangle piece is bigger than the limit: refused, not silently dropped.
        let mut alive = vec![true; tris.len()];
        assert!(drop_small_components(&pos, &tris, &mut alive, 2).is_none());
        // Allowed: the small piece is dropped, the octahedron stays.
        let mut alive = vec![true; tris.len()];
        let dropped = drop_small_components(&pos, &tris, &mut alive, 5).expect("dropped");
        assert_eq!(dropped.len(), 4);
        assert!(alive[..4].iter().all(|a| !*a), "the tetrahedron should be gone");
        assert!(alive[4..].iter().all(|a| *a), "the octahedron should stay");
        // One component: nothing to drop.
        let (p1, t1) = octa(0.0);
        let mut a1 = vec![true; t1.len()];
        assert_eq!(drop_small_components(&p1, &t1, &mut a1, 5).expect("ok").len(), 0);
    }
}
