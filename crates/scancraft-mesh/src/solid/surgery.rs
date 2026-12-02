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
//! 2. At such a place the triangles inside the ball are removed and every boundary loop is capped
//!    with a triangle fan. Removing a handle's ball leaves an annulus, so the caps close the
//!    tunnel's two mouths and the genus drops by one; a piece of a plain sheet leaves a disk whose
//!    cap restores it.
//! 3. The operation is kept only when the whole mesh's genus drops, the component count does not
//!    change and the mesh stays watertight and manifold — and only when the removed surface is
//!    mostly *unmeasured* (the solve's own invention), so a real bore that the scanner saw stays
//!    open. A bore the user marked to keep open is unmeasured too (its wall is the solve's), so
//!    every cut that would reach a kept-open site is skipped as well.
//!
//! A handle longer than the first patch ball (a tunnel along a rim) never shows its genus inside
//! it, so later rounds re-detect with `wide_patch_radius_mm` (8 mm, the first round 4.5 mm). Each
//! round ranks its candidate clusters by the share of mesh vertices around them that lies on
//! measured surface before any ball is cut: with the wide patch the hopeless boss sites are found
//! first otherwise and eat the attempt budget before the rim slits are reached.
//!
//! Costs and limits: every attempt clones the `alive` flags and scans all triangles
//! (`cut_and_cap`, `boundary_edges`, `local_chi`, `measured_share`, `compact` + `topo::analyze`),
//! so a run costs up to `max_attempts × cut_radii` mesh passes (33 s on the real input for genus
//! 10 -> 3). That is acceptable while the surgery is off by default; restricting these passes to
//! the triangles near the cut centre (the grid `handle_centres` already builds) is the next
//! speed-up if the default ever turns on. The caps are a centroid fan: on a strongly non-planar or
//! concave loop the fan can self-intersect, which the topological checks (watertight, manifold,
//! one component) do not see. The finish and repair stages smoothed it over on the inputs
//! measured so far; a real loop triangulation or the `holes` filler is the fix if it ever shows.

use super::grid::PointGrid;
use super::holes::KeepOpenSite;
use super::topo;
use glam::Vec3;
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
    /// surface (nearest measured sample within `measured_mm`).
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
            max_measured_share: 0.35,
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

/// Edges used by exactly one triangle, directed as that triangle uses them.
fn boundary_edges(tris: &[[u32; 3]], alive: &[bool]) -> Vec<(u32, u32)> {
    let mut count: HashMap<u64, (u32, u32, u32)> = HashMap::new();
    for (t, tri) in tris.iter().enumerate() {
        if !alive[t] {
            continue;
        }
        for k in 0..3 {
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            let key = ((a.min(b) as u64) << 32) | a.max(b) as u64;
            let e = count.entry(key).or_insert((0, a, b));
            e.0 += 1;
            e.1 = a;
            e.2 = b;
        }
    }
    // Sorted so the caps (and with them the triangle order of the result) do not depend on the
    // hash map's iteration order: the same input gives the same solid on every run.
    let mut out: Vec<(u32, u32)> = count.into_values().filter(|e| e.0 == 1).map(|e| (e.1, e.2)).collect();
    out.sort_unstable();
    out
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
            edges.push(((a.min(b) as u64) << 32) | a.max(b) as u64);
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
fn local_chi(pos: &[Vec3], tris: &[[u32; 3]], alive: &[bool], centre: Vec3, radius: f32) -> i64 {
    let r2 = radius * radius;
    let mut vs: HashSet<u32> = HashSet::new();
    let mut es: HashSet<(u32, u32)> = HashSet::new();
    let mut f = 0i64;
    for (t, tri) in tris.iter().enumerate() {
        if !alive[t] {
            continue;
        }
        let c = (pos[tri[0] as usize] + pos[tri[1] as usize] + pos[tri[2] as usize]) / 3.0;
        if c.distance_squared(centre) > r2 {
            continue;
        }
        f += 1;
        for k in 0..3 {
            vs.insert(tri[k]);
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            es.insert((a.min(b), a.max(b)));
        }
    }
    vs.len() as i64 - es.len() as i64 + f
}

/// Compact copy of the alive triangles for [`topo::analyze`].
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

/// Drops every component of the alive triangles with at most `max_fragment` triangles. Returns
/// `None` when a second component is bigger than that (the cut separated a real piece), else the
/// number of triangles dropped.
fn drop_small_components(pos: &[Vec3], tris: &[[u32; 3]], alive: &mut [bool], max_fragment: usize) -> Option<usize> {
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
        return Some(0);
    }
    let largest = count.values().copied().max().unwrap_or(0);
    if count.values().any(|&c| c < largest && c > max_fragment) {
        return None;
    }
    let mut dropped = 0usize;
    for (t, tri) in tris.iter().enumerate() {
        if alive[t] {
            let root = find(&mut parent, tri[0]);
            if count.get(&root).copied().unwrap_or(0) < largest {
                alive[t] = false;
                dropped += 1;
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
        let c = (pos[t[0] as usize] + pos[t[1] as usize] + pos[t[2] as usize]) / 3.0;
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

/// One cut-and-cap attempt: remove the triangles inside the ball, cap every boundary loop with a
/// fan. Returns the cap triangles and the boundary loops (vertex indices, before the cap centre
/// vertex was added), or `None` when the result is not a clean cut.
fn cut_and_cap(pos: &mut Vec<Vec3>, tris: &mut Vec<[u32; 3]>, alive: &mut Vec<bool>, centre: Vec3, radius: f32) -> Option<(usize, Vec<Vec<u32>>)> {
    let r2 = radius * radius;
    for (t, tri) in tris.iter().enumerate() {
        if !alive[t] {
            continue;
        }
        let c = (pos[tri[0] as usize] + pos[tri[1] as usize] + pos[tri[2] as usize]) / 3.0;
        if c.distance_squared(centre) <= r2 {
            alive[t] = false;
        }
    }
    let edges = boundary_edges(tris, alive);
    if edges.is_empty() {
        return None;
    }
    let mut loops = boundary_loops(&edges)?;
    // Canonical start per loop and a fixed loop order: same reason as `boundary_edges`.
    for l in loops.iter_mut() {
        if let Some((k, _)) = l.iter().enumerate().min_by_key(|(_, v)| **v) {
            l.rotate_left(k);
        }
    }
    loops.sort_unstable();
    let mut capped = 0usize;
    for l in &loops {
        if l.len() < 3 {
            return None;
        }
        let c = l.iter().map(|&v| pos[v as usize]).sum::<Vec3>() / l.len() as f32;
        let ci = pos.len() as u32;
        pos.push(c);
        for k in 0..l.len() {
            let a = l[k];
            let b = l[(k + 1) % l.len()];
            tris.push([b, a, ci]);
            alive.push(true);
            capped += 1;
        }
    }
    Some((capped, loops))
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
    // Share of the removed vertices that lies on measured surface (near a measured sample).
    let measured_share = |pos: &[Vec3], tris: &[[u32; 3]], before: &[bool], after: &[bool], c: Vec3, r: f32| -> f32 {
        let (mut n, mut m) = (0usize, 0usize);
        let r2 = (r + 0.5) * (r + 0.5);
        for (t, tri) in tris.iter().enumerate() {
            if t >= before.len() || !before[t] || after.get(t).copied().unwrap_or(false) {
                continue;
            }
            let cp = (pos[tri[0] as usize] + pos[tri[1] as usize] + pos[tri[2] as usize]) / 3.0;
            if cp.distance_squared(c) > r2 {
                continue;
            }
            for &v in tri {
                n += 1;
                let p = pos[v as usize];
                let mut near = false;
                mg.for_each_within(measured, p, cfg.measured_mm, |_, _| near = true);
                if near {
                    m += 1;
                }
            }
        }
        if n == 0 {
            1.0
        } else if measured.is_empty() {
            0.0
        } else {
            m as f32 / n as f32
        }
    };

    let mut kept_centres: Vec<Vec3> = Vec::new();
    let widest = cfg.cut_radii_mm.iter().copied().fold(0.0f32, f32::max).max(1.0);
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
        let vgrid = PointGrid::new(pos, widest);
        let approx_share = |pos: &[Vec3], c: Vec3, r: f32| -> f32 {
            let mut n = 0usize;
            vgrid.for_each_within(pos, c, r, |_, _| n += 1);
            if n == 0 || measured.is_empty() {
                return if measured.is_empty() { 0.0 } else { 1.0 };
            }
            let mut m = 0usize;
            vgrid.for_each_within(pos, c, r, |i, _| {
                let mut near = false;
                mg.for_each_within(measured, pos[i as usize], cfg.measured_mm, |_, _| near = true);
                if near {
                    m += 1;
                }
            });
            m as f32 / n as f32
        };
        let mut scored: Vec<(f32, Vec3)> = centres
            .into_iter()
            .map(|c| (cfg.cut_radii_mm.iter().map(|&r| approx_share(pos, c, r)).fold(1.0f32, f32::min), c))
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
                let patch_r = r + 2.0;
                let chi0 = local_chi(pos, tris, &alive, c, patch_r);
                let before_tris = tris.len();
                let before_pos = pos.len();
                let before_alive = alive.clone();
                let Some((capped, loops)) = cut_and_cap(pos, tris, &mut alive, c, r) else {
                    tris.truncate(before_tris);
                    pos.truncate(before_pos);
                    alive = before_alive;
                    continue;
                };
                // Tiny pieces the cut freed are dropped, like `topo::filter_components` drops
                // fragments; a cut that separates a real piece is refused.
                let dropped_frags = match drop_small_components(pos, tris, &mut alive, cfg.max_fragment_triangles) {
                    Some(n) => n,
                    None => {
                        rep.refused_component += 1;
                        if debug {
                            eprintln!("cut at ({:.1},{:.1},{:.1}) r {r}: refused: the cut separated a component larger than {} triangles", c.x, c.y, c.z, cfg.max_fragment_triangles);
                        }
                        tris.truncate(before_tris);
                        pos.truncate(before_pos);
                        alive = before_alive;
                        continue;
                    }
                };
                let chi1 = local_chi(pos, tris, &alive, c, patch_r);
                // χ = 2 − 2g, so a genus drop of one raises χ by two. A dropped fragment may
                // reach outside the local patch, so then the whole mesh is counted.
                let dgenus = if dropped_frags > 0 {
                    genus_fast(pos, tris, &alive) - rep.genus_after
                } else {
                    (chi0 - chi1) / 2
                };
                let g = rep.genus_after + dgenus;
                let share = measured_share(pos, tris, &before_alive, &alive, c, r);
                // Share of the cut's own seam (the boundary loops the caps close) that lies on
                // measured surface. A real bore's mouth is measured right up to the seam; an
                // invented tunnel mouth is completed surface, so this is the sharper
                // discriminator; it is reported for tuning.
                let (mut ln, mut lm) = (0usize, 0usize);
                for l in &loops {
                    for &v in l {
                        ln += 1;
                        if !measured.is_empty() {
                            let mut near = false;
                            mg.for_each_within(measured, pos[v as usize], cfg.measured_mm, |_, _| near = true);
                            if near {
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
                        loops.len()
                    );
                }
                let mut why = String::new();
                let ok = if dgenus >= 0 {
                    rep.refused_genus += 1;
                    why = format!("genus change {dgenus}");
                    false
                } else if share > cfg.max_measured_share {
                    rep.refused_share += 1;
                    why = format!("measured share {share:.2} > {:.2}", cfg.max_measured_share);
                    false
                } else {
                    let (cp, ct) = compact(pos, tris, &alive);
                    let t = topo::analyze(&cp, &ct);
                    let good = t.watertight && t.manifold && t.components.len() == 1;
                    if !good {
                        rep.refused_topology += 1;
                        let sizes: Vec<usize> = t.components.iter().map(|c| c.triangles).collect();
                        why = format!("topology: watertight {} manifold {} components {:?}", t.watertight, t.manifold, sizes);
                    }
                    good
                };
                if debug && !why.is_empty() {
                    eprintln!("  refused: {why}");
                }
                if ok {
                    rep.genus_after = g;
                    rep.kept += 1;
                    rep.dropped_fragments += dropped_frags;
                    rep.capped_loops += capped;
                    rep.kept_measured_share = share;
                    rep.removed_triangles += (0..before_tris).filter(|&t| before_alive[t] && !alive[t]).count();
                    rep.cuts.push((c, r));
                    kept_centres.push(c);
                    break;
                }
                tris.truncate(before_tris);
                pos.truncate(before_pos);
                alive = before_alive;
            }
        }
    }

    if rep.kept > 0 {
        let (p2, t2) = compact(pos, tris, &alive);
        *pos = p2;
        *tris = t2;
    }
    rep.seconds = t0.elapsed().as_secs_f64();
    rep
}

#[cfg(test)]
mod tests {
    use super::*;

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
        assert!(t.watertight && t.manifold, "{t:?}");
        assert_eq!(t.components.len(), 1);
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
    fn clusters_most_likely_to_be_innocent_are_tried_first() {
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
        assert_eq!(drop_small_components(&pos, &tris, &mut alive, 2), None);
        // Allowed: the small piece is dropped, the octahedron stays.
        let mut alive = vec![true; tris.len()];
        assert_eq!(drop_small_components(&pos, &tris, &mut alive, 5), Some(4));
        assert!(alive[..4].iter().all(|a| !*a), "the tetrahedron should be gone");
        assert!(alive[4..].iter().all(|a| *a), "the octahedron should stay");
        // One component: nothing to drop.
        let (p1, t1) = octa(0.0);
        let mut a1 = vec![true; t1.len()];
        assert_eq!(drop_small_components(&p1, &t1, &mut a1, 5), Some(0));
    }
}
