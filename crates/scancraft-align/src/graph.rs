//! Aligning all passes of a project at once.
//!
//! Every pair of passes is measured with [`align_robust`]. Edges that are plausible (not Poor)
//! and found in both directions are kept. A maximum-quality spanning tree from the reference pass
//! gives every pass its transform, pairs without a kept edge are composed through the tree, and
//! every kept edge outside the tree closes a cycle whose residual is checked: while some cycle
//! does not close, the edge that breaks the most cycles is rejected and the tree rebuilt.
//!
//! Passes on the two sides of a wall are placed at one thickness, whichever pair they were measured by
//! ([`agree_on_walls`]); where the ways through a third pass disagree about it, the range of the
//! thickness is widened instead ([`crate::ThroughWall::range_mm`]).
//!
//! This finds passes that share no surface with the reference directly, e.g. an inside scan of a
//! shell part that only meets the outside scan through a second inside scan.

use rayon::prelude::*;
use scancraft_core::Transform;

use crate::global::{align_ordinary, align_robust, align_walls, Ambiguity, Candidate, Consistency, RobustAlignment, RobustConfig};
use crate::cloud::extent;
use crate::quality::QualityConfig;
use crate::thin_wall;
use crate::wall_thickness::{ThicknessRange, WallPair};
use crate::{compose, evaluate, probe, Agreement, AlignError, PassCloud, Quality, Verdict};

/// Points per pass used to measure cycle residuals.
const PROBE_POINTS: usize = 2000;

/// Settings for [`align_all`].
#[derive(Debug, Clone)]
pub struct GraphConfig {
    /// How each pair is measured.
    pub robust: RobustConfig,
    /// Use Uncertain edges too (after the Good ones); otherwise only Good edges are kept.
    pub accept_fair: bool,
    /// Keep only edges found the same way in both directions ([`RobustAlignment::consistent`]).
    /// Has no effect when [`RobustConfig::both_directions`] is off: nothing was checked then.
    pub require_consistent: bool,
    /// A cycle closes when going round it turns by at most this...
    pub max_cycle_rotation_deg: f32,
    /// ...and moves the first pass's points by at most this (RMS), mm.
    pub max_cycle_offset_mm: f32,
    /// The same limits for an edge found through a wall ([`crate::ThroughWall`]): its pose and
    /// its thickness are measured together and trade off along a smooth shell, so a loop it does
    /// not close well shows the pose is off by about that much.
    pub max_wall_cycle_rotation_deg: f32,
    /// See [`GraphConfig::max_wall_cycle_rotation_deg`], mm.
    pub max_wall_cycle_offset_mm: f32,
    /// Sample grid for scoring the composed pairs, mm; 0: not scored.
    pub composed_sample_mm: f32,
    /// The thin-wall search ([`measure_edges`]) tries at most this many pairs between two groups of
    /// passes...
    pub max_wall_pairs: usize,
    /// ...this many at a time (in parallel), stopping after a batch that connects them.
    pub wall_batch: usize,
}

impl Default for GraphConfig {
    fn default() -> Self {
        GraphConfig { robust: RobustConfig::default(), accept_fair: true, require_consistent: true, max_cycle_rotation_deg: 3.0, max_cycle_offset_mm: 5.0, max_wall_cycle_rotation_deg: 1.0, max_wall_cycle_offset_mm: 0.5, composed_sample_mm: 1.5, max_wall_pairs: 4, wall_batch: 2 }
    }
}

/// Why an edge is not used.
#[derive(Debug, Clone, PartialEq)]
pub enum Rejection {
    /// No alignment was found.
    Failed(AlignError),
    /// The best result is Poor (or Uncertain, when only Good edges are kept).
    Poor,
    /// Aligning the other way round gives a different result.
    Inconsistent,
    /// It does not close the cycles it is part of.
    Cycle,
}

/// What became of a measured edge.
#[derive(Debug, Clone, PartialEq)]
pub enum EdgeState {
    /// Part of the spanning tree: it places a pass.
    Tree,
    /// Kept outside the tree; the cycle it closes was checked and closes.
    Kept,
    /// Kept, but neither pass is connected to the reference.
    Unreached,
    Rejected(Rejection),
}

/// One measured pair of passes.
#[derive(Debug, Clone)]
pub struct GraphEdge {
    pub from: usize,
    pub to: usize,
    /// `to <- from`; `None` when nothing was found.
    pub transform: Option<Transform>,
    /// `from` moved onto `to`, and the reverse.
    pub quality: Quality,
    pub reverse: Quality,
    pub verdict: Verdict,
    /// Ranking score ([`crate::Candidate::score`]).
    pub score: f32,
    /// Best result against the closest one found the other way round.
    pub agreement: Option<Agreement>,
    /// How the direction check was decided ([`Consistency`]).
    pub consistency: Consistency,
    /// What the seeded reverse ICP found, when one decided a [`Consistency::ReverseIcp`] edge:
    /// how far its result lies from the edge's own pose. `None` when it was not run. The app can
    /// show this instead of `agreement` (which holds the unseeded runs) on such an edge.
    pub reverse_check: Option<Agreement>,
    pub consistent: bool,
    /// Another placement of the pair that explains the data nearly as well as this one
    /// ([`RobustAlignment::ambiguity`]); the edge is then a guess between them.
    pub ambiguity: Option<Ambiguity>,
    /// The pair was placed as the two faces of a thin wall that share no surface
    /// ([`crate::thin_wall`]).
    pub through_wall: Option<crate::thin_wall::ThroughWall>,
    /// The thin-wall search was run for this pair ([`measure_edges`] runs it only where the
    /// ordinary results leave the pair's passes unconnected).
    pub wall_search: bool,
    /// The ordinary result leaves room for a thin wall ([`crate::thin_wall::wanted`]): not Good and
    /// consistent, or covering little of a sheet-like pass. Such an edge does not connect passes
    /// for the purpose of deciding where the wall search is worth running.
    pub wall_wanted: bool,
    pub state: EdgeState,
}

impl GraphEdge {
    /// The edge for one [`align_robust`] result (`from` moved onto `to`), kept or rejected as
    /// `config` says.
    pub fn new(from: usize, to: usize, result: Result<RobustAlignment, AlignError>, config: &GraphConfig) -> Self {
        match result {
            Err(e) => GraphEdge {
                from,
                to,
                transform: None,
                quality: Quality::NONE,
                reverse: Quality::NONE,
                verdict: Verdict::Poor,
                score: 0.0,
                agreement: None,
                consistency: Consistency::Unconfirmed,
                reverse_check: None,
                consistent: false,
                ambiguity: None,
                through_wall: None,
                wall_search: false,
                wall_wanted: true,
                state: EdgeState::Rejected(Rejection::Failed(e)),
            },
            Ok(r) => {
                let verdict = r.verdict();
                let state = if verdict == Verdict::Poor || (verdict == Verdict::Fair && !config.accept_fair) {
                    EdgeState::Rejected(Rejection::Poor)
                } else if config.require_consistent && config.robust.both_directions && !r.consistent {
                    EdgeState::Rejected(Rejection::Inconsistent)
                } else {
                    EdgeState::Kept
                };
                GraphEdge {
                    from,
                    to,
                    transform: Some(r.transform()),
                    quality: r.best.alignment.quality,
                    reverse: r.best.reverse,
                    verdict,
                    score: r.best.score(),
                    agreement: r.agreement,
                    consistency: r.consistency,
                    reverse_check: r.reverse_check,
                    consistent: r.consistent,
                    ambiguity: r.ambiguity,
                    through_wall: r.best.through_wall,
                    wall_search: false,
                wall_wanted: config.robust.thin_wall.as_ref().is_some_and(|w| !(verdict == Verdict::Good && r.consistent && r.best.alignment.quality.contact() >= w.settled_contact)),
                    state,
                }
            }
        }
    }

    /// Kept (in the tree or not).
    pub fn accepted(&self) -> bool {
        matches!(self.state, EdgeState::Tree | EdgeState::Kept | EdgeState::Unreached)
    }

    /// Links passes `a` and `b` (either way round).
    pub fn joins(&self, a: usize, b: usize) -> bool {
        (self.from == a && self.to == b) || (self.from == b && self.to == a)
    }
}

/// How strongly a pair's pose is confirmed, as a rank for [`GraphEdge::evidence`]:
/// found independently in both directions, only by the seeded reverse ICP (a local check, not
/// an independent search), or not checked.
fn confirmation_rank(consistency: Consistency) -> u8 {
    match consistency {
        Consistency::BothDirections => 2,
        Consistency::ReverseIcp => 1,
        _ => 0,
    }
}

impl GraphEdge {
    /// The evidence a pair's pose rests on, without its score: the verdict, how the pose was
    /// confirmed ([`Consistency`]), whether a rival placement exists, and overlap or through a
    /// wall. Orders the tree ([`GraphEdge::priority`]) and says which side of a contradiction
    /// is the weaker one (the contested passes of [`solve_graph`]).
    fn evidence(&self) -> (u8, u8, u8, u8) {
        (
            u8::from(self.verdict == Verdict::Good),
            confirmation_rank(self.consistency),
            u8::from(self.ambiguity.is_none()),
            u8::from(self.through_wall.is_none()),
        )
    }

    /// Tree order: Good before Uncertain, a pair confirmed in both directions before one
    /// confirmed by the reverse fit only, a clear edge before an ambiguous one of the same
    /// evidence, an overlap before a placement found through a wall (it measures the pose and
    /// the thickness together, so it is the weaker evidence), then by score.
    fn priority(&self) -> (u8, u8, u8, u8, f32) {
        let (good, confirmed, clear, overlap) = self.evidence();
        (good, confirmed, clear, overlap, self.score)
    }

    /// `other <- pass` along this edge, `pass` being one of its ends.
    fn towards_other(&self, pass: usize) -> Transform {
        let t = self.transform.unwrap_or_default();
        if pass == self.from { t } else { t.inverse() }
    }
}

/// A pair of passes placed through the tree instead of by a kept edge of their own.
#[derive(Debug, Clone)]
pub struct ComposedEdge {
    pub from: usize,
    pub to: usize,
    /// `to <- from`.
    pub transform: Transform,
    /// The passes from `from` to `to` through the tree.
    pub path: Vec<usize>,
    /// How the composed fit looks (`from` moved onto `to`); `None` when not scored.
    pub quality: Option<Quality>,
    /// The most ambiguous edge on the way (see [`GraphResult::ambiguous`]).
    pub ambiguity: Option<PathAmbiguity>,
}

/// An ambiguous edge a placement depends on: the pose of every pass beyond it in the tree is a
/// guess between its rivals.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PathAmbiguity {
    /// The ambiguous edge (index into [`GraphResult::edges`]).
    pub edge: usize,
    /// Its rival's score over the edge's own ([`Ambiguity::ratio`]); the largest on the path.
    pub ratio: f32,
}

/// One cycle check: a kept edge outside the tree against the tree's path between its passes.
#[derive(Debug, Clone)]
pub struct CycleCheck {
    /// The closing edge (index into [`GraphResult::edges`]).
    pub edge: usize,
    /// The passes round the cycle: the edge's `from`, through the tree, to its `to`.
    pub passes: Vec<usize>,
    /// Measured against composed `to <- from`, on `from`'s points.
    pub residual: Agreement,
    pub closed: bool,
}

/// The result of [`align_all`].
#[derive(Debug, Clone)]
pub struct GraphResult {
    pub reference: usize,
    /// `reference <- pass` for every pass, `None` for passes not connected to the reference.
    pub poses: Vec<Option<Transform>>,
    /// Each pass's parent in the spanning tree (`None` for the reference and unconnected passes).
    pub parents: Vec<Option<usize>>,
    /// Every measured pair, with what became of it.
    pub edges: Vec<GraphEdge>,
    /// Connected pairs without a kept edge, composed through the tree.
    pub composed: Vec<ComposedEdge>,
    /// Every cycle check made, in order: those that failed (and got an edge rejected), then the
    /// final ones.
    pub cycles: Vec<CycleCheck>,
    /// Passes that could not be connected to the reference.
    pub unconnected: Vec<usize>,
    /// Per pass: the most ambiguous tree edge on its way to the reference, so a pass placed
    /// through an ambiguous edge inherits the flag (`None`: every edge on the way is clear, and
    /// for the reference and unconnected passes).
    pub ambiguous: Vec<Option<PathAmbiguity>>,
    /// Per pass: its placement contradicts a pair that was itself Good and confirmed and was
    /// rejected as [`Rejection::Cycle`]. The contradiction is blamed on the weaker side: the pass
    /// was placed through a tree edge whose evidence is strictly weaker than that pair's, so
    /// another pair of scans says it lies elsewhere. Where no edge on the path is strictly
    /// weaker, every edge of equal evidence on the path is blamed instead, and so is every pass
    /// hanging on any of them. Such a pass is never Good, and neither is one that hangs on it
    /// (see [`GraphResult::is_contested`]).
    pub contested: Vec<bool>,
    /// Per pass: placed through a tree edge whose own verdict was not Good (`accept_fair` lets
    /// an Uncertain pair into the tree). The pair did not hold the pass surely, so the placement
    /// is a guess however well the union of the others fits it. Only the pass's own tree edge
    /// counts, not the edges above it (see [`GraphResult::is_uncertain`]).
    pub uncertain: Vec<bool>,
}

impl GraphResult {
    /// Every pass has a transform to the reference.
    pub fn connected(&self) -> bool {
        self.unconnected.is_empty()
    }

    /// The pass's placement is a guess between rivals (see [`GraphResult::ambiguous`]).
    pub fn is_ambiguous(&self, pass: usize) -> bool {
        self.ambiguous.get(pass).is_some_and(|a| a.is_some())
    }

    /// The pass's placement is contested: a Good, confirmed pair rejected as [`Rejection::Cycle`]
    /// says it lies elsewhere (see [`GraphResult::contested`]). Never Good.
    pub fn is_contested(&self, pass: usize) -> bool {
        self.contested.get(pass).copied().unwrap_or(false)
    }

    /// The pass was placed through a pair whose own verdict was not Good (see
    /// [`GraphResult::uncertain`]). Never Good.
    pub fn is_uncertain(&self, pass: usize) -> bool {
        self.uncertain.get(pass).copied().unwrap_or(false)
    }

    /// The edge between `a` and `b`, if that pair was measured.
    pub fn edge(&self, a: usize, b: usize) -> Option<&GraphEdge> {
        self.edges.iter().find(|e| e.joins(a, b))
    }
}

/// Aligns all `passes` to `passes[reference]`: measures every pair ([`measure_edges`]), then
/// builds and checks the graph ([`solve_graph`]).
pub fn align_all(passes: &[PassCloud], reference: usize, config: &GraphConfig) -> GraphResult {
    let mut edges = measure_edges(passes, config);
    agree_on_walls(passes, &mut edges, config);
    solve_graph(passes, reference, edges, config)
}

/// Passes joined into groups, by the smallest pass of each.
struct Groups(Vec<usize>);

impl Groups {
    fn new<'a>(n: usize, joined_by: impl Iterator<Item = &'a GraphEdge>) -> Groups {
        let mut groups = Groups((0..n).collect());
        for e in joined_by {
            let (a, b) = (groups.of(e.from), groups.of(e.to));
            groups.0[a.max(b)] = a.min(b);
        }
        groups
    }

    fn of(&mut self, mut k: usize) -> usize {
        while self.0[k] != k {
            self.0[k] = self.0[self.0[k]];
            k = self.0[k];
        }
        k
    }

    /// The edges of `ids` (indices into `edges`) that lie between two groups, by those two groups.
    fn between(&mut self, edges: &[GraphEdge], ids: impl Iterator<Item = usize>) -> Vec<Vec<usize>> {
        let mut by_pair: Vec<((usize, usize), Vec<usize>)> = Vec::new();
        for k in ids {
            let (a, b) = (self.of(edges[k].from), self.of(edges[k].to));
            if a == b {
                continue;
            }
            let key = (a.min(b), a.max(b));
            match by_pair.iter_mut().find(|(g, _)| *g == key) {
                Some((_, ks)) => ks.push(k),
                None => by_pair.push((key, vec![k])),
            }
        }
        by_pair.into_iter().map(|(_, ks)| ks).collect()
    }
}

/// One wall has one thickness. Two groups of passes, each held together by ordinary overlaps, can be
/// joined through the wall by several pairs, and each of those read the thickness for itself: their
/// readings are put together ([`crate::ThicknessRange::joined`]: the surest one decides, and where they
/// exclude each other the range spans them), and every pair is placed at the thickness that comes out.
pub fn agree_on_walls(passes: &[PassCloud], edges: &mut [GraphEdge], config: &GraphConfig) {
    let Some(wall) = &config.robust.thin_wall else { return };
    let placed = |e: &GraphEdge| e.accepted() && e.through_wall.is_some();
    let mut groups = Groups::new(passes.len(), edges.iter().filter(|e| e.accepted() && e.through_wall.is_none()));
    let walls = groups.between(edges, (0..edges.len()).filter(|&k| placed(&edges[k])));
    for ids in walls.into_iter().filter(|ids| ids.len() > 1) {
        let mut read: Vec<ThicknessRange> = ids.iter().filter_map(|&k| edges[k].through_wall?.range()).collect();
        read.sort_by(|a, b| (a.high_mm - a.low_mm).total_cmp(&(b.high_mm - b.low_mm)));
        let Some(range) = read.into_iter().reduce(|a, b| a.joined(&b)) else { continue };
        let held_mm = wall.known().unwrap_or(range.value_mm);
        let again: Vec<(usize, Option<(Candidate, Option<f32>)>)> = ids
            .par_iter()
            .map(|&k| {
                let e = &edges[k];
                let own = e.through_wall.map_or(held_mm, |w| w.thickness_mm);
                let moved = wall.known().is_none() && (own - held_mm).abs() > SAME_THICKNESS_MM;
                let (from, to) = (&passes[e.from], &passes[e.to]);
                let placed = e.transform.filter(|_| moved).map(|t| {
                    let pair = WallPair::new(from, to);
                    let t = pair.hold(&t, held_mm);
                    (t, pair.sideways(&t, held_mm))
                });
                (k, placed.map(|(t, sideways)| (crate::manual::measure_pair(from, to, &t, config.robust.global.fine_voxel_mm), sideways)))
            })
            .collect();
        for (k, c) in again {
            let e = &mut edges[k];
            let Some(tw) = e.through_wall.as_mut() else { continue };
            tw.range_mm = Some((range.low_mm, range.high_mm));
            let Some((c, sideways_mm, shell)) = c.and_then(|(c, sideways)| Some((c, sideways, c.alignment.quality.wall()?))).filter(|(c, ..)| c.verdict() == e.verdict) else { continue };
            (tw.thickness_mm, tw.spread_mm, tw.fraction, tw.sideways_mm) = (shell.thickness_mm(), shell.iqr_mm, shell.fraction, sideways_mm);
            tw.reverse_fraction = c.reverse.wall().map_or(0.0, |w| w.fraction);
            (e.transform, e.quality, e.reverse, e.score) = (Some(c.alignment.transform), c.alignment.quality, c.reverse, c.score());
        }
    }
}

/// Two placements through a wall whose thicknesses differ by less are at the same one, mm.
const SAME_THICKNESS_MM: f32 = 0.05;

/// Every pair `i < j` aligned with [`align_robust`] (`i` moved onto `j`), in parallel.
///
/// Two phases. The ordinary search runs for every pair ([`align_ordinary`]). The thin-wall search
/// ([`align_walls`], which continues from that result: nothing is computed twice) runs only where
/// it can connect passes the ordinary edges leave apart ([`wall_search_groups`]): for each pair
/// of such groups at most [`GraphConfig::max_wall_pairs`] pairs, the most plausible first, in
/// batches of [`GraphConfig::wall_batch`] run in parallel, and no further batch once a pair is
/// placed Good and consistent. Unrelated or already connected pairs (most of the n(n-1)/2 pairs of
/// a project) never pay for it; a through-wall edge between passes connected anyway is not looked
/// for.
pub fn measure_edges(passes: &[PassCloud], config: &GraphConfig) -> Vec<GraphEdge> {
    let n = passes.len();
    let pairs: Vec<(usize, usize)> = (0..n).flat_map(|i| (i + 1..n).map(move |j| (i, j))).collect();
    let Some(wall) = &config.robust.thin_wall else {
        return pairs.par_iter().map(|&(i, j)| GraphEdge::new(i, j, align_robust(&passes[i], &passes[j], &config.robust), config)).collect();
    };
    let ordinary: Vec<Result<RobustAlignment, crate::AlignError>> = pairs.par_iter().map(|&(i, j)| align_ordinary(&passes[i], &passes[j], &config.robust)).collect();
    let mut edges: Vec<GraphEdge> = pairs
        .par_iter()
        .zip(&ordinary)
        .map(|(&(i, j), r)| {
            let mut edge = GraphEdge::new(i, j, r.clone(), config);
            edge.wall_wanted = r.as_ref().map_or(true, |o| thin_wall::wanted(&passes[i], &passes[j], o, wall));
            edge
        })
        .collect();
    // The more alike two passes are in size, the more likely they are the two faces of one part.
    let extents: Vec<f32> = passes.iter().map(|p| extent(&p.points)).collect();
    let alike = |k: usize| -> i32 {
        let (a, b) = (extents[edges[k].from], extents[edges[k].to]);
        (10.0 * a.min(b) / a.max(b).max(1e-3)).round() as i32
    };
    let groups: Vec<Vec<usize>> = wall_search_groups(&edges, n)
        .into_iter()
        .map(|mut g| {
            g.sort_by(|&a, &b| alike(b).cmp(&alike(a)).then(edges[b].score.total_cmp(&edges[a].score)));
            g.truncate(config.max_wall_pairs);
            g
        })
        .collect();
    let searched: Vec<Vec<(usize, GraphEdge)>> = groups
        .par_iter()
        .map(|group| {
            let mut done = Vec::new();
            for batch in group.chunks(config.wall_batch.max(1)) {
                let found: Vec<(usize, GraphEdge)> = batch
                    .par_iter()
                    .map(|&k| {
                        let (i, j) = (edges[k].from, edges[k].to);
                        let mut edge = GraphEdge::new(i, j, align_walls(&passes[i], &passes[j], &config.robust, ordinary[k].clone()), config);
                        edge.wall_search = true;
                        edge.wall_wanted = edge.through_wall.is_none() && edges[k].wall_wanted;
                        (k, edge)
                    })
                    .collect();
                // The groups of passes are connected by a Good, consistent pair: the rest is not needed.
                let connected = found.iter().any(|(_, e)| e.accepted() && e.verdict == Verdict::Good && e.consistent);
                done.extend(found);
                if connected {
                    break;
                }
            }
            done
        })
        .collect();
    for (k, edge) in searched.into_iter().flatten() {
        edges[k] = edge;
    }
    edges
}

/// The pairs worth a thin-wall search, grouped by the two groups of passes they would connect
/// (indices into `edges`).
///
/// An edge *connects* when it is accepted-quality (found, Good, consistent) and the ordinary result
/// leaves no room for a thin wall (`!wall_wanted`, see [`crate::thin_wall::wanted`]): such edges join
/// the passes into groups. A pair inside a group is connected anyway; only a pair between two
/// groups whose own edge does not connect can add a connection.
pub fn wall_search_groups(edges: &[GraphEdge], n: usize) -> Vec<Vec<usize>> {
    let connects = |e: &GraphEdge| e.transform.is_some() && e.verdict == Verdict::Good && e.consistent && !e.wall_wanted;
    let mut groups = Groups::new(n, edges.iter().filter(|e| connects(e)));
    groups.between(edges, (0..edges.len()).filter(|&k| !connects(&edges[k]) && edges[k].wall_wanted))
}

/// Spanning tree over the accepted edges: per pass its (parent, edge) and `reference <- pass`.
struct Tree {
    links: Vec<Option<(usize, usize)>>,
    poses: Vec<Option<Transform>>,
}

impl Tree {
    /// Prim's algorithm from `reference`, always adding the best accepted edge that reaches a new
    /// pass.
    fn build(n: usize, reference: usize, edges: &[GraphEdge]) -> Tree {
        let mut tree = Tree { links: vec![None; n], poses: vec![None; n] };
        tree.poses[reference] = Some(Transform::default());
        loop {
            let next = edges
                .iter()
                .enumerate()
                .filter(|(_, e)| e.accepted() && tree.poses[e.from].is_some() != tree.poses[e.to].is_some())
                .max_by(|a, b| a.1.priority().partial_cmp(&b.1.priority()).unwrap_or(std::cmp::Ordering::Equal));
            let Some((k, e)) = next else { break };
            let (parent, child) = if tree.poses[e.from].is_some() { (e.from, e.to) } else { (e.to, e.from) };
            let parent_pose = tree.poses[parent].unwrap_or_default();
            tree.poses[child] = Some(compose(&parent_pose, &e.towards_other(child)));
            tree.links[child] = Some((parent, k));
        }
        tree
    }

    /// The most ambiguous edge among `edge_ids` (tree edges of `edges`), if any is.
    fn ambiguity_of(edges: &[GraphEdge], edge_ids: impl IntoIterator<Item = usize>) -> Option<PathAmbiguity> {
        edge_ids
            .into_iter()
            .filter_map(|k| edges[k].ambiguity.map(|a| PathAmbiguity { edge: k, ratio: a.ratio }))
            .max_by(|a, b| a.ratio.total_cmp(&b.ratio))
    }

    /// `b <- a` through the tree (both connected).
    fn relative(&self, a: usize, b: usize) -> Transform {
        compose(&self.poses[b].unwrap_or_default().inverse(), &self.poses[a].unwrap_or_default())
    }

    /// The passes from `a` to `b` through the tree and the edges on the way.
    fn path(&self, a: usize, b: usize) -> (Vec<usize>, Vec<usize>) {
        let up = |mut p: usize| {
            let mut chain = vec![(p, None)];
            while let Some((parent, edge)) = self.links[p] {
                chain.push((parent, Some(edge)));
                p = parent;
            }
            chain
        };
        let (ua, ub) = (up(a), up(b));
        // Lowest common ancestor: the first pass of a's chain that is also on b's.
        let (ia, ib) = ua.iter().enumerate().find_map(|(i, (p, _))| ub.iter().position(|(q, _)| q == p).map(|j| (i, j))).unwrap_or((ua.len() - 1, ub.len() - 1));
        let mut passes: Vec<usize> = ua[..=ia].iter().map(|x| x.0).collect();
        passes.extend(ub[..ib].iter().rev().map(|x| x.0));
        // The edge leading up from a chain entry is stored with its parent (the next entry).
        let edges = ua[1..=ia].iter().chain(ub[1..=ib].iter()).filter_map(|x| x.1).collect();
        (passes, edges)
    }
}

/// Builds the graph from measured `edges` (any [`EdgeState`]; rejected ones stay rejected):
/// spanning tree, cycle checks with rejection of the edges that break cycles, composed pairs.
pub fn solve_graph(passes: &[PassCloud], reference: usize, mut edges: Vec<GraphEdge>, config: &GraphConfig) -> GraphResult {
    let n = passes.len();
    let probes: Vec<Vec<glam::Vec3>> = passes.iter().map(|p| probe(&p.points, PROBE_POINTS)).collect();
    let mut cycles = Vec::new();
    let mut cycle_rejected: Vec<usize> = Vec::new();
    let tree = loop {
        for e in edges.iter_mut().filter(|e| e.accepted()) {
            e.state = EdgeState::Kept;
        }
        let tree = Tree::build(n, reference, &edges);
        for &(_, k) in tree.links.iter().flatten() {
            edges[k].state = EdgeState::Tree;
        }
        let mut checks = Vec::new();
        let mut bad_edges: Vec<Vec<usize>> = Vec::new();
        let wall_edge: Vec<bool> = edges.iter().map(|e| e.through_wall.is_some()).collect();
        for (k, e) in edges.iter_mut().enumerate().filter(|(_, e)| e.state == EdgeState::Kept) {
            if tree.poses[e.from].is_none() || tree.poses[e.to].is_none() {
                e.state = EdgeState::Unreached;
                continue;
            }
            let predicted = tree.relative(e.from, e.to);
            let residual = Agreement::between(&e.transform.unwrap_or_default(), &predicted, &probes[e.from]);
            let (path, on_path) = tree.path(e.from, e.to);
            // A loop with a placement through a wall anywhere on it (the closing edge or a tree
            // edge) is only as good as that edge, whose pose and thickness trade off: the tight limits.
            let through_wall = e.through_wall.is_some() || on_path.iter().any(|&k| wall_edge[k]);
            let ordinary_close = residual.within(config.max_cycle_rotation_deg, config.max_cycle_offset_mm);
            let closed = if through_wall { residual.within(config.max_wall_cycle_rotation_deg, config.max_wall_cycle_offset_mm) } else { ordinary_close };
            if !closed {
                let loop_edges = on_path.into_iter().chain([k]);
                // A loop that closes by the ordinary limits and fails only the tight ones is not a
                // wrong ordinary edge: the placement through the wall is the inaccurate part, and the
                // blame falls on the through-wall edges of the loop alone.
                bad_edges.push(if through_wall && ordinary_close { loop_edges.filter(|&j| wall_edge[j]).collect() } else { loop_edges.collect() });
            }
            checks.push(CycleCheck { edge: k, passes: path, residual, closed });
        }
        if bad_edges.is_empty() {
            cycles.extend(checks);
            break tree;
        }
        // Reject the edge in the most open cycles; among those, the weakest.
        let mut count = vec![0usize; edges.len()];
        for k in bad_edges.iter().flatten() {
            count[*k] += 1;
        }
        let worst = (0..edges.len())
            .filter(|&k| count[k] > 0)
            .max_by(|&a, &b| count[a].cmp(&count[b]).then(edges[b].priority().partial_cmp(&edges[a].priority()).unwrap_or(std::cmp::Ordering::Equal)))
            .unwrap_or(bad_edges[0][0]);
        log::debug!("align_all: edge {}-{} breaks {} cycle(s), rejected", edges[worst].from, edges[worst].to, count[worst]);
        edges[worst].state = EdgeState::Rejected(Rejection::Cycle);
        cycle_rejected.push(worst);
        cycles.extend(checks.into_iter().filter(|c| !c.closed));
    };

    // A Good, confirmed pair rejected as `Cycle` contradicts the tree's placement of its two
    // passes. The contradiction is blamed on the weaker side: a tree edge on the path between
    // the pair's passes whose evidence is strictly weaker than the pair's own puts the passes
    // beyond it where the pair says they are not. Those passes are contested — another pair of
    // scans says they lie elsewhere — and so is every pass that hangs on them. When the rejected
    // pair itself is the weaker evidence, nothing is contested: it was right to throw it out.
    // When no tree edge on the path is strictly weaker, the pair and the path rest on equal
    // evidence and nobody knows which side is wrong: every edge of equal evidence on the path is
    // blamed then, so no equal-evidence contradiction stays silently Good.
    let mut contested = vec![false; n];
    let mut children: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (c, link) in tree.links.iter().enumerate() {
        if let Some((parent, _)) = link {
            children[*parent].push(c);
        }
    }
    for &k in &cycle_rejected {
        let e = &edges[k];
        if e.verdict != Verdict::Good || !e.consistent || e.transform.is_none() {
            continue;
        }
        if tree.poses[e.from].is_none() || tree.poses[e.to].is_none() {
            continue;
        }
        let predicted = tree.relative(e.from, e.to);
        let residual = Agreement::between(&e.transform.unwrap_or_default(), &predicted, &probes[e.from]);
        let (_, on_path) = tree.path(e.from, e.to);
        let through_wall = e.through_wall.is_some() || on_path.iter().any(|&j| edges[j].through_wall.is_some());
        let closed = if through_wall {
            residual.within(config.max_wall_cycle_rotation_deg, config.max_wall_cycle_offset_mm)
        } else {
            residual.within(config.max_cycle_rotation_deg, config.max_cycle_offset_mm)
        };
        if closed {
            continue;
        }
        // Blame the tree edges on the path that are strictly weaker than the rejected pair.
        // When none is strictly weaker, the contradiction sits between equals: nobody knows
        // which side is wrong, so every edge of equal evidence on the path is blamed and every
        // pass hanging on any of them is in doubt. A pass placed through none of them keeps its
        // verdict. Blaming only the strictly weaker edges (never `<=`) keeps a right pass its
        // Good when a weaker edge further down the path is the one at fault.
        let weaker: Vec<usize> = on_path.iter().copied().filter(|&j| edges[j].evidence() < e.evidence()).collect();
        let blamed: Vec<usize> = if weaker.is_empty() {
            on_path.iter().copied().filter(|&j| edges[j].evidence() == e.evidence()).collect()
        } else {
            weaker
        };
        for &j in &blamed {
            // The child end of tree edge `j`: everything placed through it is contested.
            let other = |c: usize| if c == edges[j].from { edges[j].to } else { edges[j].from };
            let Some(child) = [edges[j].from, edges[j].to].into_iter().find(|&c| tree.links[c].is_some_and(|(p, kk)| kk == j && p == other(c))) else { continue };
            let mut stack = vec![child];
            while let Some(p) = stack.pop() {
                if contested[p] {
                    continue;
                }
                contested[p] = true;
                stack.extend(children[p].iter().copied());
            }
        }
    }

    // Connected pairs without a kept edge, composed through the tree.
    let pairs: Vec<(usize, usize)> = (0..n)
        .flat_map(|i| (i + 1..n).map(move |j| (i, j)))
        .filter(|&(i, j)| tree.poses[i].is_some() && tree.poses[j].is_some() && !edges.iter().any(|e| e.joins(i, j) && e.accepted()))
        .collect();
    let composed: Vec<ComposedEdge> = pairs
        .par_iter()
        .map(|&(i, j)| {
            let transform = tree.relative(i, j);
            let quality = (config.composed_sample_mm > 0.0).then(|| evaluate(&passes[i], &passes[j], &transform, QualityConfig::for_sample(config.composed_sample_mm)));
            let (path, on_path) = tree.path(i, j);
            ComposedEdge { from: i, to: j, transform, path, quality, ambiguity: Tree::ambiguity_of(&edges, on_path) }
        })
        .collect();
    widen_walls(passes, &tree, &mut edges, &composed, config);
    let unconnected = (0..n).filter(|&k| tree.poses[k].is_none()).collect();
    let parents = tree.links.iter().map(|l| l.map(|(p, _)| p)).collect();
    // Each pass inherits the flag of every ambiguous edge between it and the reference.
    let ambiguous = (0..n)
        .map(|k| {
            let mut ids = Vec::new();
            let mut at = k;
            while let Some((parent, edge)) = tree.links[at] {
                ids.push(edge);
                at = parent;
            }
            Tree::ambiguity_of(&edges, ids)
        })
        .collect();
    // A pass placed through a pair that was not Good itself is a guess. Only its own tree edge
    // counts: measured on the real sets, the synthetic catalogue and 40 new scenes, inheriting the
    // flag down the tree costs right placements their Good and catches no wrong placement that the
    // own-edge check does not already catch (docs/reports/2026-12-25-align-contested.md, section 3).
    let uncertain = (0..n)
        .map(|k| tree.links[k].is_some_and(|(_, edge)| edges[edge].verdict != Verdict::Good))
        .collect();
    GraphResult { reference, poses: tree.poses, parents, edges, composed, cycles, unconnected, ambiguous, contested, uncertain }
}

/// The ways through a third pass: a pair on the two sides of a wall that was placed by another pair (and
/// ordinary overlaps) shows the wall as well. Where it reads a thickness there that the wall's range
/// excludes, the range is widened to it: one of the two ways is off, and nothing says which. Not where the
/// thickness was given: every pair was placed at it, so the ways show it whatever the scans say, and the
/// range would come to allow it.
fn widen_walls(passes: &[PassCloud], tree: &Tree, edges: &mut [GraphEdge], composed: &[ComposedEdge], config: &GraphConfig) {
    if config.composed_sample_mm <= 0.0 {
        return;
    }
    let min_fraction = config.robust.thin_wall.as_ref().map_or(1.0, |w| w.min_wall_fraction);
    let measured: Vec<(usize, usize, Option<Quality>)> = composed
        .iter()
        .map(|c| (c.from, c.to, c.quality))
        .chain(edges.iter().filter(|e| e.state == EdgeState::Kept && e.through_wall.is_some()).map(|e| (e.from, e.to, None)))
        .collect();
    for (from, to, quality) in measured {
        let on_path: Vec<usize> = tree.path(from, to).1.into_iter().filter(|&k| edges[k].through_wall.is_some()).collect();
        let [through] = on_path[..] else { continue };
        let quality = quality.unwrap_or_else(|| evaluate(&passes[from], &passes[to], &tree.relative(from, to), QualityConfig::for_sample(config.composed_sample_mm)));
        let Some(gap) = quality.wall().filter(|w| w.fraction >= min_fraction).map(|w| w.thickness_mm()) else { continue };
        let own = edges.iter().position(|e| e.joins(from, to) && e.through_wall.is_some());
        for k in [Some(through), own].into_iter().flatten() {
            if let Some((low, high)) = edges[k].through_wall.as_mut().filter(|w| w.given_mm.is_none()).and_then(|w| w.range_mm.as_mut()) {
                (*low, *high) = (low.min(gap), high.max(gap));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synthetic;
    use crate::{displacement_on, rigid, rotation_angle};
    use glam::{Quat, Vec3};

    /// A measured edge with the given transform and score, kept.
    fn edge(from: usize, to: usize, transform: Transform, score: f32) -> GraphEdge {
        GraphEdge {
            from,
            to,
            transform: Some(transform),
            quality: Quality::NONE,
            reverse: Quality::NONE,
            verdict: Verdict::Good,
            score,
            agreement: None,
            consistency: Consistency::BothDirections,
            reverse_check: None,
            consistent: true,
            ambiguity: None,
            through_wall: None,
            wall_search: false,
                wall_wanted: true,
            state: EdgeState::Kept,
        }
    }

    /// An ordinary edge that covers `contact` of the moving pass; the wall search is wanted
    /// unless it is Good over most of the pass (a sheet-like pass with a partial overlap would
    /// want it too: `wanted`).
    fn measured(from: usize, to: usize, score: f32, contact: f32, verdict: Verdict, wanted: bool) -> GraphEdge {
        let mut e = edge(from, to, Transform::default(), score);
        e.quality = Quality { overlap: contact, ..Quality::NONE };
        e.verdict = verdict;
        e.wall_wanted = wanted;
        e
    }

    /// Passes 0-1-2 are joined by settled edges, 3-4 by another; every other pair is poor. The
    /// thin-wall search is only worth running for the pairs between the two groups, never for a
    /// pair inside a group (connected anyway: pair 0-2 here, or the unrelated pairs of a big
    /// project), and not for a pair whose ordinary result leaves no room for a wall.
    #[test]
    fn the_wall_search_is_planned_only_for_pairs_between_groups_of_passes() {
        let settled = |a, b| measured(a, b, 0.5, 0.7, Verdict::Good, false);
        let poor = |a, b, score| measured(a, b, score, 0.05, Verdict::Poor, true);
        let edges = vec![settled(0, 1), settled(1, 2), poor(0, 2, 0.4), settled(3, 4), poor(0, 3, 0.1), poor(0, 4, 0.3), poor(1, 3, 0.2), poor(1, 4, 0.05), poor(2, 3, 0.25), poor(2, 4, 0.15)];
        let groups = wall_search_groups(&edges, 5);
        assert_eq!(groups.len(), 1, "{groups:?}");
        let mut pairs: Vec<(usize, usize)> = groups[0].iter().map(|&k| (edges[k].from, edges[k].to)).collect();
        pairs.sort_unstable();
        assert_eq!(pairs, vec![(0, 3), (0, 4), (1, 3), (1, 4), (2, 3), (2, 4)], "nothing from inside a group");
        // Everything settled: nothing to search.
        let all = vec![settled(0, 1), settled(1, 2), measured(0, 2, 0.9, 0.9, Verdict::Poor, true)];
        assert!(wall_search_groups(&all, 3).is_empty());
        // A Good edge over 0.3 of a sheet-like pass leaves room for a wall: it does not connect, so
        // that pair is searched; a Good edge over a third of an ordinary part (no wall wanted) does connect.
        let weak = vec![measured(0, 1, 0.5, 0.3, Verdict::Good, true), settled(1, 2)];
        assert_eq!(wall_search_groups(&weak, 3), vec![vec![0]]);
        let partial = vec![measured(0, 1, 0.5, 0.3, Verdict::Good, false), settled(1, 2)];
        assert!(wall_search_groups(&partial, 3).is_empty(), "a partial overlap of an ordinary part connects the passes");
        // Two pairs of groups are searched independently.
        let two = vec![settled(0, 1), poor(0, 2, 0.1), poor(1, 2, 0.2), poor(0, 3, 0.1), poor(1, 3, 0.1), settled(2, 3), poor(0, 4, 0.1), poor(2, 4, 0.1)];
        let groups = wall_search_groups(&two, 5);
        assert_eq!(groups.len(), 3, "{groups:?}");
    }

    /// A tree edge placed through a wall is only as good as its pose, which trades off with the
    /// thickness: a loop it is on has to close within the tight limits, whichever edge closes it.
    #[test]
    fn a_loop_through_a_wall_tree_edge_closes_within_the_tight_limits() {
        let cloud = PassCloud { points: synthetic::object(4.0), ..Default::default() };
        let passes = vec![cloud; 3];
        let truth: Vec<Transform> = (0..3).map(|k| rigid(Quat::from_rotation_z(0.5 * k as f32), Vec3::new(30.0 * k as f32, -5.0, 2.0 * k as f32))).collect();
        let rel = |a: usize, b: usize| compose(&truth[b].inverse(), &truth[a]);
        let off = |t: Transform| compose(&rigid(Quat::IDENTITY, Vec3::new(2.0, 0.0, 0.0)), &t);
        let wall = crate::thin_wall::ThroughWall { thickness_mm: 3.7, spread_mm: 0.1, fraction: 0.9, reverse_fraction: 0.9, supporting: 3, tried: 3, range_mm: Some((3.4, 4.0)), given_mm: None, between_mm: None, sideways_mm: None };
        let build = |wall_error: bool| {
            // The wall edge 0-1 (Good, in the tree), the ordinary Good edge 1-2 and an ordinary
            // Fair edge 0-2 that closes the loop (exact).
            let mut e01 = edge(0, 1, if wall_error { off(rel(0, 1)) } else { rel(0, 1) }, 0.6);
            e01.through_wall = Some(wall);
            let mut e02 = edge(0, 2, rel(0, 2), 0.5);
            e02.verdict = Verdict::Fair;
            solve_graph(&passes, 0, vec![e01, edge(1, 2, rel(1, 2), 0.5), e02], &GraphConfig::default())
        };
        let exact = build(false);
        assert_eq!(exact.edge(0, 2).map(|e| e.state.clone()), Some(EdgeState::Kept), "{:?}", exact.cycles);
        let off_by_2mm = build(true);
        // The loop closes by the ordinary limits (2 mm) and fails the tight ones: the placement
        // through the wall is what is off, so it is the through-wall edge that goes, not the exact
        // ordinary edge that closes the loop.
        assert_eq!(off_by_2mm.edge(0, 1).map(|e| e.state.clone()), Some(EdgeState::Rejected(Rejection::Cycle)), "{:?}", off_by_2mm.cycles);
        assert_eq!(off_by_2mm.edge(0, 2).map(|e| e.state.clone()), Some(EdgeState::Tree), "the exact closing edge stays");
        assert!(off_by_2mm.connected());
        let pose = off_by_2mm.poses[1].expect("placed through the other edges");
        let truth_1 = rel(1, 0);
        assert!((pose.translation - truth_1.translation).length() < 1e-2, "pass 1 is where the exact edges put it");
    }

    #[test]
    fn one_direction_only_is_not_counted_as_inconsistent() {
        let good = Quality { overlap: 0.4, rmse_mm: 0.3, visibility_conflict: 0.01, inliers: 5000, slide_mm: 2.0, ..Quality::NONE };
        assert_eq!(good.verdict(), Verdict::Good);
        let best = crate::global::Candidate { alignment: crate::Alignment { transform: Transform::default(), quality: good }, reverse: good, voxel_mm: 4.0, reversed: false, fine: crate::quality::FineMatch::NONE, reverse_fine: crate::quality::FineMatch::NONE, fine_grazing: crate::quality::FineMatch::NONE, reverse_fine_grazing: crate::quality::FineMatch::NONE, symmetry: None, outline: None, through_wall: None };
        // What align_robust returns when only one direction was run.
        let found = || Ok(RobustAlignment { best, candidates: vec![best], alternatives: Vec::new(), agreement: None, consistency: Consistency::Unconfirmed, reverse_check: None, consistent: false, agreeing: 1, ambiguity: None, wall_search: None });
        let one_way = GraphConfig { robust: RobustConfig { both_directions: false, ..Default::default() }, ..Default::default() };
        assert_eq!(GraphEdge::new(0, 1, found(), &one_way).state, EdgeState::Kept);
        // Both directions run and the other one found nothing: not confirmed.
        assert_eq!(GraphEdge::new(0, 1, found(), &GraphConfig::default()).state, EdgeState::Rejected(Rejection::Inconsistent));
    }

    /// What `align_robust` returns for a pair whose best fit is `transform` (target <- source),
    /// with `rival` set when another placement fits almost as well (the ratio of its score).
    fn robust_result(transform: Transform, rival: Option<f32>) -> Result<RobustAlignment, AlignError> {
        let good = Quality { overlap: 0.4, rmse_mm: 0.3, visibility_conflict: 0.01, inliers: 5000, slide_mm: 2.0, ..Quality::NONE };
        let candidate = |transform| crate::global::Candidate { alignment: crate::Alignment { transform, quality: good }, reverse: good, voxel_mm: 4.0, reversed: false, fine: crate::quality::FineMatch::NONE, reverse_fine: crate::quality::FineMatch::NONE, fine_grazing: crate::quality::FineMatch::NONE, reverse_fine_grazing: crate::quality::FineMatch::NONE, symmetry: None, outline: None, through_wall: None };
        let best = candidate(transform);
        let ambiguity = rival.map(|ratio| crate::global::Ambiguity { rival: candidate(compose(&rigid(Quat::from_rotation_x(std::f32::consts::PI), Vec3::ZERO), &transform)), ratio, agreement: Agreement { rotation_deg: 180.0, offset_mm: 40.0 } });
        let found = RobustAlignment { best, candidates: vec![best], alternatives: Vec::new(), agreement: None, consistency: Consistency::Unconfirmed, reverse_check: None, consistent: false, agreeing: 1, ambiguity, wall_search: None };
        Ok(found)
    }

    fn one_way() -> GraphConfig {
        GraphConfig { robust: RobustConfig { both_directions: false, ..Default::default() }, ..Default::default() }
    }

    /// Passes 0 (reference), 1, 2 and 3 in a chain 0-1-2 and a branch 0-3. Only the edge 0-1 is
    /// ambiguous: passes 1 and 2 are placed through it and inherit the flag (the strongest on
    /// their way), the pass on the clear branch does not.
    #[test]
    fn a_pass_placed_through_an_ambiguous_edge_is_ambiguous() {
        let cloud = PassCloud { points: synthetic::object(4.0), ..Default::default() };
        let passes = vec![cloud; 4];
        let truth: Vec<Transform> = (0..4).map(|k| rigid(Quat::from_rotation_z(0.5 * k as f32), Vec3::new(30.0 * k as f32, -5.0, 2.0 * k as f32))).collect();
        let rel = |a: usize, b: usize| compose(&truth[b].inverse(), &truth[a]);
        let config = one_way();
        let edges = vec![
            GraphEdge::new(0, 1, robust_result(rel(0, 1), Some(0.85)), &config),
            GraphEdge::new(1, 2, robust_result(rel(1, 2), Some(0.75)), &config),
            GraphEdge::new(0, 3, robust_result(rel(0, 3), None), &config),
        ];
        assert_eq!(edges[0].ambiguity.map(|a| a.ratio), Some(0.85));
        assert!(edges[2].ambiguity.is_none());
        let result = solve_graph(&passes, 0, edges, &config);
        assert!(result.connected());
        assert!(!result.is_ambiguous(0), "the reference is nobody's guess");
        assert!(result.is_ambiguous(1));
        assert!(result.is_ambiguous(2), "placed through the ambiguous 0-1 and 1-2");
        assert!(!result.is_ambiguous(3), "its own branch is clear");
        // The strongest ambiguity on the way is reported, with the edge it comes from.
        let a2 = result.ambiguous[2].expect("flagged");
        assert_eq!(a2.ratio, 0.85);
        assert!(result.edges[a2.edge].joins(0, 1));
        assert_eq!(result.ambiguous[1].map(|a| a.ratio), Some(0.85));
        // Pairs composed through the ambiguous edges carry the flag.
        let c13 = result.composed.iter().find(|c| (c.from, c.to) == (1, 3)).expect("composed 1-3");
        assert_eq!(c13.ambiguity.map(|a| a.ratio), Some(0.85));
        let c23 = result.composed.iter().find(|c| (c.from, c.to) == (2, 3)).expect("composed 2-3");
        assert_eq!(c23.ambiguity.map(|a| a.ratio), Some(0.85));
        let c02 = result.composed.iter().find(|c| (c.from, c.to) == (0, 2)).expect("composed 0-2");
        assert_eq!(c02.ambiguity.map(|a| a.ratio), Some(0.85));
    }

    /// An ambiguous edge that scores best does not place a pass when a clear edge of the same
    /// verdict reaches it: the pass is then not a guess.
    #[test]
    fn a_clear_edge_places_a_pass_before_an_ambiguous_one_of_the_same_verdict() {
        let cloud = PassCloud { points: synthetic::object(4.0), ..Default::default() };
        let passes = vec![cloud; 3];
        let truth: Vec<Transform> = (0..3).map(|k| rigid(Quat::from_rotation_z(0.5 * k as f32), Vec3::new(30.0 * k as f32, -5.0, 2.0 * k as f32))).collect();
        let rel = |a: usize, b: usize| compose(&truth[b].inverse(), &truth[a]);
        let config = one_way();
        let mut edges = vec![
            GraphEdge::new(0, 1, robust_result(rel(0, 1), Some(0.9)), &config),
            GraphEdge::new(0, 2, robust_result(rel(0, 2), None), &config),
            GraphEdge::new(1, 2, robust_result(rel(1, 2), None), &config),
        ];
        // The ambiguous edge has the best score of the three.
        edges[0].score = 0.9;
        edges[1].score = 0.5;
        edges[2].score = 0.5;
        let result = solve_graph(&passes, 0, edges, &config);
        assert!(result.connected());
        assert_eq!(result.parents[1], Some(2), "{:?}", result.parents);
        assert!(!result.is_ambiguous(1) && !result.is_ambiguous(2));
        // The ambiguous edge is still measured and kept, outside the tree.
        assert_eq!(result.edge(0, 1).map(|e| e.state.clone()), Some(EdgeState::Kept));
    }

    #[test]
    fn a_wrong_edge_that_breaks_cycles_is_rejected_even_when_it_scores_best() {
        let cloud = PassCloud { points: synthetic::object(4.0), ..Default::default() };
        let passes = vec![cloud; 5];
        // Truth: reference <- pass k.
        let truth: Vec<Transform> = (0..4).map(|k| rigid(Quat::from_rotation_z(0.7 * k as f32), Vec3::new(20.0 * k as f32, -5.0, 3.0 * k as f32))).collect();
        let rel = |a: usize, b: usize| compose(&truth[b].inverse(), &truth[a]);
        let mut edges = Vec::new();
        for a in 0..4 {
            for b in a + 1..4 {
                let t = if (a, b) == (1, 3) { compose(&rigid(Quat::from_rotation_x(0.35), Vec3::new(0.0, 15.0, 0.0)), &rel(a, b)) } else { rel(a, b) };
                edges.push(edge(a, b, t, if (a, b) == (1, 3) { 0.9 } else { 0.5 }));
            }
        }
        // Pass 4 is measured against nothing that holds.
        let mut failed = edge(0, 4, Transform::default(), 0.0);
        failed.state = EdgeState::Rejected(Rejection::Poor);
        edges.push(failed);
        let result = solve_graph(&passes, 0, edges, &GraphConfig::default());
        let wrong = result.edge(1, 3).expect("measured");
        assert_eq!(wrong.state, EdgeState::Rejected(Rejection::Cycle), "{:?}", result.cycles);
        for c in &result.cycles {
            eprintln!("cycle {:?} closed by {}-{}: {:?}, closed {}", c.passes, result.edges[c.edge].from, result.edges[c.edge].to, c.residual, c.closed);
        }
        assert!(result.cycles.iter().any(|c| !c.closed));
        // The final checks (the last one per closing edge) all close: 6 edges, 3 in the tree,
        // one rejected, two closing cycles.
        let kept: Vec<usize> = (0..result.edges.len()).filter(|&k| result.edges[k].state == EdgeState::Kept).collect();
        assert_eq!(kept.len(), 2);
        for k in kept {
            assert!(result.cycles.iter().rev().find(|c| c.edge == k).is_some_and(|c| c.closed), "edge {k}");
        }
        for k in 1..4 {
            let (pose, expected) = (result.poses[k].expect("connected"), rel(k, 0));
            assert!(rotation_angle(pose.rotation, expected.rotation) < 1e-3 && (pose.translation - expected.translation).length() < 1e-2, "pass {k}");
        }
        assert_eq!(result.unconnected, vec![4]);
        assert!(result.composed.iter().all(|c| c.from != 4 && c.to != 4));
        // 1-3 is the only connected pair without a kept edge.
        assert_eq!(result.composed.len(), 1);
        assert_eq!((result.composed[0].from, result.composed[0].to), (1, 3));
        assert_eq!(result.composed[0].path.first(), Some(&1));
        assert_eq!(result.composed[0].path.last(), Some(&3));
    }

    /// The two passes meet only along the rim of a shell cover: one is the outside near the
    /// flange, the other the whole inside (dome, bosses) plus that band. The unseeded feature
    /// search from the outside alone is lost — its runs land about 180 degrees off — while the
    /// search from the inside finds the exact pose. The direction check must not reject that pose
    /// because of the lost runs: a fine ICP of the other direction seeded from it settles back on
    /// it and is Good seen both ways ([`Consistency::ReverseIcp`]), so Align All keeps the pair
    /// instead of leaving the pass unplaced (as on `S3 <-> S1` of the Revo test scans after
    /// cleaning, `docs/reports/2026-12-02-align-consistency.md`).
    #[test]
    fn a_rim_only_overlap_is_placed_when_only_one_unseeded_search_finds_the_pose() {
        let (a, b, truth) = rim_only_passes();
        // The premise: the other direction's feature runs are lost, so that only the seeded
        // reverse ICP can confirm the pose. The scene is synthetic with fixed seeds, so this is
        // deterministic: assert it rather than skip, so a change that stops the feature from
        // being exercised cannot pass silently.
        let both = align_robust(&a, &b, &RobustConfig::default()).expect("aligned");
        let agree = both.agreement.expect("the other direction produced runs");
        assert!(agree.rotation_deg > 90.0, "premise: the unseeded reverse runs are lost, got {agree:?}");
        assert_eq!(both.best.verdict(), Verdict::Good, "{:?}", both.best.alignment.quality);
        // Align All keeps that edge and places the pass (before the fix the edge was rejected as
        // inconsistent and the pass stayed unplaced).
        let passes = vec![a.clone(), b.clone()];
        let result = align_all(&passes, 0, &GraphConfig::default());
        let edge = result.edge(0, 1).expect("measured");
        assert_eq!(edge.state, EdgeState::Tree, "{:?} / {:?}", edge.state, edge.verdict);
        assert!(result.connected(), "unconnected {:?}", result.unconnected);
        assert_eq!(both.consistency, Consistency::ReverseIcp, "{:?}, reverse check {:?}", both.agreement, both.reverse_check);
        assert!(both.consistent && edge.consistent && edge.consistency == Consistency::ReverseIcp);
        // The graph carries the seeded check's numbers too, so a report can show them (the
        // unseeded `agreement` disagrees by the premise) instead of the misleading unseeded ones.
        let check = both.reverse_check.expect("the seeded ICP ran");
        let limits = RobustConfig::default();
        assert!(check.within(limits.max_rotation_deg, limits.max_offset_mm), "{check:?}");
        assert_eq!(edge.reverse_check, both.reverse_check);
        let found = result.poses[1].expect("placed");
        let points: Vec<Vec3> = b.points.iter().map(|p| p.0).collect();
        let rot = rotation_angle(found.rotation, truth.rotation).to_degrees();
        let disp = displacement_on(&found, &truth, &points);
        eprintln!("rim-only: rotation error {rot:.3} deg, max displacement {disp:.3} mm, slide_mm {:.2}", both.best.alignment.quality.slide_mm);
        assert!(rot < 0.5 && disp < 0.5, "rot {rot:.3} deg, disp {disp:.3} mm");
    }

    /// The two passes of the rim-only scene above, and the verified `a <- b` pose.
    fn rim_only_passes() -> (PassCloud, PassCloud, Transform) {
        let (outer, inner) = synthetic::shell_cover(1.0, 3.0);
        let band: Vec<crate::Oriented> = outer.iter().copied().filter(|(p, _)| p.z < 20.0).collect();
        let a_pose = Transform::default();
        let a = synthetic::pass(&band, &a_pose, &synthetic::ring(Vec3::ZERO, 0.7, 0.0, 5.6, 8, 340.0), 0.08, 1.0, 10);
        let b_pose = rigid(Quat::from_rotation_x(std::f32::consts::PI) * Quat::from_rotation_z(0.7), Vec3::new(40.0, -25.0, 60.0));
        let inside_band: Vec<crate::Oriented> = inner.iter().copied().chain(band.iter().copied()).collect();
        let c = b_pose.transform_point3(Vec3::ZERO);
        let mut views = synthetic::ring(c, 1.0, 0.2, 5.8, 8, 340.0);
        views.extend(synthetic::ring(c, 0.15, 0.0, 5.6, 8, 340.0));
        let b = synthetic::pass(&inside_band, &b_pose, &views, 0.08, 1.0, 11);
        let truth = compose(&a_pose, &b_pose.inverse()); // a <- b
        (a, b, truth)
    }

    /// The seeded reverse ICP is a local check, so it must not confirm a pair when the rival
    /// check did not run (`symmetry` off): the same scene that is [`Consistency::ReverseIcp`]
    /// with the check on stays [`Consistency::Unconfirmed`] without it.
    #[test]
    fn a_seeded_reverse_icp_does_not_confirm_without_the_rival_check() {
        let (a, b, _) = rim_only_passes();
        let with_check = align_robust(&a, &b, &RobustConfig::default()).expect("aligned");
        // Deterministic scene: a change that stops this pair being ReverseIcp must fail here, not
        // silently skip the check.
        assert_eq!(with_check.consistency, Consistency::ReverseIcp, "premise: the pair is confirmed by the seeded check, {:?}", with_check.agreement);
        let config = RobustConfig { symmetry: false, ..RobustConfig::default() };
        let both = align_robust(&a, &b, &config).expect("aligned");
        assert_eq!(both.best.verdict(), Verdict::Good, "{:?}", both.best.alignment.quality);
        assert_eq!(both.consistency, Consistency::Unconfirmed, "{:?}, reverse check {:?}", both.agreement, both.reverse_check);
        assert!(!both.consistent);
    }

    /// Three passes of a thick shell: the outside, the inside, and the inside again with some of
    /// the outside near the rim. All three are placed, the outside-inside pair either measured
    /// consistently or composed through the second inside pass, and the composed or measured
    /// nesting shows the wall.
    #[test]
    fn connects_inside_and_outside_scans_of_a_shell() {
        const WALL: f32 = 3.0;
        let (passes, object_poses) = synthetic::cover_passes(WALL);
        let t0 = std::time::Instant::now();
        let result = align_all(&passes, 0, &GraphConfig::default());
        eprintln!("align_all: {:?}", t0.elapsed());
        for e in &result.edges {
            eprintln!(
                "edge {}->{} (wall search {}): {:?}, {:?}, score {:.3}, agreement {:?}, wall {:?}, through {:?}, forward {:?}",
                e.from,
                e.to,
                e.wall_search,
                e.state,
                e.verdict,
                e.score,
                e.agreement,
                e.quality.wall().map(|s| s.thickness_mm()),
                e.through_wall,
                e.quality
            );
        }
        for c in &result.composed {
            eprintln!("composed {}->{} via {:?}: {:?}", c.from, c.to, c.path, c.quality);
        }
        for c in &result.cycles {
            eprintln!("cycle {:?}: {:?}, closed {}", c.passes, c.residual, c.closed);
        }
        assert!(result.connected(), "unconnected {:?}", result.unconnected);
        // Passes 0-2 and 1-2 are settled edges: the pair 0-1 is connected anyway and never pays
        // for the thin-wall search.
        assert!(result.edges.iter().all(|e| !e.wall_search), "a wall search ran for a connected pair");
        for k in 1..3 {
            let truth = object_poses[k].inverse();
            let found = result.poses[k].expect("placed");
            let points: Vec<Vec3> = passes[k].points.iter().map(|p| p.0).collect();
            let rot = rotation_angle(found.rotation, truth.rotation).to_degrees();
            let disp = crate::displacement_on(&found, &truth, &points);
            eprintln!("pass {k}: rotation error {rot:.3} deg, max displacement {disp:.3} mm");
            assert!(rot < 1.0 && disp < 1.0, "pass {k}: {rot:.3} deg, {disp:.3} mm");
        }
        // Outside (0) and the first inside pass (1): measured both ways alike, or composed.
        let nesting = match result.edge(0, 1) {
            Some(e) if e.accepted() => {
                assert!(e.consistent, "{e:?}");
                e.quality
            }
            _ => {
                let c = result.composed.iter().find(|c| (c.from, c.to) == (0, 1)).expect("composed 0-1");
                assert_eq!(c.path, vec![0, 2, 1]);
                c.quality.expect("scored")
            }
        };
        let wall = nesting.shell.expect("wall pairs");
        assert!((wall.thickness_mm() - WALL).abs() < 0.5 && wall.piercing < 0.01, "{nesting:?}");
    }
}
