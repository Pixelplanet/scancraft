# Align All: a wrong pair in the tree, and a pass Good although a Good pair contradicts it

Date: 2026-12-25. Branch: `agent/j-20261224-224607-124a`. Crate: `crates/scancraft-align`
(`src/graph.rs`), the app only where the doubt is shown.

Two reproducible cases in which `align_all` places a pass wrongly and calls it Good:

- **Case A** — three scans of a thin dome (`crates/scancraft-align/tests/wall_thickness.rs`,
  `align_all_holds_a_measured_thickness`): fails on Linux, passes on Windows (tiny rounding
  differences decide whether the wrong pair comes out confirmed).
- **Case B** — the published ice-scraper scans (`revo-scraper-v1`) with the new automatic
  isolation (`real_data_scraper`, `align_all_with_each_reference`): R1/R2 placed turned by
  179.3 degrees and Good. Without that isolation nothing is placed there and the test passes.

## 1. The pairs, before any change

### Case A (Linux, this machine)

Scene: `bend(SheetKind::Dome, 0.04)`, the back scanned in two halves (`halves(&moving, 45.0, &by)`),
typed thickness 3.7 mm, reference = pass 0 (the front). Errors are against the known truth, on the
moving pass's points (deg / mm RMS). Measured with a diagnostic run of the unchanged code
(`cargo test --release -j 4 -p scancraft-align --test wall_thickness align_all_holds_a_measured_thickness`
fails with pass 2 at 1.267 deg / 7.122 mm):

| pair | state | verdict | consistency | ambiguity | score | wall | error vs truth |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0->1 | Tree | Good | BothDirections | none | 0.851 | 3.704 mm (given 3.7) | 0.261 deg / 0.811 mm — right |
| 0->2 | Rejected(Cycle) | Good | BothDirections | none | 0.850 | 3.704 mm (given 3.7) | 0.298 deg / 0.894 mm — right |
| 1->2 | Tree | Good | **ReverseIcp only** | none | 0.712 | none (overlap) | **1.109 deg / 6.884 mm — wrong** |

Detail of the wrong pair 1->2: the unseeded search the other way round **disagrees**
(agreement 3.866 deg / 22.84 mm); only the seeded reverse ICP — a local check started from the
best pose — settled back on it (reverse check 0.068 deg / 0.198 mm), which is what makes the edge
`consistent`. On Windows the same pair comes out 19 mm off, `Unconfirmed`, and is rejected as
`Inconsistent`; on Linux the seeded ICP happens to settle back within limits.

Result: parents [None, Some(0), Some(1)]; pass 2 at 1.267 deg / 7.122 mm, verdict Good, no
ambiguity flag anywhere. The one cycle check (edge 0->2, loop [0,1,2]) has residual
1.107 deg / 6.917 mm and does not close.

**Which decision lets the wrong pair in.** Three steps, all in `src/graph.rs`:

1. `GraphEdge::priority()` orders tree edges by `(Good?, no-ambiguity?, overlap-before-wall?, score)`.
   How a pair was confirmed (`Consistency`) is not in the tuple at all, and the overlap tier beats
   the wall tier whatever the score: 1->2 (overlap) = (1,1,1,0.712) ranks above 0->2 (wall) =
   (1,1,0,0.850), although 0->2 was found independently in both directions (agreement
   0.050 deg / 0.300 mm) and 1->2 only by the seeded local ICP.
2. Prim's algorithm from the reference places pass 1 through 0->1, then reaches pass 2 through
   1->2 (the overlap) before 0->2 — so pass 2 is placed through the wrong edge.
3. The cycle check then throws out the right edge: the loop [0,1,2] fails the tight wall limits
   (1 deg / 0.5 mm) and the ordinary ones (3 deg / 5 mm; 6.9 mm > 5), all three loop edges are
   blamed once each, and the rejection picks the weakest priority — 0->2 (1,1,0,0.850), just below
   0->1 (1,1,0,0.851). The right pair is rejected as `Cycle`, the wrong one stays in the tree.

### Case B (scraper, with the new automatic isolation)

[To be filled in from the run in the second worktree: every pair with from, to, state, verdict,
consistency, ambiguity, score, error against the truth, and the runner-up of each pair with its
score; which decision lets the flipped pair in; what tells the flip from the right pose and whether
the search knows it.]

## 2. The rule

[To be filled in: what was built, measured before/after.]

## 3. Measurements

[To be filled in.]

## 4. Tests

[To be filled in.]
