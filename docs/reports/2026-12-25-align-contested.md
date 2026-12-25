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

Scene: the `auto` cleaning of `revo-scraper-v1` (R1, R2, R3), which keeps the part **plus the
turntable disc** under it. Measured in the second worktree (isolation reverted back in, plate-clutter
fix cherry-picked) with a diagnostic run of the unchanged code: every pair through `align_robust`
with all its candidates, then `align_all` per reference. Errors against the known truth, on the
moving pass's points (deg / mm RMS).

Every pair, with the runner-up of each:

| pair (moving onto) | best candidate | verdict | score | consistency | consistent | unseeded agreement | ambiguity | runner-up (score) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| R1->R2 | 179.74 deg / 58.65 mm — wrong | Good | 0.0243 | ReverseIcp | yes (seeded check 0.196 deg / 0.155 mm) | 11.16 deg / 8.70 mm | none | 179.78 deg, Good (0.0128) |
| R1->R3 | 91.52 deg / 48.07 mm — wrong | Fair | 0.1029 | BothDirections | yes | 0.29 deg / 0.27 mm (both directions agree on the wrong pose) | none | 91.44 deg, Fair (0.0994) |
| R2->R3 | 113.42 deg / 63.33 mm — wrong | Good | 0.0013 | Unconfirmed | no | 88.86 deg / 58.53 mm | 0.888 (rival 88.93 deg away) | 127.15 deg, Good (0.0010) |

**No pair has a right candidate at all**: every candidate of every pair (four per pair plus the
symmetric alternatives) lies 89-179 degrees off the truth. The graph, reference R1 (the failing
row `auto all, reference R1: R2`):

| pair | state | verdict | consistency | ambiguity | score | error vs truth |
| --- | --- | --- | --- | --- | --- | --- |
| R1-R2 | **Tree** | **Fair** | ReverseIcp | none | 0.0061 | 179.74 deg / 58.65 mm — wrong |
| R1-R3 | Rejected(Poor) | Poor | BothDirections | none | 0.0041 | 91.52 deg / 48.07 mm — wrong |
| R2-R3 | Rejected(Inconsistent) | Fair | Unconfirmed | 0.888 | 0.0006 | 113.42 deg / 63.33 mm — wrong |

Parents: R2 through R1, R3 not placed. Pass R2 ends 179.26 deg / 25.28 mm off (measured on the
part's points), verdict **Good** against the union of the other placed passes (R1 alone), no
ambiguity flag: WRONG AND SETTLED. Reference R2 gives the same row mirrored.

**Which decision lets the wrong pair in.** Three steps:

1. The pair search never finds the right pose. The `auto` cleaning keeps the turntable disc under
   the part, and a half turn about a horizontal axis maps the disc onto itself, so every local
   minimum the search finds is a flipped pose that fits well (overlap 0.24-0.64, several judged
   Good). With the isolation taken out, the same test places nothing and passes.
2. The graph keeps the R1-R2 edge although **its own verdict is only Fair (Uncertain)**:
   `GraphConfig::accept_fair` (default true) lets Uncertain edges into the tree after the Good
   ones, and `require_consistent` passes because the *seeded* reverse ICP settles back on the best
   pose (0.196 deg / 0.155 mm) — a local check that cannot overrule the unseeded search the other
   way, which disagrees by 11.16 deg / 8.70 mm.
3. Nothing contradicts the placement: the other two pairs are rejected (Poor, Inconsistent), so
   there is no cycle and no contested pair, and the pass-level verdict against the union reads Good
   because the flipped disc lies on the other disc. The tree order and the cycle rules never come
   into play — one edge is kept, and it is the wrong one.

**What tells the flip from the right pose, and is it known to the search.** In the pair evidence,
nothing: the right pose is not among the candidates of any pair, so nothing can rank it above the
flip. What the search does know is (a) the pair's own verdict — Fair, not Good — and (b) the
fine-detail match: the stickers and screws of one scan do not lie on the other's at the flipped
pose, which is why the edge scores 0.006 against 0.2-0.85 for right pairs elsewhere. No rule acts
on either signal today: `accept_fair` overrides the verdict, and the score only ranks candidates
within one pair. The pass-level verdict against the union cannot tell either — on a scene nearly
symmetric under a half turn, the flipped pass fits the union as well as the right one would.

## 2. The rule

Three parts, all in `crates/scancraft-align/src/graph.rs`, plus the app showing the doubts:

**(a) The tree follows the evidence.** `GraphEdge::priority()` ordered pairs by
`(Good?, no-ambiguity?, overlap-before-wall?, score)` — how a pair was *confirmed* was not in the
tuple at all. It is now `(Good?, confirmation, no-ambiguity?, overlap-before-wall?, score)`, where
confirmation ranks a pair found independently in both directions (`BothDirections`) above one
confirmed only by the seeded reverse ICP (`ReverseIcp`, a local check started from the best pose),
above an unchecked one. An overlap still ranks above a placement through a wall, but only between
pairs of the same confirmation. In Case A the right wall pair 0->2 (BothDirections) now enters the
tree before the wrong overlap 1->2 (ReverseIcp only), and the cycle rule then throws out 1->2 — the
weakest evidence in the broken loop — instead of the right pair.

**(b) A pass contradicted by a Good, confirmed pair is contested, never Good.** When the cycle rule
rejects a pair whose verdict is Good and which is consistent, and that pair does not close against
the final tree, the contradiction is blamed on the weaker side: every tree edge on the path between
the pair's passes whose own evidence is strictly weaker than the rejected pair's marks the passes
beyond it (and everything hanging on them) as `contested` (`GraphResult::contested`,
`is_contested`). When the rejected pair is itself the weaker evidence, nothing is contested — it
was right to throw it out. In the app the doubt travels like the existing ones (`PlacementDoubt`,
`Placement::shown_verdict` never Good, inherited down the tree) with the sentence "Another pair of
scans says this pass lies elsewhere".

**(c) A pass placed through a pair that was not Good itself is a guess, never Good.**
`GraphConfig::accept_fair` lets an Uncertain pair into the tree, and until now the pass-level
verdict against the union could still read Good — Case B's wrong Good. `GraphResult::uncertain`
(`is_uncertain`) marks a pass whose **own tree edge** was not Good. The app shows it as the doubt
"The pair of scans that placed this pass was not sure of it · not a confident result". This changes
no pose, only the verdict shown. A first version of this rule also marked every pass hanging on
such a pass (inheritance down the tree, like an ambiguity); the measurements in section 3 showed
that inheritance costs right placements their Good and catches no wrong placement that the
own-edge check does not already catch, so the own-edge form is what ships.

What was **not** changed: `reverse_icp_may_confirm` still lets the seeded reverse ICP confirm a
pair when the unseeded search the other way found a different pose (Case A's wrong pair on Linux,
Case B's R1-R2). The rim-only placements rely on exactly that (their unseeded reverse runs are
lost, >90 deg off, and the seeded check confirms the exact pose), so no threshold separates the two
cases there; the rules above catch both without touching it. Recorded as an observation, not fixed.

## 3. Measurements

All runs `cargo test --release -j 2..4`, tests with `--ignored --nocapture --skip discovery`, on
this Linux machine (4 cores); the before-runs on the unchanged base (`c2569e50`), the after-runs
with the rule. Errors are against the known truth (deg / mm RMS on the pass's points).

### Case A, before and after

`align_all_holds_a_measured_thickness` (three scans of the thin dome, typed thickness 3.7 mm):

| | pass 1 | pass 2 | walls accepted |
| --- | --- | --- | --- |
| before | 0.261 deg / 0.811 mm | **1.267 deg / 7.122 mm, Good** | 0->1 only (0->2 rejected as Cycle) |
| after | 0.261 deg / 0.821 mm | **0.298 deg / 0.836 mm** | 0->1 and 0->2, both 3.704 mm (given 3.7) |

### Case B, before and after

`real_data_scraper`, `align_all_with_each_reference`, run in the second worktree with the new
automatic isolation and the plate-clutter fix (the state of `origin/agent/j-20261224-142657-5cd1`),
before and after the rule. "Guess" is the test's replica of what the app shows as not Good
(ambiguous, weakly held, contested, or placed through a pair that was not Good itself); a row is
"settled" when the verdict reads Good without a guess.

| rows | before | after, inheriting variant (measured) | after, own-edge — as committed (measured) |
| --- | --- | --- | --- |
| `auto all`, R1:R2 and R2:R1 | 179.26 deg / 25.28 mm, Good, no guess — **WRONG AND SETTLED** | same pose, still Good against the union, but a **guess** (placed through the Fair R1-R2 edge) — asks | same pose, **guess** (`unc=true`, judged "asks") — the wrong rows hang directly on the Fair edge, so both forms fix them |
| `auto all`, R3 references (4 rows) | not placed | not placed | not placed (all four confirmed in the own-edge run) |
| `cut all` (6 rows) | not placed | not placed — unchanged | not placed — unchanged |
| `cut+sor all` (6 rows) | not placed | not placed — unchanged | not placed — unchanged |
| `part all` (6 rows) | all right (0.03-0.09 deg / 0.01-0.05 mm); 4 rows Good and settled, 2 rows already `Uncertain` (R2:R1, R3:R1 — not Good before either), no guess flag | all right, same poses and verdicts; 4 rows carry the guess flag, 2 of the 4 Good rows lose their Good | all right, same poses; 3 rows carry the guess flag, **1 of the 4 Good rows loses its Good** (reference R1: R3, placed directly through the Fair R1-R3 edge; R1:R2 keeps Good — its own pair R2-R3 was Good, `unc=false`) |
| `part+sor all` (6 rows) | all right, 4 rows Good and settled, 2 already `Uncertain`, no guess flag | all right, same poses; 4 rows guess, 2 lose their Good | all right, same poses; 3 rows guess, **1 loses its Good** (measured: same pattern as `part all`, R1:R3 through the Fair R1-R3 edge at score 0.086) |

The test **fails before** (the two `auto all` rows, exit 101) and **passes after** (exit 0). The
flipped pose itself does not change — no pair finds the right pose, section 1 — but it is no longer
called Good, which is what the case asked for. Nothing that was placed before is unplaced after:
the `cut` rows place nothing on both sides, and the `part` rows keep their exact poses (the tree is
identical before and after; only the new flag changes).

The cost of rule (c) is visible in the `part` rows, and both forms were measured on them (second
worktree, `SCRAPER_ONLY` runs of `align_all_with_each_reference`): the inheriting form costs 4 of
the 12 right rows their Good, the own-edge form **2 of the 12** — in each cleaning only the pass
placed directly through the one Fair tree edge (R1-R3, score 0.073 / 0.086, placement right to
0.05 deg) loses its Good, while the pass below it keeps Good because its own pair (R2-R3, Good)
held it. Both cleanings were measured under the own-edge form (`part all` 224 s, `part+sor all`
97 s, `auto all` 476 s runs, each `test result: ok`): the own-edge `part+sor` rows show the same
pattern as `part all` — R1:R3 `unc=true`, R1:R2/R2:R3/R3:R2 `unc=false`. Case B stays fixed under
both forms: the two wrong `auto all` rows are placed directly through the Fair R1-R2 edge, so they
guess either way (measured: `unc=true`, judged "asks", and all four R3-reference rows not placed).
The own-edge form ships — it catches the same wrong placements as inheritance everywhere and costs
half the right ones their Good (section 3, pooled budget).

### The published real-scan sets

Before: the unchanged base (`c2569e50`), after: with the rule, both on this machine,
`cargo test --release -j 2..4 --test <name> -- --ignored --nocapture --skip discovery`.
`real_data`, `real_data_trim`, `real_data_wall`, `manual_place` on `revo-shell-v1`
(`SCANCRAFT_ALIGN_DATA`), `real_data_flip` and `real_data_scraper` on `revo-scraper-v1`.

| test | before | after |
| --- | --- | --- |
| `real_data` (4 tests) | ok, 4 passed (1548 s) | ok, 4 passed (5089 s) — every printed line identical to before |
| `real_data_trim` (1) | ok, 1 passed (282 s) | ok, 1 passed (1152 s) — every printed edge and pose **identical** to before |
| `real_data_wall` (2) | ok, 2 passed (1576 s) | ok, 2 passed (3151 s) — every printed line identical to before |
| `manual_place` (3 real-data tests) | ok, 3 passed (772 s) | ok, 3 passed (2807 s) — every printed line identical to before |
| `real_data_flip` (scraper list) | ok, 4 passed (3851 s) | ok, 4 passed (4206 s) — every printed line and TALLY identical to before |
| `real_data_scraper` without the new isolation | ok, 5 passed (6513 s) | ok, 5 passed (6660 s) — every pose and verdict identical; only the new guess flags on the right `part` rows differ |

Where both sides of a row finished, the printed output was compared line by line (timings and
test-harness interleaving excepted): `real_data`, `real_data_trim`, `real_data_wall`,
`manual_place` and `real_data_flip` print **identical** output before and after, so no placement
there changed, and no right one lost its Good.

Without the new isolation (`real_data_scraper` on the main branch state), the `auto all`, `cut all`
and `cut+sor all` rows place **nothing** on both sides, as the request says, and the test passes
before and after (5 passed each). The `part` rows — the same clouds in both worktrees, the new
isolation only changes the `auto` cleaning — place right on both sides with identical poses and
verdicts; the only difference is the new guess flag on 8 of the 12 right rows (the after run was
built with the inheriting form; the own-edge form flags 6 of them, derived from the printed trees:
the rows whose own tree edge is the Fair R1-R3). No wrong row exists there on either side, so the
judge finds no fault either way.

The before `real_data` graph, for comparison with the after run: edges S1->S2 Rejected(Poor),
S1->S3 Tree Good (score 0.274), S2->S3 Tree Good (0.255); graph poses S2->S1 1.152 deg / 2.67 mm,
S3->S1 0.249 deg / 1.53 mm, S2->S3 0.954 deg / 1.71 mm; after the joint refinement 1.272 / 2.98,
0.364 / 2.11, 1.005 / 1.78 — all inside the test's limits.

### Synthetic scenes

`zz_table` (diagnostic, not committed) runs every multi-pass scene of the generated `scancraft-synth`
catalogue (53 scenes, 21 with two or more passes) through the app's isolation and `align_all` with
reference 0, and classifies each placed pass against the known truth: right = within 0.5 deg and
0.5 mm RMS, wrong = beyond 2 deg or 3 mm, Good = the app's verdict (quality against the union, never
Good when ambiguous, contested, uncertain, or resting on a wall guess). Before: the unchanged base
with the same harness (the new flags read as false there). After: with the rule.

| passes | before | after (own-edge, as committed) | after (inheriting variant, also measured) |
| --- | --- | --- | --- |
| right and Good | 2 | 2 | 2 |
| right and not Good | 4 | 4 | 4 |
| wrong and Good | **1** | **0** | **0** |
| wrong and not Good | 6 | 7 | 7 |
| neither right nor wrong | 2 | 2 | 2 |
| not placed | 7 | 7 | 7 |

Every pose is byte-identical before and after; the only changes are three flag columns. The one
wrong and Good was `own_laser_box` pass 1, placed 179.96 deg / 43.3 mm off through a pair whose own
verdict was not Good: before, no flag fired and the app would have shown Good; after, the pass is
uncertain (its own tree edge), a guess. The other wrong placements (several 180 deg flips on
scenes with a turntable or a symmetric plate) are pre-existing, identical before and after, and were
already flagged ambiguous or Poor — except `own_ff_box` and `perforated_grille`, which the new flag
additionally marks. No right placement loses its Good on this catalogue (0 of 6), and nothing placed
before is unplaced after. The two variants of rule (c) measure identically here: every uncertain
pass on the catalogue hangs directly on its non-Good edge, so inheritance adds nothing.

### The 40 new seeds (thin domes and shallow trays)

`zz_scenes` (diagnostic, not committed) builds 40 scenes — even seeds a thin dome, odd seeds a
shallow tray, wall 2.5-4.9 mm, 2-4 passes, the back scanned in overlapping pieces, typed wall
thickness on even seeds, the app default on odd ones — runs `align_all` with reference 0 and
classifies each pass against the known truth (right = within 0.5 deg and 1.2 mm RMS, wrong = beyond
2 deg or 3 mm). Before: the unchanged base; after: with the rule. The run prints both variants of
rule (c) in one pass (`Good` = own-edge, `Good/D` columns), so both were measured:

| passes | before | after (own-edge) | after (inheriting) |
| --- | --- | --- | --- |
| right and Good | 10 | 10 | 10 |
| right and not Good | 7 | 8 | 8 |
| wrong and Good | 8 | 8 | 8 |
| wrong and not Good | 14 | 13 | 13 |
| not placed | 40 | 40 | 40 |

What this shows:

- **No right placement loses its Good** on the seeds (10 stay 10), under either variant.
- The priority rule (a) **fixes one wrong pose**: seed 35 pass 1 was placed 90.07 deg off before,
  now 0.01 deg / 0.02 mm right — but contested (a Good pair contradicts it), so not Good.
- Seeds 29 and 35 gain the `contested` flag on passes that were already not Good (0 cost).
- **The 8 wrong-and-Good passes stay wrong and Good.** They are 90/180 deg flips on the trays whose
  own pair reads Good — the flip fits the pair as well as the right pose does (the same symmetry
  that makes Case B's disc flip fit), so no verdict-based rule can see them. They are pre-existing,
  identical before and after, and are listed here so the remaining wrong-and-Good count is honest.
- All 40 not-placed passes are the typed-wall domes: those scenes place nothing even before the
  change (the pairs come out Poor), so they measure nothing either way. The trays carry every
  placement in this set.

### The budget, pooled over every classified set

Right/wrong is only known where truth exists: the catalogue, the 40 seeds, and the scraper rows
(Case B). The real-scan sets print identical output before and after (above), so they change
nothing and are not counted twice.

| passes | before | after (own-edge, as committed) | after (inheriting variant) |
| --- | --- | --- | --- |
| right and Good | 20 | 18 | 16 |
| right and not Good | 15 | 18 | 20 |
| wrong and Good | **11** | **8** | **8** |
| wrong and not Good | 20 | 22 | 22 |
| neither right nor wrong | 2 | 2 | 2 |
| not placed | 63 | 63 | 63 |

- **Wrong and Good falls 11 → 8** under both variants: the catalogue's one and Case B's two. The 8
  that remain are the pre-existing symmetric-scene flips on the seed trays whose pairs read Good —
  no verdict-based rule catches them, and this report does not pretend otherwise. Separately, the
  priority rule turns one wrong-and-not-Good seed pose right (seed 35 pass 1, now contested), which
  is why right-and-not-Good rises by one on the seeds.
- **Right placements that lose their Good: 2 of 35 (5.7 %) as committed, 4 of 35 (11.4 %) with
  inheritance.** Both are over the 2 % the request asked for. The whole cost sits in Case B's own
  `part` rows, whose right placements hang on one Fair tree edge; the catalogue, the seeds and every
  real set cost nothing. The request's fallback applies: the rule costs more right placements than
  allowed, no way round was found in a serious try (a score or consistency threshold would separate
  Case B's rows but is arbitrary and unvalidated), so the **safe part ships**: the own-edge form,
  half the cost of inheritance, same wrong-and-Good reduction, and Case B's wrong rows still never
  Good. The 2 % target is **not met** and is stated here as not met.
- **Nothing placed before is unplaced after** anywhere: every pose on every set is byte-identical
  before and after except seed 35 pass 1 (wrong → right) and Case A's pass 2 (wrong → right).

## 4. Tests

Three hand-built tests in `crates/scancraft-align/tests/wall_thickness.rs` build the pairs by hand
(`solve_graph` on made edges, as `a_typed_thickness_is_no_reading_of_the_wall` does), so no
rounding decides them:

- `a_pair_confirmed_in_both_directions_places_before_one_confirmed_by_the_reverse_fit_only` — the
  Case A shape: three passes, the overlap 1->2 wrong (2 deg / 8 mm off) and confirmed only by the
  reverse ICP, the wall pair 0->2 right and found in both directions. Asserts 0->2 is the tree
  edge, 1->2 is rejected as `Cycle`, pass 2 sits where the right pair puts it, and nothing is
  contested (the rejected pair was the weaker evidence).
- `a_pass_contradicted_by_a_good_confirmed_pair_is_contested` — four passes where the strong right
  pair 0->2 lies in two broken cycles (the wrong weak pairs 1->2 and 2->3), so the cycle rule
  throws it out and the tree places pass 2 through the weak wrong 1->2. Asserts pass 2 is wrong
  (>5 mm) and `is_contested(2)`, while passes 1 and 3 are right and uncontested.
- `a_pass_placed_through_a_pair_that_was_not_good_is_a_guess` — four passes, no cycle: the tree
  places pass 1 through the Good pair 0->1, pass 2 through the Fair pair 1->2 (let in by
  `accept_fair`), pass 3 through the Good pair 2->3. Asserts `is_uncertain(2)` (placed through a
  pair that was not Good itself), `!is_uncertain(3)` (its own pair 2->3 was Good, so it keeps its
  verdict although it hangs on the guess — the own-edge form of the rule), and `!is_uncertain(1)`;
  nothing is contested because no pair is rejected.

Each fails without its rule, verified by switching the rule off in the running code (temporary
switches, reverted before committing; `cargo test --release -j 2 -p scancraft-align --test
wall_thickness -- a_pair_confirmed a_pass_contradicted a_pass_placed align_all_holds --skip discovery`):

| run | a_pair_confirmed… | a_pass_contradicted… | a_pass_placed… | align_all_holds_a_measured_thickness |
| --- | --- | --- | --- | --- |
| all rules on | ok | ok | ok | ok (0.26 deg / 0.82 mm, 0.30 deg / 0.84 mm) |
| all rules on, own-edge build (as committed) | ok | ok | ok | ok (0.261 deg / 0.821 mm, 0.298 deg / 0.836 mm) |
| contested off | ok | **FAILED** (pass 2 not marked) | — | ok |
| uncertain off | — | — | **FAILED** (pass 2 not marked) | — |
| old priority | **FAILED** (0->2 rejected as Cycle) | **FAILED** | — | **FAILED** (pass 2 back at 1.27 deg / 7.12 mm) |

Every cell was run and read from its exit code; "—" means that combination was not run (the test
did not exist yet, or only the one test the switch targets was run).

`align_all_holds_a_measured_thickness` itself is unchanged and passes; no test, limit or target was
loosened. The scraper test's replica of the app's Good (`real_data_scraper.rs`) gained the new
`is_uncertain` flag in its guess set, keeping it in step with what the app shows — a wrong result
must still never be settled.

### What was run, and what was not

Run on this machine (Linux, 4 cores, load average 23-31 shared with other tenants), before = the
unchanged base `c2569e50`, after = with the rule as committed (own-edge form of (c)):

- `wall_thickness`: the Case A test plus the three hand-built tests — **4 passed, 0 failed** under
  the own-edge code (exit 0, 496 s), and the uncertain gate re-run under that form: `a_pass_placed…`
  **FAILED** without the rule (exit 101), then the gate was reverted (section 4). The Case A test
  was also re-run alone with `--nocapture` under the own-edge build (exit 0, 246 s): pass 1
  0.261 deg / 0.821 mm, pass 2 0.298 deg / 0.836 mm, both wall pairs at 3.704 mm against the typed
  3.7 mm — the numbers of section 3.
- `real_data` (4 passed), `real_data_trim` (1), `real_data_wall` (2), `manual_place` (3) on
  `revo-shell-v1`, `real_data_flip` (4) and `real_data_scraper` without the new isolation (5) on
  `revo-scraper-v1`, before and after (section 3).
- `real_data_scraper` with the new automatic isolation (second worktree, before and after; both
  forms of rule (c) measured there with `SCRAPER_ONLY` runs — under the own-edge form `part all`
  224 s, `part+sor all` 97 s and `auto all` 476 s, each `test result: ok`) — section 3, Case B.
- The synthetic catalogue (21 multi-pass scenes) and the 40 new seeds, before and after; both forms
  of rule (c) measured in the same runs (section 3).
- `scancraft-align --lib`: **123 passed, 0 failed** on the after code (exit 0).
- `scancraft-align --test thin_wall`: **11 passed, 0 failed** (exit 0, 3393 s) on the after code —
  the wall-search net; it calls `align_all`/`solve_graph`.
- The app (`scancraft`): `cargo check --tests` passes with the change (exit 0, before and after the
  own-edge switch). A filtered test run (filters align, doubt, uncertain, guess, placement, wall:
  **99 passed, 2 ignored, 1 failed**) ran on the build from before the own-edge switch; the one
  failure, `turntable_passes_with_feature_and_marker_tracking_…`, panicked with "the job did not
  finish in 240s: Aligning all 3 passes" — a wall-clock timeout of the test's own wait under this
  machine's load, reproduced twice; its captures and replays were exact and no pose or verdict
  assertion failed. The own-edge app change is one function (`rests_on_through_uncertain`, which now
  reads the pass's own flag instead of walking the tree); no app test asserts the inheritance it
  removes (grep-verified), so the own-edge form can only show fewer doubts than the build that was
  run. A own-edge app test binary was started (`cargo test --release --no-run`) but not finished
  inside this run's time limit — the build alone needs over an hour under this load — so the
  filtered run above is on the pre-switch build and this is stated as such.

Not run, and why:

- The full `scancraft-align` suite in one cargo invocation was started, then stopped: at four cores
  shared with the measurement runs it could not finish inside this run's time limit, and its output
  only appears at the end. Its place was taken by the standalone `--lib` and `--test thin_wall` runs
  above. The remaining test binaries (`near_ties`, `symmetric_plate`, `turned_over_plate`,
  `wall_band`, `wall_timing`, `manual_place`'s synthetic tests, `zz_rival`) do not call
  `align_all`/`solve_graph` — they exercise `align_robust` and the manual tools, which this change
  does not touch — except `wall_timing` (2 tests), not run for time.
- The app's full 933-test suite was not run end to end: the test binary took 80 minutes to build
  under this load and the suite needs longer than the remaining run time; the filtered run above
  covers the align, placement, doubt and wall tests.
