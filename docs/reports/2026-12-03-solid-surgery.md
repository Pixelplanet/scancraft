# Make Solid's handle surgery: local attempts, surface-checked caps, on by default (2026-12-03)

Branch `agent/j-20261203-101748-b085`, based on `560b221`. Chain `solid-surgery`.

> **Update (2026-12-03, user decision): "Close tunnels" is off by default**, in the app and in the
> synthetic evaluation (`SCANCRAFT_SOLID_SURGERY=1` turns it on there). The through-hole sweep (§9,
> R2) shows the surgery also closes real holes scanned from one side, and no rule tells them from
> invented tunnels. Where this report says "on by default" or "`=0` opts out", that is the state
> the chain left, not the current one; the commands below give the current switch.

## Result in one paragraph

**The handle surgery ("Close tunnels") is now local, its caps are checked against the surface, and
it is on by default.** On the real Revo shell solid it takes the genus from **10 to 4** in
**5.4-7.5 s** (the old surgery reached 3 in 32-38 s with centroid-fan caps that could fold). Every
kept cut leaves the mesh watertight and manifold (checked after each on the real input), the wall
median is unchanged (3.018 mm), and the finish/repair stage finds no self-intersection or folded
edge left. On all synthetic scenes with real through-holes (`flat_vents`, `perforated_grille`,
`plate_screws_bosses_ribs`, the two shell scenes and their same-side controls) the surgery changes
**no number at all** (`tools/eval` results identical with it on and off apart from timings): it
closes no scanned through-hole. Caps are a minimum-weight triangulation of the loop (the Liepa
dynamic programme the hole filler uses), not a fan; a cap may still fold where the loop is not
planar, and the finish stage relaxes that (see §1).

**Read this first — the through-hole check and the one regression.** The old 0.35 guard closed a
real through-hole on the one-sided control `perforated_grille_same_side` (genus 139 -> 138, cut
share 0.34); the guard is now 0.30 and nothing is closed there. In the final full run one scene
changed for the worse: `cut_join_shell` genus 6 -> 3 (towards the truth) but truth_to_out_p99
0.398 -> 1.613 mm (a cap across a joined, one-sided area). Every other scene is unchanged.

## 1. What changed

`crates/scancraft-mesh/src/solid/surgery.rs`:

1. **Attempts are local.** A triangle-centroid grid and an edge index are built once per run. A
   cut looks its triangles up in the grid, reads the boundary from the edge index and measures χ
   on the local patch; the old code scanned all 2.6 M triangles for every removal, boundary and
   χ call. The measured-sample proximity test is memoised per vertex (the same vertices recur
   across attempts), with millions of samples in the grid.
2. **Caps are minimum-weight triangulations, checked against the surface.** `boundary_loops` is
   capped by `crate::holes::dp_triangulate` (minimum maximum-dihedral, then area), reusing the
   hole filler's Liepa code, instead of a centroid fan with a new vertex. Caps therefore add no
   vertices and follow the loop. The cap is checked against the surface around it (bounding-box
   prefilter, then segment-triangle tests) and the cut is refused if a cap passes through the
   surface. Triangles that meet a loop vertex (the ragged seam ring) are ignored: a cap meeting
   the seam is not a fold. On a loop that is not planar the triangulation can still fold over
   itself or over the other mouth's cap; that is a self-intersection inside the closed surface,
   and the finish stage's relaxer removes it (0 after repair, measured on the run below). It is
   not a refusal criterion: refusing folded caps loses four of the five invented tunnels the
   surgery closes on the real shell (§8, finding 3).
3. **Global checks only where they matter.** The component check (`drop_small_components`, a
   vertex DSU) and the local fan check (`local_manifold`) run only for a cut that already lowers
   the genus and passes the measured-share guard. Watertightness follows from capping every
   boundary edge exactly once; a loop vertex on two loops is refused as a pinch.
4. **Determinism kept.** Caps are appended and ids never reused; a refused cut marks its caps
   dead and revives only triangles that existed before it (reviving its own dead caps was the bug
   that made the first version non-manifold).

## 2. Measurements (base vs tip, same sandbox)

Input: the app's exact Make Solid input for S1-S3, dumped with `SCANCRAFT_SOLID_DUMP` from
`make_solid_of_the_revo_scans_end_to_end`; replayed with
`cargo run --release -p scancraft-mesh --example solid_ply -- $HOME/eval/dump/input.ply DIR`
with `SURGERY=1 SCANCRAFT_MESH_MARKERS=$HOME/eval/dump/markers.csv`.

| | base `560b221` (surgery off) | base, old surgery (fan) | tip, new surgery |
| --- | --- | --- | --- |
| genus | 10 | 3 | **4** |
| surgery time | — | 32-38 s (40.9 s under load\*) | **5.4 s (0.30 guard) / 7.3-7.5 s (0.35)** |
| watertight / manifold | yes / yes | yes / yes | yes / yes |
| components | 1 | 1 | 1 |
| wall median | 3.018 mm | 3.018 mm | 3.018 mm |
| self-intersections after repair | 0 | 0 | 0 |
| folded edges after repair | 0 | 0 | 0 |
| volume | 213 062 mm³ | 212 709 mm³ | 212 668 mm³ |

(Tip: with the final 0.30 guard one run took 5.36 s; with the 0.35 guard two runs took 7.28 s and
7.47 s. All three give the same output (genus 4, volume 212 668 mm³) because none of the kept cuts
has a share above 0.25. *The old surgery's fair baseline is the 32-38 s of
`2026-12-02-rim-slits-2.md`; the 40.9 s measured here ran while another tool was busy, so pairing
it with the unloaded 5.4 s would overstate the gain. Against 32-38 s the speed-up is about 6-7x.
The 40.9 s output is byte-for-byte the `2026-12-02-rim-slits-2.md` result — genus 3, volume
212 709 mm³ — so this is the same cut set.)

The five kept cuts on the real input have measured shares 0.12-0.25 (seam shares 0.17-0.37): the
rim/boss regions `docs/reports/2026-12-02-rim-slits-2.md` names. Every candidate with a share
above 0.30 is refused; the debug log counts 48 refused by χ not dropping, 7 by the cap passing
through the surface, and the rest by the share guard.

## 3. The full evaluation: base vs tip, and synthetic through-holes

`SCANCRAFT_SOLID_SURGERY=1 tools/eval/run.sh --out $HOME/eval/tip --full --real` against
`tools/eval/run.sh --out $HOME/eval/base --full --real` at `560b221`, compared with
`tools/eval/compare.py` (the tip run's code is `6172942`):

| | base `560b221` | tip |
| --- | --- | --- |
| real solid genus | 10 | **4** |
| real solid triangles | 2 623 838 | 2 615 622 |
| real wall median | 3.018 mm | 3.018 mm |
| real watertight / manifold / components | yes / yes / 1 | yes / yes / 1 |
| real surgery stage | — | **6.06 s** (5 tunnels closed) |
| real self-intersections / folds before repair | 48 / 122 | 43 / 120 |
| real reopened project | 2 623 838 triangles | 2 615 622 triangles (same as saved) |
| synthetic scenes with any differing number | — | **1 of 42** (`cut_join_shell`) |

**The one scene that got worse is `cut_join_shell`** (a synthetic two-piece join, truth genus 0):
surgery lowers its solid genus 6 -> 3 (closer to the truth) but truth_to_out_p99 goes
0.398 -> 1.613 mm and missing_share 0.002 -> 0.016 — a cap closes an invented tunnel across an
area the truth has no surface for. It is not a through-hole scene and the default is still on
(goal: genus <= 4, <= 8 s, no real hole closed, all met), but this is the trade-off to watch if a
user's part has a joined, one-sided region.

All 41 other scenes are unchanged, including every through-hole scene: genus vs truth 141/141
(`perforated_grille`), 139 (its one-sided control, same as off), 5/5 (`flat_vents`,
`plate_screws_bosses_ribs`), 2/2 (both shells); probes and watertightness unchanged.
**Through-holes closed: none.** Re-checked after the review fixes with the same flags run.sh uses
(`synth_eval --one … --truth-isolation --no-align`, surgery on by default): grille **141** and its
one-sided control **139**, both 1 component and watertight, p99 0.278 / 0.623 mm — unchanged.

### The rule, derived from both

The first version of this branch used the old 0.35 guard. The one-sided control
`perforated_grille_same_side` (a plate with 141 through-holes scanned from one face, where the
bore walls are never seen) caught it: a cut at share **0.34** (seam 0.44) was kept and closed one
real hole — genus went **139 -> 138** (truth 141). Every other candidate there has share 0.44-0.56
and is refused.

The shares separate cleanly:

| cut | measured share |
| --- | --- |
| invented tunnels kept on the real shell | 0.12-0.25 |
| real through-hole, scanned from one side (lowest) | 0.34 |
| real through-hole, scanned from two sides (lowest) | 0.44 |

The default guard is therefore **0.30**, between the two populations: all five real cuts stay,
the one-sided through-hole cut is refused, and `perforated_grille_same_side` is back to 139 (no
number differs with the surgery on). `a_handle_of_measured_surface_is_left_alone` checks that a
fully measured ring (share 1.0) is refused at 0.30 **and at 0.6**, so the threshold is a margin,
not the only value that works. `a_cut_just_above_the_default_measured_share_is_refused` uses the
default value itself: a torus cut with 30-35 % of its removed surface measured is refused by the
default and kept at 0.35 (before this the tests all set the guard explicitly, so a default of
0.35 stayed green). `scancraft-synth`'s Make Solid now runs the surgery by default (like the app;
`SCANCRAFT_SOLID_SURGERY=0` is the opt-out), so later evaluation runs see it.

**Limit of the evidence:** the 0.34 / 0.44 shares are measured on the synthetic grille's 2 mm plate
(1.5 and 3 mm holes). A thicker one-sided part has more invented bore wall against the measured
mouth rims, so its share can fall towards the invented-tunnel band; no thickness/diameter sweep was
run (it needs new scene variants). The guard is calibrated on the three real scans and the
synthetic one-sided scenes, not on every geometry.

## 4. App

`Settings::solid_close_tunnels` was switched to **true** by default in this chain (`apps/scancraft/src/app.rs`); the
checkbox, the saved processing setting and `SolidJob::from_settings` are unchanged. **Superseded:**
after the through-hole sweep (§9, R2) the user decided to keep it **off** by default (2026-12-03),
and the synthetic evaluation follows (`SCANCRAFT_SOLID_SURGERY=1` turns it on). The tooltip
now says a hole seen from one side only can be closed; the note wording is unchanged.

## 5. How to rerun

```text
bash tools/testdata/fetch.sh --dest $HOME/testdata
mkdir -p $HOME/eval/dump $HOME/eval/out
SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt SCANCRAFT_SOLID_OUT=$HOME/eval/out \
  SCANCRAFT_SOLID_DUMP=$HOME/eval/dump \
  cargo test --release -p scancraft make_solid_of_the_revo_scans_end_to_end -- --ignored --nocapture
SURGERY=1 SCANCRAFT_MESH_MARKERS=$HOME/eval/dump/markers.csv \
  cargo run --release -p scancraft-mesh --example solid_ply -- $HOME/eval/dump/input.ply $HOME/eval/solid-tip
SCANCRAFT_SURGERY_DEBUG=1 SURGERY=1 ...   # per-cut genus/share/seam and refusals
cargo run --release -p scancraft-mesh --example solid_handles -- $HOME/eval/solid-tip/solid.ply 8 100
```

Synthetic openings with the surgery on: `tools/eval/run.sh --quick --scenes
perforated_grille,flat_vents,plate_screws_bosses_ribs,shell_two_pass,shell_three_pass` (the
surgery is off by default again: run with `SCANCRAFT_SOLID_SURGERY=1` to switch it on, without it
for the off side of the comparison).

## 6. Tests

- `cargo test --release -p scancraft-mesh --lib`: **164 passed, 0 failed, 3 ignored**.
- New: watertight/manifold is required of a kept cut (`a_small_handle_is_cut_and_capped`), the
  0.6-guard refusal above, and (review fixes) `a_cut_whose_boundary_loop_is_too_long_is_refused`,
  `a_cut_just_above_the_default_measured_share_is_refused`, and the kept-open test below.
- `the_handle_surgery_leaves_a_kept_open_bore_alone` now proves its claim again: on a 2 mm plate
  with a 3 mm bore, the same mesh without the kept site reaches genus 0 with a kept cut, while
  with the mark 58 candidates are skipped and the bore stays open. (Before, it only checked that
  candidates were attempted; bigger plates hide the bore from the wide patch, thicker ones put the
  seed too far from the tunnel for the largest default ball.)
- The through-hole regression is covered by the evaluation, not a unit test: `synth_eval --one
  $SCANCRAFT_SYNTH_DATA/perforated_grille_same_side` (surgery on by default now) shows genus 139
  (the same as off) at the 0.30 guard and 138 at 0.35.
- Full workspace: `cargo test --release --workspace -j6` -> **953 passed, 0 failed, 24 ignored**
  (56 test binaries).

## 7. Open / not verified

- Genus 4 (target met; the old surgery reached 3). Five handles remain, three visible only at
  patch radii 8-12 mm; the attempt budget and the two rounds stop before them. On the real shell
  a few candidates at shares 0.38-0.54 are refused, as intended (the same handles are closed by
  neighbouring cuts).
- The GUI was not opened (no display); the checkbox default is covered by the app unit test.
- The surface cap check skips triangles that meet a loop vertex (the seam ring). Caps can fold on
  a non-planar loop; the finish stage's relaxer removes those self-intersections (0 after repair),
  and refusing them costs four of the five tunnels (see §1).
- A boundary loop longer than `DP_MAX_EDGES` (200) refuses the cut instead of triangulating it;
  only reachable at a much finer solve cell than the 0.4 mm default.
- The measured-share guard was not swept over part thickness and hole diameter (§3).

## 8. Review fixes (run 2, reviewer findings)

1. **medium, no loop-size limit** — confirmed. `cut_and_cap` now refuses a loop over `DP_MAX_EDGES`
   (the hole filler's own limit) before the O(n³)/O(n²) dynamic programme; test with a flat sheet
   at 0.2 mm (caps) and 0.05 mm (refused) pitch.
2. **medium, the 0.30 default rests on one point; nothing pins it** — partly confirmed. Added
   `a_cut_just_above_the_default_measured_share_is_refused` (default vs 0.35, share 30-35 %) and
   made `scancraft-synth`'s Make Solid run the surgery by default. The thickness/diameter sweep
   was not run; the limitation is now stated in §3 and open-issues. The real shell still reaches
   genus 4 and no through-hole scene changes.
3. **medium, fold-free not checked for the cap itself** — the gap is real but making it a refusal
   is wrong. The check was implemented and fires: on the real shell's first kept cut (genus
   10 -> 8, share 0.11) cap 44 folds over cap 48, 17 such events. Refusing folded caps gives genus
   **8** instead of 4 (four of five tunnels lost), while the finish stage removes every fold
   (0 self-intersections, 0 folds after repair on that same run). The cap is still checked against
   the surface; the module doc and the app's setting doc no longer claim fold-free caps.
4. **medium, the kept-open test lost its claim** — confirmed. Rewritten with a 2 mm plate and a
   3 mm bore: without the mark the same mesh is cut to genus 0 (`kept > 0`), with the mark 58
   candidates are skipped and it stays open.
5. **low, default-on rollout wording** — fixed: tooltip now says a one-sided hole can be closed;
   `open-issues.md` no longer says "off by default: 32-38 s" and lists the limits.
6. **low, evidence and wording** — fixed: §2 speed-up is stated as about 6-7x against the 32-38 s
   baseline (40.9 s ran under load), the test comment says 0.30, and the χ patch now includes
   `max_edge` so the incremental genus is exact on a coarse mesh (the small-handle test also
   cross-checks it against the mesh's genus).

## 9. Verification fixes (2026-12-03)

A second independent read of the merged tree (integration branch `agent/integ-1203c`) raised the
items below. Each was first checked against the code; the verdicts, the fixes and the measurements
follow. Code: `crates/scancraft-mesh/src/solid/surgery.rs`; the sweep:
`crates/scancraft-synth/examples/synth_through_sweep.rs` (`scenes::through_hole_variant`).

| item | verdict |
| --- | --- |
| R2 sweep of one-sided through-holes | **confirmed, worse than stated**: the 0.30 guard closes real holes on 5 of 12 variants (table below). Limit stays; not fixed (no discriminator in the data) |
| R3 `cut_and_cap` doc claims "without folding" | **confirmed, doc fixed** (folds are not a refusal, as measured in §8.3) |
| R6 no runtime check of `genus_fast` vs `genus_after`; `max_edge` stale | **confirmed, fixed** (see N1, N2): the keep decision and the reported genus are the whole mesh's |
| N1 `genus_after` ignores freed fragments | **confirmed, fixed**, test fails on the old code |
| N2 `max_edge` is never updated | **confirmed, fixed**; its effect is now harmless by construction (below) |
| N3 refused caps are invisible | **confirmed, fixed**: `SurgeryReport::{refused_cap, refused_loop_cap}` |
| N4 eval baselines before `e803f6c` ran without the surgery | **confirmed, documented** in `tools/eval/README.md` and at `env_surgery_on` |
| (new) fragment's loop vertices fail the fan check | found while testing N1, **fixed** |

### N1 — the reported genus (and a second bug behind it)

Confirmed. A cut that frees a small closed piece changes the component count; local χ does not
see that (the piece's χ = 2 is counted until it is dropped), so `dgenus` was one too low (more
tunnels closed than real) and `genus_after = g` carried the error into the stop conditions
(`target_genus`) and the report. Test `a_cut_that_frees_a_fragment_reports_the_meshs_genus` (a
torus with a thin finger whose far end the ball cut frees): old bookkeeping reports
`genus_after = -1` on a mesh of genus 0 (verified by putting `rep.genus_after = g` back), the fix
reports 0 = `topo::analyze`.

Writing that test showed a second bug that made the case unreachable: `local_manifold` ran *after*
the fragment was dropped and required every loop vertex to have a fan, but the loop vertices of
the dropped fragment have none, so **any cut that freed a fragment was refused** ("topology: a cap
vertex is not a single closed fan"). Loop vertices that went with a dropped fragment are now left
out of that check. On the real shell this is visible: the base refuses the cut at
(88.0, 105.6, 332.8) at all three radii for exactly that reason, the tip keeps it
(genus 10 -> 9, the local estimate said 8 and the global check corrected it).

### N2 / R6 — `max_edge` and the cross-check

Confirmed: the margin of the local χ patch (`r + 2 + max_edge`) used the input mesh's longest edge
for the whole run, but a kept Liepa cap has chords up to the loop's diameter. `max_edge` now grows
by the longest edge of every kept cut's caps (`longest_edge`, test
`kept_caps_widen_the_longest_edge`). Because a margin that is still too short can only make the
local χ wrong, the keep decision no longer trusts it: after every cut that passes the local
checks, `genus_fast` (the whole mesh) decides (`dg < 0`) and `rep.genus_after` is set to that
value, so the reported genus is the mesh's genus by construction (R6's "no runtime check"). A cut
that the local estimate wrongly passes is refused (`refused_genus`) instead of kept for nothing;
a valid cut wrongly refused by the estimate remains possible but needs the margin to be wrong.
`a_small_handle_is_cut_and_capped` still asserts `genus_after == topology`.

### N3 — refusals made visible

`cut_and_cap` returns `Result<Cut, CapRefusal>` (`Uncappable`: empty ball, non-manifold boundary,
vertex on two loops, loop under 3 vertices, no triangulation; `LoopTooLong`: loop over
`DP_MAX_EDGES`). `SurgeryReport::refused_cap` and `refused_loop_cap` count them (and
`SCANCRAFT_SURGERY_DEBUG` prints them). Test
`a_handle_whose_cut_loops_are_too_long_is_counted_not_silently_dropped` (the ring at 0.016 mm
pitch: every attempt is a `refused_loop_cap`, genus unchanged). **This is not rare on the real
shell**: of its 120 attempts, 20 are `Uncappable` and 21 `LoopTooLong` (mostly the r = 6 / 8 mm
balls); before they only used the budget. The app's status line (`app.rs:300`, another job's
file) can now say "N cuts could not be capped" from these two fields.

### R3 — the doc line

The `cut_and_cap` doc said a loop that "cannot be triangulated without folding" returns `None`.
`dp_triangulate` refuses forbidden edges and degenerate triangles, never folds. The doc now says
that, and that a capped loop can still fold where it is not planar (the finish stage's relaxer
removes it, §8.3). Folds are not made a refusal (measured: four of five tunnels lost).

### R2 — thickness and diameter sweep of one-sided plates

`cargo run --release -p scancraft-synth --example synth_through_sweep -- <dir>`: a plate with a
4 x 3 grid of 12 through holes (pitch 2.6 diameters, scanned from the top only, so no bore wall
is seen), `--truth-isolation --no-align`, Make Solid with the surgery off and on. Truth genus is
12 for every variant.

| thickness | hole Ø | solid genus off | on | handles closed by the surgery |
| --- | --- | --- | --- | --- |
| 2 mm | 1.5 | 1 | 1 | 0 |
| 2 | 3 | 7 | 3 | **4** |
| 2 | 5 | 12 | 12 | 0 |
| 4 | 1.5 | 10 | 6 | **4** |
| 4 | 3 | 12 | 8 | **4** |
| 4 | 5 | 12 | 12 | 0 |
| 6 | 1.5 | 3 | 3 | 0 |
| 6 | 3 | 12 | 10 | **2** |
| 6 | 5 | 12 | 12 | 0 |
| 8 | 1.5 | 0 | 0 | 0 |
| 8 | 3 | 13 | 7 | **6** |
| 8 | 5 | 12 | 12 | 0 |

(The solve alone already loses holes on the thin / small variants — genus off below 12 — that is
not the surgery's doing.) **The surgery closes real holes on 5 of 12 variants** (up to 6 of a plate's 12 holes). The kept cuts
(t = 4, Ø 3) have measured share 0.20-0.29 and seam share 0.32-0.42, i.e. *inside* the band of the
invented tunnels on the real shell (0.11-0.25 / 0.17-0.37), so no share threshold separates them:
on a one-sided scan the bore wall and the far face of the wall solid are unmeasured whatever the
hole is. Ø 5 mm is safe only because its cut loops are over 200 edges (`refused_loop_cap`), not
because of the guard. The catalogue's `perforated_grille_same_side` (two passes, 2 mm) happens to
stay at 139; this sweep is the evidence the §3 limit asked for. Not fixed here: a rule needs a
cue the data does not give per cut (a real hole's mouth edge is measured sharply, an invented
tunnel's is where the scan stops, but the share cannot see which). Practical consequence for the
app: **Close tunnels removes real holes of parts scanned from one side**; the checkbox default
(`Settings::solid_close_tunnels`, `app.rs`) is the requester's decision — turning it off by
default, or a warning where holes are expected, are the two cheap options. **Decided
(2026-12-03): off by default**; the tooltip says it can close real one-sided holes.

### N4 — baselines

`tools/eval/README.md` ("A baseline once per chain") and the comment at `env_surgery_on` now say
that commits from `e803f6c` on run the surgery in the synthetic evaluation, older baselines do
not, `commit.txt` does not record it, and how to compare (`SCANCRAFT_SOLID_SURGERY=0` on the tip,
or a new baseline; `git merge-base --is-ancestor e803f6c <baseline commit>`).

### Real-scan check (revo-shell-v1, `solid_ply` with `SURGERY=1`, same input)

| | base `6e1ef7a` | tip |
| --- | --- | --- |
| genus before -> after | 10 -> **4** | 10 -> **4** |
| surgery stage | 5.72 s | 6.78 s (+1.1 s, the whole-mesh genus per kept cut) |
| watertight / manifold / components | yes / yes / 1 | yes / yes / 1 |
| triangles | 2 615 622 | 2 615 492 |
| kept cuts | 5 | 5 (one of them the cut the base wrongly refused; the reported genus now follows the mesh) |
| self-intersections / folds before repair | 43 / 120 | 43 / 120 (0 after) |

`tools/eval/run.sh --quick --real --jobs 3` at both commits: 2559 of 2562 compared numbers equal;
the three that differ are the real solid's triangle counts above. App end-to-end test
(`make_solid_of_the_revo_scans_end_to_end`, `--ignored`): passes, "5 tunnels closed", genus 4.

### Tests

`cargo test --release -p scancraft-mesh --lib surgery`: 14 passed (4 new: fragment bookkeeping,
loop-cap counting, longest-edge growth; `a_cut_whose_boundary_loop_is_too_long_is_refused` now
checks the reason). `cargo test --release --workspace -j4` on the tip: **973 passed, 0 failed,
26 ignored** (56 test binaries).
