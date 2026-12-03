# Make Solid's handle surgery: local attempts, surface-checked caps, on by default (2026-12-03)

Branch `agent/j-20261203-101748-b085`, based on `560b221`. Chain `solid-surgery`.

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

`Settings::solid_close_tunnels` is now **true** by default (`apps/scancraft/src/app.rs`); the
checkbox, the saved processing setting and `SolidJob::from_settings` are unchanged. The tooltip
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
surgery runs by default now; `SCANCRAFT_SOLID_SURGERY=0` turns it off for the on/off comparison).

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
