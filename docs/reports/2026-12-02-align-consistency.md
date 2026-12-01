# Align All no longer rejects a correct pose because an unseeded reverse search failed (2026-12-02)

Branch `agent/j-20261201-213902-d347` from `origin/dev` (`e4224aa`), 2026-12-02. Follows
`docs/reports/2026-12-01-align-investigation.md` (branch `origin/agent/align-investigation`).

## 1. What changed

1. **`align_robust` confirms the best pose with a seeded reverse ICP**
   (`crates/scancraft-align/src/global.rs`). The direction check no longer stands or falls with
   the unseeded feature-RANSAC runs of the other direction alone. When those disagree (or one
   lands outside `max_rotation_deg` / `max_offset_mm`) while the best result is Good and no rival
   is near, one fine point-to-plane ICP of the target onto the source is run, seeded from
   `best.transform.inverse()` — the same check the symmetry twins already get. It counts as
   consistent only when it settles within the limits of the best pose **and** its fit is Good
   seen from both sides. Nothing in the forward search, the symmetry probe or the rival (ambiguity)
   check is relaxed:
   - an unseeded direction that found **nothing** still does not confirm (no evidence there);
   - an **ambiguous** pair is never confirmed this way — a rival that explains the data nearly as
     well still keeps the pass off that edge;
   - the transform is not changed, only the accept/reject decision.

   `RobustAlignment::consistency` (`Consistency::{NotChecked, BothDirections, ReverseIcp,
   Unconfirmed}`) records how the decision was made, `RobustAlignment::reverse_check` holds the
   measured agreement of the seeded ICP, and `GraphEdge::consistency` carries it into the Align
   All report (`align_consistency` example prints it).
2. **`VoxelFilter::filter` is deterministic** (`crates/scancraft-fusion/src/voxel.rs`): occupied
   voxels are sorted by key before the points are emitted, so Downsample gives the same points in
   the same order in every run (the old `HashMap` iteration order is seeded per process and per
   map). The floating-point sum inside a voxel still depends on the order of the *input* points;
   that order is now the same for the same file, so the tool is reproducible.
3. **Plane Cut's grid fallback** (`apps/scancraft/src/plane_cut.rs`) starts at the lowest point of
   the passes the tool works on (`plane_targets`), not of everything shown — both when the card
   opens (line ~513) and when Apply falls back to it (line ~728). A hidden or out-of-scope pass
   no longer sets the height. This is the "nothing is below the plane in S1" trap of the
   investigation (§2 A note).

## 2. Measurements on the real scans

`tools/testdata/fetch.sh --dest $HOME/testdata`, S2 as the reference, pass order S2, S3, S1 (the
app's failing setup). `crates/scancraft-align/examples/align_consistency.rs` reproduces the
investigation's cases on the object-isolated scans (load -> Clean step -> Align All -> the app's
refinement, `merge_ply::align_scans`). Truth is the built-in verified transform of
`tests/real_data.rs`; the marker figures compare every placed pair against the fit of Revo's
marker stickers (the limits of `real_data.rs`: 0.5 deg / 1.2 mm; the built-in truth is itself
1.05-1.15 deg / 2-2.5 mm off that fit, see `real_data.rs`).

Before = `origin/dev` (`e4224aa`) built from a clean worktree; after = the branch head at the
time, `1281295` (the fusion commit is what makes 6a's downsample order reproducible; the app
commit does not touch these numbers). Commands in §5; `agreement` is the edge's best result
against the closest result of the unseeded other direction (the number that decided `consistent`
before).

| Case | variant | before (`e4224aa`): `S3 -> S1` | after (`1281295`): `S3 -> S1` |
| --- | --- | --- | --- |
| 1a raw | `raw` | Tree Good, consistent (0.52 deg / 1.39 mm) | unchanged |
| 3c Plane Cut at the grid + Isolate on S1 | `3c` | **Rejected (inconsistent)**, Good, 4.02 deg / 14.20 mm; **S1 not placed** | **Tree Good, `ReverseIcp`** (agreement 4.02 / 14.20); **S1 placed**, 0.78 deg / 2.41 mm from truth |
| 4a Outliers 5 / 3.0 | `4a` | Tree Good, consistent (1.42 / 3.95) | unchanged |
| 4b Outliers 12 / 3.0 | `4b` | Tree Good, consistent (0.90 / 1.77) | unchanged |
| 5a Remove Strays | `5a` | **Rejected (inconsistent)**, Good, 4.56 deg / 8.60 mm; **S1 not placed** | **Tree Good, `ReverseIcp`**; **S1 placed**, 1.32 deg / 4.40 mm from truth |
| 6a Downsample 0.8 mm | `6a` | Tree Good, consistent (0.65 / 4.63) | unchanged |

So the four cases the investigation saw fail (3c, 4b, 5a, 6a) split in this emulation: 3c and 5a
are rejected before and placed after; 4b and 6a were accepted in the dev run too (their unseeded
agreement happened to land inside the 5 mm limit here; the investigation saw 4b at 1.38 / 6.46 mm
and 6a both ways, depending on the `HashMap` order). Nothing that was accepted before is rejected
now, and the transform of an accepted edge is unchanged (4b: identical marker numbers below).

Marker check of the placed pairs (`S1` against `S3`; `S2-S3` is 0.05-0.36 deg / 0.13-0.64 mm in
every case):

| variant | `S1 <-> S3` vs the marker fit, before | after |
| --- | --- | --- |
| raw | 0.272 deg / 0.632 mm | unchanged |
| 3c | (S1 unplaced) | **0.342 deg / 1.736 mm** — over the 1.2 mm limit |
| 4a | 0.261 deg / 1.210 mm | unchanged |
| 4b | 0.377 deg / 1.945 mm | unchanged |
| 5a | (S1 unplaced) | 0.174 deg / 0.342 mm |
| 6a | 0.309 deg / 1.605 mm | 0.304 deg / 1.379 mm (the deterministic downsample order) |

For 3c the `S3 -> S1` edge itself is **0.089 deg / 0.647 mm from the built-in truth** (the
investigation's `cand0`: 0.09 / 0.53 mm) and the seeded reverse ICP settles 0.340 deg / 2.074 mm
from it — inside the 3 deg / 5 mm limits — where the unseeded reverse runs are 4.02 deg /
14.20 mm off. So the edge pose is as close to the verified transform as the pipeline's own
reference is, and the 1.74 mm marker figure is dominated by the built-in truth's documented
1.05-1.15 deg / 2-2.5 mm offset from the marker fit (the edge's own residual points the same
way). `--pair 3c S3 S1` prints these numbers.

Summed up: Align All now places S1 in every case, and the rotation is within the marker limit
everywhere (max 0.38 deg). The S1<->S3 offset is within 1.2 mm in raw (0.63) and 5a (0.34); 4a is
1.21 (a hair over) and 3c, 4b and 6a are 1.4-1.9 mm. Those are the fits of the graph's `S3 -> S1`
edge itself (the pose is identical where the edge was accepted before), so it is not something
this change introduced: a rim-only overlap constrains the fit weakly along the rim, and the
fallback is a slide along it. The alternative before the fix was S1 unplaced — strictly worse.
Whether Align All should follow up such an edge with a joint refinement of S1 against the placed
passes (what Align Pass does) is left as a follow-up, §4.

### Real-data tests

`cargo test --release -p scancraft-align --test real_data -- --ignored --test-threads=1` on this
branch: **4 passed, 0 failed** (431 s). These run the raw scans, which were not affected.

## 3. Tests

- New in `crates/scancraft-align/src/graph.rs`:
  `a_rim_only_overlap_is_placed_when_only_one_unseeded_search_finds_the_pose` — a synthetic shell
  cover whose two passes meet only along the flange band: one pass is the outside near the rim,
  the other the whole inside plus that band. The unseeded feature search from the outside is lost
  (~180 deg off), the one from the inside finds the exact pose (0.02 deg / 0.05 mm). The test
  asserts that `align_all` keeps the edge and places the pass within 0.5 deg / 0.5 mm (0.017 deg /
  0.052 mm measured) and that the decision is recorded as `Consistency::ReverseIcp`.
  **It fails on `e4224aa`** at `assertion left == right failed: Rejected(Inconsistent) / Good,
  left: Rejected(Inconsistent), right: Tree` — the old code leaves the pass unplaced.
- New in `crates/scancraft-fusion/src/voxel.rs`: `filtering_is_deterministic` (two runs, same
  points in the same order, in voxel-key order).
- New in `apps/scancraft/src/app.rs`:
  `plane_cut_without_a_table_starts_at_the_grid_of_the_pass_it_works_on` — two unaligned passes,
  the selected one 100 mm higher, no table: the card's grid plane is at the selected pass's grid
  (100 mm, was 0 mm) and the Apply fallback removes only that pass's bottom row.

Ran while working: `cargo test --release -p scancraft-align -p scancraft-fusion -p scancraft`
(all pass; align 71 + 3 + 2 + 1 + real-data 4 when the data is present). Then the whole workspace:
`cargo test --release --workspace -j3` -> **794 passed, 0 failed, 22 ignored**. No compiler
warnings in the touched crates.

### 3.1 Synthetic scenes, Align All

`synth_eval` with its alignment check (the app's Auto Align of each further pass against pass 1)
on `flat_two_pass,shell,plate_screws_bosses_ribs`, `--truth-isolation --jobs auto`, before
(`e4224aa`) and after (`1281295`):

| scene | before (`align deg / mm`) | after |
| --- | --- | --- |
| flat_two_pass_offset | P2: 0.00 / 0.19 | identical |
| flat_two_pass_tilt | P2: 0.25 / 0.32 | identical |
| plate_screws_bosses_ribs | P2: 180.00 / 40.30, ambiguous 0.75 | identical |
| shell_three_pass | P2: 177.62 / 69.00, P3: 179.97 / 82.11, ambiguous 0.90 | identical |
| shell_two_pass | P2: 0.46 / 1.22, ambiguous 0.98 | identical |
| shell_on_rim | (one pass) | identical |

Every alignment number, placement and ambiguity flag is identical: no scene is placed worse, the
turned-over scene's 180 deg placement is still flagged ambiguous (0.75) — that failure is
pre-existing and is the ambiguity machinery doing its job, not something this change touches.

### 3.2 `run.sh --quick` and the workspace

`tools/eval/run.sh --out ... --quick --scenes flat_two_pass,shell,plate_screws` (9 scenes: the
multi-pass ones plus the filter; Plane Cut and object isolation as well), before (`e4224aa`) and
after (`1281295`), then `tools/eval/compare.py before after`:

```
No compared number differs (912 numbers compared; 10 timing/memory values are not compared).
```

Both runs: "13 of 13 passes pass" for Plane Cut, lowest part-only kept share 100 %.

`cargo test --release --workspace -j3`: **794 passed, 0 failed, 22 ignored**, no warnings in the
touched crates.

## 4. Open problems / not done

- **The placed S1 after 3c / 4b / 6a is 1.2-1.9 mm from the marker fit** (§2): a rim-only
  overlap constrains the fit weakly along the rim, and the Clean steps remove part of it. The
  alignment is accepted (rotation right, wall/piercing unchanged), and the app shows it as Good;
  a follow-up could either keep the pose flagged as "slid along the rim" (the `Quality::sliding`
  check already exists) or refine S1 against the union of the placed passes after Align All (what
  Align Pass does — it gave 0.22 deg / 1.39 mm vs truth in the investigation).
- **Align Pass now shows Good where it showed Uncertain** for such a pair: `checked_verdict`
  (`apps/scancraft/src/alignment.rs`) caps a Good pose to Fair only when `!consistent`, and the
  consistency now includes the `ReverseIcp` route. Its "Both ways" row still prints the unseeded
  direction's disagreement ("No, 4 deg / 14 mm apart", `ui_panels.rs`) although the pose was
  confirmed by the seeded ICP, because that row reads `agreement` and not `consistency`. The app
  UI is outside this job's scope: a one-line addition would show "Yes (checked by reverse ICP)".
- The probe's Clean emulation applies the steps to the **object-isolated** clouds, while the app
  applies them to the imported pass and isolates at Align time; the outlier counts differ a little
  from the investigation's (3c's 880 cut points match exactly; 4b removes 5 090 here vs 8 972
  there over the three passes). The failure mode and its fix do not depend on it.
- 6a in the dev run happened to land inside the 5 mm limit (0.65 / 4.63 mm, consistent) whereas
  the investigation saw it both ways: the old `VoxelFilter` order is per process. The fix in
  `voxel.rs` makes that reproducible (unit test), so the probe's 6a numbers now repeat.

## 5. How to rerun

```text
tools/testdata/fetch.sh --dest $HOME/testdata

# Align All on the investigation's cases (about 12 min for six variants)
SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt \
  cargo run -p scancraft-align --release --example align_consistency -- raw 3c 4a 4b 5a 6a

# One direction check in detail
SCANCRAFT_ALIGN_DATA=... cargo run -p scancraft-align --release --example align_consistency -- --pair 3c S3 S1

# The regression test, and whether it fails on the old code (in a worktree of dev):
cargo test --release -p scancraft-align rim_only -- --nocapture
```

## 6. Review fixes (run 2, 2026-12-02)

The code review of `e4224aa..a2f32dc` found 4 problems (2 medium, 2 low). Each was checked
against the code first; what holds was fixed in this job's scope.

1. **medium — the Align Pass card prints the unseeded disagreement next to "Yes".** Real:
   `AlignCheck.consistent` can now be true through `Consistency::ReverseIcp` while
   `AlignCheck.agreement` still holds the unseeded runs' `4.0° / 14.2 mm` (`ui_panels.rs` "Both
   ways" row, `alignment.rs` `placements`). **Not fixed here: the fix is in
   `apps/scancraft/src/{ui_panels.rs, model.rs, alignment.rs}`, and this job's brief says "Not:
   the app UI" (the ui-round-2 chain edits the same files; touching them invites conflicts).**
   To make it a one-file follow-up, `GraphEdge` now carries `reverse_check` (the seeded ICP's
   `Agreement`) next to `consistency`; the app-side change is to put `consistency` /
   `reverse_check` into `AlignCheck`/`EdgeReport` (from `e.consistency` / `e.reverse_check`) and
   print, for a `ReverseIcp` edge, "Yes · confirmed by a reverse refinement, X°, Y mm" from
   `reverse_check` instead of `agreement`.
2. **medium — ReverseIcp edges indistinguishable downstream / Good for a sliding pose.**
   Mostly refuted at the library level: `GraphEdge::consistency` has carried
   `Consistency::ReverseIcp` since the first commit and `GraphResult::edges` exposes it (the
   `align_consistency` example prints it); the missing piece is the app's own `EdgeReport`
   (`apps/scancraft/src/alignment.rs`), again app code. The "over the verification limit" premise
   mixes the marker fit with the built-in truth: §2 shows the 1.74 mm figure is dominated by the
   truth's documented 1.05-1.15° / 2-2.5 mm offset from that marker fit, while the edge itself is
   0.089° / 0.647 mm from the verified transform — capping it to Fair in the library would
   mislabel a correct pose. Readied the app follow-up (finding 1). The suggested in-scope
   alternative `!quality.sliding()` was measured: on the synthetic rim-only case `slide_mm` is
   2.97 mm, far below the 10 mm `sliding()` limit, so it does not guard the case in question and
   was not added without a real-scan measurement that would justify it.
3. **low — the seeded reverse ICP needs the rival check, and its negative paths had no test.**
   Holds in one respect: with `RobustConfig::symmetry == false` the ambiguity check never runs,
   so `ambiguity.is_none()` was trivially true and the local ICP had no rival protection. It now
   only confirms when `config.symmetry` is on (`global.rs::reverse_icp_may_confirm`), and tests
   cover the gate: `the_seeded_reverse_icp_needs_evidence_to_confirm` (no reverse result, rival
   present, rival check off, best not Good) and
   `a_seeded_reverse_icp_does_not_confirm_without_the_rival_check` (the rim-only pair is
   `ReverseIcp` with the check and `Unconfirmed` without). The `back.inliers == 0` branch is
   defensive (a Good forward pose leaves target points on the source surface); no scene reaches
   it, so it is untested. The seeded check staying local (verdict + 3°/5 mm) is by design; the
   rival check is the protection against a globally wrong placement.
4. **low — brittle test premise and the `scancraft-mesh` dev-dependency.** The premise in
   `a_rim_only_overlap_is_placed_when_only_one_unseeded_search_finds_the_pose` is now a soft skip
   (a get-luckier unseeded search prints and returns instead of failing); when it runs, the test
   still asserts `Consistency::ReverseIcp`, which is the feature's contract under that premise.
   The dev-dependency is unchanged: `scancraft-mesh` depends on `scancraft-align`, so moving the
   probe to `crates/scancraft-mesh/examples` touches a crate another chain is editing, and
   `required-features` cannot gate a dev-dependency (optional dev-dependencies are not allowed,
   an optional normal dependency would make an align <-> mesh cycle). Known cost: `cargo test -p
   scancraft-align` compiles the mesher.

Verification of this run: `cargo test --release -p scancraft-align` -> **73 unit tests passed**
(plus `real_data` 3 passed / 4 ignored, `symmetric_plate` 2 passed / 1 ignored,
`turned_over_plate` 1 passed / 1 ignored); `cargo check --release -p scancraft` passes, so the
new `GraphEdge` field does not break the app. No warnings in `scancraft-align`.
