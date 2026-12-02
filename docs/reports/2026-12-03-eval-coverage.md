# Evaluation coverage for the Plane Cut fragment join and the reverse-ICP alignment check

Branch `agent/j-20261202-183114-96d2` (from `dev` `4ec82c9`), 2026-12-03. Follows the open points of
`docs/reports/2026-12-02-integration.md`: the evaluation had no input that exercises Plane Cut's
fragment join after the cut (`scancraft-fusion::segment_on_table`, the per-pair gap rule of
`docs/reports/2026-12-02-table-isolate-fix.md`) or Align All's seeded reverse-ICP confirmation
(`docs/reports/2026-12-02-align-consistency.md`, cases 3c/5a).

No scan library behaviour changed: scenes, evaluation tools (with helpers in
`scancraft_synth::eval`), `tools/eval`, and a new ignored real-data test only.

## 1. Plane Cut join scenes (`crates/scancraft-synth/src/scenes.rs`)

Two one-pass scenes, both added to `synth_plane_cut`'s checked passes (16 → 18):

- **`cut_join_shell`** — the must-join case. A body 60 x 40 x 40 mm (z 20..60) floats 3 mm above
  two lower-shell fragments 22 x 12 x 13 mm (z 4..17), 4 mm apart. The pieces are separate in the
  scan (a lost band), so the fragments can only come back through `join_gap_mm` (6 mm) with both
  ends of the link above the cut band; the tight 2 mm gap does not reach. Clutter round the cut
  that must stay out: a cable lying across the support, the support's edge curled into a rolled
  lip (a 1.5 mm tube), a thin sheet of residue tilted 0.5°, and a marker block on a 3 mm foam pad
  near the foot (the foam brings the block down to the support, so it is a resting piece).
- **`cut_join_table`** — the clutter-at-the-cut case with a part standing on the table. Round a
  60 x 40 x 30 mm part: a 3 mm speckle 5 mm off its +X wall with its bottom at z = 1 mm (inside
  the cut band, so both the resting rule and the band rule keep it out), a cable lying across the
  table 8 mm off, the table's edge curled up, a thin sheet of residue tilted 0.4° 3 mm off a wall,
  and a marker block on a 3 mm foam pad 5 mm off a wall.

Measured with `synth_plane_cut` (commit `3d638c0`; app defaults, passes as imported):

| scene | part kept (0.3 / 0.5 / 1.0 mm) | table/clutter kept | pieces (clutter pieces) | table fit | verdict |
| --- | --- | --- | --- | --- | --- |
| `cut_join_shell` | 42 342 / 42 342 (100 %) at every margin | 0 | 3 (0) | exact | ok |
| `cut_join_table` | 29 950 kept of 29 753 above the margin (100 %) at 0.3; 29 811 at 0.5; 29 514 at 1.0 (points in the margin) | 0 | 1 (0) | exact | ok |

Notes:

- The scan generator classifies a point as a sticker when it lies in a sticker's *vertical*
  cylinder above its disc (5 mm up still counts); a marker block whose stickers sit under the
  part's overhang therefore turned body points into table points in a first version of
  `cut_join_shell`. The block now stands 5.8 mm outside the body's footprint, which keeps the
  labels exact. This is a scene-design rule, not a driver change.
- A scanned speckle that dips into the cut band is usually a *resting* piece (its foot has more
  than 20 points below `margin + 1 mm`), so the resting rule keeps it out before the band rule
  is reached. The band rule's non-resting corner case (a particle whose close approach dips below
  the band with too few points to rest) is covered by the fusion unit tests
  (`after_a_cut_upper_fragments_join_across_sparse_gaps_while_clutter_stays_out`,
  `floating_clutter_over_a_low_part_uses_the_tight_gap`); a scanned catalogue scene cannot make
  it deterministically. The scenes do make the join itself visible: a change to `join_gap_mm`,
  the band, or the resting/blocker rules moves `cut_join_shell`'s part-kept/pieces numbers at
  once (its fragments are joined *only* through the wide gap, 5.2 mm), and a change that takes
  resting clutter with the part moves `cut_join_table`'s table/pieces numbers.

## 2. Alignment direction check

### 2.1 Catalogue scenes

- **`align_rim_trimmed`** — `shell_two_pass` with the outside pass cut down to its rim band
  (z 0.8..9 mm, i.e. what cleaning leaves of the rim) and the inside pass keeping the whole
  inside plus that band; a notch in the +X outside wall near the rim breaks the half-turn
  symmetry. Measured (`e7508d4`): the unseeded reverse search is lost (agreement 89° / 67 mm),
  the best pose is Good, and a rival at 180° / 112 mm scores 0.81 of it — so the seeded reverse
  ICP is refused by the rival guard and Align All leaves the inside pass unplaced. Pinned as
  `align_refuse` (the check must not present such a pose as a placement).
- **`align_no_overlap`** — the control where no pose is right: the outside near the rim on the
  +X side and the inside of the opposite half, which share no surface. Align All rejects the
  pair (`Inconsistent`, `Unconfirmed`) and leaves the second pass unplaced (`align_refuse`).

A scanned *catalogue* scene that fails the unseeded reverse search while the correct pose is
unique and confirmed could not be built deterministically: the rim band is either wide enough
for the reverse search to succeed (both directions agree) or so narrow that a half-turn rival
appears or the reverse fit slides more than 10 mm (measured: 9 mm band → slide 11.4 mm; 20 mm
band → rival 0.70; 9 mm band with a 3 mm boss → the rival wins and the graph places the pass
180° off, flagged ambiguous). The scenes above pin those two refusal paths; the reverse-ICP
*confirmation* is covered by the built-in pair and the real scans below.

### 2.2 `synth_align_consistency` (`crates/scancraft-synth/examples/synth_align_consistency.rs`)

Runs `scancraft_align::align_all` (the app's Align All, first pass as the reference) on every
scene with two or more passes as imported (marker lists and the import isolation), plus the align
crate's own synthetic rim pair (`scancraft_align::synthetic`, the scene of
`graph::tests::a_rim_only_overlap_is_placed_when_only_one_unseeded_search_finds_the_pose`).
Per pair it writes the state, verdict, consistency kind, unseeded agreement, seeded reverse check
and rival; per pass whether it was placed, the rotation error and the largest displacement over
its points. The pose error is judged against `reference <- pass` (`eval::reference_relative`), the
frame `align_all` returns, not against `pass_to_part` directly. Scenes tagged `align_place` /
`align_refuse` / `align_unconfirmed` have their expectation checked
(`eval::alignment_problems`) and the result in `results.json`. `align_refuse` fails only a wrong
pose presented as a placement: an unflagged placement away from the truth (≥ 2° / 3 mm); not
placed, a correct placement, and a wrong pose the app flags ambiguous all pass (see the review
fix in §4, finding 1):

| entry | must be | measured (`e7508d4`) |
| --- | --- | --- |
| `shell_rim_pair` (built-in) | placed, `ReverseIcp`, ≤ 0.5°/0.5 mm | **`ReverseIcp`**, agreement 180° / 107 mm (the unseeded reverse is lost), reverse check 0.029° / 0.029 mm, placed 0.017° / 0.052 mm |
| `align_no_overlap` | refused | not placed (`Inconsistent`, `Unconfirmed`) |
| `align_rim_trimmed` | refused | not placed (rival at 180°) |

`tools/eval/run.sh` runs the tool on the `align_` scenes (a few seconds) whatever the run's
filter, so `--quick` always measures it; `summary.json` gets `align_consistency` (per scene and
pair, plus the tool's verdict counts), and the Plane Cut section now carries every margin
(`margins.<0.3|0.5|1>.{part_kept,table_kept,clutter_pieces,...}`) instead of only 0.5 mm.

### 2.3 Real scans (`crates/scancraft-align/tests/real_data_trim.rs`)

Reproduces case 3c of `docs/reports/2026-12-01-align-investigation.md` on `revo-shell-v1`: S1's
rim is trimmed by Plane Cut at the grid (lowest point of all three scans + 0.5 mm) and Isolate
Object, then Align All runs in the app's failing order S2 (reference), S3, S1. It asserts every
scan is placed, the S3 <-> S1 edge is `Consistency::ReverseIcp`, S1 is within 1.5° / 3 mm of the
verified transform and S1 <-> S3 within 0.5° / 2 mm of Revo's shared markers (the 1.2 mm limit
of `real_data.rs` is not reachable for this rim-only pair: the verified transform alone is
1.05–1.15° / 2–2.5 mm off that fit, see the align-consistency report). Ignored without
`SCANCRAFT_ALIGN_DATA`.

Measured on this worker (`e7508d4`, `SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt`),
**1 passed, 0 failed** (75 s): the trim removes 880 points (292 742 → 291 861 after Isolate);
`S2 -> S3` is `BothDirections` (0.34° / 0.54 mm), `S2 -> S1` rejected `Poor`, and `S3 -> S1`
accepted as **`ReverseIcp`** with unseeded agreement 4.02° / 14.20 mm and a seeded reverse check
of 0.34° / 2.07 mm; S1 lands 0.783° / 2.434 mm from the verified transform and S1 ↔ S3 0.342° /
1.736 mm from the marker fit. The numbers match `docs/reports/2026-12-02-align-consistency.md`
§2 to the last digit.

## 3. Before / after (`tools/eval/run.sh --full --real`)

Two runs, each with its own `CARGO_TARGET_DIR` (`$HOME/target` for the base, `$HOME/target-tip`
for the tip), folders outside the repository. The base run used a folder of symlinks to the 34
scene folders the base catalogue knows (`$HOME/synth-base`; those scenes were generated before
the change and their code is untouched, so the data is the base's), so it has no entry for the
new scenes; the tip ran on `$HOME/synth` (38 scenes).

| run | commit | folder | wall | scenes | Plane Cut passes | checked passes | isolation passes |
| --- | --- | --- | --- | --- | --- | --- | --- |
| base `dev` | `4ec82c9` | `$HOME/eval/base` | 888 s | 34 | 47 | 16 of 16 | 43 |
| tip | `c9ff95f` | `$HOME/eval/tip2` | 693 s | 38 | 53 | 18 of 18 | 49 |

```
tools/eval/compare.py $HOME/eval/base $HOME/eval/tip2
→ 1967 of 4422 compared numbers differ
```

**1 963 rows are keys that only exist in the tip run**: the 4 new scenes, the per-margin Plane
Cut values of every pass (53 passes x 3 margins) and the whole `align_consistency` section.
The other 4 rows were aggregates over the scene set, not per-scene numbers (finding 6's fix
removes two of them, see below):

- `plane_cut.verdict.ok` / `plane_cut.verdict.all`: 16 → 18, the two new scenes are checked
  passes now;
- `isolation.lowest.pass` / `isolation.lowest.share`: the lowest part-only kept share over all
  passes was `align_no_overlap` (30.6 %, a partial outside band) where it was 100 %. Review fix
  (run 2, §4 finding 6) leaves the `align_*` scenes out of that aggregate: re-running
  `synth_isolation` on the tip's folder with the fixed tool gives every per-pass row identical to
  the tip run's and `100.0 % (dome_bare_table pass 1)`, the base's value. **The corrected
  comparison is 1 965 of 4 422: 1 963 keys only in the tip and the 2 Plane Cut verdict counts.**

**Every existing per-scene, per-pass and real-scan number is identical** (Plane Cut kept/table/
pieces/fit at every margin, isolation per pass, the real Make Solid: genus 10, wall 3.018 mm).
The scenes and the tools only add measurements.

Note (a trap for later chain jobs): the first tip run was made with the shared
`CARGO_TARGET_DIR=$HOME/target` right after the base run. Cargo considered the tip's own example
units fresh (their fingerprints were from before the base build), so it did not relink
`target/release/examples/synth_*` and the run executed the *base* binaries — the Plane Cut
verdict said 16 of 16, exactly the base's list. The run above was redone into its own target dir
and says 18 of 18. Two worktrees of the same repository must not share a `CARGO_TARGET_DIR` for
runs that are compared (the base run itself was fine: its sources differ, so everything it needs
was rebuilt).

## 4. Review fixes (run 2)

An independent read-only review of `4ec82c9..b34d92c` raised 7 findings. Each was checked
against the code; all held and all are fixed, in three code/tooling commits plus the report
updates, on top of the same branch.

| # | severity | verdict | what changed |
| --- | --- | --- | --- |
| 1 | medium | fixed | `align_refuse` was inverted: it failed a placement within 2°/3 mm of the truth and passed an unflagged 180° one. The rule is now `eval::alignment_problems` (fails only a wrong pose presented as a placement), with a unit test. |
| 2 | low | fixed | `align_rim_trimmed`'s comment and description claimed the confirmation case; they now say it pins a refusal and name the built-in rim pair and the real scans. |
| 3 | low | fixed | Pose error compared `align_all`'s `reference <- pass` with `pass_to_part`; it now uses `eval::reference_relative` (first pass's own pose taken out), with a unit test. The `align_place` rule is no longer a dead branch: the built-in rim pair checks its placed case with it and a test covers it. |
| 4 | low-medium | fixed | `run.sh --real-align` builds and runs `real_data_trim` with the four `real_data` tests; `tools/eval/README.md` and `testdata/README.md` describe it, the alignment tool and the new `summary.json` keys. |
| 5 | low | fixed | `run.sh` compares `synth_scenes --list` with the scene folder and generates every missing scene; `synth_align_consistency` exits 2 when its filter matches no scene. |
| 6 | low | fixed | `synth_isolation` leaves the deliberately partial `align_*` scenes out of the "Lowest part-only kept share" aggregate (per-pass rows unchanged); the value is the base's 100 % again. |
| 7 | low | verified | With the seeded reverse ICP disabled (`RobustConfig::symmetry = false`, temporary, not committed), `real_data_trim` fails at "unplaced: [S1]": S3 -> S1 is `Rejected(Inconsistent)`, `Unconfirmed`, agreement 4.017° / 14.196 mm, while S2 -> S3 is still `BothDirections`. Restored, it passes. |

Details:

1. The `align_place` branch of the old check handled "every pass within 0.5°/0.5 mm and not
   ambiguous"; the `align_refuse` branch then flagged `r < 2° && d < 3 mm`, i.e. it failed the
   *correct* placements and passed a wrong pose 180° away without the doubt flag. The measured
   scenes refused, so nothing failed. `eval::alignment_problems(AlignExpectation, &[PassPlacement])`
   now implements all three tags with the documented rule; the test
   `align_refusal_fails_only_a_wrong_pose_presented_as_a_placement` pins: an unflagged wrong pose
   fails, the same pose flagged ambiguous passes, not placed passes, a correct placement passes,
   an unplaced reference fails, and the `align_place` / `align_unconfirmed` rules. Re-running
   `synth_align_consistency` on `$HOME/synth` gives the same 3 of 3 tagged verdicts and the same
   measured numbers as before the fix.
2. `align_rim_trimmed`'s description (which is written into `truth.json` when the scene is
   generated) now says Align All must refuse to place the inside pass or at most place it as a
   flagged guess, and that the confirmation case is `shell_rim_pair` and the real scans.
3. `reference_relative(&[pass_to_part])` returns `reference <- pass` with the first pass as the
   identity; the test `reference_relative_truth_takes_the_first_passs_pose_out` checks a
   non-identity first pass (`a^-1 ∘ (a ∘ b) = b`). No catalogue multi-pass scene had a non-identity
   first pass, so no measured number moves; the fix is for future scenes.
4. The exact command `cargo test -p scancraft-align --release --test real_data --test
   real_data_trim -- --ignored --nocapture --test-threads=1` was run: `real_data` 4 passed
   (405.8 s), `real_data_trim` 1 passed (76.4 s), exit 0. `run.sh` now also builds both test
   binaries under `--real-align`. An end-to-end `tools/eval/run.sh --out $HOME/eval/run2
   --quick --real-align --jobs 4` then passed (exit 0, 895 s; `CARGO_TARGET_DIR=$HOME/target-tip`,
   `SCANCRAFT_TESTDATA=$HOME/testdata`): 10 scenes, 25 Plane Cut passes (all three margins in
   `summary.json`), 3 alignment scenes (3 of 3), 21 isolation passes, Make Solid genus 10, and
   `real_data` 4 + `real_data_trim` 1 both ok in `real_align.txt`.
5. Checked on this sandbox: `synth_scenes --list` against `$HOME/synth` names no missing scene;
   against a stub folder with an `index.json` and one scene it names the 38 the catalogue has and
   the folder lacks. The guard was run on an empty folder (`exit=2`, the stale-folder message).
6. Re-running `synth_isolation` on all scenes with the fixed tool gives every per-pass row
   identical to the tip run's and `100.0 % (dome_bare_table pass 1)`, the base's value. This
   removes the two `isolation.lowest.*` rows from §3's comparison (1 967 -> 1 965 differing).
7. The temporary edit set `Options { graph: GraphConfig { robust: RobustConfig { symmetry: false,
   .. }, .. }, .. }` in `real_data_trim.rs`; the file was restored before committing (git status
   clean). This is the cheap "fails for the stated reason" check the review asked for.

Tests: `cargo test --release -p scancraft-synth --lib` — 34 passed, 0 failed, 2 ignored (the two
new tests are among the 34); the rebuilt `synth_align_consistency` (3 of 3) and `synth_isolation`;
and the ignored real-data runs above. The full workspace run (`cargo test --release --workspace
-j6`) passed: **898 passed, 0 failed, 23 ignored** (run 1: 896; the two new tests are included),
exit 0, no compiler warnings.

## How to rerun

```bash
cargo run --release -p scancraft-synth --example synth_plane_cut -- $HOME/synth $HOME/out/cut
cargo run --release -p scancraft-synth --example synth_scenes -- $HOME/synth cut_join,align_
cargo run --release -p scancraft-synth --example synth_align_consistency -- $HOME/synth $HOME/out/align align_
SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt \
  cargo test -p scancraft-align --release --test real_data_trim -- --ignored --nocapture
tools/eval/run.sh --out $HOME/eval/tip --full --real
tools/eval/compare.py $HOME/eval/base $HOME/eval/tip
# --real-align adds the four real_data tests and real_data_trim; run.sh also generates
# any catalogue scene the $HOME/synth folder lacks (review fix, §4 finding 5).
```
