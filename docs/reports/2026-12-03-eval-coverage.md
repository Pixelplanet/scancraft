# Evaluation coverage for the Plane Cut fragment join and the reverse-ICP alignment check

Branch `agent/j-20261202-183114-96d2` (from `dev` `4ec82c9`), 2026-12-03. Follows the open points of
`docs/reports/2026-12-02-integration.md`: the evaluation had no input that exercises Plane Cut's
fragment join after the cut (`scancraft-fusion::segment_on_table`, the per-pair gap rule of
`docs/reports/2026-12-02-table-isolate-fix.md`) or Align All's seeded reverse-ICP confirmation
(`docs/reports/2026-12-02-align-consistency.md`, cases 3c/5a).

No library behaviour changed: scenes, an evaluation tool, `tools/eval`, and a new ignored
real-data test only.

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
its points. Scenes tagged `align_place` / `align_refuse` / `align_unconfirmed` have their
expectation checked and the result in `results.json`:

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

## 3. Before / after (`tools/eval/run.sh --full --real`)

Both runs: `--jobs auto`, one after the other into the same `CARGO_TARGET_DIR` (`$HOME/target`);
folders outside the repository. The base run used a folder of symlinks to the 34 scenes the base
catalogue knows (`$HOME/synth-base`), so its run has no entry for the new scenes; the tip ran on
`$HOME/synth` (38 scenes, generated by this branch).

| run | commit | folder | wall | scenes | Plane Cut passes | isolation passes |
| --- | --- | --- | --- | --- | --- | --- |
| base `dev` | `4ec82c9` | `$HOME/eval/base` | 888 s | 34 | 47 | 43 |
| tip | `e7508d4` | `$HOME/eval/tip` | 644 s | 38 | 53 | 49 |

```
tools/eval/compare.py $HOME/eval/base $HOME/eval/tip
→ 1965 of 4422 compared numbers differ
```

Of those 1 965 rows, **1 963 are keys that only exist in the tip run**: the 4 new scenes, the
per-margin Plane Cut values for every pass (53 passes x 3 margins) and the whole
`align_consistency` section. The two that are not:

- `isolation.lowest.pass` / `isolation.lowest.share` — an aggregate over all passes ("the lowest
  part-only kept share"), not a per-scene number: the new `align_no_overlap` pass (30.6 %, a
  partial outside band) is now the lowest where the base's lowest was 100 %. No pass's own
  numbers move.

**Every existing per-scene, per-pass and real-scan number is identical** (ball/dome/cylinder
scenes, Plane Cut kept/table/pieces/fit, isolation per pass, the real Make Solid: genus 10, wall
3.018 mm). So the scenes and the tools only add measurements.

(The first tip summary was written by a version of `summary.py` whose per-margin loop reused the
variable holding the main-margin outcome, so the top-level Plane Cut fields showed the 1.0 mm
margin; it was found by this comparison and fixed before the numbers above — the fixed script
regenerates the same summary from the same run folder.)

## How to rerun

```bash
cargo run --release -p scancraft-synth --example synth_plane_cut -- $HOME/synth $HOME/out/cut
cargo run --release -p scancraft-synth --example synth_scenes -- $HOME/synth cut_join,align_
cargo run --release -p scancraft-synth --example synth_align_consistency -- $HOME/synth $HOME/out/align align_
SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt \
  cargo test -p scancraft-align --release --test real_data_trim -- --ignored --nocapture
tools/eval/run.sh --out $HOME/eval/tip --full --real
tools/eval/compare.py $HOME/eval/base $HOME/eval/tip
```
