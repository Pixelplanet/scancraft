# Review fixes for the Plane Cut isolation join (`agent/j-20261201-213907-fcec`)

Branch `agent/j-20261201-213907-fcec`, based on `agent/table-isolate` (`0290e05`, report
`docs/reports/2026-12-01-table-isolate.md`). Scope: `crates/scancraft-fusion/src/segment.rs`
(+ tests), `crates/scancraft-synth/examples/synth_plane_cut.rs`, this report.

Commits:

- `5245407` fusion: gate Plane Cut fragment joins on where the pieces meet
- `4d22dc1` synth: print Plane Cut and isolation times in `synth_plane_cut --real`

## What the review found and what changed

### 1 (MEDIUM) The far join gap was chosen per fragment from its lowest point

`choose_on_table` picked `cut_join_gap_mm` (2 mm) or `join_gap_mm` (6 mm) from
`lowest_of[c] < margin + RESTING_MM`, then applied that one gap to the whole fragment. Any
fragment whose lowest point was not below the band got 6 mm everywhere, including right beside
the object's foot, so table residue, a cable, a curled edge or floating clutter could attach.

Now the gap is decided at the link, not at the fragment:

- a link within `cut_join_gap_mm` always joins (as before);
- a link within `join_gap_mm` joins only when **both** the fragment point and its nearest chosen
  point stand above the cut band (`margin + RESTING_MM`);
- if any part of the fragment that comes within `join_gap_mm` of the chosen points is at or
  below the band (`reaches_down`), the fragment never gets the wide gap, however high the rest
  of it stands. A high fragment point whose nearest chosen point is down at the object's foot
  gets no wide link either, since that pair does not count as an above-band pair.

This is the review's "near unless both points are above `margin + band`, or accept a far link
only when the closest pair is above the band", with the extra `reaches_down` guard so a
fragment that touches the band beside the object's foot cannot sneak in through its upper part.

Test: `segment::tests::after_a_cut_upper_fragments_join_across_sparse_gaps_while_clutter_stays_out`
now also plants a 3 mm tall speckle 5 mm from the box's +X wall with its lowest point 0.2 mm
below the cut band, so `reaches_down` and not a float comparison keeps it out. The upper shell
chain still joins.

`segment::tests::floating_clutter_over_a_low_part_uses_the_tight_gap` is the discriminating
case: a 60 x 60 x 1.4 mm plate on the table (its top below the band, like a marker block's foam)
with a speckle floating 3 mm above its rim. On `0290e05` the speckle joins the plate; now it
stays out because the chosen side of the closest pair is below the band.
**This test fails on `0290e05` (`the speckle stays out: left 1.0`) and passes now.**

### 2 (LOW) The resting-clutter guard saw only resting unchosen pieces

- Negative-seed pieces now feed the guard too, unconditionally: pieces next to a user-marked
  "not this" piece no longer attach to the object.
- A resting piece is a blocker only when it is a real object: at least `min_object_points`
  (200) and not a flat sheet lying at the cut (thin in the `plane_like` sense *and* lying flat
  there), so a 25-point table remnant or a larger sheet of table residue between the object and
  a fragment no longer blocks the fragment. A thin piece standing on the table (the edge of a
  plate, a bracket) is a real object and still guards (second-review fix; see below).

Tests:
- `segment::tests::a_negative_seed_piece_guards_fragments_near_it`: fails on `0290e05`
  (`the fragment next to it stays out too: left 1.0`).
- `segment::tests::a_tiny_table_remnant_does_not_block_a_fragment`: fails on `0290e05`
  (`the fragment joins: 0`).

### 3 (LOW) `nearest_dist_within` cost during the BFS

- The BFS now keeps one `ProximityGrid` over the chosen points and `insert`s each new frontier
  round into it instead of rebuilding the grid every round.
- `search_within` skips a cell whose centre is farther from the query point than
  `best distance + cell half-diagonal`, so it no longer visits every cell in the 7^3
  neighbourhood once a close point is known.
- The voxel maps/sets use a small FNV-1a `BuildHasher` instead of SipHash.
- `nearest_within` also returns the index of the closest point (needed for the band check).

Measured on S2 (`synth_plane_cut --real`, 683 528 points, 0.5 mm):
`0290e05` **0.60 s cut + 0.20 s isolate**, this branch **0.59 s cut + 0.19 s isolate** — no
measurable change. The BFS is not the dominant cost of isolation on this data, so the change is
kept for larger frontier sets but does not show up here.

## Verification

All runs on this worker (6 CPUs, `CARGO_TARGET_DIR=$HOME`).

### Unit tests

```
cargo test --release -p scancraft-fusion -p scancraft-synth
```

- `scancraft-fusion`: **49 passed, 0 failed** (was 46 before the three new tests).
- `scancraft-synth`: **31 passed, 0 failed, 2 ignored** (the two pre-existing ignored tests).
- No compiler warnings in either crate (`cargo build --release -p scancraft-fusion
  -p scancraft-synth --examples`).
- The three new tests were also run against the base commit in a separate worktree: all three
  fail there for the reasons quoted above.
- `cargo test --release --workspace --no-fail-fast`: **779 passed, 0 failed, 22 ignored**.
  (The first attempt with `-j6` died in the `scancraft-splat` `train_gpu` build, `sccache`
  terminated by signal 9 on the heavy thin-LTO link; rerunning with `-j2` built and passed.)

### Synthetic Plane Cut (`synth_plane_cut` on the generated scenes, 34 scenes)

`tools/eval/run.sh` was not used for this comparison; the scenes were generated with
`synth_scenes $HOME/synth` and the tool run directly:

```
cargo run --release -p scancraft-synth --example synth_plane_cut -- $HOME/synth <out>
```

Comparison of `results.json` over **47 passes x 3 margins (0.3 / 0.5 / 1.0 mm) = 141 rows**,
`0290e05` vs this branch:

- **0 rows with lower `part_kept`**
- **0 rows with higher `table_kept`**
- **0 rows with higher `clutter_pieces`**
- **0 rows changed at all** (same `part_kept`, `table_kept`, `clutter_pieces`, `choice`, `source`)
- the tool's own verdict: **16 of 16 checked passes pass** on both.

(A first version of the rule used the single closest pair of the whole fragment; it lost 4 part
points on `cup_rim_partial` pass 1 at 0.3 / 0.5 mm. The per-pair formulation above keeps them:
`0 lost part points` on that pass, checked with a temporary per-point dump.)

### Whole evaluation (`tools/eval/run.sh --full --real`)

Base `0290e05` and this branch `039bcce`, both `--full --real --jobs auto`, run folders outside
the repository:

```
tools/eval/compare.py $HOME/eval/base-full $HOME/eval/new-full
```

**No compared number differs** (2459 numbers compared; only timing/memory values are left out).
The base run reports `dirty=true` only because a temporary debug example was untracked in that
worktree; the built code was `0290e05`.

### Real Revo scans (`--real`, published set `revo-shell-v1`)

| Scan | `0290e05` | this branch |
| --- | --- | --- |
| S1 | 291 857 kept, 99.7 % of Before A, 0 beyond | **identical** |
| S2 | 185 472 kept, 184 625 of Before A (100.0 %), 847 beyond | **identical** (margin inf) |
| S3 | 335 152 kept, 335 140 of Before A (99.9 %), 12 beyond | **identical** (margin 14.11) |

S2 is still at 100.0 % of its object (limit 99.9 %), S3 at 99.9 % (limit 99.6 %).

## Assumptions and open points

- "Above the band" is strict (`> margin + RESTING_MM`); a point exactly on the band counts as
  reaching down, which is what keeps the reviewer's `z = 1.5` speckle out.
- The speckle added to the existing test now sits 0.2 mm below the band (second-review fix), so
  the assertion no longer depends on 1-ulp rounding; it is still kept out on `0290e05` (the base
  code's `<` holds), so it is not itself a regression test. The low-part and guard tests are.
- The band is a hard 1.0 mm threshold: a fragment whose lowest point is only 0.1 mm above
  `margin + RESTING_MM`, 5 mm from the object's foot, still gets the wide gap. Accepted; the
  alternative (a sloped distance test) needs a real-data case to tune against.
- A small fragment that stays entirely above the band and within `join_gap_mm` of an above-band
  chosen point still joins (pinned by
  `a_speckle_clearly_above_the_band_still_joins_across_the_wide_gap`); see the floating-clutter
  point above.
- A thin flat object lying at the cut (a gasket, a sheet) does not guard fragments, because it
  cannot be told from table residue by shape alone; a thin standing object and every non-thin
  resting object do.
- Floating clutter that stays entirely above the band and within `join_gap_mm` of a chosen
  point that is also above the band still joins (e.g. a marker block standing on foam beside a
  tall wall). Neither the per-pair rule the review proposed nor this one can tell it from the
  shell without shape/size evidence; it remains open.
- Not run through the GUI app (`apps/scancraft` untouched); isolation is used by the app through
  the same `segment_on_table` call.

## Review fixes (second review)

A read-only review of `0290e05..6528f66` found three low-severity items. Verdicts:

### 1. LOW, the Clutter 4 test did not test what it claims — fixed

The speckle's lowest point sat at `band ± 1e-6`, so whether `reaches_down` fired depended on
1-ulp rounding, and the report's "does not depend on float rounding" was wrong. It is now placed
0.2 mm below the band (`band_above_anchor - 0.2`), so the reach-down path is what keeps it out.
The above-band case the review asked for is a separate, clearly-above-the-band test that is
expected to join (`a_speckle_clearly_above_the_band_still_joins_across_the_wide_gap`), pinning
the known limit instead of hiding it. The sentence about float rounding is gone. The reviewer's
related point (a fragment 0.1 mm above the band still gets the wide gap) is documented above.

### 2. LOW, thin resting pieces no longer guarded — fixed (rule refined), test added

Checked against the code: true. The `!is_thin` exclusion dropped *every* thin resting piece,
including a thin plate standing on the table, which is a real object. The exclusion is now only
for a thin piece that also *lies flat* at the cut (`thin(c) && lying(c)`, the same `lying` rule
`plane_like` uses), i.e. a sheet indistinguishable from table residue. A thin standing plate
guards again.

Test: `a_flat_table_sheet_at_the_cut_does_not_guard_but_a_thin_standing_plate_does`. With the
run-1 rule it fails (`the fragment next to the thin standing plate stays out: left 1.0`); with
the refined rule both halves hold. A flat thin piece lying at the cut still does not guard — it
cannot be told from table residue without more evidence; noted above.

### 3. LOW, the 27-cell coarse expansion ran per point — fixed

Checked against the code: true. `ProximityGrid` now keeps a `raw` `VoxelSet`; the 27 coarse
neighbours are expanded once per distinct coarse cell instead of once per point. The coarse set
is identical, so behaviour is unchanged; only the hash work drops (dozens of points per cell on a
surface scan).

Also updated the stale doc comments on `join_gap_mm` / `cut_join_gap_mm` (they still described
the old "above the cut" rule).

### Verification after the second review

- `cargo test --release -p scancraft-fusion`: **51 passed, 0 failed** (49 + 2 new tests).
- `cargo test --release -p scancraft-synth`: **31 passed, 0 failed, 2 ignored**.
- `synth_plane_cut` on the 34 generated scenes (47 passes x 3 margins = 141 rows, field-by-field
  `results.json` compare, timings excluded): **0 differences** against both `base-plane-cut`
  (`0290e05`) and `new-plane-cut` (run 1's branch); 16 of 16 checked passes pass.
- `synth_plane_cut --real` on S1/S2/S3: identical to run 1 — S1 291 857 (99.7 %), S2 185 472
  (184 625 of 184 632, 847 beyond, margin inf), S3 335 152 (335 140, 12 beyond).
- `cargo build --release -p scancraft-fusion --examples`: no warnings.

## How to rerun

```bash
cargo test --release -p scancraft-fusion -p scancraft-synth
tools/eval/run.sh --out "$HOME/eval/mine" --full --real --jobs auto
tools/eval/compare.py "$HOME/eval/base-full" "$HOME/eval/mine"
```

For only the Plane Cut numbers (47 passes x 3 margins), the scenes are generated once with
`cargo run --release -p scancraft-synth --example synth_scenes -- $HOME/synth` and the tool run
directly: `cargo run --release -p scancraft-synth --example synth_plane_cut -- $HOME/synth
<out>`; its `results.json` compares field by field. The real scans need
`bash tools/testdata/fetch.sh --dest $HOME/testdata` once, then
`cargo run --release -p scancraft-synth --example synth_plane_cut -- --real
$HOME/testdata/revo-shell-v1/S{1,2,3}/raw_preview.ply`.

`--real` now prints the cut and isolation seconds per scan (`4d22dc1`).
