# Object isolation after Plane Cut (`agent/table-isolate`)

Branch `agent/table-isolate` (from `origin/agent/table-tilt` at `7df0eca`), 2026-12-01. Scope: `crates/scancraft-fusion/src/segment.rs`, `crates/scancraft-synth/examples/synth_plane_cut.rs`, and this report.

## 1. Root cause (`crates/scancraft-fusion/src/segment.rs`)

After Plane Cut removes S2's tilted table (`489 573` points at `0.5 mm` margin, leaving `193 955` points), `segment_on_table` links pieces at `cut_link_mm = 1.5 mm` (`723` pieces):

- Main piece `p0`: `145 794` points (`h = 3.33..91.36 mm`).
- Upper shell wall pieces (all `resting == false`, zero foot points below `1.5 mm`): `p1` (`18 545` pts, `h = 29.9..108.5 mm`, `10.0 mm` from `p0`, `3.01 mm` from `p3`, `1.85 mm` from `p2`, `1.52 mm` from `p5`), `p2` (`8 099` pts, `h = 40.2..103.5 mm`), `p3` (`6 583` pts, `h = 47.7..89.1 mm`, `3.78 mm` from `p7`), `p4` (`2 751` pts, `h = 71.9..105.8 mm`, `5.14 mm` from `p2`, `2.30 mm` from `p12`), `p5` (`875` pts), `p7` (`370` pts, `4.14 mm` from `p0`), `p8` (`282` pts, `3.04 mm` from `p0`), and `p12` (`170` pts, `h = 104.7..113.0 mm`).

Those upper pieces belong to the same thin shell and chain transitively across `1.5–5.14 mm` gaps well above the cut plane, whereas `choose_on_table` previously ran only a single non-transitive pass at `cut_join_gap_mm` (`2.0 mm`), dropping ~38.7k object points (`145 927` of `184 632` = `79.0 %`).

## 2. Changes

- **`crates/scancraft-fusion/src/segment.rs` (`choose_on_table`, `ProximityGrid`)**:
  - Replaced the single-hop non-resting fragment join in `choose_on_table` with an iterative BFS join from `chosen`.
  - Kept the tight `near_gap = cfg.cut_join_gap_mm` (`2.0 mm`) for fragments near the cut (`lowest_of[c] < table.margin_mm + RESTING_MM`) so near-cut table speckles stay excluded, and used `far_gap = cfg.join_gap_mm.max(near_gap)` (`6.0 mm`) above that band so transitive upper shell fragments rejoin across sparse scan gaps.
  - Added a resting-clutter proximity guard: non-resting fragments join at distance `d_chosen <= g` only if no point of the fragment lies within `d_chosen` of any unchosen `resting` piece (`other_resting`), preventing non-resting splinters of a nearby marker/clutter block from attaching to the object (caught by `box_edges pass 2` before this guard).
  - Replaced repeated brute-force scans in `choose_on_table` with a two-level voxel `ProximityGrid` (`new`, `has_within`, `nearest_dist_within`, `search_within` with finite/range guards).
  - Added unit test `segment::tests::after_a_cut_upper_fragments_join_across_sparse_gaps_while_clutter_stays_out` (failed before the fix with `upper fragments joined: 0`; passes after the fix), covering upper shell chaining (`4.0 -> 3.5 -> 5.2 mm`), a resting marker block (`1.95 mm`), marker splinters (`1.75 mm` from marker vs `3.0 mm` from object), a near-cut speckle (`3.0 mm` at `z = 0.7 mm`), a `10 mm` detached ghost, and negative-seed blocking.
- **`crates/scancraft-synth/examples/synth_plane_cut.rs` (`real_scan`)**:
  - Printed `, {extra} beyond Before A` (`after.kept - both`) on `--real` output alongside the overlap with `Before A`'s object set.

## 3. Verification

All commands ran in `E:\Claude\wt\table-isolate` with `CARGO_TARGET_DIR=E:\Claude\build-table-isolate` through `E:\Claude\lowprio.cmd`:

### Unit tests (`cargo test --release -p scancraft-fusion -p scancraft-synth`)

- `scancraft-fusion`: **46 passed, 0 failed** (including `after_a_cut_upper_fragments_join_across_sparse_gaps_while_clutter_stays_out`).
- `scancraft-synth`: **31 passed, 0 failed, 2 ignored** (pre-existing ignored `known_failure_strays_are_dropped` and `synth_catalogue` tests).
- Zero compiler warnings in the touched crates.

### Synthetic Plane Cut (`cargo run --release -p scancraft-synth --example synth_plane_cut -- E:\Claude\testdata\synthetic <out>`)

- Before (`origin/agent/table-tilt`, `7df0eca`): **16 of 16 passes pass**.
- After final edit: **16 of 16 passes pass**.
- JSON comparison of `results.json` across all `41` synthetic passes and all three margins (`0.3`, `0.5`, `1.0` mm): **0 passes with lower `part_kept`**, **0 passes with higher `table_kept`**, **0 passes with higher `clutter_pieces`**, and **60 `(pass, margin)` entries improved** (across 20 passes). On `box_edges pass 2`, `table_kept = 0` and `clutter_pieces = 0` at `0.3`, `0.5`, and `1.0` mm.

### Real Revo scans (`cargo run --release -p scancraft-synth --example synth_plane_cut -- --real E:\Claude\testdata\revo-shell-v1\S1\raw_preview.ply E:\Claude\testdata\revo-shell-v1\S2\raw_preview.ply E:\Claude\testdata\revo-shell-v1\S3\raw_preview.ply`)

| Scan | Before (`origin/agent/table-tilt`) | After final edit |
| --- | --- | --- |
| **S1** (`292 742` pts, outside, `Before A = 292 742`) | `grid (no table): deletes 880`; After `291 856` (`99.7 %`) | `grid (no table): deletes 880`; After `291 857` (`291 857` of `Before A` = `99.7 %`, `0` beyond `Before A`) |
| **S2** (`683 528` pts, inside, `Before A = 184 632`) | `Table ... deletes 489573`; After `145 927` (`margin 11.42`, `79.0 %`) | `Table ... deletes 489573`; After `185 472` (`margin inf`, `184 625` of `Before A` = `100.0 %`, `847` beyond `Before A`) |
| **S3** (`642 638` pts, inside, `Before A = 335 321`) | `Table ... deletes 264314`; After `333 953` (`margin 14.11`, `99.6 %`) | `Table ... deletes 335 152` (`margin 14.11`, `335 140` of `Before A` = `99.9 %`, `12` beyond `Before A`) |

## 4. Open notes

- On S2, the `847` points kept beyond `Before A` (`segment_object`) come from disconnected upper-shell patches on the object itself within `join_gap_mm = 6.0 mm` (zero table or resting clutter points).
- Not run through the GUI app (`apps/scancraft` untouched per scope rules).
