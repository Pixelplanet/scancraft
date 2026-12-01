# Plane Cut table finding on tilted scans (`agent/table-tilt`)

Branch `agent/table-tilt` (from `origin/dev` at `e05c58d`), 2026-12-01. Scope: `crates/scancraft-fusion/src/segment.rs` and this report.

## 1. Root cause and changes (`crates/scancraft-fusion/src/segment.rs`)

`apps/scancraft/src/plane_cut.rs` and `scancraft_synth::app_pipeline::plane_cut` call `scancraft_fusion::find_table` with `up_hint = Some(Vec3::Z)`.

On raw scans in the sensor's own frame, a table facing the scanner can have a negative Z normal:

- **S3** (`(-0.2536, -0.8528, -0.4565)`): `|n.z| = 0.457 < cfg.min_up (0.5)`, so `toward_up` was `None`, the footprint-based side check ran, and `find_table` found the table (`0.116 mm` RMS).
- **S2** (`(-0.2471, -0.7772, -0.5787)`): `|n.z| = 0.579 >= cfg.min_up (0.5)`, so `toward_up` forced the normal into `+Z` (into the table, away from the shell). With all object points on the `-normal` side (`above = 0`), `find_table` rejected the plane and Plane Cut fell back to the grid.

Changes in `find_table` (`evaluate_table_candidate`, `validate_oriented_table`, `is_clear_table`, `negate_plane`, `same_plane`):

1. **Footprint side check overrides an opposing `up_hint` only at 5 mm with > 2:1 majority:** When enough points (`max(dense.len() / 100, 50)`) lie beyond `5.0 mm` inside the plane's interior footprint (`covers_inside(..., 3)`) with a `> 2:1` majority (`below_in > 2 * above_in`), that side wins even when `up_hint` points the other way. The `plane_band_mm` (`1.5 mm`) interior retry only runs when `toward_up.is_none()`, so sub-5 mm features (perforated plates, curved faces) never flip a hint-facing plane against `up_hint`. A turntable's desk and side wall sit outside `covers_inside(..., 3)`, so turntables keep their upright normal.
2. **Inconclusive-hint `Lowest` retry:** If `up_hint`'s side fails validation and `5.0 mm` interior voting was inconclusive (`!decided_inside`), the opposite side is checked only for a `TableSource::Lowest` table reaching under a flat plate.
3. **Edge-only rim guard:** `validate_oriented_table` requires above-plane points to either rise beyond `5.0 mm` or include `>= MIN_ABOVE_TABLE` points inside `covers_inside(..., 3)`, preventing a thin open plate's own boundary walls from passing as a table when tilted.
4. **Candidate fallback (`is_clear_table`, `same_plane`):** Keeps the existing `up_hint` preference (`hinted` first unless `free.inliers > 2 * hinted.inliers`). `same_plane` uses `|n1 · n2| > 0.995` and distance `< 2.0 mm` at the sample's centroid. If the preferred candidate is not a table, the second distinct candidate is tried, and when `up_hint` is given and that second candidate has `|n · up| < cfg.min_up` with `TableSource::Table`, `is_clear_table` requires `flat_share >= MIN_FLAT_SHARE`, non-walled boundary (`!walled`), and convex-hull reach (`outside_share >= TABLE_OUTSIDE_SHARE = 0.75`) so a ribbed side face of a part without a table is rejected.

## 2. Verification

All commands ran in `E:\Claude\wt\table-tilt` with `CARGO_TARGET_DIR=E:\Claude\build-table-tilt` through `E:\Claude\lowprio.cmd`:

### Unit tests (`cargo test --release -p scancraft-fusion -p scancraft-synth`)

- `segment::tests::find_table_finds_a_tilted_table_whose_normal_opposes_the_up_hint` (failed on `origin/dev` at `s2 dome: no table`): S2/S3/upside-down tilted `scene()` and `cut_scene(44.0)`, tilted turntable, tilted large plate (`TableSource::Lowest`), tilted table via second-candidate fallback (with explicit assertions on `hinted` floating board selection, `free.inliers <= 2 * hinted.inliers`, and `fit.source == TableSource::Table`), upright table vs larger wall, and tilted no-table boxes/plates.
- Review tests (first 2 failed on pre-review `agent/table-tilt`; `same_plane` direct check fails on `cos > 0.98` and origin-only `d`):
  - `find_table_hint_does_not_flip_on_sub_5mm_points` (perforated plate 4 mm above table: keeps `+Z` and finds `TableSource::Lowest` at `z = 0`).
  - `find_table_fallback_rejects_a_ribbed_side_face_without_a_table` (ribbed walled side face with `|n.z| < 0.5` and `+Z` flange: returns `None`).
  - `find_table_same_plane_keeps_distinct_nearby_tilted_table` (6.3° pair at origin kept distinct; direct `same_plane` check on 6.3° at origin and 2° around `(500, 0, 0)`).
- After final edit: `scancraft-fusion` **45 passed, 0 failed**; `scancraft-synth` **31 passed, 0 failed, 2 ignored** (pre-existing ignored catalogue/known-failure tests). Zero compiler warnings in the touched crate.

### Synthetic Plane Cut (`cargo run --release -p scancraft-synth --example synth_plane_cut -- E:\Claude\testdata\synthetic <out>`)

- Before (`origin/dev`): **16 of 16 passes pass**.
- After final edit: **16 of 16 passes pass**; `Compare-Object` against `origin/dev`'s `results.txt` (all 30 synthetic scenes + 2 shifted variants) showed zero differences (all no-table scenes remain `grid`, all `table`/`lowest` fits unchanged).

### Real Revo scans (`cargo run --release -p scancraft-synth --example synth_plane_cut -- --real E:\Claude\testdata\revo-shell-v1\S1\raw_preview.ply E:\Claude\testdata\revo-shell-v1\S2\raw_preview.ply E:\Claude\testdata\revo-shell-v1\S3\raw_preview.ply`)

| Scan | Before (`origin/dev`) | After final edit |
| --- | --- | --- |
| **S1** (292 742 pts, outside, no table) | `grid (no table): deletes 880`; After `291 856` (99.7 % of Before A) | `grid (no table): deletes 880`; After `291 856` (99.7 % of Before A) |
| **S2** (683 528 pts, inside, tilted table) | `grid (no table): deletes 1`; After `145 927` (margin 8.40, 79.0 % of Before A `184 632`) | `Table normal -0.2471 -0.7772 -0.5787, 448336 inliers, 0.255 mm RMS: deletes 489573`; After `145 927` (margin 11.42, 79.0 % of Before A `184 632`) |
| **S3** (642 638 pts, inside, tilted table) | `Table normal -0.2536 -0.8528 -0.4565, 242232 inliers, 0.116 mm RMS: deletes 264314`; After `333 953` (margin 14.11, 99.6 %) | `Table normal -0.2536 -0.8528 -0.4565, 242232 inliers, 0.116 mm RMS: deletes 264314`; After `333 953` (margin 14.11, 99.6 %) |

## 3. Open notes

- On S2, `Plane Cut` now removes the `489 573` table points (`segment_object` finds `490 119` support points). The subsequent `segment_on_table` isolation keeps `145 927` of `Before A`'s `184 632` points (`79.0 %`) both before (at the grid) and after (on the real table) because `segment_on_table` links pieces at `cut_link_mm = 1.5 mm` / `cut_join_gap_mm = 2.0 mm` rather than `segment_object`'s `6.0 mm`.
- Not run through the GUI app (`apps/scancraft` untouched per scope rules).
