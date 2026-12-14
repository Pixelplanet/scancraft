# Turntable laser crop: never cut part surface (R1–R5)

2026-12-14, branch `agent/j-20261214-112507-71fa` on `agent/turntable-track`.
Work confined to `crates/scancraft-pipeline` (`src/turntable.rs`, `tests/turntable_table_markers.rs`)
plus this report.

Owner decision implemented: turntable laser passes must track the object and never lose part
surface to the crop; table/turntable/surroundings points in the result are acceptable (the user
removes them with cleaning tools and AI segmentation). When in doubt the crop keeps more; no
scenery filtering was added.

## Per defect

### R1 [high] — rim limit cut parts longer than the platter at every height

`crates/scancraft-pipeline/src/turntable.rs:210` (`cropped`): the rim region from `rim_limit`
(sticker ring + 30 mm) is now only applied to points at heights at or below the platter top
+ 5 mm (`rim_top`, `turntable.rs:215`, from the first platter marker's height above the region
plane — the same height `rim_limit` fits against). Above that, only the region radius applies.
Below that height the rim still cuts static housing/table beyond the ring.

### R2 [high] — markers on the estimated plane vetoed lowering to the table plane

`turntable.rs:114` (`line_volume`): the `confirmed` veto is removed. Whenever `line_region`
exists it is used (`turntable.rs:120`); markers sitting on a broad horizontal part face that
the stripes took for the support no longer keep that base and cut the part body below it for
the whole pass. On a real raised platter this only admits the rotationally symmetric housing.

### R3 [medium] — fixed frames missed the raised ceiling when corrected/confirmed

`turntable.rs:143`: fixed frames now always get `max(height_mm, max_radius_mm)` unless the
user configured `height_mm`, regardless of a correction or confirmation. Non-fixed frames
keep the estimated height (plus the lowering gap already carried by the correction).

### R4 [medium] — one-sided markers pulled the region centre towards the scanner

`turntable.rs:126-134`: re-centring now requires surrounding evidence — the `rim_limit`
circle-fit centre when the rim fit succeeds (`turntable.rs:127`), otherwise the
`platter_center` centroid only when the markers cover at least 270° around the candidate
centre (`turntable.rs:130`, helper `angular_coverage_deg` at `turntable.rs:409`; points beyond
the centroid cluster's diameter do not vote, matching the existing remote-group rule in
`platter_center`). Otherwise the estimated centre is kept.

### R5 [medium] — inclined-face ceiling below the uphill side of the old cylinder

`turntable.rs:608` (`table_correction`): the new ceiling is
`gap + max(h, h*cos(t) + r_old*sin(t))` with `r_old` captured before the radius projection
(`turntable.rs:600`), instead of `gap + h`. The tilted/wall fallback branch is unchanged.

## New tests (all fail on the base branch, pass after the fix)

Verified by splicing only the new tests onto base `turntable.rs`: **0 passed, 5 failed**
(`left: 115.0 right: 250.0` for R3; centre shifted to `(75.3, 0, 0)` for R4; offset `-50`
instead of `-100` for R2; part point at radius 170 cut for R1; ceiling 130 vs uphill 142.7
for R5 at 10° tilt). With the fixes: all pass.

The mock simulator (`scancraft-driver`, out of scope) cannot place stickers on a part face, a
part beyond the disc rim, or a feature missed by the first frames, so R1–R4 coverage tests
drive the exact crop path (`crop_lines` with a fabricated fixed marker map + identity pose,
and `line_volume`) with synthetic part/housing point sets and assert the kept share:

1. `rim_limit_does_not_cut_part_above_the_platter_top` (`turntable.rs:846`, R1): part surface
   at radius 170 mm (ring 100 mm) above platter top + 5 mm is kept 4/4; housing beyond the
   rim at/below that height is still cut; housing inside the rim is kept.
2. `lowered_table_base_is_not_vetoed_by_markers_on_a_part_face` (`turntable.rs:881`, R2):
   face at z=-50 taken for the support, table stickers at z=-100, moving markers on the face;
   `line_volume(.., false)` returns the lowered base (height 130) and the part body below the
   face (z=-90..-66) is kept 4/4 through `crop_lines`.
3. `fixed_frames_always_get_the_raised_ceiling` (`turntable.rs:912`, R3): with a correction,
   fixed height is 250 (`max_radius_mm`), non-fixed stays 115, a user `height_mm: Some(90)`
   wins; a feature point at height 230 above the lowered base survives a fixed `crop_lines`.
4. `one_sided_markers_do_not_pull_the_centre` (`turntable.rs:941`, R4): a 90° arc of markers
   leaves the centre at the estimated centre and the far side of the part (radius 110) is
   kept 3/3; control case with surrounding markers still re-centres an offset estimate.
5. `inclined_correction_preserves_the_uphill_ceiling` (`turntable.rs:971`, R5): at 10° and
   28° tilt the corrected ceiling equals `gap + max(h, h·cos t + r·sin t)` (142.7 / 158.1 mm),
   not `gap + h` (130 mm).

Updated existing unit test: `parallel_part_face_does_not_hide_the_lower_surface`
(`turntable.rs:775`) asserted `guarded.height_mm == face.height_mm` and the face offset for
both fixed flags; it now asserts the lowered offset for both, the lowered height (130) for
non-fixed, and the raised ceiling (250) for fixed (R2+R3).

## Relaxed scenery assertions (pose/lost limits untouched)

Three `turntable_table_markers` laser tests asserted an off-turntable share of exactly 0.
After R1–R3 the crop admits the back wall beyond the disc (and, on raised platters, admits
points below the disc top plane); all pose errors are unchanged (≤0.39° / ≤2.7 mm, limits
0.8° / 5 mm untouched). Measured breakdowns (helper `off_breakdown`,
`tests/turntable_table_markers.rs:161`: disc side / below disc / on static table / beyond disc):

- Marker Cross Lines continuous: 8.7 % off-disc = `(0, 0, 0, 315)` of 3630 points.
- Marker steps Cross Lines: 7.0 % = `(0, 0, 0, 12)` of 171 points.
- Raised platter (30 mm): 10.7 % = `(0, 0, 0, 399)` of 3713 points; renamed
  `raised_platter_lowers_to_the_table_and_keeps_the_part_whole` (`:358`), plus a part-coverage
  assertion: fused vase-surface points (`vase_points`, `:189`) below z=35: 81 (>40) and
  above: 1772 (>900).

In all three, **zero** points lie on the static table (asserted) — the plane margin still
keeps the table out; the admitted share is the simulator's back wall beyond the disc radius,
inside the region radius and under the raised fixed-frame ceiling. Assertions now:
`on_table == 0` and off-disc share < 15 % (was == 0). The known-top half of the raised-platter
test (user region radius 100 mm) still measures 0.0 % and keeps its exact assertion.
Full-field (non-laser) runs are unaffected (they never used `line_volume`) and keep their
existing bounds.

## Verification

`cargo test --release -p scancraft-pipeline -p scancraft-slam -p scancraft-markers`:

```
markers lib:        73 passed; 0 failed; 1 ignored
pipeline lib:       35 passed; 0 failed; 2 ignored
global_marker_map:   2 passed; 0 failed; 1 ignored
laser_metro_prepared: 2 passed; 0 failed
laser_pose_led:      3 passed; 0 failed
mock_turntable:      4 passed; 0 failed
parallel_frames:     1 passed; 0 failed
turntable_table_markers: 10 passed; 0 failed
slam lib:           66 passed; 0 failed
(doc-test suites: 0 tests)
```

(Only pre-existing warnings in `scancraft-driver-revopoint`, untouched by this change.
`cargo fmt` was tried and reverted: the crate is not fmt-clean on the base branch and the
reformat touched unrelated files; the change keeps the surrounding style.)

## Open / notes

- The admitted back-wall share (7–11 % on the simulator's laser stand-in) is the direct cost
  of R1+R3 under the keep-more policy; on a real scanner the region radius estimated from the
  stripes usually ends before the wall, and remaining surroundings are removed by cleaning/AI
  segmentation per the owner decision. No scenery filtering was added (explicitly out of scope).
- R1's threshold uses the first platter marker's height, the same reference `rim_limit`
  already fits against; if the marker map's first entry were not on the platter top while the
  rest are, `rim_limit` itself already refuses (height spread > 2 mm) so no rim applies.
- `line_volume` now evaluates `rim_limit` and `cropped` evaluates it again (unchanged cost
  pattern: both were already O(markers); the crop already called it per frame).
- App-level tests were not run (scope: pipeline crate + slam + markers per the brief); the
  crop contract (`TurntableRegion`, `crop_lines`, `crop_unplaced_lines`) is unchanged in shape,
  only the volume computation changed.
