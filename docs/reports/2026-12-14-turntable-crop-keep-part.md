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

## Review (independent re-review of the commit above, addressed 2026-12-14)

The reviewer checked R1–R5 against the base and ran scratch tests; no high findings.
Each finding below was re-checked against the code before fixing.

### Medium 1 — R1/R2 also loosened the unplaced (ICP) path: HELD, fixed

`line_volume(.., false)` and the height-limited rim in `cropped` were shared by
`crop_unplaced_lines`, so a frame without a Fixed marker pose fed ICP a cloud with
the base always lowered and static points above rim+5 admitted — against
`lib.rs`'s "ICP may recover a weak pose from the part, never from the uncropped
scene". Fixed by scoping the keep-more rules to fixed frames:

- `turntable.rs:128` (`line_volume`): the `confirmed` veto (≥3 markers on the
  estimated plane, majority) is restored for `fixed == false`; only fixed frames
  take the table correction unconditionally. This also keeps a tilted
  correction's max radius/height out of the unplaced path when the plane is
  confirmed. R3 was already fixed-only; R4's centre guard applies to both.
- `turntable.rs:239` (`cropped(..., fixed)`): unplaced frames keep the full rim
  at every height (pre-R1 behaviour); the height-limited rim is fixed-only.

Tests: `parallel_part_face_does_not_hide_the_lower_surface` and
`lowered_table_base_is_not_vetoed_by_markers_on_a_part_face` now assert the
unplaced volume keeps the confirmed face plane/height and that
`crop_unplaced_lines` excludes the below-face body (1 of 4 points reaches ICP);
`rim_limit_does_not_cut_part_above_the_platter_top` asserts an unplaced point
past the rim at height 50 is cut while fixed keeps it. All three fail on the
reviewed commit.

### Medium 2 — R1 rim_top trusted the ring to be the platter top: HELD, fixed

Scratch case (6 stickers on a part face at z=50, body at r=100/z=20,30,54) lost
0/3 points at/below ring+5 beyond ring+30. Fixed with a trusted-rim gate,
`rim_is_platter_top` (`turntable.rs:229`): the height-limited rim applies in the
fixed crop only when a table correction exists **and** the ring height above the
corrected base is within [−5, gap+5] mm, where gap is the height of the estimated
support plane above that base — i.e. the ring sits on the plane the correction
lowered from. Otherwise no rim cut at all in the fixed crop (region radius only).
The unplaced path keeps the full rim regardless (Medium 1): it only feeds ICP,
never the fused model.

Residual limit, noted honestly: if the stripes took a part face for the support
*and* a table correction lowered from that face, a ring on that face passes the
gate (indistinguishable from a raised disc by height alone). The gate covers the
reviewer's scratch geometries: no correction, and a correction whose support
plane is the disc top while the ring is a part face above it.

Tests: new `ring_on_a_part_face_does_not_define_the_rim` (`turntable.rs:929`)
keeps 3/3 body points in both geometries (fails 0/3 on the reviewed commit);
the R1 test above now sets up a trusted correction (disc top z=8 lowered to
table z=0) so the rim still cuts housing below platter top + 5.

### Low 3 — integration tests weaker than claimed: HELD, strengthened

- `off_breakdown`'s on-table band widened from ±1.5 mm to −1.5…+4.5 mm about the
  table surface (`tests/turntable_table_markers.rs:161`), past the crop's 3 mm
  plane margin, so just-clearing table clutter counts as on-table.
- New `assert_no_housing` (`:185`) asserted in all three laser scenes:
  `below == 0`, `side <= 2`, `on_table == 0` (measured (0,0,0) in all three);
  off-disc share tightened 15 % → 12 % (measured 7.0 / 8.7 / 10.7 %).
- Vase coverage raised to `> 60 && > 1400` (measured 81 / 1772, ~75 % floor) and
  relabelled in the test as a coverage floor, not a base-branch regression pin.
- R5's unit test is now geometric (Low 5 below): it samples the old cylinder's
  top rim and side wall and asserts `corrected.contains(...)`, keeping the
  formula pin as a secondary assert.

### Low 4 — R4 270° threshold edge: HELD (cheap fix taken)

Four evenly spaced markers give ~270° coverage ± jitter, so a legitimate
surround set could dip under 270° and lose the re-centre (worst with a
configured radius, where `rim_limit` is off). Threshold lowered to 240°
(`turntable.rs:141`). Test: `one_sided_markers_do_not_pull_the_centre` adds a
jittered 4-marker surround (0/95/185/275°, ~265° coverage) that re-centres;
fails on the reviewed commit. The rim-fit path having no coverage check was
confirmed by the reviewer's arc scratch (centre error ≤2.6 mm on 60–120° arcs);
no change there.

### Low 5 — R5 left the ≤15° lateral shift: HELD (cheap fix taken)

`table_correction` only widened the radius above 15° inclination, though the
top rim shifts by h·sin t at any angle (~21 mm at 15°, h=80). The radius
projection now applies at every inclination (`turntable.rs:639`); explicit
(user-configured) radii still keep their footprint. The geometric R5 test
covers 5°/10°/15°/28° — it fails at 5° on the reviewed commit (radius gate)
and passes now. Ceiling formula unchanged (reviewer confirmed it correct).

### Verification of this review round

- Hybrid check: the current test module spliced onto the reviewed commit's
  `turntable.rs` (2102e6f) → 6 turntable tests fail (the three updated
  unplaced/R1 tests, the new part-face ring test, R4 jitter, geometric R5);
  with the fixes all pass. (Scratch worktree removed afterwards.)
- `cargo test --release -p scancraft-pipeline`: lib 36 passed / 2 ignored,
  global_marker_map 2/1, laser_metro_prepared 2, laser_pose_led 3,
  mock_turntable 4, parallel_frames 1, turntable_table_markers 10 (breakdowns
  unchanged: (0,0,0,315) continuous, (0,0,0,12) steps, (0,0,0,399) raised;
  pose errors unchanged ≤0.39°/≤2.7 mm), doc-tests 0. No failures.
