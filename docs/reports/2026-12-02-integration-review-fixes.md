# Review fixes on the three integration fixes (2026-12-02)

Branch `agent/j-20261202-131026-22b6` (the branch of `2026-12-02-integration-fixes.md`). An
independent review of that branch found three problems; all three were checked and fixed. Nothing
merged into `dev`/`main`.

## 1. Plane Cut's table check refused a turntable with a small part (high)

**What the review found.** The kept-side share (`MIN_KEPT_SIDE_SHARE = 15 %`) that fixed the
table-less block also refuses a legitimate board/turntable whose part is small: on the crate's own
turntable scene (`turntable(100, 130, 25, 10)`, a 10 mm tall, R 25 part with the desk and the wall
in view) the kept side holds 14.1 % of the points off the plane, and a 30 mm tall part 14.7 %. That
is the case the brief required to stay ("a board/turntable with something 10 mm tall on it").

**Confirmed.** Replicating the scene generators gives the review's counts exactly (above/below
3 225/19 601 for that turntable, 14.1 %; 2 081/12 317 = 14.5 % for `turntable(60, 90, 10, 30)`),
and the old rule refuses both (`find_table` → `None`, plane starts at the grid).

**Fix.** The kept-side share is gone. The flat "beside it" exception now requires that **at least
25 % of the points below the plane lie outside its footprint** (`MIN_BESIDE_SHARE`, counted on the
stride sample): a support has its surroundings beside it, while the body of the object whose face
this is projects onto that face's own outline. Measured beside shares:

| input | beside | kept side (share off the plane) | old rule | new rule |
| --- | --- | --- | --- | --- |
| turntable R 100, desk, wall; R 25 part, 10 mm tall | 44 % | 14.1 % | **refused** | **table** |
| turntable R 60, desk, wall; R 10 part, 30 mm tall | 46 % | 14.5 % | **refused** | **table** |
| turntable R 100, desk, wall; R 15 part, 30 mm tall | 44 % | 14.7 % | **refused** | **table** |
| turntable R 100, desk, wall; R 25 part, 50 mm tall | 44 % | 32.7 % | table | table |
| plate R 100 on a table (20 mm ring), 40 mm box, h 25 | 34 % | 22.1 % | table | table |
| plate R 100 on a table, 40 mm box, h 3 | 67 % | 36 % | table | table |
| demo project's block (no table), sphere on top | 18 % | 9.6 % | grid | grid |
| table-less 90 x 60 block, 30 x 30 x 40 bump | 0 % | 24.5 % | **table (bug)** | grid |
| table-less 90 x 60 block, 50 x 50 x 60 bump | 0 % | 45 % | **table (bug)** | grid |
| Revo S2 / S3 raw scans | (few below) | 99.9 / 100 % | table | table |

The turntables and plates keep only what stands on them; the object faces are refused. A
turntable/board whose desk is barely visible (under 25 % beside) is still refused — documented in
`docs/architecture/clean-step.md` §3.5.

## 2. The kept-side share still accepted an object's own face (medium)

**What the review found.** The 15 % share only rejects when the kept side is a tiny minority, so
the reported bug returns whenever the thing standing on the flat face is somewhat bigger. Their
counterexample (a 120 x 90 x 60 block with a 30 x 30 x 40 bump, kept side 18.7 %) does **not**
reproduce in the code as shipped: on that scene the eroded "under the footprint" count is 2 517 of
42 920 (5.9 %), over `MAX_UNDER_TABLE = 5 %`, so the face was refused by that check, not the share.
The underlying weakness is real, though: **90 x 60** (the demo object's top face, whose cell
alignment keeps the sides out of the eroded count) with a 30 x 30 x 40 bump gives kept side 24.5 %
and the old rule **accepts it as a table**; 40 x 40 gives 31.1 % and 50 x 50 x 60 gives 45 %.

**Fix.** The beside rule of §1 refuses all of them (0 % beside) while keeping the turntables and
plates. The fusion test now covers the 20 x 20 (kept side a minority), 30 x 40, 40 x 40 and
50 x 60 bumps on that 90 x 60 block, each with and without the up hint, and asserts the same block
on a desk still finds the desk.

## 3. The keep-out margin of the handle surgery was not tied to the cell (low)

**What the review found.** `cut_keep_open` zeroes grid nodes inside the nominal cylinder, so the
extracted bore surface can lie about one band cell outside it. The surgery's fixed 0.5 mm margin
then no longer covers the bore at coarse cells (the Make Solid card goes up to 1.5 mm).

**Fixed.** `surgery::reduce_genus` takes the margin as an argument; `build_solid` passes
`max(KEEP_OPEN_MARGIN_MM, band cell)` (`keep_open_margin`). Two tests: the helper returns the floor
at 0.4 mm cells and the cell at 1.5 mm, and `KeepOpenSite::cut_reaches` skips a cut within the
widened margin and not within the floor (a 3.5 mm cut: 5.0 mm reach at the floor, 6.0 mm at a
1.5 mm cell), along the axis as well as radially.

## Verification

- `cargo test --release -p scancraft-fusion -p scancraft-mesh -p scancraft -j3`: 499 passed,
  0 failed, 9 ignored (54 fusion, 161 mesh, 283 app unit tests + 1 pipeline test).
- `synth_plane_cut` on all 30 synthetic scenes: `16 of 16 passes pass`; `results.txt` byte-identical
  to the branch before this change (`/tmp/plane-after/results.txt`).
- `synth_plane_cut --real` on S1/S2/S3: unchanged — S1 291 857 (grid), S2 185 472 (table,
  448 336 inliers, 0.255 mm RMS), S3 335 152 (table, 242 232 inliers, 0.116 mm RMS).
- `make_solid_of_the_revo_scans_end_to_end` (`SCANCRAFT_ALIGN_DATA` and `SCANCRAFT_SOLID_OUT`
  set): passed, genus 10, 1 component, 2 623 838 triangles, watertight, volume 213 061.6 mm³, wall
  median 3.018 mm — the same solid as before.
- `cargo test --release --workspace -j3`: 864 passed, 0 failed, 22 ignored (the branch's 862 plus
  the two new mesh tests), no compiler warnings. Run in the background because the rebuild after
  the fusion/mesh changes alone exceeds the 10-minute foreground limit; the log is at
  `/tmp/workspace-review.log` in the sandbox.

## Notes

- The beside share is a heuristic too, but it does not depend on the size of the part standing on
  the support: a part of any size leaves the support's surroundings beside it, and the side wall's
  point density does not matter (it lies inside the footprint).
- `reduce_genus`'s public signature gained a `keep_margin_mm` argument (callers: `build_solid` and
  the crate's own tests).

## 4. Plane Cut safety net and the small-desk-ring trade-off (follow-up run)

Branch `agent/j-20261202-154000-8e67` (on top of `884b870`). The beside rule of §1 still accepts
one shape: a table-less object whose flat top is the largest plane and whose body widens *below*
it (the review's 90 x 60 top, 110 x 80 bottom, 60 high, with a 30 x 30 x 40 bump). Its sides
project beside the top face, so beside = 40.7 % and `find_table` takes the top for a table; Plane
Cut then deletes most of the object. The fix is **not** another rule in `find_table`.

### 4.1 The safety net (app)

`scancraft_fusion::cut_deletes_its_body(points, plane, margin)` (constants `FACE_DELETED_SHARE`
0.5, `FACE_DEEP_SHARE` 0.6, `FACE_DEEP_MM` 3.0) says the cut at `margin` would take the scan's own
body: more than half of the points go, and more than 60 % of those lie more than 3 mm below the
plane. `apps/scancraft/src/plane_cut.rs::start` calls it after `find_table` and before the plane is
shown as a table, with the margin the cut would apply (the job now takes it). When it fires, the
plane starts at the grid as when no table is found, and the start is labelled "Grid (a flat face
was refused)" with the card/status text "A flat face was found, but most of the scan lies below
it: the plane starts at the grid. Find Table or Pick Surface places it there anyway". **Find Table
skips the net** (`start_plane_cut_with(true)`): it is the user's own request, so it places the
plane on the face and the cut then really deletes most of the scan, as the card warned. Pick
Surface already puts the plane wherever the user clicks. The automatic Apply fallback (no card
state: scripts, tests) applies the net too. `crates/scancraft-synth/src/app_pipeline.rs` mirrors
the net (`face_not_table`), so the headless evaluation measures what the app does.

**Measured shares** (the new per-pass columns of `synth_plane_cut`, After at 0.5 mm: share of the
pass the cut deletes, and the share of those deleted points more than 3 mm below the plane):

| pass | source | deleted % | deep % |
| --- | --- | ---: | ---: |
| ball_r15_marker_holes 1 | table | 80.4 | 0.1 |
| ball_r15_markers 1 | table | 63.3 | 0.0 |
| box_edges 1 / 2 | table | 51.9 / 53.4 | 0.0 / 0.0 |
| cup_rim_partial 1 | table | 45.6 | 0.0 |
| cylinder_r15_bare_table 1 | table | 72.1 | 0.0 |
| cylinder_r15_marker_holes 1 | grid | 0.1 | 0.0 |
| cylinder_r15_markers 1 | table | 62.9 | 0.0 |
| cylinder_r65_marker_holes 1 | grid | 1.1 | 0.0 |
| cylinder_r65_markers 1 | table | 51.2 | 0.0 |
| dome_bare_table 1 | table | 74.4 | 0.0 |
| dome_density_steps 1 | table | 65.2 | 0.0 |
| dome_r60_marker_holes 1 | grid | 2.7 | 0.0 |
| dome_r60_markers 1 | table | 66.5 | 0.0 |
| dome_r60_noise_002 / 005 / 010 1 | table | 66.5 / 66.3 / 66.4 | 0.0 |
| flat_laser_strays 1 | lowest | 56.8 | 0.0 |
| flat_marker_holes 1 | grid | 1.8 | 0.0 |
| flat_markers 1 | lowest | 58.9 | 0.0 |
| flat_plain 1 | grid | 1.2 | 0.0 |
| flat_plate_bare_table 1 | lowest | 63.6 | 0.0 |
| flat_two_pass_offset 1 / 2 | grid | 1.0 / 1.3 | 0.0 / 0.0 |
| flat_two_pass_tilt 1 / 2 | grid | 1.1 / 1.0 | 0.0 / 0.0 |
| flat_vents 1 / 2 | table | 56.8 / 56.2 | 0.0 / 0.0 |
| grazing_cylinder_r30 1 | table | 60.5 | 0.0 |
| perforated_grille 1 / 2 | table | 61.5 / 61.6 | 0.0 / 0.0 |
| plate_screws_bosses_ribs 1 / 2 | table | 61.3 / 55.3 | 0.0 / 0.0 |
| relief_fine 1 | table | 60.5 | 0.0 |
| saddle_marker_holes 1 | grid | 1.0 | 0.0 |
| saddle_markers 1 | table | 49.6 | 0.0 |
| shell_on_rim 1 | table | 48.2 | 0.0 |
| shell_three_pass 1 / 2 / 3 | grid / table / table | 0.7 / 51.4 / 49.4 | 0.0 |
| shell_two_pass 1 / 2 | grid / table | 0.8 / 40.9 | 0.0 / 0.0 |
| thin_fins 1 | table | 53.0 | 0.2 |
| perforated_grille, block -4 / +4 mm, 1 / 2 | table | 61.7 / 61.7 / 62.0 / 62.1 | 0.0 |

Real scans (`synth_plane_cut --real`): S1 grid, deletes 880 of 292 742 (0.3 %, 0.0 % deep); S2
table, deletes 489 573 of 683 528 (71.6 %, **0.0 %** deep); S3 table, deletes 264 314 of 642 638
(41.1 %, 0.0 % deep). The review's tapered body: deletes 81.2 %, 77.4 % deep (probe) and
82.8 % / 78.1 % on the fusion test's own copy of the shape. The turntable test scenes (the desk
and wall below the top are deep) give 33-51 % deep.

**Thresholds.** Deleted > 50 % is the brief's "more than half", and on its own says little (most
tables in the scenes lose 40-80 % to the margin). The discriminator is the deep share: every
synthetic table pass is at most **0.2 %**, the real S2/S3 at 0.0 %, legit turntables at 33-51 %,
while the tapered body is at 77 %. `FACE_DEEP_SHARE` was set to **60 %**: 9 points above the
highest turntable and 17 below the body, so a clear margin on both sides; `FACE_DELETED_SHARE` is
the natural 50 %; `FACE_DEEP_MM` is 3 mm ("more than a few mm", well above the 0.26 mm RMS
surface noise of the real tables). Choosing 50 % for the deep share would refuse the 60 mm
turntable scene (50.7 % deep) that the previous review fought to keep, hence 60 %.

**Tests.** Fusion: `the_plane_cut_safety_net_tells_an_object_face_from_a_table` (tapered body
fired; a table that loses more than half of itself to the margin not fired; two turntables not
fired). App: `plane_cut_refuses_a_flat_top_with_its_body_below_it` (grid start, the message, the
count deletes only the lowest rows, Find Table then puts the plane on the face at z = 60 with
`face_refused` false, where the count exceeds half), and
`plane_cut_starts_on_a_table_that_holds_most_of_the_scan` (a 300 x 300 table with a 20 mm block:
the margin deletes 73 % of the scan, the net does not fire).

### 4.2 The small-desk-ring trade-off (documented and pinned)

The beside rule refuses a turntable when too little of what lies below its top is beside it. On
the test `turntable` scenes (front half of the desk in view, R 100 top at z = 30): a 10 mm ring
(beside 9.1 %) and a 15 mm ring (20.8 %) are refused; 20 mm (30.1 %) is accepted. At 5 mm the desk,
wall and turntable are under 25 % of the scan, so the general "much of the scan below" check does
not fire and the top is accepted again — a non-monotonic window (10-19 mm) rather than a clean
cut-off. Pinned by
`segment.rs::a_turntable_with_only_a_10_to_15_mm_desk_ring_is_refused_the_small_desk_ring_trade_off`
(10/15 mm refused, 20 mm and 5 mm accepted), and written down in `clean-step.md` §3.5.

A refused support still gets a usable start: Plane Cut starts at the grid (the desk, z = 0), and
that cut deletes only the desk's own surface and the wall's bottom row — 5 372 of 47 936 points
(11.2 %) in the app test, none of the part or the turntable standing 30 mm higher. Nothing is
lost; Find Table cannot find the turntable either (same rule), so Pick Surface places the plane on
its top. App test:
`plane_cut_on_a_turntable_with_a_thin_desk_ring_starts_at_the_grid_and_keeps_the_part`.

### 4.3 Verification (this run)

- `cargo test --release -p scancraft-fusion -p scancraft -j3`: passed — fusion 56, app 286 + 1
  pipeline test, 6 ignored, 0 failed.
- `synth_plane_cut` on all 30 synthetic scenes: `16 of 16 passes pass`; no pass reports "safety net
  fires"; after dropping the new "deletes: …" header line and the per-pass "deletes …" columns,
  `results.txt` is identical to the run before the net (47 After lines at 0.5 mm, and all
  margins); the real-scan text differs only in timings.
- `synth_plane_cut --real`: unchanged — S1 291 857 (grid), S2 185 472 (table, 448 336 inliers,
  0.255 mm RMS, 71.6 % deleted / 0.0 % deep), S3 335 152 (table, 242 232 inliers, 0.116 mm RMS,
  41.1 % / 0.0 %).
- `cargo test --release --workspace -j3` on the branch tip: **869 passed, 0 failed, 22 ignored**
  (the previous 864 plus the 5 new tests), no warnings. Run twice (before and after the final
  wording/comment commit); both runs 869/0/22.

### 4.4 Review of the safety net (run 2)

An independent review of 884b870..the branch found one medium and two low points; all three were
checked and fixed.

1. **A turntable with the desk all round was refused.** The deep share rises with the visible desk
   area. The committed scenes have the front half of the desk in view (33-51 % deep); with the
   desk and the wall all round, `turntable(60, 80, 10, 30)` gives 60.2 % and the net refused a
   correct turntable top that `find_table` accepted. The geometric share cannot separate a desk
   from a body: the side walls of a widening body are just as deep as a desk, and the face's
   footprint does not help (the desk lies outside it, but so do the frustum's sides: 66 % of the
   frustum's deep points are inside the footprint, 54-69 % for the turntables).
   **Fix:** `cut_deletes_its_body` takes the points' normals and counts only deep points that are
   *not* on a surface parallel to the plane (`FACE_FLAT_COS` 0.9, 25.8°). A desk, a board's table
   or a turntable's own lower layer is parallel to the support; a body's sides are not. The desk
   round a turntable is another support the cut may take with the turntable, so it is not the
   top's body. Measured body share: frustum 78 % (still refused); turntables 17-32 % (the
   all-round scene 32 %, was 60.2 %); boards 3-19 %; every synthetic table and the real S1-S3
   0-0.2 %. The app and the headless mirror pass normals (`with_real_normals`, as `find_table`
   already gets). New tests: the fusion test's all-round turntable (it also asserts that the old,
   purely geometric rule would fire: more than 60 % deep) and the app test
   `plane_cut_starts_on_a_turntable_with_the_desk_all_round`. The trade-off (a body whose deep
   points are mostly a parallel surface is not caught) is written in `clean-step.md` §3.5.
2. **Overstated comments.** The app test's doc comment said the refused support's grid start
   "deletes nothing of the scene" (it deletes the desk and the wall's bottom row, 11 %); the
   Find Table comment said the message warns what the cut does (the status only says where the
   plane starts; the card's Deletes count shows the rest). Both corrected.
3. **Card text.** Shortened to "The cut would delete most of the scan: the plane starts at the grid
   instead" — it now says what the cut would do, and the start label is "Grid (not a table)".
   "Flat surface" was added to the glossary (`ui-wording.md`), since the app already says it in
   "Lowest flat surface found" and Pick Surface's messages. Not seen rendered (no window in the
   sandbox); covered by the app tests.

Verification (run 2): `cargo test --release -p scancraft-fusion -p scancraft -j3` (fusion 56,
app 287 + 1 pipeline test, 6 ignored, 0 failed); `synth_plane_cut` all 30 scenes `16 of 16
passes`, no "safety net fires", the After numbers identical to §4.1; `synth_plane_cut --real`
unchanged (S1 291 857, S2 185 472, S3 335 152); workspace tests 870 passed.
