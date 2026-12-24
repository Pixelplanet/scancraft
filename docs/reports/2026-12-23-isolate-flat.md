# Find the part by itself: flat parts and turntables, 2026-12-23

Branch `agent/j-20261222-212529-1b5a`, base `46057e8` (`dev`). Job `isolate-flat`.

**In short:** a flat part on a table is now found by itself with all of its surface, the table and the
blocks beside it stay out, and a turntable or board under the part is kept and named. 13 of the 15
measures hold, also on 30 scenes not looked at before. Two fail in one point each: Make Solid gives
`thin_fins` two pieces instead of five (also with exact labels), and the solid of the three real shell scans has a
genus of 14 instead of 10. One existing test expects the old fault and needs the change in section 10.
Two independent reviews then found cases outside the catalogue where a part was still cut: sections 11 and
12 have them, what was changed and the numbers after it. Sections 1-9 describe the version before the
reviews (the cause of the genus in section 8 is corrected).

## 1. The measures, fixed before the work

| # | Measure | Limit |
| --- | --- | --- |
| 1 | Part-only catalogue passes, S1, R3 fused | no fewer points than the base; no more notes than the base (1) |
| 2 | R2 | at least 22 828 points, all of the part |
| 3 | Every raw catalogue pass with a table: part points kept | at least 99 % |
| 4 | Same passes: lost surface | no patch of 20 or more points |
| 5 | `perforated_grille` 1 | at least 99 % of the part (today 61 %) |
| 6 | Same passes unless kept whole: table and clutter kept | at most 2 % (`perforated_grille` 5 %: 1.2 m of contact line), no clutter piece |
| 7 | Raw catalogue passes with a table kept whole | at most 2, each with a note, not `heldout_faces_a` 1 or `flat_plate_bare_table`; passes with any note: at most 6 |
| 8 | S2, S3 | per scan at most 200 points of today's object dropped, 1 000 added (Plane Cut today: 7 / 847 and 181 / 12) |
| 9 | R1, R3 | at least 99.5 % of the reference part points kept; total within 3 % of today's; the raised-plate note shows |
| 10 | R1 and R3 with one exclude click on the disc | at least 99 % of the reference part points kept, at most 1 % outside the part's box, total within 5 % of the hand cuts (section 2) |
| 11 | Held-out seeds 101-130, one run | 3 and 4 hold in every pass, noted or not (at most 1 exception, explained); 6 for desk and clutter (at most 3 exceptions); at most 3 kept whole although a table is there; at most 4 notes without a raised plate |
| 12 | `synth_plane_cut`, After columns | identical to the base |
| 13 | Make Solid without `--truth-isolation` | pieces and genus not further from the truth than the base in any scene; `flat_vents` and `box_edges` equal to the truth |
| 14 | `real_data`, `real_data_trim`, Make Solid on S1-S3 | pass with unchanged limits; genus not higher |
| 15 | Time on S2 (683 528 points) | at most 1 s more than the base |

(The hand cuts: Plane Cut leaves 22 083 points on R1 and 48 754 on R3.)

## 2. The baseline

Measured with `crates/scancraft-synth/examples/isolate_truth` on the base library: the 36 raw
catalogue passes with a table, 53 passes holding only the part (17 catalogue passes without a table
and the part of the 36 alone), the shell scans S1-S3 and the ice scraper R1-R3.

| | Base |
| --- | --- |
| Part kept below 99 % | 7 passes: `perforated_grille` 1 60.8 %, six dome passes 95.7-96.1 % |
| Lost patch of 20 or more points | the same 7 (8 945 points on the grille, 23-45 on the domes) |
| Table or clutter over the limit | 22 passes (5-26 % of the table and clutter points kept, up to 3 blocks or cans) |
| Kept whole although there is a table | 5, none with a note: `flat_markers`, `heldout_faces_a` 1, `flat_laser_strays`, `flat_plate_bare_table`, `cut_join_shell` |
| Part-only passes that lose points | 2, one point each (`dome_r60_noise_010`, `dome_bare_table`) |
| Part-only passes with a note | 1 (`perforated_grille` 1) |
| S1 / S2 / S3 kept | 292 742 (whole) / 184 632 / 335 321 |
| R1 / R2 / R3 kept | 49 091 / 22 828 / 89 504 (R1 and R3 with the disc, no note) |
| R2 fused / R3 fused | 162 337 / 109 827 (whole) |

These agree with the numbers the job started from.

## 3. What the user sees now

- **A flat part lying on a table is found whole.** A 1-8 mm plate keeps its surface wherever a
  marker block or a can stands; the table seen through its holes and the blocks stay out. Before,
  the choice depended on where the clutter stood: the perforated grille lost 39 % of its points, and
  a 2.4 mm plate and the plates on a bare table came with the whole table, all without a word.
- **A part on a turntable (or a board) keeps the disc, and Clean says so:** "The object stands on a
  raised plate, which is kept. If it is a turntable or board and not the part's own base, Shift+click
  it in Isolate Object to remove it". The desk round the disc goes. A flange with a hub has the same shape, so the app never
  decides this alone.
- **One Shift+click on the disc removes it** and leaves the part. Before, the part went with it.
- **Several solid objects of similar size on one table are all kept**, with the note that another
  piece was nearly as good a choice. Shift+click the ones that do not belong.
- **A click no longer brings the old faults back:** clicks start from the same table as the first
  guess.
- **When it looks like a table but cannot be confirmed, the pass stays whole** and says so.
- **Old projects:** a saved automatic choice is computed again when the project is opened. An object
  the user set stays as it is.

## 4. How it decides

All in `segment_object_checked` (`crates/scancraft-fusion/src/segment/clear_table.rs`), so Align,
Merge, Make Solid, the click tool and the evaluation use the same rule. `find_table` and Plane Cut
are unchanged.

1. Take the plane `find_table` gives. When it is not clear, try once more with the side the scan's
   normals face as "up": a plate that hides more table than is seen round it is taken face down
   otherwise.
2. Look for a lower parallel surface beside it. If there is one, that is the table and the first
   plane is a raised plate. If the lower one cannot be confirmed (only a narrow strip of desk in
   view), the pass stays whole with the note.
3. The plane is a table only when it is flat and level, is seen in at least 6 of 16 directions
   round the part, has at least half of its points outside the convex hull of what stands on it
   (75 % when that is under 30 % of the pass), and has no wall under its edge. "Level" compares the
   mean heights of neighbouring 4 mm cells: the strip a tangent plane touches on a cylinder of 30 mm
   radius slopes 8 degrees, every real and synthetic table 0.1-0.9 degrees (limit 3).
4. With a wall under 70 % of its edge or more, it is the face of a plate scanned alone: the pass
   stays whole, no note. With 40-70 % it stays whole with a note.
5. On a clear table: cut 0.5 mm above it, choose among the pieces as after a Plane Cut, then give
   back the part's lowest rows and its underside. A point next to a kept one comes back when it
   stands clear of the table's noise, or leans away from the table's direction and lies above the
   plane or on the wall itself. When another solid piece has at least 40 % of the part's
   points, or the best pieces score nearly the same, all of them are kept (`CloseCall`); the clutter
   of the test scenes has at most 29 %.
6. A large flat face at least 9 mm above the table, with something standing on it and seen beyond
   that, is a raised plate: kept, with the note (`Unsure::RaisedPlate`).

Anything else goes through the older code unchanged, with one addition: a plane it refuses although
it is seen nearly all round the part gives the note "only a plane".

The search for connected pieces was rewritten for speed; a test compares it with the definition.

## 5. The measures at the end

| # | Base | Now | |
| --- | --- | --- | --- |
| 1 | two passes lose 1 point, 1 note; S1 and R3 fused whole | the same: two passes lose 1 point, 1 note; S1 292 742 and R3 fused 109 827 whole | held |
| 2 | 22 828 | 23 418, all of the part (18 935 of 18 935 reference points) | held |
| 3 | 7 passes below 99 % (60.8-96.1 %) | none; lowest 99.47 % (two domes) | held |
| 4 | 7 passes | none; largest patch 3 points | held |
| 5 | 60.8 % | 99.94 % | held |
| 6 | 22 passes over | none; at most 0.6 % of the table, no block or can | held |
| 7 | 5 whole, none noted | 1 whole (`cut_join_shell`), noted; it is also the only note | held |
| 8 | | S2 3 dropped, 847 added; S3 114 dropped, 12 added | held |
| 9 | 49 091 / 89 504, no note | 49 341 / 89 689 (+0.5 % / +0.2 %), 100 % of the reference part, note on both | held |
| 10 | part lost with the disc | R1 one click: 22 089 points, 100 % of the part, none outside its box (hand cut 22 083). R3: 48 785 points, 99.99 %, none outside (hand cut 48 754); one click is enough there too | held |
| 11 | 13 of the 20 scenes with a table over measure 6, 2 more whole without a note; none of the 10 turntables named | lowest part share 99.77 %, no patch over 1 point; 1 scene over measure 6 (allowed 3); none kept whole; no false note | held (section 6) |
| 12 | | After counts identical on 18 catalogue passes, S1-S3, R1, R3 | held |
| 13 | 18 table scenes off | nearer to the truth in 16 scenes, `flat_vents` 1 / 5 and `box_edges` 1 / 0 equal to it; `thin_fins` 2 pieces, base 5, truth 5 | **failed in 1 scene** (section 8) |
| 14 | | `real_data` 4 and `real_data_trim` 1 passed, limits unchanged; Make Solid test passed, but **genus 14, base 10** | **failed in 1 number** (section 8) |
| 15 | 0.31 s | 0.74 s (median of 5, one pass at a time) | held |

Make Solid without `--truth-isolation`, pieces / genus of the scenes that changed:

| Scene | Truth | Base | Now |
| --- | --- | --- | --- |
| `ball_r15_markers` | 1 / 0 | 1 / 2 | 1 / 0 (as the truth) |
| `box_edges` | 1 / 0 | 5 / 12 | 1 / 0 (as the truth) |
| `cut_join_table` | 1 / 0 | 1 / 8 | 1 / 0 (as the truth) |
| `cylinder_r15_markers` | 1 / 0 | 5 / 3 | 1 / 0 (as the truth) |
| `cylinder_r65_markers` | 1 / 0 | 1 / 1 | 1 / 0 (as the truth) |
| `flat_laser_strays` | 1 / 0 | 1 / 1 | 1 / 0 (as the truth) |
| `flat_vents` | 1 / 5 | 8 / 7 | 1 / 5 (as the truth) |
| `heldout_faces_a` | 1 / 5 | 1 / 70 | 1 / 5 (as the truth) |
| `heldout_faces_b` | 1 / 5 | 9 / 5 | 1 / 5 (as the truth) |
| `perforated_grille` | 1 / 141 | 9 / 108 | 1 / 141 (as the truth) |
| `plate_screws_bosses_ribs` | 2 / 5 | 4 / 5 | 1 / 5 |
| `relief_fine` | 1 / 0 | 1 / 2 | 1 / 0 (as the truth) |
| `saddle_markers` | 1 / 0 | 3 / 1 | 1 / 0 (as the truth) |
| `shell_on_rim` | 1 / 2 | 3 / 2 | 1 / 2 (as the truth) |
| `shell_three_pass` | 1 / 2 | 6 / 2 | 3 / 2 |
| `shell_two_pass` | 1 / 2 | 5 / 2 | 3 / 2 |
| `thin_fins` | 5 / 0 | 5 / 9 | 2 / 9 (**pieces further off**) |

## 6. Held-out scenes

Seeds 101-130, run once with the committed code after every other run; no rule was changed after it.
10 scenes with a part on a table, 10 with a part on a raised disc over a desk, 10 with the part alone.

- Part kept: 100 % in 22 scenes, at least 99.77 % in the other eight. Largest lost patch: 1 point.
- All 10 discs are kept and named, no other scene has a note, the 10 parts alone stay whole.
- **One exception to measure 6:** seed 129 keeps a block that stands on the desk 1.3 mm from the
  disc. Points closer than 1.5 mm count as one piece (section 8). 3.2 % of the desk and clutter points
  stay.

Development seeds 1-60: part at least 99.30 %, all discs named, no false note. Over measure 6: seeds 5
and 44 (one block each, 1.6 and 1.1 mm from the plate).

## 7. Each rule switched off once

Every rule was switched off alone; the tests that then fail (all are in
`crates/scancraft-fusion/src/segment/tests/clear.rs` unless named otherwise):

| Rule off | What fails |
| --- | --- |
| The whole new route | 12 of the first 16 new tests |
| Lower surface | disc larger than the desk in view, exclude click on the disc |
| Desk strip seen all round | the same two |
| Second try with the normals' side | the same two and the thin plate scanned alone; `flat_plate_bare_table` stays whole without a note |
| Half the plane beyond the part | plate whose sides are not seen, ribs on a plate |
| Seen in 6 directions | disc larger than the desk in view |
| Level | half cylinder of 30 mm radius: cut without the rule |
| Refused table seen all round | the same half cylinder gets a false note |
| Wall under the edge | cropped part, refused table, keep click on the table, thin plate alone; R2 falls to 2 125 points |
| Face of a plate alone, and its clicks | thin plate alone (the click version keeps 14 %) |
| Give-back | several; 23 catalogue passes fall below 99 % |
| Clear of the noise | lowest rows without normals |
| Leaning table points stay out | lowest rows (table at the foot of the walls comes back) |
| Raised plate | part on a disc over a desk, disc larger than the desk |
| Plate seen beyond what stands on it | tray and lid |
| Two equal pieces | two equal parts |
| Several solid objects of similar size | vase, can and block; also the app test of turntable passes aligned with a handheld one |
| Flat piece beside a part | flat mat |
| "Not this" skips the marker board | `seeds_select_another_object` (existing test) |
| Plate click, clicks from the clear table, keep click on a low row | exclude click on the disc, clicks start from the clear table |
| Note on a refused table | refused table |

Three checks have no test that needs them: the table's flatness (the level rule catches the same
cases), the "cut deletes its body" net taken over from Plane Cut, and the flatness of a raised plate
(without it `shell_on_rim` gets a false raised-plate note). They stay as safety nets.

Changed test: `saved_positions_are_quantised_and_version_4_files_are_still_read` in `isolation.rs`
is now `..._and_older_versions_are_not_read`. It expected an old automatic choice to be used as it
is; that file holds the old rule's answer, which this job corrects, so it is computed again.

## 8. What did not work, and what is left

- **One existing test fails** because it expects the old fault: section 10 has the change. Its file is
  off limits for this job.
- **Measure 13 fails in one scene by its letter:** `thin_fins` (five separate fins) comes out of
  Make Solid as 2 pieces, the base as 5, the truth is 5. The isolation is not the cause: with the exact
  labels Make Solid also gives 2 pieces and genus 9. So the
  difference lies in the mesher. The base's pass still held the marker block and the can, which count
  as pieces too.
- **Measure 14 fails in one number:** Make Solid of the three real shell scans has genus 14, the
  base 10 (lower is better). All `real_data` tests and the end-to-end test pass, the wall is unchanged and
  the poses fit the markers within 0.02 mm as well as the base's. The base with 100 random points per
  scan left out stays at 10 or 11.

  **The cause** (measured by the second review; an earlier version of this report blamed the stickers M7,
  M12 and M13 that S2 now keeps, which was wrong: they carry no extra handle, and without them the solid
  still has genus 14). All extra handles sit on the thin rim:

  | Place (mm) | Handles, base -> now | What is there |
  | --- | --- | --- |
  | (-106, 72, 278) | 0 -> 2 | 3 mm from sticker S3-M28. S2 now keeps 115 points of it, and S2's own marker list does not have it. Without these points: genus 12, and both handles are gone |
  | (89, 73, 432) | 3 -> 4 | no sticker within 23 mm, no changed point within 34 mm |
  | (94, 104, 333) | 1 -> 2 | no sticker within 16 mm, no changed point within 34 mm |

  The last two follow tiny shifts (S2's pose by about 0.03 mm, S3's offset by 0.002 mm), so the count is
  not stable at this rim. With S2's new choice alone the genus is 14, with S3's alone 12. The surface at
  M7, M12 and M13 is about as good as the base's (0.029 / 0.091 / 0.033 mm RMS against the ring round
  them, base 0.035 / 0.116 / 0.021). The marker removal leaves S3-M28 because it keeps a rim site seen in
  fewer than 4 of 8 sectors (`solid/markers.rs`). Nothing was changed there.

  Giving up real surface for a lower genus would be the worse harm, so the isolation rule stays. The
  reviewer would accept genus 14; the owner decides.
- **The first version broke Align All on one kind of project.** The app's own test of two turntable
  passes and a handheld one found it: the handheld pass shows a vase, a can and a block, only the
  vase was kept, and that no longer fitted the passes that hold all three. The rule for several
  objects came from that.
- **Without a clear table the older code decides, and it can still cut.** The simulator's turntable pass
  with Marker tracking keeps 47 440 of 62 262 points, exactly as in the base.
- **`cut_join_shell` stays whole** (with its note) as before: 40-70 % of the table's edge has a wall
  under it in that scene, which is also what a cut-off plate looks like.
- **`align_no_overlap` 1** (not counted; the scene clips the pass on purpose) loses 69 % of its
  part points, exactly as in the base. The older code decides there.
- **A block closer than 1.5 mm to the part is taken with it.** That is the distance at which points
  count as one piece; Plane Cut has the same limit. Two of the 60 development scenes have it (blocks
  1.1 and 1.6 mm from the plate).
- **A piece larger than the part is taken instead of it.** One click corrects that.
- **A flange with a hub is told as "raised plate" too**, as the job asked: the shapes are the same.
  (Since the second review not when it is low and no larger than a part: section 12.)
- **A disc whose side is not in view** leaves some points of its foot on the desk out. The part and
  the top of the disc are complete.
- **Make Solid is very sensitive at the foot of a wall.** A few dozen table points that came back
  there closed bubbles inside the part on three scenes. Three versions of the give-back rule were
  tried until these were gone; a first strict one cost a 1.1 mm plate 2 % of its points (its lowest
  row looks like table), so the final one keeps the upper half of that band.
- **Rejected:** a rule that kept the pass whole when a flat sheet was left under the chosen piece
  (it silenced correct tables); "the plane covers most of the pass" as the only sign of a table
  (wrong for the scraper's flat face).

## 9. To check in the app (no window was opened)

1. Import a scan of a plate on a table: Clean should show the table and the blocks in red and the
   plate untouched, with no note.
2. Import a turntable scan: the note about the raised plate, the disc kept. Isolate Object,
   Shift+click on the disc: only the part stays.
3. Open an older project with an automatic choice: it is computed again (under 1 s for a pass of
   700 000 points) and the pass may show another choice than before.
4. For a pass with the raised-plate note, Clean shows **no red preview** of the desk that goes, and
   the pass row says "not sure" and drops "on a table": both treat every note as a doubt
   (`removal.rs`, `app_clean.rs`). It would be better to show the preview there. Left as it is, as
   the job asked.

## 10. Changes needed in files this job may not touch

**Applied on 2026-12-24** (section 13), with the texts brought up to the final state. The list below is kept as it was.

**One test fails on this branch and needs a new expectation**:
`plane_cut_keeps_the_flat_plate_the_import_isolation_misses` in `crates/scancraft-synth/src/tests.rs`. It
asserts the old fault (the import isolation keeps less than 10 % of the perforated grille; now 7 057 of
7 071 points). The file is off limits for this job. With this change it passes, also with the marker
block 1.8 mm from the plate (tried in a scratch copy):

```diff
@@ -381,9 +381,9 @@ fn the_reference_mesh_passes_its_own_probes() {
 }
 
 #[test]
-fn plane_cut_keeps_the_flat_plate_the_import_isolation_misses() {
-    // The perforated grille lies on a table with clutter: the import isolation takes the marker
-    // block (the plate is "plane-like"); after the app's Plane Cut the plate is the object, also
+fn plane_cut_and_the_import_isolation_keep_the_flat_plate() {
+    // The perforated grille lies on a table with clutter: the plate is the object for the import
+    // isolation (it took the marker block until 2026-12-23) and after the app's Plane Cut, also
     // with its marker block 4 mm nearer (1.8 mm from the plate).
     use crate::app_pipeline::{isolate, isolate_after_cut, plane_cut, scan_in_memory};
     for shift in [0.0, -4.0] {
@@ -395,8 +395,7 @@ fn plane_cut_keeps_the_flat_plate_the_import_isolation_misses() {
         let total = (0..labels.len()).filter(|&i| part(i)).count();
         let before = isolate(&pass.points);
         let before_kept = (0..labels.len()).filter(|&i| part(i) && before.object[i]).count();
-        // (With the block 4 mm nearer the import isolation joins block and plate.)
-        assert!(shift != 0.0 || before_kept < total / 10, "the import isolation keeps the plate now: {before_kept} of {total}");
+        assert!(before_kept as f64 >= 0.99 * total as f64, "shift {shift}: the import isolation keeps {before_kept} of {total}");
         let cut = plane_cut(&pass.points, 0.5);
         assert!(cut.fit.is_some_and(|f| f.plane.normal.z > 0.9999 && (f.plane.point.z + 2.0).abs() < 0.05), "{:?}", cut.fit);
         let (after, _) = isolate_after_cut(&pass.points, &cut);
```

**Code** (small, none is needed for the results above):

- `apps/scancraft/src/removal.rs` (`Part::unsure`) and `app_clean.rs` (`auto_isolation_pill`): treat
  `Unsure::RaisedPlate` as sure, so the red preview of the desk is drawn and the pill does not say
  "not sure for ...".
- `isolation.rs::describe` drops "on a table" for every note. This is this job's file, but
  existing texts pin it; best changed together with the two above.

**`docs/open-issues.md`, "State" list, item 6** (replace):

> 6. **Automatic isolation** finds flat parts on a table and names a turntable (2026-12-23,
>    [report](reports/2026-12-23-isolate-flat.md)). Left: clutter closer than 1.5 mm to the part joins
>    it, clutter larger than the part is taken instead, Clean draws no red preview for a pass on a
>    turntable: §2.5, §2.9 item 4.

**§2.3, "Isolate Object cut a sticker out of S2"** (replace its last two sentences):

> **Fixed 2026-12-23** ([isolate-flat](reports/2026-12-23-isolate-flat.md)): S2 keeps the stickers M7,
> M12 and M13. Make Solid of the three scans then has genus 14 (before: 10): four more small
> handles on the thin rim, two of them at sticker S3-M28, open (§2.9 item 2).

**§2.5, "Before the meshers: object isolation on a table with clutter"** (add after its bullets):

> **Fixed 2026-12-23** ([isolate-flat](reports/2026-12-23-isolate-flat.md)): with a clear table the
> automatic isolation cuts just above it and gives the part's lowest rows back. All 36 catalogue
> passes with a table keep at least 99 % of the part (before: 61-96 % on seven), none keeps a block or
> can (before: 22 did or kept too much table) and one stays whole, with a note (before: five without). The
> base plate under the ball (`ball_r15_marker_holes`) stays with the ball.

**§2.5, end of "What Plane Cut fixes"** (replace the sentence "Still open: the table pieces at the
contact ... taken as the table."):

> The table pieces at the contact and the plate under the ball, open here at the time, are fixed
> for the automatic isolation since 2026-12-23.

**§2.6 item 7** (replace its last point, "Isolate Object keeps only the boss of
`plate_screws_bosses_ribs` ..."):

> Isolate Object keeps the whole `plate_screws_bosses_ribs` since 2026-12-23.

**§2.8 item 4** (replace from "Open: the thresholds" to "only unit-tested"):

> Open: the thresholds come from synthetic scenes plus S1-S3 and R1-R3. Plates lying on a table are
> found since 2026-12-23 ([isolate-flat](reports/2026-12-23-isolate-flat.md)).

**§2.9 item 4** (add at its end):

> The automatic isolation has its own route for a clear table since 2026-12-23
> ([isolate-flat](reports/2026-12-23-isolate-flat.md)); Plane Cut is unchanged, so its points above stay
> open. Open for the new route: clutter closer than 1.5 mm to the part, clutter larger than the part,
> no red preview in Clean for `RaisedPlate`.

**`docs/STATUS.md`, item 6** (replace):

> 6. **Isolation:** flat parts on a table and parts on a turntable are found since 2026-12-23. Left:
>    clutter within 1.5 mm of the part or larger than it, no red preview on a turntable pass; for
>    Plane Cut, floating clutter within the join gap. §2.5, §2.9 item 4.

**`docs/STATUS.md`, item 3** (Make Solid): "genus 10 on the real shell" becomes "genus 14 on the real
shell, 10 before the automatic isolation changed".

**`docs/README.md`** (document map): add the report.

## 11. Review

An independent review (13 findings) checked the first version. Every high and medium finding was
reproduced. Findings 1-5 are fixed, 6 and 7 are not (below).

**New rules** (`segment/clear_table.rs`, `segment/gaps.rs`; Plane Cut does not use them):

- **A part crossed by a strip the scanner did not see stays whole.** Pieces standing on the table join
  when the surface goes on across the strip: same height, same direction, or bending on as a circle
  does, up to 10 mm. A marker block or a can beside the part never matched at a single place in the
  catalogue. The strip may be a dark line or a view never taken. The same holds without a table.
- **A plate with a boss, scanned without its side, is no longer cut silently.** It looks like a small table
  with a small part. When the flat surface is under 180 cm² and less than 20 % of the pass stands on it,
  the pass stays whole with the note "only a plane". With one larger object on it the cut is made and
  noted (new `Unsure::BareTable`: "Cut from a flat surface no larger than a part ...").
- **The older route never cuts silently on a plane it does not see all round.**
- **Boards from 3 mm on are named** (was 9 mm). Under 9 mm, what stands on the board must cover 4 cm²
  (raised in section 12: a plate with bosses was still called a board).
- **A turntable or board of 15 mm or more without a desk in view is named** when its side is seen.
- **A click on the side of a plate removes the plate.** It takes the lowest raised plate. The first fix
  took the largest flat face, which is often the part's own top; the unit test did not show that, the
  click check on the random discs did.

| Finding | Before | After |
| --- | --- | --- |
| 1. Strip of 2.5 or 8 mm across the part, 144 passes: part kept below 99 % | 127 | 2 (see below) |
| 2. Plate with boss or hub without its table, 5 scenes: part kept | 6-16 %, 4 of 5 without a note | 100 %, noted |
| 3. One Shift+click on a disc or board, 208 clicks (26 passes, side and top): clicks that lose part | 106 | 0 |
| 4. Boards of 3.5, 5 and 8 mm | no note | noted, one click removes them |
| 5. Turntable without a desk (side seen / not seen) | whole without a note / disc cut | whole, both noted |
| 5. Table on one side of a box; plate at the scan's edge | no note; plate lost (3 % kept) | noted; whole, noted |
| 5. Table curved with R 1000 mm | whole, wrong note (raised plate) | whole, "only a plane" |

The commands: `isolate_truth <out> --stripe 2.5,8`, `--cases ""` (hand-made scenes in `cases.rs`) and
`--seeds 1-60 --disc-clicks`. The strips lie a quarter of the part's points to one side, along each of
its two long axes.

**Unchanged by this:** the masks of every counted catalogue pass, S1-S3 and R1-R3, point for point.
Catalogue passes with a note: 6 (was 1; limit 6): `cut_join_shell`, the raised plate under `ball_r15`
and `thin_fins`, and "nothing else on it" for `dome_bare_table`, `cylinder_r15_bare_table` and
`flat_plate_bare_table`.

**Fresh held-out scenes**, seeds 301-315, chosen before they were looked at and run once with the final
rules: part kept 99.55 % or more, no patch over 1 point, all 5 discs named, no other note, none of 40
clicks on the discs loses the part. Two scenes (305, 311) keep a block 1.3 mm from the part, the known
limit of 1.5 mm.

**Suites on the final rules** (`5c1b1db`, only documents changed after it): app 705, align 112,
fusion 78 (also without `--release`), segment 25,
`scancraft-synth` 33 passed and the one of section 10 failed. `real_data` 4 and `real_data_trim` 1 passed
with unchanged limits. Make Solid: the solids of all scenes are byte for byte those from before the review,
except `align_no_overlap`, whose pass 1 now stays whole; S1-S3 genus 14. Plane Cut "After" is identical
to the base on S1-S3, R1, R3 and the catalogue. Time on S2: 1.03 s, base 0.43 s (median of 5, in turn; largest difference 0.67 s, limit 1 s).

**Not fixed:**

- **Finding 6, `shell_on_rim` after Make Solid (0.098 mm RMS, base 0.046).** 169 table points come back
  at the foot of the wall, 0.3 mm from it. Ten stricter versions of the give-back rule were
  measured. They reach 0.087-0.099 mm at best and lose part surface for it: the lowest catalogue pass
  falls from 99.47 % to 98.1-99.4 % of the part. Leaving half of these points out changes nothing in the
  solid. The rule stays.
- **Finding 7, genus 14 on S1-S3.** The masks of the three scans are the same as before the review, so this
  stays as section 8 describes it (with the cause the second review found). The owner has to accept or refuse it.
- **Two of the 144 strips still cost surface**, without a note: `cylinder_r15_markers` (8 mm, 14.6 %) and
  `cut_join_table` (8 mm, 1.3 %). The strip runs along the flank, where the surface turns too far.
- **A plate of more than 180 cm² with a boss, its side unseen and no table, is still cut without a note.**
  The app's own tests hold a 140 x 140 mm table with a part of 6 % of the points for sure, and the two
  have the same shape.
- **A strip wider than 10 mm** still separates the part. So does a strip along a step.
- **Low findings:** 8 is the test in section 10. 9: a board height above 3.5 mm now fails a test, the other
  values are still not pinned. 10 to 12 are open and as described there: sheets of 1.5 mm and less on a
  table, a plate with only 2-7 mm of table round it, a stool on legs. 13 is right: the table of measures was
  committed after the first rules.

**Tests:** 7 of the tests in `tests/clear.rs` fail on the version before the review: six new ones (strip,
plate without its side, side click, side click with a larger part on top, low boards, tables that stay in)
and `table_seen_through_holes_stays_out`, which now expects the "nothing else on it" note.

## 12. Second review

A second independent review (8 findings) checked the version of section 11. All eight were reproduced.
1, 2, 3, 4, 6 and 8 are fixed, 5 except for one scene, 7 is not.

| Finding | Before | After |
| --- | --- | --- |
| 1. Shift+click on the other of two flat pieces | 9-21 % of the part kept | 99.8 % or more; only the clicked piece goes (a boss on it needs its own click) |
| 2. Block joined across an unscanned gap | no note | kept with the new note `Unsure::Joined` |
| 3. Plates with bosses, ribs or a hub on a table, 8 scenes | 4 of 8 called a turntable or board | none of 8; boards of 3.5, 5 and 8 mm still named |
| 4. Cause of genus 14 | wrong | section 8 corrected; marker and solid code untouched |
| 5. Small flange without a table, cut into its own face, 5 scenes | no note | 4 noted, `flange_hub_and_bosses` not (below) |
| 6. Two equal plates joined | "nothing else on it" | note says that a piece was joined |

**The rules now:**

- **A click acts on the connected piece that was clicked** and on what stands on it. Every other piece of the
  object stays as it was, and what was left out at first never comes in with an exclude click. Several
  plates can be clicked. What stands on a clicked plate stays until it is clicked itself.
- **A piece joined across a gap is named** when it has at least 100 points and lies beside the object.
  Stickers inside the object's outline are not named.
- **Boards:** up to 15 mm, what stands on the plate must have one connected area of 4 cm²; up to 9 mm, 9 cm²
  and a plate of at least 100 cm². Otherwise it is a plate with bosses, so a part.
- **A cut on a flat surface under 180 cm² with nothing else on it is always noted**, at any share of the points.

**Measured with the final code** (89 catalogue passes, S1-S3, R1-R3, the striped catalogue):

- The masks are the same as those of the version reviewed, point for point. Notes on the 36 passes with a
  table: 4 (before: 6). `ball_r15` and `thin_fins` no longer get the raised-plate note.
- Seeds 1-60, 301-315 and 401-430: no pass below 99 % of the part, no lost patch. All 10 discs of
  401-430 are named, and the wrong note on 425 is gone. Kept too much desk: 5, 44, 305, 311 (blocks closer than 1.5 mm).
- Seeds 401-430 with a strip of 2.5 or 8 mm, 120 passes: one loses part (406, 63 % kept, noted). 81 carry a
  note (before: 51), as joined pieces are named.
- 208 clicks on discs and boards: none loses part; 22 leave some of the disc, as before.
- 120 clicks on second pieces: 8 lose part, all in `steep_twin_3_5` (below).
- 192 clicks on discs crossed by an 8 mm strip: 27 lose part (before: 36).
- Time on S2: 0.62 s (version reviewed 0.63 s, base 0.27 s; median of 3).

**Suites** (release): fusion 88, app 705 and the reopen test of the real scans, segment 25, align: every test
passed; `scancraft-synth` 33 passed and the one of section 10 failed. `real_data` 4 and `real_data_trim` 1
passed with unchanged limits. Plane Cut "After" is identical to the base on S1-S3, R1, R3 and the catalogue.
Make Solid with the automatic isolation gives byte for byte the solids of the version reviewed in all scenes;
S1-S3 genus 14, wall 3.014 mm.

**Still open:**

- **`flange_hub_and_bosses`** (a small plate with a hub and bosses, side unseen, no table) is cut to 24 %
  **without a note**. Its numbers are those of a small table with blocks on it: a rule that names it
  would put a note on about 30 of the 36 catalogue passes with a table.
- **A plate over 180 cm² with its side unseen** is cut without a note (section 11).
- **`steep_twin_3_5`:** two blocks with steep sides 3 mm apart. The table is taken upside down, the pass stays
  whole without a note and a click on one block costs part. The base does the same.
- **Finding 7:** seed 405 with a strip keeps the disc without the raised-plate note (two of its four strips).
- **Strips across a disc that the part hides nearly completely** (seeds 405, 414, 417): a click there can
  still cost part.
- **Two catalogue strips** still lose surface without a note (section 11).

**Tests:** ten new ones in `tests/clear.rs`, covering clicks, gap notes, plates with bosses and the limits.
Six of them were run on the reviewed version: five fail there, and the one that only pins the limits of the
doubts passes. The other four were not run there. Two older tests now expect the new notes. Breaking `REACH_MM`, `EDGE_MM`,
`STEP_MM`, `MIN_ON`, `MIN_ON_SHARE`, `CRUMB_ON`, the area limit, the plate heights or a click rule fails at
least one test. One mutant survives: the order of the notes in the older route.

New options of `isolate_truth`: `--piece-clicks`, and 29 scenes in `cases.rs` (`pair_*`, `steep_*`, `bossed_table_*`,
`ribbed_table_5`, `hub_table_*`, `flange_*`).

## 13. Own click scenes and private real scans

Checked on 2026-12-24 on the merged branch, old (`dev`, 46057e88) against new, with scenes written for this
check and 52 private scans (38 of up to 0.7 million points, 14 turntable passes of 3-5.6 million). The scans
have no exact truth: they were judged by counts, by comparing the masks and by pictures of 39 of them.

**Faults found and fixed** (tests in `tests/clear.rs` and in the app):

| Fault | Before | Now |
| --- | --- | --- |
| Shift+click on a second flat piece on a **turntable or board**, 60 random scenes, 171 clicks | 27 clicks cost a part that was there (`dev`: 46) | 0 |
| The same without a desk in view, or a click that would empty the pass | everything gone | only the clicked piece goes |
| A real table that sags 0.5-1.5 mm at the border of the scan | whole pass, "a plate's side shows" (`dev` isolated it) | isolated, the same mask as `dev` |
| Turntable pass with the still surroundings smeared to a ring round the object, 14 scans | ring kept and **object dropped**, 11 without a note (as on `dev`) | whole pass with a note; one click on the object isolates it (tried on 2) |
| No table found and more than a quarter of the pass left out, 9 scans | no note (as on `dev`) | the same mask, with the note |
| Run time on the turntable passes | 75-150 s (4 timed) | 15-32 s (`dev` 3.4-7 s) |

- **The rules:** a click on something that stands on a kept plate takes that alone, and the plate only when it
  is clicked itself; clicks empty a pass only when every piece of it was excluded. What lies up to 1.5 mm under the plane and faces up is
  the table's own edge, unless the plane is walled without it too. Without a table, a left-out piece
  with 1 % of the kept points that stands well inside the kept piece keeps the pass whole (`left_inside`).
- **Run time:** nearly all of it was `linked_pieces`, which looked up 62 neighbour cells per cell in a hash
  map. It now walks a sorted list; the pieces are the same. The PC was shared and loaded, so the times
  only compare with each other.

**Real scans, new against `dev`:** no scan loses part surface that `dev` kept. The few hundred points that go in
addition (at most 438 in a scan) lie on the table plane, median height within 0.1 mm, beside the part. Eight
scans that `dev` cut stay whole with a note, which costs one click where `dev` was right. On the five of them that
were tried, one keep click gives the mask of `dev` (3), 1 % more than it, or the object without the desk `dev` kept.

**Still open:**

- **Pieces closer than 1.5 mm are one piece:** an exclude click on one of two touching plates takes most of the
  part with it (0-86 % left; `dev` 0 %). Clean paints it red.
- **An exclude click wins over a later keep click on the same piece;** only Undo Pick takes it back (as on `dev`).
- **Without a table the largest piece is still a guess.** It has a note when more than a quarter is left out, but the
  choice can be wrong: a desk box instead of the object on the turntable, or one of two boxes.
- **A pass without normals** whose table is not found is one piece: an exclude click takes everything (as on `dev`).
- **A frame with a block on it, larger than the part inside:** one click on the frame leaves the block, a second one on the
  block gives the part (`dev`: the first click).
- **Two blocks of the same height without a table** lose their top faces, with a note (as on `dev`).
- **A table with legs** (four thin posts under a plate) keeps 79 % with a note; `dev` kept it whole.

**Checks:** fusion 93 tests, the app's isolation, Clean and Plane Cut tests (96) and the changed `scancraft-synth` test pass,
also the reopen test on the real shell scans. Five new tests in `tests/clear.rs` and one through the app's
click path; all six fail on the version before this check. Masks and notes of the synthetic catalogue, seeds
1-30 and the hand-made cases (172 passes) are the same as before it. No whole suites, no window opened;
Make Solid was not run again, as the masks of the three shell scans did not change.

## 14. A plate scanned alone drops the loose clutter beside it (2026-12-24)

Follow-up to the Plate verdict of section 4: it kept the whole pass without a note, on the reading that the
plane is the part's own face and everything else in the pass belongs to the part. On R2 of `revo-scraper-v1`
that kept 23 418 points instead of the 22 828 the older route kept: about 590 loose points in nine pieces
40-96 mm beside the part stayed in. Align then turned R3 onto R2 by 177.5° and read Good.

**The rule** (`clear_table::plate_pieces`, called from `checked` on `Verdict::Plate` without clicks): pieces
are found over all points, the plane's included, so the plate is never cut; the plate is the piece with the
most points on the plane. A piece beside it is clutter only when it is **small** (under `LYING_RIVAL_SHARE`
of the plate's points), **clearly apart** (further than `cut_join_gap_mm`, 2 mm) and **off the plane** (no
point within `BAND_MM` facing the plane's way). A near piece, a piece on the plane (a patch of the part's own
face), or a large piece (a second part, or a patch scanned separately) stays; a large one with the `CloseCall`
note. Clicks win as before: the rule runs only without seeds.

**Measured on R2** (23 418 points, 10 pieces): the plate's piece is 22 828 points; nine loose pieces (590
points: 190, 123, 90, 88, 84, 9, 4, 1, 1) are dropped. The 123-point chip 5.3 mm beside the part, inside the
plate's bounding box 10.7 mm below its face, is dropped too: at 5.3 mm it is beyond `cut_join_gap_mm` (2 mm).
Kept: 22 828, the count the older route kept. All other real scans are unchanged (only R2 takes the Plate
verdict among the ten real scans).

**Synthetic catalogue** (75 passes, masks before and after): one pass changes, `own_ff_plate` pass 2 (one of
the three catalogue passes that take the Plate verdict): 28 903 → 28 901 points kept, two isolated part
points dropped (single-point pieces 2.29 mm and 2.51 mm from the nearest kept point, just beyond
`cut_join_gap_mm` 2 mm; part share 100 % → 99.993 %). Slightly worse, accepted: at the wider `join_gap_mm`
(6 mm) those two points stay but R2's 123-point chip at 5.3 mm stays too, and `part R2 to R1` reads 1.77°
instead of 0.27°. The other 74 passes are point for point unchanged.

**Tests** (in `src/segment/tests/clear.rs`, the crate's tests live in `src/`, there is no `tests/` directory):

| Test | Rule switched off |
| --- | --- |
| `a_plate_alone_drops_loose_clutter_beside_it` | whole rule off (keep-whole): FAILS |
| `a_plate_alone_keeps_a_small_piece_near_it` | near rule off (reach 0): FAILS; whole rule off: FAILS |
| `a_plate_in_two_large_patches_is_kept_whole` | large rule off (threshold 2.0): FAILS; on-plane rule off: FAILS |
| `clicks_on_a_plate_pass_win_over_the_clutter_rule` | n/a (the rule never runs with seeds) |

**Effect on `real_data_scraper`** (release, `--ignored --skip discovery`):

| Row | Base (HEAD 30751ef6) | With the rule |
| --- | --- | --- |
| `part R3 to R2` | 177.45° Good, WRONG AND SETTLED | 0.03° / 0.01 mm, right |
| `part R2 to R1` | 1.16° WRONG AND NOT FLAGGED | 0.27° / 0.15 mm, right |
| `part+sor R3 to R2` | 103.76° WRONG AND NOT FLAGGED | 0.01° / 0.02 mm, right |
| `part all`, `part+sor all` (6 rows each) | 3 rows wrong | all right |
| `auto all ref R1:R2`, `ref R2:R1` | 179.26° Good, WRONG AND SETTLED | 179.26° Good, WRONG AND SETTLED (unchanged) |

`align_pass_of_every_pair` passes with the rule. `align_all_with_each_reference` still fails on the two
`auto all` rows.

**The `auto all` rows have a different cause.** They align `auto`(R2) onto `auto`(R1), which keeps the part
plus the turntable disc. Measured on the pre-isolation base `b3e18096` (worktree, same test file): `auto all`
places **nothing** (all edges rejected, test passes). The isolation merge changed `auto`(R1) from 49 091 to
49 341 points (+250) and `auto`(R3) from 89 504 to 89 689 (+185), both now with the `RaisedPlate` note; the
R1-R2 edge then enters the tree at 179° with score 0.006. The R2 clutter is not the cause: with R2 at 23 418
(base) and at 22 828 (with the rule) the row reads the same 179.26°.

**Experiments to isolate the cause** (second run, 2026-12-24 evening): disabling `give_back` in
`clear_table::isolate` (which returns the part's lowest rows) changes nothing — the row still reads 179.26°
Good. Setting `support: None` in `isolate` changes the R1-R3 edge state (Poor → Inconsistent) but the R1-R2
edge still enters the tree at 179.26°. The Align Pass row `auto R2 to R1` reads 179.74° Uncertain both at
the align-flip base and now (report 2026-12-22-align-flip.md §6); in Align All the edge verdict and
consistency decide whether it enters the tree, and the +250 points or the different table plane from
`clear_table::find` (vs the base's `find_support`) flip it from rejected to kept. Fixing it means changing
the clear-table route's effect on R1 and R3 — reverting finished isolate-flat work — or the align graph's
edge acceptance, which this job may not touch; recorded as an open issue (open-issues §2.10).

**Step 5 (report only): why 590 loose points turn Align round.** The candidates for R3 on R2 were printed
with `SCRAPER_CANDIDATES=1`, with and without the clutter (the rule off and on). See section 15.

## 15. Why 590 loose points (2.5 %) turn Align round by 177.5° (step 5, report only)

Candidates for `part R3 to R2`, printed with `SCRAPER_CANDIDATES=1` (`SCRAPER_ONLY="part R3 to R2"`),
release build. "With clutter" is the rule switched off (R2 keeps all 23 418 points); "without" is the rule
on (R2 keeps 22 828).

**With the clutter** (rule off): the best candidate is the wrong one.

| Candidate | Error | Score | Verdict | below_support | Note |
| --- | --- | --- | --- | --- | --- |
| best | 177.45° / 22.49 mm | 0.0006 | **Good** | 0.000/0.000 | WRONG AND SETTLED |
| right pose | 0.04° / 0.01 mm | 0.0734 | **Poor** | **0.026/0.026** | dropped by below_support |
| reference (truth) | 0.00° / 0.00 mm | 0.0757 | Poor | 0.026/0.026 | same |

**Without the clutter** (rule on): the right pose wins.

| Candidate | Error | Score | Verdict | below_support |
| --- | --- | --- | --- | --- |
| best = right pose | 0.03° / 0.01 mm | 0.2036 | Good | 0.000/0.000 |
| best 177° rival | 174.01° / 89.57 mm | 0.0004 | Good | 0.000/0.000 |
| reference (truth) | 0.00° / 0.00 mm | 0.2087 | Good | 0.000/0.000 |

**The cause.** The 590 loose points are marker stickers and turntable scraps 40-96 mm beside the part. At
the right pose they lie *below* the part's surface as seen from R3's side: the `estimated_conflict` /
`below_support` quality check (`crates/scancraft-align/src/quality.rs`) measures the share of surface one
scan puts above what the other shows there, and fires at 0.026 — over its limit — so the right pose is
judged **Poor**. The 177° flipped pose does not trigger the check (below 0.000: the clutter does not lie
under the flipped part) and stays **Good**. The aligner picks the best verdict, not the highest score, so a
Good at score 0.0006 beats a Poor at score 0.0734. 2.5 % of the points, all far from the part, decide the
verdict of the right pose.

**A possible fix** (in `scancraft-align`, not changed here): the `below_support` check should only count
points inside the overlapping region — surface one scan shows where the other has no data at all is not
"above" anything. The clutter is 40-96 mm from the part; restricting the check to points within the other
scan's silhouette (or within a few mm of its points) would keep the right pose Good with or without the
clutter. The isolation fix (section 14) removes the trigger instead.
