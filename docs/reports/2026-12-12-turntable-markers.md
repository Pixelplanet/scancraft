# Turntable scanning with markers on the turntable and on the table (2026-12-12)

Branch `agent/turntable-markers`, from `agent/integ-1211` (`fb4078a`). The user asked whether
turntable scanning works when marker stickers are in view both on the turntable and on the table
the turntable stands on. Handheld scanning had to stay as it is.

All numbers are from the simulator (`MockDevice` turntable scene, `MockMotion::table_markers`).
**No scanner was used.** The measuring tool is
`crates/scancraft-pipeline/examples/turntable_markers.rs`. Its result files are outside the repo,
in `C:\Projects\scancraft-eval\turntable-markers\` (the files there hold the numbers from before
the change; `after\` holds the numbers after it).

## 1. What happened before

The marker tracker built **one** map from every marker it saw. In a turntable pass, the
turntable's stickers turn with the object, while the table's stickers stand still in the sensor
frame. With both in view the tracker mixed the two rigid sets:

| Scene (91 frames, 2°/frame) | Mode | Before |
| --- | --- | --- |
| tripod, 26 table stickers (8-13 in view, more than the turntable's) | Turntable Marker FF | 0.49° / 3.4 mm, but map 15 + **10 table** markers |
| same | Turntable Marker Cross Lines (stand-in) | **stuck**: 176° off, 82 of 83 frames bad, map 0 + 61 |
| same | Global Marker capture (step 1) | stored map **1** turntable + **11** table markers (usable = true!) |
| held scanner, 26 table stickers | Marker Cross Lines | stuck (176°), map 0 + 67 |
| held scanner, 26 table stickers | GM capture | 5 turntable + 26 table markers |
| tripod, 13 / 26 table stickers, turned in 16° steps | Turntable Marker FF | stuck (160° / 176° off) |
| real speed (0.26°/frame, 150 frames), tripod-26 | Marker Cross Lines | stuck (38° off, 115 bad) |
| real speed, held-13 | Marker FF | 0.70° / 3.3 mm, but **22.5 %** of the fused points table, map 11 + 47 |
| real speed, held-13 | Marker Cross Lines | 6.2° / 30.8 mm, 69 of 150 frames lost |

Full-field HD survived on a tripod only because the depth's turntable crop and the
point-to-plane refinement held the pose. Laser modes take their pose from the markers alone, so
they broke. A Global Marker map captured on the turning turntable mostly held the table. It then
gave wrong poses in step 2 and passed the old "usable" check.

## 2. What changed

(Items 2, 4 and 6 were revised after a code review: see §7.)

**Two marker sets in turntable passes** (`crates/scancraft-markers/src/split.rs`, `SceneSplit`).
This applies only when Motion is Turntable (continuous or step), and only to Marker and Global
Marker tracking. Handheld passes build the same single map as before.

1. **The static set first.** The table's markers form their own map (the "scene", in the frame
   of the first sensor pose). Every frame is first fitted to it (at least 4 scene markers). Its
   markers come out of the frame before the object's pose is computed. In the camera view they
   are drawn as blue squares (`OverlayKind::Fixed`). With fewer than 4 in view, the scene
   markers are recognised at the predicted pose.
2. **Seeds from geometry.** The turntable region comes from the depth (`TurntableFilter`:
   plane, centre, radius) or, sooner, from the markers themselves. When the markers of a frame
   form two parallel layers at least 5 mm apart, the layer nearer the sensor is the turntable
   top (`marker_layers`). Markers more than 3 mm below the top are seeded as table markers.
   Markers on or above the top inside the radius are seeded as object markers. The zones are
   judged in the object's world frame, where the turntable's top and axis stay put while it
   turns. In the sensor frame, a held scanner's sway put far turntable stickers below the top.
   A region from the depth that carries fewer than 3 markers on its top is dropped after 5
   frames. A laser-mode region was once a plane tilted 47° through the vase.
3. **Motion decides, geometry only seeds.** A marker that is not decided yet is followed over a
   long baseline, in both the object's world and the table frame. Once it has moved 3 mm in one
   frame it gets a vote: object if it stayed within max(1.2 mm, a quarter of the other distance)
   in the object's world, table if it stayed that still in the table frame. Two votes and twice
   the other side decide. Small frame-to-frame steps (0.14-0.26°/frame at the real turntable
   speed) never decide by themselves. A marker found static is moved from the object map to
   the scene map, with a "relabelled" count.
4. **Two-set guard.** After the fit, the markers the fit left unmatched are checked for a
   second rigid group (at least 4, as tight as a fixed pose, at a pose at least 3 mm / 1° apart).
   In a turntable pass, the group that keeps the table still is moved to the scene map. In a
   handheld pass nothing changes; it is only reported (`two_sets`, at least 3 of the last 8
   checks).
5. **Waiting for the region**, at most 12 frames, and only while the frame's markers do not
   settle it themselves: two layers give the region at once, and markers on one plane need none.
   Waiting regardless cost a turntable turned in steps its first two steps.
6. **Held scanner.** Once the table's markers say the scanner moved (mean shift above 3 mm or
   1°, 5 frames in a row), the depth's turntable crop follows them
   (`DepthSource::set_sensor_motion`). The crop was set in the first frames. Before this, a held
   scanner let the table into the object, 22.5 % in the run above. A tripod's fit noise never
   moves the crop. The shift is judged at the markers, not at the sensor: a fit on three far
   markers tilted 2.5°, which is 20 mm at the sensor.
7. **Global Marker capture.** `markers_only` now runs the depth's region stage too, so a map
   captured on the turning turntable holds the turntable only.
   `StoredMarkerMap::doubtful` flags a capture whose frames disagreed. It is judged before
   refining (RMS before refining > 0.9 mm, or more than 40 % of 8+ markers pruned), because the
   RMS after refining was 0.024 mm on the bad map above.

The tracker's report carries `SplitReport` (table / turntable markers in the frame, scene size,
scanner moved, waiting for the region, relabelled). The pipeline's `ImageOverlay` carries
`MarkerSets` and `two_groups` for the app.

## 3. Measured after the change

Simulator scenes: `tripod|held-<n table stickers>[-s<k> turn every k frames][-d<deg per
frame>][-usb]`. Limits for "bad": more than 1° or 5 mm off the truth. "map" = markers on a true
turntable sticker + others. "table" = share of the fused points off the turntable.

### 91 frames at 2°/frame (`after\run91.txt`)

| Scene | Turntable Marker FF | Turntable GM FF | Turntable Marker Cross | GM capture (step 1) | GM step 2 on it, Turntable |
| --- | --- | --- | --- | --- | --- |
| tripod-0 | 0.49° / 3.3 mm, 15+1 | same | 0.48° / 3.3 mm | 15+0, 0.393 → 0.127 mm | 0.35° / 2.0 mm |
| tripod-13 | 0.49° / 3.3 mm, 15+1 | same | 0.48° / 3.3 mm | 15+0 | 0.35° / 2.0 mm |
| tripod-26 | 0.48° / 3.3 mm, **15+1** (was 15+10) | same | **0.47° / 3.3 mm** (was stuck) | **15+0** (was 1+11) | 0.34° / 2.0 mm |
| held-0 | 0.29° / 2.1 mm, 16+0 | same | 0.29° / 2.1 mm | 16+0, 91 of 91 fixed | 0.30° / 1.7 mm |
| held-13 | 0.29° / 2.1 mm, 15+1 | same | 0.29° / 2.1 mm (1 lost) | 15+0 | 0.30° / 1.7 mm |
| held-26 | 0.29° / 2.1 mm, 15+1 | same | **0.29° / 2.1 mm** (was stuck) | **15+0** (was 5+26) | 0.30° / 1.7 mm |

No bad frames in any of these runs. The table share is 0.0 % everywhere except tripod-26 GM
step 2, at 0.5 %. The "+1" in the maps was there before the change as well, also without table
markers (tripod-0). The tripod-0 and held-0 rows match the numbers from before the change, so the change
costs nothing where no table markers are in view.

### Turned in 16° steps (`after\run91-steps.txt`, every 8th frame new)

| Scene | Turntable Marker FF | Marker Cross | GM step 2 |
| --- | --- | --- | --- |
| tripod-0-s8 | 12 tracked, 0.26° / 1.8 mm | 10 tracked, 0.22° / 1.4 mm | 0.17° / 1.1 mm |
| tripod-13-s8 | same (was **stuck**, 160°) | same (was stuck) | same |
| tripod-26-s8 | same (was **stuck**, 176°) | same (was stuck) | same |
| held-13-s8 | 0.25° / 1.7 mm, table **5.8 %** (0.0 % after §7) | 0.25° / 1.6 mm, 0.0 % | 0.36° / 2.2 mm |
| held-26-s8 | 0.25° / 1.7 mm, 0.0 % | 0.25° / 1.6 mm | 0.36° / 2.2 mm |

### Real turntable speed (`after\real-speed*.txt`)

150 frames at the measured real turntable speed: 0.26°/frame on Wi-Fi Full-field, 0.14°/frame
over USB. The held scanner sways up to 15° in the simulator.

| Scene | Turntable Marker FF | Turntable Marker Cross | GM capture → step 2 |
| --- | --- | --- | --- |
| tripod-0-d0.26 | 0.26° / 1.3 mm (as before) | 0.18° / 0.9 mm, 42 lost (as before) | 8+0 → 0.18° / 0.9 mm |
| tripod-13-d0.26 | 0.26° / 1.3 mm (before 0.61° / 2.5 mm, map 10+5) | 0.18° / 0.9 mm, 42 lost (before 0.28°, 29 lost: the same 42 as without table markers; the table markers had kept some frames) | 8+0 → 0.18° / 0.9 mm |
| tripod-26-d0.26 | 0.27° / 1.5 mm, map 10+2 (before 0.78° / 3.3 mm, 10+11) | **0.27° / 1.5 mm, 0 lost** (before stuck, 38° off) | 10+0 → 0.32° / 1.9 mm |
| held-0-d0.26 | 0.46° / 2.7 mm, table **22.8 %** (before 22.8 %: no table markers to follow) | 0.46° / 2.7 mm | 12+1 → 0.34° / 2.0 mm |
| held-13-d0.26 | 0.49° / 2.9 mm, table **0.0 %** (before 22.5 %, map 11+47) | **0.49° / 2.9 mm, 0 lost** (before 6.2° / 30.8 mm, 69 lost) | 12+1 → 0.36° / 2.1 mm |
| held-26-d0.26 | 0.50° / 2.9 mm, 0.0 % | 0.50° / 2.9 mm, 0 lost | 12+1 → 0.33° / 1.9 mm |
| tripod-26-d0.14-usb | 0.19° / 1.0 mm, map 9+1 (Marker and GM) | | |
| held-13-d0.14-usb | 0.62° / 3.1 mm, 0.0 % (Marker and GM) | | |
| held-26-d0.14-usb | 0.62° / 3.1 mm, 0.0 % (Marker and GM) | | |

Laser modes at their real speed (0.06°/frame, 300 frames, `after\real-speed-laser.txt`), Marker
Cross Lines stand-in:

- tripod-26: 0.16° / 0.9 mm, 0 lost, map 9+1.
- held-13: 0.48° / 2.5 mm, 0 lost, map 9+2, table 0.0 %.

### Handheld (unchanged, as intended)

Handheld Marker passes give the same numbers as before, to the digit. tripod-13 Handheld Marker
FF is 4.21° / 21.5 mm, and tripod-26 Handheld is stuck at 180°. A handheld pass over a turning
turntable with table markers is a wrong setting, and it stays wrong. The app now says so (§4).
The existing turntable and handheld tests (`mock_turntable`, `laser_pose_led`,
`global_marker_map`, app tests) are unchanged and pass.

### Tests

- `crates/scancraft-pipeline/tests/turntable_table_markers.rs`: five simulator tests with
  pose-error limits against the truth (0.8°, 5 mm, the map at least 8 turntable stickers and at
  most 1 other marker):
  - Marker and Global Marker × Continuous and Step, plus the Cross Lines stand-in, with 26
    table stickers. Measured 0.36° / 2.5 mm.
  - 16° steps, FF and Cross. Measured 0.26° / 1.8 mm.
  - A held scanner: table share < 2 %, "scanner moved" seen. Measured 0.29° / 2.1 mm, 0.0 %.
  - A GM capture on the turning turntable: at least 12 turntable markers, 0 others, not
    doubtful, step 2 follows. Measured 15 + 0, 0.35° / 2.0 mm.
  - A handheld pass flags two groups, and a turntable-only scene does not.
- `split.rs` unit tests:
  - zones;
  - long-baseline motion labels a marker, small steps do not;
  - two marker layers give the turntable top, and one layer gives nothing to wait for.
- App: `marker_passes_say_what_the_marker_groups_need`.

Runs on this branch (release for the simulator crates):

- `scancraft-markers`: 61 passed.
- `scancraft-pipeline`: 26 unit tests passed (2 ignored), plus integration tests:
  `global_marker_map` 2 (1 ignored), `laser_metro_prepared` 2, `laser_pose_led` 3,
  `mock_turntable` 4, `parallel_frames` 1, `turntable_table_markers` 5.
- `scancraft-slam`: 65 passed.
- `scancraft-driver --lib -- --skip discovery`: 61 passed.
- `cargo test -p scancraft --bins`: 601 passed, 24 ignored, 3 failed. The failures were
  simulator capture tests waiting on the worker, a different three in each of two full runs, run
  while the PC was loaded. Each passes when run alone, twice.

## 4. What the app tells the user

- **Camera view:** table markers under a turntable are drawn as **blue squares** (the theme's
  accent colour). Markers that carry the pose are green rings. The legend gains "N table". Its
  tooltip says the table markers are recognised and kept out of the object's pose and map.
- **Viewport pill**, turntable marker passes:
  - "Finding the turntable · keep it and the object in view". Shown while the split waits for
    the region, at most 12 frames.
  - "Only table markers in view · aim at the turntable's markers". Shown when there is no pose,
    fewer than 4 turntable markers and at least 3 table markers are in view.
  - "Scanner moved · the turntable area follows the table markers". A hint after what tracking
    says, shown when a held or knocked scanner was seen.
- **Handheld marker passes:** "Markers move in two groups · for a turntable set Motion to
  Turntable" (a hint).
- **Scan Setup, Motion tip:** put stickers on the turntable top in an irregular pattern; table
  markers may stay and show as blue squares.
- **Global Marker capture saved:** when the capture is doubtful, a warning names how many
  markers were seen only once and how well the frames agreed before refining, and suggests
  capturing again with Motion: Turntable.

## 5. Limits and open points

- **Color / Feature tracking on the turntable** do not use the split: the split works on markers.
  Turntable Color on tripod-26 still gives 74 bad frames in the simulator, because Color uses
  the whole image, table included. That is a separate fix. It is also the precondition for
  turning the object by hand later.
- **Laser modes:** the region from the depth can be wrong, a tilted plane through the object.
  It is then dropped, or replaced by the markers' two layers. With one layer only, motion alone
  decides, after a few frames.
- **A held scanner without table markers** keeps the region where the first frames put it.
  Nothing tells the scanner moved.
- **Seeded maps** (continuing an old pass whose map already holds table markers) are cleaned
  only by the two-set guard and the motion votes. They are not re-split from geometry.
- **A turntable as thin as a sticker** (top less than about 3-5 mm above the table): no
  geometry, motion alone decides. Expected to work but not measured.
- **Simulator caveats:**
  - Still frames in step mode are byte-identical and skipped as repeated IR. A real scanner's
    still frames differ by noise and are tracked as frames without motion.
  - The Cross Lines case uses a stand-in depth source, not the real laser triangulation.
  - Laser frame loss at the real turntable speed (42 lost of 150 on tripod-0, same as before the
    change) is a separate issue.
- **held-13-s8 FF:** 5.8 % of the fused points were table. Fixed by the review round (§7):
  the cause was a scene map polluted with copies of the table stickers, not the 3 mm limit.

## 6. Live test plan (USB first, then Wi-Fi)

**Setup:**

- Turntable on the desk. 8-15 marker stickers on the turntable top, in an irregular pattern
  (not a ring of equal spacing), some near the edge.
- 10-20 stickers on the desk around the turntable, within the scanner's view, so that table and
  turntable stickers are in view together.
- The object in the middle; a matte one is fine.
- The scanner on a tripod first, 30-40° down onto the turntable, at the working distance.

**Over USB** (the user's link of choice; one client at a time, the app only):

1. **Full-field HD, Marker, Motion: Turntable (continuous)**, one full turn.
   - Camera view: the desk stickers turn into blue squares within the first second, and the
     turntable stickers stay green.
   - The pill: "Finding the turntable" at most briefly, no "Tracking lost".
   - The merged pass: no desk in the cloud, and the object closes after 360°.
2. The same with **Motion: Turntable (step)**: turn by hand in about 20-30° steps and stop
   between them. Check that every step is tracked and that nothing is fused twice at the same
   place.
3. **Global Marker:**
   - Capture the map on the turning turntable with Motion: Turntable. The save message must not
     carry the "check it" warning, and the marker count should be about the number of turntable
     stickers, not more.
   - Step 2 on that map: same checks as 1.
4. **Cross Lines (and the other laser-line modes) + Marker, Motion: Turntable:** same checks as 1. These are
   the modes that were stuck before.
5. **Held scanner:** take the scanner off the tripod and hold it still-ish while the turntable
   turns. Expected:
   - "Scanner moved" appears as a hint.
   - Tracking stays.
   - The cloud has no desk ring.
6. **Wrong setting on purpose:** Motion: Handheld with the turntable turning. Expected: "Markers
   move in two groups · for a turntable set Motion to Turntable". The scan itself will be bad;
   that is known.
7. **Handheld check:** a normal handheld marker scan of a static object on the desk. It must
   behave exactly as before, with no blue squares and no new pills.

**Then the same over Wi-Fi.** Use steps 1, 3 and 4, since Wi-Fi runs the slower frame rate of
the laser modes. Then compare the pass's `tracking.csv` / lost-frame counts with the USB run.

What to bring back:

- The project folders, or only the `capture.json` / `tracking.csv` of each pass.
- A screenshot of the camera view with blue squares.
- Anything where desk stickers stayed amber or green, or turntable stickers turned blue.

## 7. Review fixes (2026-12-12, later)

A code review of the change raised seven points. Each is below with its verdict and what was
done. All new numbers are from the simulator, as before. Result files are in
`C:\Projects\scancraft-eval\turntable-markers\after-review\`.
`diff-vs-before-review.txt` there compares every Marker / GM line with `after\`.

1. **A top taken from the marker layers can be a face of the object** (high). **Confirmed.**
   Example: a box top with 4-5 stickers, 50 mm over a turntable with 6. `marker_layers` took the
   box top for the turntable top, and the turntable's stickers became scene markers for good.
   The scene pose then followed the turntable.
   - **Fixed where the depth gives a region** (Full-field HD, VCSEL, Hybrid, and the Global
     Marker capture, which now runs the region stage):
     - The depth's region now replaces a region from the markers. Before, `set_region` only
       filled an empty one.
     - Scene markers and candidates seeded from the layers are flagged. Once the depth's region
       is confirmed, any of them it puts on or above the turntable top leave the scene.
     - With fewer than 4 scene markers left, the scene pose starts again.
     - Tests: `layer_seeds_on_a_box_top_leave_the_scene_when_the_depth_region_comes` (split) and
       `stickers_on_a_box_top_do_not_turn_the_turntables_markers_into_table_markers` (tracker,
       rendered IR pairs, depth region from frame 3). The tracker test fails on the code
       before the fix.
   - **Not fixed without a depth region** (laser lines, where it often fails). From markers
     alone, two situations look the same. In both, one rigid set of markers moves in the sensor
     frame:
     - a tripod over a turning turntable whose top was taken for the table;
     - a held scanner swaying over a still turntable.

     I first made these seeds soft, so that motion decides. In held laser runs that put 4 table
     markers into the object map (`held-26-s8` Cross, map 16+4), and the fused points halved.
     So the seeds stay hard there. This is a known limit: in laser modes, objects with 3 or
     more stickers on a face parallel to the turntable.
   - "Prefer the lower layer" is refuted. In the normal case (turntable top over the table) the
     lower layer is the table. Every turntable sticker would then lie above the "top", and the
     table's stickers would land on it.
2. **The first frame waits for good with 3 stickers in the cylinder** (medium). **Confirmed.**
   Finding 5 is the same issue.
   - The first map now takes markers in tiers:
     1. the Object / Unknown markers;
     2. if those are fewer than 4, also the new zone `Zone::Rim` (level with the confirmed top,
        outside the object's cylinder);
     3. after `FIRST_FRAME_WAIT` (12) frames, every marker not known to be the table's.
   - Test: `a_small_object_with_three_stickers_in_its_cylinder_starts_on_the_rim_markers`.
     There are 3 stickers inside a 40 mm cylinder, 4 near the rim and 6 on the table. The pass
     starts on frame 1. 28 of 30 frames are fixed within 0.5° / 2 mm, and the map holds
     turntable stickers only. It fails before the fix.
3. **Without a region, a weak turntable group could not take the pose back** (medium).
   **Confirmed.**
   - The group that carries the pose is now taken for the table's in either of two cases:
     - the other group has `reloc_min_inliers` (6) markers, as before;
     - the other group has 4-5 markers that are the same map markers (at least 3 shared) in
       `TWO_SET_FRAMES` (5) checks in a row.
   - Test: `without_a_region_a_weak_turntable_group_takes_the_pose_back_from_more_table_markers`.
     It uses one marker layer (a thin turntable), 5 turntable and 8 table stickers. Relabelled
     after 7 frames, then within 0.5° / 2 mm. It fails before the fix: the pass stays at "no
     motion".
4. **Scanner motion was compensated only above 3 mm / 1°, and switched off after one quiet
   frame** (medium). **Confirmed as stated; refuted as the cause of the 5.8 %.**
   - Fix:
     - `scene_motion` now returns the measured scene pose from the first frame it is measured
       (at least 4 markers, RMS 1 mm or less), however small.
     - The "Scanner moved" flag has hysteresis: in after 5 frames beyond 3 mm / 1°, out after 5
       frames within 1 mm / 0.3°.
   - That alone left held-13-s8 at 5.8 %. The trace showed the real cause: while the held
     scanner moved with fewer than 4 table markers in view, the scene pose was stale.
     - New table stickers were added to the scene at positions computed with that stale pose
       (40 scene markers for 13 stickers).
     - Once the hand had moved beyond the near search's 8 mm gate, the scene fit never found
       the table again. This showed up after the first fix: with no polluted copies left to
       fit, held-13 at real speed in Global Marker step 2 went from 0.0 to 3.5 % table.
   - Two more fixes:
     - After the scanner moved, a frame with a stale scene pose neither adds scene markers nor
       gives motion votes (`table_frame_valid`).
     - A moved scanner whose near scene fit fails is located again in the whole scene map
       (global registration, at least 4 inliers).
   - Results: held-13-s8 FF and GM 5.8 → **0.0 %**; held-13-d0.26 GM step 2 stays 0.0 %.
   - Test: `scene_motion_is_applied_however_small_and_the_moved_flag_has_hysteresis` covers
     the 2 mm compensation, the hysteresis, no growth with a stale pose, and relocation after
     a 25 mm jump. The last two asserts fail without their fixes.
5. **A pass with no table markers could fail to start** (medium). Same as 2. **Confirmed and
   fixed.**
6. **A Global Marker capture can drop the turntable's markers when the object has stickers on a
   flat top** (medium). **Confirmed and fixed by 1.** The capture runs the depth's region stage,
   so the region is there from frame 3, and it re-judges the layer seeds.
7. **The two-set search ran every frame in Global Marker step 2, where its result is thrown
   away** (medium). **Confirmed.**
   - It now runs every frame only in a turntable pass that builds its map, and never on a
     stored map (`two_set_check_due`, tested).
   - Measured the search (`two_set_search_cost`, ignored test, release), with 299 targets and
     sources that have no partner:

     | Sources | Cost |
     | --- | --- |
     | 6 | 2.6 ms |
     | 10 | 8.5 ms |
     | 20 | 50 ms |

     The handheld hint did that every fourth frame. It is now bounded (`TwoSetLimits`):
     - handheld hint: at most 120 targets and 12 sources, 1.5 ms or less;
     - turntable passes: at most 150 targets and 16 sources, 0.1 ms with the simulator's
       15-30 markers.
8. **Checked and fine** (info). Agreed. The pipeline, slam, driver and app suites were re-run
   (below).

**Measured after the review fixes** (all Marker / GM lines of §3 re-run):
- Every Turntable line is unchanged in pose error, bad and lost frames and map.
- The table share changed in two places:
  - held-13-s8 FF / GM: 5.8 → 0.0 %;
  - tripod-26 GM step 2: 0.5 → 0.0 %.
- Held laser runs fuse 6-12 % fewer points, because the crop now follows the table markers in
  every frame. The vase error is unchanged (held-13-d0.06 Cross: 0.14 / 0.25 mm, was
  0.14 / 0.28 mm).
- The Handheld lines are unchanged.

**One existing assertion changed:** in `zones_follow_the_turntable_top_and_the_cylinder`, a
marker level with the top outside the cylinder is now `Zone::Rim`, not `Zone::Unclear`. A
marker above the top outside the cylinder stays `Unclear` (new assert).

**Runs on this branch after the fixes:**
- `scancraft-markers`: 67 passed, 1 ignored (the cost measurement).
- `scancraft-pipeline`:
  - 26 unit tests passed, 2 ignored;
  - integration tests: `global_marker_map` 2 (1 ignored), `laser_metro_prepared` 2,
    `laser_pose_led` 3, `mock_turntable` 4, `parallel_frames` 1, `turntable_table_markers` 5.
- `scancraft-slam`: 65 passed.
- `scancraft-driver --lib -- --skip discovery`: 61 passed.
- `cargo test -p scancraft --bins`: 601 passed, 24 ignored, 3 failed under load. These were
  the known simulator capture tests, and each passed when run alone.

**Live test plan addition (§6):** put 4 or more stickers on the top of a box-shaped object.
- Full-field HD: within the first second the turntable's stickers must stay green, not turn
  blue.
- Cross Lines: they may turn blue. That is the known limit above; tracking then runs on the
  box top alone.
