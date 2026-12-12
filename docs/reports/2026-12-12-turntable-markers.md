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
| held-13-s8 | 0.25° / 1.7 mm, table **5.8 %** | 0.25° / 1.6 mm, 0.0 % | 0.36° / 2.2 mm |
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
- **held-13-s8 FF:** 5.8 % of the fused points are table. The crop follows the table markers
  only once they say "moved" (5 frames). With steps, few new frames come in, so that takes a
  while.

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
