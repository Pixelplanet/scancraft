# Feedback from the six-pass scan, 2026-12-12

Baseline c641585. All recording measurements use a private copy and the logged frames.
Frame numbers refer to the live CSV unless stated otherwise. Replay matches by device
timestamp because the raw recording includes skipped frames. Counts in the tracking
log are running voxels, distinct from the final exported surface after filtering.

## 1. Cross Lines stopped adding points

Pass 4 replay matched all 1,123 states and poses (maximum translation and rotation
differences both zero to three decimal places). Frame 500 was the last with new
points. The model stayed at 11,043 through frame 1127 while the pose translation
at frames 566 and 1127 changed from z = 56.66 to 160.29 mm. Of the 627 remaining
frames, 607 still reported tracking with zero inliers.

Temporary counters either side of TurntableFilter showed 1,094 crops. The final
494 were all empty despite means of 1,837 and 1,859 input points in the last
200- and 94-frame blocks. The fitted normal (0.269, -0.928, 0.258) even fell
below the configured 0.3 up preference. The plane search can return a nonpreferred
face. The resulting cylinder had radius 58.9 and height 29.3 mm. All 19 saved
object markers were below that plane. Fixed marker poses still update on empty
frames. The laser path already stores eligible frames between keyframes.

Marker-led laser fusion now cuts after the marker fit. See Review fixes for the
subsequent change to non-fixed poses and lower support detection. A consensus plane from
at least four stationary stickers can replace a contradictory face for fusion
without feeding it back into marker classification. Keep explicit dimensions.
The regression places the part beyond a falsely fitted vertical face and checks
that table points remain excluded.

After the first correction, pass 4 finished at 116,049 points with one lost frame. The last
row added 43 voxels (115,978 running total). Against live, median pose change was
0 mm, maximum 4.290 mm / 0.981 degrees, with 15 changed states. A table plane is
a lower bound. Check for inclusion of the rotating support on the actual part.

## 2. Simultaneous scanner motion and rotation

In pass 6 the first stripes produced a 79.6 mm radius and 82.5 mm ceiling.
Crops 600–799 retained a mean 295 of 2,223 points and 74 were empty. Pass 5
had a 56.2 mm radius and 72.3 mm ceiling. It also lost 173 frames and saved
only five map markers. A crop in the table frame can miss a part rotating
off-centre and can lag a moving scanner as stationary stickers leave the view.

The marker laser path now anchors the crop at the first fixed pose and transforms
points with the current object pose. This includes seeded maps. Partial stripes
get a second margin on the unseen side and an automatic height at least as large
as the configured maximum radius. User dimensions still win. The regression
moves both the sensor and platter with a nonidentity starting pose.

Slow turning has a separate failure mode. Updating an ambiguous map pulls moving
stickers toward the table fit before groups separate. With five moving and eight
stationary stickers at 0.06 degrees/frame the old code had 1.103 degrees maximum
error in the final 50 frames. Keep the ambiguous baseline and require one degree
of relative angular travel on a recurring weak group instead of five consecutive
fits. Three common marker IDs establish continuity across short gaps. The test
now passes below one degree. A 180-frame handheld orbit over a static set never
suggests Turntable. The existing per-marker displacement vote in split.rs already
measures motion from the first sighting. The consecutive-fit gate was in tracker.rs.

### Replay with Motion as captured

The three columns within each comparison follow baseline, first round
(52bac4b) and reviewed code (50600dc). Dashes indicate unreported values.

| Pass | Baseline points | First points | Reviewed points | Lost | Tracking with zero inliers |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 | - | - | 117,252 | - / - / 52 | - / - / 20 |
| 2 | - | - | 263,663 | - / - / 8 | - / - / 2 |
| 3 | - | - | 56,459 | - / - / 2 | - / - / 0 |
| 4 | 11,043 | 116,080 | 116,041 | 13 / 0 / 0 | 623 / 0 / 0 |
| 5 | 67,361 | 95,748 | 95,297 | 173 / 20 / 25 | 0 / 0 / 0 |
| 6 | 82,271 | 143,146 | 188,593 | 27 / 1 / 1 | 172 / 150 / 1 |

Passes 1-3 matched the live poses and states on all comparable frames.
For passes 4-6 median translation differences against live were 5.027,
226.603 and 2.274 mm. Pass 5 followed a different trajectory.

Cropping before registration changes both the ICP input and the resulting
voxel sampling. Pass 4 lost 39 points (0.03%) with unchanged states and
still added 36 voxels on the last row. Pass 5 lost 451 points (0.47%).
On the five additional lost rows (132, 134, 136, 578 and 580), inlier
counts fell from 143, 327, 343, 47 and 51 to 135, 129, 138, 0 and 0.
None was previously a keyframe. Keeping the crop avoids relying on
out-of-volume stripes for registration. The lower support correction
described below recovered substantial coverage on pass 6.

For an independent check, register passes 4 and 5 separately to pass 6
(proper principal-axis starts, 40 iterations of point ICP trimmed at 78%,
every 95th source and 10th target, then measure all points).

| Median nearest distance (mm) | First | Reviewed |
| --- | ---: | ---: |
| 4 to 6 | 0.61 | 0.67 |
| 6 to 4 | 0.88 | 1.28 |
| 5 to 6 | 0.31 | 0.30 |
| 6 to 5 | 0.49 | 0.60 |

The target itself changed by 45,447 points. Reverse distances now include
more of pass 6, including surfaces with weak overlap. The changed target
also changes the fitted transform. The larger reverse errors may reflect
extra coverage, unwanted support or pose error. There is no ground truth
to separate these effects. Check the back, base and double surfaces at both
speeds before judging the gain from point counts.

## 3. Colour after Stop and reopen

Pass 2 has 90 saved calibrated views and the manifest references them. A grey
surface.ply alongside this recording is unused. project::load only takes that
file for an imported pass. The worker colours live increments, then Stop
(take_tracker_state) and project::rebuild replace them with tracker geometry.
The default Lit shader also replaces vertex RGB with the body colour.

Reproject the saved views in pass coordinates before project placement, including
rebuilds and clean/reset. One visible RGB pass defaults to Scanner colour
once the background projection completes, except during capture and Clean previews. A
manual shading choice and the Align comparison colours still take priority.
Projection adds work when a layer is rebuilt. The simulator stop/save/reopen/
selection test passes. The ignored stored_colour_project test on the copied
project found 31,546 of 263,663 points with |red − blue| above 40. Check the
single visible pass after reopening, then switch to Shaded and back.

## 4. Browser and Rename Pass

The Browser stays 248 pt wide. The free view and navigation bar both
clear the wider of the Browser and camera preview. The inspector stays
above a wider preview. The 1440 × 900 layout test checks the actual Browser
rectangle, the wider preview and the free-view centre.

The pass row previously folded on double-click. Use its arrow to fold. The row
now opens Rename Pass on double-click, the context menu offers it, and F2 acts
on a selected pass. Trim input and reject empty or case-insensitive duplicate
names. New captures avoid exact name collisions. Use existing snapshot and
project name fields. The validation/undo/redo/save regression passed. Check
keyboard focus, Cancel, and long labels interactively.

## 5. Connect

The ribbon had a second simulator route and startup with no destination left
the list empty until Find Scanners. Remove the Simulator group and launch
the existing asynchronous discovery from desktop startup. Explicit CLI
destinations retain their previous behavior. The mock-only registry test
observes discovery in flight and one simulator after completion, with no
connection attempt and no simulator shortcut. Verify on startup with a real
device that it appears and stays disconnected until Connect.

## First-round verification for items 1–5

Release tests for scancraft, scancraft-pipeline and scancraft-markers passed
(619 including app end-to-end, 45 including pipeline integrations, 69 marker
tests). The additional private project colour check passed separately. The
release workspace check with all targets finished without warnings. No live
scanner session or interactive GUI run. Replaying a recording for measurement
does not overwrite or repair an existing saved pass.

## 6. Auto implementation design (follow-up, before implementation)

Use the discard option. Start with the normal handheld path and observe calibrated
marker constellations. Require repeated evidence of two independent fits moving
relative to one another. On confirmation, roll back only the current capture
to its starting keyframe count. Drop provisional colour, pending depth, overlay
and marker observations, preserve the calibration, prior sessions and any
original seed or fixed map, then start the normal turntable filter and splitter.
Keep the switch one-way. No raw recording or parallel fusion required. Save
the decision with the session, keep the old tracking rows for diagnostics,
and use the resolved motion for continuing the pass. Manual selections bypass
detection. No Bluetooth turntable commands.


### Detection and evidence

Handheld tracking can lock onto stationary stickers while the part turns.
Scan Setup now defaults to Auto for Marker and Global Marker. Manual Handheld,
Turntable and Step bypass detection. Every fourth fresh IR pair is sampled
against up to two views of at most 24 stickers. Both rigid fits need at least
four matches. Three observations must agree on at least three stickers per
group with at least 3 mm of relative displacement and 1–120 degrees of
relative rotation. A matching reference stays available for slow starts.
The switch drops the deciding frame and the provisional model. The next
frame enters turntable processing. The segment records the device timestamp
for replay. Continue uses Turntable once detection has succeeded.

Offline replay on a private copy with Motion changed to Auto gave these
results. Frame numbers refer to the live log, matched by device time.

| Pass | Switch frame | Elapsed ms | Lost first / reviewed | Points first / reviewed |
| --- | ---: | ---: | ---: | ---: |
| 1 | none | - | 52 / 52 | 117,252 / 117,252 |
| 2 | none | - | 8 / 8 | 263,663 / 263,663 |
| 3 | 41 | 1,144 | 20 / 15 | 44,938 / 68,228 |
| 4 | 41 | 1,122 | 4 / 4 | 131,059 / 130,939 |
| 5 | 41 | 1,127 | 8 / 4 | 97,801 / 120,470 |
| 6 | 26 | 588 | 0 / 0 | 100,955 / 165,873 |

Switch timing was unchanged. Passes 1 and 2 stayed handheld. Pass 4
retained 120 fewer points (0.09%) with identical tracking states after
the crop and fit changes. The switch discards provisional geometry and
starts a new trajectory, so point totals can differ from manual Turntable
even with fewer lost frames. On pass 6 Auto retained 22,720 fewer points
than manual. Tracking rows with zero inliers fell from 7 to 0 on Auto
pass 5 and from 148 to 0 on Auto pass 6.

### Regression checks

The delayed-motion test holds still for 180 frames and then turns at 0.01
degrees per frame with a moving sensor. Initially the noisy combined fit
expired the baseline before separate fits emerged. Retaining correspondences
through that interval while rejecting noisy votes produced a switch at
frame index 604 (4.24 degrees). Tests also cover replay at a saved boundary,
the recording-disabled worker, prior-session rollback, Global Marker map
handles, UI replacement and manual overrides.

The generic driver queue test failed repeatedly because generating test data
between pushes let the writer drain the queue. Prepare the same 16 MiB burst
before timing the pushes. Assertions and production recording code are unchanged.

First-round release run across scancraft, scancraft-driver, scancraft-markers,
scancraft-pipeline and scancraft-slam passed (869 passed, 29 ignored).
The release workspace check with all targets completed without warnings.

### Scanner checks

Start still with four or more irregularly placed stickers visible on each
of the platter and stationary table. Turn slowly, then repeat at speed.
Expect one restart and no stationary points carried over. Stop, reopen and
continue the pass, checking colour, alignment and the base. Also try a
handheld orbit over a static part. Use Turntable explicitly when only the
part has stickers or the two groups are seldom visible together. A late
switch discards more work. Live hardware and the interactive UI remain
untested.

## Review fixes

All ten high and medium findings were confirmed. Each regression failed on the
pre-fix logic. For F7 the original comparison was extracted into a function
to feed it inconsistent rigid fits directly.

| Finding | Change and regression |
| --- | --- |
| colour-1 | Continue restarted recorder ids. Assign ids on append and name JPEGs by manifest index. The test captures twice, saves, loads, compares each JPEG and pose and checks the rebuilt colours against both sessions. For duplicate legacy filenames, warn in the log and keep only the last pose. Overwritten JPEGs cannot be restored. |
| F1 | The deferred laser filter exposed all stripes to registration on Prior and missing poses. Use the object crop on a fixed fit and the original motion-compensated volume otherwise. Without a region there are no stripes to register. Both hints are tested with a dense cross outside the volume. |
| F2 | Ambiguous split fits froze both the baseline and observation counts. Count each sighting without moving the baseline. A one-layer Global Marker capture now survives phase-one refinement and pruning. |
| rename-not-dirty | Rename advances the edit generation. The history and save test starts clean and checks the dirty flag. |
| free-view-ignores-wide-preview | The free rectangle now clears both left cards. The fit and picking test checks the wider Camera View edge. |
| colour-2 | Three synchronous projections occurred in the Stop and Clean test. Queue pass-local projection off the UI thread, defer until worker drain and publish only to the requesting layer. Batch four views at a time in recording order and rebuild colour passes sequentially on open. The regression counts projection calls on the caller thread and checks the eventual colour. The private colour check still found 31,546 chromatic points. |
| colour-3 | Default shading stays lit for removal and isolation previews. The regression opens an Outliers proposal over a colour pass. Explicit shading choices still win. |
| F7 | Two unrelated fits sharing three ids could relabel the platter. Require three low-error fits, refresh ids, check axis, direction and rate and retain the one-degree travel threshold. Alternating axes fail confirmation. The slow-turn regression still passes. |
| auto-switch-after-stop-wipes-session | The worker can drain frames after Stop. Check the update channel at the decision boundary. The test closes it immediately before the same frame that switches a control run and checks the model survives. An empty late refresh also loses reference and merge eligibility. |
| auto-unresolved-continue-mixes-frames | Resolve unswitched Auto to Handheld on Stop and when continuing older passes. The simulator captures and continues and checks session agreement. |

### Why the fallback crop matters

Skipping all non-fixed laser frames prevented raw scene fusion but left only one
stored frame and zero final points on captured pass 5. The first fallback,
using only the original table-relative volume, recovered 54,000 points.
Even using the last object angle and allowing the extra stripe margin left
only the round end. The longest principal-axis spans (1st to 99th
percentile) were 70 and 65 mm on passes 5 and 6, versus 105 mm on each in
the first round. This was visible in the point plots despite high point counts.

Offline inspection of the marker positions explained why. At processed frame
10 on pass 5, ten of sixteen scene stickers supported a plane about 64 mm
below the depth cylinder centre, tilted about 28 degrees from the depth
plane. At frame 20 on pass 6 all thirteen scene stickers agreed on a plane
about 52 mm lower, nearly parallel to the depth plane. Neither met the old
30-degree gate. This is measured evidence of the parallel-face case discussed
under F5, even though the original angle-only correction did not promise to
handle it.

Use the scene stickers even between fixed fits. In addition to the tilted
plane check, accept a lower support if a strict majority of at least six
stickers agree, none is more than 2 mm below it, and the original centre is
over 10 mm above it. Both paths check lateral span. Retain the last fixed
platter angle relative to the table and compensate scanner motion during
marker gaps. Before the first fix the fallback uses the table frame. The
crop stays separate from marker classification. A regression covers a
parallel face and a contradictory lower sticker.

### Lower-severity findings

| Finding | Disposition |
| --- | --- |
| startup-discovery-overwrites-status | Startup searches quietly. A completion only replaces the search message, and the reported count excludes the simulator. The startup test preserves an error. |
| recording-pill-uses-id | Use the Browser pass name, including renames and collision suffixes. |
| colour-4 | Deferred. An edited surface can be downsampled or otherwise replaced. Preserving occlusion after removal needs the original surface as an additional projection input or a reliable correspondence to it. Check hidden edges after isolating an object. |
| colour-5 | Deferred. Frame indices can repeat on Continue and RGB views need not coincide with a stored depth keyframe. Filtering by index alone can discard good views from another session. Add session and pose provenance before excluding discarded spans. |
| colour-6 | Automatic scanner colour only applies while idle, after projection completes. |
| F3 | Reject a proposed sticker plane unless its inliers span at least 10 mm transverse to a long chord. A near-collinear row is covered. |
| F4 | Retain rotating platter stripes by design. Clean can remove the support. |
| F6 | Deferred. Delayed first fixed poses can offset an off-axis crop. A pose at region estimation is not guaranteed. Recovering a reliable rotation axis needs additional motion history. Avoid tight manual radii in that case. |
| F8 | Exercise the production deferred filter in non-Auto laser integration scenes too. |
| mixed-settings-after-switch | Store the resolved motion, normalise earlier Auto segments for comparison and suppress a card mismatch due solely to Auto. |
| rollback-start-captured-late | Snapshot the keyframe count before processing even a withheld frame. |
| two-groups-hint-lost-in-auto | Keep the two-group hint until the split is active. |
| record-keyframe-count-not-rolled-back | Clear the session keyframe count with the provisional ids and point count. |
| replay-no-switch-not-recorded | New Auto sessions record the request in settings and default to resolved Handheld. Only a saved switch time reenables the probe path at that boundary. Legacy raw Auto inputs without a decision can still be evaluated. |
| rollback-rebuild-stall-on-continue | Normal Continue now always uses a resolved mode. No earlier-session rebuild is triggered by Auto in this path. Direct pipeline callers explicitly supplying Auto with old keyframes still pay for synchronous rollback. |
| template-driver-refuses-auto | The template checks explicit turntable modes only. Host Auto needs no accessory. |

### Review verification

Release tests for scancraft (628 including end-to-end), scancraft-color
(9), scancraft-driver-template (5), scancraft-markers (72) and
scancraft-pipeline (50 including integrations) passed. Total 764 passed,
30 ignored. A queued-frame Stop test failed once under load, then passed
alone and in the full rerun. `cargo check --release --workspace --all-targets`
finished without warnings. All twelve private offline replays completed.
No hardware discovery test, live capture or interactive GUI run.
