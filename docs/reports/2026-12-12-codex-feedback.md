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

Marker-led laser fusion now cuts after the marker fit. A consensus plane from
at least four stationary stickers can replace a contradictory face for fusion
without feeding it back into marker classification. Keep explicit dimensions.
The regression places the part beyond a falsely fitted vertical face and checks
that table points remain excluded.

After correction, pass 4 finished at 116,049 points with one lost frame. The last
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

| Logged replay | Baseline final points | Final points | Lost before / after | Tracking with zero inliers before / after |
| --- | ---: | ---: | ---: | ---: |
| 4 | 11,043 | 116,080 | 13 / 0 | 623 / 0 |
| 5 | 67,361 | 95,748 | 173 / 20 | 0 / 0 |
| 6 | 82,271 | 143,146 | 27 / 1 | 172 / 150 |

The final pass 4 row still added 33 voxels. Median pose translation differences
against live were 5.02, 229.80 and 2.35 mm respectively. Pass 5 took a different
trajectory. As an independent consistency check, rigidly register each replay to
pass 6 (proper principal-axis starts, 40 iterations of point ICP trimmed at 78%,
every 95th source and 10th target, then measure all points). Median nearest
distances to pass 6 were 0.61 mm for pass 4 and 0.31 mm for pass 5. The reverse
medians were 0.88 and 0.49 mm. There is no ground truth here. The fast scan still
has empty frames and coverage is not proven complete. Check the back, base,
double surfaces and unwanted rotating support on the same part at both speeds.

Release suites passed for markers (69) and pipeline (28 unit, 17 integration),
including handheld, stepped and stationary-table marker simulations.

## 3. Colour after Stop and reopen

Pass 2 has 90 saved calibrated views and the manifest references them. A grey
surface.ply alongside this recording is unused. project::load only takes that
file for an imported pass. The worker colours live increments, then Stop
(take_tracker_state) and project::rebuild replace them with tracker geometry.
The default Lit shader also replaces vertex RGB with the body colour.

Reproject the saved views in pass coordinates before project placement, including
rebuilds and clean/reset. One visible RGB pass defaults to Scanner colour. A
manual shading choice and the Align comparison colours still take priority.
Projection adds work when a layer is rebuilt. The simulator stop/save/reopen/
selection test passes. The ignored stored_colour_project test on the copied
project found 31,546 of 263,663 points with |red − blue| above 40. Check the
single visible pass after reopening, then switch to Shaded and back.

## 4. Browser and Rename Pass

The viewport used max(camera width, 248) for the Browser and the free-view
calculation. It now uses the Browser's 248 pt width and limits the inspector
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

## Verification for items 1–5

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

| Pass | Switch frame | Elapsed ms | Lost frames | Final points |
| --- | ---: | ---: | ---: | ---: |
| 1 | none | — | 52 | 117,252 |
| 2 | none | — | 8 | 263,663 |
| 3 | 41 | 1,144 | 20 | 44,938 |
| 4 | 41 | 1,122 | 4 | 131,059 |
| 5 | 41 | 1,127 | 8 | 97,801 |
| 6 | 26 | 588 | 0 | 100,955 |

Passes 1 and 2 matched all comparable live poses and tracking states.
These measurements preceded the change to retain an aligned reference
beyond 160 frames for very slow motion. All four switches came before that
change can affect the decision. Both simulated 40-degree turns followed
the part with no losses or table points after restart. On fast pass 6 Auto
retained fewer points than manual Turntable (143,146). Check coverage
visually. A low loss count alone cannot establish surface completeness.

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

Release run across scancraft, scancraft-driver, scancraft-markers,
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
