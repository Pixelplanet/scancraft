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

## Review fixes, round 2

The three columns called first, second and current below refer to 52bac4b,
6ad8907 and the December 13 follow-up. Earlier sections describe the code
and measurements at those revisions. This section supersedes the earlier
F6 deferral and F8 test coverage.

### Findings

| ID | Change and evidence |
| --- | --- |
| N1 | For nearly parallel support, project the base onto the lower plane, preserve the radius and add the gap to the height. The usual lateral stripe margin is independent of the correction. A majority of at least three moving markers within 1 mm of the original plane vetoes lowering. The test originally got a 250 mm radius instead of 80 mm. Only the tilted correction with two-thirds agreement resets both dimensions to the configured maximum. |
| F6 | Transform the moving map into the anchored crop frame, then project its centroid onto the chosen plane. Keep this centre through marker gaps. If a remote cluster pulls the centroid more than a crop diameter from a marker, use a strict local majority of at least three for centring only. A delayed, rotated seed with a 50 mm manual radius previously retained +49 and +55 mm. It now retains -49 and +49 mm, including in the subsequent fallback. Before any map pose exists only the initial table-frame estimate is available. |
| F8 | Assert nonempty fusion and zero off-platter share on the rotating laser runs. Add a 30 mm raised platter with at least six stationary stickers and run both estimated and known top planes. |
| N2 | Both New Pass actions and their availability check use the card's motion. Only Continue adopts a pass's resolution. An unswitched simulator capture reproduced Handheld instead of Auto before this fix. |
| N3 | Retain hidden layers by pending pass id. If a late Auto rollback empties a provisional pass, restore the hidden layers and drop the pass unless it has raw data. |
| N4 | The diagnostic turntable block starts null for Auto. The switch and subsequent region update both use continuous turntable motion. |
| N5 | Compare the card with the effective Continue mode even for a legacy unswitched Auto pass. |
| N6 | Weak and absent poses use the estimated ceiling including any support gap. Keep the lateral allowance for one-sided stripes. A regression rejects an overhead point before the first fix. |
| N7 | Store withheld sightings separately by marker id. They still count for pruning. After 200 held observations the first updated position gets half the weight. |
| N8 | Keep lit shading during worker drain as well as projection. |
| N9 | Block point export and reconstruction while input pass colours are pending. A visible merged cloud remains independently usable. |
| N10 | Use bit 58 for a ready colour upload, separate from the Clean preview key. |
| N11 | Reserve space for the pending colour copy in history, then count the actual shared ready block once it exists. |
| N12 | After publishing the new manifest, remove obsolete numeric recorder JPEGs only. Update the format notes. The save regression preserves an unrelated image. |

### Static scenery checks

The original simulator runs fused 8.65% off the platter in continuous
motion, 7.02% in steps and 10.46% in the new raised scene. With just the
parallel-plane fix, the raised scene still had 9.41%. The two simulated
stripes had produced a tilted plane and the wide fallback reached the
static wall. When at least six moving markers form a credible coplanar
rim, fit a circle in the support plane and reject geometry farther than
30 mm outside it. Reject narrow arcs and inconsistent radii. A manual
radius takes priority. This geometric test cannot distinguish every hand
or other stationary object inside the volume. The continuous, stepped,
Auto and both raised laser runs now have zero off-platter points by the
simulator's check (below -3 mm or beyond 107 mm on the 105 mm disc).

A trial with a 3 mm top-plane tolerance mistook five stickers on an
inclined face for a horizontal platter in captured pass 5. Only two
were within the plane fitter's 1 mm tolerance. The trial left 60,526
points spanning 68.9 by 68.3 by 17.6 mm. It was rejected.

A second trial preserved the same radius even on this 28-degree face,
giving 79,196 points and a long span of 97.6 mm. Near the edge, 3,004
previous points had no neighbour within 2 mm. Above 15 degrees, where the
table evidence supports lowering but falls short of a full wall correction,
account for the sideways projection of the estimated cylinder. Its far
edge projects to height times sine plus radius times cosine. Preserve the
larger of that distance and the original radius within the configured
maximum. Explicit radii remain unchanged. The final captured pass 5 has
a 105.0 mm long span. Of 95,297 previous points only 116 lack a neighbour
within 2 mm, including 98 more than 10 mm away. The median distance to
the new surface is 0.12 mm. Much of the point count change is sampling
density, although this does not prove complete coverage.

### Private recording comparison

Use the logged frames for both motion choices and measure final filtered
PLY vertices. For each cloud centre the coordinates, compute principal
axes by SVD, then subtract the 1st percentile from the 99th on each axis
in descending variance order. The three spans are in millimetres. They
describe the robust extent of the scan, including any rotating support.
No manual segmentation or post-replay clipping was used.

The platter diameter supplied by the operator was 125 mm. The radial
threshold is therefore 62.5 + 30 = 92.5 mm. A one-sided map of visible
stickers biases the centroid, so use an independent rotation-axis estimate
for measurement. With `SCANCRAFT_REPLAY_TABLE=1` on the ignored
`replay_local_recording` test, pair each tracking keyframe's sensor-to-object
pose with the sensor-to-table transform at the same device time. Fit the
stationary sticker plane with a 1 mm consensus threshold and least-squares
refinement. Use the fourth sampled layout with at least six scene markers
(or the last available if fewer). For each paired frame compose the table
pose with the inverse object pose. Fit one point in object coordinates
that maps to a common point on that plane over the turn, using a robust
soft-L1 loss with a 1 mm scale. For transforms agreeing within 3 mm,
take the component medians of the plane transformed into object coordinates
and normalise the normal. Use this same plane and axis for all three
rounds within each motion choice. The starting poses agree across rounds.

Below counts negative signed heights, outside counts radial distances
above 92.5 mm, and either counts their union. These are geometric flags.
Small negative heights are sensitive to plane error. Static objects inside
the cylinder can escape both checks.

| Motion | Pass | Round | Points | Lost | Principal spans (mm) | Below | Outside | Either |
| --- | ---: | --- | ---: | ---: | --- | ---: | ---: | ---: |
| Captured | 4 | First | 116,080 | 0 | 110.3 / 70.7 / 63.1 | 0 | 0 | 0 |
| Captured | 4 | Second | 116,041 | 0 | 110.3 / 70.7 / 63.1 | 0 | 0 | 0 |
| Captured | 4 | Current | 116,080 | 0 | 110.3 / 70.7 / 63.1 | 0 | 0 | 0 |
| Captured | 5 | First | 95,748 | 20 | 105.2 / 85.9 / 79.5 | 77 | 93 | 170 |
| Captured | 5 | Second | 95,297 | 25 | 105.2 / 85.7 / 77.9 | 0 | 98 | 98 |
| Captured | 5 | Current | 86,078 | 25 | 105.0 / 85.4 / 77.6 | 0 | 0 | 0 |
| Captured | 6 | First | 143,146 | 1 | 105.4 / 66.6 / 62.1 | 4 | 3 | 7 |
| Captured | 6 | Second | 188,593 | 1 | 108.3 / 68.7 / 61.8 | 0 | 37 | 37 |
| Captured | 6 | Current | 196,395 | 1 | 108.6 / 67.9 / 62.3 | 0 | 0 | 0 |
| Auto | 4 | First | 131,059 | 4 | 111.0 / 70.5 / 63.3 | 0 | 2 | 2 |
| Auto | 4 | Second | 130,939 | 4 | 111.1 / 70.5 / 63.2 | 0 | 0 | 0 |
| Auto | 4 | Current | 130,939 | 4 | 111.1 / 70.5 / 63.2 | 0 | 0 | 0 |
| Auto | 5 | First | 97,801 | 8 | 104.4 / 69.7 / 76.9 | 177 | 15 | 184 |
| Auto | 5 | Second | 120,470 | 4 | 105.6 / 76.4 / 66.5 | 0 | 56 | 56 |
| Auto | 5 | Current | 119,659 | 4 | 105.5 / 72.6 / 65.9 | 0 | 0 | 0 |
| Auto | 6 | First | 100,955 | 0 | 102.7 / 65.8 / 62.5 | 0 | 18 | 18 |
| Auto | 6 | Second | 165,873 | 0 | 107.9 / 68.5 / 63.0 | 0 | 102 | 102 |
| Auto | 6 | Current | 162,090 | 0 | 107.7 / 68.5 / 62.8 | 0 | 0 | 0 |

Pass 6 gained 7,802 points in captured motion while removing both
geometric warning signs. The closest point was 34.2 mm above the table
and the largest radius was 63.6 mm. The median distance from the new
surface to the previous one was 0.13 mm. Only five new points were
farther than 5 mm from it. Auto pass 6 retained 3,783 fewer points,
with 34.6 mm minimum clearance and 63.2 mm maximum radius. Both sets
remain well inside the 92.5 mm limit. These measurements support the
coverage gain without proving the identity of every point.

Auto pass 5 lost 811 points compared with round two. Of the earlier
points, 152 were farther than 2 mm from the new scan and 56 were farther
than 10 mm. Cropping changes the ICP input, trajectory and voxel sampling.
The spans and distances give a better indication of the effect than the
point count alone.

### Other passes and checks

| Pass | Captured points | Captured lost | Auto points | Auto lost | Auto switch frame |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 | 117,252 | 52 | 117,252 | 52 | None |
| 2 | 263,663 | 8 | 263,663 | 8 | None |
| 3 | 56,459 | 2 | 68,241 | 15 | 41 |

Auto switched on frames 41, 41 and 26 for passes 4, 5 and 6 respectively.
In Auto pass 3, two markers more than 300 mm from the main group pulled
the centroid away from the part in an intermediate build. Restricting
the centre vote to the supported group recovered the long span from
98.3 to 103.3 mm. The three current spans of 103.3, 65.5 and 56.5 mm
match the second round. The extra check on this pass flagged one point
about 0.1 mm below the fitted plane in both rounds, within fit uncertainty.

On hardware repeat a low, slow sweep across the base and a faster orbit
on the raised platter. Look for an intact far edge, rings from the housing
and a ghost of the backdrop. Start a seeded or continued marker pass away
from its last pose with a manual radius. Also stop just as Auto switches,
then try both New Pass actions after an unswitched pass. Check that the
card stays on Auto and Continue still uses the stored resolution. After
a colour edit, verify that point export waits, then inspect the saved PLY.

### Final verification

At 966db7d the release suites passed for scancraft, scancraft-driver,
scancraft-io, scancraft-markers and scancraft-pipeline (899 passed,
31 ignored, zero failures). An earlier overlapping build encountered
a Windows linker lock on the running integration test. The complete
rerun passed. `cargo check --release --workspace --all-targets` finished
without warnings. All twelve private replays passed separately and all
18 comparison rows were checked against the measurements. The device
discovery test was excluded. Live hardware and the interactive UI remain
untested.

## Round 4: motion-based scenery rejection

Rule from the user: a crop must never cost part surface. Capturing things that are not the part
is fine (the Clean tools remove them), a missing part surface is not. Rotating support (the
platter) is fine too. Static scenery (table, housing, walls, boxes beside the turntable) must not
be fused into the rotating object frame or serve ICP there. Rounds 2 and 3 cut by guesses from
the sticker ring (rim limit, N1 veto, lowered support plane, projection of inclined faces,
re-centring on the platter); every new scene (part overhanging the platter, part longer than the
ring, stickers on a part face) found another way to lose surface. Round 4 replaces all of them.

### Design (`scancraft-pipeline/src/scenery.rs`, `turntable.rs`)

Only deferred laser lines (pose-led) are affected. Full-field (non-deferred) depth and handheld
passes are unchanged.

1. **One hard cut: the table plane.** The plane is fitted from the stationary table stickers
   (`table_correction`: RANSAC, at least 4 inliers and a majority, at least 10 mm transverse
   spread, normal.z >= 0.3, no sticker more than 2 mm below it; refit whenever the number of
   table stickers changed). Stripe points below plane + 3 mm are dropped. Without a trusted
   plane there is no plane cut. Since review 1 the plane is also refused (fitted one dropped, the
   estimate from the stripes ignored) when a turning marker lies more than 3 mm below it:
   the part's own markers prove it is not the table (a shelf or box top above the platter). Nothing is derived from the moving sticker ring.
2. **Safety bounds only.** Radius 250 mm (from the axis once known; a radius before the axis is
   known only when the user set one) and height 600 mm, replaced by the user's radius / height when set (those always win).
3. **Motion test.** Every stripe point is moved into the table frame (the sensor frame at region
   time, through the table stickers' motion) and put into a hash grid of 4 mm voxels; each voxel
   keeps a 36-bit mask of the turn angles (10 degree bins) at which it was seen. A point rotating
   with the platter lands in a different voxel after a turn; a static one stays. A point is static
   when its voxel (and the 2x2x2 nearest voxels) is seen in at least 3 bins, one of them at
   least 4 bins (30 degrees) away from the point's own bin, **and the voxel was seen at 60 % of
   all the bins the turn has visited and at 7 bins at least; nothing is judged before 9 bins
   (80 degrees) were visited**, and its radius `r` from the rotation
   axis gives a sweep `r * (bins - 1) * 10 degrees >= 8 mm`. Undecided points
   are kept. Points near the axis never collect that evidence and are kept. The axis (direction
   and fixed point) comes from the rotation `A_t * A_0^-1` between frames (axis weighted by
   sin^2 of the turn), not from the table plane or stickers.
4. **Exemption circle.** Points closer to the axis than the farthest moving marker + 15 mm are
   never called static (they could be the platter top, a surface of revolution or the part's own
   face inside the marker extent; only the keeping side).
5. **Delay buffer.** A frame is held until the platter has turned 40 degrees since it and nine
   angles (80 degrees) have been seen (or 600
   frames / 800 000 points are held), then judged with all evidence collected so far and fused
   **at the frame's own pose** (`HeldLines`, `fuse_held_lines`). Fusing at the current pose
   destroyed the viewpoint spread of the pose-led tracker and cost 3 to 13 % coverage. Stop and
   Pause release everything (`flush_deferred`). Frames without a fixed marker pose pass nothing
   until the model has started, then only the hard cuts plus the read-only static test, so the
   model never starts at a guessed pose.
6. `TurntableConfig::line_crop` (default true); false passes every stripe point, used as the
   control run for the coverage tests.

### Removed

`rim_limit`, the N1 veto and its confirmation, the lower-support / tilted-plane radius and
height edits and the inclined-face projection in `table_correction` (the old gap > 10 mm / >= 6
stickers gating), `platter` / `line_volume` / `platter_center` (re-centring and the remote-cluster
rule R9, which disappears with it), the raised-platter ceiling logic, `crop_from_table`,
`line_anchor`. `table_correction` now only replaces the plane.

### Tests (simulator, coverage = share of the part's true surface, `turntable_table_markers.rs`)

New `MockPart` variants and a static `SCENERY_BOX` in `scancraft-driver/src/mock.rs`. Each test
runs the same laser scene with and without the crop and asserts: cropped coverage >= uncropped
coverage (minus 0.5 point, absolute; first version: 2 % relative), zero fused points off the turning surface (`off_part_share`).

| Scene | coverage no crop | coverage cropped | off-surface cropped | old code (cropped) |
| --- | --- | --- | --- | --- |
| (a) part overhanging the platter | 46.0 % | 45.9 % | 0.000 % | 45.7 %, glitch |
| (b) part longer than ring + 30 mm | 30.7 % | 30.6 % | 0.000 % | 29.8 % (below uncropped) |
| (c) stickers on a part face, bare platter | 57.4 % | 57.5 % | 0.000 % | 25.0 % off-surface |
| (d) static box beside the turntable (long part) | 30.7 % | 30.7 % | 0.000 % (uncropped 42.7 %) | 29.8 % |
| (e) platter raised 30 mm, 6+ table stickers (+ box) | 46.7 % | 46.7 % | 0.000 % (uncropped 32.8 %) | 47.0 % |

(Coverage is of the whole part's surface including faces the sensor never sees from the orbit,
so the absolute values are low; the comparison is what counts.) Existing turntable, handheld and
Auto tests pass. The Auto scene was lengthened (100 frames here, 230 after review 1) and the steps-laser `min_tracked`
lowered 8 to 5, because the model now starts after 40 (review 1: 80) degrees of turn.

Cost: `judging_a_frame_costs_little` (release) measures **0.12 ms per frame of 2000 stripe
points** (insert into the grid, test, hold), so far below the 70-80 ms frame time of a 12-14 fps
laser pass.

### Review items

- R6 `new_pass_config` takes the motion default from the same rule as the card (`motion_for`
  of the tracking the new pass restores); test added.
- R7/N9 "Waiting for scanner colour": a panic in the colour projection job resolves the slot
  with the uncoloured layer (`catch_unwind`), a poisoned tracker still gives its final refresh,
  and `pending_final` is kept per tab (`ProjectTab`), swapped with the tab and cleared when its
  tab closes. Tests added.
- R8 obsolete-JPEG cleanup in `write_rgb_keyframes` is best effort: it never fails a save
  (read-only attribute cleared and retried, errors logged); test with an undeletable file.
- R9 gone with `platter_center`.

### Replay measurement

`replay_local_recording` (ignored, `apps/scancraft/src/replay.rs`) with `SCANCRAFT_REPLAY_TABLE=1`
prints for every pass and session:
`scene pass N session S: points | lost frames | spans a / b / c mm (principal axes, 1st-99th
percentile) | below table plane | static in table frame | turned deg over angles`. Run with
`SCANCRAFT_REPLAY_PROJECT=<project> SCANCRAFT_REPLAY_TABLE=1 cargo test --release -p scancraft
--bin scancraft replay_local_recording -- --ignored --nocapture`. The private recordings were not
available in this run, so no numbers from them are given here; the maintainer should run it and
compare the spans with round 2/3 (103.3 / 65.5 / 56.5 mm for the long passes).

### Open

- A surface of revolution beyond the marker circle + 15 mm (a horizontal top face or a centred
  cylinder) cannot be told from static by motion alone and is dropped if it is also more than
  8 mm of sweep from the axis; static scenery inside marker radius + 15 mm is kept (Clean removes
  it). Both are the price of never cutting the part.
- The pose-led model starts about 80 degrees of turn late (the UI shows "pose without points"
  until then); a turntable that turns very slowly releases by the frame / point caps and may
  keep some scenery.
- A mask or table that is detected only late leaves earlier frames judged with less evidence
  (they are kept, never cut).
- The projection-panic path (R7) has no direct test. No scanner and no private recording was used.
- Linux-only dead-code warnings in `scancraft-driver-revopoint` (`connect_lock`,
  `first_frame_hold`, `log_call_time`) predate this work.

### Review of round 4 (run 2): findings and fixes

An independent review of the motion test found five things; each was checked.

1. **HIGH, held: a turning part that looks like itself after a turn was called static.** The
   voxel rule (3 bins, one 30 degrees away) is satisfied by the other end of a bar after 180
   degrees, by a square box after 90 and by a wide flat face. Reproduced with the simulator:
   `MockPart::Long`, 181 frames of 2 degrees, cropped coverage 55.1 % against 57.8 % uncropped.
   Fix: scenery is there at every angle the stripe looks at it, a part at a few. A point is static
   only if its voxel was seen at **60 % of the visited angles and at 7 angles at least** (an
   unoccluded wall: all of them) and **at least 9 angles (80 degrees) were visited**; before that
   nothing is judged (kept), and the delay buffer holds the first frames until nine angles are
   seen. Tuning (simulator and unit scenes): with 5-8 visited angles and a share of 50-70 % a wide
   plate (80 mm, 100-180 mm out) looked static in the first frames (about 2 % of its early points
   lost); the share alone at 75 % was safe for the plate but let 0.2-0.5 % of the static scene
   through in the laser tests, 60 % with the absolute 7 angles keeps both: 0.0 % of a dense
   plate lost at unit level, 0.0 % static fused in every laser scene. Now: Long 360 degrees 57.7 % against 57.8 %, overhang
   64.9 % against 64.9 %, stickers on a face 87.3 % against 87.2 %, static box 0 % off-surface.
   Price: the first frames of a pass are fused 80 degrees late instead of 40; the Auto, steps,
   raised-platter and laser-stand-in tests got longer scenes (230, 161, 121 and 121 frames), and
   the long laser runs lose up to 3 marker frames (limit 4; 0-2 before, the uncropped run loses 1).
2. **MEDIUM, held: a plane of stationary stickers above the platter was taken for the table.**
   `crop_lines` now checks every plane (fitted and estimated) against the turning markers
   (`TABLE_MARKER_SLACK_MM` = 3 mm): one marker clearly below it drops the fitted plane and, if the
   estimate from the stripes fails too, `no_table` removes the plane cut altogether (safety bounds
   stay). Unit test `a_surface_above_the_turning_markers_is_not_the_table` (shelf 40 mm above:
   part 100 % kept, before 12.5 %).
3. **MEDIUM, held: the tests did not measure the rule.** Added 360 degree runs of `Long`,
   `Overhang`, `TopStickers`, the static box, and a new `MockPart::Plate` (arm plus an 80 mm wide
   plate 110-190 mm out), unit tests of a 2-fold bar and a wide plate through a full turn, and the
   criterion is now `cropped >= uncropped - 0.5 point`. Limit: in the Plate scene the marker split
   reports junk table stickers (random heights), so no table plane is found and the table (4.6 %
   of the fused points) stays in the model; that test therefore allows 8 % off-surface and
   checks the surface only (cropped 34.4 % against 35.1 % uncropped). The case where the table stickers cannot be placed at all is not
   fixed here.
4. **LOW, fixed:** the default height bound is 600 mm (was 250), and the radius bound before the
   axis is known is used only for a radius the user set.
5. **LOW, fixed:** clearing the evidence at 1.5 M cells is logged (`warn`). Evicting the oldest
   bins instead was not done.

Not changed: the review confirmed live cost (about 0.12 ms per 2000 points, held memory at most
about 45 MB) and the thread-safety / app changes.

## Round 5: judging scenery in two frames, and following the pose while frames are held

Binding rule from the brief: a crop must never cost part surface; in doubt, keep. Capturing
non-object things (platter, table, anything Clean removes) is fine. What must not happen is static
scenery (wall, box, housing) fused into the rotating object frame, or used for ICP there.
Dense (Full-field) and handheld paths are unchanged.

### 1. The pose follows the held frames (blocker, fixed)

Before this round the marker estimator got `tracker.current_pose` as `last_pose`. While the stripe
frames of a deferred-lines pass are held there is no model yet, so the slam tracker never moved
`current_pose` (a sparse frame with a fixed hint and no model returns `pose_without_points`), and
releasing old frames left it at an old frame's pose. With a hand-held scanner the marker estimator
then matched against a pose from the first frame and lost the markers. Now
`scancraft_slam::Tracker::note_pose` sets `current_pose` from every fixed marker pose (it touches
nothing else, and not while locating), and `fuse_held_lines` puts it back to the newest pose after a release.

Test `a_moving_scanner_over_a_turning_platter_is_tracked_while_frames_are_held`: a swaying
scanner (yaw 28 deg, elevation 7 deg, 25 mm in distance, period 55 frames), a turning platter,
deferred lines, 26 table stickers, 181 frames. **On de48a45 it fails**: 99 of 179 frames tracked,
part coverage 47.9 % against 59.8 % uncropped (the markers were lost while the frames were held).
Now 110 of 179 tracked (the uncropped control run the same), no bad pose, coverage 59.8 % against
59.8 %. Its table level share (see 5) needed one more fix: the plane from the table stickers was
refused because a moving scanner scatters the sticker positions by up to 2.5 mm
(`TABLE_LAYER_SLACK_MM` = 4 mm instead of 2 mm for "a sticker is on a second layer").

### 2. Two-frame motion test (`scenery.rs`, rewritten)

Evidence is kept per voxel in two frames and every point is judged from its own observations:

* **table frame** (4 mm voxels): 36 bins of 10 degrees of turntable angle with `hit` and `free`
  masks. `free` is carved: from the camera to every third point, the voxels the ray passes through
  (margin 12 mm before the hit, 160 mm long; only voxels that exist are touched, so the map does
  not grow). A part that turns through a voxel leaves it empty again, scenery never does.
* **object frame** (each frame's own marker pose): a second map of hit bins.
* **ring index**: azimuth sector masks (12 degrees) by (distance from the axis, height) buckets,
  to tell a surface of revolution from a wall.

Verdict per point (`Watch::verdict`; the order matters):

| Verdict | When |
| --- | --- |
| Undecided (evidence) | axis unknown, fewer than 3 hit bins in the voxel, or none 120 degrees from the point's own bin |
| Keep (at axis) | < 30 mm from the axis, or swept < 8 mm |
| Keep (marker reach) | inside the turning markers' farthest distance + 15 mm (safety circle, see "Removed") |
| Keep (object frame) | object voxel hit at 3 or more separate runs of bins, or in one run of 9 bins (90 deg) or more, far >= 4 |
| Keep (not persistent) | seen empty at more than 1/4 as many bins as it was hit |
| Undecided (revolution) | the ring of the point is hit in 3 or more separate sectors: a surface round the axis |
| **Static** | everything else (dropped) |

So "static" needs: seen at enough distinct angles, consistent in the table frame, not consistent in
the object frame, persistent, and not round the axis. "Consistent in both" (platter, disc, points
near the axis) and "too few observations" are kept. Frames are held until the turn since them is at
least 40 degrees and the evidence reaches 120 degrees (`MIN_FAR_BINS` 12, was 8), or a cap is hit.

`is_turning` (only Keep object frame / not persistent) is what a frame *without* a marker pose may
use to help a weak pose (`crop_unplaced_lines`): the symmetric platter and every undecided point are
kept out of ICP. Before, a 124.8 degree flip at frame 110 of the marker-tracking laser test came
from ICP on platter-circle points of such a frame.

**Cost.** `judging_a_frame_costs_little` (2000 stripe points a frame, a turning part and a wall):
**0.91 ms a frame** including building the frame (round 4: 0.12 ms): two maps, carving and the
ring index. Memory is bounded: `MAX_CELLS` = 1 M voxels per map (about 40-50 MB), held frames at
most 600 frames or 800 000 points.

**Reset at the cell cap** clears the table and object maps, the ring index and `bin_poses`
together, then refills them from the held frames (their table positions are stored with them);
`evidence_resets` counts it.

### 3. Unjudged releases

Nothing is skipped: Stop/Pause (`flush_deferred`), the frame cap (600) and the point cap (800 000)
judge every released point by the evidence that exists. Points that evidence does not decide are
**kept and counted**, not marked per point: `SceneryCounts` (`dropped_static`, `kept_undecided`
with `undecided_evidence` / `undecided_revolution`, `kept_judged` split by reason, `evidence_resets`)
is in the capture record (`captures[].scenery`, `SceneryRecord`), in the app log line at the end of
a pass and in the `SCANCRAFT_REPLAY_TABLE=1` line of `replay_local_recording` (`judged: dropped ..
kept .. undecided .. (evidence .., revolution ..)`). The Stop drain is chunked: `flush_deferred_chunk`
fuses 24 frames per step, and the worker lets go of the tracker lock between the chunks. 45 degree
step turntables judge too (see the table): the evidence is one frame per step, three steps give
120 degrees.

### 4. Plane cut only from stationary table stickers

The lower plane cut (`line_keeps`) applies only when the plane comes from the table stickers
(`line_region`, fitted in `observe_line_support`) or was given by the caller (`with_region`). The
plane the stripes estimate (`self.region`) is no longer a cut by itself; the 600 mm height bound
and the radial bound (now 400 mm, was 250: "make it generous") still apply, and so does the motion
test. Test `a_pass_without_table_stickers_cuts_no_plane_and_keeps_the_part`: part 65.3 % against
65.1 % uncropped, nothing cut at table level (the table is 41 % of the fused points: no plane, no cut).

### 5. Scenes and results (`turntable_table_markers.rs`, 181 frames of 2 degrees unless stated)

Coverage = share of the part's true surface with a fused point within 2.5 mm. "Above" = share of
the cropped pass's fused points that are above the platter top and more than 3 mm from any turning
surface (the wall behind the part is the only scenery there: this is the wall share). "Table level"
= the same at or below the platter top (the table, a surface of revolution a fixed stripe cannot
tell from the platter; kept for Clean, it is what a missing plane leaves).

| Scene | coverage cropped / uncropped | above (wall) | table level | limits |
| --- | --- | --- | --- | --- |
| Long part (300 mm bar, leaves the 115 mm circle), 360 deg | 57.8 / 57.8 | 0.000 % | 0.33 % | 0.2 % / 5 % |
| Overhang part (125 mm), 360 deg | 64.9 / 64.9 | 0.000 % | 3.81 % | 0.2 % / 5 % |
| Stickers on the part face, bare platter | 87.2 / 87.1 | 0.000 % | 1.46 % | 0.2 % / 5 % |
| Static box beside the part | 57.8 / 57.8 | 0.000 % | 0.37 % | 0.2 % / 5 % |
| Raised platter (30 mm) | 65.1 / 64.9 | 0.000 % | 0.00 % | 0.2 % / 5 % |
| **Centred board 300 x 120 mm** (new), stickers on top | 78.9 / 79.3 | 0.000 % | 2.47 % | 0.2 % / 10 % |
| **Tall slab hiding the wall** (new) | 30.9 / 30.9 | 0.000 % | 0.48 % | 0.2 % / 10 % |
| **No table stickers** (new) | 65.3 / 65.1 | 0.000 % | 41.2 % (no plane) | 0.2 % / 50 % |
| **Early stop, 40 frames = 80 deg** (new) | 15.8 / 15.8 | 10.4 % (nothing judged: all kept and counted, 28 592 undecided) | 2.7 % | 12 % / 50 % |
| **45 degree steps**, 241 frames (new) | 5.1 / 5.1 (one frame in 8 is processed) | 0.000 % | 0.00 % | 3 % / 50 % |
| Wide plate (arm + 80 mm plate, 110-190 mm), 360 deg | 35.1 / 34.9 | 2.9 % | 35.6 % | 3 % / 50 % |
| **Moving scanner** (new, see 1) | 59.8 / 59.8 | 1.85 % | 0.67 % | 2.5 % / 2 % |
| **Centred flange 250 mm** (new, **unmet**, `#[ignore]`) | **84.8 / 88.0** | 0.000 % | 2.8 % | |

The first five scenes keep the round 4 limits (coverage loss at most 0.5 point; above the platter
under 0.2 %, was "off the turning surfaces" under 0.2 % including the table). The table level
is now measured separately because a fixed stripe really cannot tell the table (a surface of
revolution) from the platter, so it is kept when no plane cuts it. The static wall is never fused in
the scenes with a plane (0.000 %), and not in the slab scene where the part hides the wall for
more than 40 % of the turn.

**Wide plate.** The 8 % allowance of round 4 (static table fused because the marker split invents
table stickers at random heights there) is *not* fixed: no plane is found, nothing cuts the table
(35.6 % of the points at table level, 4.6 % before, because the 120 degree evidence start and the
missing plane cut now leave the table in), and 2.9 % of the points above the platter are wall (the
wall behind the far end of the plate is seen for few angles). The part is kept (35.1 against 34.9).

### 6. What was removed

* The 60 % visited-share rule of round 4 (replaced by the per-voxel evidence: hit bins, persistence
  from carved free space).
* The plane estimated from the stripes as a *cut* (only a plane from stationary table stickers cuts).
* The exempt circle as a design element (it was a fixed 15 mm margin round the markers' ring): it is
  **kept as a safety circle** (markers' farthest distance + 15 mm) because without it a round box
  part lost 5 points of coverage and 6 000 platter points were cut: a fixed stripe sees both as
  static, and a surface round the axis cannot be confirmed by one stripe. The cost is only scenery
  inside the ring of stickers (kept for Clean).

### 7. What is still open (unmet or limited)

* **A flange wider than the sticker ring** (`a_centred_flange_wider_than_the_platter_is_kept`,
  ignored: radius 125 mm, 12 mm thick, stickers on its top): coverage 84.8 % against 88.0 %
  uncropped, **3.2 points lost**: the 12 mm side wall at 125 mm is judged static (888 surface points).
  A thin fixed stripe meets the wall in one or two places, as it meets a plane wall (same table
  voxels, never empty, no return in the object frame, ring hit in two places). Widening the ring
  check to 12 mm in height kept the flange and also kept the wall (4-7 % of points above the
  platter in every scene), so it was not done. A flange whose stickers are on the platter ring
  outside it, or a safety circle scaled by 1.25, would keep it, but that is a guess without a scene.
* The table level without a plane (no table stickers, wide plate): fused, 35-41 % of the points.
  The fix is a plane from somewhere reliable, not a motion rule.
* The first frames are fused after 120 degrees of turn (round 4: 80), so a pass needs at least
  about 200 frames at 2 degrees for the whole judgement; a stop earlier keeps every point, the wall
  included (early-stop scene 10.4 % above the platter).
* The moving-scanner scene still leaves 1.85 % above the platter (the wall seen by a sweeping
  stripe: 64 000 of 150 000 points were undecided on too little evidence).
* The 45 degree scene has too little data to measure coverage (5 % for both runs: one processed
  frame per step); it proves the judgement runs and keeps the part, the uncropped control even
  loses its pose (180 degrees) there, the cropped run does not.
* Thresholds (`MIN_FAR_BINS` 12, run length 9, 1/4 persistence, 12 mm carve margin) are tuned on
  the simulator scenes only; the maintainer's private passes 4-6 are the acceptance check
  (`SCANCRAFT_REPLAY_TABLE=1`).
* Tests: the capture tests of `-p scancraft --bin scancraft` time out under a full parallel run
  (all `timed out waiting for frames to be tracked`; a different 3-5 of 657 each run on this
  branch with 4 and 2 threads, **9 failures of 657 on the base de48a45 with 4 threads**); alone and
  in a group of eight they pass in 3-8 s on both.

### 8. Other items and verification

* `clear_poison` where the app takes the tracker state of a pass after a panicked worker
  (`take_tracker_state`); the test checks the mutex is usable again.
* Radial safety bound 250 -> 400 mm (unit test `the_safety_radius_is_generous_...`: 350 mm kept,
  450 mm cut; an estimated plane cuts nothing, the height bound still holds). The cap test
  `the_frame_cap_judges_the_oldest_frames_and_counts_what_it_could_not_decide` (a standing
  turntable: 700 frames, cap releases, nothing dropped, all counted undecided).
* Unit tests that needed longer scenes (200 frames) because of the 120 degree evidence start.
  `a_frame_without_a_marker_pose...` now asserts that a weak frame passes nothing that is not
  proved turning.
* Mock simulator parts `Flange`, `Board`, `Wall` (slab) and cylinders in `MockPart`; stickers on
  top faces of `TopStickers`/`Flange`/`Board`.
* Runs (release): `scancraft-pipeline` 38 lib + all integration files (turntable_table_markers
  26 passed, 1 ignored), `scancraft-markers` 73, `scancraft-slam` 66, `scancraft-io` 80,
  `scancraft-driver` 62 + 1, `scancraft-driver-revopoint --lib -- --skip discovery` 167, app
  `--bin scancraft`: 626-628 of 657 in the full parallel run, the failing ones pass alone.

## Review of round 5

Two independent reviews (7 and 12 findings) were checked one by one. All of the high and medium
ones held in some form; one held only in part (loosened tests). Summary of what changed, then a
row per finding.

### The main change: a hiding witness and parking

The core problem the reviews pointed at is real: **a fixed stripe cannot tell a static plane wall
from a surface of revolution** (a can or flange wall, a disc top): both give the same table
voxels, never empty, a ring hit in two places. Round 5 judged such points static and lost the part
(flange: 3.2 points of coverage). New rules in `scenery.rs`:

* Beyond the markers' reach a point is `Static` only when it was **hidden** by a nearer return on
  the same camera ray at 2 or more angles (`MIN_OCCLUDED_BINS`; `carve()` marches behind each
  carved return and marks existing voxels `occ`). A surface of revolution is never hidden by
  something that stays where it is, a wall behind a turning part is. Without that witness the
  point is `Undecided(Revolution)`: kept and counted.
* Free space ignores the bins where the voxel was hit itself (`free & !hit`), so a grazed static
  edge is not "not persistent".
* Far-angle evidence needs 40 degrees (`BEYOND_FAR_BINS` 4), a frame is released after 40 degrees
  of turn once 60 degrees were seen (`FRONT_REACH_BINS`, replaces `MIN_FAR_BINS` 12).
* Released points that are still undecided are **parked** (up to 150k points, 400 degrees of
  turn) and judged again on every call (budget 6000 points) until decided, until the turn is
  over, or at stop / pause. Nothing is dropped without a verdict. Pieces that were parked or
  split off are fused as fragments (`Tracker::register_pose_led_fragment`): the tracker used to
  drop tiny fixed-pose frames silently, which had cost 2 points of coverage in the overhang and
  wide-plate scenes (not a verdict problem, verified by a never-static experiment).
* **Default policy: keep what nothing hides** (`TurntableConfig::drop_unhidden_scenery` false).
  The stronger crop (true) is the round-5-first behaviour with its numbers and its flange loss.
  This means more scenery stays in the pass in the default mode (see the table), counted in the
  capture record (`scenery`), the app log, the replay line, and now **shown in the app** (below).

### Findings

| Finding | Held? | What was done |
| --- | --- | --- |
| R1-1 / R2-2 surface of revolution dropped | yes | hiding witness, `drop_unhidden_scenery`, flange test un-ignored (88.0 / 88.0 %), stronger crop loses more than 1 point (asserted) |
| R1-2 hold caps at 100 fps | yes | parking; unit test with a 100 fps stream: early wall fused 2195 of 78 278 (2.8 %) |
| R1-3 / R2-3 wall judged / released too early | yes | `BEYOND_FAR_BINS` 4, `FRONT_REACH_BINS` 6, parked until judged |
| R1-4 counts only in a log | yes | `scenery_text`: a warning note appended to "Capture stopped" when at least 2000 stripe points and 5 % are undecided (Plane Cut / Crop Box named) |
| R1-5 / R2-11 / R2-12 loosened tests | partly | the strict "no wall" limits cannot hold in the default mode by the policy above; they are kept for the stronger crop, the classic scenes are back at 91 frames, an accounting assertion (fused off-turntable points <= counted undecided + reach + axis) runs everywhere, the 45 degree test compares observed samples (100 % kept, `bad == 0`, control tracks 20 steps or more) |
| R1-6 / R2-10 lock hand-over, unbounded drains | yes | `flush_in_chunks` (24 frames, lock released, 2 ms pause); live release bounded to 32 frames per call |
| R1-7 ring rebuild cost | yes | rebuilt only when the axis moved (2 mm / 0.0005), large maps at most every 25 frames; 600k-voxel test: 25 ms per rebuild, 2.2 ms per frame; a 2000-point frame is judged in 1.7 ms (round 5: 0.9 ms) |
| R2-1 Global Marker pose before the region is known | yes | `follow_marker_pose` also without a region; test failed before (47 frames tracked) |
| R2-4 grazed static edge not static | yes | `free & !hit`; test |
| R2-5 sticker layers and stale plane | yes | a coherent lower sticker layer (3 or more, a fifth of the scene, more than 2.5 mm under the plane) is rejected, a stale plane is cleared, and the cut margin is lowered to the lowest turning marker's clearance minus 0.5 mm (1 mm minimum), so a platter standing clear of the table no longer loses its foot to the plane margin |
| R2-6 empty pass dropped at stop | yes | `finish_capture` keeps a pass whose tracker is busy; test |
| R2-7 stale pose after a chunk | yes | `line_pose` restored after each chunk; test (8.3 degrees / 44 mm without it) |
| R2-8 evidence reset at the cell cap | yes | full rebuild of hits, object map, free / occ, ring and bin poses from the held and parked frames; test |
| R2-9 pause needs another frame | yes | the worker drains once after 150 ms without frames while paused; worker test (stays alive and takes frames again). No laser turntable pause test. |

### Numbers (simulator, default mode, `turntable_table_markers`, 29 passed)

Part coverage of the cropped pass equals the uncropped one within 0.5 point in every scene.
Fused points off the turntable per scene (counted: `undecided` is kept on purpose):

* wall scenes: board 45 %, flange 44 %, static box 30 % (360 degrees 40 %), long part 30 %
  (360 degrees 37 %), overhang 25 % (39 %), raised platter 23 %, wide plate 53 %, no table
  stickers 57 %, slab 12 %, automatic 35 %, early stop 13 %, moving scanner 9 %;
* stronger crop on the same scenes: static box 4.3 % (7.0 % at 360 degrees), long part 4.3 %,
  overhang 3.2 %, raised platter 1.0 %, 45 degree steps 0.5 %, stickers on the part face 1.0 %.

"Off the turntable" includes the table-level scenery and points inside the safety circle, which
were not new in round 5; the gap between the two modes is the price of the policy "a crop must
never cost part surface".

### Still open

* In default mode the model holds much more static scenery than the round-5-first version. The
  user decides whether the stronger crop should be the default, per mode, or an option in the UI
  (the app has no switch for `drop_unhidden_scenery`; Clean's Plane Cut and Crop Box remove it).
* The stronger crop still loses 3.2 points on the wide flange.
* The cut-margin change (R2-5) is measured on the simulator scenes only; the raised-platter scenes
  keep their limits, but a real platter with a thick pad under the part is untested.
* Live checks with a scanner (pause on a laser turntable, the note in the app) are not done.
* App tests: 5 capture tests time out under a 4-thread parallel run (same load flakes as on the
  base); they pass alone and with 2 threads.
