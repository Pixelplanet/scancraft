# The turntable's capture region must not depend on the picture it is taken from

Job j-20261229-223947-d4ea, branch `agent/j-20261229-223947-d4ea` (base `b6dcdba6`).
Faults: open-issues 4.28 (the region varies with the frame) and 4.16 point 1 (the table taken
for the turntable). Code: `crates/scancraft-pipeline/src/turntable.rs`. All numbers here are
simulator measurements (`crates/scancraft-pipeline/examples/region_probe`,
`examples/track_bench`); no private recording was used.

Checklist (a line is ticked only when it is done, tested, committed and pushed):

- [ ] 1. The region varies (4.28): reproduced with numbers, fixed, measured before/after.
- [ ] 2. Table taken for the turntable (4.16 point 1): reproduced with numbers, fixed, measured before/after.
- [ ] Owner's rules: a crop never costs part surface; no frame lost to the fix; a pass without a turntable is unchanged; old recordings replay with the rule they were made with.
- [ ] Before/after table: region centre, radius, plane height, part/platter/background shares, over the scene matrix (4.28 frames; vase/cylinder/block; part wider than the platter; flat part; part near the rim; wall 20/60/150 mm behind the disc; desk 5/20/60 mm below it; five noise seeds; Marker/Feature/Color; Hybrid HD and Full-field HD; 0.5/1/4 degrees a frame).
- [ ] Tracking benchmark (`tests/track_bench.rs`, `examples/track_bench`): no case worse.
- [ ] Final checks: tests of the touched crates, all app tests, `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`; this report, the AGENTS.md session-log line and open-issues 4.16/4.28 updated; everything committed and pushed.

## 1. Reproduction (base code, `b6dcdba6`)

### 1.1 Open-issues 4.28: the region varies with the frame

The 4.28 recording emulated in the simulator: Marker tracking, Auto motion, the object turned by
hand under a still camera (280 mm, 22 degrees), 26 table stickers, the static wall behind the
turntable, 1 degree a frame, the Full-field HD window 250-500 mm, the turntable switch replayed
at 660..1200 ms (`region_probe --only 4.28`). Region in the turntable frame; bg = background
share of the fused cloud; cov = part surface coverage.

| switch | centre x,y | plane z | radius | bg % | cov % |
| --- | --- | --- | --- | --- | --- |
| 660 ms | 16.2, -15.6 | -8.0 (table) | 191 | 47.6 | 94.8 |
| 720 ms | 16.7, -15.9 | -8.0 | 191 | 47.7 | 95.0 |
| 780 ms | 18.2, -15.6 | -8.0 | 193 | 50.6 | 94.5 |
| 840 ms | 28.3, -14.4 | -8.0 | 149 | 0.0 | 93.7 |
| 900 ms | 28.9, -14.6 | -8.0 | 146 | 0.0 | 93.4 |
| 960 ms | -14.4, -28.0 | +0.1 (disc top) | 117 | 0.0 | 90.4 (platter cropped, part bottom cut) |
| 1080 ms | 30.5, -13.4 | -8.0 | 141 | 0.0 | 93.5 |
| 1200 ms | 33.1, -12.3 | -8.0 | 142 | 0.0 | 93.6 |

With the near limit at 150 mm instead every switch gives radius 146-148, centre (0, -1), plane
z ~ 0, bg 0 %, cov 97.3-97.6 %. Root cause: at 280 mm the window's near limit (250 mm) cuts the
platter's near rim (depth ~183-239 mm), so the plane fit sees no complete disc and lands on
whatever the pooled frames show — the table with a piece of the wall (radius 191-193, background
fused in wrong places), the table alone (centre 28-33 mm off), or a partial disc (radius 117,
the platter and the part's bottom cropped away).

### 1.2 Open-issues 4.16 point 1: the table taken for the turntable

On this base the five `table-normal` marker cases of the tracking benchmark at noise seed 5 no
longer reproduce the fault (plane on the disc, scenery 1.6-1.8 %, coverage ~100 %, no wrong
poses). The fault lives on in Feature and Color tracking: `track_bench --seed 5` gives
`feature-table-normal` scenery 10.3 %, coverage 61.9 %, wrong-pose frames 19.4 % (tracked
29.6 %), and `color-table-normal` scenery 13.0 %, coverage 62.0 %, wrong 25.5 %. The plane lies
8 mm below the disc, on the desk.

The probe shows the same at 4 degrees a frame (Full-field HD, window 250-500 mm, 45 frames):

| tracking | seed | plane z | radius | centre y | lost | cov % |
| --- | --- | --- | --- | --- | --- | --- |
| Marker | 1-5 | 0.0 | 142-144 | -2 | 0-1 | 99.9-100 |
| Feature | 1 | -8.0 (desk) | 161 | -38.9 | 31 | 65.7 |
| Feature | 2 | -0.0 | 145 | -2.8 | 39 | 99.1 (platter cropped) |
| Feature | 3 | -8.0 | 164 | -39.0 | 22 | 73.1 |
| Feature | 4 | -8.0 | 168 | -39.0 | 15 | 78.0 |
| Feature | 5 | -8.0 | 167 | -38.8 | 14 | 78.1 |
| Color | 1-5 | as Feature | | | | |

Feature and Color look for their support plane themselves (`Search::Support`): the RANSAC plane
with the most inliers wins, and the desk around the disc outvotes the disc top. The retry that
exists tries a *lower* plane (a broad part top outvoting the platter), not a higher one.

## 2. What I tried

### 2.1 The region estimate sees the depth outside the capture window — as a fallback (shipped, behind a switch)

Root cause of 4.28 (measured, section 1.1): the window's near limit cuts the platter's near rim,
so the plane fit sees no complete disc. `FrameGeometry` carries the full, unwindowed depth image
(`depth`) next to the windowed cloud (`cloud`), so the estimate can pool points back-projected
from the full image at half the near limit (same far limit). Only the estimate sees these points;
the crop still applies to the windowed cloud, and laser modes (no depth image) are untouched.

First version (commits `4287143a`..`53b4e262`): the wide points went into the pool
unconditionally. That fixed 4.28 and the Feature seed-5 cases, but it also moved regions that
already worked — and a changed region can tip a fragile track. Measured on the tracking
benchmark, seed 5, always-on pool against base: `feature-table-slow` got worse on every metric
(bad 22 -> 41, coverage 98.2 -> 96.7 %, surface p95 1.22 -> 3.02 mm, worst pose 46 -> 89 mm).
The base and fixed regions there differed by 2 of 93 000 pooled points; the track slid earlier
and further anyway. Owner's rule "a crop must never cost part surface" forbids that.

Shipped rule (`pick_estimate` in `turntable.rs`): the estimate tries the windowed points first
and keeps that answer whenever it found a disc — points from outside the window must not move a
region that already works. The full pool wins only when the windowed points found no disc and
either the full pool found one, or its plane lies distinctly nearer along the normal (within 3
degrees, more than 5 mm: the platter's near rim tipping the plane from the table onto the disc
top). With neither finding a disc and the plane unmoved, the windowed answer stands, so a pass
whose region already worked is bit-identical to before.

**The retry must be a small correction, or it is refused** (added after the first matrix run,
section 3): the full pool may take over only when its plane lies within −2..+40 mm of the
windowed plane along the normal (40 mm is `MAX_DISC_TOP_MM`, the tallest disc top the disc fit
accepts), its centre moves at most 60 mm in the plane, and its normal agrees within 3 degrees;
and it is never taken when the windowed estimate found nothing at all (the old behaviour then
is an uncropped pass, which costs no part surface). Without these bounds the retry latched onto
the part's own top face on parts wider than the platter and cut them:

| scene (4 deg/frame, FF HD) | base | ungated retry | gated retry |
| --- | --- | --- | --- |
| wide95 Marker seed 1 | plane −8, R 228, bg 57.5 %, cov 76.0 % | plane +60 (part top), R 250, bg 97.8 %, cov 3.1 % | base kept |
| wide95 Marker seed 5 | plane −8, R 222, bg 41.4 %, cov 75.1 % | plane −16.5, tilt 12 deg, R 272, bg 99.4 %, cov 2.1 % | base kept |
| wide115 Feature Hybrid seed 1 | no region (uncropped), cov 70.8 % | plane +60, R 66, cov 2.2 % | base kept |
| wide115 Feature Hybrid seed 5 | plane +60, centre x −66, cov 67.1 % | same plane, centre x +63 (129 mm jump), cov 2.2 % | base kept |

Every bound is pinned in `the_region_fallback_keeps_a_working_windowed_estimate` with these
measured numbers; the test fails with the bounds removed (tried).

Behind `PipelineOptions::turntable_region_full_depth` (default off, so every pass captured before
replays as it ran; the capture record keeps it per session as `turntable_region_full_depth`; new
passes turn it on via `turntable_region_full_depth_default`, `SCANCRAFT_TURNTABLE_REGION_FULL_DEPTH=0`
opts out; Track Again asks the same default).

**Not for Color tracking** (measured on the tracking benchmark, seed 1, rule forced on for every
turntable mode): cropping the still desk out of the region takes the static reference Color poses
lean on, and the pass drifts — `color-table-normal` went from 0 to 129 bad frames (wrong-pose
share 0 -> 71 %, median position 0.53 -> 16.6 mm) where base tracked its 21 % of frames correctly.
`feature-table-normal` improved instead (lost 142 -> 0 frames, coverage 58 -> 100 %, bad 0) and no
marker or Feature case got worse, so the default excludes Color (and handheld, which never builds
the filter). Color keeps the old region rule; its desk-taken fault (section 1.2) stays open — see
section 6. The rule stays forceable for diagnosis (`--full-depth`, `PipelineOptions` directly);
those Color numbers are the diagnostic, not the shipping behaviour.

Tests: `turntable::tests::the_region_estimate_sees_the_platter_rim_outside_the_capture_window`
(sensor 260 mm away, window 250-500 mm cutting the rim at ~200 mm): without the wide pool the
estimate lands on the table (plane z = 0, radius 175 mm); with it on the disc top, for both the
marker (dense) and the Feature/Color (support) search. `the_region_fallback_keeps_a_working_windowed_estimate`
pins every arm of `pick_estimate` with the measured numbers above. Both tests fail with the rule
removed (tried: fallback disabled — both fail; the no-perturbation arm removed — the pinning test
fails).

### 2.2 Rejected / not taken

- Averaging several frames' estimates: the rim is missing in every frame at this window, so the
  average is the same wrong plane.
- Raising the plane in Feature/Color: withdrawn on 2026-12-22 (wrong poses, cut feet).
- Keeping only the part's cluster: cuts overhangs.
- The planner's motion-based still-check (classify points still/turned over ~20° of turn, limit
  each height band to inside the nearest still point, remove already-fused scenery once): not
  implemented here — it is a large change (new filter state, a `Tracker::forget_points` path that
  must not disturb velocity/turn/return history), and the measurements below showed the window
  fix alone carries most of the gain. The cases it would still answer (seed 5, some Color passes)
  are listed as open in section 6.

## 3. Before / after

`region_probe`, base (`SCANCRAFT_TURNTABLE_REGION_FULL_DEPTH=0`) against the shipped rule
(`--new-defaults`). Region in the turntable frame: plane z is the height over the disc top
(−8 = the table under a flush platter, 0 = the disc top), R the radius in mm, bg the background
share of the fused cloud, cov the part-surface coverage, lost/bad the tracking frames. Every row
not listed is bit-identical between base and fix (all Color rows, all Marker rows except 4.28,
all wide-part rows, flat, desk60, wall150).

**4.28 (Marker, FF HD, 1 deg/frame, the eight switch times).** Base: R 191-193 with a piece of
the wall (bg 47.6-50.6 %, cov 94.5-95.0) at 660-780 ms; R 141-149, centre 28-33 mm off (cov
93.4-93.7) at 840-1200 ms; R 117 at 960 ms with the platter cropped (cov 90.4). Fix: every switch
R 147-148, centre on the axis, plane on the disc top, bg 0 %, cov 96.6-97.6 %.

**Scene matrix, 4 deg/frame, FF HD unless noted (seeds 1 and 5; seeds 2-4 and 0.5/1 deg on std in
the batches below).** Only rows that changed:

| scene | tracking | seed | base z / R / bg / cov / lost | fix z / R / bg / cov / lost |
| --- | --- | --- | --- | --- |
| std | Feature | 1 | −8 / 161 / 0 % / 65.7 % / 31 | 0 / 144 / 0 % / 99.1 % / 0 |
| std | Feature | 5 | −8 / 167 / 15.8 % / 78.1 % / 14 | unchanged (retry refused) |
| std | Feature Hybrid | 1 | −8 / 170 / 0.3 % / 63.3 % / 31 | 0 / 145 / 0.2 % / 98.9 % / 0 |
| desk5 | Feature | 1, 5 | −5 / 167 / 0-17.9 % / 65.7-78.2 % / 31-14 | 0 / 144 / 0 % / 99.1 % / 0-2 |
| desk20 | Feature | 1, 5 | −20 / 161-163 / 0-19.2 % / 65.7-80.8 % / 31-12 | 0 / 144-145 / 0 % / 99.1 % / 0-2 |
| desk60 | all | 1, 5 | no region in base either | unchanged |
| rim | Feature | 1, 5 | −8 / 180-187 / 0-29.3 % / 70.0-75.8 % / 31-25 | 0 / 182 / 0 % / 98.8-98.9 % / 0 |
| wall20 | Feature | 5 | −8 / 166 / 42.7 % / 68.0 % / 27 | 0 / 145 / 0 % / 99.0 % / 6 |
| wall60 | Feature | 1 | −8 / 169 / 0 % / 65.7 % / 31 | 0 / 145 / 0 % / 99.1 % / 0 |
| wall150 | all | 1, 5 | region already right | unchanged |
| wide95, wide115 | all | 1, 5 | see below | unchanged (retry refused) |
| flat | all | 1, 5 | plane already on the disc top | unchanged |

**Parts wider than the platter (wide95 half-width 95 mm, wide115 115 mm against a 105 mm disc).**
Base is bad there on its own (wide95 Feature: plane on the table, R 200-232, bg 37-45 %, cov
77-81 %; wide115 Marker: plane on the part's top face at +60 mm, cov 3 %). The ungated retry made
it catastrophically worse (section 2.1); the shipped bounds refuse the retry, so these rows are
bit-identical to base. Their pre-existing faults stay open (section 6).

**Std at 0.5 and 1 deg/frame and seeds 2-4** (batches re-measured with the gate; the gate changed
none of these rows against the ungated run):

| scene | tracking | seed / speed | base z / R / bg / cov / lost / bad | fix z / R / bg / cov / lost / bad |
| --- | --- | --- | --- | --- |
| std | Feature FF | 1 / 0.5 deg | −8 / 161 / 0 % / 100 % / 0 / 0 | 0 / 144 / 0 % / 98.8 % / 0 / 0 |
| std | Feature FF | 1 / 1 deg | −8 / 161 / 4.3 % / 100 % / 0 / 6 | 0 / 144 / 0 % / 98.9 % / 0 / 0 |
| std | Feature FF | 3 / 4 deg | −8 / 164 / 0 % / 73.1 % / 22 / 0 | 0 / 144 / 0 % / 99.1 % / 0 / 0 |
| std | Feature FF | 4 / 4 deg | −8 / 168 / 15.4 % / 78.0 % / 15 / 6 | 0 / 144 / 0 % / 99.2 % / 1 / 0 |
| std | Feature FF | 2, 5 / all | plane or retry already right / refused | unchanged |
| std | Feature Hybrid | 1 / 0.5 deg | −8 / 170 / 0.7 % / 99.5 % / 0 / 0 | 0 / 145 / 0.1 % / 98.3 % / 0 / 0 |
| std | Feature Hybrid | 1 / 1 deg | −8 / 170 / 12.1 % / 99.4 % / 0 / 19 | 0 / 145 / 0.2 % / 98.4 % / 0 / 0 |
| std | Feature Hybrid | 2-5 | plane already right or retry refused | unchanged |
| std | Marker, Color | all | — | unchanged (bit-identical) |

**The one systematic cost: the part's contact band.** Where base accidentally kept the part's
lowest 3 mm by putting the plane on the table (8 mm below the disc top), the corrected plane on
the disc top lets the crop's 3 mm plane margin drop that band, and Feature's tight crop no longer
fuses the platter top that used to bridge those cells: std Feature seed 1 loses 1.2-1.6 % of
coverage cells (100 -> 98.8-98.9 %, 99.5 -> 98.3-98.4 %) while background drops (up to 12.1 ->
0.2 %) and bad frames drop (up to 19 -> 0). This band cost is pre-existing behaviour of every
disc-top estimate — Marker passes show it too (their contact cells stay covered through the fused
platter top, which the Marker crop keeps; the flat 6 mm part already sits at cov 85-98.9 % in
base). Rows where base's wrong plane lost far more gain overall (seed 3: 73.1 -> 99.1 %). A
mitigation (lower the crop floor by the plane rise when the retry raises the plane) is listed in
section 6, not attempted here.

## 4. Tracking benchmark

`examples/track_bench`, full set (39 cases), base (`SCANCRAFT_TURNTABLE_REGION_FULL_DEPTH=0`)
against the shipped rule, `tools/eval/track_compare.py`. Seed 5 (the noise seed of 4.16):

- **35 of 39 cases have exactly the same quality numbers** — the fallback refuses itself wherever
  the windowed region already worked.
- Better: `feature-table-normal` lost 131 -> 0 frames, coverage 61.9 -> 100 %, background 10.3 ->
  0 %; `feature-uneven` lost 137 -> 0, coverage -> 100 %; `feature-held` lost 134 -> 0, worst pose
  127.8 -> 1.5 mm, coverage 60.9 -> 100 %. (These read as "came or went" in the compare tool
  because base had no valid error numbers at all — the pass was lost.)
- The one mixed case: `feature-step` (stop-and-go Feature passes). Base seed 5: lost 89 frames,
  bad 13, coverage 83.0 %, background 1.3 %, worst pose 14.3 mm. With the rule: lost 0, bad 72,
  coverage 99.3 %, background 0 %, worst pose 9.6 mm. Seed 1: base lost 25, bad 58, worst 98.3 mm,
  background 6.9 %; with the rule lost 0, bad 72, worst 10.6 mm, background 0 %. The trace shows
  why: in the feature-poor stretch (turn 70-110 deg) base *loses* the frames (86 of 90 lost or
  left out at seed 5) while the corrected region keeps tracking them with a systematic ~1.5 deg /
  6-9 mm offset. Base's lower bad count is survivorship. The region itself is right in both
  (base had the plane on the table, centre 39 mm off, radius 161-168; the rule puts it on the disc
  top, on the axis, R 144) — what suffers is Feature tracking on a stop-and-go pass with the still
  desk cropped out, the same interaction that keeps Color gated off (section 2.1). Left for the
  tracking track; listed in section 6.
- Seed 1: no limit crossed, 33 of 39 identical, the rest improvements (base lost, the rule tracks).

The always-on first version (section 2.1) was worse on this benchmark: `feature-table-slow` seed 5
bad 22 -> 41, coverage 98.2 -> 96.7 %, worst pose 46 -> 89 mm. The shipped fallback keeps that
case bit-identical to base.

## 5. Rules and versioning

**The switch.** `PipelineOptions::turntable_region_full_depth` (default *off*) turns the fallback
on for a pass. A pass captured before this change has no such key in its capture record, so
replay and Track Again read *off* and reproduce the old region bit for bit — the same pattern as
`COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES` and the other capture settings: the record carries
`turntable_region_full_depth` per session, `replay.rs` reads it (absent = false), Track Again
asks the same default as a new capture. New passes turn it on through
`turntable_region_full_depth_default()` — on for turntable passes with depth, off for Color
tracking (measured, section 2.1) and for handheld passes (no turntable filter); the env var
`SCANCRAFT_TURNTABLE_REGION_FULL_DEPTH=0` opts out everywhere, `=1` forces it on for diagnosis.
Laser modes never pool wide points (no depth image), and a pass without a turntable never builds
the filter, so both are unchanged by construction.

**Why a switch at all.** The fallback changes the region of a pass only when the windowed points
find no disc and the full pool does (or finds a distinctly nearer plane). Every other pass keeps
its old region exactly — measured: 35 of 39 benchmark cases at seed 5 and 33 of 39 at seed 1 have
identical quality numbers, and every Marker and Color probe row is bit-identical. The switch
exists so that a recorded pass can always be replayed with the rule it was captured under, and so
the owner can turn the new rule off if a scene disagrees with it.

**Owner's rules, checked.**

- *A crop must never cost part surface.* The fallback only ever *raises* the plane onto the disc
  top and tightens the radius onto the disc and the part; section 3 lists every scene where
  coverage moved. The one systematic cost is the part's contact band: with the plane on the disc
  top, the crop's 3 mm plane margin also drops the part's lowest 3 mm (pre-existing behaviour of
  every disc-top estimate, Marker passes included — they re-cover those cells through the fused
  platter top, Feature passes do not). Scenes where base accidentally kept the band by putting
  the plane on the table lose ~1 % of cells (std Feature seed 1: 100 -> 98.8 %); scenes where
  base's wrong plane lost far more gain (std Feature seed 3: 73.1 -> 99.1 %). The wide-part scenes
  are listed in section 3 with their numbers.
- *Scenery in the right place is fine, scenery fused in wrong places is not.* The fallback removes
  the still wall/desk from the region (4.28: background 47-51 % -> 0 %); the platter top itself
  stays where it is.
- *Tracking must not lose frames.* Section 4: no case lost more frames with the rule on; the
  Feature seed-5 cases went from 131/137/134 lost frames to 0.
- *A pass without a turntable is unchanged.* No filter, no wide points, no switch effect.
- *Old recordings replay with the rule they were made with.* The switch above; verified by the
  replay tests (`a record without the key replays with the old region`) and by the benchmark base
  runs (`SCANCRAFT_TURNTABLE_REGION_FULL_DEPTH=0` reproduces the pre-change numbers exactly).

## 6. Open

- **Color tracking keeps the old region rule** (the gate in section 2.1): its desk-taken fault
  (section 1.2) is not fixed. Forcing the rule on for Color moved `color-table-normal` from 0 to
  129 bad frames — cropping the still desk takes the static reference Color poses lean on.
- **feature-step (stop-and-go Feature passes)** is the one mixed benchmark case (section 4): the
  corrected region tracks every frame but with a systematic ~1.5 deg / 6-9 mm offset through the
  feature-poor stretch, where base lost those frames instead. A tracking interaction, not a
  cropping fault (coverage up, scenery zero, worst error down in both seeds); left for the
  tracking track.
- **The planner's still-check design** (classify points still/turned over ~20 deg of turn, limit
  each height band to inside the nearest still point, remove already-fused scenery once) was not
  implemented: the window fallback carries the measured gain, and the still-check is a large
  change (new filter state, a `Tracker::forget_points` path that must not disturb velocity, turn
  and return history). It remains the answer for scenery that stands *inside* the swept circle.
- **Not tried:** real scanner recordings (the published `usb-pop4-v1` set has no turntable pass
  with a wall behind it), the app window, Continue Pass with the new rule, 0.5 deg on every scene
  (measured on std only).
- **The contact-band cost** (section 3): when the retry raises the plane onto the disc top, the
  crop's 3 mm margin drops the part's lowest 3 mm where base's lower plane had kept them
  (~1.2-1.6 % of cells in four std Feature rows). Mitigation not attempted: lower the crop floor
  by the plane rise when the retry takes over (keeps the band and the platter top, as base did) —
  needs its own benchmark run because a fused platter top can let Feature poses slide.
- **Pre-existing faults the retry now refuses to touch** (measured, unchanged from base): parts
  wider than the platter (wide115 Marker coverage 3 %, plane on the part's top face; wide95
  Feature background 37-45 %), desk60 (no region found in base either), std Feature seed 5 at
  4 deg (plane on the table, background 15.8 %, coverage 78.1 % — the retry found nothing better
  within the correction bounds).
