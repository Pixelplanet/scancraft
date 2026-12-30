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

### 2.1 The region estimate sees the depth outside the capture window (shipped, behind a switch)

Root cause of 4.28 (measured, section 1.1): the window's near limit cuts the platter's near rim,
so the plane fit sees no complete disc. `FrameGeometry` carries the full, unwindowed depth image
(`depth`) next to the windowed cloud (`cloud`), so the estimate can pool points back-projected
from the full image at half the near limit (same far limit). Only the estimate sees these points;
the crop still applies to the windowed cloud, and laser modes (no depth image) are untouched.

Behind `PipelineOptions::turntable_region_full_depth` (default off, so every pass captured before
replays as it ran; the capture record keeps it per session as `turntable_region_full_depth`; new
passes turn it on via `turntable_region_full_depth_default`, `SCANCRAFT_TURNTABLE_REGION_FULL_DEPTH=0`
opts out; Track Again asks the same default). Measured effect (probe, section 3): 4.28 fixed at
every switch time; Feature seeds 1/3/4 fixed; Marker unchanged.

**Not for Color tracking** (measured on the tracking benchmark, seed 1, rule forced on for every
turntable mode): cropping the still desk out of the region takes the static reference Color poses
lean on, and the pass drifts — `color-table-normal` went from 0 to 129 bad frames (wrong-pose
share 0 -> 71 %, median position 0.53 -> 16.6 mm) where base tracked its 21 % of frames correctly.
`feature-table-normal` improved instead (lost 142 -> 0 frames, coverage 58 -> 100 %, bad 0) and no
marker or Feature case got worse, so the default excludes Color (and handheld, which never builds
the filter). Color keeps the old region rule; its desk-taken fault (section 1.2) stays open — see
section 6. The rule stays forceable for diagnosis (`--full-depth`, `PipelineOptions` directly);
those Color numbers are the diagnostic, not the shipping behaviour.

Test: `turntable::tests::the_region_estimate_sees_the_platter_rim_outside_the_capture_window`
(sensor 260 mm away, window 250-500 mm cutting the rim at ~200 mm): without the wide pool the
estimate lands on the table (plane z = 0, radius 175 mm); with it on the disc top. The test fails
with the wide pool disabled (tried: plane z = -0.03, radius 174.96) and passes with it, for both
the marker (dense) and the Feature/Color (support) search.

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

(Filled in below.)

## 4. Tracking benchmark

(Filled in below.)

## 5. Rules and versioning

(Filled in below.)
