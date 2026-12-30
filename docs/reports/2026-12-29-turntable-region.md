# The turntable's capture region must not depend on the picture it is taken from

Job j-20261229-223947-d4ea, branch `agent/j-20261229-223947-d4ea` (base `b6dcdba6`).
Faults: open-issues 4.28 (the region varies with the frame) and 4.16 point 1 (the table taken
for the turntable). Code: `crates/scancraft-pipeline/src/turntable.rs`. All numbers here are
simulator measurements (`crates/scancraft-pipeline/examples/region_probe`,
`examples/track_bench`); no private recording was used.

Checklist (a line is ticked only when it is done, tested, committed and pushed):

- [x] 1. The region varies (4.28): reproduced with numbers (section 1.1), fixed, measured before/after (section 3, Appendix A).
- [ ] 2. Table taken for the turntable (4.16 point 1): reproduced with numbers, fixed, measured before/after. Status: the brief's five marker cases no longer reproduce on this base (section 1.2); the fault lives on in Feature/Color. Fixed for Feature (benchmark seed 5: lost 131 -> 0 frames, coverage 62 -> 100 %, background 10 -> 0 %); Color measured with the rule forced on and deliberately left on the old rule — open (sections 2.1, 6).
- [ ] Owner's rules: a crop never costs part surface; no frame lost to the fix; a pass without a turntable is unchanged; old recordings replay with the rule they were made with. Status: met except the first — the contact-band cost (section 3) drops 1.2-1.6 % of part coverage cells in four std Feature seed-1 rows; root-caused in section 6: the band within the 3 mm plane margin above the adopted plane is excluded by the existing `above_base`/`contains` anti-slide rule, not by the retry, and keeping it would readmit the disc top into the model — an owner trade-off, left open; measured: buying the band back with a smaller plane margin costs 31 of 40 frames at 4 deg/frame Full-field HD (section 6). No row in the 142-row matrix or the benchmark loses frames, a pass without a turntable never builds the filter, and the capture-record switch replays old recordings with their own rule (section 5).
- [x] 4. Before/after table: region centre, radius, plane height, part/platter/background shares, over the scene matrix — Appendix A, one table, 142 rows: all listed scenes x Marker/Feature/Color, the 4.28 frames at all eight switch times; five seeds, both lights and 0.5/1/4 deg on std; seeds 1+5 at 4 deg (FF HD, Hybrid HD also on rim/wide115) on the other scenes (coverage statement in section 3).
- [ ] 5. Tracking benchmark (`tests/track_bench.rs`, `examples/track_bench`): no case worse. Status: one mixed case, `feature-step` (section 4) — lost 89 -> 0 frames, coverage 83 -> 99.3 %, worst pose 14.3 -> 9.6 mm, but bad frames 13 -> 72 (base's lower count is survivorship: it lost the feature-poor stretch); the compare tool flags it. Everything else identical or better at seeds 1, 2, 3 and 5 (seeds 2 and 3: all 39 cases exactly identical, no limit crossed — section 4).
- [x] 6. Final checks: tests of the touched crates, all app tests, `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`; this report, the AGENTS.md session-log line and open-issues 4.16/4.28 updated; everything committed and pushed. Done on the final code: app suite 1314 passed / 0 failed / 42 ignored, `scancraft-pipeline --lib --tests` 247 passed / 0 failed / 25 ignored, `scancraft-driver --lib --tests` 81 passed / 0 failed, Windows cross-check exit 0 (all with `--skip discovery`, `CARGO_INCREMENTAL=0`, `--release`, one build at a time).

Review follow-up (run 3, 2026-12-30, code commits `4009aa5c`..`7f2bb8cf`, this section in the
report commit): the independent review's three
findings checked — 1 (high) and the code cause of 2 fixed with re-pinned tests, 3 held open for
the owner/tracking track; benchmark seeds 5 and 1 bit-identical old vs new, matrix diff clean.
See **"After the review"** at the end of this report; open-issues 4.16/4.28 updated.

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

> **Superseded by the review follow-up (run 3, 2026-12-30) — see "After the review" at the end
> of this report.** The unverified-nearer-plane arm is deleted (it cropped a low, wide part
> away) and the −2 mm lower rise bound is dropped (it threw away verified discs): the retry now
> wins only with a verified disc rim of its own. Benchmark seeds 5 and 1 bit-identical old vs
> new (39/39 cases each); the matrix diff in "After the review" lists every changed row.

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

**Not for Color tracking.** The first measurement (always-on pool, benchmark seed 1, rule forced
on for every turntable mode): cropping the still desk out of the region takes the static reference
Color poses lean on, and the pass drifts — `color-table-normal` went from 0 to 129 bad frames
(wrong-pose share 0 -> 71 %, median position 0.53 -> 16.6 mm) where base tracked its 21 % of
frames correctly. Re-measured with the shipped fallback (`region_probe --full-depth --modes Color`, std scene):
seed 1 at 4 deg/frame trades 31 lost frames for 31 bad ones **and** background 0 -> 35.6 %
(FF HD) / 0.3 -> 23.4 % (Hybrid HD) — the pass tracks every frame but the poses are wrong
without the still desk, so part points land off the surface (coverage 65.8 -> 76.4 % /
63.2 -> 78.5 %); at 1 deg/frame it improves (bad 8 -> 0 and 23 -> 0, background 5.1/12.1 ->
0/0.2 %) at the same ~1 % contact-band coverage cost as Feature (100 -> 99.0 % /
99.5 -> 98.4 %); seed 5 is unchanged everywhere (the retry refuses itself or the plane is
already right). Mixed, and the 4 deg case is the common turntable speed, so the default
excludes Color (and handheld, which never builds the filter). Color keeps the old region rule; its desk-taken
fault (section 1.2) stays open — see section 6. The rule stays forceable for diagnosis
(`--full-depth`, `PipelineOptions` directly); those Color numbers are the diagnostic, not the
shipping behaviour.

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
- "Looks still" alone as the crop rule, and taking the centre from a partial rim: not tried here —
  the plan's own analysis rejects both (platter and round parts look still too; a partial rim
  shrinks the radius before any proof), and the measurements below showed the window fix alone
  carries the gain without them.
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
share of the fused cloud, cov the part-surface coverage, lost/bad the tracking frames.

**Coverage.** The full matrix is 142 rows and is printed in full in Appendix A: every scene
below (4.28 with its eight switch times, std = the simulator's vase + cylinder + block, wide95,
wide115, flat, rim, wall20/60/150, desk5/20/60) × Marker/Feature/Color; std additionally with
both lights (FF HD and Hybrid HD), five noise seeds and 0.5/1/4 deg a frame; rim and wide115
also with Hybrid HD; the remaining scenes with FF HD, seeds 1 and 5, at 4 deg a frame. Of the
142 rows, 118 are bit-identical between base and fix, 20 changed rows improve every metric
(coverage up, background down, lost and bad frames down), and 4 rows trade part coverage for
zero background — the contact-band cost below. No row anywhere loses frames, gains background
or gains bad frames. The tables below list only the rows that changed.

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

**The platter top itself drops out of the changed Feature rows.** In all 16 changed Feature rows
the fused platter share goes from 43-56 % to 0 %: with the plane on the disc top, `contains()`
crops everything at or below plane + 3 mm unless a base support (the body under the plane,
`body_under`) covers it, and these estimates carry none, so the disc top — scenery in the right
place — is cropped along with the contact band. This is not new behaviour: base shows the same
wherever its plane lands on the disc top (4.28 at 960 ms: platter 0 %, cov 90.4 %; the flat
scene's Feature and Color rows: platter 0 %), and Marker estimates in these scenes do carry the
table as a base and keep the platter top (52-60 %). The owner's rules protect part surface, not
scenery in the right place, so this is allowed; it does change what a Feature pass cloud looks
like (the disc is no longer fused in these scenes). Listed in section 6.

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
- Seeds 2 and 3 (added in extra turn 3, 2026-12-30, full set both rules, clean tree):
  **all 39 cases have exactly the same quality numbers at both seeds, no limit crossed** — at
  these noise seeds the windowed estimate already finds the disc in every benchmark scene, so
  the fallback never fires (the region_probe matrix seed-2 rows are likewise identical base
  against fix, 6 rows; the env opt-out is proven to reach the benchmark by the seed-5
  differential above). The benchmark differences live at seeds 1 and 5. Base itself has large
  pre-existing faults at seeds 2 and 3 (`color-held` bad 17 / lost 131 at seed 2, bad 144 at
  seed 3; `color-vase` background 73.8 % at seed 2, bad 172 at seed 3; `color-step` bad 72 at
  both; `feature-step` bad 61 / 76; `feature-held-fast` lost 146 at seed 2) — base's own
  tracking faults, unchanged by the rule (Color stays gated off), not regressions.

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
`turntable_region_full_depth_default()` — on for every pass that can build a turntable filter
(Auto included: the filter is built when the switch fires), off for Color tracking (measured,
section 2.1) and for handheld passes (no turntable filter); the env var
`SCANCRAFT_TURNTABLE_REGION_FULL_DEPTH=0` opts out everywhere (any other value leaves the
default; forcing the rule on for diagnosis is `--full-depth` / `PipelineOptions` directly).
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
  replay test `a_session_replays_with_the_region_rule_it_ran_with_and_an_old_one_without`
  (`apps/scancraft/src/replay.rs`) and by the benchmark base runs
  (`SCANCRAFT_TURNTABLE_REGION_FULL_DEPTH=0` reproduces the pre-change numbers exactly).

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
- **Not tried:** real scanner recordings — the published `usb-pop4-v1` set's three passes are
  Cross Lines + Marker, Single Line + Marker and VCSEL Rapid + Feature (laser and slot modes,
  which never pool wide points), so no published recording exercises the fallback; the app
  window; Continue Pass with the new rule; 0.5 deg on every scene (measured on std only).
- **The contact-band cost** (section 3): when the retry raises the plane onto the disc top, the
  crop's 3 mm margin drops the part's lowest 3 mm where base's lower plane had kept them
  (~1.2-1.6 % of cells in four std Feature rows). Mitigation not attempted: lower the crop floor
  by the plane rise when the retry takes over (keeps the band and the platter top, as base did) —
  needs its own benchmark run because a fused platter top can let Feature poses slide.
- **The platter top is no longer fused in the changed Feature rows** (section 3): allowed by the
  owner's rules (scenery in the right place), pre-existing for disc-top planes, but a visible
  behaviour change — a Feature pass cloud in these scenes shows the part alone, without the disc.
  The same mitigation as the contact band would restore it.
- **Pre-existing faults the retry now refuses to touch** (measured, unchanged from base): parts
  wider than the platter (wide115 Marker coverage 3 %, plane on the part's top face; wide95
  Feature background 37-45 %), desk60 (no region found in base either), std Feature seed 5 at
  4 deg (plane on the table, background 15.8 %, coverage 78.1 % — the retry found nothing better
  within the correction bounds).

### Attempts after the first review round (extra turn, 2026-12-30 05:40-06:20 UTC)

- **The contact-band mitigation was implemented and measured — a negative result.** When the
  retry adopts a higher plane, `pick_estimate` now gave the adopted region a `base` reaching the
  crop floor back down by the plane rise (`RegionBase { depth_mm: rise, radius_mm: region.radius_mm }`,
  only when the adopted estimate had no base), the codebase's own idiom (`review()` does the same:
  "the body under a disc's top always stays"). Re-measured on all 16 rows the retry changes
  (std Feature seeds 1/3/4 at 0.5/1/4 deg FF and Hybrid, desk5/20, rim, wall20/60/150): the output
  is **byte-identical** to the shipped rule — the instrumented run confirms the base is set
  (`rise=7.97`, radius 144.1) yet the platter share stays 0 % and coverage stays 98.8-99.2 %. The
  change was reverted; the branch keeps the fully verified state. The gate behind the negative
  result was isolated in the next sitting — see the next bullet.
  Side effects any `base`-based fix must handle, mapped while reading: `measure_disc` refuses to
  measure when `base` is set ("the disc is kept: it may be the part's foot"), recovery-only frames
  clear `base` deliberately, `above_base` activates only with a base, and `widened()` preserves it.
- **The contact-band cost, root-caused (extra turn 2, 2026-12-30 05:47-05:58 UTC, diagnostics
  reverted, clean binary re-verified against the pushed row).** Instrumenting the crop path
  (temporary prints, since removed) showed: the `base` does reach the volume `kept()` crops with
  (`volbase=true vdepth=1000 vbrad=144.1 vrad=118.1 vmar=3.0`), and `anchor_after_locate` never
  fires in these rows (the estimate-time anchor wins), so no region copy loses it. The gate is
  `above_base()` at `crates/scancraft-pipeline/src/lib.rs:1399`: whenever `region.base.is_some()`,
  the cloud and the fill are filtered to points with height **above** `plane_margin_mm` (3 mm)
  before registration. With the base set, `contains()` keeps the band (h <= 3 mm within the base
  radius) and `above_base` then removes that same band; without the base (shipped rule),
  `contains()` removes it directly. Same point set either way — the byte-identical output is
  fully explained. Consequence: the contact-band cost is not a fault of the retry, it is the
  existing plane-margin rule meeting the raised plane. The band within 3 mm above the disc top is
  deliberately kept out of registration and fusion in Feature/Color passes (lib.rs:1407: what
  lies under the plane "looks the same at every angle ... better lost than guessed"; the review of
  2026-12-23 measured an 11.8 deg slide after five dropped frames without the rule). Keeping a
  part's foot band would mean readmitting disc-top points into the model — the exact fault the
  rule prevents. That is an owner trade-off (part foot within 3 mm of the platter vs the
  anti-slide rule), not a change to make unilaterally; any change also needs the full
  verification round, which did not fit the remaining run time.
- **The band cannot be bought back by shrinking the plane margin (extra turn 2, measured,
  reverted).** Local experiment: override `plane_margin_mm` 3 -> 2 and 3 -> 1 on the adopted
  estimate (wrapper around `pick_estimate`, since reverted; the clean binary was rebuilt and
  re-verified against the Appendix A rows). Six std Feature seed-1 rows, coverage % (lost frames
  where any):

  | margin | FF 0.5 deg | FF 1 deg | FF 4 deg | Hyb 0.5 deg | Hyb 1 deg | Hyb 4 deg |
  | --- | --- | --- | --- | --- | --- | --- |
  | 3 (shipped) | 98.8 | 98.9 | 99.1 | 98.3 | 98.4 | 98.9 |
  | 2 | 100.0 | 100.0 | 65.7, **31 of 40 lost** | 99.5 | 99.5 | 99.9 |
  | 1 | 100.0 | 100.0 | 65.7, **31 of 40 lost** | 99.5 | 99.5 | 99.9 |

  Platter and background shares stay 0-0.3 % in every cell. Shrinking the margin recovers the
  part-foot band at slow turns but poisons registration at 4 deg/frame in Full-field HD — the
  band/disc-top points let the pose slide, the reviewed failure mode the margin exists for
  (lib.rs:1407). The owner's two rules conflict here: keeping the foot band costs frames at fast
  turns. The shipped default (margin 3) keeps frames; a speed-dependent margin would be a design
  change for the follow-up and was not shipped (no full verification round fit the remaining run
  time).
- **feature-step (checklist line 5), diagnosed from the existing traces:** base loses the
  feature-poor stretch (turn 70-110 deg, 86 of 90 frames lost or left out at seed 5) while the
  corrected region keeps tracking it with a systematic ~1.5 deg / 6-9 mm offset — the compare tool
  crosses 2 limits at seed 5 (bad 13 -> 72, median position 0.42 -> 0.86 mm) and none at seed 1.
  The offset is a Feature-acceptance problem with the still desk cropped out, not a cropping fault
  (coverage 83 -> 99.3 %, background -> 0 %, worst pose 14.3 -> 9.6 mm). The fix belongs to the
  tracking track: Feature must refuse sliding poses in feature-poor stretches instead of either
  losing them (base) or accepting them offset (fix).
- **Color (checklist line 2), diagnosed from the forced-on measurements:** at 1 deg/frame the rule
  improves Color (bad 8 -> 0 and 23 -> 0, background 5.1/12.1 -> 0/0.2 %); at 4 deg/frame it breaks
  it (31 lost -> 31 bad, background 0 -> 35.6 %). The faster the turn, the more the pose leans on
  the still desk. A region-only answer would have to keep a still reference for tracking while
  cropping it from fusion — the current single-region design cannot express that; it needs the
  tracking track (a separate tracking volume, or a still-reference term in the pose fit).

## Appendix A. The full before/after matrix (142 rows)

One row per scene x tracking x light x seed x speed (x switch time for 4.28). Centre (x,y)
in mm in the turntable frame, z the plane height over the disc top, R the radius in mm;
part/platter/bg the shares of the fused cloud on the part, on the disc, elsewhere;
cov the part-surface coverage in %, lost/bad the tracking frames. **changed** marks the
24 rows that differ between base and fix; the other 118 are bit-identical.

| case | base centre, z, R | base part/platter/bg % | base cov %, lost/bad | fix centre, z, R | fix part/platter/bg % | fix cov %, lost/bad |
| --- | --- | --- | --- | --- | --- | --- |
| 4.28, Marker, FF HD, seed 0, 1 deg, switch 1080 ms **changed** | (30.5,-13.4) z -8 R 141 | 32.2/67.8/0 | 93.5 0/0 | (0,0) z 0 R 148 | 32.6/67.4/0 | 96.6 0/0 |
| 4.28, Marker, FF HD, seed 0, 1 deg, switch 1200 ms **changed** | (33.1,-12.3) z -8 R 142 | 31.7/68.3/0 | 93.6 0/0 | (0,0) z 0 R 148 | 32.1/67.9/0 | 96.3 0/0 |
| 4.28, Marker, FF HD, seed 0, 1 deg, switch 660 ms **changed** | (16.2,-15.6) z -8 R 191 | 18/34.4/47.6 | 94.8 0/3 | (0,-0.1) z 0 R 148 | 35/65/0 | 97 0/0 |
| 4.28, Marker, FF HD, seed 0, 1 deg, switch 720 ms **changed** | (16.7,-15.9) z -8 R 191 | 17.8/34.5/47.7 | 95 0/3 | (0,0) z 0 R 148 | 34.7/65.3/0 | 96.9 0/0 |
| 4.28, Marker, FF HD, seed 0, 1 deg, switch 780 ms **changed** | (18.2,-15.6) z -8 R 193 | 16.2/33.2/50.6 | 94.5 0/3 | (0,0) z 0 R 147 | 34.3/65.7/0 | 96.7 0/0 |
| 4.28, Marker, FF HD, seed 0, 1 deg, switch 840 ms **changed** | (28.3,-14.4) z -8 R 149 | 33.5/66.5/0 | 93.7 0/0 | (0,0) z 0 R 148 | 34.1/65.9/0 | 96.6 0/0 |
| 4.28, Marker, FF HD, seed 0, 1 deg, switch 900 ms **changed** | (28.9,-14.6) z -8 R 146 | 33/67/0 | 93.4 0/0 | (0,0) z 0 R 148 | 33.7/66.3/0 | 96.4 0/0 |
| 4.28, Marker, FF HD, seed 0, 1 deg, switch 960 ms **changed** | (-14.4,-28) z 0.1 R 117 | 100/0/0 | 90.4 0/0 | (0,0) z 0 R 148 | 33.3/66.7/0 | 96.6 0/0 |
| 4.28-near150, Marker, FF HD, seed 0, 1 deg, switch 1080 ms | (0,-1.1) z 0.1 R 148 | 39.8/60.2/0 | 97.6 0/0 | (0,-1.1) z 0.1 R 148 | 39.8/60.2/0 | 97.6 0/0 |
| 4.28-near150, Marker, FF HD, seed 0, 1 deg, switch 1200 ms | (0,-1.1) z 0.1 R 147 | 39.7/60.3/0 | 97.3 0/0 | (0,-1.1) z 0.1 R 147 | 39.7/60.3/0 | 97.3 0/0 |
| 4.28-near150, Marker, FF HD, seed 0, 1 deg, switch 660 ms | (0,-1) z 0 R 146 | 40.3/59.7/0 | 97.6 0/0 | (0,-1) z 0 R 146 | 40.3/59.7/0 | 97.6 0/0 |
| 4.28-near150, Marker, FF HD, seed 0, 1 deg, switch 720 ms | (0,-1) z 0 R 146 | 40.4/59.6/0 | 97.5 0/0 | (0,-1) z 0 R 146 | 40.4/59.6/0 | 97.5 0/0 |
| 4.28-near150, Marker, FF HD, seed 0, 1 deg, switch 780 ms | (0,-1) z 0 R 147 | 40.2/59.8/0 | 97.4 0/0 | (0,-1) z 0 R 147 | 40.2/59.8/0 | 97.4 0/0 |
| 4.28-near150, Marker, FF HD, seed 0, 1 deg, switch 840 ms | (0,-1.2) z 0 R 147 | 40.4/59.6/0 | 97.4 0/0 | (0,-1.2) z 0 R 147 | 40.4/59.6/0 | 97.4 0/0 |
| 4.28-near150, Marker, FF HD, seed 0, 1 deg, switch 900 ms | (0,-1.2) z 0 R 147 | 40.2/59.8/0 | 97.5 0/0 | (0,-1.2) z 0 R 147 | 40.2/59.8/0 | 97.5 0/0 |
| 4.28-near150, Marker, FF HD, seed 0, 1 deg, switch 960 ms | (0,-1.2) z 0 R 147 | 39.9/60.1/0 | 97.6 0/0 | (0,-1.2) z 0 R 147 | 39.9/60.1/0 | 97.6 0/0 |
| desk20, Color, FF HD, seed 1, 4 deg | (4.1,-38.9) z -20 R 163 | 23.6/39.8/36.6 | 61.1 12/19 | (4.1,-38.9) z -20 R 163 | 23.6/39.8/36.6 | 61.1 12/19 |
| desk20, Color, FF HD, seed 5, 4 deg | (5.2,-38.5) z -20 R 161 | 32.6/43.9/23.5 | 81.2 12/7 | (5.2,-38.5) z -20 R 161 | 32.6/43.9/23.5 | 81.2 12/7 |
| desk20, Feature, FF HD, seed 1, 4 deg **changed** | (4.1,-38.9) z -20 R 163 | 45.8/54.2/0 | 65.7 31/0 | (0.2,-3.1) z 0 R 145 | 100/0/0 | 99.1 0/0 |
| desk20, Feature, FF HD, seed 5, 4 deg **changed** | (5.2,-38.5) z -20 R 161 | 34.3/46.5/19.2 | 80.8 12/7 | (0,-1.5) z 0 R 144 | 100/0/0 | 99.1 2/0 |
| desk20, Marker, FF HD, seed 1, 4 deg | (0,-2) z 0 R 142 | 47.4/52.6/0 | 100 0/0 | (0,-2) z 0 R 142 | 47.4/52.6/0 | 100 0/0 |
| desk20, Marker, FF HD, seed 5, 4 deg | (-0.1,-2.2) z 0 R 143 | 47/53/0 | 100 0/0 | (-0.1,-2.2) z 0 R 143 | 47/53/0 | 100 0/0 |
| desk5, Color, FF HD, seed 1, 4 deg | (3.8,-36.9) z -5 R 167 | 47.1/52.9/0 | 65.7 31/0 | (3.8,-36.9) z -5 R 167 | 47.1/52.9/0 | 65.7 31/0 |
| desk5, Color, FF HD, seed 5, 4 deg | (5.5,-37.5) z -5 R 167 | 35/44.4/20.6 | 78.7 14/7 | (5.5,-37.5) z -5 R 167 | 35/44.4/20.6 | 78.7 14/7 |
| desk5, Feature, FF HD, seed 1, 4 deg **changed** | (3.8,-36.9) z -5 R 167 | 46.9/53.1/0 | 65.7 31/0 | (0.2,-2.1) z 0 R 144 | 100/0/0 | 99.1 0/0 |
| desk5, Feature, FF HD, seed 5, 4 deg **changed** | (5.5,-37.5) z -5 R 167 | 36.5/45.6/17.9 | 78.2 14/7 | (-0.1,-2.6) z 0 R 144 | 100/0/0 | 99.1 2/0 |
| desk5, Marker, FF HD, seed 1, 4 deg | (-0.1,-1.9) z 0 R 143 | 48.9/51.1/0 | 100 0/0 | (-0.1,-1.9) z 0 R 143 | 48.9/51.1/0 | 100 0/0 |
| desk5, Marker, FF HD, seed 5, 4 deg | (0.1,-2) z 0 R 143 | 48.5/51.5/0 | 100 0/0 | (0.1,-2) z 0 R 143 | 48.5/51.5/0 | 100 0/0 |
| desk60, Color, FF HD, seed 1, 4 deg | (nan,nan) z nan R nan | 4.1/14/82 | 37.9 0/39 | (nan,nan) z nan R nan | 4.1/14/82 | 37.9 0/39 |
| desk60, Color, FF HD, seed 5, 4 deg | (nan,nan) z nan R nan | 4.9/15.5/79.7 | 38.8 0/39 | (nan,nan) z nan R nan | 4.9/15.5/79.7 | 38.8 0/39 |
| desk60, Feature, FF HD, seed 1, 4 deg | (nan,nan) z nan R nan | 12.2/15/72.7 | 50.4 0/39 | (nan,nan) z nan R nan | 12.2/15/72.7 | 50.4 0/39 |
| desk60, Feature, FF HD, seed 5, 4 deg | (nan,nan) z nan R nan | 12.2/15.1/72.7 | 50.7 0/39 | (nan,nan) z nan R nan | 12.2/15.1/72.7 | 50.7 0/39 |
| desk60, Marker, FF HD, seed 1, 4 deg | (5.7,-38.8) z -60 R 178 | 35.2/44.9/19.8 | 99.4 0/0 | (5.7,-38.8) z -60 R 178 | 35.2/44.9/19.8 | 99.4 0/0 |
| desk60, Marker, FF HD, seed 5, 4 deg | (4.4,-39) z -60 R 166 | 38.5/47.7/13.8 | 99.8 0/0 | (4.4,-39) z -60 R 166 | 38.5/47.7/13.8 | 99.8 0/0 |
| flat, Color, FF HD, seed 1, 4 deg | (0.1,-3.4) z 0 R 143 | 100/0/0 | 85.1 31/0 | (0.1,-3.4) z 0 R 143 | 100/0/0 | 85.1 31/0 |
| flat, Color, FF HD, seed 5, 4 deg | (0.4,-3.4) z 0 R 145 | 100/0/0 | 98.9 6/0 | (0.4,-3.4) z 0 R 145 | 100/0/0 | 98.9 6/0 |
| flat, Feature, FF HD, seed 1, 4 deg | (0.1,-3.4) z 0 R 143 | 100/0/0 | 85 31/0 | (0.1,-3.4) z 0 R 143 | 100/0/0 | 85 31/0 |
| flat, Feature, FF HD, seed 5, 4 deg | (0.4,-3.4) z 0 R 145 | 85/0/15 | 98.9 0/6 | (0.4,-3.4) z 0 R 145 | 85/0/15 | 98.9 0/6 |
| flat, Marker, FF HD, seed 1, 4 deg | (0,-1.6) z 0 R 145 | 57.5/42.5/0 | 100 2/0 | (0,-1.6) z 0 R 145 | 57.5/42.5/0 | 100 2/0 |
| flat, Marker, FF HD, seed 5, 4 deg | (0,-1.9) z 0 R 145 | 57.4/42.6/0 | 100 0/0 | (0,-1.9) z 0 R 145 | 57.4/42.6/0 | 100 0/0 |
| rim, Color, FF HD, seed 1, 4 deg | (20.2,-41.1) z -8 R 180 | 33.9/66.1/0 | 70 31/0 | (20.2,-41.1) z -8 R 180 | 33.9/66.1/0 | 70 31/0 |
| rim, Color, FF HD, seed 5, 4 deg | (18.7,-39.9) z -8 R 187 | 26.9/39.7/33.5 | 76.6 25/3 | (18.7,-39.9) z -8 R 187 | 26.9/39.7/33.5 | 76.6 25/3 |
| rim, Color, Hybrid HD, seed 1, 4 deg | (69.6,-25.8) z 0 R 77 | 99.9/0/0.1 | 44.2 29/10 | (69.6,-25.8) z 0 R 77 | 99.9/0/0.1 | 44.2 29/10 |
| rim, Color, Hybrid HD, seed 5, 4 deg | (69.7,-26.2) z 0 R 145 | 99.8/0/0.2 | 62.2 14/25 | (69.7,-26.2) z 0 R 145 | 99.8/0/0.2 | 62.2 14/25 |
| rim, Feature, FF HD, seed 1, 4 deg **changed** | (20.2,-41.1) z -8 R 180 | 33.6/66.4/0 | 70 31/0 | (0,-2) z 0 R 182 | 100/0/0 | 98.8 0/0 |
| rim, Feature, FF HD, seed 5, 4 deg **changed** | (18.7,-39.9) z -8 R 187 | 25/45.8/29.3 | 75.8 25/2 | (0.1,-2.9) z 0 R 182 | 100/0/0 | 98.9 0/0 |
| rim, Feature, Hybrid HD, seed 1, 4 deg | (69.6,-25.8) z 0 R 155 | 99.8/0/0.2 | 68.3 11/28 | (69.6,-25.8) z 0 R 155 | 99.8/0/0.2 | 68.3 11/28 |
| rim, Feature, Hybrid HD, seed 5, 4 deg | (69.7,-26.2) z 0 R 155 | 99.8/0/0.2 | 62.5 14/25 | (69.7,-26.2) z 0 R 155 | 99.8/0/0.2 | 62.5 14/25 |
| rim, Marker, FF HD, seed 1, 4 deg | (0,-1.6) z 0 R 178 | 29.7/48.5/21.8 | 99.8 2/0 | (0,-1.6) z 0 R 178 | 29.7/48.5/21.8 | 99.8 2/0 |
| rim, Marker, FF HD, seed 5, 4 deg | (0,-2) z 0 R 179 | 31/51.5/17.5 | 99.6 0/0 | (0,-2) z 0 R 179 | 31/51.5/17.5 | 99.6 0/0 |
| rim, Marker, Hybrid HD, seed 1, 4 deg | (69.5,-15.5) z -7.7 R 219 | 100/0/0 | 31.1 20/17 | (69.5,-15.5) z -7.7 R 219 | 100/0/0 | 31.1 20/17 |
| rim, Marker, Hybrid HD, seed 5, 4 deg | (69.9,-15.6) z -7.7 R 219 | 100/0/0 | 30.9 17/20 | (69.9,-15.6) z -7.7 R 219 | 100/0/0 | 30.9 17/20 |
| std, Color, FF HD, seed 1, 0.5 deg | (4.2,-38.9) z -8 R 161 | 43.9/56.1/0 | 100 0/0 | (4.2,-38.9) z -8 R 161 | 43.9/56.1/0 | 100 0/0 |
| std, Color, FF HD, seed 1, 1 deg | (4.2,-38.9) z -8 R 161 | 39.7/55.2/5.1 | 100 0/8 | (4.2,-38.9) z -8 R 161 | 39.7/55.2/5.1 | 100 0/8 |
| std, Color, FF HD, seed 1, 4 deg | (4.2,-38.9) z -8 R 161 | 46.4/53.6/0 | 65.8 31/0 | (4.2,-38.9) z -8 R 161 | 46.4/53.6/0 | 65.8 31/0 |
| std, Color, FF HD, seed 2, 4 deg | (-0.1,-2.8) z 0 R 145 | 100/0/0 | 85.1 15/3 | (-0.1,-2.8) z 0 R 145 | 100/0/0 | 85.1 15/3 |
| std, Color, FF HD, seed 3, 4 deg | (3.4,-39) z -8 R 164 | 45.9/53.8/0.3 | 73.1 22/2 | (3.4,-39) z -8 R 164 | 45.9/53.8/0.3 | 73.1 22/2 |
| std, Color, FF HD, seed 4, 4 deg | (4.3,-39) z -8 R 168 | 34.2/44.5/21.3 | 78.3 13/8 | (4.3,-39) z -8 R 168 | 34.2/44.5/21.3 | 78.3 13/8 |
| std, Color, FF HD, seed 5, 0.5 deg | (5.4,-38.8) z -8 R 167 | 44/56/0 | 100 0/0 | (5.4,-38.8) z -8 R 167 | 44/56/0 | 100 0/0 |
| std, Color, FF HD, seed 5, 1 deg | (5.4,-38.8) z -8 R 167 | 39.5/52.1/8.4 | 100 0/16 | (5.4,-38.8) z -8 R 167 | 39.5/52.1/8.4 | 100 0/16 |
| std, Color, FF HD, seed 5, 4 deg | (5.4,-38.8) z -8 R 167 | 34.7/45.3/20 | 78.6 14/7 | (5.4,-38.8) z -8 R 167 | 34.7/45.3/20 | 78.6 14/7 |
| std, Color, Hybrid HD, seed 1, 0.5 deg | (4.5,-38.2) z -8 R 170 | 47.5/51.9/0.6 | 99.5 0/0 | (4.5,-38.2) z -8 R 170 | 47.5/51.9/0.6 | 99.5 0/0 |
| std, Color, Hybrid HD, seed 1, 1 deg | (4.5,-38.2) z -8 R 170 | 43.7/44.2/12.1 | 99.5 0/23 | (4.5,-38.2) z -8 R 170 | 43.7/44.2/12.1 | 99.5 0/23 |
| std, Color, Hybrid HD, seed 1, 4 deg | (4.5,-38.2) z -8 R 170 | 49.5/50.2/0.3 | 63.2 31/0 | (4.5,-38.2) z -8 R 170 | 49.5/50.2/0.3 | 63.2 31/0 |
| std, Color, Hybrid HD, seed 2, 4 deg | (3.9,-37.6) z -8 R 161 | 40/45.5/14.5 | 77 15/2 | (3.9,-37.6) z -8 R 161 | 40/45.5/14.5 | 77 15/2 |
| std, Color, Hybrid HD, seed 3, 4 deg | (0.3,-2.9) z 0 R 144 | 99.7/0/0.3 | 72 22/3 | (0.3,-2.9) z 0 R 144 | 99.7/0/0.3 | 72 22/3 |
| std, Color, Hybrid HD, seed 4, 4 deg | (0.4,-1.2) z 0 R 144 | 99.7/0/0.3 | 98.7 0/1 | (0.4,-1.2) z 0 R 144 | 99.7/0/0.3 | 98.7 0/1 |
| std, Color, Hybrid HD, seed 5, 0.5 deg | (0,-1.6) z 0 R 143 | 99.8/0/0.2 | 98.4 0/0 | (0,-1.6) z 0 R 143 | 99.8/0/0.2 | 98.4 0/0 |
| std, Color, Hybrid HD, seed 5, 1 deg | (0,-1.6) z 0 R 143 | 99.9/0/0.1 | 98.5 0/0 | (0,-1.6) z 0 R 143 | 99.9/0/0.1 | 98.5 0/0 |
| std, Color, Hybrid HD, seed 5, 4 deg | (0,-1.6) z 0 R 143 | 99.9/0/0.1 | 98.9 0/0 | (0,-1.6) z 0 R 143 | 99.9/0/0.1 | 98.9 0/0 |
| std, Feature, FF HD, seed 1, 0.5 deg **changed** | (4.2,-38.9) z -8 R 161 | 44/56/0 | 100 0/0 | (0.3,-1.5) z 0 R 144 | 100/0/0 | 98.8 0/0 |
| std, Feature, FF HD, seed 1, 1 deg **changed** | (4.2,-38.9) z -8 R 161 | 41/54.6/4.3 | 100 0/6 | (0.3,-1.5) z 0 R 144 | 100/0/0 | 98.9 0/0 |
| std, Feature, FF HD, seed 1, 4 deg **changed** | (4.2,-38.9) z -8 R 161 | 46.2/53.8/0 | 65.7 31/0 | (0.3,-1.5) z 0 R 144 | 100/0/0 | 99.1 0/0 |
| std, Feature, FF HD, seed 2, 4 deg | (-0.1,-2.8) z 0 R 145 | 100/0/0 | 99.1 0/0 | (-0.1,-2.8) z 0 R 145 | 100/0/0 | 99.1 0/0 |
| std, Feature, FF HD, seed 3, 4 deg **changed** | (3.4,-39) z -8 R 164 | 43.3/56.7/0 | 73.1 22/0 | (0.3,-2.2) z 0 R 144 | 100/0/0 | 99.1 0/0 |
| std, Feature, FF HD, seed 4, 4 deg **changed** | (4.3,-39) z -8 R 168 | 37.1/47.5/15.4 | 78 15/6 | (-0.3,-2) z 0 R 144 | 100/0/0 | 99.2 1/0 |
| std, Feature, FF HD, seed 5, 0.5 deg | (5.4,-38.8) z -8 R 167 | 44/56/0 | 100 0/0 | (5.4,-38.8) z -8 R 167 | 44/56/0 | 100 0/0 |
| std, Feature, FF HD, seed 5, 1 deg | (5.4,-38.8) z -8 R 167 | 41.2/51.7/7.1 | 100 0/16 | (5.4,-38.8) z -8 R 167 | 41.2/51.7/7.1 | 100 0/16 |
| std, Feature, FF HD, seed 5, 4 deg | (5.4,-38.8) z -8 R 167 | 36.5/47.7/15.8 | 78.1 14/7 | (5.4,-38.8) z -8 R 167 | 36.5/47.7/15.8 | 78.1 14/7 |
| std, Feature, Hybrid HD, seed 1, 0.5 deg **changed** | (4.5,-38.2) z -8 R 170 | 46.4/52.9/0.7 | 99.5 0/0 | (0,-1.2) z 0 R 145 | 99.9/0/0.1 | 98.3 0/0 |
| std, Feature, Hybrid HD, seed 1, 1 deg **changed** | (4.5,-38.2) z -8 R 170 | 45/43/12.1 | 99.4 0/19 | (0,-1.2) z 0 R 145 | 99.8/0/0.2 | 98.4 0/0 |
| std, Feature, Hybrid HD, seed 1, 4 deg **changed** | (4.5,-38.2) z -8 R 170 | 49.3/50.4/0.3 | 63.3 31/0 | (0,-1.2) z 0 R 145 | 99.8/0/0.2 | 98.9 0/0 |
| std, Feature, Hybrid HD, seed 2, 4 deg | (3.9,-37.6) z -8 R 161 | 41.4/50.4/8.2 | 76.1 15/2 | (3.9,-37.6) z -8 R 161 | 41.4/50.4/8.2 | 76.1 15/2 |
| std, Feature, Hybrid HD, seed 3, 4 deg | (0.3,-2.9) z 0 R 144 | 99.8/0/0.2 | 98.9 0/0 | (0.3,-2.9) z 0 R 144 | 99.8/0/0.2 | 98.9 0/0 |
| std, Feature, Hybrid HD, seed 4, 4 deg | (0.4,-1.2) z 0 R 144 | 99.7/0/0.3 | 98.7 1/0 | (0.4,-1.2) z 0 R 144 | 99.7/0/0.3 | 98.7 1/0 |
| std, Feature, Hybrid HD, seed 5, 0.5 deg | (0,-1.6) z 0 R 143 | 99.9/0/0.1 | 98.3 0/0 | (0,-1.6) z 0 R 143 | 99.9/0/0.1 | 98.3 0/0 |
| std, Feature, Hybrid HD, seed 5, 1 deg | (0,-1.6) z 0 R 143 | 99.9/0/0.1 | 98.5 0/0 | (0,-1.6) z 0 R 143 | 99.9/0/0.1 | 98.5 0/0 |
| std, Feature, Hybrid HD, seed 5, 4 deg | (0,-1.6) z 0 R 143 | 99.9/0/0.1 | 98.9 2/0 | (0,-1.6) z 0 R 143 | 99.9/0/0.1 | 98.9 2/0 |
| std, Marker, FF HD, seed 1, 0.5 deg | (0,-2.3) z 0 R 143 | 46.7/53.3/0 | 99.9 0/0 | (0,-2.3) z 0 R 143 | 46.7/53.3/0 | 99.9 0/0 |
| std, Marker, FF HD, seed 1, 1 deg | (0,-2.2) z 0 R 143 | 42.1/57.9/0 | 99.8 0/0 | (0,-2.2) z 0 R 143 | 42.1/57.9/0 | 99.8 0/0 |
| std, Marker, FF HD, seed 1, 4 deg | (0,-2.2) z 0 R 144 | 47.9/52.1/0 | 100 0/0 | (0,-2.2) z 0 R 144 | 47.9/52.1/0 | 100 0/0 |
| std, Marker, FF HD, seed 2, 4 deg | (0,-2.2) z 0 R 142 | 47.9/52.1/0 | 100 1/0 | (0,-2.2) z 0 R 142 | 47.9/52.1/0 | 100 1/0 |
| std, Marker, FF HD, seed 3, 4 deg | (-0.1,-2.2) z 0 R 143 | 47.9/52.1/0 | 100 1/0 | (-0.1,-2.2) z 0 R 143 | 47.9/52.1/0 | 100 1/0 |
| std, Marker, FF HD, seed 4, 4 deg | (0,-2.1) z 0 R 143 | 45.9/54.1/0 | 99.9 1/0 | (0,-2.1) z 0 R 143 | 45.9/54.1/0 | 99.9 1/0 |
| std, Marker, FF HD, seed 5, 0.5 deg | (-0.1,-2.3) z 0 R 143 | 45.4/54.6/0 | 99.9 0/0 | (-0.1,-2.3) z 0 R 143 | 45.4/54.6/0 | 99.9 0/0 |
| std, Marker, FF HD, seed 5, 1 deg | (0.1,-2.4) z 0 R 143 | 42.5/57.5/0 | 99.9 0/0 | (0.1,-2.4) z 0 R 143 | 42.5/57.5/0 | 99.9 0/0 |
| std, Marker, FF HD, seed 5, 4 deg | (0,-1.9) z 0 R 142 | 47.5/52.5/0 | 100 0/0 | (0,-1.9) z 0 R 142 | 47.5/52.5/0 | 100 0/0 |
| std, Marker, Hybrid HD, seed 1, 0.5 deg | (0.1,-0.8) z 0.1 R 145 | 52.2/47.5/0.3 | 99.6 2/0 | (0.1,-0.8) z 0.1 R 145 | 52.2/47.5/0.3 | 99.6 2/0 |
| std, Marker, Hybrid HD, seed 1, 1 deg | (-0.2,-0.8) z 0 R 144 | 43.9/56.1/0 | 68.8 79/0 | (-0.2,-0.8) z 0 R 144 | 43.9/56.1/0 | 68.8 79/0 |
| std, Marker, Hybrid HD, seed 1, 4 deg | (0,-0.7) z 0 R 144 | 28/54.7/17.2 | 34.8 36/1 | (0,-0.7) z 0 R 144 | 28/54.7/17.2 | 34.8 36/1 |
| std, Marker, Hybrid HD, seed 2, 4 deg | (-0.1,-0.8) z 0 R 144 | 47.4/37.7/14.9 | 70.7 27/0 | (-0.1,-0.8) z 0 R 144 | 47.4/37.7/14.9 | 70.7 27/0 |
| std, Marker, Hybrid HD, seed 3, 4 deg | (0,-0.7) z 0 R 143 | 28.3/54.8/17 | 35.5 33/1 | (0,-0.7) z 0 R 143 | 28.3/54.8/17 | 35.5 33/1 |
| std, Marker, Hybrid HD, seed 4, 4 deg | (-0.2,-0.7) z 0 R 143 | 42.8/37.9/19.3 | 70 29/1 | (-0.2,-0.7) z 0 R 143 | 42.8/37.9/19.3 | 70 29/1 |
| std, Marker, Hybrid HD, seed 5, 0.5 deg | (0,-0.7) z 0 R 144 | 45.9/39.2/14.9 | 99.5 6/3 | (0,-0.7) z 0 R 144 | 45.9/39.2/14.9 | 99.5 6/3 |
| std, Marker, Hybrid HD, seed 5, 1 deg | (-0.2,-0.9) z 0 R 145 | 46.8/53.2/0 | 76.2 79/0 | (-0.2,-0.9) z 0 R 145 | 46.8/53.2/0 | 76.2 79/0 |
| std, Marker, Hybrid HD, seed 5, 4 deg | (-0.1,-0.7) z 0 R 144 | 44.6/55.4/0 | 47.3 37/0 | (-0.1,-0.7) z 0 R 144 | 44.6/55.4/0 | 47.3 37/0 |
| wall150, Color, FF HD, seed 1, 4 deg | (-0.1,-2.7) z 0 R 145 | 60.1/0/39.9 | 75.3 0/31 | (-0.1,-2.7) z 0 R 145 | 60.1/0/39.9 | 75.3 0/31 |
| wall150, Color, FF HD, seed 5, 4 deg | (0.1,-4.1) z 0 R 145 | 100/0/0 | 99.1 0/0 | (0.1,-4.1) z 0 R 145 | 100/0/0 | 99.1 0/0 |
| wall150, Feature, FF HD, seed 1, 4 deg | (-0.1,-2.7) z 0 R 145 | 100/0/0 | 99.1 0/0 | (-0.1,-2.7) z 0 R 145 | 100/0/0 | 99.1 0/0 |
| wall150, Feature, FF HD, seed 5, 4 deg | (0.1,-4.1) z 0 R 145 | 100/0/0 | 99 2/0 | (0.1,-4.1) z 0 R 145 | 100/0/0 | 99 2/0 |
| wall150, Marker, FF HD, seed 1, 4 deg | (0,-1.9) z 0 R 142 | 47.9/52.1/0 | 100 0/0 | (0,-1.9) z 0 R 142 | 47.9/52.1/0 | 100 0/0 |
| wall150, Marker, FF HD, seed 5, 4 deg | (-0.1,-1.8) z 0 R 144 | 47.6/52.4/0 | 100 0/0 | (-0.1,-1.8) z 0 R 144 | 47.6/52.4/0 | 100 0/0 |
| wall20, Color, FF HD, seed 1, 4 deg | (0.1,-4.1) z 0 R 145 | 63.8/0/36.2 | 76.2 0/31 | (0.1,-4.1) z 0 R 145 | 63.8/0/36.2 | 76.2 0/31 |
| wall20, Color, FF HD, seed 5, 4 deg | (4.7,-37.9) z -8 R 166 | 26.6/26.8/46.6 | 68 27/8 | (4.7,-37.9) z -8 R 166 | 26.6/26.8/46.6 | 68 27/8 |
| wall20, Feature, FF HD, seed 1, 4 deg | (0.1,-4.1) z 0 R 145 | 100/0/0 | 99 0/0 | (0.1,-4.1) z 0 R 145 | 100/0/0 | 99 0/0 |
| wall20, Feature, FF HD, seed 5, 4 deg **changed** | (4.7,-37.9) z -8 R 166 | 28.2/29.1/42.7 | 68 27/5 | (0.2,-2.9) z 0 R 145 | 100/0/0 | 99 6/0 |
| wall20, Marker, FF HD, seed 1, 4 deg | (-0.1,-2.1) z 0 R 144 | 42.1/50.7/7.2 | 99.3 0/0 | (-0.1,-2.1) z 0 R 144 | 42.1/50.7/7.2 | 99.3 0/0 |
| wall20, Marker, FF HD, seed 5, 4 deg | (0,-2.2) z 0 R 142 | 43.3/48.9/7.8 | 96.7 0/0 | (0,-2.2) z 0 R 142 | 43.3/48.9/7.8 | 96.7 0/0 |
| wall60, Color, FF HD, seed 1, 4 deg | (4.6,-38.2) z -8 R 169 | 46.4/53.6/0 | 65.7 31/0 | (4.6,-38.2) z -8 R 169 | 46.4/53.6/0 | 65.7 31/0 |
| wall60, Color, FF HD, seed 5, 4 deg | (5.1,-38.6) z -8 R 173 | 34.5/44.9/20.6 | 78.6 14/7 | (5.1,-38.6) z -8 R 173 | 34.5/44.9/20.6 | 78.6 14/7 |
| wall60, Feature, FF HD, seed 1, 4 deg **changed** | (4.6,-38.2) z -8 R 169 | 46.2/53.8/0 | 65.7 31/0 | (0,-1.8) z 0 R 145 | 100/0/0 | 99.1 0/0 |
| wall60, Feature, FF HD, seed 5, 4 deg | (5.1,-38.6) z -8 R 173 | 37.5/48.6/13.9 | 77.8 15/6 | (5.1,-38.6) z -8 R 173 | 37.5/48.6/13.9 | 77.8 15/6 |
| wall60, Marker, FF HD, seed 1, 4 deg | (0,-2.1) z 0 R 144 | 47.9/52.1/0 | 100 0/0 | (0,-2.1) z 0 R 144 | 47.9/52.1/0 | 100 0/0 |
| wall60, Marker, FF HD, seed 5, 4 deg | (0,-1.9) z 0 R 142 | 47.5/52.5/0 | 100 0/0 | (0,-1.9) z 0 R 142 | 47.5/52.5/0 | 100 0/0 |
| wide115, Color, FF HD, seed 1, 4 deg | (27.8,-44) z -8 R 239 | 30.5/0/69.5 | 79.8 13/26 | (27.8,-44) z -8 R 239 | 30.5/0/69.5 | 79.8 13/26 |
| wide115, Color, FF HD, seed 5, 4 deg | (24.8,-40.6) z -8 R 241 | 33.3/0/66.7 | 80.1 16/23 | (24.8,-40.6) z -8 R 241 | 33.3/0/66.7 | 80.1 16/23 |
| wide115, Color, Hybrid HD, seed 1, 4 deg | (nan,nan) z nan R nan | 28.3/0/71.7 | 75.2 24/15 | (nan,nan) z nan R nan | 28.3/0/71.7 | 75.2 24/15 |
| wide115, Color, Hybrid HD, seed 5, 4 deg | (-65.6,-1.7) z 60 R 63 | 30.7/0/69.3 | 68.3 26/13 | (-65.6,-1.7) z 60 R 63 | 30.7/0/69.3 | 68.3 26/13 |
| wide115, Feature, FF HD, seed 1, 4 deg | (27.8,-44) z -8 R 239 | 30.7/0/69.2 | 75.1 13/26 | (27.8,-44) z -8 R 239 | 30.7/0/69.2 | 75.1 13/26 |
| wide115, Feature, FF HD, seed 5, 4 deg | (24.8,-40.6) z -8 R 241 | 38/0/62 | 75.7 7/32 | (24.8,-40.6) z -8 R 241 | 38/0/62 | 75.7 7/32 |
| wide115, Feature, Hybrid HD, seed 1, 4 deg | (nan,nan) z nan R nan | 32.3/0.1/67.6 | 70.8 26/13 | (nan,nan) z nan R nan | 32.3/0.1/67.6 | 70.8 26/13 |
| wide115, Feature, Hybrid HD, seed 5, 4 deg | (-65.6,-1.7) z 60 R 63 | 35/0/65 | 67.1 26/13 | (-65.6,-1.7) z 60 R 63 | 35/0/65 | 67.1 26/13 |
| wide115, Marker, FF HD, seed 1, 4 deg | (-0.8,160) z 60 R 250 | 2.1/0/97.9 | 3 0/37 | (-0.8,160) z 60 R 250 | 2.1/0/97.9 | 3 0/37 |
| wide115, Marker, FF HD, seed 5, 4 deg | (-0.7,160) z 60 R 250 | 2.1/0/97.9 | 3.1 0/37 | (-0.7,160) z 60 R 250 | 2.1/0/97.9 | 3.1 0/37 |
| wide115, Marker, Hybrid HD, seed 1, 4 deg | (24.3,160) z 60 R 250 | 1.9/0/98.1 | 2.2 0/37 | (24.3,160) z 60 R 250 | 1.9/0/98.1 | 2.2 0/37 |
| wide115, Marker, Hybrid HD, seed 5, 4 deg | (24.9,160) z 60 R 250 | 4.3/0/95.7 | 2.7 0/37 | (24.9,160) z 60 R 250 | 4.3/0/95.7 | 2.7 0/37 |
| wide95, Color, FF HD, seed 1, 4 deg | (-0.7,-57) z -8 R 232 | 45.9/2.5/51.6 | 78 29/10 | (-0.7,-57) z -8 R 232 | 45.9/2.5/51.6 | 78 29/10 |
| wide95, Color, FF HD, seed 5, 4 deg | (1.9,-63.2) z -8 R 200 | 56.3/4.1/39.7 | 81.6 19/20 | (1.9,-63.2) z -8 R 200 | 56.3/4.1/39.7 | 81.6 19/20 |
| wide95, Feature, FF HD, seed 1, 4 deg | (-0.7,-57) z -8 R 232 | 52.4/2.5/45.1 | 77.4 32/7 | (-0.7,-57) z -8 R 232 | 52.4/2.5/45.1 | 77.4 32/7 |
| wide95, Feature, FF HD, seed 5, 4 deg | (1.9,-63.2) z -8 R 200 | 58.4/4.1/37.4 | 81.4 19/20 | (1.9,-63.2) z -8 R 200 | 58.4/4.1/37.4 | 81.4 19/20 |
| wide95, Marker, FF HD, seed 1, 4 deg | (15.5,-63) z -8 R 228 | 38.4/4.1/57.5 | 76 9/28 | (15.5,-63) z -8 R 228 | 38.4/4.1/57.5 | 76 9/28 |
| wide95, Marker, FF HD, seed 5, 4 deg | (17.6,-60.9) z -8 R 222 | 55/3.6/41.4 | 75.1 23/14 | (17.6,-60.9) z -8 R 222 | 55/3.6/41.4 | 75.1 23/14 |

142 rows, 118 bit-identical, 24 changed.

## After the review (run 3, 2026-12-30, branch `agent/j-20261229-223947-d4ea`)

The independent review (branch `agent/j-20261229-223948-0832`, FINDINGS: 3 — high 1, medium 2)
checked out this branch at `92ad9283`. Each finding was checked in the code, reproduced with
`region_probe` scenes, and fixed where it held; every fix has a test seen failing on the old
code (the old `pick_estimate` logic was swapped back in temporarily and the new pins failed).
An env-gated trace inside `pick_estimate` (since removed) recorded which arm fired in every
measured row.

### Finding 1 (HIGH): the retry took a low, wide part's flat top for the platter — HELD, fixed

Mechanism confirmed by the trace: the arm `plausible && rise > 5.0` accepted a retry with **no
verified disc on either side**. Reproduced on six `region_probe` scenes of the reviewer's table
(low wide boxes, scanner 240-270 mm, window 250-500 mm): all six fired that arm (windowed plane
on the table, retry plane 18-32 mm nearer on the part's top, parallel, centre 23-56 mm
in-plane) and the region stood on the part top with R 62-70 mm, coverage 7.1-22.2 % against
base 78.3-94.5 % (the low75x10 and low80x10 rows match the reviewer's numbers to the decimal).

Fix: the arm is deleted — the retry wins only with a verified disc rim of its own. The estimate
raises its plane onto a disc top only through that verified fit (step 3 of `region_on_plane`),
and the verification (lowest dominant layer, circular rim, enough standing on it, at most
`MAX_DISC_TOP_MM` over the plane) is what separates the platter's top from a part's own top
face. An arm census over every measured win (4.28 all eight switch times, the std/desk/rim/wall
Feature rows, benchmark feature-table-normal/uneven/held/step at seed 5) showed **every win
fires the disc arm**; the no-disc arm fired only in the fault scenes and in one sparse rendered
unit-test scene. After the fix all six low-wide rows are bit-identical to base (plane −8,
coverage 78.3-94.5 %); the scenes are kept in `region_probe` as regression pins.

Cost, stated honestly: the support search (Feature/Color) verifies a disc only as a dominant
layer *above* its plane (`dominant_disc`); when its plane tips onto the disc top directly, no
rim is verified there and such a retry is now refused — the windowed plane stands. In the
simulator every measured support-search win verified its disc through the dominant-layer path,
so no measured win is lost (matrix diff below); the rendered unit test
`the_region_estimate_sees_the_platter_rim_outside_the_capture_window` pins the conservative
behaviour for that case. Adding a plane-is-the-disc rim check to `dominant_disc` was considered
and rejected: a round part's top filling the view would verify as a "disc" and the tight
disc-centred crop would cut the part — support passes have no downstream marker judge.

### Finding 2 (MEDIUM): a verified disc thrown away; 4.28 not fixed in general — HELD in part, fixed in part

Code cause confirmed by the trace: 4.28 with depth noise, seed 5 at 780 ms — the retry verifies
the right disc (R 104.7, on the axis) but the old `rise > -2.0` bound refused it because the
tilted windowed plane (2.4° through disc and table) lies 9.7 mm nearer; same at seed 2 / 260 mm /
660 ms (rise −11.3 mm, region R 56 kept). Fix: in the disc arm the lower rise bound is dropped —
a windowed plane lying nearer than a *verified* disc top stands on something above the platter (a
part's top, or a tilted mix of disc and table), so the verified disc wins. Still refused: tilt
over 3°, a disc top at or above `MAX_DISC_TOP_MM` over the windowed plane, a centre jump over
60 mm in-plane.

After the fix the two rise-bound rows take the verified disc: seed 5 / 780 ms R 113 -> 147,
centre on the axis, coverage 90.3 -> 96.7 %; seed 2 / 260 mm / 660 ms R 56 -> 146, coverage
90.2 -> 99.5 %. Seed 2 / 260 mm / 780 ms still refuses (centre jump 60.9 mm against the 60 mm
bound; region R 58, coverage 91.8 %, unchanged from base) — left as is: the bound is the
conservative choice under the owner's never-cost-part-surface rule, and the row was already bad
on base (not a regression).

Not fixed, and the documents corrected (open-issues 4.28 no longer says simply FIXED): std
Feature seed 5 at 4 deg stays on the table (the retry finds nothing better within the bounds —
pre-existing, unchanged); Color keeps the old rule by design (measured harmful when forced on);
4.28 with noise is not fixed at every switch time and distance.

### Finding 3 (MEDIUM): feature-step seed 5 worse; the part's lowest 3 mm — HELD, not fixable in this track

feature-step: traced — its region change fires the **disc** arm (verified disc, rise ~8 mm), so
deleting the no-disc arm does not revert it. The mixed result is the tracking interaction of
report section 4 (Feature accepts offset poses in the feature-poor stretch with the still desk
cropped out, where base lost those frames): bad 13 -> 72, lost 89 -> 0, coverage 83 -> 99.3 %.
A region-only rule cannot keep the still desk for tracking while cropping it from fusion (the
single-region design cannot express that); the fix belongs to the tracking track. Left open for
the owner.

The contact band (the part's lowest 3 mm where the plane moves from the table to the disc top):
root-caused in section 6 as the existing `above_base`/`contains` anti-slide rule
(`crates/scancraft-pipeline/src/lib.rs:1399`) meeting the raised plane — not a fault of the
retry. The base-based mitigation measured byte-identical and the smaller-margin mitigation
cost 31 of 40 frames at 4 deg/frame (section 6). Not changed unilaterally; owner trade-off,
remains open.

### Verification of the review fix

- Mutation proof: with the old `pick_estimate` logic swapped back in, the re-pinned
  `the_region_fallback_keeps_a_working_windowed_estimate` fails (first at the no-disc nearer
  plane pin); with the fix it passes, and all 84 turntable tests pass.
- Tracking benchmark, full 39 cases, old logic vs new logic (rule on in both), seeds 5 and 1,
  `tools/eval/track_compare.py`: **all 39 cases have exactly the same quality numbers at both
  seeds — no limit crossed, nothing worse, nothing better**. The review fix changes no benchmark
  case; the feature-step mixed case is unchanged (finding 3 stays with the tracking track).
- `region_probe` matrix, old logic vs new logic (`--seeds 1,5 --speeds 4 --new-defaults`, all
  scenes including the new low-wide and 4.28-noise pins): **101 rows bit-identical, no row
  worse**. The only differences are the intended fixes: the six low-wide rows go from the fault
  (plane on the part top, R 62-70, coverage 7.1-22.2 %) to bit-identical base (plane −8,
  coverage 78.3-94.5 %); two 4.28-noise rows go from bad to good (above); one 4.28-noise row
  (seed 2 / 260 mm / 780 ms) is unchanged (the 60 mm centre bound). Every other scene row —
  4.28 all eight switch times, 4.28-near150, std/desk/rim/wall/wide/flat in Marker, Feature and
  Color at seeds 1 and 5 — is bit-identical between the old and the new logic, so no measured
  win of the shipped rule is lost.
- Tests (`cargo test --release -j4 --no-fail-fast -p scancraft-pipeline -p scancraft-markers
  -p scancraft -- --skip discovery`, exit 0): scancraft-pipeline **248 passed, 0 failed,
  25 ignored** (lib 137 + integration targets), scancraft-markers **165 passed, 0 failed,
  3 ignored**, all app tests **1314 passed, 0 failed, 42 ignored** plus the e2e target 1 passed
  (1728 passed in total; the previously flaky `not_the_object_ends_with_the_object` passed in
  this run). `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` **exit 0**.
