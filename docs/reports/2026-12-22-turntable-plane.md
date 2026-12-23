# The turntable filter took the still table for the turntable

2026-12-22 · branch `agent/turntable-plane` · base `1335ec0` · simulator and replays of recordings, no scanner

In a turntable pass the software first looks for the turntable: a plane, its centre and a radius. Only what stands on
that plane inside that circle counts as the turning object. Sometimes it took the still table under the turntable
instead. Then the table and the wall behind it were scanned as if they turned.

**Result**

- In 9 900 simulated starts that were not looked at while fixing, the plane was wrong 2 335 times before and 0 times
  after (marker modes 178 of 6 600, Feature and Color 2 157 of 3 300).
- With noise seed 5, the case that showed the fault, the background in the cloud fell from 25 % to 0 and the lost
  frames from 26 to 0.
- 23 real recordings give exactly the same clouds as before.
- **Feature and Color are not simply better.** They lose far fewer frames (4 157 before, 401 after, of 9 919) and the
  table is gone from the cloud, but more frames are placed wrongly (1 798 before, 2 746 after). The tracker takes a
  wrong pose after missing frames; before, many of these passes broke off instead (section 3).
- **One case got worse:** a part with a round flat foot, scanned with Feature or Color while the turntable's rim is
  out of view, now loses its foot more often (section 5).

## 1. The cause

The first plane found is always the table: it has the most points. The filter then looks for a disc standing on it and
raises the plane to the disc's top. It accepts the disc only if a circle fits its rim and at least half of the rim is
in view.

That last question was asked wrongly. The rim was sampled in 72 directions **as seen from the object**, but counted in
72 directions **as seen from the disc's centre**. If the object stands off the centre (35 mm in the simulator), the
samples crowd on the near side of the rim and leave gaps on the far side, and every gap counted as missing rim. The
same good circle (radius 102.6 mm, 0.46 mm off on average) scored 39 on seed 1 and 35 on seed 5. The limit is 36. So
the noise decided.

Feature and Color look at one frame instead of three, with 6 000 points. There the outermost points lie up to 5 mm
inside the rim, and the disc was missed in two of three starts.

Checked and not the cause: the search for the first plane (same table on all seeds), the search for the disc's height
(found on all seeds), and the markers. The marker tracker even noticed: after five frames it dropped the plane,
because none of the turning stickers lies on it. But it told nobody, and the crop kept the wrong plane for the whole
pass.

## 2. What changed

All in `crates/scancraft-pipeline/src/turntable.rs`, except the last point.

1. **The rim is counted from the disc's own centre.** After the first fit the outermost points are taken again, seen
   from the circle's centre, and the disc has to end there: nothing of its height may follow within 15 mm. A wall
   further away no longer counts against it. The limit (half of the rim) is the same.
2. **The rim is looked for in up to 60 000 points of a frame** instead of 6 000. The plane still uses 6 000.
3. **The lowest flat layer is the disc, never one above it.** Before, the fullest layer won, so a flat round part on
   the disc could be taken for it and was cut off.
4. **A scanner held in the hand uses its newest frame**, not three frames mixed together. When the scanner
   moves fast, the mix gave a plane leaning by up to 2.7° in 1 of 100 starts. Laser lines still use all three.
5. **The markers can correct the plane later.** If the marker tracker drops the plane, the filter looks again in every
   fifth frame, at most 12 times. It takes a disc only if its rim was seen and at least three turning stickers lie on
   it and none below. If turning stickers lie clearly *below* the plane, the plane stands on the part and goes down to
   them; everything kept before is still kept then. The marker tracker takes the corrected plane and checks it again
   (`crates/scancraft-markers/src/split.rs`), and the capture record keeps the corrected one.

A disc of more than 100 mm radius may now have the object up to 60 % of its radius off the centre (60 mm before, and
still for smaller ones): a broad part shows only its near side.

## 3. Measured

The success measure was written down before the code was changed. "Wrong" means more than 2 mm beside the disc's top
or tilted by more than 1°.

### First frames, seeds 1001-1300 (new to the fix), 11 turntable motions

| | Before | After |
| --- | --- | --- |
| Marker, 3 300 starts | 83 wrong (2.5 %) | 0 |
| Marker map capture, 3 300 starts | 95 wrong (2.9 %) | 0 |
| Feature / Color, 3 300 starts | 2 157 wrong (65 %) | 0 |
| Distance of the centre from the axis, median / largest | 2.4-4.3 / 9.2 mm | 2.0-2.2 / 3.1 mm |

### Whole passes, `tools/eval/track.sh`

**Marker and Global Marker on the turntable:** 11 cases on seeds 1-3 and 5-12, 121 passes. Seeds 6-12 were not looked
at while fixing.

| | Before | After |
| --- | --- | --- |
| Passes with background in the cloud | 6 (1.3-27.1 %, all seed 5) | 0 |
| Wrong planes in tracked passes, seeds 6-12 | 0 | 0 |
| Wrong planes while capturing a marker map, seeds 6-12 | 1 | 0 |
| Lost frames | 333 | 255 (all but one in `marker-step-16`, as before) |
| Frames more than 1° or 5 mm off | 6 | 2 |
| Largest surface error (95 % of the points are better) | 1.14 mm | 0.91 mm |

`track_compare.py` finds no crossed limit on the other ten seeds. On seed 5 it names three: the drift per turn (0.04°
→ 0.25°, two cases) and the median surface error (0.059 → 0.082 mm). The new values are those of the other seeds
(0.16-0.29° and 0.078-0.085 mm). The old ones were lower because a quarter of the points was still table.

**Handheld passes and passes without noise** (14 cases, 4 seeds): not one number changed.

**Feature and Color on the turntable** (14 cases, seeds 1, 2, 3, 5):

| | Before | After |
| --- | --- | --- |
| Passes with more than 0.5 % background | 39 of 56 (up to 74 %) | 1 of 56 (0.8 %) |
| Lost frames, of 9 919 | 4 157 | 401 |
| Frames more than 1° or 5 mm off | 1 798 | 2 746 |
| Passes without a lost frame and with at most 5 bad ones | 4 | 20 |
| Surface error, 95 % of the points are better, middle pass | 3.04 mm | 0.85 mm |

`track_compare.py` counts this as worse: 32 crossed limits on seed 1, 2 on seed 2, 2 on seed 3, 12 on seed 5. So the
goal "no crossed limit on seeds 1-3" was **not** reached for these two modes. None of them shows on all three seeds,
which is what `tools/eval/TRACKING.md` asks for before it is believed, but they do come from this change: passes that
used to break off now go on, partly at a wrong pose. The traces show it. In `feature-table-normal`, seed 1, tracking
is right to 0.2° up to frame 40. Then five frames are missing, the table turns 10°, and the next frame is accepted
5.3° off. In `feature-uneven`, seed 1, the pass is found again after 48 missing or lost frames at a place 120° off.
Before, both passes were lost for good at these same gaps.

The old code does the same where its plane was right: `feature-held` on seed 3 has 103 bad frames before and after,
`feature-held-fast` on seeds 3 and 5 has 88 / 81 before and 88 / 80 after. The tracking benchmark already lists this
fault of the tracker (its section 2.1). It is not touched here.

A second check on 30 fresh seeds (101-130) with four Feature motions:

- In the starts where the old code had the right plane, old and new give the same pass: the same lost and bad frames
  in all 13 compared.
- Passes with more than 5 bad frames, leaving out the step motion (bad on every seed): 12 of 33 where the old plane
  was right, 26 of 57 where it was wrong. That is 36 % and 46 %, too few passes to call it a difference.
- No pass of the 120 has background in the cloud.

### Real recordings

23 passes, replayed with the old and the new code: ten Hybrid HD passes on a turntable (recordings A to J), five more
Hybrid Color passes, seven Cross Lines passes with markers and one Full-field HD pass with markers. Four of the Cross
Lines passes were recorded as handheld and were replayed as turntable passes for this test.

- The seven Cross Lines passes find the same plane, centre and radius as before, to all digits.
- In the 16 others no plane is found, before and after. They keep the whole frame, as they did.
- Five more Cross Lines passes were compared over their first 200 frames only: the same.
- The clouds, the counts of tracked, slow and lost frames and the stored frames are the same in all 23. The cloud files agree byte for byte.

So these recordings show that nothing gets worse. **They do not show the improvement:** none of them has a depth image
with the turntable's rim in view.

### Time

Measured side by side on a busy PC, 15 repeats each, three rounds:

- the frame in which the plane is found takes 1-8 ms longer in the usual scene and 10-13 ms where no table is in view
  (once per pass; the goal was at most 10 ms);
- frames of a pass that keeps looking for a plane take the same time (8.3-10.1 ms before, 8.6-9.2 ms after).

## 4. Tests

New, each fails on the old code: `an_object_off_the_axis_does_not_hide_the_disc`,
`a_moving_scanner_does_not_tilt_the_plane`, `a_disc_is_found_under_flat_parts` (thin and thick discs, broad flat and
round parts on them), `turning_stickers_correct_a_region_on_the_table`, `turning_stickers_lower_a_region_on_the_part`.
New, holds before and after: `a_table_without_a_disc_keeps_the_table_plane`. All older tests are unchanged.

Final code: `scancraft-pipeline` and `scancraft-markers`, all test programs, 0 failures but one:
`three_thousand_frames_take_under_two_seconds` took 22.6 s while the PC was full of other jobs. Run alone it takes
0.9-1.2 s and passes; it does not touch this code. The app's tests with turntable, region, marker map, Global Marker,
capture or Auto in the name: 80 passed, 0 failed. The rest of the app's tests was not run. Without a test: the capture
record keeping a corrected region (`apps/scancraft/src/worker.rs`).

## 5. What is still open

- **A round flat foot can still be taken for the turntable.** A disc with a small object and a part with a round foot
  look the same in one frame. In the synthetic check (foot or flange of 60 mm radius, 15-20 mm high, no turntable rim
  in view) Feature and Color cut the foot in 19 of 36 views before and in **32 of 36 now**, because the rim is
  recognised more reliably. Marker passes cut it in 34 of 36 before and 36 of 36 now, but the stickers below bring the
  plane down again after a few frames. Feature and Color have no such second look. A way out: keep the disc or foot in
  the cloud and use the found circle only to cut away what lies outside it.
- With a small object off the centre of a large disc the plane often stays on the table (Feature and Color: 108 of 162
  views, 118 before; marker modes 121 of 162, 123 before). Marker passes correct that later.
- Discs of 40 mm height are at the limit of the search and are found or missed by chance, as before.
- The correction does not run while a marker map is captured, nor for laser lines (they have their own).
- Feature and Color accept wrong poses after a gap (section 3). With the plane right, this is now what limits them.
- The benchmark's own limits for the Feature and Color turntable cases come from passes with the wrong plane. They
  should be set again (`track_compare.py --spread`).
- No scanner was used. A turntable pass with the disc's rim in the depth image, one with Marker and one with Feature,
  is the test that is missing.
