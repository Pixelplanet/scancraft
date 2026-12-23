# The turntable filter took the still table for the turntable

2026-12-22, corrected 2026-12-23 after an independent review · branch `agent/turntable-plane` · base `1335ec0` ·
simulator and replays of recordings, no scanner

In a turntable pass the software first looks for the turntable: a plane, its centre and a radius. Only what stands on
that plane inside that circle counts as the turning object. Sometimes it took the still table under the turntable
instead. Then the table and the wall behind it were scanned as if they turned.

**Result**

- **Fixed for Marker and Global Marker** with depth images. In 6 600 simulated starts not looked at while fixing, the
  plane was wrong 298 times before and 0 times after. In whole passes the table and the wall are gone from the cloud
  (25-27 % of it before). Passes that build their marker map on the way lost 26 frames to this fault, now none.
- **Not fixed for Feature and Color.** They still take the table in about two of three simulated starts. The first
  version of this fix changed them too. The review found that they then placed whole passes wrongly and cut off round
  feet of parts, so that change is withdrawn. They, and the laser lines, run exactly as before.
- **A round foot of a part is no longer cut off in the marker modes.** Before, that happened in 201 of 768 simulated
  views, on average 57 % of the part in those views. Now it is 4 views with at most 5 %.
- The price: where only the new search finds the turntable, its disc stays in the cloud (at its proper place).
- 23 real recordings give exactly the same clouds as before.

## 1. The cause

The first plane found is always the table: it has the most points. The filter then looks for a disc standing on it and
raises the plane to the disc's top. It accepts the disc only if a circle fits its rim and at least half of the rim is
in view.

That last question was asked wrongly. The rim was sampled in 72 directions **as seen from the object**, but counted in
72 directions **as seen from the disc's centre**. If the object stands off the centre (35 mm in the simulator), the
samples crowd on the near side of the rim and leave gaps on the far side, and every gap counted as missing rim. The
same good circle scored 39 on seed 1 and 35 on seed 5. The limit is 36. So the noise decided.

Coarse sampling adds to it: among the 6 000 points used per frame the outermost ones lie up to 5 mm inside the rim.
Either remedy alone removes nearly all wrong planes in the marker modes: of 600 starts 28 were wrong, 5 with the rim
counted from its own centre, 0 with more points (measured by the review). Both are used.

The marker tracker even noticed the fault: after five frames it dropped the plane, because none of the turning
stickers lies on it. But it told nobody, and the crop kept the wrong plane for the whole pass.

## 2. What the program does now

Only Marker and Global Marker on depth images (`Search::Dense` in `crates/scancraft-pipeline/src/turntable.rs`):

1. The rim is looked for in up to 60 000 points of a frame and counted from the disc's own centre.
2. The lowest flat layer is the disc, never one above it. Before, a flat round part on the disc could be taken for it.
3. The newest frame is used, not three frames mixed together: with a moving scanner the mix gave a leaning plane.
4. **A disc is cut off only if the old, stricter search finds it too and it has at least 95 mm radius.** In every
   other case what lies under the plane stays in the cloud (`TurntableRegion::base`): in one view a turntable and the
   round foot of a part look the same.
5. A frame without a sure marker pose does not use the kept disc to find its place: a round disc looks the same at
   every angle.
6. **The stickers can correct the plane later.** If turning stickers lie below the plane, it stands on the part and
   goes down to them. It goes up to a disc only with proof that it stands still now: at least three still stickers lie
   on it, and the object has turned at least 5° against them. What lies between stays in the cloud.

A plane the marker tracker has dropped stays dropped even if its radius grows (`crates/scancraft-markers/src/split.rs`;
found while checking the review). The capture record of a pass names the kept part under the plane (`base`).

## 3. Measured

The success measures were written down before the code was changed. "Wrong" means more than 2 mm beside the disc's top
or tilted by more than 1°.

### First frames, 11 turntable motions, 300 new seeds (2001-2300)

| | Before | Now |
| --- | --- | --- |
| Marker, 3 300 starts | 146 wrong (4.4 %) | 0 |
| Marker map capture, 3 300 starts | 152 wrong (4.6 %) | 0 |
| Distance of the centre from the axis, median / largest | 2.7 / 4.5 mm | 2.2 / 3.1 mm |
| Feature and Color, 3 300 starts (seeds 1001-1300) | 2 157 wrong (65 %) | 2 157, every start the same |

**These starts are all the same turntable and the same objects**, only with other motion and noise. "0 wrong" says
nothing about other turntables. For those there is a sweep over disc radius (60-150 mm), height (2-40 mm), object and
camera angle:

| Marker modes, plane on the table or above the disc | Before | Now |
| --- | --- | --- |
| All 1 287 views with a disc | 450 (34 of them above the disc) | 383 (0 above) |
| Discs of 105-150 mm radius and 5-30 mm height, without the small object, 648 views | 98 | 39 |
| Small object off the centre, 162 views | 123 | 121 |

So a small object off the centre of the turntable still leaves the plane on the table most of the time.

### How much of a part is cut off

768 views per mode: parts with a round foot (45-75 mm radius, 5-20 mm high), a flat round part, a skirt, a knob beside
the foot; with and without a turntable in view. Views that lose more than 1 % of the part / largest loss:

| | Before | First version | Now |
| --- | --- | --- | --- |
| Marker | 201 / 90 % | 247 / 90 % | **4 / 5 %** |
| Feature and Color | 99 / 90 % | 215 / 90 % | 99 / 90 % |

The goal was no such view in the marker modes. The four left show a knob 3 mm beside the foot that is not recognised as
belonging to the part. Before, 63 % of the part was lost there.

Whole simulated passes with the scenes of the review, one round part on a turntable or table that reaches out of view:

| | Before | First version | Now |
| --- | --- | --- | --- |
| Flat part, 85 mm radius, 35 mm high, stickers on the part: directions in which its side was scanned, of 72 (full turn) | 72 | 26 | 72 |
| The same, 90 mm / 30 mm | 72 | 30 (measured by the review) | 72 |
| Foot of 45 mm radius, 12 mm high, stickers beside it | **0** (half a turn) | **0** | 72 |
| Eleven more variants (half a turn) | 52-62 | not run | 55-62 |

### Whole passes, `tools/eval/track.sh`

**Marker and Global Marker on the turntable:** 11 cases on seeds 1-16, 176 passes. Seeds 13-16 were first looked at
with the final version.

| | Before | Now |
| --- | --- | --- |
| Passes with table and wall in the cloud (25-27 % of it) | 6 | 0 |
| Passes with 1-2 % background | 1 | 7 |
| Lost frames | 449 | 371 (all but one in `marker-step-16`, as before) |
| Frames more than 1° or 5 mm off | 7 | 3 |
| Largest surface error (95 % of the points are better) | 1.14 mm | 1.13 mm |

- The 1.2-1.8 % that are left are over the goal of 1 %. A count in four of these passes shows only points on the
  side of the turntable's own disc, none of the table or the wall.
- `track_compare.py`: no limit crossed on seeds 1-4 and 6-16. On seed 5 two: the drift per turn goes from 0.04° to
  0.25° in two cases. That is what the other seeds have (0.16-0.29°); it was lower while a quarter of the cloud was
  table.
- **Everything else is the same to the last digit:** all handheld, Feature, Color and noise-free cases (28 cases,
  seeds 1-3).

### Why the change for Feature and Color was withdrawn

14 cases on seeds 1, 2, 3 and 5, before and with the first version:

| | Before | First version |
| --- | --- | --- |
| Lost frames, of 9 919 | 4 157 | 401 |
| Frames more than 1° or 5 mm off | 1 798 | 2 746 |
| Passes with more than half of the points at a wrong place, of 56 | 6 | 20 |
| Misplaced points, mean of all passes | 26 % | 28 % |

Nine passes got worse by more than 20 points: `feature-table-normal`, `color-table-normal`, `feature-uneven` and
`color-uneven` on seed 1 (0 → 71, 81, 87, 87 %), `color-vase` on seeds 2 and 5 (24 → 95 %, 0 → 94 %),
`feature-uneven` on seed 2 (20 → 51 %), `feature-step` and `color-step` on seed 5 (28 → 54 %, 27 → 56 %). Thirteen
others got better by more than 20 points. With the table in the crop these passes break off at a gap in the frames.
With the right plane they go on, at a wrong pose. A frame at a wrong place is worse than a lost one, so the plane has to
wait until the tracker refuses wrong poses after a gap (section 2.1 of the tracking benchmark).

### Real recordings

23 passes, replayed with the old and the final code: ten Hybrid HD passes on a turntable (recordings A to J), five more
Hybrid Color passes, seven Cross Lines passes with markers and one Full-field HD pass with markers. Four of the Cross
Lines passes were recorded as handheld and were replayed as turntable passes for this test. All 23 clouds agree byte
for byte, and so do the plane, the poses and the states of all frames. The seven Cross Lines passes find a plane; in
the 16 others none is found, before and after, and they keep the whole frame.

They show that nothing gets worse. **They do not show the improvement:** none of them has a depth image with the
turntable's rim in view.

### Time

On a busy PC, 15 repeats, three rounds, marker modes: the one frame in which the plane is found takes 5-7 ms longer
than before, 9-11 ms where no table is in view (goal: at most 10). All other frames take the same time in the usual
scene and 0.5-1.4 ms more where no table is in view (10.4 → 11.8 ms).

## 4. Tried and dropped

Keeping the disc in the cloud always. Its rim, 105 mm from the axis, shows the pose error more than the part does: in
`marker-usb-table-normal` the surface error went over its limit on all seven seeds compared (0.79 → 0.97 mm on seed 1).
And on seed 6
one frame of `marker-held-13` was accepted 11.8° and 60 mm off that is lost otherwise. Hence rule 4 in
section 2.

## 5. Tests

New, each fails on the code before it: `the_rim_of_a_disc_is_counted_from_its_own_centre` (the cause itself),
`an_object_off_the_axis_does_not_hide_the_disc`, `a_moving_scanner_does_not_tilt_the_plane`,
`a_disc_is_found_under_flat_parts`, `turning_stickers_correct_a_region_on_the_table`,
`turning_stickers_lower_a_region_on_the_part`; for the review's findings `a_round_foot_is_never_cut_off`,
`a_feature_pass_leaves_a_small_round_foot_alone`, `stickers_on_the_part_alone_do_not_move_the_plane`,
`a_plane_shown_to_stand_still_is_raised_without_a_cut`, `a_disc_found_in_an_earlier_frame_is_forgotten`,
`stickers_beside_a_round_foot_lower_the_plane_to_the_turntable`; and a widened region in
`layer_seeds_on_a_box_top_leave_the_scene…`. `only_a_wide_disc_that_both_searches_find_is_cut_off` holds rule 4.
`a_table_without_a_disc_keeps_the_table_plane` holds before and after. Older tests keep all their
checks.

Final code: all tests of `scancraft-pipeline` and `scancraft-markers` pass (288), and the app's tests with turntable,
region, marker map, Global Marker, capture or Auto in the name (87). The rest of the app's tests was not run. Without a
test: the new field in the capture record.

## 6. What is still open

- Feature and Color still take the table for the turntable in most simulated starts, and still cut a round foot in some
  views (section 3). Next step: the tracker's wrong poses after a gap.
- A round flat foot of 95 mm radius or more is still cut off in the marker modes if the old search finds it too.
  Stickers on the turntable should bring it back, as they do for smaller feet; that was not measured for this size.
- A small object off the centre of a large disc: the plane mostly stays on the table. Marker passes correct it only
  with at least three stickers on the still table.
- Where the disc stays in the cloud, frames without enough stickers are less safe (section 4).
- Discs of 40 mm height are at the limit of the search and are found or missed by chance, as before.
- The correction does not run while a marker map is captured, nor for laser lines (they have their own).
- No scanner was used. A turntable pass with the disc's rim in the depth image, one with Marker and one with Feature,
  is the test that is missing.
