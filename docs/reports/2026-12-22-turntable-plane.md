# The turntable filter took the still table for the turntable

2026-12-22, corrected 2026-12-23 after two independent reviews · branch `agent/turntable-plane` · base `1335ec0` ·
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
- **A round foot of a part is no longer cut off in the marker modes, however wide it is.** Before, that happened in
  201 of 768 simulated views, on average 57 % of the part in those views. Now it is 4 views with at most 5 %. For feet
  of 95-110 mm radius the version before the second review still cut the foot in 280 of 1 440 views; now 0.
- **Stickers on the turntable around a wide foot no longer count as the still table's.** The version before the second
  review fused frames up to 180° off there with the state "Tracking" (section 3). Now 0 wrong frames in 696 simulated
  passes at normal speed.
- **The price: the turntable's disc, top and side, always stays in the cloud** in these modes, at its proper place. In
  the simulator's passes that is about 75 % more points (125 000 → 219 000). Plane Cut or the later cleaning removes it.
- 23 real recordings gave exactly the same clouds as before with the version of the first review. They were not
  replayed again after the second.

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
4. **A disc is never cut off.** What lies under the plane stays in the cloud (`TurntableRegion::base`): in one view a
   turntable and the round foot of a part look the same. (Until the second review a disc of at least 95 mm radius that
   the old, stricter search found too was cut off.)
5. A frame without a sure marker pose does not use the kept disc to find its place: a round disc looks the same at
   every angle. **Once the pass has a marker map, a frame that shows no known marker at all is dropped**, not placed by
   its shape: the disc is in the model too.
6. **The stickers can correct the plane later.** If turning stickers lie below the plane, it stands on the part and
   goes down to them. It goes up to a disc only with proof that it stands still now: at least three still stickers lie
   on it, and the object has turned at least 5° against them. What lies between stays in the cloud.

7. **Stickers below the plane, down to the bottom of the kept body, may turn or stand still; their motion decides**
   (`Zone::Below` and `BaseLayer` in `split.rs`). Four or more of them are followed as one rigid set and kept out of the
   object's map until then:
   - the stickers on the top move against them: they are the still table's;
   - both stay at rest against each other over 90° of turn: they turn with the object. They join its map and the plane
     goes down to them. Less turn is no proof: a scanner held in the hand moves around a turntable that has not started
     yet;
   - meanwhile they may place a frame that shows both at rest against each other. Otherwise a frame without a sure pose
     is dropped, and a pass with very few stickers starts later.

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

Wider feet (added after the second review), 1 440 views per mode: radius 95, 98, 101, 105 and 110 mm, 5-20 mm high,
under a narrow or a wide body, 288 views for each radius. Marker modes, views that lose more than 1 % / largest loss:

| Radius | Before | First review's version | Now |
| --- | --- | --- | --- |
| 95 mm | 132 / 50 % | 0 | 0 |
| 98 mm | 132 / 52 % | 59 / 52 % | 0 |
| 101 mm | 136 / 87 % | 72 / 54 % | 0 |
| 105 mm | 149 / 88 % | 75 / 56 % | 0 |
| 110 mm | 169 / 89 % | 74 / 59 % | 0 |

Feature and Color lose part of the foot in 583 of these 1 440 views, the same in all three versions.

In the first table the goal was no such view in the marker modes. The four left show a knob 3 mm beside the foot that is not recognised as
belonging to the part. Before, 63 % of the part was lost there.

Whole simulated passes with the scenes of the review, one round part on a turntable or table that reaches out of view:

| | Before | First version | Now |
| --- | --- | --- | --- |
| Flat part, 85 mm radius, 35 mm high, stickers on the part: directions in which its side was scanned, of 72 (full turn) | 72 | 26 | 72 |
| The same, 90 mm / 30 mm | 72 | 30 (measured by the review) | 72 |
| Foot of 45 mm radius, 12 mm high, stickers beside it | **0** (half a turn) | **0** | 72 |
| Eleven more variants (half a turn) | 52-62 | not run | 55-62 |

### Whole passes with stickers on the foot and on the turntable (second review)

`crates/scancraft-pipeline/tests/turntable_round_foot.rs` (`sweep`), ray-traced depth with noise, scanner on a tripod or
held, Marker, stored map and map built on the way. "Wrong" means more than 1° or 5 mm off. "Lost" also counts dropped
frames; the frames a pass waits at its start are not in it.

| Passes | | Before | First review's version | Now |
| --- | --- | --- | --- | --- |
| Foot 140 mm radius, seeds 1-4, 24 passes | wrong frames | 0 | **402** | 0 |
| | lost frames | 0 | 0 | 56 |
| | foot in the cloud, mean | 0 % | 99.6 % | 100 % |
| Random feet and stickers, seeds 1-60, 60 passes | wrong frames | 85 | **696** | 0 |
| | lost frames | 0 | 8 | 11 |
| | foot in the cloud, mean | 71 % | 91 % | 99.6 % |
| Feet 95-110 mm, seed 1, 48 passes | wrong / lost frames | 0 / 0 | 0 / 0 | 0 / 48 |
| | foot in the cloud, mean | 0 % | 33 % | 100 % |

The final code on all sets (some of the seeds were looked at while the rules were made):

| Set | Passes | Tracked | Lost | Wrong | Foot in the cloud, mean |
| --- | --- | --- | --- | --- | --- |
| Random, seeds 1-240 | 240 | 20 348 | 293 | 0 | 98.4 % |
| Foot 140 mm, seeds 1-12 | 72 | 6 138 | 194 | 0 | 99.9 % |
| Feet 95-110 mm, seeds 1-3 | 144 | 12 260 | 352 | 0 | 100 % |
| A real disc with stickers on it and on the still table, seeds 1-7 | 168 | 14 773 | 0 | 0 | 100 % |
| The same, the turntable starts late, seeds 1-6 | 72 | 7 952 | 0 | 0 | 99.7 % |

A very slow turntable (0.5° per frame, 200 frames, random seeds 1-40): wrong frames 233 before, 1 113 with the first
review's version, **16 now, all in one pass** (seed 40, section 6). Lost frames 1, 14 and 124; the 124 are in one pass
that had 194 wrong frames in the first review's version.

### Whole passes, `tools/eval/track.sh`

**The code after the second review:** the 11 Marker and Global Marker cases on seeds 1-8, 88 passes.

| | Before | First review's version | Now |
| --- | --- | --- | --- |
| Frames more than 1° or 5 mm off | 5 | 1 | 0 |
| Lost frames | 264 | 186 | 188 |
| Passes with table and wall in the cloud (25-27 % of it) | 5 | 0 | 0 |
| Passes with 1-2.3 % of points on the side of the disc | 1 | 6 | 88 |
| Surface error (95 % of the points are better), mean of the passes / largest | 0.49 / 1.14 mm | 0.49 / 1.13 mm | 0.52 / 1.13 mm |
| Points in the cloud, mean | 128 000 | 125 000 | 219 000 |

The surface error counts the disc's own points too. It rises most in `marker-usb-table-normal` (mean 0.83 → 0.98 mm).
In the simulator test with a full turn the vase itself is as good as before (median 0.30 mm, 95 % 0.69 mm, both).

The rest of this section was measured with the first review's version.

**Marker and Global Marker on the turntable:** 11 cases on seeds 1-16, 176 passes. Seeds 13-16 were first looked at
with that version.

| | Before | First review's version |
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

## 4. Dropped first, used now

Keeping the disc in the cloud always was dropped at first for two reasons:

- Its rim, 105 mm from the axis, shows the pose error more than the part does: in `marker-usb-table-normal` the surface
  error goes over its limit (0.79 → 0.97 mm on seed 1). That is still so. The part itself is not worse, and a lost foot
  is worse than a disc too many.
- On seed 6 one frame of `marker-held-13` was accepted 11.8° and 60 mm off. The cause: after five dropped frames it
  showed no known marker and was placed by its shape, on a model that holds the disc. Such a frame is dropped now
  (rule 5); the worst frame of that pass is 0.33° off. Two more frames are lost in the 88 passes, one of them in
  `marker-table-fast`, where a frame was fused 7.1° off before.

Tried for rule 7 and dropped: deciding after 5° of turn. With a held scanner and a turntable that starts late that gave
476 wrong frames in 24 passes.

## 5. Tests

New, each fails on the code before it: `the_rim_of_a_disc_is_counted_from_its_own_centre` (the cause itself),
`an_object_off_the_axis_does_not_hide_the_disc`, `a_moving_scanner_does_not_tilt_the_plane`,
`a_disc_is_found_under_flat_parts`, `turning_stickers_correct_a_region_on_the_table`,
`turning_stickers_lower_a_region_on_the_part`; for the review's findings `a_round_foot_is_never_cut_off`,
`a_feature_pass_leaves_a_small_round_foot_alone`, `stickers_on_the_part_alone_do_not_move_the_plane`,
`a_plane_shown_to_stand_still_is_raised_without_a_cut`, `a_disc_found_in_an_earlier_frame_is_forgotten`,
`stickers_beside_a_round_foot_lower_the_plane_to_the_turntable`; and a widened region in
`layer_seeds_on_a_box_top_leave_the_scene…`.

For the second review, each fails if its rule is taken out (checked one by one):

- `a_disc_that_both_searches_find_is_kept_whatever_its_size` (it replaces the test that held the old rule 4) and
  `a_foot_as_wide_as_a_turntable_is_kept`; `a_round_foot_is_never_cut_off` now has feet of 98 and 105 mm radius;
- `stickers_on_the_turntable_around_a_wide_foot_turn_with_it` and
  `stickers_on_the_still_table_stay_out_whenever_the_turntable_starts`: whole passes;
- `markers_below_a_foot_wait_until_a_long_turn_shows_that_they_turn` and
  `a_scanner_moving_around_a_turntable_at_rest_proves_nothing`;
- `a_frame_without_markers_is_not_placed_on_the_kept_disc`;
- `a_plane_is_not_raised_before_the_object_has_turned_enough`, `a_turning_sticker_below_a_face_keeps_the_plane_down`,
  `the_base_reaches_out_to_what_is_wider_than_its_top`: three rules of the first version that had no test.

`the_record_names_the_body_kept_under_the_turntable_plane` covers the new field in the capture record, and
`markers_on_the_still_table_never_belong_to_a_disc_above_them` guards the other direction; no rule was taken out for
these two.

**Three older tests were changed**, because they demanded that a marker pass removes the disc:

- `a_full_turn_is_tracked_and_fused_with_markers_on_the_turntable`: 30 657 of 72 050 points are on the disc's top now
  and 1 419 on its side, none on the static table;
- `auto_restarts_from_a_clean_model_and_follows_the_part`: 341 of 25 490 points on the side, none elsewhere off the disc;
- `marker_tracking_follows_the_turntable_with_more_table_markers_than_turntable_markers_in_view`: 457 of 35 261 points
  on the side, none elsewhere off the disc.

In these marker passes on depth images the disc's top is allowed now, and its side is counted on its own with a limit of
3 %. The limits for the static table and the wall (0 and 0.5 %) are the same, and so are all checks for Feature, Color and
laser lines.

All other older tests keep all their checks.

Final code: `scancraft-markers` and `scancraft-pipeline` 298 passed, 26 ignored; the whole app 699 passed, 29 ignored.
Not run: the tests of `scancraft-driver-revopoint`, which uses the marker crate.

The 28 handheld, Feature, Color and noise-free benchmark cases give the same numbers on seed 1 as the first review's
version.

## 6. What is still open

- Feature and Color still take the table for the turntable in most simulated starts, and still cut a round foot in some
  views (section 3). Next step: the tracker's wrong poses after a gap.
- The disc always stays in the cloud of a marker pass. Removing it once the stickers prove that it is the turntable's
  is not built.
- Three stickers in view place a frame badly: in one very slow pass against a stored map (random seed 40) 16 frames are
  up to 8.1° off and are fused. Before it was 49 frames.
- With only 3 or 4 stickers on the foot, some passes wait long or never start. Three of 240 random passes keep less than
  90 % of the foot for this reason, two of them never start. They fuse nothing wrong.
- A small object off the centre of a large disc: the plane mostly stays on the table. Marker passes correct it only
  with at least three stickers on the still table.
- A frame that shows no known marker is dropped in a marker pass, also where its shape alone would have placed it
  well. A long stretch without stickers in view is lost.
- Discs of 40 mm height are at the limit of the search and are found or missed by chance, as before.
- The correction does not run while a marker map is captured, nor for laser lines (they have their own).
- No scanner was used. A turntable pass with the disc's rim in the depth image, one with Marker and one with Feature,
  is the test that is missing.
