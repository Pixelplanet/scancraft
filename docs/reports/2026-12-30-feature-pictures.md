# Feature scans that record colour read the turn from their pictures (2026-12-30)

Branch `agent/feature-pictures`, on top of `agent/feature-lamp`. Not merged. Owner's decision of the same day.

## Why

A turntable pass in Hybrid HD + Feature can slide unnoticed. In today's live scan of a game controller (open-issues 4.29,
third case; everything beyond 370 mm cut off so that a cube beside the turntable is out of the way) every frame counted as
"tracking" while the dark back of the part faced the scanner, but the angle fell 37 degrees behind there and 50 degrees behind one turn later.
The same recording tracked as Color was right throughout. Since the white lamp is also on in Feature scans that record colour, their pictures
are as good as a Color pass's. The study of 2026-12-28 ([joint-everywhere](2026-12-28-joint-everywhere.md)) had found the
joint fit better than the shape in all twenty comparisons on lit turntable recordings, and worse by hand.

## What changed

`scancraft_pipeline::feature_with_pictures`: Feature + Hybrid HD + Record colour + a turntable mode. Such a pass

- runs the joint fit of colour and shape of a Color turntable pass (version 4, `ColourGeometryOptions::for_capture_version`), with its
  way back to the shape where the pictures have no usable print;
- records `colour_geometry_version` in `capture.json`. Feature passes recorded before have none and replay as they ran, without a
  picture source.

The shape alone, as before: by hand, in Full-field HD (its pictures are unlit), without Record colour (the way to have the shape alone
on a turntable), and inside such a pass while the turntable filter has found the platter and cuts the part free, while a continued pass finds its
place, with Only the Object, and once the pictures have stopped (more than five missing in a row) on a part whose shape held its turn
(`ColorPoseEstimator::feature_by_shape`). A part whose shape does not hold its turn is lost without print or pictures, as in Color:
better lost than a slide nobody sees.

Track Again runs the rule of a new pass. For Feature its card has a new switch, **Use the colour pictures** (on), because Feature and
Color would otherwise give the same result and nobody could ask for the shape alone.

The hint beside Record colour says so where it applies: "Its pictures also help to follow the turntable."

## Measured

Replays of private recordings (Hybrid HD, turntable, USB), Feature with the new rule:

| Recording | Shape alone | With the pictures | Color |
|---|---|---|---|
| Controller, 2026-12-30, cut at 370 mm (2,528 frames) | 37 lost, slides 37 and 50 degrees unnoticed, Check Pass finds no return | 4 lost, no slip, 27 matches between turns, 4.30 -> 0.07 mm | the same |
| The same with the cube beside the turntable in view | 556 tracked (live) | 1,202 tracked | the same |
| Five lit passes of 2026-12-20 recorded in Color (5,347 frames) | see joint-everywhere | none lost | the same poses to the last digit |
| Five dark passes of 2026-12-20 recorded in Feature (6,596 frames) | none lost | none lost, the same poses to the last digit | - |

The dark ones (lamp off, pictures nearly black) show that Track Again of an older Feature pass is not made worse. The joint fit costs
5-9 ms per frame (joint-everywhere); such a pass now costs what a Color pass costs.

## Tests

- `a_feature_pass_with_colour_reads_the_turn_from_its_pictures`: a round printed vase beside the middle of the platter, 60 pictures at 1 degree.
  Shape alone: 31 pictures "tracking" while it falls 30 degrees behind, then lost. With the pictures: none lost, 3.95 degrees at most.
- `a_feature_pass_whose_pictures_never_come_is_the_shape_alone` and `a_feature_pass_that_sees_the_platter_turns_as_without_pictures`: the
  same poses to the last digit as without pictures.
- `a_continued_feature_pass_finds_its_place_as_without_pictures`: Continue Pass uses the search of a Feature pass, with its check for
  sides that look alike.
- `a_feature_pass_returns_to_the_shape_where_pictures_do_not_help`: stopped pictures, a platter found during a loss, locating, one object.
- `track_again_reads_the_turn_of_a_feature_pass_from_its_pictures_unless_told_not_to` (app).
- `a_new_feature_pass_with_lit_pictures_runs_the_joint_fit_unasked`, `a_feature_capture_with_lit_pictures_replays_the_recorded_fit` (app):
  the record names the version, two replays give the live poses exactly.

## Review

Two independent readers, each finding checked by another. Nine reported, eight confirmed (one high), all fixed or answered:

1. High: a continued Feature pass looked for its place by Color's search, without the check for look-alike sides. Fixed (`locates_by_shape`).
2. Pictures that stop after colour has led lost the pass for good. Fixed for parts whose shape holds the turn.
3. A platter found during a loss still waited for colour. Fixed (the filter's region counts, not only its volume).
4. The platter test was weaker than this report said. It now asks for equal results and a found platter.
5. Track Again could not give the shape alone any more. Fixed (the switch above).
6. Track Again without the colour recording said only that pictures are missing. It now also says that the shape alone follows the turntable.
7. A comment said that a Feature pass never depends on print; three documents said that Record colour changes nothing else. Corrected.
8. "Tracking lost, aim back at the scanned area" says little on a turntable. It was there before and is the same in Color: left.

Refuted: development builds of 28-30 December replay such a pass by the shape; no release has them.

## Open

- Not tried live: a new scan with this build.
- A still object in the depth range that is not cut away still takes the pass over (half of the frames of today's scan are lost in both
  modes with the cube in view): that is the still crop's task (open-issues 4.29).
- A perfectly round part in the middle of the platter is lost by both modes on the simulator (the shape alone keeps "tracking" and never turns).
- By hand and in Full-field HD nothing guards against a shape that slides.
