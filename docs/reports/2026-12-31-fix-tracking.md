# Repair of the running scan: restart, notice, hint, colour, turntable, joint fit (2026-12-31)

Branch `agent/j-20261231-124635-49ad`, from `agent/next-0103` (`6de4ef1c`). A repair plan written from reading the code,
carried out block by block, each test seen failing before its fix unless said otherwise. **Simulator and unit tests
only**: no scanner, no real recording, no GPU, no Windows window. The plan has blocks 1-4, 6 and 7 (there is no 5).

## Checklist

A ticked box is done. "Left out, not done" marks what the plan said to leave for now, with its reason; nothing of it
was built.

### Block 1: a continued turntable pass cut off the part (`pipeline/src/turntable.rs`)

- [x] **turntable-1** (high) and **turntable-2**: the old height and radius replaced the new session's volume.
  Tests (failed before): `a_continued_pass_keeps_the_part_above_the_old_volume`,
  `a_continued_pass_keeps_the_generous_sensor_radius`. `a_raised_ceiling_does_not_widen_the_crop_of_a_loss` guards the
  new drift extent (nothing was raised before, so it fails only with the extent taken from the raised height).
- **Left out, not done:** turntable-2, laser pass without a region of its own: a floor guessed from the pass radius needs real
  laser recordings first.

### Block 2: the joint fit (`slam/src/joint.rs`, `slam/src/lib.rs`, `pipeline/src/lib.rs`)

- [x] **joint-1**: Pause/Resume and `rebuild()` forgot the still desk (`JointHistory::keep_scene`).
  `a_pause_beside_a_printed_thing_does_not_lose_the_pass` (before: 31 pictures lost at the end; after: none, worst
  2.5°). `a_rebuild_keeps_the_seen_scene_only_while_frames_are_left` was written with the change and not run against the
  old code (it cannot pass there: the old rebuild always cleared).
- [x] **joint-2**: a step measured across a long loss counted for three times the loss.
  `the_step_across_a_long_loss_does_not_block_the_next_return`.
- [x] **joint-3**: pictures of followed frames coloured the model.
  `a_followed_picture_is_not_recorded_for_the_model_colour`.

### Block 3: "the poses stand" took back too little (`pipeline/src/still_background.rs`)

- [x] **restart-1**, with the independent review's HIGH finding (a lost picture during a slip left wrong frames in):
  taken back from where the poses began to look wrong, not from the current run.
  `a_keyframe_since_the_last_good_picture_is_taken_back_when_the_poses_stand`,
  `a_lost_picture_does_not_forget_since_when_the_poses_look_wrong` (poses that stand fully; a slip was fixed only
  after the review, below),
  `a_good_turn_after_a_suspicious_picture_keeps_its_keyframes` guards the other side (passes before and after).
  Both failing tests are unit tests of the notice. The review's numbers (simulated faint vase) were **not** reproduced
  end to end: the scene tried ended as "behind", which already took everything back.
- **Left out, not done:** restart-1, keeping the ids not taken for a later verdict: while the poses are distrusted no later
  verdict reads them.

### Block 4: a colour map lost for good (`scancraft-color`, `pipeline/src/color.rs`, app texts)

- [x] **false-notice-1**, **colour-1**, **restart-4**: an emptied window is filled from the keyframe print; proven poses
  found the map again; a map that stays lost is said ("Colour lost its place · stop, then Continue Pass").
  `a_window_emptied_by_a_selective_forget_is_refilled_from_the_print`, `proven_poses_found_the_map_again`,
  `a_pass_that_lost_its_colour_says_to_stop_and_continue` (app),
  `a_continued_pass_whose_colour_views_are_all_taken_back_says_that_colour_is_lost` (checked by forcing the flag off).
  **Limit:** see below, the refill does nothing in an ordinary turntable Color pass.
- [x] **colour-2**: a Feature pass with a found platter goes by shape although its colour map is lost.
  `a_feature_pass_with_a_platter_goes_by_shape_without_a_colour_map`.

### Block 6: thresholds on large colour pictures (`still_background.rs`; the IR picture is unchanged)

- [x] **false-notice-3**: `a_standing_pose_does_not_explain_matches_that_moved_on_the_large_picture`.
- [x] **false-notice-4**: `a_fast_background_does_not_make_turning_poses_look_still`.

### Block 7: small ones

- [x] **slam-core-4**: discarding every frame left Continue Pass searching.
  `discarding_every_frame_ends_the_search_of_continue_pass`.
- [x] **hint-still-3**: a rebuild brought a dropped depth hint back.
  `what_stands_still_is_said_for_the_place_the_scanner_is_at` (extended).
- [x] **hint-still-2**: in a pause the status bar told the user to move.
  `the_viewport_and_the_status_bar_say_what_to_do_about_the_depth_window` (extended). The viewport shows the hint only
  while running, so only the status bar changed.
- **Left out, not done:** hint-still-1: a narrow band next to the near limit, the direction is right and Hybrid HD already
  says "Too close"; it needs a new field and new texts.
- **Left out, not done:** saving-5: hardly any project is affected, and a new key would discard valid object labels. Raise the
  version with the next change of the rule.

## After the review

One finding (medium), it holds: restart-1 was fixed for poses that stand fully, not for a slip. One sampled interval of a
slip can read as not standing; it cleared the remembered time, and after a restart of the run (lost picture, flow
reversal, failed samples, old intervals dropping out) the frames stored before stayed fused. Now the time is that of the
**first suspicious interval since the poses were last proven**, standing or not (`wrong_since`), and only a proof clears
it: an honest interval, a picture that agrees with the poses, or 20 degrees of turn of the poses. This goes one step
further than the review's proposal, which would still have lost a frame stored when the uneven interval is the first
one. When the notice fires did not change.

- Test `an_uneven_interval_of_a_slip_does_not_forget_since_when_the_poses_look_wrong`, both orderings; seen failing
  before (`taken back []`). Unit test of the notice only: as in the review, no end-to-end run shows this path.
- `a_good_turn_after_a_suspicious_picture_keeps_its_keyframes` now shows the notice the turned pose as the pipeline
  does, because the 20 degrees are what clears the time there.
- **Price:** where the notice fires, up to 20 degrees of good turn before it can be taken back too, if suspicious
  intervals came during that turn without any proof. To count on real recordings with item 3 below.

## Found on the way: the colour refill helps less than the plan expected

The refill takes its views from the keyframe print (`keep_print`). That is switched on only for object-only
(hand-turned) passes (`ColorPoseEstimator::set_object_only`), and the joint fit's accept path (`accept_joint_inner`)
never calls `remember_print`. So in an ordinary turntable Color pass there is nothing to refill from. As the plan asked,
this was not added. What helps there: proven poses found the map again, and if not, the screen says colour is lost.
To decide: keep a print in turntable passes too (memory and time per keyframe, and a replay changes).

## Decided differently from the plan

- Block 1: a ceiling that was raised because nothing measured it is remembered (`unmeasured_ceiling`), so that a later
  Continue Pass does not take it for a measured height. The sensor radius is capped at `max_radius_mm` but never below
  the pass's own radius.
- Block 7: the past tense replaces the status line in a pause also when the part is lost (that line says "move it back"
  too). "Too large for the depth window" is no instruction and stays.
- Otherwise as planned.

## To measure on real recordings

1. Block 1: continued turntable passes in Feature, Color and Marker: lost frames, finding the place, extra background
   above the part.
2. Block 2: Color and Feature turntable recordings, with and without a pause (joint-1, joint-2).
3. Block 3: every Hybrid HD turntable recording where the notice fired, plus good ones: frames taken back. A platter
   that turned and stopped within the first interval may now lose up to 1 s of good keyframes.
4. Block 4: Hybrid Color turntable passes where the notice fired: does colour come back, and at the right turn?
5. Block 6: false and missed notices on all turntable recordings with colour pictures.

## Final test run (Linux, release)

- `scancraft-slam`: 306 passed, 0 failed, 10 ignored (library); its one integration test is an ignored measurement.
- `scancraft-color`: 36 passed.
- `scancraft-pipeline`: every target passes but `after_pass` (10 passed, 1 failed:
  `handheld_printed_table_corrects_is_deterministic_preserves_surface_and_cancels_fast`, one of the two tests that were
  red before).
- The two ignored honest-scene tests of the notice (`still_background`, filter `honest`) passed with block 6.
- App: only the tests of what changed (`window_hint_tests`, the colour-lost and follows-still texts). The whole suite
  was left to the step after this one.
- `cargo check --release --workspace --exclude scancraft-splat --tests --examples`: passes; its warnings are in
  `scancraft-driver-revopoint` and `scancraft-segment`, which this work did not touch.
- The other known red test (`existing_scene_pixels_survive_extra_print_options`, `scancraft-driver`) was not run: the
  driver was not changed.
