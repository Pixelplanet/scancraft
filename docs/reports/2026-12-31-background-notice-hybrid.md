# A Hybrid HD scan that follows the still background notices it while it runs (2026-12-31)

Open-issues 4.29, point 2 of "Second real case". Branch `agent/l-20261230-203655-22b961fcb305`, on top of the
still-background notice for Full-field HD ([2026-12-29-still-background.md](2026-12-29-still-background.md)), which it merges.

**Everything here was measured on the simulator. Nothing was run on a real recording, a scanner or a window.**

## What was wrong

Two real Hybrid HD + Feature scans of a game controller went wrong without a word: in one the poses followed a white cup
behind a part that stood too near, in the other they turned at 1.9 instead of 4.2 degrees per second because of a 4 cm cube
beside the turntable. Every frame counted as tracking and all of it was fused. The notice existed for Full-field HD only.

## What it does now

It runs on turntable passes in Hybrid HD with **Color**, and with **Feature when colour is recorded**
(`still_background_default`). Without colour there is nothing to judge by: the infrared pictures show the projector's dots,
which stand still. Full-field HD, marker modes and handheld passes are as before.

Two proofs, either is enough:

1. **The print turns, the poses do not follow** (`picture_turn.rs`). Print seen in two pictures, with measured depth in both,
   gives the part's own motion in the scanner's frame. It counts only if at least 12 matches and 60 % of those that moved agree
   on one rigid motion, and that motion is what a turntable does: a turn about an axis near the part, without a shift along
   it, always the same way round. The alarm needs three such intervals of 4 degrees or more, 10 degrees in all, with the poses at least
   5 degrees and 40 % behind. No speed is assumed; stops and changes of speed are fine. If the scanner's motion sensor
   says it was turned in between, the interval says nothing.
2. **The pictures move where nothing is measured, and the poses stand still** (`still_background.rs`). The proof of
   Full-field HD, stricter: four intervals over at least a second, poses that turned less than 40 % of the least turn the
   pictures can show, and a match beside measured surface does not count (host stereo leaves holes at edges).

Then:

- The frames stored since pictures and poses last agreed are taken out of the pass, with their colour pictures. They can be
  restored in the Browser, without the pictures. In Full-field HD the pictures of such frames now go too. (Agreement counts once it held for 30 degrees the first time, 8 degrees afterwards.)
- Nothing is fused, and the frames count as lost, until the poses are proven again: 8 degrees of agreement with the print, or, if
  only the second proof had spoken, 20 degrees of turn with nothing against them.
- If nothing of the pass was left, it starts over by itself and keeps the new start only once that is proven. A new start that is
  contradicted is dropped and tried again; so is one that is still unproven at a pause or at Stop.
- On screen: "The scan does not turn with the part · take away what stands still beside or behind the turntable, and check the
  distance". Status line: "Not turning with the part · Clear the table". A message says how many frames were taken out.

A new session records that the notice was on (`still_background` in its settings). A session without that entry replays without it, as
it was made. Track Again uses it like a new scan, except when the shape alone was asked for.

Two mistakes found on the way: a replay that dropped a pass's pictures left the list of their sessions as it was (they went out of
step); and the live view kept showing points of a pass that had started over.

## Numbers (simulator)

Joint fit of a new pass (`colour_geometry` 4). "Wrong": more than 2 degrees off.

| Case | Notice off | Notice on |
|---|---|---|
| Faint small vase among still things, 4.2 °/s, 110 frames (print contrast 0.4 and 0.5) | 104 wrong, all kept as tracking | noticed at frame 27 (2.5 s), 20 wrong before it, none left in the pass |
| The same with a cup-sized post behind it | 104 wrong | noticed at frame 23, 16 before it, none left |
| Things taken away at frame 50 | – | goes on by itself at frame 122, 40 frames kept, worst 1.4 degrees |
| Poses made to turn at 45 % from frame 50 to 79 (1 degree a frame) | wrong frames stay, more than 10 degrees off | noticed at frame 63, the wrong ones taken out, goes on at frame 94, worst 0.0 degrees |
| Poses made to turn at 45 % from the first frame to 49 | – | noticed at frame 16, only frames from 53 on kept |
| Box beyond the range (750 mm) | follows the background | noticed at frame 32 |

With poses made to turn at 45 % or not at all, proof 1 alone spoke up after about 33 frames at 4.2 °/s (3.1 s).

**How often it speaks up in honest scenes:** never, and it changed nothing.

- 16 scenes with Color and with Feature, 160 frames each (box, vase, fast turn, stops, late start, light platter, repeating print, small
  things, a cube beside, a post behind, faint print): 30 passes that go right without it and two that are lost by themselves; every
  count, pose error and stored frame the same with and without the notice.
- Three scenes over more than a full turn (box, vase among still things, faint print), Color and Feature: the same.
- The nine scenes of `still_background.rs` in Hybrid HD, 36 passes (`honest_hybrid_scenes_stay_quiet`): 11 go right, 0 told.
  25 go wrong there without the notice (mostly a smooth round vase read by its shape alone, or 4 degrees a frame); it spoke up in 18 of those.
- Five good passes in `still_hybrid.rs`, Color and Feature, compared pose by pose: identical.
- The proof alone, with exact poses, with 0.25 degrees and 0.25 mm of noise on them and with poses 20 % too slow, in thirteen scenes: no
  alarm.

**Cost:** 0.3 to 2 ms a frame for the notice alone (measured with two or three jobs side by side), beside 100 to 300 ms a frame for the
whole pass in the same runs.

## What it does not catch

- A part without print on the side in view, in range, with nothing moving that has no depth: there is no proof, and it stays silent.
- A slip of less than 40 %, and a slip of poses that still turn (more than 40 % of the least turn) on a part whose print is too faint
  for proof 1.
- The near vase of `still_background.rs` at 66 ms a frame: the pass is lost by itself after 15 frames, before the second of proof is
  over; the frames fused until then stay.
- A big box at 750 mm on 0.15 mm depth noise and 95 ms a frame is missed in one variant: too few matches without depth, and they
  shift like somebody walking past.
- While a pass with frames left is being followed, the live view still shows the points that were taken out; the pass itself does
  not have them after Stop.
- A turntable that stands while something large moves steadily behind it, out of range, for more than a second can set off proof 2.
  The pass takes back what it fused since the last proof and goes on after 20 degrees of turn.

## Not tested

Real recordings, the scanner, Wi-Fi or USB, the window itself (words are tested as text), and how real pictures (blur, room light,
the lag of the colour camera) change the counts above. The limits were set on the simulator.

## To check on the real recordings

1. The two bad scans, Track Again with Feature and colour: does the notice speak, how long after the poses go wrong, and does nothing
   wrong stay?
2. The ten good passes with the axis at 305 to 313 mm: it must say nothing, and the poses must be the same as without it.

## Tests

`picture_turn.rs` (5), `tests/still_hybrid.rs` (4: falling behind, wrong from the start, faint part among still things, good passes the
same with and without), `tests/still_background.rs` (Hybrid HD is now expected to run, where these tests had expected the old
refusal; slow test `honest_hybrid_scenes_stay_quiet`), one each in scancraft-slam (`forget_keyframes`) and scancraft-color
(`forget_from`), and in the app one for the words and pictures and one live Hybrid HD pass with Track Again.

## After the joined review

Three independent reviews (core, app, and a reproduction-backed third review; checklist and commit log in
[2026-12-31-notice-fixes.md](2026-12-31-notice-fixes.md)) found 15 distinct faults across the detector, pipeline,
colour tracker and app. Every finding was fixed and verified with a test that fails without the fix (no real
recordings or live scanner runs yet; all simulator tests now run on the POP 4's real 640x512 / fx 742 depth and
1280x1024 / fx 1565 colour geometry).

### Findings fixed

1. **Depth coverage and pixel scale on POP 4 camera sizes (HIGH, core #1).**
   - *Fixed how:* Added `MockDevice::scan_frame_with_pop4_cameras` (640x512 fx 742.278 depth, 1280x1024 fx 1564.9022
     colour) to the notice integration suites. `DepthView::new` (colour branch) now computes the projected cell size
     `ceil(DEPTH_STEP * f_colour * d / (f_depth * zc)) + 1` clamped to `3..=16` instead of a fixed 3x3 splat.
     `Picture::pixel_scale()` (`(focal_px / 655.0).max(1.0)`) scales `MATCH_WINDOW_PX`, `COHERENT_RADIUS_PX`,
     `EDGE_PX`, `EXPLAINED_PX`, and `ALARM_FLOW_PX` proportionally on higher-focal-length cameras.
   - *Tested how:* `still_background::tests::pop4_colour_pixels_have_their_depth`,
     `still_background::tests::pop4_colour_camera_scales_spatial_thresholds`, and the full `still_background` and
     `still_hybrid` suites + ignored honest/bad matrices on POP 4 sizes.
   - *Numbers (before -> after on POP 4 sizes):*
     - Projected colour-pixel depth coverage: **22.5 % -> 100.0 %** (77 376 / 77 376).
     - Good Full-field HD passes (`honest_scenes_stay_quiet`): **25 / 25 rows (8 clean, 4 lagging, 12 broken + 1 Hybrid), 0 alarms, 0 changed**.
     - Good Hybrid HD passes (`honest_hybrid_scenes_stay_quiet`): **12 / 12 right, 0 told** (24 wrong by itself, 18 told); `still_hybrid::a_good_pass_is_the_same_with_and_without_the_notice`: **10 / 10 identical, 0 alarms**.
     - Bad scenes after adding `pixel_scale()` on POP 4 sizes: `far-vase 4 deg` **missed (140 wrong) -> caught at frame 37 (35 wrong)**; `far-box still-then-4deg` **noticed 73/95/110 -> 64/53/56**; `near-vase still-then-4deg` **4/4 non-self-lost runs missed -> 4/4 caught at frame 53**; `near-box still-then-4deg` **s1 missed -> caught at frame 54** (only s3 remains a pinned miss); Hybrid HD `a_faint_part_among_still_things` **missed (`None`, 1 wrong frame) -> caught at frame 45, recovered at 81, 53 kept, 0.3 deg worst** (Color and Feature).
     - Reduced bad-scene matrix (`the_case_summary_noticed`, POP 4 sizes, 3 seeds): Full-field `near-vase 1 deg` 21 wrong (2/3), `far-box 1 deg` 42 wrong (3/3), `near-vase 4 deg` 24 wrong (2/3), `far-box 4 deg` 27 wrong (3/3); Hybrid `near-vase 1 deg` 51 wrong (3/3), `far-box 1 deg` 175/211 wrong (2/3), `near-vase 4 deg` 54 wrong (3/3), `far-box 4 deg` 117/144 wrong (3/3).
     - Detector cost on POP 4 1280x1024 (`cost_per_frame`): **0.503 ms/f honest**, **1.123 ms/f alarm**.

2. **Full-field HD `Alarm` with nothing kept left wrong-pose colour pictures if stopped before Release; Continue Pass on empty pass (HIGH, review 3 #2 + app #3).**
   - *Fixed how:* `PassPipeline::notice_still_background` calls `start_over(tracker)` immediately on `Alarm` when `!kept` (with `still_background_started_over_while_held` preventing a duplicate void on the later `Release`). In `app.rs` `ScanStarted`, continuing a pass with `!t.has_model() && all(discarded)` clears stale `pass.rgb_keyframes` before `record_capture` and `begin_capture_record`.
   - *Tested how:* `the_release_voids_colour_keyframes_taken_in_the_ended_world_frame` (asserts 0 colour keyframes remain in the recorder on every held frame before Release, `voided == noticed`, `voids == 1`, first new keyframe 1 frame after Release) and `app::tests::continuing_an_empty_tracker_clears_old_pictures_before_capture_record`.
   - *Before -> after:* stale pictures held before Release **1 -> 0** on both `near-box` and `far-box`.

3. **Hybrid HD `observe_hybrid` kept proven keyframes in `pending_keyframes`, and a stopped turntable with background motion took back the whole pass (HIGH/MEDIUM, core #2 + review 3 #3).**
   - *Fixed how:* `Said::Agrees { proven: true, .. }` and `Verdict::InStep` now clear `pending_keyframes` and `run` alongside `h.unproven`. `note_keyframe` records `at_ms`, `Stands` records `stands_run_start_ms`, and `lib.rs` checks whether the kept keyframes of the pass already turned >= 20 deg: if so, `take_stands_keyframes(true)` takes back only keyframes stored from the first suspicious interval onward (usually none) and never calls `start_over()`.
   - *Tested how:* `still_background::tests::hybrid_stands_take_respects_whether_the_pass_turned`, `still_hybrid::slow_honest_turn_clears_pending_keyframes_on_print_proof` (19 noted, `cleared_without_honest = true`, `left_pending = 0 == left_unproven`), and `still_hybrid::stopped_turntable_with_moving_background_keeps_the_turned_pass` (`Stands` at frame 52, `taken_out = 0`, `voided = 0`, 18 kept, 9 pictures kept).

4. **`LeftByWorker::give` merged pictures by count only (HIGH/LOW, app #6 + review 3 #1).**
   - *Fixed how:* `LeftByWorker::pictures` is now `Option<Vec<RgbKeyframe>>` (`None` when the worker had no colour recorder); `give(before, ..)` truncates `pictures` to `before` and extends with the session's authoritative remaining list with fresh sequential ids, preserving earlier sessions (`..before`).
   - *Tested how:* 5 unit tests in `capture::left_by_worker_tests` covering wrong-pose suffix, dropped void update, Continue Pass without duplication, no colour recorder, and cloned handoff idempotence.

5. **Hybrid HD deleted the good colour map after a notice that kept frames (MEDIUM, core #3).**
   - *Fixed how:* Tagged `TrackKeyframe` with `frame_index: Option<u64>`, added `ColorTracker::forget_from`, `Landmarks::prune_and_reset_readings`, `PoseEstimator::forget_from`, and called `p.forget_from(first)` in `lib.rs` (preserving `led` and `first_step`). Added `ColorPoseEstimator::map_lost` guard so emptying a colour-led map on partial take-back refuses pure-shape fallback and re-seeding until a full `restart()`.
   - *Tested how:* 3 unit tests in `scancraft-color`, 2 unit tests in `scancraft-pipeline`, and end-to-end round-vase recovery test `still_hybrid::kept_frames_keep_their_colour_map_so_a_round_part_recovers` (noticed at 60, recovered at 86 on kept colour map, **0.49 deg** worst error across prefix + suffix).

6. **`TurntableFilter::restart_region_search` left stale `registration_limit_mm` after `start_over()` (MEDIUM, review 3 #8).**
   - *Fixed how:* Added `split_distant_layer_enabled` in `turntable.rs`; `restart_region_search()` resets `registration_limit_mm = None` and restores `split_distant_layer = self.split_distant_layer_enabled`.
   - *Tested how:* `turntable::tests::restart_resets_distant_layer_registration_state` (2000 front points retained after restart vs 0 before).

7. **Stop while an unproven Hybrid start was still running left stale "finishing the surface..." status and hidden items hidden (MEDIUM, app #1).**
   - *Fixed how:* `refresh_finished_pass` treats every `taken && after == Some(0)` pass as empty regardless of `before`.
   - *Tested how:* `app::tests::late_dropped_trial_restores_hidden_reference_and_status`.

8. **`pass.layer.retain(|_| false)` on `rgb_keyframes_voided` did not bump `pass.layer.generation` (MEDIUM, app #2 + review 3 #6).**
   - *Fixed how:* `app.rs` bumps `self.next_generation` and `pass.layer.generation` when `retain` removes points (also eliminates the `#[must_use]` compiler warning).
   - *Tested how:* `app::tests::the_still_background_release_clears_the_passs_colour_keyframes_before_the_new_ones`.

9. **Continue Pass dropped and voided colour pictures across all sessions (MEDIUM, review 3 #7).**
   - *Fixed how:* Scoped both `rgb_keyframes_voided` and `rgb_keyframes_dropped` to `pictures[pictures_before..]` in `app.rs` `poll_updates` and `replay.rs` `drop_pictures` (`retain_current_session_pictures`).
   - *Tested how:* `app::tests::still_background_picture_drops_and_voids_stay_inside_the_current_session` and `replay::tests::still_background_picture_drops_stop_at_the_session_boundary`.

10. **Toast offered Restore when nothing of the pass was left (MEDIUM, app #4).**
    - *Fixed how:* `poll_updates` counts actual kept -> discarded transitions and omits the Restore sentence when `u.rgb_keyframes_voided || !kept`.
    - *Tested how:* `app::tests::still_background_toast_counts_only_new_discards_and_respects_world_restart`.

11. **Frames taken out before `start_over()` could be restored into the new world frame (LOW, core #5).**
    - *Fixed how:* Added `Tracker::world_start_keyframe_id` (`mark_world_start` called from `PassPipeline::start_over` and empty-tracker Continue Pass), persisted in `PassMeta::world_start_keyframe_id` (`WORLD_START_KEYFRAME_FIELD`), and refused `frame < world_start` in `ScanCraftApp::set_frame_discarded(..., false)` with a warning.
    - *Tested how:* `still_hybrid::a_pass_that_starts_wrong_starts_over_until_its_poses_follow_the_part` and `app::tests::cannot_restore_a_frame_from_before_a_world_restart`.

12. **Full-field HD hold never released for a small or slowly turning part (LOW, core #4).**
    - *Fixed how:* `observe_held` retains the old reference (up to `HELD_REF_MAX_AGE_MS = 3000 ms`) and leaves `run.released` untouched while `moved.is_empty()` unless matches drop below `GAP_MIN_MATCHES`.
    - *Tested how:* `still_background::tests::held_releases_for_a_slowly_moving_part_by_growing_the_baseline`.

13. **Pause (`PAUSE_LOOK` & paused-frame flush) and `track_only` missed still-background drains (LOW, app #5 + review 3 #9 pts 2-3).**
    - *Fixed how:* Extracted `CarriedStillBackground` in `worker.rs`, drained after `PAUSE_LOOK`, `track_only`, `process`, paused-frame flush, and worker exit, sending pause updates on void/drops even without points and re-carrying on a full channel (without touching `window_hint`).
    - *Tested how:* 3 `CarriedStillBackground` unit tests in `worker.rs`.

14. **Undo of a frame edit made in a pause silently resurrected frames the notice took out later (LOW, app #7).**
    - *Fixed how:* Wired `NoticeDiscards` across `ScanCraftApp`, `ProjectTab`, `poll_updates`, `settle_capture_step`, `resync_with_notices`, and Track Again Replace.
    - *Tested how:* 2 unit tests in `app_history.rs` and `app::tests::undo_of_a_pause_edit_keeps_frames_the_notice_took_out_later`.

15. **Replay / Track Again differed from live pass when paused during an unproven trial (LOW, app #8).**
    - *Fixed how:* `replay.rs` calls `pipeline.flush_deferred(&mut tracker)` + `put_late_keyframes` + `drop_pictures` before `tracker.note_pause()` in the resume loop (matching live `worker.rs`), and calls `drop_pictures` after session-end `flush_deferred`.
    - *Tested how:* `replay::tests::every_replay_goes_on_after_a_pause` and `replay::tests::replay_drops_unproven_hybrid_trial_at_a_pause_matching_live` (pause after frame 65 drops all trial frames `<= 65`; kept starts at frame 66).

### Verification

- `cargo check --release --workspace --exclude scancraft-splat --tests --examples`: exit 0 (zero warnings in all touched crates).
- `cargo test --release -j4 --no-fail-fast -p scancraft-pipeline -p scancraft-color -p scancraft-slam -- --skip discovery`: 631 passed across 28 suites, 0 unexpected failures (only the known red `handheld_printed_table_corrects_is_deterministic_preserves_surface_and_cancels_fast`, left untouched).
- Touched app modules (`capture::`, `worker::`, `replay::`, `app::history_ops::`, `project::`, `track_again::`, plus still-background/restore/undo `app::tests::` & `app::track_again_tests::`, `--test-threads 1`): 133 passed, 0 failed, 9 ignored.
- Ignored POP 4 matrices (`honest_scenes_stay_quiet`, `honest_hybrid_scenes_stay_quiet`, `the_case_summary_noticed`, `cost_per_frame`): all passed (0 alarms / 0 changed on all good scenes).

