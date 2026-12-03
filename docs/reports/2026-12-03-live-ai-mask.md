# Live AI mask in the Scan stage: no background recorded (2026-12-03)

Chain `live-ai-mask`, open-issues §3.4. Scope: `apps/scancraft/src/{worker,ui_ai,ui_viewport,live_ai}.rs`
(`live_ai.rs` is new), one field in `scancraft-io`'s capture record, tests. `scancraft-segment` was not
changed (the live path needed nothing from it).

## The rule

**While Scan -> AI Mask is on, a depth frame is fused only if it was cut to the locked object.**
Anything else is *held*: the frame is previewed (IR / depth / colour, distance gauge), the tracker is
not run on it, nothing is fused. `live_ai.rs::LiveAiRunner::gate` decides, `worker.rs::scan_worker`
obeys. A frame is held when:

| Phase (`LivePhase`) | Cause | Text shown |
| --- | --- | --- |
| `NeedsClick` | no object locked yet (or after Reset mask) | Click the object in the colour view to start |
| `Locking` | a click / box was sent, no answer yet | Locking onto the object… |
| `Lost` | SAM reports the object lost, or IoU < `PostprocessConfig::min_iou` (0.5) | Mask lost · click the object again |
| `Lagging` | newest mask is `MAX_MASK_LAG_FRAMES` (12) or more frames older than the frame | Waiting for the live AI mask · nothing is captured |
| `NoColour` | frame has no colour image / calibration | … |
| `NoDepth` | mode delivers no on-device depth (host-side stereo/laser modes), or the depth has no intrinsics | AI mask needs the scanner's own depth in this mode |
| `Unavailable(e)` | the AI cannot run (models/runtime missing, a frame failed) | AI mask unavailable · nothing is recorded (e) |

Fail closed: the old code passed the *unmasked* depth on in every one of these cases (and
`mask_depth_map` returned the uncut depth when it had no intrinsics, and clamped depth pixels that fell
outside the colour image onto the image border). Now such pixels are dropped and an uncalibrated
depth is held.

Held frames and the tracker: see "Review fixes" below (a frame with a lost or old mask is followed by
the tracker without fusing; before the first lock the tracker gets nothing).

## What changed

- `live_ai.rs` (new): `LiveBackend` / `LiveSession` traits (`Sam2VideoSegmenter` and `SharedAiEngine`
  implement them; tests use `live_ai::fake::FakeBackend`, a scripted segmenter, and `BrokenBackend`),
  `LiveAiState` (shared control: enabled, pending clicks, HUD), `LiveAiRunner` (one per stream: feeds
  frames to the helper thread, keeps the newest answer, `gate`), `mask_depth_map`, `action_from_gesture`.
- `worker.rs`: `scan_worker` uses the gate; `preview_worker` now takes `Arc<LiveAiState>`, so the user
  can lock the object in **Live Preview** before pressing Start (the mask overlay is drawn there too).
  The lock lives in the shared segmenter + `LiveAiState`; the capture's first frame continues it
  (frame indices are mapped to a rising sequence across the two streams).
- Prompts: left click = include (new lock), Shift / right click = exclude (needs a locked object; sent
  as a correction with the negative point plus a positive anchor at the middle of the current mask, no
  reset), drag = box prompt. A request that cannot be sent because the AI is busy is kept for the next
  frame (the old code dropped a click when the helper's one-slot queue was full).
  Answers of an earlier lock/reset are discarded (epoch), so a late old mask cannot cut a new frame.
- UI: the AI Mask card is open by default once the models are installed, toggle "Record only the
  locked object" (disabled with a reason when no scanner / no colour camera), status line, SAM IoU row,
  "Held back: N frames not recorded", **Reset mask** button, gesture hint; the status pill (capture and
  Live Preview) and a caption in the colour view show the phase text above. `ScanCraftApp::{trigger_live_ai,
  reset_live_ai_mask, live_ai_message}`.
- Capture record: `FrameCounts.ai_held` (frames held by the mask; `#[serde(default)]`, summed in
  `total_frames`). Held frames are not rows of `tracking.csv`.

## Tests (no GPU, no models)

`cargo test --release -p scancraft worker::tests live_ai:: ai_mask` and `-p scancraft-io capture`:

- `worker::tests::nothing_is_fused_before_the_first_click_and_only_the_object_afterwards`: 3 frames before
  the click: no tracker call, no points, preview keeps going; the click frame fuses, and every fused
  point projects inside the mask rectangle of its own colour image (0 outside).
- `...without_the_ai_mask_the_same_frame_fuses_background_too`: control; the same frame with the mask off
  has > 25 % of its points outside the rectangle.
- `a_lost_object_holds_fusion_until_it_is_clicked_again`: scripted lost at frames 3-4, IoU 0.2 at frame 5:
  no tracking, no points, model point count unchanged, depth preview still delivered; fusion resumes
  when the AI finds the object again and after a re-click.
- `reset_mask_stops_fusion_until_the_next_click`, `a_background_click_is_not_a_lock_and_exclusions_refine_the_locked_object`,
  `a_box_locks_the_object_inside_it`, `an_ai_that_cannot_run_holds_every_frame_and_says_why`,
  `a_stale_mask_and_a_depth_without_calibration_are_held_not_passed_on`,
  `the_lock_made_in_live_preview_carries_into_the_capture`, `turning_the_mask_off_records_everything_again`,
  `the_async_helper_never_blocks_the_worker_and_locks_within_a_few_frames` (production, non-lockstep mode).
- `live_ai::tests`: gestures -> actions, message texts, lag / IoU hold, epoch drop.
- `app::tests::the_live_ai_mask_card_...` (card text, pill message, reset), and
  `app::tests::a_simulator_capture_with_the_ai_mask_on_records_nothing_until_the_object_is_clicked`:
  the whole app path with the simulator and the scripted AI: >= 5 frames held, 0 tracked, pass cloud
  empty, `ai_held` in the capture record; after `trigger_live_ai(Include)` frames are tracked and the
  pass gets points.

Tests run the worker in *lockstep* (`LiveAiState::set_lockstep`, test only): each frame is segmented
before it is processed, so which frame is held is deterministic. The production mode (async helper;
the mask is one or two frames old when applied) has one smoke test.

Mutation check (the old behaviour: pass the frame on when the gate says hold): 6 of the 15 worker tests
fail (`nothing_is_fused_before...`, `a_lost_object_holds...`, `reset_mask...`,
`a_background_click...`, `an_ai_that_cannot_run...`, `turning_the_mask_off...`).

## Not verified

- No real SAM 2.1 model, GPU or scanner: the real `Sam2VideoSegmenter` path (`impl LiveSession`) is a
  thin wrapper; the `#[ignore]` live SAM tests still compile (built with the test binary) but were not run.
  Whether SAM 2.1 accepts "negative point + anchor positive" as a mid-sequence correction on a new frame
  as well as the fake does is untested on the real model.
- No GUI / screenshots (no display here; there is no `--auto` step for these controls). The inset
  gesture code (`ui_viewport.rs::live_mask_gestures`: click, Shift/right click, drag box) is tested
  only through `action_from_gesture`, not through egui input events.
- The mask lags the frame by the AI's latency; at the mask's edge a moving scanner can let a few
  background pixels through (the old code had the same latency). Eroding the mask by 1-2 px when the
  last mask is older than the frame would trade that for a thinner object edge; not done.

## Next steps

- Mask erosion by age (above), and a "locked object off screen" hint from the mask's centroid.
- `--auto` steps `liveai`, `liveclick:x,y`, `liveexclude:x,y`, `livereset` for screenshot checks.
- Host-side-depth modes (VCSEL / Hybrid / laser lines) hold everything with the mask on (`NoDepth`);
  masking their host-built depth would need the mask applied inside the pipeline.

## Test run (commit measured: the branch head after this report)

`cargo test --release --workspace --no-fail-fast`: 968 passed, 0 failed, 24 ignored (56 test binaries);
`-p scancraft`: 318 passed, 0 failed, 6 ignored (15 in `worker::tests`, 4 in `live_ai::tests`, 2 new in `app::tests`).
No compiler warnings in `scancraft` / `scancraft-io`.
One flake seen once, in a first workspace run under full load: `app::tests::a_stop_keeps_the_frame_the_worker_had_queued_in_the_capture_files`
("timed out waiting for a frame in the worker's hands"). It passes alone (1.0 s) and in the second full run. Not caused by this change as far as
can be seen: the test reads `received` after taking the tracker lock, and under load the worker can already have queued its next frame
(then `received` never moves again because the worker is blocked on the lock); the AI path is not active in that test.


## Review fixes (run 2, after the code review of 560b221..90bacd1)

Each finding was checked against the code first; all five held.

1. **Held frames never reached the tracker (medium) - fixed.** New `Tracker::register_track_only` /
   `PassPipeline::track_only`: the frame is aligned against the model that exists; nothing is fused,
   stored as a keyframe or recorded as colour, no model is started, nothing happens while a seed is pending.
   `Gate::TrackOnly(depth)`: when the hold reason is `Lost` or `Lagging` and a mask exists, its (old or
   doubtful) cut is given to the tracker only. `NeedsClick`, `Locking`, `Unavailable`, `NoColour`, `NoDepth`
   stay `Hold` (no model to follow before the first lock). A followed frame is counted in `ai_held`, is not
   a `tracking.csv` row and a frame the tracker could not use at all (no model, empty mask) is no update.
   Tests: `scancraft-slam` `track_only_frames_follow_the_pose_but_fuse_and_keep_nothing` (also: no model ->
   nothing starts); `worker::tests::held_frames_still_move_the_tracker_so_the_pose_chain_survives_a_doubtful_mask`
   (4x faster orbit, IoU 0.2 for three frames: the pose moves on every held frame, the model and keyframes
   do not grow, the next good frame is not Lost / relocalised and does not jump; fails on the old code at
   the first held frame). `a_lost_object...` now also checks keyframes unchanged.
   Caveat: against an object-only model a cut by a stale mask may contain background; ICP then either
   still fits the object part or reports Lost (state Lost, honest), it never adds anything.
2. **Mask stuck on, no way off (medium) - fixed.** The section was closed without models, the toggle
   disabled without a colour scanner. Now: the section opens while the mask is on; without models it says
   "nothing is captured until the models are installed" and offers **Turn Off Live AI Mask**; the checkbox
   stays usable while on (`has_rgb || enabled`), with a warning line when there is no colour camera.
   Test `app::tests::a_live_ai_mask_left_on_can_always_be_turned_off` clicks the button and the checkbox
   through egui.
3. **Wording (low) - fixed.** "Reset Mask", "Capture only the locked object", "captured / not captured"
   instead of "recorded", "Live AI mask" instead of "AI mask"; glossary row in `ui-wording.md`.
4. **Queued clicks merge / index race (low) - fixed.** `LiveAiState::act`: a click or box replaces what was
   queued; `Pending::requeue` (busy helper) never puts an older lock back in front of a newer one. In
   `run_job` a plain follow-up (no prompt, no reset) whose index is below the newest one the segmenter has
   seen is skipped (`Memo::last_index`), so the Live Preview's late job cannot feed SAM a falling index;
   prompts and resets restart the session and are not skipped. Tests:
   `two_clicks_before_the_helper_is_free_lock_the_newer_object_only`,
   `a_follow_up_of_an_older_frame_never_reaches_the_segmenter_after_a_newer_one`.
5. **Replay not masked (low) - fixed as a warning.** The mask is not recorded, so a replay of an AI-masked
   session sees the unmasked depth. `PassReplay::ai_masked_sessions` names those sessions and
   `--replay-pass` prints a warning; the < 0.0001 mm match does not hold for them. Test: patch a saved
   record's `live_ai` and replay (`a_scanned_pass_keeps_its_raw_stream...`). Recording the mask is not done.
6. Reviewer's assumption (host-depth modes): `gate` now takes `cuts_depth` (the pipeline's depth source is
   `"on-device depth"`); stereo / laser pipelines are held as `NoDepth` even if a frame carried depth.
   Test `a_pipeline_that_ignores_the_frames_depth_is_held_not_fused_uncut`.

Test run after the fixes: `cargo test --release --workspace --no-fail-fast` on the final code: 974 passed, 0 failed, 24 ignored.
(An earlier run before the last two small changes: 973 passed; `-p scancraft -p scancraft-slam -p scancraft-pipeline -p scancraft-io` passed, scancraft 323 / 6 ignored, slam 24.)
