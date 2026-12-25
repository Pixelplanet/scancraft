# Joint review fixes: closing, saving, capturing (2026-12-25)

Fixes for the findings of the two 2026-12-25 joint reviews that touch closing, saving and
capturing, on the branch `agent/j-20261225-090939-2037` (base `agent/integ-1224`). Another
worker holds the findings about doubts of placed passes (2, 3, 5) and Make Reference. Per
finding: a test through the app's own methods, seen failing before the fix; the cause fixed
(siblings checked); the test passing after; the touched modules' tests run. Commands:
`cargo test --release -j 4 -p scancraft <filter> -- --skip discovery` (and `-p scancraft-io`
for finding 6).

## Finding 1 (HIGH): a waiting Track Again result lost on every way out

- **Cause.** Four ways out dropped a waiting result. (a) The window's close set the Quit
  question (`close_flow` checks `any_dirty() || any_track_again_waits()`), and
  `drop_stale_quit_prompt` cleared it in the same frame because it looked only at
  `any_dirty()`: the close did nothing. (b) `session_state().dirty` was `any_dirty()` alone,
  so a Windows session end (Restart Manager, logoff) was answered "yes" and the app ended
  silently. (c) On a clean tab the close question said "has unsaved changes" and offered
  Save; `save_then_close` saved and closed, dropping the result. (d) `save_all_then_quit`
  with no dirty tabs quit at once, dropping the result; the Quit dialog also offered Save
  All and "Quit Without Saving" with no word about the result (its result-only message was
  dead code behind `drop_stale_quit_prompt`, and duplicated the waiting sentence).
- **Fix.** The result counts as something the user can lose on every way out.
  `drop_stale_quit_prompt` also checks `any_track_again_waits()`; `session_state().dirty`
  is `any_dirty() || any_track_again_waits()` (a session end holds as for unsaved work).
  `close_question` has a result-only branch: one plain sentence naming the result, no
  "unsaved changes" claim, no Save button. The Quit message moved into a new `quit_question`
  (Save All only where there are unsaved changes; one sentence for one waiting result, a
  counted sentence for several, active and parked tabs). The dialogs' buttons while a result
  waits are **Back** (keep it) and **Discard Result** (new `discard_result_and_close_tab` /
  `discard_results_and_quit`: give it up, then close or quit if nothing else is unsaved, or
  ask again about what is). Replace, Keep Both and Reject stay on the Track Again card.
  `save_then_close`'s completion and `save_next_for_quit`'s empty queue re-ask instead of
  closing or quitting while a result is unapplied. Wording row added to
  `docs/architecture/ui-wording.md`.
- **Tests.** `track_again_waiting_result_is_not_lost_on_any_way_out` (track_again_tests.rs):
  pre-fix failed with "Bracket has unsaved changes. A Track Again result is waiting: closing
  drops it. Save them before closing?"; post-fix covers the question wording, no Save,
  save-then-close re-asking, the Quit question staying, Save All not quitting, and Discard
  Result closing the clean tab. `a_waiting_track_again_result_holds_the_window_and_the_session`
  (main.rs scanner_tests, real window harness): pre-fix failed with the quit question cleared
  (`left: None, right: Some(Quit)`); post-fix the window close asks and stays, the session
  query is refused, and Discard Result quits.
- **Commit:** `763e5638`.

## Finding 4 (HIGH): stream drop during Marker Map Capture hung the app

- **Cause.** The scan worker's ended event carries segment 0, but a marker map capture has no
  session, so `active_segment` is `None`: the `ScanWorkerEnded` handler's
  `active_segment == Some(segment)` check skipped the event. The app stayed in
  `Capture::Running`, `marker_maps.capturing()` stayed true, the captured map was discarded
  and no stop went to the scanner.
- **Fix.** The event also matches when no segment is active while a marker map capture runs
  (`segment == 0 && marker_maps.capturing()`); the capture then ends like any other: the
  frames seen become a map (or are offered), and the scanner gets its stop. The map's own
  status message is kept, with the reason the capture ended put before it (a map capture
  keeps no pass, so "(0 kept)" would have been misleading). The other ways a map capture can
  end were checked: Stop goes through `ScanStopped` (already ends and stores the map), a
  start failure through `ScanFailed` (clears the capture), a disconnect ends the worker
  (same event as the stream drop).
- **Test.** `a_marker_map_capture_whose_stream_ends_is_finished_and_the_scanner_stopped`
  (app.rs tests): the simulator's stream ends by itself after 120 frames. Pre-fix the pump
  timed out after 90 s with the app still in `Capture::Running`; post-fix 18.18 s: the
  capture is idle, no pass is kept, the map is stored (or its refusal offered), and the
  scanner got its stop (stream probe cleared).
- **Commit:** `fa3f28b8`.

## Finding 6 (MEDIUM): bundle without Keyframes corrupted views.bin

- **Cause.** `classify` maps both `keyframes.bin` and `views.bin` to `Item::Keyframes`, and
  `leave_out` gave every Keyframes file the empty-keyframes placeholder when the pass had a
  surface, because that arm was not guarded by the keyframes path (unlike `ColourKeyframes`
  next to it). A bundle saved without Keyframes carried keyframes bytes (magic `SCKF`) in
  `pass-<id>/views.bin`; on reopen the views read failed, the pass showed "Could not read"
  and Track Again was refused although the raw recordings were bundled.
- **Fix.** The placeholder arm is guarded by `rel == project::keyframes_path(id)`; `views.bin`
  falls through to `Leave::Drop` when Keyframes are left out
  (`crates/scancraft-io/src/bundle.rs`).
- **Tests.** `leaving_out_keyframes_drops_their_views_instead_of_corrupting_them`
  (scancraft-io) and `track_again_bundle_without_keyframes_leaves_the_views_readable`
  (track_again_tests.rs): pre-fix the bundled `views.bin` started with `SCKF` and the reopen
  recorded the views unread with Track Again refused; post-fix the views stay readable and
  Track Again runs.
- **Commit:** `85cc1294`.

## Finding 8 (MEDIUM): Track Again kept a stale marker map

- **Cause.** `TrackResult::meta` cloned the old pass's meta (`..old.clone()`), keeping
  `marker_map` even when the run tracked in another mode and so is not in the map's frame.
  Once that pass was placed, `placed_pass_on_map` matched it and placed later Global Marker
  captures on that map at its transform.
- **Fix.** The map stays only when the run's own tracking is Global Marker, the same
  condition the run itself uses to track on the map (`on_map`)
  (`apps/scancraft/src/track_again.rs`).
- **Test.** `track_again_keeps_the_marker_map_only_on_a_global_marker_run`: pre-fix failed
  with "a Feature run kept the marker map"; post-fix 13.27 s, a Feature run clears the map
  and a Global Marker run keeps it.
- **Commit:** `7de0e629`.

## Finding 9 (LOW): WallField leaked across project tabs

- **Cause.** `wall_field` lived on the app, not in `ProjectTab`, and `WallField::show` keys
  only on `(WallOf, Option<f32>)`: a thickness typed in one tab stayed active in another tab
  showing the same key.
- **Fix.** The field moved into `ProjectTab` and is swapped in `swap_project`, like the Track
  Again card beside it.
- **Test.** `a_typed_thickness_stays_in_its_own_tab` (wall_field.rs): pre-fix the typed value
  was still active in the second tab; post-fix each tab keeps its own.
- **Commit:** `7d5ab1db`.

## Finding 10 (LOW): Capture Marker Map dirtied a saved project and consumed a pass id

- **Cause.** `ScanStarted` allocated a pass id and bumped the project generation before
  checking `marker_maps.capturing()`, though a map capture adds nothing to the project (the
  map goes to the library).
- **Fix.** The capture's temporary pass takes an id counted down from `u32::MAX` (no real
  pass takes one, so a late worker event of a map capture cannot end a later capture), keeps
  no capture record and an empty layer (so it is always dropped when the capture ends), and
  bumps no project generation (`apps/scancraft/src/app.rs`).
- **Test.** `a_marker_map_capture_leaves_a_saved_project_as_it_was`: pre-fix `dirty()` became
  true and `next_pass_id` grew; post-fix the pass count, the id count and the saved state are
  unchanged. The existing marker-map tests still pass.
- **Commit:** `d97a0dfd`.

## Regression found by the full suite, and its fix

- **Found.** The first whole app suite after the six finding commits showed 4 failures
  (900 passed, 4 failed): `a_stopped_pass_waits_for_a_busy_tracker_and_never_lowers_its_
  frame_count`, `a_pass_stopped_just_before_a_tab_switch_gets_its_last_frames`,
  `late_empty_auto_pass_restores_hidden_passes`,
  `late_empty_snapshot_cannot_remain_the_reference`.
- **Cause.** The finding-10 fix recognised a marker map capture's temporary pass by its
  missing capture record (`pass.meta.capture.is_none()`), in `take_tracker_state` (an early
  return) and in `finish_capture` (the map-capture flag). Passes built without a capture
  record (hand-built test passes, imports) matched too, so their tracker state was never
  taken and `finish_capture` skipped the generation bump for them.
- **Fix.** The app remembers when a capture starts whether it is a marker map capture
  (`capture_is_map`, set in `ScanStarted` from `marker_maps.capturing()`, read and cleared
  in `finish_capture`); the record-based heuristics are gone, so a pass without a record
  takes the normal path again (`apps/scancraft/src/app.rs`).
- **Test.** The four failures pass again, and the finding 4 and 10 tests still pass
  (12 marker-map tests, plus the Track Again tests of findings 1 and 8).
- **Commit:** `a5fc5601`.

## Verification summary

- Per finding above; the touched modules after finding 1: `track_again` 45 passed,
  `scanner_tests` 22 passed, the close/quit audit tests and `a_quit_question_with_nothing_
  unsaved_left_closes` passed.
- After the regression fix (`a5fc5601`), targeted runs, all exit 0: the four previously
  failing tests pass; `marker_map` 12 passed (the finding 4 and 10 tests among them);
  `track_again_waiting_result` 2 passed; `a_waiting_track_again_result_holds` 1 passed;
  `track_again_keeps_the_marker_map` 1 passed.
- Final runs on the pushed head: the whole app suite `cargo test --release -j 4 -p scancraft
  -- --skip discovery` gave 904 passed, 0 failed, 36 ignored (645 s), plus the e2e pipeline
  test 1 passed. The scancraft-io suite after finding 6 gave 87 passed, 0 failed; that crate
  is unchanged since.

## What was not checked

- No scanner hardware here: everything runs on the simulator (MockDevice) and the app's own
  harnesses. The real scanner's behavior on a stream drop during a map capture (finding 4)
  is covered by the simulator only.
- Windows session-end paths are exercised through the `session_close` harness in the main.rs
  window tests, not on a real Windows logoff or Restart Manager.
- The close and quit dialogs were not clicked through in a real window (no GUI here); their
  wording and button routing are covered by the app-level tests and follow
  `docs/architecture/ui-wording.md`.
- Finding 1's dirty-plus-result case (unsaved changes and a waiting result in the same
  question) is covered by the re-ask guards, but no test drives that exact combination
  through the dialog buttons.
