# Hand-turned scanning: which rules do the tests watch? (2026-12-27)

Test engineering on `agent/hand-turned` (HEAD `95935ffb`, the branch that adds scanning an object turned by
hand in front of a still scanner; `docs/reports/2026-12-26-hand-turned-ai-mask.md` §7-8 read first, then
`git diff origin/agent/hybrid-quality..HEAD`). Three parts: run every test on Linux, break one rule at a time
in a scratch worktree and see which test notices, then write a test for each rule nothing noticed.

## 1. All tests on Linux

`CARGO_INCREMENTAL=0 cargo test --release -j 4`, one build at a time (8 GB), always `-- --skip discovery`;
output to a file, the exit code read from the file, not through a pipe. All green, no failing test:

| Crate | Command | Exit | Test result |
|---|---|---|---|
| scancraft-color | `cargo test --release -p scancraft-color -- --skip discovery` | 0 | ok. 17 passed; 0 failed (7.52 s) |
| scancraft-driver | `cargo test --release -p scancraft-driver -- --skip discovery` | 0 | ok. 69 passed, 1 filtered out (7.98 s); doc-tests ok. 1 passed |
| scancraft-slam | `cargo test --release -p scancraft-slam -- --skip discovery` | 0 | ok. 192 passed, 3 ignored (140.50 s) |
| scancraft-pipeline | `cargo test --release -p scancraft-pipeline --lib --tests -- --skip discovery` | 0 | ok. 196 passed across 13 binaries, 24 ignored |
| scancraft (app) | `cargo test --release -p scancraft -- --skip discovery` | 0 | ok. 986 passed, 40 ignored, 2 filtered out (625.76 s); doc-tests ok. 1 passed |

No test failed, so no three-times-alone rerun was needed.

## 2. One rule broken at a time, and the test that notices it

In a scratch worktree (`git worktree add /tmp/m HEAD`, own `CARGO_TARGET_DIR`), each rule below was broken on
its own, the tests of the files it is in were run, and the failing test (or none) recorded; the mutation was
then undone before the next. The runner and the mutation script live in the job's scratch, not in the
repository. Every new test in the last column was run without the rule broken (passes) and with it broken in
the scratch worktree (fails); all change no product code.

| Rule | What was broken | Test that noticed | New test |
|---|---|---|---|
| 1a `mask_wait.rs`: the order of the line | LIFO instead of FIFO (newest first) | `mask_wait::tests::a_frame_waits_until_the_answer_after_it_and_no_longer_than_the_limit` | — |
| 1b `mask_wait.rs`: `MAX_WAITING` | the cap on waiting frames removed | **none** | `mask_wait::tests::a_fast_line_is_capped_by_the_frame_count_before_the_time_limit` |
| 1c `mask_wait.rs`: the 800 ms limit | limit raised 10x (8 s) | `mask_wait::tests::a_frame_waits_until_the_answer_after_it_and_no_longer_than_the_limit` | — |
| 1d `mask_wait.rs`: `PER_ARRIVAL` | one frame taken out per arrival instead of two | **none** | `mask_wait::tests::an_arrival_takes_more_than_one_frame_out_when_several_wait_at_the_front` |
| 1e `mask_wait.rs`: a frame without a colour camera is held | waits forever instead of `NoColour` | `mask_wait::tests::a_frame_waits_until_the_answer_after_it_and_no_longer_than_the_limit` | — |
| 2a `live_ai.rs::object_on`: the common part of both masks | only the mask before used | `live_ai::tests::a_mask_that_is_too_old_for_the_frame_holds_it` | — |
| 2a (same rule) | only the mask after used | `live_ai::tests::a_mask_that_is_too_old_for_the_frame_holds_it` | — |
| 2b `live_ai.rs::object_on`: a lost answer holds the frame | lost answer before ignored | `live_ai::tests::a_mask_that_is_too_old_for_the_frame_holds_it` | — |
| 2b (same rule) | lost answer after ignored | `live_ai::tests::a_mask_that_is_too_old_for_the_frame_holds_it` | — |
| 2c `live_ai.rs::object_on`: two answers too far apart hold it | lag check removed | `live_ai::tests::a_mask_that_is_too_old_for_the_frame_holds_it` | — |
| 3a `worker.rs`: a pause empties the line | pause no longer clears the waiting line | **none** | `live_ai_truth::tests::a_pause_empties_the_waiting_line_and_counts_what_it_dropped_as_paused` |
| 3b `worker.rs`: frames left at the end are counted as held | not counted | `live_ai_truth::tests::an_object_turned_by_hand_is_followed_live_and_the_pass_replays_exactly` | — |
| 3c `worker.rs`: `feed.limit` while the mask is off | limit not set | **none** | none — open, see below |
| 3d `worker.rs`: `take_in` between waiting frames | no `take_in` between them | **none** | none — open, see below |
| 3e `worker.rs`: `MASK_WAITS` in the session settings | not recorded | `live_ai_truth::tests::an_object_turned_by_hand_is_followed_live_and_the_pass_replays_exactly` | — |
| 4a `replay.rs`: a frame without a recorded mask is held | processed anyway | **none** | `live_ai_truth::tests::a_replay_of_every_frame_holds_those_without_their_own_recorded_mask` |
| 4b `replay.rs`: the recorded mask of the frame's own index is used | falls back to the latest earlier mask | **none** | `live_ai_truth::tests::a_replay_of_every_frame_holds_those_without_their_own_recorded_mask` (same test) |
| 5a `object_masks.rs::cut_to_object`: the strip the colour camera does not see | strip kept | `track_again_tests::track_again_follows_an_object_turned_by_hand` | — |
| 5b `object_masks.rs`: the order of the AI's walk forward and back | back to the beginning first, then forward | **none** | `track_again_tests::track_again_walks_the_ai_forward_from_the_chosen_picture_then_back_to_the_first` |
| 5c `object_masks.rs`: a picture without the object is skipped | lost answers count as found | `track_again_tests::track_again_object_starts_where_the_ai_follows_it_without_a_gap`, `track_again_tests::track_again_follows_an_object_turned_by_hand` | — |
| 6a `scancraft-slam`: `MIN_SHAPE_HOLD` | 0 instead of 0.08 | `colour_geometry::a_round_object_that_turned_on_unseen_is_never_placed_by_its_shape` (scancraft-pipeline) | — |
| 6a (same rule) | 0.5 instead of 0.08 | **none** | none — open, see below |
| 6b `scancraft-slam`: `colour_object()` in `missed_input` | no longer counts | `recovery::tests::short_delay_inside_the_normal_capture_range_keeps_local_tracking` | — |
| 6c `scancraft-slam`: the record of usual fits for Color | not recorded for colour-object frames | **none** | none — open, see below |
| 6d `scancraft-slam`: `shape_holds` before the gap search | gap search without `shape_holds` | `live_ai_truth::tests::an_object_turned_by_hand_is_followed_live_and_the_pass_replays_exactly` | — |
| 7a `scancraft-pipeline::process_object`: the whole depth image | tracker gets no whole image | `hybrid::tests::an_object_cut_that_keeps_everything_changes_nothing` (scancraft-pipeline) | — |
| 7b `scancraft-pipeline`: `set_object_only` taken back | never taken back | **none** | none — open, see below |
| 7c `scancraft-pipeline`: the object's area goes to the colour pictures | not passed on | `track_again_tests::track_again_card_asks_for_the_object_and_replace_needs_no_link` | — |

Seventeen of the 28 mutations were noticed by an existing test; eleven were not (25 distinct rules, three of
them broken two ways). Five new tests cover six of the eleven unnoticed rules (4a and 4b share one test); five
rules remain without a test, with the reason for each below.

The new tests, and the seams they needed (all additive, test code only):

- `a_fast_line_is_capped_by_the_frame_count_before_the_time_limit` (1b): at 20 ms a frame the 800 ms limit
  alone would let 40 frames wait, so only the cap on their number keeps the line short; asserts the most that
  ever waited and how many of 60 came out. The helper `run_line` was parameterised by frame period and count.
- `an_arrival_takes_more_than_one_frame_out_when_several_wait_at_the_front` (1d): the AI answers every third
  picture and is busy in between, so the line grows while it works; one answer then settles every frame
  between the answers before and after it, and several wait at the front at once. Asserts that some arrival
  took more than one frame out (`PER_ARRIVAL`), or a line that grew while the AI was busy never gets shorter.
  `run_line` now also returns how many frames each arrival took out.
- `a_pause_empties_the_waiting_line_and_counts_what_it_dropped_as_paused` (3a): ten frames fed while paused;
  what still waited when the pause began is of another place by now, so it is dropped with them and counted as
  paused, not tracked late. `RunSpec` gains a `pause` window that flips the worker's paused flag.
- `a_replay_of_every_frame_holds_those_without_their_own_recorded_mask` (4a, 4b): `ReplayFrames::All` feeds
  every recorded frame, also the ones the live run held (lost 22-30, and 52-60 left waiting when the pass
  ended). A waits pass gives each frame its own recorded mask or none; asserts the replayed set of processed
  frames is exactly the live one — a frame without its own mask is held again, not processed whole (4a) or
  with another frame's mask (4b).
- `track_again_walks_the_ai_forward_from_the_chosen_picture_then_back_to_the_first` (5b): a backend that
  records the order the pictures are fed to the AI; asserts the walk goes forward from the chosen picture to
  the end, then back to the first.

### Rules nothing notices that no test could be written for in the simulator

- **3c `feed.limit` while the mask is off, and 3d `take_in` between waiting frames (worker.rs).** Both act on
  the frame pool, and the pool exists only when the pipeline has a frame preparer (host stereo, laser lines,
  markers). Every `mask_waits` configuration the simulator can express (Hybrid HD, or the test override with a
  Full-field config) has no preparer, so the pool is `None` and both mutations are inert: `take_in` returns at
  once and `feed.limit` is never read. A test needs a Hybrid-HD-capable mock — a product change, not made.
- **7b `set_object_only` taken back for the next ordinary frame (scancraft-pipeline).** A test was written and
  removed again: object frames 1-10, a gap 11-20 in which the round vase turned on, then an ordinary frame
  (the whole view, as `replay.rs` processes a picture without a mask). With the rule broken the frame is still
  Lost with 0 inliers: the gap search never runs, because the whole view is plane-dominated (table, wall,
  desk) and its shape holds nothing (`point_to_plane::hold` ~ 0, under `MIN_SHAPE_HOLD`), and the object-only
  model gives the background no correspondences. A discriminating scene needs a whole view whose shape holds
  (a three-plane corner holds 0.41, measured for 6a below); the simulator's scenes are planes plus a round vase.
- **6a `MIN_SHAPE_HOLD` = 0.5 (scancraft-slam).** The gate `hold >= MIN_SHAPE_HOLD` only differs from 0.08 for
  a shape holding between the two. Measured with a temporary probe (since reverted): plane 0.0, two-plane
  corner 0.0, three-plane corner 0.409, cylinder 0.0, sphere 0.0, plane with a bump 0.036; the hand-turned
  report's real recordings give the vase 0.02-0.06 and the recorded part 0.12-0.55. No simulated object holds in
  [0.08, 0.5), so no scene can show the difference; a corner-like object would.
- **6c the record of usual fits for Color (scancraft-slam).** Colour-object frames record only through the
  `colour_object()` disjunct (with a colour pose `geometry_motion()` is false, so `settle` never records for
  them), but `Returns::usual()` is only consulted in the settle loop, which geometry-motion frames take. The
  record is therefore observable only in one pass that mixes geometry-motion and colour-object frames, and no
  test scene does that. Driving colour-object frames at slam level also fails: with `colour_pose` set and no
  colour proposal (which only the pipeline's estimator provides) the frame is Lost.

## 3. Product faults found

None. The pause test shows the tracker does not recover after a ten-frame pause in the round-vase scene
(31 lost frames after the resume); that is the known open relocalisation-after-loss issue, not a fault of the
pause rule — with the rule broken the same frames are processed late and tracking continues, which is exactly
what the rule exists to prevent (frames of another place fused after the pause).
