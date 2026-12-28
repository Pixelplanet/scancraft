# AI Object switched during a pass (F4, 2026-12-28)

Reviewer finding F4 against the live AI mask line: in Full-field HD the user can switch between
Everything and Only the Object while a pass runs. `live_mask.bin` holds masks and gates only for
the time masking was on, and nothing said when it was off, so the replay treated a whole session
with one mask entry as masked: frames from before switching on counted as held and were left out
(no click before Stop: no points at all), frames from after switching off were cut with the old
mask. Track Again uses the same replay, so its result lacked these parts. The recording itself is
complete.

Branch `agent/j-20261228-153700-b422`. No graphics card, no scanner, no Windows window here:
everything is the simulator with the fake AI in lockstep, as in `ai_masked_pass_replays_identically`.

Checklist:

- [x] 1. Record:  (commit `6786a9f7`) `CaptureSegment::live_mask_switches: Vec<(u64, bool)>` — the device time of the
  first frame processed in the new state and whether masking is on from there
  (`#[serde(default, skip_serializing_if = "Vec::is_empty")]`; an older build keeps the unknown
  field in `CaptureSegment::other`)
- [x] 2. Worker:  (commit `6786a9f7`) remember `ai_on` of the previous frame, add an entry only when it changes, at
  `frame.timestamp_ms` (the tracking log's `device_ms`); nothing for the first frame, nothing for
  marker map captures; the safety net's `live_mask_off_from` frame also gets an "off" entry
- [x] 3. Replay: the latest switch  (commit `4cb0e0b9`) at or before a frame's device time decides its state; before
  the first switch the state is the opposite of that switch; an empty list leaves everything as
  it is today
- [x] 4. Replay: a frame in an "off" stretch  (commit `4cb0e0b9`) without a recorded gate gets `session_masks = None`,
  exactly as after `live_mask_off_from` — the normal unmasked path with
  `registers_cut = Some(false)`, so `basis_changed` resets the support history at the same frame;
  a recorded gate always wins over the switch list
- [x] 5. Replay: a frame in an "on" stretch  (commit `d9198c5a`) without a gate — neither the `in_order` search nor
  `between_unfused` may use a mask or gate from before the latest switch to on; the frame is held
  if there is no newer mask (the live worker drops its mask when switched off and holds until a
  new one arrives)
- [x] Test 1:  (commit `4cb0e0b9`) Everything, >= 5 frames, switch to Only the Object, click, >= 5 more — replay with
  `ReplayFrames::Logged` replays all logged rows, 0 missing, poses agree, point count is the live
  pass's
- [x] Test 2:  (commit `4cb0e0b9`) Only the Object with a click, then switch to Everything — the same checks; the
  later frames bring points outside the mask
- [x] Test 3:  (commit `4cb0e0b9`) on, off, on again — frames without a gate after the second "on" are held until its
  first new mask
- [x] Test 4:  (commit `4cb0e0b9`) switch to Only the Object without a click, stop, Track Again — the result has the
  points from before the switch, not 0
- [x] Guard: a pass without a switch writes no `live_mask_switches`; the existing masked replay
  tests pass unchanged  (commit `6786a9f7`) — `a_pass_without_a_switch_records_no_live_mask_switches`
  pins the record (no key written, exact replay unchanged; it passes on the old code too, by design);
  every existing masked replay test passes in the full-suite run below
- [x] Must keep working: recordings without the field replay exactly as before; `live_mask_off_from`
  and the switch list say the same when the safety net fires; Hybrid HD (`object_choice_fixed`)
  records no switch; Track Again with a newly chosen object (`tuning.object`) ignores the recorded
  masks; sessions of a continued pass are judged separately; crash leftovers stop at the same
  moment; switching during a pass stays allowed
  Verified: the guard test (no switch, plain and masked) and the whole existing suite replay records
  without the field unchanged; the safety-net test (`a_masked_pass_that_never_got_colour_replays_its_
  unmasked_frames`) passes with both mechanisms in the record; `a_marker_map_capture_ignores_the_live_ai_
  mask` and `turning_the_mask_off_records_everything_again` pass; Hybrid HD records no switch (`ai_on` is
  constant there — `mask_waits` keeps it on, `mask_off` keeps it off — and `object_choice_fixed` blocks the
  choice); Track Again with a chosen object still ignores the recorded masks (`tuning.object` filters
  `all_masks` as before); each session of a continued pass has its own list and its own worker run;
  switching mid-pass is untouched (the tests assert `object_choice_fixed() == None` before switching).
- [x] `cargo test --release -j4 -p scancraft -- --skip discovery` — whole app suite: 1228 passed, 0 failed, 41 ignored
- [x] `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` — exit 0 on the committed
  tree (the sandbox needed `gcc-mingw-w64-x86-64` and `rustup target add x86_64-pc-windows-gnu`
  first); a deliberate type error injected into `replay.rs` fails the check (E0308), so it genuinely
  covers the app crate and its test targets

## How each test failed before

All tests were written first and run against the old code (head `ff71c6d1` plus the test edits
only); the outputs below are their failures there. The switch lists reach the old code as plain
JSON (the tests inject and read `live_mask_switches` as JSON, so they compile against a build
without the field: the key lands in `CaptureSegment::other` and the replay ignores it).

- Record test `a_switch_during_a_pass_is_recorded_at_the_first_frame_of_the_new_state`:
  `two switches recorded: []` — the old code writes no `live_mask_switches`.
- Guard `a_pass_without_a_switch_records_no_live_mask_switches`: passes on the old code too (no
  key written, exact replay unchanged) — it pins that a pass without a switch keeps its record.
- Test 1 `switching_to_only_the_object_mid_pass_replays_the_frames_before_it_unmasked`:
  `(rows, missing) = (5, 0)` against the live `(10, 0)` — the five frames before the switch were
  held by the mask fill-in (`held by the object mask: 5`), exactly the reported "count as held and
  are left out".
- Test 2 `switching_back_to_everything_mid_pass_replays_the_frames_after_it_unmasked`: the replay
  fused 23164 points against the live pass's 52460 — the frames after the switch were cut with the
  stale mask, exactly the reported "cut with that old mask".
- Test 3 `switching_off_and_on_again_mid_pass_replays_each_stretch_as_it_was_captured`: 26204
  against 55605 points — the off stretch was cut with the first stretch's mask.
- Test 4 `track_again_after_switching_to_only_the_object_without_a_click_keeps_the_earlier_points`:
  `Track Again found the points from before the switch, not 0: 0 < 49052` — the reported "no click
  before Stop: no points at all".
- Hand-built `a_frame_without_a_gate_after_a_switch_to_on_is_held_until_the_first_new_mask`
  (All mode, `fill_gates`): 16 rows against 15, `held by the object mask: 4` against 5 — the old
  code fused the gateless frame after the second switch to on with the mask from before it.
- Hand-built `a_frame_without_a_gate_after_a_switch_to_on_is_not_judged_by_gates_from_before_it`:
  3 rows against 6, `followed without fusing (object mask): 9` — the old code filled the unmasked
  off-stretch frames and the gateless frame in as track-only from the gates before the switch
  (`between_unfused` unbounded).

## Notes on the implementation

- `basis_at` (the basis a synthesized fill-in gate gets) is deliberately NOT bounded by the
  switch list: the brief bounds only the `in_order` search and `between_unfused`, and the basis
  of a gate says nothing about which mask may cut the frame. A gateless frame in an "on" stretch
  still takes the basis of the latest gate at or before it, as before.
- The uncertain-stretch check (`frame_map.uncertain_lives_at`) is unchanged and still runs first;
  the switch bounds apply to the fill-in after it.
- In `ReplayFrames::Logged` a frame the live worker held has no tracking row and is skipped as
  "not used live" before the mask branch, on old and new code alike; the on-stretch fill-in bounds
  (item 5) matter in `ReplayFrames::All` (Track Again), which feeds those frames — that is what
  the two hand-built tests pin.
