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

- [ ] 1. Record: `CaptureSegment::live_mask_switches: Vec<(u64, bool)>` — the device time of the
  first frame processed in the new state and whether masking is on from there
  (`#[serde(default, skip_serializing_if = "Vec::is_empty")]`; an older build keeps the unknown
  field in `CaptureSegment::other`)
- [ ] 2. Worker: remember `ai_on` of the previous frame, add an entry only when it changes, at
  `frame.timestamp_ms` (the tracking log's `device_ms`); nothing for the first frame, nothing for
  marker map captures; the safety net's `live_mask_off_from` frame also gets an "off" entry
- [ ] 3. Replay: the latest switch at or before a frame's device time decides its state; before
  the first switch the state is the opposite of that switch; an empty list leaves everything as
  it is today
- [ ] 4. Replay: a frame in an "off" stretch without a recorded gate gets `session_masks = None`,
  exactly as after `live_mask_off_from` — the normal unmasked path with
  `registers_cut = Some(false)`, so `basis_changed` resets the support history at the same frame;
  a recorded gate always wins over the switch list
- [ ] 5. Replay: a frame in an "on" stretch without a gate — neither the `in_order` search nor
  `between_unfused` may use a mask or gate from before the latest switch to on; the frame is held
  if there is no newer mask (the live worker drops its mask when switched off and holds until a
  new one arrives)
- [ ] Test 1: Everything, >= 5 frames, switch to Only the Object, click, >= 5 more — replay with
  `ReplayFrames::Logged` replays all logged rows, 0 missing, poses agree, point count is the live
  pass's
- [ ] Test 2: Only the Object with a click, then switch to Everything — the same checks; the
  later frames bring points outside the mask
- [ ] Test 3: on, off, on again — frames without a gate after the second "on" are held until its
  first new mask
- [ ] Test 4: switch to Only the Object without a click, stop, Track Again — the result has the
  points from before the switch, not 0
- [ ] Guard: a pass without a switch writes no `live_mask_switches`; the existing masked replay
  tests pass unchanged
- [ ] Must keep working: recordings without the field replay exactly as before; `live_mask_off_from`
  and the switch list say the same when the safety net fires; Hybrid HD (`object_choice_fixed`)
  records no switch; Track Again with a newly chosen object (`tuning.object`) ignores the recorded
  masks; sessions of a continued pass are judged separately; crash leftovers stop at the same
  moment; switching during a pass stays allowed
- [ ] `cargo test --release -j4 -p scancraft -- --skip discovery` — whole app suite
- [ ] `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`

## How each test failed before

(to be filled in as the tests are written and seen failing on the old code)
