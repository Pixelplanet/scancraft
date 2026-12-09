# Colour-tracked passes replay exactly: the colour pairing is logged

Date: 2026-12-07. Branch `agent/j-20261207-220108-b3c9` (from `dev` `cad67bb`).
Related: `docs/protocol/captures/2026-12-07-usb-hid-commands.md` §8, `docs/architecture/scan-sessions.md` §7-8.

## 1. Problem

Live, a depth frame gets the colour frame that had *arrived* within 15 ms
(`ColorSync::take_match`), or none. `scancraft --replay-pass` decoded the whole colour recording
and paired by the same tolerance, so it could give a frame a colour frame the live run did not
have yet. Colour tracking (`ColorPoseEstimator`) and colour texture read `frame.color`, so Cross
Lines + Color and VCSEL + Color passes replayed with median 0-1.2 mm, max 4-26 mm. Nothing logged
the pairing.

## 2. What changed

- **Log.** `tracking.csv` has a 25th column `color_ms`: the device time stamp of the colour frame
  the frame was paired with, `-` for none, empty for "not logged". Logs of older passes (24
  columns) read as "not logged"; older readers read the new file (they take the first 24 columns).
  `scancraft_io::capture::{ColorPairing, TrackRow::color}`.
  Frames that moved the tracker without a row (live AI mask, "track only") keep their pairing in
  `capture.json` `captures[n].track_only_color` as `[device_ms, colour_ms | null]` (omitted when
  empty; unknown fields stay kept as before). Written by `worker.rs` (`log_frame` and the
  track-only branch).
- **Decoders take a pairing.** `scancraft_driver::ColorPick { Rule, NoColor, Frame(ts) }`;
  `offline::decode_recording_paired` (POP 4) and `mock::decode_recording_paired` (simulator).
  `decode_recording` is unchanged (always `Rule`). POP 4: the colour window keeps up to 1 s of
  frames, `Frame(ts)` takes exactly that packet, `NoColor` none; a colour frame the recording does
  not hold gives none.
- **Replay** (`replay.rs`) builds the pairing per session from the log rows and
  `track_only_color`; frames without a logged pairing (older passes, frames of `--all-frames` the
  live run skipped) use the rule. The printout says which: `colour pairing: all N frames with the
  colour frame the live run used (logged)` or `... M paired by the driver's rule (not logged ...)`.
  `PoseComparison::color_differs` counts frames whose replayed pairing differs from a logged one.
- **Simulator.** `MockMotion::late_color_every: Option<u64>`: every n-th frame is delivered
  without colour (its colour frame arrives late) but its colour frame is recorded.

## 3. Tests

Workspace on `c33f9af` (before the review fix below): 1190 passed, 0 failed, 31 ignored
(`cargo test --release --workspace`, `scancraft-splat` excluded in the author's run). New: `capture::tests::a_tracking_log_without_the_colour_column_reads_as_not_logged`,
`mock::recording_tests::a_logged_colour_pairing_decides_which_colour_frame_a_replay_gives`,
`offline::tests::a_logged_pairing_gives_the_colour_frame_the_live_run_had_or_none`,
`app::tests::a_pass_whose_colour_frames_came_late_replays_with_the_colour_frames_it_had_live`,
`app::tests::an_ai_masked_pass_whose_colour_came_late_replays_identically` (the existing
`an_ai_masked_simulator_pass_records_live_masks_and_replays_identically` shares its body).

## 4. Measurements

- Simulator pass, Feature tracking + colour texture, every 3rd frame's colour late
  (`MockMotion { period_ms: 40, late_color_every: Some(3) }`, 25 processed frames):
  with the logged pairing `color_differs 0`, translation max 0.00008 mm, rotation max 0.00001 deg,
  0 frames in another state. With the replay's pairing forced back to the old rule (the only
  change to the code, then reverted): `color_differs: 8` of 25 frames, test fails on the
  assertion. Poses do not differ there because Feature tracking does not read the colour; the
  simulator offers no Color tracking mode (its capabilities list Feature and Marker), so
  the pose effect itself is **not reproduced here**, only the pairing difference. The real
  Cross Lines + Color / VCSEL + Color passes (0-1.2 mm median, 4-26 mm max) were not re-run: they
  are not in a published test set and have no pairing log.
- AI-masked replay (`live_mask.bin`): `an_ai_masked_simulator_pass_records_live_masks_and_replays_identically`
  and the new `an_ai_masked_pass_whose_colour_came_late_replays_identically` (every 4th frame has
  no colour, so it is held) pass at < 0.0001 mm. The late-colour AI test also passes with the old
  rule: held frames do not reach the tracker, so it guards the path rather than proving the fix.
- `usb-pop4-v1` (`SCANCRAFT_USB_DATA`, `cargo test -p scancraft --release usb_recordings_replay -- --ignored`):
  passes. cross-marker 120 frames max 0.00007 mm / 0.00001 deg, single-marker 117 frames
  0.00008 mm, vcsel-feature 20 frames 0.0084 mm / 0.0031 deg, 0 frames in another state, 0 colour
  differences (the passes have no colour; they predate the column, so their pairing reads as not logged).

Measured on `c33f9af`; the review fix after it only changes the replay's colour-pairing count and
its test (see "Review fix" below).

## 5. Open

- Passes recorded before this change cannot be repaired: their pairing is not known. The replay
  says so (`colour pairing: ... paired by the driver's rule`).
- Re-record one Cross Lines + Color pass on a real scanner and replay it: the expected result is
  0.000 mm like the marker passes. Not possible in the pool.
- Track-only pairing (live AI mask) is stored in `capture.json` and rewritten with it every 30 s;
  a long masked scan adds about 20 bytes per held frame.

## 6. Review fix

The review found that the "paired by the driver's rule" count included frames the live run never
processed (held by the live AI mask without track-only, skipped as newer live). They have no row and
no pairing, are not replayed in the logged mode and never reach the tracker, so an AI-masked pass with
fully logged colour printed a warning that its colour-tracked poses may differ. Now only frames the
replay feeds to the tracker without a logged pairing are counted (all decoded frames in the
`All` mode, frames with a row, and recorded track-only frames); the late-colour app test drops two log
rows and checks they are not counted.
