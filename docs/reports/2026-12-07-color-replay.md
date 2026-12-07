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

See result.md for the counts. New: `capture::tests::a_tracking_log_without_the_colour_column_reads_as_not_logged`,
`mock::recording_tests::a_logged_colour_pairing_decides_which_colour_frame_a_replay_gives`,
`offline::tests::a_logged_pairing_gives_the_colour_frame_the_live_run_had_or_none`,
`app::tests::a_pass_whose_colour_frames_came_late_replays_with_the_colour_frames_it_had_live`,
`app::tests::an_ai_masked_pass_whose_colour_came_late_replays_identically` (the existing
`an_ai_masked_simulator_pass_records_live_masks_and_replays_identically` shares its body).

## 4. Open

- Passes recorded before this change cannot be repaired: their pairing is not known.
