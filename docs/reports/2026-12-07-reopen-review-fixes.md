# Review fixes: project locks, exact reopen, tab strip

Date: 2026-12-07. Branch `agent/j-20261207-220052-7b16`, from `dev` `cad67bb`. Findings of an independent
review of `dev` (see `docs/reports/2026-12-06-ui-residues-flaky.md`), each re-checked before changing.

## 1. Another user's ScanCraft on the same PC (medium)

**Verified.** `process_alive` counts an access-denied `OpenProcess` as alive, `process_started_ms` gives `None`,
and `liveness_from(true, Some(start), None)` returned `Unknown`; `may_be_taken_over` was `liveness() == Unknown`,
which cannot tell this from "another computer". `open_project` showed the Take Over question and
`take_over_from` (refuses only this process and `Alive`) broke the live lock.

**Fix** (`crates/scancraft-io/src/lock.rs`, `lib.rs`):
- New `Liveness::Unverifiable`: same host, a process with the owner's id runs but cannot be looked at and a start
  time was recorded. It is not `Dead` (so `acquire`, `check_not_held_by_other`, workdir recovery and leftovers keep
  refusing it, as `Unknown` did), and `take_over_from` now refuses `Alive | Unverifiable`.
- `Owner::may_be_taken_over()` is true only for another host (`Owner::on_another_host()`). So the lock question
  is never shown for a process on this PC; the PID-reuse behaviour of 2026-12-06 (`NEVER_A_PID`, start time `Some(1)`
  = Dead) is unchanged.
- `IoError::Locked` for an unverifiable owner says why ("runs on this computer but cannot be looked at, probably
  another Windows user's ScanCraft ... close it there; if it is not running, delete <lock file>"). The user never
  gets a button that breaks a live lock; a lock left by an ended process whose id another user's process has since
  taken has to be deleted by hand (the message names the file).

Tests: `lock::tests::an_unreadable_process_on_this_pc_is_never_taken_over` (acquire, `take_over_from`,
`check_not_held_by_other`, wording, another host still `Unknown` + takeable; uses pid 1 on Unix / pid 4 `System` on
Windows), `never_a_pid_...` (pure function now says `Unverifiable`), app test
`a_process_of_another_user_on_this_pc_keeps_its_lock_without_a_question`. Not run on Windows: pid 4 may be readable
for an elevated user there (then it replays as Dead, the test would fail; run it unelevated).

## 2. Tab strip rounding (low)

**Verified** with the reviewer's case (3 x 400, gap 4, room 1169.6): the widened widths summed one ulp over `room`,
`fits` was recomputed from the widened sum and flipped to overflow mode, which hid a tab and kept widened (> 220)
widths. `tab_widths` now returns `(widths, fits)`; `fits` is decided on the capped widths before widening, the last
tab takes any rounding excess so the sum never exceeds `room`, and overflow mode re-applies the 220 pt cap.
Test `tabs_that_fit_stay_whole_on_fractional_room` (the case, plus 4000 rooms x 4 tab counts).

## 3. Label transfer (low)

**Verified:** `fusion_voxel_mm` was a constant 0.5 whatever the preset (0.3 / 0.5 / 1.0 mm); unmatched surfels got the
fallback label silently; equal counts reused labels by index without looking at positions.
`apps/scancraft/src/isolation.rs`:
- the radius is 1.5 x the pass's point pitch (`MaskSlot::pitch_mm`, from `scan_config.accuracy.point_pitch_mm()`,
  given to `cache_with_keys` / `set_pass_keys`);
- more than 5 % surfels without a saved neighbour in that radius: the pass is segmented again;
- equal counts: indices are reused only when every position is within the radius of the saved one
  (`positions_correspond`), else nearest-neighbour transfer; saved masks without positions reuse only with equal counts;
- the keyframe key (`tracker_identity` / `keyframe_identity`) now covers per keyframe "view present" and
  `coarse_voxels` (new accessors `Keyframe::has_view` / `coarse_voxels` in `scancraft-slam`), the pitch and a
  `TRACKER_FORMAT_VERSION`, so a pass reopened without its views (older file) or with another width/pitch is segmented
  again. Masks saved before this change have the old key and are segmented once more on reopen.
Tests: `the_label_transfer_radius_follows_the_passs_point_pitch`, `a_transfer_with_many_unmatched_surfels_segments_again`,
`equal_counts_with_other_positions_do_not_reuse_labels_by_index`, `the_keyframe_key_covers_what_a_rebuild_depends_on`.

## 4. Corrupt-file hardening (low)

- `read_keyframe_views`: record count, view cells and registration sample are checked against the bytes left before
  anything is allocated (`IoError::Truncated`); `coarse_voxels` > 64 is clamped on read (`MAX_COARSE_VOXELS`), and
  `Tracker::from_keyframes` clamps each stored width to 1..=64 itself. Tests
  `a_damaged_views_file_is_refused_before_allocating_and_clamps_coarse_voxels`, `from_keyframes_limits_a_stored_coarse_width`.
- `object.bin`: written with `scancraft_io::fsutil::atomic_write` (like `views.bin`). Format version 5 stores the
  positions quantised, 3 x u16 inside the bounding box (6 bytes a surfel instead of 12, step <= extent/65535 = 0.006 mm
  on a 400 mm part). A mask without positions is still written as version 4 (readable by the previous build); one with
  positions as version 5 (the previous build computes the isolation again, nothing is lost); version 3 and 4 files are
  read. Non-finite positions are not stored. Test `saved_positions_are_quantised_and_version_4_files_are_still_read`.
  A fingerprint instead of positions would lose the nearest-neighbour transfer, so it was not used; 6 bytes per surfel is
  still ~48x the old 1 bit per surfel (an 8 M surfel pass: 48 MB). If that is too much, store positions only for an even
  subsample (open).

## 5. Tracker regression check for quantised live fusion

Question: did fusing and registering quantised points live (f11c9a3) change tracking? Replays with `scancraft
--replay-pass <project> <id> --out <dir>` (headless), then per-frame pose comparison of the two CSV logs
(`~/scratch/cmp.py`, not in the repo: relative rotation angle and translation difference over frames tracked in both).

Builds: **A** `cd051fb` (before the change, no USB decoding), **B** this branch's slam with only the two live inputs
replaced by the unquantised points (`thinned.surfels()` / `sample`; same decoding as the branch: baseline), **C** this
branch `d414393`. The USB recordings (`usb-pop4-v1`) need the USB decoding, which `cd051fb` does not have (it processes
no frames of the VCSEL pass), so B is the baseline for them; the simulator passes were also replayed with A.
Simulator: two passes written by an app test on C (handheld Feature, 101 frames; turntable Feature, 71 frames) to
`~/simcap` (not in the repo).

| Recording | frames | state (A or B -> C) | pose diff B -> C (max) | surfels A / B / C |
| --- | --- | --- | --- | --- |
| sim handheld Feature | 101 | 101 tracking -> 101 tracking | 0.0079 mm, 0.0015 deg | 99 027 / 99 027 / 99 018 |
| sim turntable Feature | 71 | 69 tracking + 2 no geometry -> same | 0.0061 mm, 0.0014 deg | 83 211 / 83 211 / 83 201 |
| usb cross-marker | 120 | 118 tracking, 0 lost -> same | 0.0000 mm, 0.0000 deg | 1 064 (A) / 1 064 / 1 074 |
| usb single-marker | 117 | 113 tracking, 2 lost -> same | 0.0000 mm, 0.0000 deg | n/a / 2 135 / 2 135 |
| usb vcsel-feature | 20 | 20 tracking, 0 lost -> same | 0.0084 mm, 0.0031 deg | n/a / 3 110 / 3 110 |

A vs C on the simulator passes: 0.0079 mm / 0.0015 deg and 0.0061 mm / 0.0014 deg, no state differs. Against the
live logs the replays of C are exact (0.000 mm), B differs from the live run by the same 0.008 mm. The marker passes
do not use the ICP model (poses identical), the fused surfel count differs by up to 1 % (+10 of 1 064) because
quantised normals shift borderline confidence. Verdict: no tracking regression (no lost frame, no state change, poses
within 0.01 mm / 0.004 deg); no code changed for it.
Rerun: build the three binaries (B = HEAD with `points` / `reg_points` in `Tracker::store_keyframe` taken from
`thinned.surfels()` / `sample`), `scancraft-X --replay-pass <folder> <pass> --out <dir>` per recording, compare the CSVs.
Not tested: a real handheld recording of a moving scanner (the sets have a turntable only), Feature tracking over USB
beyond 20 frames.

## Open
- Windows: the other-user lock case has only been run on Linux (pid 1 stands in for the other user's process).
- `object.bin` v5 still scales with the surfel count (6 bytes each).
- A lock whose owner's pid was taken over by another user's process after the owner ended stays until deleted by hand
  (named in the message): that is the price of never breaking a live one.

## Verification
- `cargo test --release --workspace -j4` on `d414393` (+ this report): 1206 passed, 0 failed, 33 ignored (the real-data
  tests, which need `SCANCRAFT_*` sets). Only warning: `connect_lock` unused in `scancraft-driver-revopoint`, not touched.
- The new tests fail when the old behaviour is put back (mutation run on a scratch worktree): `Unverifiable` -> `Unknown`
  (lock tests), no `coarse_voxels` clamp (views test), fixed 0.5 mm radius / index reuse / no unmatched limit (three
  isolation tests). The tab test does not compile against the old `tab_widths` signature (it returns a tuple now), so it was
  not run against the old code; the one-ulp overshoot is the reviewer's finding, not re-measured here.
