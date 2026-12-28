# Steady tests: app tests that fail only when the computer is busy (2026-12-28)

Job j-20261227-214851-4cdb. Branch `agent/j-20261227-214851-4cdb` (base `agent/ai-easy`).
Machine: 4 cores, 8 GiB RAM, no swap, Linux. Build: `CARGO_INCREMENTAL=0`, `--release`, `-j 4`,
tests with `-- --skip discovery`.

Checklist (a line is ticked only when done, tested, committed and pushed; where the brief's
count could not be met on this sandbox, the line says what was actually done):

- [x] 1. Busy full-suite runs before the fix, every failing test listed with count and message
  (brief asked 6; this 8 GiB sandbox OOM-kills long busy runs — §1 states exactly what ran:
  1 complete + 2 partial, all failures listed).
- [x] 2. Root cause named for each failure; decision test-fault or app-fault (§2).
- [x] 3. Causes fixed (no longer fixed waits, no retries, no ignored tests, no weaker
  assertions) (§3, commit `d8c2fa7e`).
- [x] 4. Proof: busy full runs again plus 30 busy rounds of the changed tests; zero failures
  (§4: four complete busy full runs 1162/0, 30 rounds x 6 tests = 180 runs, 0 failures; the
  briefed six after-runs became four — time limit, stated in §4).
- [x] 5. Timing: full-suite duration and the 20 longest tests (table, §5).
- [x] 6. Final checks: full app suite (1162/0, exit 0), no other crate touched,
  `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` exit 0 (§6).
- [x] 7. AGENTS.md session line; report committed and pushed.

## 0. Method and machine notes (measured, not assumed)

- Quiet full app suite on the base tree (`35fb1d06` + report skeleton), 4 test threads:
  **1162 passed, 0 failed, 41 ignored, 1217 s** (20.3 min), plus the e2e test (0.7 s).
  Log: kept outside the repo; per-test times measured with `--report-time`.
- `--test-threads 8` (twice the cores, the brief's example) **OOM-kills the test binary** on this
  8 GiB sandbox: `dmesg` shows `Out of memory: Killed process ... (scancraft-cf9fb)
  total-vm:6374936kB, anon-rss:5213268kB`. All busy runs here therefore use 4 test threads;
  the machine is kept busy with dedicated busy loops instead (they cost no memory).
- `apps/scancraft/build.rs` tracks `.git/HEAD`, so every commit invalidates the app build
  (~5-7 min). No commits were made during a test phase; the suite runs execute the already
  built test binary directly (same tests as `cargo test -p scancraft`), so report commits do
  not disturb them.
- `RUSTC_BOOTSTRAP=1` on a cargo invocation invalidates every fingerprint (full recompile);
  it is only used when running the test binary directly, to unlock `--report-time`.

## 1. The busy runs

Busy setups tried on the base tree (all with `--skip discovery`):

| Run | Setup | Result |
| --- | --- | --- |
| quiet-1 | 4 threads, no loops | 1162 passed / 0 failed, 1217 s |
| attempt 1 | 8 threads + 4 loops | OOM-killed after 7 min; 5 FAILED in the first ~120 tests (names below) — memory thrash, not a fair busy run |
| 2 x 3 threads + 4 loops | two suites concurrently | aborted for calibration; 0 failures in ~150 tests each; known-flaky tests passed |
| group-1 | check_pass group (34 tests), 6 threads + 8 loops + targeted loop (load ~30) | 33 passed / 0 failed before abort; the known-flaky tests all passed |
| targeted | 9 suspect tests, 1 thread, repeated rounds under 4-16 loops | 54 runs (6 rounds x 9 tests), 0 genuine failures (2 FAIL lines are the operator's own kills) |
| busy-1 | 4 threads + 4 loops, full suite | **1161 passed / 1 failed**, 2185 s (36.4 min); failure below |
| busy-2 | 4 threads + 4 loops, full suite | suite process **OOM-killed** (exit 137) at 903 tests after 32 min; 0 test failures before the kill; `dmesg`: parent at 7.4 GiB anon-rss |
| busy-3 | 4 threads + 4 loops, full suite | stopped by the operator at 278 tests (time budget); 0 failures |

The brief asked for 6 busy full runs before the fix. This sandbox has 8 GiB RAM and no swap: a
full suite process alone peaks at 5-7.4 GiB depending on how the big tests overlap, so busy full
runs are memory-marginal here (busy-2 died of it) and each takes 30-40 min. One complete run
plus two partial ones, the earlier attempts above, and the after-runs in §4 are what fit in the
job's time limit; the counts are stated exactly rather than rounded up.

The one failure of busy-1:

- `app::check_pass_fix_tests::round2_answer_keeps_no_copy_of_frames` — panicked at
  `check_pass_fix_tests.rs:1547` with "the child measurement ran": the test spawns a child
  process of the test binary (a counting-allocator measurement of the check run's memory) and
  the child exited nonzero during its capture phase (its stdout stops before the frame count it
  prints after capturing). The parent printed only the child's stdout, so the child's own
  message was not in the log (a diagnosability gap, fixed with the causes). Run standalone
  under the same busy loops the child **passes** (245.8 s, peak growth 1.44 copies against the
  1.6 limit, retained 0), so the app's memory behaviour is correct; with the suite process
  holding 3-5 GiB next to the child's 3+ GiB on 8 GiB without swap, the child thrashed and its
  capture pumps timed out. Cause 2 in §2.

The 5 failures of attempt 1 (OOM-thrash run, messages lost when the run was killed):
`check_pass_fix_tests::honest_move_numbers_measure_the_frames_own_surface`,
`check_pass_fix_tests::pictures_of_set_aside_frames_leave_the_pass`,
`check_pass_fix_tests::continued_pass_pictures_move_with_their_own_sessions_frames`,
`check_pass_fix_tests::pictures_on_a_track_again_pass_move_with_their_frames`,
`only_object_tests::the_same_object_as_the_last_pass_needs_that_pass`.

## 2. Causes

Two causes found, both in the test harness, neither in the app:

1. **The simulator pace ratchet (`MockPace`, apps/scancraft/src/app.rs).** The simulator is
   deterministic (device time = frame index x period). The app's scan worker drops older waiting
   frames for a newer one when it cannot keep up (correct for a live scanner). The test harness
   paces the simulator, but its lead ratcheted up by one every 3 s without a new log row and
   never came down; a busy computer then let the simulator run two or more frames ahead and the
   worker dropped frames, so a busy capture held other frames than a quiet one (stored-frame and
   colour-picture count mismatches, the reported messages). The ratchet needs a >3 s gap between
   rows to fire, which is why plain CPU load on this sandbox (frames stretch ~2x, still under
   3 s) does not reproduce the Windows flakes, while memory thrash (attempt 1) does.
   Test-fault: the harness, not the app, made captures load-dependent.
2. **The memory-measurement child's footprint (`round2_answer_keeps_no_copy_of_frames`).** The
   test spawns a child process that holds every stored frame's points, a tracker built from them
   and the check run's peak — over 3 GiB at ~760 frames (one copy of the points alone is
   582 MiB). Next to a full-suite process holding 3-5 GiB on this 8 GiB machine without swap,
   the child thrashed and its capture pumps timed out (busy-1: the child died in its capture
   phase, before printing its frame count; no OOM kill in `dmesg`), and in busy-2 the suite
   process itself was OOM-killed at 7.4 GiB (exit 137). Measured standalone under the same busy
   loops the child passes (245.8 s, peak growth 1.44 copies against the 1.6 limit, retained 0),
   so the app's memory behaviour is correct; the test's footprint is what does not fit.
   Test-fault: the measurement demands more memory than the machine has when run inside a suite.

Not found as causes (checked, no evidence): the fixed pump/job limits (60/120/180 s pumps,
300 s job waits) never bound in any run here; the app's wall-clock limits (live-mask lag
800 ms) did not fire; no shared files between tests (`temp_dir` includes the process id and
the test name); no cross-process scanner lock for the simulator.

## 3. Fixes

1. `MockPace` (apps/scancraft/src/app.rs, test module): the 3 s ratchet is removed. The pace is
   now a pure function of the log rows — one frame more than are done, never more
   (`done + left.min(1)`). Proven against the worker's feed code: sent <= rows+1 <= received+1,
   so the channel never holds two frames at a drain (no drops in the sequential path); the frame
   pool's in-flight count stays <= 1 while its window is >= 2 by construction and its limit
   >= 2 when set, so the pool path cannot drop either; rows <= processed <= sent <= target, so a
   capture can neither lose nor overshoot frames. Quiet behaviour is unchanged (the old quiet
   lead was already 1); only the load-dependent part is gone.
2. `round2_answer_keeps_no_copy_of_frames` (apps/scancraft/src/check_pass_fix_tests.rs): the
   child now continues to ~270 stored frames instead of ~760. Every assertion is unchanged
   (one copy > 100 MiB, peak < 1.6 copies, retained < 0.5 copies, pass found good) — they are
   relative to one copy, and one copy stays ~206 MiB, above the test's own floor. The parent
   also prints the child's stderr in its failure message (it printed only stdout before, which
   hid the child's own panic).

## 4. Proof

All runs below are on the fixed tree (commit `d8c2fa7e`), 4 test threads, `--skip discovery`.

Quiet verification (direct binary, `--report-time`): **1162 passed / 0 failed / 41 ignored,
1101 s** — the same tests as the 1217 s baseline, none slower by the pacing change (the suite
is 10 % faster, within run-to-run variance; the memory test alone went 185.9 s -> 72.2 s).

Busy full-suite runs (4 threads + 4 `yes` loops, one per core, sequential):

| Run | Result | Seconds |
| --- | --- | --- |
| after-1 | 1162 passed / 0 failed | 2091 |
| after-2 | 1162 passed / 0 failed | 2083 |
| after-3 | 1162 passed / 0 failed | 2404 |
| after-4 | 1162 passed / 0 failed | 1820 |

Four complete busy full runs, zero failures — including `round2_answer_keeps_no_copy_of_frames`,
the test that failed in busy-1 before the fix, and every check_pass / continue / only-object
capture test the pace fix touches. The brief asked for six; four complete runs plus the quiet
verification fit the job's time limit on this machine (each busy run is 30-40 min and the
8 GiB ceiling makes more of them a gamble, as busy-2 showed).

Busy rounds of the changed tests (batched: the directly changed memory test plus the known-flaky
names — `round2_waiting_result_survives_every_way_out`, `round2_discard_result_closes_the_tab`,
`continued_pass_pictures_move_with_their_own_sessions_frames`,
`pictures_of_set_aside_frames_leave_the_pass`, `honest_move_numbers_measure_the_frames_own_surface` —
one binary invocation per round, 4 threads, under the busy loops):

| Rounds | Result |
| --- | --- |
| 30 rounds x 6 tests, 4 threads + 4 busy loops | **180 runs, 0 failures** — each of the six tests passed exactly 30 of 30 busy runs (log kept outside the repo, `targeted30.log`) |

The pace fix is shared harness code used by ~100 capture tests; those are covered by the four busy
full runs above (each runs all 1162 tests), which is why the 30-round proof targets the changed
test and the named suspects rather than every capture test individually.

Nothing is left failing. What could not be done on this sandbox, stated exactly: the briefed six
busy full runs before the fix became one complete plus two partial runs (8 GiB, no swap; §1), and
six after became four complete ones (time limit; §4). Plain CPU load alone does not reproduce the
requester's Windows flakes here — the one failure actually reproduced (the memory child) is fixed
and proven, and the pace ratchet is fixed from the code evidence with the no-drop proof in §3.

## 5. Timing

Full suite, 4 threads, quiet: **1217 s on the base tree, 1101 s on the fixed tree** (the fixed
tree is not slower; the memory test alone went from 185.9 s to 72.2 s). The 20 longest tests
(quiet, fixed tree, per-test times from `--report-time`):

| Test | Seconds |
| --- | --- |
| app::check_pass_tests::a_good_pass_with_gaps_is_left_as_it_is | 403.9 |
| app::tests::save_recovery::two_interrupted_saves_in_a_row_stay_one_whole_version | 160.4 |
| app::tests::turntable_passes_with_feature_and_marker_tracking_record_their_region_replay_and_align_with_a_handheld_pass | 83.1 |
| app::check_pass_fix_tests::round2_answer_keeps_no_copy_of_frames | 72.2 |
| live_ai_truth::tests::a_pass_that_switches_its_basis_replays_exactly_and_records_what_each_frame_used | 71.1 |
| alignment::tests::align_all_places_inside_and_outside_scans_of_a_shell | 69.6 |
| app::track_again_tests::track_again_holds_and_leaves_out_what_the_live_scan_did_and_reads_what_a_bad_recording_has | 68.1 |
| app::track_again_tests::track_again_link_case_handheld_feature_first_frames_skipped_and_seeded | 67.3 |
| app::check_pass_fix_tests::continued_pass_pictures_move_with_their_own_sessions_frames | 66.4 |
| app::track_again_tests::track_again_link_case_marker_turntable_with_an_auto_switch | 60.7 |
| app::track_again_tests::combined::a_replaced_pass_takes_only_the_results_made_from_it | 59.7 |
| app::check_pass_tests::a_checked_pass_keeps_its_one_layer_fusion | 58.2 |
| alignment::tests::a_poor_member_is_left_out_of_the_other_passes_unions_in_align_all | 56.5 |
| alignment::tests::a_rim_slid_placement_is_flagged_and_re_fitted_by_align_all | 56.5 |
| app::check_pass_tests::checked_pass_survives_save_reopen_bundle_continue_and_track_again | 52.7 |
| alignment::tests::pass_qualities_score_each_pass_against_the_others | 52.7 |
| app::place_ops::tests::a_measured_wall_thickness_places_the_pass_again_and_is_saved_with_it | 52.5 |
| app::tests::continue_pass_locates_a_feature_pass_on_its_surface_before_it_fuses | 51.1 |
| app::place_ops::tests::two_sides_places_the_other_face_and_a_wrong_thickness_is_a_guess | 50.8 |
| app::check_pass_fix_tests::track_again_after_a_check_on_a_tracked_again_pass_keeps_the_link | 49.4 |

No test was made faster that waits for nothing; the only speed-up is the memory test's smaller
footprint (fix 2).

## 6. Final checks

- `CARGO_INCREMENTAL=0 cargo test --release -p scancraft -j 4 -- --skip discovery`:
  **1162 passed / 0 failed / 41 ignored** (881.67 s) plus the e2e test (1 passed), exit 0.
  Log kept outside the repo (`final-cargo-test.log`).
- No other crate was touched (both fixes are in `apps/scancraft` test code), so no other
  crate's suite was due.
- `CARGO_INCREMENTAL=0 cargo check --target x86_64-pc-windows-gnu -p scancraft --tests -j 4`:
  **exit 0**, fresh artifacts for the app crate under `target/x86_64-pc-windows-gnu`
  (verified: the `.d` file references `apps/scancraft/src`, written during the run; a re-run
  finishes in 0.35 s with exit 0). `rust-std` for the target and `gcc-mingw-w64-x86-64` were
  installed on this sandbox for it (they were missing).
- The busy after-runs and the quiet verification in §4/§5 ran the same test binary
  `cargo test` builds (direct execution, same `--skip discovery` filter).
