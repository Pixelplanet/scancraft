# Test suite measurement — step 1 of 3 (2026-12-25)

Branch `agent/j-20261224-212242-7125`. Step 1 measures; it changes no code. Steps 2 and 3
will add their sections below this one.

Goal over all three steps: after a change, run in a few minutes only what the change can
break; run the full suite in parts that can run side by side when it is needed; take out
tests that are proven redundant. No fault that is caught today may slip through.

## Step 1 — Measure (2026-12-24/25, Linux sandbox, 4 CPUs, 8 GB RAM)

### 1. What was run, and how per-test times were taken

- Workspace: 21 members, **65 test programs** (library harnesses, integration test
  programs, and the app's one bin harness). **2444 tests** were captured in the raw file:
  **2334 passed, 1 failed, 109 `#[ignore]`d** (real-data, GPU and live-hardware tests).
  5 further tests named `discovery` were skipped everywhere with `--skip discovery` (they
  send network packets). No doc-tests exist.
- Everything was built once with `cargo test --release --no-run --workspace` (build notes
  below), then each compiled test program was run on its own with
  `tools/test/time_tests.sh TIMES_FILE PROGRAM --skip discovery`.
- Stable Rust has no per-test timing (`--report-time` needs nightly). `cargo nextest` was
  not used: it runs every test in its own process, which changes how this suite behaves
  (shared temp files, the scanner lock, in-process state). Instead the script runs the
  program with `--test-threads=1` and stamps every finished `test <name> ... ok` line from
  a bash `while read` loop (`$EPOCHREALTIME`, microsecond resolution, no fork per line;
  fallback `date +%s.%N`). The difference between two stamps is that test's wall-clock
  seconds. An awk-based stamper was tried first and rejected: awk buffers pipe input while
  it also runs `date` via `cmd | getline`, which destroyed the timing (verified on a fake
  program).
- Each program ran the way `cargo test` runs it: working directory = its package root,
  stdin from /dev/null. The script reports the program's real exit code via `PIPESTATUS`
  and passes the `test result:` line through; a pipe would otherwise hide both.
- Programs ran one at a time per lane, up to 3 lanes side by side on the 4 CPUs, with two
  exceptions forced by the shared scanner lock (`/tmp/scancraft-scanner.lock`, fail-fast
  cross-process): all four `scancraft-driver-revopoint` programs ran sequentially and
  alone, and the app's bin program ran only after them. So a per-test time below means
  "one test at a time inside its program, with up to two other programs on the other
  CPUs" — mostly uncontended on 4 CPUs, but not measured solo.
- Cross-check of the data: the sum of the 65 program wall times (8580.5 s) matches the sum
  of the stamped per-test times (8579.9 s as recorded) within 0.6 s; process start-up hides
  inside the first test's stamp. Every program's captured pass/fail/ignore counts match
  its harness `test result:` line (verified programmatically).
- Raw data: `tools/test/test-times-2026-12-25.txt` — one line per test,
  `<test name>\t<seconds>` (3 decimals), `\tignored`, or `\tFAILED:<seconds>`, sorted by
  name (`LC_ALL=C sort`). Test names are unique across all 65 programs (verified: zero
  duplicates), so the name alone identifies a test; the tables below say which program
  each name belongs to. Regenerate with the commands in `tools/test/README.md`.

**Finding — one test fails on this branch (reported, not fixed; step 1 measures only):**
`align_all_holds_a_measured_thickness` (`crates/scancraft-align/tests/wall_thickness.rs:253`)
failed in **every** run: in its program lane, solo (159 s), solo with `RAYON_NUM_THREADS=1`
(293 s), and twice more solo (74.7 s, 75.3 s). The panic output is byte-identical across
runs: the assertion `off.iter().all(|o| o.0 < 0.5 && o.1 < 1.2)` gets
`off = [(0.261, 0.821), (1.267, 7.122)]` — the second placement is 1.27° / 7.12 mm off,
over the 0.5° / 1.2 mm limits. The debug line shows the wall it used: thickness 3.70 mm,
allowed range (2.82, 7.65) mm, given 3.7 mm. The result is deterministic; only the
duration varies (75–293 s). All runs here were Linux x86-64 release builds; whether it
also fails on other machines (e.g. Windows) is untested in this step, so this is either a
real regression on this branch or an environment difference. It needs the owner's look
before step 2 builds on these numbers.

**Tooling bug found and fixed during the measurement:** the first version of
`tools/test/time_tests.sh` did not stamp a FAILED test's own line, so a failed test's
seconds were added to the *next* test's measurement. In the `wall_thickness` program this
inflated `align_all_tells_that_the_scans_exclude_a_typed_thickness` to 305.5 s; solo
re-measurement with the fixed script gives **47.9 s** for it and **75.3 s** for the failed
test (together 123.2 s solo vs 305.5 s in-lane for the pair). Fixed in commit `80eea10a`;
the raw file uses the solo values for these two tests. No other program had a FAILED line,
and ignored tests take no time, so no other value is affected.

### 2. Build notes (they affect what "compile time" means here)

- The sandbox wraps rustc in `sccache` with a warm shared cache. The first full build at
  `-j 4` was OOM-killed on `scancraft-splat`'s `train_gpu` test target (8 GB RAM, no swap
  possible in the container); the whole workspace then built cleanly at `-j 2`
  (`cargo test --release --no-run --workspace -j 2`, exit 0). On the 4-CPU/8 GB pool
  sandboxes, use `-j 2` for full builds of this workspace.
- Compile-time measurements (section 3) were taken with sccache pointed at a cold local
  cache (`SCCACHE_DIR` fresh, Redis endpoint unset) but `RUSTC_WRAPPER=sccache` kept, so
  cargo fingerprints stay valid and only what really rebuilds runs real rustc.
- **A `touch` measures nothing under sccache**: touching a file leaves its content
  identical, so sccache serves every rebuild from cache. Section 3 therefore appends one
  comment line to the probed file (the smallest real one-line change) and reverts it
  afterwards; the brief's `touch` suggestion would have measured ~0 s per probe here.
- Only `--workspace` builds were timed. `-p <pkg>` unifies features differently than
  `--workspace` (resolver v2), so alternating them measures feature-variant rebuilds of
  shared dependencies, not the change's own cascade.
- **`apps/scancraft/build.rs` watches `.git/HEAD`, the branch ref and the index** (it
  embeds the git commit into the binary for capture records). Every commit therefore
  invalidates the app's build: the "fresh workspace" precheck of section 3 was not instant
  because a commit had landed since the last full build, and no commit may land inside a
  compile-measurement window.

### 3. Compile time after a one-line change

Method: append one comment line to the crate's `src/lib.rs` (the app: `src/main.rs`), then
time `cargo test --release --no-run --workspace` with a cold sccache directory (real rustc
for everything that rebuilds), then revert the line. Probes are cumulative and only
`--workspace` builds are timed (section 2). Measured on 2026-12-25 00:00–01:00 UTC; the run
was stopped at 01:00 UTC to leave time for this report inside the job's time limit, so
**only the first two probes completed** — the rest are marked not measured, with the exact
command to reproduce them.

| probe (one comment line in) | command | seconds | result |
|---|---|---|---|
| precheck: fresh tree, but a commit had landed since the last build | `cargo test --release --no-run --workspace -j 4` | 348.6 | rc=0 — this rebuilt **only the app**: `apps/scancraft/build.rs` watches `.git/HEAD`/index, so *any commit costs an app rebuild of ~349 s at -j 4* |
| `scancraft-core/src/lib.rs` | same, `-j 4` | 241.0 | **rc=101: OOM** — `sccache: Compile terminated by signal 9` on `scancraft-splat`'s `train_splat` example (8 GB RAM, no swap) |
| `scancraft-core/src/lib.rs` (retry) | same, `-j 2` | **1570.1 (26.2 min)** | rc=0 — full cascade: core + all 21 workspace members + every test target and example. Upper bound: 4 read-only classification subagents shared the CPUs during most of this window |
| `scancraft-slam/src/lib.rs` | same, `-j 4` | **1528.0 (25.5 min)** | rc=0 — cascade: slam + its 9 reverse dependencies (app, align, color, driver-revopoint, markers, mesh, pipeline, synth) + their test targets + the app. CPUs free (cleaner number) |
| `scancraft-align/src/lib.rs` | same | not measured | probe had started when the run was stopped at 01:00 UTC |
| `scancraft-mesh/src/lib.rs` | same | not measured | time limit |
| `scancraft-pipeline/src/lib.rs` | same | not measured | time limit |
| `apps/scancraft/src/main.rs` | same | not measured | time limit; the closest data point is the precheck's 348.6 s app-only rebuild (triggered by a commit, not a source edit) |
| `scancraft-driver-template/src/lib.rs` (leaf, minimum cascade) | same | not measured | time limit |

Read on the two completed cascades: **~25 minutes each**, and the cost is dominated by the
app and the test targets, not by the number of library crates — the core cascade (21
members) and the slam cascade (9 members) cost almost the same. A one-line change in a
central crate therefore costs about as much as the whole test suite's single-threaded
time/6, which is why "run only what the change can break" has to include compile time, not
just test time. Reproduce the missing probes with:

```
cd <repo>
export SCCACHE_DIR=$(mktemp -d)   # cold cache: real rustc; keep RUSTC_WRAPPER set
unset SCCACHE_REDIS_ENDPOINT SCCACHE_REDIS_PASSWORD
printf '\n// probe\n' >> crates/scancraft-align/src/lib.rs   # one probe at a time
cargo test --release --no-run --workspace -j 4              # -j 2 if it OOMs
git checkout -- crates/scancraft-align/src/lib.rs
```

### 4. The 50 slowest tests

Total per-test time over all 2335 tests that ran (2334 passed + 1 failed): **8397.5 s =
140.0 min** single-threaded sum (two values solo-corrected, see section 1). The 50 slowest tests take **5011.8 s =
59.7 %** of that; the 10 slowest alone take 2211.7 s = 26.3 %. 24 of the 50 are
`scancraft-align` wall/thin-wall/manual-place searches: **3047.3 s = 36.3 % of the whole
suite** sits in scancraft-align's top-50 tests. The app bin contributes 13 tests,
1020.1 s = 12.1 %.

| # | test (program) | s | % | why it is slow (evidence) |
|---|----------------|---|---|---------------------------|
| 1 | `align_all_runs_the_wall_search_for_one_batch_of_c...` (align/thin_wall) | 341.9 | 4.07 | **SEARCH** — align_all measures all six pairs, then measure_edges recomputes them before the bounded wall search (tests/thin_wall.rs:233,241; src/graph.rs:383-422) |
| 2 | `align_all_finds_one_thickness_for_one_wall` (align/wall_thickness) | 312.9 | 3.73 | **SEARCH** — two standalone align_robust calls plus three-pass align_all repeat multi-grid, bidirectional RANSAC/ICP and wall polishing on overlapping pairs (tests/wall_thickness.r... |
| 3 | `a_curved_shell_is_placed_through_its_wall` (align/thin_wall) | 268.0 | 3.19 | **SEARCH** — three wall values each rebuild a Dome pair and run full align_robust; defaults mean 3 grids x 2 directions, then 3 thicknesses x 2 directions and up to 6 polishes (tes... |
| 4 | `a_v_fold_is_placed_through_its_wall` (align/thin_wall) | 253.3 | 3.02 | **SEARCH** — same three-wall loop runs three complete robust searches on VFold scenes; scan construction secondary to multi-grid/wall-polish (tests/thin_wall.rs:24-27,40-43; src/gl... |
| 5 | `reconstruct_leaves_no_pinholes_along_convex_edges` (synth/scancraft_synth) | 198.1 | 2.36 | **SCENE-BUILDING+SEARCH** — four catalogue scenes each pay synthetic scan/reference-mesh generation, disk round-trip, Merge/Reconstruct/evaluate and boundary-loop classification (scancraft-synth/... |
| 6 | `a_ragged_rim_is_no_doubt_about_a_placement_the_fa...` (align/manual_place) | 181.6 | 2.16 | **SEARCH** — two rim calls each run moved and flipped fit_from: four multi-start coarse/fine/shell ICP fits plus rival searches (tests/manual_place.rs:571-594; src/manual.rs:646-732) |
| 7 | `turntable_passes_with_feature_and_marker_tracking...` (app) | 174.1 | 2.07 | **MIXED (real-time+IO+search)** — 160 paced, ray-traced, recorded frames, two replays and three-pass Align All: real-time waiting, frame processing/IO and alignment all material (apps/scancraft/src/app... |
| 8 | `a_gentle_bend_is_a_guess_with_a_range_that_holds_...` (align/wall_thickness) | 167.9 | 2.00 | **SEARCH** — the same bent Dome is fully aligned in both directions, each call paying default multi-grid/bidirectional search and wall polishing (tests/wall_thickness.rs:59-62; src... |
| 9 | `a_measured_thickness_is_held_and_the_pass_placed_...` (align/wall_thickness) | 157.2 | 1.87 | **SEARCH** — two shape cases each run full typed-thickness align_robust; typing the thickness does not skip the ordinary 3x2 search or wall-pose generation (tests/wall_thickness.rs... |
| 10 | `the_supporters_are_counted_at_the_final_pose` (align/thin_wall) | 156.7 | 1.87 | **SEARCH** — two full robust wall searches dominate; the extra check only recounts supporters over saved poses (tests/thin_wall.rs:155-165; src/global.rs:938-1004) |
| 11 | `only_refined_wall_placements_are_offered` (align/thin_wall) | 143.1 | 1.70 | **SEARCH** — three sheet cases each run full align_robust; polish:1 caps final refinement only, not ordinary grids or wall-pose generation (tests/thin_wall.rs:135-139; src/global.r... |
| 12 | `feature_sparse_distant_relocation_is_refused_afte...` (pipeline/tracking_gates) | 134.0 | 1.60 | **SCENE-BUILDING+SEARCH** — two helper calls each render/process a 30-frame baseline plus 12/60 lost frames; every 640x512 mock frame is ray-traced, back-projected and registered synchronously, n... |
| 13 | `a_good_partial_overlap_of_two_sheets_still_runs_t...` (align/thin_wall) | 132.2 | 1.57 | **SEARCH+REPEATED-SETUP** — rebuilds rank 4's VFold/6mm/seed-11 pair and default robust search; its explicit align_ordinary is recomputed inside align_robust before wall polishing (tests/thin_wal... |
| 14 | `align_all_places_inside_and_outside_scans_of_a_shell` (app) | 125.9 | 1.50 | **SEARCH** — three synthetic cover passes undergo all-pairs graph alignment plus joint and weak-pass refits, dominating the scene build (apps/scancraft/src/alignment.rs:590-630,100... |
| 15 | `a_pass_that_switches_its_basis_replays_exactly_an...` (app) | 119.9 | 1.43 | **SCENE-BUILDING+SEARCH** — five live-plus-replay cycles reprocess 40-45-frame scenes; four scene constructions pre-render every frame through MockDevice::scan_frame (apps/scancraft/src/live_ai_t... |
| 16 | `a_wrong_thickness_is_never_good` (align/manual_place) | 118.4 | 1.41 | **SEARCH** — two sheet pairs each run align_two_sides, which searches thickness/direction hypotheses and scores and polishes the candidates (tests/manual_place.rs:706-710; src/manu... |
| 17 | `color_sparse_distant_relocation_is_refused_after_...` (pipeline/tracking_gates) | 96.5 | 1.15 | **SCENE-BUILDING+SEARCH** — helper renders and processes 30 orbit plus 30 lost frames and sparse/return frames; each 640x512 Color frame is ray-traced before pipeline tracking/relocalisation (tes... |
| 18 | `track_again_link_case_marker_turntable_with_an_au...` (app) | 95.8 | 1.14 | **SCENE-BUILDING+SEARCH** — capture ray-renders 90 stereo/marker frames, then link_case performs both again::run and replay_log plus large point-cloud comparisons (apps/scancraft/src/track_again_... |
| 19 | `a_shape_that_tells_the_thickness_is_settled` (align/wall_thickness) | 87.9 | 1.05 | **SEARCH** — the dense Tray scene undergoes default align_robust, including bidirectional feature grids and the thin-wall candidate search (tests/wall_thickness.rs:47-52,100-102; s... |
| 20 | `connects_inside_and_outside_scans_of_a_shell` (align/scancraft_align) | 86.6 | 1.03 | **SEARCH** — align_all measures every pair of the three cover passes with ordinary/wall searches before solving the graph (scancraft-align/src/graph.rs:281-288,954-958) |
| 21 | `make_solid_passes_the_anchor_and_the_check_switch...` (mesh/scancraft_mesh) | 85.9 | 1.02 | **SEARCH (repeated whole-pipeline runs)** — the closure runs full build_solid five times on the same dense far-strip cloud, repeating cleaning, offset equalisation, wall mapping and meshing merely to inspect dif... |
| 22 | `a_wall_pair_is_placed_when_the_ordinary_search_fi...` (align/thin_wall) | 75.1 | 0.89 | **SEARCH** — each of two sheet kinds pays for both an ordinary-only control and a wall-enabled align_robust, doubling the feature/wall searches (tests/thin_wall.rs:115-122; src/glo... |
| 23 | `a_seeded_reverse_icp_does_not_confirm_without_the...` (align/scancraft_align) | 72.4 | 0.86 | **SEARCH** — the same rim-only clouds undergo two complete align_robust searches, with symmetry enabled and disabled (scancraft-align/src/graph.rs:936-944; src/global.rs:527-563) |
| 24 | `track_again_link_case_handheld_feature_first_fram...` (app) | 71.1 | 0.85 | **SEARCH+IO** — three link_case calls each decode/re-track through again::run and replay_log, with an additional replay for the truncated-frame case (apps/scancraft/src/track_again_te... |
| 25 | `track_again_holds_and_leaves_out_what_the_live_sc...` (app) | 67.0 | 0.80 | **SEARCH+IO** — ten again::run sites (one executed twice) re-decode/re-track the same 45-frame recording while raw files are renamed, truncated, damaged and reread (apps/scancraft/src... |
| 26 | `how_far_a_pass_may_lie_along_the_wall_is_told` (align/wall_thickness) | 66.2 | 0.79 | **SEARCH** — a full typed-thickness align_robust runs on the Dome scene, followed by construction and measurement of another dense Tray WallPair (tests/wall_thickness.rs:309-320) |
| 27 | `a_rim_only_overlap_is_placed_when_only_one_unseed...` (align/scancraft_align) | 65.5 | 0.78 | **SEARCH** — graph.rs:889-896 runs align_robust and align_all on the shell scans built at :917-927; align_all measures the pair again (:383-425), repeating multi-grid/two-direction... |
| 28 | `continue_pass_locates_a_feature_pass_on_its_surfa...` (app) | 65.4 | 0.78 | **MIXED (real-time+search)** — app.rs:18607-18623 captures 40 frames, then waits for feature-surface lock plus 15 rows and worker settlement; capture_pass/pump poll with 5-ms sleeps (:16510-16540,17... |
| 29 | `two_sides_places_the_other_face_and_a_wrong_thick...` (app) | 64.9 | 0.77 | **SEARCH** — app_place.rs:738-746 builds Dome scans and :753-784 applies both thickness cases, reaching align_two_sides (:212-214), which searches thickness/direction poses and pol... |
| 30 | `track_again_keeps_the_motion_the_run_ended_with` (app) | 61.2 | 0.73 | **MIXED (IO+search)** — track_again_tests.rs:698-787 records 45 frames, performs three explicit full replays (:712-762), then copies/recovers the recording; each replay decodes all frames and... |
| 31 | `unrelated_parts_are_not_placed_through_a_wall` (align/thin_wall) | 61.1 | 0.73 | **SEARCH** — thin_wall.rs:74-78 builds two synthetic sheets and aligns the same unrelated pair twice, with and without thin-wall search: two ordinary multi-grid/two-direction searc... |
| 32 | `a_flip_held_only_through_the_wall_is_in_doubt_and...` (align/manual_place) | 58.2 | 0.69 | **SEARCH** — manual_place.rs:553-563 builds the VFold pair and calls fit_from twice; fit_from runs coarse ICP, fine/shell refinement, alternate placements and rival-axis fits (src/... |
| 33 | `feature_tracking_recovers_from_a_lost_stretch_wit...` (pipeline/mock_turntable) | 53.4 | 0.64 | **MIXED (scene+search)** — mock_turntable.rs:469-475 calls run_lost_stretch, whose 120 iterations generate and process every mock frame (:382-406); scan_frame ray-renders 640x512 depth/IR (scanc... |
| 34 | `a_plate_scanned_in_two_halves_is_not_placed_half_...` (align/symmetric_plate) | 52.6 | 0.63 | **SEARCH** — symmetric_plate.rs:61-82 generates two dense noisy halves and calls default align_robust once; bidirectional grids, symmetric alternatives and fine candidate scoring d... |
| 35 | `the_old_functions_are_the_new_ones_with_import_se...` (synth/scancraft_synth) | 52.5 | 0.63 | **MIXED (scene+search)** — scancraft-synth/src/app_pipeline.rs:783-800 builds and ray-scans flat_two_pass_offset, then runs merge twice, reconstruct twice and make_solid twice; scan_in_memory in... |
| 36 | `color_tracking_carries_a_symmetric_textured_object` (pipeline/mock_turntable) | 51.5 | 0.61 | **MIXED (scene+search)** — mock_turntable.rs:350-367 runs 181 frames under both Color and Feature; run_blank generates and processes each frame (:50-73), scan_frame ray-renders depth/IR plus Col... |
| 37 | `a_scan_whose_full_correction_is_refused_still_get...` (mesh/scancraft_mesh) | 50.0 | 0.59 | **SEARCH** — scancraft-mesh/src/solid/tests_offsets.rs:416-463 rebuilds the deterministic scene for three equalisations, then makes four build_solid calls on one input; each build ... |
| 38 | `the_refinement_runs_once_per_distinct_pose` (align/thin_wall) | 49.8 | 0.59 | **SEARCH** — thin_wall.rs:98-105 builds one VFold pair, calls default align_robust, and checks at least five wall findings against fewer polishes; find_poses searches thickness/gri... |
| 39 | `a_folded_plate_is_put_right_by_one_flip` (align/manual_place) | 49.4 | 0.59 | **SEARCH** — two seeds each run multi-grid, bidirectional align_robust plus flipped fit_from with coarse/fine, symmetry, and other-axis candidates (tests/manual_place.rs:217-229; s... |
| 40 | `color_tracking_follows_the_object_with_a_fixed_sc...` (pipeline/mock_turntable) | 48.1 | 0.57 | **SCENE-BUILDING+SEARCH** — 181 unpaced iterations each synthesize a fresh depth/IR/RGB frame and run color registration/fusion (tests/mock_turntable.rs:50-72,243-250; scancraft-driver/src/mock.r... |
| 41 | `align_all_tells_that_the_scans_exclude_a_typed_th...` (align/wall_thickness) | 47.9 | 0.57 | **SEARCH** — three synthetic passes enter align_all, which measures all three pairs using bidirectional multi-grid alignment and targeted wall searches (tests/wall_thickness.rs:259... |
| 42 | `a_pass_that_moved_onto_a_hand_turned_object_stays...` (app) | 47.3 | 0.56 | **SCENE-BUILDING+SEARCH** — hand_turn_scene pre-renders 85 color frames, then replays_exactly processes the pass live and again through replay_pass (apps/scancraft/src/live_ai_truth.rs:43-46,715-... |
| 43 | `color_tracking_follows_the_object_with_a_held_sca...` (pipeline/mock_turntable) | 46.3 | 0.55 | **SCENE-BUILDING+SEARCH** — same 181-frame render-and-track loop as rank 40, with sway changing every rendered view rather than adding sleeps (tests/mock_turntable.rs:50-72,253-260; scancraft-dri... |
| 44 | `passes_tracked_against_a_stored_marker_map_share_...` (pipeline/global_marker_map) | 45.3 | 0.54 | **SCENE-BUILDING+SEARCH** — 232 synthesized stereo frames (150 capture + 41 + 41) precede marker-map refinement or full registration/fusion (tests/global_marker_map.rs:32-49,86-108,112-135; scanc... |
| 45 | `track_again_uses_the_frames_the_live_scan_skipped...` (app) | 44.8 | 0.53 | **MIXED (real-time+search)** — a 60 ms paced recording undergoes five 14-frame worker-held gaps, then link_measured runs both again::run and another replay_log, followed by surface rebuilds/comparis... |
| 46 | `every_request_may_fail` (revopoint/scancraft_driver_revopoint) | 43.7 | 0.52 | **REAL-TIME-WAIT** — the Wi-Fi/USB Nth/From sweep executes many asynchronous fault cases, each performing start/stop/disconnect and waiting for stream closure, up to two seconds (scancraft... |
| 47 | `whatever_the_user_does_a_scanner_that_is_gone_is_...` (app) | 43.5 | 0.52 | **REAL-TIME-WAIT** — eight gone-from-first-request app cases drive 40 ms UI sleeps and stop/quit settling against 40 s/80 s limits (apps/scancraft/src/main.rs:1104-1105,1110-1204,1233-1296) |
| 48 | `a_flip_also_undoes_a_turn_in_the_plane_of_a_plate` (align/manual_place) | 41.4 | 0.49 | **SEARCH** — two flipped fit_from calls refine and score numerous start, symmetry, and other-axis candidates on dense synthetic plate faces (tests/manual_place.rs:52-91,640-648; sr... |
| 49 | `a_continued_pass_keeps_the_basis_its_model_was_ma...` (app) | 39.2 | 0.47 | **SEARCH** — although one 40-frame scene is reused, run_full executes three times (Reported, FromRecord, Nothing), each feeding the real worker and scoring every keyframe point (ap... |
| 50 | `small_dim_round_stickers_are_kept_next_to_lines_c...` (markers/scancraft_markers) | 39.1 | 0.47 | **SEARCH** — 144 full 1280x1024 cases each run on_off (two detector passes, sometimes a third), with line removal, blur/box-mean, and cleaned+filled candidate scans dominating imag... |

Category totals over the 50 (a test can be mixed; the dominant category is counted):
**SEARCH** (alignment/ICP/wall-search/meshing computation) 32 tests, 3590.4 s = 71.6 % of
the top-50; **SCENE-BUILDING** (synthetic scans, ray-traced mock frames) 9 tests, 831.3 s =
16.6 %; **MIXED** 7 tests, 502.9 s = 10.0 %; pure **REAL-TIME-WAIT** only 2 tests, 87.2 s =
1.7 %. The suite is dominated by computation, not by waiting — see section 6 for where the
real-time waits concentrate.

Repeated set-up the classification found (not changed in this step; input for steps 2/3):
the synthetic thin-sheet builder `thin_sheet_passes(kind, wall, seed)`
(`crates/scancraft-align/src/synthetic.rs:365-370`) is re-run with identical arguments by
several tests in the same program — e.g. VFold/3.7/seed-11 by top-50 ranks 1, 4, 10, 11,
Dome/3.7/seed-12 by ranks 3, 10, 11, Dome/3.7/seed-11 by wall_thickness ranks 2, 8, 9
(rank 2 builds it twice), and ranks 32/38 share identical VFold inputs across two programs.
A keyed lazy fixture per test binary would build each unique scene once. Also: mesh rank 21
runs the full `build_solid` five times on the same cloud to inspect different reports, and
app rank 25 re-decodes/re-tracks the same 45-frame recording at ten `again::run` sites.

### 5. Totals per crate and per module of the app

Per crate (timed tests only; `ignored` counts are `#[ignore]`d tests, not timed):

| crate | timed tests | ignored | seconds | share of total |
|---|---|---|---|---|
| scancraft-align | 195 | 29 | 3680.9 | 43.8 % |
| scancraft (app) | 876 | 36 | 2329.9 | 27.7 % |
| scancraft-pipeline | 184 | 24 | 1135.8 | 13.5 % |
| scancraft-synth | 53 | 4 | 461.8 | 5.5 % |
| scancraft-driver-revopoint | 209 | 3 | 287.3 | 3.4 % |
| scancraft-mesh | 187 | 3 | 284.0 | 3.4 % |
| scancraft-markers | 123 | 3 | 82.7 | 1.0 % |
| scancraft-driver | 69 | 0 | 44.2 | 0.5 % |
| scancraft-slam | 114 | 1 | 38.9 | 0.5 % |
| scancraft-color | 16 | 0 | 23.6 | 0.3 % |
| scancraft-fusion | 56 | 0 | 16.9 | 0.2 % |
| scancraft-io | 86 | 1 | 5.7 | 0.1 % |
| scancraft-laser | 64 | 0 | 3.5 | 0.0 % |
| scancraft-driver-template | 5 | 0 | 1.4 | 0.0 % |
| scancraft-stereo | 11 | 0 | 0.3 | 0.0 % |
| scancraft-segment | 25 | 2 | 0.2 | 0.0 % |
| scancraft-splat | 11 | 2 | 0.1 | 0.0 % |
| scancraft-ui, -core, -render, -hybrid | 51 | 1 | < 0.1 | 0.0 % |

The app bin's 875 timed tests (2328.7 s) by module (first `::` segment of the test name;
`app::` includes the inline `mod tests` of `app.rs` and its `#[path]` submodules):

| module | tests | seconds | share of app bin |
|---|---|---|---|
| app | 562 | 1545.9 | 66.4 % |
| live_ai_truth | 10 | 327.7 | 14.1 % |
| scanner_tests | 9 | 135.7 | 5.8 % |
| alignment | 11 | 134.2 | 5.8 % |
| scene_basis | 8 | 87.7 | 3.8 % |
| worker | 47 | 68.2 | 2.9 % |
| replay | 14 | 14.2 | 0.6 % |
| model | 7 | 7.0 | 0.3 % |
| single_instance | 5 | 3.7 | 0.2 % |
| 28 further modules | 202 | 4.1 | 0.2 % |

Per test program (top 20 of 65 by seconds): app bin 2328.7 s / 875 tests; align `thin_wall`
1514.7 s / 11; align `wall_thickness` 1007.9 s / 15 (incl. the failed test, solo-corrected);
align `manual_place` 600.1 s / 24; pipeline `mock_turntable` 475.0 s / 17; synth 461.8 s / 53;
revopoint lib 287.3 s / 205; pipeline `tracking_gates` 286.4 s / 9; mesh 284.0 s / 187;
align lib 273.1 s / 123; align `near_ties` 202.1 s / 16; pipeline
`turntable_table_markers` 170.0 s / 10; then markers lib 74.9 s, pipeline
`marker_pass_refine` 65.3 s, align `symmetric_plate` 60.2 s, pipeline `global_marker_map`
46.6 s, driver 44.2 s, pipeline lib 40.4 s, slam 38.9 s, color 23.6 s; the remaining 45
programs together take under 60 s.

### 6. Tests that wait on real time

These decide how far threads help: they overlap across threads but never shrink. Found by
grepping all `sleep(` sites (202 lines) and cross-referencing with the measured durations;
the clear cases:

- **`scancraft-driver-revopoint` lib tests — the clearest real-time waiters.** 14 tests
  take ≥ 5 s and together 260.9 s of the program's 287.3 s. They drive a fake scanner
  through retry intervals and timeouts by design: `device::sweep_tests::every_request_may_fail`
  43.7 s, `device::stop_tests::a_restart_that_reached_nobody_is_an_error` 35.9 s,
  `device::fake_scanner_tests::rgb_scan_illumination_and_trigger_follow_the_mode` 34.9 s,
  `device::stop_tests::a_stop_gets_through_a_short_fault` 34.2 s, `a_refused_or_failed_stop_is_not_reported_as_done`
  31.3 s, `a_stop_nobody_answers_says_so_and_is_tried_again` 17.9 s,
  `device::request_sequence_tests::a_normal_start_and_stop_sends_what_it_always_sent` 13.0 s,
  `a_stream_nobody_reads_or_stops_is_ended_by_the_driver` 10.2 s,
  `a_start_that_is_called_off_does_not_light_the_scanner_up` 10.1 s. The sleep sites:
  `src/stop_tests.rs` (13, including one 4 s sleep at line 106 and retry waits),
  `src/request_sequence_tests.rs`, `src/control.rs` (12), `src/device.rs` (8).
- **App `scanner_tests` (inline in `apps/scancraft/src/main.rs:815`)** — 9 tests,
  135.7 s. The harness paces simulated UI frames with real sleeps (`Window::until` /
  `Window::frames` sleep `pace` = 5 ms, one test 40 ms, main.rs:912/920/1160/1204) and
  `frames(Duration)` waits a fixed wall-clock time; e.g.
  `scanner_tests::whatever_the_user_does_a_scanner_that_is_gone_is_reported` 43.5 s.
- **App `single_instance` tests** — 5 tests, 3.7 s, with explicit 150/500/200 ms sleeps
  (`apps/scancraft/src/single_instance.rs:189/509/530`) for loopback timing.
- **Production-code sleeps exercised by tests** (wait for background workers, streams,
  HTTP retry): `apps/scancraft/src/app.rs` (51 sleep lines), `worker.rs` (9), `main.rs`
  (6), `replay.rs`, `track_again_tests.rs`, `audit_tests.rs`, `session_close.rs`,
  `app_place.rs`, `ai_pack.rs`, `scanner_wifi.rs`, `param_sender.rs`, `clean_eval.rs`,
  `live_ai_bench.rs`, `ui_setup.rs`, `app_clean.rs`, `worker_speed.rs`; in crates:
  `scancraft-driver-revopoint/src/{transport,wifi,device,control}.rs`,
  `src/usb/{windows,control,shell}.rs`, `src/streams/laser.rs`, `scancraft-pipeline/src/parallel.rs`,
  `scancraft-slam/src/fusion.rs`, `scancraft-driver/src/{recording/mod,conformance}.rs`,
  `scancraft-io/src/workdir.rs`, `scancraft-laser/src/lib.rs`. Tests that hit these wait
  in real time; the measured durations above show where that dominates.
- **Not real-time despite appearances:** `pipeline/tests/mock_turntable.rs` has one 50 ms
  sleep (line 441); its 475 s are simulated-frame computation, not waiting.
  `scancraft-splat/tests/train_gpu.rs` has a 3 s sleep but both its tests are
  `#[ignore]`d ("needs a GPU"), so it never runs by default. The big `scancraft-align`
  wall/thin-wall programs contain **no sleep sites at all** — their 3680.9 s are pure
  search computation.

### 7. Candidates for redundant tests

No removal is proposed in this step. Two scans were done:

1. A code-level read of near-duplicate tests (subagent, earlier in this step) found **no
   well-evidenced redundant pair**: every near-duplicate it examined differed materially
   in inputs, path or asserted rule.
2. A name-similarity scan over all 2444 tests (normalised names, this report's data) found
   **8 groups** that *look* redundant and are worth a human read first — same rule words,
   same or sibling program:

| looks like | tests |
|---|---|
| same rule, two levels (transport vs usb layer) | `usb::control::tests::a_long_query_goes_through_a_script_that_removes_itself` vs `usb::tests::a_long_query_goes_through_the_script_in_pieces`; `usb::control::tests::a_query_containing_a_single_quote_round_trips` vs `usb::tests::a_query_containing_a_single_quote_round_trips_through_cgi`; `usb::control::tests::a_query_with_no_answer_times_out` vs `usb::tests::a_query_with_no_answer_times_out` (all in the revopoint lib program) |
| same scenario words, two variants | `feature_tracking_recovers_from_a_lost_stretch_with_a_moving_scanner` (38.2 s) vs `..._with_depth_present` (53.4 s) (pipeline `mock_turntable`) |
| same rule words, two tests | `color_sparse_distant_relocation_is_refused_after_long_lost_streaks` (96.5 s) vs `color_sparse_distant_relocation_refused_and_genuine_relock_accepted` (13.4 s); and the `feature_...` pair (134.0 s vs 8.6 s) (pipeline `tracking_gates`) |
| same rule, bundle vs folder | `app::tests::audit::a_new_project_never_replaces_another_bundle_without_asking` vs `..._another_project_folder_without_asking` (app bin) |
| same words, app vs pipeline | `ui_viewport::tests::a_placed_laser_frame_without_line_points_asks_for_the_lines_not_the_markers` vs pipeline `laser_pose_led::a_placed_laser_frame_without_line_points_waits_for_points_not_for_a_pose` |

Name similarity is only a heuristic; each pair needs a code read before any removal. Also
note: **no test name appears in two different programs** (verified), so there is no
obvious duplicated coverage hiding behind identical names.

### 8. Which source file can break which tests

**How this was found.** Crate level: `cargo metadata` gives the dependency graph; edges
were extracted with their kind (normal / dev / build) into a table, then the transitive
*reverse* closure was computed per crate — "if this crate's source changes, these crates'
tests can break". Dev-dependencies are included because a change in a dev-dependency can
break the dependent's tests. App level: every `mod`/`#[path]`/`include!` declaration in
`apps/scancraft/src/*.rs` was parsed into a module tree, and `use crate::...` /
`crate::module::` references were grepped per file to build the module dependency edges;
the direct reverse fan-in per module was then counted. Both tables are reproducible with
the commands in `tools/test/README.md`.

Crate level — a change in these crates can break the tests of (transitive reverse closure,
dev-dependencies included):

| changed crate | tests of these crates can break |
|---|---|
| scancraft-core | all 21 members (everything) |
| scancraft-io | scancraft, -align, -color, -driver-revopoint, -fusion, -io, -markers, -mesh, -pipeline, -segment, -synth (11) |
| scancraft-fusion | scancraft, -align, -color, -driver-revopoint, -fusion, -markers, -mesh, -pipeline, -segment, -synth (10) |
| scancraft-driver | scancraft, -color, -driver, -driver-revopoint, -driver-template, -markers, -pipeline, -synth, -ui (9) |
| scancraft-slam | scancraft, -align, -color, -driver-revopoint, -markers, -mesh, -pipeline, -slam, -synth (9) |
| scancraft-mesh | scancraft, -align, -mesh, -synth (4) |
| scancraft-align | scancraft, -align, -mesh, -synth (4) |
| scancraft-pipeline | scancraft, -color, -driver-revopoint, -markers, -pipeline (5) |
| scancraft-markers | scancraft, -color, -driver-revopoint, -markers, -pipeline (5) |
| scancraft-color | scancraft, -color, -driver-revopoint, -markers, -pipeline (5) |
| scancraft-laser / -hybrid / -stereo | scancraft, -color, -driver-revopoint, -markers, -pipeline (+ themselves) |
| scancraft-render / -ui | scancraft, -render, -ui |
| scancraft-segment / -splat / -synth / -driver-template | themselves + scancraft (synth, segment) or only themselves (splat, driver-template) |
| scancraft (app) | only itself (nothing depends on the app) |

App level — modules of `apps/scancraft/src` by direct fan-in (a change in the module can
break the tests of its users):

| module | direct users inside the app |
|---|---|
| model | 35 |
| app | 32 |
| project | 22 |
| capture | 16 |
| isolation | 13 |
| worker | 11 |
| ui_panels, live_ai, ai_pack | 9 each |
| scan_modes | 8 |
| test_frame, storage | 7 each |
| 23 modules are leaves (no users inside the app), e.g. app_clean, app_hints, app_history, app_place, app_results, audit_tests | 0 |

The module tree itself (for mapping test names to files): `main.rs` holds the top-level
mods plus inline `console`, `test_frame`, `scanner_tests`, `tests`, and `fake_http` via
`#[path]` into the revopoint crate; `app.rs` pulls in `app_orient.rs`→`orient_ops`,
`app_place.rs`→`place_ops`, `app_track_again.rs`→`track_again_ops`, `app_project.rs`→
`project_ops`, `app_tabs.rs`→`tab_ops`, `app_marker_maps.rs`→`marker_map_ops`,
`app_history.rs`→`history_ops`, `app_results.rs`→`results`, `app_hints.rs`→`hints`,
`app_scan_window.rs`→`scan_window`, `app_view.rs`→`view_ops`, `unread.rs`→`unread`, and
`mod audit { include!("audit_tests.rs") }` (which itself includes
`audit_texts_tests.rs`); `track_again_tests.rs` includes `combined_tests.rs` via
`#[path]`. A test named `a::b::c` lives in the file that declares module path `a::b`.

### Assumptions

- Per-test times were measured with `--test-threads=1` per program, up to 3 programs side
  by side on 4 CPUs (revopoint programs and the app bin alone because of the shared
  scanner lock). They are upper bounds for a solo run of the same test; CPU-heavy tests
  may be inflated by the neighbouring programs. Two tests (section 1) were re-measured
  solo and the raw file uses those values.
- The single-threaded sum (140 min) is not what a default `cargo test --release` wall
  clock costs: libtest runs tests of one program on multiple threads by default, and
  cargo runs programs sequentially. How far threads help is bounded by section 6 (real-time
  waits never shrink); no full default-threads run was timed in this step (assumed, not
  measured).
- Ignored tests (109) were listed but not timed; they never run by default.
- All measurements are Linux x86-64 release builds in the pool sandbox. Git Bash /
  Windows was not available here; the scripts are written to work there (bash + awk +
  `date` only, LF endings, CRLF-tolerant parsing, quoted paths) but that is untested.
- Compile probes (section 3) append a comment line instead of `touch` because of sccache
  (section 2); the measured cascade is the reverse-dependency closure of the probed crate
  under `--workspace` feature unification. Only the core and slam probes completed before
  the job's time limit stopped the run (01:00 UTC); align, mesh, pipeline, app-source and
  the leaf probe are not measured — section 3 gives the command to reproduce them. The
  core retry shared CPUs with 4 read-only classification subagents, so its 1570 s is an
  upper bound; the slam probe ran on free CPUs.
- The one FAILED test (section 1) is reported as found; step 1 changed no code, so it is
  still failing on this branch.


# Step 2 — the selective runner `tools/test/run.sh` (2026-12-26)

Step 1 (above) measured what the suite costs. This step built the runner that uses
those numbers, and proved that its `changed` mode misses nothing it should catch.

## What was built

- `tools/test/run.sh` (bash) + `tools/test/plan.py` (Python, stdlib only — the same
  Python `tools/eval` needs) + `tools/test/map_tests.py` + the map
  `tools/test/test-map-2026-12-25.txt` (one PROGRAM line per compiled test program,
  one TEST line per test with its measured seconds joined in).
- `run.sh changed [BASE] [--dry-run]`: touched files = `git diff BASE` (default: merge
  base with `origin/dev`) plus uncommitted and untracked files. It prints the choice
  and the expected minutes **before** anything runs. Rules: a touched library crate
  runs all of its tests plus a core group of every dependent crate; a touched app file
  runs the test modules that use it plus the app's core group; `Cargo.toml`,
  `Cargo.lock`, `build.rs`, `scancraft-core` or a file it does not know mean the full
  suite; only documents touched means nothing runs, and it says so.
- `run.sh full [--part K/N] [--check]`: everything `.github/workflows/windows.yml`
  runs. Parts are LPT-balanced by the measured times and together hold every test
  exactly once, so they can run on different machines; `--check` proves the map and
  the part assignment against a fresh `cargo test -- --list` of every program.
- `run.sh real`: the ignored tests on the published scans — a test is selected when
  its ignore reason or its own body names a published variable. It fetches the sets
  with `tools/testdata/fetch.sh` and sets the variables they need
  (`SCANCRAFT_ALIGN_DATA`, `SCANCRAFT_SCRAPER_DATA`, `SCANCRAFT_USB_DATA`;
  `testdata/README.md`). A test that skips itself because
  its data is missing counts as **NOT RUN**, never as passed, and NOT RUN makes the
  exit code 1 (the mistake of 2026-12-24 is pinned by self-tests against the repo's
  real skip messages).
- One summary line per group at the end (`GROUP <name>: passed p, failed f, not run n,
  Xs`), the `FAILED:` / `NOT RUN:` name lists, a TOTAL line, and a real exit code. A
  test program that does not compile, crashes or is killed counts as failed; output
  goes to a file, never through a pipe, so the exit code is the real one. `--dry-run`
  prints only the choice. Standing rules honoured: always `--release` and
  `--skip discovery`; scancraft-splat is built alone with `-j 1`, everything else with
  `-j ${SCANCRAFT_TEST_JOBS:-4}`; test programs run one at a time (the revopoint
  driver programs and the app share `/tmp/scancraft-scanner.lock`); `run.sh` re-lists
  every program it builds and widens the choice when the map has drifted.
- Self-tests: `python3 tools/test/test_plan.py` — 39 tests (map parsing, file
  classification, the selection rules, the core group, part balance, real-mode skip
  classification, the real-mode selection rule, the call pre-filter, drift), the
  same pattern as `tools/eval/test_compare.py`.
- Docs: `tools/test/README.md` (when `changed` is enough — while working, before
  pushing a task branch; when `full` is due — before a merge into `dev`, before a
  build for a user, after a merge with conflicts) and a 6-line rule in AGENTS.md
  "Working Rules".

## The core group, and why it was widened

First version: one fast smoke test per program plus one per top-level module (capped
at 12, 16 for the app). The 30-fault dry run (below) showed **4 misses** — A11, L2,
L14, L15b — all behaviour faults whose only catcher is a fast named test in a
dependent crate (the app's audit tests, 0.013–0.053 s) that the one-hop file-reference
closure cannot see. A15 looked chosen, but its named catch did not pin the path; its
real catcher (found by the campaign's fallback, note below) was outside the
pre-widening choice too, so the widening fixed five faults' catches, not four.

Widened **by rule, not by name**: the core group is now every test with a saved time
≤ 1 s, plus the fastest remaining test of each top-level module of lib/bin programs
and of each other program (≤ 10 s). Ignored tests and tests that failed when the map
was measured stay out. Cost: the app core group is 715 tests / ~109 s expected (27 s
wall, libtest runs in parallel); all crates together a few minutes. After the
widening, all 30 catches are chosen (evidence: `pre-widening-choices.txt` vs
`final-choices.txt` in the job's work folder).

Also fixed while proving: for an app file touch, the tests of the app files
referencing it were added **twice** (the crate-reference step and the app step
overlapped) — they now come from the app step only, pinned by
`test_app_referencing_tests_are_not_added_twice`.

## The 30-fault proof

30 faults injected one at a time — 12 in the app, 18 over 13 library crates; real
faults (a sign, a limit, a missing check, a wrong unit, an early return). For each:
the catch test was run **alone** and failed (rc 101), and `changed` chose it. 13 of
the 30 have no same-file catcher (6 app, 7 library) — those are the ones a choice can
miss. 6 faults (3 app, 3 library) also ran `changed` **for real**: exit code 1 every
time, wall time measured. Every fault was reverted by reverse text edit and `git diff`
was empty after each (the campaign aborts otherwise). Four first designs turned out
to be no-ops (constants a round-trip cancels, a dead path) and were replaced by
guaranteed-catch faults at new sites; the no-op rows are kept in the table for
honesty. Expected times are sums of the saved single-test times; wall times are lower
because libtest runs tests in parallel.

| fault | file | type | catch test | catch location | chosen pre-widening | chosen now | expected time | real run | caught |
|---|---|---|---|---|---|---|---|---|---|
| A1 | imports.rs | limit | `imports::tests::a_ply_file_becomes_a_fixed_pass_and_metres_are_noticed` | same file | yes | yes | 11.6 min |  | yes |
| A10 | scan_modes.rs | sign | `scan_modes::tests::full_field_presets_mirror_revo` | same file | yes | yes | 11.9 min |  | yes |
| A11 | app_scan_window.rs | sign | `app::tests::audit::near_and_far_show_the_fixed_range_of_the_laser_modes` | other module | no | yes | 11.5 min | exit 1, 432 s | yes |
| A12 | plane_cut.rs | sign | `plane_cut::tests::the_plane_moves_turns_and_flips` | same file | yes | yes | 11.6 min |  | yes |
| A13 | wall_field.rs | missing-check | `app::place_ops::tests::a_measured_wall_thickness_places_the_pass_again_and_is_saved_with_it` | other module | yes | yes | 17.4 min |  | yes |
| A15 | app_scan_window.rs | wrong-unit-order | `app::tests::audit::a_user_who_changes_nothing_scans_with_the_same_settings_as_before` | other module | no | yes | 11.5 min |  | yes |
| A16 | ui_dock.rs | wrong-value | `app::tests::audit::near_and_far_show_the_fixed_range_of_the_laser_modes` | other module | yes | yes | 11.9 min |  | yes |
| A17 | scan_modes.rs | wrong-value | — | — | — | — | — | no-op fault, replaced by A17b |
| A17b | app_scan_window.rs | wrong-value | `app::tests::audit::near_and_far_show_the_fixed_range_of_the_laser_modes` | other module | n/a | yes | 11.5 min |  | yes |
| A2 | logfile.rs | unit | `logfile::tests::a_log_line_carries_seconds_and_milliseconds` | same file | yes | yes | 4.1 min | exit 1, 268 s | yes |
| A3 | build_info.rs | missing-check | `build_info::tests::the_dirty_flag_comes_from_git_also_with_a_commit_override` | same file | yes | yes | 1.8 min | exit 1, 263 s | yes |
| A5 | distance_histogram.rs | wrong-value | `app::tests::camera_view_histogram_sits_beside_full_image` | other module | yes | yes | 12.6 min |  | yes |
| A8 | model.rs | limit | `model::tests::thousands_groups_digits` | same file | yes | yes | 34.1 min |  | yes |
| L1 | modes.rs | limit | `mode_texts::tests::distances_are_the_windows_the_driver_uses` | other module | yes | yes | 30.4 min |  | yes |
| L10 | lib.rs | missing-check | `tests::an_unavailable_mode_is_refused_and_the_declared_one_starts` | same file | yes | yes | 1 s | exit 1, 4 s | yes |
| L11 | lib.rs | unit | — | — | — | — | — | no-op fault, replaced by L11b |
| L11b | lib.rs | sign | `tests::hybrid_recovers_slanted_plane` | same file | n/a | yes | 3.0 min |  | yes |
| L12 | turntable.rs | limit | `turntable::tests::disc_fitted_radius_covers_the_disc_plus_margin` | same file | yes | yes | 21.3 min |  | yes |
| L13 | holes.rs | limit | `holes::tests::blending_removes_the_crease_at_a_jagged_rim` | same file | yes | yes | 7.4 min |  | yes |
| L14 | types.rs | wrong-value | `app::tests::audit::a_user_who_changes_nothing_scans_with_the_same_settings_as_before` | other crate | no | yes | 21.7 min |  | yes |
| L15 | colorize.rs | limit | — | — | — | — | — | no-op fault, replaced by L15c |
| L15b | mode_texts.rs | limit | `app::tests::audit::an_untouched_depth_window_follows_the_scan_mode_and_says_so` | other crate | no | yes | 17.3 min |  | yes |
| L15c | colorize.rs | limit | `colorize::tests::colours_visible_points_and_skips_hidden_ones` | same file | n/a | yes | 3.3 min |  | yes |
| L16 | crop.rs | missing-check | `crop::tests::test_roi_crop` | same file | yes | yes | 4.7 min |  | yes |
| L17 | fsutil.rs | unit | `fsutil::tests::calendar_and_paths` | same file | yes | yes | 15.1 min |  | yes |
| L1b | modes.rs | wrong-unit | `device::request_sequence_tests::a_normal_start_and_stop_sends_what_it_always_sent` | other module | yes | yes | 30.4 min |  | yes |
| L2 | lib.rs | limit | `app::tests::audit::near_and_far_show_the_fixed_range_of_the_laser_modes` | other crate | no | yes | 4.9 min | exit 1, 404 s | yes |
| L4 | voxel.rs | sign | `voxel::tests::a_tiny_voxel_size_leaves_the_cloud_as_it_is` | same file | yes | yes | 4.7 min |  | yes |
| L5 | depth.rs | sign | `depth::tests::window_covers_range` | same file | yes | yes | 3.0 min | exit 1, 375 s | yes |
| L6 | fsutil.rs | wrong-unit | `fsutil::tests::calendar_and_paths` | same file | yes | yes | 15.1 min |  | yes |
| L7 | kabsch.rs | sign | `kabsch::tests::test_kabsch_translation_and_rotation` | same file | yes | yes | 26.0 min |  | yes |
| L8 | frame.rs | sign | `depth::tests::window_covers_range` | other crate | yes | yes | full suite |  | yes |
| L9 | preprocess.rs | wrong-unit | — | — | — | — | — | no-op fault, replaced by L9b |
| L9b | lib.rs | limit | `app::tests::audit::near_and_far_show_the_fixed_range_of_the_laser_modes` | other crate | n/a | yes | 4.9 min |  | yes |

Real `changed` runs (fault still injected, `run.sh changed HEAD`):

| fault | exit code | wall time | what failed |
|---|---|---|---|
| A2 (app, logfile.rs) | 1 | 268 s | `logfile::tests::a_log_line_carries_seconds_and_milliseconds` |
| A3 (app, build_info.rs) | 1 | 263 s | `build_info::tests::the_dirty_flag_comes_from_git_also_with_a_commit_override` |
| A11 (app, app_scan_window.rs) | 1 | 433 s | `app::tests::audit::near_and_far_show_the_fixed_range_of_the_laser_modes` + 3 more |
| L2 (lib, scancraft-laser) | 1 | 404 s | `app::tests::audit::near_and_far_show_the_fixed_range_of_the_laser_modes` (cross-crate) |
| L10 (lib, driver-template) | 1 | 4 s | `tests::an_unavailable_mode_is_refused_and_the_declared_one_starts` |
| L5 (lib, scancraft-stereo) | 1 | 375 s | `depth::tests::window_covers_range` |

A15 note: the first named catch test did not pin that code path; the campaign's
fallback found the real catchers (three app audit tests), and the table names the one
that was re-run alone and failed (rc 101).

## The 10 new faults after the widening

Ten faults none of the 30 used, run after the rule was widened. Six first designs
were no-ops and were replaced (rows kept); the ten valid faults were all caught by a
named test run alone and all chosen by `changed`.

| fault | file | type | catch test | catch location | chosen pre-widening | chosen now | expected time | real run | caught |
|---|---|---|---|---|---|---|---|---|---|
| N1 | lib.rs | missing-check | — | — | — | — | — | no-op fault, replaced by N1b |
| N10 | depth_timing.rs | limit | `depth_timing::tests::a_keyframe_made_from_a_waiting_frame_is_reported_for_that_frame` | same file | n/a | yes | ? |  | yes |
| N1b | scanner_buttons.rs | missing-check | `scanner_buttons::tests::laser_exposure_and_level_steps_stay_in_their_range` | same file | n/a | yes | 11.5 min |  | yes |
| N2 | lib.rs | limit | — | — | — | — | — | no-op fault, replaced by N2b |
| N2b | modes.rs | wrong-unit | — | — | — | — | — | no-op fault, replaced by N2c |
| N2c | modes.rs | wrong-unit | `app::tests::audit::a_user_who_changes_nothing_scans_with_the_same_settings_as_before` | other crate | n/a | yes | 30.4 min |  | yes |
| N3 | depth.rs | unit | — | — | — | — | — | no-op fault, replaced by N3b |
| N3b | fsutil.rs | wrong-unit | `fsutil::tests::calendar_and_paths` | same file | n/a | yes | 15.1 min |  | yes |
| N4 | fsutil.rs | unit | — | — | — | — | — | no-op fault, replaced by N4b |
| N4b | depth.rs | limit | `depth::tests::window_covers_range` | same file | n/a | yes | 3.0 min |  | yes |
| N5 | kabsch.rs | limit | `kabsch::tests::three_and_coplanar_point_pairs_give_the_exact_rotation` | same file | n/a | yes | ? |  | yes |
| N6 | colorize.rs | limit | — | — | — | — | — | no-op fault, replaced by N6b |
| N6b | storage.rs | limit | `storage::tests::a_place_that_is_taken_is_named_and_a_free_one_proposed` | same file | n/a | yes | 14.6 min |  | yes |
| N7 | preprocess.rs | unit | — | — | — | — | — | no-op fault, replaced by N7b |
| N7b | distance_histogram.rs | limit | `distance_histogram::tests::distance_bands_follow_the_scanning_window` | same file | n/a | yes | 12.6 min |  | yes |
| N8 | library.rs | limit | `library::tests::a_stored_map_round_trips_and_lists` | same file | n/a | yes | ? |  | yes |
| X1 | mode_texts.rs | limit | `app::tests::audit::near_and_far_show_the_fixed_range_of_the_laser_modes` | other crate | n/a | yes | ? |  | yes |

## Compile time: time to the first test

A probe comment appended to one file, then `run.sh changed HEAD`; the timer stops when
the first test program reports its group line (so it includes building every program
the choice runs).
`changed` builds only the programs it runs — not the ~25-minute whole-workspace
cascade of step 1 section 3.

| change | chosen build | first test program (started, s) | first results (s) | probe reverted |
|---|---|---|---|---|
| app (apps/scancraft/src/logfile.rs) | 200 s in 1 program(s) | scancraft/scancraft (205 s) | 255 s | yes |
| scancraft-align (crates/scancraft-align/src/thin_wall.rs) | 436 s in 4 program(s) | scancraft-align/manual_place (441 s) | 659 s | yes |
| scancraft-slam (crates/scancraft-slam/src/kabsch.rs) | 557 s in 9 program(s) | scancraft-slam/scancraft_slam (563 s) | 572 s | yes |

Whole-workspace build for comparison: ~25 min cold (step 1, section 3). The chosen build is only the programs the choice runs; the first program starts when its build finishes, so `changed` shows a first result in about 4 min for an app file, 11 min for scancraft-align and 10 min for scancraft-slam instead of 25+ min for the whole workspace.

## Real-mode defects the live check caught, and the rule that fixes them

The first live `run.sh real --dry-run` spun at 100 % CPU for minutes without printing
anything, and once planning was fast enough to finish, the choice it printed was
wrong for the scraper tests. Three defects, all fixed in `tools/test/plan.py`:

- **The call search was O(bodies × functions).** `find_real_tests` searched every
  explored body with a regex per function name of the whole program; the app program
  has thousands of functions. Now a body's identifiers are extracted once and only
  those that are function names are confirmed with the call regex — an exact
  pre-filter (pinned by `test_called_functions_prefilter_is_exact`; old and new
  compared equal on the 64 programs whose old-algorithm run finished, the app
  program's old run being the pathology itself). Planning dropped from minutes to
  ~10 s.
- **Same-named helpers in different files lost variables.** The explored-set was
  keyed by function name, so when two files of one program define the same helper —
  the scraper tests' `real_data_scraper.rs` and the included
  `examples/revo_cases/mod.rs` both define `files()`, reading `SCANCRAFT_SCRAPER_DATA`
  and `SCANCRAFT_ALIGN_DATA` respectively — only the body that popped first was
  explored. The scraper tests were planned with `SCANCRAFT_ALIGN_DATA` only:
  `run.sh real` would not have fetched `revo-scraper-v1` or set
  `SCANCRAFT_SCRAPER_DATA`, and every scraper test would have skipped itself
  (NOT RUN) — exactly the variable the brief warns about.
- **Cross-file call resolution over-selects.** The obvious fix for the previous
  defect (explore every same-named body) selected 31 app tests that actually need
  models, GPUs or private recordings: generic names (`new`, `with`, `apply`) and
  dispatcher functions connect every test to every variable in the app crate. The
  shipped rule therefore does not resolve cross-file calls at all: **a test is on
  the published scans when its ignore reason or its own body names a published
  variable**, and it runs with those variables plus whatever a walk over the
  helpers of its own file finds (a superset is harmless — an extra variable set
  changes nothing; a missing one makes the test skip itself). Pinned by
  `test_a_helper_alone_does_not_select`,
  `test_other_files_same_named_helper_is_not_explored` and
  `test_cross_file_helper_is_not_walked`.

On the real map the new rule selects **exactly the 26 tests the old code selected**
(no added, no removed), with one correction: the five scraper tests now get
`SCANCRAFT_SCRAPER_DATA` — and `revo-scraper-v1` is fetched — instead of
`SCANCRAFT_ALIGN_DATA`. Tests whose only data use sits in another file's helpers
and whose reason names no variable stay unselected; on today's map that changes
nothing.

## `run.sh real`: the choice and the NOT-RUN classification, live

The dry run (`run.sh real --dry-run`, exit 0) prints before anything runs: the fetch sets (`revo-scraper-v1`, `revo-shell-v1`, `usb-pop4-v1`), the env lines (`SCANCRAFT_ALIGN_DATA=$dest/revo-shell-v1/list.txt`, `SCANCRAFT_SCRAPER_DATA=$dest/revo-scraper-v1/list.txt`, `SCANCRAFT_USB_DATA=$dest/usb-pop4-v1/`), 26 groups r1..r26 (one per ignored test on a published scan) each with the variable it needs, and the 84 ignored tests it deliberately does NOT select (they need a GPU, models or other data), each named.

The live NOT-RUN check ran one ignored test with its variable unset: `any_scan_can_be_the_reference` printed "SCANCRAFT_ALIGN_DATA is not set; skipping" and libtest reported `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 6 filtered out; finished in 0.00s` with exit code 0 — the false pass of 2026-12-24. `plan.py classify` read that output and returned `not_run / the test skipped itself (data missing)`, so `run.sh real` counts the test NOT RUN and exits 1, never passed.

## Verification summary

- `python3 tools/test/test_plan.py`: 39/39 pass.
- 30/30 faults caught by a named test run alone; 30/30 chosen by `changed`
  (4 were missed before the core group was widened, and A15's real catcher was
  outside it too — the reason for the widening).
- 6/6 real `changed` runs exited 1 with the catch test named in the FAILED list.
- 10/10 post-widening faults caught and chosen.
- `run.sh changed` end-to-end on a probe comment: RESULT ok, exit 0.
- real-mode NOT-RUN classification: self-tests + the live check above.
- real-mode selection after the fix: same 26 tests as before, scraper tests now
  planned with `SCANCRAFT_SCRAPER_DATA` (and `revo-scraper-v1` fetched), planning
  10.6 s instead of minutes.
- `full --check`: ran end to end on 2026-12-26 (Linux, this sandbox): 42 build steps, then all 65
programs listed fresh (`--list` + `--list --ignored`, 2449 tests); the map matched
every fresh list exactly (no EXTRA, MISSING or NOT LISTED line), the 4 parts cover
every test exactly once, balanced at 2104.4 s expected each (ratio 1.00),
`CHECK OK`, exit code 0. Log: full-check.log in the job's work folder.

## Assumptions

- Times come from the 2026-12-25 map (Linux, 4 CPUs, release). Expected minutes are
  sums of saved per-test times; measured wall times differ with machine load and
  libtest parallelism. A `?` in the tables means the test has no saved time in the
  map (it was added after the map was measured).
- The known Linux failure `align_all_holds_a_measured_thickness` (scancraft-align
  `tests/wall_thickness.rs`) is left alone: it is excluded from core groups (map-failed)
  but runs in the full suite and in scancraft-align's own whole-program runs.
- `run.sh` builds all chosen programs before running the first group, so
  time-to-first-test includes the whole chosen build; a lazy per-group build is a
  possible step-3 improvement.
- Fault-injection evidence (choice listings, campaign logs, per-fault JSON) lives in
  the job's work folder `/home/agent/job/work/`, not in the repo; the tables above are
  generated from it by `make_table.py`.
- Git Bash / Windows was not available in this sandbox; run.sh and plan.py are written
  for it (bash + awk + python3 stdlib, LF, CRLF-tolerant) but only Linux was tested.


# Step 3 — faster and fewer (2026-12-26, Linux sandbox, 6 CPUs)

## 1. The slowest tests, made faster without weakening them

**What changed.** `apps/scancraft/src/live_ai_truth.rs::orbit_scene()` ray-traced the same
40-frame simulator scene at every call site — six tests called it, one three times — and
`SimScene::new` pre-renders every frame, so the scene builds cost more than the runs
themselves (327.7 s of the module's saved time). The scene is read-only (frames, config and
motion are only read; the on-demand image cache sits behind a `Mutex`), so it is now built
once per test program behind a `OnceLock<Arc<SimScene>>` and shared (commit 2c83eda8). No
assert, input or limit changed.

**Measured** (`tools/test/time_tests.sh`, single-threaded, the same mode as the step 1
measurement; before = the 2026-12-25 map, after = re-timed on the changed tree):

| test | before (s) | after (s) |
|---|---|---|
| a_pass_that_switches_its_basis_replays_exactly_and_records_what_each_frame_used | 119.920 | 25.511 |
| a_pass_that_moved_onto_a_hand_turned_object_stays_on_it_when_the_scanner_moves_again | 47.340 | 19.161 |
| a_continued_pass_keeps_the_basis_its_model_was_made_on | 39.184 | 17.001 |
| a_pass_tracked_on_the_scene_replays_exactly_with_a_fresh_and_with_a_late_mask | 31.712 | 8.492 |
| the_lock_from_live_preview_is_placed_on_the_object_in_the_captures_own_first_frame | 23.623 | 8.960 |
| a_pass_tracked_on_the_object_replays_exactly_also_through_a_lost_mask | 22.756 | 5.213 |
| a_lock_without_a_mask_in_the_capture_is_recorded_as_it_was_clicked | 20.652 | 8.164 |
| replaying_all_frames_gives_a_frame_without_a_gate_the_basis_and_erosion_of_the_pass | 20.259 | 5.031 |
| the_truth_backend_answers_with_the_exact_silhouette_and_the_lag_delays_it | 2.296 | 1.057 |
| the_deepest_point_of_a_mask_is_inside_it_also_when_the_centre_is_not | 0.007 | 0.001 |
| **module sum (10 timed tests)** | **327.749** | **98.591** |

The whole module also passes with `--test-threads=4` in 30.0 s wall (98.6 s single-threaded,
13 passed / 0 failed in both modes), so the shared scene is safe under the suite's
parallelism, not only serially.

**Why the other slow-test candidates were not changed** (each analyzed; none weakened):
- scancraft-align owns 44 % of the suite time, but its time is *searches*, not scene builds
  (step 1 §4). One exact-duplicate search across two tests was found (a_gentle_bend's
  `there` == align_all_finds_one_thickness's first align_robust: same cloud, same config) —
  not shared: a cache key would have to identify cloud + config across tests, and a wrong
  key silently joins two tests' state, for ~1 min of saving. Documented, not done.
- The revopoint stop/sweep tests and the app's scanner sweeps are bounded by *intrinsic*
  timeouts (driver retry limits, the app's own retry timeouts) — those waits are the rule
  under test; shortening them would weaken the tests. `every_request_may_fail` already runs
  its 64 cases concurrently.
- pipeline `run_lost_stretch` already stops on a condition and waits condition-based for
  fusion (review L9); the rank-7 turntable test's 140/90 ms pacing is the POP 4 frame rate,
  i.e. the input itself.

**Fault proof — each changed test still fails when the rule it pins is switched off.**
Five faults were injected one at a time into the production code (never into the tests); the
app was rebuilt (~3 min each) and the whole live_ai_truth module run single-threaded; every
batch was reverted afterwards and `git status` showed only the intended change. Logs:
`fault-A.log`, `fault-C.log`, `fault-F2.log`, `fault-F3.log`, `fault-F4.log` in the job's
work folder.

| changed test | rule switched off (fault site) | failure (panic message, shortened) |
|---|---|---|
| a_pass_tracked_on_the_scene… | replay records the real gate decision (replay.rs: decision forced to `Hold`) | `scene-fresh: left (0,0) right (40,0)` |
| ″ | age erosion trims late masks (live_ai.rs: `age_erode_radius` → `0 * base * scale`) | `the late masks were trimmed` (the erode_px > 0 assert) |
| ″ | lost frames are track-only (live_ai.rs: `TrackOnly` → `Hold`) | `scene-late: PoseComparison max 0.121 mm > 0.05` |
| ″ | worker records the derived basis (worker.rs: `set_basis(basis)` → fixed `Object`) | `scene-fresh: PoseComparison max 2.58 mm` |
| a_pass_tracked_on_the_object… | replay records the real gate decision | `object-lost: left (0,0) right (29,0)` |
| ″ | lost frames are track-only | `object-lost: PoseComparison max 41.56 mm` |
| ″ | worker records the derived basis | `scene-lost: PoseComparison max 11.55 mm` |
| replaying_all_frames… | replay records the real gate decision | `PoseComparison max 49.82 mm` |
| ″ | lost frames are track-only | `PoseComparison max 0.121 mm` |
| ″ | worker records the derived basis | RunResult assert (gateless frames) |
| a_pass_that_switches_its_basis… | replay records the real gate decision | `auto-turntable: left (0,0) right (44,0)` |
| ″ | worker records the derived basis | `switch-to-object: PoseComparison max 2.07 mm` |
| a_continued_pass… | a continued pass keeps its model basis (project.rs: `basis.filter(…)` → `\|_\| false`) | `Reported: every masked frame stays on the object` (scene_frames 18, expected 0) — the **only** failing test in that run (9 passed, 1 failed) |
| ″ | age erosion | `Reported:` RunResult (pose_max 3.27 mm > 3.0) |
| ″ | worker records the derived basis | RunResult assert |

A sixth batch with three faults at once (fault-B.log) is kept as extra evidence but not used
for attribution.

## 2. `run.sh changed` no longer pays the app rebuild for a commit

**Problem, measured live.** `apps/scancraft/build.rs` watches `.git/HEAD` (plus the index and
the source folders) to embed the exact commit and dirty flag, so *any* commit re-ran it, the
embedded `SCANCRAFT_GIT_COMMIT` changed and cargo recompiled the app: the step 2
before-campaign paid `=== build scancraft rc=0 (182.1s) ===` for the docs-only commit
1470ded2 (before-part-1.log).

**Change** (commit 3e129d5f). `tools/test/run.sh` exports `SCANCRAFT_GIT_MARKER=test-run`.
In marker mode the build script asks git nothing, embeds the fixed name with `dirty=false`
and watches no git file — the decision lives in `build_info.rs::embed`, pinned by the new
test `a_test_run_embeds_its_marker_and_watches_no_git_file`. Only run.sh sets the variable;
a normal build and the installer build never see it. Switching between a marker build and a
normal build rebuilds the app once (the embedded value differs) — documented in
`tools/test/README.md`; a real source edit still recompiles through cargo's own
fingerprinting (measured: 210 s for a one-line comment).

**Proof that a normal build keeps the exact commit and dirty flag** (direct probes of the
compiled build script from the repo root, plus real builds):
- normal mode, clean tree @2c83eda8: emits `cargo:rustc-env=SCANCRAFT_GIT_COMMIT=2c83eda866e2718fb4532b76ff30c4a4efe13fd9`,
  `DIRTY=0`, and watches `.git/HEAD`, `.git/refs/heads/agent/j-20261225-035242-34a2`,
  `.git/index`, `apps`, `crates`, `Cargo.toml`, `Cargo.lock` (cargo records them as
  `../../.git/HEAD` etc. in `target/release/build/scancraft-*/output`).
- normal mode, one uncommitted comment in `apps/scancraft/src/logfile.rs`: same commit,
  `DIRTY=1`; reverted: `DIRTY=0` again.
- real normal build (`cargo build --release --locked -p scancraft`, no marker): rc=0, and
  `strings target/release/scancraft` contains the exact full HEAD hash.
- marker mode: `COMMIT=test-run`, `DIRTY=0`, and the only `rerun-if-changed` left is the
  program icon.
- installer build: `packaging/windows/build_release.ps1:79` runs plain
  `cargo build --release -p scancraft`; no `SCANCRAFT_GIT_*` variable is set anywhere in
  `packaging/` (the only match is a pre-existing warning text in `cross/dev_release.sh`).
  Inno Setup cannot run on this Linux sandbox, so the installer itself was not executed —
  the evidence is that it uses the same normal build path proven above.

**Proof that the marker removes the cost** (A/B on the tools-only commit bb61c8d6, app
sources untouched):
- with `SCANCRAFT_GIT_MARKER=test-run`: `cargo test --release --no-run --locked -p scancraft
  --bins --tests` after the commit moved HEAD → **1 s, Fresh**;
- without it, same commit, same command → **212 s** rebuild, embedding the exact new HEAD
  `bb61c8d661be0a3bb431792e4d20898a87cdf228` with `DIRTY=0`;
- inside the tool itself: both complete `run.sh full` runs built the app in **0.3–0.4 s**
  (`=== build scancraft rc=0 (0.3s) ===`) where the before-campaign paid 182.1 s; the marker
  echo line appears in every run log.

## 3. Redundant tests: none removed

No test was removed. The brief allows a removal only with a proof (switch off each rule the
test checks; another named test must fail every time), and keeps every test written for a
user- or review-found fault. All eight candidate groups from step 1 §7 were read in code and
checked against their origin commits; none met the bar:

| candidate pair | what each side pins | origin | verdict |
|---|---|---|---|
| usb single-quote round-trip (usb/mod.rs vs usb/control.rs) | CGI-escaping through the link layer vs through the control transport | **both** introduced by 471878da "Fix USB control-transport review findings" | review-fault tests — always stay |
| usb long-query (…script_that_removes_itself vs …script_in_pieces) | control transport's self-removing helper script vs the link layer's chunked pieces | 039589a0 (phase 3) vs b0ed1aac (transport split) | different layers/rules — stay |
| usb no-answer timeout (both files) | `ctl.cgi_once("cam_type=unknown")` (control transport) vs `ctl.cgi("cam_type=unknown&query")` (link layer) | b0ed1aac | different methods/layers — stay |
| mock_turntable lost-stretch pair | fixed scanner (exact dead reckoning, flute-basin seeding) vs moving scanner | the moving-scanner test's comment says "Review M4 (run 2)" | review-fault test — stays; different inputs anyway |
| tracking_gates color pair | `check_sparse_distant_relocation_after_lost_frames` (lost-streak sweep) vs `check_…_refused_and_genuine_relock_accepted` (tentative relock reports Lost, no keyframe, nothing fused, second frame confirms, pose limits) | — | different helpers and rules — stay |
| tracking_gates feature pair | same two helpers with TrackingMode::Feature (sweep 12 and 60) | — | different helpers/rules; per-mode gates — stay |
| app audit bundle vs folder | saving over an existing folder vs over a `.scancraftz` bundle (different code paths) | audit_tests.rs originates from review-fix commits (efdfc134, b4a3db41) | review-fault tests — stay |
| ui_viewport vs pipeline laser_pose_led | the app's UI message ("asks for the lines") vs the pipeline's pose wait | different crates | different rules — stay |

## 4. Full suite before and after

| | before (4 parts, unmodified tree @1470ded2) | after (1 complete run, final code) |
|---|---|---|
| tests in map | 2449 (110 ignored) | 2450 (110 ignored; +1 new marker test) |
| passed / failed / not run | 2338 / 1 (known) / 0 | 2335 / 1 (known) / 0 |
| wall with `RUST_TEST_THREADS=4` | 1085 + 753 + 689 + 660 = **3187 s** (sum of four part invocations) | **2683.1 s** since start (one invocation) |
| app bin program | 877 passed over four part-runs, 548.8 s summed | 876 passed, one whole-program run, **379.4 s** |
| app build inside the run | 182.1 s (part 1, docs-only commit) | 0.4 s |
| expected per part (`--part K/4`) | 2104.4 s each | 2047.1 s each (ratio 1.00) |

The passed counts differ by exactly the bookkeeping of the discovery-named tests plus the
new test: the before part-runs executed the four discovery-named tests (selected mode passes
names via `--exact`, which libtest exempts from `--skip` — proven live), the after
whole-program run does not execute them (no names passed, `--skip discovery` filters them;
they are also no longer *expected*, see section 5), and the new marker test ran. 2338 + 1
new − 4 discovery = 2335.

Caveat on comparability: the before total is a sum of four part invocations (each re-pays
program startup, build checks and — in part 1 — the app rebuild), the after total is one
invocation; the like-for-like numbers are the module measurement of section 1 (327.7 → 98.6 s
single-threaded) and the app program (548.8 s over four part-runs → 379.4 s in one run).
Measured after part walls (`full --part K/4` ×4, ~50 min) were not taken — the remaining
budget went to the complete run on the final code, the runner fix it exposed (section 5) and
`full --check`; the expected per-part times from the re-balanced map stand in until someone
measures them.

**Saved times and balance updated** (commit bb61c8d6): `test-times-2026-12-25.txt` re-timed
for the ten live_ai_truth tests, the two build_info tests and the new marker test; the map
regenerated with `map_tests.py` from warm per-package build logs — 65 programs, **2450
tests**, and the diff against the old map is exactly those lines plus the header date (the
four discovery tests stay `unknown`, as before). `python3 tools/test/test_plan.py`: 39/39
OK. **`run.sh full --check` on the regenerated map: CHECK OK, exit 0** — 65 programs, 2450
fresh tests, the map matched every fresh listing, the 4 parts cover every test exactly once
(613/613/612/612), balanced at **2047.1 s expected each, ratio 1.00** (was 2104.4 s) — the
229 s module saving shows up exactly in the balance (after-check.log).

## 5. `run.sh full` once completely, `run.sh changed` on a small app change, and the defects the complete run exposed

**Complete run on the final code** (`RUST_TEST_THREADS=4 bash tools/test/run.sh full`):
**TOTAL passed 2335, failed 1, not run 0, 2683.1 s since start, exit 1** — the exit is
solely the known Linux failure `align_all_holds_a_measured_thickness`
(`scancraft-align/wall_thickness`: 14 passed, 1 failed); no drift warning in any of the 65
programs (after-full2.log). The first complete run (same tree, runner before the fix below)
had shown **not run 4** and mislabeled names — that is what the fix removed.

**`run.sh changed HEAD` on a small app change** (a one-line comment appended to
`apps/scancraft/src/logfile.rs`, reverted immediately after): decision *selective* — script
self-tests (tools/test changed) + the app modules using the file (20 tests) + the app core
group (717 tests); app build 210 s (a real source edit recompiles through cargo's own
fingerprinting, marker or not); **exit 0, wall 293 s, TOTAL passed 738, failed 0, not run 0,
RESULT: ok** (changed-run.log).

**Defects the first complete run exposed, fixed in commits 7f20de40 + c13c735b** (part runs
never hit either):
1. Whole-program runs expected every listed non-ignored test while the run command passes no
   names, so `--skip discovery` really filtered the four discovery-named tests
   workspace-wide: they could never report, every complete run counted them NOT RUN and
   exited 1 even with zero real failures. The expected set now mirrors the skip filter
   **in whole-program runs only** — proven exact against the real binary (`--list` vs
   `--list --skip discovery` differ by exactly the names containing "discovery"). Selected
   runs are deliberately left untouched: they pass names via `--exact`, which libtest exempts
   from `--skip` (proven live: `--skip discovery --exact <discovery-test>` runs it, 2 passed
   for the app's two), so those tests still run when chosen, exactly as before.
2. The result table wrote an empty failed-names field and the summary reads it with IFS=tab,
   which collapses consecutive tabs, so NOT RUN names shifted one column left and printed
   under `FAILED:`; `record()` now writes `-` for an empty name list and the summary skips
   it (proven by reading synthetic lines back with the old and the new code).

A test that genuinely never reports still counts NOT RUN and fails the run. Verification:
logic proofs for both, the mirror proof against the real binary, the changed run above
(exit 0, not run 0), the complete re-run (not run 0 in every group, exit 1 solely from the
known failure), and `full --check` (CHECK OK).

## What would help most next, but was not done

- Measured after part walls (`full --part K/4` ×4, ~50 min): the budget went to the complete
  run on the final code, the runner fix it exposed and `full --check`; the re-balanced
  expected part times (2047.1 s each) stand in until someone measures them.
- A lazy per-group build in run.sh (noted in step 2's assumptions): build each chosen program
  when its group runs, not all of them up front — time-to-first-test would drop for small
  changes.
- Re-time the whole suite single-threaded on a quiet machine (~2.4 h) to refresh all saved
  times, not only the changed ones.
- Share the one exact-duplicate align search if a safe cache key (cloud identity + config)
  is designed — ~1 min per full run.
- `map_tests.py` and `time_tests.sh` build the app too; they could set `SCANCRAFT_GIT_MARKER`
  themselves so a manual re-time never pays the commit rebuild either.
- A Windows/Git Bash run of run.sh (only Linux was available in this sandbox), and an actual
  Inno Setup installer build to confirm the embedded commit end to end.
- The four discovery-named tests have no saved times (`unknown`) and never run in
  whole-program runs; giving them times (they are fast simulator tests) would let part
  assignment balance them instead of leaving them to selected runs only.
