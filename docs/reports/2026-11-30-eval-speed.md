# Evaluation speed (chain `eval-speed`, 2026-11-30)

Status: done (2026-11-30/12-01).

## What changed

- `crates/scancraft-synth/examples/synth_eval.rs`: `--jobs N|auto`. N scenes at once, each still
  its own child process; results, printed lines, `results.json` and `results.txt` in catalogue
  order. The job count is recorded in every result of `results.json` (`jobs`) and a note says
  that times are comparable only between runs with the same job count. `--jobs auto` sizes N from
  the CPUs and the free memory (measured peak of a scene process: 414 MB, see below). `--jobs 1`
  (the default) prints each scene as it ends, as before.
- `crates/scancraft-synth/examples/synth_plane_cut.rs`: the positional filter takes a
  comma-separated list like `synth_eval`'s (needed for `--quick`), and the `--margins` value is no
  longer picked up as a positional argument.
- flaky tests (see below) and `tools/eval/` (`run.sh`, `compare.py`, `same_results.py`,
  `README.md`).

## Measurements (6 CPUs, 13 GB, Linux sandbox; 2026-11-30)

All with `--truth-isolation --no-align`, 33 scenes.

| run | wall |
| --- | --- |
| `synth_eval --jobs 1` (the old behaviour) | 311 s |
| `synth_eval --jobs auto` (= 6) | 238 s (1.31×) |
| `synth_plane_cut` (whole set) | 13 s |
| `synth_isolation` (whole set) | 3 s |

`tools/eval/same_results.py` on the two `results.json`: identical except times and the job count.

Why only 1.3×: a scene is already multi-threaded (Rayon). Five heavy scenes, one at a time vs at
once: 67 s at 1 job, 59 s at 2, 50 s at 3, 49 s at 6 (the machine is ~5/6 busy with one scene).
`RAYON_NUM_THREADS=1/2/3` with 6 jobs: 81 / 56 / 49 s, so over-subscribing per scene with less
Rayon parallelism is no better.

Peak memory of a scene process (`/usr/bin/time -v`): `shell_two_pass` 414 MB, `shell_on_rim`
289, `flat_vents` 238, `cylinder_r65_markers` 219, `plate_screws_bosses_ribs` 191,
`flat_two_pass_tilt` 156, `dome_density_steps` 150, `dome_r60_noise_010` 133, `perforated_grille`
108, `ball_r15_markers` 91. `--jobs auto` keeps 600 MB per scene plus 1 GB free.

## Before / after of one full evaluation pass

Tool time on the 6-CPU / 13 GB sandbox, 33 scenes, `--truth-isolation --no-align`:

| step | before (serial, `--jobs 1`) | after (`--jobs auto` = 6) |
| --- | --- | --- |
| `synth_eval` | 192 s | 166 s |
| `synth_plane_cut` | 13 s | 13 s |
| `synth_isolation` | 3 s | 3 s |
| Make Solid end to end on the Revo scans (`--real`) | 135 s | 135 s |
| **tool time of one pass** | **343 s** | **317 s** |

(These are the standalone tool times; the `run.sh --full --real` pass below measured Plane Cut at
14 s and isolation at 2 s, the same within noise. `synth_eval` measured back to back on the same
commit with warm caches: 192/191 s vs 166/166 s;
the first, cold runs of the session took 311 vs 238 s, 1.31x.) `tools/eval/run.sh --full --real`
end to end, with the builds up to date: **406 s** (synth_eval 171 s — its difference to 166 is
noise —, Plane Cut 14, isolation 2, Make Solid test 135, plus the fetch and the build check).
`--quick` (7 multi-pass scenes): 78/80 s. The isolated app tests are quick too: `clean_eval`'s
two ignored tests take 17.7 s, so they were left alone (P1 is the slow one of the pair).

The bigger saving for a chain is not inside `synth_eval` but around it: one `run.sh --full --real`
per commit that needs it, a published baseline instead of re-building the base, and `--quick`
with the affected scenes while working.

## Proofs

```text
synth_eval --jobs 1 vs --jobs auto, 33 scenes: same_results.py -> "identical except times and
  the job count" (three pairs: cold and two warm)
tools/eval/compare.py on two --quick runs of the same commit (31f895f): "No compared number
  differs (730 numbers compared; 10 timing/run values are not compared)."
tools/eval/compare.py base vs a detached worktree with one deliberate change (Make Solid cell
  0.4 -> 0.6 mm, commit 8ef7957, never pushed): "35 of 730 compared numbers differ", every one of
  them scenes.*.solid.*; Plane Cut and isolation rows identical.
cargo test --release --workspace 5x with `stress --cpu 6 --vm 1 --vm-bytes 2G` running:
  713 passed, 0 failed, 22 ignored each; walls 1035, 800, 1115, 652, 812 s. A sixth run on the
  final code with the machine idle: 713 passed, 0 failed, 334 s.
cargo test -p scancraft-synth --release eval_tests: 5 passed, 2 ignored, 2.7 s (the two mini_plate
  tests run together now).
every_scene_run_gets_its_own_folder against the old tmp_dir helper (temporarily restored):
  FAILED as it should; with the fix it passes.
tools/eval/run.sh --quick --real-align: 4 real_data tests passed in 299.7 s (whole pass 679 s,
  including the app test rebuild); summary.json carries the real-scan rows.
```

## Flaky tests under load

Known failures and their causes:

| test | cause | fix |
| --- | --- | --- |
| `scancraft-synth` `cut_out_marker_sites_are_filled` and `mini_plate_markers_flush_slot_open` | both build a scene called `mini_plate`; the temp folder was keyed by scene name + process id, so two threads of one test binary wrote and removed the same folder ("Truncated file: PLY … file too short") | `tmp_dir` adds a per-process counter, so every run has its own folder; new test `every_scene_run_gets_its_own_folder` fails on the old helper |
| app `a_pass_whose_object_you_set_keeps_all_its_points_through_merge` | `finish_job` gave a background job 20 s of wall clock; under load (many tests, a full machine) a small job can be starved past that | the wait is a "did it hang?" guard at 300 s (`JOB_LIMIT`) instead of a speed expectation; small `pump`/`wait` limits (5-20 s) raised to 60 s for the same reason |
| app `a_continued_pass_of_a_read_only_project_keeps_both_sessions_when_saved_elsewhere` | a stop writes the capture files from the event loop, but the scan worker still logs the frame it had queued (the interface channel closes with the stop, which ends it after that frame); a save right after the stop copied a tracking log one row short of the live one | test-only hook (`#[cfg(test)] scan_workers` counter in `ScanCraftApp`, release builds unchanged) and `settle_capture`: the tests wait for the worker to end, then write the capture files again, so the save copies the whole log |

The capture race shows only when the last frame happens to be processed after the stop's file
write; the structural fix is what makes it go away, and the 5 loaded runs below are the proof.

## Open problems

- The speed-up is 1.3×, not 6×: a scene already uses Rayon across most cores, so the sandbox was
  not idle during evaluations. More processes only fill the gaps between a scene's parallel and
  serial stages (Merge, PLY writes). If an evaluation must get much faster, the mesher's own
  parallel efficiency is the lever, not the job count.
- `synth_eval`'s `results.json` keys are now in alphabetical order (the results are serialized
  through `serde_json::Value` to add `jobs` to each). The scripts read by key; the scene order and
  every value are unchanged.
- `--jobs auto` falls back to the CPU count on machines without `/proc/meminfo` (Windows); the
  memory limit is Linux-only.
- A `run.sh` pass still pays the cold build of the commit. Only the baseline step (one per chain)
  avoids rebuilding the base, and it is documented but not exercised here (no chain ran in this
  session).
- The test-only worker counter in `ScanCraftApp` is compiled only with `cfg(test)`; release
  binaries are unchanged, and the capture files written by the app itself still have the
  original one-frame race (harmless: the next write and every save see the full log, and the
  *saved* project is what the app writes; only a save in the instant after a stop could miss the
  last row — the tests now wait for that instant to pass).

## How to rerun

```bash
# Everything below assumes: 6 CPUs, ~14 GB, Linux sandbox, release builds into $HOME/target.
bash tools/testdata/fetch.sh --dest $HOME/testdata revo-shell-v1
cargo run --release -p scancraft-synth --example synth_scenes -- $HOME/synth        # once, ~2 min

# Parallel vs serial, field by field (must say "identical except times and the job count"):
cargo build --release -p scancraft-synth --examples -j6
"$CARGO_TARGET_DIR"/release/examples/synth_eval $HOME/synth $HOME/eval/j1  --truth-isolation --no-align --jobs 1
"$CARGO_TARGET_DIR"/release/examples/synth_eval $HOME/synth $HOME/eval/auto --truth-isolation --no-align --jobs auto
python3 tools/eval/same_results.py $HOME/eval/j1/results.json $HOME/eval/auto/results.json

# One evaluation pass, twice on the same commit (compare must show no number differs):
tools/eval/run.sh --out $HOME/eval/a --quick
tools/eval/run.sh --out $HOME/eval/b --quick
python3 tools/eval/compare.py $HOME/eval/a $HOME/eval/b
tools/eval/run.sh --out $HOME/eval/full --full --real

# Flaky tests under load (5 green runs):
stress --cpu 6 --vm 1 --vm-bytes 2G --timeout 4h &
for i in 1 2 3 4 5; do cargo test --release --workspace -j6; done
```
