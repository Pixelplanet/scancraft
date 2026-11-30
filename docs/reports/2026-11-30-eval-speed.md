# Evaluation speed (chain `eval-speed`, 2026-11-30)

Status: in progress (first draft; numbers are filled in as they are measured).

## What changed

- `crates/scancraft-synth/examples/synth_eval.rs`: `--jobs N|auto`. N scenes at once, each still
  its own child process; results, printed lines, `results.json` and `results.txt` in catalogue
  order; the job count is recorded per result in `results.json` (`jobs`) and a note says that
  times are only comparable between runs with the same job count. `--jobs auto` sizes N from the
  CPUs and the free memory (a scene's process peaks at about MEASURE MB).
- (pending) other per-scene tools, flaky tests, `tools/eval/run.sh`, `tools/eval/compare.py`,
  `tools/eval/README.md`.

## Before / after

(pending)

## Open problems

(pending)

## How to rerun

(pending)
