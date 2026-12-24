# Evaluation runs (`tools/eval`)

One evaluation pass of a commit, written as numbers that another run can be compared with:
[`run.sh`](run.sh) runs the synthetic scenes and (with `--real`) the Revo scans, and
[`compare.py`](compare.py) prints what differs between two passes. Made for the agent pool, where
a build job otherwise rebuilds and re-evaluates the same base commit several times.

Everything is outside the repository: point `--out` at a folder on a drive with room (`$HOME/...`
in a sandbox). The scenes (`$SCANCRAFT_SYNTH_DATA`, default `$HOME/synth`, about 360 MB) and the
Revo scans (`tools/testdata/fetch.sh`, 46.5 MB) are fetched/generated once per machine.

For tracking (poses, lost frames, background in the cloud) there is a benchmark of its own:
[`track.sh`](track.sh), guide in [`TRACKING.md`](TRACKING.md).

## A pass

```bash
tools/eval/run.sh --out "$HOME/eval/mine" --full --real        # about 4-6 min, see the timings below
tools/eval/compare.py "$HOME/eval/base" "$HOME/eval/mine"      # a markdown table of what differs
```

`run.sh` must run inside the worktree of the commit to measure: it uses that worktree's code and
records its commit. Options:

| Option | |
| --- | --- |
| `--out DIR` | where the pass writes (required) |
| `--full` | every synthetic scene (default) |
| `--quick` | the multi-pass scenes plus `--scenes` (for iterating while working); fails if the scene index lists none and no `--scenes` is given |
| `--real` | also Make Solid end to end on the published Revo scans |
| `--real-align` | also the four `scancraft-align` `real_data` tests and the trimmed-rim `real_data_trim` test (implies `--real`) |
| `--jobs N\|auto` | scenes evaluated at once (default `auto`); `1` for comparable timings |
| `--scenes LIST` | comma-separated parts of scene names (as `synth_eval`'s positional filter) |

What it runs, all in release builds into `$CARGO_TARGET_DIR` (default `$HOME/target`; it builds
only the synth examples and, with `--real`, the app test binary):

1. `synth_eval --truth-isolation --no-align` — the scenes through the app's pipeline (Merge,
   Reconstruct, Make Solid), measured against the truth;
2. `synth_plane_cut` — Plane Cut and isolation on the passes as imported;
3. `synth_isolation` — the automatic object isolation on part-only and raw passes;
4. `synth_align_consistency` — Align All on the `align_` scenes (the refusal paths) plus the
   align crate's built-in rim pair (the seeded reverse-ICP confirmation), whatever the filter;
5. with `--real`: the app's `make_solid_of_the_revo_scans_end_to_end` on `revo-shell-v1`;
6. with `--real-align`: the four `real_data` tests (`crates/scancraft-align/tests/real_data.rs`)
   and the trimmed-rim `real_data_trim` test (case 3c, the S3 <-> S1 edge; since 2026-12-06 confirmed by both unseeded directions).

A scene folder made before the catalogue grew is topped up first: `synth_scenes --list` names
every scene and each one missing from `$SCANCRAFT_SYNTH_DATA` is generated, so a stale folder
cannot silently drop the new scenes from a run.

Outputs in `DIR`:

| File | |
| --- | --- |
| `commit.txt` | commit, branch, dirty flag, UTC time, mode, job count, wall seconds per tool |
| `summary.json` | the compact numbers `compare.py` reads (per scene and real-scan metric) |
| `synth_eval.txt`, `plane_cut.txt`, `isolation.txt`, `align_consistency.txt`, `real_solid.txt`, `real_align.txt` | each tool's own text output |
| `synth_eval/`, `plane_cut/`, `isolation/`, `align_consistency/`, `real/` | the tools' full outputs (`results.json`, meshes, reports) |
| `build.txt`, `fetch.txt` | build and test-data fetch logs |

`summary.json` holds, per synthetic scene: topology (components, genus, watertight, boundary
loops), probes passed, the failed features by id, and the mesh errors; Plane Cut: per pass the
kept part / table points, the choice, the fit, the tool's verdict count and every margin the
tool ran (`margins.<0.3|0.5|1>.part_kept/table_kept/clutter_pieces/...`); isolation: the
per-pass kept share and "unsure" flags, and the lowest part-only share over the scenes that
show the whole part (`align_*` scenes clip a pass on purpose and are left out of that number);
align consistency: per scene and pair the direction check (state, verdict, consistency kind,
unseeded agreement, seeded reverse check, rival), per pass whether it was placed and its pose
error, and the tool's tagged-verdict counts; real scans: genus, components, self-intersections
and folded edges before/after the repair, wall median, `scan_shifts`, `scan_corrections`,
`scan_pairs` (the last two when the commit reports them), the alignment placements and the
reopens.

## Comparing

```bash
tools/eval/compare.py A B [C]          # A/B/C: run folders or summary.json files
```

A markdown table of every number that differs, per scene and metric; one line says how many
numbers were compared. Timings are left out (`*.seconds`, `*_seconds`, `*_s`, `*_mb`): they
differ between runs of the same code. Exit code 0 when nothing but timings differs, 1 when
something does — usable in a check. A third run adds a column (C is the run under judgement).

Two runs of the same commit must compare clean; if they do not, the evaluation is not
deterministic enough to judge a change by, and that is worth a look before anything else.

Two options for judging a change (they can be combined):

- `--worse` lists only what got worse, by a direction per metric (tolerance 0.005 mm for lengths,
  0.001 for shares, 1 % for areas, none for counts such as failed features, probes, components,
  genus or boundary loops). A number whose direction is not known counts as worse when it differs.
  The relief, stray and hole scenes are named even when they are clean. Exit code 1 if anything is
  listed.
- `--common` compares only what both runs have (scenes or numbers one of them lacks are ignored, and
  so are the totals over all scenes, which a new scene changes). Use it when a commit adds scenes
  or numbers. A mesh that one run tried and did not get is listed as "not built" all the same.

`python3 tools/eval/test_compare.py` tests both.

The raw tool outputs compare the same way, field by field, ignoring times and the job count:
`python tools/eval/same_results.py A/synth_eval/results.json B/synth_eval/results.json` (this is
what proves `--jobs 1` and `--jobs auto` measure the same things).

## Timings

`--jobs N` runs N scenes at once (each still its own process). The times in the results
(`solid.seconds`, `peak_mb`, `seconds` in `commit.txt`) are only comparable between runs with the
same job count: use `--jobs 1` when the question is speed. For correctness numbers any job count
is fine, and `--jobs auto` (the default) is what a chain should use.

`--jobs auto` sizes N from the CPUs and the free memory: a scene's process peaks at
up to 670 MB (the heaviest is `own_laser_shell` at 592-672 MB, then `shell_two_pass` at 414 MB); 800 MB
per scene and 1 GB besides are kept free, so a 6-CPU / 14 GB sandbox runs 6 scenes at once and a
6-CPU / 4 GB one 3. On a machine without `/proc/meminfo` (Windows) the count is the CPU count.

The gains are modest because a scene is itself multi-threaded (Rayon): on the 6-CPU / 13 GB
sandbox of 2026-11-30 the 33 scenes took 192 s with `--jobs 1` and 166 s with `--jobs auto` with
warm caches (311 s vs 238 s cold, 1.3×), and five heavy scenes 67 s / 59 s / 50 s / 49 s at
1 / 2 / 3 / 6 jobs — the machine is already about 5/6 busy with one scene.
`RAYON_NUM_THREADS` below the scene count does not help (1 thread each at 6 jobs: 81 s).
`synth_plane_cut` (14 s) and `synth_isolation` (2 s) for the whole set are too short to be worth
more processes.

## A baseline once per chain

The base commit is evaluated once and its summary is published, so build and reviewer steps do
not rebuild it themselves (a reviewer still re-measures the *build*).

```bash
# 1. On a worktree of the base commit (read-only is fine):
git worktree add ../eval-base <base-commit>
( cd ../eval-base && tools/eval/run.sh --out "$HOME/eval/base-<sha>" --full --real --jobs auto )

# 2. Publish only the summary and the small text outputs on a branch of its own (5 MB / 20 MB
#    commit guard: this is a few hundred KB):
git checkout -b eval-baseline/<chain>
mkdir -p eval-baseline
cp "$HOME/eval/base-<sha>"/{commit.txt,summary.json,synth_eval.txt,plane_cut.txt,isolation.txt,real_solid.txt,real_align.txt} eval-baseline/ 2>/dev/null
git add eval-baseline && git commit -m "eval baseline <base-commit>" && git push -u origin eval-baseline/<chain>

# 3. In the build/review step, read it instead of re-running the base:
git fetch origin eval-baseline/<chain>
git show FETCH_HEAD:eval-baseline/summary.json > "$HOME/eval/base.json"
tools/eval/compare.py "$HOME/eval/base.json" "$HOME/eval/build/summary.json"
```

One branch per chain, so `eval-baseline/summary.json` is that chain's baseline; `commit.txt` beside
it names the commit the numbers came from. A baseline is not replaced: a new chain (or a base that
moved) gets a new branch.

**Make Solid's tunnel surgery and baselines.** The synthetic evaluation follows the app's default:
no tunnel surgery ("Close tunnels" is off, because it can close real holes scanned from one side).
`SCANCRAFT_SOLID_SURGERY=1` turns it on to measure the surgery itself (e.g. `cut_join_shell` solid
p99 0.40 -> 1.61 mm, fewer handles). Only commits from `e803f6c` (2026-12-03) up to the change back
to off, all on the never-released integration branch `agent/integ-1203c`, ran it by default; a
baseline made there needs `SCANCRAFT_SOLID_SURGERY=1` on the tip to compare like with like.
`commit.txt` does not record the setting.

## The lean way to iterate

1. While working, `--quick` with only the scenes the change touches:
   `tools/eval/run.sh --out "$HOME/eval/iter" --quick --scenes <scene,...>` (a couple of
   minutes), compared with `tools/eval/compare.py <baseline> "$HOME/eval/iter"`.
2. Once, at the end: `--full --real`, compared with the baseline. Regressions on the real scans
   count more than synthetic ones; look at those rows first.
3. Then one `cargo test --release --workspace`; after a failure, run only the failed tests
   (`cargo test --release -p <crate> <test name> -- --exact`) until they pass, and only then the
   workspace again.
4. Report the numbers with the commit they were measured on (`commit.txt` in each run folder).
