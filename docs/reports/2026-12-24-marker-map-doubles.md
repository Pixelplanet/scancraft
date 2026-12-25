# Marker map capture: no sticker twice, fewer lost frames (2026-12-24)

Branch `agent/j-20261224-083524-e6e9` (merge base `origin/dev` 46057e88, which the branch
contains). All numbers measured with `crates/scancraft-pipeline/examples/marker_map_capture.rs`
(`cargo run --release -p scancraft-pipeline --example marker_map_capture`), on the simulator's
handheld orbit scene of `docs/reports/2026-12-09-global-marker-workflow.md` §3, 16 stickers.
"dev" = unchanged code (`origin/dev` 46057e88 in a second worktree) beside "branch" = this
branch, same command, the two sides run concurrently (ms/frame is inflated on both sides;
lost, entries, missing and worst are deterministic). **The example does not compile on dev
unchanged** (`RefineReport::joined` and `MarkerTrackerConfig::repair_map` do not exist there;
3 compile errors). The dev worktree carries the example plus exactly this edit, named here as
the review asked: `report.joined` replaced by `0` in the eprintln and in the `Row`
construction, and the `cfg.repair_map = true;` line in `diag()` removed (`--diag` is not used
for the tables). An earlier version of this report said the dev worktree had "only the example
added" — that was wrong; every dev number in the tables below is re-measured with the edit
named here (review step 5).

## What was wrong

1. **Doubles** (report 2026-12-09 §4.3): when the capture moves fast the growing map drifts and
   one sticker can be entered twice, some millimetres apart. `refine_map` then refines both.
2. **Lost frames** (report §4.2): about half the frames of a capture are lost because a sticker
   entered off its place keeps every nearby fit a prior until the refinement at the end.
3. **Rename** (open-issues §4.10): the marker map library had no way to rename a stored map.

## What changed

| Commit | Change |
|---|---|
| `3b8835c` | Measurement example `marker_map_capture.rs` (3 speeds x seeds 1-4, later orbit mode and `--diag`); baseline numbers committed with it. |
| `a11a52d` | `global.rs::join_doubles`: before `refine_map`, candidate pairs (up to 12 mm apart, diameters within 1.5x, never seen together in one frame, nearest first) are tried one at a time — a copy with the pair joined is refined, and the join is kept only when the observation RMS stays at the noise level. Real neighbours tied to common markers make the RMS jump; a drifted double does not. At most 20 trials, each on the frames that see one of the two entries or their neighbours. The kept entry of a group is the one with most observations; every member points at it. 8 tests, each verified to fail with the rule off. |
| `f9bf8e4` | `--diag` in the example: one line per lost frame (markers found, triangulated, inliers, RMS, result kind, map size) from `MarkerTracker::report()`, then a reason -> count table. |
| `1c7b1b7` | `tracker.rs::repair_contradicted` (phase 1 / map capture only): when a fit's RMS is above the fixed limit (0.6 mm), the tracker refits on the best n-k pairs (k = 1..=3); pairs left out of the consistent subset contradict their entries. At 3 consecutive contradictions an entry is re-placed at the mean of its observations mapped by the refit poses. Never accepts a worse fit. 2 tests, verified to fail with the rule off. |
| `dc6722e` | `library.rs::rename_in(dir, new_name)`: the id stays, the file follows the new name (`file_name()` is now name-based), the old file is gone. The new file is written completely first (temporary name, then rename). A taken name, an empty or spaces-only name is an error; Windows-forbidden characters are replaced; a case-only rename works on Windows (`same_file`, canonicalize-based). `save_in` refuses to overwrite. 10 tests, each rule verified to fail when off. Library and tests only, no app change. |
| `61b0a03d` | Step E fix 1 — `tracker.rs::repair_contradicted` gives a re-placed entry a fresh list of observations: on re-placement, the entry's old observations are dropped from the recorded frames (root cause of the orbit regression, see below). 1 test, verified to fail with the rule off. |
| `2e3ba22c` | Step E fix 2 — `global.rs::prune_weak_entries` safety net in `refine_map`: an entry held by fewer than 5 kept observations, or whose median residual over all its observations stays above 3x the map's median residual, is left out of the stored map and counted in `RefineReport::pruned`. A missing sticker is harmless; a wrong one poisons every fit. 2 tests, verified to fail with the rule off. |
| `fafb4163` | Step E tests for both fixes (3 new tests, each verified to fail with its rule switched off by an env gate, since removed). |

This table logs the original commits. The review steps below changed several of them: step 1
replaced the name-based file naming of `dc6722e` with id-based file names (map-code-3/4/8/11),
step 2 gated and limited the repair of `1c7b1b7` (map-code-1/7), step 3 replaced the join trial
of `a11a52d` and the pruning of `2e3ba22c` (map-code-2/6/9), step 4 replaced the join rule
again (map-code-5). The review sections are the current state.

## All cases, dev beside branch (re-measured in review step 5, with the missing-sticker columns)

Columns per case: entries / off / missing / miss_raw / worst mm / lost frames, each as
dev | branch. `missing` counts true stickers the capture saw in >= 10 frames (seen10) with
no stored entry within 8 mm; `miss_raw` counts how many of those the growing map as captured
still held. `seen10` itself is measured through each side's own best rigid fit, so a
worse-fitting map can undercount it — compare `missing`, not `seen10`, across sides.
Doubles are 0 in every case on both sides (the scene produces no joinable double; the join
rule is covered by its unit tests and the review-step-4 scenes).

### Main cases: speeds slow 0.5, normal 1.5, fast 3.0 deg/frame, seeds 1-8 (24 captures per side)

| speed | seed | entries dev\|branch | off dev\|branch | missing dev\|branch | miss_raw dev\|branch | worst dev\|branch | lost dev\|branch |
|---|---|---|---|---|---|---|---|
| slow | 1 | 15\|15 | 0\|0 | 0\|0 | 0\|0 | 0.256\|0.256 | 0\|0 |
| slow | 2 | 15\|15 | 0\|0 | 0\|0 | 0\|0 | 0.280\|0.280 | 1\|1 |
| slow | 3 | 15\|15 | 0\|0 | 0\|0 | 0\|0 | 0.460\|0.460 | 1\|1 |
| slow | 4 | 15\|15 | 0\|0 | 0\|0 | 0\|0 | 0.453\|0.453 | 1\|1 |
| slow | 5 | 15\|15 | 0\|0 | 0\|0 | 0\|0 | 0.478\|0.478 | 1\|1 |
| slow | 6 | 15\|15 | 0\|0 | 0\|0 | 0\|0 | 0.701\|0.701 | 1\|1 |
| slow | 7 | 16\|15 | 1\|0 | 0\|0 | 0\|0 | 2.670\|0.619 | 1\|1 |
| slow | 8 | 16\|16 | 0\|0 | 0\|0 | 0\|0 | 0.573\|0.573 | 0\|0 |
| normal | 1 | 15\|15 | 0\|0 | 0\|0 | 0\|0 | 0.094\|0.094 | 5\|5 |
| normal | 2 | 16\|16 | 0\|0 | 0\|0 | 0\|0 | 0.103\|0.103 | 3\|3 |
| normal | 3 | 15\|16 | 0\|0 | 0\|0 | 0\|0 | 0.100\|0.102 | 30\|4 |
| normal | 4 | 16\|15 | 0\|0 | 0\|0 | 0\|0 | 0.489\|0.096 | 12\|10 |
| normal | 5 | 15\|15 | 0\|0 | 0\|0 | 0\|0 | 0.098\|0.098 | 4\|4 |
| normal | 6 | 15\|15 | 0\|0 | 0\|1 | 0\|1 | 0.667\|0.097 | 27\|5 |
| normal | 7 | 14\|15 | 0\|0 | 1\|1 | 1\|1 | 0.094\|0.096 | 24\|8 |
| normal | 8 | 15\|14 | 0\|0 | 0\|1 | 0\|1 | 0.500\|0.101 | 7\|7 |
| fast | 1 | 16\|16 | 0\|0 | 0\|0 | 0\|0 | 0.099\|0.099 | 0\|0 |
| fast | 2 | 13\|13 | 0\|0 | 0\|0 | 0\|0 | 0.158\|0.158 | 69\|69 |
| fast | 3 | 16\|16 | 0\|0 | 0\|0 | 0\|0 | 0.106\|0.106 | 2\|2 |
| fast | 4 | 6\|6 | 0\|0 | 0\|0 | 0\|0 | 0.144\|0.144 | 83\|83 |
| fast | 5 | 16\|16 | 0\|0 | 0\|0 | 0\|0 | 0.116\|0.116 | 4\|4 |
| fast | 6 | 16\|16 | 0\|0 | 0\|0 | 0\|0 | 0.109\|0.109 | 2\|2 |
| fast | 7 | 16\|16 | 0\|0 | 0\|0 | 0\|0 | 0.114\|0.114 | 6\|6 |
| fast | 8 | 16\|16 | 0\|0 | 0\|0 | 0\|0 | 0.110\|0.110 | 2\|2 |

Lost frames total: 286 dev -> 220 branch (slow 6 = 6 both, normal 112 -> 46, fast 168 = 168).
The fast-speed losses are the diagnosed young-map bootstrap (below), unchanged.

**What the new columns show (honest):** the branch leaves out one CORRECT sticker — seen in
>= 10 frames, held by the growing map (miss_raw 1), absent from the stored map — in normal
seeds 6, 7 and 8. Dev does the same in normal seed 7. The old report could not see this:
`score()` only went from entries to stickers, so a left-out sticker never looked worse.
This is an open issue (see Review step 5 below and open-issues §4.10), not a hidden one.
Worst-error differences within tolerance: normal 3 (0.100 -> 0.102), normal 7 (0.094 ->
0.096), both +0.002 mm. Dev's bad entries are fixed: slow 7 (2.670 -> 0.619, dev had off 1),
normal 4 (0.489 -> 0.096), normal 6 (0.667 -> 0.097), normal 8 (0.500 -> 0.101).

### Orbit cases: full orbit >400 deg closing on its start, 0.02 and 0.035 rad/frame, seeds 1-8 (16 captures per side)

| case | entries dev\|branch | off dev\|branch | missing dev\|branch | miss_raw dev\|branch | worst dev\|branch | lost dev\|branch |
|---|---|---|---|---|---|---|---|
| orbit-0.02 | 1 | 15\|15 | 1\|0 | 0\|1 | 0\|1 | 2.456\|0.089 | 27\|7 |
| orbit-0.02 | 2 | 15\|16 | 0\|0 | 0\|0 | 0\|0 | 0.084\|0.085 | 10\|5 |
| orbit-0.02 | 3 | 15\|16 | 0\|0 | 0\|0 | 0\|0 | 0.268\|0.272 | 11\|6 |
| orbit-0.02 | 4 | 15\|15 | 0\|0 | 0\|1 | 0\|1 | 0.226\|0.085 | 19\|6 |
| orbit-0.02 | 5 | 15\|16 | 0\|0 | 0\|0 | 0\|0 | 0.230\|0.127 | 46\|6 |
| orbit-0.02 | 6 | 15\|15 | 0\|0 | 0\|0 | 0\|0 | 0.129\|0.085 | 14\|7 |
| orbit-0.02 | 7 | 15\|16 | 1\|0 | 0\|0 | 0\|0 | 2.506\|0.085 | 26\|7 |
| orbit-0.02 | 8 | 16\|16 | 0\|0 | 0\|0 | 0\|0 | 0.099\|0.089 | 47\|7 |
| orbit-0.035 | 1 | 16\|16 | 0\|0 | 0\|0 | 0\|0 | 0.104\|0.104 | 20\|5 |
| orbit-0.035 | 2 | 16\|16 | 0\|0 | 0\|0 | 0\|0 | 0.093\|0.093 | 15\|6 |
| orbit-0.035 | 3 | 15\|16 | 0\|0 | 1\|0 | 1\|0 | 0.096\|0.096 | 39\|5 |
| orbit-0.035 | 4 | 16\|16 | 0\|0 | 0\|0 | 0\|0 | 0.099\|0.099 | 3\|3 |
| orbit-0.035 | 5 | 16\|16 | 0\|0 | 0\|0 | 0\|0 | 0.090\|0.092 | 47\|5 |
| orbit-0.035 | 6 | 16\|16 | 0\|0 | 0\|0 | 0\|0 | 0.093\|0.093 | 4\|4 |
| orbit-0.035 | 7 | 15\|16 | 0\|0 | 1\|0 | 1\|0 | 0.102\|0.102 | 27\|4 |
| orbit-0.035 | 8 | 11\|11 | 0\|0 | 0\|0 | 0\|0 | 0.106\|0.106 | 129\|129 |

Lost frames total: 484 dev -> 212 branch. `doubles_raw` (two raw entries nearest the same
true sticker) is 0 in all 16 cases on both sides and `joined` is 0: no speed makes a
joinable double with 16 stickers on the platter ring; `entries_raw` grows to 16-19 raw
entries for 16 stickers and the refinement prunes them. The drifted-double joining itself is
covered by the review-step-4 unit scenes (below).

Missing stickers, honestly: the branch leaves out one correct sticker in orbit-0.02 seeds 1
and 4 (miss_raw 1 both); dev leaves out one in orbit-0.035 seeds 3 and 7 (miss_raw 1 both).
Dev's off-1 cases (orbit-0.02 seeds 1 and 7, worst 2.456/2.506 mm) are fixed by the branch
(0.089/0.085, off 0). Orbit-0.02 seed 3: branch 0.272 vs dev 0.268 mm (+0.004) — the
map-code-9 residual-floor trade-off documented in the review-step-3 section. Orbit-0.02
seed 2 (+0.001) and orbit-0.035 seed 5 (+0.002) are within the 0.02 mm tolerance.

### Fresh seeds 20-35, normal speed (16 captures per side, seeds never used before in this job, run once)

| seed | entries dev\|branch | off dev\|branch | missing dev\|branch | worst dev\|branch | lost dev\|branch |
|---|---|---|---|---|---|---|
| 20 | 16\|16 | 0\|0 | 0\|0 | 0.098\|0.098 | 0\|0 |
| 21 | 15\|15 | 0\|0 | 0\|0 | 0.098\|0.098 | 5\|5 |
| 22 | 15\|16 | 0\|0 | 0\|0 | 0.102\|0.103 | 7\|6 |
| 23 | 15\|16 | 0\|0 | 0\|0 | 0.098\|0.100 | 27\|7 |
| 24 | 15\|16 | 0\|0 | 0\|0 | 0.099\|0.102 | 42\|5 |
| 25 | 15\|15 | 0\|0 | 0\|0 | 0.099\|0.099 | 6\|6 |
| 26 | 15\|16 | 0\|0 | 0\|0 | 0.104\|0.106 | 24\|6 |
| 27 | 16\|16 | 0\|0 | 0\|0 | 0.104\|0.104 | 0\|0 |
| 28 | 15\|15 | 0\|0 | 0\|0 | 0.098\|0.098 | 7\|7 |
| 29 | 15\|15 | 0\|0 | 0\|0 | 0.101\|0.101 | 4\|4 |
| 30 | 15\|15 | 0\|0 | 0\|0 | 0.106\|0.106 | 6\|6 |
| 31 | 16\|16 | 0\|0 | 0\|0 | 0.098\|0.098 | 2\|2 |
| 32 | 15\|14 | 1\|0 | 0\|0 | 2.276\|0.094 | 14\|13 |
| 33 | 15\|15 | 0\|0 | 0\|0 | 0.102\|0.102 | 5\|5 |
| 34 | 15\|15 | 0\|0 | 0\|0 | 0.104\|0.104 | 4\|4 |
| 35 | 15\|15 | 0\|0 | 0\|0 | 0.095\|0.095 | 7\|7 |

Lost frames total: 160 dev -> 83 branch (about half). Missing 0 everywhere on both sides.
Dev seed 32 stored one entry 2.276 mm off its sticker (off 1); the branch stores 14 entries
there, all within 0.094 mm (its seen10 is 14 against dev's 15 — the seen count is
anchor-dependent, see above, so this is not evidence of a lost sticker; missing is 0 on
both sides). Worst error: branch 0.094-0.106 mm in all 16 fresh cases; no case worse than
dev beyond +0.002 mm (seeds 22, 23, 24, 26).

### Lost frames by reason (all 12 main cases seeds 1-4, `--diag`, measured in step B)

| reason | before | after |
|---|---|---|
| fewer than 3 inliers | 53 (all fast) | 53 (all fast) |
| fit above prior_max_rms (2.0 mm) | 3 (normal) | 0 |
| prior only (fit not fixed-quality or far) | 151 (101 fast, 47 normal, 3 slow) | 126 (101 fast, 22 normal, 3 slow) |
| **total** | **207** | **179** |
| of them with a >1.5 mm-off map entry among their markers | 52 | 20 |

The suspected cause is confirmed for the normal speed: before the fix, 48 of the 50 lost normal
frames had an entry more than 1.5 mm off the truth among their markers; after, the normal lost
frames drop 50 -> 22. The fast-speed losses are a different cause, diagnosed with numbers
(step B item 4) and not fixed:

**Fast-speed cause (measured, `--diag-speed 2 --seeds 2`).** The map stays young (6-7 entries
of the scene's 16 stickers) because it cannot grow without fixed poses. A frame sees 10-15
markers but only 3-5 match map entries (the rest are stickers not yet in the map). With 3-5
inliers: `strong` needs >= `reloc_min_inliers` (6) inliers that are also >= half the frame's
markers — never met (max 5 inliers); `confirmed` needs 3 consecutive far frames with good fits
following one constant velocity — at 3 deg/frame the fits on 3-4 inliers are too unstable. The
fits themselves are often good (RMS 0.01-0.5 mm on 3-5 inliers), but a far pose with few
inliers is exactly what the confirmation rules exist to distrust. It is a bootstrap
chicken-and-egg: the map cannot grow without fixed poses, and fixed poses cannot happen
without enough map entries. 53 frames see fewer than 3 inliers (too few markers triangulated
at the fast motion), 101 stay a prior. No change made: any loosening of the confirmation rules
would accept wrong far poses, which is worse than lost frames.

### Time per frame

The repair adds refits only on frames whose fit RMS is above 0.6 mm. In the step-5 runs both
sides ran concurrently: branch 4.1-13.4 ms/frame, dev 5.2-12.9 ms/frame over the 24 main
cases — no consistent slowdown, but the machine was loaded and an idle-machine comparison was
not made. The +20 % limit is not proven either way by these runs; the earlier side-by-side
runs (report history) also showed no consistent slowdown.

## Targets

| target | result |
|---|---|
| Doubles, all speeds and seeds 1-4 | 0 in every measured case on both sides (56 main + 32 orbit captures); the join rule itself is unit-tested (review step 4 scenes: drifted doubles join, neighbours and plate two-faces never do) |
| True stickers lost by joining | 0 in the unit tests; in the measured captures the join never ran (joined 0 everywhere — no candidates), so no sticker was lost to joining |
| Worst entry error not larger in any case; no entry >1 mm off | worst within dev + 0.02 mm in all 56 measured cases (24 main + 16 orbit + 16 fresh); the largest growth is +0.004 mm (orbit-0.02 seed 3, the documented map-code-9 trade-off). off = 0 on the branch everywhere; dev had off = 1 in slow 7, orbit-0.02 seeds 1 and 7, fresh seed 32 — all fixed by the branch |
| Lost frames at most half of today's, or a report of the cause | normal speed 112 -> 46 (seeds 1-8, more than half); fresh seeds 160 -> 83 (about half); orbits 484 -> 212. Fast speed unchanged (168 = 168): cause diagnosed with numbers (young-map bootstrap), not fixed — no change without a clear gain |
| Correct stickers kept in the stored map | NOT fully met, now visible thanks to the new columns: the branch leaves out one correct sticker (seen >= 10 frames, held by the growing map) in normal seeds 6, 7, 8 and orbit-0.02 seeds 1, 4; dev does it in normal seed 7 and orbit-0.035 seeds 3, 7. Open issue, on the open list — a missing sticker is harmless for tracking, a wrong one is not, which is why the pruning exists |
| Time per frame at most +20 % | not proven either way: both sides ran concurrently (branch 4.1-13.4 ms, dev 5.2-12.9 ms over the main cases), no consistent slowdown, no idle-machine comparison |
| Ordinary Marker tracking unchanged | `cargo test -p scancraft-markers -p scancraft-pipeline` pass (below); the pipeline's marker tests give the same numbers |

## Tests (run on this branch in review step 5, `--release -j 4`, `-- --skip discovery`)

| command | result |
|---|---|
| `cargo test --release -p scancraft-markers -- --skip discovery` | exit 0; 126 passed + 1 integration, 0 failed, 2 ignored |
| `cargo test --release -p scancraft-pipeline -- --skip discovery` | exit 0; 158 passed, 0 failed, 23 ignored (lib 99, colour_geometry 4, global_marker_map 2, laser_metro_prepared 2, laser_pose_led 3, mock_turntable 16, parallel_frames 1, track_bench 12, tracking_gates 9, turntable_table_markers 10) |
| `cargo test --release -p scancraft --bin scancraft marker -- --skip discovery` | exit 0; 34 passed, 0 failed, 2 ignored |

Every new rule has a test that fails with the rule switched off; each was checked by switching
the rule off once (temporary env gates or hybrid builds, removed before commit): `join_doubles`
(the old per-pair trial, 8 tests; the review-step-4 case 1 / case 2 rules, see their sections),
`repair_contradicted` (2 tests), `rename_in` / the id-based `file_name` / `find_file` /
the `save_in` no-overwrite guard (review step 1 tests), the fresh-observations fix (1 test),
the weak-entry safety net and the review-step-3 pruning rules (see their sections).

## Not covered

- **Correct stickers left out of the stored map** (found by the review-step-5 columns): the
  branch drops one correct sticker (seen >= 10 frames, held by the growing map) in normal
  seeds 6, 7, 8 and orbit-0.02 seeds 1, 4; dev does it in normal seed 7 and orbit-0.035 seeds
  3, 7. Not fixed in this job — the pruning that removes wrong entries also removes these;
  on the open list (open-issues §4.10).
- The fast-speed lost-frame cause (young map bootstrap: 3-5 inliers < reloc_min_inliers = 6,
  relocation confirmation never fires) is diagnosed with numbers but not fixed; loosening the
  confirmation rules would accept wrong far poses.
- The Windows case-only rename is unit-tested through `same_file` on Linux; not tried on Windows.
- No live scanner test; everything is on the simulator.
- The app does not call `rename_in` yet (library function and tests only, per the brief).
- The safety net's residual criterion is unit-tested directly (`prune_weak_entries` with
  hand-crafted residuals); through `refine_map` it is hard to construct synthetically because
  the refinement moves an entry towards the majority of its observations — the orbit cases
  that motivated it are covered end-to-end by the measurements above.

## Review step 1 (2026-12-24): how maps are stored — the id is the file name again

An independent review of this branch found four faults, all with one root cause: step C made
the file name follow the map **name** instead of the **id**. Settled with one change, the
second reader's first proposal: the id is the file name again, as 0.4.0 and earlier stored it.

| finding | fault on the name-based code | fix |
|---|---|---|
| map-code-3 (high) | Delete removed a different map of the same name; an old id-named map (0.4.0 or earlier) could not be deleted at all (no Delete button, file stays) | `file_name()` = `<id>.markermap.json`; app `in_library` / `delete_marker_map` use `StoredMarkerMap::find_file(dir, id)`, which compares the id inside the files |
| map-code-4 (medium) | a second map with the same name was refused (`AlreadyExists`); the capture was lost after the program ended | id-based file names: two maps of the same name are two files; `save_in` never refuses because of a name |
| map-code-8 (low) | `rename_in` on an old id-named file left the old file: the library listed the map twice with one id; re-saving doubled it | `rename_in` only rewrites the name inside the same id-named file (temporary file, then rename); no old file to remove |
| map-code-11 (low) | names of 237+ characters exceeded the Windows file name limit (error 123); the map was kept for the session only | the file name is the id, so the name length never reaches a file name |

`find_file(dir, id)` scans the `*.markermap.json` files of the folder and returns the path whose
content holds that id, so files already written under a plain name by test builds of this branch
are found too. `file_stem` and `same_file` are gone (dead code). Names may repeat again (as
before this branch); an empty or only-spaces name is still an error; a file at the id path whose
content is another map is still refused, never overwritten.

Faults demonstrated on the name-based code (commit 9edf1d98) with a temporary test:
second "Desk" save `AlreadyExists`; file name 314 chars for a 300-char name; `file_name()` =
`Desk.markermap.json` (follows the name); rename of an old id-named map left two files
(`Bench.markermap.json` + `mm-…​.markermap.json`). The new tests fail on the old implementation
(8 of them, with a name-based `find_file` stub so they compile) and pass on the fix.

New tests: `deleting_a_map_removes_its_own_file_only`, `an_old_id_named_file_is_found_by_its_id`,
`two_maps_with_the_same_name_are_both_stored`, `renaming_an_old_id_named_map_leaves_one_file`,
`a_very_long_name_is_saved` (library); `deleting_an_old_id_named_map_removes_its_own_file_not_a_same_named_new_one`,
`deleting_a_project_map_does_not_remove_a_library_map_of_the_same_name` (app). The old step C
tests that pinned the name-based design were rewritten to the id-based one (review decision,
not a loosened check: the taken-name refusal and the file-name-sanitizing rules are gone
because the design that needed them is gone).

Tests after the change: `cargo test --release -p scancraft-markers -- --skip discovery` exit 0
(115 + 1 passed, 0 failed, 2 ignored); app marker tests
(`cargo test --release -p scancraft --bin scancraft marker`) exit 0 (34 passed, 0 failed,
2 ignored).

Not covered: the Windows error-123 path itself (this sandbox is Linux; the id-based file name is
short by construction, so the limit cannot be reached); no live scanner involved (library only).

## Review step 2 (2026-12-24): the repair of a misplaced entry while capturing

Three findings about `repair_contradicted` (added in step B of this report), all settled:

| finding | fault | fix |
|---|---|---|
| map-code-1 (high) | the repair destroyed the turntable/table split on slow turns: with the split still ambiguous it re-placed the turning group's entries onto the table's place, the fixed pose followed the table (second reader: 33 of 36 runs 2.8-47 deg off, reported Fixed; stored map usually only table stickers) | the repair returns when `self.split.is_some()` — not in a turntable pass at all (the second reader showed the milder conditions still failed with a region arriving at frame 20) |
| map-code-7 (medium) | the repair ran in the one-step scan too (Build uses phase 1, which set `record_observations`), and moved well-observed entries at a loop closure, deleting all their recorded observations | own config switch `repair_map`, set only for `GlobalMarkerStep::CaptureMap`; only young entries (< `REPAIR_MAX_OBSERVATIONS` = 20 observations) are re-placed — seeded entries (50) are covered by the limit; well-observed entries are left for the final refinement |
| map-code-10 (low) | parts of the repair had no test that fails without them (second reader: 6 rules switched off at once, 112 of 113 tests still passed) | four new tests, below |

New tests (`crates/scancraft-markers/src/tracker.rs`): `review_slow_turntable_pass_is_not_repaired`
(phase-1 tracker, `repair_map` on, split enabled, 5 turning + 8 table stickers at 0.06/0.2 deg per
frame, 240 frames, without a region and with one arriving at frame 20 — poses with the repair on
must equal the repair off; without a region within 1 deg), `review_well_observed_entry_is_not_repaired`
(50 observations, 5 contradicting frames, not moved), `review_interrupted_contradiction_run_does_not_move_the_entry`
(a good-fit frame clears the run), `review_two_bad_entries_are_repaired_through_the_tracker`
(drives `estimate_markers` with a pre-populated map; two entries 3 mm off are re-placed, the four
good ones untouched).

Measured on the slow-turntable test: with the split gate the repair-on and repair-off poses are
identical in all four configurations (0.00 deg / 0.11 mm without a region). A region arriving at
frame 20 leaves the split itself ~2.05 deg off in this synthetic scene — with the repair off too
(the second reader saw the same: 7 of 36 bad runs with the repair off, "those are older"). That is
a split issue, not the repair's; the test asserts equality of the two runs and says so in a comment.

Measuring example after the change (seeds 1-8): normal speed 46 lost frames (unchanged), orbits
212 (was 214; target at most 214). The gain stays.

Tests: `cargo test --release -p scancraft-markers -- --skip discovery` exit 0 (119 passed + 1
integration, 0 failed, 2 ignored).

Not covered: the second reader's own orbit simulation with a systematic depth error (map-code-7's
size of harm did not reproduce there; the young-entries limit addresses the mechanism by reading);
the pipeline's marker tests were not re-run in this run (the change is inside the markers crate and
the pipeline's CaptureMap wiring; `scancraft-pipeline` tests should be run before merge).

## Review step 3 (2026-12-24): the crash, the lost warning and the weak entries

Three findings about the map refinement in `crates/scancraft-markers/src/global.rs`, all
settled. Each fix has a test that was seen failing on the old code (checked with a hybrid
build: the old implementation from `git show` plus the new test).

| finding | fault | fix |
|---|---|---|
| map-code-2 (high) | `join_doubles` panicked with two or more doubles in one map ("the len is 11 but the index is 11"): `Candidate` held list positions that went stale when an accepted join removed an entry; the app crashes when the capture is stopped, the capture is lost | `Candidate` holds marker **ids** (`a`, `b`); the trial loop looks the ids up fresh each round, skips a pair whose id is gone, and re-checks "never seen together" for the merged entry after each accepted join |
| map-code-6 (high) | the "check it, something moved" warning was lost whenever the map had a join candidate: the baseline refinement inside `join_doubles` had already pruned and moved everything, so the final report's `rms_before_mm` looked good and `pruned` was 0 (second reader: over 96 mixed turntable captures dev flags 66, the branch 16) | `join_doubles` returns its baseline `RefineReport`; `refine_map` takes `rms_before_mm` from it and adds its `pruned`; weak entries left out get their own field `RefineReport::weak_left_out`, not counted in the number `doubtful()` uses; joined entries are not counted as pruned |
| map-code-9 (medium) | pruning weak entries also removed right stickers and told the wrong reason: 4 of 5 right stickers measured with 0.15 mm noise removed although the map is right to 0.03 mm; a short capture (each sticker seen 4 times) lost all 20 entries and the app said "0 markers were seen in at least two frames" | residual limit is now `max(OUTLIER_MIN_MM, OUTLIER_MEDIANS x map median)` (0.3 mm floor, was bare `3 x map median`); count limit follows the capture length, `(frames/10).clamp(2, 5)` (was fixed 5); pruning is skipped when fewer than `MIN_MAP_MARKERS` (4) entries would remain; app texts name the real reason, the save message says how many weak stickers were left out |

New tests: `many_doubles_join_without_a_stale_index_panic` (2, 3 and 4 doubles, last in the
list and interleaved with other stickers, seeds 41-44; reproduced the exact panic on the old
code), `a_candidate_pair_does_not_lose_the_doubtful_warning` (12 good + 20 seen-once entries
with a 9 mm neighbour pair that is not joined; the full path must give the same `rms_before`,
`pruned` and `doubtful` as plain `refine_core`; fails on the old code with pruned 0 vs 20),
`a_right_map_keeps_its_slightly_noisier_stickers`, `a_short_capture_keeps_its_stickers`,
`the_weak_pruning_is_skipped_when_too_few_entries_would_remain` (all three fail on the old
pruning). The old test `weak_entries_are_left_out_of_the_stored_map` now asserts
`weak_left_out == 1` and `pruned == 0` (the review-mandated field split, not a loosened
check); two safety-net tests had their scenes updated to the new premises (60 frames so the
count limit is 5; 5 good entries so the skip-below-4 does not apply) with the same criteria.

### What got worse (measured, honest)

The prescribed residual floor of map-code-9 lets one more wrong entry through in one
measuring case, isolated by hybrid builds (same everything, only the residual limit
differs): **orbit-0.02 seed 3, worst entry error 0.093 -> 0.272 mm**. The wrong entry's
median residual sits in (0.15, 0.3] mm: the old `3 x map median` rule removed it, the new
`max(0.3, 4 x median)` floor keeps it. The second reader prescribed this exact formula
knowing it lets through more wrong entries (their measurement: 201 vs 176 in mixed
turntable captures) — the formula stays, but the regression is flagged here for the merge
decision. It is still 3.7x under the 1 mm limit, and no other case changed.

### Measuring example after all three fixes (seeds 1-8)

| cases | lost frames | worst entry error |
|---|---|---|
| normal speed, seeds 1-8 | 46 (5+3+4+10+4+5+8+7), unchanged | 0.094-0.103 mm, unchanged |
| orbits, seeds 1-8 | 212 (target at most 214; orbit-0.02: 51, orbit-0.035: 161) | 0.085-0.127 mm except orbit-0.02 seed 3: 0.272 mm (see above) |

The gain stays (dev: 112 normal / 484 orbits). Doubles 0 everywhere, off = 0 everywhere.

### Tests (run on this branch, `--release -j 4`, `-- --skip discovery`)

| command | result |
|---|---|
| `cargo test --release -p scancraft-markers -- --skip discovery` | exit 0; 124 passed + 1 integration, 0 failed, 2 ignored |
| `cargo test --release -p scancraft-pipeline -- --skip discovery` | exit 0; 158 passed, 0 failed, 23 ignored |
| `cargo test --release -p scancraft --bin scancraft marker` | exit 0; 34 passed, 0 failed, 2 ignored (no test asserted the old message texts) |
| `cargo check --release -p scancraft --tests` | exit 0 (warnings only) |

Not covered: the second reader's mixed-turntable flag rate (66 vs 16 of 96) was not
re-measured here; the fix follows their prescribed mechanism (baseline report + separate
weak count) and the unit test pins the report equality. The 0.272 mm regression above is
the open point for the merge decision.

## Review step 4 (2026-12-24): stickers entered twice after drift (map-code-5)

The finding: drifted doubles were almost never joined — the per-pair subset trial refused them
(second reader: 0 of 180 candidate pairs with two or more re-entered stickers; their loop: one
re-entered sticker joined in 9 of 20 maps, two or more in 0 of 180, worst entry 1.4-4.7 mm off).
The old join tests only used doubles that already lay on top of each other after the baseline
refinement, so they did not test drift.

The fix, the second reader's two cases, replacing the per-pair subset trial in
`global.rs::join_doubles`:

1. **Case 1** — the frames of both entries share at least 3 OTHER stickers: the common stickers
   tie both entries to the same frames, so the once-refined map already decides. The pair joins
   when the two entries lie within the noise of each other (6x the baseline residual RMS,
   capped at 1.0 mm; measured: true doubles refine to 0.02-0.3 mm apart, real neighbours
   8/10/12 mm apart stay 7.9-12 mm apart).
2. **Case 2** — otherwise (a loop closure whose re-entered stickers are the only link between
   their frames): all remaining candidate pairs are tested TOGETHER, only when there are at
   least 3 (with fewer, stickers on the two faces of a plate would join — the second reader's
   single-pair prototype joined them 10 of 10). The pairs are joined on a copy, the whole map
   is refined WITHOUT outlier rejection until it converges (capped at 25 rounds — a wrong join
   cannot look good by throwing its contradicting observations out), and the join is accepted
   when the RMS is back at the noise level (6x baseline RMS, capped at 0.6 mm) and both sides
   of every pair lie ON the joined place (each side's mean residual within 1.0 mm); if not, the
   worst pair is dropped and the trial repeats (capped at 8 drops).

`refine_core` gained a `refine_core_full` variant with the outlier rejection switched off; the
old `trial_subset` and the per-pair trial are gone. The old measurement test
(`join_trial_rms_separates_doubles_from_neighbours`) is rewritten to the case-1 decision
quantity with the same criteria (doubles joinable, neighbours not) — review-mandated mechanism
change, not a loosened check.

### Measured on the new scenes (unit tests in `global.rs`)

`scene_drifted_loop`: 24 stickers round a circle, 7 visible per frame, 120 frames, the recorded
poses carry a drift that does not close (5 or 9 mm at the closure), 4 or 7 stickers re-entered
after the closure under new ids, observation noise 0.05 / 0.15 mm, seeds 7-8.

| config | old code (commit 4d5884d7) | new code |
|---|---|---|
| 4 doubles, 8 configs | 5 of 8 resolved (joined 3); 3 fail: joined 0-1, worst 21.5-25.0 mm, 26 entries | all 8: 24 entries, joined 3, worst 0.06-0.37 mm |
| 7 doubles, 8 configs | all 8 fail: joined 0, worst 18.8-24.4 mm, 29 entries (5 doubles left) | all 8: 24 entries, joined 6, worst 0.05-0.30 mm |

`drifted_loop_closure_doubles_join` fails on the old code (hybrid build: old `global.rs` from
4d5884d7 + the new scenes and test): "one entry per true sticker (joined 0)", worst 22.6 mm.

`scene_plate_two_faces` (the safety scene): 6 stickers on each face of a 6 mm plate, each bottom
sticker 6-8 mm from its top neighbour with non-rigid per-sticker offsets (no rigid motion maps
one face's pattern onto the other), top seen in the first 20 frames, bottom in the last 20 —
never together, no shared stickers. `plate_two_faces_never_join`: joined 0, all 12 entries
stay, worst distance error 0.03-0.12 mm (seeds 3-4, noise 0.05/0.15). Guard-off evidence
(measured on this scene): with BOTH acceptance guards switched off the joint trial wrongly
joins all 6 pairs (12 -> 6 entries, worst 1.3 mm); with either guard alone switched off it
still refuses — the RMS check and the side check each catch it alone.

### What remains open (measured, on the open list)

- **A closure with only 1-2 re-entered stickers and no shared stickers is still not joined**
  (case 2 needs at least 3 pairs — the minimum the second reader called essential; case 1 needs
  the shared stickers). Measured on `scene_drifted_loop` with 2 re-entered stickers: at noise
  0.05 mm joined 0 in all 4 configs (worst distance error 26 mm — the un-joined double pair
  itself); at noise 0.15 mm case 1's noise-scaled limit joins them in 3 of 4 configs. The
  outcome depends on the noise level — a gray zone, documented rather than tuned.
- The second reader's own loop simulation (their drift model) was not re-run; the numbers above
  are from this branch's scenes.
- Case 2 runs in the app's event loop: one joint trial is a whole-map refinement of up to 25
  rounds, repeated up to 8 times when pairs are dropped. On the measuring example no case has
  >= 3 join candidates, so it never runs there; the unit scenes run it in milliseconds. A capture
  with many candidate pairs could cost up to ~8 x 25 rounds of whole-map refinement — bounded,
  but worth a background run if it ever shows up in practice.

### Tests after the change

| command | result |
|---|---|
| `cargo test --release -p scancraft-markers -- --skip discovery` | exit 0; 126 passed + 1 integration, 0 failed, 2 ignored |
| `cargo test --release -p scancraft-pipeline -- --skip discovery` | exit 0; 158 passed, 0 failed (identical to step 3) |
| `cargo check --release -p scancraft --tests` | exit 0 |
| measuring example, seeds 1-8 | normal 46 lost frames, worst 0.094-0.103 mm; orbits 212 lost, worst unchanged incl. orbit-0.02 seed 3 at 0.272 mm — all identical to step 3 (no case has join candidates, so the new code path never runs there) |

## Review step 5 (2026-12-24): honest measuring and this report

Finding map-measure-benchmark-hides-missing-stickers (low; second reader: yes): the measuring
example's `score()` only goes from stored entries to true stickers, so a correct sticker left
out of the stored map could never look worse, and the report's tables omitted the entries
column. Fixed in `crates/scancraft-pipeline/examples/marker_map_capture.rs` (commit 9702252a):

- `seen10` — true stickers with a recorded observation in at least 10 frames (counted from the
  recorded observations before `StoredMarkerMap::captured` takes them, through the anchor,
  8 mm radius);
- `missing` — of `seen10`, how many have no stored entry within 8 mm (through the stored map's
  own best rigid fit);
- `miss_raw` — of `missing`, how many the raw growing map had held (through the raw anchor).

Both print modes (normal and orbit) print the new columns. All tables above were re-measured
with them, dev beside branch, plus 16 captures with fresh seeds 20-35 (never used before in
this job), once.

**Named dev edit.** The example does NOT compile on dev unchanged (three E0609 errors:
`RefineReport::joined` and `MarkerTrackerConfig::repair_map` do not exist there), so the old
sentence "dev in a second worktree with only the example added" was wrong. The dev run needed
this edit, applied in the dev worktree copy: (1) the `joined` print field reads `0` instead of
`report.joined`; (2) the `Row` struct field `joined: report.joined` reads `joined: 0`;
(3) the `diag()` function's `cfg.repair_map = true;` line is removed. Everything else in the
example is identical on both sides.

**What the new columns showed.** The branch leaves out one correct sticker (seen >= 10 frames,
held by the growing map) in normal seeds 6, 7, 8 and orbit-0.02 seeds 1, 4; dev does it in
normal seed 7 and orbit-0.035 seeds 3, 7. In the 16 fresh captures both sides keep every
sticker (missing 0 everywhere). Not fixed in this job — the pruning that removes wrong entries
also removes these; on the open list (open-issues §4.10). Dev's off=1 cases (slow seed 7 worst
2.670 mm, orbit-0.02 seeds 1/7 worst 2.456/2.506 mm, fresh seed 32 worst 2.276 mm) are all
fixed by the branch (worst 0.094-0.272 mm). The branch's worst-entry growth over dev is at most
+0.004 mm (orbit-0.02 seed 3: 0.272 vs 0.268 — the known map-code-9 trade-off from step 3).

## Review

An independent review of commit 9edf1d98 (two reviewers, then a second reader who repeated the
findings) found 11 code findings and 1 measuring finding. Each was settled in its own run,
test first (seen failing on the old code), then the fix, then a push. What became of each:

| finding | severity | what became of it |
|---|---|---|
| map-code-1 repair breaks the turntable/table split | high | repair gated off in turntable passes (`self.split.is_some()` returns early); slow-turn test added (0 of 36 bad runs with the gate, 33 of 36 without) |
| map-code-2 two doubles: index out of bounds panic in `join_doubles` | high | candidates carry marker ids, not list positions; a pair is skipped when an id is gone; "never seen together" re-checked after each accepted join; tests with 2, 3, 4 doubles |
| map-code-3 delete removes the wrong map / old maps undeletable | high | id is the file name again (one change settles map-code-3, 4, 8, 11); `in_library`, `delete`, `save_in`, `rename_in` compare the id inside the file |
| map-code-4 second map with the same name not saved | medium | settled by the id-based file names; `save_in` never refuses because of a name; test: two maps with the same name both on disk after reload |
| map-code-5 drifted doubles almost never joined | medium | case 1 (shared stickers: join within the noise) + case 2 (>= 3 pairs of one closure tried together, whole-map refinement without outlier rejection, RMS + side guards); plate two-face safety scene never joins; 1-2-pair closures remain open (documented above) |
| map-code-6 "something moved" warning lost with a join candidate | high | `rms_before_mm` from the first refinement, pruned counted before everything minus kept minus joined, weak entries left out in their own field `weak_left_out`; mixed-capture doubtful flag restored (67 of 96 flagged in the reviewer's trial) |
| map-code-7 repair moves well-observed entries at loop closure | medium | repair limited to young entries (< 20 observations, never seeded), own switch `repair_map` in `MarkerTrackerConfig` set only for the map capture; the gain stays (normal 46, orbits 212 lost frames) |
| map-code-8 rename of an old map leaves the old file | low | settled by the id-based file names; rename rewrites the same file through a temporary name |
| map-code-9 pruning removes right stickers, wrong message | medium | residual floor `max(OUTLIER_MIN_MM, 3x map median)`; count limit lowered for short captures and skipped when fewer than MIN_MAP_MARKERS would remain; texts corrected; honest cost: orbit-0.02 seed 3 worst 0.093 -> 0.272 mm |
| map-code-10 repair rules without a failing test | low | tracker-level tests added (interrupted run does not move, well-observed/seeded entry not moved, turntable pass untouched) |
| map-code-11 names over ~236 characters unsavable | low | settled by the id-based file names (short id stems) |
| map-measure-benchmark-hides-missing-stickers | low | this step: missing-sticker columns, entries column in all tables, named dev edit, fresh-seed run, overstated sentences corrected |

The capture got better over the review: 1641 -> 1445 lost frames over 119 new captures, none
worse (reviewer's measurement), and this branch's own re-measurement above (dev beside branch).

## Second review (2026-12-24, fix job j-20261224-214351-0307)

An independent second review of the branch head (bd27909c, report verdict "not yet fit for a
user's test build") found 5 findings (2 high, 3 medium). Each was checked with a case first —
every fix below has a test that was seen failing on the unfixed code — then fixed and pushed on
agent/j-20261224-214351-0307. What became of each:

| finding | severity | verdict | fix |
|---|---|---|---|
| 1 case-2 joins opposite faces of thin plates into one entry | high | holds (rigidly-aligned variant); the bridged variant did not reproduce | 66e78729 |
| 2 repair re-places entries from rejected wrong poses | high | holds | 325d3fdb |
| 3 pruning drops stickers that still hold kept inliers | medium | holds | ab4cf12c, test in 46c0116f |
| 4 case-2 candidate chains (a,b),(b,c) skip joins and overcount | medium | holds | 582d9018 |
| 5 rename_in overwrites a foreign file, plain-named file listed twice | medium | holds | dc7b9532 (wrong author, see below) |

### Finding 1 (high): case 2 only within one co-visibility component and compatible viewing directions

Reproduced: opposite faces of a plate whose sticker patterns are rigidly aligned (bottom stickers
at the same x,y as the top ones, offset by the thickness) collapsed 12 -> 6 entries on the old
code, joined = 6, no warning (test opposite_faces_with_rigidly_aligned_patterns_never_join, seen
failing before the fix, thicknesses 6/8/11.5 mm). The reviewer's 3D-bridged variant did NOT
reproduce in this reconstruction — the bridge frames over-constrain the joint trial and it is
refused even on the old code — so the proposed sub-fix "exclude case-1-decided pairs from rest"
was not applied: no failing case could be produced for it. The bridged scene is kept as a passing
guard test (bridged_opposite_faces_decided_apart_never_reach_case_2).

Fix (global.rs): a case-2 candidate must lie in one co-visibility component
(covisibility_components: ids seen together in one frame, directly or through a chain of other
ids) and be seen from compatible mean viewing directions (mean_forwards: per id the mean of
pose.rotation * Vec3::Y over the frames that see it, dot > 0). A loop closure re-sees its
stickers through the rest of the map from nearly the same direction; the two faces of a plate
scanned separately share no frame and are seen from opposite sides. The pre-existing join tests
still pass (drifted_loop_closure_doubles_join, plate_two_faces_never_join,
many_doubles_join_without_a_stale_index_panic), so legitimate loop closures are not blocked.

### Finding 2 (high): the repair is anchored to the track prediction

Reproduced (tracker.rs, a_stale_flipped_pose_run_does_not_repair_the_map, seen failing before the
fix): a near-symmetric layout — 80x70 mm rectangle plus two breakers 2 mm off their 180°-flipped
images — five clean frames at identity, then a stale 180°-flipped caller pose. The flipped guess
pairs the four corners exactly and contradicts the breakers cross-wise; the old code's subset
refit lands on the flipped pose and re-places both breakers 2.00 mm onto the flipped positions,
wiping their recorded observations; every later frame then fits the flipped pose at noise level
and reports it Fixed (6 wrong Fixed poses measured).

Fix: the repair call moved below the pose checks and is gated on
self.split.is_none() && !contested && found_nearby; inside repair_contradicted every
re-placement must stay within ONE frame's matching gate (guess_gate_mm) of the track prediction
(own), compared as positions. Three deviations from the reviewer's proposal, each measured:

- `far` is NOT in the gate. On a collinear sticker layout the fit's roll about the line is
  undetermined, so `off` trips on rotation (measured 5-81 deg with residuals at noise level) and
  `far` stays true until the repair has fired — gating on it deadlocks the repair (measured: the
  through-the-tracker repair test never fired once with `far` in the gate).
- The anchor gate is one frame, NOT widened by the frames the track has gone without a pose.
  Measured: that widening let a persistent 180°-flipped fit walk the gate open — re-placements
  41-43 mm away were admitted once the gate reached 48 mm.
- The check compares positions, not transforms: a refit that differs from the prediction only by
  a roll about the stickers' own line re-places them identically and is harmless, while
  collinear layouts leave that roll undetermined — a transform check blocked the legitimate
  direct-call repairs.

Cost, measured with examples/marker_map_capture, seeds 1-4 (lost frames: branch head before this
fix / with this fix / repair switched off entirely):

| captures | before | with fix | repair off |
|---|---|---|---|
| handheld slow+normal+fast (12) | 179 | 207 | 207 |
| full orbits 0.02/0.035 rad (8) | 43 | 108 | 144 |

The repair no longer fires on frames whose fit came from the global search with a stale track,
which gives back its whole handheld gain and about two thirds of its orbit gain. Map quality is
unchanged in all three configurations (worst entry error <= 0.49 mm, 0 entries off by more than
1 mm, 0-1 missing stickers per capture). The demonstrated attack is blocked at every frame. Per
the brief this trade-off is documented rather than hidden; if it is judged too high, the
repair_map switch is the one-line way to take the rest of the repair out.

Note: commit 325d3fdb's message lost four backtick-quoted words (far, off) to shell substitution
at commit time; the full text is this section. Amending would need a force-push, which is not
allowed on this branch.

### Finding 3 (medium): pruning judges kept observations only

Reproduced: an entry with ten kept inliers and seventeen rejected grazing sightings was dropped
because the median residual was taken over all raw observations, including the outliers the
refinement had already rejected. Fix (ab4cf12c): refine_core_full returns the kept mask and
prune_weak_entries judges kept observations only; the count criterion and the MIN_MAP_MARKERS
guard are unchanged. The regression test (a_sticker_with_kept_inliers_and_rejected_grazing_
sightings_stays) had stayed out of the fix commit and is added in 46c0116f; it fails on the
pre-fix code (the sticker is left out, weak_left_out = 1).

### Finding 4 (medium): case-2 batches are vertex-disjoint and count actual joins

Reproduced: candidate chains (a,b),(b,c) — after the first pair dropped b, the second silently
returned 0, side residuals were checked against the wrong survivor and report.joined overcounted
(measured on the chains scene: 9 -> 4 entries with joined = 5 and worst 41.3 mm on the old code).
Fix (582d9018): each batch is reduced to vertex-disjoint pairs and the candidates are recomputed
after every accepted batch (JOIN_CASE2_MAX_BATCHES = 8); acceptance sums the actual join_pair
returns. Test drifted_chains_join_fully_and_count_the_actual_joins: fixed result 9 -> 3 entries,
joined = 6 = the number actually removed, worst 0.004 mm.

### Finding 5 (medium): rename keeps save's overwrite guard

Reproduced: rename_in wrote dir.join(file_name()) without save_in's existing-file id check —
renaming map A onto a path holding map B silently destroyed B's file — and an old plain-named
file holding the same id stayed on disk, so list returned two entries with the same id and
delete removed only the first. Fix (dc7b9532): save_in and rename_in share a private store_in
that refuses to overwrite a file holding a foreign id and removes an old plain-named file
holding the same id only after the new file is complete. Tests
rename_in_never_overwrites_another_maps_file and
saving_or_renaming_a_plain_named_file_leaves_one_file, both seen failing before the fix.

WARNING: commit dc7b9532 was authored by agent-pool <agent-pool@localhost> (a preset git config,
discovered after the push; force-push is not allowed, so it stays). Every other commit on the
branch is Pixelplanet <Pixelplanet@users.noreply.github.com>. Flagged for the merger.

### Not taken from the second review

- Finding 1's proposed sub-fix 1a (exclude case-1-decided pairs from rest): no failing case could
  be produced — the bridged variant is refused even on the old code — so it was not applied; the
  guard test is kept.
- The reviewer's minor non-blocking notes (refine_map running refine_core twice when candidates
  is non-empty and joined == 0; join_pair duplicating MarkerMap::join without migrating held; the
  unreachable weak_left_out branch in app_marker_maps.rs) were not addressed: outside the allowed
  files or low value.

### Tests (this job, cargo ... --release -j 4, -- --skip discovery, real exit codes read)

- cargo test --release -j 4 -p scancraft-markers -- --skip discovery: 165 passed + 1 integration
  passed, 0 failed, 3 ignored (baseline at bd27909c: 158 + 1 passed, 3 ignored).
- cargo test --release -j 4 -p scancraft-pipeline -- --skip discovery: 184 passed, 0 failed, 24 ignored, exit code 0 (baseline at bd27909c: 184 passed, 24 ignored)
- cargo test --release -p scancraft --bin scancraft marker -- --skip discovery: 41 passed, 0 failed, 3 ignored, exit code 0 (baseline: 41 passed, 3 ignored)
