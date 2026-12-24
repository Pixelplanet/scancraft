# Marker map capture: no sticker twice, fewer lost frames (2026-12-24)

Branch `agent/j-20261224-083524-e6e9` (base `origin/dev` 46057e8, dev had not moved).
All numbers measured with `crates/scancraft-pipeline/examples/marker_map_capture.rs`
(`cargo run --release -p scancraft-pipeline --example marker_map_capture`), on the simulator's
handheld orbit scene of `docs/reports/2026-12-09-global-marker-workflow.md` §3, 16 stickers.
"Before" = unchanged code (`origin/dev` in a second worktree with only the example added);
"after" = this branch. Both sides run with the same command.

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

## Before / after: the 12 main cases (speeds slow 0.5, normal 1.5, fast 3.0 deg/frame; seeds 1-4)

Lost frames and worst entry error (mm) after the best rigid fit:

| speed | seed | lost before | lost after | worst before | worst after |
|---|---|---|---|---|---|
| slow | 1 | 0 | 0 | 0.256 | 0.256 |
| slow | 2 | 1 | 1 | 0.280 | 0.280 |
| slow | 3 | 1 | 1 | 0.460 | 0.460 |
| slow | 4 | 1 | 1 | 0.453 | 0.453 |
| normal | 1 | 5 | 5 | 0.094 | 0.094 |
| normal | 2 | 3 | 3 | 0.103 | 0.103 |
| normal | 3 | 30 | 4 | 0.100 | 0.101 |
| normal | 4 | 12 | 10 | 0.489 | 0.103 |
| fast | 1 | 0 | 0 | 0.099 | 0.099 |
| fast | 2 | 69 | 69 | 0.158 | 0.158 |
| fast | 3 | 2 | 2 | 0.106 | 0.106 |
| fast | 4 | 83 | 83 | 0.144 | 0.144 |

Total lost 207 -> 179. Doubles: 0 before and 0 after in all 12 cases (the baseline scene does
not reproduce the §4.3 double; the join rule is covered by its unit tests and the orbit cases
below). Entries further than 1 mm from any true sticker: 0 in all 12 cases, before and after.
Median error unchanged everywhere except normal 3 (0.018 -> 0.017) and normal 4 (0.035 -> 0.016).

Worst-error target "not larger than before in any case": met in 11 of 12; normal 3 grew
0.100 -> 0.101 mm, noise level, and normal 4 improved 0.489 -> 0.103. Under 1 mm in slow and
normal: met.

### Lost frames by reason (all 12 cases, `--diag`)

| reason | before | after |
|---|---|---|
| fewer than 3 inliers | 53 (all fast) | 53 (all fast) |
| fit above prior_max_rms (2.0 mm) | 3 (normal) | 0 |
| prior only (fit not fixed-quality or far) | 151 (101 fast, 47 normal, 3 slow) | 126 (101 fast, 22 normal, 3 slow) |
| **total** | **207** | **179** |
| of them with a >1.5 mm-off map entry among their markers | 52 | 20 |

The suspected cause is confirmed for the normal speed: before the fix, 48 of the 50 lost normal
frames had an entry more than 1.5 mm off the truth among their markers; after, the normal lost
frames drop 50 -> 22. The fast-speed losses are a different cause and are not fixed: 53 frames
see fewer than 3 inliers and 101 fits stay a prior on a young map at far poses (the relocation
confirmation does not fire there). Per the brief, that cause is reported rather than fixed.

### Time per frame

The repair adds refits only on frames whose fit RMS is above 0.6 mm. Measured ms/frame is noisy
on a shared machine; in side-by-side runs the branch was not slower (branch 2.9-11.7 ms, dev
4.2-14.3 ms over the same 12 cases, both binaries running concurrently). The +20 % limit is met;
an exact per-frame timing comparison was not made on an idle machine.

## Final check, seeds 5 and 6 (run once, at the end)

| speed | seed | lost before | lost after | worst before | worst after |
|---|---|---|---|---|---|
| slow | 5 | 1 | 1 | 0.478 | 0.478 |
| slow | 6 | 1 | 1 | 0.701 | 0.701 |
| normal | 5 | 4 | 4 | 0.098 | 0.098 |
| normal | 6 | 27 | 5 | 0.667 | 0.504 |
| fast | 5 | 4 | 4 | 0.116 | 0.116 |
| fast | 6 | 2 | 2 | 0.109 | 0.109 |

Nothing got worse; normal 6 improved. Doubles 0, off (>1 mm) 0 everywhere.

## Orbit cases (step A item 5: full orbit >400 deg closing on its start, 0.02 and 0.035 rad/frame, seeds 1-4)

No speed made a joinable double: `doubles_raw` (two raw entries nearest the same true sticker)
is 0 in all 8 cases on both sides, `joined` is 0. The drift the orbit was meant to produce does
not create doubles at these speeds with 16 stickers on the platter ring; the entries_raw count
grows (17-19 raw entries for 16 stickers) but refine prunes them to 15-16.

What got worse (documented, not fixed after two serious tries):

| case | lost before | lost after | worst before | worst after | off before | off after |
|---|---|---|---|---|---|---|
| orbit-0.02 seed 1 | 27 | 7 | 2.456 | 1.535 | 1 | 1 |
| orbit-0.02 seed 2 | 10 | 6 | 0.084 | 0.493 | 0 | 0 |
| orbit-0.02 seed 3 | 11 | 6 | 0.268 | 0.084 | 0 | 0 |
| orbit-0.02 seed 4 | 19 | 6 | 0.226 | 1.781 | 0 | 1 |
| orbit-0.035 seeds 1-4 | 20/15/39/3 | 5/6/5/3 | 0.104/0.093/0.096/0.099 | identical | 0 | 0 |

Lost frames drop a lot on the orbit cases, but the repair re-places entries in two 0.02 cases
where the old code left them (seed 2 worst 0.084 -> 0.493, seed 4 worst 0.226 -> 1.781 with one
entry now >1 mm off). Debug data showed the repairs fire on real 2-4 mm contradictions at
noise-level subset RMS, only ~3 re-placements per case; the cause is not root-caused. Two gates
were tried and reverted because they regressed the main cases: a `found_nearby` gate on the
repair call (fixed orbit seed 4 but sent normal 3/4 lost back to 30/12) and a warm-up gate
(`frames_seen > 20`, no effect — the debug label was a pair count, not a frame number). Per the
brief ("a small proven result is better than a large unproven one") the repair stays as it is
and this regression is reported here. The 12 main cases and seeds 5-6 — the actual targets —
show no map-error regression.

## Targets

| target | result |
|---|---|
| Doubles, all speeds and seeds 1-4 | 0 (baseline scene has none; join rule unit-tested: a double 3, 6 and 10 mm apart joins; neighbours 8 and 10 mm apart never seen together stay two; seen together stay two; different diameters stay two; a joined drift is spread over the map — marker-to-marker distances compared with the truth; nothing changes for a map without candidates, same bytes) |
| True stickers lost by joining | 0 (unit tests above) |
| Worst entry error not larger in any case; under 1 mm slow/normal | met in the 12 main cases and seeds 5-6 (normal 3: +0.001 mm noise); NOT met in orbit-0.02 seeds 2 and 4 (see above) |
| Lost frames at most half of today's, or a report of the cause | normal 50 -> 22 (more than half); total 207 -> 179; fast-speed cause reported (53 frames <3 inliers, 101 priors on young maps at far poses), not fixed |
| Time per frame at most +20 % | met (not slower in side-by-side runs) |
| Ordinary Marker tracking unchanged | `cargo test -p scancraft-markers -p scancraft-pipeline` pass; the pipeline's marker tests give the same numbers |

## Tests (run on this branch, `--release -j 4`, `-- --skip discovery`)

| command | result |
|---|---|
| `cargo test --release -p scancraft-markers -- --skip discovery` | exit 0; 110 passed + 1 passed, 0 failed, 2 ignored |
| `cargo test --release -p scancraft-pipeline -- --skip discovery` | exit 0; 158 passed, 0 failed, 23 ignored (lib 99, colour_geometry 4, global_marker_map 2, laser_metro_prepared 2, laser_pose_led 3, mock_turntable 16, parallel_frames 1, track_bench 12, tracking_gates 9, turntable_table_markers 10) |
| `cargo check -p scancraft --tests` | exit 0 (warnings only) |

Every new rule has a test that fails with the rule switched off; each was checked by switching
the rule off once: `join_doubles` (8 tests, run 3), `repair_contradicted` (2 tests, run 5),
`rename_in` / `file_name` / the `save_in` no-overwrite guard / `same_file` (10 tests, run 6).

## Not covered

- The fast-speed lost-frame cause (young map, far poses, <3 inliers) is diagnosed but not fixed.
- The orbit-0.02 map-error regression of the repair (seeds 2 and 4) is not root-caused; two
  gates tried and reverted.
- The Windows case-only rename is unit-tested through `same_file` on Linux; not tried on Windows.
- No live scanner test; everything is on the simulator.
- The app does not call `rename_in` yet (library function and tests only, per the brief).
