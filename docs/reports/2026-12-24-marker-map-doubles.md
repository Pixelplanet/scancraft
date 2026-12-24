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
| `61b0a03d` | Step E fix 1 — `tracker.rs::repair_contradicted` gives a re-placed entry a fresh list of observations: on re-placement, the entry's old observations are dropped from the recorded frames (root cause of the orbit regression, see below). 1 test, verified to fail with the rule off. |
| `2e3ba22c` | Step E fix 2 — `global.rs::prune_weak_entries` safety net in `refine_map`: an entry held by fewer than 5 kept observations, or whose median residual over all its observations stays above 3x the map's median residual, is left out of the stored map and counted in `RefineReport::pruned`. A missing sticker is harmless; a wrong one poisons every fit. 2 tests, verified to fail with the rule off. |
| `fafb4163` | Step E tests for both fixes (3 new tests, each verified to fail with its rule switched off by an env gate, since removed). |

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
| normal | 3 | 30 | 4 | 0.100 | 0.102 |
| normal | 4 | 12 | 10 | 0.489 | 0.096 |
| fast | 1 | 0 | 0 | 0.099 | 0.099 |
| fast | 2 | 69 | 69 | 0.158 | 0.158 |
| fast | 3 | 2 | 2 | 0.106 | 0.106 |
| fast | 4 | 83 | 83 | 0.144 | 0.144 |

Total lost 207 -> 179. Doubles: 0 before and 0 after in all 12 cases (the baseline scene does
not reproduce the §4.3 double; the join rule is covered by its unit tests and the orbit cases
below). Entries further than 1 mm from any true sticker: 0 in all 12 cases, before and after.
Median error unchanged everywhere except normal 3 (0.018 -> 0.017) and normal 4 (0.035 -> 0.016).

Worst-error target "not larger than before in any case": met in all 12 (normal 3 grew
0.100 -> 0.102 mm, within the 0.02 mm tolerance; normal 4 improved 0.489 -> 0.096). Under 1 mm
in slow and normal: met. (Numbers after the Step E safety net; the pre-Step-E numbers were
normal 3: 0.101, normal 4: 0.103.)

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
frames drop 50 -> 22. The fast-speed losses are a different cause, diagnosed with numbers
(step E item 4) and not fixed:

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

The repair adds refits only on frames whose fit RMS is above 0.6 mm. Measured ms/frame is noisy
on a shared machine; in side-by-side runs the branch was not slower (branch 2.9-11.7 ms, dev
4.2-14.3 ms over the same 12 cases, both binaries running concurrently). The +20 % limit is met;
an exact per-frame timing comparison was not made on an idle machine.

## Final check, seeds 5 and 6 (run once, at the end)

| speed | seed | lost dev | lost branch | worst dev | worst branch |
|---|---|---|---|---|---|
| slow | 5 | 1 | 1 | 0.478 | 0.478 |
| slow | 6 | 1 | 1 | 0.701 | 0.701 |
| normal | 5 | 4 | 4 | 0.098 | 0.098 |
| normal | 6 | 27 | 5 | 0.667 | 0.097 |
| fast | 5 | 4 | 4 | 0.116 | 0.116 |
| fast | 6 | 2 | 2 | 0.109 | 0.109 |

Nothing got worse; normal 6 improved (the repair). Doubles 0, off (>1 mm) 0 everywhere.

## New seeds 7 and 8 (never used for tuning, run once)

| speed | seed | lost dev | lost branch | worst dev | worst branch | off dev | off branch |
|---|---|---|---|---|---|---|---|
| slow | 7 | 1 | 1 | 2.670 | 0.619 | 1 | 0 |
| slow | 8 | 0 | 0 | 0.573 | 0.573 | 0 | 0 |
| normal | 7 | 24 | 8 | 0.094 | 0.096 | 0 | 0 |
| normal | 8 | 7 | 7 | 0.500 | 0.101 | 0 | 0 |
| fast | 7 | 6 | 6 | 0.114 | 0.114 | 0 | 0 |
| fast | 8 | 2 | 2 | 0.110 | 0.110 | 0 | 0 |

All within target: worst within dev + 0.02 mm, off 0 (dev had one entry >1 mm off in slow 7,
now gone), lost not above dev.

## Orbit cases (step A item 5: full orbit >400 deg closing on its start, 0.02 and 0.035 rad/frame, seeds 1-4)

No speed made a joinable double: `doubles_raw` (two raw entries nearest the same true sticker)
is 0 in all 8 cases on both sides, `joined` is 0. The drift the orbit was meant to produce does
not create doubles at these speeds with 16 stickers on the platter ring; the entries_raw count
grows (17-19 raw entries for 16 stickers) but refine prunes them to 15-16.

### Step E: the orbit regression, root-caused and fixed

The first version of the repair made two orbit-0.02 cases worse (seed 2 worst 0.084 -> 0.493 mm,
seed 4 worst 0.226 -> 1.781 mm with one entry >1 mm off). Step E root-caused this with a
per-entry trace against the simulator's truth (a temporary `--trace` mode in the example plus
env-gated trace lines inside `repair_contradicted`, both removed before commit):

**Root cause.** After the repair re-places an entry, its OLD observations — recorded under the
same id before the re-placement — stay in the recorded frames. Round 0 of `refine_core` has no
outlier rejection, so those old observations pull the entry and their frame poses towards the
old place during the first iteration. Measured: seed 2 entry 15 had 5 old observations at
frames 127-131 with residuals 4.13/3.11/2.19/1.98/0.89 mm against the final position; seed 4
entry 17 the same pattern (4.06/3.14/2.26/1.95/0.86 mm at frames 127-131). The old observations
are dropped as outliers in later rounds, but the refinement has already converged towards a
compromise, and the entry survives (many post-repair observations) at a wrong position. In dev
(no repair) these entries either get pruned (few observations, all outliers) or never move.
Isolated with an env gate: with the repair off, the branch reproduces dev's numbers exactly.

**Fix 1 (`61b0a03d`).** On re-placement, the entry's old observations are dropped from the
recorded frames — a fresh list. Seed 2 orbit-0.02: worst 0.493 -> 0.076 mm (dev 0.084).

**Fix 2 (`2e3ba22c`).** Seed 4's wrong entry (id 8) was never re-placed (its contradictions at
frames 101/182/347 never reached 3 in a row), so fix 1 cannot touch it. The safety net
`prune_weak_entries` leaves out entries held by fewer than 5 kept observations or with median
residual above 3x the map median. Seed 4's entry had 4 kept of 17 observations, median residual
0.35 mm against a map median of 0.08 mm, and survived `min_observations` = 2 at 2.1 mm off its
sticker. The median (not the mean) is used so a few outlier observations of an otherwise good
entry do not count. Join trials inside `join_doubles` call `refine_core` directly and are
unaffected.

### Final orbit numbers (after both fixes, vs dev)

| case | worst dev | worst branch | off dev | off branch | lost dev | lost branch |
|---|---|---|---|---|---|---|
| orbit-0.02 seed 1 | 2.456 | 0.089 | 1 | 0 | 27 | 7 |
| orbit-0.02 seed 2 | 0.084 | 0.076 | 0 | 0 | 10 | 6 |
| orbit-0.02 seed 3 | 0.268 | 0.083 | 0 | 0 | 11 | 6 |
| orbit-0.02 seed 4 | 0.226 | 0.085 | 0 | 0 | 19 | 6 |
| orbit-0.035 seed 1 | 0.104 | 0.104 | 0 | 0 | 20 | 5 |
| orbit-0.035 seed 2 | 0.093 | 0.093 | 0 | 0 | 15 | 6 |
| orbit-0.035 seed 3 | 0.096 | 0.096 | 0 | 0 | 39 | 5 |
| orbit-0.035 seed 4 | 0.099 | 0.099 | 0 | 0 | 3 | 3 |
| orbit-0.02 seed 5 | 0.230 | 0.127 | 0 | 0 | 46 | 6 |
| orbit-0.02 seed 6 | 0.129 | 0.085 | 0 | 0 | 14 | 7 |
| orbit-0.035 seed 5 | 0.090 | 0.092 | 0 | 0 | 47 | 5 |
| orbit-0.035 seed 6 | 0.093 | 0.093 | 0 | 0 | 4 | 4 |
| orbit-0.02 seed 7 (new) | 2.506 | 0.085 | 1 | 0 | 26 | 7 |
| orbit-0.02 seed 8 (new) | 0.099 | 0.089 | 0 | 0 | 47 | 8 |
| orbit-0.035 seed 7 (new) | 0.102 | 0.102 | 0 | 0 | 27 | 4 |
| orbit-0.035 seed 8 (new) | 0.106 | 0.106 | 0 | 0 | 129 | 129 |

Every case: worst error within dev + 0.02 mm (mostly far below dev), no entry >1 mm off, lost
frames not above dev. Seeds 7 and 8 were never used for tuning; they are run once here.

## Targets

| target | result |
|---|---|
| Doubles, all speeds and seeds 1-4 | 0 (baseline scene has none; join rule unit-tested: a double 3, 6 and 10 mm apart joins; neighbours 8 and 10 mm apart never seen together stay two; seen together stay two; different diameters stay two; a joined drift is spread over the map — marker-to-marker distances compared with the truth; nothing changes for a map without candidates, same bytes) |
| True stickers lost by joining | 0 (unit tests above) |
| Worst entry error not larger in any case (step E: within dev + 0.02 mm); no entry >1 mm off | met in all 40 measured cases (12 main + 8 orbit x seeds 1-4, seeds 5-6, new seeds 7-8): worst within dev + 0.02 mm everywhere, off = 0 everywhere (dev itself had off = 1 in slow seed 7 and orbit-0.02 seeds 1 and 7; the branch fixes those too) |
| Lost frames at most half of today's, or a report of the cause | normal 50 -> 22 (more than half); total 207 -> 179; fast-speed cause diagnosed with numbers (young map, 3-5 inliers < reloc_min_inliers = 6, bootstrap chicken-and-egg), not fixed — no change without a clear gain |
| Time per frame at most +20 % | met (not slower in side-by-side runs) |
| Ordinary Marker tracking unchanged | `cargo test -p scancraft-markers -p scancraft-pipeline` pass; the pipeline's marker tests give the same numbers |
| Step E: the map must not get worse in any case (orbit-0.02 seeds 2 and 4) | met: root-caused (old observations surviving the repair in the recorded frames), fixed (fresh observations on re-placement + weak-entry safety net); orbit-0.02 seeds 1-4 worst 0.089/0.076/0.083/0.085 mm vs dev 2.456/0.084/0.268/0.226 |

## Tests (run on this branch, `--release -j 4`, `-- --skip discovery`)

| command | result |
|---|---|
| `cargo test --release -p scancraft-markers -- --skip discovery` | exit 0; 113 passed + 1 passed, 0 failed, 2 ignored |
| `cargo test --release -p scancraft-pipeline -- --skip discovery` | exit 0; 158 passed, 0 failed, 23 ignored (lib 99, colour_geometry 4, global_marker_map 2, laser_metro_prepared 2, laser_pose_led 3, mock_turntable 16, parallel_frames 1, track_bench 12, tracking_gates 9, turntable_table_markers 10) |
| `cargo check -p scancraft --tests` | exit 0 (warnings only) |

Every new rule has a test that fails with the rule switched off; each was checked by switching
the rule off once (temporary env gates, removed before commit): `join_doubles` (8 tests),
`repair_contradicted` (2 tests), `rename_in` / `file_name` / the `save_in` no-overwrite guard /
`same_file` (10 tests), the fresh-observations fix (1 test), the weak-entry safety net
(2 tests).

## Not covered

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
