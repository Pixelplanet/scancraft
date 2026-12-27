# Saving a long session without holding all its pictures in memory

2026-12-26, branches `agent/j-20261225-215824-67b9` (streamed saving) and
`agent/j-20261226-010203-e1ad` (interrupted-save recovery and its review fixes).
Issue: `docs/open-issues.md` 4.18, "Memory while saving a long session", and the independent review
of the first leftover clean-up.

## What the tester measured

On the simulator, a project of 5 passes used 2.7 GB at idle and peaked at 5.3 GB on every Save,
then fell back to 2.7 GB: a Save copied everything once more before writing it. One keyframe is
about 600 KB on disk (`keyframes.bin` was 297 MB for 496 frames). A session of 15 passes reached
7.3 GB and the app was killed on a computer with 8 GB, in the middle of a Save.

## How this was measured here

A test in the app (`apps/scancraft/src/save_memory_tests.rs`) builds a synthetic project in a
child process (so other tests cannot blur the numbers), opens it, and samples the process's
resident memory every millisecond (VmRSS of `/proc/self/status` on Linux, the working set via
`GetProcessMemoryInfo` on Windows) while `save_input()` and the save run. It prints idle, peak
and the size of one pass's keyframes; the parent test runs the child at 2 and at 10 passes and
checks the target. Run the child by hand for a bigger measurement:

```
GLIBC_TUNABLES=glibc.malloc.mmap_threshold=16384 SCANCRAFT_SAVE_MEMORY_CHILD=1 \
SCANCRAFT_SAVE_MEMORY_PASSES=10 SCANCRAFT_SAVE_MEMORY_KEYFRAMES=120 SCANCRAFT_SAVE_MEMORY_POINTS=12000 \
cargo test --release save_memory_child -- --nocapture --test-threads=1
```

One measurement trap: glibc's dynamic mmap threshold keeps freed pages cached, which hides the
copies a save makes in the resident memory. All numbers below were taken with
`GLIBC_TUNABLES=glibc.malloc.mmap_threshold=16384` (every large buffer gets its own mapping);
the parent test sets this for its children itself. Without it the same runs show a smaller,
misleading extra (21.7 / 71.1 MB instead of 44.6 / 207.8 MB on the old code).

The synthetic project: each pass has N keyframes of P points, a registration sample of P/4
points, a free-space view (160x128 u16) and three colour pictures; the project has a merged
model (50 000 points) and a mesh (20 000 vertices). A packed point is 16 bytes, a view 40 960
bytes, so one keyframe of 8000 points holds about 200 KB.

## Where the copies were (old code, base `c5a550b2`)

Measured with a probe at 100 keyframes (2 passes x 50 keyframes x 8000 points), same method;
line numbers are from the old code:

| What was copied | MB per 100 keyframes | Where (old code) |
| --- | --- | --- |
| The merged model, cloned on the UI thread when Save is clicked | 1.67 (50 000 pts x 32 B) | `apps/scancraft/src/app_project.rs:1944` (`(*m.layer.cloud).clone()` in `save_input`) |
| The mesh, cloned on the UI thread | 0.88 | `apps/scancraft/src/app_project.rs:1946` (`(*m.mesh).clone()`) |
| Every pass's keyframes copied into the save's project struct, held through the whole save | 20.91 (points 12.8 + registration 3.2 + views 4.1) | `apps/scancraft/src/app_project.rs:316` (`t.keyframes().iter().map(Keyframe::to_data).collect()` in `into_project`) |
| The records for `keyframes.bin` built for ALL passes at once, on top of the copy above | 13.12 | `apps/scancraft/src/project.rs:1490` (`project.passes.iter().map(|p| (p.id, p.keyframes.iter().map(to_record).collect()))`), written by `crates/scancraft-io/src/project.rs:755` (`save_project_carrying`) |
| The view records of one pass, built as a second copy | 3.90 per 50 keyframes (transient) | `apps/scancraft/src/project.rs:1388` (`p.keyframes.iter().filter_map(to_view_record).collect()`) |
| A surface cloud cloned into a mesh to write its PLY | 32 B per point (transient) | `apps/scancraft/src/project.rs:1291` (`Mesh::from_geometry(surface.points.clone(), ...)` in `write_surface`) |
| The cleaned counts built as one whole byte vector | 4 B per point (transient) | `apps/scancraft/src/project.rs:1255` (`edit.points.iter().flat_map(...).collect()` in `write_cleaned`) |
| The object mask built as one whole byte vector | 0.30 measured (800 000 surfels) | `apps/scancraft/src/isolation.rs:103` (`to_bytes`) |
| Colour pictures | none: the JPEG bytes are already shared (`Arc<Vec<u8>>`), only the small headers are cloned | `crates/scancraft-color/src/keyframe.rs:27` |

So a save held, on top of the project itself: one full copy of all keyframes (into the save
struct), a second full copy of all keyframe records (for `keyframes.bin`), a copy of every
pass's views, plus the merged model and the mesh cloned on the UI thread. That is what grew
with the number of passes and killed the 8 GB computer.

## What changed

- `crates/scancraft-io/src/fsutil.rs`: new `AtomicFile` — opens the same temporary file
  (`.save.tmp` inside the set, `.tmp` outside), hands out a writer, and `finish()` renames it
  into place. Dropping an unfinished plain write closes the writer and removes its temporary file
  (the close comes first, for Windows); a journaled project save keeps it, because it may be the
  only copy of a new scan. `atomic_write_with` is reimplemented on top of it with the same names,
  the same staging registration and the same test hooks. The first clean-up,
  `remove_stale_save_tmp(root)`, was removed after the review below showed it could delete the
  only good copy; recovery now starts from a save record instead.
- `crates/scancraft-io/src/project.rs`: `KeyframesWriter` / `KeyframeViewsWriter` write one
  record at a time straight into the file; the old slice writers are now wrappers around them,
  so the bytes are the same by construction (pinned by tests). Borrowed record references
  (`KeyframeRecordRef`, `FreeSpaceViewRecordRef`, `KeyframeViewRecordRef`) build a record from
  a `&KeyframeData` without an owned copy. `save_project_carrying` was split into
  `prepare_save` + `write_project_file`; new `save_project_file_carrying` writes the project
  file on its own.
- `crates/scancraft-io/src/ply.rs`: `save_surface_ply_binary(&[Point3D], path)` writes a
  surface PLY without building a mesh first.
- `apps/scancraft/src/app_project.rs`: `SaveInput` holds the merged model and the mesh as
  `Arc` clones — clicking Save no longer copies them on the UI thread. `into_project` is
  gone; `SaveInput::write` passes a `keyframes_of` closure that locks one pass's tracker at a
  time and copies only that pass's keyframes, plus the borrowed merged model and mesh.
- `apps/scancraft/src/project.rs`: `write_project` loops over the passes once. Per pass: take
  that pass's keyframe snapshot (one tracker lock, as long as the old copy took), write the
  surface / cleaned / colour files, stream `keyframes.bin` record by record, stream
  `views.bin` record by record, stream the mask, then capture and markers. The project file is
  written last. `write_cleaned` streams the counts through `atomic_write_with`;
  `write_surface` uses `save_surface_ply_binary`.
- `apps/scancraft/src/isolation.rs`: `ObjectMask::write_to(writer)` streams the mask, computing
  the position codes per position; `to_bytes` is now `write_to` into a vector (same bytes,
  pinned by tests).

What the user changes while a Save runs: each pass's files are written from one snapshot of
that pass, taken under the tracker lock; the project file is written last; all writes go
through the same all-or-nothing staging as before. A change made during a save lands wholly in
the next save, never half in the files. The window freezes less than before: `save_input` on
the UI thread now only clones two `Arc`s (it cloned the whole merged model and mesh before);
the per-pass tracker locks do the same total copying work as before, spread over the save job
instead of all upfront.

## Before and after

Same synthetic project, same child, same method (decimal MB; "extra" = peak minus idle). Old
code = base `c5a550b2` with only the new test added; new code = `404cfb07`:

| Project | Idle | Peak before | Extra before | Peak after | Extra after |
| --- | --- | --- | --- | --- | --- |
| 2 passes x 60 keyframes x 8000 pts | 48 | 93 | 44.6 | 62 | 13.9 |
| 10 passes x 60 keyframes x 8000 pts | 154 | 362 | 207.8 | 168 | 13.8 |
| 10 passes x 120 keyframes x 12000 pts | 380.2 | 959.2 | 579.0 | 415.9 | 35.7 |

(A repeat run of the new code gave 13.7 / 13.8 MB and 35.7 MB — the sampling varies by about
0.2 MB between runs.)

Target: the peak during Save at most 15 % above idle for 10 simulated passes, and never
growing with the number of passes.

- 10 passes, standard size: limit 15 % x 154 + 4 = 27.1 MB; measured extra 13.8 MB = **9.0 %
  of idle — PASS**. The old code: 207.8 MB = 135 % — FAIL.
- 10 passes, large size: limit 15 % x 380.3 + 4 = 61.0 MB; measured extra 35.7 MB = **9.4 % —
  PASS**. The old code: 579.0 MB = 152 % — FAIL.
- Growth: the extra is 13.9 MB at 2 passes and 13.8 MB at 10 passes — flat. At the large size
  the extra (35.7 MB) equals one pass's keyframes (33.7 MB), not the pass count. The old code
  grew with the passes: 44.6 → 207.8 → 579.0 MB.
- The save's extra is now about one pass plus the allocator's slack (one pass holds 12.1 MB of
  keyframes at the standard size): the save no longer holds a second copy of the project.

The parent test asserts both checks, so it fails on the old code (seen: `test result: FAILED.
1 passed; 3 failed` in the test-first run) and passes on the new code.

## The files are byte for byte the same

- The io tests pin the streaming writers against the old slice writers (keyframe records, view
  records, surface PLY, mask bytes).
- A/B comparison: the same synthetic project was saved with the old code and with the new
  code, both through the library path (`project::save`) and through the app path
  (`save_input()` + `write()`), with the same build stamp so the project files compare equal.
  `diff -r` of the two folder trees: identical (project file, `keyframes.bin`, `views.bin`,
  colour JPEGs and their manifest, `merged.ply`, `mesh.ply`).
- Bundles (`.scancraftz`): all 16 entries of old vs new are byte-identical, in the same order,
  including the `scancraft-bundle.json` manifest, for both save paths. The only difference is
  the ZIP container's timestamp fields: the bundle writer stamps each entry with the source
  file's modification time (`crates/scancraft-io/src/bundle.rs:668`), so two saves at different
  times differ there — the old code does the same (two old-code bundles written within the same
  two seconds have identical timestamps).
- The child test asserts on every run that the app save path writes `keyframes.bin` and
  `views.bin` byte-identical to the library path.

Every file still goes through the same staging (`AtomicFile` replicates `atomic_write_with`
exactly — same temporary names and rename order). A failed or killed save is no longer covered by
deleting whatever looks like a leftover: the recovery below leaves one whole old or new state and
keeps every copy it cannot prove is redundant.

## Opening a project and Save As

Opening holds each keyframe about once — measured 141.8-142.3 MB for the 10-pass project
(before and after the change alike), which matches its keyframes' size; the reader builds each
record once and moves the vectors into the keyframes, only per-keyframe transients are copied.
There is no second copy to remove, so nothing was changed there. Save As uses the same save
path as Save, so it is fixed by the main change.

## Interrupted-save recovery: the simplified design (third review)

Runs 1–2 of this branch answered the second review's eight interruption flaws by adding states
(four record states, `supersedes`, carried removals, place stamps, fingerprints, an owner
registry). The third independent review found 14 more (3 high, `F1`–`F14` below) — and the pattern
was clear: every round of fixes added states, and each new state brought new faults. So this round
does not patch the list: it makes the design smaller. One rule replaces the machinery: **a save
that cannot finish goes back at once, so an unfinished swap only exists after a crash or a power
loss.** The record format is 2 (`COMMIT_FORMAT = 2`); it was never released, so it changed freely.

### The rules (library `crates/scancraft-io/src/fsutil/save.rs`, app `apps/scancraft/src/app_project.rs`)

1. Stage everything as before (streamed, the memory target unchanged); write the record last,
   before anything is replaced.
2. Swap file by file: the old file into the save folder's `old/` first (a rename on the same
   drive), then the new one into its place; the project file last. Old files stay in the save
   folder until the whole swap is done; only then the folder goes away, the record first.
   Removals move into `old/` too, never deleted outright.
3. Any error during the swap while the program runs (held file, no permission, full drive, a
   staged file missing or short) puts everything back in reverse order, from the old files, and
   reports "<file> could not be put in place (…); the project on disk is unchanged". Held files
   are retried for about two seconds first. If putting back fails too, the record stays — the
   same state as after a crash.
4. An open or save that finds a record looks at each file and either finishes (every staged file
   there and whole) or puts back (every old file there); finishing is preferred. Both are plain
   loops over the record. A held file is retried, then refused with "… is used by another
   program; try again". Nothing else changes, and the next try starts again from the record.
5. When neither is possible (files lost, somebody wrote other files later): never block. The save
   folder is moved aside as `unfinished-save-<date>-<n>/` next to the project, what is on disk is
   opened, and one sentence says the project may hold files of two saves, which folder holds the
   rest, and that it should be kept until the project was checked. Saving works again from then on.
6. One record at a time: a save first settles an existing record by rule 4 or 5 and never writes a
   second one beside it — `supersedes`, carried removals and the order among several records are
   gone. Of two records (two computers) the one whose old project file matches is handled, the
   other is moved aside by rule 5.
7. A save says "saved" only when its own swap has finished.
8. (App side) Raw recordings copied to another drive: a copy that did not finish is removed when
   the save fails; the source stays in staging. "Exists with other content" is no reason to refuse
   a save into the project's own folder: when one file is the byte-for-byte start of the other it
   is the same recording and the longer one stays; else the new one gets a free name (`raw-2.bin`,
   …) and the pass fields and the capture record point at it.

Two rules decide every doubtful case, kept from the reviewed branch: **(a)** a file is only
replaced, moved or deleted when it is certain that it belongs to this save — otherwise nothing is
touched; **(b)** no state blocks saving or opening for ever.

### What an interruption leaves at each point

| Where the save stops | What is on disk | What the next open or save does |
| --- | --- | --- |
| While writing the staged files (before the record) | Project untouched; folder without a record | Folder set aside with one sentence; the save starts fresh (a failure in the running app deletes its own folder at once) |
| While writing the record | As above | As above |
| During the swap, before the project file | Old project file; some files new, their old copies in `old/`; record + folder | Rule 4: finish (every staged file whole) or put back (every old file there), finish preferred — one whole version |
| Between the two renames of one file | The place empty, the old copy in `old/`, the staged file whole | Finish or put back — both are possible |
| After the project file (removals, clean-up) | New project file; record + folder | The clean-up is finished — the whole new state, folder gone |
| A file held past the retries, while the app runs | Put back at once (rule 3): byte for byte the old one, nothing left over | The error says the project on disk is unchanged; the next save works |
| The put-back fails too | Record + folder stay (the crash state) | The open settles it by rule 4 or 5 |
| A staged file lost or short after a crash | Partly swapped, the new content incomplete | Put back when every old file is there; else set aside (rule 5) |
| Somebody wrote other files later (a third version) | Mixed | Set aside with the two-saves sentence; the project opens as it lies; saving works |
| A record of a program that may still be running | As the swap left it | Nothing touched; one plain sentence (the lock rules decide who can know the save is over) |

### The 14 findings of the third review

| # | Finding (ranked by what the user loses) | What the new design does | Pinned by |
| --- | --- | --- | --- |
| F1 high | A second Save says "the scan is saved in full" although it wrote nothing (the message came from finishing the earlier save) | Rules 3+7: a failed save puts back at once and reports the unchanged disk; "saved" is only built after the save's own swap finished; identical content is never moved away and back (`same_content`) | `f1_a_failed_save_never_claims_success_and_the_next_save_works`, the error matrix |
| F2 high | One lost or short staged file means never saving into that folder again, and never opening it | Rules 4/5: put back when every old file is there, else set aside — never a refusal that blocks saving | `f2_a_lost_staged_file_is_put_back_or_set_aside_and_never_blocks_saving`, `a_crashed_save_is_put_back_when_a_staged_file_is_lost_or_short` |
| F3 high | A file that stays unreplaceable means the project cannot be opened at all (also read-only; also blocks bundle recovery and discard) | Rule 3: while the app runs the save goes back at once, so no record exists to refuse on; after a crash a held file refuses with "try again" only while it is held; read-only certifies a whole old/new state instead of refusing; the recovery settles save data before reading and never calls such a folder discardable; once settled, the entry can be discarded | `a_held_file_during_the_settle_refuses_with_try_again_and_changes_nothing`, `a_read_only_open_certifies_a_whole_state_and_refuses_a_mix`, workdir `a_crash_between_the_save_record_and_project_written_is_recovered`, app `a_leftover_holding_an_interrupted_save_is_settled_before_it_is_read` |
| F4 medium | With two stuck records the older one is finished first: the newer save is thrown away or mixed | Rule 6: one record at a time — a save settles the existing record first and never writes a second; of two records (two computers) the one whose old project file matches is handled, the other set aside | `a_save_settles_an_existing_record_first_and_never_writes_a_second_one`, `of_two_records_the_one_whose_old_project_file_matches_is_handled_the_other_is_set_aside`, `two_matching_records_are_both_set_aside_and_never_block` |
| F5 medium | A swap stopped half-way, then one unplaced file changes: the folder is set aside and the mix opens as the project, without the two-saves notice | Rule 5: a third state sets the folder aside with the two-saves sentence; the fingerprints catch a same-length rewrite the place stamp cannot | `f5_a_file_changed_meanwhile_sets_the_folder_aside_with_the_two_saves_sentence`, `a_same_length_rewrite_within_the_tolerance_is_caught_by_the_fingerprint` |
| F6 medium | A full drive during the raw-recording copy leaves the partial copy, so the next Save fails again | Rule 8: `copy_raw_file` removes its partial when the copy did not finish (only one it created itself); the source stays in staging | app `a_raw_copy_that_fails_removes_its_partial_and_keeps_the_source` |
| F7 medium | "raw.bin exists with other content" refuses every Save into the project's own folder | Rule 8: an existing destination is judged, never a refusal — same bytes ok; one the start of the other = same recording, the longer stays; other content gets a free name the pass fields and capture record point at | app `an_existing_raw_destination_is_judged_by_rule_8_not_refused`, `a_raw_rename_points_the_pass_and_its_capture_record_at_the_new_name`, `a_raw_move_judges_an_existing_destination_by_rule_8_and_never_loses_the_only_copy` |
| F8 medium | Project file missing after an interrupted swap: the complete staged save is set aside and called deletable | Rule 4: a single record is always handled — `decide()` re-checks every file, so a missing project file is finished (the staged save repairs the project), never set aside as "deletable" | `f8_a_missing_project_file_is_finished_not_set_aside` |
| F9 low | Windows paths over 260 characters: no `\\?\` prefix in the hand-made calls | `to_verbatim_wide` puts the `\\?\` form in front (UNC as `\\?\UNC\`); `std::fs` calls do that themselves | `windows_paths_over_260_characters_use_the_verbatim_form` (pins the conversion + a >260-character round trip) |
| F10 low | A carried removal deletes a file the newer save keeps without rewriting | Gone with the design: no carried removals, no `supersedes` (format 2); a newer save rewrites every file it keeps | `f10_no_carried_removals_and_a_newer_save_rewrites_what_it_keeps` |
| F11 low | The read-only "lock file names the owner" rule can never match | Gone: a remote owner counts as running for the read-only look and for a save without the lock, and as ended once this process holds the project lock | `a_remote_owner_is_running_read_only_and_ended_under_the_project_lock` |
| F12 low | A set-aside folder inside a bundle working folder is deleted with it when the tab closes, although the message says "kept" | `workdir::move_set_aside_out` moves set-aside folders out beside the working folder before any removal; `leftovers()` never lists save folders | workdir `a_set_aside_save_folder_is_kept_when_the_working_folder_is_removed` |
| F13 low | Add Project reads a partly swapped folder without settling or inspecting it, and imports a mix silently | `add_project` takes the project lock and settles like Open does; a folder another program is saving refuses; one open in another tab of this app is read as it is | app `add_project_settles_an_interrupted_save_like_open_does` |
| F14 low | Protections with no failing test (place check, project file last, the held branch, …) | The new matrices pin the protections that remain (every operation stopped and failed, byte-for-byte old after an error, wholly old/new after a kill); the protections of the deleted mechanisms (supersedes, carried removals, record order) are unreachable — there is no code left to test | the kill/error/second-error matrices, `a_record_naming_a_path_outside_the_project_is_never_acted_on`, `a_written_file_is_not_removed_and_the_project_file_is_last`, `a_failed_record_write_leaves_no_folder_and_replaces_nothing` |

### Lines before and after

| What | Before (run 2's end, `13fca916`) | After (this round) |
| --- | --- | --- |
| `fsutil/save.rs` (the file) | 2366 lines = 1494 mechanism + 871 tests inline | 1535 lines mechanism; the 907 lines of tests moved to `fsutil/save/tests.rs` (same module path) — the file is 35 % shorter |
| `save.rs` mechanism alone | 1494 | 1535 (+2.7 % — level, see below) |
| `fsutil.rs` | 810 | 918 (+108: the F9 `\\?\` form, the second-error test hook, re-exports, the F9 test) |
| `workdir.rs` | 1340 | 1403 (+63 net: F12 `move_set_aside_out`, the `leftovers()` skip, tests) |
| `app_project.rs` save parts (named functions, brace-matched) | 312 | 465 (+153: rule 8's raw judgment, F13, F3 — behavior the brief added) |

Deleted from the mechanism: `supersedes` and the clearing of superseded folders, carried removals,
the order among several records, the four-way record reading, `RemoteRule`/`lock_file_names`, the
up-front classification of all folders, `clear_superseded`, `has_pending_save`, the
probe-parameterised settle/read-only variants, `SwapStop`/`SwapEnd`, `staged_bad_refusal`. What
replaced them (rules 3 and 4): `Stop`, `classify_dest`/`classify_file`/`decide`,
`swap_forward`/`place_file`/`remove_file`, `finish_files`/`goback_files` (one shared put-back path
for the running save's error and the settle), `set_aside`, `certify_read_only`.

Honest conclusion: the design is clearly smaller in **states and code paths** — one record at a
time, no `supersedes`, no carried removals, no record order, no four record states, no owner
registry — and `save.rs` the file is 35 % shorter. The mechanism alone is **level** in lines
(+2.7 %): rule 4's per-file finish/put-back decision is more thorough than the old record-trusting
finish, and it replaced the deleted machinery one-for-one in line terms. The app's save parts grew
because rules 8, F13 and F3 are new behavior the brief asked for (the old refusal paths they
replace were smaller). The brief's "clearly shorter" is therefore met for the file and the state
space, not for the mechanism's line count; the numbers above say so plainly.

### Tests

- The three matrices in `fsutil/save/tests.rs` stop or fail **every hooked operation** of the
  library save path: `a_save_killed_at_every_operation_then_opened_is_wholly_old_or_wholly_new_never_mixed`
  (a killed process at every operation, then open: wholly old or wholly new, never mixed),
  `an_error_at_every_operation_leaves_the_disk_byte_for_byte_the_old_one_and_the_next_save_works`
  (an error at every operation while the program runs: the disk is byte for byte the old one, the
  next save works, nothing is left over), `a_second_error_while_going_back_then_open_is_wholly_old_or_wholly_new`
  (a second error during the put-back, then open). The app repeats them at its own level
  (`interrupted_save_at_every_file_operation_opens_as_one_whole_version`,
  `a_save_failing_at_every_file_operation_leaves_one_whole_version`,
  `two_interrupted_saves_in_a_row_stay_one_whole_version`, the old-app-version-in-between cases).
- Test first: the new library tests were run against the old design before the rewrite — 6 failed
  there (the three matrices, `f1`, `f8`, the set-aside sentence), then 1, then all green. The new
  F3 app test fails with the settle removed (the old project file is read) and with the old
  discardable condition ("it holds no changes; discard it"), and is green on the fix.
- Suites on the final state (exit codes read directly, no pipes): `cargo test --release -j 4
  -p scancraft-io -p scancraft-driver -- --skip discovery` → 122 + 71 passed; `-p
  scancraft-driver-revopoint` → 217 passed; `-p scancraft` → 1009 + 1 passed, 36 ignored — all
  0 failed, exit 0. Windows: `cargo check --target x86_64-pc-windows-gnu -j 4 -p scancraft-driver
  -p scancraft-io -p scancraft --tests` → exit 0, no warnings. No Windows run and no scanner here
  (Linux measurements only).

### Replaced tests (named with the reason, per the brief)

- `a_raw_move_deletes_a_source_only_when_the_destination_has_the_same_bytes` →
  `a_raw_move_judges_an_existing_destination_by_rule_8_and_never_loses_the_only_copy`: rule 8
  replaced the refusal the old test pinned (an existing destination is judged, not refused).
- `a_save_folder_without_a_record_is_set_aside_on_the_next_open`: assertions updated to the new
  set-aside sentence (mechanism unchanged, still pinned).
- `a_record_of_a_maybe_running_program_is_not_touched` and
  `a_read_only_open_changes_nothing_and_says_what_it_found`: their crashed states are now built
  with `interrupted_save_for_test` instead of `block_replacing` — rule 3 puts a held file back at
  once while the program runs, so `block_replacing` leaves no folder any more; the old fixtures
  tested the old design's state.
- `storage.rs` `a_folder_with_a_recorded_but_not_swapped_first_save_counts_as_taken` and
  `save_memory_tests.rs` `a_pending_save_is_not_touched_while_another_app_holds_its_lock`: same
  reason — crashed states built by hand / with `interrupted_save_for_test`.

### What stays open

- No Windows run and no real scanner here; the Windows target is cross-checked with `cargo check`
  only. Errors 32/33 (sharing violations) and 5 (access denied) are handled, not exercised on
  Windows.
- The mechanism's line count is level, not shorter (see "Lines before and after"); the state space
  is what shrank.
- The app's ZIP rewrite (bundle save) and the raw-copy helper have focused regressions, not their
  own per-operation stop matrices; the library path has them.
- `add_project` reads a folder another tab of this app holds open as it is — that tab settles
  under its own lock before writing.
- ~~The record-time fingerprint of a removal target is one quick attempt (no ~2 s retry)~~ —
  resolved in run 4 (see the fourth-review section): the old content's hash is read with the ~2 s
  retries when the record is written; a removal whose target cannot be read is retried, then never
  done.
- ~~The staged-file fingerprint covers the first and last 64 KiB (plus the length); a same-length
  rewrite in the middle is caught by the place stamp only within its tolerances~~ — resolved in
  run 4: all hashes are SHA-256 over the whole content, streamed; "swapped or not" is decided from
  the staged file's existence, not from a fingerprint.
- The full operation cross is sampled per the 60 s rule; the matrices stop/fail at every hooked
  operation of the library save path, and the count depends on the scenario.
- Re-measure the tester's real 15-pass session in the app (the memory target is pinned by the
  10-pass benchmark); opening still holds every keyframe once (measured, no second copy there).

## Fourth review: eight findings fixed (run 4)

The independent review of `c5a550b2..df6e63fb` found eight faults (two high) and a not-counted one.
All are fixed. The design of the third review is unchanged — no new file kinds, no new record
states (the format stays 2); the fixes make the existing rules hold where they leaked. Commits:
`a4c4d6cc` (library), `4ff6802b` (app), plus this report.

### The findings and their fixes

| # | Finding | Fix | Pinned by |
| --- | --- | --- | --- |
| 1 high | Old and new content confused when only the middle of a file changed: fingerprints covered the first/last 64 KiB, `classify_dest` tried New first, `same_content` ignored lengths | All hashes are SHA-256 over the whole content, streamed in chunks (`sha256_file` / `sha256_waiting`; the 64 KiB `fingerprint_file` is deleted). "Swapped or not" is decided from the staged file — a rename consumes it, so New is only possible while the staged file is gone — and the staged file of a skipped optional file is kept | `a_same_length_change_in_the_middle_is_put_back_when_the_swap_fails`, `a_crash_before_the_swap_with_a_same_length_change_is_finished_and_the_change_kept` (both failed on df6e63fb), `f7b`, `f7c` |
| 2 high | One unverifiable file aborted the whole go-back and left a permanent mix; the old fingerprint was read once at record time, an empty one never counted as Old | The go-back leaves never-swapped files alone, restores every file it can and reports the one it cannot at the end (`goback_one` / `goback_removal` collect the first problem); the old content's hash is read with the ~2 s retries when the record is written, and a place that cannot be read fails the save BEFORE the record (removals: retried, then never done) | `an_old_file_that_cannot_be_read_when_the_record_is_written_fails_the_save_before_anything_is_replaced`, `a_go_back_restores_every_file_it_can_and_reports_the_one_it_cannot` (both failed on df6e63fb) |
| 3 medium | Add Project with a project-FILE path settled nothing (`recover_save` got the file) and imported a mix | `add_project` converts to the project root first (`project_root`, like `OpenTarget::of`); lock, settle and read all work on the folder, and the settle notice is shown | `f3_add_project_with_the_project_file_settles_the_interrupted_save` (failed on df6e63fb) |
| 4 low | Add Project failed for a read-only folder (the lock cannot be created) | On a permission error the save folders are only inspected (`inspect_save_folders_read_only`, writes nothing); a mix still refuses | `f4_add_project_reads_a_read_only_folder` (failed on df6e63fb: "Permission denied") |
| 5 low | A set-aside that failed was silent (one attempt, then only a log line) | `set_aside` retries briefly-held renames (Windows 5/32/33) and always returns its sentence; a save refuses to write a second record beside one that could not be disposed of (`settle_locked(for_save)`) | `a_set_aside_that_fails_still_says_the_sentence_and_never_blocks_the_open`, `a_save_refuses_when_an_existing_record_cannot_be_set_aside_instead_of_writing_a_second_one` (both failed on df6e63fb) |
| 6 low | A failed first save left the staged raw recordings in the target | Everything the attempt created (hard link, copy, free-name copy) is recorded in `RawStaged::created` and removed again when the save fails — inside `stage_raw_files` on a staging error, at the call site when the project write fails; the originals stay in staging | `f6_a_failed_first_save_leaves_no_raw_recording_in_the_target` (failed on df6e63fb) |
| 7 low | Eight protective rules had no test that can fail | One test per rule (f7a–f7h), each proven by switching the rule off once — table below | f7a–f7h |
| 8 low | Documents described the previous design | `fsutil.rs` module doc, `ui-wording.md` (the false "the scan is saved in full, but …" message is gone; the real sentences are prescribed), `open-issues.md` 4.18 (record format 2, go-back-at-once) | read |

Not counted, also fixed: after "saved" was reported, a failed clean-up must never let a later open
undo that save — `decide` treats a record whose project file verifiably holds the new content as
committed and never puts it back (`a_finished_swap_whose_clean_up_failed_is_never_put_back_by_a_later_open`,
failed on df6e63fb).

### Question E (leftover code)

- `Holder` / `read_holder` in `lock.rs`: still used inside `lock.rs` (acquire, take_over, holder,
  check_not_held_by_other) — kept, visibility narrowed to private.
- `remove_record_retry` repeated the first step of `cleanup_with_retry`: both now share
  `remove_record_once`.
- Rule 8's free-name branch: kept (rule 8 requires it; it is reachable when a previous failed save
  or another project left a recording of other content at the destination). Its side effects are
  fixed: `SaveInput::write` snapshots the shared capture records and puts `raw_main` / `raw_rgb`
  and the per-session `raw_file` / `raw_rgb_file` back when the save fails (a removed free-name
  copy is never referenced), `apply_raw_rename_to_meta` renames the per-session files too, and on
  success the open tab's pass fields are pointed at the free names as well
  (`JobResult::Saved.raw_renames`), so the next save names the same files.

### Finding 7: the rules and their switch-off proofs

Each rule was switched off alone, its test run, and failed; the file was restored after every run:

| Rule | Test | What was switched off | Result |
| --- | --- | --- | --- |
| 7a never overwrite a changed place (stamp + whole hash) | `f7a_the_swap_overwrites_no_place_that_changed_meanwhile` | the hash check (stamp alone) | FAILED as required |
| 7b staged-file check before placing | `f7b_the_swap_places_no_staged_file_that_is_not_whole` | the check | FAILED as required |
| 7c New only with the whole-content hash | `f7c_a_same_length_rewrite_of_a_swapped_file_is_not_the_new_content` | length alone accepted as New | FAILED as required |
| 7d optional-file branch keeps the staged file | `f7d_an_optional_file_that_cannot_be_placed_keeps_its_staged_file` | the error propagated | FAILED as required |
| 7e record path check | `f7e_a_record_path_outside_the_project_is_never_written` | the path check (a finishable `../` record writes outside the project) | FAILED as required |
| 7f newer-format refusal | `f7f_a_newer_record_format_refuses_and_stays` | the NewerFormat arm | FAILED as required |
| 7g read-only refusal of a damaged record | `f7g_the_read_only_look_refuses_a_damaged_record` | the Damaged arm | FAILED as required |
| 7h no save while a recorder is active | `f7h_a_save_refuses_while_a_recorder_is_still_active` | the `require_recordings_final` call in the folder-save path | FAILED as required |

### Test-first evidence (findings 1–6)

- Library (findings 1, 2, 5, not-counted): the seven new tests ran on unfixed `df6e63fb` —
  "FAILED. 27 passed; 7 failed"; with the fixes the whole scancraft-io suite is green.
- App (findings 3, 4, 6): the three tests ran with the app fixes stashed (`df6e63fb` app code,
  fixed library) — "FAILED. 0 passed; 3 failed" (f3: the save folder stayed and the mix was
  imported; f4: "Could not add the project: … Permission denied"; f6: the staged recording stayed);
  with the fixes all four new app tests pass ("ok. 4 passed; 0 failed").

### Lines before and after (run 4)

- `crates/scancraft-io/src/fsutil/save.rs`: 1535 → 1701 lines. The growth is the whole-content
  hashing, the go-back that continues past one bad file, the set-aside sentences and the
  committed-check; removed in exchange: the 64 KiB `fingerprint_file` / `fingerprint_waiting`, the
  duplicated record-removal step, the single-attempt old-fingerprint read.
- `apps/scancraft/src/app_project.rs`: 4071 → 4201 lines (the created-file bookkeeping, the
  capture-record snapshot/rollback, the add_project root conversion and read-only fallback).
- Tests: `save/tests.rs` 907 → 1326, `save_recovery_tests.rs` +153 (15 new tests in all).

### Windows check list (no Windows machine here; reading + cross-check only)

1. Held-file retries on the swap, go-back and set-aside renames: errors 5/32/33 are retried about
   two seconds — the `cfg(windows)` arms in `swap_rename` / `rename_replace` / `set_aside` need one
   live held-file run on Windows.
2. The read-only-folder Add Project fallback needs an ACL-denied folder on Windows (the read-only
   attribute is ignored for folders); the chmod-based test is effectively cfg(unix).
3. Long paths (>260 characters): every hand-made Windows call goes through `verbatim_wide` (the
   `\\?\` form) or `std::fs` — unchanged this round; worth one live long-path save.
4. `cargo check --target x86_64-pc-windows-gnu --tests` passes (see Verification).

### Two faults the final verification round caught (fixed before pushing)

The first full-suite run of this round failed two app tests that had passed on `df6e63fb`; both
were real faults of the run-4 changes, found by the tests, fixed and re-verified:

- **The capture-record snapshot locked every pass.** `SaveInput::write` snapshotted all passes'
  shared capture records up front (to roll a free name back on failure), so a save blocked on a
  running pass's record before it had staged the earlier passes — `a_save_does_not_put_older_
  capture_files_over_the_workers` failed ("the save prepares its files"). Now only the records a
  free name actually points at (`raw_renames`) are snapshotted; with no renames nothing is locked
  and the save behaves exactly as before.
- **An unreadable removal target was skipped silently.** `make_record` gave a removal whose
  content could not be read an empty hash, so the swap treated it as unverifiable, skipped it with
  only a log line and the save claimed success — the app's fail matrix caught it at
  `removeout fail=76`: both saves reported Ok, `outputs/merged.ply` stayed, no record was left to
  finish the removal, and the open showed no whole version. Now such a target refuses the save
  BEFORE the record, like a file's old content (finding 2's rule; rule 7: a save says "saved"
  only when its own swap has finished). Pinned by the new library test
  `a_removal_target_that_cannot_be_read_when_the_record_is_written_fails_the_save_before_
  anything_is_replaced`, proven by switching the rule off (the test failed, exit 101), and by the
  app matrix itself.

### Verification (run 4)

All on the final code, `CARGO_INCREMENTAL=0`, `--release -j 4`, tests with `-- --skip discovery`,
exit codes read from the logs:

- scancraft-io: `test result: ok. 137 passed; 0 failed`, exit 0 (129 before this round + 7
  finding-7 tests + the removal-target test of the verification round; the 7 finding-1/2/5/
  not-counted tests are included in the 129).
- scancraft-driver: `test result: ok. 71 passed; 0 failed`; scancraft-driver-revopoint:
  `test result: ok. 213 passed; 0 failed; 3 ignored`; exit 0.
- scancraft (app): `test result: ok. 1013 passed; 0 failed; 36 ignored`, exit 0 (+4 new tests
  f3/f4/f6/f7h; the first full run of this round had 2 failures — the two faults of the section
  above — both fixed and re-run green).
- Windows cross-check: `cargo check --target x86_64-pc-windows-gnu -j 4 -p scancraft-driver
  -p scancraft-io -p scancraft --tests`, exit 0. (The first run failed: the new removal-target
  test used `std::os::unix::fs::PermissionsExt` without a gate; it now carries `#[cfg(unix)]`
  like the existing chmod-based finding-2 test — chmod has no meaning on Windows, where the
  behaviour is covered by the check list above.)
- The two faults of the verification round were found by the app suite itself: first full run
  `1011 passed; 2 failed` (exit 101), after the fixes `1013 passed; 0 failed` (exit 0).

## Second review: five findings fixed (run 5)

The second independent review (range `df6e63fb..5508bacb`) found the eight run-4 faults fixed and
the branch ready for a test build, with five smaller points. They were fixed in the brief's order
A, B, D, C, E, then the accompanying items (two texts, an unused `mut`, the one condition without
a failing test). Commits: A `41685f2b`, B `90605245`, D `8f6d01b5`, C `72cee927`, E `10194b7e`,
F (texts/mut/staged_gone) `db9052c7`.

### A — a failed save whose record is kept keeps the recordings it staged (medium)

`app_project.rs`: the three write-error arms (bundle over an existing bundle, first bundle save,
folder save) ran `staged_raw.remove_created()` / `remove_copies` on every error — including "the
record of this save is kept", whose swap a later open may finish and whose finished project names
those very files. The new helper `remove_staged_unless_record_kept` keeps them when a save record
is still there (a save settles older records first, so a record found after a failed write is this
save's own) and removes them only when no record survives (finding 6 of run 4).
Test `a_a_failed_save_with_a_kept_record_keeps_its_staged_raw_recording` (cfg(unix), two-pass
chmod-timing scenario: the swap fails on pass 2, the put-back fails too, the record is kept):
failed on the unfixed code (the recording was removed, exit 101), passes with the fix.

### B — the put-back leaves never-swapped files alone (low)

`save.rs::goback_one` reported failure for files it never swapped (a held or foreign-written place
of a file whose staged copy still exists), which kept the record and let a later open publish — or
warn about — a save that was reported failed. Now: while the staged copy is still there and whole,
the place was never replaced — an empty place falls through (a crash between the two renames must
be restored), a present place is left alone and nothing is said about it; a place that cannot be
looked at keeps the record (the safe side). Tests
`b_goback_leaves_a_never_swapped_file_alone_even_when_its_place_cannot_be_read` (cfg(unix),
chmod 000) and `b_goback_leaves_a_foreign_written_place_of_a_never_swapped_file_alone`: both
failed pre-fix with the expected messages, pass post-fix.

### D — the settle's sentences survive a failed save (low)

What settling an earlier interrupted save did was dropped when the save then failed: only the
save's own error reached the user, and the next open said nothing about the folder already set
aside. Now every error after the settle carries its notices: in the library `save_set` wraps all
post-settle error paths (`with_settled_notices`: the refusal, the project-file name, the path
check, the save-folder creation, the run itself); in the app `with_recovery` covers both save
arms' error returns (the copy steps, the raw staging, the write) and `recover_save`'s refusal.
Tests: library `d_a_failed_save_carries_the_settle_notices` (failed pre-fix with only "No space
left"); app `d_a_failed_save_says_what_the_settle_did` (folder arm) and
`d_a_failed_bundle_save_says_what_the_settle_did` (bundle arm) — both failed on the pre-D code
with exactly the review's message (the save error without the two-saves sentence), pass fixed.

### C — Add Project accepts what Open accepts (low)

`add_project` found the project root with `project_root` alone, so a folder whose project file is
not in place (a crash between its two renames, an interrupted first save) was refused as holding
no project while Open settles and reads the same folder; and a lock failure on a read-only
filesystem (`ErrorKind::ReadOnlyFilesystem`, write-protected media) was refused because only
`PermissionDenied` was handled. Now `add_project` uses `storage::OpenTarget::of` — the one way
Open finds the root, no second way — and the new `lock_read_only` matches both error kinds and
takes the read-only look. Tests: `c_add_project_settles_a_folder_whose_project_file_is_not_in_place`
(two scenarios: a crash between the project file's renames; an interrupted first save) failed
pre-fix with "holds no ScanCraft project (no .scancraft file)"; `c_a_read_only_filesystem_
lock_failure_takes_the_read_only_look` (portable unit test of the error-kind mapping). The
EROFS→`ReadOnlyFilesystem` mapping was verified on this machine with a standalone probe on a real
read-only tmpfs mount (os error 30, for `File::create` and `OpenOptions::create_new` — what
`LockFile::create` uses); an end-to-end add on a read-only mount was not run (a committed test
cannot mount; the arm has the same shape as the f4 `PermissionDenied` arm, which is tested
end-to-end).

### E — saving large projects: hash while writing, re-read only on change (low, performance)

The review measured record+hash+swap at 4.3 s (first save) and 10–13 s (over an existing one) on a
3 GB project: staged and old files were each hashed twice (record, then swap), about 12 GB read.
Now:

- A staged file is hashed **as it is written**: `OutFile` carries a `Sha256` within a save (the
  plain temporary-file arm does not), `AtomicFile::finish` passes the digest to
  `register_written`, `Set.files` carries it, and `make_record` uses it — reading a staged file
  back only for a record without one (the test-built records). `project_new_sha256` comes from the
  recorded entry. Only the bytes that reached the file are hashed (partial writes, the test hook's
  short writes, the final buffer flush in `finish` all go through `OutFile::write`).
- The swap re-reads a place's old content **only when its stamp may have changed** since the
  record: `stamp_proves_unchanged` = same length, exactly the same `mtime_ns`, and a sub-second
  component. Whole-second stamps may come from a coarse file system (FAT rounds to 2 s, some
  network drives to 1 s), where a same-length write inside one slot leaves the stamp unchanged —
  there the safe side re-reads the content instead of skipping it.

Measured on a synthetic 2.93 GiB project (15 files × 200 MiB, Xeon with SHA-NI, 4 cores, Linux
overlay fs, release; temporary example `save_bench.rs`, not committed — method and command in the
run's result file):

| Round | Before (clean `5508bacb`) | After (two runs) |
| --- | --- | --- |
| first save, total | 8.27 s | 6.45–7.29 s |
| first save, write phase | 4.42 s | 4.64–5.14 s (now includes the hashing) |
| first save, record+hash+swap | 3.85 s | 1.80–2.15 s |
| save over existing, total | 11.95 s | 10.51–11.88 s |
| save over existing, write phase | 4.02 s | 5.33–5.42 s |
| save over existing, record+hash+swap | 7.93 s | 5.19–6.47 s |

What still reads, deliberately: the record reads every old file once (its hash is needed for any
later put-back), and the swap still re-verifies every staged file (rule 3, pinned by f7b). The
bench's second round also verified the written hashes end to end: 15 × 200 MiB staged files were
re-hashed at the swap against the record's written digests and matched.

Residual risk, said plainly: a deliberate `utimes` forgery, or a same-length write inside one time
slot on a sub-second-but-coarse file system, is not noticed at the swap when the stamp proves
unchanged — the swap then replaces the file as if it were unchanged. (An earlier wording of this
paragraph said the put-back's old-copy hash check would then refuse loudly; that is true only when
a later file fails and the put-back runs — the old copy in `old/` is then the foreign content and
the hash check does refuse, record kept. On a successful swap no put-back runs and the file is
simply replaced; corrected in run 6.) Crash-recovery classification (`classify_dest`, `finish_files`) always re-hashes on
a loose stamp match — unchanged. The foreign-write protection holds: f7a (a same-length foreign
write between record and swap) still stops the swap, and the new tests pin both halves of the
gate — `e_the_swap_rereads_a_place_only_when_its_stamp_may_have_changed` (cfg(unix): on a
fine-timestamp file system a chmod-000 place with an exactly unchanged stamp does not stop the
swap; this half failed on the unfixed code with the unreadable error; on a coarse file system the
safe side re-reads and the held file stops it) and
`e_a_place_whose_stamp_changed_is_reread_and_accepted_when_the_content_is_old`.

### The accompanying items

- The two texts that said an unfinished swap exists "only after a crash or a power loss"
  (`fsutil.rs`, `save.rs` module docs, and the same sentence in `docs/architecture/ui-wording.md`)
  now say: after a crash or a power loss, **or when a running save could not put its files back
  either** — which is when a record is kept while the program runs.
- The unused `mut self` removed from `SaveInput::write` (`app_project.rs`).
- The `staged_gone &&` condition in `classify_dest` had no test that fails without it. Added
  `staged_gone_a_place_is_new_only_when_the_staged_file_is_gone`: old and new project file
  byte-identical, the project file never swapped (staged copy still present), one staged data file
  lost, one file hand-swapped — the settle must put the save back (wholly old disk), not set the
  folder aside. Switch-off proof: with `staged_gone &&` removed the identical project file
  classifies as New, counts as committed, and the folder is set aside with the two-saves sentence
  — the test fails (exit 101, message captured); with the condition restored it passes. The
  condition stays.

### Verification (run 5)

All on the final code (`db9052c7` plus this report), `CARGO_INCREMENTAL=0`, `--release -j 4`,
tests with `-- --skip discovery`, exit codes read from the logs:

- scancraft-io (all targets): `test result: ok. 143 passed; 0 failed; 0 ignored`, exit 0
  (run 4's 137 + the run-5 tests: B×2, D×1, E×2, staged_gone×1; the A/D/C app tests live in the
  app suite).
- scancraft-driver: `test result: ok. 71 passed; 0 failed`; scancraft-driver-revopoint:
  `test result: ok. 213 passed; 0 failed; 3 ignored`; exit 0.
- scancraft (app): `test result: ok. 1018 passed; 0 failed; 36 ignored`, exit 0 (+1 passed in the
  second test binary) — run 4's 1013 + the five new app tests (A×1, D×2, C×2). This full run also
  compiled the `mut self` removal and the E changes in the app's dependency tree.
- Test-first / switch-off evidence (all exit 101 on the unfixed code, logs kept in the run's
  result file): A `/tmp/r5-A-testfirst-genuine.log`, B `/tmp/r5-B-pre.log`, D library
  `/tmp/r5-D-pre.log`, D app `/tmp/r5-prefix-D.log` (both arms, the review's exact message), C
  `/tmp/r5-prefix-C.log` ("holds no ScanCraft project"), E `/tmp/r5-E-pre.log` (the no-reread
  half), staged_gone switch-off `/tmp/r5-F-stagedgone-off.log` (set aside with the two-saves
  sentence instead of put back).
- E benchmark: method — temporary example `crates/scancraft-io/examples/save_bench.rs` (deleted
  before committing; it timed `save_set` and the in-closure write phase on a synthetic project of
  15 × 200 MiB files, `./target/release/examples/save_bench <dir> 200 15`, two rounds: first save
  into an empty target, then over the existing one). Before: clean `5508bacb`. After: the E commit.
  Numbers in the table above. Peak disk during round 1 ~6 GiB.

### Windows (no Windows machine here)

- Cross-check: `cargo check --target x86_64-pc-windows-gnu -j 4 -p scancraft-driver -p
  scancraft-io -p scancraft --tests`, exit 0, no errors.
- What must be checked on a real Windows machine (unchanged from run 4, plus the new paths):
  errors 32/33 (sharing violations) and 5 (access denied) on the swap renames and the set-aside
  rename — the retry loops cover them by reading; a lock failure on write-protected media now
  takes the read-only look (`ReadOnlyFilesystem` — on Windows this is ERROR_WRITE_PROTECT,
  untested here); the E stamp gate on NTFS (100 ns time stamps: a foreign write changes
  `mtime_ns`, so f7a's protection holds; a whole-second stamp never skips the re-read); long paths
  (`\\?\` form) untouched by this round.

## Third review: three points fixed (run 6)

The third independent review found the saving ready for a test build and three low points, all in
error paths. Each fix has a test seen failing first on the unfixed code (`e9a4540f`); the logs are
named below.

### Point 1 — errors after the settle lost its warning (app, `app_project.rs`)

- Bundle arm: after `input.write` succeeded, a failing `work.save` / `work.save_as` returned
  through `?` and dropped `write_note`, so the settle's warning ("may hold files of two saves")
  never appeared. It now goes with the error (`with_recovery`). Test
  `r6_a_bundle_save_error_carries_the_settle_warning` (the bundle's folder read-only, so the
  bundle write fails after the project write into the working folder succeeded): pre-fix only
  "Could not save the bundle: File IO error: Permission denied"; post-fix the warning is there and
  the next save works.
- Add Project: the read after the settle failed and dropped `notice`. Now
  `JobResult::Failed(with_recovery(e, &notice))`. Test
  `r6_add_project_read_error_carries_the_settle_notice` (a pass file without read permission, which
  the record does not cover, so the settle itself is unaffected): pre-fix only "Could not add the
  project: ..."; post-fix the notice is there.
- Left deliberately (same shape, not named by the review, no test): the bundle arm's `work.lock()`
  error line just above the save, and Add Project's "holds no passes" arm.

### Point 2 — the put-back's early leave-alone ignored `old/` (library, `save.rs`)

`goback_one` returned Ok whenever the staged copy was still whole and a file sat at the place —
even when this save had already moved the old file into `old/` between its two renames. A foreign
write at the place was then reported as success and the old content deleted with the folder; a
foreign deletion of a never-swapped file was reported as a failed put-back, keeping the record so
the next open published the refused save. Now the early leave-alone applies only while
`old/<path>` does not exist; with an old copy present the place is restored from it (empty place)
or reported as changed (record and old copy stay). Tests
`r6_goback_reports_a_place_written_between_the_two_renames_as_changed` (pre-fix Ok, post-fix
Changed) and `r6_goback_says_nothing_about_a_deleted_place_of_a_never_swapped_file` (pre-fix
OldLost, post-fix Ok). The kill/error matrices and the run-5 B tests are unchanged (full suite
below).

### Point 3 — the same sentence three times in one message

When the set-aside itself fails, `set_aside` pushes its sentence to the notices AND returns it as
`Failed(sentence)`, which `settle_one`/`settle_locked` turn into the refusal — so `save_set`
wrapped `with_settled_notices(refused, [the same sentence])` (twice in the library error), and the
app's `with_recovery` added it a third time. `with_settled_notices` (library) and `with_recovery`
(app) now add only what the error does not already contain (the app splits its joined string on
" · "). Test `r6_a_settle_sentence_is_not_repeated_in_the_error_that_already_carries_it` (library,
project folder read-only so the set-aside rename fails): pre-fix the sentence twice, post-fix
once. Test `r6_the_settle_sentence_appears_once_in_a_refused_save` (app, same obstacle): pre-fix
**three** occurrences in the status — the review's exact count — post-fix one.

### Wording corrected (code comment + this report)

The finding-E comment in `swap_forward` and the "Residual risk" paragraph above claimed a forged
stamp (same length, restored time) makes the put-back refuse. No put-back runs when the swap
succeeds — the file is replaced. The put-back refusal applies only when a later file fails (the
old copy in `old/` is then the foreign content and the hash check does refuse). Both texts
corrected.

### Verification (run 6)

All on the final code (`38d59063` plus this report), `CARGO_INCREMENTAL=0`, `--release -j 4`,
tests with `-- --skip discovery`, exit codes read from the logs:

- Test-first evidence, all exit 101 on the unfixed code: library `/tmp/r6-lib-pre.log` (3 failed:
  the two goback tests and the duplicate-sentence test, which showed the sentence twice), app
  `/tmp/r6-app-pre.log` (3 failed; `r6_the_settle_sentence_appears_once_in_a_refused_save` showed
  `left: 3, right: 1` — the review's exact triple).
- scancraft-io (all targets): `test result: ok. 146 passed; 0 failed; 0 ignored`, exit 0
  (`/tmp/r6-io-full.log`) — run 5's 143 + the three new library tests; the kill/error matrices and
  the run-5 B/D/E tests all pass unchanged.
- scancraft app, `save_recovery` module: `test result: ok. 28 passed; 0 failed`, exit 0
  (`/tmp/r6-app-save_recovery.log`, 52.5 s incl. the child-process matrices); `save_memory`
  module: `test result: ok. 4 passed; 0 failed`, exit 0 (`/tmp/r6-app-save_memory.log`). The three
  new app tests pass post-fix (`/tmp/r6-app-post.log`, 3 passed).
- Windows cross-check: `cargo check --target x86_64-pc-windows-gnu -j 4 -p scancraft-driver -p
  scancraft-io -p scancraft --tests`, exit 0, no errors (`/tmp/r6-win.log`).
- No Windows run, no scanner. The new obstacles are Unix permission bits; on Windows the same
  paths are reached by errors 32/33 (sharing violations) and 5 (access denied), which the retry
  loops cover by reading — worth one manual check on a real Windows machine.
