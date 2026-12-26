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
deleting whatever looks like a leftover: the journaled recovery below puts back one whole old or
new state and keeps every copy it cannot prove is redundant.

## Opening a project and Save As

Opening holds each keyframe about once — measured 141.8-142.3 MB for the 10-pass project
(before and after the change alike), which matches its keyframes' size; the reader builds each
record once and moves the vectors into the keyframes, only per-keyframe transients are copied.
There is no second copy to remove, so nothing was changed there. Save As uses the same save
path as Save, so it is fixed by the main change.

## Interrupted-save recovery: the review and what holds now

### What the independent reviews found

1. **HIGH — the first clean-up could delete the only scan.** During the two renames of a save on a
   drive without hard links, the old file can exist only as `<file>.old.tmp` and the new one only as
   `<file>.save.tmp`. A kill between them leaves the real name missing. `remove_stale_save_tmp` deleted
   both on the next open. The same happened after a failed save whose drive could not put the files
   back, and Save again deleted the old copies before writing anything. With hard links a kill left
   each file complete but the project half old and half new; the open deleted the old versions that
   could restore it.
2. **LOW — the clean-up walked into everything below the project.** It deleted a user's
   `thesis.old.tmp` and another project's leftovers in a nested folder, including after Take Over
   while the other PC could still be saving.

The first final inspection review found four more cases. Each now has a regression that was run
against the old code and failed there before the fix:

3. **HIGH — a save could unlink a still-active raw recording.** After the flush wait timed out, the
   save copied the current EOF and removed the source; an open append descriptor could write the tail
   into the unlinked inode. The existing-destination compare-and-remove branch had the same race.
4. **MEDIUM — a failed folder save followed by Save As could omit the recording.** The first save
   moved staging into folder A before its project write failed; the next save found staging empty and
   reported B saved without the raw file that its metadata named.
5. **MEDIUM — overlapping saves cleared the active-owner marker too early.** Two guards used one set
   entry; the first one to finish removed it while the second save was still running.
6. **MEDIUM — rollback accepted a third project version.** With a staged project file present, a
   current project hash outside the record selected rollback; only the new hash was refused. Recovery
   could remove the record and leave that unknown project beside old data. A missing current project
   had the same problem.

A second inspection review then found three remaining raw-file edges. Their regressions were also
executed against the unfixed code and all exited 101 before these fixes:

7. **HIGH — an append could open before its registration and then write to an unlinked source.**
   Checking the registry before the open and registering after it left an interleaving in which the
   save removed the path between those steps. A recorder now registers as *opening* before touching
   the file; every error removes that registration, and removal still takes the registry lock through
   the unlink. The deterministic regression pauses an append at that boundary and tries the removal.
8. **MEDIUM — raw staging could fail while the project was published, and an existing bundle never
   retried it.** Staging errors were downgraded to notes in all save arms, and the existing-bundle arm
   had no staging/finish phase at all. Staging is now mandatory before every project-file write in
   folder, new-bundle and existing-bundle saves; only the source-removal phase may remain as a note
   after a complete save. A retained original is retried by the next save, including Save As.
9. **MEDIUM — saved-staging cleanup treated an enumeration error as proof of absence.** A partial or
   failed directory read could therefore be followed by recursive removal of the only retained raw
   copy. Raw moves now use a fallible enumeration, cleanup keeps the folder on any error or failed
   removal, and the bundle's raw-present check also fails closed. A one-shot injected enumeration
   error pins the actual cleanup path.

A final audit then found one more last-copy path:

10. **HIGH — a failed first Save as Bundle could remove the only written copy.** The app wrote the
    project into a fresh working folder and then removed that folder when the later ZIP write failed.
    A complete working folder now stays on disk and the error names it; only a folder with no project
    file yet may be removed. `a_failed_first_bundle_save_keeps_its_written_working_folder` exited 101
    before this fix and passes afterward, reopening the retained folder with its pass and surface.

The second review also questioned the folder Save As oracle. The old folder arm did move raw files
before `input.write`, so the existing obstructed-folder regression is valid and stays; the new
staging-failure and existing-bundle tests cover the separate bundle cases without replacing it.

Earlier review rounds also found and this branch fixes: an optional legacy `project.json` after an
unchanged project file could lose its old bytes on rollback; `move_raw_files` treated equal length as
equal content; a recursive directory removal could not be settled from its journal; recovery renames
had a destination-appeared race (and Rust's Windows `fs::rename` replaces, rather than refuses, an
existing destination); a journal from this process was considered safe even while another thread was
saving; roll-forward could store the pre-recovery conflict stamp; and an unlocked read-only open could
read across a writer's renames.

### The record and the decision

- Before its first rename, a project save writes `.scancraft-save.json`: its owner, the project file,
  that file's old and new SHA-256, every written file's old and new hash and whether it is optional,
  and every scheduled removal with its old hash. After every file is placed it writes
  `.scancraft-save.done` with the same save id. The project file is renamed last. The project format
  itself is unchanged; these two extra small files do not make a completed project unreadable by an
  older version.
- **No record means touch nothing.** A name ending in `.old.tmp` or `.save.tmp` is not proof.
- While the project file is the recorded old one and its staged new file is still there, recovery
  puts **all** old copies back, so the result is the old project rather than a mix. Newer files are
  kept as `.save.tmp`. A third or missing current project is unknown and keeps the record untouched.
  Recovery renames never replace a destination that appeared meanwhile.
- A first save has no old state to restore. Recovery rolls it forward only when every required current
  or staged file matches the record; the project file goes last. Save As into a fresh folder uses this
  same path; Save As over an existing project uses rollback/completion like an overwrite.
- If the project file is the recorded new one, the save was complete (the done mark decides when old
  and new project bytes are identical). Only then can cleanup delete a journal-listed old copy beside
  a hash-verified intact current file, or finish a scheduled removal whose bytes still match the
  record. Optional files and added files have separate, conservative rules. Anything unclear keeps the
  record and stays on disk.
- A foreign owner is touched only when proven dead; a live or unverifiable owner is refused. For this
  process, a reference-counted active-save registry distinguishes another thread's active save from a
  finished one, including overlapping saves of one folder. Recovery and copy publication use atomic
  no-replace renames (`renameat2(RENAME_NOREPLACE)` on Linux and `MoveFileExW` without the replace
  flag on Windows, with verbatim long/UNC paths).

### What holds now

- Open (with the lock) and every save recover first. A verified complete old or new state can be read
  even when an unclear leftover keeps the journal; a mixed or unknown state is refused. Before Save,
  any remaining journal refuses the new save rather than overwriting its recovery information.
- Cleanup never walks looking for suffixes. It touches only paths named by this project's journal in
  the top folder, `outputs/`, or its own numbered `pass-<n>/`; unknown files, links, directories and
  nested projects stay. Obsolete colour pictures are queued individually only when they are regular
  files with the recorder's own numbered names; a journaled save never recursively removes a directory.
- Raw recordings are staged before the project-file rename by a hard link when possible, else a
  streamed copy. Staging is mandatory in every folder/bundle save arm, including an existing bundle;
  the staging originals stay until the whole save has succeeded, so a failed Save As still has every
  original and the next save retries it. Every save refuses an unfinished recorder before recovery or
  moves. A recorder registers before opening its file, the raw helper checks that registry again, and
  source removal holds its lock through the unlink. A source goes only beside a byte-identical regular
  destination; different files, links, directories and metadata errors stay. Raw enumeration is
  fallible: an error keeps the source and the saved-staging folder rather than proving them empty.
  Copy publication is no-replace and uses a unique create-new partial name per attempt; a failed
  partial is kept and a retry uses a fresh name.
- Read-only opening writes nothing. It reads a verified old state in place or a completed new state and
  says which; a split or unknown state is refused. It hashes the project-owned files that
  `load_readable` reads before and after reading (raw streams and staged copies excepted) and repeats
  the inspection, discarding the result if a writer changed anything, including a same-length change
  on a coarse-timestamp filesystem.
- The streamed writers, their byte output and the low-memory target are unchanged.
  `a_save_holds_no_second_copy_of_the_project` still passes.

### Interrupted-save matrix

Every row ran with hard links and with the no-hard-links switch, at the before and after boundary of
every hooked write, sync, link, rename and remove. After each stop the folder was opened like the app;
after each injected failure Save was tried again with the same failure, then opened and tried cleanly.
Every opened project had every pass and exactly one whole reference version, byte for byte; every
leftover was an intact old copy or a prefix of an interrupted new write. The user's similarly named
files and the nested project were checked after every case.

The operation hook is in `fsutil`, and the matrix calls `project::save_carrying`: it covers every
hooked operation of the project-folder/working-folder write, not the app's later ZIP container
rewrite or the separate raw-copy helper. Those app sequences have their own focused regressions,
including a real failed folder Save followed by Save As and an active recorder; they are not claimed
as additional stop-at-every-operation matrices.

| Scenario | What it proves | Stop matrix | Failure + retry matrix |
| --- | --- | --- | --- |
| Overwrite | Old project restored whole, or completed new project whole | 115 per link mode | 117 per link mode |
| First save | Verified roll-forward; before any record/project exists, the empty old state is kept | 95 per link mode | 97 per link mode |
| Save As | Fresh target rolls forward; the source project stays intact | 95 per link mode | 97 per link mode |
| Added pass | Added files are set aside on rollback, never deleted as "leftovers" | 141 per link mode | 143 per link mode |
| Removed output | Scheduled removal finishes only after completion and only with the recorded hash | 103 per link mode | 105 per link mode |
| Identical project JSON | Done mark, not the project hash, distinguishes completion; no done mark rolls back | 115 per link mode | 117 per link mode |

The stop counts are interrupted saves; the following uninterrupted save is checked too. The failure
counts include the two extra hook positions beyond the probed operation count. Two interrupted saves
in a row were also run at every overwrite stop, with a second stop in depth at
the late rename points, in both link modes. The read-only test checks both readable states, a split
state, a foreign lock and byte-for-byte disk equality; a separate regression test checks the
same-length content fingerprint.

**Deliberate availability limit:** a failure while writing before the journal exists can leave an
unrecorded `.save.tmp`. It is kept, and a later save refuses to truncate it; without a record the app
cannot prove which complete state it belongs to. Recovering such a file is a manual decision. This is
the safe outcome required by "when unsure, keep it", not a license to delete it.

## Tests

- The memory target is pinned by `a_save_holds_no_second_copy_of_the_project`. The review
  reproductions are pinned by `leftovers_without_a_record_stay_on_the_next_open`,
  `a_projects_temporary_files_are_not_touched_while_another_app_holds_its_lock`, the `fsutil` recovery
  tests (including active-owner and no-replace renames), the raw-move/read-only regression tests, and
  `apps/scancraft/src/save_recovery_tests.rs` (stop, failure/retry, repeated-save and read-only
  matrices). The two original review fixtures were also run against pre-fix `47480cf3` and failed
  there by deleting the files they asserted must survive. The first four final-review regressions were
  run against the code before their fixes and each exited 101: the active raw move, failed-save/Save
  As, overlapping active guards, and third/missing current project tests. The second review's append
  race, raw-staging/existing-bundle and enumeration regressions also each exited 101 before their
  fixes in test-first runs in the job sandbox. The older exhaustive byte/replacement audits keep
  every injection: after each one they recover like an open, require exactly one whole old or new
  file set, validate every retained copy and journal-listed file, and read the project. Their marker-
  map fixture now has a fixed id and timestamp, so repeated saves of one version really are byte-
  identical; the continued-recording test also replays every row after a refused save and retry.
- `CARGO_INCREMENTAL=0 cargo test --release -j 4 -p scancraft-driver -- --skip discovery`: 71 passed,
  0 failed, plus 1 doc test passed (1 pre-existing ignored).
- `CARGO_INCREMENTAL=0 cargo test --release -j 4 -p scancraft-io -- --skip discovery`: 114 passed,
  0 failed (plus one pre-existing ignored integration test).
- The focused app recovery run passed 9 tests, 0 failed: all stop/fail/repeated/read-only matrices and
  the raw staging, existing-bundle, enumeration and Save As regressions. The final first-bundle
  regression then passed on its own (1 passed, exit 0) after failing before its fix (exit 101).
- `CARGO_INCREMENTAL=0 cargo test --release -j 4 -p scancraft -- --skip discovery`: **997 passed,
  0 failed, 36 pre-existing ignored** (2 filtered), plus the end-to-end pipeline test **1 passed**,
  including all four new save-memory tests and the nine-test save-recovery suite. That full run was at
  `d3acc000`, before the final app-only first-bundle fix. A fresh full run on the final head was
  interrupted during compilation by the sandbox deadline and produced no test result; it must be rerun.
- The focused memory run passed: `a_save_holds_no_second_copy_of_the_project`, **+13.8 MB at 10 passes
  over 154 MB idle** (one pass is 12.1 MB; opening held 141.7 MB).

## What stays open

- The final head still needs a full `scancraft` test run and the Windows GNU test cross-check. The full
  app run attempted for this handoff was stopped during compilation by the sandbox deadline, before any
  test result; the previous full results above are explicitly from `d3acc000`.
- The exhaustive stop/fail hook matrix covers `project::save_carrying` through `fsutil`. The app's
  later ZIP container rewrite and the separate raw-copy helper have focused failure regressions, but
  not their own stop/fail-before-and-after-every-operation matrices in both link modes. That literal
  per-operation coverage for those two app sequences is still open; the report does not count the
  focused regressions as a substitute.
- A failure while writing before the save journal exists can leave an unrecorded `.save.tmp`. It is
  kept and a later save refuses to truncate it; without a record no automatic recovery can prove its
  state, so that file's fate is a manual decision. Failed raw copies likewise keep their unique
  partial files (a retry uses a fresh name); they cost disk space, not data.
- The tester's own case (15 real passes, 7.3 GB) should be re-measured in the real app on the
  simulator; the synthetic measurement shows the save-time extra is now about one pass instead
  of two copies of everything, but a real project's clouds are bigger than the synthetic ones.
- `write_rgb_keyframes` still reads the old JPEG files transiently to compare them (one
  keyframe at a time, not the whole project).
- The mask's position codes are now computed while streaming, but the mask bitmap itself is
  still built per mask (one pass at a time).
- Opening a project still holds every keyframe once (needed to show and to keep scanning);
  that is the idle memory, not the save's extra.
- The measurements are from Linux. At `d3acc000`, before the final app-only first-bundle fix,
  `CARGO_INCREMENTAL=0 cargo check --target x86_64-pc-windows-gnu -j 4 -p scancraft-driver -p scancraft-io -p scancraft --tests`
  **passed, exit code 0**. This included the test code, the `cfg(windows)` memory reader and the
  `AtomicFile` drop order. The final head still needs that cross-check rerun; no Windows run was made here.
