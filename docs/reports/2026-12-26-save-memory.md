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

## Interrupted-save recovery: the fault, and the design that replaces it

### The fault the reviewer refused

The first version of this branch recovered an interrupted save from a hash record of *all* files
(`.scancraft-save.json` + `.save.tmp` / `.old.tmp` copies, rollback, a done mark, a decision
table — about 1,200 lines of rules in `fsutil.rs`). It protected the files, but a staged file has
the fixed name `<file>.save.tmp` and is opened with `create_new`, so **whatever leaves one behind
blocks every later save of that project until the user finds and deletes files by hand**:

- the drive runs full while saving (the most common failure): the staged files are kept, they even
  keep the drive full, and after the user has made room Save fails with "is still there from an
  earlier interrupted save";
- the PC loses power or the app is killed while the files are being written (the longest part of a
  save): there is no record yet, the files stay, Save is refused for good;
- after a rollback the newer files are kept as `*.save.tmp`: Save is refused again.

The fail matrix accepted these refusals as "a successful safety outcome". They are not: **a user
must always be able to save again.** The two fault tests (`save_again_after_a_full_drive_works_without_deleting_anything`,
`save_again_after_a_save_killed_while_writing_works`) were run on that branch first and failed
there with exactly that refusal; they pass now.

### The design now

A save writes the whole new set first, then swaps it in; an interrupted swap is only ever
*finished*, never undone (`crates/scancraft-io/src/fsutil/save.rs`):

1. The save makes a folder of its own in the project folder, `.scancraft-save-<id>/` (unique id,
   `create_dir`, never reused), and writes every new file there under its relative path, each
   synced. Nothing in the project is touched yet. Raw recordings are **not** copied into the save
   folder a second time — they are linked or copied into the project before the save, as before.
2. When all files are complete it writes a small record into that folder (temporary name, sync,
   rename to `commit.json`): format number, the relative paths and byte lengths of the new files in
   the order they are put in place (project file last), which are optional, the paths to remove
   afterwards, the owner (as in the lock), and the SHA-256 of the project file it replaces (or
   "none") and of the new one. Only the small project file is hashed — a save never reads all its
   data twice.
3. Then it puts the files in place one by one with a replacing rename, project file last, then does
   the removals, then deletes `commit.json` and `owner.json`, then the folder. Every step can be
   repeated: a staged file that is no longer there has already been put in place. A removal that
   fails stops the swap **before the record is deleted** — record and folder stay with a notice, and
   the next settle retries the removal (deleting the record anyway would lose the removal and leave
   a file of the old save beside the new one for good; the fail matrix caught exactly that).
4. On open (with the lock) and before every save, each `.scancraft-save-*` folder is looked at:
   - valid record, owner not running, project file on disk is the recorded old one (or none, as
     recorded) or the recorded new one → **finish the swap**: all files needed are complete, so
     this always gives the whole new state;
   - valid record, but the project file is a third version (an older app or another PC saved in
     between) → the folder is old news and is set aside;
   - no valid record → the swap never began, the project on disk is whole → set aside;
   - owner may still be running → nothing is touched at all; with a record the open and the save
     refuse in one plain sentence.
   "Set aside" = rename the folder once to `unfinished-save-<date>-<n>/` and tell the user in one
   plain sentence what it is and that it can be deleted when nothing is missing. It never blocks
   anything, is never read as part of the project, is not taken into a bundle and is not mentioned
   again on later opens.
5. While the app is running and a save fails: before the record is written, the data are still in
   memory and the project on disk is untouched, so the save deletes its own folder at once (the
   space is needed for the next try) and reports the error — the next Save starts fresh. During the
   swap (a file held by another program, the drive dropped out), record and folder stay and the
   error says in one plain sentence that the scan is saved in full but `<file>` could not be put in
   place and that saving again (or opening) finishes it. The next Save first finishes the old one,
   then writes its own; Save As to another folder works the whole time.
6. A first save and Save As are the same case (old project "none", or the project that is
   overwritten). No second set of rules.
7. Read-only opening writes nothing: without a record it opens as usual; with a record whose files
   are partly in place it refuses in one plain sentence (opening normally finishes the save);
   where nothing was replaced yet, or the project file is already in place, it reads the whole
   state that lies on disk and says so.

### What an interruption leaves at each point

| Where the save stops | What is on disk | What the next open or save does |
| --- | --- | --- |
| While writing the files (before the record) | Project untouched; folder without a record | Folder set aside; the save starts fresh (a failure in the running app deletes its own folder at once) |
| While writing the record | As above (no valid record yet) | As above |
| During the swap, before the project file | Old project file, some new files in place, record + folder | Swap finished → the whole new state |
| After the project file (removals, clean-up) | New project file, record + folder | Clean-up finished → the whole new state, folder gone |
| An older app saved in between | Third project version + the folder | Folder set aside; the disk state is left as it is |
| Record of a program that may still be running | As the swap left it | Nothing touched; open and save refuse with one sentence |
| A staged file with the wrong length | Nothing placed yet → project whole | Folder set aside; partly placed → the open says what is damaged |

### What is kept from the reviewed branch

The streamed writing, the low memory (`a_save_holds_no_second_copy_of_the_project`), the files byte
for byte as before, raw recordings linked or copied before the project file with their originals
removed only after the whole save succeeded, the recorder that registers before it opens its file,
a failed first Save as Bundle keeping its written working folder, and the rule that the user's own
files and nested projects are never touched — all kept, with their tests. The raw-recording review
findings of the earlier rounds (append race, mandatory staging in every save arm, fallible
enumeration, retained working folder) still hold; their regressions are unchanged. What is removed
is everything the old recovery needed: the hash record of all files, `.old.tmp`,
`keep_old`/`Before`, rollback, the done mark, the decision table, the operations only they needed,
and their tests. `atomic_write` of a single file outside a save is unchanged, with its own
temporary name.

### Lines before and after

- `crates/scancraft-io/src/fsutil.rs` at the base (`e1ad`): 2,694 lines (1,334 of them code before
  the tests; the recovery rules alone were about 1,200). Now: `fsutil.rs` 800 lines (475 code) plus
  the new module `fsutil/save.rs` 1,080 lines, of which the mechanism before its tests is 713 lines
  (539 code, 124 doc comments) and the unit tests 367. Together 1,880 lines against 2,694, and the
  recovery mechanism itself is about 600 lines of code against the ~1,200 rules it replaces. The
  brief's aim of under 400 lines for the mechanism was not quite met (539 code lines); what is
  clearly met is that the result is far smaller than what it replaces and does not block saving.
- Removed: `SaveJournal`, `SAVE_JOURNAL_FILE`/`SAVE_DONE_FILE`, `recover_interrupted_save`,
  `inspect_interrupted_save`, `SaveInspection`, `StagedSet`, `all_or_nothing`, `Before`/`keep_old`,
  the active-save registry, `staged_name`, and their tests.

### The matrix now

`apps/scancraft/src/save_recovery_tests.rs` keeps the old frame: a child process killed at the
before/after boundary of every hooked file operation (exit 86), and an injected failure at every
one, for overwrite, first save, Save As, added pass, removed output and unchanged project file —
with replacing renames only (the hard-link dimension is gone; there are no links any more), and
with an app version in between that saved without knowing the record. After **every** single case:
the open gives every pass, complete, all files of one and the same save, **and then a clean Save
succeeds, always, without the user deleting anything**, and leaves exactly the files of that save
(plus set-aside folders, which it never touches). No branch of a test accepts a refused clean save.
Two interrupted saves in a row, a save on another thread of the same project, a record of a running
program, a third project version, a damaged `commit.json`, a staged file with the wrong length, a
file held by another program (`block_replacing`) and the read-only open are covered too. Small
passes, no sleeping, no dependence on time.


## Tests

- The two fault tests were run on the refused branch first (commit `a54a3a84`) and failed there
  with exactly the refusal the reviewer named — `save_again_after_a_full_drive_works_without_deleting_anything`
  and `save_again_after_a_save_killed_while_writing_works`; they pass now. The matrices in
  `apps/scancraft/src/save_recovery_tests.rs` stop the child before and after **every** hooked file
  operation and fail at every one, for overwrite, first save, Save As, added pass, removed output
  and unchanged project file, with an app version in between that saved without knowing the record;
  after every single case the open gives one whole version and **a clean Save succeeds, always**,
  leaving exactly that save's files plus untouched set-aside folders. Timings on this machine:
  stop matrix 4.9 s, fail matrix 5.1 s, and the whole save group (both matrices, the in-between
  matrices, two interrupted saves in a row, a save on another thread, a running owner, the
  read-only open, a wrong-length staged file, a damaged record, a third project version, a held
  file, the raw staging and bundle regressions) 85 tests in 24 s. Small passes, no sleeping, no
  dependence on time.
- `CARGO_INCREMENTAL=0 cargo test --release -j 4 -p scancraft-io -- --skip discovery`: **101 passed,
  0 failed**, including the new `fsutil::save` unit tests (set-aside, finish-the-swap, a failed
  removal keeps the record, wrong length, damaged record, running owner, read-only inspection).
- `CARGO_INCREMENTAL=0 cargo test --release -j 4 -p scancraft-driver -p scancraft -- --skip discovery`
  on the final head: scancraft **1003 passed, 0 failed**, 36 pre-existing ignored, 2 filtered
  (613 s), the end-to-end pipeline test 1 passed; scancraft-driver **71 passed, 0 failed** plus 1 doc
  test; exit code 0.
- The first full app run after the rewrite found three tests still written against the old
  machinery. All three were fixed without loosening any assertion, and one of them had been passing
  on the old branch by accident:
  - `a_cancelled_card_save_leaves_no_mark_on_the_next_direct_save` built its second project by
    adding pass id 1 to an app that already held pass id 1, so the save had to write `pass-1/*`
    twice and failed. On the old branch the failed save **kept** its staged `.save.tmp` files and
    `occupied()`'s fallback saw a `pass-1/` folder with files in it, so the conflict question
    appeared and the test passed for the wrong reason. The fixture now makes each project with its
    own app and asserts the second save succeeded; every assertion of the test is unchanged.
  - `a_read_only_check_hashes_the_files_it_reads_not_the_raw_streams` used `.old.tmp` names for
    "staged copies"; staged copies now live in `.scancraft-save-<id>/`, and the fixture uses one.
  - `a_save_does_not_put_older_capture_files_over_the_workers` waited for the old
    `capture.json.save.tmp` name; it now waits for the staged record inside the save folder. The
    property it pins (a worker that outlasts the wait keeps its newer capture record) is unchanged.
- The memory target is pinned by `a_save_holds_no_second_copy_of_the_project` (+13.8 MB at 10 passes
  over 154 MB idle, measured on the reviewed branch; the streamed writing is unchanged).
- Windows cross-check: `CARGO_INCREMENTAL=0 cargo check --target x86_64-pc-windows-gnu -j 4 -p
  scancraft-driver -p scancraft-io -p scancraft --tests` **passed, exit code 0** (the mingw target
  and toolchain were installed in the sandbox for it; the dep-info files confirm the app's test
  sources — save_recovery_tests.rs, audit_tests.rs, review_tests.rs, save_memory_tests.rs — and
  `fsutil/save.rs` were among the checked units).

## What stays open

- The brief's aim of under 400 lines for the mechanism was not quite met: `fsutil/save.rs` is 539
  code lines before its tests (713 with doc comments), against the ~1,200 lines of rules it
  replaces, and `fsutil.rs` itself went from 2,694 to 800 lines. The result is clearly smaller and,
  unlike what it replaces, never blocks saving.
- Drive full is tested in the suite with the write-limit switch (`fail_writes_after`): a real
  tmpfs or loop file needs root and is Linux-only, which cannot be a repository test (the suite
  must run on Windows too). The switch fails the same write operations a full drive fails, and the
  fault test makes room and saves again. The real thing was also demonstrated once in the sandbox
  (not committed): an 8 MB tmpfs, a filler file leaving ~1.5 MB free, a save whose set is 3 MB —
  the write failed with the real `No space left on device (os error 28)`, the failed save had
  deleted its own folder at once (the project folder held only its old `pass-1/`, no
  `.scancraft-save-*` left over), and after removing the filler the same save succeeded and left
  exactly its own files.
- The exhaustive stop/fail matrix covers `project::save_carrying` through `fsutil`. The app's later
  ZIP container rewrite and the separate raw-copy helper have focused failure regressions, not
  their own per-operation matrices (a pre-existing open item, unchanged by this redesign).
- A read-only open refuses a partly-swapped state in one plain sentence instead of reading the
  staged files out of the save folder (the brief allowed "or, if that is not simple, refuse");
  opening normally finishes the swap.
- The tester's own case (15 real passes, 7.3 GB) should be re-measured in the real app on the
  simulator; `write_rgb_keyframes` still reads old JPEG files transiently to compare them; the mask
  bitmap is still built per mask; opening still holds every keyframe once (idle memory, not the
  save's extra).
- The measurements are from Linux; the Windows GNU cross-check passed (exit code 0, see Tests), but
  no Windows run and no real scanner were made here.
