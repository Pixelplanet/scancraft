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

## Review fixes: the eight interruption flaws (branch `agent/j-20261226-113236-2cf8`)

An independent review of the design above found eight cases where an interrupted save can still
lose scans or mix two saves; each was confirmed in the code and fixed test-first on
`agent/j-20261226-113236-2cf8` (base `128f4b21`). Two rules decide every doubtful case, and are
now written at the top of `fsutil/save.rs`: **(a)** a file is only replaced or deleted by the
clean-up when it is certain that this belongs to the interrupted save — otherwise nothing is
deleted; **(b)** the user can always save again and open the project again — no state blocks for
ever. The record format keeps one version number (`COMMIT_FORMAT = 1`; the code was never
released, so the format changed freely).

| # | Test (failed on the code as it was) | Fix | Stays open |
| --- | --- | --- | --- |
| 1 | `an_unreadable_record_refuses_and_touches_nothing`, `an_unreadable_project_file_refuses_instead_of_third_version`, `an_unreadable_owner_file_refuses`, `an_unreadable_staged_file_refuses_the_finish`, `a_damaged_record_is_set_aside_and_kept`, `a_newer_format_record_refuses` (all `fsutil/save.rs`) | `read_commit` answers four different things (`RecordState::{Absent, Unreadable, Damaged, NewerFormat, Valid}`) instead of turning every error into `None`. Unreadable record, owner file, project file and staged-file metadata retry for about two seconds (20 ms doubling to 500 ms, 8 attempts — the `remove_waiting` pattern) and then refuse in one plain sentence, touching nothing. A damaged record sets the folder aside with a sentence that says the project may hold files of two saves and the folder must be kept until the project has been checked — never "it can be deleted". A newer format refuses: a newer ScanCraft has to open it. A folder without `commit.json` behaves as before. | The retry is per file and gives up after ~2 s by design (rule b: try again); a sync program that holds a file longer still causes a refusal, not a wrong decision. |
| 2 | `an_old_record_never_undoes_a_newer_save` (save 1's removal fails, save 2 writes the file again with a byte-identical project file), `save_folders_are_ordered_by_the_time_in_their_name`, `a_superseded_folder_without_its_record_is_set_aside_not_finished` (crash between the two clearing steps) | A record names the folders it supersedes (`supersedes`) and carries the still-open removals of the records it replaces (not its own); a settle clears superseded folders first — their record first, then the folder, so a crash between the steps is repeatable — then handles the rest; save folders are ordered by the time in their name, not by string sort. A swap that ends with a pending clean-up is carried and superseded by the next save, so after a save has succeeded no older record ever acts again. | A save that fails before its own record is written clears nothing (its data are still in memory); older records stay but cannot act wrongly (points 3 and 4 guard every file they touch). |
| 3 | `a_place_changed_by_another_program_is_not_overwritten`, `a_removal_only_removes_the_file_that_was_there`, `place_times_compare_with_a_tolerance` | The record keeps what every place held when it was written (`PlaceStamp`: length and change time) plus a fingerprint for removals; times compare with a 2 s tolerance and a difference of whole hours (1–24) counts as equal (FAT and network drives). Finishing never overwrites a place that no longer holds the recorded stamp, and a removal only removes the file that was still there; when a not-yet-filled place changed, the swap stops, the folder is set aside and the sentence says the project was saved again by another program after the interruption. Files moved in outside the record (raw
recordings) are protected the same way in their own path: linked or copied into place before the
record with no-replace and a byte-identical check on any existing destination. | A program that rewrites a file with the same length and a forged change time inside the tolerance is not detectable — accepted limit; the project file itself is hashed in full (SHA-256 old and new), so a foreign project file is always caught. |
| 4 | `a_vanished_staged_file_is_not_believed` | Files are put in place in order, and a missing staged file is believed only when no earlier non-optional file still waits **and** its place holds what was staged: length plus a short fingerprint in the record (SHA-256 over the first and last 64 KiB).
Files moved in outside the record (raw recordings) get the equivalent check in their own path: a
destination is accepted only byte-identical and never replaced, and it is re-verified byte for byte
before its source is removed. Otherwise the project file is not published: if nothing was placed yet the folder is set aside, else one sentence names the file and the next Save from the app writes everything anew and supersedes the damaged folder (which is kept, set aside) — rule (b). | The fingerprint covers the first and last 64 KiB only, so a same-length change in the middle of a large file is not detected (deliberate: a save never reads all its data twice). |
| 5 | `a_remote_owner_counts_as_gone_when_the_lock_is_held`, `a_remote_owner_read_only_depends_on_the_lock_file`, and the app test `a_record_of_a_maybe_running_program_is_not_touched` (rewritten, see below) | Settle gets the lock knowledge explicitly: a save record of another host counts as ended once this process holds the project's lock (a process registry of held locks, `lock::project_lock_held`, fed by `LockFile` and by bundle working folders). Verified that every app save path runs under the project lock (folder tabs via the tab store's lock, Save As moves the lock into the job, bundles via `WorkFolder`'s lock plus the folder marking). The read-only look holds no lock: there a remote owner is still "may be running", but only while the project's lock file still names that owner. A local process that cannot be checked stays "may be running". | The premise "a save always runs under the lock" is enforced by the app's paths and the registry; the library `project::save_carrying` itself takes no lock (documented at the function) — a future caller that saves without the lock keeps the old, conservative behaviour. |
| 6 | `a_folder_with_a_recorded_but_not_swapped_first_save_counts_as_taken` (`apps/scancraft/src/storage.rs`) | `occupied()` also counts a folder whose first save was recorded but not swapped in yet (`fsutil::save_record_may_exist`): it has no project file and no pass folders of its own, but it holds another project's data, so Save As asks the usual question (Save Anyway moves it aside as today) and the free-name proposals skip it. | None for this point. |
| 7 | `a_crash_between_the_save_record_and_project_written_is_recovered`, `a_stopped_removal_with_save_data_is_offered_for_recovery` (`workdir.rs`) | A bundle working folder that holds a save record (or one that cannot be read) is never counted incomplete and never discarded automatically: `leftovers()` offers it for recovery (dead owner + save data → `Orphaned`, checked before the closing/complete rules), `recover()` accepts it and clears a closing mark, and recovering settles the save first, then marks the folder written (`project_written` in the app's `recover_project`). Every automatic deletion was audited and guards save data: `discard`, `remove_working_folder` (thus `close`), the start-up leftover sweep's two quiet-discard arms, `delete_orphan_captures`, and the staging-folder removal in `app.rs`. | A folder already set aside (`unfinished-save-*`) deliberately does not block discard: the settle told the user what it holds, and keeping or deleting it is their decision. |
| 8 | `a_read_only_open_refuses_a_mix` (and the pre-existing `a_read_only_open_writes_nothing`) | The read-only open verifies a record with the same rules as 3 and 4 (`verify_read_only`: place stamps, fingerprints, order) and refuses with one plain sentence when they do not hold, instead of calling a mix complete. | The read-only open refuses rather than reading the staged files out of the save folder (the brief allowed refusal); opening normally finishes the swap. |

### Changed test expectations

- `a_record_of_a_maybe_running_program_is_not_touched` (app, `save_recovery_tests.rs`) was
  rewritten for point 5: it previously expected *every* open beside a maybe-running remote owner
  to refuse. Now the library save without the lock and the read-only open (while the lock file
  still names that owner) still refuse and touch nothing, but the open that holds the project's
  lock finishes the swap — the point-5 premise is that a save always runs under the lock, so
  whoever holds it knows a save of another host is over. The property "a maybe-running save is
  never touched by someone who cannot know it is over" is unchanged and still pinned.
- No limit, target or other test was loosened; no test was newly ignored.

### The matrices, extended

The existing stop/fail matrices (every hooked operation of one save, six scenarios, plus an old
app version in between, full drive, killed process) are unchanged and pass. The two-in-a-row
matrix now crosses both saves' stop points, bounded by the brief's 60-second rule (measured
38.7 s standalone): every one of the 130 stop points of the first save runs the second save
stopped at its first operation and at its last one — where the second save completes instead, the
open must show exactly its version (the last save that reported success is never undone) — and
six evenly sampled first-save stops where the project file was already replaced (the dangerous
zone) run the second save stopped at every one of its 168 operations. After each case: the open
shows exactly one whole version (never mixed), a clean save succeeds and leaves exactly its own
files, set-aside folders and the user's files are never touched, and no token save folder is
left. The full cross (130 × 168) does not fit the time budget; the sampling is the documented
bound.

### Save speed and memory, before and after

- Speed: a 10-pass project (10 × 4 MB keyframes + 0.5 MB views, 45 MB per save, 5 rounds per
  run) measured with a small bench against the base worktree (`128f4b21`) and against this
  branch, interleaved on an idle machine, both binaries rebuilt in fresh target dirs and verified
  against the right sources (a first attempt was invalid: cargo did not recompile the path
  dependency after the path switch). Before medians 50.8–72.9 ms, after 46.1–83.3 ms over 15
  runs; the paired differences sit at -6.7 … +7.8 ms around zero (two outlier pairs excluded) —
  no measurable slowdown; the added record-keeping (128 KiB hashed per file, metadata stamps) is
  in the noise of writing 45 MB.
- Memory: the target is unchanged and still pinned by `a_save_holds_no_second_copy_of_the_project`
  (+13.8 MB at 10 passes over idle, flat against the pass count), which passes on this branch.

### Windows

`CARGO_INCREMENTAL=0 cargo check --target x86_64-pc-windows-gnu -j 4 -p scancraft-driver -p
scancraft-io -p scancraft --tests` **passed, real exit code 0, no errors** (read from the command,
not a pipe). The mingw target and `gcc-mingw-w64-x86-64` were installed in the sandbox for it (the
first attempt failed in `zstd-sys`'s build script for want of `x86_64-w64-mingw32-gcc` — an
environment gap, not a code error). That the app's test sources were really among the checked
units is confirmed by the fingerprints: `test-bin-scancraft` was refreshed by the run and its
dep-info lists `apps/scancraft/src/main.rs`, `save_recovery_tests.rs`, `app_project.rs`,
`storage.rs`, `app.rs`; `scancraft-io` was re-checked after its sources were touched, so
`fsutil/save.rs` and `workdir.rs` are covered too. The new code uses only `std::fs` operations
that exist on both systems; sharing violations (errors 32 and 33) and access denied (5) arrive as
ordinary io errors and take the retry-then-refuse path, which is what the rules want (nothing is
deleted on a maybe-busy file). No Windows run was made here.

### New wording (user-readable sentences added)

- "… could not be read just now, probably because another program has it open; try again"
  (unreadable record, owner, project file or staged metadata, after ~2 s of retries)
- "the folder {name} holds a save record that is damaged; the project may hold files of two
  saves, so keep the folder until the project has been checked" (damaged record, set aside)
- "a save record here is of a newer format; a newer ScanCraft has to open the project"
- "the project was saved again by another program after the interrupted save in {name} ({file}
  changed); the folder is set aside and kept" (a place changed meanwhile)
- "the interrupted save in {name} lost/is damaged at the staged file {file}; the folder is set
  aside and kept" (staged file vanished or damaged after files were placed)
- "{who} may still be saving this project" (remote owner, read-only look, lock file still names
  them)
- "{dir} holds a save that was interrupted; recover it first, then discard it" / "… open or save
  the project so the save is finished, then remove the folder" (working-folder guards)
- "Deleted {n}; {k} kept: it holds/they hold a save that was interrupted" (orphan captures)

All are sentence case, one sentence says what to do, per `docs/architecture/ui-wording.md`.

### Follow-up review finding (second pass over `save.rs`, same day)

A second line-by-line pass over the finished `save.rs` found one more rule-(a) gap in point 3's
removal protection: when a removal target's **content** could not be read as the record was
written (metadata readable, content not — reachable on Windows when another program holds the
file open), `build_record` keeps an empty fingerprint, and the removal then ran on the place
stamp alone. A same-length rewrite inside the 2 s tolerance would have been deleted without ever
being verified. Rule (a) says otherwise nothing is deleted.

- Test first: `a_removal_without_a_fingerprint_is_not_done_on_the_stamp_alone` writes the record
  exactly as `build_record` writes it in that situation (place stamp present, fingerprint empty)
  and asserts the file stays. It **failed on the code as it was** (the file was removed) and
  passes with the fix.
- Fix: `swap_in` skips a removal whose fingerprint is empty while a place stamp is recorded —
  the file stays, the rest of the swap finishes, exactly as with a file that changed meanwhile.
  The two doc comments that described the stamp-only fallback were corrected. No new
  user-readable sentence (the skip is a log line, like the changed-file skip).
- Verification: scancraft-io 120 passed, scancraft-driver + revopoint 289 passed, scancraft
  1004 + 1 passed, all 0 failed, exit codes read directly; Windows GNU cross-check re-run, exit 0.
- Stays open: the record-time fingerprint of a removal target is still one quick attempt without
  the ~2 s retry (a transient hold leaves the fingerprint empty and the removal is then skipped,
  which is safe but leaves the old file in place until a later save's own clean-up).
