# Saving a long session without holding all its pictures in memory

2026-12-26, branch `agent/j-20261225-215824-67b9` (commits `82c34dad`, `404cfb07`).
Issue: `docs/open-issues.md` 4.18, "Memory while saving a long session".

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
  into place; dropping it closes the writer and removes the temporary file (the close comes
  first, for Windows). `atomic_write_with` is reimplemented on top of it with the same names,
  the same staging registration and the same test hooks. New `remove_stale_save_tmp(root)`.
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

A Save that fails or is killed half-way leaves the old project readable, as today: every file
goes through the same staging (`AtomicFile` replicates `atomic_write_with` exactly — same
temporary names, same rename, the temporary file removed on drop), and the existing tests for
this are unchanged and pass.

## Opening a project and Save As

Opening holds each keyframe about once — measured 141.8-142.3 MB for the 10-pass project
(before and after the change alike), which matches its keyframes' size; the reader builds each
record once and moves the vectors into the keyframes, only per-keyframe transients are copied.
There is no second copy to remove, so nothing was changed there. Save As uses the same save
path as Save, so it is fixed by the main change.

## Leftover temporary files of a killed Save

They are now removed on the next open and before the next save.
`remove_stale_save_tmp(root)` walks the project folder (subfolders included), removes only
regular files whose name ends in `.save.tmp` or `.old.tmp` — ScanCraft's own temporary names —
and follows no links, so nothing outside the project folder is touched. It runs only where this
app holds the project: after the lock is taken on an open (folder, bundle, crash recovery) and
inside the save job before the files are written (5 call sites in
`apps/scancraft/src/app_project.rs`). Deliberately not removed: plain `*.tmp` files (not
specific to ScanCraft) and nothing at all on a read-only open (a read-only open must not
write). While another ScanCraft holds the project's lock the open is refused and nothing is
removed — pinned by `a_projects_temporary_files_are_not_touched_while_another_app_holds_its_lock`;
the cleanup itself is pinned by `a_killed_saves_temporary_files_are_cleared_on_the_next_open`.

## Tests

- New tests, each seen failing on the old code first: `a_save_holds_no_second_copy_of_the_project`
  (the memory target), `a_killed_saves_temporary_files_are_cleared_on_the_next_open`,
  `a_projects_temporary_files_are_not_touched_while_another_app_holds_its_lock`, plus the io
  tests for the streaming writers, `AtomicFile` and `remove_stale_save_tmp`.
- `cargo test --release -p scancraft-io -- --skip discovery`: 95 passed, 0 failed.
- `cargo test --release -p scancraft -- --skip discovery`: 982 passed, 0 failed, 36 ignored
  (the pre-existing ignored ones), including all four new save-memory tests.

## What stays open

- The tester's own case (15 real passes, 7.3 GB) should be re-measured in the real app on the
  simulator; the synthetic measurement shows the save-time extra is now about one pass instead
  of two copies of everything, but a real project's clouds are bigger than the synthetic ones.
- `write_rgb_keyframes` still reads the old JPEG files transiently to compare them (one
  keyframe at a time, not the whole project).
- The mask's position codes are now computed while streaming, but the mask bitmap itself is
  still built per mask (one pass at a time).
- Opening a project still holds every keyframe once (needed to show and to keep scanning);
  that is the idle memory, not the save's extra.
- The measurements are from Linux. The changed crates compile for Windows:
  `cargo check --target x86_64-pc-windows-msvc -p scancraft-io` and
  `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` (and `-p scancraft-io --tests`)
  all pass — this includes the `cfg(windows)` memory reader and the `AtomicFile` drop order. (The
  MSVC check of the whole app stops at `ring`/`zstd-sys`, which need a Windows C toolchain this
  Linux sandbox does not have.) No Windows run was made here.
