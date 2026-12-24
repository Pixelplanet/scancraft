# Audit: can a scan or a project get lost, damaged or silently changed? (2026-12-23)

Read-only audit of `dev` at `46057e8`. No code was changed. 12 findings: 1 high, 7 medium, 4 low.

**Checked independently afterwards: the corrected verdicts, two high findings and the final ranked list are in
[Check](#check).**

**How to read "checked":** *run* = a failing test in a scratch worktree (never committed; code in
[Proof tests](#proof-tests)). *read* = call path followed in the source. The app crate was not built and nothing was
tried in the window, so every step inside `apps/scancraft` is read only. "Another job" = another job is changing this
file now. Paths without a folder are in `apps/scancraft/src`.

| # | Severity | Finding | Checked | Sure |
| --- | --- | --- | --- | --- |
| 1 | high | Saving a new project replaces another project without asking | run (library), read (app) | proven / certain |
| 2 | medium | A save that stops part-way can make the whole project impossible to open | run, read | proven / certain |
| 3 | medium | A failed first "Save as Bundle" deletes the raw recordings | run, read | proven / certain |
| 4 | medium | Undo after a capture removes the pass just scanned | read | certain |
| 5 | medium | Starting a capture while a save runs cuts or misplaces its recording | run, read | proven / certain |
| 6 | medium | A pass kept "for its raw recording" cannot be saved | read | certain |
| 7 | medium | Optional files that cannot be read once are deleted by the next save | read | certain |
| 8 | medium | Deleted passes stay on disk, go into bundles, and are called "never saved" | run, read | proven / certain |
| 9 | low | One unknown scan setting resets all settings of the pass, also its fusion rules | run, read | proven / certain |
| 10 | low | Stop in the first frames: pass set aside as empty although it has frames | read | likely |
| 11 | low | Switching the tab right after Stop leaves an old picture of the pass | read | certain |
| 12 | low | Recovered bundle: "it is kept" is said of a recording that closing the tab deletes | read | certain |

## 1. HIGH: Saving a new project replaces another project without asking

**Where:** `app_project.rs:1876-1886` (`save_project_with`, the folder that is not this tab's yet), `app.rs:254`,
`app.rs:582-592`, `app_tabs.rs:275` (default path). Another job: `app_project.rs`, `app.rs`.

1. Monday: scan, Save, accept the proposed folder `Documents/ScanCraft/Untitled project`. Close the app.
2. Tuesday: start the app. The new project is again "Untitled project" with the same proposed folder
   (`untitled_name` only looks at open tabs). Scan, Save, accept.
3. `save_project_with` only creates the folder and takes the lock, which is free. It never asks whether a project is
   already there; `project.proposed` (line 1741) protects only names proposed after a conflict or for a copy.
4. Monday's project file, pass 1 keyframes, colour pictures, capture record and results are replaced. The message is
   "Saved 1 pass to ...".

The same happens with a folder picked in the folder dialog (it has no overwrite question) and with a bundle path typed
or proposed in the card: `WorkFolder::create` (`workdir.rs:246`) says "`dest` may exist: the first save replaces it" and
takes the existing file's stamp, so the conflict check passes. The card only notes "Saving again overwrites it".

- Unknown fields of Monday's passes are carried into Tuesday's passes with the same id. The test shows
  `dense_marker_fusion: true` moving over, which selects other fusion rules when the project is reopened.
- Monday's `pass-1/raw.bin`, if there is one, survives (`move_raw_files` refuses to replace it), but beside Tuesday's
  capture record. The refusal comes after the project was replaced.
- `move_raw_files` (`app_project.rs:267`) takes "same size" for "already moved" and deletes the staged file. That needs
  two recordings of exactly equal size, so it is only a side note here (lead 9).
- Export has the same gap: `app.rs` `Tool::Export` writes over `Documents/ScanCraft/<name>.<ext>` without a question.

**Checked:** run (`audit_saving_a_new_project_over_another_one_is_refused`: the same three library calls succeed and the
first project is gone); app path read; no test or later step prevents it.
**Fix:** when the target is not this tab's store and already holds a project or bundle, use the existing conflict question
(Save Anyway / Save As...) and make the default path a free name (`storage::free_sibling`).

## 2. MEDIUM: A save that stops part-way can make the whole project impossible to open

**Where:** `project.rs:1069-1132` (`save_carrying`), `project.rs:876,891,968`, `crates/scancraft-io/src/ply.rs:19,64`,
and the refusals in `project.rs:1159-1185` (`load`). Another job: none of the listed files, but the save job is in
`app_project.rs`.

1. A saved project folder has a cleaned pass. The user saves again and the disk fills up, the PC loses power or the
   network drive drops.
2. `save_carrying` writes `cleaned.ply`, `cleaned_observations.bin`, `surface.ply`, `merged.ply`, `mesh.ply`, the colour
   JPEGs and `rgb/keyframes.json` in place (`File::create`, `fs::write`), on every save, also when unchanged. After
   Reset Cleaning it deletes `cleaned.ply` at once. The project file is written last.
3. The old project file still names `cleaned.ply` (the comment at `crates/scancraft-io/src/project.rs:37` says that
   every file of a save goes through a temporary file; the ones above do not). `load` returns "the cleaned surface of ... cannot be read" for a cut
   or missing file and refuses **all** passes, also the intact ones. The same goes for an imported surface, the
   colour manifest or one missing JPEG.

While the app is still open the user can save elsewhere. After a crash, or after closing with Discard, there is no way to
open the project in the app; the intact keyframes are still on disk. A saved bundle file itself is not hit (temporary file, then
rename), but its working folder is, so the recovery after a crash can fail the same way.

**Checked:** run on a nearly full drive (`audit_full_disk_during_a_save_keeps_the_previous_surface`): after "No space left on
device" the old 20 000-point surface is a truncated file that `load_ply` refuses. `load` and `save_carrying` read.
**Fix:** write these files with `fsutil::atomic_write_with`; delete files that are no longer used only after the project
file is written; on open, load a pass without its bad optional file and say so instead of refusing the project.

## 3. MEDIUM: A failed first "Save as Bundle" deletes the raw recordings

**Where:** `app_project.rs:1832-1840`, `workdir.rs:432` (`WorkFolder::close`). Another job: `app_project.rs`.

1. New project, scanned with raw recording on (the default): the recordings are in the staging folder.
2. Save as Bundle to a stick or network folder without enough room.
3. The job writes the project into a new working folder and **moves** the staged recordings there
   (`move_raw_files`; a rename when on the same drive). Then `work.save` fails ("Not enough free space").
4. The error branch calls `work.close()`, which removes the working folder with the only copy of the recordings.
5. The user sees "Could not save the bundle: Not enough free space ...". Nothing says the recordings are gone. A
   later save to a good place works and names a `raw.bin` that does not exist.

The bundle need not include recordings: they are moved "whatever the bundle takes". A vanished network folder or a
bundle locked or changed meanwhile fails at the same point.

**Checked:** run (`audit_failed_first_bundle_save_keeps_the_raw_recording`: the same library calls; the file is in neither
place afterwards). Order in the app read. `staged_recordings_that_could_not_be_moved_are_kept...` covers only the folder save.
**Fix:** move the staged files after `work.save` has succeeded, or, when the bundle takes them, move them back before
`work.close()`. If they cannot be moved back, keep the working folder.

## 4. MEDIUM: Undo after a capture removes the pass just scanned

**Where:** `app.rs:3968` (`jump_history`), `app.rs:3641` (`restore`), `app.rs:2408` (`begin_capture`),
`finish_capture`. Another job: `app.rs`.

1. Rename, clean or merge something (an undo step), then scan pass 2 and Stop.
2. Press Ctrl+Z. A capture makes no undo step and does not clear the older ones, so the step taken back is the rename.
3. `restore` replaces the pass list with the one from before the rename, which has no pass 2. The message is
   "Undid Rename Pass".

Redo brings pass 2 back, but only until the next undoable action (it clears the redo steps), and a save in this state
writes the project without it. Its raw recording stays on disk if there was one.

With Continue Pass it is quieter: the snapshot has the old points, but shares the live tracker, which has the new frames.
The pass looks as before the capture, while `into_project` (`app_project.rs:240`) saves the tracker's keyframes. After
reopening, the "undone" frames are there.

**Checked:** read, including the tests that capture and then undo (`app.rs:11713`, `app.rs:17677`): their undo steps are made
after the capture.
**Fix:** record a history step when a capture starts ("Capture Pass 2", "Continue Pass 1").

## 5. MEDIUM: Starting a capture while a save runs cuts or misplaces its recording

**Where:** `app.rs:2239` (`start_blocked`) and `app.rs:2408` (`begin_capture`) do not look at `busy` (Continue Pass and the
scanner's own button do); `app.rs:2554` (`capture_dir`); `app_project.rs:259` (`move_raw_files`); `app.rs:5770-5780`
(`JobResult::Saved`). Another job: `app.rs`, `app_project.rs`.

Both cases start with a project that was never saved: scan pass 1, Stop, Save, and start pass 2 before the save is done.
The Save card stays open over the window until then, so the Start button cannot be clicked, but the **Space** key still
starts a capture (`main.rs:388-444` holds it back only for Scan Setup, a rename and text fields). Closing the card with
Esc or × does not stop the save and frees the Start button.

- **Save finishes before the stream starts** (stream start takes seconds): `begin_capture` chose the staging folder. The
  `Saved` handler then removes that folder and forgets it. The recorder creates it again (`RawRecorder::open_with` makes
  the folders) and records there. The project file says `pass-2/raw.bin`, which is not in the project; no later save
  moves it. The next start lists it as a leftover of a crashed session, with Delete as one of the choices.
- **Pass 2 already records when the files are moved, and the project is on another drive than the working folder** (which
  is under the user profile by default): `move_raw_files` lists all pass folders, copies the half-written
  `pass-2/raw.bin` and removes the original. The recorder goes on writing into the removed file and reports no error.
  The project keeps the first part; the capture record counts everything.

The scan itself (points, keyframes) is not affected, only the recording. Related: an Open that finishes while a new capture has
no points yet passes `install_project`'s only guard (`has_geometry()`, `app_project.rs:2333`) and clears the running pass.

**Checked:** second case run on two file systems (`audit_staging_moved_to_another_drive_while_the_next_pass_records`: 200 records counted,
no error, half of the bytes in the project). On Linux; on Windows it needs the delete of the open file to succeed, which
Rust's default sharing mode allows (not run). First case and the missing check read.
**Fix:** refuse Start with "Another operation is running" while `busy` is set, in `begin_capture` and `start_blocked`;
no Space shortcut while the Save card is open.

## 6. MEDIUM: A pass kept "for its raw recording" cannot be saved

**Where:** `app.rs:4135` (`tool_blocked`: Save needs `has_geometry()`), `app_project.rs:1734`, `app_tabs.rs:307` and
`app.rs:5856` (staging removed). Another job: `app.rs`, `app_project.rs`.

1. New project, first capture finds no surface (wrong range, markers not found). Stop says "no points; the pass is kept
   for its raw recording".
2. Save is disabled: "Nothing to save yet".
3. Closing the tab or quitting asks to save (the project is dirty). Save asks for a place, then fails with "Enter a folder
   or bundle file for the project". Only Discard gets out, and that deletes the staging folder with the recording.

Opening another project instead uses this tab without a question (`install_project` tests the same `has_geometry()`): the pass is
gone from the app and the recording shows up at the next start as a leftover.

**Checked:** read. The tests for such passes (`app.rs:18938` on) do not save.
**Fix:** allow Save, and treat the tab as used, when any pass exists or has a recording.

## 7. MEDIUM: Optional files that cannot be read once are deleted by the next save

**Where:** `project.rs:1238-1241` (merged, mesh), `project.rs:818` (`read_markers`), `project.rs:1262` (`read_marker_map`), and the
removals in `project.rs:1078-1131`. Another job: none of these files.

1. Open a project while `outputs/mesh.ply` cannot be read: held by a virus scanner or sync program, a network error, cut
   by finding 2, or written by a later version.
2. Merged model and mesh: `.ok()`, not even a log line. Markers, stored marker map, views: a log line only. The project
   opens as if they had never existed, and it is not marked as changed.
3. Change anything and save. `save_carrying` removes the files the loaded project does not have.

A mesh with holes filled by hand is work to do again; markers cannot be found again without the raw recording.
The object mask and the views are computed again, so they do not count.

**Checked:** read. Existing tests pin that a damaged file does not stop the open; none looks at the save after it.
**Fix:** name every listed file that was not read in the open message, and do not remove a file on save that failed to load.

## 8. MEDIUM: Deleted passes stay on disk, go into bundles, and are called "never saved"

**Where:** `app.rs:4015` (`delete_pass`), `project.rs:1020` (`save_carrying`), `crates/scancraft-io/src/bundle.rs:184`
(`classify`), `app.rs:2627` (`unsaved_pass_folders`), `app_project.rs:2466-2476`. Another job: `app.rs`, `app_project.rs`.

1. Delete pass 2 (a wrong scan) and save. The project file no longer names it; `pass-2/` stays complete.
2. In a bundle tab, Save packs every file of the working folder by its path only: the keyframes, colour pictures and
   capture record of the deleted pass go into the `.scancraftz` again (its raw recording too, if recordings are ticked).
   Whoever gets the bundle gets the scan and the photos the owner deleted. A project folder saved as a new bundle
   writes its passes afresh; there only the deleted pass's raw recording comes along, if recordings are ticked.
3. On the next open, when the pass has a capture record or a recording: "pass-2 in ... holds a recording that is not in
   the project (scanned, never saved)". That is false: it was saved and then deleted. It comes back at every open, so a
   real crash leftover looks the same.

**Checked:** run (`audit_deleted_pass_leaves_the_project_and_the_bundle`; the colour picture is put there by the test). The notice and the
app's delete read.
**Fix:** keep the ids of deleted passes in the project file, leave their folders out of bundles and out of the "never saved"
notice, and offer to remove them.

## 9. LOW: One unknown scan setting resets all settings of the pass, also its fusion rules

**Where:** `project.rs:1166` (`from_value(..).unwrap_or_default()`), `crates/scancraft-driver/src/types.rs:244`
(`ScanConfig`: every field but one is required). Another job: none of these files.

1. A project with one setting value this version does not know (made by a later version) is opened.
2. The whole `scan_config` fails to parse and becomes the default: Full-field HD, Feature, 0.5 mm, handheld.
3. `tracker_config` (`project.rs:444`) takes the point pitch, the laser rule and the marker fusion rules from it, so the
   surface is rebuilt differently. Nothing is said. The next save writes the defaults over the real settings.

Low because no released pair of versions is known to trigger it: the only enum value added since 0.1.0 is
`TurntableMode::Auto`, which Stop turns into `HandheldFreeform`. It will bite when the next light source or mode is added.

**Checked:** run (`audit_an_unknown_setting_keeps_the_others`), effect on the rebuild read.
**Fix:** `#[serde(default)]` on the struct and parse field by field; keep the stored JSON for saving; warn on open.

## 10. LOW: Stop in the first frames: pass set aside as empty although it has frames

**Where:** `app.rs:6194-6257` (`finish_capture`). Another job: `app.rs`.

[open-issues](../open-issues.md) 4.16 knows that such a capture "may lose its pass". New is the more usual case with a raw recording:
when the worker holds the tracker at Stop and no points were shown yet, the pass becomes unplaced and left out of
the merge, and it is not put on the `pending_final` list (`!kept_empty && draining`). The frames the worker still adds never show; the
status says "no points". Saving writes the tracker's keyframes, so the reopened pass has points.

**Checked:** read; needs a short moment, not seen. In a project with no other pass it also meets finding 6.
**Fix:** decide "empty" in `refresh_finished_pass`, once the worker has ended.

## 11. LOW: Switching the tab right after Stop leaves an old picture of the pass

**Where:** `app_tabs.rs:144` (`swap_project` clears `pending_final`). Another job: none of this file.

Stop, then click another tab before the last keyframes are merged. The stopped pass never gets its final points: it shows
the state at Stop, without the colour projection of the final refresh. Coming back does not refresh it. Save writes the full tracker, so the
file is complete and the reopened pass differs from the one shown.

**Checked:** read. The test `switching_the_project_forgets_stopped_passes_waiting_for_their_worker` (`app.rs:8818`) pins the clearing; its reason
(pass ids repeat between projects) is sound, the missing refresh is the fault.
**Fix:** park `pending_final` with its tab, or refresh passes whose worker has ended when a tab becomes active.

## 12. LOW: Recovered bundle: "it is kept" is said of a recording that closing the tab deletes

**Where:** `app_project.rs:2466-2476` (notice), `app_project.rs:1788` (bundle save), `app_tabs.rs:306`. Another job: `app_project.rs`.

The app crashes during a capture in a bundle tab. The working folder is recovered and the notice says pass 2 "holds a
recording that is not in the project ...; it is kept, replay it with --replay-pass". Save leaves raw recordings out unless
they are ticked (off by default), and closing the tab removes the working folder, so the recording is gone. The save message does say
"left out: raw recordings", the close question does not come after a save.

**Checked:** read.
**Fix:** for a bundle tab say that the recording goes with the tab, and ask before closing while such a folder has one.

## The nine leads

| Lead | Result |
| --- | --- |
| 1 Stop in the first frames | confirmed, finding 10 |
| 2 pass kept for its recording | confirmed, finding 6 |
| 3 save not atomic as a set | confirmed, finding 2 |
| 4 unreadable parts dropped silently | confirmed, finding 7 |
| 5 scan settings fall back to defaults | confirmed in code, finding 9; no released pair of versions triggers it |
| 6 capture and save at the same time | confirmed for Start during a save, finding 5. Save during a capture is refused |
| 7 deleted passes on disk | confirmed, finding 8 |
| 8 tab switch after Stop | confirmed, finding 11 |
| 9 equal size taken for already moved | true in code; needs two recordings of exactly equal size: noted in finding 1, not a finding |

## Checked and found sound

- **Project file:** written last, to a temporary file, synced, renamed. Paths outside the project folder are refused.
  Unknown project and pass fields are kept.
- **Keyframes, views, object mask, markers, live masks, capture files:** each written atomically.
- **Bundles:** temporary file, sync, rename; sizes and checksums tested on read; a bundle changed by someone else is
  refused, also in the save job. A plain Save keeps everything the bundle held.
- **Locks:** `create_new`, tokens, stale and reused process ids, take-over only from the holder shown.
- **Recorder:** never empties a file with data, bounded queue, drops and write errors counted, appends at a whole chunk,
  waits for an earlier writer of the same file.
- **Crash while recording an unsaved project:** the staging folder has a capture record every 30 s and is offered at the
  next start.
- **Folder save when a recording cannot be moved:** the staging folder stays, the tab stays open and dirty.
- **Pause and Continue:** an `Err` from the driver would leave the pause flag wrong, but no driver returns one.
  A continued pass appends or gets its own `raw-<n>.bin`.
- **Device error during a capture:** the pass is kept, the scanner is told to stop, the worker's end refreshes the pass.
- **Read-only copies and passes added from other projects:** new place proposed, raw files not claimed, fresh ids, separate trackers.
- **Very long passes:** the point budget limits only the live view; final state and save come from the tracker.

## Proof tests

Added to a scratch worktree of `46057e8` and run in release. The unchanged `scancraft-io` unit tests pass there (80 of 80).
`AUDIT_TINY` is a folder on another file system; about 2 MB were free for the two `scancraft-io` tests that use it.

In `crates/scancraft-io/src/project.rs`, `mod tests`:

```rust
#[test]
fn audit_saving_a_new_project_over_another_one_is_refused() {
    // What the app's folder branch does for a tab that has no place yet:
    // create_dir_all, LockFile::lock_project, save_project_carrying(target, .., None).
    let dir = temp("audit-overwrite");
    let mut monday = small_project("Untitled project");
    monday.notes = "Monday's part".into();
    monday.passes[0].other.insert("dense_marker_fusion".into(), serde_json::json!(true));
    save_project(&dir, &monday, &[(1, vec![keyframe(1, 500)])]).unwrap();
    let tuesday = small_project("Untitled project");
    fs::create_dir_all(&dir).unwrap();
    let lock = crate::lock::LockFile::lock_project(&dir);
    let saved = lock.as_ref().map_err(|e| e.to_string()).and_then(|_| save_project_carrying(&dir, &tuesday, &[(1, vec![keyframe(1, 3)])], None).map_err(|e| e.to_string()));
    let (now, kfs) = load_project(&dir).unwrap();
    println!("saved: {saved:?}\nnotes now: {:?}\nkeyframe points now: {}\nfields of Tuesday's pass 1: {:?}", now.notes, kfs[0].1[0].points.len(), now.passes[0].other);
    assert_eq!(now.notes, "Monday's part", "the other project is gone");
}

#[test]
fn audit_deleted_pass_leaves_the_project_and_the_bundle() {
    let dir = temp("audit-deleted");
    let mut two = small_project("Part");
    let mut second = two.passes[0].clone();
    second.id = 2;
    second.name = "Wrong scan".into();
    second.keyframes = keyframes_path(2);
    two.passes.push(second);
    two.next_pass_id = 3;
    save_project(&dir, &two, &[(1, vec![keyframe(1, 5)]), (2, vec![keyframe(1, 500)])]).unwrap();
    fs::create_dir_all(dir.join("pass-2/rgb")).unwrap();
    fs::write(dir.join("pass-2/rgb/view-000000.jpg"), b"photo").unwrap();
    // The user deletes pass 2, saves, and exports a bundle.
    let mut one = small_project("Part");
    one.next_pass_id = 3;
    save_project(&dir, &one, &[(1, vec![keyframe(1, 5)])]).unwrap();
    let dest = dir.with_extension("scancraftz");
    let _ = fs::remove_file(&dest);
    crate::bundle::write_bundle(&dir, &dest, &crate::bundle::BundleContents::everything()).unwrap();
    let bundle = crate::bundle::Bundle::open(&dest).unwrap();
    let left: Vec<String> = bundle.entries().iter().map(|e| e.name.clone()).filter(|n| n.starts_with("pass-2")).collect();
    println!("bundle entries of the deleted pass: {left:?}");
    assert!(left.is_empty(), "the deleted pass is in the shared bundle");
}

#[test]
fn audit_failed_first_bundle_save_keeps_the_raw_recording() {
    // The app's "Save as Bundle... of a new project" on a destination without room
    // (AUDIT_TINY: a small tmpfs): move_raw_files (rename) into the working folder,
    // WorkFolder::save fails, WorkFolder::close.
    let tiny = PathBuf::from(std::env::var("AUDIT_TINY").unwrap());
    let root = temp("audit-bundle-root");
    let staging = root.join("captures/1-1/pass-1");
    fs::create_dir_all(&staging).unwrap();
    fs::write(staging.join("raw.bin"), vec![7u8; 4 << 20]).unwrap();
    let mut work = crate::workdir::WorkFolder::create(&tiny.join("part.scancraftz"), &root.join("open")).unwrap();
    save_project(work.dir(), &small_project("part"), &[(1, vec![keyframe(1, 400_000)])]).unwrap();
    work.project_written().unwrap();
    let moved = work.dir().join("pass-1/raw.bin");
    fs::rename(staging.join("raw.bin"), &moved).unwrap();
    let saved = work.save(&crate::bundle::BundleContents::everything());
    println!("save: {:?}", saved.as_ref().map(|r| r.bytes).map_err(|e| e.to_string()));
    assert!(saved.is_err());
    let _ = work.close();
    println!("staged: {}, in the working folder: {}", staging.join("raw.bin").exists(), moved.exists());
    assert!(staging.join("raw.bin").exists() || moved.exists(), "the only copy of the raw recording is gone");
}

#[test]
fn audit_full_disk_during_a_save_keeps_the_previous_surface() {
    let tiny = PathBuf::from(std::env::var("AUDIT_TINY").unwrap()).join("project");
    let _ = fs::remove_dir_all(&tiny);
    fs::create_dir_all(tiny.join("pass-1")).unwrap();
    let cloud = |n: usize| scancraft_core::Mesh::from_geometry((0..n).map(|i| scancraft_core::Point3D::new([i as f32, 0.0, 0.0])).collect(), Vec::new());
    let cleaned = tiny.join("pass-1/cleaned.ply");
    crate::save_mesh_ply_binary(&cloud(20_000), &cleaned).unwrap();
    println!("before: {} points", crate::load_ply(&cleaned).unwrap().0.len());
    let again = crate::save_mesh_ply_binary(&cloud(200_000), &cleaned);
    println!("second save: {:?}", again.map_err(|e| e.to_string()));
    let now = crate::load_ply(&cleaned).map(|(c, _)| c.len()).map_err(|e| e.to_string());
    println!("the file now: {now:?}");
    assert_eq!(now, Ok(20_000), "the previous cleaned surface is gone");
}
```

In `crates/scancraft-driver/src/recording/mod.rs`, `mod tests`:

```rust
#[test]
fn audit_staging_moved_to_another_drive_while_the_next_pass_records() {
    // move_raw_files (copy, then remove) + remove_dir_all(staging) of the app, while a
    // recorder writes pass-2/raw.bin there. AUDIT_TINY is another file system.
    let staging = std::path::PathBuf::from(std::env::var("AUDIT_TINY").unwrap()).join("captures");
    let _ = std::fs::remove_dir_all(&staging);
    let src = staging.join("pass-2/raw.bin");
    let project = temp("audit-move");
    let dest = project.join("pass-2/raw.bin");
    std::fs::create_dir_all(dest.parent().unwrap()).unwrap();
    let stats = RecordStats::new();
    let rec = RawRecorder::open(&src, false, stats.clone(), 1 << 20).unwrap();
    for _ in 0..100 {
        rec.push(vec![1u8; 10_000]);
    }
    while stats.records_written.load(Ordering::Relaxed) < 100 {
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    assert!(std::fs::rename(&src, &dest).is_err(), "another drive");
    std::fs::copy(&src, &dest).unwrap();
    std::fs::remove_file(&src).unwrap();
    std::fs::remove_dir_all(&staging).unwrap();
    for _ in 0..100 {
        rec.push(vec![2u8; 10_000]);
    }
    finish(rec, &stats);
    let kept = decoded(&dest).len();
    println!("records the capture record counts: {}, dropped {}, error {:?}; readable in the project: {} of 2000000 bytes", stats.records_written.load(Ordering::Relaxed), stats.records_dropped.load(Ordering::Relaxed), stats.error(), kept);
    assert_eq!(kept, 2_000_000);
}
```

In `crates/scancraft-driver/src/types.rs`:

```rust
#[cfg(test)]
mod audit {
    use super::*;
    #[test]
    fn audit_an_unknown_setting_keeps_the_others() {
        let mut json = serde_json::to_value(ScanConfig { light: crate::modes::LightSource::CrossLines, tracking: crate::modes::TrackingMode::Marker, turntable_mode: TurntableMode::TurntableContinuous, ..Default::default() }).unwrap();
        json["turntable_mode"] = serde_json::json!("AModeOfTheNextVersion");
        let direct = serde_json::from_value::<ScanConfig>(json.clone());
        println!("{:?}", direct.as_ref().map(|_| ()).map_err(|e| e.to_string()));
        // project.rs:1166
        let read: ScanConfig = serde_json::from_value(json).unwrap_or_default();
        println!("read as {:?} + {:?}, {:?}", read.light, read.tracking, read.turntable_mode);
        assert_eq!((read.light, read.tracking), (crate::modes::LightSource::CrossLines, crate::modes::TrackingMode::Marker));
    }
}
```

Output (paths shortened, all six fail as described):

```text
audit_saving_a_new_project_over_another_one_is_refused
  saved: Ok(".../Untitled project.scancraft")
  notes now: ""
  keyframe points now: 3
  fields of Tuesday's pass 1: {"dense_marker_fusion": Bool(true)}
  assertion `left == right` failed: the other project is gone   left: ""   right: "Monday's part"
audit_deleted_pass_leaves_the_project_and_the_bundle
  bundle entries of the deleted pass: ["pass-2/keyframes.bin", "pass-2/rgb/view-000000.jpg"]
  the deleted pass is in the shared bundle
audit_failed_first_bundle_save_keeps_the_raw_recording
  save: Err("Not enough free space on the drive of ...: 77 MB needed, 2 MB free")
  staged: false, in the working folder: false
  the only copy of the raw recording is gone
audit_full_disk_during_a_save_keeps_the_previous_surface
  before: 20000 points
  second save: Err("File IO error: No space left on device (os error 28)")
  the file now: Err("Truncated file: PLY: element 'vertex' claims 200000 records, file too short")
audit_staging_moved_to_another_drive_while_the_next_pass_records
  records the capture record counts: 200, dropped 0, error None; readable in the project: 1000000 of 2000000 bytes
audit_an_unknown_setting_keeps_the_others
  Err("unknown variant `AModeOfTheNextVersion`, expected one of `TurntableContinuous`, `TurntableStep`, `HandheldFreeform`, `Auto`")
  read as FullFieldHd + Feature, HandheldFreeform
```

## Check

Second reader, same commit, asked to refute the findings. None is refuted; one is a duplicate of a new, worse
finding; seven have corrections; three findings are new (A, B, C).

**Run:** all six proof tests again in a scratch worktree (full-disk ones with 2 MB free on a separate tmpfs): each fails
for the stated reason. One new test for A (below). **Read only:** everything in `apps/scancraft` (not built), the
guards `tool_blocked`, `edit_blocked`, `tabs_held`, `can_edit`, the close, quit and conflict questions, the scanner
rules. No window, no scanner, no Windows. The full workspace test suite was not run (no code changed).

| # | Verdict | Severity | Reason and corrections |
| --- | --- | --- | --- |
| 1 | holds with corrections | high | No guard: `save_project_with` checks only `proposed` and the lock. **The fix needs more:** Save Anyway refuses when `project.path` is not the target (`app_project.rs:1678`), so it would refuse every never-saved project; `free_sibling` never returns the name itself, always "(2)" on. **Worse than written:** with recordings in both projects the second one cannot be moved ("exists with other content"), so the tab stays unsaved at every retry, with the misleading advice "save again (to a drive with room)". Export's native Browse dialog does ask; only the typed or default name does not. |
| 2 | holds with corrections | medium | The module comment in `scancraft-io/src/project.rs:37` promises the opposite, so not intended. Opening without the bad file is safe only together with the fix of 7, else the next save deletes it. Atomic files are still not atomic as a set; that is acceptable (each belongs to its pass's own frame). |
| 3 | holds | medium | Nothing after `work.close()` brings the file back. A destination already locked fails in `create`, before the move, and is harmless. |
| 4 | holds with corrections | medium | Imports do record a step, only a capture does not, so not intended. **The fix is not enough for Continue Pass:** the snapshot shares the tracker, so undoing the step still saves the new frames; they must also be marked discarded. Record at `ScanStarted`, not at the click (a start can fail). |
| 5 | holds with corrections | medium | The hardware button and Continue Pass already refuse while busy, Start and Space do not. `start_blocked_for_new_pass` lacks the check too. On one drive the move is a rename and the recording goes on correctly. The fix sends nothing to the scanner and must leave Stop (also Space) free. |
| 6 | holds with corrections | medium | The message after choosing a file is "Nothing to save yet · not saved" (`app.rs:5576`), not the one quoted. Close Project does name the recordings Discard deletes; Quit does not. A later pass with points makes the project savable, recording included. |
| 7 | holds with corrections | medium | Needs a read that fails once (network drive, cloud folder, file held open). Keeping the file is not enough: its entry in `outputs` must be kept too, or the next open does not look for it. |
| 8 | holds | medium | Keeping the folder on disk is right (a delete can be undone after a save); packing it and "never saved" are wrong. A bundle without recordings still triggers the notice, because `capture.json` alone is enough for it. |
| 9 | holds | low | Compared the enums and fields of v0.1.0, v0.2.0, v0.4.0 and now: only `Auto` was added. `serde(default)` alone does not help against an unknown value; parsing field by field does. |
| 10 | holds, likely | low | Setting the pass aside is deliberate (comment at `app.rs:6245`), its effect on a pass that does get points is not. The late refresh must not take the reference from a pass captured since. |
| 11 | holds with corrections | low | More than a picture: PLY cloud export and Reconstruct take the shown points (`working_cloud`), and the "Waiting for scanner colour" guard goes with the cleared list. Merge, Make Solid and Save use the tracker and are complete. Low because the wait after Stop is short since the live speed work. |
| 12 | duplicate of A | - | True, but the same fault: closing a bundle tab deletes recordings the bundle does not hold. |

### A. HIGH (new): "Save As..." in the close or quit question deletes the raw recordings

1. New project, scanned with a real scanner; recording raw streams is on by default.
2. Close the tab. The question says "unsaved changes, among them raw scan recordings (... in ...), **which Discard
   deletes**. Save them before closing?" (`ui_shell.rs:361`). Choose Save As... (or Quit, Save All) and a file name.
3. This dialog saves only bundles (`file_picker.rs:143`). The save moves the recordings into the working folder
   (`app_project.rs:1832`) and leaves them out of the bundle: `raw_recordings` is off by default.
4. The save succeeded, so the tab closes (`app.rs:5792`) and the working folder is removed with the only copy.
   "left out: Raw stream recordings" is replaced at once by "Closed ..." or the window is gone.

The Save card warns about this; the close and quit path never shows the card. The default itself is intended
(`scan-sessions.md` section 7), the loss is not: HANDOFF says no recording is "deleted without asking any more". The
scan itself is safe. Finding 12 is the same loss in a recovered bundle.
**Checked:** run at library level (test below), app path read.
**Fix:** before a bundle tab closes or the app quits, when its working folder holds recordings the bundle lacks, ask (put
them in the bundle / delete them). Smallest: in this dialog's save, include recordings when the project has staged ones.

```rust
// crates/scancraft-io/src/project.rs, mod tests
#[test]
fn check_close_after_save_as_bundle_keeps_the_raw_recording() {
    let root = temp("check-close-root");
    let staging = root.join("captures/1-1/pass-1");
    fs::create_dir_all(&staging).unwrap();
    fs::write(staging.join("raw.bin"), vec![7u8; 1 << 20]).unwrap();
    let dest = root.join("part.scancraftz");
    let mut work = crate::workdir::WorkFolder::create(&dest, &root.join("open")).unwrap();
    save_project(work.dir(), &small_project("part"), &[(1, vec![keyframe(1, 400)])]).unwrap();
    work.project_written().unwrap();
    let moved = work.dir().join("pass-1/raw.bin");
    fs::rename(staging.join("raw.bin"), &moved).unwrap();
    let report = work.save(&crate::bundle::BundleContents::default()).unwrap();
    println!("left out: {:?}", report.left_out.iter().map(|l| l.item).collect::<Vec<_>>());
    work.close().unwrap();
    let inside = crate::bundle::Bundle::open(&dest).unwrap().entries().iter().any(|e| e.name.ends_with("raw.bin"));
    println!("staged: {}, working folder: {}, bundle: {inside}", staging.join("raw.bin").exists(), moved.exists());
    assert!(inside || moved.exists() || staging.join("raw.bin").exists(), "the raw recording is gone after a successful save");
}
// left out: [RawRecordings]
// staged: false, working folder: false, bundle: false
// panicked: the raw recording is gone after a successful save
```

### B. LOW (new): Undo in an opened project can bring back the scan that was in the tab before

**Where:** `app_project.rs:2333` (`install_project`). A tab counts as empty when it has no geometry, also after Clear
Session or deleting its only pass, and the opened project goes into it. `history` is not reset. The first Ctrl+Z beyond
the steps made in the opened project puts the old scan's passes under the opened project's name and place; Save then
writes them over that project. The saved processing history also lists the old scan's steps.
Low: the wrong scan is on screen, and Redo brings the right one back until the next edit.
**Checked:** read; only tests assign `history`.
**Fix:** open into a new tab when the current one has undo steps. Clearing the history instead would remove the only way
back to a cleared scan.

### C. LOW (new): Notes typed while a save runs are lost without a question

**Where:** `app_project.rs:1612` (the save copies the notes at its start), `app.rs:5767` (at its end everything up to now
counts as saved). The Save card stays open with an editable Notes field while the save runs, which takes a while for a large
project. Text typed then is not in the file, and closing does not ask.
**Checked:** read. **Fix:** remember `next_generation` when the save starts and set `saved_generation` to that value.

### Final list, ranked by damage

14 findings: 2 high, 7 medium, 5 low. Paths without a folder are in `apps/scancraft/src`.

| Rank | # | Severity | Where | What happens | Sure | Smallest fix |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | 1 | high | `app_project.rs:1876` | Saving a new project replaces another project without asking; the default folder is the same every session | proven in library, app read | ask when the target holds a project that is not this tab's; let Save Anyway accept a never-saved project; propose a free default name |
| 2 | A | high | `app_project.rs:1832`, `app.rs:5792`, `ui_shell.rs:361` | Close or quit with "Save As..." deletes the raw recordings the question promises to save | proven in library, app read | include staged recordings in that save, or ask before the working folder goes |
| 3 | 2 | medium | `project.rs:1069`, `crates/scancraft-io/src/ply.rs:19,64` | A save cut by a full disk or crash can make the whole project impossible to open | proven, `load` read | `atomic_write_with` for these files; delete old ones after the project file; open without a bad file (with 7) |
| 4 | 4 | medium | `app.rs:3968`, `app.rs:2932` | Undo after a capture removes the new pass; after Continue the undone frames are still saved | certain, read | history step at `ScanStarted`; undoing Continue discards the new frames |
| 5 | 3 | medium | `app_project.rs:1832-1840` | A failed first "Save as Bundle" deletes the raw recordings | proven in library, app read | move them back before `work.close()`; if that fails keep the folder |
| 6 | 7 | medium | `project.rs:818,1238,1262` | Merged model, mesh or markers that cannot be read once are deleted by the next save | certain, read | say what was not read; keep the file and its `outputs` entry on save |
| 7 | 5 | medium | `app.rs:2239,2408` | A capture started during a save gets a cut or misplaced recording | second case proven, first read | refuse Start while `busy`, in `begin_capture` and both `start_blocked` functions |
| 8 | 8 | medium | `crates/scancraft-io/src/bundle.rs:184`, `app.rs:2627` | Deleted passes go into shared bundles and are reported as "never saved" | files proven, notice read | keep deleted ids in the project file; leave their folders out of bundles and notice |
| 9 | 6 | medium | `app.rs:4135`, `app_project.rs:2333` | A pass kept for its recording can only be discarded while it is the only one | certain, read | allow Save, and treat the tab as used, when any pass exists |
| 10 | 11 | low | `app_tabs.rs:144` | After a tab switch right after Stop, view, cloud export and Reconstruct use incomplete points | certain, read | swap `pending_final` with the tab instead of clearing it |
| 11 | B | low | `app_project.rs:2333` | Undo in an opened project can bring back the tab's earlier scan | certain, read | new tab when the current one has undo steps |
| 12 | 10 | low | `app.rs:6194` | Stop in the first frames sets a pass with frames aside as empty | likely, read | decide "empty" when the worker has ended |
| 13 | C | low | `app.rs:5767` | Notes typed during a save are lost without a question | certain, read | use the generation from the start of the save |
| 14 | 9 | low | `project.rs:1166` | One unknown setting resets all settings of the pass | proven; no released pair of versions triggers it | parse field by field, keep the stored JSON |
