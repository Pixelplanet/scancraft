# Saving, reopening and checking projects: five faults fixed (2026-12-28)

Brief: five faults a reviewer found in how the separately built save / open / Check Pass
features work together, each proven with a test. Per point below: the cause, the fix, the
test (seen failing on the old code, passing on the new), what was not tried.

Checklist (a line is ticked only when it is done, tested, committed and pushed):

- [x] 1. Check Pass refuses a pass with an unread part, at the run and at Use the Result; the other pass-replacing actions audited (commit `298317c1`)
- [x] 2. A crash at any point of the first save of a legacy `project.json` project leaves it openable every way (commit `d05f050f`)
- [x] 3. `TrackedAgain::row_keyframe` decides by session, not by the scanner's clock (commit `8bffd4aa`)
- [x] 4. A bundle saved without results opens without false warnings and saves without phantom entries (commit `1161759e`)
- [x] 5. A deleted pass in a bundle's working folder is not an unsaved change (commit `433cc6af`)
- [x] Final check A: `cargo test --release -j 4 -p scancraft-io -p scancraft -- --skip discovery` green (exit 0; app 1208 passed / 0 failed / 41 ignored, e2e 1, io 151)
- [x] Final check B: `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` green (exit 0, verified from a cleaned app target)
- [x] Review finding 1 (HIGH): a new recording in a deleted pass's folder is an unsaved change again, asked about at the next start (commits `1c52f610`, `f2e42617`)
- [x] Review finding 2 (MEDIUM): bundles already saved without results open without phantom output records and save without them (commit `1c52f610`)
- [x] Review round final check A: full release run on the final tree, exit 0 (app 1209 passed / 0 failed / 41 ignored, e2e 1, io 153)
- [x] Review round final check B: `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` exit 0 on the final tree
- [x] Second review finding A (MEDIUM): Open, Save, close deleted a recovered recording in a deleted pass's folder unasked — offered for Recover, kept unsaved across the save, a waiting close held (commits `b5a31030`, `6f2b0695`, `f8b049aa`)
- [x] Second review finding B (LOW): a bundle the old code saved twice warned on every open — dangling output records dropped when the file is neither extracted nor named in the manifest's entry list (commit `b5a31030`)
- [x] Second review finding C (LOW): an unreadable file of a deleted pass failed the save — it gets no recorded state instead (commit `b5a31030`)
- [x] Second review final check A: `cargo test --release -j 4 --no-fail-fast -p scancraft-io -p scancraft -- --skip discovery` exit 0 on the final tree (app 1210 passed / 0 failed / 41 ignored, e2e 1, io 155)
- [x] Second review final check B: `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` exit 0 on the final tree

## 1. Check Pass ignores `p.meta.unread`

**Cause.** `check_pass_refusal` was written separately from the other pass-mutating actions and
never looked at `p.meta.unread`. The check makes the pass's frames anew, so a cleaned surface or
colour pictures that could not be read on open would be missing in the run — and the next save
would put the old file back over the new result (`scan_config_json` re-inserts the `"cleaned"`
entry, `write_rgb_keyframes` writes the old manifest entries back, `unread_replaced` leaves
`Part::Cleaned` intact while `p.edit` is `None`).

**Fix.**
- `model.rs`: `ScanPass::check_pass_unread()` — the same rule and wording pattern as
  `track_again_unread` ("… could not be read: open the project again before checking this pass");
  `Part::Places` excluded (the stored places belong to the old frames only).
- `app_check_pass.rs`: the run refuses with the reason and what to do; `use_check_result`
  re-checks before taking the proposal, because the pass may have changed since the run (an Undo
  to a state with an unread part brings the entry back) — the card is dropped, a warning said,
  the pass untouched.
- Audit of every other action that replaces a pass's frames, cleaned surface or colour pictures:
  - **Track Again / Continue Pass / scale / frame-discard**: already refuse at run time
    (`model.rs` unread checks). The audit found the same *use-time* gap in Track Again's
    **Replace** and **Keep Both** (the new settings carry the unread entries over,
    `RunResult::meta`) — fixed with the same re-check in `app_track_again.rs`.
  - **AI Object, Not the Object, Remove Strays, Isolate, Plane Cut** (the cleaning family, via
    `apply_proposal_inner` → `apply_cleaned`): deliberately replaces the cleaned surface, so
    `edit = Some` and `unread_replaced` (`unread.rs`) clears `Part::Cleaned` by design — no
    old-over-new, no fault.
  - **Make Reference**: only relabels the reference (`rebase_project`) — no fault.
  - **Reset Cleaning**: no-ops without a cleaned surface — no fault.

**Tests** (each seen failing on the old code): `check_pass_refuses_a_pass_with_a_part_that_could_
not_be_read` (the reviewer's scenario turned round: a saved pass whose `cleaned.ply` is corrupt
and whose last JPEG is missing refuses at the run with the reason; the card does not open),
`use_check_result_refuses_when_an_unread_part_appeared_meanwhile`, and
`replace_with_tracked_refuses_when_an_unread_part_appeared_meanwhile` (new; seen failing with the
re-check reverted — Replace went through and said "Replaced …").

**Not tried.** A real window; the unread states were made on disk (corrupt file, missing JPEG) as
the reviewer did. The cleaning-family conclusions are from reading the code paths, not from
clicking each tool.

## 2. Crash during the first save of a legacy `project.json` project

**Cause.** `build_record` moved the new `.scancraft` file behind every other file *including* the
legacy stub, so the record swapped `project.json` (the moved stub) **before** `<name>.scancraft` —
reversing the invariant documented in `project.rs`. A crash between the two renames left
`project.json` = stub naming a file that does not exist. And `OpenTarget::of` only inspected
folders (`path.is_dir()`), so the file dialog, a drop on the window and Add Project all refused
before `recover_save` could run.

**Fix — both halves, and why both.**
- `save.rs::swap_order()`: the project file after every other file, the legacy stub after the
  project file. A crash between the two now leaves the new project file in place and the old
  `project.json` beside it, which `locate` opens either way. `decide()` keys "committed" on the
  project file's **path**, not its position, so the record's own rule that the project file
  decides whether a save counts stays true; `read_commit` accepts both orders
  (`project_swap_order_ok`: project last, or project followed only by the stub) so records written
  by older versions still settle.
- `storage.rs::OpenTarget::of`: on `NotAProject` also accepts a **file** named `project.json`
  whose folder has no `.scancraft` and a pending save record, as the folder. This covers old-order
  crash states already on disk (written by older versions) and put-back crashes — without it the
  file dialog / drop / Add Project refuse before the open can finish the save.

**Tests.** The io matrix `a_legacy_first_save_killed_at_every_operation_opens_wholly_old_or_wholly_
new_every_way` kills the first save at every one of its **86 operation boundaries** (child
processes exiting 86 at the hooked rename) and after each kill opens the folder and — when
present — its `project.json`, requiring: a project found every way that exists, the record ordering
project-before-stub, a settle to wholly old or wholly new (never mixed, never refused), and a
working next save. It failed on the old code (op 50: stub swapped before the project file) and on
the order-only intermediate fix (op 75). The app test `opening_project_json_of_an_interrupted_
legacy_first_save_finishes_the_save` builds the old-order crash state on disk (stub placed,
project file still staged) and opens it by folder **and** by the `project.json` file, finishing
wholly new; it failed on the old code (`OpenTarget` refused the file).

**Not tried.** A real power loss or a Windows machine; the kill hook exits the process at each
operation boundary. Forward-compatibility note: an older app reading a new-order record marks it
damaged and sets the folder aside with a sentence (safe — the folder is kept, nothing deleted).

## 3. `TrackedAgain::row_keyframe` compares the scanner's clock across sessions

**Cause.** `row_keyframe` decided by `row.device_ms > covered_until_ms` — a comparison of the
scanner's clock across sessions, whose clocks are independent. A continued session whose clock
started again at zero lost every row (`None`), breaking Check Pass's neighbour matching and Track
Again's frame link for all continued-session rows; an old live tail row past the covered time
returned a stale live id colliding with the new run's id space.

**Fix.** `track_again.rs`: a row of a session the run did not cover (`row.segment >= sessions`)
already names a current frame (return `row.keyframe`); a covered session's row maps through the
kept row→frame map. The session decides, not the clock. `covered_until_ms` is kept for older
readers. Projects saved before the map was kept have `row_frames` empty and `covered_until_ms` 0
(`#[serde(default)]`) and hit the same early return (`None`) as before — unchanged behaviour.

**Test.** `tracked_again_row_keyframe_decides_by_session_not_by_the_device_clock`: a covered row
maps through the map, a continued-session row keeps its own keyframe id, an old tail row names
nothing, a pre-map project trusts no id. Seen failing on the old code (continued row `None`, tail
row the stale id).

**Not tried.** A real continued session across a scanner reboot; the rows are hand-built
`TrackRow`s.

## 4. A bundle saved without results warns about files left out on purpose

**Cause.** `bundle::write` left `outputs/merged.ply` and `outputs/mesh.ply` out of the zip but
carried the project file verbatim, so its `outputs` entries named files the bundle had left out on
purpose. `load_readable` treats every missing `OutputRecord` file as unreadable: false warning on
every open, phantom entries carried by every later save, "not copied from …" on Save As Project
Folder.

**Fix.** `bundle.rs::write`: when the results are left out and the project file names
Results-classified outputs, the bundled project file is written with those entries stripped (new
`Source::Stripped`: the stripped bytes go into the zip and the manifest; the recorded state is the
working folder's own file, so a clean save shows no unsaved change). The folder's own project file
is not touched (a project folder that has these files does not lose them), and with the results
included every entry stays, so a really missing or damaged file still warns.

**Tests** (both seen failing on the old code): io `a_bundle_without_results_carries_no_entries_for_
them` (the bundle names none, the folder keeps its own, a full bundle keeps its entries, a
save-back that leaves them out strips them and shows no unsaved change) and app
`a_bundle_saved_without_results_opens_without_warnings_and_saves_without_phantom_entries` (the
reviewer's scenario turned round: no unread outputs, no "Could not read", no "not copied from", no
carried entries).

**Not tried.** A real window; Save As Project Folder from a bundle tab was driven through the
app's own save path in the test.

## 5. A deleted pass in a bundle's working folder looks like an unsaved change

**Cause.** `workdir::changed_files` walked every classified file without filtering
`deleted_passes`. After a clean save that deleted a pass (its files stay in the working folder so
Undo works, the bundle leaves them out), every one of its files read as an unsaved change, and the
next start offered to recover "unsaved changes" from a cleanly saved bundle.

**Fix.** `workdir.rs::changed_files` skips the files of the passes named in `deleted_passes` (read
from the project file; an unreadable project file means no filter), both in the walk and in the
entries-not-seen extend. Real changes are still found, also when a pass was deleted and something
else changed.

**Test.** `a_deleted_pass_in_a_bundle_working_folder_is_not_an_unsaved_change`, seen failing on
the old code (it reported `pass-2/keyframes.bin`): a clean save after deleting pass 2 leaves no
changed files, a real edit to pass 1 is still found (and disappears when reverted), and the
orphaned leftover is offered with nothing to recover.

**Not tried.** A real crash of the app; the leftover state is constructed with the workdir test
helpers.

## Verification

- Every new test was first run against the old code and failed for the reviewer's reason (phase 1);
  the Track Again use-time test was additionally seen failing with only its fix reverted (Replace
  went through and said "Replaced …").
- Targeted runs on the fixed code: the six new app tests pass; `scancraft-io --lib` 151 passed,
  0 failed (includes the legacy kill matrix, 86 operation boundaries).
- Final check A: `cargo test --release -j 4 -p scancraft-io -p scancraft -- --skip discovery`
  exit 0 — app lib 1208 passed / 0 failed / 41 ignored (2 discovery tests filtered out),
  e2e_pipeline_test 1 passed, scancraft-io lib 151 passed / 0 failed, real_scans ignored (needs
  the published test set).
- Final check B: `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` exit 0. Verified
  from a cleaned app target (`cargo clean -p scancraft --target …`, verbose): it type-checks the
  app bin (`main.rs`, the whole app with the new tests) and the e2e integration test for
  x86_64-pc-windows-gnu, both with `--emit=dep-info,metadata`, plus the build script and every
  dependency crate (scancraft-io among them). No Windows machine here — a cross-check, not a run.

## After the review

An independent review of `90f92a4..e3eaca73` (its branch `agent/j-20261228-065442-a232`, nothing of
it merged) found two problems. Both hold in the code and both are fixed — finding 1 in `1c52f610`
with the app test in `f2e42617`, finding 2 in `1c52f610` — each with a test seen failing without
its fix.

### 1. HIGH: a new recording in a deleted pass's folder was removed unasked at the next start

**Holds.** `workdir::changed_files` skipped every file of a pass named in `deleted_passes`, in the
walk and in the entries-not-seen extend. After delete-and-save, Undo, Continue Pass (the recording
goes to `pass-<id>/raw-1.bin`, `capture.json` updated) and a stop before the next save, the project
file on disk still listed the pass as deleted, so all of its files were ignored, the folder read as
clean and `check_leftovers` removed it with `discard_quietly` — the new recording was the only copy
of that scan.

**Fix.**
- `bundle::write` (save back) records the state of every file of a deleted pass although it goes
  into no bundle: the recorded entry is reused when the file is unchanged since it was taken
  (nothing hashed then), hashed fresh otherwise (`state_of_left_out_file`).
- `workdir::changed_files` compares against that state instead of filtering: unchanged since the
  save is not a change, new or updated after it is. A recorded file of a deleted pass that is gone
  from the folder stays filtered (nothing of it is left to recover). A folder last saved by a
  version that recorded no such state reads every file of a deleted pass as new — kept and asked
  about, never removed unasked (the safe direction; the old false positive returns only for
  leftovers older builds left).

**Tests.** `a_file_written_into_a_deleted_pass_folder_after_the_save_is_an_unsaved_change` (io):
a clean save after deleting pass 2 leaves nothing to recover; a new `pass-2/raw-1.bin` and an
updated `pass-2/keyframes.bin` written after it are listed (an unchanged `pass-2/keep.txt` is not),
and the orphaned leftover is offered with them. Seen failing two ways: with only the old filter
restored it reports `changed: []` (the folder would be discarded unasked — the reviewer's
scenario); with only the old `save_back` the clean save itself reads as changes. And
`a_recording_written_into_a_deleted_pass_folder_after_the_save_is_asked_about_at_the_next_start`
(app, the reviewer's scenario through the app): delete pass 2, save, write a recording and an
update into `pass-2/`, crash — the next start lists the folder with its changed files and asks.
Seen failing on the old code with the reviewer's own proof: `Orphaned { changed: [],
bundle_changed: false }`.

### 2. MEDIUM: bundles already saved without results still warned and still carried the entries

**Holds.** The previous fix was only in the writer; the reader was unchanged. A bundle an older
version saved with the results off carries a project file whose output records name files that are
not in the bundle: every open warned ("Could not read the merged model, the mesh … open the project
again to retry" — retrying cannot help) and every save carried the phantom entries again
(`unread.kept_outputs`).

**Fix**, at the extraction choke point rather than in the app's reader, so every reader benefits
(open, Add Project, read-only, replay all unpack through `Bundle::extract_to`): when the manifest
says `contents.results = false`, `extract_to` drops the output records whose files are not in the
bundle (`drop_dangling_outputs`) and records the rewritten project file's own state, as
`Source::Stripped` does on a save, so a clean open shows no unsaved change. A bundle whose manifest
means to hold the results (or has none) keeps its records — a file missing there is a real loss and
must still warn — and so does a record whose file is in the bundle after all.

**Test.** `a_bundle_an_older_version_saved_without_results_opens_without_phantom_output_records`
(io), with a hand-built old-shape bundle (project file names merged + mesh, no outputs entries,
manifest `results = false`): opening drops the records, the rewritten project file is not an
unsaved change, a save with the results included carries none and `verify` is clean; the
`results = true` gate and the file-present case keep their records. Seen failing on the old code
(the dangling records stay). No app test was added: building the old-shape bundle needs the `zip`
crate, which the app does not depend on; the app-level warning path is pinned by the existing
`audit_tests.rs` tests.

### Also

- The review's not-counted note is unchanged and still safe: after a bundle Save without results,
  `outputs/*.ply` in the working folder read as unsaved changes at the next start (the folder is
  asked about, not removed unasked). The `Source::Stripped` comment that overclaimed ("a clean save
  shows no unsaved change") now says so for the project file only (`f2e42617`).
- Known limit, stated here rather than fixed: a working folder recovered from a crash of an older
  build whose bundle was saved without results still carries its dangling output records until the
  next save (fresh opens are fixed); and a folder last saved by an older build reads every file of
  a deleted pass as an unsaved change (asked about, never removed unasked).
- Verification of this round (final tree `f2e42617`): `scancraft-io --lib` 153 passed / 0 failed;
  final check A `cargo test --release -j4 --no-fail-fast -p scancraft-io -p scancraft -- --skip
  discovery` exit 0 — app bin 1209 passed / 0 failed / 41 ignored (2 discovery tests filtered out;
  1208 + the new app test), e2e_pipeline_test 1 passed, scancraft-io lib 153 passed / 0 failed,
  real_scans ignored (needs the published test set); final check B
  `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` exit 0. No Windows machine, no
  window, no scanner here.

## Second review (run 5): three findings, all fixed

An independent second review of `90f92a4..65a61c97` found three problems (its branch
`agent/j-20261228-065443-1da5`, nothing of it merged). All three hold in the code; all three
are fixed, each with a test seen failing on the old code (`65a61c97`) and passing on the fixed
tree. Finding A's origin is older than this range (the base code does the same — the reviewer
ran it); it is the same recording finding 1 of the first review was about, one step later.

### A. MEDIUM: Open, then Save, then close still deleted the new recording without asking

**Holds.** The reviewer's trace, confirmed by test on the old code: the recovered tab did not
offer the deleted pass (`unsaved_pass_folders` skipped `seen_passes`), its Save recorded the
new recording's state although the file goes into no bundle (`state_of_left_out_file` hashed
it fresh), so the tab counted as saved and closed without a question, removing the working
folder with the recording. `bundle_lacks_recordings` also skipped deleted passes.

**Fix, two halves.**
- io (`bundle.rs`, `workdir.rs`): a file that already read as an unsaved change when the
  working folder was opened (`WorkFolder::open_changed`, computed in `marked()` from
  `changed_files`) gets no freshly recorded state on a later save (`skip_fresh`, plumbed
  through `save_back`). It goes into no bundle, so recording its state would mark it as saved
  and the next start would remove it unasked; with no state it keeps reading as a change —
  kept and asked about, never removed unasked. The recorded state is still reused when the
  file matches it (checked first), so a clean save still shows no unsaved change, and the io
  test that pins a file written *between* open and save (`keep.txt`) is unchanged.
- app (`app.rs`, `app_project.rs`): `unsaved_pass_folders` offers a deleted pass's folder for
  Recover (bundle tabs only) when one of its recording/capture files changed since the folder
  was opened or last saved — the deletion's own leftovers are not offered;
  `bundle_lacks_recordings` counts a deleted pass's raw file only when it reads as changed
  (live passes keep the old rule; on a lock or enumeration error the safe direction); the
  save-completion path holds a close or quit that waits for the save when the bundle still
  lacks raw recordings, with a warning ("the raw recordings in <dir> are in no bundle: closing
  the tab would delete them. Recover the pass first to keep them") instead of closing and
  deleting them. A close-save forces `RawRecordings` into the contents (`app_project.rs`), so
  the guard fires only when recordings genuinely go into no bundle — the deleted-pass case;
  the live-pass flow is unchanged (pinned by the existing audit tests, re-run green). A save
  to another place no longer tries to copy a deleted pass's folder; the open notice and toast
  distinguish never-saved folders from deleted passes with a new recording.

**Tests.** io `a_change_flagged_when_the_folder_was_opened_is_not_marked_as_saved_by_a_later_
save` — seen failing on the old code (the save laundered the recording: `changed: []`) — and
app `a_recovered_recording_in_a_deleted_pass_folder_is_offered_and_never_closed_away_unasked`,
the reviewer's scenario through the app: capture, save as bundle, delete the pass, save, a new
recording in its folder, crash; the next start offers the folder, the save leaves the tab
unsaved, closing asks, a close that waits for its save is held with a warning, Recover makes
the pass again and a save on the way out keeps the recording in the bundle. Seen failing on
the old code at its first app-level assertion (the folder is not offered: `[]` vs `[2]`).

### B. LOW: a bundle the old code saved twice warned on every open, for good

**Holds.** The cleanup ran only when the manifest said `results = false`. The old code's plain
re-save wrote `results = true` (its settings) while its entry list still named no output file
(they were never in the folder), so the records dangled all the same and every open warned
("open the project again to retry" cannot help).

**Fix.** `bundle.rs::extract_to` drops a Results-classified output record whenever its file is
neither extracted nor named in the manifest's entry list — not only when the manifest says
`results = false`. A file the manifest names but the bundle does not hold is damage: its
record stays and warns (a real loss must still warn). A bundle without a manifest keeps every
record (its intent is unknown).

**Test.** The existing io test `a_bundle_an_older_version_saved_without_results_opens_without_
phantom_output_records` re-pinned: its `results = true` case now expects the dangling records
dropped (the old gate was the bug — the reviewer's run showed the old code's re-save producing
exactly that shape), a new damage case (the manifest names `outputs/merged.ply`, the bundle
lacks it) keeps that one record, and the file-present case is unchanged. Seen failing on the
old code (the records stay). The old `results = true` expectation pinned the buggy gate; it
was updated with this justification, not weakened.

### C. LOW: an unreadable file of a deleted pass made Save fail

**Holds.** Save hashed the deleted passes' files that have no recorded state (a raw recording
the bundle leaves out), and the `?` turned any read error into a failed save — although the
bundle leaves those files out anyway. Before these commits the files were never opened.

**Fix.** `state_of_left_out_file` returns no state when the file cannot be read (open or hash
fails). No state reads as changed at the next start — the safe direction: kept and asked
about, never removed unasked — and the save goes through.

**Test.** io `an_unreadable_file_of_a_deleted_pass_does_not_stop_the_save` (unix; chmod 000 on
`pass-2/raw-1.bin`): the save succeeds and the file still reads as an unsaved change. Seen
failing on the old code (`Permission denied` failed the save). A Windows file lock was not
tried (no Windows here); the chmod case is the Linux stand-in for it.

### Also

- The reviewer's not-counted note (in a project with no merged model or mesh, `delete_pass`
  leaves the tab marked saved, so closing would not ask and the deletion would be lost) is
  pre-existing, outside this range, and was not addressed here — worth a separate look, as the
  reviewer said.
- Known limit, unchanged from the base: a file written into a deleted pass's folder between
  the folder's open and a save in the same live session (e.g. Undo, Continue Pass, re-delete)
  still gets a fresh recorded state — `open_changed` covers only what was already flagged at
  open. The next start after a crash still asks (finding 1's fix); only the laundering across
  a save within one session remains as it was.
- Verification of this round: every new test was first run against the old code (`65a61c97`)
  and failed for the reviewer's reason — the three io tests in a detached worktree (recording
  laundered / save errors `Permission denied` / dangling records kept) and the app test in the
  repo with the four pre-fix files restored (the deleted pass's folder not offered). On the
  fixed tree: `scancraft-io --lib` 155 passed / 0 failed; the new app test passes; targeted
  dev-profile subsets over the touched areas (save 160, close 58, quit 20, raw 29, recording
  35, recover 41, bundle 28, deleted 7, leftover 4, staging 2, audit 85, dirty 1) all green.
  Final check A on the final tree (`f8b049aa` + this report): `cargo test --release -j 4
  --no-fail-fast -p scancraft-io -p scancraft -- --skip discovery` exit 0 — app 1210 passed /
  0 failed / 41 ignored (2 discovery tests filtered out), e2e 1 passed, scancraft-io lib 155
  passed / 0 failed, real_scans ignored (needs the published test set). Final check B:
  `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` exit 0. No Windows
  machine, window or scanner here.
