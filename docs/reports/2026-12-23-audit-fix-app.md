# Fixes of the audit findings in the app (2026-12-23)

The findings of [audit-data](2026-12-23-audit-data.md) (D…, by their rank there) and
[audit-user](2026-12-23-audit-user.md) (U…) that can lose a scan or show an old result. Made in a sandbox without a
GPU, scanner or screen: checked by tests, nothing was looked at in a window.

Every fix has a test that failed on the audited code (start commit `bfecb15`) for the reason of the finding. The
tests are in `apps/scancraft/src/audit_tests.rs`, unless a file is named.

## What was fixed

| Finding | What the user sees now | Test | Commit |
| --- | --- | --- | --- |
| **D1** a new project replaces another one | The question "Another Project Is There". Save Anyway renames the other project's folder and keeps it (another *bundle* is replaced, the question says so); Save As… proposes a free name. The default folder is a free one | `a_new_project_never_replaces_another_project_folder_without_asking`, `…_another_bundle_…` | `4dbb454` |
| **D2** (A) Save As… while closing deletes the recordings | Before a tab closes, recordings that its bundle left out are asked about; saving from the question puts them into the bundle | `save_as_in_the_close_question_…`, `save_all_in_the_quit_question_…`, `a_bundle_tab_asks_before_closing_…` | `68b1f29` |
| **D3** a cut save makes the project impossible to open | A save that fails leaves the project as it was (all files are written first, then put in place) | `a_save_that_fails_at_any_byte_leaves_the_project_as_it_was` | `538dc3f`, `800e656` |
| **D6** an unreadable file is deleted by the next save | The project opens without the part, the message names it, and saves keep the file | `a_file_that_cannot_be_read_costs_only_its_part_and_a_save_keeps_it` | same |
| **D4, U1** Undo removes the newer scan | A capture is a step: "Undid Scan Pass 2 · Pass 2 is out of the project · Redo brings it back". Frames of an undone Continue are discarded, also in the saved project | `undo_after_a_scan_…`, `undo_of_continue_pass_…`, `undo_and_redo_of_everything_…`, `undoing_a_step_of_a_pause_…`, `an_empty_capture_is_no_step_…` | `89ecd34` |
| **D5** a failed first Save as Bundle deletes the recordings | They go back to where they were. If that fails too, the folder that holds them stays and is named | `a_failed_first_bundle_save_keeps_the_raw_recordings` | `5b8bb99` |
| **D7** a capture during a save | Start, Space, New Pass and the scanner's button are refused while another operation runs | `no_capture_starts_while_a_save_runs` | `834a838` |
| **D8** deleted passes in bundles, "never saved" | Bundles leave them out and say so; they are no longer reported as never saved. Their files stay in a project folder, and Delete Pass says that | `a_deleted_pass_goes_into_no_bundle_…` | `23157fb` + `2d17eb0` |
| **D9** a pass kept for its recording | It can be saved, and opening a project no longer replaces it | `a_pass_kept_for_its_recording_can_be_saved_…` | `2a61e87` |
| **D11** (B) Undo in an opened project | The project opens in its own tab when this one has undo steps | `an_opened_project_does_not_inherit_…` | `2a61e87` |
| **D10** (11) tab switch right after Stop | The last frames come in when the tab is shown again | `a_pass_stopped_just_before_a_tab_switch_…` | `e786fa9` |
| **D12** (10) Stop in the first frames | A pass is called empty only when its last frame is in | `a_pass_stopped_in_its_first_frames_…` | `9c4071f` |
| **D13** (C) notes typed during a save | The project stays unsaved until they are saved | `notes_typed_during_a_save_…` | `3ae9cb0` |
| **D14** (9) one unknown scan setting | Only that setting falls back to its default | `a_setting_of_a_later_version_does_not_reset_the_others` | `538dc3f` |
| **U3** a second Reconstruct takes other passes | The mesh keeps what it was made from (also in the project). Input and Source name the passes. A line warns when some of several are not aligned | `a_second_reconstruct_and_a_point_export_…`, `the_input_is_named_…`, `a_mesh_written_by_an_older_version_…` | `5b0f06b` |
| **U2** old merged model and mesh | Changing a pass deletes what was made from it, with a message and an undo step, as cleaning does. This holds for Delete Pass, Discard / Restore Frame, Continue, Include in Merge and Merge weight. Aligning, resetting and scaling now name the merged model too (user audit, rank 7) | `results_do_not_outlive_…` (2), `a_moved_or_scaled_pass_…`, `a_result_stays_…` | `aa97b28` |

A review of these commits afterwards found nine weak spots in them, all fixed, each with a test that failed on
`741b718` (section "Found by the review"): `1a2db55`, `2ffa297`, `7182a26`. Two more rounds found ten more, fixed in
ten commits of their own (section "Found by the later reviews").

`23157fb` does not build without `2d17eb0`: leave out both or none. `aa97b28` (U2) needs U3's commit before it.

## How the tests failed on the old code

| Finding | Failure on `bfecb15` |
| --- | --- |
| D1 | "the other project was replaced: Saved 1 pass to …/Part": the notes on disk were "Tuesday's part", not "Monday's part". Bundle: "the other bundle was replaced: Saved 1 pass to …/Part.scancraftz (508 kB)" |
| D2 | "the raw recording is gone after a successful save" (close and quit); "the tab closed and deleted the only recording" |
| D3 | real 1 MB file system: "4 kB free: project changed by a failed save" and so on, 7 of 7 failed saves. Cut in `cleaned.ply`, the project did not open at all: "Could not open the project: the cleaned surface of Cleaned 1 cannot be read (… Truncated file …)" |
| D6 | the same text: 0 passes opened instead of 2 |
| D14 | the pass had Full-field HD and Feature instead of Cross Lines and Marker |
| D4, U1 | "the undo took back the rename and the newer scan with it: Undid Rename Pass (["Pass 1"])"; "the undone frames are in the saved project" 10, expected 5; a step undone after a pause: a frame count of 4, expected 9; round trip: 2 steps in the history, expected 5 |
| D5 | "the only copy of the raw recording is gone: Could not save the bundle: Conflict: … was changed by someone else since it was opened …" |
| D7 | "a capture started while the save moves the recordings" |
| D8 | "Opened Part · 1 pass · pass-1 in …/Part holds a recording that is not in the project (scanned, never saved); it is kept …" |
| D9 | "the opened project replaced the pass kept for its recording: Opened Other · 1 pass" |
| D10 | "the pass still shows the state at the stop": 96 points of 2 frames, expected 416 of 4 |
| D11 | "Undo brought the earlier scan into the opened project: Undid Clear Session" |
| D12 | "the pass was dropped although its worker still adds frames" |
| D13 | "the notes typed during the save are lost without a question: Saved 1 pass to …/Part" |
| U2 | "Scan 2 was deleted: the old result is still used by Reconstruct and Export"; "Discard Frame: the old result is still used by Reconstruct and Export"; "the merged model went without a word: Scan 2 was moved: deleted the mesh, which no longer match …" |
| U3 | "the next Reconstruct takes the hidden passes too": 4400 points, expected 1800 |

Tests of functions that did not exist before (the names and warning in Input / Source, a source written by an older
version, a result that stays) have no old failure.

## Found by the review

| What went wrong in the first version | Failure on `741b718` | Test |
| --- | --- | --- |
| A mesh or cleaning made anew after the old file could not be read was replaced by that damaged file when saving to a new place | "Copy: the new outputs/mesh.ply was replaced by the damaged one" | `work_redone_after_an_unreadable_file_replaces_it_for_good` |
| The same result came back after the user had saved, removed it and saved again | same test, second half (the first half fails first) | same |
| Continue Pass wrote a new capture record, picture list or marker list over one that could not be read | "Continue would replace pass-1/capture.json" | `a_pass_with_an_unreadable_record_is_not_continued_over_it` |
| Delete Pass or Clear Session right after Stop: Undo brought nothing back | "Undo does not bring the deleted pass back: Undid Delete Pass 1" | `a_pass_is_deleted_only_when_its_last_frames_are_in` |
| While the reference pass could not be read, an unaligned pass became the reference; later both counted as aligned | "an unaligned pass took the unread reference's place" | `an_unreadable_reference_does_not_come_back_as_aligned_to_a_stranger` |
| An unread mesh lost its passes, an unread merged model its Plane Cut | "the mesh no longer knows its passes" | `an_unreadable_result_keeps_what_it_was_made_from` |
| Passes without their cleaning were added to another tab as if whole | "added without its cleaning: Added 2 passes from Part" | `passes_of_a_tab_that_could_not_be_read_whole_…` |
| The raw recording of an unread pass was read into memory as a whole | "a recording of any size is read into memory" | `a_raw_recording_of_an_unread_pass_is_copied_as_recordings_are` |
| Saving an older project failed when only its `project.json` could not be replaced | the plain write fails the set (asserted in the test) | `a_file_the_save_can_do_without_does_not_fail_it` (`scancraft-io`) |

## Found by the later reviews

The first seven failed on `7182a26`, the last three on `8020306`.

| What went wrong | Old failure | Test | Commit |
| --- | --- | --- | --- |
| A save failed when a scan worker wrote the same capture file at that moment | "the save works: …/log: No such file or directory" | `another_thread_writing_the_same_file_…` (`scancraft-io`) | `d8c84fa` |
| What came in while a save ran counted as saved | "the file holds the outdated results and the project counts as saved" | `what_comes_in_while_a_save_runs_…` | `114f3b7` |
| Merge, meshing, cleaning and point export took a pass that lacked its last frames | "Reconstruct takes a pass that lacks its last frames" | `no_result_is_made_of_a_pass_that_is_not_finished` | `540f6b7` |
| A capture finishing in one tab was taken for the pass with the same number in another | "the undo emptied the imported pass" | `a_capture_finishing_in_one_tab_…` | `e22a534` |
| A read-only project saved over its source came without its recordings | "the saved project lacks files it names" | `a_read_only_project_saved_over_its_source_…` | `b7c69f4` |
| The unread cleaned model of an older project was deleted by the next save | "the cleaned model was deleted" | `an_unreadable_cleaned_model_of_an_older_project_stays` | `b5ebdec` |
| An unreadable live mask or calibration file was not named | "pass-1/live_mask.bin: Opened Part · 2 passes" | `unreadable_side_files_are_named_and_kept` | `8020306` |
| The fix for that left out the whole capture record, so the pass could not be replayed | "the whole capture record is left out (also for a replay)" | same | `196b51a` |
| A save that ended before the last frames of a capture were in counted as saved, and the tab closed | "saved without the last frames: Closed Part" | `a_save_that_ends_before_the_last_frames_are_in_does_not_count` | `e4f617f` |
| A save put its older capture files over those a late scan worker had just written | "an older capture record is back" | `a_save_does_not_put_older_capture_files_over_the_workers` | `71dc29f` |

## The measures of the brief

1. **A failing test per finding:** above.
2. **A save that fails:** the test cuts the save in every file it writes (before its first byte, in the middle, one
   byte short): the folder is byte for byte as before, the recording included. It also stops after each file while the
   finished files are put in place: the project opens every time, no pass is missing, and no old picture lies under a new
   place. On a real 1 MB file system no failed save changed the project folder. A bundle save cut in
   the middle (file size limit, 4 sizes) left the old bundle byte for byte and the recording in the working folder.
3. **Round trip** (scan, clean, scan again, continue, discard a frame, undo all, redo all): every pass and frame is
   back bit for bit, step by step and in one jump. Undone Continue frames are still stored, as discarded ones.
4. **Tests:** 745 passed in the app (30 ignored, as before), 84 in `scancraft-io`, 1 end-to-end; none failed or was
   run again. Before: 701, 80 and 1. The 43 tests in `audit_tests.rs` take 10 s together, without fixed sleeps.
5. **Undo memory:** a history of 5 steps (two scans, a cleaning, a Continue, a discarded frame) holds 7.7 MB beyond the
   open project; its biggest pass has 50 333 points (1.6 MB in one copy). A capture step holds no copy of the pass it
   makes. A Continue step holds the pass's points from before it, as every step that changes a pass does.

## Existing tests that were changed

- `a_new_pass_hides_the_earlier_ones_but_continuing_does_not` expected that a scan adds no history step. That was the
  fault itself (D4). It now expects one step, "Scan Pass 2", and still none for hiding.
- `imported_and_added_passes_round_trip` expected that a project does not open when one imported surface is missing. It
  now opens without that pass and names it (D6, as the brief asks).
- Two test helpers build a mesh result and name its new field (`source: None`).

## Decisions made for the owner

- **Results are deleted, not marked as outdated** (U2). That is the rule cleaning already had. The other way, a mark
  "older than its passes", deletes nothing but needs a new label in several places. Moving the Merge weight slider
  therefore deletes the merged model at once. Undo restores both.
- **Include in Merge and Merge weight are undo steps** and are grey while a capture or another operation runs.
- **Save Anyway over another bundle replaces the file**; over another project folder it keeps the other one under a free
  name.
- **Files of deleted and undone passes are never deleted from a project folder.** They take space there, and nothing
  offers to remove them. In a bundle's tab they are gone after closing (the delete message says that saving leaves the
  recording out).

## Left as it is

- A crash exactly between two renames can leave new files of one pass with old ones of another. The project opens.
- A picture file cut in half is not noticed. A missing `markers.json`, `marker_map.json` or `capture.json` is not named,
  because the project file does not list them; one that is there and cannot be read is.
- A merged model or mesh whose file could not be read stays in the project file also when its passes change before the
  next save, and is shown again once it can be read.
- A mesh saved before this change does not say what it was made from: any change of a pass deletes it (with the message),
  and Reconstruct takes all passes, by name. Cleaning a pass still deletes every mesh, also one of other passes.
- A pass whose capture record, live mask, calibration, picture list, markers, marker map or depth views cannot be read
  cannot be continued. If the file is damaged for good, that stays so: a new pass is the way on.
- When the project gets a new frame (Auto Orient, a new reference) while a pass cannot be read, that pass comes back as
  not aligned. This is only in the log at the time of the save.
- A save waits up to a minute for the last frames of a capture. If they take longer, the project stays unsaved and the
  message says to save again; nothing saves it by itself.
- After "Continue Pass" right after Stop, a late frame of the first capture counts to the Continue step.
- From the user audit, not in the brief: ranks 4 (what Make Solid takes), 5, 6 and 8 to 14.

## To look at in the window

1. Save a new project over an existing one: the question and its three answers.
2. Scan twice, Undo, Redo: the status line, the History list, what is shown.
3. Merge, then move the Merge weight slider: the message, and that the slider can still be dragged.
4. Reconstruct and Export with two imported passes that are not aligned: length of the Input line and the warning.
5. The message under the view when a pass with an accepted object loses a frame (two sentences, two lines).
