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
  (On a drive without hard links see "Review" below.)
- A picture file cut in half is not noticed. A missing `markers.json`, `marker_map.json` or `capture.json` is not named,
  because the project file does not list them; one that is there and cannot be read is.
- A mesh saved before this change does not say what it was made from: any change of a pass deletes it (with the message),
  and Reconstruct takes all passes, by name. Cleaning a pass still deletes every mesh, also one of other passes.
- A pass whose capture record, live mask, calibration, picture list, markers, marker map or depth views cannot be read
  cannot be continued. If the file is damaged for good, that stays so: a new pass is the way on.
- When the project gets a new frame (Auto Orient, a new reference) while a pass cannot be read, that pass comes back as
  not aligned. This is only in the log at the time of the save.
- A save waits up to a minute for the last frames of a capture. If they take longer, the project stays unsaved and the
  message says to save again; nothing saves it by itself.
- After "Continue Pass" right after Stop, a late frame of the first capture counts to the Continue step.
- Ranks 4 to 14 of the user audit: done in part 2 below.

## To look at in the window

1. Save a new project over an existing one: the question and its three answers.
2. Scan twice, Undo, Redo: the status line, the History list, what is shown.
3. Merge, then move the Merge weight slider: the message, and that the slider can still be dragged.
4. Reconstruct and Export with two imported passes that are not aligned: length of the Input line and the warning.
5. The message under the view when a pass with an accepted object loses a frame (two sentences, two lines).

# Part 2: user audit, ranks 4 to 14 (2026-12-24)

The numbers are those of "Final list, ranked by damage" in [audit-user](2026-12-23-audit-user.md). The tests are in
`apps/scancraft/src/audit_texts_tests.rs`. Each failed on part 1's code (`5f39816`) and passes now. Again without a
GPU, scanner or screen.

| Finding | What the user sees now | Test | Commit |
| --- | --- | --- | --- |
| **4** what Make Solid takes | Input names the passes; "Left out: Scan 2 (not aligned), Scan 3 (left out of Merge)" in the card and the status; a warning that the cleaning of the merged model is not used; Reconstruct uses pass markers only if all its passes are placed | `make_solid_names_the_passes_…`, `make_solid_says_that_the_cleaning_…`, `reconstruct_removes_no_marker_sites_of_another_frame` | `69b7505` + `d5b66ff` |
| **5** the depth window stays behind | An untouched window follows the scan mode, and the notice says so. New Pass, Same / Other Settings takes window, exposure, gain and laser settings from the pass's last capture, with what was changed while it ran. Continue's tooltip says what comes from the setup | `an_untouched_depth_window_…`, `a_new_pass_with_the_same_settings_…`, `continue_says_which_settings_…`, `a_user_who_changes_nothing_…` | `8b2082b` |
| **6** the point limit | It counts the running pass. "Live view full at 3,000,000 points · the capture goes on, Stop shows every point"; Scan Setup: "Points shown live per pass; the pass keeps all." | `the_point_limit_counts_…` | `3a590cd` |
| **7** moving a pass deletes the merged model | Part 1 (`aa97b28`) gave all four ways the one rule with message and undo. New: the text is right for one result ("… the merged model, which no longer matches. Undo restores it."), and each way has a test with a merged model alone | `moving_or_scaling_a_pass_…` | `c162e6f` |
| **8** the export replaces files | "Bracket points.ply" for the point cloud, "Bracket.ply" for the mesh; "Replaces the existing file" in the card | `a_point_cloud_and_a_mesh_…`, `the_export_card_says_…` | `d977b65` |
| **9** Global Marker without its map | "Waiting for the marker map · aim at four or more of its markers", after 10 s also "or choose another map in Scan Setup"; in every scan mode, and in the status bar. Text only | `a_pass_that_waits_for_its_marker_map_…` | `0d04333` |
| **10** Near and Far in the laser modes | Grey, at 150 and 450 mm, with "The laser modes use a fixed range of 150–450 mm"; the dock, the distance strip and the locked line show the same, and no notice claims a new window. Cross Lines + Color keeps the sliders, the tooltip says that they limit the dots. The window is **not** passed on | `near_and_far_show_the_fixed_range_…` | `77f8bba` |
| **11** hints of the wrong mode | The view, the status bar and "Move back" judge by the running pass, with the setup's exposure and gain, which apply live | `a_continued_pass_gets_the_hints_…` | `3b73e11`, `7d9da2b` |
| **12** the strip contradicts itself | The line "Continue would use …" is gone. Continue is refused there as before: the owner decides | `the_strip_does_not_contradict_…` | `69b6965` |
| **13** grey buttons | Every button of the audit's table says why. Stop in the dock works while the capture starts | `grey_buttons_of_…` (3), `stop_in_the_dock_…` | `845c24c` |
| **14** labels | Isolate Object names its pass; "Not saved: nothing to save yet" (the real reason); "From Pass 1, deleted pass"; "Merged 1 pass"; "Clear All" in the history. The undo steps for Include in Merge and Merge weight came with part 1 | `isolate_object_names_…`, `a_refused_save_…`, `a_merged_model_names_…` | `8925720` |

Take `69b7505` and `d5b66ff` together (the first lacks its test file), and `69b6965` with `845c24c` (the last line of
the strip's test needs it). `604898a` adapts three existing tests to 8 and 10.

**Found on the way (13):** the kit's buttons are only drawn grey, egui does not count them as disabled. Eight reasons
in Scan Setup and the strip, "Continue This Pass" among them, were in the code but never shown. They are now.

## How the tests failed on part 1's code

| Finding | Failure on `5f39816` |
| --- | --- |
| 4 | "Input \| 1 placed pass \| …": no name, nothing about the pass left out; "Input \| 3 placed passes \| …" without a word about the cleaning; "a site of another pass was cut: Reconstructed 199,951 triangles … · 1 marker removed" |
| 5 | "Cross Lines' window cuts what VCSEL Rapid sees beyond 350 mm": 200–350, expected 200–600; the new pass ran with 200–350 mm and gain 7 where its pass had 250–480 mm and gain 1; the tooltip "Runs on this pass's own settings (…), not the setup's." |
| 6 | "earlier passes use up the live view of the new one: 0 points shown" |
| 7 | "Scan 2 was moved: deleted the merged model, which no longer match. Undo restores them." |
| 8 | "the second export replaces the first": both `Bracket.ply`; the card had only "Saves to …/cloud.ply" for a file that was there |
| 9 | no message in the view, "Tracking idle" in the status bar |
| 10 | "Depth window set to 200–350 mm for Cross Lines." |
| 11 | "Tracking lost · aim back at the scanned area", expected "… at the markers" |
| 12 | "The setup now differs: Continue would use Full-field HD · Feature tracking · Everyday object." under the grey button |
| 13 | 22 cases checked: 19 with no tooltip at all, 3 with one that only describes the function; the dock's Stop did nothing while the capture started |
| 14 | "Input \| Scan passes · 17,964 points"; "Enter a folder or bundle file for the project" with nothing to save; "From \| Scan 1, Scan 3" with Scan 2 gone |

Not shown to fail on their own, because an earlier line of the same test fails first: "Merged 1 pass", "Clear All", the
dock's and the strip's range in finding 10. The recorded settings are part 1's: there the test finds 0 changed lines
instead of 11.

## The settings sent to the scanner

Recorded on part 1's code and compared by `a_user_who_changes_nothing_scans_with_the_same_settings_as_before`: what a
start gives the driver (exposure, gain, laser power and exposure, motion, detail, colour) and the depth window of the
scan worker. All 42 combinations of scan mode, tracking and object the POP 4 offers, the state after connecting, and
all 20 changes from one scan mode to another: 63 lines, in `apps/scancraft/src/audit_start_settings.txt`. 52 are equal.
The other 11 all start VCSEL Rapid and differ **only in the depth window**, as finding 5 asks. The drivers were not
touched.

| Scan mode | Tracking | Exposure, gain | Motion | Window before | Window now |
| --- | --- | --- | --- | --- | --- |
| Full-field HD | Feature, Color | 3000 µs, 1 (Dark 5400, 4; Face 4600, 2) | handheld | 250–500 | the same |
| Full-field HD | Marker, Global Marker | 3000 µs, 1 | auto | 250–500 | the same |
| VCSEL Rapid | Feature, Color | 3000 µs, 1 | handheld | 250–500 (from Full-field HD), 200–350 (from a laser mode), 200–600 (from Hybrid HD) | **200–600** |
| Hybrid HD | Feature, Color | 3000 µs, 1 | handheld | 200–600 | the same |
| Cross Lines | Marker, Global Marker | 3000 µs, 1 | auto | 200–350 (not used by the lines) | the same |
| Cross Lines | Color | 3000 µs, 1 | handheld | 200–350 (the dots) | the same |
| Single Line | Marker, Global Marker | 3000 µs, 1 | auto | 200–350 (not used by the lines) | the same |

Everywhere: laser power 5, laser exposure automatic, detail 0.5 mm, colour on. The wider window makes VCSEL Rapid's
stereo search wider, so each frame takes longer to compute; not measured.

## Decisions and limits

- **New Pass, Other Settings** also starts from the pass's window, exposure and gain. A pass without a capture record
  keeps the setup's.
- A window the user set stays when the mode changes, as long as it fits the new mode.
- A merged model saved by an older version counts as cleaned if the project says so or has a Plane Cut on it; other
  cleaning of it is not known, so the warning can be missing.
- When the live view is full, the frame's whole batch of points is left out, not a part of it.
- The picture in the Camera View still opens on the setup's kind (Colour or IR), also for a continued pass.
- The depth preview's colours still use the window from the settings in the laser modes (`worker.rs`, off limits).
- Four existing tests were changed. `accepting_an_alignment_drops_stale_results_…` expected "Undo restores them" for a
  mesh alone; it now checks the whole sentence in the singular. `an_unsaved_project_exports_into_documents_scancraft`
  expected "Untitled project.ply" for a point cloud. `laser_rows_show_in_laser_modes_only` and
  `the_laser_rows_fit_beside_the_image_…` counted Near and Far as live sliders in a laser mode without Color: they
  check all five with Color tracking now, the second one also the layout with Marker.

## Tests

767 passed in the app (30 ignored, as before), 84 in `scancraft-io`, 1 end-to-end; none failed or was run again. After
part 1: 745, 84 and 1. The first full run of part 2 had 3 failures, the three tests adapted in `604898a`. The 22 new
tests took 35 s together beside two builds, without fixed sleeps.

## To look at in the window (part 2)

`scancraft.exe --auto "<steps>"`; a step that takes a picture is `shot`.

1. Make Solid with an unaligned pass: do Input, "Left out" and the warning fit the card? `tool:makesolid,wait:1,shot`
2. The laser modes' grey Near and Far and the tooltip: `mode:crosslines/marker,cameraview,wait:1,shot`, then rest
   the mouse on the slider. Then `mode:crosslines/color`: the sliders must be back.
3. Scan Setup after a change from Cross Lines to VCSEL Rapid: the notice about the window. `scansetup,shot`
4. After Stop with a changed setup: the strip, and the tooltip on the grey Continue This Pass.
5. Global Marker on a map of another place, for more than 10 s: is the long message readable in a narrow window?
6. Export twice: "Replaces the existing file" in amber above "Saves to …". `tool:export,shot`
7. Continue a Cross Lines pass while the setup shows Full-field HD, and look away from the markers. `continue:1`

# Review (2026-12-24)

An independent review of `49702ed` found seven faults, three medium and four low. All seven held and are fixed. The
tests are at the end of `audit_tests.rs`; each failed before its fix for the reason given.

| Finding | What the user sees now | Test | Failure before |
| --- | --- | --- | --- |
| **A** (medium) one file that another program holds open leaves a mixture of the old and the new save | The save fails and the project is as it was: files already replaced are put back. If one cannot be, the message names it | `a_save_that_cannot_replace_one_file_leaves_the_project_as_it_was`, `a_file_that_cannot_be_replaced_takes_the_whole_set_back` (`scancraft-io`) | "36 of 38 failed saves changed the project" |
| **B** (medium) an unread merged model or mesh comes back as current after its passes changed | The rule of the readable results: "The merged model that could not be read no longer matches. Saving leaves it out, Undo keeps it." Also after Clear All and after turning the project, where it could not move along | `an_unreadable_result_does_not_come_back_after_its_passes_changed`, `an_unreadable_mesh_stays_when_other_passes_change` | "outdated and back as current", 10 of 10 (delete, clean, scale, move, leave out of Merge; merged model and mesh) |
| **C** (medium) an unread pass is also called "never saved" | Only the folders of passes that really were never saved are named | `an_unread_pass_is_not_called_never_saved` | "Could not read Captured 1 … pass-1, pass-7 in … hold a recording that is not in the project" |
| **D** (low) the app takes its own half save for another project | The recordings are copied first, and a save that fails removes its copies: trying again works | `a_save_that_cannot_copy_the_recordings_can_be_tried_again` | "Copy holds another project: Copy, 2 passes." |
| **E** (low) closing after the only scan was undone offers a save that cannot work | "… has no scans left, so there is nothing to save · Redo brings back what was undone. Discard Changes deletes its raw scan recordings (…)", without a Save button. A refused save says the same | `closing_after_the_only_scan_was_undone_does_not_offer_to_save` | "Save them before closing? \| Save As…" |
| **F** (low) the strip says that Continue uses only the pass's settings | "… own settings with the setup's exposure and depth window" | `the_strip_does_not_contradict_…` (one line added) | the old sentence |
| **G** (low) Save Anyway renames a folder that holds the open project | Refused before anything is asked or renamed: "… holds another project and also …, which is open. Choose another folder". This holds for the projects of all tabs | `a_save_never_renames_the_folder_that_holds_the_open_project` | "the open project was renamed away: … No such file or directory" |

`an_unreadable_mesh_stays_…` guards against dropping too much; it passed before as well.

**Measured again**, with a temporary test that is not in the tree:

- A full 1 MB file system: 22 saves with 0 to 300 kB free. 14 failed and left the project byte for byte as it was; 8
  had room and worked.
- A file locked by the system (`chattr +i`), each of the 18 files of the project in turn: 16 saves were refused and
  changed nothing. The other two files were pictures the new save no longer uses: it worked, and they stayed on disk.
- The round trip (undo all, redo all) and the settings of the 63 start situations are tests and pass unchanged. A
  history step additionally holds the list of unread results, which is empty in a project that was read whole.

**Tests:** 774 passed in the app (30 ignored, as before; 767 before this review), 85 in `scancraft-io`, 1 end-to-end.
None failed or was run again.

**Limits**

- Not run on Windows. There "held open" is only simulated, by a switch in the tests that makes one file refuse.
- Drives without hard links (exFAT, FAT) are simulated the same way. There the old file is renamed for a moment
  instead of getting a second name, so a power cut exactly then can leave that file only as `<name>.old.tmp`. The
  project file is always replaced in one step.
- After a save has left out an unread result, Undo brings back the passes but not that result: its file is gone. The
  message says so beforehand.
- A file that is no longer used and cannot be deleted stays on disk, now with a line in the log. If it is a pass's
  `markers.json` or `marker_map.json`, it is read again at the next open (seen by the review, only read).
- Quit with an emptied project among the tabs: Save All stops there with the message of E.

## Third review (2026-12-24, agent pool job j-20261224-135448-dd10)

Fixes for the save/open findings of the third review, on the joint integration branch
(`agent/j-20261224-135448-dd10`). All tests run with `cargo test --release -j 4 … -- --skip discovery`
on Linux; nothing was clicked through in a window.

| Finding | What changed | Test (seen to fail with the rule off) |
| --- | --- | --- |
| SAVE-3 (medium) Import Scan / Add Project reuse a never-saved scan's folder and overwrite its capture record | One `free_pass_id` with the `pass_folder_taken` loop for scans, imports and added passes; `imports::remap` asks for every id it gives | `an_import_or_an_added_pass_never_takes_the_id_of_a_pass_folder_on_disk` |
| SAVE-1 (medium) Save As writes nothing when the old folder's raw recordings cannot be copied | A folder tab's save no longer fails when `copy_item_files(old, …, RawRecordings)` errors: the project is written and the message names the recordings and where they stay. Bundle tabs keep the error (their working folder is removed after the save). `walk_files` errors name the path | `a_save_as_writes_the_project_when_the_old_folder_is_gone` |
| Second reader, medium: saving a recovered bundle as a project folder loses a never-saved scan's capture record | New `workdir::copy_pass_folders` copies the whole folder of every pass the project does not name (raw + capture.json + tracking.csv + calibration), before `copy_item_files`, in both the folder-save and the bundle-save path | `a_save_copies_the_whole_folder_of_a_scan_that_was_never_saved` |
| SAVE-2 (low) on a drive without hard links a briefly held file fails the save at once | `fsutil::rename_replace` waits on raw_os_error 5/32/33 (`is_briefly_held`); a new `remove_waiting` is used in `put_back` and for `.old.tmp` cleanup | `briefly_held_errors_are_the_windows_sharing_ones` (cfg(windows) assertions; the wait itself is Windows-only) |
| SAVE-4 (low) a failed save to a proposed name cannot be tried again there | The proposal refusal requires `storage::occupied(&target).is_some()`; an empty folder the failed save created does not refuse the retry | `a_failed_save_to_a_proposed_name_can_be_tried_again_there`, `a_proposed_name_really_taken_is_still_refused` |
| SAVE-5 (low) after Save Anyway a parked read-only tab reads from the wrong project | `source_moved` is called for the stores of all tabs, parked ones too | `a_parked_read_only_tab_follows_its_source_when_another_tab_renames_it` |
| SAVE-6 (low) the "cleaned" mark of an unread merged model is lost at the next save | `Unread::merged_cleaned` keeps the mark; `write_project` writes it into the settings when the merged model is kept; a new merged model clears it | `an_unreadable_cleaned_merged_model_keeps_its_mark` |
| SAVE-7 (low) "Cleared all scan data" leaves out passes that could not be read | Clear All keeps the unread passes (nothing unread is deleted) and says so: "Cleared all scan data except Pass 2, which could not be read" | `clear_all_says_when_a_pass_that_could_not_be_read_stays`, `clear_all_with_nothing_unread_says_the_plain_message` |
| SAVE-8 (low) a complete save is reported as failed when the late capture files cannot be written | `SaveInput::write` returns a note instead of an error when the late `capture::write` fails after `save_keeping` put the whole project in place: the save is reported as done (with the note), the copied recordings stay, the stamp is updated, the tab stays marked as changed | `a_late_capture_record_that_cannot_be_written_is_a_note_not_a_failed_save` |
| Second reader, low: `bring_along` leaves a kept part whose drive is gone behind without a word | `bring_along` returns `Ok(false)` when a kept file is missing at the old folder; `write_project`/`save_keeping` return the list of relative paths; the save message names the files and the old place they stay at | `a_save_names_the_kept_files_that_were_not_brought_along`, `a_save_that_brings_every_kept_file_along_has_no_note` |

**Existing test changed:** `a_save_that_cannot_copy_the_recordings_can_be_tried_again` (SAVE-1) expected
the save to fail when the old folder's recordings cannot be copied; it now expects the save to succeed
with the note. That is the finding's own scenario: the app's advice (save elsewhere) leads to a save
that must write the project. No test was loosened or deleted.

**Rule-disable checks** (every new test was run once with its rule switched off and seen to fail):
SAVE-3 (remap without the folder-taken loop), SAVE-1 (copy error propagated again), second-reader medium
(`copy_pass_folders` call removed), SAVE-4 (`occupied()` check removed), SAVE-5 (parked-tab loop removed),
SAVE-6 (`merged_cleaned` write removed), SAVE-7 (message wrapper disabled), SAVE-8 (late-write error
propagated with `?` again), second-reader low (`bring_along` silent skip restored). SAVE-2's wait is
Windows-only; on Linux its test asserts the error-code classification under cfg(windows).

**Tests:** app 864 passed, 0 failed, 36 ignored (exit 0); `scancraft-io` 86 passed, 0 failed (exit 0).
Both with `-- --skip discovery`, `cargo test --release -j 4`, on 2026-12-24.

**Limits**

- Linux only. The Windows-only waits (SAVE-2) are exercised by cfg(windows) assertions and the
  no-hard-links switch, not on a real Windows handle or an exFAT drive.
- SAVE-8's test fails the late write with a directory at its temporary path (deterministic on any OS),
  not with a real full disk; the app-level scenario (worker outlasting the 30 s wait) was not run
  end to end because the wait is a constant.
- SAVE-7 keeps the unread passes rather than deleting them (the finding offered both; keeping matches
  "nothing unread is deleted").
- Not clicked through in a window.
