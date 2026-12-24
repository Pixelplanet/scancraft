# Track Again: compute a recorded pass again, 2026-12-23

## What you can do now

- **Track Again…** in the pass menu (after Continue Pass) computes a recorded pass again from every
  recorded frame, with the tracking a new pass gets today. The card first shows what was recorded,
  what you may change (tracking, detail, near and far limit) and what will not carry over.
- The outcome is a proposal. You see the new result, the old one or both in two colours, with frames,
  lost frames and points of both, how far the poses moved, and how much of the old surface has no new
  surface.
- **Replace** puts it in the pass's place as one undo step. **Keep Both** adds it as
  "<name> (tracked again)", left out of Merge. **Reject** and **Cancel** change nothing.
- **Recover** makes passes of recordings that a crash or an unsaved project left. It is offered in the
  question at start and in the message when a project is opened.
- When something is not possible, the menu entry or the button says why.

**More frames do not always give a better surface.** The held-out VCSEL recording below came out worse
than the live pass. That is why the app shows both and leaves the choice to you.

## Numbers

Measured on the pool sandbox (6 cores, no graphics card). "Floor" is the live frames replayed and moved
by their own link.

| # | Measure | Result |
| --- | --- | --- |
| 1 | Nothing changes without the new hooks | `usb-pop4-v1`, start commit against now, live frames and all frames: poses, states and points identical in all 6 comparisons. Only clock columns and the running point count of the log differ; two runs of the start commit differ there too. The app's replay tests pass. `usb_recordings_replay_to_the_live_poses` (ignored by default) fails on the start commit and now with the same numbers: one frame's state differs on `cross-marker` |
| 2 | Frame counts add up | yes, checked in every simulator case |
| 3 | Live scan forced to skip frames | **Met on a handheld pass, not met on a turntable pass** (see Review). Handheld Feature: 89 to 93 frames used instead of 43 (at least 30 more wanted). Worst pose error over the 43 shared frames: live 6.27 mm / 1.25°, again 0.16 mm / 0.03°. The extra frames: 0.13 mm / 0.02° |
| 4 | Old surface without new surface within 1 mm | 0.00 % in all six link cases (floor 0.00 to 0.01 %). `seeded`: `T` equals `S` within 0.0001 mm and 0.0001° |
| 5 | No link on bad data | refused: 9 shared frames, two equal groups, 60 % of the frames far apart |
| 6 | Reject, Cancel, Undo | passes, history and unsaved mark unchanged; Undo gives the old points back bit for bit |
| 7 | Replace, save, reopen | same points and poses; tracked again and continued afterwards |
| 8 | Cancel | 40 to 100 ms on the three streamed real recordings, 255 ms at most on the simulator |

A result moved by its link and built again: at most 0.02 % of the points without a partner within 1 mm,
median distance point to plane at most 0.0004 mm (limits 2 % and 0.05 mm). So the stop rule of the frame
link did not apply, and the full version was built.

In measure 3 the live scan itself was up to 6 mm wrong, and so was part of its surface. Between 0.4 and
3.9 % of that old surface (four runs) has no new surface within 1 mm. This is printed, not judged: the
new poses are the accurate ones.

### Held-out recordings (`usb-pop4-v1`)

Each was copied into a saved project and recovered through the app.

| | Cross lines + Marker | Single line + Marker | VCSEL + Feature |
| --- | ---: | ---: | ---: |
| Frames with a place, live → again | 118 → 188 | 113 → 190 | 20 → 32 |
| Frames lost, live → again | 0 → 0 | 2 → 0 | 0 → 4 |
| Frames before the first place, live → again | 2 → 61 | 2 → 61 | 0 → 0 |
| Frames that agree on the link | all 118 | all 113 | all 20 |
| Poses moved, median / 95 % | 0.01 / 0.04 mm | 0.13 / 0.34 mm | 0.15 / 0.34 mm |
| Points, live frames replayed → again | 8,062 → 11,868 | 2,044 → 3,189 | 3,110 → 4,583 |
| Old surface without new within 1 mm / 2 mm | 0.20 / 0.02 % | 0.93 / 0.29 % | 14.5 / 9.5 % |
| New points without old within 1 mm | 9.4 % | 23.5 % | 22.5 % |
| Median distance old points to new surface | 0.020 mm | 0.048 mm | 0.161 mm |

- **Cross and single lines:** the 61 frames before the start are the first 2 s of the stream, which the
  live scan never looked at. The tracker had no first place yet, so they are not lost frames. The new
  points beyond 1 mm are the 34 extra frames at the start and the ones between live frames: new places
  the lines reached.
- **VCSEL got worse.** Track Again also reads the 14 frames before the first live one. The first of them
  starts the model, the next four find no place, and tracking then resumes 6 to 8 mm further on. The
  model now rests on two stored frames instead of one, and the residual rose from about 0.37 mm to about
  0.43 mm. Reject is the right answer there.
- The app now counts frames before the first place apart from lost ones, and a missing colour file is
  no longer called a cut recording. Both were found on this data and change only what is said, no pose
  and no point.

### One new simulator pass, scanner held by hand (`MockMotion.sway`)

120 frames, 118 used and 2 before the start, live and again. Worst pose error 1.16 mm / 0.20° in both.
No old surface is gone.

### Time and memory

| | Cross lines + Marker, real, streamed | Turntable + Marker, Full-field, simulated |
| --- | ---: | ---: |
| Frames | 249 | 300 |
| Time per frame | 46 to 47 ms | 35 to 40 ms |
| Building the surface and comparing | 0.1 s | 4.5 to 6.0 s |
| Longest time without a new frame | 0.09 s | 0.59 s |
| Peak memory of the whole process | 135 MB | 983 MB |

- Of the 983 MB, 359 MB were there before the run and 393 MB are the simulator's recording, which is
  read at once. A scanner's recording is streamed. That leaves about 0.8 MB per frame.
- **Estimate, not measured,** for 3000 Full-field frames if everything grows with the frames: about
  2 minutes for the frames, about 1 minute for the surface, and 2 to 3 GB of memory.
- After Replace the undo step held 5.4 MB for a pass of 105,000 points. Undo keeps its existing limit.
- The added tests take 111 s together, run 5 at a time and without the other tests (79 to 96 s before the
  review).

## Decisions

- **Crash recording of an Auto capture:** its record may be older than Auto's decision. If it was written
  before the capture ended and names no turntable, the new run lets Auto decide again. A capture that
  ended without finding a turntable stays handheld.
- An Auto capture whose tracking is changed runs as the motion it ended with. As recorded, the new run
  finds the turntable by itself; its own thrown-away frames are left out of link and counts.
- A continued session is placed on the markers the new run's previous session ended with.
- Sessions captured in different modes: only what suits all of them is offered. If nothing does, each
  session runs as it was recorded.
- A pass tracked without markers keeps the old ones when there is a link.
- Alignment quality stays after Replace. The inspector says it was measured on the old surface, until
  the pass is aligned again.
- Recovering passes of a saved project is one undo step. A folder a crash left gets no undo step: after
  an Undo, closing the tab would delete a recording that exists nowhere else.
- `dense_marker_fusion`, `marker_line_pieces` and `track_basis` are now written when off too. Two
  existing tests expected them to be missing and were changed.
- After Replace with another detail or tracking, the finished-pass card greys Continue until Scan Setup
  matches the pass. That is the app's rule from before.

## Rules broken on purpose

Each was broken once in the code; the named test (without its `track_again_` prefix) then failed.

| Rule broken | Test that failed |
| --- | --- |
| Link needs more than half of the frames; needs 10 frames | `link_is_refused_rather_than_weak` |
| Rows before an Auto switch are not compared | `link_leaves_out_the_frames_before_the_auto_switch` |
| Link on a stored map must be nothing | `link_on_a_stored_marker_map_is_exactly_nothing_or_none` |
| The map comes from the pass, not from disk | `link_case_stored_marker_map` |
| Own marker seeds; cancel in session 2 is no result; an unrecorded session is named; markers move along | `places_a_continued_session_on_its_own_first_one_and_stops_in_it` |
| Pause gap, held stretch and mask gap are not fused; today's rules; cut recording; foreign recording | `holds_and_leaves_out_what_the_live_scan_did_…` |
| Colour by the driver's rule; pictures numbered; pictures and their cameras move along | `uses_the_frames_the_live_scan_skipped_…` |
| Decoded with the recorded settings; the chosen tracking is used | `tracks_a_marker_recording_by_features_and_by_colour` |
| Laser lines only as recorded | `offers_the_tracking_modes_the_recording_allows` |
| No capture over a waiting result; one undo step; fields written when off; `tracked_again` cleared after Undo; Keep Both left out of Merge; a cancelled run gives no result | `changes_nothing_until_decided_…` |
| Cleaning reset; merged model and mesh dropped; a doubtful placement stays so | `on_a_cleaned_placed_pass_…` |
| Replace refused without a link; Keep Both then not aligned | `without_a_link_offers_only_keep_both_unplaced` |
| Folder goes back under its name; what was not recovered stays; quit stops the run | `recovers_never_saved_recordings_…`, `recovers_a_pass_scanned_into_the_project_…` |

Two breaks were not caught at first: markers that did not move, and pictures paired as live. The tests
now use a result far from its own frame and wrong live pairs, and fail for both. Not broken on purpose:
`report_fusion_frames(false)`. Rules without a test that the review found are listed under Review.

## Look at it yourself

Checked here in a virtual display with a software renderer; the card, the progress, the two-colour
view, the question at start and Keep Both look right. This records a simulator pass, tracks it again and
takes pictures (write the pictures outside the repository):

```
scancraft --mock --new-instance --auto "size:1500,900,recordsim,start,wait:260,stop,wait:20,trackagain,wait:10,shot:1-card.png,trackset:detail:HighDetail,trackrun,wait:10,shot:2-running.png,trackview:new,wait:5,shot:3-new.png,trackview:both,wait:5,shot:4-both.png,trackreplace,wait:10,shot:5-replaced.png"
```

For Recover, end ScanCraft in the task manager during a `recordsim` capture, then run
`--auto "leftovers,wait:3,shot:question.png,recover,wait:3,shot:recovering.png"` (scripted runs do not
ask by themselves). All steps are described at the top of `apps/scancraft/src/dev.rs`.

## Limits

- **Changed tracking is tested on simulated Full-field data only.** Feature and Color on a Marker
  recording work there. For VCSEL and Hybrid the simulator has no stream of its own, and the real VCSEL
  recording has no colour file, so Color is not offered on it.
- **No real Full-field, Hybrid or Global Marker recording was available.** Turntable passes with a real
  scanner are untested.
- **Changed pixels go unnoticed.** Recordings have no checksums. A damaged frame that can still be read is
  used as it is; only frames that cannot be read are counted. Damaged colour pictures in an
  uncompressed colour recording are missing without a word. The frames before the first readable one of
  a session are not counted either: the scanner's stream settles there.
- **The link allows a slow drift.** The review found that a steady drift of up to 7.9 mm over a pass still
  gives a link, because just over half of the frames agree within 2 mm. That is the agreed rule; the card
  shows how far the poses moved.
- **The new result is shown without its colours** until you choose: "New" draws a colour pass in grey.
  The colours are there after Replace.
- **Building the surface shows no progress** and cannot be interrupted. Cancel says "Cancelling…" and
  drops the result afterwards.
- A crash loses the stored marker map. The pass then runs on the markers it sees, and the app says so.
- A pass continued after its tracking was changed is named "Mixed settings (captured before 2026-12)" on
  the Scan stage. The date is wrong there; the text is in a file outside this job.
- Left out as agreed: changing the motion, carrying over cleaning or discarded frames, new laser
  planes, an object mask or near hold where none was recorded, several passes at once, linking old
  poses that drifted too far.

Only a real scanner or the owner's window can show: speed and memory of long real Full-field passes,
how the two-colour view reads on real parts, and file handling on Windows (renaming a crash folder while
another program has it open).

No change is needed in the crates that were off limits.

## Review

An independent review (2026-12-23) reported five medium and four low findings. All were checked in the
code or by a run, and all hold, finding 2 for another reason than given. Fixed on 2026-12-24:

| # | Finding | What was done |
| --- | --- | --- |
| 1 | Recover reported only the last crash folder, even "No recording could be recovered" with a recovered pass in another tab | The message counts all folders, also after Cancel |
| 2 | A turntable found by the new run was not kept in the pass | The pass gets the motion the run ended with, so Continue runs as a turntable scan. See below |
| 3 | Damaged packets in an uncompressed recording went unnoticed | Fewer frames than recorded packets: the recording is read again and the unreadable ones are counted. The card says "3 of 249 recorded frames cannot be read", and only Keep Both is offered |
| 4 | Measure 3 does not hold on a turntable marker pass | Confirmed, not fixed. See below |
| 5 | Six rules without a test | Each has one now |
| 6 | Frames held for being too near, and frames before the turntable was found, were missing from the card | Shown as "Too near" and "Started over" |
| 7 | A second Track Again compared with the live scan's frames | It compares with the run that made the pass, plus sessions continued since |
| 8 | Old markers were kept without a word | Said on the card and after Replace or Keep Both |
| 9 | The `tracked_again` note was lost on reopening when the alignment had no RMS | The missing RMS is saved as missing |

**Finding 2.** Today's records name "handheld" until Auto decides, so a run did not find the turntable
by itself; it happens with records that name Auto. The worse case is a crash before the record was
written again: the turning part was then computed as if it stood still. On a simulator pass this gave
302,032 smeared points. Now it gives 96,127 (live: 96,120), and the pass is a turntable pass.

**Finding 4.** Simulator, turntable at 1.4 degrees per frame, 13 table markers, four gaps, three runs, over
the 43 frames both have:

| | Worst pose error |
| --- | --- |
| Live, 43 frames | 1.79 to 1.81 mm / 0.33° |
| Track Again, 54 to 56 frames | 1.97 to 1.99 mm / 0.36 to 0.37° |
| All frames replayed without any Track Again rule | the same as Track Again |

That is 0.18 mm more than live, and 0.1 mm was allowed. The angle stays within its limit. Track Again
adds nothing of its own: a live scan that kept up would have had the same error. The marker tracker drifts
along the pass, a little more with more frames. The surface does not suffer: 0.00 % of the old one
has no new surface within 1 mm. A change would have to be made in the tracker, which was off limits.
Command: the ignored test `track_again_accuracy_of_a_turntable_pass_with_gaps`.

**Tests.** Each fix and each rule of finding 5 was undone once; the named test (without its
`track_again_` prefix) then failed.

| Undone | Test that failed |
| --- | --- |
| Folders counted together (1) | `says_what_was_recovered_from_all_folders` |
| Motion of the run; object basis; Auto decides again after a crash (2) | `keeps_the_motion_the_run_ended_with` |
| Unreadable frames reported (3) | `holds_and_leaves_out_what_the_live_scan_did_…` |
| Unreadable and missing packets counted, the first ones not (3) | `counts_the_frames_of_a_scanner_recording_that_cannot_be_read` |
| "Surface gone" is counted; warning above 1 % (5) | `tracks_a_marker_recording_by_features_and_by_colour` |
| Object mask dropped on Replace (5) | `on_a_cleaned_placed_pass_…` |
| Today's laser line rule used; stored in the pass (5) | `holds_and_leaves_out_what_the_live_scan_did_…` |
| Motion the capture ended with when tracking is changed; pictures from before the switch dropped (5) | `keeps_the_motion_the_run_ended_with` |
| Marker normals turn with the link (5) | `markers_turn_with_the_link` |
| Held frames counted; second run's old numbers; missing RMS (6, 7, 9) | `counts_and_notes_what_the_pass_is_now` |
| Kept markers said (8) | `changes_nothing_until_decided_…` |

**Measured again:** plain replay of the three real recordings with their live frames gives the start commit's
clouds byte for byte. Cross lines and VCSEL recover with the numbers above and no false alarm. A copy of
the cross line recording with three destroyed packet headers and 40 damaged places inside images reports
"3 of 249"; the 40 places do not show, as said under Limits.

Found on the way: a compressed colour recording of the scanner that breaks off in the middle was taken for
its end. It now counts as damaged (tested in `counts_the_frames_of_a_scanner_recording_…`).

## Second review

A second review (2026-12-24, with a second reader tracing each finding both ways) reported seven findings
(TA-1 to TA-7) and three more of its own. All were checked in the code; all hold except TA-3 and TA-4,
which the joint branch had already fixed. Fixed on 2026-12-24 on branch `agent/j-20261224-135444-eb86`:

| # | Finding | What was done | Test that fails without it |
| --- | --- | --- | --- |
| TA-1 (high) | Live object masks were put on the wrong frames when a real scanner's recording was tracked again: live_mask.bin names frames by the live frame number, the replay counts every decoded packet, and no step converted one into the other (measured difference 17-20 on Hybrid, 84-87 on laser recordings) | All mask, gate, basis, pose-history and depth-history lookups in replay.rs now key by device time (`frame.timestamp_ms`). A new `LiveFrameMap` maps live frame number to device time from tracking.csv rows and the masks' own `timestamp_ms`, with constant-offset interpolation for unnumbered frames. Sessions that cannot be mapped run unmasked and the card says so, with only Keep Both offered | `track_again_finds_masks_by_device_time_when_live_and_replay_frame_numbers_differ` |
| TA-2 (medium) | After Replace the undo step kept the whole old tracker in memory, uncounted; the 2 GiB history limit never saw it | `Snapshot::blocks` now includes the tracker (Arc address + estimated bytes from its keyframes), so shared trackers count once and the limit works | `track_again_replace_counts_the_old_tracker_in_the_history_memory` |
| TA-3 (medium) | Undo of Track Again also took away a scan continued after Replace | Already fixed on the joint branch: `record_capture` at ScanStarted records an undo step | `a_history_of_captures_and_track_again_brings_every_state_back` (existing) |
| TA-4 (medium) | A deleted pass was offered as "scanned but never saved" at every open, and Recover brought it back | Already fixed on the joint branch: deleted pass ids are kept in the project file (`DELETED_PASSES_FIELD`) | `a_recover_taken_back_leaves_the_recording_never_saved_and_a_deleted_pass_is_deleted` (existing) |
| TA-5 (low) | Closing the tab or the program dropped a waiting Track Again result without a question | `request_close_tab` and the quit check ask when `track_again_waits()` is true, for the active and parked tabs | `track_again_waiting_result_asks_before_closing_the_tab_or_the_program` |
| TA-6 (low) | A changed Near or Far applied to all sessions, but the card showed only the first session's window | Only the limit the user moved is overridden, per session (`Options::window_moved`); the card says when the sessions were recorded at different limits | `track_again_changed_window_applies_only_the_moved_limit_per_session` |
| TA-7 (low) | A second Track Again started from the first recording's settings, not from those the pass has now | The card names the pass's current settings (from the `tracked_again` note) and says this run starts from the recording's | `track_again_second_run_says_it_starts_from_the_recordings_settings` |
| SR-1 (medium) | After Replace the "Pass finished" strip mixed two runs: FRAMES was the new run's, the lost count the live record's | The lost count comes from `old_counts`, which takes `tracked_again` into account | `pass_finished_strip_after_replace_shows_one_runs_numbers` |
| SR-2 (low) | After Keep Both + deleting the old pass, the refusal still said "use Track Again there", pointing to a pass that is gone | `recordings_dir` checks that the source pass still exists and says how to get the recording back; `delete_pass` invalidates the cached refusal | `track_again_refusal_after_the_source_pass_was_deleted_says_how_to_get_it_back` |
| SR-3 (medium) | Undo after Replace also removed a NEW pass scanned since | Same cause and fix as TA-3 (already on the joint branch) | covered by the TA-3 test |

**Tests.** Each fix was undone once and the named test failed; see the commit messages on the branch.

**Not done, outside the named files.** TA-1's "for new files, also write the device time into the
gate record": the gate record format lives in `crates/scancraft-io/src/live_mask.rs` (`LiveMaskEvent::Gate`
has `frame_index`, no device time; a `TAG_GATE_V3` would be needed), which the brief's file list does not
name. New recordings therefore still rely on the tracking.csv map, which holds both numbers of every
processed frame; a gate whose live frame number has no row and no neighbours to interpolate from makes
its session unmappable (run unmasked, Keep Both only), which is the brief's fallback for exactly that case.
