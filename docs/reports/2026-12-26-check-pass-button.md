# Check Pass… in the app, 2026-12-26

## What the user sees

- **Check Pass…** in the pass menu, beside **Track Again…**, checks a finished Feature or Color
  pass's stored frames against each other (`scancraft-refine`): frames that stand at a wrong place
  are found, drift is taken out, or the card says plainly why nothing changed. It never runs by
  itself and never changes a pass without the user's yes.
- When it cannot run, the menu entry is grey and its tooltip says why: the project is busy or a
  scan runs, a result of Check Pass or Track Again waits, an imported scan, no stored frames, a
  pass still being finished, or the library's own refusal (frames placed by markers or laser
  lines, too few stored frames, saved without the empty-space views). The rules about the frames
  are the library's (`refusal_facts`), asked on every frame with counts and flags only — no disk
  access, no tracker lock.
- The run is a background job on a **copy** of the stored frames (the tracker's lock is never held
  while it computes; the window stays smooth), with the library's progress as a bar and one plain
  line, and **Cancel**. A panic in the check is a failed job with a message, not a hanging app.
  Closing the project, the tab or the app while it runs behaves as with Track Again.
- **Nothing changed:** one sentence says whether the pass was **found good** (every frame fits its
  neighbours as stored, none left unchecked), **could not be judged** (a refusal: too few frames
  that fit together, parts that contradict each other with no clear right side) or was **only
  partly checked** (every frame fits its neighbours, but some could not be checked against the
  rest, or the views are too sparse) — never "good" for the last two — and why, with only
  **Close**.
- **Changed:** how many frames moved and how far — median and largest measured on each moved
  frame's **own surface** (the largest move over its points), counting a frame from 0.05 mm on,
  plus the largest turn from 0.5° — how many are set aside as wrong, how many could not be
  checked, and the library's warnings. The view shows **New / Before / Both** as Track Again
  does. Buttons: **Use the Result**, **Reject**. No Keep Both — the check moves the pass's own
  frames.
- While a changed result waits, the same things are blocked as for Track Again, through one shared
  mechanism (`result_waits` / `result_first`), and the close and quit questions name it
  ("Check Pass — Use the Result or Reject").
- **Use the Result** is one undo step named **Check Pass**: a new tracker is built from
  `report.apply(frames)` by the same rebuild a reopen uses; the old tracker is never touched, so
  **Undo** gives the old pass back bit for bit. Frames set aside are marked discarded, so single
  ones come back in the frame list as today. The pass keeps its coordinates (the first good frame
  does not move); cleaning, object choice and the table cut go with the toast saying
  "clean it again", as Track Again's Replace does. The pass remembers the check in the optional
  `checked_pass` field (date, build, frames moved / set aside / not checked, median and largest
  mm on each frame's own surface, largest turn), saved with the project; older versions still
  open it. Frames set aside are marked discarded, so single ones come back in the frame list as
  today — without their colour picture (a dropped picture is not parked anywhere; Undo brings
  it back).
- Afterwards these still work: save, close, reopen (the same surface and poses, byte for byte the
  same frames), bundle, Continue Pass, Track Again (its frame link compares the recorded poses
  with the poses the pass holds **now**), and Check Pass again (it finds nothing to change, or
  says so).

## Every place a pose is stored twice, and what happens to it

| Where | What Check Pass does | Why |
| --- | --- | --- |
| `pass-<id>/keyframes.bin` — the stored frames (pose + packed points) | Rewritten from `report.apply(frames)` on Use the Result: moved frames get their new pose, set-aside frames are marked discarded | That is the check's answer |
| `pass-<id>/views.bin` — each keyframe's free-space view and rebuild data | Unchanged, and still right: the view is nearest-depth cells in the **sensor frame**, so it moves with its frame's pose automatically; the rebuild data is per-frame | A view is what the frame saw from where it stood; only the pose changes |
| `tracking.csv` — the live log, one pose per frame | **Never changed.** The check reads it (each frame's time and session, which stored frame a picture's depth frame became) and writes nothing | It stays the live scan's record, as with Track Again. Track Again's frame link compares against the poses the pass holds now (`RunInput::current_poses`), so it still lands where a checked pass is |
| `capture.json` | Never changed | The live scan's record |
| `pass-<id>/rgb/` — each colour picture's sensor and camera pose (`keyframes.json` + JPEGs) | Each picture moves with the stored frame it was taken with, found among **all** log rows with its frame number by the place it was taken from (continued passes share numbers between sessions) with the time as a second hint; a picture of a frame that was tracked but not stored moves by the nearest stored frame in time in its own session, or is left out when its session moved and no stored frame is near; a picture whose own frame the check set aside leaves the pass with it. The toast says what happened to each kind | The picture belongs to its frame; the colour on the points is built from the moved pictures (`CloudLayer::from_capture`), and a picture of a place the check refused must not colour the new surface (fixes 1–3 below) |
| `pass-<id>/live_mask.bin` — live AI masks and prompts per frame | Unchanged | It holds RLE masks and prompts by frame, no poses |
| `pass-<id>/markers.json` — the marker map | Unchanged | Markers are stored in the pass frame with no frame attribution, and the pass keeps its place |
| `pass-<id>/object.bin`, `cleaned.ply` (+ observations), the table cut | Dropped on Use the Result, as Track Again's Replace does; the toast says "clean it again" when the pass had been cleaned | They were made on the old surface |
| The pass's placement (`transform`, `alignment` in the project file) | Untouched | The pass keeps its coordinates; the first good frame does not move |
| `outputs/merged.ply`, `outputs/mesh.ply` — merged model and meshes | Follow the existing rule for a changed pass (`frames_change`): made from the old surface, they are dropped | The same rule as any change of a pass's frames |
| The project file's optional `checked_pass` field | Written on Use the Result (date, build, frames moved / set aside / not checked, median and largest mm on each frame's own surface, largest turn `max_deg`); absent until then | The pass remembers the check; older versions keep it as an unknown field, projects without it open as before |

## Fixes after the read-through (run 3, commits `c6bf97a0`..`4bd30e4b`)

The button was read through and five faults fixed, one commit each, every one with a test in
`apps/scancraft/src/check_pass_fix_tests.rs` (or `track_again_tests.rs`) that **fails on
`0689e5ef` and passes now** — the failing outputs are quoted below from the run that checked
the fix files back to `0689e5ef` (`0 passed; 4 failed` + the link test, exit 101).

1. **A colour picture could move with the wrong frame in a continued pass.** The driver numbers
   frames from the start of each stream, so two sessions of one pass share frame numbers and the
   later session overwrote the earlier in the picture→frame map. A picture is now matched among
   **all** rows with its number by the place it was taken from — its sensor pose against each
   candidate frame's stored pose (0.05 mm / 0.05°, f32-exact) — with the device time as a second
   hint; when no candidate agrees the picture is treated as one of an unstored frame (fix 2),
   never picked by chance. Test `continued_pass_pictures_move_with_their_own_sessions_frames`:
   two sessions with overlapping numbers and colour in both, through the real app path with save
   and reopen. On `0689e5ef`: "picture of frame 28 stands at its own first-session frame's place
   but did not move with it: 29.38 mm 5.99° off".
2. **Pictures of frames that were tracked but not stored stayed at the old, wrong place.** They
   now move by the pose change of the **nearest stored frame in time in the same session**
   (window: 3 median frame gaps, clamped to 250 ms..10 s; a tie goes to the earlier frame).
   Why the nearest and not an interpolation: the check's changes are steps per group, and the
   nearest frame in time is the best evidence of which group the picture belongs to —
   interpolating between a moved and an unmoved neighbour would put the picture at a place
   neither of them supports. A picture with no stored frame near in time keeps its place only
   when nothing in its session moved (from 0.05 mm of surface move on); when the session moved
   it is **left out of the pass** — it would paint the moved surface from the old place — and
   the toast says so. Test `pictures_of_unstored_frames_move_with_their_temporal_neighbours`
   (unstored frames simulated by blanking the log rows' stored-frame link only, so the check
   still judges the proven-repairable pass). On `0689e5ef`: "picture of unstored frame 28 moves
   by its nearest stored frame's change: 0.093 mm 0.011° off" (it did not move at all).
3. **Pictures of set-aside frames still coloured the pass.** A set-aside frame keeps its pose,
   so the old code skipped it and its picture stayed, painting the good surface with colours
   from a place the check just called wrong. Pictures whose own stored frame the check set aside
   (discarded now, not before) **leave the pass** with it, and set-aside frames are never
   temporal neighbours. Every reader of the pass's pictures now gets only pictures of places the
   check did not refuse: the pass layer and the proposal views (`CloudLayer::from_capture`), the
   merged model, texture and splats built from them, Continue Pass in Color mode (new pictures
   append to the kept ones), AI Segment (projects through `kf.sensor_pose`). Bringing a single
   set-aside frame back in the frame list does **not** bring its picture back — that would need
   a parked store for dropped pictures; Undo restores everything bit for bit. Test
   `pictures_of_set_aside_frames_leave_the_pass`: a third of the pass tipped 35° about a
   horizontal axis — an upright turn leaves the table lying in its own plane, so the check still
   fits the turned frames on it (all six upright-turn shapes tried read "fits as stored"; the
   library's candidate places for a split-off group are only "as stored" or "carried with a main
   frame's motion", never a fresh search, so the contradiction must be visible on the dominant
   surface) — the library sets the 24 tipped frames aside, their 4 pictures leave with no
   collateral, Undo brings all 13 back bit for bit. On `0689e5ef`: "the picture of a set-aside
   frame is out of the pass (it would paint the good surface from a wrong place)".
4. **Track Again after Check Pass mixed old and new places.** `frame_link` took the pass's
   present pose for rows with a stored frame and the live log's pose for all other rows — and in
   real passes the unstored rows can be the majority (812 tracked, 186 stored), so they outvoted
   the moved frames and linked the new run to the old place; set-aside frames stood in `current`
   at a place known to be wrong. When `current` is given, only rows whose stored frame is in it
   are used, and `run_input` builds `current_poses` from the pass's **non-discarded** keyframes
   only; too few rows left → the existing missing-link rule. Test
   `frame_link_after_a_check_rests_only_on_the_rows_whose_stored_frame_the_pass_holds`: 52 rows
   with every fourth stored (39 unstored vs 13 stored) and the larger part of the stored frames
   shifted 5 mm. On `0689e5ef`:
   "the link follows the poses the pass holds now (4.999998 mm 0° from the 5 mm shift)",
   `LinkReport { shared: 52, agreeing: 42 }` — the 39 unstored rows plus the 3 unmoved stored
   rows outvoted the 10 moved ones; now the link
   follows the shift, a set-aside subset still links, and 5 rows give `Link::None`.
5. **The numbers on the card did not say what happened.** A third of the pass turned 6° read as
   "Largest move 2.30 mm" because the way was measured at each frame's centroid, which lies near
   the turn axis, and frames that moved 0.01 mm counted as moved. Now a frame counts as moved
   from **0.05 mm of its own surface move** on — the largest move over its points, with a
   bounding-box shortcut for frames over 8192 points — set-aside frames are not counted, and the
   median and largest of that plus the **largest turn from 0.5°** appear in the card, the toast,
   the saved record (new `max_deg` field), the inspector's tooltip and the log line, with one
   plain-words sentence in the tooltip saying what the millimetres mean. The same 6° scenario
   now reads **24 moved, median 16.57 mm, largest 16.80 mm, largest turn 6.0°** (the centroid
   measure said largest 2.30 mm). Frames below the gate are not mentioned, but their poses are
   still used everywhere. Test `honest_move_numbers_measure_the_frames_own_surface` (recomputes
   the gated surface-move stats locally and matches them against the card, the toast, the record
   and the tooltip). On `0689e5ef`: "the moved count is the frames whose own surface moved
   0.05 mm or more — left: 69, right: 24".

**Every reader of a stored frame's or picture's pose in `apps/scancraft/src`** (grep
`sensor_pose`, `camera_pose`, `.rows`, `tracking.csv`, `translation`), one line each — the only
one that mixed the live log's poses with the pass's present ones after Use the Result was
`frame_link` (fix 4); the rest read one side only:

- `check_pass.rs::move_pictures_with_frames` — moves or drops the pass's pictures (fixes 1–3);
  matches by the picture's pose against the frames' **stored** poses, never the log's.
- `check_pass.rs::run` — measures the move between the stored frames and `report.apply(frames)`;
  no log poses.
- `app_check_pass.rs::run_check_pass` — builds the check's input: frame times, sessions and
  picture links from the log, poses from the pass's stored frames only.
- `track_again.rs::frame_link` — the link's old side; fix 4 keeps the log's poses out when
  `current` is given.
- `track_again.rs::move_pictures` — moves the **new** run's pictures by the link's `t`; both
  sides of the link are the pass's present poses now, so this stays consistent.
- `app_track_again.rs::run_input` — builds `current_poses` from the pass's non-discarded
  keyframes, only for a checked pass (fix 4); unchecked passes keep the log's poses as recorded.
- `project.rs` write/read of `rgb_keyframes` and `keyframes.bin` — round-trips poses unchanged.
- `project.rs` / `app_project.rs` / `app_check_pass.rs` `CloudLayer::from_capture` — colours
  points with the pass's pictures (the layer, the merged model, texture, splats downstream);
  gets the moved and kept pictures only (fix 3).
- `ai_segment.rs` (AI Segment picking) — projects points through `kf.sensor_pose`; gets the kept
  pictures only (fix 3).
- `app.rs` Continue Pass — appends new pictures to the kept ones; existing pictures untouched.
- `app.rs::set_frame_discarded` — bringing a set-aside frame back touches only the tracker; its
  picture does not come back (fix 3, above).
- `app_view.rs::camera_pose` — the **view** camera (eye/target/up), not a scanner pose.
- `app.rs` test helpers (save/reopen round-trip assertions) — compare saved against original.
- `tracking.csv` itself — never written by Check Pass; after Use the Result it still holds the
  live scan's old poses, and only fix 4's rule keeps them out of a later Track Again link.

## Tests

All on the simulator (handheld Feature pass, 70 stored frames, `MockMotion` period 40 ms), in
`apps/scancraft/src/check_pass_tests.rs` (10 tests) plus the script-gate test in `dev.rs`; each
fault construction was verified against the simulator's truth (`MockDevice::scan_truth`).

| Test | What it shows |
| --- | --- |
| `check_repairs_a_turned_group_and_undo_and_redo_are_bit_for_bit` | The last third turned 6° (worst 41.74 mm / 6.01° against the truth; the live pass itself 0.11 mm / 0.02°). The check moves the turned frames back and sets none aside (the move numbers are now measured on each frame's own surface from 0.05 mm on — fix 5 below; this test was written when they were measured at the centroids and read "69 moved, largest 2.30 mm"); after Use the Result the worst error is **0.09 mm / 0.01°**. One undo step named "Check Pass"; Undo and Redo give the old and new pass back bit for bit (frames, surface, poses, flags, pictures, record); set-aside frames are marked discarded |
| `checked_pass_survives_save_reopen_bundle_continue_and_track_again` | After Use: save, close, reopen — frames, surface and state bit for bit, the `checked_pass` field in the project JSON; the same as a `.scancraftz` bundle. Continue Pass: 20 new rows, 18 tracked, **0 lost**. Track Again afterwards: its frame link lands **0.06 mm / 0.01°** from where the checked pass is (the log still holds the wrong poses; the link compares against the poses the pass holds now) |
| `frame_link_uses_the_poses_the_pass_holds_now` | Unit test of the link: with the pass's current poses the link is identity; without them it is the log's 6° turn (fails without the override) |
| `a_good_pass_is_left_bit_for_bit_and_the_card_says_so` | A good pass: Unchanged, `found_good()`, the card says "The pass was found good: nothing to change" with only Close, blocks nothing, and the pass is bit for bit as it was |
| `a_pass_that_cannot_be_judged_says_so` | Every fifth frame kept, each turned its own way (too little shared shape): the library refuses — "Too few frames fit together to check the scan…" — `judged()` false, the card says "The pass could not be judged", never "good", nothing changed bit for bit |
| `a_partly_judged_pass_says_so_and_not_good` | Half the pass turned 180°: the turned frames fit their own neighbours but could not be checked against the rest — `judged()` true, `found_good()` false, `partly_judged()` true, the card says "The pass was only partly checked: nothing changed" |
| `reject_and_cancel_leave_the_pass_bit_for_bit` | Reject drops the waiting result; Cancel (also deterministically pre-cancelled in the library) leaves the pass bit for bit |
| `a_waiting_result_blocks_what_track_agains_blocks` | A waiting changed result blocks edit, tools, proposals, Continue Pass, frame edits and capture starts with "Use or reject the check result first"; the close question names Check Pass; Track Again refuses over it; Reject unblocks everything |
| `colour_pictures_move_with_their_frames` | 12 pictures of turned frames: each moved by exactly its frame's pose change (< 0.01 mm / 0.01°), the camera pose follows the sensor pose, and a point of the frame's surface projects to the **same pixel** before and after (< 0.1 px); back within 0.10 mm / 0.02° of the good pass's pictures |
| `every_refusal_has_its_text` | Busy, capture running, imported scan, no stored frames, still being finished, and the library's three refusals (marker/laser frames, too few frames, no views) — each with its exact text |
| `check_pass_steps_wait_for_the_run_but_cancel_and_screenshots_do_not` (dev.rs) | The `--auto` gate: `checkcancel`, `wait`, `shot` run while the check runs; every other step waits |

Library and neighbours, re-run after the last edit, all exit 0: `scancraft-refine` 25 lib + 46
checks tests (the new `partly_judged` unit test included), `scancraft-slam` 185 passed / 3 ignored,
`scancraft-pipeline --test pass_refine` 1 passed.
The five fix tests of run 3 live in `apps/scancraft/src/check_pass_fix_tests.rs` (4 tests) and
`apps/scancraft/src/track_again_tests.rs` (1 test); each fails on `0689e5ef` with the output
quoted in the fixes section above and passes now.
Full app suite after the last UI edit: **989 passed, 0 failed, 36 ignored** (704 s, exit 0;
`cargo test --release -j 4 -p scancraft -- --skip discovery`).
Re-run after the five fixes (run 3, `CARGO_INCREMENTAL=0 --release -j 4 -- --skip discovery`,
each exit code checked): whole app suite **994 passed, 0 failed, 36 ignored** (763 s, exit 0 —
989 + the five fix tests), `scancraft-refine` **25 lib + 46 checks passed** (exit 0),
`scancraft-color` **16 passed** (exit 0), and
`cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` **exit 0, 0 errors**.
Builds: `cargo build --release -j 4 --workspace --all-targets --exclude scancraft-splat` exit 0
(28 min), `scancraft-splat --all-targets -j 1` exit 0 (20 min), and
`cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` exit 0 (the sandbox lacked the
target stdlib and mingw gcc; both installed, then the check passed).

## Times

Measured on the pool sandbox (8 cores, no graphics card), release build:

| What | Time |
| --- | --- |
| The check on the 70-frame simulator pass (in the app, background job) | under a second (the whole test with capture, fault, check and decision runs in ~5 s) |
| Building the new surface after the check (70 frames, `Tracker::from_keyframes`) | included above; on the library's real passes the check itself is 48–50 s for ~1,200 frames (library report) |
| Cancel | asked between stages; building the surface at the end cannot be interrupted — its result is dropped |
| The full app suite (989 tests) | 704 s on 8 cores, release build |
| The check on a scripted live pass (~240–400 stored frames) | 5–11 s in the background job (app log); the window stays smooth meanwhile |

## Screenshots

Under Xvfb with the simulated scanner (`--mock --mock-modes pop4`, Full-field HD / Feature), the
script steps driving the card; pictures in `docs/design/check-pass/` (261 KB in total):

| Picture | What it shows |
| --- | --- |
| `menu.png` | The pass menu: **Check Pass…** beside **Track Again…** (Reset Cleaning greyed below) |
| `before.png` | The card before the run: what the check looks at, "nothing changes until you say so", Check Pass / Cancel |
| `running.png` | While it runs: the library's progress as a bar and one plain line ("70 % · Weighing hidden frames"), Cancel, the ribbon's amber note, the pass unchanged behind |
| `changed-new.png` | A changed answer, New view: moved / median / largest / **largest turn** / left out as wrong, the library's warning, the explainer, Reject / Use the Result; the checked surface in colour |
| `changed-both.png` | The same answer, Both view: before in orange, new in blue |
| `unchanged.png` | "Nothing changed" with the library's why ("No clear gain: … better places could not be proven") and only Close |
| `small-changed-new.png`, `small-changed-both.png`, `small-unchanged.png` | The same states in a 1024×700 window: the card fits, its body scrolls, the footer buttons stay reachable |

The four changed-state pictures were retaken after fix 5 (the card gained the **Largest turn**
row and new hover texts; the unchanged and menu pictures did not change). Looking at the
pictures found and fixed three faults (commit `c33942ae`): the "Moved on the
surface" row was cut off in the card (now two rows, Median move / Largest move, with the
measurement in the tooltip); a proposal's preview layer colours itself in the background but
nothing polled it, so the New view stayed uncoloured (Track Again had the same gap); and the
renderer re-uploads points only when the generation changes, so the proposal layers now fold the
`colour_upload` bit into the generation like the pass loop does. The scripted captures vary from
run to run (the `wait:N` steps count window frames), so the check's answer differs between runs —
the retaken pictures read "201 frames moved (median 0.09 mm, largest 33.68 mm, largest turn
12.0°)" in the 1600×1000 window and "69 frames moved (median 0.12 mm, largest 4.32 mm, largest
turn 1.7°)" at 1024×700, where the longer toast wraps the status bar to two lines and the card
body scrolls one row earlier; every answer the card shows is the library's own.

## What is left

- Not tried on real passes or with a real scanner: the app tests run on the simulator; the nine
  private real passes of `2026-12-24-pass-check-real.md` have not been through the button, and the
  card has not been clicked through in a Windows window (screenshots under Xvfb only).
- The check itself decides as the library does (`crates/scancraft-refine/src` unchanged but for
  the plain accessors `refusal_facts`, `Report::judged`, `Report::found_good`,
  `Report::partly_judged`); its known limits stay the library report's.
- Building the new surface at the end of the run cannot be interrupted: Cancel during it drops the
  result when it lands.
