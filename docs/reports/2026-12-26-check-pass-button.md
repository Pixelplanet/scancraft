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
- **Changed:** how many frames moved and how far (median and largest, mm measured at each frame's
  centroid on the surface), how many are set aside as wrong, how many could not be checked, and
  the library's warnings. The view shows **New / Before / Both** as Track Again does. Buttons:
  **Use the Result**, **Reject**. No Keep Both — the check moves the pass's own frames.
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
  mm), saved with the project; older versions still open it.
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
| `pass-<id>/rgb/` — each colour picture's sensor and camera pose (`keyframes.json` + JPEGs) | Each picture moves with the stored frame its depth frame became: the sensor pose by that frame's pose change (`new * old^-1`), the camera pose following from the camera's fixed place on the scanner. A picture whose depth frame is not a stored frame keeps its place, and the toast says how many | The picture belongs to its frame; the colour on the points is built from the moved pictures (`CloudLayer::from_capture`) |
| `pass-<id>/live_mask.bin` — live AI masks and prompts per frame | Unchanged | It holds RLE masks and prompts by frame, no poses |
| `pass-<id>/markers.json` — the marker map | Unchanged | Markers are stored in the pass frame with no frame attribution, and the pass keeps its place |
| `pass-<id>/object.bin`, `cleaned.ply` (+ observations), the table cut | Dropped on Use the Result, as Track Again's Replace does; the toast says "clean it again" when the pass had been cleaned | They were made on the old surface |
| The pass's placement (`transform`, `alignment` in the project file) | Untouched | The pass keeps its coordinates; the first good frame does not move |
| `outputs/merged.ply`, `outputs/mesh.ply` — merged model and meshes | Follow the existing rule for a changed pass (`frames_change`): made from the old surface, they are dropped | The same rule as any change of a pass's frames |
| The project file's optional `checked_pass` field | Written on Use the Result (date, build, frames moved / set aside / not checked, median and largest mm); absent until then | The pass remembers the check; older versions keep it as an unknown field, projects without it open as before |

## Tests

All on the simulator (handheld Feature pass, 70 stored frames, `MockMotion` period 40 ms), in
`apps/scancraft/src/check_pass_tests.rs` (10 tests) plus the script-gate test in `dev.rs`; each
fault construction was verified against the simulator's truth (`MockDevice::scan_truth`).

| Test | What it shows |
| --- | --- |
| `check_repairs_a_turned_group_and_undo_and_redo_are_bit_for_bit` | The last third turned 6° (worst 41.74 mm / 6.01° against the truth; the live pass itself 0.11 mm / 0.02°). The check moves 69 frames (median 0.01 mm, largest 2.30 mm at the frame centroids), sets none aside; after Use the Result the worst error is **0.09 mm / 0.01°**. One undo step named "Check Pass"; Undo and Redo give the old and new pass back bit for bit (frames, surface, poses, flags, pictures, record); set-aside frames are marked discarded |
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
Full app suite after the last UI edit: **989 passed, 0 failed, 36 ignored** (704 s, exit 0;
`cargo test --release -j 4 -p scancraft -- --skip discovery`).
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
script steps driving the card; pictures in `docs/design/check-pass/` (271 KB in total):

| Picture | What it shows |
| --- | --- |
| `menu.png` | The pass menu: **Check Pass…** beside **Track Again…** (Reset Cleaning greyed below) |
| `before.png` | The card before the run: what the check looks at, "nothing changes until you say so", Check Pass / Cancel |
| `running.png` | While it runs: the library's progress as a bar and one plain line ("70 % · Weighing hidden frames"), Cancel, the ribbon's amber note, the pass unchanged behind |
| `changed-new.png` | A changed answer, New view: moved / median / largest / left out as wrong, the library's warning, the explainer, Reject / Use the Result; the checked surface in colour |
| `changed-both.png` | The same answer, Both view: before in orange, new in blue |
| `unchanged.png` | "Nothing changed" with the library's why ("No clear gain: … better places could not be proven") and only Close |
| `small-changed-new.png`, `small-changed-both.png`, `small-unchanged.png` | The same states in a 1024×700 window: the card fits, its body scrolls, the footer buttons stay reachable |

Looking at the pictures found and fixed three faults (commit `c33942ae`): the "Moved on the
surface" row was cut off in the card (now two rows, Median move / Largest move, with the
measurement in the tooltip); a proposal's preview layer colours itself in the background but
nothing polled it, so the New view stayed uncoloured (Track Again had the same gap); and the
renderer re-uploads points only when the generation changes, so the proposal layers now fold the
`colour_upload` bit into the generation like the pass loop does. The scripted captures vary from
run to run (the `wait:N` steps count window frames), so the check's answer differs between runs —
"277 frames moved, largest 4.73 mm" and "187 moved, largest 6.16 mm" in the pictures, "152 moved,
89 set aside" in another; every answer the card shows is the library's own.

## What is left

- Not tried on real passes or with a real scanner: the app tests run on the simulator; the nine
  private real passes of `2026-12-24-pass-check-real.md` have not been through the button, and the
  card has not been clicked through in a Windows window (screenshots under Xvfb only).
- The check itself decides as the library does (`crates/scancraft-refine/src` unchanged but for
  the plain accessors `refusal_facts`, `Report::judged`, `Report::found_good`,
  `Report::partly_judged`); its known limits stay the library report's.
- Building the new surface at the end of the run cannot be interrupted: Cancel during it drops the
  result when it lands.
