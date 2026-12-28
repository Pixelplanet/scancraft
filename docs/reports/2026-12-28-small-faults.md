# Seven small faults (2026-12-28)

Brief: reproduce each fault in a test that fails, fix it, show the test passes; or show with code
why it is no fault. Branch `agent/j-20261227-214842-d450` (base `agent/ai-easy`, commit `35fb1d06`).
Build rules followed: `CARGO_INCREMENTAL=0`, `--release`, `-j 4`, one build at a time, tests with
`-- --skip discovery`.

Checklist (a line is ticked only when done, tested, committed and pushed, or shown to be no fault):

- [x] 1. AI engine slot stays unusable after a panic in the model (ai_pack.rs `Slot`) — commit `34afb974`
- [x] 2. AI Object in Clean treats falling picture numbers wrongly (scancraft-segment memory bank) — commit `95273ab6`
- [x] 3. Esc closes Settings behind the AI Models card; check all window pairs — commits `2043a0bc`, `e5dd54a7`, `5a2bf4fa`
- [x] 4. Over the GPU buffer limit: only logged, view stays empty; tell the user, draw in parts — commits `e52696c5`, `efe52893`
- [x] 5. App tests leave `scancraft-app-*` / `scancraft-settings-*` folders in the temp folder — commit `a1c4c553`
- [x] 6. Clean 3D view with the AI Object tool open: add a test; hidden passes hidden again on every way out — commit `1386a1d6` (no fault found, pinned by tests)
- [x] 7. `LeftOut` sentences after Stop read well with 1 and many frames, every reason pair — commit `34ab468f`
- [x] Final checks: full app suite, touched crates' tests, `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`, AGENTS.md session line

Every "fails on the old code" below was measured the same way: a reversion build of the base tree
`35fb1d06` plus only the new tests (the fix hunks reverted, the tests kept), the test binary run
directly. The failing output is quoted from those runs.

## Baseline (base tree `35fb1d06`)

- Full app suite: 1162 passed, 0 failed, 41 ignored.
- Leftover folders in the temp folder after that one run: 53 `scancraft-app-*`, 33
  `scancraft-settings-*` (87 `scancraft-*` in total) — the fault 5 starting point.

## 1. AI engine slot after a panic — commit `34afb974`

Fault: `Slot::with()` locked the engine mutex with
`self.cell.lock().map_err(|_| "AI engine lock poisoned")`. A panic inside the model while the lock
was held poisons a `std::sync::Mutex` forever, so every later use of the shared engine failed with
"AI engine lock poisoned" until the app was restarted.

Test: `ai_pack::tests::a_panic_while_the_slot_is_held_leaves_it_usable_again` — runs an operation
that panics inside the model (caught with `catch_unwind`), then uses the slot again: the next use
must load the model again and run.

Fails on the old code (reversion build):

```
assertion `left == right` failed: the next use reloads and runs
  left: Err("AI engine lock poisoned")
 right: Ok(11)
```

Fix: `Slot::lock_recovering()` — when the mutex is poisoned, take the inner guard, drop the
half-changed value (`*guard = None`) and `clear_poison()`. `with()` and `drop_value()` use it, so
the next use loads the model again and runs, or says in plain words why it cannot (the ordinary
load error). Passes on the fixed tree.

Not touched (out of scope, noted for the owner): `apps/scancraft/src/live_ai_bench.rs:70` has a
similar own-mutex pattern; the live_ai files belong to another worker.

## 2. Falling picture numbers in the segment memory — commit `95273ab6`

Fault: AI Object in Clean walks the pictures from the marked one to both ends, so on the way back
the picture numbers fall. The memory bank of recent pictures
(`crates/scancraft-segment/src/memory_bank.rs`) only kept frames with *smaller* numbers than the
current one (`range(..current_frame)`, evict the smallest key, `t_diff = current - entry` clamped at
0): on the way back the recent pictures fell out of the memory, so the object was lost there.

Tests (in `memory_bank.rs`): `a_walk_with_falling_picture_numbers_keeps_the_recent_pictures_memory`,
`a_long_walk_with_falling_numbers_keeps_the_nearest_pictures`, and
`forward_walks_are_byte_identical_to_the_old_rules` (A/B against the old rules copied into the
test).

Fails on the old code (fix hunks reverted, tests kept): both falling tests fail, e.g.

```
picture 8: the walked picture 9 is missing from the memory: [10]
test result: FAILED. 6 passed; 2 failed
```

The A/B forward test passes on both trees by construction (it compares old rules vs new rules on
rising walks).

Fix: selection, eviction and the time encoding (`t_diff` / pointer `pos`) use the distance to the
current picture in both directions (`abs_diff`), nearest first; eviction removes the picture
farthest from the one just inserted. Walks with rising numbers are byte-identical to before (the
A/B test). Passes on the fixed tree: `scancraft-segment` 31 passed, 1 ignored, plus the 3 ignored
live tests in `tests/sam2_live.rs` (need the models and a GPU).

## 3. Esc with two windows over each other — commits `2043a0bc`, `e5dd54a7`, `5a2bf4fa`

Fault: the AI Models card was a plain `egui::Window` with a backdrop `Area` and no Esc handling of
its own, so Esc fell through to whatever was behind it: with the Settings window open, Esc closed
Settings; over a tool, Esc closed the tool instead of answering the card.

Tests (in `main.rs`, `scanner_tests`): `esc_closes_the_ai_dialog_over_settings_first`,
`esc_closes_the_ai_dialog_and_nothing_behind_it`, `esc_answers_the_remove_question_over_the_ai_dialog`,
`settings_do_not_open_over_the_ai_dialog_and_esc_still_closes_it`.

Fails on the old code (reversion build), all four:

```
Esc closes the dialog on top: Ready                      (Settings behind it closed instead)
Esc closes the dialog                                     (the dialog stayed open)
the tool behind it is untouched — left: None, right: Some(Outliers)   (Esc closed the tool)
Ctrl+comma does not open Settings over the AI dialog      (Settings opened over the card)
```

Fix:

- The card is a real `egui::Modal` (backdrop colour, Esc handled by egui's modal stack).
- The floating windows are shown in the order they can lie over each other (setup, settings, AI
  card, save, rename, questions last), so egui's topmost-modal rule matches the visual stacking.
- Ctrl+comma opens no Settings while the card or a question is up; `asks_first()` also counts the
  marker-map delete question.
- Measured egui 0.36.2 behaviour (temporary probe, since removed): Esc goes to the topmost modal by
  area order; a modal that opens while another is up becomes the Esc target only from its *third*
  show (its area enters the order list on the first show, the top-modal mark follows on the
  second). The tests therefore give a newly opened modal two plain frames before Esc — no person
  presses Esc within two frames of the opening click.
- Test-helper follow-up `e5dd54a7`: egui reads modifiers only from `RawInput.modifiers` /
  `Event::ModifiersChanged`, not from `Event::Key`; the first helper version never fired Ctrl+comma,
  which made the shortcut assert vacuous on both trees. The helper now sets the modifiers and pushes
  `ModifiersChanged`.

Other pairs checked (code read, no second fault found): Scan Setup (the shortcut guard includes
`setup_open`; its button sits behind modal backdrops), the Save card and Rename (open only from UI
behind backdrops), every question (shown last, counted by `asks_first()`), the remove question
(replaces the card's content in the same call, so it is the only modal that pass).

Regression found by the full suite and fixed in `5a2bf4fa`: the modal conversion dropped the old
`Window`'s clamp to the screen (egui 0.36 `window.rs` clamps `resize.max_size` to the constrain
rect; `modal.rs` has no such clamp). On a window narrower than the card's fixed 580 pt the dialog
was centred half off both screen edges and clipped there, so the buttons near the edges could not
be hovered and showed no reason — the audit test `grey_buttons_of_the_ai_cards_say_why` failed
(measured on a 420 pt screen: "Working…" at x=-44, "Check Files" at x=460, screen 0..420; only the
middle button "Install From Folder…" at x=62 still showed its tooltip). The width is now the old
outer 580 pt minus the frame margins, capped at the window width, as the save card already does.

## 4. Over the graphics buffer limit — commits `e52696c5` (render), `efe52893` (app)

Fault: a mesh or cloud larger than the graphics card's buffer limit was only logged
(`log::error!(...); return None` in the old `mesh_buffer`) and the view stayed empty with no word
in the window; the point buffers used a fixed chunk size that was never compared to the card's
limit (a pass over 5.6 million points is already drawn in parts — docs/open-issues.md 4.22 — but
the chunk size did not follow the card).

Fails on the old code (runtime check of the old pure functions plus one test; no GPU needed):

```
one buffer holds 4194304 points = 83886080 bytes, over the card's 67108864 bytes:
the old code never looked at the card's limit
test result: FAILED
```

No GPU on this machine ("skipped: no graphics card", no /dev/dri): the old upload path and the new
upload/draw path could not be executed here. The new tests exercise the CPU planner; the GPU arms
are untested in this environment — stated honestly. The old mesh-side behaviour is shown by the
code quote above (log-only), not executed.

Fix (`crates/scancraft-render/src/scene.rs`, `lib.rs`):

- `chunk_points_for(max_buffer_bytes)` derives the point chunk size from the card's
  `max_buffer_size` (clamped to the old fixed chunk), and `PointSlot` uses it.
- A pure planner (`plan_mesh`, `split_ranges`, `gather_parts`) decides what is drawn whole, what is
  split into index ranges, and what is gathered into parts that all fit; primitives that fit in no
  part are counted as not shown.
- `DRAW_NOTICE` + `note_draw_notice`/`take_draw_notice`; `mesh_buffer` also notes instead of only
  logging. The app polls `take_draw_notice` in `logic()` and says it as a warning next to the
  existing graphics-error message (`main.rs`, 3 lines).

Tests: 6 new CPU tests in `scancraft-render` (point chunks follow the card's limit; a mesh that
fits is planned whole; index ranges cover every primitive; parts all fit; parts close when the next
primitive would overfill them; primitives that fit in no part are counted as not shown).
`scancraft-render` 24 passed.

## 5. Temp folders left by tests — commit `a1c4c553`

Fault: app tests left `scancraft-app-*` and `scancraft-settings-*` folders in the temp folder —
87 after one full run on the base tree (see Baseline), hundreds per day of runs.

Fix: `app::tests::test_tmp`, a thread-local registry whose `Drop` removes the registered folder
when the test's thread ends — every test runs on its own thread, and the Drop runs whether the test
passed or panicked. `temp_dir()` registers; the direct creation sites are wired (app.rs, project.rs,
app_settings.rs, ui_settings.rs, ai_pack.rs).

Tests: `a_test_folder_goes_when_its_thread_ends`, `a_test_folder_goes_when_its_thread_panics`
(child thread plus a handshake, so the parent's look cannot race the Drop).

Fails on the old code (reversion build): both fail, e.g.

```
the folder is gone when the test's thread ends: /tmp/scancraft-app-thread-end-...   (it was not gone)
```

After-count on the fixed tree: the full suite run left **0 new** `scancraft-app-*` /
`scancraft-settings-*` folders in the temp folder (57 + 33 before the run, 57 + 33 after — all of
them old, from pre-fix runs; the fix does not clean retroactively). The only temp entry of the run
window still present is `/tmp/scancraft-replay`, the deliberate skip below.

Deliberately not wired: `worker.rs` (forbidden file in this task), `app.rs` `TestWorkRoot` (own
Drop), `replay.rs` (fixed shared name `scancraft-replay`, parallel tests share it — registering
could delete another test's folder), and the other-prefix sites (app_project.rs, replay.rs,
imports.rs, main.rs, storage.rs, dev.rs, live_ai_truth.rs, logfile.rs, single_instance.rs,
app_marker_maps.rs) whose folders the baseline showed cleaning up after themselves.

## 6. Clean 3D view with the AI Object tool open — commit `1386a1d6` — no fault found

The brief asked for a test of what the 3D view shows while the AI Object tool is open in Clean, and
that hidden passes are hidden again when the tool closes in every way.

Seam: `ui_viewport::scene_frame(app, ctx, view, ppp) -> ViewScene`, extracted from `central()`
(pure refactor, no behaviour change; the full suite was green after it).

Tests (in `ai_object_tests.rs`):

- `ai_object_shows_only_its_own_pass_while_it_is_open` — only the AI pass's point layer is drawn,
  before and after the find; the passes' visibility flags are unchanged.
- `every_way_out_of_ai_object_leaves_the_passes_as_they_were_shown` — Keep Object, Cancel, another
  tool, another stage, tab change, undo: the shown passes are shown again and the hidden ones stay
  hidden.

Both tests also passed in the reversion build (base + seam + tests), i.e. they do not depend on any
other fix — no fault to fix. Code evidence: the open/close/run/tab-switch/undo paths never write
`pass.layer.visible`; the only visibility writes are the pass list UI and `choose_ai_object_in`
(deliberate).

## 7. `LeftOut` sentences after Stop — commit `34ab468f`

Fault: the reasons after Stop listed bare numbers ("2 frames left out: 1 before the object was
found, 1 while the object was lost" — the unit only on the total) and `take(3)` dropped every
reason past the third.

Tests (in `app_only_object.rs`): `one_reason_reads_well_with_one_and_with_many_frames`,
`every_pair_of_reasons_reads_well_with_one_and_with_many_frames` (all 21 pairs x 4 count
combinations), `every_reason_is_named_and_why_nothing_names_the_largest` (all 7 reasons plus the
why-nothing case).

Fails on the old code (reversion build):

```
"1 frame before the object was found" missing in
  2 frames left out: 1 before the object was found, 1 while the object was lost
reason 0 missing in
  28 frames left out: 7 because the AI could not run, 6 without a depth picture, 5 without a colour picture
  (only 3 of the 7 reasons were listed)
```

Honest note: the single-reason test passes on the old code too — that sentence was already correct;
the fault was in the multi-reason list.

Fix: `frames_word(n)` ("1 frame" / "N frames", thousands separator) for the total and for every
reason; all reasons are listed (`take(3)` removed). Passes on the fixed tree.

## Final checks

- Full app suite on the fixed tree: **1174 passed, 0 failed, 41 ignored** (exit 0, 1057 s; includes
  the audit test that had caught the fault-3 width regression).
- Touched crates: `scancraft-segment` 31 passed + 1 ignored, `tests/sam2_live.rs` 3 ignored (live);
  `scancraft-render` 24 passed. Both exit 0.
- `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`: **exit 0** on the final tree.
  (The first attempt failed in zstd-sys's build script for a missing `x86_64-w64-mingw32-gcc`, not in
  our code; after `apt-get install gcc-mingw-w64-x86-64` it passes. That the app's own test units
  really run against the final sources was verified by touching a source file and re-running: fresh
  fingerprints and dep-info written after the touch, exit 0.)
- Temp-folder after-count (fault 5): 0 new leftovers of the fixed full suite run (see section 5).
- AGENTS.md session line: appended at the end of the Session Log (this commit).

## Commits (all pushed to `agent/j-20261227-214842-d450`)

| Commit | Point |
| --- | --- |
| `0cfd8e0a` | report skeleton with the checklist |
| `95273ab6` | 2. memory bank treats falling picture numbers like rising ones |
| `e52696c5` | 4. render: CPU planner, chunks from the card's limit, draw notice |
| `efe52893` | 4. app: the draw notice is said as a warning |
| `34afb974` | 1. engine slot recovers after a panic |
| `2043a0bc` | 3. Esc closes the window on top first (modal, draw order, shortcut guard, 4 tests) |
| `e5dd54a7` | 3. test helper: modifiers reach egui (ModifiersChanged) |
| `a1c4c553` | 5. test temp folders go when the test's thread ends |
| `1386a1d6` | 6. scene_frame seam + two tests (no fault found) |
| `34ab468f` | 7. left-out reasons carry their unit, all listed |
| `5a2bf4fa` | 3. follow-up: the card's width is clamped to the window |
| (this commit) | report filled in, checklist ticked, AGENTS.md session line |

## Environment limits (stated honestly)

No GPU (render upload arms CPU-tested only), no scanner, no Windows run (cross-check only), no real
AI models (the segment live tests are ignored without them), no real window clicked through.

## After the review (run 3, 2026-12-28)

The review of `35fb1d06..d03c1b9a` (run 2, branch `agent/j-20261227-214843-3b2a`, nothing pushed)
returned `FINDINGS: 1 (high 0, medium 1, low 0)`. Each point was checked in the code; what holds is
fixed below with a test seen failing without the fix.

### F1 (medium): a panic in the model during warm-up leaves the engine "warming up" until restart — holds, fixed in `bf89b593`

Confirmed in the code: `warm_loop` called `load(self)` with no guard, and `warming_live` is cleared
only on its two normal exits, so a panicking load skipped both. Every later `warm_up_live_with` saw
the flag, set `rewarm_requested` and returned; `is_live_warming_up()` stayed true, and with an
object chosen the Scan card said "Getting the AI ready…" while the phase was NeedsClick or Locking,
with no word that the warm-up had failed. `34afb974` recovered only the slot's mutex. The slot
itself is not left "in use" after a panic (`is_busy()` reads a poisoned mutex as not busy,
`peek_current` as empty), so the flag was the only stuck state.

Fix (`bf89b593`, pushed):

- `warm_loop` wraps the load in `catch_unwind(AssertUnwindSafe)`: on a panic the flag is cleared
  like on every other exit (mirroring the Err exit), the panic is logged as an error, and the
  failure is noted in plain words ("AI Object could not be started: <reason>") in the new
  `SharedAiEngine::warm_up_failure` note (poison-recovering lock, like `Slot::lock_recovering`),
  cleared when a new attempt starts. A drop guard over the whole loop was considered and rejected:
  on the re-take exit (`warming_live.swap(true)` returning true) the flag belongs to the new
  thread, and a guard clearing on drop would clobber it.
- Said in plain words: `object_state` maps NeedsClick/Locking with a chosen object and a noted
  failure (no warm-up running) to `ObjectState::Held(why)` — the card, the dock and the colour
  picture say the reason as a warning; `object_phase_message` says it on the pill/caption. While a
  new warm-up runs, "Getting the AI ready…" wins again (arm order).
- Only panics are noted, not Err loads: an Err warm-up cleared the flag already, and the worker's
  own load attempt says an Err in plain words as `LivePhase::Unavailable` (`live_ai.rs`
  `hold_reason`/`object_on`); the panic had no reporter — the thread died silently.

Tests, each seen failing on the reversion build (base `d03c1b9a` + the new API surface and tests,
with the behavioural hunks reverted: `warm_loop` without the catch/record/clear, the old
`object_state`/`object_phase_message` arms):

```
ai_pack::tests::a_panic_in_the_warm_up_load_clears_the_flag_and_says_the_failure
  → "the warm-up loop catches a panic in the model load"   (the panic escaped the loop)
ai_pack::tests::a_warm_up_after_a_panicking_one_runs_instead_of_being_deflected
  → "the panicking warm-up ends and clears the flag"       (the review's reproduction)
app::only_object_tests::a_warm_up_that_panicked_is_said_until_a_new_one_runs
  → left: Finding, right: Held("AI Object could not be started: the model crashed")
test result: FAILED. 3 passed; 3 failed   (the 3 failed are the new tests; the 3 pre-existing
                                            warm-up tests passed on both trees)
```

On the fixed tree all three pass, and the pre-existing warm-up tests are unchanged.

### The review's side notes (not counted) — checked

- **`session_close.rs:1218` panic in the reviewer's unoptimised build: not a fault.** Line 1218 is
  the test's own deliberate `panic!("driver")` ("A stop that panics is caught"); the panic location
  is the closure body, and `SessionClose::stop_scanner` catches it (`catch_unwind`,
  session_close.rs:749). Run in the dev profile: the test passes (`ok. 1 passed`); the printed
  panic line is the standard hook output of a caught panic. All 19 `session_close::tests` pass in
  the dev profile.
- **Esc closes the pass inspector before the object picture** (older than this change): confirmed
  in the code — the Esc chain in `main.rs` `shortcuts()` closes the inspector before the object
  picture, regardless of visual stacking, and the chain does not depend on the window size. Whether
  that is visible depends on the two rects overlapping; measured with a temporary headless test
  (both open on one captured pass, since removed): at the app's minimum **1100×680 they overlap**
  (picture [406,138]–[806,537], inspector [262,131]–[542,353]), at 760×700 they overlap as the
  reviewer found, and in this state they overlap at 1200×800 too (picture [506,198]–[906,597],
  inspector [262,131]–[542,454]) — the reviewer's no-overlap at 1200×800 came from a different app
  state. So the overlap does occur at the minimum size without zoom, and one Esc closes the
  inspector while the picture stays; the reviewer saw the picture raised over the inspector at
  760×700. Not changed here: not a finding of this review, and the order predates it. For the
  owner: swapping the two arms (`inspector_open` before `object_picture_open()` in `shortcuts()`)
  would make Esc close the topmost window first.
- **Esc with a drop-down open in a tool card** (older): read-only — `shortcuts()` returns early
  only for name fields, keyboard-wanting widgets, questions, Settings, Setup and the AI dialog; an
  open egui ComboBox popup is not among them, so Esc can reach the card's own close as well. Not
  changed (not a finding; pre-existing).
- **A backdrop click closes the AI Models card**: intended — the card is an egui `Modal` now, like
  the other modals, and egui closes a modal on a backdrop click.

### Verification (run 3)

- New tests on the fixed tree: 3 passed, plus the 3 pre-existing warm-up tests unchanged.
- Touched areas in release: `ai_pack::` 31 passed, `only_object` 36 passed, `ai_object` 21 passed.
- Full suite (the flow command, `cargo test --release -j4 --no-fail-fast -p scancraft-io -p
  scancraft -- --skip discovery`): **app 1177 passed, 0 failed, 41 ignored** (1174 + the 3 new
  tests), scancraft-io 146 passed, e2e 1 passed, exit 0.
- `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`: **exit 0**; freshness verified
  by touching `ai_pack.rs`/`only_object_tests.rs` and re-running (recompiled, exit 0).
- Reversion proof: see F1 above (3 new tests failed, pre-existing passed, on the reverted tree).

Environment for run 3: no GPU, no scanner, no real AI models, no Windows run, no clicked window
(headless egui tests only).
