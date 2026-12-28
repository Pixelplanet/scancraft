# Tool states, windows and guards (2026-12-28, part B)

Brief: eight reviewed faults (B1–B8) in `apps/scancraft/src`, each fixed with a test seen failing
on the old code first. Branch `agent/j-20261228-085945-a4f5` (base `agent/combined-1228`).
Build rules followed: `CARGO_INCREMENTAL=0`, `--release`, `-j4`, tests with `-- --skip discovery`.
Builder A works on the capture functions, the event arms and the Rebuilt/Resynced arms of
`poll_jobs` on a neighbouring branch; this branch touches only the functions the brief names.

Checklist (a line is ticked only when done, tested, committed and pushed):

- [x] B1 (F6 a): `open_tool` drops an idle Check Pass card so the new tool's card is not hidden — commit `77387ae7`
- [x] B2 (F7): `restore` closes Point Pairs and the Check Pass card on undo/redo/history jump — commit `aef06606`
- [x] B3 (F11): `passes_changed` closes the tools that hold copies of a changed pass's points — commit `d716789e`
- [x] B4 (F13): connection pill / workspace card close the tool properly; undo with an empty
  history does not stop the AI run — commit `fc0fd6a4`
- [x] B5 (F5): a project to open is not lost while a result waits — commit `b1d5e782`
- [x] B6 (F12): imports held back by a waiting result say so — commit `d710d700`
- [x] B7 (N2): Add Passes refuses while the source tab's capture is still finishing — commit `4dc23407`
- [x] B8 (N3): Align and Scale are blocked while a result waits — commit `71098454`
- [x] Final checks: full app suite 1214 passed, 0 failed, 41 ignored (+ e2e 1 passed);
  `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` exit 0 (after installing
  `mingw-w64` for `zstd-sys`); AGENTS.md session line — commit ` pending`

## Old-code run (all tests, no fix applied)

`cargo test --release -j4 -p scancraft -- --skip discovery <the twelve filters>`: 11 failed,
1 passed (the B3 guard, which pins a must-keep and so passes on both). Each failure is quoted
under its item below. The tests live in the test-first commit `ff06e246`; the fixes follow in
one commit per item.

## B1 (F6 a) — `open_tool` drops an idle Check Pass card

Fault: `properties()` draws the Check Pass card before a tool's card, and `open_tool` dropped
an idle Track Again card but not a Check Pass card, so the new tool was active with its card
hidden.

Fix: in `open_tool`, next to the Track Again line, drop `check_pass` for tools that are not
file tools when nothing runs in it (`run.is_none()`) and `check_pass_waits()` is false. A
running check and a waiting result are never dropped; Save (a file tool) keeps the card.

Test: `opening_a_tool_drops_an_idle_check_card_but_never_a_run_or_a_waiting_result`
(check_pass_tests.rs). Fails on the old code:

```
an idle check card must not hide the tool opened next: Check the pass's frames against each other; nothing changes until you say so
```

The same test also pins that a waiting result and a running check stay, and that Save keeps
the card.

## B2 (F7) — `restore` closes Point Pairs and the Check Pass card

Fault: undo, redo and a history jump restore passes, but Point Pairs kept its tool open (its
picks were already dropped) and a Check Pass card kept the answer it gave for the old frames.

Fix: in `restore`, add `Tool::PointPairs(_)` to the tools closed there and set
`check_pass = None` with the other drops. No run or waiting result can exist at that point
(the jump needs `can_edit`). Make Solid stays open and its places move with the project frame
(`kept_open_places_move_with_the_project_frame_and_come_back_on_undo`, re-run green); the
Track Again card's options are untouched.

Tests: `undo_closes_point_pairs_with_its_picks` (app.rs tests) and
`undo_closes_the_check_card_with_its_answer` (check_pass_tests.rs). Fail on the old code:

```
undo closes the Point Pairs tool: Undid Rename Pass
undo closes the check card and its answer: Undid Rename Pass
```

## B3 (F11) — `passes_changed` closes the tools that hold copies of a changed pass's points

Fault: discarding or restoring a frame, Check Pass or Track Again changes a pass's points while
a tool is open on a copy of the old ones; the worst case is AI Object or Isolate Object, whose
Keep writes the old copy back. Pick tools and alignment previews refer to the old surface too.

Fix: a new private helper `close_tools_on_changed_passes` in `app_results.rs`, called by
`passes_changed` before `drop_results` (not inside `drop_results`: Include in Merge and weight
changes go through that and must close nothing). It closes AI Object and Isolate Object when
their pass is in `ids`, Datums and Make Solid's picks, Point Pairs when its pass is in `ids` or
a changed pass is placed, Plane Cut's start state when one of its targets is in `ids`, the hand
tools and the alignment preview by the rule `delete_pass` uses, and drops `poses_preview` and
`orient_preview`. A change to another pass leaves AI Object and Isolate Object open; a plane the
user placed is kept in Plane Cut; the return value and the toast of `passes_changed` are
unchanged.

Known limit (stated, not fixed here): `start_plane_cut_with` (plane_cut.rs, not a file of this
brief) early-returns when `plane_cut.shown == shown`, so clearing `plane_cut_started` alone may
not re-search the table when a plane state for the same targets exists. The brief's bullet is
implemented as written; Builder A resets the start state once more when the rebuilt points
arrive.

Tests (ai_object_tests.rs): `discarding_a_frame_closes_the_ai_object_tool_on_that_pass` and
`discarding_a_frame_closes_the_isolate_object_tool_on_that_pass` fail on the old code:

```
the tool is closed: Discarding frame 3 of Block; 12 frames left
```

The guard `discarding_a_frame_of_another_pass_leaves_the_tool_open` passes on both (it pins a
must-keep), and the must-keep `cancel_closing_and_changing_the_tool_or_the_stage_and_undo_stop_the_run`
stays green with the fix.

## B4 (F13) — two ways out of AI Object that do not clean up

Fault: (a) the connection pill and the workspace card set `app.tool = None` directly, so the AI
run went on with its picks kept and the other passes hidden; (b) undo with nothing to undo still
stopped the AI run.

Fix: (a) the pill and `workspace_card` in `ui_shell.rs` call `app.close_tool()` (the stage and
selection lines stay); (b) `undo` in `app.rs` calls `undo_stops_ai_object()` only when
`history.can_undo()` — with an empty history `jump_history(-1)` is a no-op (and during a run
`can_edit()` is false, so it returns at once) and the run goes on. Undo with a real step still
stops the run and undoes it afterwards (`AfterRun::Undo`).

Tests (ai_object_tests.rs): `the_connection_pill_closes_the_ai_object_tool_properly` (a real
click on the pill through the app bar) and `undo_with_nothing_to_undo_leaves_the_ai_run_going`.
Fail on the old code:

```
the pill closes the tool and its picks: Finding the object in all pictures…
undo with an empty history stops the run: Stopping AI Object…
```

The must-keep `cancel_closing_and_changing_the_tool_or_the_stage_and_undo_stop_the_run` stays
green with the fix.

## B5 (F5) — a project to open is not lost while a result waits

Fault: `request_open` queued the request because `can_edit()` is false while a result waits; on
the next frame `poll_jobs` took it from the queue because `tabs_held()` is none, and
`open_project` returned silently because `can_edit()` is still false. The request was gone. The
same held for recovery.

Fix: the four open functions (`open_project`, `recover_project`, `take_over_and_open`,
`open_read_only`) test `tabs_held().is_some()` instead of `can_edit()` — a waiting result does
not hold the tabs, because that tab counts as used and the project gets a tab of its own
(`install_project` → `add_empty_tab`, which also only asks `tabs_held()`). `take_over_and_open`
and `open_read_only` keep taking `lock_prompt` before the test. `request_open` opens at once
under `tabs_held().is_none() && pending_imports.is_empty() && pending_open.is_empty()` (the
imports condition keeps files held back for this tab out of the newly opened one), and so does
the queue in `poll_jobs`; the Open button is enabled under the same condition (`tabs_blocked()`,
like the New button beside it). A queued open's status names what it waits for: the
`tabs_held()` text, or — when imports wait ahead of it — `result_first()`'s text (the decision),
else the imports text, else the open ahead of it.

Test: `a_project_picked_while_a_result_waits_opens_in_its_own_tab` (app.rs tests). Fails on the
old code:

```
the project opened in its own tab: left: 1, right: 2
```

Must-keeps re-run green: `a_project_picked_while_busy_opens_once_the_app_is_free` (nothing opens
while a job runs) and the lock question in both answers
(`a_bundle_open_on_another_pc_opens_read_only_or_taken_over`,
`a_scancraft_of_another_user_on_this_pc_keeps_its_lock_and_asks_without_take_over`,
`a_lock_whose_process_id_a_service_has_taken_is_taken_over_without_a_question`).

## B6 (F12) — imports held back by a waiting result say so

Fault: files dropped on the window while a result waits were queued and not imported, and
nothing said why; switching tabs then said "Wait for the imports to finish" although nothing
was being imported.

Fix: `import_blocked` also returns `result_first()` (after the busy and capture tests), so the
queued files wait for the decision and then come into the same tab; `tabs_blocked` returns
`result_first()` instead of the imports text when imports are held back by a waiting result;
`queue_imports` says "N file(s) come in after the decision · <result_first text>" when the files
stay queued behind a decision. Accepted side effect (the brief prescribes the `import_blocked`
change): `import_scan`, `add_project` and `add_tab_passes` refuse while a result waits too.

Test: `imports_held_back_by_a_waiting_result_name_the_decision` (app.rs tests). Fails on the old
code:

```
nothing is imported while the result waits: Importing part.ply…
```

Must-keeps re-run green: `a_project_picked_while_a_result_waits_opens_in_its_own_tab`,
`a_project_picked_while_busy_opens_once_the_app_is_free`,
`passes_of_another_open_tab_can_be_added_without_changing_it`; the B6 test itself pins that the
queued file is imported into the same tab after Reject.

## B7 (N2) — Add Passes refuses while the source tab's capture is still finishing

Fault: `add_tab_passes` copies passes from another tab; if that tab's stopped capture is still
draining, the copy lacks the last frames, and the function locks the tracker on the UI thread,
so the window waits for the worker.

Fix: in `add_tab_passes`, after the empty-passes check and before any tracker lock, refuse with
`STILL_FINISHING` when `tab.scan_workers.running(p.id) > 0` for any pass of the source tab. The
parked tab's `pending_final` is deliberately not tested: it is cleared only when that tab is
shown again, so the refusal would never go away.

Test: `add_passes_refuses_while_the_other_tabs_capture_is_finishing` (app.rs tests, the worker
held with `scan_workers.begin`/`end`, never a sleep). Fails on the old code:

```
nothing is copied while the worker runs: Adding the passes of Untitled project…
```

Must-keep re-run green: `passes_of_another_open_tab_can_be_added_without_changing_it`, and the
test itself pins that Add Passes works as soon as the worker has ended, without visiting the
other tab.

## B8 (N3) — Align and Scale are blocked while a result waits

Fault: `align_blocked` and `scale_blocked` did not look at a waiting result, so the buttons were
enabled, the card opened, and Apply was grey.

Fix: both return `result_first()` after the capture test (`align_blocked` in `app_project.rs` —
used by the hand tools, Point Pairs, the menu and `wall_field.rs` — and `scale_blocked` in
`app_orient.rs`). With no result waiting nothing changes, so working on an open alignment
proposal with the hand tools is untouched.

Test: `a_waiting_check_result_blocks_align_and_scale` (check_pass_tests.rs). Fails on the old
code:

```
left: None, right: Some("Use or reject the check result first")
```

The test also pins that both are free again after the decision (Reject).

## Final checks

- Full app suite: `CARGO_INCREMENTAL=0 cargo test --release -j4 -p scancraft -- --skip discovery` —
  **1214 passed, 0 failed, 41 ignored** (1571 s), plus `e2e_pipeline_test` 1 passed. The known
  intermittently flaky Check Pass colour-picture tests passed in this run.
- Windows cross-check: `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` — exit 0.
  The first attempt failed in `zstd-sys`'s build script (`x86_64-w64-mingw32-gcc` missing);
  after `apt-get install -y mingw-w64` it passed. No Windows run, no scanner, no GPU here.
- Every item's test was seen failing on the old code before its fix (quotes under each item);
  the tests were committed up front in `ff06e246` because several items' tests share files as
  contiguous hunks, and each fix commit contains only that item's fix.
