# Save dialog: the project's name and place (2026-12-25)

The user's request: the Save Project card's one short path line becomes a **Name** line and a
**Save in** folder line; the name is what the tab shows, and a double-click on the tab of a project
that has none yet edits it. Branch `agent/j-20261225-093047-d4ba`, four commits (one per step):
`73e7f65f` (card), `9cb665f1` (tab name), `3c9fa399` (Save button), `c6cf1b84` (close/quit), plus
the follow-ups `c832eced` (a testable seam for the shortcut guard), `ee500cde` (the window title,
see below) and `138020b8` (this report and the pictures).

## What changed

- **The card** (`ui_panels.rs::save_project_form`, `storage.rs`): lines **Name**, **Save in**
  (folder only, Browse… at the right end, a Windows folder dialog starting in the folder shown),
  **Save as** (Project folder / Bundle (one file)); below them the full resulting place, wrapped
  (`Creates …` / `Saves into …`), and a warning in the warning colour when something else with
  that name is there. The window is 560 pt wide (less in a small window); a path longer than the
  field shows its end, the tooltip shows all of it. One function, `storage::save_target(folder,
  name, bundle)`, makes the target; the card, the direct save and close/quit all use it. The one
  `settings.project_path` string is replaced by three values per tab (`save_folder`, `save_name`,
  `save_bundle`, swapped in `app_tabs.rs`); the Open dialog's start folder is `save_folder`.
- **Names** (`storage::name_problem`, Windows' rules on every system): not empty, none of
  `\ / : * ? " < > |` or control characters, no dot at the end (spaces around are trimmed), none
  of CON/PRN/AUX/NUL/COM1-9/LPT1-9 (also with an extension), at most 100 characters. A refused
  name keeps Save disabled with the reason under the field. Dots stay whole: `Bracket v1.2` saves
  as folder, as bundle and opens again whole. **Folders** (`storage::folder_problem`): may not
  exist yet (created); refused with a reason when empty, relative, a file, or itself a project
  ("… is a project itself: choose the folder above it"). A pasted path ending in `.scancraftz`
  splits into folder, name and Bundle (`storage::split_bundle_path`).
- **Defaults**: `Documents/ScanCraft`; the folder and form of the last card save are kept in
  `settings.json` (optional fields, older files still load) and default the next new project; a
  gone drive falls back to `Documents/ScanCraft` (`storage::drive_missing`). Free names proposed
  after a conflict, for a read-only copy and for a recovered project go into Name with the folder
  beside the original in Save in; a typed name is never changed to a `(2)` without a word.
- **The tab** (`ui_shell.rs::project_tabs`, `app_tabs.rs`): double-click on a never-saved project's
  tab turns its text into an edit field, all selected; Enter or a click elsewhere takes the name,
  Esc leaves the old one, a refused name keeps the field open with the reason below the tab; a
  double-click on another tab switches to it first. Works while a scan runs, refused while a save
  runs (tooltip reason). While the field has the keyboard no app shortcut fires. Context menu:
  **Rename…** (disabled for a saved project: "Saved as <name>. Save As… saves it under another
  name") and **Save As…** (opens the card). `ProjectInfo.named` remembers a user-given name;
  "Untitled project", "… (read-only)", "… (recovered)" are not given names. Export file name,
  close question, tab list and the window title follow the name: the title bar shows
  `ScanCraft <version> — <name>` for a project with a given name (`ui_shell::window_title_with_name`,
  sent from `main.rs::logic` when it changes, `ScanCraftApp::desired_window_title`) and keeps the
  plain version title otherwise.
- **The Save button** (`app_project.rs::save_button`): a saved project saves at once to its place,
  a named never-saved one to the default place under its name (the message says where), a project
  without a name opens the card. A direct save that finds another project there asks the existing
  question and writes nothing; its Save As… opens the card with a free name. A narrow arrow beside
  the button (right-click on the button opens the same menu) offers **Save As…** with the note
  "Another name or place, bundle contents, notes, raw recording".
- **Close and quit**: Save As… opens the same card instead of the Windows file dialog, for each
  project without a name in turn on Save All; a named one saves to the default place directly and
  the close question's button says Save. Cancel in the card stops the close or quit ("Not saved"),
  a save that fails too. `PickPurpose::SaveProjectAs`, `awaiting_save_as` and `try_open_save_as`
  are gone.
- **`--auto` steps**: `rename:<name>` (names the project as the tab does), `edittab`, `savename:`,
  `savein:`, `saveform:<folder|bundle>`.

## The cases

| Case | What happens |
| --- | --- |
| New project, card opened | Name focused, text selected; Enter saves; default folder and last form |
| Name with dots (`Bracket v1.2`) | Stays whole as folder, as `Bracket v1.2.scancraftz`, and when opened again |
| Refused name (empty, `\ / : * ? " < > \|`, control, trailing dot, CON/PRN/AUX/NUL/COM1-9/LPT1-9 + extensions, >100 chars) | Save disabled, reason under the field; nothing saved |
| Folder empty / relative / a file / itself a project | Save disabled, reason under the field ("… is a project itself: choose the folder above it") |
| Folder does not exist yet | Created by the save |
| Pasted `…/Bracket.scancraftz` into Save in | Splits into folder, name `Bracket`, form Bundle |
| Something else already at the target | Warning in the warning colour before Save; the question that asks today stays |
| Direct save onto another project's place | "Another Project Is There" asks; nothing overwritten; Save As… proposes `Bracket (2)` in the card |
| Two tabs with the same name | The second save asks; the first project is untouched |
| Save As… of a saved project | Card with its place; saving under another name moves the tab, the old place stays |
| Read-only / recovered copy | Proposed free name in Name, folder beside the original in Save in; not a "given" name |
| Double-click tab (never saved) | In-tab edit, all selected; Enter/click elsewhere takes, Esc leaves; refused name keeps the field open with the reason |
| Double-click tab while a scan runs | Works; while a save runs it is refused (tooltip: "Wait for the save to finish") |
| Rename… on a saved project | Disabled: "Saved as <name>. Save As… saves it under another name" |
| Save button: saved / named / unnamed project | Saves at once to its place / to the default place / opens the card |
| Close question, named project without a place | Button says Save; saves to the default place, then closes |
| Close question, project without a name | Button says Save As…; opens the card; Cancel stops the close ("Not saved") |
| Quit Save All, mixed tabs | Saved and named tabs save directly; each unnamed one gets the card in turn; Cancel stops the quit |
| Old `settings.json` | Loads; no last-save folder/form yet |
| Last save's drive gone | Default folder is `Documents/ScanCraft` again |

## Decisions I made myself

- "Not while a save runs" is `save_running()`: the project's `saving` is set or the busy label
  starts with "Saving". A running scan (capture state) does not block the tab edit.
- The direct-save message keeps the app's existing wording ("Saved 2 passes to C:\…"), which
  already says where; the brief's "Saved Bracket in C:\…" was read as an example, not a wording
  change (changing it would rewrite many asserted messages).
- The Save button's right-click menu and the arrow's menu are the same small menu; the arrow
  stays clickable while Save is blocked so the disabled item can show its reason.
- An empty project (no passes) still cannot be saved ("Nothing to save yet", pre-existing rule);
  a name alone makes it not dirty, so close never asks for it.
- The window title was static ("ScanCraft <version>") although the brief lists the title among
  the places that show the project's name. It now shows `ScanCraft <version> — <name>` when the
  active project has a given name; untitled, read-only and recovered projects keep the plain
  title ("Untitled project" in the title bar would be noise).
- Commit author set to `Pixelplanet <Pixelplanet@users.noreply.github.com>` per the repo rule
  (the sandbox's git config says agent-pool; all branch history uses the noreply address).

## Pictures

`docs/reports/save-dialog/` (Xvfb + Mesa lavapipe, `--mock --mock-modes pop4 --open <demo
project>`, `--auto` steps; pngquant): `card-new-project.png` (Name focused, selected),
`card-bundle-long-path.png` (bundle, long path: field shows its end, Creates wraps),
`card-refused-name.png` (CON: reason under the field, Save dimmed — measured (51,82,123) against
the enabled (58,136,238)), `card-something-there.png` (occupied warning before Save),
`card-1100x680.png` (small window: narrower card, scrolls), `tab-editing.png` (in-tab edit, all
selected), `tab-long-name.png` (long name in the tab), `save-menu.png` (the arrow's menu: Save
As… + its note). Nothing was cut off, overlapping or out of line; the small-window card scrolls
instead of clipping.

## Step 4: the exact lines changed in the other worker's functions

Another worker is changing `close_question`, `close_prompt`, `save_then_close`,
`save_all_then_quit`, `drop_stale_quit_prompt`, `main.rs::session_state`. I changed only the
lines for a project without a place, moved and reformatted nothing. `save_all_then_quit`,
`drop_stale_quit_prompt` and `main.rs::session_state` are **untouched**. The changed lines
(commit `c6cf1b84`):

- `app_tabs.rs::close_question` — the button label, one line:
  - `Some(if self.project.path.is_some() { "Save" } else { "Save As…" })` →
    `Some(if self.project.path.is_some() || self.project.named { "Save" } else { "Save As…" })`
- `app_tabs.rs::save_then_close` — the doc comment's two middle lines and the match arms:
  - doc: "A project without a place yet asks where with the Save As… file dialog (opened by
    `try_open_save_as`), and the close waits for it." → "A named project without a place saves to
    the default place; one without a name opens the Save card, and the close waits for it."
  - `None => self.awaiting_save_as = true,` →
    `None if self.project.named => { let target = self.default_save_target(); self.save_project(target); }`
    and `None => self.open_tool(Tool::SaveProject),` (the `Some(path)` arm unchanged)
- `app_tabs.rs::save_next_for_quit` — the match arms and their comment:
  - `// Never saved: ask where (the queue stays as it is; the save that follows carries on with
    it). 
    `try_open_save_as` opens the dialog once a frame can.` + `None => self.awaiting_save_as = true,` →
    the same `None if self.project.named => { … default_save_target … }` arm and
    `// Never saved and without a name: the Save card asks (the queue stays as it is; the save
    that follows carries on with it).` + `None => self.open_tool(Tool::SaveProject),`
- `ui_shell.rs::close_prompt` — one line:
  - `let unsaved = app.dirty_without_folder();` → `let unsaved = app.dirty_without_name();`
    (`dirty_without_folder` renamed to `dirty_without_name` in `app_tabs.rs`, now also requiring
    `!named`, because Save All asks only for projects without a name)
- Field removal (same files, not the worker's functions): `self.awaiting_save_as = false;` dropped
  from `app_tabs.rs::show_tab` and `::close_active_tab`; `self.app.try_open_save_as(&ctx);`
  dropped from the main loop in `main.rs` (not `session_state`).

## Verification

- `cargo test --release -p scancraft --bin scancraft -j 4 -- --skip discovery` — the whole app
  suite: `test result: ok. 919 passed; 0 failed; 36 ignored; 0 measured; 2 filtered out; finished
  in 707.19s` (the 2 filtered out are the discovery tests the command skips). New tests go through
  the app's own
  methods: target from folder/name/form for both forms, dots, every refused name, relative path
  and project-inside-project, pasted bundle path, preferences kept and missing drive, two tabs
  with the same name, rename during a running (simulated) scan, Esc/Enter/click elsewhere, the
  window title following the active project's given name (untitled, read-only and tab switch
  included), shortcuts silent while a name field has the keys (`name_field_has_keys`, which the
  main loop's shortcut guard asks), direct save, direct save onto another project, Save As… of a
  saved
  project, read-only copy (the proposed `Bracket (2)` in the card's fields), close and Save All
  with named and unnamed projects, Cancel in between, old `settings.json`. The recovered copy
  goes through the same `set_proposed_place` the read-only test asserts (app_project.rs's
  recovered branch), so its card fields are covered by that test. The five tests that drove the
  old Save As… file dialog were rewritten to drive the card, not deleted.
- Pictures taken and looked at (above); the disabled Save was verified by pixel measurement.
- The window title checked live under Xvfb (`xwininfo -root -children`): an untitled project shows
  `ScanCraft 0.4.0`; after `--auto rename:Bracket` the same window shows `ScanCraft 0.4.0 — Bracket`.

## Open

- Not clicked through on Windows with a real window or the real folder dialog (Linux Xvfb only);
  the Browse… dialog and the tab edit's IME behaviour deserve a look on the user's PC.
- The card's Save tooltip prefers the app-level block reason ("Nothing to save yet") over a
  field's reason when both apply; the field's reason still stands under the field.

## Review fixes: the name fields

An independent review of the joint branch found 11 faults. Findings 3, 4, 6, 7, 10 and 11 (names) are fixed here,
the saving and quitting logic (1, 2, 5, 8, 9) in a separate change. Each has a test that drives the real field with
real keys where a key was the point.

- **Esc in the tab took the name (3):** egui takes the keyboard from a field on Esc and Enter before the app sees the
  key, so "Esc while the field has the keyboard" was never true. Esc is asked for first now. A refused name gets the
  keyboard back; before, the open field took no key and held back every shortcut.
- **A file ending in the name (4):** `Bracket.scancraftz` under "Project folder" wrote a bundle. The Name line takes the
  ending off and chooses Bundle; the tab refuses such a name with the reason.
- **Enter in the Name line (6)** saves, also when typing and Enter come in one frame.
- **A name given to a copy (7)** replaces the proposed "Bracket (2)": Save, Save As… and the tooltip mean one place.
- **The tab menu (10)** asks the clicked tab, not the active one.
- **Save in with a file name only (11)** keeps the folder; `CON .txt` is refused.
- Also: no shortcut acts behind the Save card or a question. Space started or stopped a capture there.
- The test for a missing drive used a Linux path and failed on Windows; the check itself was right.

## Review fixes: saving and quitting

An independent review of the joint state (`agent/integ-1224`, cac347a9) found five faults in the
saving and quitting logic. Each was reproduced through the app's own methods (test seen failing
on the unfixed head), fixed at the cause, and committed separately on
`agent/j-20261225-093047-d4ba` (25921948, 643f0730, 800a0ac2, 62235428, 50336c8a). The tests live
in `apps/scancraft/src/review_tests.rs`.

| # | Finding | Cause | Fix |
|---|---------|-------|-----|
| 1 (HIGH) | A bundle save into a folder that does not exist yet always failed ("os error 2") | `WorkFolder::create`/`save_as` locked the bundle before its folder existed | The folder is created inside the save job, after the conflict and lock questions; a folder that cannot be created says so plainly (new `IoError::CannotCreateFolder`), naming it. Siblings checked: the project-folder form already creates its folder, the take-over question and crash recovery work on existing folders |
| 2 (HIGH) | A stale `save_all_queue` quit the app on a later unrelated save, losing an unsaved tab | the queue survived opens, adds, switches and closes while the Save card waited | a waiting Save All ends silently (`end_save_all`) when the user opens, adds, switches or closes a tab or closes the card; `save_next_for_quit` checks at the queue's end that nothing unsaved is left in any tab before `confirm_quit` and asks again instead |
| 5 | `project.saving` stuck after a conflict, refusal or failed job blocked the tab rename forever | the mark was set before every early return and cleared only on success | set immediately before the job starts (`begin_saving`, all three spawn sites), cleared in `JobResult::Failed`; a panicking job ends as a failure (`catch_unwind` in `spawn_job`) instead of wedging the app |
| 8 | a cancelled or failed card save leaked `save_from_card`, so a later direct Save overwrote the prefs' default folder and form | the mark was cleared nowhere on cancel, card close or failure | cleared in `cancel_save_conflict`, `close_tool` and `JobResult::Failed` |
| 9 | Quit's Save All stalled on an emptied tab (all scans undone, only staged recordings dirty) with Save disabled | every dirty tab was queued and the question offered Save All for anything dirty | tabs are labeled `savable` (what a save would write); the queue and `dirty_without_name` skip unsavable tabs, the quit question names them like the close question ("has no scans left, so there is nothing to save in it", with the way back) and offers Save All only when something is savable; `save_next_for_quit` re-checks each queued tab, and after the rest is saved the question asks again about what is left |

Decisions where the review's proposal was incomplete:
- Finding 2's rule ("a waiting Save All ends when the user does something else") also covers an
  open that arrives while a save job runs: the open still opens (queued when busy), but the Save
  All ends and the remaining tabs stay as they are. The old test
  `save_all_saves_every_tab_even_when_an_open_arrives_meanwhile` encoded the previous behavior and
  was rewritten to the rule (`an_open_arriving_during_save_all_ends_the_quit_and_leaves_the_rest`).
- Finding 9: no early return in `save_all_then_quit` on an empty queue — the queue-end logic
  (re-ask about what is still unsaved or waiting) must still run, as the Track Again tests rely on.

Verification: every new test failed on the unfixed head with the finding's exact symptom (nine
failures), then passed after its fix. Whole way: `quit_save_all_with_two_named_and_one_unnamed_project`
(Quit, Save All, name typed, Save, window closes, all three on disk) and
`quit_save_all_cancelled_in_the_card_loses_nothing_and_quits_nothing_later`. Full runs after the
last fix: `cargo test --release -j 4 -p scancraft -- --skip discovery` →
`test result: ok. 948 passed; 0 failed; 36 ignored; 0 measured; 2 filtered out; finished in
715.86s` (exit 0; the 2 filtered out are the discovery tests the command skips), and
`cargo test --release -j 4 -p scancraft-io` → 87 passed, 0 failed (exit 0).

## Second check

Another independent check of all eleven fixes (24a4f5ab) found no order of ordinary steps that loses a scan. Two
faults of medium weight, both older than the fixes, are fixed with tests in `review_tests.rs`:

- **A click on Save while a name is being typed in the tab** saved under the old name and dropped the typed one: the
  button is drawn before the tabs. Save takes the typed name first; a refused one stays in its field with the reason
  and nothing is saved. Save As… shows the typed name in the card.
- **Save All on quit, one project changed by someone else:** the question ended the Save All, and after Save Anyway
  nothing said that the other tabs were still unsaved. The Save All now waits for the answer: Save Anyway and
  Save As… carry on with the other tabs, Cancel ends it.

Left as they are (low) at the time: a failed bundle save leaves the empty folder it created; a question that opens over the tab's
edit takes the typed name, as a click elsewhere does. Both are fixed later on `agent/j-20261225-164818-9f3a` — see [Leftovers](#leftovers).

## Leftovers

The two low items above, fixed on `agent/j-20261225-164818-9f3a` (four small fixes before a test build), each with a test that failed without it:

- **A failed bundle save leaves the empty folder it created.** `create_bundle_folder` now returns the folders it created; `WorkFolder::create` and `save_as` remove exactly those on their error paths, innermost first, with `fs::remove_dir` only — a folder that was there before, or is not empty, stays. Tests in `crates/scancraft-io/src/workdir.rs`: `a_failed_bundle_save_takes_back_the_folders_it_created`, `created_folders_are_removed_innermost_first_and_only_while_empty`.
- **A question that opens over the tab's edit takes the typed name.** egui surrenders the field's focus while the question's modal layer blocks the tab strip, and the lost focus read as a click elsewhere. The edit now waits while a question holds the window (`asks_first()`, or the modal layer blocking the strip): it keeps its text, Esc closes only the question, and once the question is closed the field takes the keyboard back so the typing goes on; a tab that goes away through the question ends the edit without the name. Enter and a click elsewhere still take the name. Test with real frames in `apps/scancraft/src/review_tests.rs`: `a_question_over_the_tab_edit_waits_and_the_typing_goes_on`.
