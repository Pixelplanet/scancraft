# Settings window (2026-12-27)

Branch `agent/j-20261227-095452-6921`, base `agent/combined-1227`. Implements open-issues 4.17
(the owner's request for one place for the app's settings).

## What is there

One Settings window, opened from the gear button in the app bar (left of the connection pill),
the gear's menu ("Settings…") and Ctrl+comma. Sections on the left (Projects, Scanning, Export,
AI models), the section's settings on the right in a scroll area, a Close button in the footer;
Esc, a click outside and the header × close it (egui::Modal). Built from the app's kit only
(buttons, rows, notes, confirm_modal, dialog_footer); no new look. While the window is open no
app shortcut fires behind it (Esc is the modal's own).

Ten settings in four sections (`SettingKey` in `apps/scancraft/src/app_settings.rs`):

- **Projects**: default project folder (typed path, Choose…, Open), default form (project folder
  or bundle), what a bundle holds (the same `BundleContents` the Save card's checkboxes write),
  the folder bundles are unpacked into, record raw streams (the same value as the Save card's
  checkbox).
- **Scanning**: scanner IP address (the same value the Connect card edits), show marker
  candidates (the same switch as Display options), marker map library folder.
- **Export**: default export folder, default export format (stored as a stable name such as
  `stl_mesh`; an unknown name means automatic, as no default).
- **AI models**: status (installed or not, size), live model variant, folder — as rows — plus
  buttons that open the existing AI Models card, where install, remove, the variant and the
  folder are edited. No second copy of those values.

Every setting has a short line saying what it is for and a **Reset** shown only while it differs
from its default. A change takes effect at once and is stored at once (`save_prefs` after every
setter). Folder fields commit on Enter or when they lose the keyboard; the scanner IP stores per
keystroke.

## The rules, and where they live

- **One value, one place.** The cards read and write the same `Prefs` fields: the Connect card
  edits `prefs.scanner_ip` through `set_scanner_ip`; the Save card's checkboxes go through
  `set_bundle_item` / `set_record_raw`; Display options through `set_show_marker_candidates`;
  `export_dir` / `refresh_export_defaults` read `prefs.export_folder` / `prefs.export_format`.
- **Defaults are not overwritten by a single save or export.** `note_card_save_saved` skips the
  last-choice marks while a default is set; `init_save_fields` starts the Save card at
  `default_save_folder()` (default > last save > `Documents/ScanCraft`) and at
  `default_project_bundle.or(last_save_bundle)` every time it opens. While no default is set,
  the last choice is kept exactly as before.
- **Folder changes never move or delete files.** A typed or chosen folder that does not exist is
  offered to be created (a confirm modal: "Create Folder"); a folder that cannot be written is
  refused with the reason and the old value kept (`storage::folder_writable` probes with a temp
  file). The unpack folder applies to the next bundle opened — open bundles keep their working
  folders, and the old root goes to `past_work_roots` so crash recovery still looks there. A
  changed marker map folder reloads the library at once (`reload_marker_library`).
- **settings.json.** Unknown fields are kept (serde `flatten` + the JSON-level merge). A damaged
  file is set aside as `settings-broken-<secs>-<n>.json` with one message (`Prefs::load_full` /
  `LoadReport`, shown once at start). Every write goes through a temporary file
  (`fsutil::atomic_write`). Two running instances never lose each other's change:
  `save_merging` does a JSON-level three-way merge against the instance's baseline — a field the
  instance did not change takes the disk's newer value, a changed field is written, and a key the
  instance reset to its default (absent when written) is removed from the disk file unless
  another instance changed that key meanwhile. Old files load unchanged (all new fields have
  serde defaults); settings of earlier builds keep their meaning.
- **While a scan or a job runs**, the settings that would disturb it are disabled with the reason
  (`setting_blocked`): record raw during a capture, the unpack folder while a job runs, the
  marker map folder during a marker map capture. A refused change says the reason and keeps the
  old value.

## Tests (no window needed)

- `storage.rs`: a save merges with what another instance wrote; a reset removes its key from the
  disk file and keeps another instance's newer value; a damaged file is set aside; old files load
  unchanged; round trip.
- `app_settings.rs`: every setting resets to its default and Reset shows only when it differs; a
  default set in Settings is not overwritten by a single save (and the old last-choice behaviour
  while none is set); the export defaults apply and a single export does not replace them; the
  scanner address is one value for the card and the window; a changed marker map folder shows its
  maps at once; a folder setting never moves files and refuses what cannot be written; the busy
  settings are disabled with the reason and a refused change keeps the old value; a damaged
  settings file is set aside with one message.
- `ui_settings.rs`: the window lays out at 1280x720 and 1920x1080 in every section — inside the
  screen, sections left and settings right without overlap, the footer below the settings column,
  both columns keep their width, no drawn text clipped to outside the window, and the small
  window scrolls instead of cutting the column; Esc closes it; a typed folder commits and offers
  the create.
- `main.rs`: Ctrl+comma opens and closes the window, and no app shortcut acts behind it.
- `dev.rs`: the script steps open the window, set values, reset and close, stored at once.

Two layout faults were found by these tests and fixed: a tall scroll area inside a horizontal row
inherits the row's left-to-right layout (the columns now get explicit rects and a vertical
layout), and the modal area's screen-wide clip reached the scroll content (each column now
shrinks its clip to its own rect).

## Script steps for screenshots (`--auto`)

`settings[:section]` opens the window on a section (`projects`, `scanning`, `export`,
`ai models`), `settingsclose` closes it, `setting:<key>:<value>` sets a value (and shows its
section), `settingreset:<key>` resets one. Keys: `project_folder`, `project_form`
(`folder`/`bundle`), `bundle_contents` (`<item>:on|off`), `unpack_folder`, `record_raw`
(`on`/`off`), `scanner_ip`, `marker_candidates`, `marker_map_folder`, `export_folder`,
`export_format` (a name like `stl_mesh`). Folder values go through the same validation and
create offer as the window's own fields. The steps also run during a capture.

## What was left out, and why

- No placeholders: settings without a working value behind them are not in the window. The AI
  model variant and folder are edited in the AI Models card the buttons open, not duplicated
  here.
- "Settings…" is the gear button's menu: the app has no menu bar.
- Switches for tests (`SCANCRAFT_*` variables) stay out, per the design rules in open-issues 4.17.

## Open points

- Not clicked through in a real window on the owner's PC yet; the layout is verified by the
  measured-rect tests at both sizes, and the `--auto` steps above are there for screenshots.
- A reset that meets a newer value another instance wrote meanwhile keeps that newer value (the
  resetting instance adopts it on the save) — documented in `storage.rs`.
- The scanner IP is stored per keystroke, so a half-typed address is kept; the Connect card
  validates it before use, as before.

## After the review (2026-12-27, same branch, commits f7c99246, 0449f8bd, 81e045e0)

An independent review of `ada6d73a..5d0f8549` found nine problems. All nine held in the code;
all nine are fixed, each with a test that was seen failing with the fix switched off (mutation
check on this branch). Numbers are the review's.

1. **Default export format did nothing (high).** `apply_prefs_loaded` now applies the stored
   default at start (`refresh_export_defaults`; the chosen flag is false at start);
   `set_export_format_default` clears `export_format_chosen` so a changed default takes effect at
   once even after an earlier export; `close_tool` clears the flag when an Export card closes, so
   a per-export choice ends with its card; and the Export stage's dock calls
   `refresh_export_defaults` like the card does, so the stage line and the suggested ribbon button
   follow the default whenever no choice is active. The ribbon buttons keep their meaning: clicking
   "STL" is still a choice of STL for that export. Test:
   `the_export_default_format_applies_at_start_when_changed_and_after_a_card`.
2. **Reset ignored "disabled while running" (high).** `SettingKey::reset` asks `setting_blocked`
   first and refuses with the reason (nothing changes, nothing stored); the window's Reset button
   is disabled with the reason while blocked. Resetting the marker map folder during a map capture
   no longer replaces the library and drops the capture slot. Test:
   `a_reset_is_refused_while_its_run_would_be_disturbed`.
3. **A save could reset all other settings (medium).** `save_merging` rewritten: with no file at
   the path, this instance's WHOLE settings are written (the old merge from an empty object wrote
   only the fields just changed and dropped the rest, in the file and in memory); a damaged file —
   including valid JSON with a wrong-typed field — is set aside first and the whole settings
   written, the set-aside path returned so the app says so; an unreadable file (an I/O error that
   is not "not found") refuses the save and writes nothing. Test:
   `a_save_without_a_readable_disk_file_writes_the_whole_settings`.
4. **Two instances still lost each other's changes (medium).** Object values changed on both
   sides now merge field by field (`merge_object`, recursive), so two instances editing different
   items of what a bundle holds keep both changes; and working-folder roots are reconciled
   (`reconcile_work_roots`): a root the disk had goes into the past roots when this save moves the
   root elsewhere, and when both instances changed the past-roots list their union is kept. Crash
   recovery looks in every remembered root and nothing is saved into a past one, so remembering
   one too many is safe and forgetting one is not. Tests:
   `two_instances_editing_different_items_of_one_setting_keep_both`,
   `a_root_another_instance_set_is_remembered_when_this_save_moves_it`.
5. **Choosing the shown folder stored nothing (medium).** `apply_folder_path`: applying the folder
   the field shows is a no-op only while it IS the stored setting; while the setting is unset the
   shown folder is only the fallback (last save's folder, project's folder, Documents/ScanCraft),
   and choosing or typing it on purpose now stores it, so a later save elsewhere cannot move it.
   Test: `choosing_the_folder_already_shown_makes_it_the_setting`.
6. **Choose… for the unpack folder skipped all checks (medium).** New
   `PickPurpose::SettingsUnpackFolder`; the Settings window uses it and the answer goes through
   `apply_folder_path` like a typed path (writable check, busy check, message, field sync). The
   Save card's own "Unpack into / Browse…" still uses the old `WorkRoot` branch — pre-existing,
   outside the Settings window, deliberately left as is. Test:
   `a_chosen_unpack_folder_goes_through_the_same_checks_as_a_typed_one`.
7. **Folder fields misled after typing (low).** Closing the window discards an uncommitted typed
   text (`close_settings` / `open_settings` force-sync all fields), so a reopened window shows the
   setting, not a stale typed path; Esc commits nothing; the focus-loss commit now requires a text
   actually typed (Enter always commits), so clicking into a field and out again stores nothing.
   The field's egui id is stable (`("settings_folder_field", i)`) so tests can give it the
   keyboard. The old test never pressed Enter; the new one drives real key events. Tests:
   `a_folder_field_commits_on_enter_and_esc_commits_nothing`,
   `closing_the_window_discards_an_uncommitted_typed_folder`.
8. **`--connect <ip>` stored an invalid address (low).** New `ScanCraftApp::connect_ip_arg`: only
   a valid IPv4 address is kept and stored; an invalid one says the reason and leaves the stored
   address as it was. Test: `a_connect_argument_that_is_not_an_ip_is_not_kept`.
9. **"The Open dialog starts there" was false after a start (low).** `apply_prefs_loaded` now sets
   the dialog's start folder (`settings.save_folder`) to `default_save_folder()` — the default
   project folder, else the last save's folder, else Documents/ScanCraft. Test:
   `the_open_dialog_starts_in_the_default_project_folder_after_a_start`.

Also noted, not counted by the review: with the AI Models card open over Settings, Esc closes
Settings behind it (the card draws on top); after adopting another instance's marker map folder
the library is not reloaded until the next folder change; the layout test's "not cut" check only
requires clip rects inside the window.

The flow suite on this HEAD finishes 1100 passed / 3 failed / 41 ignored (app binary); the three
failures are all in the check-pass / pass-frames family
(`continued_pass_pictures_move_with_their_own_sessions_frames`,
`checked_pass_survives_save_reopen_bundle_continue_and_track_again`,
`results_do_not_outlive_a_change_of_their_passes_frames`), none in settings code, which this round
never touches. They are pre-existing and load-dependent, not caused by these fixes:

- the flow run at the base `5d0f8549`, before these fixes, failed three tests of the same family;
- all three pass when run alone on this HEAD (25.3 s / 12.1 s / 2.6 s);
- two identical `check_pass` group runs on this HEAD failed different pairs (run 1:
  `continued_pass_pictures…` + `pictures_without_a_log…`; run 2: `continued_pass_pictures…` +
  `round2_card_sentences…`), and each of those passes alone too.

The mechanism: these tests drive the simulator with wall-clock frame timing and assert on stored
keyframe counts and repair outcomes (`the second session stored frames: 2` where >= 6 is expected);
on this 4-CPU sandbox the parallel test threads perturb the timing. The same suite passes whole on
the owner's Windows PC (app 1011 passed, session log 2026-12-27). Left for their own investigation;
no check-pass code was touched here.

## After the second review

The second review found the nine points fixed or mostly fixed and five small faults, fixed when the
branch was merged (test `a_typed_folder_is_reset_applied_or_asked_about_never_left_behind` and an
addition to `the_settings_window_fields_load_from_older_files_and_round_trip`):

- The Open dialog follows a default folder changed or reset in the session
  (`ScanCraftApp::open_dialog_folder`), not only the one loaded at the start.
- A folder typed before a click on another section is applied like any other loss of the keyboard;
  before, the text stayed in the field and the old folder stayed the setting.
- Reset with a typed text in the field gives the default; before, the typed text was stored.
  Close with a typed folder that does not exist asks whether to create it; before, it was dropped.
- Items of the bundle contents that only a later version knows stay in `settings.json`.
- Two sentences on screen were not true (the Export card's format, "move to Settings later").

The load-dependent tests named above are fixed since: the simulator now waits for the app
(`2026-12-26-check-pass-button.md`, 2026-12-27).

SETTINGS DONE: 10 settings in 4 sections, 14d7606f
