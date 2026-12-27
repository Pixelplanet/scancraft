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

SETTINGS DONE: 10 settings in 4 sections, 14d7606f
