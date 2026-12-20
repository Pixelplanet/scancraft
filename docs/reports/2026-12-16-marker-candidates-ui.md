# Camera View: grey marker candidates hidden by default (2026-12-16)

Request: the grey circles in the IR picture (`OverlayKind::Detected`, dots the marker detector saw
but tracking does not use) are noise for the owner (open-issues §3.5, Cross Lines + Marker scan of
2026-12-15). Only green (tracking) and amber (triangulated) rings stay by default.

## What changed

- `ui_viewport.rs::paint_marker_dots` takes `show_candidates` and leaves `Detected` points out
  unless it is on. Tracking, Triangulated and Fixed (table squares) are drawn exactly as before.
- Setting: `storage::Prefs::show_marker_candidates` (`settings.json` with the other UI
  preferences; `#[serde(default)]` = off, so older files load as off). `ScanCraftApp::
  set_show_marker_candidates` sets and saves it.
- UI: the **Display options** popup (bottom toolbar of the 3D view; the app has no Settings window)
  has a new "Camera View" section with the checkbox **Show marker candidates**, tooltip "Grey: dots
  the detector saw but tracking does not use". Glossary row "Marker candidates" in
  `docs/architecture/ui-wording.md`.
- The legend under the picture still says "N seen" (a count, unchanged by request); its tooltip now
  adds that the grey ones are not drawn and where to turn them on.
- `--auto` step `candidates[:on|off]` (no argument = on), this run only, not saved, allowed while
  capturing (`dev.rs`).
- Not touched: the overlay data, the pipeline, legend counts, status lines, capture.json,
  tracking.csv, logs.

## Screenshots

`docs/reports/marker-candidates-ui/` (Xvfb, software GL, simulator in Full-field HD + Marker
tracking, `--mock --mock-modes pop4`; cropped to the Camera View, 2x, pngquant):

```
scancraft --mock --mock-modes pop4 --auto "size:1440,900,stage:scan,mode:fullfieldhd/marker/general,\
cameraview:ir,start,wait:150,shot:a.png,candidates:on,wait:10,shot:b.png,candidates:off,stop,quit"
```

- `candidates-hidden-default.png`: default; 8 green rings, the unused dots (white blobs on the
  platter) carry no circle, legend "11 seen".
- `candidates-shown-switch-on.png`: switch on (the former look); the grey outlines are back
  (the turntable keeps turning, so the two shots are different frames).

## Tests (each fails before)

- `ui_viewport::tests::grey_marker_candidates_are_drawn_only_when_the_switch_is_on`: draws a mixed
  overlay headless; off: 0 grey rings, on: 3; green / amber unchanged in both; overlay counts
  unchanged. Fails with the filter removed (3 grey rings with the switch off).
- `ui_viewport::tests::marker_candidates_are_off_by_default`.
- `storage::tests::the_marker_candidates_switch_is_kept_and_off_in_older_settings_files`.
- `app::tests::display_options_marker_candidates_switch_is_kept_for_the_next_start` (setter writes
  `settings.json`, reads back).
- `dev::tests::scan_state_screenshot_steps_work_during_capture` extended for `candidates`.

## Results

- `cargo test --release -p scancraft --bin scancraft -- --skip discovery`: first full run 670
  passed, 3 failed, 28 ignored; the 3 (`stream_starts_show_what_the_scanner_is_being_prepared_for`,
  `a_new_pass_is_a_fresh_scan_in_a_frame_of_its_own`,
  `continuing_a_pass_takes_back_the_object_accepted_for_the_whole_pass`) are timing tests of the
  simulator capture that failed under the load of a parallel build and pass alone (3 of 3, 4.4 s).
- `cargo test --release -p scancraft-pipeline`: 109 passed, 0 failed (85 lib + integration).

## Open

- The checkbox is in Display options because the app has no diagnostics or Settings window; it
  moves when one exists.
- The legend still counts "seen" dots that are not drawn; the owner may want that line reworded
  with the Scan stage UI rework.
