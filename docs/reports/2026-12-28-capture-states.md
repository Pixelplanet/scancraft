# Capture states: seven faults of the capture / worker / job handling (2026-12-28)

Review findings F1, F2, F3, F6, F8, F9, F10 (+ one line for F11) in `apps/scancraft`, fixed
each with a test seen failing on the old code first. Scope: `worker.rs`, `model.rs`,
`scanner_buttons.rs`, `ui_dock.rs`, `dev.rs`, the named functions of `app.rs`, the ribbon
Pause/Resume entry of `ui_shell.rs`.

- [ ] A1 (F1): a worker of another tab ends the running capture — capture token
- [ ] A2 (F2): Continue Pass starts while the old worker still finishes the pass — STILL_FINISHING
- [ ] A3 (F3): the window freezes on Resume while frames are rebuilt — resume_asked
- [ ] A4 (F8 + one line for F11): the app is free before all restored passes have arrived — ResyncedAll
- [ ] A5 (F10): a late preview start turns the preview state on again — preview token
- [ ] A6 (F9, N1): the capture uses another marker map than the one it was started with
- [ ] A7 (F6 b and c): cards and tools stay open into a capture

## A1 (F1): a worker of another tab ends the running capture

Test: <to be filled in>

## A2 (F2): Continue Pass while the old worker still finishes

Test: <to be filled in>

## A3 (F3): window freeze on Resume while frames are rebuilt

Test: <to be filled in>

## A4 (F8, F11): one result for all restored passes

Test: <to be filled in>

## A5 (F10): a late PreviewStarted turns the preview on again

Test: <to be filled in>

## A6 (F9, N1): the capture's marker map is fixed at the start

Test: <to be filled in>

## A7 (F6 b, c): tools and cards close when a capture starts

Test: <to be filled in>
