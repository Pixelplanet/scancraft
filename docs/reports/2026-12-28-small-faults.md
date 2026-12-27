# Seven small faults (2026-12-28)

Brief: reproduce each fault in a test that fails, fix it, show the test passes; or show with code
why it is no fault. Branch `agent/j-20261227-214842-d450` (base `agent/ai-easy`).
Build rules: `CARGO_INCREMENTAL=0`, `--release`, `-j 4`, one build at a time, tests with
`-- --skip discovery`.

Checklist (a line is ticked only when done, tested, committed and pushed, or shown to be no fault):

- [ ] 1. AI engine slot stays unusable after a panic in the model (ai_pack.rs `Slot`)
- [ ] 2. AI Object in Clean treats falling picture numbers wrongly (scancraft-segment memory bank)
- [ ] 3. Esc closes Settings behind the AI Models card; check all window pairs
- [ ] 4. Over the GPU buffer limit: only logged, view stays empty; tell the user, draw in parts
- [ ] 5. App tests leave `scancraft-app-*` / `scancraft-settings-*` folders in the temp folder
- [ ] 6. Clean 3D view with the AI Object tool open: add a test; hidden passes hidden again on every way out
- [ ] 7. `LeftOut` sentences after Stop read well with 1 and many frames, every reason pair
- [ ] Final checks: full app suite, touched crates' tests, `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`, AGENTS.md session line

## Baseline

(To be filled in: leftover temp folders of one full app test run before the fixes.)

## 1. AI engine slot after a panic

(To be filled in.)

## 2. Falling picture numbers in the segment memory

(To be filled in.)

## 3. Esc with two windows over each other

(To be filled in.)

## 4. Over the graphics buffer limit

(To be filled in.)

## 5. Temp folders left by tests

(To be filled in.)

## 6. Clean 3D view with the AI Object tool open

(To be filled in.)

## 7. `LeftOut` sentences

(To be filled in.)

## Final checks

(To be filled in.)
