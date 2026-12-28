# Tool states, windows and guards (2026-12-28, part B)

Brief: eight reviewed faults (B1–B8) in `apps/scancraft/src`, each fixed with a test seen failing
on the old code first. Branch `agent/j-20261228-085945-a4f5` (base `agent/combined-1228`).
Build rules followed: `CARGO_INCREMENTAL=0`, `--release`, `-j4`, tests with `-- --skip discovery`.
Builder A works on the capture functions, the event arms and the Rebuilt/Resynced arms of
`poll_jobs` on a neighbouring branch; this branch touches only the functions the brief names.

Checklist (a line is ticked only when done, tested, committed and pushed):

- [ ] B1 (F6 a): `open_tool` drops an idle Check Pass card so the new tool's card is not hidden
- [ ] B2 (F7): `restore` closes Point Pairs and the Check Pass card on undo/redo/history jump
- [ ] B3 (F11): `passes_changed` closes the tools that hold copies of a changed pass's points
- [ ] B4 (F13): connection pill / workspace card close the tool properly; undo with an empty
  history does not stop the AI run
- [ ] B5 (F5): a project to open is not lost while a result waits
- [ ] B6 (F12): imports held back by a waiting result say so
- [ ] B7 (N2): Add Passes refuses while the source tab's capture is still finishing
- [ ] B8 (N3): Align and Scale are blocked while a result waits
- [ ] Final checks: full app suite, `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`,
  AGENTS.md session line

Every "fails on the old code" below was measured by adding the test without the fix, running it,
then applying the fix and running it again; the failing output is quoted from those runs.
