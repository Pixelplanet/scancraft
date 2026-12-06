# Task: flaky tests, an exact reopen of scanned passes, and the stale UI residue list

For the second agent on the laptop. Written 2026-12-06 from `dev` `bd7ee2a`; evidence is file:line
on that commit, [inference] where not measured. Step 1 comes **before** the AI task
(`docs/tasks/2026-12-06-ai-live-mask.md`); steps 2-4 after it, or in between if the AI work waits
on the user.

Read first: `AGENTS.md` (worktree rule, commit author, public-repo rules),
`docs/reports/2026-12-03-ui-round-4.md`, `docs/reports/2026-12-03-ui-round-3.md` §4,
`docs/open-issues.md` §3.5.

## Rules for this task

- Own worktree and branch: `git worktree add ../scancraft-ui-res -b agent/ui-residues origin/dev`,
  own `CARGO_TARGET_DIR`. Push `agent/ui-residues`; merge into `dev` only after the user's OK.
- No scanner, no driver crates, no Connect stage (the USB session on this laptop owns them). The
  USB session may also touch `scancraft-slam` and `scancraft-pipeline` while fixing laser frames:
  rebase often and keep your `scancraft-slam` change to the keyframe store.
- Every flaky-test fix must make the test pass **under load**: run the test 20 times while a full
  workspace test run or two parallel builds go on, before and after the fix, and report both counts.

## 1. Flaky: `app::tests::bundles_left_open_by_a_crash_are_offered_for_recovery` (do first)

Cause: `crash()` (`apps/scancraft/src/app.rs:9889-9897`) writes the leftover's owner as
`dead_pid()` (`:9879-9885`, a `cmd /C exit 0` child that was waited for and dropped) and deletes
`process_started_ms`. Once the child handle is closed Windows can give that PID to any new process;
under workspace load many are started. Then `process_alive(pid)` is true for the new owner,
`same_start(None, _)` is true because the start time was removed (`crates/scancraft-io/src/lock.rs:93-110`),
the folder counts as in use (`workdir.rs:613-614`) and is neither discarded nor offered
(`app_project.rs:2137-2165`). `process_alive` also returns true when `OpenProcess` fails with
access denied (`lock.rs:319-334`), so a PID reused by a protected process counts as alive too.

The same `dead_pid()` pattern is in `lock.rs:392-399` and `workdir.rs:654-661` tests.

Fix (tests only): a PID that can never be live, e.g. `const NEVER_A_PID: u32 = 0xFFFF_FFFC;` (above
`i32::MAX`, so the unix path returns false at `lock.rs:337-344`; on Windows `OpenProcess` fails with
`ERROR_INVALID_PARAMETER` [inference: check it]), in all three places, and keep a recorded
`process_started_ms` (e.g. `Some(1)`) instead of deleting it. Optional hardening in production
code, with a test: a recorded start time that can no longer be read means Unknown, not Alive.

## 2. Exact reopen of a scanned pass (fixes two load-dependent tests and a real user-visible change)

Reopening a project rebuilds a captured pass from its stored keyframes
(`project.rs:1223-1236` → `Tracker::from_keyframes` → `rebuild`), and that rebuild is not the live
surface:

1. **No free-space carving:** `Keyframe::from_data` sets `view: None`
   (`crates/scancraft-slam/src/lib.rs:160-174`), so surfels carved live come back.
2. **Different normals:** live fusion gets the f32 normals (`lib.rs:1046`), the store keeps i8
   normals (`PackedPoint`, `:1059`, `:96-104`) and the rebuild fuses those (`:489`). Surfel
   confidence = view weight × normal agreement (`surface.rs:241-250`) and the surface filter
   (min confidence 2.5, `surface.rs:33-36`) can flip borderline surfels. Evidence it matters: in
   the replay test the live model has *more* points than the rebuild (53 522 vs 53 517,
   ui-round-3 §4); missing carving alone would give the rebuild more.
3. **Different registration model:** live voxelises the dense frame (`:653-660`), the rebuild the
   thinned stored points (`:484`); only `from_keyframes` continuation sees this.

Consequences:
- **`a_reopened_scanned_pass_shows_the_same_automatic_object_choice`** (`app.rs:13342-13373`):
  under load the simulator skips frames, the keyframes differ, a borderline surfel flips, the saved
  object labels' key (a hash of the exact surfel positions, `isolation.rs:210-236`) misses, and
  `mask_for` (`:321-336`) segments the reopened cloud again: red 35 391 vs 35 393.
- **`a_continued_pass_of_a_read_only_project_keeps_both_sessions_when_saved_elsewhere`**
  (`app.rs:11572-11660`): the first frame after a reload lands 0.05-0.28 mm off; the test hides it
  with a 0.5 mm allowance (`:11638-11655`).
- For users: a reopened pass may get a different automatic object choice than the one they saw
  when they saved. Also the Object row reads `isolation::cached()` without the key check
  (`ui_panels.rs:2265-2282`), so right after such a reopen it shows the saved description until
  the preview recomputes.

Fix, in this order, measuring each:
- **(A) Make the rebuild equal the live surface.** Fuse live from the quantised points (build the
  `PackedPoint`s first, fuse their unpacked form; a one-line change at `lib.rs:1046`) or store f32
  normals; persist each keyframe's free-space view (about 160x128 per keyframe at carve block 4;
  u16 mm in an optional `pass-<id>/views.bin`, project format version unchanged) and restore it in
  `from_data`; persist the registration sample (or rebuild the registration model from it) so
  continuation matches too. Projects saved before the change still rebuild the old way; say so in
  the report. Check that live tracking and fusion results do not get worse:
  `tools/eval/run.sh --quick --real` before and after (`tools/eval/README.md`; the real scans come
  from `tools/testdata/fetch.sh`), plus the replay test.
- **(B) Make label reuse not depend on bit-exact positions.** For a captured pass, key the saved
  labels by keyframe identity (ids, discarded flags, pose bits, table cut, mask version); if the
  surfel count still differs, carry the labels over by nearest neighbour within one fusion voxel
  instead of segmenting again; keep `unsure` / `support` from the file. The Object row checks the
  key.
- Then put the tests back to exact: the object choice test as it is, the continuation allowance
  from 0.5 mm back to 0.05 mm, both passing 20 times under load.

## 3. The UI residue list is stale; one residue is left

UI round 4 (merged into `dev` 2026-12-03) dealt with all nine items of open-issues §3.5 "Still open /
unverified", but `docs/open-issues.md:899-930` and `docs/STATUS.md:162-164` (B.8) still list them.
Per item (ui-round-4.md §1-§8):

| Item | State on `dev` | Left to do |
| --- | --- | --- |
| Reopened scanned project red / "not sure" | not reproduced; an unsure mask is drawn untinted now (`removal.rs:312-330`) | the inexact reopen of step 2 |
| Amber dot on a fresh pass | explained: "Not aligned yet", own tooltip | none |
| Camera Inset looks active with no scanner | disabled with a reason | none |
| Align All: composed pair next to "Good" | "composed via A → B → C" appended | a screenshot of a three-pass case (round 4 took none) |
| History "0.0 MB held" | "nothing" / "< 0.1 MB" | none |
| Bundle tab name shortened | box width reserved | tabs are capped at 220 pt even with free room: ask the user whether to lift the cap when the strip has room |
| Plane Cut note clipping at 1600x1000 | not reproduced | the "Deletes" status line sits in a fixed-height `kit::row` (`ui_panels.rs:1299`, `kit/form.rs:46-76`): the only place in that form where wrapped text would overflow; make the row grow |
| Selected pass Object / Source rows | fixed | two different rows both labelled "Captured with" (`ui_panels.rs:2205-2211` and `:983`): rename one |
| Removal marks pass vertex work | implemented, never on a real GPU | a frame-time check on this machine with Remove Outliers open on a large pass |

Every "fixed" verdict comes from tests and screenshots under Xvfb, not from a Windows window. Do
the screenshot checks on Windows with `scancraft --new-instance --mock --auto "…"` (the steps are in
`apps/scancraft/src/dev.rs`; the per-item scripts: three passes
via `import:` of the `revo-shell-v1` scans for Align All, `size:1600,1000` and `size:1280,720` with
`tool:planecut` for the clipping), keep the shots outside the repo, and then rewrite §3.5 and B.8:
items done with links to ui-round-4.md and your report, the reopen item replaced by what step 2
leaves.

## 4. Report and docs

`docs/reports/2026-12-xx-ui-residues-flaky.md` (causes, fixes, the before/after counts under load,
eval numbers), open-issues §3.5 and STATUS.md B.8 rewritten, AGENTS.md session log line, workspace
tests pass on Windows.
