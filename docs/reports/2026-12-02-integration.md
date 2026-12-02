# Integration of the six branches of 2026-12-01/02 (chain integration-1202)

Branch `agent/j-20261202-073552-6919`, started from `dev` (`e4224aa`). Six branches merged in
this order with `git merge --no-ff` (each message `Merge <branch> into dev`):

| # | branch | merge commit | what it brings |
| --- | --- | --- | --- |
| 1 | `agent/j-20261201-213907-fcec` | `604f03b` | Plane Cut isolation keeps the whole part (contains `agent/table-isolate`); fragment joins gated at the link |
| 2 | `agent/j-20261201-213902-d347` | `7934070` | Align All: seeded reverse ICP confirmation; deterministic `VoxelFilter`; Plane Cut grid height from the scoped passes |
| 3 | `agent/j-20261201-202340-fdbd` | `551f8ae` | ui-round-2: Save Project modal, slider tests, UI cleanup, history keeps the view |
| 4 | `agent/j-20261201-202345-d7f6` | `bd615b5` | ai-entry: AI pill removed, AI Segment always offered, model explanation, installer task |
| 5 | `agent/j-20261201-202350-71ca` | `75ffc71` | hole-select: choose holes in Fill Holes, keep-open sites in Make Solid |
| 6 | `agent/j-20261201-213912-7001` | `c8fd673` | rim-slits: cut-and-cap handle surgery in Make Solid, off by default |

## Conflicts and how they were resolved

### 4. `agent/j-20261201-202345-d7f6` (ai-entry) — `apps/scancraft/src/app.rs`

Both sides append tests at the end of `app::tests`:

- HEAD (ui-round-2): `the_save_project_form_is_a_modal_and_escape_cancels_it`,
  `a_timeline_jump_restores_the_view_stored_with_that_step`,
  `the_camera_inset_button_is_disabled_until_a_scanner_is_connected`,
  `an_align_all_pass_placed_through_a_composed_pair_says_it_is_composed`,
  `a_short_tool_card_keeps_its_height_and_a_long_one_scrolls_in_the_window`.
- ai-entry: `every_app_bar_element_takes_the_click_where_it_is_drawn`,
  `the_clean_ribbon_offers_the_ai_models_and_the_button_opens_the_install_card`,
  `the_ai_segment_card_says_what_the_models_are_for_and_offers_installing_them`,
  `the_scan_stages_live_ai_mask_offers_installing_the_models` and the three installer-request
  tests (plus the `ai_not_installed`, `stub_ai_download`, `ai_ready` helpers).

The two conflicts cut through test bodies, because both sides' last tests continue into the same
shared lines (`let mut texts = Vec::new(); …`). Resolution: every test of both sides kept, in
order, each with its own text collection; no test body or assertion dropped. Checked by
comparing the function lists of the merged file with both parents
(`comm`) — the only name present on the branch but not merged is
`a_timeline_jump_frames_what_is_visible_there`, which ui-round-2 renamed on purpose (its
report, §4) and which the hole-select branch did not touch. The five affected tests (save modal,
AI card, app-bar click, composed pair, card height) pass after the merge.

`apps/scancraft/src/ui_shell.rs` and `ui-wording.md` auto-merged; the hunks are disjoint (side
A: `tab_width`, Camera Inset button, AI ribbon button; side B: app-bar layout, `ribbon_groups`
visibility). The app-bar rework (ai-entry) keeps ui-round-2's `tab_width` and passes
`pill.rect.left() - 12.0` as the tab strip's right edge.

### 5. `agent/j-20261201-202350-71ca` (hole-select) — `docs/architecture/ui-wording.md`

Only conflict: both branches appended bullets to the same list (ai-entry: how the AI models are
explained; hole-select: Fill Holes hole names and Make Solid's "N places kept open"). Resolution:
kept both lists in full.

The code files auto-merged: `app.rs` (both append tests; function lists compared with both
parents, nothing dropped), `model.rs` (`HolePreview` selection vs the history camera),
`ui_panels.rs` (ui-round-2's Save-Project early return and card sizing vs the Fill Holes card and
Keep open rows), `dev.rs`, `app_project.rs`, `app_tabs.rs`, `ui_viewport.rs` (new
`fill_hole_picks`) — all disjoint hunks; `cargo check --workspace --all-targets` clean.

### 6. `agent/j-20261201-213912-7001` (rim-slits) — `crates/scancraft-mesh/examples/solid_ply.rs`

Two conflicts, both the two branches extending the same line ranges of the example:

- the doc comment listing environment variables: HEAD's `KEEP_OPEN` line vs rim-slits' `SURGERY`
  lines; result: one list carrying both (`KEEP_OPEN` … and `SURGERY=1` with its tuning names);
- the `use scancraft_mesh::solid::{…}` import: HEAD added `keep_open_site`, rim-slits added
  `SurgeryConfig`; result: both names imported.

`src/solid.rs` auto-merged: `SolidConfig` gains `keep_open` (hole-select) and
`surgery: Option<SurgeryConfig>` (rim-slits, `None` by default), `SolidReport` gains the
keep-open counters and the surgery report; `build_solid` does the keep-open fill skip and χ cut
before extraction (hole-select) and the surgery after `collapse_short_edges`, with the `extract`
lap closed before it (rim-slits). The two act at different stages and share no data; with no
kept-open sites and `surgery = None` the solid is the one `dev` builds.

## Integration commits

No `integration: …` commit was needed: every combination compiled and the merged test suites
passed as merged (the conflict resolutions above are part of their merge commits).

## Verification

- `cargo check --release --workspace --all-targets -j3` after every merge: clean.
- `cargo test --release --workspace -j3`: 846 passed, 0 failed, 22 ignored, no compiler
  warnings (log kept outside the repo).
- `real_data` (4 tests, `SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt`,
  `--ignored --test-threads=1`): 4 passed, 0 failed (438 s).
- Evaluation: see the table below.

### Evaluation (`tools/eval/run.sh --full --real`, `--jobs auto`)

Two full passes, one after the other into the same `CARGO_TARGET_DIR` (`$HOME/target`), scenes
generated once (`$HOME/synth`):

| run | commit | folder | wall |
| --- | --- | --- | --- |
| base `dev` | `e4224aa` (worktree `/home/agent/eval-dev`) | `$HOME/eval/dev` | 809 s |
| integration | `c8fd673` (this branch) | `$HOME/eval/integ` | 1045 s |

The integration run says `dirty=true` in `commit.txt`; the only untracked file was this report
(`docs/reports/2026-12-02-integration.md`), which no code reads. The build log
(`$HOME/eval/integ/build.txt`) shows `scancraft-*` compiled from `/home/agent/workspace/repo` at
`c8fd673`; the dev run's from `/home/agent/eval-dev`.

```
tools/eval/compare.py $HOME/eval/dev $HOME/eval/integ
→ No compared number differs (2459 numbers compared; 14 timing/memory values are not compared).
```

**Every compared number is equal**, including all 34 synthetic scenes, 47 Plane Cut passes,
43 isolation passes and the real scans. The raw tool outputs agree too (only timings differ).

**Attribution** — the changed code paths are not exercised by these inputs, which the branches'
own reports already measured:

| branch | why no eval number moves |
| --- | --- |
| table-isolate (merge 1) | its report §"Whole evaluation" shows the same all-equal compare against its base `0290e05`; the join rule only changes fragments at the cut band, of which the synthetic scenes have none. Real scans by `synth_plane_cut --real` are identical on `dev` and this branch (S1 291 857 kept / 99.7 %, S2 185 472 / 184 625 = 100.0 %, S3 335 152 / 335 140 = 99.9 %), measured here on both commits. |
| align-consistency (merge 2) | the app's real path places all three passes with the same edges in both runs (`S1→S2` composed via `[1, 3, 2]`, `S1→S3`, `S2→S3` placed, Good); its new reverse-ICP confirmation only fires where the unseeded reverse search fails, which these inputs do not hit. The behaviour is live in the combination: `align_consistency --pair 3c S3 S1` on this branch accepts with `consistency reverse ICP` (reverse check 0.34° / 2.07 mm, best pose 0.089° / 0.647 mm from truth) — the case `dev` rejects. |
| ui-round-2 / ai-entry / hole-select (merges 3-5) | app UI only; the eval drives the pipeline, and the project's saved settings are unchanged (no kept-open sites). |
| rim-slits (merge 6) | `SolidConfig::surgery` is `None` by default; Make Solid output is the same in both runs: genus 10, 1 component, 2 623 838 triangles, wall 3.018 mm, 0 folded edges (before 122), watertight after repair. |

So the integration does not change any measured result on the published inputs; the branch
behaviour lives in paths the evaluation does not reach (and in the new unit tests).

## Open points

- The evaluation has no input that exercises the Plane Cut fragment join or the reverse-ICP
  confirmation (see the attribution table); a `synth_plane_cut` scene with floating clutter at
  the cut band, and a real case where the unseeded reverse search fails (the align-consistency
  report's 3c/5a), would make future changes to those paths visible in the chain's numbers.
- Nothing here was looked at in a window (no display in the sandbox): the UI merges (Save modal,
  AI card, Fill Holes / Keep open picking, app bar) are covered only by the headless app tests.
- The rim-slits surgery and the hole-select kept-open sites are both off/empty in the app's
  default path. Their combination (surgery on a solid with a kept-open cut) was **not** covered
  by any test: the surgery did not know the kept-open sites and could close an unmeasured bore
  the user had marked to keep open (this report's earlier wording claimed the mesh crate's unit
  tests covered it; they did not). Fixed after this integration — see
  `docs/reports/2026-12-02-integration-fixes.md` and
  `solid::tests_openings::the_handle_surgery_leaves_a_kept_open_bore_alone`.

## How to rerun

```bash
git checkout agent/j-20261202-073552-6919
cargo test --release --workspace -j3
SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt \
  cargo test -p scancraft-align --release --test real_data -- --ignored --test-threads=1

bash tools/testdata/fetch.sh --dest $HOME/testdata
tools/eval/run.sh --out $HOME/eval/integ --full --real
git worktree add ../eval-dev e4224aa
( cd ../eval-dev && tools/eval/run.sh --out $HOME/eval/dev --full --real )
tools/eval/compare.py $HOME/eval/dev $HOME/eval/integ
```

## Review fixes (run 2 of the integration job)

The read-only review of `e4224aa..agent/j-20261202-073552-6919` raised three findings; each was
checked against the code first.

1. **medium — fixed.** *"Yes · 178.0°, 41.3 mm apart" on a `Consistency::ReverseIcp` edge.*
   Confirmed in the code and with a real run: `align_consistency --pair 3c S3 S1` on this branch
   prints `agreement 4.017° / 14.196 mm` (the unseeded reverse runs, outside the 2°/3 mm limits)
   next to `consistency reverse ICP` with `reverse check 0.340° / 2.074 mm`. The Align card showed
   the first pair under "Both ways: Yes", and the Align All edge said "The other way round:
   4.0°, 14.2 mm apart", both contradicting the verdict. (The review quoted 178°/41.3 mm; the
   3c pair measures 4°/14 mm — the contradiction is the same one.)
   `AlignCheck` and `EdgeReport` now carry `consistency` and `reverse_check` (filled from the
   library for the best placement/edge; alternatives get the consistency implied by their
   comparison). The card's "Both ways" row and the Align All edge note show
   `reverse_check` with "confirmed by a fit from the other pass" when the edge was decided that
   way, and the unseeded `agreement` otherwise. Tests: `ui_panels::tests`
   (`a_reverse_icp_confirmation_shows_the_seeded_check_not_the_disagreeing_runs`,
   `the_both_ways_row_follows_the_unseeded_check_when_that_decided_it`,
   `the_align_all_note_uses_the_seeded_check_on_a_reverse_icp_edge`) and
   `alignment::tests::a_reverse_icp_result_carries_the_seeded_check_into_its_placement`.
2. **low — fixed.** *"N places kept open" counts the marks asked, not the places cut.*
   Confirmed in the code: the message used `asked` whenever any node was cut. `cut_keep_open` now
   returns `(nodes, sites)`; `SolidReport` has `keep_open_cut_sites`; Make Solid says
   "1 of 2 places kept open: 1 mark lies outside the solid" when a mark cut nothing, and keeps
   "no place could be cut open…" when none did. Tests:
   `solid::tests_openings::only_the_kept_sites_that_cut_are_counted_as_cut` (a site on the part
   plus one 100 mm off it), the site counts in the existing opening tests, and the app tests
   `a_kept_open_mark_off_the_solid_is_not_counted_in_the_status` and
   `the_kept_open_status_counts_the_places_that_were_cut`.
3. **low — fixed.** *The two graph tests skip when their premise is not met.* Confirmed: they
   `return`ed and passed. The scene is synthetic with fixed seeds, so the premise is now a hard
   assert on `agree.rotation_deg > 90.0` and `consistency == ReverseIcp`. Both tests pass with the
   premise met (the scene prints no skip; `a_rim_only…` 29 s, `a_seeded_reverse_icp…` 22 s).

Tests of the three touched crates (`cargo test --release -p scancraft -p scancraft-mesh
-p scancraft-align -j3`): **515 passed, 0 failed, 15 ignored**, no compiler warnings. (Seven tests
are new; the full-workspace rerun was started but the sandbox killed the background command before
it printed, so the last full-workspace figure is the previous run's 846 passed.) The real-scan e2e
was not re-run: the fix does not touch Make Solid's default path (with no kept-open marks
`cfg.keep_open` is empty, so neither the cut nor the counter runs, and the new status text only
appends when marks were asked); the kept-open cut itself runs end to end in the mesh opening
tests, and the app status test builds a real solid with one cut and one off-part mark.

## rim-slits-2 (merge 7): `agent/j-20261202-073557-9dec`

Merged with `git merge --no-ff` (merge commit `0b56767`). The branch is round 2 of the Make Solid
handle surgery, based on rim-slits-1 (`62f392d`, already merged here): a wider patch ball in the
second detection round (8 mm) and ranked candidate clusters (so the rim slits are reached before
the attempt budget is spent on boss sites), the measured-share guard kept at 0.35, deterministic
caps, and the app checkbox **"Close tunnels where the scan has no data"** (off by default,
`SolidConfig::surgery = None`). Its measurements are in `docs/reports/2026-12-02-rim-slits-2.md`.

### Conflicts and how they were resolved

All three are the same shape: both sides add to the same declarations in the Make Solid settings.

- `apps/scancraft/src/app.rs` — `Settings` gains `solid_keep_radius_mm` (HEAD, hole-select) and
  `solid_close_tunnels` (rim-slits-2); `Settings::default` sets both (`0.0`, `false`). In the
  test module both sides append tests at the same place, with the last test of each side sharing
  the closing brace: every test of both sides kept, in order, each with its own body (the HEAD
  side's last test closed explicitly). Function lists of the merged file against both parents
  (`comm`) show only the known rename `a_timeline_jump_frames_what_is_visible_there` →
  `a_timeline_jump_restores_the_view_stored_with_that_step` (done on `dev`, untouched by the
  branch); no test lost.
- `apps/scancraft/src/app_project.rs` — `processing_settings` records both `solid_keep_open` and
  `solid_close_tunnels`.
- `apps/scancraft/src/ui_panels.rs` — the Make Solid card shows both the kept-open section and the
  close-tunnels checkbox. Textually both sat next to each other; the card holds `let s = &mut
  app.settings`, and `solid_keep_section(app, ui)` needs `&mut app`. On `dev` that call is the
  last use of `s`, so the borrow ends before it; with the checkbox added after it, `s` was used
  again after the section. Resolution: the close-tunnels checkbox comes first, then
  `solid_keep_section(app, ui)` (both still in the same card, after "Sharp edges from …").

### Semantic conflict fixed after the textual merge

The merge compiled only after two adjustments (commit "fix: adapt rim-slits-2 to the merged Make
Solid API"):

- `SolidJob::from_settings` gained a second argument `Vec<KeepOpenSite>` on `dev` (hole-select).
  Rim-slits-2's two calls in `the_close_tunnels_setting_reaches_make_solid_and_is_saved_with_the_
  project` passed one argument; they now pass `Vec::new()` (the test is about the surgery setting,
  not kept-open places).
- The `ui_panels.rs` borrow described above.

Neither changes behaviour: the default path of Make Solid is the same (surgery off, no kept-open
places).

`crates/scancraft-mesh/examples/solid_ply.rs` auto-merged: its env list carries `KEEP_OPEN` and
the `SURGERY` names, and the import has both `keep_open_site` and `SurgeryConfig`.
`crates/scancraft-mesh/src/solid/surgery.rs` and `crates/scancraft-synth/src/app_pipeline.rs`
auto-merged (the surgery file is the branch's; app_pipeline gained `surgery` pass-through).
`apps/scancraft/src/app.rs::SolidJob::from_settings` (line 246) maps
`solid_close_tunnels.then(scancraft_mesh::solid::SurgeryConfig::default)`.

### Checks on the merged head

Head tested: `58deb7e` (`0b56767` merge + `ae20ccf` report + `58deb7e` the API adjustments
above), working tree clean.

- **All targets compile** — `cargo check --release --workspace --all-targets -j3`: clean (21 s);
  this includes the examples, among them the auto-merged `solid_ply.rs`.
- **Workspace tests** — `cargo test --release --workspace -j3`: **858 passed, 0 failed, 22
  ignored**, exit 0, no compiler warnings; wall 763 s including 7 m 09 s of test-binary build.
  This is `dev`'s 853 (846 + the seven review-fix tests) plus rim-slits-2's five new tests (2 in
  `solid::surgery`, 1 in `scancraft-synth`, 2 in the app).
- **`real_data`** — `SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt cargo test
  --release -p scancraft-align --test real_data -- --ignored --test-threads=1`: **4 passed, 0
  failed** (311 s).
- **Real-scan Make Solid e2e** — `make_solid_of_the_revo_scans_end_to_end`: **1 passed** (126 s),
  genus **10**, 1 component, watertight, volume 213 061.6 mm³, wall median 3.018 mm. The same
  solid `dev` builds: the surgery is off by default.
- **Evaluation** — `tools/eval/run.sh --quick --real` on this head (`$HOME/eval/integ`) and the
  `dev` baseline `e4224aa` rebuilt in a worktree (`$HOME/eval/dev`):

  | run | commit | wall | synth_eval | plane cut | isolation | real Make Solid |
  | --- | --- | --- | --- | --- | --- | --- |
  | base `dev` | `e4224aa` | 411 s | 76 s | 26 s | 1 s | 133 s |
  | integration | `58deb7e` | 509 s | 76 s | 25 s | 1 s | 121 s |

  `tools/eval/compare.py $HOME/eval/dev $HOME/eval/integ` → **No compared number differs (951
  numbers compared; 14 timing/memory values are not compared)**, exit 0. The 8 quick scenes, 21
  Plane Cut passes, 17 isolation passes and the real Make Solid result are all equal. Only the
  timings differ: the integration run generated the synthetic scenes first (about 2 min, logged
  inside its total) and both runs built their own code into the shared `$CARGO_TARGET_DIR`; the
  per-tool times are within run-to-run noise (real Make Solid 121 vs 133 s).

Nothing merged into `dev`/`main`; no PR opened.
