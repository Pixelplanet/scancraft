# App processing reports: Make Solid anchors on the reference pass, its offset summary, Merge names whole-taken passes

Branch `agent/j-20261201-083005-4190`, base `main` @ `3832c2a` (2026-12-01). App only
(`apps/scancraft`); no library behaviour changed.

## What changed

1. **Make Solid anchors the offset correction on the reference pass.**
   `SolidInput::Passes` now carries `anchor_scan` (the reference pass's scan id, mapped the same
   way `solid_input` numbers the placed passes from 1) and `names` (scan id → pass name), and
   `make_solid` puts the anchor into `SolidConfig::anchor_scan`. With no reference pass (all
   passes merely aligned, or a single cloud) it stays `None` and the library keeps picking the
   most trusted scan.
2. **Make Solid's offset report is shown.** After a run, `solid_offset_lines` turns `SolidReport`
   into lines and the status line and the Make Solid card's new **Offsets** section show them:
   - one line per corrected pass: "Scan 3 moved 0.15 mm along its surface" (the mean shift along
     the pass's normals; "and turned 0.12°" when the fitted tilt is at least 0.05°);
   - one short line per refused / reduced / replaced correction — "correction refused",
     "correction reduced to fit the other passes", "correction replaced by an offset-only
     correction" — with the report's full reason in the line's tooltip;
   - "Worst pair: Scan 1–Scan 2 0.30 → 0.12 mm RMS": the pair that agreed worst before the
     correction, and how it agrees after.
   Notes about a correction that was merely below the tolerance are left out, and the section is
   absent when nothing was corrected (one pass, or offsets off). The status line carries the
   problems first, at most four lines, then "… and N more in the Make Solid card"; the card lists
   every line. The lines live in `ScanCraftApp::solid_offsets`; undo, a new Make Solid run, any
   other mesh tool, deleting the mesh, Clear All and opening another project clear them, and they
   are parked/restored with their tab like the mesh.
3. **Merge names the passes it takes whole because isolation is not sure.** The merge job records
   each pass whose automatic mask is `unsure` and keeps every point (`ObjectMask::unsure` with
   `kept == all`, exactly what Clean's pill calls "Merge takes the whole pass"), and appends
   " · Scan 1 taken whole (isolation not sure: check it in Clean)" (singular/plural; names joined
   "a", "a and b", "a, b and c"). The text is also the merged model's stored summary.

## Tests

| Test | What it pins |
| --- | --- |
| `make_solid_anchors_the_offsets_on_the_reference_pass` | the whole job: an unplaced pass takes no scan id, so the reference pass 3 is scan 2 and `make_solid` puts it into `SolidConfig::anchor_scan` (report `anchor_scan == Some(2)`); `passes_info` agrees; `None` without a reference; a single pass can be the reference |
| `make_solid_offset_summary_names_passes_and_keeps_the_reasons_in_tooltips` | the exact sentences for a correction, a refused, a reduced and a replaced correction, the worst pair, tooltips, that a below-tolerance note is dropped, and the status cap (problems first, "… and 1 more") |
| `make_solid_offset_summary_is_empty_without_a_correction` | no section for a single pass / offsets off; a refusal alone still shows; reduced-then-left-alone reads as refused |
| `make_solid_offset_summary_follows_its_tab` | the summary is parked and restored with its project tab |
| `make_solid_offset_summary_reads_the_reports_skip_reasons` | the classifier on `prep.rs`'s exact reason strings: below-tolerance notes (also after a lever-arm note) dropped, a re-weighted pair is no reduction, a cap refusal is a refusal, reduced/refused/replaced told apart |
| `make_solid_offset_summary_says_further_correction_refused_after_a_move` | a pass corrected earlier and then refused says "further correction refused", not "correction refused" next to its "moved" line |
| `make_solid_offset_summary_ignores_a_pair_no_longer_observed` | a pair missing from the last stats (`samples_after == 0`, filled RMS 0) is not shown as "0.30 → 0.00 mm RMS" |
| `make_solid_offset_status_stays_short_and_puts_the_problems_first` | seven lines: the status shows the refusal and three corrections, then "… and 3 more in the Make Solid card" |
| `a_failed_make_solid_keeps_the_old_mesh_and_its_offset_summary` | a run that fails leaves the old mesh and its Offsets section in place |
| `merge_names_the_passes_it_takes_whole_because_isolation_is_not_sure` | the real Merge job on the doubtful plate scene names the pass; the singular/plural note wording |
| `make_solid_of_the_revo_scans_end_to_end` (ignored, real scans) | still genus 10, 1 component, 0/0 after repair, wall 3.018 mm; `anchor_scan == Some(1)` (S1 is the first imported pass, the reference); prints the summary |

All review-fix tests were checked against the old behaviour: with
`config.anchor_scan = input.passes_info().0` removed from `make_solid` the anchor test fails
(`report.anchor_scan == None`); with the old classifier, the old uncapped status line, the old
Worst-pair filter and the old pre-run `solid_offsets = None` restored,
`make_solid_offset_summary_names_passes_and_keeps_the_reasons_in_tooltips`,
`..._reads_the_reports_skip_reasons`, `..._says_further_correction_refused_after_a_move`,
`..._ignores_a_pair_no_longer_observed` and `..._status_stays_short_and_puts_the_problems_first`
fail, and `a_failed_make_solid_keeps_the_old_mesh_and_its_offset_summary` fails with the summary
`None` instead of `Some(1)`.

Test runs:

- First round (commits `643c86c`..`a36cc4d`): `cargo test --release --workspace` 740 passed, 0
  failed, 22 ignored (52 test binaries); the app crate itself 197 passed, 0 failed, 6 ignored,
  `scancraft-ui` 15 passed.
- Review fixes (this round): `cargo test --release -p scancraft` 201 passed, 0 failed, 6 ignored
  (+1 in `e2e_pipeline_test`); the ignored real-scan test run separately (below).

## Measurements

Real scans (`revo-shell-v1`), solid at `643c86c`, summary text at `f90b4b0` (the `OffsetSkip`
ordering fix; the solid was identical in both runs):

```bash
bash tools/testdata/fetch.sh --dest $HOME/testdata
SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt SCANCRAFT_SOLID_OUT=$HOME/eval/e2e \
  cargo test --release -p scancraft make_solid_of_the_revo_scans_end_to_end -- --ignored --nocapture
```

- Solid unchanged: genus 10, 1 component, watertight, 0 non-manifold edges/vertices, self
  intersections 48 -> 0 and folded edges 122 -> 0 after repair, wall median 3.0185 mm, 2 623 838
  triangles.
- `anchor_scan` = `Some(1)` (S1, the first imported pass, is the reference pass; the report's
  anchor agrees with the app's mapping).
- The app's summary text for that run:

  ```text
  Solid of 2,623,838 triangles, wall 3.0 mm · 134 holes filled, 23 markers removed · watertight ·
  S2: correction refused · S3: correction replaced by an offset-only correction ·
  S3 moved 0.15 mm along its surface · Worst pair: S2–S3 0.17 → 0.10 mm RMS
  ```

  (S3's 0.15 mm is the median offset the offset-only fallback applied after its full correction
  was refused; S2 was left alone after the pair check used up its steps. The status line now
  numbers the problems first: S2's refusal and S3's replacement come before S3's move.)

  Review-fix run on the same test set: the solid is unchanged (genus 10, 1 component,
  watertight, wall 3.0185 mm, 2 623 838 triangles) and `anchor_scan` is 1; the test passes with
  the message above.

## Open points

- No screenshot check here (no display). The card's Offsets section uses `kit::status_row` inside
  `kit::section_heading`; the main session should look at it once.
- The whole-taken Merge note is computed from the mask the merge itself computed; a pass whose
  isolation was unsure but which lost some points is not named (Clean's pill also only says
  "takes the whole pass" when nothing is removed).

## Review fixes (round 2)

The reviewer's seven findings were checked against the code; all held and were fixed here.

1. **medium — the anchor test never checked the job.** Fixed: the test now builds a solid from the
   real `make_solid` job with the reference pass left out of the scan numbering (pass 1 unplaced,
   reference pass 3 → scan 2) and asserts `solid.report.anchor_scan == Some(2)`; a single pass can
   be the reference (`passes_info().0 == Some(1)`). Checked adversarially: deleting
   `config.anchor_scan = input.passes_info().0` makes the test fail with `anchor_scan == None`.
2. **low — a corrected pass then refused read as a contradiction.** Fixed: a `Refused` line for a
   scan that also has a `scan_corrections` entry says "further correction refused"; the reason
   stays in the tooltip. Test `make_solid_offset_summary_says_further_correction_refused_after_a_move`.
3. **low — a re-weighted pair was called "reduced".** Fixed: `offset_skip_kind` now classifies the
   tail of the reason as `prep.rs` writes it (": tilt halved"/"tilt dropped" → reduced,
   ": left alone"/"… steps are used up"/": no further correction" → refused, ": refitted with that
   pair weighted up" → no line). The same rewrite also stops a far-point cap refusal and a
   below-tolerance lever-arm note from being called "reduced": the cap is now a refusal, the
   lever-scaled tilt says "correction reduced to keep its far points in place", and the
   below-tolerance note is dropped. Test updated to the report's exact strings (plus the new
   cases) in `make_solid_offset_summary_reads_the_reports_skip_reasons`.
4. **low — "offset-only shift" used a word the glossary avoids.** Fixed: the line (and the report)
   now say "correction replaced by an offset-only correction"; `ui-wording.md` §4 updated.
5. **low — a pair missing from the last stats read as "0.30 → 0.00".** Fixed: the Worst pair
   needs `samples_before > 0` and `samples_after > 0`. Test
   `make_solid_offset_summary_ignores_a_pair_no_longer_observed`.
6. **low — a failed Make Solid cleared the summary while the old mesh stayed.** Fixed: the
   pre-run `solid_offsets = None` is gone; the successful `JobResult::Mesh` arm sets the new
   summary (which is `None` for tools that make no offsets), so a failed run keeps the old mesh
   and its section. Test `a_failed_make_solid_keeps_the_old_mesh_and_its_offset_summary`. (The
   busy early return is unreachable here: `run_tool` is gated by `tool_blocked`). Under the old
   code the summary was `None` after the failed run, so the test fails.
7. **low — the status line grew without limit.** Fixed: `solid_message` shows at most
   `STATUS_OFFSET_LINES` (4) lines, problems first, then "… and N more in the Make Solid card";
   the card still lists every line. Test
   `make_solid_offset_status_stays_short_and_puts_the_problems_first`; `ui-wording.md` §4 records
   the rule.
