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
     "correction reduced to fit the other passes", "correction replaced by an offset-only shift"
     — with the report's full reason in the line's tooltip;
   - "Worst pair: Scan 1–Scan 2 0.30 → 0.12 mm RMS": the pair that agreed worst before the
     correction, and how it agrees after.
   Notes about a correction that was merely below the tolerance are left out, and the section is
   absent when nothing was corrected (one pass, or offsets off). The lines live in
   `ScanCraftApp::solid_offsets`; undo, a new Make Solid run, any other mesh tool, deleting the
   mesh, Clear All and opening another project clear them, and they are parked/restored with
   their tab like the mesh.
3. **Merge names the passes it takes whole because isolation is not sure.** The merge job records
   each pass whose automatic mask is `unsure` and keeps every point (`ObjectMask::unsure` with
   `kept == all`, exactly what Clean's pill calls "Merge takes the whole pass"), and appends
   " · Scan 1 taken whole (isolation not sure: check it in Clean)" (singular/plural; names joined
   "a", "a and b", "a, b and c"). The text is also the merged model's stored summary.

## Tests

| Test | What it pins |
| --- | --- |
| `make_solid_anchors_the_offsets_on_the_reference_pass` | anchor = reference pass wherever it sits; `None` without a reference; single pass |
| `make_solid_offset_summary_names_passes_and_keeps_the_reasons_in_tooltips` | the exact sentences for a correction, a refused, a reduced and a replaced correction, the worst pair, tooltips, and that a below-tolerance note is dropped |
| `make_solid_offset_summary_is_empty_without_a_correction` | no section for a single pass / offsets off; a refusal alone still shows; reduced-then-left-alone reads as refused |
| `make_solid_offset_summary_follows_its_tab` | the summary is parked and restored with its project tab |
| `make_solid_offset_summary_reads_the_reports_skip_reasons` | the classifier on the report's own reason strings: below-tolerance notes dropped, reduced/refused/replaced told apart |
| `merge_names_the_passes_it_takes_whole_because_isolation_is_not_sure` | the real Merge job on the doubtful plate scene names the pass; the singular/plural note wording |
| `make_solid_of_the_revo_scans_end_to_end` (ignored, real scans) | still genus 10, 1 component, 0/0 after repair, wall 3.018 mm; `anchor_scan == Some(1)` (S1 is the first imported pass, the reference); prints the summary |

The anchor and summary tests use new fields/functions, so they cannot compile on the old code; the
Merge test drives the old job and its assertion fails on old `main` (the phrase was not in the
status).

Test runs (branch commits `643c86c`..`a36cc4d`):

- `cargo test --release -p scancraft -p scancraft-ui`: app 195 passed, 0 failed, 6 ignored; UI 15
  passed.
- `cargo test --release --workspace`: 740 passed, 0 failed, 22 ignored (52 test binaries).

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
  S3 moved 0.15 mm along its surface · S3: correction replaced by an offset-only shift ·
  S2: correction refused · Worst pair: S2–S3 0.17 → 0.10 mm RMS
  ```

  (S3's 0.15 mm is the median offset the offset-only fallback applied after its full correction
  was refused; S2 was left alone after the pair check used up its steps.)

## Open points

- No screenshot check here (no display). The card's Offsets section uses `kit::status_row` inside
  `kit::section_heading`; the main session should look at it once.
- The whole-taken Merge note is computed from the mask the merge itself computed; a pass whose
  isolation was unsure but which lost some points is not named (Clean's pill also only says
  "takes the whole pass" when nothing is removed).
