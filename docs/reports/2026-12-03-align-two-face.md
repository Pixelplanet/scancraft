# Aligning the two faces of a plate: a through-wall opening check (2026-12-03)

Branch `agent/j-20261202-225244-959c` from `agent/integ-1203` (`018e9e0`). Scope:
`crates/scancraft-align` (scoring and the new check), `crates/scancraft-synth` (diagnostic
example and two held-out scenes), this report. No app behaviour change: the app shows whatever
the library ranks first and its ambiguity flag. (One app test fixture initialises the new public
`Candidate::outline` field.)

## 1. What changed

### 1.1 The failure (measured)

`docs/architecture/ai-agent-tools.md` §4.1 and `docs/reports/2026-12-02-ai-tools.md` §2: across
the 9 pass alignments of the 8 multi-pass synthetic scenes, the library's default placement was a
half turn on 6. `align_probe` (`crates/scancraft-synth/examples/align_probe.rs`, new) prints every
candidate's quality, shell and fine-match terms and its error against the truth. It shows the
cause is not a tie: the wrong placement **folds one measured face through the wall onto the
other** (normals agreeing, overlap 0.90, `rmse` 0.13 mm) and scores 9× the true placement, whose
overlap is only 0.16 (the two faces of the wall are opposite-facing; `Quality::shell` 0.73 of the
pass at 2.2 mm). The fine-detail term (`FineMatch`) ranks the true pose *worse*: the fold compares
two copies of the same face (conflict 0.08), while the true placement compares only rims and bores
(conflict 0.23). So neither overlap nor the point-to-plane residual nor the existing fine match
can tell them apart; the through-openings can.

### 1.2 The check (`crates/scancraft-align/src/outline.rs`)

`outline_match(source, target, transform, config)`:

1. projects both passes' points along the reference pass's dominant surface normal onto a 0.75 mm
   raster (`dominant_direction`, the largest cone of target normals);
2. closes the raster (3 mm) to get each pass's *filled footprint* — a bore or slot up to ~6 mm
   across counts as inside it;
3. erodes each footprint (3 mm) and compares only in the shared interior, so the outer silhouette
   of a partially scanned pass is not compared;
4. calls a connected empty region inside a footprint an **opening**, keeps the compact ones
   (area ≥ 1 mm², at least 2×2 cells, filling ≥ 45 % of their box — a thin ring, the shadow round
   a sticker, is not), and matches a target opening to a moved-source opening by centroid
   (1.5 mm) and area (factor 2);
5. reports the area of openings without a counterpart on the other face.

`align_robust` runs it only when some result pairs the passes as a genuine 1–6 mm wall over ≥ 30 %
of the pass — the pair really is seen from both sides. If the *best* result does not show that
wall (it folds one face through it) and a wall placement leaves at least 8 mm² and ≥ 20 % less
opening area unmatched at a plausible score (≥ 5 % of the best), that wall placement is promoted
to first. A fold whose openings disagree by the same margin (8 mm² and 20 %) is also no longer
counted as an ambiguity rival of a placement whose openings agree; a smaller difference is left
as a rival, because a scan's own one-sided gaps (an uncovered patch, a shadow round a sticker)
produce a few mm² of unmatched area that no placement removes, and clearing the doubt flag on
that would be the "silently Good" the report rules out. Both outlines must cover ≥ 500 shared
cells.

A second, finer signal resolves the small bores when the coarse comparison cannot separate the
placements. If the coarse check cannot decide, the same comparison is repeated at 0.5 mm cells
with a 1 mm closing (a 2.5 mm bore survives partly; sampling gaps and sticker shadows are
filtered by the compactness and fill tests), and the **shared opening area** — compact regions
*both* passes leave empty, i.e. through-holes seen from both faces — is compared. On
`plate_screws_bosses_ribs` the coarse check leaves about the same unmatched area under both
placements (274 vs 283 mm² of the same ~20 openings); the fine raster gives the wall placement
13.25 mm² of shared openings against 5.0 mm² for the fold. A wall placement with at
least 6 mm² of shared openings and 3 mm² more than the best fold is preferred. This uses
agreement instead of one-sided gaps, so it is not confused by the scan's own uncovered patches.

Both signals change the ranking only with a clear margin on the measured opening area — they do
not replace the best result when the difference is a few mm² — so pairs without through-openings
(two plain sheets, a symmetric shell) keep the library's ranking and ambiguity flag. Cost: 2.6 ms
mean (6 ms max) per coarse call per candidate on the ~100 000-point synthetic passes. The fine
fallback is entered only when the coarse check cannot decide; it applies the wall / verdict /
score filters first and then rasterises the best and every surviving candidate in parallel
(3.5–6.1 ms total for 3–8 rasters on the scenes below; it is not entered at all on the real
case-3c pair). Its raster is capped at 8 M cells (`OutlineConfig::max_cells`) so a large part
cannot allocate hundreds of MB per call. An alignment takes 1.0–6.4 s on the scenes below.

## 2. The nine alignments

`agent_sweep align` (the experiment of the ai-tools report). The before values are the ones
published there; on base `018e9e0` the old default is the top-scoring non-Poor candidate, which
`align_probe` reproduces (e.g. `box_edges` 180.00° / 64.95 mm), so they are also this branch's
starting point. After = this branch. Rotation / RMS displacement against the truth.

| Scene | pass | before | after | result |
| --- | --- | --- | --- | --- |
| `box_edges` | 2 | 180.00° / 64.95 mm | 180.00° / 64.95 mm | still wrong |
| `flat_vents` | 2 | 180.00° / 79.94 mm | **0.25° / 0.74 mm** | fixed |
| `perforated_grille` | 2 | 180.00° / 66.51 mm | **0.04° / 0.35 mm** | fixed |
| `plate_screws_bosses_ribs` | 2 | 180.00° / 73.01 mm | **0.06° / 0.41 mm** | fixed |
| `shell_three_pass` | 2 | 180.00° / 131.17 mm | 180.00° / 131.17 mm | still wrong |
| `shell_three_pass` | 3 | 180.00° / 130.58 mm | 180.00° / 130.58 mm | still wrong |
| `flat_two_pass_offset` | 2 | 0.02° / 0.19 mm | 0.02° / 0.19 mm | still right |
| `flat_two_pass_tilt` | 2 | 0.25° / 0.32 mm | 0.25° / 0.32 mm | still right |
| `shell_two_pass` | 2 | 0.46° / 1.25 mm | 0.46° / 1.25 mm | still right |

So the default is right on 6 of 9 (was 3), and nothing that was right got worse.

`perforated_grille` is no longer flagged ambiguous (the fold's openings are ruled out as a
rival). `flat_vents` is placed right but keeps the ambiguity flag: another fold variant still
explains enough of the score, so the app shows the doubt flag — conservative, not silently Good.
`shell_two_pass` was and stays ambiguous. `plate_screws_bosses_ribs` is *placed* right but also
stays flagged (ratio 14.8): the promoted wall placement has the fine raster's shared openings
(13.25 mm² against 5.0 mm² for the fold — small bores and narrow gaps that the 1 mm closing
closes from both faces, the 2.5 mm pilot among them), but a lower-scoring rival still explains
enough of the score to stay a rival under the promotion margin. The app shows the doubt flag,
which is the conservative outcome.

Why each remains:

- `box_edges`: a 30 mm block. Its opposite faces are outside the 10 mm shell range, so the pair is
  never "two faces of a thin wall"; the wrong pose is a half turn whose side faces still coincide.
  There is no through-opening to compare, and the check reports Undecided.
- `shell_three_pass` passes 2 and 3: all results are Poor or Uncertain (the overlap is a 2 mm /
  6 mm rim strip); for pass 3 even the oracle among the candidates is 5.36° / 22 mm, i.e. the true
  pose is not in the pool. The part is also nearly symmetric under the half turn (screw holes and
  bosses are 180°-symmetric; the paired openings coincide), so the opening check cannot decide.
  These stay flagged (the results are not Good) and are an open problem, not silently accepted.

## 3. Held-out scenes

Two new catalogue scenes, `heldout_faces_a` and `heldout_faces_b`
(`crates/scancraft-synth/src/scenes.rs`), generated after the check was fixed:
different outline and thickness (96×64×2.4 and 80×72×3.2), through-holes of 3.4/4.0/6.4 mm and
2.8/5.2 mm, slots, a rectangular window and a blind groove, no half-turn symmetry, top pass and
bottom pass on tables with clutter, different turntable angles and depth biases.

Generate and run exactly:

```bash
synth_scenes "$HOME/synth-heldout" heldout
synth_scenes --list heldout            # names: heldout_faces_a, heldout_faces_b
agent_sweep align "$HOME/synth-heldout" "$HOME/eval/heldout"
```

They are also in the catalogue, so `tools/eval/run.sh --full` tops `$SCANCRAFT_SYNTH_DATA` up
with them; the base run cannot have them (they were added on this branch), so the before/after
comparison shows them as new scenes.

Out of sample (the check was not tuned on them), against the truth:

| Scene | pass | old default (best score, derived from the candidate list) | new default |
| --- | --- | --- | --- |
| `heldout_faces_a` | 2 | 180.00° / 70.49 mm (score 0.481; true pose 0.050) | **0.29° / 0.60 mm** |
| `heldout_faces_b` | 2 | 180.00° / 83.66 mm (score 0.585; true pose 0.224) | **0.19° / 0.61 mm** |

Both folds are rejected; the remaining 0.2–0.3° / 0.6 mm is the pass's own pose error, the same
order as on the tuned scenes.

**These scenes are not a blind test.** The thresholds of §1.2 (6 mm², 8 mm², ×1.2, 0.3, 0.05 and
the fine raster) were chosen on the nine alignments of §2, and the shared-opening fallback was
developed to fix one of them (`plate_screws_bosses_ribs`). The two held-out scenes were generated
after the coarse rule was fixed, but by the same author with the same generator and noise model,
and commit `978c29f` added them and tightened the false-positive guard in the same commit. Treat
§2 and §3 together as a development set. The real scans (§4) are the only non-synthetic check,
and no real perforated two-face scan exists. Noise/bias other than the generator's, hole sizes
near the closing boundary (2–4 mm) and partial overlap are not covered by the two-face scenes;
the same-side controls of §5 add a 0.12 mm depth bias, a partial overlap band (28 and 60 mm) and
holes at the coarse closing boundary (3 mm holes and a 3 mm slot).

## 4. Real scans

`tools/testdata/fetch.sh --dest $HOME/testdata` (published `revo-shell-v1`), then
`cargo test --release -p scancraft-align --test real_data -- --ignored --test-threads=1` and
`--test real_data_trim`; numbers below (§5). The check runs on a real shell pair only if some
candidate is a 1–6 mm wall over 30 % of the pass; where it does run it must leave the correct
placements alone. All real placements and the real Make Solid output are unchanged (§5).

## 5. Verification

- `cargo test --release -p scancraft-align --lib`: **83 passed, 0 failed, 0 ignored**. The
  `outline::tests::*` and the fold-promotion test are function-level and cannot even compile on
  the base commit, where `outline` and the promotion rule do not exist; two more unit tests cover
  the two promotion rules directly (`a_rival_is_only_ruled_out_by_the_promotion_margin`,
  `a_wall_placement_with_shared_openings_is_preferred`).
- End-to-end, `crates/scancraft-synth/tests/align_two_face.rs` (`#[ignore]`, 28 s,
  `cargo test --release -p scancraft-synth --test align_two_face -- --ignored`) generates the two
  held-out two-face plates and both same-side controls and runs the app's `align_robust`: all
  four are placed right (0.29° / 0.60 mm, 0.19° / 0.61 mm, 0.01° / 0.11 mm, 0.02° / 0.11 mm) and
  none is flagged ambiguous.
- `cargo test --release -p scancraft-align -p scancraft-synth`: **123 passed, 0 failed, 10
  ignored**.
- `cargo test --release --workspace -j4` (with `CARGO_TARGET_DIR=$HOME/target`, the cached
  target folder): **951 passed, 0 failed, 24 ignored** over 56 test binaries. The ignored ones
  include the new `align_two_face` test and the `#[ignore]` real-data tests, which are run
  separately below.
- `synth_align_consistency` on the `align_` scenes plus its built-in rim pair: **3 of 3 verdicts
  ok**, numbers identical to the base (`align_no_overlap` rejected, `align_rim_trimmed` rejected
  with its 180° rival, `shell_rim_pair` placed by the reverse ICP).
- `tools/eval/run.sh --full --real --real-align`, base `018e9e0` (767 s) vs this branch's code
  as committed in `2243eaa` (1109 s):
  `compare.py` reports **0 differences outside the two new held-out scenes** (302 of 4724 numbers
  differ, all `heldout_faces_*` rows). That covers `synth_eval`, `synth_plane_cut`,
  `synth_isolation`, `synth_align_consistency`, Make Solid on the three real scans and the four
  `real_data` + one `real_data_trim` tests, so nothing measured regressed. That run predates the
  review fixes (the two same-side scenes did not exist yet); those commits change the rival rule
  (no measured flag differs, §5), the fine fallback's internals (same shared-area numbers) and
  docs, and add two catalogue scenes that a future `--full` run will show as new rows.
- Real scans, re-run after the review fixes: `real_data` **4 passed, 0 failed** (310.8 s) and
  `real_data_trim` **1 passed** (64.5 s). In the pre-fix full eval the real Make Solid output
  (`real_solid.txt`) was textually identical to the base (genus 10, wall median 3.018 mm, same
  placements); the review-fix commits do not touch the mesher or the real placements, and the
  real tests pass. The real S3->S1 case-3c pair is 0.089° / 0.647 mm from the built-in truth,
  as before.
- Re-run of all nine alignments of §2 and the two held-out scenes after the review fixes
  (`agent_sweep align`, this code): the same 6 of 9 right with the same poses and the same
  ambiguity flags as in §2 (the tightened rival rule changes none of them; `perforated_grille`
  stays un-flagged, `flat_vents`, `plate_screws_bosses_ribs` and `shell_two_pass` stay flagged).
- Same-side controls (new, `flat_vents_same_side`, `perforated_grille_same_side`): the default
  places pass 2 at **0.01° / 0.11 mm** and **0.02° / 0.11 mm**, neither flagged, although the
  right placement leaves **20.25 / 100.69 mm²** of opening area unmatched (so `best_mm2 < 6` is
  not what saves them). The wall candidates the pool holds score 0.015 and 0.002 against 5 % of
  the best (0.312 and 0.140 → 0.0156 and 0.007), so they are rejected at the score gate before
  the margin test: this scene pair exercises the gates, not the final margin comparison. That is
  structural for same-side passes: a fold of one pass *through* the wall puts its points one plate
  thickness away from the only surface the other pass holds, so its score cannot come near the
  5 % gate, while the margin test still matters for the two-face pools. The ignored test
  `align_two_face` covers both.
- Align All (`synth_align_consistency`) on the same-side controls places both passes:
  `flat_vents_same_side` 0.008° / 0.110 mm, `perforated_grille_same_side` 0.023° / 0.112 mm,
  Good, both directions agree, no ambiguity (2.2 s and 1.0 s).
- Timings: `agent_sweep align` takes 1.0–6.3 s per pass on the scenes above. The outline check
  itself is 2.6 ms mean / 6 ms max per candidate on the synthetic passes. The fine fallback,
  where it is entered, took 3.5–6.1 ms for 3–8 rasters in parallel (serial on the same code was
  2.6 ms mean per call, so a few tens of milliseconds). On the real case-3c pair
  (`align_consistency --pair 3c S3 S1`) the fallback is **not entered at all**: `align_robust`
  took 11.48 / 11.56 s before the parallel change and 11.69 / 11.83 s after (noise; two runs
  each), and the pose is 0.089° / 0.647 mm from the built-in truth — the same pose as before.

## 6. Open problems

1. `box_edges`, `shell_three_pass` 2/3 (above).
2. The opening comparison needs the passes to cover the same face area; a partial pass whose
   through-openings lie outside the other pass's footprint is not judged (by design) and can miss
   a fold.
3. The raster is a plain occupancy map and ignores depth: a *blind* feature (a recess) is not an
   opening, as intended, but a deep one-sided scan gap can look like an unmatched opening. The
   relative threshold absorbs the ones in these scenes.

## 7. How to rerun

```bash
cargo build --release -p scancraft-synth --examples
T=$CARGO_TARGET_DIR/release/examples
$T/align_probe   "$HOME/synth" "$HOME/eval/probe" 'flat_vents,perforated_grille'
$T/synth_scenes "$HOME/synth" same_side       # the two same-side controls (new)
$T/agent_sweep align "$HOME/synth" "$HOME/eval/agent-align" \
    'box_edges,flat_vents,perforated_grille,plate_screws_bosses_ribs,shell_three_pass,flat_two_pass,shell_two_pass,same_side'
$T/synth_align_consistency "$HOME/synth" "$HOME/eval/consistency" 'align_'
cargo test --release -p scancraft-synth --test align_two_face -- --ignored --nocapture
SCANCRAFT_ALIGN_DATA="$HOME/testdata/revo-shell-v1/list.txt" \
    cargo test --release -p scancraft-align --test real_data -- --ignored --test-threads=1
tools/eval/run.sh --out "$HOME/eval/after" --full --real --real-align
```

## 8. Review fixes (run 2)

An independent review of `018e9e0..agent/j-20261202-225244-959c` raised six findings; the verdicts
and where each is addressed:

1. **medium — `ruled_out` cleared the ambiguity flag on a tiny margin** (1.5× + 1 mm², below the
   check's own 3 mm² "disagree" and far below the promotion's 8 mm²). *Fixed:* `openings_rule_out`
   now demands the promotion margin (≥ 20 % and 8 mm² more unmatched area) and ≥ 500 shared cells
   on both outlines; unit test `a_rival_is_only_ruled_out_by_the_promotion_margin`. The best's
   own verdict is deliberately not required to be Agrees: a right placement can carry a scan's
   one-sided gaps (the true `perforated_grille` pose has 14.06 mm² unmatched), and the margin is
   the evidence. No measured flag changed (the flags are listed in §2 and §5).
2. **medium — the false-positive guard was not exercised by the stated controls** (the two
   `flat_two_pass_*` plates have no through-openings and short-circuit on `best_mm2 < 6`).
   *Fixed:* two same-side overlapping perforated scenes (above) where the right placement leaves
   20.25 / 100.69 mm² unmatched and no wall candidate is promoted; numbers in §5. Limitation
   stated there: the pool's wall candidates fail the score gate, so the final margin comparison
   is not reached by these scenes.
3. **medium — thresholds are in-sample and the held-out claim overstated.** *Fixed in the text:*
   §3 now says plainly that the thresholds were chosen on the nine alignments, that the held-out
   scenes are synthetic from the same generator and author and were added in the same commit that
   tightened the guard, and what is not covered (other noise/bias, holes near the closing
   boundary, partial overlap). The held-out scenes and the nine alignments were re-run after the
   fixes (same numbers).
4. **low — `better_shared_openings` serial and potentially expensive.** *Fixed (partly as
   suggested):* the cheap wall/verdict/score filters were and are applied before any rasterising
   (so the fallback rasterised only the best plus the candidates past the filters, not every
   candidate); the best and every surviving candidate are now rasterised in parallel; the fine
   raster is capped at 8 M cells (`OutlineConfig::max_cells`). Measured: 3.5–6.1 ms per call, and the
   fallback is not entered on the real case-3c pair, so its timing is unchanged (numbers in §5).
   The report no longer says "once per candidate pair".
5. **low — documentation contradicted the code.** *Fixed:* the `outline` module doc and §1.2 no
   longer say the check "never promotes"; the promotion and the demotion are described with their
   margins. On the second point (bores ≤ 6 mm): a bore the coarse closing fills *is* counted as a
   coarse opening, exactly as the config doc said, so the code doc is clarified rather than
   reversed, and §1.2 now explains `plate_screws_bosses_ribs` correctly: the coarse check sees
   about the same unmatched area under both placements (274 vs 283 mm²), and the fine shared
   openings decide (13.25 vs 5.0 mm²).
6. **low — test coverage.** *Fixed:* a unit test for the rival rule, a unit test for
   `better_shared_openings`, an end-to-end `#[ignore]` test (`scancraft-synth/tests/
   align_two_face.rs`) that generates the two held-out plates plus both same-side controls and
   asserts the default placement; the fold unit test now folds the *same* opening instead of a
   hand-moved one. The report no longer claims the function-level tests prove the end-to-end
   behaviour.
