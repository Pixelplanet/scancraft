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
wall (it folds one face through it) and a wall placement leaves at least 8 mm² and ≥ 17 % less
opening area unmatched at a plausible score (≥ 5 % of the best), that wall placement is ranked
first. A fold whose openings plainly disagree is also no longer counted as an ambiguity rival of
a placement whose openings agree (`best.matched ≥ 1`, rival's unmatched area > 1.5× + 1 mm²).

A second, finer signal catches bores the 3 mm closing absorbs (`plate_screws_bosses_ribs`' 2.5 mm
pilot). If the coarse check cannot decide, the same comparison is repeated at 0.5 mm cells with a
1 mm closing (a 2.5 mm bore survives; sampling gaps and sticker shadows are filtered by the
compactness and fill tests), and the **shared opening area** — compact regions *both* passes
leave empty, i.e. through-holes seen from both faces — is compared. A wall placement with at
least 6 mm² of shared openings and 3 mm² more than the best fold is preferred. This uses
agreement instead of one-sided gaps, so it is not confused by the scan's own uncovered patches.

Both checks only ever demote a fold; they never promote a placement on their own, so pairs
without through-openings (two plain sheets, a symmetric shell) keep the library's ranking and
ambiguity flag. Cost: 2.6 ms mean (6 ms max) per coarse call per candidate on the
~100 000-point synthetic passes, and the fine fallback runs at most once per candidate pair when
the coarse check is undecided; an alignment takes 1.7–6.4 s on the scenes below.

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
`shell_two_pass` was and stays ambiguous. `plate_screws_bosses_ribs` is decided (its 2.5 mm pilot
is a shared opening seen from both faces, and the fold has none).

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

## 4. Real scans

`tools/testdata/fetch.sh --dest $HOME/testdata` (published `revo-shell-v1`), then
`cargo test --release -p scancraft-align --test real_data -- --ignored --test-threads=1` and
`--test real_data_trim`; numbers below (§5). The check runs on a real shell pair only if some
candidate is a 1–6 mm wall over 30 % of the pass; where it does run it must leave the correct
placements alone. All real placements and the real Make Solid output are unchanged (§5).

## 5. Verification

- `cargo test --release -p scancraft-align --lib`: **81 passed, 0 failed, 0 ignored** (the new
  `outline::tests::*` and the fold-promotion test are among them). These are function-level
  tests: they cannot even compile on the base commit, where `outline` and the promotion rule do
  not exist. The end-to-end behaviour change is measured by `align_probe`/`agent_sweep` (§2) on
  the same scenes, since a full plate-with-bores scan pair cannot be built from the align
  crate's synthetic helpers (they sample solids without through-holes).
- `cargo test --release -p scancraft-align -p scancraft-synth`: **121 passed, 0 failed, 9
  ignored**.
- `cargo test --release --workspace -j2`: **949 passed, 0 failed, 23 ignored**. (`-j6` was
  OOM-killed while linking the pre-existing heavy `train_splat` example, not by this change.)
- `synth_align_consistency` on the `align_` scenes plus its built-in rim pair: **3 of 3 verdicts
  ok**, numbers identical to the base (`align_no_overlap` rejected, `align_rim_trimmed` rejected
  with its 180° rival, `shell_rim_pair` placed by the reverse ICP).
- `tools/eval/run.sh --full --real --real-align`, base `018e9e0` (767 s) vs this branch's code
  as committed in `2243eaa` (1109 s):
  `compare.py` reports **0 differences outside the two new held-out scenes** (302 of 4724 numbers
  differ, all `heldout_faces_*` rows). That covers `synth_eval`, `synth_plane_cut`,
  `synth_isolation`, `synth_align_consistency`, Make Solid on the three real scans and the four
  `real_data` + one `real_data_trim` tests, so nothing measured regressed.
- Real scans: `real_data` **4 passed, 0 failed** (340 s) and `real_data_trim` **1 passed**
  (68 s); the real Make Solid output (`real_solid.txt`) is textually identical to the base
  (genus 10, wall median 3.018 mm, same placements). The real S3->S1 case-3c pair is
  0.089° / 0.647 mm from the built-in truth, as before.
- Timings: `agent_sweep align` takes 1.7–6.4 s per pass on the scenes above (the base report's
  range was 3–9 s). The outline check itself is 2.6 ms mean / 6 ms max per candidate on the
  synthetic passes, about 0.1 s per alignment. On the real case-3c pair (`align_consistency
  --pair 3c S3 S1`) `align_robust` takes 12.4–13.7 s (two runs) and the pose is 0.089° / 0.647 mm
  from the built-in truth — the same pose as before, and the outline is a few milliseconds of
  that.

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
$T/agent_sweep align "$HOME/synth" "$HOME/eval/agent-align" \
    'box_edges,flat_vents,perforated_grille,plate_screws_bosses_ribs,shell_three_pass,flat_two_pass,shell_two_pass'
$T/synth_align_consistency "$HOME/synth" "$HOME/eval/consistency" 'align_'
SCANCRAFT_ALIGN_DATA="$HOME/testdata/revo-shell-v1/list.txt" \
    cargo test --release -p scancraft-align --test real_data -- --ignored --test-threads=1
tools/eval/run.sh --out "$HOME/eval/after" --full --real --real-align
```
