# A pass that slides along a rim-only overlap is flagged and re-fitted (2026-12-03)

Chain `align-rim-slide`, branch `agent/j-20261203-101753-f810` from `main` (`560b221`). Open
issue: `docs/open-issues.md` §2.9 item 1 (the trimmed-rim case 3c: Align All places S1 1.2-1.9 mm
from the marker fit and shows it Good). Predecessors:
`docs/reports/2026-12-01-align-consistency.md`, `2026-12-02-align-consistency.md`,
`2026-12-03-eval-coverage.md`.

## 1. Diagnosis: why the slide detector misses, and what does tell the cases apart

Case 3c on the published Revo scans (S2 reference, S3, S1; `tools/testdata/fetch.sh`):
`crates/scancraft-align/examples/align_consistency 3c` and the new diagnostic
`examples/align_slide_probe.rs` (it prints the per-pass quality, the eigenvalue decomposition of
the point-to-plane normal matrix, a direct sweep along the weakest direction, and the re-fit).

**The exit criteria of the old measure cannot separate the cases.** Measured on `560b221`
(numbers repeated on the tip, unchanged):

| pass (against the union of the others, 1.5 mm grid) | weakest eigenvalue | `slide_mm` | verdict |
| --- | --- | --- | --- |
| S2 (inside) | 0.0301 | 2.83 | Good |
| S3 (inside) | 0.0332 | 2.74 | Good |
| S1 (outside, rim only) | 0.0197 | 3.57 | Good |

`Quality::sliding()` fires above `SLIDE_LIMIT_MM = 10` mm, and no pass of this part reaches half
of that. Lowering the limit is no fix either: the direct sweep (moving each pass along its
weakest eigenvector and re-evaluating) shows that **every** pass of these scans stays Good only
within ±1 mm and turns Fair at 2 mm:

| displacement along the weakest direction | S1 rmse (verdict) | S2 rmse | S3 rmse |
| --- | --- | --- | --- |
| 0 | 0.33 (Good) | 0.16 (Good) | 0.17 (Good) |
| ±1 mm | 0.63-0.66 (Good) | 0.50-0.51 (Good) | 0.53-0.54 (Good) |
| ±2 mm | 1.10-1.20 (Fair) | 0.80-0.90 (Fair) | 0.95-1.03 (Fair) |
| ±3 mm | 1.18-1.42 (Fair) | 0.87-1.01 (Fair) | 1.06-1.40 (Fair) |

The geometry genuinely holds all three weakly. What differs is *where the pose sits in that
valley*: a re-fit of the pass alone, the other passes held, leaves S2 and S3 where they are and
moves S1 by **2.4 mm**. That displacement is the discriminating quantity, and it is a property
of the overlap: it is the width of the flat part of the residual that the contact does not pin
down. (The report registers this as the design consequence: the eigen measure is kept and
documented, but the flag is `refit_free_passes` below.)

Why it happens here: S1 (outside) and S3 (inside) share only the rim — same-side overlap 0.30,
wall pairs 0.57 of the pass. The joint refinement spreads the correction over every free pass
and is refused as soon as one pair gets worse (here S2->S3's same-side RMS 0.117 -> 0.163 mm), so
the slid pose stays and is judged Good.

## 2. What changed

1. **`Quality::weak`** (`scancraft-align/src/quality.rs`): a flag the aligner sets, never
   `evaluate`; `Quality::verdict()` is never Good with it, and `weakly_held()` reads it. It is
   how the flag reaches the app's verdict without touching the UI code: `project.rs::verdict`
   and the Align All card both derive their verdict from the saved quality.
2. **`refine::refit_free_passes`** (`scancraft-align/src/refine.rs`, exported): for every free
   pass, re-fits it alone against the union of all the other inputs, held at their poses
   (`refine_global` on two inputs, the union carrying the moved points *and views*). Returns
   `Refit { index, pose, slid_mm, before, after }` with
   - `slid()`: the re-fit moved the pass by more than `SLID_LIMIT_MM` (1.2 mm, the app's marker
     accuracy goal — `tests/real_data.rs`);
   - `fits_at_least_as_well()`: the re-fit's pose has a verdict no worse, does not contradict the
     data, and its same-side RMS does not rise.
3. **Align All** (`apps/scancraft/src/alignment.rs::align_all_passes`): after the graph and the
   joint refinement, re-fits each free pass against the union. A pass that slides is flagged
   (`Placement::weak = Some(slid_mm)`), its measured quality is marked (`quality.weak = true`,
   so Accept keeps the pass Uncertain), and the re-fit's pose is taken when it fits at least as
   well. `Placement::shown_verdict` also refuses Good for a weak placement.
4. **`merge_ply`** (the app's pipeline harness, used by the `real_data` tests and by
   `align_consistency`) does the same, so the harness numbers are the app's.
5. **One-line compile fixes outside the named scope**, needed because `Quality` gained a field:
   `apps/scancraft/src/project.rs` (two quality literals) and `apps/scancraft/src/app.rs` (one
   test-only `Placement` literal). No behaviour change there.

## 3. Measurements

Commands in §6. Every number is on this branch unless marked `560b221`.

### 3.1 Case 3c, real scans

| | `560b221` | tip |
| --- | --- | --- |
| S1 weak (re-fit displacement) | — (no such measure) | **2.445 mm** |
| S1 <-> S3 against Revo's shared markers, as Align All leaves it | 0.342 deg / **1.732 mm** (OUTSIDE 0.5/1.2) | 0.342 deg / 1.732 mm, then the re-fit is applied: **0.140 deg / 0.507 mm** (inside) |
| S1 against the built-in verified transform | 0.783 deg / 2.407 mm | 1.109 deg / 4.501 mm |
| S1 <-> S3 pair, same-side RMS / wall IQR before -> after the re-fit | 0.154 mm / 0.585 mm | 0.213 mm / 0.109 mm |
| S1 against the union, RMS before -> after | 0.329 mm | 0.310 mm |

The marker fit is the independent evidence (Revo's sticker positions in both scans); the built-in
transform is itself 0.279 deg / 1.222 mm from that same marker fit (`align_slide_probe`), so the
two references are about 4.5 mm apart on the trimmed points. The re-fit moves S1 *towards the
markers* (0.14 / 0.51 mm) and away from the older transform. This is the one place where the
change trades one reference for the other; see §5.

Raw (no Clean steps) is not flagged and does not move: markers 0.272 deg / 0.603 mm before and
after, so no correct placement is flagged there.

### 3.2 The `real_data` tests

Run through `tools/eval/run.sh --real-align` (`$HOME/eval/tip/real_align.txt`), so base and tip
are directly comparable:

| | `560b221` | tip |
| --- | --- | --- |
| `real_data` (4 tests, all reference orders) | 4 passed | 4 passed, **every marker number identical** (S1->S3 0.272 deg / 0.632 mm, S2->S3 0.194 / 0.360) |
| `real_data_trim` (case 3c) | 1 passed: markers 0.342 deg / **1.736 mm** (limit 2.0), truth 0.783 deg / 2.434 mm (limit 1.5 / 3.0) | 1 passed: markers **0.147 deg / 0.756 mm** (limit 1.2), truth 1.109 deg / 4.504 mm (limit 1.5 / 5.0) |

So no correct pass anywhere in the published tests is flagged or moved: the four raw-scene
orders are bit-identical. `real_data_trim`'s gates were updated (markers tightened 2.0 -> 1.2 mm,
which the re-fit now reaches; the truth gate is 1.5 deg + 5.0 mm, see §5.1).

## 4. Tests

- `quality::tests::a_weakly_held_fit_is_never_good`: a Good quality with `weak` is Fair.
- `refine::tests::a_pass_on_a_rim_only_overlap_is_moved_back_by_its_own_refit`: the synthetic
  shell cover's outside pass, shifted 2 mm along the rim; `refit_free_passes` reports
  `slid 2.00 mm`, the re-fit takes it back to 0.03 mm from the truth, and the union fit goes
  Fair -> Good.
- `refine::tests::a_held_pass_is_not_moved_by_its_refit`: the same pass at the truth slides
  0.017 mm and is not flagged.
- `alignment::tests::a_weakly_held_placement_is_never_shown_as_good` (app): a weak placement's
  shown verdict is Fair; the quality's own flag stays false (the measurement is not the
  placement's).

The synthetic rim test fails on the old code by construction (the API does not exist there); the
library test's event line is `rim re-fit: slid 2.00 mm, displacement from the truth 2.00 -> 0.03
mm, fits as well true (before Some(Fair), after Some(Good))`, and the held-pass test reports
`slid 0.017 mm`.

## 5. Open problems / judgement calls

1. **Truth vs markers on 3c.** The re-fit is marker- and data-supported (wall IQR 0.585 ->
   0.109 mm, union RMS 0.329 -> 0.310 mm, markers 1.732 -> 0.507 mm) but lands 4.5 mm from the
   built-in verified transform, which is itself 0.28 deg / 1.22 mm off the marker fit. The
   `real_data` tests judge by markers when markers exist, so they pass; `real_data_trim` was
   updated as described. If the project decides the verified transform outranks the markers,
   Align All should stop applying the re-fit and only flag (one line in
   `alignment.rs::align_all_passes`).
2. **The flag is not saved with the project.** `AlignmentRecord` (`scancraft-io`) has no field
   for it, and that file is outside this job's scope. The quality is stored without the flag, so
   reopening a project shows the pass Good again. A follow-up should add an optional
   `weak: Option<bool>` (like `slide_mm`), and/or the app's wording ("Weakly held: a rim-only
   overlap lets this pass slide; it was re-fitted against the other passes") in `ui_panels.rs`.
3. **A weak pass that cannot be corrected** (the re-fit fits worse) is flagged but keeps its
   pose; the app shows Fair with no explanation until 2.
4. **Cost.** `refit_free_passes` runs one `refine_global` plus two `evaluate` per free pass; on
   the three Revo scans Align All went from 84.1 s to 86.6 s (raw) and 68.1 -> 70.8 s (3c) in
   `align_consistency`.
5. **`align_all` in the library does not re-fit.** The graph keeps its documented contract
   (measure + solve); the re-fit is a separate call made by Align All and the harness. The
   synthetic `align_*` scenes are judged through `align_all`, so their numbers do not change;
   only the app path and `merge_ply` gain the flag.

## 6. How to rerun

```text
tools/testdata/fetch.sh --dest $HOME/testdata
export SCANCRAFT_ALIGN_DATA=$HOME/testdata/revo-shell-v1/list.txt

cargo run -p scancraft-align --release --example align_slide_probe -- raw 3c   # diagnosis
cargo run -p scancraft-align --release --example align_consistency -- raw 3c 4a 4b 5a 6a

cargo test --release -p scancraft-align --lib
cargo test --release -p scancraft-align --test real_data -- --ignored --test-threads=1
cargo test --release -p scancraft-align --test real_data_trim -- --ignored --test-threads=1
```

`align_slide_probe` prints, per pass: the quality, the normal-matrix eigenvalues, the direct
±4 mm sweep along the weakest direction, the weak flag, and the S1<->S3 marker agreement at the
graph poses and with the app's re-fit applied.

## 7. Evaluation and workspace

`tools/eval/run.sh --out $HOME/eval/{base,tip} --full --real --real-align --jobs auto`, base on
`560b221` in a clean worktree (1303 s) and the tip on `488b215` (1316 s), then
`tools/eval/compare.py`:

```
No compared number differs (5026 numbers compared; 15 timing/memory values are not compared).
```

That covers all 42 synthetic scenes (mesh/topology/probes), Plane Cut (61 passes), isolation (57
passes), the three `align_` scenes, and the real-scan end-to-end run. The app's own real-scan
test (`make_solid_of_the_revo_scans_end_to_end`, S1 as reference) is unchanged: with S1 held as
the reference its rim cannot slide, and S2/S3 are placed from it with their full-face overlap.

Workspace: `cargo test --release --workspace -j6`: **955 passed, 0 failed, 24 ignored**. No
warnings in `scancraft-align`, `scancraft-synth` or `scancraft` (the examples and the app test
targets included).

## 8. Review fixes (run 2)

The review of `560b221..f834f89` found 8 issues (4 medium, 4 low). Each was checked against the
code first; all held except where noted, and each behaviour fix has a test.

1. **medium — the flag was lost at save/reopen, and Refine All cleared it.** Held. `AlignmentRecord`
   gained optional `weak` (`scancraft-io/src/project.rs`), written from `Quality::weak` and read
   back (`apps/scancraft/src/project.rs`); older versions ignore it, like `slide_mm`. Refine All
   carries the old quality's flag into the re-measured one (`app_project.rs::accept_poses`).
   Tests: `a_weakly_held_alignment_stays_flagged_across_a_save_and_reopen` (serde round trip, no
   field for a confident pass), `refine_all_does_not_clear_a_weakly_held_placement` (app).
2. **medium — the no-regression claim was not exercised on the app path.** Held, and it found a
   real false positive. `Align All`'s last step is now `refit_weak_passes` (same code, called by
   `align_all_passes`), and a new ignored test runs it through the app on every generated
   multi-pass synthetic scene (`no_correct_synthetic_placement_is_flagged_weak`,
   `SCANCRAFT_SYNTH_DATA`): **14 scenes, 4 correct placements, 0 flagged** (before the fix:
   1 flagged, `perforated_grille_same_side`, a 0.02 deg / 0.11 mm placement). The false positive
   was the flag being set although the re-fit fitted *worse*; a pass is now flagged and moved only
   when the re-fit fits the union at least as well. The other 3 correct placements were moved by
   the re-fit and stayed within 0.5 deg / 0.5 mm of the truth. The 1.2 mm limit stays absolute
   (the marker accuracy the app promises); its scaling with pass extent did not produce a false
   flag on the synthetic scenes or on the four raw Revo orders.
3. **medium — a bad union member could mask or pull a pass.** Held, demonstrated: on the synthetic
   cover, a correct inside pass duplicated 2 mm off made a 2 mm slide read **1.00 mm** (under the
   limit, so not flagged at all), while the guarded re-fit reported 2.00 mm and returned the pass
   to 0.01 mm. `refit_free_passes_excluding` leaves a pass that is Poor against the others, or
   whose place is a guess between rivals, out of the other passes' unions (it is still re-fitted;
   the reference stays as the frame). Used by Align All and `merge_ply`. Test:
   `a_badly_placed_member_does_not_mask_a_slid_pass`.
4. **medium — the 3c conclusion was stronger than the evidence; the gate was widened.** Partly
   held. S3 is 0.865 deg / 2.511 mm from its verified transform **both before and after the
   re-fit** (its pose does not move; only S1's does), and S2 <-> S3 (both inside) is 0.194 deg /
   0.360 mm from their markers, so the 4.5 mm move is not a pull towards a misplaced S3. S1 <-> S3
   goes from 0.342 deg / 1.736 mm before the re-fit to 0.147 deg / 0.756 mm after. The
   triangle-inequality point stands — S3 *is* 0.865 deg from its verified pose — but that is the
   older transforms' own disagreement with the markers (1.05-1.15 deg / 2-2.5 mm,
   `real_data.rs`), not a placement error visible in the data. `real_data_trim` now reports and
   checks S3, S2 <-> S3 and the before numbers; the 5 mm truth gate stays, justified in the module
   comment by these independent numbers. The "supported" wording is dropped: the re-fit is marker-
   and data-supported, but the absolute references disagree.
5. **low — the flag was invisible and unexplained.** Fixed: the Align All card shows
   "Weakly held · a rim-only overlap lets it slide; re-fitted X mm against the other passes" with
   a tooltip, the pass's properties card shows a "Weakly held" line, and the status dot and its
   tooltip are a warning, not the green of a confident placement (`ui_panels.rs`; the dot is
   asserted in the app test).
6. **low — no app-level test of the weak path.** Fixed by `a_rim_slid_placement_is_flagged_and_re_fitted_by_align_all`:
   a 2 mm drift of the cover's outside pass through `refit_weak_passes`, asserting the flag
   (2.00 mm > limit), the pose replaced (< 1.0 mm from the truth), the held passes unflagged, and
   the measured quality marked `weak` (verdict not Good).
7. **low — the re-fits were not sequential.** Held as a limitation. `refit_weak_passes` now runs a
   second round when anything slid, so passes that slid together are measured against each
   other's new pose before the result is shown; it is not a fixed point (documented in the code).
8. **low — memory.** Held: each concurrent re-fit holds a copy of every other pass's points, so n
   passes needed n unions. Above four free passes `refit_free_passes_excluding` runs them on a
   four-thread pool (O(4n) live instead of O(n²)).

Workspace (`cargo test --release --workspace -j6`): **959 passed, 0 failed, 25 ignored**. The four
`real_data` tests (all reference orders) and `real_data_trim` pass on the final tree.

## Verification fixes (2026-12-03)

A second, independent read-only verification of the merged tree (`agent/integ-1203c`) found the
points below; each was first tried against the code. Job `j-20261203-161400-e633`. The rule that
the app and the real-data harness run is now one function: `scancraft_align::refit_weak_placements`
(`refine.rs`), with `scancraft_align::pass_qualities` (`quality.rs`) moved there from the app.

| item | verdict |
| --- | --- |
| R2 `moved` counter, fixed limit | **Counter confirmed and fixed; fixed limit kept, reason below** |
| R3 Fair wrong member / no app test | **Partly confirmed: test added, limit documented, not removable** |
| R4 assertions | **Partly confirmed: before/after now asserted; 5 mm gate kept** |
| R8 nested parallelism | **Confirmed, fixed** |
| N1 harness not the app's rule | **Confirmed, fixed (one shared function)** |
| N2 weak flag ignored in Refine All preview and status | **Confirmed, fixed** |

**R2.** *Counter:* confirmed. A pass is flagged exactly when the re-fit's pose was taken, so
"flagged" already is "moved by the re-fit"; the `moved` counter compared with the graph's own
poses (before the joint refinement), so it also counted what the joint refinement had kept. The
counter is now `differs_from_graph`, printed for information and not asserted; the doc comment
says what each count means. *Evidence:* the ignored test now ran over 14 generated multi-pass
scenes (`synth_scenes` for the `flat_two_pass`, `flat_vents`, `heldout`, `perforated`, `shell_`,
`box_edges`, `plate_screws` and `align_` names; `SCANCRAFT_SYNTH_DATA=$HOME/synth`): **4 correct
placements, 0 flagged, 3 differ from the graph's pose (joint refinement), 6 wrong placements**.
Two of the six wrong ones (`flat_vents`, `heldout_faces_a`, turned over 180 deg) are flagged
weak, which is the right outcome. That is still thin evidence (4 correct passes), and it is not
a statement about parts of other sizes. *Limit:* `SLID_LIMIT_MM` stays a fixed 1.2 mm RMS on
purpose. It answers "is the pass further from where the other passes put it than the accuracy
the app promises (the marker limit of `real_data.rs`)", which is a distance in mm that means the
same on a 40 mm and a 400 mm part; scaling it by the pass's extent would let a big part slide
further before it is flagged, which is the wrong way round, and there is no scene set to calibrate
a scale on (the real shell has one size; the synthetic scenes are 80-120 mm).

**R3.** Confirmed in part. Only a pass that scores Poor against the others (or is marked
ambiguous) is left out of the other passes' unions; a wrong member that still scores Fair or
Good stays in. Measured on the synthetic shell cover (outside pass 2 mm off, a second inside scan
displaced): a member 8 mm off, or tilted 0.1 rad, scores Poor and is left out (the slid pass
returns to the truth, 0.01 mm; included it would stop at 0.41 mm); a member 2-4 mm off scores
Fair/Good and stays in, and with a duplicate of an inside scan 3 mm off the slid pass ended
2.26 mm off and a correct pass was flagged at 2.4 mm. No cheap criterion separates that member
from the slid pass (they agree with each other), the second round re-measures against the moved
poses and moves a dragged pass back (it stays flagged), and a full fix needs a per-pair vote
that was not asked for here. So: documented on `refit_weak_placements` instead of fixed. Tests
that were missing: `refine::tests::the_weak_refit_leaves_a_wrong_member_out_of_the_unions`
(library: marked a guess, and scored Poor, with the shifted member; with the exclusion switched
off the pass ends 0.41 mm off and the test fails) and
`alignment::tests::a_poor_member_is_left_out_of_the_other_passes_unions_in_align_all` (the app's
`refit_weak_passes`; the wrong member is itself re-fitted back to the truth and flagged).

**R4.** Partly confirmed. `real_data_trim` now asserts what was only printed: S1 <-> S3 against
the markers must not be worse after the re-fit than before (measured 0.342 deg / 1.736 mm ->
0.147 deg / 0.756 mm), S3's pose must not move under the joint refinement and the re-fit
(measured 0.000 deg / 0.000 mm), and S3 before the re-fit is checked against its verified
transform. `MAX_TRUTH_MM = 5.0` stays: S1 is 1.109 deg / 4.504 mm from the verified transform,
which is itself 0.28 deg / 1.22 mm off the marker fit, and the two references cannot be
separated further with this data; the module comment says so.

**R8.** Confirmed: a worker waiting on the nested join (`refine_global`, `evaluate` are parallel
inside) steals further outer items, so a bounded pool does not bound the live unions. Fixed
the honest way: up to four free passes are re-fitted in parallel (at most four unions), more
are re-fitted one after the other (each re-fit is parallel inside, one union at a time), and no
pool is built per call. Test `many_free_passes_are_re_fitted_serially_with_the_same_answer`.

**N1.** Confirmed: the harness set the flag on `slid()` alone, ran one round, and scored the
exclusion on a bare 1.5 mm grid. Now the harness and the app both call `refit_weak_placements`
(both conditions, two rounds, the exclusion scored with views and support). Real scans, before
(`6e1ef7a`) -> after: the four `real_data` tests give the same marker numbers (S1 -> S3 0.272
deg / 0.632 mm in three orders and 0.219 / 0.811 in the fourth, S2 -> S3 0.194 / 0.360 and
0.066 / 0.139), `real_data_trim` S1 <-> S3 0.147 deg / 0.756 mm, S3 0.865 deg / 2.511 mm: **no
number changed**, so the harness now exercises the app's rule at no cost to the result.

**N2.** Confirmed. `refined_verdict` read the quality of the re-measurement (no `weak`), so the
Refine All preview showed a weakly held pass Good although Accept stores it Fair, and
`guesses_status` only looked at the doubt, so accepting Align All or Refine All said "Next:
Merge" over a weak placement. Fixed: the preview carries the pass's stored flag, and the status
names such passes ("Pass 2 is held only weakly by the overlap · check it before Merge",
Warning). Test `a_weakly_held_placement_is_neither_good_in_the_refine_preview_nor_a_success_after_accept`
fails on the old code.
