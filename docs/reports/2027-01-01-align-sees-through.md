# Can the scanner's free space rule out a wrong placement?

Base `ab039431` on `agent/align-judge`. See [the missing ends](2026-12-31-align-missing-end.md).

**Stop after measurement.** The views expose many folds, but several half turns
leave no repeated free-space conflict at all. The distributions meet at zero. There
is no positive separation threshold for these cases. No change to Align, Align All,
the app or the default for moved turns. The 240 fresh cases are still unused.

## Checklist

- [x] Record the rules before measurement.
- [x] Give the original scenes views and measure the truth and rivals on 9 + 12 + 60 cases.
- [x] Decide whether the evidence separates right from wrong before building the judgement.
- [x] Record the outcome of each rule, remaining work and checks for real recordings.
- [x] Check the alignment tests and workspace, update issue 2.10.

## Rules, fixed in advance

1. The nine and the twelve cases of the report, with views: the right placement (2 degrees, 1 mm) first in at least 7 of 9 and 10 of 12. None wrong and Good.
2. 240 new cases, seeds never used before, run **once**, at the very end, after the last change: wrong and Good at most 2 (say how many the base has on the same cases); no placement that is right on the base becomes wrong; right and Good at least as many as on the base.
3. Without views, every result equals the base to the bit: the synthetic catalogue (`examples/align_all_scenes.rs`, `align_consistency.rs`), the 480-case sweep, and all ignored `real_data*` tests with `tools/testdata/fetch.sh revo-scraper-v1` and `revo-shell-v1` (`testdata/README.md`; the scraper tests read `SCANCRAFT_SCRAPER_DATA`, the others `SCANCRAFT_ALIGN_DATA`; with a wrong variable they skip and still show "passed" in 0.00 s).
4. The hard cases above: no right placement is contradicted.
5. Time with views: an ordinary pair (Good at once) at most 5 % longer, a doubtful pair at most 1.5 times. Two runs give the same bits.
6. One test through the app with the simulator: a part scanned, turned over, scanned again, saved, reopened, Align All: right, with the views in use.

No limit moves until a case gets through. If a rule is not met, name it, and leave the code so that nothing gets worse than on the base.

## Measurement

Run from the repository root with a release build. Redirect stdout outside the repository.
The first command includes `work` 0–59 as controls. The second repeats just the nine and
the twelve with a finer rendering of the same shapes.

```sh
export CARGO_INCREMENTAL=0 MOVED_TURNS=1
cargo run --release -j4 -p scancraft-align --example align_honest -- through
cargo run --release -j4 -p scancraft-align --example align_honest -- through-dense
```

- **Inputs.** The original sweep uses `PassCloud.views` (point samples) in some cases and
  clears them in others. Keep that choice, the cloud, the RNG sequence and the cameras.
  Separately, render the full surface seen at capture time, before cutting the cloud.
  A cropped end still blocks a ray. Moving a pass also moves its cameras. The second
  scan of a turned part uses both its new physical placement and its own pass frame.
- **Depth.** The scenes supply oriented samples. Intersect rays with tangent discs and keep
  the nearest front-facing hit, with the scene's depth noise and a separate random stream.
  Use the simulator's 640 × 512 calibration (focal length 742.278 px), 0.01 mm depth units
  and `FreeSpaceView::from_depth` with 4 × 4 blocks. The view then takes the nearest
  measurement over 3 × 3 blocks and rejects incomplete neighbourhoods. In `part_only`,
  unmeasured background stays unknown (any original table fragment remains). In `table`,
  give the test the benefit of a measured support plane behind the object out to 400 mm
  sensor depth, even when Clean removed the table. The plane is below the bosses after
  turning over. These bracket two scanning conditions. Neither creates a ray through a cut.
- **Rendering control.** The first render uses 4 samples/mm² and radius 0.9 mm. Discs can
  extend over the rim of a hole. Repeat with 64 samples/mm² on the part and 0.225 mm
  radius, keeping the expected number of samples in a disc constant. This only changes
  depth rendering. It also changes the assignment of pixel noise, since different pixels
  are occupied. The images approximate an ideal depth camera, without stereo matching errors.
- **Readout.** One JSON line for the exact `truth`, the winning `best` pair pose and every
  retained `candidate` from both lists of `align_robust`, including Poor, repeated poses
  and the winner. For triples, `graph` is the placed pose after Align All and refinement.
  Use the named moving pass of each of the nine and both moving passes of control triples,
  each versus pass 0. Pair search uses moved turns for diagnosis. Set the environment
  variable above for the same graph search. No new evidence enters any decision.
- **Share.** Each field has two entries, moving points into reference views and vice versa.
  For each direction divide by all source points, counting each at most once.
  `once` requires at least one camera to see through the point, `twice` requires two
  distinct cameras in that pass. Arrays follow `margins_mm` (0, 0.5, 1, 2.5).
  The tables use the larger directional percentage, so a one-sided conflict survives.
  Zero means no such evidence in either direction. A single point can register here.
  This is deliberately more permissive than a veto requiring a patch of surface.
- **Drift control.** At the truth, repeat the table test with the stored camera poses
  drifting linearly from −0.5° to +0.5° about table Y through the part origin, and
  −1 to +1 mm along Z, leaving the points fixed. This tests one relative pose error,
  not every drift or a new fusion of the frames.

## The nine

The exact placement and all 24 right candidate rows give **0%** with two cameras at
every margin. Of 132 wrong rows, **34, 38, 39 and 41** also give zero at 0, 0.5, 1
and 2.5 mm respectively. Candidate rows include repeat fits of the same placement.
They are not independent trials.

Before and after are the shipped decision at the default settings. The remaining
columns describe the diagnostic run with moved turns on, before any use of the views.
The winner is the Align All pose for triples and the pair result otherwise.
All numbers in the five measurement columns are percentages of points at that winner.

- **One**, **two** count at least one and two cameras respectively with 0.5 mm margin.
  **1 mm** uses two cameras with a larger margin. **Part** and **Dense** repeat
  **two** without filling the table background and with the finer renderer respectively.
- **Silent** counts wrong pair candidates with zero in **two** among those scoring at
  least as high as the best right candidate. With no right candidate count all wrong
  ones. A dash means no wrong candidate scores that high. The judge also has special
  wall and graph rules, so score alone does not determine the winner.

| Case | Before | After | Moved turns | One | Two | 1 mm | Part | Dense | Silent |
|---|---|---|---|---:|---:|---:|---:|---:|---:|
| work 261 | wrong Good | wrong Good | wrong | 0.205 | 0.068 | 0.060 | 0.060 | 0.205 | 0/8 |
| work 341 | wrong Good | wrong Good | wrong | 0 | 0 | 0 | 0 | 0 | 6/6 |
| work 362 | wrong Good | wrong Good | wrong | 0.473 | 0.255 | 0.194 | 0.206 | 0.461 | 0/9 |
| work 381 | wrong Good | wrong Good | wrong | 0 | 0 | 0 | 0 | 0 | 6/16 |
| work 461 | wrong Good | wrong Good | wrong | 0 | 0 | 0 | 0 | 0.010 | 6/6 |
| work 470 pass 2 | wrong Good | wrong Good | right | 0 | 0 | 0 | 0 | 0 | – |
| held 332 | wrong Good | wrong Good | wrong | 0.009 | 0 | 0 | 0 | 0.006 | 6/6 |
| held 360 | wrong Good | wrong Good | wrong | 0 | 0 | 0 | 0 | 0 | 6/16 |
| held 393 | wrong Good | wrong Good | wrong | 2.639 | 1.763 | 1.505 | 0 | 1.801 | – |

**Why stop here.** In work 341 the wrong half turn is 42.87 mm out and scores
0.669 against 0.332 for the best right placement. Even a single camera finds no
conflict at 0.5 mm in either rendering. In the first render, work 381, work 461
and held 360 also give zero with one camera. Held 360 has no right candidate.
At two cameras even removing the entire depth margin leaves the same five wrong
winners at zero as at 0.5 mm. Only work 261, work 362 and held 393 have repeated
evidence against the wrong winner. Work 470 is already right with moved turns.
Even crediting a correct replacement in each of those three would explain only
four of the required seven with this direct test.

The finer render reduces the wrong zero count from 38 to 24 at 0.5 mm.
Work 341, work 381 and held 360 still have zero at the winner. Work 461 and
held 332 each gain **one point** in one direction, none in the other. Counting
one point would violate the requirement to tolerate flying pixels. And at zero
margin a right pose with drift reaches 0.097% in the dense render. The scanner
needs to measure something behind an opening for the opening to help. A small hole
seen obliquely may leave no full 3 × 3 block neighbourhood clear of the rim.

## The twelve

Same columns. “Ask” means wrong and ambiguous. All 22 right candidate rows and
the twelve exact placements have 0% repeated conflict at all four margins. Of 405
wrong rows, 9, 14, 16 and 36 respectively have zero repeated conflict.

| Case | Before | After | Moved turns | One | Two | 1 mm | Part | Dense | Silent |
|---|---|---|---|---:|---:|---:|---:|---:|---:|
| round-end | ask | ask | wrong | 2.568 | 1.206 | 0.817 | 1.148 | 1.440 | 0/13 |
| notch-and-hole | ask | ask | wrong | 6.831 | 5.688 | 5.111 | 3.590 | 6.311 | 2/15 |
| taper | wrong Good | wrong Good | wrong | 0.472 | 0.009 | 0 | 0.009 | 0.009 | 4/6 |
| tongue | ask | ask | wrong | 3.750 | 3.070 | 1.282 | 2.895 | 3.109 | 0/5 |
| fork | ask | ask | wrong | 4.632 | 3.048 | 2.273 | 3.048 | 3.427 | 0/10 |
| side-lug | ask | ask | wrong | 10.034 | 9.196 | 8.394 | 4.689 | 9.317 | 0/14 |
| chamfer | wrong Good | wrong Good | wrong | 1.547 | 0.606 | 0.155 | 0.554 | 0.632 | 0/6 |
| two-holes | ask | ask | wrong | 4.298 | 3.985 | 3.508 | 3.967 | 4.187 | 2/11 |
| one-hole | ask | ask | wrong | 2.796 | 2.308 | 1.174 | 2.137 | 2.400 | 0/8 |
| off-centre-hole | ask | ask | wrong | 1.518 | 0.747 | 0.355 | 0.734 | 0.992 | 1/16 |
| two-radii | ask | ask | wrong | 2.640 | 1.094 | 0.749 | 1.011 | 1.261 | 0/6 |
| corner-notch | wrong Good | wrong Good | wrong | 2.863 | 2.271 | 1.108 | 2.139 | 2.380 | 0/8 |

The folds often stand out. But after removing even every candidate with **one**
repeated conflict at 0.5 mm, four cases still have a higher scoring wrong fit with
zero conflicts in **both** renders. On notch-and-hole this is a small slide
(0.16°, 1.37 mm). On taper, two-holes and off-centre-hole these are half turns
(18.17, 58.33 and 50.71 mm out). For example, two-holes has a visible 3.985%
conflict at the winner, then a different half turn scoring 0.244 against 0.183 for
the best right placement. A test of only the first winner would miss this failure.
The other eight cases have evidence against every wrong candidate scoring at least
as high as the best right one. This is diagnostic information, not a rescore.

## Sixty controls

`work` 0–59 give 80 moving passes (20 triples). At 0.5 mm, all 80 exact poses,
all 460 right candidates and **437 of 1,836 wrong candidates** have zero repeated
conflict. The wrong range extends to 87.687%. Even at zero margin 358 wrong
candidates are silent. With 1 and 2.5 mm margins the counts are 466 and 542.
At 0.5 mm, 10 of 23 wrong winners have zero repeated conflict.

Each entry gives **before and after** (identical) / **diagnostic winner** and
its two-camera percentage at 0.5 mm. R and W mean right and wrong using 2° and
1 mm throughout, + marks a shipped Good and – means unplaced. For triples the
entries are pass 1 then pass 2, using graph placements. Both runs have 56 right,
23 wrong and one unplaced. The moved-turn switch alone loses work 3 and gains
work 37. The switch remains off.

| Work | Before = after / measured | Work | Before = after / measured |
|---:|---|---:|---|
| 0 | W / W 0.454 | 30 | R / R 0 |
| 1 | W / W 0.495 | 31 | W / W 0 |
| 2 | R / R 0 | 32 | R / R 0 |
| 3 | R / W 12.123 | 33 | W / W 13.033 |
| 4 | R / R 0 | 34 | R+ / R 0 |
| 5 | W / W 0.158 | 35 | R / R 0 |
| 6 | W / W 0 | 36 | W / W 9.744 |
| 7 | W / W 1.363 | 37 | W / R 0 |
| 8 | R / R 0 | 38 | R / R 0 |
| 9 | R / R 0 | 39 | R / R 0 |
| 10 | R+ / R 0 | 40 | W / W 0 |
| 11 | R / R 0 | 41 | W / W 0 |
| 12 | R / R 0 | 42 | W / W 0.011 |
| 13 | W / W 0 | 43 | W / W 40.064 |
| 14 | R+ / R 0 | 44 | R / R 0 |
| 15 | R+ / R 0 | 45 | W / W 0 |
| 16 | W / W 0 | 46 | W / W 0 |
| 17 | W / W 13.663 | 47 | R+ / R 0 |
| 18 | R / R 0 | 48 | R / R 0 |
| 19 | R / R 0 | 49 | R / R 0 |
| 20 | R / R 0, R / R 0 | 50 | R / R 0, R / R 0 |
| 21 | R / R 0, R / R 0 | 51 | R / R 0, R / R 0 |
| 22 | R / R 0, R / R 0 | 52 | R / R 0, R / R 0 |
| 23 | R / R 0, R / R 0 | 53 | W / W 2.983, W / W 0 |
| 24 | R / R 0, R / R 0 | 54 | R+ / R 0, R+ / R 0 |
| 25 | R+ / R 0, R+ / R 0 | 55 | R+ / R 0, R+ / R 0 |
| 26 | R / R 0, W / W 0 | 56 | W / W 0.311, W / W 0.317 |
| 27 | R / R 0, R+ / R 0 | 57 | R+ / R 0, R+ / R 0 |
| 28 | R / R 0, R / R 0 | 58 | R / R 0, R / R 0 |
| 29 | R / R 0, – / – | 59 | R / R 0, R / R 0 |

## What the overlap means

Across the 81 scenes, the diagnostic prints 101 truths, 101 pair winners, 42 graph
placements and **2,879 candidate rows**. With the table at 0.5 mm, 0 of 506 right
candidates show a repeated conflict. **489 of 2,373 wrong candidates also show
none.** Without the added table this rises to 623. The table helps on held 393
but cannot distinguish the two placements in work 341.

Even accepting a single camera leaves 353 wrong candidates at zero, and this
is fragile to pose drift. At 0.5 mm a drifted true pose reaches 2.155% with one
camera. Two cameras reduce that to zero across all 101 truths for the drift tested.
At zero margin, drift alone gives up to 0.024% repeated conflict in the first
render and 0.134% in the denser check on the 21 difficult cases. None of these
margins separates the populations. No threshold was chosen.

## What to measure on real recordings

- For independently verified right and half-turned placements, count measured rays
  behind each distinguishing hole or boss. Record camera baselines, repeated votes
  and connected area, including which votes rely on the table.
- Measure apparent free-space conflict at a known right placement near silhouettes
  and on 2 mm walls. Compare the first and last views and each capture of a continued
  pass. Check how those numbers change after retracking and applying the pass transform.
- Repeat on the same part with a dark background, a measured platter, and a stand
  removed in Clean. Keep the saved views fixed when testing cuts.

The unresolved question is what other measurement can identify the part's ends
when the scanner had no clear line of sight behind a distinguishing feature.

## Fixed rules and checks

The measurement stop applies. “Not met” includes any rule that was never exercised.
No production setting changed.

1. **Not met.** Unchanged default results are 0/9 and 0/12 right, with 9 and 3
   wrong Good. The moved-turn diagnostic gives 1/9 and 0/12 before any proposed
   veto. No new ranking was built.
2. **Not met, reserved.** The 240-case final comparison, including the base
   count, was intentionally left for a viable judge. No new seeds used.
3. **Not met as a full verification.** The library and app have no diff against
   `ab039431`. On the nine and twelve, default output equals the base executable
   on every emitted field except elapsed seconds, including the twelve pose bit
   strings. The full 480, catalogue and ignored real-data comparisons were not
   run after the measurement stop. The controls above are separate from that sweep.
4. **Not met as a full verification.** The drift, cut, missing-background,
   pass-frame and table controls are described above. No production veto exists.
   No dedicated checks of a 2 mm sheet, specular dropout, stickers, hands, continued
   captures or retracked passes.
5. **Not met as a timing and determinism test.** No with-views production route
   to benchmark. The base tool reported 15.79 s summed over the nine rows (half
   the graph time per moving pass for triples), 26.50 s over the twelve. The
   offline diagnostic took about 20 min 50 s for 81 cases and 4 min 50 s for
   the dense 21, including rendering and every candidate, under concurrent load.
   These times cannot establish a production overhead. All 628 rows of the 21
   cases agree between the two render runs on placement errors, scores and
   candidate verdicts. This does not test bit identity of a new judge.
6. **Not met.** No app wiring or simulator save/reopen test after the stop.

## Verification

With `CARGO_INCREMENTAL=0` and an external target directory on Linux, all four exit successfully.

- `cargo test --release -j4 -p scancraft-align --example align_honest depth::tests`
  passed both tests. They check that the cropped floor still blocks the table in both
  frames, that missing background stays unknown, and that dense rendering preserves the clouds.
- `cargo test --release -j4 -p scancraft-align` passed 232 tests with 31 ignored.
- `cargo check --release -j4 --workspace --exclude scancraft-splat --tests --examples`
  passed with warnings in the unchanged Revopoint driver and segmentation crate.
- `cargo clippy --release -j4 -p scancraft-align --example align_honest` reported
  existing library warnings and none in the changed example.
