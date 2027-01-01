# Can the scanner's free space rule out a wrong placement?

Base `ab039431` on `agent/align-judge`. See [the missing ends](2026-12-31-align-missing-end.md).

## Checklist

- [x] Record the rules before measurement.
- [ ] Give the original scenes views and measure the truth and rivals on 9 + 12 + 60 cases.
- [ ] Decide whether the evidence separates right from wrong before building the judgement.
- [ ] Record the outcome of each rule, remaining work and checks for real recordings.
- [ ] Check the alignment tests and workspace, update issue 2.10.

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
