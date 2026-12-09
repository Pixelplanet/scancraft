# 2026-12-08: Cross Lines + Marker over USB gave scattered points — cause and fix

User report: a Cross Lines + Marker scan over USB of the scraper part tracked the markers but
placed the laser points incoherently. Revo Scan 6 had scanned the same setup that day and serves
as the reference. All data stays outside the repo (`scancraft-eval\eval\2026-12-08-scraper`;
private 4.8 GB recording).

## 1. Measured before the fix

- The replay reproduces the live run exactly (821 frames, 15 588 fused points, 0.000 mm).
- Markers and poses are right:
  - the saved map matches Revo's `marker_framework.mkf` with 51 matches at 0.23 mm RMS;
  - per-frame marker pair distances differ from Revo's by a median |error| of 0.09 mm, with no
    scale error.
- The laser points are wrong. Placed with the tracked pose in Revo's frame, only 18 % of the
  345 k line points lie within 10 mm of Revo's fused cloud, at a median of 2.71 mm
  (`examples/laser_vs_revo.rs`).

## 2. Cause

Each frame shows one line family of the cross pattern ("/" or "\"): about 30 parallel lines, about
15 of them in the working range. Each left chain can pair with about 8 right chains. The right
pairing is the one whose triangulated points lie on one of the projector's light planes, so
pairing needs the full plane set.

1. **Collapsed plane cache.** `laser_planes_cross_<rig>.json`, calibrated over USB on 2026-12-04,
   held 5 planes that are really 2 (offsets 42.7 / 44.8 / 45.7 mm and 50.1 / 50.3 mm, normals
   within about 4°). With them the planes chose the pairing that matches the marker depth in only
   17 % of the cases (`examples/laser_vs_markers.rs`). `process()` accepted any set of 4..=30
   planes.
2. **Ill-conditioned calibration.** A plane hypothesis came from one curved stretch of one chain.
   That stretch is close to a line, so many planes fit it.
3. **A degenerate plane family was not rejected.** Every pairing also lies on the plane through
   the right camera centre (b, 0, 0) and its own right line, so those planes always fit well.
4. **Caps.** At most 15 planes per family were accepted, although the projector has about 30
   lines. Over USB a frame has about 900 pairing candidates, which is more than the 300 that let
   online calibration run, so a handheld USB pass never calibrated (0 points).

The real planes form a **fan per family**. The fan axis passes about 6 mm from the middle of the
118.6 mm baseline, the offsets are about 44.5 mm, and nz runs from −0.21 to +0.21 in steps of
about 0.03.

## 3. Fix (`crates/scancraft-laser`, `scancraft-pipeline`, app)

- **Calibration from verified pairings** (`LaserPlaneSet::calibrate_pairs`). The planes come from
  two stretches of the same family in different frames, which is well conditioned. Pairings are
  verified without any pose: where a line crosses a detected marker, the right pairing gives the
  marker's depth (within 1 mm). The marker tracker hands its detections to the depth source
  (`PoseEstimator::marker_hints`, `DepthSource::observe_markers`).
- **Plane rules** (`CalibrationParams::degenerate`). A plane is rejected if it passes through
  either camera centre, or if it passes more than 30 mm from the middle of the baseline (the
  projector is there).
- **Fan pruning** (`prune_to_fans`). The planes of a family must share one axis within 1.5 mm and
  1.5°. Strays are removed, and duplicates are merged below 0.4 × the line pitch.
- **Plausibility of a stored set** (`plausible_cross`). Each family needs at least 6 planes, and
  pruning must keep at least 90 % of them. A collapsed cached set like the one above is rejected
  and replaced by a new calibration. The cache file is overwritten only after the refined set
  (from 400 verified pairings per family) exists. A file named in `SCANCRAFT_LASER_PLANES` is
  never overwritten.
- **Runtime check.** If fewer than 50 % of 150 marker crossings match the chosen pairing, the
  planes are dropped and calibration starts again. The verified pairings are kept.
- **Limits.** Up to 40 planes per family, at least 6. The old online path also prunes.
- **UI.** While the planes are calibrating, the pill reads "Calibrating the laser lines · sweep
  slowly over the markers" (marker passes) and the status bar says the same.
- **Diagnostics**, all in `apps/scancraft/examples`: `laser_vs_revo` (optional planes file or
  `online`), `laser_vs_markers`, `laser_marker_planes`, `laser_truth_planes`, `laser_frame_dump`,
  `laser_frame_stats`, and `marker_vs_revo`.

## 4. Result on the scraper recording

| Planes | Line points | Within 10 mm of Revo | Median distance | Within 0.5 mm | First frame with points |
|---|---|---|---|---|---|
| Cached set (5 planes), before | 345 k | 18 % | 2.71 mm | — | — |
| Online marker calibration (new default) | 1.34 M | 58 % | 0.21 mm | 71 % | 529 |
| Starting from the bad cached set (rejected, recalibrated) | 560 k | 40 % | 0.27 mm | 59 % | 4 |

The points more than 10 mm from Revo's cloud are very probably turntable and desk areas that Revo
cropped from its result. In the last row the first frames still use the old set, so their points
stay in the model. That only matters when replaying recordings made before this fix: today a
collapsed cache is rejected at start.

Tests: the laser crate has 12 new or changed tests (a synthetic fan, degenerate planes, pruning
with doubled lines and with gaps, and the collapsed USB set). The app, pipeline, slam and markers
tests pass, and the USB replay test is unchanged (cross/single 0.00007 mm).

## 5. Open

- A live check on the scanner with a build of this branch.
- Single Line was not affected (one plane), and Wi-Fi uses the same code. The ~20 % geometry share
  on Wi-Fi (scan-modes.md) may have the same cause. Not measured.
- Cross Lines + Color has no markers, so it still uses the old online path (now with pruning).
