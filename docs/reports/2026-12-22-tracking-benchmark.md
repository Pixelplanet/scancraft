# Tracking benchmark: every tracking mode against the exact truth

2026-12-22 · branch `agent/j-20261222-090110-7319` · base `7255748` (release 0.4.0 with the tracking review
fixes and colour + geometry stage 1, off by default) · simulator only, no scanner

One command runs every tracking mode on simulated passes with sensor noise and scores each pass against
the exact truth (`tools/eval/track.sh`). A second one compares two runs and says better or worse
(`tools/eval/track_compare.py`). How to use them and what each number means: `tools/eval/TRACKING.md`.

"0.4.0" below is the base commit above. Only new files were added; no tracking code was changed.

## 1. What 0.4.0 does

All statements hold for three noise seeds unless one is named (tables in section 2).

- **Marker and Global Marker are solid.** In the 14 noisy cases (all but the two-line stand-in) at least
  98 % of the points are fused at the right place, in 12 of them on every seed all of them. Median errors
  0.03-0.7° and 0.2-2.6 mm. No frame is lost except the expected one per 16° step.
- **A stored marker map is clearly better than a growing one:** median 0.05° / 0.3 mm against 0.3° / 1.4 mm on
  the same turntable frames, and no false marker in the map.
- **Feature and Color do not cope with missing frames.** The frame after a gap, sometimes after a single
  missing one, is accepted at a wrong pose and fused, or the pass is lost and not found again. On the turntable
  most of these passes end lost, or with 10-90 % of the points in the wrong place, and which ones survive depends
  on where the gaps fall. Without noise and gaps `table-normal`, `table-fast` and `held` have no bad frame.
- **Four motions go wrong even without noise and gaps:** turning in small steps, a knock, a covered scanner, and a
  vase without flutes (section 2.2).
- **After the scanner was covered, Feature locks on to the opposite side of the object** (180° off, every seed,
  also without noise) and goes on fusing: 56-59 % of the points are in the wrong place.
- **Looking for a lost pose on the turntable is slow:** 2 to 5 s per frame on average, up to 17 s, against 0.1 to
  0.2 s while tracking (4 cores, 4 cases at once).
- **Global Marker on a map that is not in the first frame's coordinates loses most of the object.**
  `global-true-table-normal` tracks to 0.33° but keeps only 22 % of the surface (next section).
- **The colour + geometry fit helps where it acts:** a Color pass that lagged 77° behind the turntable after
  120° ends 46° behind with its first stage and 8° with the joint fit (section 3).

### The map coordinates problem in one experiment

`global-true-table-normal` and `global-captured-table-normal` see the same frames. The first uses the exact
sticker positions in the turntable's coordinates, the second a captured map, whose coordinates are those of
the capture's first frame. Poses are equally good, but the first keeps 22.4 % of the surface and the second
100 %. In a temporary copy the exact map was written in the first frame's coordinates: coverage 100 %, same
pose errors. So the map's coordinates alone decide.

Likely cause (read in the code, not proven by a change): the turntable filter anchors its volume "with the
pose predicted for the frame that found it. A fresh tracker stands at identity here"
(`crates/scancraft-pipeline/src/turntable.rs`, where `object_region` is set). With a stored map the first
marker pose is not near identity, so the volume ends up beside the object. This concerns every pass on a
stored map that starts from somewhere else than the capture did, and probably **every map imported from Revo Scan**.
The frames fused are right; most points are just thrown away.

## 2. Baseline of 0.4.0

Values of noise seeds 1 / 2 / 3; one value where they agree. "Bad" is a tracked frame more than 1° or 5 mm off,
"wrong-pose" the share of the stored points that came from such frames. Full table of seed 1: section 11.

| Case | Worst ° | Worst mm | Bad frames | Lost | Wrong-pose % | Coverage % |
| --- | --- | --- | --- | --- | --- | --- |
| `feature-hand-slow` | 2.06 / 0.40 / 1.83 | 8.0 / 1.6 / 7.2 | 1 / 0 / 1 | 0 | 0.6 / 0.0 / 0.6 | 98 |
| `feature-hand-normal` | 3.77 / 3.64 / 1.69 | 16.7 / 16.3 / 7.6 | 5 / 3 / 4 | 0 | 1.9 / 1.1 / 1.5 | 99 |
| `feature-hand-fast` | 5.98 / 11.73 / 177.83 | 26.9 / 51.8 / 519.3 | 2 / 50 / 80 | 0 / 0 / 29 | 1.5 / 38.7 / 77.1 | 99 / 94 / 78 |
| `feature-table-slow` | 4.27 / 0.43 / 0.45 | 20.7 / 2.3 / 2.4 | 11 / 0 / 0 | 0 | 3.6 / 0.0 / 0.0 | 99 / 100 / 100 |
| `feature-table-normal` | 0.24 / 1.71 / 18.35 | 1.3 / 9.0 / 88.8 | 0 / 3 / 12 | 142 / 0 / 135 | 0.0 / 0.7 / 15.7 | 58 / 100 / 61 |
| `feature-table-fast` | 22.43 / 0.33 / 1.10 | 109.1 / 1.8 / 4.8 | 8 / 0 / 1 | 76 / 37 / 4 | 30.7 / 0.0 / 1.0 | 61 / 96 / 100 |
| `feature-held` | 17.19 / 20.21 / 7.40 | 82.9 / 97.6 / 41.9 | 21 / 16 / 103 | 125 / 132 / 0 | 36.1 / 30.2 / 55.1 | 65 / 63 / 87 |
| `feature-held-fast` | 35.56 / 0.43 / 2.01 | 181.8 / 2.5 / 11.0 | 33 / 0 / 88 | 126 / 159 / 0 | 53.8 / 0.0 / 49.9 | 68 / 60 / 99 |
| `feature-step` | 21.29 / 17.95 / 20.88 | 103.1 / 87.0 / 101.5 | 76 / 81 / 73 | 20 / 14 / 34 | 38.3 / 41.5 / 39.0 | 88 / 90 / 87 |
| `feature-uneven` | 0.24 / 4.39 / 1.98 | 1.3 / 21.8 / 10.2 | 0 / 8 / 12 | 170 / 159 / 0 | 0.0 / 19.8 / 5.7 | 55 / 59 / 100 |
| `feature-knock` | 177.94 / 11.76 / 123.91 | 519.1 / 52.4 / 458.2 | 27 / 125 / 101 | 105 / 7 / 35 | 19.7 / 52.0 / 47.3 | 95 / 95 / 73 |
| `feature-covered` | 179.71 / 179.66 / 179.99 | 519.4 / 519.4 / 519.3 | 126 / 129 / 123 | 1 | 56.0 / 59.2 / 56.5 | 88 / 87 / 89 |
| `marker-hand-normal` | 0.64 / 0.90 / 0.82 | 3.9 / 5.5 / 4.7 | 0 / 4 / 0 | 0 | 0.0 / 1.6 / 0.0 | 99 |
| `marker-hand-fast` | 0.60 / 0.63 / 0.62 | 3.4 / 3.5 / 2.9 | 0 | 0 | 0.0 | 99 |
| `marker-table-normal` | 0.61 / 0.60 / 0.58 | 3.6 / 3.4 / 3.5 | 0 | 0 | 0.0 | 100 |
| `marker-table-fast` | 0.29 / 7.10 / 0.27 | 1.5 / 37.5 / 1.6 | 0 / 1 / 0 | 0 | 0.0 | 100 |
| `marker-held-13` | 0.29 / 0.56 / 1.02 | 1.6 / 3.7 / 5.8 | 0 / 0 / 1 | 0 | 0.0 / 0.0 / 0.6 | 100 |
| `marker-table-26` | 0.61 / 0.63 / 0.45 | 3.6 / 3.8 / 2.6 | 0 | 0 | 0.0 | 100 |
| `marker-step-16` | 0.29 / 0.29 / 0.28 | 1.8 / 1.7 / 1.8 | 0 | 23 | 0.0 | 100 |
| `marker-usb-table-normal` | 0.74 / 0.75 / 0.71 | 4.5 / 4.6 / 4.4 | 0 | 0 | 0.0 | 100 |
| `marker-auto-table-26` | 0.38 / 0.38 / 0.34 | 2.4 / 2.3 / 1.7 | 0 | 0 | 0.0 | 100 |
| `global-build-table-normal` | 0.61 / 0.60 / 0.58 | 3.6 / 3.4 / 3.5 | 0 | 0 | 0.0 | 100 |
| `global-true-table-normal` | 0.33 / 0.32 / 0.31 | 1.9 / 1.8 / 1.8 | 0 | 0 | 0.0 | 22 / 23 / 22 |
| `global-captured-table-normal` | 0.36 / 0.35 / 0.32 | 2.1 / 2.0 / 1.8 | 0 | 0 | 0.0 | 100 |
| `global-captured-held` | 0.35 / 0.37 / 0.34 | 2.0 / 2.1 / 1.9 | 0 | 0 | 0.0 | 100 |
| `global-captured-hand-normal` | 0.52 / 0.53 / 0.53 | 2.0 | 0 | 0 | 0.0 | 99 |
| `color-hand-normal` | 0.42 / 0.51 / 0.39 | 1.9 / 2.4 / 1.8 | 0 | 0 | 0.0 | 99 |
| `color-table-normal` | 0.36 / 1.55 / 19.90 | 1.9 / 8.1 / 96.2 | 0 / 3 / 13 | 142 / 0 / 134 | 0.0 / 0.7 / 13.8 | 58 / 100 / 61 |
| `color-table-fast` | 19.18 / 0.66 / 1.19 | 93.4 / 3.6 / 4.7 | 8 / 0 / 1 | 77 / 37 / 4 | 35.6 / 0.0 / 1.0 | 61 / 96 / 100 |
| `color-held` | 17.00 / 20.06 / 8.29 | 81.9 / 96.9 / 45.6 | 21 / 17 / 144 | 125 / 131 / 0 | 36.1 / 31.7 / 80.3 | 65 / 63 / 77 |
| `color-step` | 21.73 / 15.99 / 20.73 | 105.7 / 78.0 / 100.8 | 80 / 72 / 72 | 15 / 19 / 34 | 38.5 / 36.7 / 37.4 | 89 / 91 / 87 |
| `color-uneven` | 0.18 / 3.40 / 1.85 | 1.2 / 16.7 / 9.3 | 0 / 6 / 19 | 170 / 159 / 0 | 0.0 / 19.0 / 11.6 | 55 / 59 / 100 |
| `color-vase` | 19.38 / 97.99 / 35.25 | 95.5 / 432.8 / 175.7 | 164 / 56 / 172 | 8 / 72 / 0 | 93.5 / 24.3 / 93.2 | 90 / 69 / 98 |
| `color-table-26` | 20.26 / 22.02 / 20.70 | 98.2 / 106.7 / 100.5 | 13 | 133 / 138 / 137 | 19.7 / 12.4 / 12.7 | 61 / 60 / 60 |
| `standin-hand-normal` | 3.72 / 3.22 / 30.72 | 11.8 / 12.6 / 134.3 | 3 / 7 / 21 | 0 / 11 / 1 | 1.3 / 3.0 / 8.9 | 40 / 36 / 35 |

### 2.1 The five worst cases

| Case | What happens | Why |
| --- | --- | --- |
| `feature-covered` | 180° off on every seed, 56-59 % of the points wrong | After 30 covered frames and 45° of movement the search accepts the opposite side: canister and block stand on opposite sides of a round vase, so both views look alike |
| `color-vase` | 24-94 % wrong, 19-98° off | The shape gives no hold on the turn, and the colour features alone let it slip; same without noise (94 % wrong, 7°) |
| `color-held` (and `feature-held`) | 30-80 % wrong, 7-20° off, two of three seeds lost for good | A frame after a gap is accepted at a wrong pose. Without noise and gaps `feature-held` has no bad frame |
| `feature-knock` | 20-52 % wrong; 178°, 12° or 124° off by seed | Re-lock at a wrong pose after the 8 knocked frames; also without noise (53 % wrong, 7°) |
| `feature-step` (and `color-step`) | 37-42 % wrong, 16-22° off on every seed | Drift: the first bad frame comes at 42° of turn, long before the gap of five. Without noise the same, but smaller (2.4°, 55 % wrong) |

The reasons are read from the per-frame traces (`--trace`) and the noise-free runs. No fix was tried.

### 2.2 The same motions without noise and gaps (seed does not matter)

| Case | Worst ° / mm | Median ° / mm | Bad | At 270° ° / mm | Drift per turn ° / mm | Tracked % | Lost (longest) | Wrong-pose % | Surface med / p95 mm | >1 mm % | Coverage % | Map true + false |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `feature-table-fast-clean` | 0.36 / 1.8 | 0.20 / 1.0 | 0 | 0.25 / 1.3 | 0.04 / 0.01 | 100.0 | 0 (0) | 0.0 | 0.05 / 0.46 | 0.0 | 100.0 | – |
| `feature-held-clean` | 0.39 / 2.1 | 0.22 / 1.0 | 0 | 0.22 / 1.2 | 0.02 / 0.01 | 100.0 | 0 (0) | 0.0 | 0.04 / 0.43 | 0.0 | 100.0 | – |
| `feature-step-clean` | 2.42 / 13.3 | 0.58 / 2.0 | 95 | – | – | 100.0 | 0 (0) | 55.0 | 0.15 / 1.86 | 11.5 | 95.8 | – |
| `feature-knock-clean` | 7.27 / 31.8 | 4.59 / 21.2 | 133 | 6.97 / 31.7 | 4.59 / 0.57 | 96.9 | 8 (8) | 52.9 | 0.07 / 5.12 | 21.3 | 93.4 | – |
| `feature-covered-clean` | 179.81 / 519.5 | 177.24 / 519.1 | 130 | 177.47 / 519.2 | 179.78 / 0.22 | 99.6 | 1 (1) | 56.9 | 0.06 / 6.69 | 16.8 | 87.0 | – |
| `color-vase-clean` | 7.04 / 35.3 | 5.18 / 29.1 | 170 | 5.39 / 32.0 | – | 92.3 | 15 (15) | 93.9 | 1.72 / 4.59 | 68.8 | 83.8 | – |

### 2.3 Floor of the renderer

Clean frames at their true pose lie this far from the exact shape (median / p99 over all motions): disc
0.015 / 0.035-0.04 mm, canister 0.015 / 0.045 mm, block 0.015 / 0.045 mm, vase 0.05 / 0.2 mm. Surface errors
below that come from the simulator.

## 3. Colour + geometry fit

Measured on the branch `agent/j-20261222-075711-450a` at `0462642` (stage 2, joint fit), with the benchmark's
files copied in unchanged.

**In the normal cases it changes nothing.** The quick set gives exactly the same quality numbers on the base commit,
on the branch with the option off, with `--tune anchor,edge` and with `--tune anchor,edge,joint`. The fit acts only
on Color turntable passes without a turntable plane, and the simulator's plane is always found.

**Where it acts** (three extra cases that tell the pipeline there is no plane; not part of any set). A fair
one, `color-nosupport-close`: camera at 150 mm, a vase without flutes fills the picture, 0.5° per frame, 120° of
turn. Seeds 1 / 2 / 3:

| Color, no turntable plane, close vase | Worst ° | Median ° | Worst mm | Wrong-pose % | Coverage % |
| --- | --- | --- | --- | --- | --- |
| option off | 76.8 / 75.5 / 77.8 | 32 / 34 / 37 | 206 / 203 / 208 | 97 / 97 / 96 | 64 / 65 / 64 |
| `anchor,edge` | 46.1 / 42.7 / 38.4 | 25 / 27 / 26 | 130 / 123 / 109 | 98 / 98 / 98 | 81 / 82 / 84 |
| `anchor,edge,joint` | 8.3 / 7.8 / 9.4 | 5.9 / 5.2 / 6.3 | 24 / 23 / 27 | 96 / 95 / 95 | 96 / 96 / 96 |
| without noise: off | 67.4 | 25.8 | 184 | 97 | 73 |
| without noise: `anchor,edge` | 39.7 | 11.9 | 113 | 95 | 86 |
| without noise: `anchor,edge,joint` | 3.6 | 1.6 | 11 | 64 | 100 |

- The base commit gives the same rows for "off" and `anchor,edge` (it has no joint fit).
- The joint fit follows the turn, but it is **not yet good enough to scan with**: more than 90 % of the points still come
  from frames over 1° or 5 mm off.
- The surface distance does not show the error (0.71-0.73 mm p95 in all noisy rows): a round vase turned by the
  wrong angle still lies on itself. Look at the pose numbers.
- The case uses the camera distance, vase and texture of the stage's own test scenes, so it is not
  independent of what the stage was tuned on. The noise, the speed and the scores are new to it.

The other two extra cases (seed 1) say nothing about the fit. At the usual distance the still table and wall fill
most of the picture and the pass takes the object for still (the error equals the turn):

| Case | worst rotation | worst position | bad frames | lost frames | wrong-pose share | surface p95 | coverage | false map markers |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `color-nosupport-table-normal` | 179.99 deg → 179.99 deg | 573.34 mm → 573.61 mm | 85 → 88 | 94 → 91 | 95.01 % → 93.35 % | 25.977 mm → 25.917 mm | 20.9 % → 20.4 % | – |
| `color-nosupport-vase` | 179.87 deg → 179.87 deg | 573.44 mm → 573.57 mm | 180 | 0 | 57.15 % → 62.51 % | 18.323 mm → 17.859 mm | 30.6 % → 31.4 % | – |

Shown: off → `anchor,edge,joint`; `anchor,edge` gives the same values.

## 4. The deliberately worse settings are noticed

`track.sh --self-check` (12 runs of 2 cases, 9 minutes on 4 cores) passes: `track_compare.py` returns 1 for every
fault because of quality metrics, and replacing the marker tracker with the default setting changes nothing.

| Setting | Case | worst rotation | worst position | bad frames | lost frames | wrong-pose share | surface p95 | coverage | false map markers |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `visibility-off` | `feature-table-fast` | 22.43 deg → 178.79 deg | 109.09 mm → 541.58 mm | 8 → 84 | 76 → 0 | 30.74 % → 81.92 % | 5.964 mm → 28.069 mm | 60.7 % → 39.6 % | – |
| `visibility-off` | `feature-knock` | 177.94 deg → 7.98 deg | 519.11 mm → 36.40 mm | 27 → 105 | 105 → 8 | 19.68 % → 43.06 % | 3.515 mm → 5.220 mm | 95.4 % → 96.2 % | – |
| `coarse-fit` | `feature-table-fast` | 22.43 deg → 3.43 deg | 109.09 mm → 18.40 mm | 8 → 2 | 76 → 96 | 30.74 % → 66.47 % | 5.964 mm → 3.224 mm | 60.7 % → 45.7 % | – |
| `coarse-fit` | `feature-knock` | 177.94 deg → 1.55 deg | 519.11 mm → 6.32 mm | 27 → 4 | 105 → 132 | 19.68 % → 3.30 % | 3.515 mm → 0.836 mm | 95.4 % → 89.0 % | – |

| Setting | Case | worst rotation | worst position | bad frames | lost frames | wrong-pose share | surface p95 | coverage | false map markers |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| control | `marker-table-normal` | 0.61 deg | 3.56 mm | 0 | 0 | 0.00 % | 0.597 mm | 100.0 % | 1 |
| control | `global-build-table-normal` | 0.61 deg | 3.56 mm | 0 | 0 | 0.00 % | 0.597 mm | 100.0 % | 1 |
| `first-sighting` | `marker-table-normal` | 0.61 deg → 0.46 deg | 3.56 mm → 2.51 mm | 0 | 0 | 0.00 % | 0.597 mm → 0.298 mm | 100.0 % → 100.0 % | 1 → 18 |
| `first-sighting` | `global-build-table-normal` | 0.61 deg → 0.46 deg | 3.56 mm → 2.51 mm | 0 | 0 | 0.00 % | 0.597 mm → 0.298 mm | 100.0 % → 100.0 % | 1 → 18 |

- `visibility-off` (depth that contradicts the model is accepted) crosses 9 limits, `coarse-fit` (the fit stops at
  a wide gate) 4 limits, `first-sighting` (a marker enters the map when first seen) the false-marker limit in both cases.
- **`loose-relock` gives exactly the numbers of `visibility-off`.** It loosens the re-lock limits as well, but those
  never decide in these two cases. So three different faults are proven, not four.
- **Two surprises.** `coarse-fit` and `visibility-off` look *better* in some columns, because a pass that is lost
  earlier or never lost has other frames to be wrong in. And `first-sighting` improves the poses (0.61 → 0.46°,
  surface p95 0.60 → 0.30 mm) while putting 18 instead of 1 false markers into the map. Probably waiting for
  several sightings costs accuracy at the start of a growing map. Nothing was changed because of it.

## 5. Repeatability, limits, run times

- **Two full runs of the same code give the same numbers** in all 39 cases, apart from times.
- **Another noise seed moves Feature and Color a lot** (table in section 2), marker modes little. The limits are at
  least 1.5 times the largest change between seeds 1, 2 and 3. Three general limits
  had to be raised from the values planned at the start: median rotation 0.03 → 0.035°, median position 0.15 → 0.26 mm, coverage 1 → 1.2 points. The
  others stayed. 28 of the 39 cases have limits of their own (`UNSTABLE` in `track_compare.py`).
- **Consequence:** on one seed a few Feature and Color limits are so wide that nothing can cross them (for
  example the wrong-pose share of `feature-hand-fast`). The comparison is sharp for marker modes, `color-hand-normal`,
  `feature-covered` and the clean cases. Judge a change to Feature or Color on three seeds.

| Run (4 cores, 8 GB, 4 cases at once) | Time |
| --- | --- |
| full, 39 cases | 10.3-14.2 min in four runs (limit 15), 3.6 GB of memory |
| quick, 10 cases | 4.2 min (limit 4.5) |
| self-check | 9 min |

About 87 % of the busy time is tracking, 13 % rendering. The full set stays below the limit only because of one
shortcut: after 30 lost frames in a row, every 5th frame is fed until the tracker finds something; the
others count as lost. Feeding all of them gave the same metrics in the six Color cases checked.

## 6. Other checks

- **Agrees with the existing example:** `check-marker-table-91` gives 0.488° / 3.336 mm and a map of 15 true + 1 false
  markers; `turntable_markers 91 tripod-0 "Turntable Marker FF"` prints 0.48° / 3.3 mm, 15 + 1.
- **The same files build unchanged** on `origin/dev` (`75af5a9`), on the colour + geometry branch (`0462642`) and on the
  marker branch `agent/j-20261222-075712-0e3e` (`54c6161`), which is older than the colour + geometry options.
  The check case gives the same numbers there.
- `cargo test --release -p scancraft-pipeline`: all pass. In a debug build the seven quick tests of `track_bench` take 3 s.
- `track_compare.py --self-test`: 25 checks right. Clippy and rustfmt are clean on the new files.

## 7. Each test seen to fail

`cargo test --release -p scancraft-pipeline --test track_bench`: 10 tests, 12 s on 4 cores. Three run
short passes and are ignored in debug builds. Each named fault was made once in the working copy, the test
run, and the file restored:

| Test | Fault made | What the test said |
| --- | --- | --- |
| `clean_frames_lie_on_the_exact_shape` | block turned the other way | block: p99 7.975 mm, limit 0.06 |
| `depth_noise_has_the_measured_size_and_is_correlated` | interpolated noise not normalised | standard deviation 0.2170 mm |
| `noise_is_repeatable` | seed ignored | another seed gives the same noise |
| same | noise depends on the number of calls | the noise depends on the order of the frames |
| `pose_errors_are_measured_exactly` | glam's `angle_between` in `f32` | true poses no longer give 0; an offset of 0.02° is measured as 0.0000 |
| `drift_is_measured_per_turn_in_both_directions` | turn without the absolute value | table-normal turns -390° |
| `coverage_falls_with_the_missing_part` | reach 15 mm instead of 1.5 mm | half of the points cover 0.664 |
| `the_case_list_covers_everything` | one case listed twice | a name is used twice |
| same | no stops in the uneven pass | the list of strides has no two stops |
| `stored_frames_are_matched_to_the_frame_they_were_measured_in` | matched to the frame being processed | frame 3: stored 1.987° / 9.957 mm away from its tracked pose |
| `a_short_marker_pass_is_good_and_repeatable` | another seed in the second run | the two results differ |
| `markers_taken_at_first_sight_put_false_ones_into_the_map` | the fault keeps the default setting | 0 false markers normally, 0 with the fault |

`track_compare.py --self-test` checks 25 hand-made inputs, among them every kind of input the task named.

## 8. What the numbers do not say

Measured: the 0.25 mm depth noise (0.205-0.26 mm RMS on a plane, POP 4). Assumed, fixed before any tracking
result was looked at and not changed since: its split into half white and half correlated over 4 px, the growth
with the viewing angle, missing and mixed pixels at edges, grey noise of 2.5 levels and 2 % flicker, 3 % missing
frames plus one gap of 5, and 0-3 false dots per frame. How often a real scan has gaps of five frames is not
known; if it hardly ever does, the Feature and Color results above are too dark.

- Real VCSEL and Hybrid images and real laser lines are not simulated. `standin` is a stand-in with exact points
  on two thin lines, nothing more.
- Neither are motion blur and the time between depth and IR image (16 ms over USB). `marker-usb` runs that code
  path with the lag set to zero.
- An object turned by hand in front of a still background is not in the set.
- One object with good shape and texture. The scene holds a canister and a block on opposite sides of a round
  vase, which makes the view from behind look alike: good for finding wrong re-locks, harsher than many parts.
- Good numbers do not replace a live test.

## 9. Commits measured

| What | Commit |
| --- | --- |
| Baseline, seeds 1-3, noise-free runs, faults | `7255748` + this branch's new files |
| Colour + geometry, off / `anchor,edge` / `anchor,edge,joint` | `0462642` (and the first two on `75af5a9`) |
| Marker branch: build and check case only | `54c6161` |

## 10. Open

Findings for the tracker, nothing fixed here:

1. Feature / Color: do not fuse a frame after a gap before its pose is confirmed.
2. Re-lock on the wrong side of the object (`feature-covered`, `feature-knock`).
3. Drift when the turntable turns in small steps.
4. The search for a lost pose on the turntable takes seconds per frame.
5. Global Marker with a map in other coordinates (probably also an imported Revo map) loses most of the object.

For the benchmark:

- Real recordings are not part of it. How often a scanner really drops frames should be read from recorded passes; the
  3 % and the gap of five are assumptions and decide much of the Feature and Color result.
- `color-nosupport-close` could join the full set once the joint fit is in the app.
- Files this job was not allowed to edit should link here: `tools/eval/README.md`, `docs/README.md`,
  `docs/STATUS.md`, `docs/open-issues.md` §4.15 item 2 and the session log in `AGENTS.md`.

## 11. Baseline, all numbers of seed 1

| Case | Worst ° / mm | Median ° / mm | Bad | At 270° ° / mm | Drift per turn ° / mm | Tracked % | Lost (longest) | Wrong-pose % | Surface med / p95 mm | >1 mm % | Coverage % | Map true + false |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `feature-hand-slow` | 2.06 / 8.0 | 0.04 / 0.2 | 1 | – | – | 100.0 | 0 (0) | 0.6 | 0.25 / 0.72 | 1.2 | 98.3 | – |
| `feature-hand-normal` | 3.77 / 16.7 | 0.08 / 0.3 | 5 | 0.26 / 1.1 | 0.03 / 0.02 | 100.0 | 0 (0) | 1.9 | 0.26 / 0.77 | 1.8 | 99.2 | – |
| `feature-hand-fast` | 5.98 / 26.9 | 0.12 / 0.6 | 2 | 0.19 / 0.9 | 0.03 / 0.02 | 100.0 | 0 (0) | 1.5 | 0.25 / 0.82 | 3.1 | 99.2 | – |
| `feature-table-slow` | 4.27 / 20.7 | 0.05 / 0.2 | 11 | – | – | 100.0 | 0 (0) | 3.6 | 0.24 / 0.82 | 3.3 | 98.8 | – |
| `feature-table-normal` | 0.24 / 1.3 | 0.07 / 0.4 | 0 | – | – | 21.1 | 142 (142) | 0.0 | 0.22 / 0.64 | 0.1 | 58.3 | – |
| `feature-table-fast` | 22.43 / 109.1 | 0.54 / 2.8 | 8 | – | – | 23.2 | 76 (76) | 30.7 | 0.30 / 5.96 | 19.8 | 60.7 | – |
| `feature-held` | 17.19 / 82.9 | 0.10 / 0.5 | 21 | – | – | 32.1 | 125 (125) | 36.1 | 0.39 / 11.39 | 30.1 | 64.6 | – |
| `feature-held-fast` | 35.56 / 181.8 | 2.93 / 14.7 | 33 | – | – | 31.5 | 126 (126) | 53.8 | 0.36 / 4.61 | 25.0 | 67.7 | – |
| `feature-step` | 21.29 / 103.1 | 0.43 / 2.4 | 76 | – | – | 91.3 | 20 (20) | 38.3 | 0.34 / 5.70 | 20.8 | 88.1 | – |
| `feature-uneven` | 0.24 / 1.3 | 0.13 / 0.7 | 0 | – | – | 7.6 | 170 (170) | 0.0 | 0.20 / 0.62 | 0.1 | 55.2 | – |
| `feature-knock` | 177.94 / 519.1 | 0.09 / 0.4 | 27 | – | 175.79 / 0.82 | 57.8 | 105 (105) | 19.7 | 0.29 / 3.52 | 12.1 | 95.4 | – |
| `feature-covered` | 179.71 / 519.4 | 176.75 / 519.0 | 126 | 177.11 / 519.2 | 179.52 / 0.07 | 99.6 | 1 (1) | 56.0 | 0.31 / 6.67 | 15.5 | 88.0 | – |
| `marker-hand-normal` | 0.64 / 3.9 | 0.48 / 1.9 | 0 | 0.50 / 2.4 | 0.29 / 0.49 | 100.0 | 0 (0) | 0.0 | 0.37 / 1.29 | 13.4 | 99.0 | 15 + 2 |
| `marker-hand-fast` | 0.60 / 3.4 | 0.45 / 1.6 | 0 | 0.51 / 2.5 | 0.31 / 0.52 | 100.0 | 0 (0) | 0.0 | 0.35 / 1.30 | 14.2 | 98.9 | 16 + 1 |
| `marker-table-normal` | 0.61 / 3.6 | 0.27 / 1.4 | 0 | 0.28 / 0.5 | 0.26 / 0.42 | 98.9 | 0 (0) | 0.0 | 0.22 / 0.60 | 0.2 | 100.0 | 15 + 1 |
| `marker-table-fast` | 0.29 / 1.5 | 0.15 / 0.8 | 0 | 0.17 / 0.9 | 0.08 / 0.13 | 98.0 | 0 (0) | 0.0 | 0.13 / 0.43 | 0.0 | 99.9 | 16 + 0 |
| `marker-held-13` | 0.29 / 1.6 | 0.11 / 0.6 | 0 | 0.11 / 0.4 | 0.14 / 0.18 | 98.9 | 0 (0) | 0.0 | 0.10 / 0.33 | 0.0 | 100.0 | 15 + 1 |
| `marker-table-26` | 0.61 / 3.6 | 0.32 / 1.7 | 0 | 0.34 / 0.7 | 0.16 / 0.28 | 98.9 | 0 (0) | 0.0 | 0.24 / 0.64 | 0.3 | 100.0 | 16 + 0 |
| `marker-step-16` | 0.29 / 1.8 | 0.16 / 0.7 | 0 | 0.15 / 0.3 | 0.13 / 0.14 | 86.6 | 23 (1) | 0.0 | 0.10 / 0.36 | 0.0 | 100.0 | 16 + 0 |
| `marker-usb-table-normal` | 0.74 / 4.5 | 0.38 / 2.0 | 0 | 0.38 / 1.2 | 0.26 / 0.40 | 98.3 | 0 (0) | 0.0 | 0.33 / 0.79 | 0.9 | 100.0 | 15 + 1 |
| `marker-auto-table-26` | 0.38 / 2.4 | 0.11 / 0.6 | 0 | 0.14 / 0.9 | – | 98.8 | 0 (0) | 0.0 | 0.12 / 0.39 | 0.0 | 100.0 | 16 + 0 |
| `global-build-table-normal` | 0.61 / 3.6 | 0.27 / 1.4 | 0 | 0.28 / 0.5 | 0.26 / 0.42 | 98.9 | 0 (0) | 0.0 | 0.22 / 0.60 | 0.2 | 100.0 | 15 + 1 |
| `global-true-table-normal` | 0.33 / 1.9 | 0.04 / 0.3 | 0 | 0.04 / 0.2 | 0.04 / 0.05 | 98.9 | 0 (0) | 0.0 | 0.15 / 0.41 | 0.0 | 22.4 | 16 + 0 |
| `global-captured-table-normal` | 0.36 / 2.1 | 0.05 / 0.3 | 0 | 0.04 / 0.3 | 0.04 / 0.05 | 98.9 | 0 (0) | 0.0 | 0.08 / 0.32 | 0.0 | 100.0 | 15 + 0 |
| `global-captured-held` | 0.35 / 2.0 | 0.05 / 0.3 | 0 | 0.03 / 0.2 | 0.10 / 0.15 | 98.9 | 0 (0) | 0.0 | 0.08 / 0.31 | 0.0 | 100.0 | 15 + 0 |
| `global-captured-hand-normal` | 0.52 / 2.0 | 0.03 / 0.2 | 0 | 0.02 / 0.1 | 0.04 / 0.05 | 100.0 | 0 (0) | 0.0 | 0.08 / 0.37 | 0.1 | 99.0 | 15 + 0 |
| `color-hand-normal` | 0.42 / 1.9 | 0.10 / 0.4 | 0 | 0.24 / 1.1 | 0.02 / 0.02 | 100.0 | 0 (0) | 0.0 | 0.25 / 0.69 | 0.5 | 99.2 | – |
| `color-table-normal` | 0.36 / 1.9 | 0.13 / 0.5 | 0 | – | – | 21.1 | 142 (142) | 0.0 | 0.22 / 0.67 | 0.3 | 58.3 | – |
| `color-table-fast` | 19.18 / 93.4 | 0.34 / 1.9 | 8 | – | – | 22.2 | 77 (77) | 35.6 | 0.31 / 5.02 | 18.0 | 60.9 | – |
| `color-held` | 17.00 / 81.9 | 0.14 / 0.7 | 21 | – | – | 32.1 | 125 (125) | 36.1 | 0.40 / 11.21 | 30.0 | 64.8 | – |
| `color-step` | 21.73 / 105.7 | 0.55 / 3.0 | 80 | – | – | 93.4 | 15 (15) | 38.5 | 0.33 / 4.99 | 18.4 | 88.8 | – |
| `color-uneven` | 0.18 / 1.2 | 0.10 / 0.5 | 0 | – | – | 7.6 | 170 (170) | 0.0 | 0.20 / 0.62 | 0.1 | 55.2 | – |
| `color-vase` | 19.38 / 95.5 | 6.38 / 33.1 | 164 | 6.37 / 33.2 | 8.67 / 2.79 | 95.6 | 8 (8) | 93.5 | 1.22 / 3.23 | 57.6 | 90.3 | – |
| `color-table-26` | 20.26 / 98.2 | 0.09 / 0.5 | 13 | – | – | 28.1 | 133 (133) | 19.7 | 0.29 / 5.61 | 18.1 | 61.2 | – |
| `standin-hand-normal` | 3.72 / 11.8 | 0.48 / 1.9 | 3 | 0.50 / 2.4 | 0.29 / 0.49 | 100.0 | 0 (0) | 1.3 | 0.36 / 1.19 | 9.5 | 39.7 | 15 + 2 |
| `feature-hand-normal-clean` | 0.21 / 1.0 | 0.07 / 0.2 | 0 | 0.15 / 0.8 | 0.00 / 0.01 | 100.0 | 0 (0) | 0.0 | 0.01 / 0.13 | 0.0 | 98.8 | – |
| `feature-table-normal-clean` | 0.52 / 2.2 | 0.14 / 0.4 | 0 | 0.13 / 0.4 | 0.04 / 0.02 | 100.0 | 0 (0) | 0.0 | 0.05 / 0.32 | 0.0 | 100.0 | – |
| `marker-hand-normal-clean` | 0.82 / 5.0 | 0.60 / 2.3 | 1 | 0.62 / 3.1 | 0.29 / 0.47 | 100.0 | 0 (0) | 0.4 | 0.42 / 1.56 | 17.3 | 98.9 | 15 + 1 |
| `color-table-normal-clean` | 0.75 / 3.3 | 0.13 / 0.6 | 0 | 0.23 / 0.8 | 0.10 / 0.02 | 100.0 | 0 (0) | 0.0 | 0.05 / 0.25 | 0.0 | 100.0 | – |
