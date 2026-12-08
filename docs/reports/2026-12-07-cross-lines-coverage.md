# Cross Lines: why most frames give no (or wrong) geometry, 2026-12-07

Job of the agent pool on branch `agent/j-20261207-220115-3131` (base `dev`). Linux worker, no
scanner, no GPU. All numbers come from the published test set `usb-pop4-v1`
(`cross-marker/pass-2`, 249 recorded frames, 120 processed live) and can be reproduced with the
commands in section 6.

## 1. Short answer

* The brief's "about 20 % of the frames give geometry" does **not** reproduce on this recording.
  249 frames were recorded; the first 50 (20 %) have no laser lines at all (the lasers come on
  after about a fifth of the recording). Of the 199 frames after that, **186 (93 %) give
  geometry** with the 5 stored planes (254 points per geometry frame), and 188 with a wider
  tolerance. Frames are not lost at the line, chain, pairing or plane stage: only 13 of 249 are.
* What is lost is **chains and, worse, correctness**. Of 5 443 paired line stretches, only 1 132
  (21 %) fit a stored plane, and the ones that do are **in the wrong place**: on the desk, which is
  a flat surface, the stored planes put 0 of 473 desk stretches on the desk (section 4).
* The cause is the light-plane set, not the host pipeline's thresholds. The stored set has 5 planes
  of about 30 and does not describe this scanner's light planes; the online calibration
  (`LaserPlaneSet::calibrate`) makes 16 to 28 planes from a static scene, and most are ghosts
  (planes of a wrong left/right pairing, which is also self-consistent).
* **Host side fix: not possible from this recording alone.** A static scene cannot calibrate a full
  plane set (section 5). What is committed is the diagnosis tooling, a check that warns when the
  stored planes disagree with a flat surface in view, and an opt-in stricter calibration. The live
  result is unchanged on purpose. What to measure on the scanner to finish the job is in section 7.

## 2. First stage that drops each frame

`laser_cross_classify` (new) classifies every frame by the first stage that drops it
(`no line pixels` -> `no chains` -> `no pairing` -> `no plane match` -> `geometry`). All 249 frames,
the 5 planes the pass started with (`calibration/laser_planes-0.json`):

| First stage that drops the frame | Frames | Share |
| --- | ---: | ---: |
| no line pixels (lasers not on yet) | 50 | 20 % |
| no chains | 9 | 4 % |
| no pairing | 2 | 1 % |
| no plane match | 2 | 1 % |
| **geometry** | **186** | **75 %** |

The 120 frames the app processed live (`LIVE_ONLY=<tracking.csv>`): 73 give geometry (61 %), 36 have
no line pixels (30 %), 7 no chains, 2 no pairing, 2 no plane match; 221 points per geometry frame.
The brief's figure is probably this kind of count taken over a part of the recording before the
lasers came on; the live log cannot tell (it records frames, not stages).

Per line family (the two families, image slope + and -, alternate frame by frame; the family runs
printed by the tool are a strict `+ - + - ...`): 92 `+` and 94 `-` frames give geometry, so
neither family is starved. Frames with a mixed or no dominant family are the 57 early frames.

Chain level (all 249 frames): 5 801 left chains, 5 443 paired (94 %), **1 132 matched to a plane
(21 %)**, 3 984 paired but fitting no plane, 327 ambiguous (two pairings fit). Pair rejects
(`CandidateRejects`): no row overlap 118 151, depth outside 150..450 mm 5 388 (+ 8 242 median),
too few points 1 366, other family 2 453.

Plane hits (frames with a match / matched chains): plane 0 (-) 94 / 273, 1 (+) 91 / 214, 2 (-) 94 /
351, 3 (+) 54 / 99, 4 (-) 93 / 195. Every plane is used; there is no dead plane.

## 3. The hypotheses

| Hypothesis | Test | Result |
| --- | --- | --- |
| Too few planes (5 of 30) | stage table, chain table, section 4 | **Yes, and worse: the 5 are wrong for the scene.** 63 % of the paired chains (3 427 of 5 443) have a best plane fraction below 0.1 (no plane fits at all); 1 392 (26 %) fit a plane above 0.9; the middle is nearly empty (a bimodal histogram, `HIST=1`) |
| Plane matching tolerance (0.6 mm, fraction 0.85) | `TOL=1.5 FRAC=0.7`, `TOL=3 FRAC=0.5` | **No.** Matches 1 132 -> 1 796 -> 1 862, frames with geometry 186 -> 188 -> 188, but the crossing check (section 4) does not improve (median depth difference 14.6 -> 23.1 -> 21.6 mm) and ambiguous chains rise 327 -> 724 -> 1 258: the extra matches are ghosts |
| Alternating line groups | family runs, per-family stage table | **No.** Strict alternation; both families give geometry in the same share of their frames. Their planes are never mixed (pairing rejects `other_family`: 2 453) |
| Depth window 150..450 mm | `ZMIN=100 ZMAX=700` | **No.** 186 -> 188 frames, 3 900 chains still without a plane. (The laser pipeline uses `LaserParams` 150..450 mm, not the scan's 250..500 mm.) |
| Line pixels / chains | stage counters | 13 frames at most; 9 `no chains` frames are mixed family frames at the start |

## 4. The planes are wrong, not only few

The scene has a flat desk. `scancraft_laser::reference::find_reference_plane` finds a plane both
line families lie on (the desk; seen by 101 + 98 chains in 12 + 12 frames) and classifies every
pairing: *on the reference plane* (true), or *ghost* (another pairing of a chain that has one on
it). A set of light planes is then judged on those chains: right = the plane picks the on-plane
pairing, wrong = it picks a ghost.

| Planes in use | Planes | Desk chains right | wrong | Frames with geometry | Points per frame | Crossing check median |dz| |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| stored (`laser_planes-0.json`) | 5 | 0 | 473 | 186 / 249 | 254 | 14.6 mm (40 crossings) |
| online calibration as the app does it (`PLANES=online`) | 16 | 193 | 1 484 | 169 / 249 | 541 | 72.2 mm (913 crossings) |
| `CalibrationParams::reference_aware()` on the first frames | 0 | - | - | 0 / 249 | 0 | - |
| the same on all laser frames at once (`CAL_REF=1 CALIBRATE_TO`) | 1 | 0 | 5 | 70 / 249 | 56 | - |

(The stored planes put none of the 473 desk stretches on the desk. The online calibration builds
planes from the ghosts: 89 % of its desk stretches are wrong.)

The **crossing check** (`scancraft_laser::check`) is independent of the reference plane: the
families alternate, so in a static scene two adjacent frames of opposite families must put the same
depth at the pixels where a `+` and a `-` line cross. For the stored planes the median difference
is 14.6 mm and 1 of 40 crossings agrees within 0.5 mm. The scene is not perfectly static (a
turntable turns at about 1.7 deg/s with the markers and objects on it, the desk and wall are
fixed), so single numbers carry that much noise; the 14 to 72 mm differences are far above it.

Consequences: with the stored planes the geometry exists but is mostly misplaced (an 18 mm offset
on the desk was measured while developing the check). Marker tracking is not affected (it tracks the
dots, not the lines), which is why the poses of the live scan are fine while the lines are not.

## 5. Why the host cannot repair this from the recording

* **Ghost pairings are self-consistent.** Pairing a chain with a neighbouring right line scales its
  depth about the camera and gives points on a plane of its own. Both families have a pitch of about
  55 px, so ghost planes of both families nearly coincide, and **a plane seen in both families is
  not evidence that it is real**. A static scene shows every line stretch in the same place frame
  after frame, so a ghost reaches any support count.
* The old calibration counted a stretch per (frame, left chain), so four frames of the same static
  stretch were enough (`min_support` 4). New: support counts distinct places (`same_place_mm`
  4 mm) and one place per chain; with the reference plane a chain with a pairing on the desk gets
  no ghost planes, and a plane must contain a desk line (a second independent constraint).
  Synthetic static scene with ghost pairings (`tests/reference_plane.rs`): the old rule accepts
  ghost planes, the new one accepts only true planes (>= 4 right, 0 wrong).
* On the real recording the stricter rule is **too strict to be useful**: of 8 planes the greedy
  search finds, 7 contradict the desk (they also pick ghost pairings of desk chains: for example
  118 right / 659 wrong, 52 / 54, 71 / 9) and are dropped, 1 plane is left (family -, 17 places, no
  desk chain on it). It takes 77 to 105 s. The app needs 4 to 30 planes before it uses an online
  calibration (`lib.rs`, `enough`), so enabling it in the app would give **no geometry at all**
  (measured: `laser_marker_replay` shows the pipeline Idle in all 249 frames, 0 keyframes, where
  the default gives 169 tracking frames and 32 keyframes). It is therefore not the default.
* The factory model (`metroExtra.bin`, 30 blocks x 88 doubles after a 36-byte header) probably holds
  the planes, but it is **not decoded**. Evidence so far, from the 91 000 desk-true samples of the
  reference plane (`pass-2`): a block is 1 leading double, 10 records of 8 doubles (v0, v1 and six
  coefficients of a quadratic in two variables, 2 groups x 5 row bands of 204.8 rows), 7 trailing
  doubles. Read as `v = c0 u^2 + c1 u z + c2 z^2 + c3 u + c4 z + c5` (u = right rectified column,
  z = depth in mm, band chosen by v) it predicts the row of two desk lines
  to under 1 px (178 of 2 027 desk chains; block 18 group 1 and block 6 group 0, both family -).
  The others do not match any block: their residual runs smoothly through zero *between* two
  blocks (fractional block index 2.1, 2.5, 3.0, 5.2 for lines 55 px apart), the blocks `k` and
  `k + 15` repeat the same table in three of the four group combinations, and the planes one gets
  by sampling the surface are curved (rms 0.1 mm over 10 mm of depth, 4 mm over 300 mm), so the
  record layout or the meaning of a variable is still wrong. Sampled as planes the blocks do
  follow the desk (several thousand desk samples within 0.5 mm of one block's surface, family
  pure for blocks 5 to 8), which says the data is the right data; the planes are not usable
  without the layout. Next step: the reader in `3DCamera.dll` (section 7, item 3).

## 6. What changed in the repository

Library `scancraft-laser` (live behaviour unchanged by default, see below):

* `FrameStats` gained per-stage counters (`left_chains_by_family`, `left_chains_paired`,
  `no_plane_chains`, `matched_by_family`, `plane_hits`, `rejects`); `stereo::candidates_with_rejects`
  and `CandidateRejects` count why chain pairs are dropped; `Chain.raw` keeps the unrectified
  samples for drawing.
* `reference.rs`: `find_reference_plane`, `classify` and `agreement` (the desk analysis above).
* `check.rs`: `crossing_depth_differences` / `CrossingReport` (the independent check).
* `LaserLineDepth::check_stored_planes`: with enough laser frames and a flat surface in view the
  stored planes are compared to it; if they pair its stretches wrongly a **warning** is logged (the
  planes stay in use). `validate_stored_planes` switches it off.
* `CalibrationParams::reference_aware()` and the fields `same_place_mm`, `use_reference`,
  `min_support_with_reference`, `require_reference_line`. `Default` is **the calibration as before**
  (bit for bit: `laser_marker_replay` output identical to `cad67bb`).

Examples (`scancraft-driver-revopoint`): new `laser_cross_classify`, the stage / plane / crossing /
reference report with CSV, PNG and cloud dumps.

```
cargo run --release -p scancraft-driver-revopoint --example laser_cross_classify -- \
    <pass>/raw.bin <pass>/calibration [first] [last]
```

Environment: `PLANES=<json|online>`, `PATTERN=single`, `LIVE_ONLY=<tracking.csv>`,
`PNG_DIR=<dir>` + `PNG_FRAMES=100,101,150` (green matched, red paired but no plane, orange
ambiguous, cyan unpaired), `CSV=<file>`, `TOL`, `FRAC`, `ZMIN`, `ZMAX`, `HIST=1`, `REFERENCE=1`,
`CAL_REF=1`, `CALIBRATE_TO=<file>`, `DUMP_PLANES`, `DUMP_CLOUD`. The numbers above are from
`PLANES` unset (stored), `PLANES=online`, `PLANES=online CAL_REF=1 REFERENCE=1`,
`CAL_REF=1 CALIBRATE_TO=<f>` then `PLANES=<f> REFERENCE=1`, with
`<pass>` = `testdata/usb-pop4-v1/cross-marker/pass-2`. Example images (not in the repository, 1280 x
1024, left image with the chains coloured) were written to `$HOME/shots` on the worker for frames
100, 101, 150 and 151.

## 7. What is needed to finish it (scanner or format knowledge)

1. **A calibration scan, about 5 minutes with the scanner.** The scanner must move: with the
   planes unknown, a static scene cannot tell a true pairing from a ghost. Put a **flat matte
   board** (the desk is fine) in view and record Cross Lines, General preset, over USB:
   about 30 frames each at 200, 280 and 360 mm, then at two tilts (about 20 degrees) at 280 mm.
   Every light plane then cuts the board in a different line at each pose; the pairing that puts
   its points on the known board plane is the true one (that is what `reference.rs` already
   decides per chain), and two such lines give the light plane. Keep the recording out of git
   (`$HOME`, then a release asset as `testdata/README.md` describes).
2. **A full-set check without the scanner**: the crossing check and the desk agreement already
   judge any plane set offline. A candidate set (from item 1 or from `metroExtra.bin`) can be
   scored with `PLANES=<json> REFERENCE=1 laser_cross_classify` before anything is changed in the
   app.
3. **`metroExtra.bin`**: needs either Revo Scan's own file next to a scan of a known plane, or the
   decode of the record layout (a disassembly of the reader in `3DCamera.dll`; evidence for
   the 0.29 px match is above). With the factory model no calibration scan is needed.
4. When a verified set exists: write it as the per-scanner cache (`planes_cache_file`), replace the
   online calibration's acceptance (`enough`) with the desk agreement of `reference.rs` for the
   first frames, and re-record the expected numbers of `usb_recordings_replay_to_the_live_poses`
   **only then** (the pass recordings carry their own `laser_planes-0.json`, so the replay test is
   unaffected by anything done here).

## 8. Verification

* `usb_recordings_replay_to_the_live_poses` (`SCANCRAFT_USB_DATA=testdata/usb-pop4-v1`): passes
  unchanged. It replays with the planes the pass started with; nothing here changes the live result,
  so no expected number needed changing.
* `laser_marker_replay` on `cross-marker/pass-2`: output identical before (`cad67bb`) and after
  (default calibration): 5.8 / 15.1 dots left per frame, 3.3 / 10.5 markers in 3D, fixed hint in
  158 / 167 frames, app pipeline Idle 80 / Track 169, 32 keyframes. With the reference-aware
  calibration as default the pipeline stayed Idle in 249 frames: that is why it is not the default.
* New tests: `crates/scancraft-laser/tests/reference_plane.rs` (5; a synthetic static scene with ghost
  pairings: reference plane found, ghosts classified, the default calibration accepts ghost planes,
  the reference-aware one does not) and a unit test in `check.rs`. Workspace on Linux
  (`cargo test --release --workspace`): 1 202 passed, 0 failed, 33 ignored; the replay test above
  was run separately with `--include-ignored`. The only compiler warning (`connect_lock` unused in
  the driver) is old and outside this job's scope.
* Numbers in sections 2 to 4 were measured on the head of this branch (the commit that adds this
  report); `laser_cross_classify` runs in 4 to 6 s per recording, `CALIBRATE_TO` in 77 to 105 s.
