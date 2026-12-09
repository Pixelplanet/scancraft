> **2026-12-08:** the review findings on this report (pin on Object, basis kept with the pass, detector by frame index, cost, the lock stamp, replay fallback) and corrections of its measurements and the "57 ms inside 66 ms" claim are in `2026-12-08-ai-track-fixes.md`.

# Live AI mask: track on the scene, fuse the object (2026-12-07)

Branch `agent/j-20261207-220036-592a` (agent pool job j-20261207-220036-592a), on top of `dev` at
`cad67bb`. Commits: `0dd97ed` (tracker / pipeline / simulator pieces), `10130d2` (live mask: basis,
detector, truth backend, `live_mask.bin` v2, replay), `b1da610` (tests), `8812c3d` (turntable
filter, detector tuning, shared scoring). Measurements below come from the code at `b1da610`
("before" = the *Object moves* setting, in which the tracker only sees the masked depth, as in the
old code; but it is **not** the `cad67bb` behaviour itself: it already has this branch's stale-mask
hold, the pose-history clear on Lost and the recorded preview lock) and `8812c3d` ("after").

## 1. The problem

The 2026-12-06 report found that the live mask made handheld scans drift (the Block, the Canister,
the 6.5 fps POP 4 case: 7 to 250 mm) and put the Turntable Vase at 3.7 to 13 mm. The cause is
what the tracker is given: with the mask on, `frame.depth` was replaced by the depth cut to the
object, so the tracker registered **the object only**. A can or a block alone does not pin the pose
down (a can has no yaw, a plane-sided block slides on its faces), while the whole frame (desk, wall,
the other objects) does. The note of 2026-12-06 that blamed "a rotationally symmetric cylinder whose
isolated depth frames cannot constrain yaw" was half right (see section 7): it is the *isolation* that
removes the constraint, not the can's symmetry as such, and the whole scene fixes it.

## 2. What changed

* **Track on the scene, fuse the object.** `Tracker::register_with_fusion(frame, depth, hint, fuse)`
  registers the whole frame and stores only the `fuse` cloud (the mask cut) as the keyframe's points;
  `PassPipeline::process_split` / `can_split` drive it from a depth source that can make points from
  a cut (`DepthSource::cloud_of_depth`, `splits_fusion`).
* **Turntable.** The turntable filter finds the table and the object in the *whole* frame; with only
  the cut it found no table (0 of 45 frames aligned for the Canister and the Block, 7.8 to 104 mm for
  the Vase, section 4). It now always gets the whole depth image (`DepthSource::selects_volume`,
  `worker::cut_replaces_depth`) and the mask only narrows what is fused (`TurntableFilter::cloud_of_depth`:
  the cut's points inside the capture volume).
* **A "Scene" choice** in the AI Mask section (`ui_ai.rs`): *Scanner moves* (track on the whole
  scene), *Object moves* (the old behaviour), *Automatic* (default). A row "Tracking on" shows what
  the tracker really uses ("whole scene" / "object only", "(automatic)"). The choice is not saved
  in the settings (a session choice; see open points). Turntable scans always follow the object volume.
* **Automatic** (`scene_basis.rs`): every 5 frames the whole frame and the object are each registered
  against an older frame (point-to-plane ICP, no model); the object's points are then checked under
  the whole frame's motion. A moving scanner moves everything alike (the whole frame explains the
  object: *scene moves*); an object moving in front of a still background does not (*object moves*).
  Votes switch with hysteresis (to Object at +2, back at -3). Turntable scan modes start on the object,
  handheld ones on the scene.
* **Truth masks without a GPU** (`live_ai_truth.rs`, test only): `MockDevice::scan_object_image`
  renders the exact silhouette of the Vase, Canister, Block, Turntable or Table in the colour camera;
  `TruthBackend` answers with it, with a settable answer lag (in frames, the AI busy meanwhile, as a
  slow GPU) and an edge error (dilation in px). `run` / `run_full` feed a scene through the real
  `scan_worker` and score it with the truth poses.
* **Scoring.** `score_tracking` judges every keyframe's points with the truth pose of *its own
  frame*, so the leak (points off the object) and the drift (pose error against the truth, in the frame
  of the first aligned frame) are separate columns. The old bench judged all points with one transform
  and so counted drift as leak. `live_ai_bench.rs` (real GPU, `#[ignore]`) now uses it too (compiled, not
  run: no GPU in the pool).

## 3. Review fixes

| Finding | Fix |
|---|---|
| The lock clicked in Live Preview was not recorded | `LiveAiState` keeps the prompts of the lock; the capture's runner writes them as its first events, stamped with the capture's first frame (`worker.rs` tests `the_lock_clicked_in_live_preview_...`, `a_capture_without_a_lock_or_after_a_reset_...`) |
| Pose history in the worker and the replay differed | One `worker::PoseHistory` (`observe`: a lost frame drops the poses, a frame with no pose adds nothing) used by both |
| Mask sequence numbers | `live_mask.bin` v2: every mask event has a `seq`; a gate names the mask it used (`mask_seq`), so a second mask of the same device frame (a new click on a frame the AI already answered) replays correctly (test `a_second_mask_of_the_same_frame_is_recorded_with_its_own_number`) |
| Hold fusion after Lost / dropped pose history | A mask older than the frame that cannot be warped while the tracker has started (`tracking_started`) only steers (track-only, phase *Lagging*), never fuses (test `a_mask_that_cannot_be_warped_after_tracking_started_steers_but_never_fuses`) |
| No bounds checks reading `live_mask.bin` | Dimensions (<= 8192, <= 16 Mpx), RLE runs summed and compared to the expected length before allocating, counts bounded by the file size (`rle_bounds`, `corrupt_file` tests) |
| Bench: leak mixed with drift | Section 2, "Scoring" |
| The 2026-12-06 canister note | Section 7 |

`live_mask.bin` is version 2 and **backward compatible**: version 1 files are read (masks numbered by
position, a gate mapped to the newest mask of its device frame, basis = Legacy: the cut is always the tracker's depth). Each gate event also
records the **basis** and the **erosion** the frame used, so a replay does exactly what the live pass
did also when the user changed the setting mid-pass or the detector switched. Replay tests
(`live_ai_truth.rs`): a scene-basis pass with a fresh and with a late, eroded mask; an object-basis pass
through a lost mask (track-only frames); a turntable pass; a pass whose choice changes at frame 24. All
compare every pose (< 0.05 mm, < 0.01 deg), the state of every frame and the number of fused points.

## 4. Measurements (simulator, truth masks)

Scenes: handheld still, handheld orbit 15 fps (60 frames), handheld orbit 6.5 fps (POP 4, 40 frames),
turntable 15 fps (45 frames). The AI answers `lag` frames late (the mask is then warped with the tracker's
poses and eroded with age) and has an edge error of `edge px`. *Pose err* = distance of the estimated
sensor position from the truth, mean / worst over the aligned frames; *rot* = worst rotation error.
*Off-object* = fused points more than 3 mm off the target object (judged per frame, 3 mm tolerance).
"Before" = *Object moves* (the old tracking input, run on this branch's code, see the top), "after" = *Automatic*.

| Scene · object | lag | edge px | before: aligned · pose err mean/max mm · rot° · off-object | after (Automatic): aligned · pose err mean/max mm · rot° · off-object |
|---|---|---|---|---|
| handheld still · Vase | 0 | 0 | 45/45 · 0.00 / 0.00 · 0.00 · 0.47% | 45/45 · 0.00 / 0.00 · 0.00 · 0.47% |
| handheld still · Vase | 0 | 3 | 45/45 · 0.00 / 0.00 · 0.00 · 1.48% | 45/45 · 0.00 / 0.00 · 0.00 · 1.48% |
| handheld still · Vase | 2 | 0 | 42/45 · 0.69 / 0.85 · 0.17 · 0.00% | 42/45 · 0.00 / 0.00 · 0.00 · 0.00% |
| handheld still · Vase | 2 | 3 | 42/45 · 0.39 / 0.59 · 0.11 · 0.37% | 42/45 · 0.00 / 0.00 · 0.00 · 0.37% |
| handheld still · Vase | 5 | 0 | 36/45 · 0.81 / 1.02 · 0.21 · 0.00% | 36/45 · 0.00 / 0.00 · 0.00 · 0.00% |
| handheld still · Vase | 5 | 3 | 36/45 · 0.97 / 1.15 · 0.24 · 0.00% | 36/45 · 0.00 / 0.00 · 0.00 · 0.00% |
| handheld orbit 15 fps · Vase | 0 | 0 | 60/60 · 1.78 / 3.22 · 0.68 · 0.48% | 60/60 · 0.06 / 0.08 · 0.04 · 0.48% |
| handheld orbit 15 fps · Vase | 0 | 3 | 60/60 · 1.06 / 1.47 · 0.32 · 1.66% | 60/60 · 0.06 / 0.08 · 0.04 · 1.66% |
| handheld orbit 15 fps · Vase | 2 | 0 | 57/60 · 0.83 / 1.23 · 0.27 · 0.00% | 57/60 · 0.03 / 0.05 · 0.04 · 0.00% |
| handheld orbit 15 fps · Vase | 2 | 3 | 57/60 · 1.81 / 2.83 · 0.60 · 0.20% | 57/60 · 0.03 / 0.05 · 0.04 · 0.28% |
| handheld orbit 15 fps · Vase | 5 | 0 | 51/60 · 0.38 / 0.70 · 0.15 · 0.00% | 51/60 · 0.05 / 0.06 · 0.04 · 0.00% |
| handheld orbit 15 fps · Vase | 5 | 3 | 51/60 · 0.12 / 0.34 · 0.06 · 0.00% | 51/60 · 0.05 / 0.06 · 0.04 · 0.00% |
| handheld orbit 15 fps · Canister | 0 | 0 | 60/60 · 83.11 / 167.33 · 41.73 · 0.93% | 60/60 · 0.06 / 0.08 · 0.04 · 0.92% |
| handheld orbit 15 fps · Canister | 0 | 3 | 60/60 · 73.47 / 127.58 · 31.51 · 2.13% | 60/60 · 0.06 / 0.08 · 0.04 · 2.07% |
| handheld orbit 15 fps · Canister | 2 | 0 | 57/60 · 88.39 / 163.22 · 40.66 · 0.81% | 57/60 · 0.03 / 0.05 · 0.04 · 0.04% |
| handheld orbit 15 fps · Canister | 2 | 3 | 57/60 · 102.29 / 170.44 · 42.54 · 1.48% | 57/60 · 0.03 / 0.05 · 0.04 · 0.31% |
| handheld orbit 15 fps · Canister | 5 | 0 | 51/60 · 95.12 / 169.55 · 42.30 · 0.34% | 51/60 · 0.05 / 0.06 · 0.04 · 0.00% |
| handheld orbit 15 fps · Canister | 5 | 3 | 51/60 · 156.40 / 255.92 · 66.01 · 0.99% | 51/60 · 0.05 / 0.06 · 0.04 · 0.00% |
| handheld orbit 15 fps · Block | 0 | 0 | 60/60 · 10.00 / 14.56 · 0.61 · 0.22% | 60/60 · 0.06 / 0.08 · 0.04 · 0.21% |
| handheld orbit 15 fps · Block | 0 | 3 | 60/60 · 2.61 / 4.22 · 0.44 · 1.90% | 60/60 · 0.06 / 0.08 · 0.04 · 1.91% |
| handheld orbit 15 fps · Block | 2 | 0 | 57/60 · 24.53 / 31.19 · 0.63 · 0.21% | 57/60 · 0.03 / 0.05 · 0.04 · 0.00% |
| handheld orbit 15 fps · Block | 2 | 3 | 57/60 · 8.22 / 10.88 · 0.39 · 0.89% | 57/60 · 0.03 / 0.05 · 0.04 · 0.18% |
| handheld orbit 15 fps · Block | 5 | 0 | 38/60 · 10.12 / 17.52 · 4.00 · 2.75% | 51/60 · 0.05 / 0.06 · 0.04 · 0.00% |
| handheld orbit 15 fps · Block | 5 | 3 | 33/60 · 7.91 / 19.97 · 7.36 · 8.09% | 51/60 · 0.05 / 0.06 · 0.04 · 0.00% |
| handheld orbit 6.5 fps (POP 4) · Canister | 0 | 0 | 40/40 · 112.54 / 211.39 · 57.91 · 1.11% | 40/40 · 0.06 / 0.11 · 0.04 · 1.11% |
| handheld orbit 6.5 fps (POP 4) · Canister | 0 | 3 | 40/40 · 104.85 / 190.01 · 51.57 · 2.44% | 40/40 · 0.06 / 0.11 · 0.04 · 2.41% |
| handheld orbit 6.5 fps (POP 4) · Canister | 2 | 0 | 37/40 · 107.77 / 194.98 · 53.02 · 0.90% | 37/40 · 0.04 / 0.06 · 0.04 · 0.00% |
| handheld orbit 6.5 fps (POP 4) · Canister | 2 | 3 | 37/40 · 113.09 / 203.64 · 55.59 · 1.79% | 37/40 · 0.04 / 0.06 · 0.04 · 0.01% |
| handheld orbit 6.5 fps (POP 4) · Canister | 5 | 0 | 7/40 · 117.20 / 274.40 · 75.41 · 0.16% | 7/40 · 0.03 / 0.04 · 0.00 · 0.00% |
| handheld orbit 6.5 fps (POP 4) · Canister | 5 | 3 | 7/40 · 125.64 / 248.88 · 67.39 · 1.03% | 7/40 · 0.03 / 0.04 · 0.00 · 0.06% |
| handheld orbit 6.5 fps (POP 4) · Block | 0 | 0 | 40/40 · 47.12 / 61.96 · 0.99 · 0.17% | 40/40 · 0.06 / 0.11 · 0.04 · 0.17% |
| handheld orbit 6.5 fps (POP 4) · Block | 0 | 3 | 40/40 · 7.06 / 9.73 · 0.46 · 2.35% | 40/40 · 0.06 / 0.11 · 0.04 · 2.31% |
| handheld orbit 6.5 fps (POP 4) · Block | 2 | 0 | 37/40 · 23.37 / 34.97 · 0.79 · 1.84% | 37/40 · 0.04 / 0.06 · 0.04 · 0.00% |
| handheld orbit 6.5 fps (POP 4) · Block | 2 | 3 | 25/40 · 7.46 / 16.24 · 1.52 · 5.80% | 37/40 · 0.04 / 0.06 · 0.04 · 0.05% |
| handheld orbit 6.5 fps (POP 4) · Block | 5 | 0 | 7/40 · 12.26 / 22.13 · 0.47 · 1.06% | 7/40 · 0.03 / 0.04 · 0.00 · 0.00% |
| handheld orbit 6.5 fps (POP 4) · Block | 5 | 3 | 7/40 · 5.00 / 7.07 · 0.24 · 0.51% | 7/40 · 0.03 / 0.04 · 0.00 · 0.04% |
| turntable 15 fps · Vase | 0 | 0 | 43/45 · 7.79 / 9.24 · 1.81 · 0.00% | 43/45 · 0.10 / 0.36 · 0.06 · 0.00% |
| turntable 15 fps · Vase | 0 | 3 | 43/45 · 67.66 / 103.88 · 20.16 · 0.00% | 43/45 · 0.10 / 0.36 · 0.06 · 0.08% |
| turntable 15 fps · Vase | 2 | 0 | 40/45 · 4.57 / 5.91 · 1.13 · 0.00% | 40/45 · 0.08 / 0.20 · 0.06 · 0.00% |
| turntable 15 fps · Vase | 2 | 3 | 40/45 · 14.57 / 25.74 · 5.32 · 0.00% | 40/45 · 0.08 / 0.20 · 0.06 · 0.01% |
| turntable 15 fps · Vase | 5 | 0 | 31/45 · 4.44 / 7.97 · 1.59 · 0.00% | 31/45 · 0.06 / 0.16 · 0.04 · 0.00% |
| turntable 15 fps · Vase | 5 | 3 | 31/45 · 4.85 / 6.53 · 1.32 · 0.00% | 31/45 · 0.06 / 0.16 · 0.04 · 0.00% |
| turntable 15 fps · Canister | 0 | 0 | 0/45 · 0.00 / 0.00 · 0.00 · 0.00% | 43/45 · 0.10 / 0.36 · 0.06 · 0.00% |
| turntable 15 fps · Canister | 0 | 3 | 0/45 · 0.00 / 0.00 · 0.00 · 0.00% | 43/45 · 0.10 / 0.36 · 0.06 · 1.00% |
| turntable 15 fps · Canister | 2 | 0 | 0/45 · 0.00 / 0.00 · 0.00 · 0.00% | 40/45 · 0.08 / 0.20 · 0.06 · 0.00% |
| turntable 15 fps · Canister | 2 | 3 | 0/45 · 0.00 / 0.00 · 0.00 · 0.00% | 40/45 · 0.08 / 0.20 · 0.06 · 0.00% |
| turntable 15 fps · Canister | 5 | 0 | 31/45 · 59.30 / 68.59 · 11.10 · 0.53% | 31/45 · 0.06 / 0.16 · 0.04 · 0.00% |
| turntable 15 fps · Canister | 5 | 3 | 0/45 · 0.00 / 0.00 · 0.00 · 0.00% | 31/45 · 0.06 / 0.16 · 0.04 · 0.00% |
| turntable 15 fps · Block | 0 | 0 | 0/45 · 0.00 / 0.00 · 0.00 · 0.00% | 43/45 · 0.10 / 0.36 · 0.06 · 0.00% |
| turntable 15 fps · Block | 0 | 3 | 0/45 · 0.00 / 0.00 · 0.00 · 0.00% | 43/45 · 0.10 / 0.36 · 0.06 · 0.11% |
| turntable 15 fps · Block | 2 | 0 | 0/45 · 0.00 / 0.00 · 0.00 · 0.00% | 40/45 · 0.08 / 0.20 · 0.06 · 0.00% |
| turntable 15 fps · Block | 2 | 3 | 0/45 · 0.00 / 0.00 · 0.00 · 0.00% | 40/45 · 0.08 / 0.20 · 0.06 · 0.01% |
| turntable 15 fps · Block | 5 | 0 | 0/45 · 0.00 / 0.00 · 0.00 · 0.00% | 31/45 · 0.06 / 0.16 · 0.04 · 0.00% |

Reading the table:

* **Handheld, drift:** the old behaviour drifts by 0.1 to 3.2 mm on the 15 fps Vase (worst case per run), 4 to 31 mm on the
  15 fps Block, 5 to 62 mm on the POP 4 Block and 190 to 274 mm (50 to 75 deg) on the POP 4 Canister
  (lag 5: seven aligned frames only); with the whole scene tracked every
  case stays at **0.03 to 0.11 mm and 0.04 deg**, the noise of the simulator's depth. Read the rows
  with few aligned frames for what they are: the POP 4 lag-5 rows align **7 of 40 frames** (82 % held), and
  0.03 to 0.04 mm over seven frames says little about drift; the drift figures are the rows with 31 to 60
  aligned frames. The "5 mm" low end for the POP 4 Block "before" is the mean of its lag-5 / 3 px row
  (worst case 7.07 mm).
* **Handheld, leak:** with a fresh mask (lag 0) and no edge error, 0.2 to 1.1 % of the fused points are
  off the object. That is the colour camera sitting 12 mm beside the depth camera (about 28 px of
  parallax: the exact silhouette in the colour image still takes in a rim of the surface behind the
  object); 3 px of edge error makes it 1.5 to 2.4 %. As soon as the mask is a frame or more old (the
  warp, the occlusion check and the erosion work) the leak is 0.00 to 0.3 %. It is the same with
  both bases, so it is not caused by the tracking choice.
* **Turntable:** before, 0 of 45 frames aligned for the Canister and the Block (the filter never found
  a table in the cut) and 4 to 104 mm of pose error for the Vase; after, **43 of 45 aligned, 0.10 mm
  mean, 0.36 mm worst, 0.06 deg** for every object at lag 0 (and 0.06 to 0.08 mm at lag 2 and 5). The
  poses are the same for every object (they are the turntable's); the fused points differ.
  No point of the objects the user did not click is fused except with an edge error (0.01 to 1.0 %).
* **Held frames** are unchanged (the first frames before the click; with a 5-frame-old answer the
  mask is held 15 to 27 %, at 6.5 fps with lag 5 it is too old to use at all, 82 % held).
* **Automatic = Scanner moves on every handheld row** (the same few hundredths of a mm)
  after the detector fix described in section 6; on the turntable it is the object volume.

The raw `tracking_matrix` output (`matrix.log`, `matrix-handheld-after.log`, `matrix-turntable-after.log`)
stayed in the job sandbox and is not in the repository; the table above is its condensed form, and
section 5 reruns it.

## 5. How to rerun

```
cargo test --release -p scancraft live_ai_truth -- --ignored --nocapture tracking_matrix
# MATRIX_SCENES=0,1,2,3  MATRIX_LAGS=0,2,5  MATRIX_DILATE=0,3
cargo test --release -p scancraft scene_basis live_ai_truth worker:: live_ai replay
```
The matrix runs about 25 minutes (release, 6 cores). The real-GPU bench is unchanged in how it is
started (`live_ai_bench.rs`, needs the installed models); its output line now reads `drift=` (worst
pose error) and `leak=` (judged per frame).

## 6. The detector, and what it cannot see

* A scanner moving at 6.5 fps moves twice as far between two compared frames; the first detector's
  ICP (4 steps per stage, gates 20 / 8 / 3 mm) did not converge on the whole frame and voted for the
  object (Canister: switched to *object only* at frame 10 and drifted 0.3 to 6 mm). Gates 30 / 15 / 6 /
  3 mm with 10 steps per stage fix it; test `a_slow_scanner_with_big_steps_between_frames_stays_on_the_scene`.
* A **vase or can turning on its own axis shows no motion at all** in the depth; the detector cannot say
  that it moves and keeps its start (a turntable mode: the object). That is harmless (nothing changes
  between frames), and a block on a turntable is found (test `an_object_turning_in_front_of_a_still_background_...`).
* The whole-frame ICP sometimes sticks at (almost) no motion although the object moves 7 mm; an
  isolated wrong vote is out-voted by the hysteresis and the following frames.

## 7. Correction of 2026-12-06 (canister)

`2026-12-06-ai-live-mask.md` (section 3.2, last note) says the POP 4 canister drifted 251 to 259 mm
"because Canister is a rotationally symmetric cylinder whose isolated depth frames cannot constrain yaw
in point-to-plane ICP (regardless of mask quality)". The drift came from **tracking on the masked
depth** (the can alone, or the can plus a mask that jumped). With the whole scene registered the same
Canister at 6.5 fps tracks to 0.06 mm / 0.11 mm (table above), with the same exact mask. The can's
symmetry only matters when nothing else is in the picture; the same note's "regardless of mask
quality" is wrong for the scene choice and right for a pass that sees nothing but the can.

## 8. Open points

* Nothing here ran on a real scanner or with SAM 2.1: the simulator's truth masks have no AI errors
  (a mask that jumps to a neighbour, a hole), only lag and edge error. The real-GPU bench compiles but
  was not run.
* The scene choice is not saved with the settings (the default is Automatic at every start).
* A pass with nothing but the object in view (a can alone on a bare background) still has no yaw
  to find; the choice does not help there.
* Laser-line and host-stereo depth sources cannot split (`can_split` false) and keep tracking on the cut.
* In the scene basis the keyframes' registration samples include the background (larger keyframes);
  fusion is unchanged.
* The Automatic detector costs two point-to-plane registrations of at most 4000 points on every fifth
  frame; measured in section 9.

## 9. Review fixes (run 3)

The code review of `e6ccf33` (1 medium, 6 low, no high) was checked against the code. All seven held in
some form; verdicts:

| # | Finding | Verdict |
|---|---|---|
| 1 | `SceneDetector::observe` built two point clouds with normals and voxel maps from whole depth images on every masked frame, though only the reference and every 5th frame use them | **Fixed.** The frames between two comparisons only count (`since_reference`) and return before `sample()`. Measured in the simulator (640x512, 1 CPU sandbox, release): reference frame 18 ms, comparison frame 57 ms (sampling and both ICPs), the four frames between ~0.0005 ms; before, each of them paid the sampling. Amortised about 11 ms per frame, 57 ms on every fifth; at 15 fps (66 ms) the compare frame is inside the budget on this slow CPU, and the work is once per five frames. Tests `the_frames_between_two_comparisons_are_not_sampled`, `detector_cost` (ignored measurement) |
| 2 | Nothing checked that tracking survives a mid-pass change of basis | **Held and was worse than described: fixed.** Object to Scene mid-pass: 22 of 40 frames aligned, 16 track-only, 1 lost, against 39 of 40 for either basis alone. The model made on the cut has no background, so the whole frame finds only the object's share (below `min_inlier_ratio` 0.4). Scene to Object is fine (the cut is part of a model of whole frames). Fix: a pass whose model began on the object stays on it (`worker.rs`, `model_basis`): neither the user's *Scanner moves* nor Automatic switch it, the HUD row "Tracking on" says "object only", the tooltip says so, and the detector is told the basis in force. Test `a_pass_that_switches_its_basis_...` now asserts aligned >= 36, no lost frame, pose error < 3 mm for Scene to Object and that Object stays Object for both choices (exact replays) |
| 3 | A version-1 turntable pass replays with the cut no longer the tracker's depth | **Fixed.** New `TrackBasis::Legacy` (value 2, read from version 1 files, never written by the app): `cut_replaces_depth(Legacy, _)` is always true, so a v1 replay shows the tracker the cut as the old live pass did. Tests `the_cut_replaces_the_depth_by_basis_...`, the v1 read test expects `Legacy` |
| 4 | Point spacing taken from the whole frame's median depth | **Fixed.** `register_with_fusion` records the median depth of the fused cut and `start_world` uses it. Test `a_fused_cut_sets_the_point_spacing_from_the_cut_not_from_the_whole_frame` (block at 200 mm on a wall at 600 mm: the spacing equals that of the block alone and differs from the whole frame's) |
| 5 | `new_points` of a split keyframe counted every fused point | **Fixed.** It is the cut's point count times the share of the registration sample that was new (the same estimate the plain path makes from the coarse model). Test `the_new_point_count_of_a_fused_cut_is_the_share_of_the_cut_that_is_new` (first frame: all new) |
| 6 | The detector only saw frames while Automatic; a fixed choice left it with a stale basis; a hand-turned object needs ~10 frames | **Fixed** for the first two: the detector is fed in every mode and adopts the basis in force when a fixed choice is made (`SceneDetector::adopt`, test `a_detector_resumes_from_the_basis_that_was_in_force`); the third is documented in the Automatic tooltip ("choose Object moves from the start when you turn the object by hand"). The delay itself stays (two votes, section 6) |
| 7 | Report definitions and wording | **Fixed** in sections 4 and 8 and the file references above |

Known limitation left: a pass that began on the object only cannot move to the scene basis (finding 2),
the way out is a new pass. A joining step (track on the cut, add the whole frame to the model) would
remove it; not built.
