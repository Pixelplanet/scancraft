# The simulator sends real-looking Hybrid HD pictures (2026-12-29)

Branch `agent/j-20261229-091822-14a4` (base `agent/next-1230`, 1e6d8602). Code:
`crates/scancraft-driver/src/mock/mock_hybrid.rs` (new), small hooks in
`crates/scancraft-driver/src/mock.rs`. Tests: `mock_hybrid.rs`'s own test module,
`mock.rs::mode_hash_tests`, `crates/scancraft-pipeline/tests/mock_hybrid.rs` (new).

## Checklist

- [x] 1. Virtual projector fixed to the simulated scanner, between the two cameras; both cameras see the same dot and stripe on the same point
- [x] 2. Dots: fixed random pattern without repeats, 2-4 camera pixels wide; stripes: sine, ~14 camera px period at 300 mm, four quarter-period steps in the order and sign `PhaseMap::from_images` expects
- [x] 3. Brightness like the real pictures: black level ~17 grey, stripe swing on ordinary/bright/dark/slanted surface, light noise fixed per frame number; no pattern where the projector does not reach (swing tuned to the real pictures' ~17 grey, not the brief's ~6 grey — see section 3, deviation)
- [x] 4. `scan_frame` in Hybrid HD fills `ir` and `fringes`; `MockMotion` option for the stripes showing the scene N ms before the dots (off by default); marker stickers stay visible
- [x] 5. Recordings keep the stripes (`encode_main_record`, `decode_recording`); older recordings still open
- [x] 6. Tests in `scancraft-driver` and `scancraft-pipeline/tests`, each failing with the old pictures (verified in a base worktree, section 4)
- [x] a. Depth from the pictures vs the simulator's own depth (turntable, handheld, desk): >= 85 % filled, half within 0.15 mm, 95 % within 0.6 mm — measured 85.9/89.1/86.4 % filled, medians 0.10/0.05/0.11 mm, 95 % within 0.40/0.17/0.47 mm
- [x] b. Full turntable turn in Hybrid HD with Color and with Feature: no lost picture, turn within 1 % of the truth — 181 of 181 pictures, turn within 0.03 %, both tracking modes
- [x] c. All other modes send the same pictures as before, bit for bit — pinned per-mode hashes from the base code, all match
- [x] d. Drawing one Hybrid HD picture takes at most 1.6x as long as before — measured 1.02-1.06x back to back
- [x] Final checks: driver 81+1, hybrid 12, pipeline 243, app 1311+1 passed, 0 failed; `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` exit 0
- [x] App/pipeline tests that now see different pictures: all pass unchanged (section 5)
- [x] Session line in AGENTS.md

## 1. The problem

The real scanner in Hybrid HD projects a dot pattern and then four phase-shifted stripe
patterns: each frame holds one dot pair (`SensorFrame::ir`) and four stripe pairs
(`SensorFrame::fringes`), and `scancraft-hybrid` works the depth out from them. The simulator
sent a plainly shaded infrared pair without any pattern and no stripes, so host stereo had
almost nothing to match on: a turntable pass in Hybrid HD lagged about 20 % behind the true
turn and was lost after about 24 pictures, while the same pass read with the simulator's own
depth tracked 52 of 52 pictures.

## 2. What was built

`mock_hybrid.rs` renders Hybrid HD frames from a virtual projector fixed to the simulated
scanner, between the two cameras (baseline/2, the cameras' intrinsics):

- **One trace per camera ray.** `render_camera` traces each camera's rays once and reuses every
  hit for that camera's dot image and all four stripe images; one extra pass traces the
  projector's own depth map, which the shadow test samples. The two cameras render concurrently
  (`std::thread::scope`); every pixel depends only on shared read-only data, so the pictures are
  bit-identical to a sequential render.
- **Dots.** A fixed random pattern (hashed cells, an eighth of the cells empty, one dot of
  radius 0.9-1.6 projector px per cell), rasterized once per image size at 4 samples per pixel
  with a smooth ~1 px edge and sampled bilinearly — the smooth edge matters: a nearest-sampled
  table aliased between the two cameras and the census fine match rejected the frames.
- **Stripes.** Sine over the projector column, period 14 px (`STRIPE_PERIOD_PX`), phase offset
  0.7 so the pattern does not align with the pixel grid, four steps rendered as
  `I_k = A + B cos(theta + k pi/2)` — exactly the order and sign `PhaseMap::from_images`
  expects (verified against the real consumer, section 4).
- **Brightness.** Black level 17 grey; ambient `albedo * (0.05 + 0.15 * key)` with the same
  world-fixed key light `shade_ir` uses; dot peak 160 grey scaled by albedo and incidence;
  stripe swing `48 * (albedo/255)^1.15 * cos_incidence` capped at 48; light noise +/-0.2 grey
  from one mixed hash per pixel, an 11-bit window per image, fixed per frame number. Where the
  projector does not reach (behind another surface, outside its picture, facing away), no
  pattern — only ambient and noise. Marker stickers stay flat bright (250) in the dot and all
  stripe pictures, as in the other modes.
- **Gap option.** `MockMotion::hybrid_fringe_gap_ms` (default 0, off): the stripes are rendered
  from the camera and scene `gap` ms earlier (`scan_view_at` takes fractional steps, bit-identical
  at whole steps), the dots from the current instant.
- **Recordings.** Hybrid frames record as version 2 (flag 8, the stripe images after the IMU
  sample); `decode_main` accepts versions 1 and 2, so older recordings still open.

Hooks in `mock.rs`: the Hybrid HD branch of `scan_frame`, `scan_view_at`/`step_at_time`,
`MockMotion::hybrid_fringe_gap_ms` (also in `recording_info`), `MockDevice::scan_hybrid_lit`
(test helper: the pixels lit by the projector and visible from both cameras), the record
version 2 write/read.

## 3. Measurements

All on the simulator scenes, Linux, release build. "Old pictures" = the base code 1e6d8602.

### a. Depth from the pictures vs the simulator's own depth

Judged on surface both cameras and the projector see (`scan_hybrid_lit`), more than 3 px from a
depth edge or silhouette, inside the 200-600 mm window, `HybridParams::default()`:

| Scene | Filled | Median error | p95 | Within 0.15 mm | Within 0.6 mm |
| --- | --- | --- | --- | --- | --- |
| Turntable | 85.9 % (845 204 px) | 0.100 mm | 0.400 mm | 66.2 % | 98.7 % |
| Handheld | 89.1 % (384 224 px) | 0.050 mm | 0.170 mm | 93.0 % | 100 % |
| Desk | 86.4 % (863 640 px) | 0.110 mm | 0.470 mm | 60.9 % | 97.6 % |

Targets: >= 85 % filled, half within 0.15 mm, 95 % within 0.6 mm — all met. With the old
pictures the same test fills 8.7 % (turntable, judged on the whole surface; median 1.16 mm,
p95 19.6 mm); an earlier baseline run measured handheld 19.9 % and desk 5.8 % filled.

The remaining unfilled pixels are structural, not pattern quality: the matcher's image-border
margin (~4 % of judged pixels), the census prior against the full sweep (~5 %), and the
speckle_window 200 filter.

### b. A full turntable turn in Hybrid HD

181 frames at 2 deg per frame (360 deg), `pipeline_for` + `Tracker`, truth from
`MockDevice::scan_truth`:

| Tracking | Tracked | Lost | Skipped | Measured turn | Max pose error |
| --- | --- | --- | --- | --- | --- |
| Feature | 181 | 0 | 0 | 359.9 of 360.0 deg (ratio 1.000) | 0.28 deg |
| Color | 181 | 0 | 0 | 360.1 of 360.0 deg (ratio 1.000) | 0.51 deg |

Old pictures, same test: Feature 23 tracked, 158 lost, turn 35.5 of 360 deg, max pose error
63.65 deg (Color 15 tracked, 166 lost in the earlier run) — the brief's symptoms reproduced
exactly. Goal (b) holds, so no tracking change was needed or made.

### c. Every other mode bit for bit

`mock.rs::mode_hash_tests` pins FNV-1a hashes of frames 1-3 for ten non-hybrid mode
configurations (depth, left/right IR, colour, dots) and for three Hybrid HD configurations
(depth, colour only), all measured on the base code 1e6d8602 before the change. The test passes
on the new code; a full diff of the hash dumps (13 configurations x 3 frames) shows only the
nine Hybrid HD IR/stripe lines changed — all 30 non-hybrid lines and the Hybrid HD depth and
colour lines are bit-identical. The test passes on the old code too, by design: it pins that
the other modes did not move. (Linux only, like the existing `scene_hash_tests`: Windows'
`sin`/`cos` round some samples differently.)

### d. Draw time

Back-to-back A/B of the same timing example on the base worktree and the new code, two pairs,
median of 5 frames each, Hybrid HD turntable frame (`scan_frame` whole):

| Configuration | Base | New | Ratio |
| --- | --- | --- | --- |
| Hybrid HD + Feature | 80.9 / 82.0 ms | 85.4 / 83.3 ms | 1.06 / 1.02 |
| Hybrid HD + Color | 119.8 / 120.2 ms | 124.2 / 121.5 ms | 1.04 / 1.01 |

Limit 1.6x — met at about 1.02-1.06x. A single-threaded first version measured 1.7x (over the
limit), which is why the two camera passes render concurrently; each camera ray is still traced
once and reused for all of that camera's pictures, plus one projector depth pass.

### Deviation from the brief: the stripe swing

The brief asked for a swing of about 6 grey on ordinary surface, up to 20 on bright. Measured
during tuning: with a ~6 grey swing the four-step phase read from u8 images is too noisy —
median depth error 0.28 mm at 330 mm even with zero added noise, against the 0.15 mm target of
goal (a). `docs/protocol/hybrid.md` section 3 records the real scanner's mean 4-step modulation
as about 0.2 grey during warm-up and **about 17 grey once the projector is lit**. The swing is
therefore tuned to the real pictures: `48 * (albedo/255)^1.15 * cos_incidence`, capped at 48.
Measured on the turntable scene (driver test): lit-pixel median modulation 17.36 grey; bright
albedo (vase, 195) median 24.82 vs dark (table, 120) 17.61; slanted (cos < 0.3) median 7.38 vs
facing (cos > 0.7) 18.67; background exactly 17.000 grey over 180 123 px (the old plain shading
sat at 16); visible-but-unlit pixels (29 148) mean modulation 0.000, max 0.71 — no pattern in
the projector's shadow.

## 4. Tests and what they pin

`crates/scancraft-driver/src/mock/mock_hybrid.rs` (test module), all passing:

- `hybrid_frames_carry_a_dot_pair_and_four_stripe_pairs` — dot pair with both cameras, 4+4
  stripe pairs at 640x512, depth kept as truth; other modes send no stripes.
- `marker_stickers_stay_bright_in_the_dot_and_stripe_pictures` — the >= 240 px sets of all four
  stripe steps are identical and contained in the dot picture's bright set (a stripe picture
  never reaches 240 on an ordinary surface, so its bright pixels are the stickers).
- `the_background_sits_at_the_black_level_and_the_noise_is_fixed_per_frame` — background mean
  in [16.5, 17.5] (old code: 16.0); same frame number renders identical bytes; the next frame
  of a static scene differs in IR (noise) but not in depth.
- `a_recording_keeps_the_stripes_and_older_recordings_still_open` — version 2 round trip keeps
  every stripe byte and the frame times; a version 1 record written the old way (no stripes, no
  right image) still opens.
- `the_stripe_phase_is_the_projector_column_phase` — feeds the four left stripe images to the
  real `PhaseMap::from_images` and compares per pixel against the projector column of the traced
  hit: 295 866 of 295 866 judged pixels within 0.2 rad (worst 0.102), modulation within
  tolerance (worst 0.87 grey). Pins the order, sign, period and phase offset against the real
  consumer.
- `no_pattern_where_the_projector_does_not_reach_and_less_on_dark_and_slanted_surface` — the
  brightness/occlusion numbers of section 3.
- `the_dots_are_a_fixed_pattern_of_small_spots` — 15 587 spots, median half-max diameter
  2.52 px (p5 1.85, p95 3.95), and a second rasterization is byte-identical (fixed pattern).

`crates/scancraft-driver/src/mock.rs::mode_hash_tests` — goal (c), section 3.

`crates/scancraft-pipeline/tests/mock_hybrid.rs` (5 tests): goal (a) on the three scenes; goal
(b) Feature and Color; the gap semantics; the gap's effect on the host's movement measure;
exact replay (a decoded frame gives byte-identical depth to the live one).

**Verified failing with the old pictures.** In a base worktree (1e6d8602) with a small API shim
(the new `MockMotion` field and `scan_hybrid_lit`, which reports every pixel lit — the old code
has no projector) so the tests compile against the old picture rendering: all four public-API
driver tests fail (no stripe pairs; background at 16 grey) and all five pipeline tests fail
(goal a: 8.7 % filled; goal b: 158 lost of 181, turn 35.5 of 360 deg; gap tests and replay: no
stripes). The three internal driver tests (phase, occlusion, dots) exercise the new projector
internals and cannot compile on the old code; the public-API tests cover the fail-on-old
requirement for every behavior they pin.

**The gap and the movement measure.** The gap option itself is exact: with a 66 ms gap (one
frame period) frame 30's stripes match frame 29's same-instant stripes to the noise floor
(mean abs byte difference 0.058) and differ from frame 30's same-instant stripes (0.777); a
30 ms gap (the real scanner's ~30 ms) lands between (0.464 / 0.371); the dot pair is
byte-identical across gaps. The host's `Movement::shift_px` compares stripe phases against the
dot disparity and responds to disparity change at a fixed pixel: on the mock's pure orbit and
turntable turn that change is tiny, so the measure stays at 0.005-0.01 px with or without a gap
(measured on the turn: 0.0071 / 0.0097 / 0.0075 px for 0/66/132 ms). With `MockSway`'s distance
oscillation (60 mm, period 40 frames) the gap shows linearly: 0.0049 px same instant, -0.672 px
one frame earlier, -1.474 px two frames (sign follows the sway direction). The real scanner's
~6 px disagreement comes from handheld translation changing depth; the mock's orbit about its
look-at point does not. This is a property of the measure and the scene motion, not of the
pictures; nothing outside the simulator was changed.

## 5. Tests that see different pictures now

Every app and pipeline test that scans in Hybrid HD on the simulator was run, and all pass
unchanged — no test was modified:

- `crates/scancraft-pipeline/tests/cross_lines_feature.rs`: 8 passed, 1 ignored, including
  `a_round_unmarked_part_is_not_placed_wrongly_more_often_than_hybrid_feature` (the comparison
  against Hybrid HD + Feature still holds with the better pictures).
- App `track_again` tests: 70 passed, 4 ignored. `only_object`: 45 passed. `check_pass`:
  39 passed. `live_ai`: 62 passed, 13 ignored.
- Full suites (final checks): `scancraft-driver` 81 lib + 1 integration passed; `
  scancraft-hybrid` 12 passed, 1 ignored (crate untouched); `scancraft-pipeline` 243 passed,
  0 failed across all test binaries; `scancraft` (app) 1311 passed + 1 e2e, 0 failed,
  42 ignored; `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` exit 0
  (needed `mingw-w64` installed for `zstd-sys`).

## 6. Open

- No real scanner was used; everything above is simulator measurement. A live Hybrid HD run
  against the real pictures remains the owner's check.
- The stripe swing deviates from the brief's ~6 grey (section 3, deviation) — tuned to the real
  pictures' ~17 grey because 6 grey cannot meet goal (a).
- The movement measure stays silent on pure orbit/turn scenes even with a gap (section 4); if a
  test ever needs the gap to move the measure, the scene needs a depth-changing motion
  (`MockSway` distance), not a pattern change.
- The pinned hashes are Linux measurements; on Windows the hash tests are ignored, as the
  existing `scene_hash_tests` are.
