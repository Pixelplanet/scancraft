# Reject short laser-line pieces from marker detection (Cross Lines + Marker) — 2026-12-16

Branch: `agent/j-20261216-145835-7bbc` (base: `agent/integ-1216`).
Related issue: [`docs/open-issues.md`](../open-issues.md) §3.6.

## 1. Problem

In POP 4 Cross Lines + Marker (Dark preset: gain 3, 1900 µs laser / 1000 µs camera exposure, fill
LED ≥ 120), raw 1280×1024 IR pairs carry no depth; markers are detected per image (`detect_markers`
with `remove_thin_lines`, a 7×7 square opening; `min_peak = 25`, `min_contrast = 15`), triangulated
in stereo (1.5–8 mm diameter), and promoted to the map after 5 sightings (`merge_mm = 5`,
`NEWCOMER_MIN_SHIFT_MM = 1`).

On a sprayed metal shell with **no markers on the part**, the bottom passes' maps still held 26 / 13
false entries on the part (~97 / 5 frames placed up to 21 mm wrong, median 4 mm):

1. **Widened rim-step pieces:** every laser line crossing the ~1 mm rolled rim widens to 2–3.6 mm
   (10–18 px at 300 mm), peak **56–111 grey** (vs **162–255** for real stickers). Too short to be
   classified as a line (`major < 20.25 px`), too wide for the 7×7 opening, and below
   `CROSSING_MIN_PEAK = 200`; `remove_thin_lines` erases the entering/exiting thin line segments
   around the blob in `cleaned`, creating a clean dark ring around a false marker.
2. **Glue-lump offset segments:** a laser line segment on a 3–4 mm raised glue lump jumps laterally
   by parallax, disconnecting from the base line and reading as a 5–7 mm marker at laser-line
   brightness.
3. **Curved laser arcs on relief:** curved segments fail the straight thin-line ellipse test
   (`minor > 4.5 px` or `major < 20.25 px`) and survive as blobs.

A two-family promotion rule reduced 26 → 5 and 13 → 3 without losing real markers, but delayed real
markers by up to 329 frames and missed arcs seen by both families; it is not used here.

## 2. Rules & parameters

Both rules live in `DetectorConfig` with `#[serde(default)]` (all off in `DetectorConfig::default()`,
so non-laser rectified modes such as Full-field HD and legacy JSON configs are bit-for-bit
unchanged) and run as candidate filters without altering `cleaned`, `filled`, or the intensity
centroid in `measure()` — so every kept real sticker keeps the exact same centre (`0.000 px` shift).

### Rule A — Short line-piece continuation & on-line check (`detect.rs:526-795`)

Enabled by `DetectorConfig::reject_line_pieces` (only when `suppress_lines_px > 0`):

1. **Outward narrow-ridge probe (`continuing_line_arms`, `:526-715`):**
   - Samples 72 evenly spaced angles around the candidate's moment ellipse (`major`, `minor`,
     `angle`).
   - Quick rim attachment check immediately outside the rim (`r0 + 1..2 px`, adjusted by
     `0.5 * smooth_px` when blurred): requires brightness above threshold right at the rim, so an
     unrelated parallel laser line several pixels beside a real sticker fails at step 0.
   - Traces 12 px outward in 1 px steps, steering gently along the local bright ridge (allowing up
     to 60° bend over 12 px to follow curved laser arcs) while enforcing **strict ellipse
     exteriority** (`(u / (a + pad))² + (v / (b + pad))² > 1`) so rays on elongated oblique markers
     (up to 4–5:1 aspect ratio) can never enter the marker's own major-axis lobe.
   - Checks transverse narrowness at every step: both flanks must drop below half-height within
     `suppress_lines_px + 2` px (`≤ 5 px` each side for `r = 3`), distinguishing a narrow laser
     line from a bright surface or neighbouring marker.
   - Clusters contiguous angles with `≥ 8` valid narrow-ridge steps (at most 1 gap step) into
     distinct arms, recording median ridge peak (`arm_peak`) and discrete FWHM width (`arm_width`).
2. **Border fallback (`local_masked_line_peak`, `:720-758`):**
   - If an arm is truncated before 8 px by the image border, checks whether ≥ 3 pixels of
     `remove_thin_lines`'s `lines` mask fall inside the candidate's ellipse expanded by 2.5 px and
     measures their 75th-percentile original intensity.
3. **Keep / reject decision (`keep_laser_candidate`, `:770-810`):**
   - **0 arms & not on `lines`:** kept.
   - **1–2 arms:** kept only if `m.peak >= arm_peak + on_line_peak_margin` (real sticker far
     brighter than the crossing line), **or** `m.peak >= 220.0 && 2 * m.minor >= 1.9 * arm_width`
     (real saturated sticker crossed by a bright/saturated laser line, clearly wider than the line).
   - **3+ arms (line crossing):** rejected unless **both** `m.peak >= arm_peak + on_line_peak_margin`
     and `2 * m.minor >= 1.9 * arm_width` (drops crossings of diffuse, additive, and saturated
     lines while still sparing a wide bright real sticker that sits on a crossing of diffuse lines).
   - Runs on both Pass 1 (`cleaned`) and Pass 2 (`filled`, for additions and area replacements).

### Rule B — Per-preset image laser-line brightness plausibility (`detect.rs:474-518, 780-789`)

Enabled by `DetectorConfig::line_peak_margin > 0.0` (only when `suppress_lines_px > 0`):

- **`laser_line_level(orig, lines, w, h)`:** scans pixels in `lines` that are 1D cross-line local
  maxima (`v >= left && v >= right && (v > left || v > right)` or vertically) into a 256-bin
  histogram and takes the **75th percentile** (requires ≥ 30 ridge pixels; returns `None` when
  lasers are off, leaving detection untouched). Counting only cross-line ridge pixels makes the
  estimate independent of line width/Gaussian σ and insensitive to bright specular tails.
- Requires `m.peak >= (line_level + line_peak_margin).min(line_peak_ceiling)` (if
  `line_peak_ceiling > 0.0`).
- **Why these margins (from the §3.6 numbers):**
  - On Cross Lines + Dark (gain 3, 1900 µs, fill LED ≥ 120), false rim/lump/arc pieces measure
    **56–111 grey** while real stickers measure **162–255 grey** — a 51-grey gap (midpoint 136.5).
  - With `line_peak_margin = 50.0` and `line_peak_ceiling = 150.0`, any typical sprayed-shell
    `line_level` of 65–110 produces a threshold of `115–150`, clearing the entire 56–111 false
    range while `ceiling = 150.0` guarantees ≥ 12 grey headroom for every real 162–255 sticker even
    if bright surfaces push `line_level` to 255.
  - With `on_line_peak_margin = 45.0`, a 162 sticker on a 111 line still clears by +6 grey, while
    any rim piece on a 67–111 line fails.

### Per-preset table (`tracker.rs:119-248`, `scancraft-pipeline/src/lib.rs:1542-1551`)

| Mode / preset | `MarkerTrackerConfig` | `reject_line_pieces` | `on_line_peak_margin` | `line_peak_margin` | `line_peak_ceiling` |
| --- | --- | --- | --- | --- | --- |
| Full-field HD / VCSEL / Hybrid (rectified) | `default()` (raw overrides unused) | `false` | `0.0` | `0.0` | `0.0` |
| Cross Lines + **Dark** (gain 3, 1900 µs, fill ≥ 120) | `cross_lines_dark()` | `true` | `45.0` | `50.0` | `150.0` |
| Cross Lines + **General / Reflective** (gain 1, 950 µs, fill ≥ 120) | `default()` | `true` | `35.0` | `20.0` | `60.0` |
| Cross Lines + **Outdoor** (gain 1, 100 µs, fill 149) | `cross_lines_outdoor()` | `true` | `25.0` | `0.0` | `0.0` |
| Single Line (any preset; fill 38, dim speckled markers) | `single_line()` | `true` | `35.0` | `0.0` | `0.0` |

`scancraft_pipeline::marker_config(light, object)` selects the preset for `pipeline_with` (live app,
`--replay-pass`, `laser_frame_stats`, `laser_vs_revo`, `serial_step_bench`) and is also wired into
`apps/scancraft/examples/marker_map_replay.rs` and `apps/scancraft/examples/marker_vs_revo.rs`.

### Runtime A/B switch (`detect.rs:109-118`)

Setting **`SCANCRAFT_MARKER_LINE_PIECES=keep`** (case-insensitive) turns off both Rule A and Rule B
at runtime in `detect_markers`, restoring exact pre-change output for local A/B replay comparisons on
the owner's recordings without rebuilding.

## 3. Synthetic tests & before/after counts

Every new test explicitly verifies that the pre-change detector (`keep_line_pieces = true` / rules
off) fails the assertion, and passes with the rules on:

1. `detect::tests::rejects_widened_laser_line_pieces_at_rim_steps` (`detect.rs:1736`): two crossing
   laser families (peaks 85/92, σ 1.4), four two-sided widened rim-step pieces (peaks 60–110,
   2.0–3.6 mm at 300 mm), a one-sided shell-edge piece (peak 96), and a widened piece on a dim line
   below `LINE_MIN_EXCESS` (line 44, piece 72). Before: ≥ 4 false detections; after (both Rule A
   alone and full Dark preset): **0**.
2. `detect::tests::rejects_offset_line_segment_on_glue_lump` (`detect.rs:1780`): two crossing
   families (peaks 88/94) with a broken line and disconnected parallax-offset glue-lump segments
   (5–6.5 mm, peaks 96 / 108). Before: ≥ 2 false detections; after: **0**.
3. `detect::tests::rejects_curved_laser_arcs_on_relief` (`detect.rs:1803`): two crossing families
   plus a curved laser line with widened apex (peak 98) and a standalone curved relief arc (peak
   92). Before: false detections emitted; after: **0**.
4. `detect::tests::keeps_all_real_stickers_with_unchanged_centres_among_crossing_lines_and_false_pieces`
   (`detect.rs:1825`): 1280×1024 scene with crossing families, rim steps, glue lump, curved arc,
   and **10 real stickers** (3 mm & 6 mm, peaks 162–255: frontal, crossed on-centre and off-centre,
   at left/bottom image edges, 60° foreshortened 2:1, and 75° foreshortened 4:1). Before: > 10
   detections (includes false pieces); after: **exactly 10/10 real stickers, 0 false pieces, centre
   shift ≤ 0.05 px (0.000 px) on every sticker**.
5. `detect::tests::keeps_real_stickers_when_laser_lines_saturate_on_bright_surfaces`
   (`detect.rs:1895`): saturated 245–250 laser lines, a 95 rim piece, an uncrossed 162 sticker, and
   a saturated 250 sticker crossed by a 250 line. Before: ≥ 3 detections (includes rim piece);
   after: **2/2 real stickers kept (`≤ 0.05 px` centre shift), rim piece dropped**.
6. `detect::tests::runtime_switch_keep_disables_rules_and_serde_defaults_stay_off`
   (`detect.rs:1928`): verifies `SCANCRAFT_MARKER_LINE_PIECES=keep` parsing, exact parity between
   `keep` and rules-off config, and legacy `DetectorConfig` JSON deserialization with all new fields
   defaulting to off.
7. `detect::tests::speckled_dim_markers_need_the_blur` (`detect.rs:1338`, updated) &
   `tracker::tests::single_line_config_lowers_the_contrast_and_blurs_raw_pairs_only`
   (`tracker.rs:2320`, updated): verifies Single Line's dim speckled blurred markers still pass
   4/4 with `reject_line_pieces: true` and `line_peak_margin: 0.0`.
8. `tracker::tests::cross_lines_dark_rejects_rim_comb_and_glue_lump_while_tracking_real_markers`
   (`tracker.rs:2693`): 16-frame moving-scanner raw 1280×1024 stereo sequence (POP 4 blue
   geometry), 7 real stickers (4×6 mm + 3×3 mm, peaks 175–250, one crossed by a laser line) and 4
   false 3D sites on the marker-free part (2 rim steps, 1 glue lump, 1 curved relief arc):

| Synthetic sequence | Before (`SCANCRAFT_MARKER_LINE_PIECES=keep`) | After (rules on) |
| --- | --- | --- |
| `tracker::tests::cross_lines_dark_...` (16 frames, 7 real + 4 false sites) | det L=178 R=173, tri=173, **map=11** (4 false), fixed=16/16, max err 0.274 mm | det L=112 R=112, tri=112, **map=7** (0 false), fixed=16/16, max err **0.035 mm** |
| `examples/laser_stage_bench` (40 frames, 12+12 crossing lines + 8 discs, General) | frame 0/1/2 dots: 8 / **51** (43 false crossings) / 8; detect split 26.46 ms; 54 fused pts | frame 0/1/2 dots: 7 / **7** (0 false crossings) / 7; detect split **24.71 ms**; 57 fused pts |
| `tests/parallel_frames` (24 frames, Cross Lines + Marker, General) | seq == par pass | seq == par pass |
| `tests/laser_pose_led` (3 tests) & `tests/turntable_table_markers` (10 tests) | pass | pass |
| `scancraft-driver` simulator suite (62 tests) | pass | pass |

(Running `SCANCRAFT_MARKER_LINE_PIECES=keep cargo test --release -p scancraft-markers cross_lines_dark_rejects_rim_comb_and_glue_lump_while_tracking_real_markers` reproduced the exact pre-change counts `det L=178 R=173 tri=173 map=11` and failed the assertion as expected.)

## 4. Verification

`cargo test --release --no-fail-fast -p scancraft-markers -p scancraft-pipeline -p scancraft-slam`:

```text
     Running unittests src/lib.rs (target/release/deps/scancraft_markers-987827b2746e0768)
test result: ok. 80 passed; 0 failed; 1 ignored; 0 measured; 0 filtered out; finished in 6.82s
     Running unittests src/lib.rs (target/release/deps/scancraft_pipeline-86a8bac0006787fb)
test result: ok. 85 passed; 0 failed; 2 ignored; 0 measured; 0 filtered out; finished in 3.75s
     Running tests/global_marker_map.rs (target/release/deps/global_marker_map-41011b7a1d7aa49f)
test result: ok. 2 passed; 0 failed; 1 ignored; 0 measured; 0 filtered out; finished in 23.28s
     Running tests/laser_metro_prepared.rs (target/release/deps/laser_metro_prepared-866a534bb7523c4b)
test result: ok. 2 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.02s
     Running tests/laser_pose_led.rs (target/release/deps/laser_pose_led-b6b3358fcd45a810)
test result: ok. 3 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 1.03s
     Running tests/mock_turntable.rs (target/release/deps/mock_turntable-fc4945a03c7c161e)
test result: ok. 16 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 55.69s
     Running tests/parallel_frames.rs (target/release/deps/parallel_frames-8633a0d7a44bcba1)
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.55s
     Running tests/tracking_gates.rs (target/release/deps/tracking_gates-7d06d5d4d0947a58)
test result: ok. 9 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 112.13s
     Running tests/turntable_table_markers.rs (target/release/deps/turntable_table_markers-0fd5d703768d784f)
test result: ok. 10 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 21.85s
     Running unittests src/lib.rs (target/release/deps/scancraft_slam-5c9f12880843196e)
test result: ok. 100 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 9.33s
   Doc-tests scancraft_markers
test result: ok. 0 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s
   Doc-tests scancraft_pipeline
test result: ok. 0 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s
   Doc-tests scancraft_slam
test result: ok. 0 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s
```

`cargo test --release -p scancraft-driver`:

```text
     Running unittests src/lib.rs (target/release/deps/scancraft_driver-cba739576ef19576)
test result: ok. 62 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 7.23s
   Doc-tests scancraft_driver
test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.02s
```

`cargo test --release -p scancraft --bin scancraft -- --skip discovery`:

```text
     Running unittests src/main.rs (target/release/deps/scancraft-bf50d15819dd30b9)
test result: ok. 669 passed; 0 failed; 28 ignored; 0 measured; 2 filtered out; finished in 201.33s
```

## 5. What only the owner's recordings can show

The owner's private recordings are not in this sandbox. Local A/B replay across all 9 recordings
(default vs `SCANCRAFT_MARKER_LINE_PIECES=keep`) is needed to verify:

1. **False-entry reduction on the sprayed metal shell:** confirm the 26 / 13 false entries on the
   two bottom Dark-preset passes (rim comb, glue lumps, curved arcs) and the ~97 / 5 wrong-pose
   frames drop to near zero, and check whether the single flat lighter patch (thin spray / residue)
   is rejected or still bright enough to survive.
2. **Zero real-marker loss or delay across all 9 recordings:** confirm every real marker across
   Dark, General, and Single Line passes is still detected on the same frames without delay (in
   particular, check General's conservative `line_peak_ceiling = 60.0` if any older fill-LED-60
   recording is included in the 9-recording set, and check oblique right-camera markers crossed by a
   bright laser line).
3. **Grey detected-only circles in Camera View (§3.5) and Make Solid glue-site guard (§3.6):**
   confirm the preview noise drops alongside the rejected blobs; Make Solid's handling of any
   remaining non-marker bright patch stays separate.
