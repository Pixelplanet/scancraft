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

## 2. Rules & parameters (state after the review round, §6)

Everything lives in `DetectorConfig` (all off in `DetectorConfig::default()` and `#[serde(default)]`,
so old configs and every rectified mode detect as before) and runs as candidate filters: `cleaned`,
`filled` and the intensity centroid of `measure()` are not touched, so a kept sticker keeps its centre
exactly (0.000 px in the tests).

**On for Cross Lines + Dark only** (`MarkerTrackerConfig::cross_lines_dark()`, where the diagnosis
was made). `General`, `Reflective`, `Outdoor`, `Single Line`, `Parallel Lines` and the rectified
modes get `MarkerTrackerConfig::default()` / `single_line()` with every `raw_*` line-piece field off,
which is the detector as it was before this change (pinned by `tests/line_pieces_off_pinned.rs`, §3).

### Rule A: short line-piece continuation / on-line (`continuing_line_arms`, `local_masked_line_peak`)

Only with `reject_line_pieces`. The candidate's moment ellipse is probed outward (72 angles, 12 px,
following a gentle curve, strictly outside the ellipse, flanks must fall under half height within
`suppress_lines_px + 2` px = a narrow ridge); contiguous valid angles form arms with a median ridge
peak and width. If no arm can be traced (image border), the `lines` mask under the ellipse (+2.5 px)
gives the local line peak.
- 1-2 arms (or on a line): kept if `peak >= arm_peak + on_line_peak_margin` (45: a 162 sticker on a
  111 line clears it by 6) or `peak >= saturated_min_peak` (220) and the minor diameter is
  `>= saturated_width_ratio` (1.9) x the line width;
- 3+ arms (a crossing): kept only if brighter by the margin *and* wide enough.

### Rule B: image laser line level (`laser_line_level`)

Only with `line_peak_margin > 0`. The 75th percentile of the cross-line ridge pixels of `lines`
(needs 30 pixels, else the rule is silent). Required: `peak >= min(level + line_peak_margin (50),
line_peak_ceiling (150))`. The ceiling keeps the dimmest diagnosed sticker (162) 12 grey above the
requirement however bright the lines are.

### Rule C: round with a dark ring, >= 1.3x the local line level (review M2, never rejects)

A candidate that A or B would reject is **kept** when (`DetectorConfig::round_keep_*`)
- it is round: minor/major >= `round_keep_min_roundness` (0.7; a widened line piece is stretched
  along its line, the synthetic rim pieces are 0.73-0.85 only because they were drawn so);
- the ring round it is dark: 72 samples 2.5 px outside the moment ellipse all under
  `background + round_keep_ring_level (0.4) x contrast` (the region itself is cut at 0.5);
- its peak is `>= round_keep_ratio (1.3)` x the local line level = the largest of the continuing
  arms' peak, the lines under it and the image's line level.

The peak A, B and C use is the larger of the candidate's own and the brightest pixel of the
line-filled image inside its ellipse (`rule_peak`): a sticker about as wide as the 7 px opening (a
1.5-1.6 mm sticker is 7.4-8 px) is eroded in the opened image and measured ~100 for a real 220, and
was rejected by rule B before (found in the sweep below). The original image is not used: a line
piece on a bright line would take the line's peak (a test with 250-grey lines caught that).

A larger region found on the line-filled image at the place of a piece the first pass kept now
replaces it without being judged again (before: judged, so a rejected oblique sticker stayed a
cut-down piece: area 49 and peak 45 reported for a sticker of area 83 and peak 130).

**Where the numbers come from.** Rule A/B margins from the brief's summary (false pieces 56-111,
stickers 162-255), not from measured line levels of each recording. Rule C's 1.3 is the brief's.
The owner's recordings must set them (`marker_line_pieces_replay`, §5). Known limits:
- a sticker under ~1.3x the lines around it is a line piece as far as grey levels go (peak 120
  next to lines at 100-160; a sticker of 165 crossed by a line of 160);
- a 1.5-2 mm sticker with a line through its middle loses its core under the line; the old
  detector gives a piece of grey 40-70 for it, so the rules cannot guarantee it;
- very oblique stickers (> ~65 degrees, roundness < 0.7) are not rescued by C, they go through A and B
  (oblique 60 and 75 degree stickers of peak 170-185 on lines of 82-94 are kept: tests).

### Per-preset table

| Mode / preset | `MarkerTrackerConfig` | A | B margin / ceiling | C |
| --- | --- | --- | --- | --- |
| Cross Lines + **Dark** | `cross_lines_dark()` | on, margin 45 | 50 / 150 | 1.3 |
| Cross Lines + General / Reflective / Outdoor | `default()` | off | off | off |
| Single Line (any preset) | `single_line()` | off | off | off |
| Parallel Lines, Full-field HD, VCSEL, Hybrid | `default()` | off | off | off |

`scancraft_pipeline::marker_config(light, object, line_pieces)` makes the choice; `line_pieces` comes
from the pass (§2.2).

### 2.1 Switch `SCANCRAFT_MARKER_LINE_PIECES` (read once per process, `OnceLock`)

- `keep`: the rules are off for everything (detector and pipeline), also for passes captured with them;
- `on`: the rules are on for Cross Lines + Dark passes captured without them (old recordings);
- unset (or any other value): the pass's own setting decides.

### 2.2 Versioning (review M3)

- Optional pass field `marker_line_pieces` (`PassMeta::marker_line_pieces`, like
  `dense_marker_fusion`): new Cross Lines + Dark passes get it (unless `keep` is set), imported and
  older passes do not, and keep detecting as before when continued, rebuilt or replayed.
- `capture.json`: every session's `settings.marker_line_pieces` = `{enabled, requested, env,
  reject_line_pieces, on_line_peak_margin, line_peak_margin, line_peak_ceiling, round_keep_ratio,
  round_keep_min_roundness, round_keep_ring_level}` (the environment value is the raw string or null).
- `--replay-pass` and the replay tools use the session's `enabled` (a session without the key = off);
  the environment switch overrides as in 2.1.

## 3. Tests and numbers

**How "fails before" was shown (L3, corrected).** The first build said the pre-change detector fails
every new test; it was run with the switch, i.e. the new code with the rules turned off, not on the old
commit. That is the same code path minus the rules, and says nothing about drift in the rest of the
detector. Now:
- `tests/line_pieces_off_pinned.rs` pins the detections of 7 synthetic laser scenes x 2 raw-pair
  detector settings (14 runs; per marker centre, area, axes, peak, contrast) as written by the detector of **commit
  `99cef95`** (checked out in a separate worktree, the fixture
  `tests/fixtures/line_pieces_off_detections.txt` written there with
  `WRITE_LINE_PIECES_FIXTURE=1`). The current code with the rules off reproduces all of it: General
  and Single Line behaviour is identical (M1). The scenes include a General-like image (lines of 64,
  stickers of 58 uncrossed and crossed, one of 120, 140) and a Single Line-like one (dim blurred
  stickers with a crossing line).
- The rejection tests (rim steps, glue lumps, arcs, sequence) compare the rules on with the rules off
  of the same code (`rules_off`), plus the pinned old-commit output for the unchanged part. For the
  new Rule C / `rule_peak` tests, "fails before" was shown by switching the exact piece off: without
  Rule C the matrix test loses the 8 stickers it keeps now (asserted: at least 6), and with `rule_peak` replaced by the
  candidate's own peak the 8 px disc of grey 220 is rejected again (checked once by hand, §6).

| Test (all in `scancraft-markers` unless noted) | What it proves |
| --- | --- |
| `detect::rejects_widened_laser_line_pieces_at_rim_steps`, `rejects_offset_line_segment_on_glue_lump`, `rejects_curved_laser_arcs_on_relief` | rule A (alone for rim steps) and B reject the three diagnosed shapes, Rule C does not rescue them |
| `detect::keeps_all_real_stickers_with_unchanged_centres_among_crossing_lines_and_false_pieces` | 10 real stickers (3 / 6 mm, 162-255, crossed, edge, 60 / 75 degrees) kept at the old centre (<= 0.05 px), false pieces gone |
| `detect::keeps_real_stickers_when_laser_lines_saturate_on_bright_surfaces` | saturated 250 lines, rim piece 95 dropped, stickers 162 and 250 (crossed) kept |
| `detect::small_dim_round_stickers_are_kept_next_to_lines_crossed_or_not` (M2) | 105 cases: 1.5 / 2 / 3 mm, sharp and blurred, grey 120-255, lines 85-160, crossed or not: every old detection of a sticker >= 1.35x the lines is kept at the same centre, no extra ones; 8 of them need Rule C |
| `detect::a_soft_halo_round_a_sticker_does_not_make_it_a_line_piece` (M2, L1) | stickers with a soft halo (35 % of the contrast at the rim, a fainter skirt beyond), crossed and not |
| `detect::rule_b_alone_drops_an_isolated_lump_and_keeps_a_bright_sticker` (L1) | Rule B without A and C |
| `detect::a_small_round_sticker_found_only_on_the_filled_image_is_kept_by_the_round_rule` (L1) | the "added" branch of the filled pass |
| `detect::an_oblique_sticker_cut_down_by_the_opening_is_replaced_by_its_full_region` (L1) | the replacement branch of the filled pass |
| `detect::environment_keep_switches_the_rules_off_in_detect_markers` (L1) | the environment path of `detect_markers`, in child processes with the variable unset, `keep`, `KEEP`, `on` |
| `detect::keep_switch_restores_the_rules_off_detections`, `runtime_switch_values_parse_and_serde_defaults_stay_off` | the switch argument and parsing; old JSON configs read with the rules off |
| `detect::the_rule_comparison_names_the_old_detections_the_new_rules_lost`, `the_trace_lists_rejected_candidates_with_their_rule` | the measuring API behind the replay example |
| `tracker::cross_lines_dark_rejects_rim_comb_and_glue_lump_while_tracking_real_markers` | 16-frame raw stereo sequence: before (rules off) det L=178 R=173, map 11 (4 false), max error 0.274 mm; after det 112 / 112, map 7, 0.035 mm |
| `tracker::only_cross_lines_dark_gives_a_raw_pair_the_line_piece_rules` (M1) | default / Single Line detector settings have no rule field set at 640 and 1280 px, Dark has all; configs saved before the rules read as off |
| `tracker::single_line_config_lowers_the_contrast_and_blurs_raw_pairs_only` | Single Line unchanged |
| `scancraft-pipeline` `single_line_gets_the_dim_marker_settings`, `the_line_piece_setting_of_a_pass_is_recorded_and_read_back` | which preset gets the rules; record round trip; a pass without the key = off |
| `scancraft` `project::the_marker_line_pieces_flag_is_saved_and_old_files_have_none`, `a_new_pass_has_the_line_piece_rules_only_for_cross_lines_dark` | the pass field |
| `scancraft` `replay::a_session_replays_with_the_line_piece_rules_it_ran_with_and_an_old_one_without` | old session (no key) replays with `cross_lines_dark().without_line_pieces()`, i.e. the old detections |

## 4. Verification (after the review round)

`cargo test --release --no-fail-fast -p scancraft-markers -p scancraft-pipeline -p scancraft-slam`
(Linux sandbox, 6 cores):

```text
scancraft_markers lib:            test result: ok. 90 passed; 0 failed; 2 ignored; finished in 26.11s
tests/line_pieces_off_pinned.rs:  test result: ok. 1 passed; 0 failed; 0 ignored
scancraft_pipeline lib:           test result: ok. 86 passed; 0 failed; 2 ignored; finished in 4.19s
tests/global_marker_map.rs:       ok. 2 passed; 0 failed; 1 ignored
tests/laser_metro_prepared.rs:    ok. 2 passed
tests/laser_pose_led.rs:          ok. 3 passed
tests/mock_turntable.rs:          ok. 16 passed; finished in 66.76s
tests/parallel_frames.rs:         ok. 1 passed
tests/tracking_gates.rs:          ok. 9 passed; finished in 140.42s
tests/turntable_table_markers.rs: ok. 10 passed
scancraft_slam lib:               test result: ok. 100 passed; 0 failed
doc-tests (3 crates):             ok. 0 passed
```

`cargo test --release -p scancraft --bin scancraft -- --skip discovery`: **not clean in this
sandbox, and not because of this change.** Three full runs gave 670 passed / 2 failed,
669 / 3 and 667 / 5 (`--test-threads=3`); every failure is `app.rs:15694` "timed out waiting for
frames to be tracked: Capture ended: the scanner stopped sending frames", a different set each time,
and each failing test passes alone (e.g. `a_freshly_scanned_pass_never_shows_an_unexplained_status_dot`,
`review_clean_preview_has_relief`, `several_passes_with_different_settings_are_kept_apart`,
`staged_recordings_that_could_not_be_moved_are_kept_until_a_save_moves_them`,
`a_save_then_continue_in_the_same_pass_appends_a_session_and_keeps_every_row`: 1.4-5.5 s). The same
suite on the previous head `e29b906` (before this round, own build) gave 666 passed / 3 failed with the
same timeout in `a_freshly_scanned_pass_never_shows_an_unexplained_status_dot`,
`continue_pass_locates_a_feature_pass_on_its_surface_before_it_fuses` and
`review_continued_colour_preserves_each_image_and_pose`. The first build's report had 669 / 0 on
another machine. The tests added here pass in the full run:
`project::the_marker_line_pieces_flag_is_saved_and_old_files_have_none`,
`project::a_new_pass_has_the_line_piece_rules_only_for_cross_lines_dark`,
`replay::a_session_replays_with_the_line_piece_rules_it_ran_with_and_an_old_one_without` (also run
alone: 3 passed).

Numbers moved by the review (M1): `examples/laser_stage_bench` (General, 40 frames) dots per frame
are 8 / **51** / 8 again (the first build's 8 / 7 / 8 came from rules that now do not run for
General); the 43 false line crossings of frame 1 are not removed there. That is the price of keeping
General exactly as before until a measured General recording says which margins are safe.

## 5. What only the owner's recordings can show

Run `cargo run --release -p scancraft --example marker_line_pieces_replay -- <pass dir> --csv out.csv`
on each of the 9 recordings (compressed or plain `raw.bin`), then `marker_map_replay` for the map
entries. Per frame and camera it prints the laser line level and line pixel count, every accepted
marker under the new rules (peak, size in px and mm at 300 mm, roundness, ring dark or not), every
candidate a rule rejected with the rule and numbers, the candidates Rule C kept that a rule would have
dropped (`rescued`), and the old detections the new rules lost (`LOST`); at the end the distribution of
the line levels and of the peaks of accepted / rejected / rescued / lost candidates. Margins can be
changed on the command line (`--line-margin`, `--ceiling`, `--on-line-margin`, `--round-ratio`,
`--roundness`, `--ring`) to tune them without rebuilding. Not run on a recording here (none exists in
the sandbox); the comparison it prints is the library function `compare_rules`, tested on synthetic
images, and the example compiles.

1. **False-entry reduction on the sprayed shell:** the 26 / 13 entries and ~97 / 5 wrong-pose frames
   should drop; the single lighter patch is open.
2. **No real marker lost or delayed, on all 9:** the `LOST` lines must be false pieces; compare the
   lowest accepted peak with the line level of the same frames. Real stickers measure 162-255 on
   Dark per the diagnosis; check that no sticker of the 1.5 mm / 2 mm kind sits near 1.3x the line
   level, and set the margins from the printed line level distribution.
3. **General / Outdoor / Single Line:** no rule runs there now. If a General recording shows the
   same false pieces, its margins have to be measured (the first build's General numbers 20 / 60
   were invented).
4. **Grey detected-only circles (§3.5) and Make Solid's glue-site guard (§3.6)** are separate.

## 6. Review (2026-12-16, branch `agent/j-20261216-161942-bc6a`, findings of the independent review)

The review's findings were treated as claims and checked.

| Finding | Verdict | What was done |
| --- | --- | --- |
| **M1** invented General thresholds can drop real markers | **True.** `default()` ran rules B (floor 60) and A (35); a General sticker of 58 next to lines of 64 was found before and rejected after. | All raw rules are off by default; only `cross_lines_dark()` turns them on. `cross_lines_outdoor()` removed. Pinned: `tests/line_pieces_off_pinned.rs` (detections written by the detector of `99cef95`, incl. a General-like scene with a 58 sticker next to 64 lines) and `only_cross_lines_dark_gives_a_raw_pair_the_line_piece_rules`. |
| **M2** fixed ceiling and tight margins drop dim / small stickers | **True**, and worse than the review measured: a sticker of 8 px (1.6 mm) and grey 220 was rejected because the opened image eroded its peak to ~100. | Rule C (round + dark ring + >= 1.3x the local line level keeps whatever A / B say), `rule_peak` (the larger of the opened peak and the line-filled peak inside the ellipse), every margin a config field with a comment on its origin, the tests listed in §3, the replay example. The marginal oblique piece: the filled-image replacement is no longer judged again. |
| **M3** replay of existing passes changes | **True.** | Pass field `marker_line_pieces`, session record in `capture.json`, `--replay-pass` uses the session setting, env value recorded, see 2.2. |
| **L1** test gaps | **True** except: the claim that the pass-2 replacement "same centre" holds only for pass 1 was real, an oblique sticker came out as a cut-down piece (area 49, peak 45 for 83 / 130). | Env path test (child processes), Rule B alone, filled-pass added branch, filled-pass replacement (changed as above), soft-halo stickers, Single Line (pinned unchanged; its rules are off, so the 35 margin question disappears). |
| **L2** env read on every call | True | `OnceLock` (`line_pieces_env`), test seam `detect_markers_inner(.., keep, trace)`. |
| **L3** stale line references, "fails before" shown with the switch | True | References removed from the report (functions named instead); how it was shown: §3. |
| **L4** doc says "off for the other modes" | True | Docs and comments corrected: on for Cross Lines + Dark only. |

Found on the way (not in the review): the `rule_peak` erosion above; with the original `orig`-image peak
as a first fix a 95 rim piece on a 250 line passed, so the line-filled image is used
(`keeps_real_stickers_when_laser_lines_saturate_on_bright_surfaces` caught it); rule A's two
constants (`220`, `1.9`) are now fields (`saturated_min_peak`, `saturated_width_ratio`). With
`rule_peak` replaced by the candidate's own peak, four tests fail (oblique replacement, soft halo,
rule comparison, the small / dim matrix), which shows the tests bite.

Assumptions: the diagnosis numbers (false pieces 56-111, stickers 162-255) are all there is; the line
level of Dark recordings is assumed to be 65-110 as in the first build; sticker sizes use 4.94 px/mm
(POP 4 blue camera at 300 mm). Not done: stereo-level (triangulation, map) comparison in the replay
example (use `marker_map_replay`), any real-recording run.
