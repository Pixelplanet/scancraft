# Cross Lines plane check: review fixes, 2026-12-08

Job of the agent pool (chain `cross-lines-fix`) on branch `agent/j-20261208-110715-c900`, base
`agent/night-1207` (`b62bc5f`). Linux worker, no scanner. Test set `usb-pop4-v1`
(`cross-marker/pass-2`, `single-marker/pass-2`). Scope: `crates/scancraft-laser`, one line in the
`laser_cross_classify` example of the driver crate (see "Files"), this report, a pointer in
`docs/protocol/laser.md` §4. Live geometry is unchanged: the stored / online plane sets are used
exactly as before.

## 1. Short answer

* The review's finding holds, and more strongly than reported. On the real recording the best
  "desk" plane has **no clear lead at any margin**: in the three windows the live check uses, the
  runner-up carries 98 % to 99 % of the best's weaker-family support (best chains [102, 117]
  against runner-up [105, 101]; [106, 104] against [103, 119]; [106, 107] against [104, 111]). In
  the all-frames search it is 104 of 108 (ratio 1.04). The runners-up are not the same surface
  seen through the noise: they lie 1-6 deg and 0.4-4.5 mm from the best and share **no** pairing
  with it (they are other pairings of the same chains, i.e. ghost planes), so the data cannot say
  which is the desk.
* Therefore the check has no verdict on the only real recording, and **`validate_stored_planes`
  (the live check and the cache gate) now defaults to false**. It stays usable opt-in
  (`VALIDATE=1` in `laser_cross_classify`). The reference plane search now refuses a verdict unless
  the best plane has at least 1.5 x the runner-up's weaker-family support.
* The cache-write decision is a pure function (`scancraft_laser::should_save`), tested.
* The search is about 2.2 x faster with identical results and gives up after 200 of 2 500 seeds on
  scenes with no flat surface (12 x on the synthetic moving scene).
* Six statements of the 2026-12-07 report are corrected (section 5).

## 2. Findings and verdicts

| # | Finding | Verdict |
| --- | --- | --- |
| 1 | The reference plane is chosen with no ambiguity margin (runner-up 73 against 108) | **Held, fixed.** Best two distinct planes are kept; no verdict unless `best.weaker_support >= 1.5 x runner-up` (`CLEAR_MARGIN`). Measured: the real recording has no verdict at any margin above 1.05 (section 3), so the live check and cache gate are **off by default**. |
| 2 | The cache gate is not testable and the synthetic scene makes the desk win by construction | **Held, fixed.** `should_save(set, frames, params)`; 6 new tests including a fixture where a ghost scale has 80, 90 and 100 % of the desk's support (section 4). |
| 3 | The check costs a ~40 000-hypothesis search up to three times per session in `process()` | **Held, fixed in the library**: exact early abort in the sample score (same result), an early exit on hopeless scenes, and the whole check is off by default. Not moved off the processing thread (not needed any more; section 4). |
| 4 | Doc claims without a source ("18 mm", "0.29 px", "the live log cannot tell", stereo check wording, "0 of 473") | **Held, corrected** in section 5 below (the 2026-12-07 report is not rewritten; it gets a pointer line at its top). |
| 5 | Missing measurements: `PATTERN=single` control and per-plane fit residuals | **Done**, section 6. |

## 3. The margin

`search_reference_planes` (new) returns the best plane that passes the old support rule (both
families, at least 4 chains and twice the frame count) and the best **distinct** competitor;
`find_reference_plane` returns the best only if `ReferenceSearch::is_clear()`.

* Ranked by the weaker family's support, as before (the best plane is bit-identical to the old
  one on the recording: normal (-0.0636, -0.9125, -0.4041), offset -123.83, chains [111, 108]).
* Distinct = shares fewer than half of its on-plane pairings with the best plane
  (`SAME_PAIRINGS`). The review proposed "normal more than 2 deg apart or offset more than 5 mm";
  the first run with that rule on the recording showed why it is not enough: a plane 1.2 deg and
  4.5 mm from the best (geometrically "the same") shares 0 % of its pairings with it and is a rival
  (other pairings of the same chains), while planes 0.3 deg / 1.1 mm and 1.0 deg / 3.3 mm away
  share 90-99 % of them and are the same surface seen through noise. Pairings, not angle and
  offset, say whether two planes are the same explanation; angle and offset are only logged.
* Margin 1.5: the weaker-family support is a count of chains out of at most 12 frames per family
  (about 6-130); 1.5 is "at least half as many again". The recording's ratios (1.0-1.1) are far
  below any value one can defend, so no tuning on this one recording was done: the margin is a
  rule and the recording is a case that fails it. A synthetic fixture where the rival has 40 %
  of the desk's pairings gives a clear verdict, 80 % gives none (ratio about 1.25).

Debug log (`RUST_LOG=scancraft_laser::reference=debug`) lists the eight best candidates with
angle, offset and shared pairings; `info` logs "no verdict" with both supports.

Real recording, all 188 laser frames (`REFERENCE=1`, measured on the head of this branch):

| plane | chains [+, -] | pairings on it | vs best |
| --- | --- | ---: | --- |
| best | [111, 108] | 267 | - |
| runner-up | [107, 104] | 263 | 2.9 deg, 1.1 mm, 0 % shared |
| 3rd | [103, 122] | 266 | 3.8 deg, 3.6 mm, 0 % shared |
| 4th | [101, 104] | 244 | 2.2 deg, 0.6 mm, 0 % shared |

The stored planes pair 0 of 473 chains right against the best plane and 0 of 282 against the
runner-up (new line in `REFERENCE=1` output). So "the stored planes agree with no desk-like plane"
holds against both; *which* of them is the physical desk is what stays open.

## 4. Gate, tests, cost

`scancraft_laser::should_save(set, frames, params) -> bool` is what `process` calls (when
`validate_stored_planes` is on, pattern cross, enough planes): `false` only if a flat surface is
found clearly and the set contradicts it (`Agreement::is_wrong`); no verdict means save, as
before. A refused set is still used for the scan.

New tests in `crates/scancraft-laser/tests/reference_plane.rs` (12 now in that file, 1 + 7 + 1
elsewhere):

* `the_cache_gate_refuses_a_ghost_set_and_saves_a_true_one`
* `the_cache_gate_saves_when_there_are_too_few_frames_or_no_flat_surface`
* `a_rival_plane_with_most_of_the_desks_support_gives_no_verdict_and_the_set_is_saved_unflagged`
  (rival 100 / 90 / 80 % of the desk; asserts ratio < 1.5, no `find_reference_plane`, `judge`
  None, `should_save` true) - **fails with the margin disabled** (`CLEAR_MARGIN = 0.0`, i.e. the
  old behaviour), run before committing
* `a_rival_plane_with_half_the_support_loses_clearly` (40 %: clear verdict, rival set refused)
* `a_moving_scanner_gives_no_reference_plane_and_the_gate_saves_the_set`
* `fit_residuals_measure_how_tightly_the_matches_lie_on_their_planes`

Cost, per call of the stored-plane check on the first 40 laser frames (12 + 12 frames searched),
release build, 4 idle CPUs, `VALIDATE=1 RUST_LOG=scancraft_laser=debug laser_cross_classify`:

| | before (`b62bc5f`) | after |
| --- | ---: | ---: |
| search over the 188 laser frames of the recording (`REFERENCE=1`, 3 runs) | 0.28, 0.30, 0.29 s | 0.13, 0.13, 0.14 s |
| the live check, 3 attempts on the first windows | ~0.3 s (a verdict at attempt 1, so one call) | 124, 129, 139 ms (three attempts, no verdict); earlier runs 117-207 ms |
| search on a scene with no flat surface (synthetic moving scanner, 24 frames) | ~100 ms | 8 ms |

The speed-up is exact: the sample score stops at the second miss (`>= 5 of 6` points is the same
test), and the best plane of the recording is identical. The early exit stops after 200 seeds if
no hypothesis reaches a quarter of what the acceptance rule needs in both families (sample share
against `needed / items`). With the check off by default the live path pays nothing; opt-in it is
at most about 0.5 s once per session (three attempts plus the calibration's judgement). Running
it off-thread was not done: nothing waits on it any more.

The early exit's limit was checked on a sparse desk too (review of this branch): a synthetic scene
with two desk stretches per frame among 18 straight stretches on no common plane (10 % of the
candidates, 24 desk chains per family against the 24 the rule needs for 12 frames) is still found
(`a_sparse_desk_among_clutter_is_still_found_by_the_early_exit_search`). The quarter factor leaves
room: a plane that just meets the rule is at 4x the threshold, and the 200 seeds still draw its
stretches many times.

## 5. Corrections to the 2026-12-07 report

1. **"18 mm"** (section 4, "Consequences"; `check_stored_planes` doc): not reproducible, removed.
   The reproducible figure is the crossing check: median depth difference **14.6 mm over 40
   crossings** (`laser_cross_classify`, stored planes, 1 of 40 within 0.5 mm). Same recording, the
   online set: 72.2 mm over 913 crossings.
2. **metroExtra "0.29 px"** (section 7 item 3): no source. What was measured: a decode reading a
   band as `v = c0 u^2 + c1 u z + c2 z^2 + c3 u + c4 z + c5` predicts the row of the desk lines
   to **under 1 px for 178 of 2 027 desk chains** (8.8 %), for 2 lines only (block 18 group 1,
   block 6 group 0). That is a **hypothesis**: it came out of a wide search (30 blocks x 2 groups
   x several variable choices), so some matches are expected by chance (multiple-comparison
   risk), and the other chains do not match. It is **not reproducible from the repository**: the
   evaluation was never committed. It would need an example that reads the user's own
   `metroExtra.bin` at run time (nothing proprietary embedded); not done in this job. The
   section-5 statement "the data is the right data" should read "possibly".
3. **Section 2, "the live log cannot tell"**: replaced by what `tracking.csv` says. The live cross
   pass has 120 rows (118 `tracking`, 2 `idle`) and 27 of them add points (`new_points > 0`; 26
   rows are keyframes); the single-line pass has 117 rows (113 tracking, 2 lost, 2 idle) and 28
   add points. Both are limited by keyframes (fusion only adds when the pose moved), not by the
   laser stage, and neither is the brief's "frames with geometry" metric (that is the stage table).
4. **Stereo check wording** (section 4b item 2): the host stereo depth of the same session does
   **not** separate the reference plane from the runner-up by the median offset (20.6 mm against
   15.8 mm along the viewing rays; the runner-up is closer in median). It favours the reference
   plane only by the spread of the offsets and the orientation (10.5 deg), from another pass and
   with another rectification. "The desk claim stays unverified." This job's measurement is
   consistent: the best and the 2.9 deg runner-up carry the same support, so neither the pairing
   support nor the stereo depth picks one.
5. **"0 of 473" headline** (section 1 and 4): true only as "relative to the best-supported plane
   of a search that cannot separate it from a rival". Section 3 above: 0 of 473 against the best
   and 0 of 282 against the runner-up, so the stored planes agree with neither. The statement
   "the stored planes put none of the desk stretches on the desk" is therefore **not established**,
   what is established is "the stored planes agree with no desk-like plane candidate, and not with
   the marker dots (0 of 73 chains)". Section 4b item 3 (dots, 73 of 73 chains fit no stored
   plane) and the crossing check are the independent evidence and are unchanged.
6. Side effect on the opt-in `CalibrationParams::reference_aware()` (uses `find_reference_plane`):
   with no clear desk it no longer has a reference plane on this recording. `CAL_REF=1
   CALIBRATE_TO` now gives 24 planes in 239 s (the 2026-12-07 report: 1 plane in 77-105 s on
   the then-unqualified reference); these planes are not verified and the opt-in path is not
   used by the app. The old figures of that row of the table (0 of 249 frames, 70 / 249) are not
   reproduced.

## 6. Control and fit residuals

**Single-line control** (`PATTERN=single`, `single-marker/pass-2`, 251 frames, the stored single
plane, `laser_cross_classify`):

| First stage that drops the frame | Frames | Share |
| --- | ---: | ---: |
| no line pixels (lasers not on yet) | 51 | 20 % |
| no chains | 10 | 4 % |
| no pairing | 0 | 0 % |
| no plane match | 0 | 0 % |
| **geometry** | **190** | **76 %** |

398 points per geometry frame. Chains: 1 795 left, 1 567 paired, **1 372 matched to the plane
(88 % of the paired)**, 4 paired but no plane, 191 ambiguous. Cross Lines on the same host
pipeline, stored planes: 5 801 / 5 443 / 1 132 (21 %). With the 120 live frames of each pass
(`LIVE_ONLY`): single 76 geometry frames of 117 (65 %), cross 73 of 120 (61 %). So the two
modes give a similar share of frames with geometry, and the pipeline up to the plane stage works
for lines (single: 88 % of paired chains find their plane); the difference is the plane set, as
the 2026-12-07 report said. No crossing check for single (one family, 0 crossings).

**Per-plane fit residuals** (RMS distance of the points of the stretches matched to each plane,
all laser frames, `REFERENCE=1`, new `scancraft_laser::reference::plane_fit_residuals`):

| plane set | planes | stretches matched | points | RMS |
| --- | ---: | ---: | ---: | ---: |
| cross, stored (`laser_planes-0.json`) | 5 | 1 459 | 60 630 | **0.303 mm** (per plane 0.255-0.322) |
| cross, online calibration | 16 | 4 263 | 186 248 | 0.221 mm (per plane 0.018-0.582; 0.03 for planes 7 and 13) |
| single, stored | 1 | 1 563 | 85 202 | **0.028 mm** |

The matched stretches of the cross sets lie 10 times looser on their planes than the single
plane's, but the online set (mostly ghosts, section 4b item 3 of the old report) fits as tightly
as the stored set (and some online planes fit as tightly as the single plane): **the fit residual
does not tell a true plane from a ghost plane**, as ghost pairings are exact, so it cannot
replace the desk or dot checks. It is an additional number for a candidate set, not a test.

## 7. Files

* `crates/scancraft-laser/src/reference.rs`: `ReferenceSearch`, `search_reference_planes`,
  `CLEAR_MARGIN`, `plane_fit_residuals`, early exit, exact quick score, ranked candidates.
* `crates/scancraft-laser/src/lib.rs`: `should_save`, `validate_stored_planes` default false,
  doc corrections, timing in the check.
* `crates/scancraft-laser/tests/reference_plane.rs`: the tests above.
* `crates/scancraft-driver-revopoint/examples/laser_cross_classify.rs`: additive only (this
  example is the only place the numbers above can be reproduced from; no driver code touched):
  `VALIDATE=1`, best / runner-up / `is_clear` print, per-plane residuals, agreement against the
  runner-up, the second search without the margin.
* `docs/protocol/laser.md` §4 pointer, a pointer line at the top of the 2026-12-07 report.

## 8. Reproduce

```
. ~/.cargo/env; export CARGO_TARGET_DIR=$HOME/target
tools/testdata/fetch.sh --dest $HOME/testdata
cargo build --release -p scancraft-driver-revopoint --example laser_cross_classify
P=$HOME/testdata/usb-pop4-v1
E=$HOME/target/release/examples/laser_cross_classify
REFERENCE=1 $E $P/cross-marker/pass-2/raw.bin $P/cross-marker/pass-2/calibration          # sections 3, 6
REFERENCE=1 PLANES=online $E ...                                                          # online residuals
RUST_LOG=scancraft_laser::reference=debug REFERENCE=1 $E ...                              # the candidate list
VALIDATE=1 RUST_LOG=scancraft_laser=debug $E ...                                          # live check timing
PATTERN=single $E $P/single-marker/pass-2/raw.bin $P/single-marker/pass-2/calibration     # control
PATTERN=single REFERENCE=1 $E ...                                                         # single residual
cargo test --release -p scancraft-laser
```

## 9. Open

* Which plane is the physical desk on that recording is unresolved; it needs a depth from the same
  pass or the calibration scan of the 2026-12-07 report §7.
* With the check off, a ghost set from a still scene can still be written to the per-scanner cache
  (the "judged wrong, not saved" rule only works where the desk is clear). The online calibration
  and `enough` are unchanged; the user decides whether the cache should be written at all for a
  set no check can vouch for.
* The metroExtra partial decode is a hypothesis without a committed evaluation.

## 10. Review fixes

* **Early exit could miss a sparse desk (low): not a problem, now pinned by a test.** A desk that
  just meets the acceptance rule scores 4x the exit threshold, so `viable` is true long before 200
  seeds; the new synthetic test (10 % desk share, rule exactly met) finds the desk at the right
  normal and offset.
* **Doc said 96-99 % for all three windows (low): fixed.** The doc of `validate_stored_planes` now
  says 98 to 99 % in the windows and 96 % in the all-frames search, as in section 1.
