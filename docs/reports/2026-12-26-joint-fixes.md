# Colour tracking joint fixes, 2026-12-26 (review of `docs/reports/2026-12-26-joint-or-not.md`)

Branch `agent/j-20261226-081311-2c53`, base `7deba3f4`. Each brief point is its own commit;
`COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES` is untouched (joint stays off by default). All numbers
are simulator measurements (`cg_probe` in `crates/scancraft-pipeline/tests/colour_geometry.rs`,
spec `anchor,edge,joint`, `CG_JOINT=fit_weight=3`) unless said otherwise; no scanner and no owner
recordings were available in the sandbox.

**Measurement hygiene (learned the hard way, matters for reproducing these numbers):** the
scene runs must use the binary *cargo* would run — `cargo test --release -p scancraft-pipeline
--test colour_geometry --no-run -v` prints the `Executable` line. `target/release/deps/`
accumulates several `colour_geometry-*` binaries whose filename hash does not identify the
source state (the same hash reappears for different trees), so picking "the newest file" or a
hardcoded name can silently run a stale binary. Two attractors were observed this session
because of exactly that; the final 202-scene run, the finding-10 measurements and all suite
results below use the cargo-built binary (the earlier point-1/point-4 scene batches were run
with the then-newest binary via the eval scripts and are marked as such).

## Point 1 — findings 1+2: one-frame repeat mark, axis rule while lost (commit `aff5e567`)

- The repeat mark is set only by evidence inside ONE frame (`two_places`, the keyframe
  self-test); the cross-frame setters in `joint.rs` and `tracker.rs` are removed. "Not where
  constant speed led" is also what a hand push or a stall looks like, so it must not set a
  mark that lasts.
- While a turntable pass is lost, a pose may be `Decided` only when the motion from the last
  decided pose is a turn about the platter axis measured from the trusted frames before the
  loss (screw axes of the decided steps; limits derived from their measured scatter, with
  floors). No trustworthy axis (too little turn before the loss) or a moved scanner: the pose
  is refused — dropped, never guessed. Handheld passes never see the rule. Continue clears
  the axis.
- `joint.rs:1622`/`:1667` (which pinned the old cross-frame mark) were rewritten for the new
  rule; `a_repeating_print_fuses_nothing_wrong` now demands the frames that are right today
  instead of passing when everything is lost. New test
  `a_covered_repeating_print_is_never_fused_one_repeat_off`.
- Verification: slam lib 151 passed, color lib 26 passed at the time; scene batches in
  `eval/p1a`, `eval/p1b` (outside the repo). `H_6_230_0.5_8_40_0.3_0+repeat=3` shows no wrong
  frames; measure 5 shows none either.
- **Run-2 follow-up (`4b4fb9e5`).** The first version still allowed synthetic axis-turn and
  keyframe-step starts to manufacture the second place in `two_places`; that could set a false
  lasting mark on an ordinary stop-and-go pass. Those starts are removed: the two places must be
  measured, and the keyframe self-test sets the mark when the keyframe is stored
  (`store_spaced`), not from later cross-frame matches. New regressions
  `a_false_repeat_mark_does_not_poison_a_stop_and_go_pass` and
  `a_keyframe_self_test_marks_a_covered_repeat_at_once` fail on the run-1 code and pass now.
  On the 57-scene repeat regression batch (run-1 code -> this follow-up): right frames
  **474 -> 502**, lost **1 419 -> 1 361**, wrong fused **0 -> 0**, tracked wrong **50 -> 50**;
  no scene in that batch has fewer right frames. In particular the held-out H_9.2 stop-and-go
  scene is back to 5 fused / 1 lost / 0 wrong on its 12-frame regression test, while the covered
  H_5 repeat keeps 7 right fused / 19 lost / 0 wrong.
- **Residual found by the full 202-scene run:** the immediate keyframe self-test mark also fires
  once on the ordinary `H_-7_260_0.2_9_-40_0.3_2` pass (frame 47, 21 hits at 24.382 mm against
  the existing 20-hit floor), and the pass then loses its last 9 frames: right 34 -> 31, wrong
  fused 0 -> 0. The true H_5 repeat's early self-test is nearly identical (21 hits at 23.931 mm),
  so this is NOT fixed by tuning that threshold. Two scratch alternatives were measured and
  rejected: removing the lasting self-test mark leaves one wrong followed frame on covered H_5;
  gating the mark by colour/final-pose agreement either causes wrong fusions on measure 5 (when
  raw keyframe evidence is gated too) or leaves raw evidence able to re-enter the lasting slam
  history through `ColourConstraints` and the Continue/disk restores (when only the direct write
  is gated). A correct fix needs explicit transient-versus-durable evidence provenance across
  those paths. The pushed branch therefore keeps the safe direction (drop, never fuse wrong) and
  records point 1 as partly open rather than claiming this regression is fixed.

## Point 2 — finding 3: Continue Pass locks in a joint pass (commit `3e6e3fe5`)

- The lock share is judged on the part of the frame the model can explain (the cut joint
  tracking itself uses, `point_to_plane.rs::align_cut`), not on the whole frame — the limit
  was NOT lowered; bit-identical when there is no cut. The colour `Fixed` hint is used as a
  start as well (`slam lib.rs` locate step). Nothing is fused before the place is found and
  confirmed; the locating branch of `joint_vouches` now requires `told_apart`, so a wrong
  side is not taken.
- New ignored test `a_continued_joint_pass_locks_and_never_takes_a_wrong_side` (11 runs):
  FAILS on `7deba3f4` (lost 22, "did not lock"; evidence `eval/p2_fails_before.txt`), passes
  after (lost 1, fused 20-25, 0 wrong; the repeat scenes stay lost, 0 wrong).
- Suites after: slam 154, color 26, pipeline 99, colour_geometry 18 passed / 59 ignored,
  exit 0 (`eval/p2_suite.txt`).

## Point 3 — finding 4: joint is inert once the support is detected — LEFT OFF, measured

Measured 46 of the 202 scenes with `+support=1` (spread over the shapes: SCS/SC2/SC3/SXC and
H_ variants), three variants: (a) today's tracking, (b) joint as committed, (c) joint forced
onto the cut frame (temporary env switch, since reverted). Full writeup and logs:
`eval/p3_summary.md`, `eval/p3{a,b,c}`, `eval/p3s_{a,b,c}`.

- Finding confirmed: (b) is bit-identical to (a) on 44 of 46 (the 2 exceptions are volume-wait
  paths, by design); on H_7 both fuse 46 of 48 wrong.
- (c) vs (a) on the 46 scenes: a = 996 fused wrong / 1874 tracked wrong / 83 lost / 1098
  fused; c = 0 / 877 / 1096 / 96. **No scene gets more wrong fused frames** — the brief's
  switch-on condition is met.
- But (c) loses 79-92 % of the frames on passes that work perfectly today: SXC (a: 0 lost /
  517 fused / 0 wrong, object median 0.20 mm) → c: 409 lost / 32 fused; SCS (a: 0/80/77/470)
  → c: 240 lost / 1 fused / 0 wrong / 234 tracked wrong. Switching joint on for the supported
  case would wreck working passes and break the deliberate F4 resolution and its pinning
  tests (`cg_scs_s2_bit_identical`, `cg_sxc_s1_anchor_edge`, `cg_scs_s1_anchor_edge`), which
  may not be weakened. Per the brief's escape clause the change is LEFT OUT.
- Found on the way (pre-existing, needs its own investigation): today's tracking fuses wrong
  frames en masse on forced-support simulator scenes (H_7 above: 46 of 48 wrong fused with
  joint off too). Making joint work on cropped frames is a design task, not a switch.

## Point 4 — finding 5: a lost frame costs about 600 ms (commit `412cd814`)

- While lost under the joint fit, the old chain of starts runs on the first lost frame it is
  due on exactly as before, then only every third lost frame (`JOINT_CHAIN_EVERY = 3`, the
  cadence re-location already used). The frames between are rejected like the first lost
  frames are: dropped, never guessed. What the chain finds still needs `joint_vouches`.
- New unit test `lost_chain_runs_every_third_lost_frame_only`.
- Measured on 23 scenes (batch `eval/batch_1a.txt`) across the branch's changes (point-1-era
  binary vs the binary with points 2+4, both picked by the eval scripts as then-newest): every
  verdict field (frames, lost, lost-at-end, followed, fused, fused wrong, tracked wrong, worst
  mm/deg, object errors, max step, turn ratio) identical on all 23; mean median register time
  124.7 → 80.4 ms (noisy machine; the lost-heavy scenes improve most, e.g. 361 → 70 ms and
  486 → 100 ms per frame). Raw logs `eval/p1b` vs `eval/p4_after`. Serial re-runs are
  deterministic in every verdict field (only the ms column varies). The cadence change itself
  is pinned by the unit test and by `joint_vouches` still judging every chain result.
- Part B of the brief (cheaper joint fits on a coarse sample) was NOT added: `fit_starts`
  already runs the motion/current starts with 3 of 5 gates on every 4th point
  (`COARSE_STEP = 4`, `COARSE_MIN = 500`; schedules FROM_COLOUR wide=0, CHALLENGE wide=2,
  FROM_MOTION wide=3 in `joint.rs`). Documented here as considered-and-skipped.

## Point 5 — findings 6+7: Continue restores colour keyframes only for joint passes; stored keyframes from disk (commit `9b74ed22`)

- Finding 6: the Continue-pass colour keyframe restore (and the end-of-session stash) is now
  gated on `PassPipeline::joint_acts_on_pass()` — the option is on AND the scope includes the
  pass — in the worker and the replay alike. On any other Color pass the restore changed
  today's tracking for nothing (the review measured H_8_330_0.4_8_40_0.2_0+cont=20-5: 8 fused
  / 7 wrong with the restore, 4 / 3 without).
- Finding 7: new `scancraft_color::StoredColourKeyframe` (JPEG, sensor pose, (pixel, point)
  pairs, camera, picture size). The pipeline hands the session payload to the colour
  estimator, which builds tracking keyframes from them at the first colour picture whose
  camera, calibration and picture size still match theirs — a changed camera or size hands
  over nothing. New test `stored_keyframes_from_disk_are_taken_only_when_camera_and_size_match`
  (match taken over; fx+1 refused; width+2 refused).
- **Run-2 completion (`2174a4f8`, `3e7c96c6`): the app side is wired.** Live Continue hands
  over a typed `ColourSessionData`; a pass opened from disk rebuilds the payload from its saved
  RGB keyframes. Every entry is checked for camera, calibration, picture size and JPEG
  decodability before its tracking pairs are used; old manifests without tracking geometry
  hand over nothing rather than inventing pairs from the merged cloud. The optional saved
  `repeat_mm` is refusal-only evidence, is min-combined when restored, and is applied at project
  save to every exported RGB keyframe (including pictures exported before the mark was learned).
  Thus a depth-only first frame after Continue also inherits the mark, while pose, motion, axis
  and rate history do not cross the session boundary.
- Verification: the disk restore and final-mark tests fail before the fixes and pass after
  (pipeline lib 100 passed / 2 failed before -> 102 passed after; app save test failed with
  `[None, Some(30.0)]` instead of `[Some(20.0), Some(20.0)]` before). Final suites are listed
  below; `cargo check --release -p scancraft` is clean.

## Point 6 — findings 8-10

### Finding 8: "no colour picture" shown to the user (committed with this point)

`ui_viewport.rs::tracking_pill_locating` returns early with
"No colour picture · waiting for the colour stream" (warning tone) when
`status.no_colour_picture` is set — until now nothing read that field. Assertion added to the
existing pill test `a_locating_pass_says_where_to_aim`.

### Finding 9: the volume wait runs joint without colour (committed with this point)

The colour estimator exported matches only while no capture volume exists, but the joint fit
stays armed during `joint_volume_wait` — the wait would run on stale or no colour. New trait
method `set_joint_export_with_volume`, armed by the pipeline exactly while
`tracker.joint_volume_wait()` holds (before the estimate, so even the volume-appearance frame
exports fresh matches). Verified by the existing non-ignored test
`step_d_turntable_volume_waits_for_a_decided_frame` (SXC+nocolour=3/5 at 100/330 ms: lost
exactly the colour-less frames, 0 wrong) in the full colour_geometry suite.

### Finding 10: cont= scenes start a new pipeline as the app does (commit `3e7c96c6`)

The `cont=` harness now finishes the old pipeline, replaces it with a new one, restores the
typed colour state and applies the pause to frame/colour/IMU timestamps, as the app does. The
first app-like version exposed a wrong-side lock on a 3-fold repeat; that was fixed rather
than hidden by keeping the old harness:

- No pose, motion, axis or turning-rate history crosses Continue. The one-frame repeat mark
  does cross, but only as refusal evidence; a handover can make it stricter, never looser.
  Surface-only locating must still pass `told_apart`, so six-direction geometry cannot bypass
  the repeat check, including on a depth-only first frame.
- Live and disk restores carry the mark even when no tracking geometry is restored. The last
  colour session is stashed with its final mark, and project save min-applies that mark to all
  RGB keyframes, including already-exported pictures. Old manifests remain readable.
- Regression coverage includes `continue_keeps_the_repeat_mark_but_clears_motion_axis_and_rate`,
  `an_incoming_colour_repeat_mark_becomes_session_evidence`,
  `disk_restore_keeps_repeat_evidence_without_tracking_geometry`,
  `stashing_the_last_colour_session_also_preserves_its_final_repeat_mark`, and
  `save_applies_the_final_repeat_mark_to_already_exported_rgb_keyframes`. The disk/save tests
  were run against the pre-fix code and failed there.
- The heavy ignored 11-scene app-like Continue test passes on the final code (306.90 s): the
  ordinary lock scenes lock with 0 wrong; repeat=3/4/6 scenes stay lost with 0 wrong. Its
  non-timing verdicts are unchanged from the preceding safety-guard run. The six `cont=` rows
  in the final 202-scene comparison are therefore reported separately from the 196 scenes
  whose harness semantics did not change.

Joint remains off by default; these tests exercise the opt-in joint path and the Continue
hand-over safety properties, not an enabled-by-default capture mode.

## Final 202-scene set (tools/eval/joint_or_not.py, weight 3)

The final code tree is `3e7c96c6` (this document is committed separately). The final matrix is
404 runs (202 scenes x variants a=off and
b=joint w3), all exit 0, using the cargo-built binary, `CG_PAR=4` and the shared frame cache. A
separate 202-run joint-w3 matrix at base `7deba3f4` supplies the before numbers on the same
machine; the original appendix in `docs/reports/2026-12-26-joint-or-not.md` is an additional
cross-check. Each variant covers 9 078 frames across the 202 scenes. "Right" = fused - fused wrong;
"tracked wrong" = more than 5 mm or 3 deg off relative to the first tracked frame, as in that
report. Raw output is outside the repository in `/home/agent/eval/joint-r2-final`,
`/home/agent/eval/joint-r2-base` and `/home/agent/eval/joint-r2-comparison.{txt,json}`;
`compare_r2_final.py` is the comparison script.

| variant | right | tracked wrong | lost | wrong fused | fused | followed | lost at end |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| off, original report | 319 | 4 973 | 3 522 | 1 790 | 2 109 | - | - |
| off, final | **319** | **4 973** | **3 522** | **1 790** | **2 109** | 0 | 2 781 |
| joint w3, base `7deba3f4` | 5 167 | 95 | 2 699 | 79 | 5 246 | 431 | 2 484 |
| joint w3, final | **5 311** | **52** | **2 539** | **0** | **5 311** | 471 | 1 974 |

- Final off has identical RESULT count fields to the original off appendix on all 202 scenes;
  the base-joint rerun likewise matches the original joint appendix on all 202. This is a
  count-field comparison, **not** a separately checked pose-bit-identity claim.
- Final joint versus base joint: wrong fused **79 -> 0**, tracked wrong **95 -> 52**, lost
  **2 699 -> 2 539** (-160), fused **5 246 -> 5 311** (+65), right **5 167 -> 5 311** (+144).
  No scene gets more wrong fused frames; 33 scenes change at least one RESULT count field.
- **Seven scenes have fewer right frames.** Six are the intentional app-like `cont=` harness
  change (finding 10): three `H_6_270...cont=13-20` rows go right 23 -> 21 and three `+shape=1`
  rows 21 -> 20, with lost 2 -> 1 and wrong fused 0 -> 0. On those six scenes together: off
  right/tracked-wrong/lost/wrong-fused = 6/168/6/45; base joint = 132/0/12/0; final joint =
  123/0/6/0. They are reported separately from the 196 scenes whose harness semantics did not
  change.
- Excluding those six scenes (196 scenes), base joint is right 5 035 / tracked wrong 95 / lost
  2 687 / wrong fused 79; final joint is **5 188 / 52 / 2 533 / 0**. Exactly one non-Continue
  scene has fewer right frames:
  - **`H_-7_260_0.2_9_-40_0.3_2`: right 34 -> 31, lost 0 -> 9, wrong fused 0 -> 0.** Single-scene
    reruns are deterministic. Bisection isolates the change to `4b4fb9e5`'s immediate keyframe
    self-test mark; the parent `0e6f041b` keeps 34 right / 0 lost. This is a safe effectiveness
    regression (frames are dropped, none fused wrong), but it is a real residual point-1 fault,
    not an intentional harness difference. Its evidence and the rejected fix attempts are in
    point 1 above and in open-issues 4.17.

### Time per tracked and per lost frame

Pooled `register_ms` from every per-frame CSV, with four scene processes running in parallel.
These are indicative same-machine timings, not a quiet-machine benchmark; the controlled point-4
comparison is below.

| variant | frames | n | median ms | mean ms | p95 ms | max ms |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| off final | tracked | 5 556 | 100.97 | 133.58 | 346.04 | 1 244.93 |
| off final | lost | 3 522 | 375.91 | 527.43 | 1 429.29 | 5 304.47 |
| joint base | tracked | 6 379 | 126.00 | 200.93 | 615.26 | 3 023.44 |
| joint base | lost | 2 699 | 829.52 | 992.49 | 2 766.67 | 11 818.05 |
| joint final | tracked | 6 539 | 129.97 | 219.54 | 704.09 | 3 842.79 |
| joint final | lost | 2 539 | **319.30** | **694.47** | 2 921.10 | 8 076.79 |

Thus the final joint lost-frame median is 829.52 -> 319.30 ms and its mean 992.49 -> 694.47 ms;
tracked-frame cost does not improve (median 126.00 -> 129.97 ms). The controlled evidence for
point 4 remains its own 23-scene before/after run: every verdict field identical, mean of the
per-scene median register times 124.7 -> 80.4 ms.

## Suites on the final code tree (`3e7c96c6`, `CARGO_INCREMENTAL=0`, `--release -j 4`, `-- --skip discovery`)

- `scancraft-slam --lib`: **157 passed, 0 failed, 2 ignored** (including
  `lost_chain_runs_every_third_lost_frame_only` and the Continue repeat-evidence tests).
- `scancraft-color --lib`: **30 passed, 0 failed**.
- `scancraft-pipeline`: **179 passed, 0 failed, 62 ignored** across lib, integration and doc
  targets; this includes lib **102 passed / 2 ignored** and `colour_geometry` **20 passed /
  59 ignored**. The latter includes `step_d_turntable_volume_waits_for_a_decided_frame`
  (finding 9), `a_covered_repeating_print_is_never_fused_one_repeat_off` (point 1), and the two
  run-2 repeat-mark regressions.
- Ignored `a_continued_joint_pass_locks_and_never_takes_a_wrong_side` (point 2 / finding 10):
  **1 passed in 306.90 s** (ordinary lock scenes lost 1 / fused 20-25 / 0 wrong; repeat scenes
  stay lost, 0 wrong).
- App: RGB round-trip, the status-pill assertion and the final-mark save regression pass;
  `cargo check --release -p scancraft` is clean. Logs are outside the repository under
  `/home/agent/eval/r2_final_*` and `/home/agent/eval/r2_disk_fixes_*`.

## Remaining steps / open issues

- **Point 1 is partly open:** the false lasting self-test mark on `H_-7_260_0.2_9_-40_0.3_2`
  costs 9 right frames (34 -> 31), with 0 wrong fused. Fix transient-versus-durable repeat
  evidence provenance through `ColourConstraints`, slam history, live Continue and disk restore;
  do not tune the indistinguishable self-test scores or weaken the covered-repeat tests.
- **Point 3 remains a measured leave-off:** joint on cropped/supported frames is a design task.
  Today's tracking's wrong fusions on forced-support scenes need their own investigation.
- Findings 7 and 10 are implemented and tested in the simulator/app tests, but still need a real
  Windows app-window Continue/reopen run and live scanner/recordings validation.
- All results are simulated; no scanner, owner recordings or app window were available in the
  sandbox.

## Run 3 — the eight review points of 2026-12-26 (review branch `agent/j-20261226-162251-fabb`, FINDINGS: 8 (high 3, medium 3, low 2))

Each point is its own commit on `agent/j-20261226-081311-2c53`, in the order the points were
reproduced and fixed (2, 3, 5, 6, 7 first, then 1, 4, 8 — the pushed branch history keeps this
order): `cc7afd84` (point 2), `13810507` (point 3), `e9afe47b` (point 5), `c553cbff` (point 6),
`e1ee5a23` (point 7), `c7646531` (point 1), `6209b74d` (point 4), `bc87e47c` (point 8), plus
`a777c6bb` for the time brief's cheap win. `joint` stays off by default
(`ColourGeometryOptions::off()`/`recommended()` untouched — the joint set stays reachable only
through the `anchor,edge,joint` parse token) and the off variant is unchanged — verified
RESULT-field-identical to run 2 on all 202 scenes. All numbers are simulator measurements
(`cg_probe`, spec `anchor,edge,joint`, `CG_JOINT=fit_weight=3`) on the cargo-built binary; no
scanner, owner recordings or app window were available. The review's `/tmp/review` scratch is not
in this sandbox, so its 66-row numbers (546 / 0 / 33 / 523) are quoted as given, not reproduced.

### Point 1 (high, repeat lock) — lock paths FIXED (`c7646531`); uninterrupted-jump variant OPEN

- Repro on the old code, the review's scene `H_1_230_0.5_7.46128_0_0.3_0+shape=1+repeat=4+around=1+clutter=0+period=150+cont=8-5`,
  13 frames, `CG_JUMP=8-45` (one repeat during the pause): RESULT `13 3 0 0 9 3 3`, worst
  27.54 mm / 46.33 deg — frames 11-13 fused 45-46 deg wrong. The frame's own colour
  correspondences support the wrong repeat unanimously (no rival among them) and the revolved
  surface cannot tell two spins apart, so nothing in the frame distinguishes the right place.
- Fix: `Tracker::locate_step` keeps the surface-gate-passing fits of the INDEPENDENT starts and
  refuses the Lock when two of them land in different minima (> 5 mm / > 0.035 rad apart): the
  placement is contested, so the frame is dropped (Candidate), never guessed. Scoped to the
  joint-armed frames; surface-only locating keeps its 2026-12-10 rules.
- Fixed: RESULT `13 6 6 0 6 0 0` — the pass stays lost, as the off variant does; 0 wrong. The
  review's `+off=0` Continue variant also stays lost with 0 wrong (`13 6 6 0 6 0 0`; old code
  stayed lost there too). Test `review_repeat_lock_needs_independent_rival_evidence` fails on the
  old code (fused_wrong 3) and passes with the fix; it carries the point-5 scene as a positive
  control asserting (lost, fused, fused_wrong, tracked_wrong) == (1, 19, 0, 0).
- **Open, measured, not claimed fixed:** the review's secondary observation — the same one-repeat
  jump during UNINTERRUPTED tracking — still fuses wrong on the final code in BOTH variants:
  `+off=0`, 14 frames, `CG_JUMP=8-45` → RESULT `14 0 0 0 13 7 7` (7 wrong fused, worst
  26.82 mm / 45.06 deg); default offset → `14 0 0 2 11 5 7` (5 wrong). The off variant measures
  identically (13 fused / 7 wrong on `+off=0`), and the old code measured the same 7 wrong (review).
  This is a pre-existing fault of the shared tracking path on an invisible jump (the simulator
  moves the object exactly one print repeat, so both places give identical images); fixing it
  would either change the off variant (forbidden here) or need a joint-only veto with its own full
  matrix round. Left open with these numbers. The deciding rule was NOT isolated in this run: code
  reading of `judge_inner` suggests a pose 45 deg from the led pose (beyond `foreseen_max` 5 deg and
  `foreseen_wide` 10 deg, so ELSEWHERE) should be Dropped, yet the frame reports Decided — an
  instrumented run (per-frame verdict provenance) is needed before any veto is designed; do not
  guess a threshold.

### Point 2 (high, contradictory lock) — FIXED (`cc7afd84`)

Surface confirmation now obeys the colour contradiction check: the strong-proposal share
(`keep_share`) and the `refuted` veto apply to the surface path too, not only to colour
confirmation. The review's box-corner fixture (`matches(40.0, 40)`: 0/40 support at identity,
40/40 at 40 deg, identity used to pass) is tested alongside the flat wall in the slam suite. A/B:
reverting the surface `keep_share` hunk makes the box-corner test fail ("a surface lock ignored
0/40 support at identity and 40/40 at 40 degrees").

### Point 3 (high, stale colour) — FIXED (`13810507`)

Uncalibrated RGB counts as no picture BEFORE pending pictures are consumed or matches exported,
and per-frame state is cleared before every early return (tracker.rs + pipeline color.rs). Test
`review_uncalibrated_colour_is_absent`: `H_6_230_0.3_9_0_0.3_0` with the camera calibration
removed from frame 10 on, 15 frames — asserts fused > 0 (an all-lost run is not evidence),
fused_wrong == 0 and tracked_wrong == 0. On the old code the review measured frame 9's 120
matches re-exported and frame 10 fused 4.60 deg wrong; removing RGB entirely exported zero. A/B
honesty note: reverting only the tracker.rs hunk does not flip the test — the pipeline-side hunk
is load-bearing; the old-code behaviour is the review's measured numbers above.

### Point 4 (medium, permanent refusal) — PARTIAL (`6209b74d`)

- Implemented: repeat evidence split by provenance. DURABLE (`ColourConstraints.repeat_durable`,
  `JointHistory.repeat_mm`): the one-frame two-place test only, never disproved. PROVISIONAL
  (`repeat_provisional`): keyframe self-test marks, live or restored (live Continue, disk session,
  stored RGB keyframes). Two consecutive lost frames whose own measurements uniquely support the
  best pose — surface fit holds all six directions at a good misfit, clear colour majority no
  strong proposal contradicts, no refutation, one-frame two-place test finds no second place —
  disprove a provisional-only mark for the session (`joint_frame` and `joint_vouches`). The
  pipeline hands the cleared flag back (`set_joint_repeat_provisional_cleared` →
  `ColorTracker::clear_repeat_provisional`), which stops setting, exporting, restoring and
  deriving the mark; a Continue keeps the cleared state.
- NOT fixed on the review's scene: `H_-7_260_0.2_9_-40_0.3_2+cont=50-5` measures identically
  before and after — RESULT `66 17 17 0 29 0 0` (0 wrong fused; the 16 continued frames stay
  lost). Instrumented runs (debug since removed) show why: after the Continue the tracker is
  locating and `locate_step` returns Candidate (frames 50-57) then Nothing (58-66) — on this
  revolved, weak-texture (0.2), off-axis (-40 mm) vase the independent surface starts cannot
  agree on a spin, so no Lock is produced for `joint_vouches` or the mark to judge. The binding
  constraint is the locating flow on a revolved part, not only the mark. Letting a colour-pinned
  pose lock while locating without re-admitting true repeats is a larger change (point 1's
  contest check and the mark both refuse there).
- Tests (new state, absent on the old code): `a_disproved_provisional_mark_stays_cleared_and_never_returns`
  (slam), `a_disproved_provisional_mark_is_not_exported_or_restored` (colour),
  `an_incoming_colour_repeat_mark_becomes_session_evidence` updated for the split.

### Point 5 (medium, reopened passes) — FIXED (`e9afe47b`)

Reopened passes restore the actual tracking references (a bounded set) and the locating context
instead of rebuilding different ones from the saved RGB pictures. Test
`review_reopened_pass_restores_the_actual_tracking_references` on
`H_6_270_0.4_9_30_0.3_2+cont=20-5+period=150` (30 frames): live and disk-continue runs both give
(lost, fused, fused_wrong, tracked_wrong) = (1, 19, 0, 0), continued_tracked 10 = 10, the first
continued colour proposal < 3 deg in both, and `cloud_bits` equal. Measured on the final code:
live RESULT `30 1 0 0 19 0 0` (worst 0.37 mm / 0.54 deg), disk-continue RESULT identical
`30 1 0 0 19 0 0`. The review's old-code symptom (disk rebuild built 5/5 views but lost all 11
continued frames, first proposal 72 deg off vs 0.32 deg live) is gone.

### Point 6 (medium, memory) — FIXED (`c553cbff`)

Disk Continue shares JPEG buffers and stops after ten valid newest views (reducing marks
separately) instead of copying every JPEG and building all grey views before trimming; old
manifests default to no pairs; calibration or size mismatches and undecodable images skip the
tracking restore. The review's measurement (a valid 640x512 entry repeated 10 vs 500 times built
10 vs 500 views and raised peak RSS 56 -> 109 MiB) is bounded by construction now. A missing
referenced file still aborts project load (pre-existing apps/scancraft/src/project.rs:930,1190) —
unchanged, as the review noted.

### Point 7 (low, all-lost counts) — FIXED (`e1ee5a23`)

Losses are counted before the early return. Test `review_all_lost_frames_are_counted`
(`SXC+nocolour=6+period=100`, 6 frames): lost == 6, lost_at_end == 6, fused == 0,
fused_wrong == 0 (old code reported lost 0, lost-at-end 6). Success tests in the suite now
require coverage, so an all-lost run cannot pass as a success.

### Point 8 (low, volume test) — FIXED as a test (`bc87e47c`)

Measured on the OLD code the behaviour was already correct — with the export flag disabled during
the volume wait the frame exports after=0 rows, enabled after=205 (before=201 on the no-volume
frame, references=2) — so the finding was a coverage gap (the four existing cases passed with the
export disabled). The fix is the new test
`review_volume_wait_exports_fresh_colour_constraints`, which establishes real tracking
references, restores them into a fresh estimator, and asserts fresh nonempty constraints during
an undecided volume transition. It passes on old and new code; no tracking code changed. The
`SceneRun` harness gains the exported colour session for such fixtures.

### Full 202-scene matrix, both variants (tools/eval/joint_or_not.py, weight 3, CG_PAR=4)

Final tree `a777c6bb` (the eight points + the time-brief cheap win); the same matrix on `bc87e47c`
(the eight points without the cheap win) is the pre-dedupe comparison; run 2's `3e7c96c6` matrix
is the before. 404 runs each, all exit 0. "Right" = fused - fused wrong; tracked wrong = more
than 5 mm or 3 deg off relative to the first tracked frame. Raw output outside the repository:
`/home/agent/eval/joint-r3w-final` (final), `/home/agent/eval/joint-r3-final` (pre-dedupe),
`/home/agent/eval/joint-r2-final` (run 2).

| run | variant | fused | fused wrong | tracked wrong | lost | right |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| review's 66 rows (as given, not reproduced) | joint | 546 | 0 | 33 | 523 | 546 |
| run 2 final (`3e7c96c6`), 202 scenes | off | 2 109 | 1 790 | 4 973 | 3 522 | 319 |
| run 2 final, 202 scenes | joint w3 | 5 311 | 0 | 52 | 2 539 | 5 311 |
| run 3 pre-dedupe (`bc87e47c`), 202 scenes | off | 2 109 | 1 790 | 4 973 | 3 522 | 319 |
| run 3 pre-dedupe, 202 scenes | joint w3 | 5 311 | 0 | 52 | 2 545 | 5 311 |
| **run 3 final (`a777c6bb`), 202 scenes** | **off** | **2 109** | **1 790** | **4 973** | **3 522** | **319** |
| **run 3 final (`a777c6bb`), 202 scenes** | **joint w3** | **5 311** | **0** | **52** | **2 545** | **5 311** |

- Off variant: RESULT count fields identical to run 2 on all 202 scenes (0 changed) — the off
  variant is exactly as it was. Its 1 790 wrong fused are the pre-existing mass wrong fusions on
  these forced-support simulator scenes, documented in run 2 for separate investigation; they are
  unchanged here by requirement.
- Joint variant vs run 2: wrong fused stays **0 on all 202 scenes** (and 0 in the review's extra
  scenes for points 2, 3 and 5; point 1's Continue scenes are 0 wrong — its uninterrupted-jump
  variant is the open item above). Tracked wrong 52 (unchanged), right 5 311 (unchanged), fused
  5 311 (unchanged). The only changes vs run 2 are three
  `H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period={100,150,330}` scenes, each
  losing 2 more frames after the Continue (lost 1 -> 3, +6 lost in total): the point-1 contest
  check refuses a lock whose independent starts disagree on a revolved part — the safe direction
  (dropped, never guessed). No scene gains a wrong fused frame; no scene loses right frames.
- Post-dedupe confirmation (`bc87e47c` -> `a777c6bb`): **0 of 404 rows change any RESULT count or
  error field, in either variant** — the cheap win is behaviour-preserving on the full matrix, as
  argued from the code.

### Registration cost per frame, joint against off (time brief)

Per-scene `median_register_ms` (last RESULT field) on the same three scenes, final tree `a777c6bb`:

| scene | frames | off ms | joint w3 ms | off fused (wrong) / lost | joint fused (wrong) / lost |
| --- | ---: | ---: | ---: | --- | --- |
| `H_6_230_0.3_9_0_0.3_0+off=0+clutter=0` | 60 | 66.3 | 130.3 | 1 (0) / 0 | 60 (0) / 0 |
| `H_5_230_0.5_8_40_0.3_0+repeat=3` | 40 | 119.3 | 108.3 | 17 (16) / 17 | 40 (0) / 0 |
| `H_6_270_0.4_9_30_0.3_2+run=11+stop=9+shape=1+cont=13-20+period=150` | 30 | 181.1 | 197.7 | 8 (7) / 1 | 20 (0) / 3 |

The joint fit costs about +35-64 ms per tracked frame on the first and third scene; on the repeat
scene joint is FASTER per frame because the off variant loses 17 frames and every lost frame
re-runs the locate search, while joint tracks all 40.

Pooled per-frame `register_ms` from the dump CSVs (four scene processes in parallel — indicative
same-machine timings, not a quiet-machine benchmark):

| variant | frames | n | median ms | mean ms | p95 ms | max ms |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| off | tracked | 5 556 | 90.92 | 125.16 | 332.39 | 1 230.42 |
| off | lost | 3 522 | 356.15 | 501.53 | 1 338.97 | 5 038.58 |
| joint w3 | tracked | 6 533 | 125.88 | 207.54 | 653.88 | 2 884.25 |
| joint w3 | lost | 2 545 | **311.27** | 691.21 | 2 875.92 | 7 354.13 |

Joint's tracked-frame median is +35 ms over off (125.88 vs 90.92); its lost-frame median is
LOWER than off's (311.27 vs 356.15) because off re-runs the full locate search on every lost
frame while joint's follow/volume-wait paths are cheaper.

Cheap wins taken (time brief): **the repeated locate search** — `a777c6bb` fits each locate start
once. The frame-before's candidate is stored as both `locate_candidate` and `current_pose`, so
every lost frame after a Candidate aligned the same start twice; `dedupe_locate_starts` drops
exact duplicates (same pose bits, same independence flag — a same-pose start with the other flag
is kept, since the independent copy may confirm a lock). The fit of an identical start is
deterministic and `locate_step` keeps the first of equal fits, so no verdict changes. Measured per
frame on the point-1 Continue scene with `CG_JUMP=8-45`, both run orders: every lost frame
10-19 % cheaper (frame 11: 522 -> 447 ms old-first, 528 -> 428 ms new-first; frame 12: 600 -> 499
and 593 -> 528), tracked frames unchanged, all RESULT count and error fields identical on the
eight review scenes and on all 404 matrix rows. New test
`locate_starts_fit_each_exact_duplicate_once`. **Profile fit starts**: no change taken —
`fit_starts` already fits multiple starts in parallel (`std::thread::scope`) over one shared
coarse pass, and the double motion start (FROM_MOTION + FROM_COLOUR schedules) is intentional
(different gate schedules), so there was no safe duplicate to remove there. No other tuning.

### Suites on the final tree (`a777c6bb`, `CARGO_INCREMENTAL=0`, `--release -j 4`, `-- --skip discovery`, one build at a time)

- `scancraft-pipeline` (all targets): **186 passed, 0 failed, 62 ignored** across 12 targets,
  exit 0 — lib 104 passed / 2 ignored; `colour_geometry` 25 passed / 59 ignored (651.66 s),
  including all six review tests ok (`review_repeat_lock_needs_independent_rival_evidence`,
  `review_uncalibrated_colour_is_absent`,
  `review_reopened_pass_restores_the_actual_tracking_references`,
  `review_all_lost_frames_are_counted`, `review_volume_wait_exports_fresh_colour_constraints`,
  `cg_review_stop_on_a_printed_desk`).
- `scancraft-slam --lib`: **160 passed, 0 failed, 2 ignored**, exit 0 (includes the new
  `locate_starts_fit_each_exact_duplicate_once` and the point-4 disproof tests).
- `scancraft-color --lib`: **32 passed, 0 failed**, exit 0.
- `cargo check --release -p scancraft`: clean, exit 0.
- Logs outside the repository: `/home/agent/eval/r3w_{pipeline_full,slam_full,color_full,app_check}.log`,
  `/home/agent/eval/r3w_matrix.log` and `/home/agent/eval/joint-r3w-final/`; the pre-dedupe matrix
  in `/home/agent/eval/joint-r3-final/` with `/home/agent/eval/r3_summary.txt`.
