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
- NOT wired (remaining step): the app-side building of the stored payload from a project's
  saved keyframes at Continue. The gate is inert today (no capture version enables joint) and
  untestable in this sandbox.
- Verification: color lib 26 passed, pipeline lib 100 passed (incl. the new test), `cargo
  check --release -p scancraft` clean.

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

### Finding 10: cont= scenes should start a new pipeline as the app does — LEFT OUT, measured

Implemented (new pipeline at the cont frame, stash/restore gated as the app does, the pause
added to the frame/colour/IMU timestamps) and measured with the cargo-built binary:

| cont scene (41 frames, joint w3) | old harness semantics | app-like semantics |
|---|---|---|
| 8 lock scenes (H_6_270… cont=20-5 / run=19+stop=40+cont=25-5 at 100/150/330 ms, +shape=1/2) | lock: lost 1, fused 20-25, 0 wrong | lock: lost 1, fused 20-25, 0 wrong (same) |
| H_6_230_0.5_8_40_0.3_0+repeat=3+cont=20-5+period=150 | 22 lost at end, 0 wrong | **locks one repeat off: 12 fused wrong / 17 tracked wrong, worst 21.68 mm / 36.09 deg** |
| H_7_230_0.56_8_50_0.3_0+shape=1+repeat=4+around=1+cont=20-5+period=150 | 22 lost at end, 0 wrong | 22 lost at end, 0 wrong (same) |
| H_8_240_0.5_9_50_0.3_0+repeat=6+around=1+cont=20-5+period=150 | 22 lost at end, 0 wrong | 22 lost at end, 0 wrong (same) |

The app-like semantics expose a wrong-side lock on a 3-fold repeating print after a 5 s
Continue: the restored keyframes match all three sides of the print, colour and surface agree
at the wrong side (`told_apart` holds there), and the one-frame repeat mark is not set by any
frame of this scene. The current rules cannot prevent it, and the owner's rule — a frame at a
wrong pose must never be fused — forbids committing a harness that enshrines it or weakening
the point-2 test that catches it. Per the brief's escape clause the harness change is LEFT
OUT (the cont= scenes keep their point-2 semantics); the measurement above is the evidence
for a follow-up fix round. Joint is off by default (no capture version enables it), so the
app is not exposed to this path today.

## Final 202-scene set (tools/eval/joint_or_not.py, weight 3)

404 runs (202 scenes × variants a=off and b=joint w3), all exit 0, cargo-built binary of the
final tree, `CG_PAR=4`, frame cache reused. Before-numbers from
`docs/reports/2026-12-26-joint-or-not.md` (7deba3f4, same script and scene list). "Right" =
fused − fused wrong (frames fused at a correct pose); "wrong" = >5 mm or >3° off relative to
the first tracked frame, as in that report. Raw output: `eval/joint-final/` (status.tsv, logs,
per-frame CSVs), comparison script `eval/compare_final.py`.

| variant | lost | fused | fused wrong | tracked wrong | right |
| --- | --- | --- | --- | --- | --- |
| (a) off, before | 3 522 (38.8 %) | 2 109 | 1 790 | 4 973 | 319 |
| (a) off, after | **3 522** | **2 109** | **1 790** | **4 973** | **319** |
| (b) joint w3, before | 2 699 (29.7 %) | 5 246 | 79 | 95 | 5 167 |
| (b) joint w3, after | **2 588 (28.5 %)** | **5 286** | **0** | **52** | **5 286** |

- **(a) after is bit-identical to (a) before** on all 202 scenes — the whole branch leaves
  today's tracking untouched (joint stays off by default).
- **(b): wrong fusions 79 → 0** (all 79 were the covered repeat=4 family; point 1's one-frame
  mark + axis rule fixed them), tracked wrong 95 → 52, lost 2 699 → 2 588 (−111), fused
  5 246 → 5 286 (+40), right frames 5 167 → 5 286 (+119). **Scenes with more fused wrong
  after: 0.**
- **Scenes with fewer right frames (b after vs before): 7 of 202.** Six are small shifts on
  the cont= locating scenes (`H_6_270_0.4_9_30_0.3_2+run=11+stop=9+cont=13-20` at 100/150/330 ms,
  ±`+shape=1`): right 23 → 21 / 21 → 20, lost 2 → 1, 0 wrong — point 2's locating path.
  One is a real regression, documented honestly:
  - **`H_9.2_350_0.33_7.8_60_0.5_2+clutter=0`: right 28 → 2 (lost 1 → 56), 0 wrong fused
    throughout.** Bisect with cargo-built binaries: fine at base `7deba3f4` (28 fused / 1 lost),
    already broken at `3e6e3fe5` (points 1+2); point 2's changes are locating-gated and inert
    on this no-cont scene, so **point 1** causes it. Frame evidence (CG_DUMP CSVs): frames 1-4
    identical to base; at frame 5 the fit start differs (base `joint` → Decided and fused;
    final `joint-velocity` → Followed) and the pass never re-locks (every later frame Dropped
    NoPending). Suspected interaction between the removed cross-frame repeat mark and the
    motion-led start selection on this stop-and-go scene. Safe direction (nothing wrong fused),
    joint-only (variant (a) bit-identical, joint off by default) — but a real effectiveness
    loss on one held-out scene; follow-up in open-issues 4.17, not fixed here because a
    tracking change at this point could not be re-verified to the owner's standard in the
    remaining run time.
- **Time per frame** (per-frame CSVs, pooled medians; machine noise between runs is
  significant — treat as indicative): (a) tracked 105.0 ms / lost 410.1 ms; (b) tracked
  145.6 ms / lost 375.1 ms. Before (old report, median over scenes): (a) 158.2 all / 104.4
  tracked; (b) 168.6 / 127.0, with the measure-5 lost-frame cost under (b) at 762.1 ms
  (all-frames median in that set). The controlled evidence for point 4's lost-frame cost
  reduction is its own 23-scene measurement above (mean median register 124.7 → 80.4 ms,
  verdicts identical).

## Suites on the final tree (HEAD `ddc00ff1`, `CARGO_INCREMENTAL=0`, `--release -j 4`, `-- --skip discovery`)

- `scancraft-slam --lib`: 155 passed, 0 failed, 2 ignored (incl. the new
  `lost_chain_runs_every_third_lost_frame_only`).
- `scancraft-color --lib`: 26 passed, 0 failed.
- `scancraft-pipeline --lib`: 100 passed, 0 failed, 2 ignored (incl. the new
  `stored_keyframes_from_disk_are_taken_only_when_camera_and_size_match`).
- `scancraft-pipeline --test colour_geometry` (non-ignored): 18 passed, 0 failed, 59 ignored —
  incl. `step_d_turntable_volume_waits_for_a_decided_frame` (finding 9) and
  `a_covered_repeating_print_is_never_fused_one_repeat_off` (point 1).
- Ignored `a_continued_joint_pass_locks_and_never_takes_a_wrong_side` (point 2): 1 passed
  (lock scenes lost 1 / fused 20-25 / 0 wrong; repeat scenes stay lost, 0 wrong).
- App: `cargo test --release -p scancraft a_locating_pass_says_where_to_aim`: 1 passed
  (finding 8 assertion); `cargo check --release -p scancraft` clean.

## Remaining steps / open issues

- **Regression from point 1 on one held-out scene** (see the 202-scene section):
  `H_9.2_350_0.33_7.8_60_0.5_2+clutter=0` right 28 → 2, 0 wrong fused; bisected to point 1;
  follow-up needed on the motion-led start selection after a loss on stop-and-go scenes.
- Finding 10 follow-up: make the post-Continue locating refuse a wrong side of a repeating
  print (the repeat mark must be settable, or the locating search must challenge the restored
  keyframes' side) before the cont= harness can mirror the app.
- Point 3: joint on cropped/supported frames is a design task; today's tracking's wrong
  fusions on forced-support scenes need their own investigation.
- Finding 7: app-side stored-payload building at Continue.
- All results simulated; no scanner, no owner recordings, no app window in the sandbox.
