# Color and Feature on the turntable must not follow the still background (2026-12-29)

Branch `agent/j-20261229-223954-8b0f` (base `agent/next-1231`). Open-issues 4.29: in five real
recordings the part on the turntable stood outside the depth range; the depth showed only what
stands still, the pass said "tracking" and its poses stood still while the part turned in the
colour pictures. Everything fused in such a pass is worthless and the user sees it only at the
end.

## Checklist

- [ ] 1. The case rebuilt in the simulator (part nearer and farther than the depth range, desk and wall inside it; Color and Feature, Hybrid HD and Full-field HD, 0.5 / 1 / 4 degrees a frame, five noise seeds); how many frames are "tracked" at a wrong pose today written down
- [ ] 2. Noticed while scanning: pictures that change steadily while the shape says "nothing moves" are not tracking; the frames end as lost, nothing more is fused, one plain sentence tells the user what to do (move the scanner nearer or farther, with the distance if known); what was fused wrongly before it was noticed does not stay in the pass without a word
- [ ] 3. Quiet in every honest case (turntable still at the start, stops, changes speed; plain part without texture; hand or person moving in the background; screen or lamp flickering; scanner moved by hand around a still part; markers on the turntable); false alarms measured over the tracking benchmark and all turntable tests: zero, and no tracked frame lost that was right before
- [ ] 4. Costs at most 1 ms per frame on average; measured
- [ ] 5. Old recordings replay as they were made (capture settings, `COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES`)
- [ ] 6. Final checks: all tests of the touched crates, all app tests, `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`; every fix has a test that fails without it; committed and pushed

## 1. The case today

Rebuilt in the simulator (`crates/scancraft-pipeline/tests/still_background.rs`): a textured vase
or box on the turntable at 150 mm (nearer than the 200-600 mm window) or 750 mm (farther), the
desk and wall inside the window, Color and Feature tracking, Full-field HD and Hybrid HD, 0.5 /
1 / 4 degrees a frame, five noise seeds per scene (`the_case_noticed`, ignored; the reduced
matrix below is `the_case_summary_today`, 3 seeds, 150 frames a pass).

Today (notice off), tracked / wrong / lost over 3 seeds, 1 degree a frame:

| Scene | Light | Tracked | Wrong | Lost |
| --- | --- | --- | --- | --- |
| far-box | Full-field HD | 422 | 419 | 0 |
| far-box | Hybrid HD | 422 | 419 | 0 |
| near-vase | Full-field HD | 157 | 152 | 265 |
| near-vase | Hybrid HD | 157 | 151 | 265 |

The far case is the brief's case exactly: the pass says "tracking" for every one of the 422
frames while its poses follow the still desk and wall (419 of them over 1 degree or 5 mm off the
truth). The near case tracks wrongly until the tracker loses on its own. 4 degrees a frame looks
the same; 0.5 degrees is slower to accumulate and some seeds track fewer frames.

With the notice on (Full-field HD; Hybrid HD is excluded, section 3): far-box tracked-wrong
419 -> 57, noticed 3/3 seeds, every frame after the alarm lost and nothing fused; near-vase
152 -> 22, noticed 2/3 seeds with Color and 3/3 with Feature (one Color seed's tracker loses
before three intervals accumulate — a stated limit, section 6).

## 2. The detector

`crates/scancraft-pipeline/src/still_background.rs`. The notice samples the pass's picture (the
colour picture, or the left IR image where a pass has no colour) a few times a second, on device
time, and matches its features against the previous sample. Three questions per interval:

- **Did the picture move?** Matches that moved 4 px or more between samples.
- **Has the moving surface no depth in the scan's range?** A moved match is blind when its pixel
  has no depth, or a depth outside the window.
- **Does the scanner's pose explain the motion?** Only matches with a *measured* depth in range
  can prove this: the point at its measured depth, carried through the pose change, must land on
  the reference pixel (3 px). Matches without depth cannot prove anything either way — an earlier
  version swept a depth segment from 80 to 1500 mm and "explained" almost anything (68 of 92
  matches on a still scanner), which reset the evidence on the very passes the notice exists for.

An interval is suspicious from 6 moved, blind matches, at least half of the moved matches blind,
and 6 of them coherent (each with 3 neighbours including itself within 64 px, cosine above 0.7).
The alarm needs 3 suspicious
intervals in one run spanning 350 ms with 30 px of summed flow, and the centroid must not shift
along the flow (a passer-by crossing the view is not a part turning in place). A flow that
reverses against the previous interval starts a new run (a hand waving goes back and forth; a
turntable keeps turning the same way).

**The notice judges only while the pass claims to track** (Tracking or Slow). A pass that already
says Lost needs no notice, and judging there false-alarmed on an honest scene whose tracker had
lost for other reasons (a textureless part the host stereo could not see): all its suspicious
intervals accumulated during the lost stretch.

Sampling gaps grow from 150 ms when an interval is too weak to judge (a far or slow turn needs a
longer baseline), capped at 900 ms — past ~1 s a turning part's matches decorrelate faster than
its flow grows — and shrink to 450 ms after a suspicious interval so a run accumulates fast.
Everything works on device time and the frames themselves, never on wall time, so a replay
decides exactly as the live pass did.

Unit tests (false alarms): a passer-by crossing the view, a flicker, a plain part without
texture, a waving hand, a handheld scanner whose pose is verified by the measured depths, and a
verified scanner motion beside a steadily moving blind group all stay quiet; the alarm holds the
pass and two samples with depth in range release it. `verified_scanner_motion_overrides_blind_motion`
fails with the pose proof switched off, and `the_notice_judges_only_while_the_pass_claims_to_track`
fails with the tracking gate switched off.

Mutation runs on the honest matrix: with the pose proof off, and with the tracking gate off, all
25 honest rows still stay quiet and the reproduction notices identically. Both rules stay: the
simulator's wall stands inside the depth window, so no simulated scene exercises a real room's
out-of-range background behind a hand-moved scanner, or an honest stretch where the tracker has
lost while the background keeps turning — exactly the cases the two rules guard.

## 3. The pipeline

`PipelineOptions::still_background` (default false) plus `still_background_default(config)`:
turntable, Color or Feature, **Full-field HD only**. The app sets the option for new passes and
records it in the capture settings; a session from before the rule has no entry and replays as it
was made. The pipeline re-checks the default, so a recorded `true` on a mode the rule does not
cover (Hybrid HD, marker modes, handheld) runs nothing.

**Why Full-field HD only.** Hybrid HD's depth comes from host stereo inside the same depth
window, so a part outside the window and a textureless part inside it both leave the moving
matches without depth. Measured on the simulator, the two signatures are identical interval by
interval (moved, blind majority, unexplained, coherent, while the pass claims to track); any rule
that alarms on the first false-alarms on the second. Full-field HD's structured light measures a
textureless part inside the window, so there the signature is sound. Hybrid HD turntable passes
with the part out of range are therefore **not noticed** — a stated limit, section 6.

On the alarm the pipeline discards the keyframes stored since the last honest interval
(`Tracker::set_discarded_many`, restorable in the Browser), sets the status to Lost with
`TrackingStatus::out_of_range` (the measured distance of the moving surface, when the depth image
still reaches it), and holds the pass: while held, nothing is registered or fused and every frame
returns Lost. The pass releases after two samples in a row whose moved matches mostly have depth
in range again.

## 4. The app

Wired like `wide_dots`: `WorkerConfig::still_background`, the capture record setting, replay
(missing = false) and Track Again defaults. The viewport alert and the status line say what to
do: "Only the background is in range · move the scanner nearer or farther", and with the
measured distance when known "move the scanner back (the part is 150 mm away)" (too near) or
"move the scanner nearer (the part is … mm away)" (too far). One toast names how many frames
were taken out and where to restore them: "N frames showed only the background and were taken
out of the pass. Restore them in the Browser (right-click a frame)." `ScanUpdate` carries the
discarded keyframe ids, carried over a full channel like the other fields. Two app tests pin the
wiring: `a_session_replays_with_the_still_background_notice_it_ran_with_and_an_old_one_off` (a
session without the setting replays with the notice off, as it was made) and
`the_still_background_notice_marks_its_keyframes_discarded_and_says_so` (the update marks exactly
the notice's keyframes discarded and shows the toast).

## 5. False alarms and cost

False alarms, measured on the simulator (`honest_scenes_stay_quiet`, ignored): nine honest
scenes — turning at 1 and 4 degrees a frame, stop-and-go, uneven speed, still at the start, a
plain part without texture, background clutter, the scanner swayed by hand, markers on the
table — each with the notice off and on, Color and Feature, two noise seeds, Full-field HD (plus
one Hybrid HD row pinning that the gate refuses it). **25 rows, zero alarms, and every count
identical with the notice off and on** — no tracked frame lost that was right before. The unit
tests cover a passer-by, a flicker, a plain part, a waving hand and a pose-verified handheld
scanner.

Tracking benchmark (`tools/eval/track.sh`, full set, seed 1, 4 jobs, 39 cases, ~9 min a run): the
notice on (`track.sh` adds `--cfg still_background` on commits that have the option, which sets it
on every case the gate applies to) against the same code with the option off. **All 39 cases have
exactly the same quality numbers** (`tools/eval/track_compare.py`: nothing worse, nothing better,
no limit crossed) — the benchmark's scenes all keep the part inside the depth range, so the notice
never fires and no tracked frame is lost that was right before.

Cost (`cost_per_frame`, ignored, serial, best of 3, 4 cores, release): the detector averages
**0.25-0.45 ms per frame** on an honest pass and **0.98 ms per frame** in the busiest case (the
alarm scene, shortest sampling gap, held stretch) — under the 1 ms budget in both. At pipeline
level the difference between the notice off and on on an honest pass is unmeasurable noise
(-0.6 to -1.4 ms/f against a ~31 ms/f pass). The held stretch originally sampled at the shortest
gap and cost 1.26 ms/f; sampling it at 450 ms brought it under budget.

## 6. Limits

- **Hybrid HD is not covered.** Its host stereo works inside the same depth window, so a part
  outside the window and a textureless part inside it leave identical signatures (measured
  interval by interval: moved, blind majority, unexplained, coherent, while tracking). Any rule
  that alarms on the first false-alarms on the second, so the gate refuses Hybrid HD. A Hybrid
  HD turntable pass with the part out of range still follows the still background unnoticed.
- One near-vase Color seed (of 3) is not noticed: its tracker loses before three suspicious
  intervals accumulate, and the notice judges only while the pass claims to track.
- The notice judges only while the pass claims to track (Tracking/Slow). A pass that already
  says Lost gets no notice and no distance hint.
- A handheld pass whose scanner motion is verified by measured depths reads as honest even if a
  part also turns outside the range — the pose proof cannot see blind matches. Turntable passes
  (scanner still) are the case this notice covers.
- The IR path (a pass without colour) is implemented but not exercised on the simulator: the
  simulator's IR shows no print on the part.
- The live view during the hold still shows the points fused before the alarm (the layer is
  append-only); the finished pass takes the rebuilt model without them, and the toast says how
  many frames were taken out and where to restore them.
- A smooth part with depth that Feature cannot follow is out of scope (a different problem).
- Found on the way, not fixed (out of scope): two concurrent Hybrid HD passes in one process
  panic on the host stereo matcher's thread-local (`RefCell already borrowed`,
  `scancraft-hybrid/src/lib.rs`); the tests serialize Hybrid passes with a lock.

