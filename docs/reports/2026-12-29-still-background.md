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
1 / 4 degrees a frame, five noise seeds per scene.

Quick reproduction (near vase, Color, 1 degree a frame, 60 frames, seed 1):

| Light | Tracked | Wrong | Lost | Notice (rule on) | Held frames |
| --- | --- | --- | --- | --- | --- |
| Full-field HD | 15 | 13 | 40 | frame 31 | 30 |
| Hybrid HD | 15 | 13 | 40 | frame 57 | 4 |

Without the notice, 13 of 15 tracked frames are at a wrong pose (over 1 degree or 5 mm against
the simulator truth). The pass says "tracking" while it follows the still desk and wall.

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
and 6 of them coherent (neighbours within 64 px moving alike). The alarm needs 3 suspicious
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
texture, a waving hand, and a handheld scanner whose pose is verified by the measured depths all
stay quiet.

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
do: "Only the background is in range · move the scanner nearer or farther", with the measured
distance when known ("the part is 150 mm away"). One toast names how many frames were taken out:
"N frames showed only the background and were taken out. You can restore them under Frames."
`ScanUpdate` carries the discarded keyframe ids, carried over a full channel like the other
fields.

## 5. False alarms and cost

(to be measured)

## 6. Limits

- Hybrid HD stays held once the alarm fires (no release): its depth comes from host stereo,
  which the held early return does not run. The user stops the pass and moves the scanner.
- The IR path (a pass without colour) is implemented but not tested on the simulator: the
  simulator's IR shows no print on the part.
- A smooth part with depth that Feature cannot follow is out of scope (a different problem).
- The unit tests cover false-alarm scenarios; the alarm itself is covered by the simulator
  integration test (`the_case_is_noticed`).
