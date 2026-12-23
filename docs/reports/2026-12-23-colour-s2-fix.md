# Colour + geometry tracking, stage 2: fixes after the second review

Job j-20261223-153642-1dad, on top of [2026-12-22-colour-geometry-s2](2026-12-22-colour-geometry-s2.md).
The joint fit (`anchor,edge,joint`) stays **off by default**, and `fit_weight` stays 8. Simulator only: no
scanner and none of the owner's recordings were available.

"Lost" is a frame without a pose; "fused wrong" is a frame that went into the model more than 5 mm (at the
object) or more than 3 degrees off the truth; "before" is the branch as the review saw it (`6a9d602`), run by
the same harness on the same frames.

## 1. In short

- The three high faults of the review were real. With the depth cut off at 262-275 mm no pass is lost any more
  and nothing is fused wrong (before: 275 of 1800 frames lost, 6 fused up to 178 degrees off).
- A pose far from the measured motion, or the first one after a loss, is now **tentative**: shown, but not fused,
  not in the motion history, no colour keyframe, not in the final texture. The next frame has to confirm it with
  its own matches.
- A print that repeats itself is recognised. Such a pass now ends as lost (or followed, not fused) instead of
  centimetres off. The price: most of them are lost, see measure 5.
- A new cause of the short turn was found and fixed: the 3D points of the colour features stood 0.3-0.8 mm in
  front of the surface. The drift is about half of what it was.
- Off and `anchor,edge` are bit-identical to `origin/dev`.
- (Measures: being filled in.)

## 2. What was wrong and what the code does now

**Findings 1 and 2** (`joint.rs`: `judge`, `backed`, `pinned`)

- *Tentative poses* (`JointVerdict::Tentative`). After a loss, or further than about 10 degrees / 10 mm from where the
  measured motion leads, one frame decides nothing. It is remembered; the next frame is decided when its own
  measurements continue it. A frame cannot confirm itself (the re-location used to find the same pose twice).
- *How many matches it takes* depends on where the pose lies and on how many matches the frame offers. After a loss
  all matches of the frame count as offered, not the ones left after filtering.

  | where the pose lies | matches needed | verdict |
  | --- | --- | --- |
  | where the motion leads (0.75 degrees / 3 mm) | 15 % of those offered, at least 8 | decided |
  | near it (half a step, 2-5 degrees) | rising to "beyond chance": 30 % plus 3 standard deviations (13 of 20, 21 of 40) | decided |
  | around it (up to 10 degrees / 10 mm) | beyond chance and at least 25 | decided |
  | up to there, fewer than that but at least 15 % and clearly ahead of every other fit | | tentative |
  | further away, within reach | 30 % plus 2 standard deviations, 16-25 | tentative |
  | after a loss | 65 % and at least 16, or beyond chance and at least 25 | tentative |

- *The surface alone.* A pose held by the surface needs 10 % of the best direction's information as before, but
  2 % is enough when fits started 8 mm to either side **by the surface alone** both come back to the same pose
  and it fits as well as usual. Measured shares: 3-9 % in the cut-depth frames the old code refused (there both sides come back
  within 0.1 mm); 0.1 % on a round part about its axis at the right place and 1-3 % at a wrong one, where the sides do
  not come back. A lower share alone (the review's idea of 3 %) would have trusted the last case.

**Finding 3** (`scancraft-color`: `repeat_distance`; `joint.rs`: `learn_repeat`, `told_apart`)

- Descriptors that repeat inside a keyframe do not tell a repeating print from an ordinary one: single features look
  alike on both. What does: one rigid motion of 5-40 mm that lays many features of a keyframe on similar ones. On ordinary
  prints it finds at most 12 of 60-90, on repeating ones 27 or more, in about 1 ms per keyframe.
- A longer repeat does not show within one keyframe. It is learned when the matches agree on a pose the object cannot
  have reached since the last decided frame.
- On such a print the matches count only within a quarter of the repeat from where the motion leads, never after a loss.

**Finding 4** (`learn_background`, `moving_pose`). A round part turning about its own axis changes no depth pixel, so the
desk was taken for a part of it. Where the depth stayed the same although the *moved* matches say the object turned,
there is background. These places are remembered for the rest of the pass.

**Findings 5 and 6.** 5: the table above. 6: when 90 % of all matches did not move, at least 16 more than the desk
usually gives, *and the depth image shows what the last decided frame showed*, the object has stopped, whatever the
usual number of matches. The part about the depth image was found on the way: without it an almost plain object
in front of a printed desk counted as "stopped" while it turned.

**Findings 7 and 12.** The recorder of the final texture takes decided frames only. A pose enters the history when the
tracker has finally accepted it (`joint_accepted`), and a frame refused later is `Dropped` in the CSV.

**Findings 8-11, 13.** 8: `cg_live_s1_shows_the_defect` measures the pose's own steps and says what stage 1 really does
there: it freezes. 9: the error points move with the vase. 10: scenes with a cut depth window, a centred part, a repeating
print and missing colour frames; every check bounds lost frames and wrong fused frames. 11: the expected pose lives as long as
`follow_frames` steps. 13: the comment is back in its place.

**Frames without a predecessor** (measure 6, and every tentative frame). The next frame has turned two steps from the last keyframe,
too far for the ordinary matching. Features without a partner are looked for again within 6 mm of where they
should be (`ColorTracker::guided`). Where that is comes from the undecided frame between, if there is one
(`keep_bridge`), else from the measured motion. Both only say where to search: the 3D points always come from decided
keyframes. A match found this way speaks for a pose it fits, and counts as offered only then.

**The short turn** (`registration.rs::surface_depth_at`). A feature's depth came from a buffer in which the nearest of about
four noisy samples wins, so the point stood in front of the surface. It is now a plane through all samples around the
pixel. Only the joint option uses it.

## 6. 24 new random passes

Settings, committed before the run (one pass per seed 501-524, Python's `random.Random(seed)`, drawn in this order; 60 frames each):

| what | drawn from |
| --- | --- |
| turn a frame | 3-11 degrees (one decimal), either direction |
| distance | 200-350 mm in steps of 5 |
| contrast of the print | 0.20-0.60 |
| cell of the print | 6-12 mm |
| part off the axis | 0-60 mm in steps of 5 |
| depth noise | 0.20-0.50 mm |
| turn profile | even, uneven, stop-and-go |
| depth ends | one in four: 30 mm behind the axis |
| colour | one in four: every 7th frame has none |
| desk with things on it | one in two |

`gen(seed)`: `deg = round(uniform(3, 11), 1) * choice((1, -1))`, `dist = randrange(200, 351, 5)`, `contrast = round(uniform(0.2, 0.6), 2)`,
`cell = round(uniform(6, 12), 1)`, `off = randrange(0, 61, 5)`, `noise = round(uniform(0.2, 0.5), 2)`, `turn = choice((0, 1, 2))`,
`cut = choice((None, None, None, dist + 30))`, `gap = choice((0, 0, 0, 7))`, `clutter = choice((0, 1))`.

The run with seeds 501-524 showed two faults (fused frames 8 degrees off in one pass, and at the still desk's
pose in two). They are fixed, so these passes are no longer unseen. The same generator with **seeds 601-624** is run once
after that, on rules that do not change any more. (Written down before that run.)

The run with seeds 601-624 showed two more (a pass lost with 110 matches for its pose, a first frame fused 3.7 degrees
off). Fixed as well; after that the rules were frozen. **Seeds 701-724**, same generator, are the last set, and are run once.
(Written down before that run.)
