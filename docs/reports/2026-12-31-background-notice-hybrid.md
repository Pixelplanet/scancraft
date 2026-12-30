# A Hybrid HD scan that follows the still background notices it while it runs (2026-12-31)

Open-issues 4.29, point 2 of "Second real case". Branch `agent/l-20261230-203655-22b961fcb305`, on top of the
still-background notice for Full-field HD ([2026-12-29-still-background.md](2026-12-29-still-background.md)), which it merges.

**Everything here was measured on the simulator. Nothing was run on a real recording, a scanner or a window.**

## What was wrong

Two real Hybrid HD + Feature scans of a game controller went wrong without a word: in one the poses followed a white cup
behind a part that stood too near, in the other they turned at 1.9 instead of 4.2 degrees per second because of a 4 cm cube
beside the turntable. Every frame counted as tracking and all of it was fused. The notice existed for Full-field HD only.

## What it does now

It runs on turntable passes in Hybrid HD with **Color**, and with **Feature when colour is recorded**
(`still_background_default`). Without colour there is nothing to judge by: the infrared pictures show the projector's dots,
which stand still. Full-field HD, marker modes and handheld passes are as before.

Two proofs, either is enough:

1. **The print turns, the poses do not follow** (`picture_turn.rs`). Print seen in two pictures, with measured depth in both,
   gives the part's own motion in the scanner's frame. It counts only if at least 12 matches and 60 % of those that moved agree
   on one rigid motion, and that motion is what a turntable does: a turn about an axis near the part, without a shift along
   it, always the same way round. The alarm needs three such intervals of 4 degrees or more, 10 degrees in all, with the poses at least
   5 degrees and 40 % behind. No speed is assumed; stops and changes of speed are fine. If the scanner's motion sensor
   says it was turned in between, the interval says nothing.
2. **The pictures move where nothing is measured, and the poses stand still** (`still_background.rs`). The proof of
   Full-field HD, stricter: four intervals over at least a second, poses that turned less than 40 % of the least turn the
   pictures can show, and a match beside measured surface does not count (host stereo leaves holes at edges).

Then:

- The frames stored since pictures and poses last agreed are taken out of the pass, with their colour pictures. They can be
  restored in the Browser, without the pictures. In Full-field HD the pictures of such frames now go too. (Agreement counts once it held for 30 degrees the first time, 8 degrees afterwards.)
- Nothing is fused, and the frames count as lost, until the poses are proven again: 8 degrees of agreement with the print, or, if
  only the second proof had spoken, 20 degrees of turn with nothing against them.
- If nothing of the pass was left, it starts over by itself and keeps the new start only once that is proven. A new start that is
  contradicted is dropped and tried again; so is one that is still unproven at a pause or at Stop.
- On screen: "The scan does not turn with the part · take away what stands still beside or behind the turntable, and check the
  distance". Status line: "Not turning with the part · Clear the table". A message says how many frames were taken out.

A new session records that the notice was on (`still_background` in its settings). A session without that entry replays without it, as
it was made. Track Again uses it like a new scan, except when the shape alone was asked for.

Two mistakes found on the way: a replay that dropped a pass's pictures left the list of their sessions as it was (they went out of
step); and the live view kept showing points of a pass that had started over.

## Numbers (simulator)

Joint fit of a new pass (`colour_geometry` 4). "Wrong": more than 2 degrees off.

| Case | Notice off | Notice on |
|---|---|---|
| Faint small vase among still things, 4.2 °/s, 110 frames (print contrast 0.4 and 0.5) | 104 wrong, all kept as tracking | noticed at frame 27 (2.5 s), 20 wrong before it, none left in the pass |
| The same with a cup-sized post behind it | 104 wrong | noticed at frame 23, 16 before it, none left |
| Things taken away at frame 50 | – | goes on by itself at frame 122, 40 frames kept, worst 1.4 degrees |
| Poses made to turn at 45 % from frame 50 to 79 (1 degree a frame) | wrong frames stay, more than 10 degrees off | noticed at frame 63, the wrong ones taken out, goes on at frame 94, worst 0.0 degrees |
| Poses made to turn at 45 % from the first frame to 49 | – | noticed at frame 16, only frames from 53 on kept |
| Box beyond the range (750 mm) | follows the background | noticed at frame 32 |

With poses made to turn at 45 % or not at all, proof 1 alone spoke up after about 33 frames at 4.2 °/s (3.1 s).

**How often it speaks up in honest scenes:** never, and it changed nothing.

- 16 scenes with Color and with Feature, 160 frames each (box, vase, fast turn, stops, late start, light platter, repeating print, small
  things, a cube beside, a post behind, faint print): 30 passes that go right without it and two that are lost by themselves; every
  count, pose error and stored frame the same with and without the notice.
- Three scenes over more than a full turn (box, vase among still things, faint print), Color and Feature: the same.
- The nine scenes of `still_background.rs` in Hybrid HD, 36 passes (`honest_hybrid_scenes_stay_quiet`): 11 go right, 0 told.
  25 go wrong there without the notice (mostly a smooth round vase read by its shape alone, or 4 degrees a frame); it spoke up in 18 of those.
- Five good passes in `still_hybrid.rs`, Color and Feature, compared pose by pose: identical.
- The proof alone, with exact poses, with 0.25 degrees and 0.25 mm of noise on them and with poses 20 % too slow, in thirteen scenes: no
  alarm.

**Cost:** 0.3 to 2 ms a frame for the notice alone (measured with two or three jobs side by side), beside 100 to 300 ms a frame for the
whole pass in the same runs.

## What it does not catch

- A part without print on the side in view, in range, with nothing moving that has no depth: there is no proof, and it stays silent.
- A slip of less than 40 %, and a slip of poses that still turn (more than 40 % of the least turn) on a part whose print is too faint
  for proof 1.
- The near vase of `still_background.rs` at 66 ms a frame: the pass is lost by itself after 15 frames, before the second of proof is
  over; the frames fused until then stay.
- A big box at 750 mm on 0.15 mm depth noise and 95 ms a frame is missed in one variant: too few matches without depth, and they
  shift like somebody walking past.
- While a pass with frames left is being followed, the live view still shows the points that were taken out; the pass itself does
  not have them after Stop.
- A turntable that stands while something large moves steadily behind it, out of range, for more than a second can set off proof 2.
  The pass takes back what it fused since the last proof and goes on after 20 degrees of turn.

## Not tested

Real recordings, the scanner, Wi-Fi or USB, the window itself (words are tested as text), and how real pictures (blur, room light,
the lag of the colour camera) change the counts above. The limits were set on the simulator.

## To check on the real recordings

1. The two bad scans, Track Again with Feature and colour: does the notice speak, how long after the poses go wrong, and does nothing
   wrong stay?
2. The ten good passes with the axis at 305 to 313 mm: it must say nothing, and the poses must be the same as without it.

## Tests

`picture_turn.rs` (5), `tests/still_hybrid.rs` (4: falling behind, wrong from the start, faint part among still things, good passes the
same with and without), `tests/still_background.rs` (Hybrid HD is now expected to run, where these tests had expected the old
refusal; slow test `honest_hybrid_scenes_stay_quiet`), one each in scancraft-slam (`forget_keyframes`) and scancraft-color
(`forget_from`), and in the app one for the words and pictures and one live Hybrid HD pass with Track Again.
