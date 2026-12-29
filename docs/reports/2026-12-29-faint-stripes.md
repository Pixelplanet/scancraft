# Dark paint in Hybrid HD: stripes too faint for one pixel are read over a small window

2026-12-29, branch `agent/faint-stripes`, on `agent/next-1230`. No AI model. Measured on private
Hybrid HD recordings of a game controller with a camouflage print (they stay on the owner's PC;
only numbers here). No scanner used.

## The problem

Hybrid HD sends one dot (speckle) picture pair and four phase-shifted stripe pictures per camera.
On dark paint the stripes are only one or two grey levels strong. A single pixel cannot read its
phase from that, so `DotFill::WeakFringes` (26 Dec) takes the dot match there, averaged by a plane.
Where the dots do not match either, the surface stays empty.

## What it does now (`crates/scancraft-hybrid/src/faint.rs`, `DotFill::FaintFringes`)

1. Every second pixel with a dot match gets the plane of the matches around it (9 x 9 pixels).
2. The four stripe steps are one complex number per pixel. Unlike a phase map, these can be added
   up: left times conjugated right, summed over the window along the plane. The angle of the sum is
   how far the plane is off, and its length says how well the two pictures agree. Agreement under
   0.3: the plane of the dots stays. More than 4 pixels off: nothing.
3. The surface is continued into dark spots the dot match left empty, 2 pixels per round, at most 12
   rounds. Every step must agree on the stripes (0.7), and must match on the dots clearly better
   than one stripe period to either side (one period is about 10 mm at 300 mm distance).

Pixels the stripes place by themselves are untouched, and only these are used for tracking. The new
ones are fused like those of `WeakFringes`: a tenth of the weight, seen three times. The rule is
the capture setting `hybrid_dots: faint_fringes`, on for new passes; recorded passes replay with
the rule they were made with.

## Single pictures

The yardstick is a stripe match over many pictures of a still scene, checked against the dots
(they agree to 0.09-0.22 mm). Only surface nearer than 420 mm counts.

| Dark paint | Filled | Median error | Right within 1 mm | Over 2 mm off |
| --- | --- | --- | --- | --- |
| 8 pictures used while building: before | 67.9 % | 0.235 mm | 65.0 % | 0.64 % |
| now | 80.2 % | 0.223 mm | 75.5 % | 1.09 % |
| 8 pictures of another pass, not used: before | 46.1 % | 0.387 mm | 41.7 % | 0.90 % |
| now | 68.1 % | 0.226 mm | 65.2 % | 0.72 % |
| 9 pictures of a third pass, not used: before | 27.8 % | 0.375 mm | 25.3 % | 0.22 % |
| now | 73.8 % | 0.285 mm | 70.5 % | 0.39 % |

Bright paint is unchanged. Of the pixels tracking uses (13 000-17 000 per picture), 29-63 are new
and 8-27 are gone; the others have the same value. The larger errors sit within 3 pixels of a step.

## A fault found on the way

The first version (`4738fab8`) left square patches ten times as noisy as their surroundings. The
pitch of the stripes in the right picture, which turns the angle into pixels, was

- looked up at the left picture's position, 100-200 pixels away, and
- averaged by brightness, so that one marker sticker set it for all the dark paint around it
  (-0.17 instead of -0.55 radians per pixel, in places with the wrong sign).

It is now taken where the plane lands, every 32-pixel tile counts by how evenly its stripes run, and
a correction that does not settle in two rounds is not used. Both faults have a test that fails on
the old code.

## Whole passes

Replays are running; the numbers follow.

## Time

Follows with the replays. On single pictures 54-61 ms against 44-48 ms on a loaded laptop.

## Limits

- Very dark surfaces (under about half a grey level of stripes) still stay empty.
- Shown on one object and its table. Glossy black has not been tried.
- The fill keeps a tenth of the weight in the fusion although its noise is now close to that of
  stripe-placed pixels. A higher weight has not been tried.
