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
   0.3: the plane of the dots stays. Off by more than 4 pixels, or by more than 0.4 of the way to the
   next stripe: nothing.
3. The surface is continued into dark spots the dot match left empty, 2 pixels per round, at most 12
   rounds. Every step must agree on the stripes (0.7), and must match on the dots clearly better
   than one stripe period to either side (one period is about 10 mm at 300 mm distance). Only the
   ground not known yet is compared; where that cannot be told, nothing is filled.

The dot match runs once but gives two maps: one with the contrast limit it always had, for tracking,
and one with a lower limit, for the fill alone. Tracking gets bit for bit the pixels it got before
(575 597 pixels of 25 pictures: none new, gone or changed). The new ones are fused like those of `WeakFringes`: a tenth of the weight, seen three times. The rule is
the capture setting `hybrid_dots: faint_fringes`, on for new passes; recorded passes replay with
the rule they were made with.

## Single pictures

The yardstick is a stripe match over many pictures of a still scene, checked against the dots
(they agree to 0.09-0.22 mm). Only surface nearer than 420 mm counts.

| Dark paint | Filled | Median error | Right within 1 mm | Over 2 mm off |
| --- | --- | --- | --- | --- |
| 8 pictures used while building: before | 67.9 % | 0.235 mm | 65.0 % | 0.64 % |
| now | 76.5 % | 0.215 mm | 72.7 % | 0.74 % |
| 8 pictures of another pass, not used: before | 46.1 % | 0.387 mm | 41.7 % | 0.90 % |
| now | 66.3 % | 0.223 mm | 63.6 % | 0.61 % |
| 9 pictures of a third pass, not used: before | 27.8 % | 0.375 mm | 25.3 % | 0.22 % |
| now | 71.7 % | 0.282 mm | 68.6 % | 0.31 % |

Bright paint is unchanged. The larger errors sit within 3 pixels of a step.

## A fault found on the way

The first version (`4738fab8`) left square patches ten times as noisy as their surroundings. The
pitch of the stripes in the right picture, which turns the angle into pixels, was

- looked up at the left picture's position, 100-200 pixels away, and
- averaged by brightness, so that one marker sticker set it for all the dark paint around it
  (-0.17 instead of -0.55 radians per pixel, in places with the wrong sign).

It is now taken where the plane lands, every 32-pixel tile counts by how evenly its stripes run, and
a correction that does not settle in two rounds is not used. Both faults have a test that fails on
the old code.

## What the reviews found

Two reviews on the server (made-up scenes, independent of each other) went through `d73b7138`. Both
found the first two faults below; the first review found the others. All are fixed, each with a test
that fails without its fix:

- The lower contrast limit acted on the whole dot match, so tracking and the measured movement could
  change a lot in scenes with much faint paint. Now two maps from one match.
- At an edge the continuation ran up to 6 rows onto the ground behind it, because the bright known
  side decided the comparison. Now the new ground must match by itself, and nothing is filled
  beyond the last place looked at. What is left are up to 3 rows. The dot match itself has them too,
  but where dark paint borders on darker ground they are now filled more often than before.
- "The next stripe cannot be compared" (side of the picture, no dots) counted as "it does not match".
- Faint dots in a bright picture were lost in rounding.
- The reach of 4 pixels was more than half a stripe period where the stripes are narrow.
- Seven rules had no test. Each now has one that fails when the rule is switched off, except the
  agreement of 0.7 for a continued step: without it nothing changed in the scenes tried.

The stricter rules cost 1.8-3.7 points of filled dark paint; the share over 2 mm off fell by a fifth to
a third.

## Whole passes

Replays are running; the numbers follow.

## Time

Follows with the replays. On single pictures 54-61 ms against 44-48 ms on a loaded laptop.

## Limits

- Very dark surfaces (under about half a grey level of stripes) still stay empty.
- Shown on one object and its table. Glossy black has not been tried.
- The fill keeps a tenth of the weight in the fusion although its noise is now close to that of
  stripe-placed pixels. A higher weight has not been tried.
