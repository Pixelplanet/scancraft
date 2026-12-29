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
   how far the plane is off. It counts only if the sum is at least 4 times what the same signals with
   random phases would give (its angle is then good to about a third of a pixel); otherwise the plane
   of the dots stays. Bright pixels have no say in it: where bright meets dark, the value between two
   pixels has the phase of the bright one. Off by more than 4 pixels, or by more than 0.4 of the way
   to the next stripe: nothing.
3. The surface is continued into dark spots the dot match left empty, 2 pixels per round, at most 12
   rounds. Every step must be confirmed by the stripes, and must match on the dots clearly better
   than one stripe period to either side (one period is about 10 mm at 300 mm distance). Only the
   ground not known yet is compared; where that cannot be told, nothing is filled.

The dot match runs once but gives two maps: one with the contrast limit it always had, for tracking,
and one with a lower limit, for the fill alone. Tracking gets bit for bit the pixels it got before
(575 597 pixels of 25 pictures: none new, gone or changed). The new ones are fused like those of
`WeakFringes`: a tenth of the weight, seen three times. The rule is the capture setting
`hybrid_dots: faint_fringes`, on for new passes; recorded passes replay with the rule they were made
with.

## Single pictures

The yardstick is a stripe match over many pictures of a still scene, checked against the dots
(they agree to 0.09-0.22 mm). Only surface nearer than 420 mm counts.

| Dark paint | Filled | Median error | Right within 1 mm | Over 2 mm off |
| --- | --- | --- | --- | --- |
| 8 pictures used while building: before | 67.9 % | 0.235 mm | 65.0 % | 0.64 % |
| now | 77.6 % | 0.212 mm | 74.2 % | 0.80 % |
| 8 pictures of another pass, see below: before | 46.1 % | 0.387 mm | 41.7 % | 0.90 % |
| now | 67.2 % | 0.223 mm | 64.5 % | 0.62 % |
| 9 pictures of a third pass, see below: before | 27.8 % | 0.375 mm | 25.3 % | 0.22 % |
| now | 73.6 % | 0.284 mm | 70.5 % | 0.26 % |

The second and third set were held out while the method was built. After the reviews, the factor 4 of
step 2 (against 2.7 and 5.5) and which rules to drop were chosen with all three sets in view; the
differences there were under 1.5 points. Bright paint is unchanged. The larger errors sit within 3 pixels of a step.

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

Three reviews on the server, on made-up scenes. All points are fixed.

- **The lower contrast limit acted on the whole dot match**, so tracking and the measured movement
  could change a lot in scenes with much faint paint. Now two maps from one match.
- **At an edge the continuation ran up to 6 rows onto the ground behind it**, because the bright known
  side decided the comparison. Now the new ground must match by itself, and nothing is filled beyond
  the last place looked at. What is left are up to 3 rows. The dot match itself has them too, but
  where dark paint borders on darker ground they are filled more often than before.
- **Small dark spots and thin lines in bright paint** (third review, a fault of the second round) got
  the noise of their few pixels, up to 3.9 mm off. The limit now goes by what noise can do with the
  pixels there are, and bright ones at the rim are left out. Without stripes they are now as good as
  with `WeakFringes`; spots of 6 x 6 pixels with very weak stripes are up to 0.5 mm off.
- **Pixels that can read their phase but are at odds with their neighbours** were left empty although
  `WeakFringes` fills them. They are filled again (paint at the very limit: 57 % right within 1 mm
  against 60 %).
- "The next stripe cannot be compared" (side of the picture, no dots) counted as "it does not match".
- Faint dots in a bright picture were lost in rounding.
- The reach of 4 pixels was more than half a stripe period where the stripes are narrow.

Two agreement limits (0.3 and 0.7) and two masks did nothing any more and are gone. Every rule left was
switched off once to see a test fail; the only one without a test is the outlier check after the fill,
which on the real pictures takes the share over 2 mm off from 0.83 to 0.77 %.

## Whole passes

Replays are running; the numbers follow.

## Time

Follows with the replays. On single pictures 54-61 ms against 44-48 ms on a loaded laptop.

## Limits

- Very dark surfaces (under about half a grey level of stripes) still stay empty.
- Shown on one object and its table. Glossy black has not been tried.
- The fill keeps a tenth of the weight in the fusion although its noise is now close to that of
  stripe-placed pixels. A higher weight has not been tried.
