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
   pixels has the phase of the bright one. Off by more than 0.4 of the way to the next stripe: nothing.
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
| now | 76.5 % | 0.211 mm | 73.1 % | 0.78 % |
| 8 pictures of another pass, see below: before | 46.1 % | 0.387 mm | 41.7 % | 0.90 % |
| now | 66.1 % | 0.223 mm | 63.4 % | 0.60 % |
| 9 pictures of a third pass, see below: before | 27.8 % | 0.375 mm | 25.3 % | 0.22 % |
| now | 71.8 % | 0.283 mm | 68.8 % | 0.26 % |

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

Four reviews on the server, on made-up scenes. All points are fixed.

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
- The reach of 4 pixels was more than half a stripe period where the stripes are narrow. It is now 0.4 of
  the period.
- **Holes and slits narrower than about 14 pixels in dark paint** (fourth review) were closed by the paint
  around them, because too few new pixels were left to ask. They stay open now, but for the outer 3-4
  pixels (`WeakFringes`: 2-3).
- Beside a single missing pixel on a steep surface the slope was taken as level (1.2 pixels off).
- The second dot map could ask for more contrast than the first where a caller had lowered that limit.

The fifth to eighth review were about what came after the matching, see "A second table over the first".

Two agreement limits (0.3 and 0.7) and two masks did nothing any more and are gone. The rules were switched
off one by one to see a test fail; the only one without a test is the outlier check after the fill, which
on the real pictures takes the share over 2 mm off from 0.83 to 0.77 %.

## Whole passes

All 14 recordings (4 handheld, 10 on the turntable, Color and Feature) replayed with the old and the new
rule. **The same pictures are placed, at the same poses to the last digit**, so everything below comes from
the fill alone. Nothing was lost on the turntable; the errors against the stickers are those of before.

Handheld, whole cloud and the controller alone ("places" are cells of 1.5 mm that hold a point):

| Pass | Surface, whole cloud | Scatter, whole cloud | Controller: new places | gone | Scatter, controller |
| --- | --- | --- | --- | --- | --- |
| Color 1 | +18 % | 0.206 -> 0.144 mm | 9.1 % | 1.5 % | 0.181 -> 0.174 mm |
| Color 2 | +23 % | 0.176 -> 0.109 mm | 2.9 % | 2.1 % | 0.160 -> 0.143 mm |
| Feature 1 | +24 % | 0.224 -> 0.133 mm | 11.1 % | 6.1 % | 0.161 -> 0.117 mm |
| Feature 2 | +20 % | 0.228 -> 0.133 mm | 8.5 % | 2.3 % | 0.216 -> 0.192 mm |

**Most of the gain is the dark table, not the controller.** On the controller 3-11 % is new. What is gone there
are places with one or two points beside the surface; of places with three points or more 0.4-0.5 % are gone, in
Feature 1 2.7 %. Those 406 places were seen by one other picture (median) and looked through by 108, and hung
5 mm beside the surface: they were wrong before as well.

On the turntable the gain is small: +1 to +5 % surface, 1-3 % new places on the controller, scatter as before.
There every spot is seen from many sides, and the scatter comes from the poses. Within 120 mm of the object at
most 0.5 % of the old surface is gone, farther out more (background that only a few pictures saw).

## A second table over the first

In Feature 1 a piece of the table, 164 cm², hung about 10 mm over the real one. One picture just after a loss was
placed wrong. Measured surface like that is carved away by the pictures after it, but a carving view needs measured
depth in every pixel of a cell, and dark paint has none: nothing contradicted the fill. The old rule filled too
little there to show it.

Now a fill has to hold against the other fills (`scancraft-slam`: `fusion.rs::believable_fill`, `carve.rs::SeenPixels`):

- A point of a new fill is dropped if at least two of the last eight fills look through it by more than the
  margin of the carving (3 mm + 0.5 % of the distance).
- A fill takes away surface in front of it, but only surface that nothing but fills ever saw. What was measured
  even once stays.
- A fill can say "empty in front of me" only where every pixel around was measured or filled, as for measured depth.
  This is found before the points are thinned and stored in the length of the point's normal (0.65 or 0.5; measured
  points have 1), so files keep their form and a rebuild gives the same surface.

| Cells of 1 mm that float where other pictures look through | Before | Now |
| --- | --- | --- |
| Feature 1, 0.3 mm spacing | 16 412 | 1 158 |
| Feature 1, 0.5 mm (the default) | 12 947 | 903 |
| Color 1, 0.3 mm | 3 125 | 3 025 |
| Feature 2, 0.3 mm | 768 | 744 |
| Color 2, 0.3 mm | 324 | 207 |

What is left in Color 1 is one wedge of table, 5-6 mm too high, from the last seconds of the pass: too few pictures
come after it. It does not touch the controller.

The sixth review found that the first cure counted thinned points: at the default spacing it did nothing closer than
about 250 mm, and it could look past a thin dark thing that left only a gap. It also let fills carve measured surface
and counted one picture twice. All four are fixed, each with a test that fails without it. At the fast preview's
1 mm spacing the check gets weak below 200 mm, where the scanner measures nothing.

A seventh review found that the check then ignored what earlier pictures had *measured* well, that a cell without any
point beside it was passed over, and that points merged during a pause stayed invisible until the scan went on. These are
fixed as well. On the recordings it changes next to nothing: no point of Feature 1 moved, 19 of 1.3 million in Color 1.
An eighth review found that a paused scanner sends no pictures, so the points merged late still had to wait for one
(the worker now looks every 250 ms while paused), and that on a turntable a picture fused together with earlier ones
counted their pixels as its own. Both are fixed, each with a test that fails without the fix.

## Time

Measured on the owner's laptop (Ryzen AI 9 HX 370), which is the slowest machine this has to run on: whole
recordings fed at the scanner's own pace (one picture every 47 ms), no window, no scanner attached.

| Pass (pictures) | Pictures used | Tracking per picture, median | 95 % | Merging behind at the end |
| --- | --- | --- | --- | --- |
| Color handheld 1 (1421), before -> now | 1406 -> 1401 | 23.7 -> 26.4 ms | 34.5 -> 39.2 ms | 0.05 -> 1.5 s |
| Color handheld 2 (2044) | 2019 -> 2020 | 17.6 -> 20.2 ms | 27.4 -> 31.4 ms | 0.1 -> 0.1 s |
| Feature handheld 1 (1531) | 1529 -> 1526 | 10.5 -> 11.6 ms | 21.8 -> 25.2 ms | 0.2 -> 1.7 s |
| Color turntable, controller (1660) | 1660 -> 1660 | 22.0 -> 23.6 ms | 28.4 -> 29.8 ms | 0.1 -> 0.1 s |
| Color turntable, jar (1652) | 1652 -> 1651 | 19.0 -> 20.2 ms | 25.9 -> 27.3 ms | 0.1 -> 0.1 s |

Final version, old and new rule in turn; the two handheld 1 rows are the mean of two runs each. The number of pictures
used varies by up to 20 of 2044 from run to run.

**The laptop itself is not always equally fast.** For a while the same programs took a third longer, old and new version
alike. Color handheld 1 then used 1376-1395 pictures before and 1358-1373 now (97 and 96 %), 30-32 and 34 ms per picture,
and the merging was 6 s behind at the end. So at such a time about one picture in a hundred more is left out, and the last
seconds of surface appear late. The finished surface does not depend on it.

Matching runs beside the tracking (two pictures at a time) and takes 33-35 ms per picture instead of 28-30.

The first version did not manage this: 462 of 500 pictures, and the model fell 4-5 s behind in 24 s. What
changed, none of it in the result except the second point:

- Only one stored picture in three keeps its fill, but it was made for every picture. It is now made for
  those alone, on two threads of its own; the tracking does not wait for it, the merge does.
- What is shown is worked out only every 4 to 16 pictures while merges lag behind, the more behind the rarer (a fixed
  four left Color handheld 1 up to 13 s behind). The model is the same; points appear later then, and
  `new_points` in tracking.csv is booked to a later picture. Points merged during a pause are now shown in it.
- Merging looks for the surface along the normal of each point, 105 voxels, most of them empty. It now
  remembers the blocks it looked at and passes over empty groups: the whole merge takes 25 % less, with
  byte-identical output.

## Limits

- Very dark surfaces (under about half a grey level of stripes) still stay empty.
- Shown on one object and its table. Glossy black has not been tried.
- Timed by feeding recorded pictures. With the window open and the scanner's
  own stream to decode, there is less room; not tried yet.
- The fill keeps a tenth of the weight in the fusion although its noise is now close to that of
  stripe-placed pixels. A higher weight has not been tried.
