# Hybrid HD: the fringes are older than the dots, and a moving scanner lost its depth (2026-12-27)

Branch `agent/hybrid-time-gap`. Code: `crates/scancraft-hybrid/src/movement.rs`.

## 1. What was seen

Four handheld Hybrid HD passes round one object (Color and Feature tracking, about 5 800 pictures) lost 390 pictures in
38 stretches. In every stretch the depth had shrunk to about 2 % of the picture or less just before the loss. In most
of them the object was still in view, at a normal distance, and the dots alone still gave its depth.

Not the cause:

- **the scanner's speed as such**: the share of dot pixels that got fringe depth is the same from 0 to 400 mm/s
- **dark paint**: the fringes are as strong in the lost pictures as in the good ones (median modulation 6, a tenth of
  the pixels above 17)

## 2. The cause

A Hybrid HD picture holds a speckle pair (the dots) and four fringe pairs. The matcher takes a pixel's coarse disparity
from the dots and then looks for the same fringe phase within 1.5 px of it. In the pictures that lost their depth, the
phase at the dots' match was off by **the same amount all over the picture**. The amount went smoothly up and down from
picture to picture, by up to 6 px.

It follows the change of the dots' disparity at a pixel (correlation -0.93 over 44 pictures of three passes). So the
fringes show the scene as it was **about 30 ms before the dots** (22 to 35 ms in the three passes). When the distance at a pixel
changes by more than about 1.5 mm in that time, the right match is outside the search and the pixel gets nothing. Moving
the scanner sideways or up over a slanted surface changes the distance too, which is why no single direction of
movement stood out.

## 3. The rule

- The disagreement is measured per picture in tiles of 64 px, as the mean direction of the phase differences at the
  dots' matches. A tile needs 40 measured pixels that agree. Tiles without a value take their neighbours'.
- The phase search starts from the dots' disparity plus that disagreement. The search width stays 1.5 px.
- Pixels that only the dots place get the same shift. Both depth images then show the moment of the fringes.
- The phase repeats every 10 to 15 px, so a fast movement could be read a whole period wrong. The change of the dots since the
  picture before says which reading is right, **tile by tile**: where the two differ by more than a quarter of a period, that part
  of the picture gives no depth (nor does what its neighbours filled in from it). So an object that moves before a still wall
  is judged by itself. A tile that cannot tell (no dots there in the picture before) or nearly fits counts when it agrees
  with a trusted neighbour; one that is more than half a period off never does. Without a picture in the last 300 ms only
  what the search finds without any shift counts (1.5 px).

A new pass runs with the rule and records it (`hybrid_movement` in its capture settings). A pass from before it replays
as it ran. Track Again uses the rule on any pass.

## 4. Results on recordings

Replayed twice with everything else the same. The recordings are private.

| Pass | Pictures | Lost before | Lost now | Points |
|---|---|---|---|---|
| handheld, Color 1 | 1267 | 55 | 9 | 1.88 -> 2.16 M |
| handheld, Color 2 | 2012 | 133 | 36 | 1.69 -> 1.88 M |
| handheld, Feature 1 | 1475 | 139 | 86 | 1.49 -> 1.74 M |
| handheld, Feature 2 | 1073 | 63 | 33 | 1.57 -> 1.67 M |

- Most of the remaining losses are pictures with the object out of view, too far away or too near.
- **The added depth is as good as the rest.** Two neighbouring pictures were compared along the line of sight: half of the pixels
  that only the rule places agree within 0.30 to 0.33 mm, against 0.28 mm for those placed before too, and neither has an
  offset (within 0.013 mm). 18 to 23 % more pixels are placed.
- The points' distance to the model while tracking is unchanged (0.36 to 0.42 mm).
- **Slow turntable passes** (nothing was lost before): compared with a steady turn about one axis, as a check only, Feature
  stays the same (0.5 degrees rms). Color goes 6.3 -> 5.6, 2.5 -> 2.3, 2.1 -> 2.3 and 0.83 -> 0.85 degrees rms in four passes, which is
  within the scatter of Color; a fifth, which had gone 33 degrees rms wrong, comes to 1.7.
- **Time**: 1 to 2 ms more per picture (median 44.9 -> 45.9 ms for the stereo on the development laptop).

## 5. Tests

`scancraft-hybrid`: a wall that moves between the fringes and the dots; a still one gives the same depth image bit for
bit; a reading that is a whole period off, or half a period with nothing to compare it with, is refused; an object that
moves before a still wall is followed, or dropped alone while the wall stays. `scancraft-pipeline`: a
fast approach is followed from the second picture on, directly and through the frame pool. App: the setting is recorded,
replayed, and absent from older records.

## 6. Open

- Not tried live.
- The colour picture's own time against the fringes is not measured.
- Astride a depth step inside one tile, the tile takes the larger part's movement.
- When the raw recording is missing a picture (a slow disk), a replay judges the next one against an older picture and may keep or
  drop other parts than the live pass did.
- On a scanner that stands still the pixels that only the dots place still move by the measured disagreement, which is only noise
  there (its size was not measured).
