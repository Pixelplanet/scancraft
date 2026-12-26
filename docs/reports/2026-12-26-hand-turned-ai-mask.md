# Object turned by hand: can the AI mask carry it? (2026-12-26)

Two private Hybrid HD recordings (not in the repository) of a painted plastic part turned by hand in front of a scanner
that stands still, one captured with Color tracking (1 116 frames, 50 s), one with Feature (803 frames, 36 s). In the app
both failed: the tracker holds on to the still background. Question: is SAM 2.1's mask good enough to track the part
alone, and is it fast enough live? Laptop with a Radeon 890M, model `sam21-tiny-512-mem2-fp16` on DirectML.

**The live mask is off in Hybrid HD today** (`scancraft_pipeline::live_mask_can_cut`): the depth is made inside the
pipeline. The trials here compute the depth first and feed it as on-device depth. Nothing of this is in the app yet.

## 1. Mask

- One box in the first picture: the part was never lost in 1 062 and 763 colour pictures (IoU estimate median 0.98 /
  0.96, lowest 0.92 / 0.87), also with every 30th picture only. The hand is practically never in the mask (median 0 %,
  worst 1.6 %, judged by skin colour and by eye on a sheet of pictures).
- One click can select only a piece of the part (it followed that piece very well): the start needs a box or more clicks.

## 2. Speed

- 126-130 ms per picture alone on the laptop (p95 132-138): image encoder 74, memory 24, decoder 9, store 5, picture
  conversion 15. The scanner sends one every 47 ms.
- It does run on the graphics chip: 60-70 % load on the "3D" engine during the live part, 1-3 processor cores. The
  8 cores before that are the trial's own depth computation.
- **Fixed:** the AI's queue had room for one picture, so each picture waited out the answer before it. Without a queue
  (`LiveAiRunner::new`) the mask is 4.2-5.5 pictures old instead of 7.3-7.7.

## 3. Tracking the part alone

| Run | Placed (Feature recording) | Placed (Color recording) |
|---|---|---|
| Every picture with its own mask (not possible live) | 694 of 763 | 921 of 1 062 |
| Every third picture, each with its own mask | 75 of 255 | 130 of 354 |
| Live path at scanner speed, before the queue fix | 559 of 803 | 635 of 1 116 |
| Live path at scanner speed, after it | 486 and 509 of 803 | 834 of 1 116 |

All runs track by Feature. The live path is the app's own scan worker: every picture is tracked, the newest mask is
carried to it by the predicted motion. It is timing dependent, so two runs of one recording differ.

**What limits it is the way back after a loss**, not the mask: gaps of up to 9.4 s, and one Feature run did not come back
in the last 13 s. After a loss there is no motion to carry the old mask with, so frames are cut at the wrong place.

**Accuracy.** Normal handheld passes of the same part (Feature, Color) fitted onto the clouds, distance along the normal:

| Cloud | Within 1 mm | Median | 80 % |
|---|---|---|---|
| Feature, every picture | 83 / 93 % | 0.14 / 0.11 mm | 0.34 / 0.27 mm |
| Feature, live path | 78 / 82 % | 0.14 / 0.08 mm | 0.30 / 0.22 mm |
| Color recording, live path | 88 / 94 % | 0.14 / 0.08 mm | 0.32 / 0.21 mm |

The live clouds have loose specks at the rims, and the Feature one lacks the part seen only after the loss. The Color
recording run with every picture went on at a wrong place after a 125-picture loss and shows the part twice.

## 4. What a hand-turned mode needs

1. The mask cuts the depth the PC computes in Hybrid HD, the dots included.
2. Start with a box (or several clicks), only the part is tracked and fused.
3. **After a loss, a frame waits for its own mask:** keep the frames the AI was given and place the one it has just
   answered, instead of cutting a new frame with an old mask.
4. Going on after a loss only when the place is certain (the part has alike sides); else the frame is dropped.
5. Track Again with an AI mask: no speed limit, every picture gets its own mask. The first useful step, since it works on
   passes that are already recorded.

## 5. Recipes compared

`recorded_hand_turned_recipes`: masks and depth made once, then tracked by Feature under different rules. In the lower
four rows the AI answers every third picture, as it can live.

| Mask of a picture | Tracked on | Tracker's depth image | Feature recording | Color recording | Cloud |
|---|---|---|---|---|---|
| its own | fringes and dots | whole | 700 of 763 | 957 of 1 062 | one part, clean |
| its own | fringes and dots | cut to the part | 702 | 991 | Color: the part twice |
| its own | fringes only | whole | 426 | 772 | incomplete |
| common part of the answers before and after | fringes and dots | whole | 683 | 972 | one part, clean |
| nearest answer | fringes and dots | whole | 666 | 952 | more specks at the rim |
| last answer | fringes and dots | whole | 497 | 447 | broken |

- **The tracker should see the whole depth image**, cut is only what it registers and fuses: looking past the part at the
  background contradicts a wrong place, so the wrong return of the Color recording is gone.
- **Live should run about 0.25 s behind**, so a picture gets the common part of the masks before and after it. The poses are
  0.2-0.3 mm and 0.1-0.2 degrees from those with every picture's own mask, and nothing has to be predicted after a loss.
- The dots take part in tracking here. Section 3 of the Hybrid report keeps them out of handheld tracking because of flat
  dark surroundings; those are cut away here.

## 6. How to repeat

`apps/scancraft/src/live_ai_recorded.rs` (ignored tests, installed models needed): `recorded_hand_turned_object`
(every Nth picture with its own mask) and `recorded_hand_turned_live` (live path at scanner speed);
`recorded_hand_turned_recipes` (section 5, `SCANCRAFT_HAND_RECIPES`); `SCANCRAFT_HAND_PASS`, `_OUT`, `_PROMPTS` or `_BOX`,
`_VARIANT`, `_STEP`, `_SLOW`.

Checked: the 30 live AI tests that need no models pass with the queue change. Not checked: the whole app suite with it, a
scan with the scanner. The matcher's 30-40 ms per frame are not in the live runs.
