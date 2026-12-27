# Object turned by hand: can the AI mask carry it? (2026-12-26)

Two private Hybrid HD recordings (not in the repository) of a painted plastic part turned by hand in front of a scanner
that stands still, one captured with Color tracking (1 116 frames, 50 s), one with Feature (803 frames, 36 s). In the app
both failed: the tracker holds on to the still background. Question: is SAM 2.1's mask good enough to track the part
alone, and is it fast enough live? Laptop with a Radeon 890M, model `sam21-tiny-512-mem2-fp16` on DirectML.

Sections 1 to 5 are trials with the depth computed first and fed as on-device depth. Section 7 is what is built.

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
(every Nth picture with its own mask), `recorded_hand_turned_live` (the app's live path at scanner speed),
`recorded_hand_turned_recipes` (section 5, `SCANCRAFT_HAND_RECIPES`); `SCANCRAFT_HAND_PASS`, `_OUT`, `_PROMPTS` or `_BOX`,
`_VARIANT`, `_STEP`, `_SLOW`. Track Again on a project: `track_again_object_on_a_recording`
(`apps/scancraft/src/track_again_tests.rs`; `SCANCRAFT_HAND_PROJECT`, `_OUT`, `_BOX`, `_PICTURE`, `_TRACKING`).

## 7. Built: Track Again with "Track only the object"

The user draws a box round the object on one recorded picture; the AI follows it to the end and back to the beginning
(`object_masks.rs`), and each frame is cut to the mask of its own picture. Full-field HD and Hybrid HD, Feature or Color.

| Recording | Live, as scanned | Track Again, Feature | Color, first version | Color, final |
|---|---|---|---|---|
| Color, 1 062 pictures | 187 placed | 996 | 612 | 981 |
| Feature, 763 pictures | 350 | 689 | 504, the part twice | 692 |

The live numbers are mostly frames placed on the background. The object was found in every picture. A run takes 3 to 5
minutes. Against the normal handheld passes, along the normal: 95-96 % within 1 mm, median 0.08-0.13 mm (Color
recording, both runs); 84-94 %, 0.11-0.15 mm (Feature recording, which does not show one grip from all sides). Feature
and Color put each picture in the same place to 0.1-1 degree and 0.1-1.5 mm (median of 40 pictures), but for a few
seconds of the Feature recording (up to 3.6 degrees).

Seven things were needed beyond section 5:

- **The strip the colour camera does not see.** It sits beside the depth camera, so a mask of its picture says nothing
  about background hidden behind the object's edge; 3.8 % of the points of a simulated vase came from there.
  `cut_to_object` drops what lies more than 15 mm behind what the colour camera sees at that pixel: none left.
- **The way back after a loss with Color.** Recovery by shape (`recovery.rs`) was for Feature only; Color came back
  after 15 s, or at a wrong place, and drew the part twice. With only the object in the frame Color now finds its place
  by shape after a loss (`Tracker::set_object_only`).
- **A round object after a loss.** Its shape fits at every turn. After 9 unseen frames colour had no pose for the next
  one, and the shape placed it 7 degrees off (before these changes too), which spoiled the colour map: 20 degrees a second
  later. Now a view whose shape does not hold its place (`point_to_plane::hold` under 0.08: vase 0.02 to 0.06,
  this part 0.12 to 0.55) is placed by colour or not at all: at most 1.8 degrees off, and the pass waits until the
  object is turned back to a side that colour knows.
- **Front and back crooked with Color.** Placed by colour alone, the two sides of the turned part stood 2.4 to 3.9
  degrees crooked against the same part tracked by shape (which agrees with itself across recordings to 0.3-1.2). Now
  colour gives the start and the shape the place, where the shape holds one (the same measure, 0.08): 0.4 to 1.0 degree.
  On the round vase colour still decides; fitted by shape in every frame, it drifted 6.3 degrees in 44 instead of 1.5.
- **Half a second thrown away after each fast turn.** The guard against sliding (`slide_risk`) refused every frame for
  500 ms after a large move that followed a weak return. By hand every turn is a large move. With the object alone only
  the suspicious frame itself is refused: 481 to 614 placed (Feature recording, Color), and the clouds stay as exact.
- **A known side held differently.** In the hand an object comes back rolled in the picture, which no handheld scanner
  does. The search after a loss tried stored views only as they had been seen. It now also turns them in the picture
  until the long sides of the outline agree, both ways round (`Tracker::rolled_starts`). With the object hidden for 1.5 s
  of every 5 s, eight runs on the two recordings: 2 712 to 3 147 pictures placed, and no wrong return (two before, 145 and
  173 degrees off). An object that looks the same upside down is not placed by a guess: it waits.
- **A wrong return in live runs.** Live, half the pictures are missing, and Color then came back up to 175 degrees off in
  some runs and drew the part twice; Feature did so once for three pictures. A wrong place confirms itself after a few
  pictures, because its own points join the model. So the colour picture is asked at the return: no more than 15 % of the
  known surface may stick out beside the object's outline, and the printed points known for that side have to be there
  (Color only). After a loss of more than a second, or a large step, the first six pictures are followed but not fused.
  Exact repeats of the pictures of live runs, without and with this: Color, eight runs, 3 176 and 2 964 placed, over
  8 degrees or 10 mm off 172 and 30, half a turn off 47 and 3 (those 3 within the six that are not fused); Feature, six
  runs, 2 578 and 2 654 placed, 42 and 10 off, by up to 144 and 9 degrees.

What is still lost are the fastest turns (0.5 to 3 s each), until the object shows a side the model has. A side that was
never seen is not guessed: the object has to be turned back to one that was.

Passes that track the whole view are unchanged. A round object shows its turn only by colour: a simulated printed vase
follows a 59 degree turn with 4 to 7 % drift.

## 8. Built: the live mask in Hybrid HD

`mask_wait.rs`: each frame waits until the AI has answered a picture at or after its own, and is cut to what the answers
before and after it have in common, about a quarter of a second behind the scanner. Handheld with Feature or Color, and
always tracked on the object alone. A frame that finds no answer within 800 ms is dropped. The pass keeps one mask for
each frame, so a replay gives the same poses.

`recorded_hand_turned_live`, the recordings at scanner speed on the development laptop (Radeon 890M, 165-190 ms per
answer while tracking runs, a picture every 47 ms):

| Recording, tracking | Sent | As scanned | First version | Final, five runs |
|---|---|---|---|---|
| Feature recording, Feature | 803 | 350 | 449 | 338, 365, 377, 399, 525 |
| Feature recording, Color | 803 | - | - | 155, 202, 214, 236, 273 |
| Color recording, Color | 1 116 | 187 | 595 | 165, 278, 303, 395, 406 |

The numbers are placed pictures. They swing by a third or more between runs with the same program: what decides a run is
whether the object is found again after its first fast turn, and that depends on which pictures were dropped just then.
Track Again on the same recordings places nine in ten (section 7), so a live pass that lost much can be tracked again.
Against Track Again, none of the 15 runs came back half a turn off. What is left: while the part shows little surface
(two thirds of the usual points) the pose can slide, at most 18 degrees and 31 mm for 26 pictures in one run, and comes
back by itself.

- The driver keeps only its newest frame, and two were in work at most: a round of the worker that took longer than 47 ms
  cost one. The worker now fetches frames between its steps and has up to 8 in work while they wait for the AI.
- Feature needs 35 ms for a tracked frame of the 47 there are. Color needs 53-62 (2-4 of them for the place by shape of
  section 7), so it drops about four pictures in ten. 11 ms are the search for points in the colour picture, which could
  be done ahead on another core. Taking the colour start as good enough at once saved nothing measurable.
- At the end of a pass the frames that still wait are not used, about half a second.
- Not tried with the scanner. When these recordings were made the screen showed no working tracking to go by.
