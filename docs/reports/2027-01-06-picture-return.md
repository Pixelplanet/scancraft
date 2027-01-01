# Finding a Color pass again

## Good enough, set before measurement

Use simulator truth. A placement is wrong above 3° or 15 mm. No wrong placements.

1. Printed turntable part beside a stationary cube, 60 and 200 pictures omitted at three places each. Return within 3 s of seeing a known side.
2. Continue a printed round vase half and a quarter turn on. Right or refused. At an unseen side refuse until a known side returns.
3. Continue an unprinted round vase half a turn on. Refuse.
4. Four identical labels. No wrong placement.
5. Repeat 2 after save and reopen.
6. Handheld, lose 100 pictures, return at a known side.
7. New tests must catch removal of the change. Keep existing test limits.

Budget 60 MB for 400 views, 25 ms per lost picture on one core, median tracking overhead at most 1 ms. Preserve capture versions 0–5.

## Work

- [x] Whole-pass picture search
- [x] Lost Color tracking with surface and second-picture checks
- [x] Ordinary tracking first on short losses (2b)
- [ ] Continue Pass and project reload
- [ ] Joint fit after Continue Pass

## Search

320 × 256 grey, normalized high-pass 80 × 64 thumbnails, all views scored. Up to five neighbours within 4° and 25 mm, best ≥0.70, neighbours ≥0.60, veto another peak within 0.012. Three levels of bidirectional flow. Distances scale with the image grid. Require 20 moving corners, 20 inliers and half the pairs, two contributing views, minor spread ≥35 original px. Local RANSAC starts at the best view, refines calibrated 2D–3D reprojection and must finish within 2.5° and 12 mm. No turn model.

Release textured plane, one thread, 400 views including distractors, 20 successful searches. Median 12.24 ms, maximum 14.77 ms. Mean store 0.84 ms at 640 × 512 with corners already measured. View payload upper bound 50.62 MB plus query history (16 grey pictures at most).

## Lost Color

Capture 6 enables `picture-return` on dense Color, handheld included. The ordinary tracker supplies corners while tracking. Only a lost pass asks the index. A candidate must clear the existing support, inlier share, RMS and visibility gates at the proposed pose. Filter the sample and visibility comparison by the still limit and joint depth history. Two nearby kept views that saw through a model point identify a contradiction already in the model. This matters when historical copies of the cube stand in front of the vase.

A second independent proposal 100–400 ms later must explain measured flow back to the first picture. Both poses need depth agreement. Neither frame is fused. The second anchors the new local picture map. A clock reversal, take-back or new world invalidates pending evidence.

## Short losses (step 2b)

Requester’s offline sticker scores at e14f75c9, before the short-loss fix. Counts start at the loss or first gap. Paired rows are 60 / 200 omitted pictures at three places.

| Recording | Pictures | Placed v6 | Wrong v6 | Placed v5 |
|---|---:|---:|---:|---:|
| Controller | 1,322 | 692 | 0 | 0 |
| Jar | 576 / 156 | 135 / 0 | 0 / 0 | 67 / 41 |
| Controller A | 777 / 357 | 396 / 145 | 0 / 0 | 174 / 105 |
| Controller B | 963 / 543 | 72 / 72 | 0 / 0 | 0 / 0 |

Controller loss at 62 s, known side from 86 s, first v6 placement at 87.9 s. Five uninterrupted recordings (5,347 pictures) matched v5 exactly in state, pose and keyframe. But after one failed fit at 25.55 s v5 tracked again 47 ms later and placed 670 more pictures. An exclusive picture search could not recognize a new side. The jar lost 41 correct placements the same way.

Version 5 now tries every ordinary frame first, including its original hints and limits. A placement clears all waiting picture evidence. Only a refusal asks the search on that same frame. A miss or tentative answer never charges another loss or consumes the ordinary tracker's tentative pose. The confirmed picture can reuse its measured corners. Three simulator comparisons failed at e14f75c9 and now match v5 frame for frame (one missing depth, three single failures, and a missing depth followed by four omitted pictures). Compare state, pose, keyframe, loss count, support limit and rejection reason. Recheck all above recordings after this change.
