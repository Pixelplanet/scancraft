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
- [ ] Continue Pass and project reload
- [ ] Joint fit after Continue Pass

## Search

320 × 256 grey, normalized high-pass 80 × 64 thumbnails, all views scored. Up to five neighbours within 4° and 25 mm, best ≥0.70, neighbours ≥0.60, veto another peak within 0.012. Three levels of bidirectional flow. Distances scale with the image grid. Require 20 moving corners, 20 inliers and half the pairs, two contributing views, minor spread ≥35 original px. Local RANSAC starts at the best view, refines calibrated 2D–3D reprojection and must finish within 2.5° and 12 mm. No turn model.

Release textured plane, one thread, 400 views including distractors, 20 successful searches. Median 12.24 ms, maximum 14.77 ms. Mean store 0.84 ms at 640 × 512 with corners already measured. View payload upper bound 50.62 MB plus query history (16 grey pictures at most).

## Lost Color

Capture 6 enables `picture-return` on dense Color, handheld included. The ordinary tracker supplies corners while tracking. Only a lost pass asks the index. A candidate must clear the existing support, inlier share, RMS and visibility gates at the proposed pose. Filter the sample and visibility comparison by the still limit and joint depth history. Two nearby kept views that saw through a model point identify a contradiction already in the model. This matters when historical copies of the cube stand in front of the vase.

A second independent proposal 100–400 ms later must explain measured flow back to the first picture. Both poses need depth agreement. Neither frame is fused. The second anchors the new local picture map. A clock reversal, take-back or new world invalidates pending evidence.
