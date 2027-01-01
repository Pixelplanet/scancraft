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
- [x] Continue Pass and project reload
- [x] Joint fit after Continue Pass

## Search

320 × 256 grey, normalized high-pass 80 × 64 thumbnails, all views scored. Up to five neighbours within 4° and 25 mm, best ≥0.70, neighbours ≥0.60, veto another peak within 0.012. Three levels of bidirectional flow. Distances scale with the image grid. Require 20 moving corners, 20 inliers and half the pairs, two contributing views, minor spread ≥35 original px. Local RANSAC starts at the best view, refines calibrated 2D–3D reprojection and must finish within 2.5° and 12 mm. No turn model.

Release textured plane, one thread, 400 views including distractors, 20 successful searches. Median 7.54 ms, maximum 8.18 ms. Mean store 0.41 ms at 640 × 512 with corners already measured. View payload upper bound 50.62 MB plus query history (16 grey pictures at most).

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

Version 6 now runs version 5 tracking first on every ordinary frame, including its original hints and limits. A placement clears all waiting picture evidence. Only a refusal asks the search on that same frame. A miss or tentative answer never charges another loss or consumes the ordinary tracker's tentative pose. The confirmed picture can reuse its measured corners. Three simulator comparisons failed at e14f75c9 and now match v5 frame for frame (one missing depth, three single failures, and a missing depth followed by four omitted pictures). Compare state, pose, keyframe, loss count, support limit and rejection reason. Recheck all above recordings after this change.

## Simulator

Release, 66 ms per picture. With the standing cube, all six omissions (200 after frames 40/48/56 and 60 after 180/188/196) returned on picture 4, within 264 ms. Worst 0.32° and 0.68 mm after return, none wrong. The cube scene needed repeated returns in the next few pictures. A lock does not guarantee uninterrupted tracking. Handheld after 100 losses also returned on picture 4 (0.00°, 0.068 mm).

One core, same six gaps, 72 calls including the model and confirmation checks. Initially two calls exceeded 25 ms (maximum 26.62 ms). Reuse forward flow patches, interpolate four pixels together in the same arithmetic order and bin candidate links spatially with the same tie order. Final median 10.67 ms, maximum 19.81 ms. Same return frames and worst errors. Median index insertion per run 0.406–0.737 ms, excluding JPEG encoding on sources that supply raw RGB. Timing depends on machine load.

## Continue Pass

**Changed by [picture-views](2027-01-01-picture-views.md):** the search now keeps its own views, tied to
the pass's frames and saved in `picture_views.bin`, and the texture pictures follow the version 5 rule
again. The paragraphs below about rebuilding from saved JPEGs, the 1.25° texture rule and the unchanged
project format describe the first build.

Live and replay rebuild the same index from saved JPEGs, calibration, poses and the nearest kept surface within 4° and 25 mm. Project the surface into the saved camera and exclude corners at depth jumps over 5 mm. Frame numbers can repeat across sessions. During location a printed query has to pass both checks. Fewer than two usable views or fewer than 20 query corners sends it through Feature's checked shape sweep. The ordinary Color guesses never locate a continued v6 session.

The previous texture selector skipped 5° plus a sharpness window. Dense v6 Color now retains RGB at 1.25° or 6 mm with a one-frame window so two pictures can support one match. This increases JPEG storage. Older sparse projects may stay locating even on a known side. Depth keyframe selection and the project format are unchanged.

Printed vase, 137 pictures in session one. Half and quarter turns placed picture 4, worst 0.53° / 1.40 mm and 0.36° / 0.93 mm. The unseen side waited until picture 43 (three steps past the start of the known arc), worst 0.19° / 0.40 mm. Save, reload and rebuild gave the same first placements and error bounds. Nothing stored during location. The plain vase stayed locating for 10 pictures with and without saved RGB. Four equal labels stayed locating for 16. The repeated labels yielded no proposal. The 4° neighbour limit required closer saved views on the printed scene.

On real captures repeat the sticker scoring above, including the single failure and the jar with long gaps. Check Continue Pass live and after reload for the 177° jar and the controller errors of 64–72° and 134–142°. Count wrong stored frames, refused known sides, delays and subsequent losses. Measure timing and project growth with full-resolution JPEGs.

## Joint fit after Continue Pass

Measured the pass volume from 36 stored vase views, passed it into a new 28-picture session and checked against simulator truth. Before the change 25 placed, 24 stored, zero joint fits, worst 0.553° and 1.102 mm. With v6 the same 25 placed, all 24 stored frames had joint support (at least eight color observations), worst 0.352° and 0.699 mm. The first placement only locks. After location the estimator uses its joint settings and sends matches to the solver inside the volume. Keep the crop and depth requirement. Fresh supported passes, object masks and older versions retain their previous scope. Check this on real cropped passes, especially with weak print.

## Limit: a print that repeats

With an exactly repeating print (four equal labels, say) whose other copies have not been scanned yet,
the search has seen one copy only and can place a continued or lost pass 90° or 180° off. No picture
method can tell such copies apart. Once a second copy is in the views, the search refuses (the four-label
test above scans more than half a turn first).
