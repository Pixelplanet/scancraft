# Hybrid HD with Feature or Color tracking: rough clouds and dark holes (2026-12-26)

Branch `agent/hybrid-quality`, on `4ac87181`. Private recordings; only numbers are given here.

## 1. What was wrong

Four handheld passes of a painted plastic part (two with Color tracking, two with Feature tracking, High Detail,
0.3 mm voxel) looked rough and had holes on dark paint.

- **Rough.** One picture scatters by 0.21 to 0.25 mm and the pictures agree with each other to 0.10 mm, but the
  finished cloud was spread by 0.4 to 0.5 mm: the plain voxel merge keeps every observation that lies more than a
  voxel off the surface as a point of its own. No setting changes that.
- **Holes.** The infrared pictures of dark paint are heavily underexposed. The fringes there have less than 4 grey
  levels of modulation and were dropped, although the speckle match (which only starts the fringe search) had found
  the place.

## 2. What changed

**One layer** (`SurfaceFilter::one_layer`, pass flag `one_layer_fusion`). An observation joins the surfel nearest
across the surface, up to 2 mm along its normal, so that a surfel averages the whole scatter. A surfel with a
better observed one in its column (more than 5 times its weight) is hidden. The better one is looked for along the
surfel's own normal and along the normal of the best surfel nearby: a stray's own normal is unreliable, and with it
alone many strays stayed.

**Dots fill the holes** (`DotFill::WeakFringes`, capture setting `hybrid_dots`). Where the fringes are too weak, the
speckle match gives the depth, with four limits:

1. It never takes part in finding a pose while scanning, in the visibility check or in the registration model
   (`DepthSource::take_fill`, `Tracker::set_frame_fill`). The points are part of the pass's cloud, so alignment
   between passes does use them. See section 4.
2. Each such pixel takes the value of a plane fitted to its 9 x 9 neighbourhood, in which fringe pixels count 8
   times (`fit_dots`).
3. In the model it counts a tenth of a fringe observation in the average of position and normal and in dominance,
   but in full for the number of observations and so for confidence; it needs three times the observations to be
   shown and gives way sooner to better surface.
4. One stored frame in three keeps it.

A fill point is stored with a normal of half the length. The files keep their form; an older version reads it as an
ordinary point.

**Which passes.** New Hybrid HD passes with Feature or Color tracking, and Track Again on such a pass. Older passes
open, continue and replay with the rules they were captured with.

## 3. Results

Color pass 1, the same recording (scatter: residual to a quadric within 2 mm; holes: seen from above):

| | today | one layer | one layer + dots |
|---|---|---|---|
| Scatter on the part, median / 90 % (mm) | 0.484 / 0.598 | 0.159 / 0.315 | 0.161 / 0.315 |
| Scatter on a second, smooth object (mm) | 0.390 | 0.080 | 0.082 |
| Area covered on the part (mm2) | 11 250 | 10 778 | 11 749 |
| Holes inside its outline (mm2) | 300 | 495 | 89 |

Steps on the way, with dots: the same weight as fringes 0.421 mm; a tenth of the weight 0.401; the better surfel
looked for along the reliable normal 0.17; plane fit in the picture 0.161 (it takes the dots of a single picture
from 0.227 to 0.035 mm).

A synthetic groove 0.16 mm deep keeps its depth (0.153 to 0.168 mm) with a quarter of the noise around it
(`crates/scancraft-slam/tests/fine_relief_fusion.rs`).

## 4. Tried and dropped: dots in the tracked depth

It looked better at first (fewer lost frames on one pass) and was wrong. Dark, flat surroundings (a desk) then fill
the picture, and a frame can be laid on a flat plane anywhere: on one pass the part appeared twice when the scanner
came nearer than 200 mm, another had 769 lost frames instead of 133, two had pose jumps of 200 to 570 mm. If dots
are to help tracking one day, flat sliding surface has to be guarded against first.

## 5. Open

- Loose specks remain beside steep edges, where the dots see into the shadow of the part.
- Only measured on Hybrid HD with Feature and Color tracking. Full-field HD and VCSEL keep their fusion.
- Fusing costs more per frame than before (section 6). A slower computer may show the live cloud late; the poses
  do not wait for it.
- Two passes of the same part, put on each other, still differ by more than one pass scatters (median 0.4 to
  0.8 mm along the normal with a simple fit, so partly the fit itself): drift within the passes, not looked at here.

## 6. Checks

- All four passes replayed with the new rules: the live poses to 0.0001 mm and the same lost frames (55 of 1 267,
  133 of 2 012, 139 of 1 475, 63 of 1 073). Points saved per pass 0.88 to 1.02 million (1.75 to 1.89 million before).
- Live speed, the first 240 frames of two passes at camera cadence through the real scan worker (`recorded_worker_speed`,
  Ryzen AI 9 laptop, nothing else running), old rules -> new rules:

| | Color | Feature |
|---|---|---|
| Frames used of 240 | 240 -> 237 | 240 -> 238 |
| Median time per frame (ms) | 17.3 -> 24.2 | 9.3 -> 10.8 |
| Fusing one stored frame, in the background (ms) | 24.6 -> 65.5 | 13.8 -> 50.4 |
| Time between stored frames (ms) | 78 | 91 |

- A saved pass opens with the same surface and registration model bit for bit
  (`a_frames_fill_is_fused_and_stored_apart_and_a_rebuild_matches`); a pass from before the rules records `off` when it is
  continued (`a_new_hybrid_pass_records_its_one_layer_fusion_and_an_older_one_continues_as_it_was`).
