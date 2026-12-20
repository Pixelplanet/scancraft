# Full-field HD + Marker: "barely recording any points" (2026-12-11 afternoon)

Branch `agent/ff-points` on the integration head `ae6d200` (which holds this morning's
Full-field HD + Marker fix, `docs/reports/2026-12-11-ff-marker-quality.md`).

## 1. What the user saw

A handheld Full-field HD + Marker pass over USB with the new build: 59 s, 699 frames, 112 701
fused points, "barely recording any points"; the user suspected the room light ("too bright with
the lights on, too dim with them off") and found 13 fps low. Exposure 3000 us, gain 1, Accuracy
"High Detail" (0.3 mm points; the morning pass used Standard, 0.5 mm). The recording stays
private, outside the repository. Replaying it with `ae6d200` gives exactly the live result
(112 701 points, the same states), so all numbers below come from the app's own replay.

## 2. Causes

Two causes, one per lighting condition; the second was ours.

1. **Room light drowns the projected pattern** (scene, not a bug). The user switched the ceiling
   lamp off 41.5 s into the pass. Before: depth on 3.2 % of the image (median; 36 % of the
   frames under 2 %), IR image mean 29, 99th percentile 134 (88-182 over the frames), flickering
   at 0.71 Hz (a 100 Hz lamp seen at 6.3 frames/s). After: 12.7 % depth, IR mean 19, 99th
   percentile 36. The morning pass (another scene, dark): 7.1 %, 99th percentile 31. Not
   overexposure (under 0.2 % saturated in all three) and not too dark: the dark frames gave the
   best depth of both recordings. Coverage against IR brightness over the pass: r = -0.70.
2. **The visibility-conflict gate locked up** (our fix of this morning). Lamp-lit frames left
   strays in the coarse registration model that one or two frames saw (in the fine model they
   never reached the 3 observations, so they were never shown). Every frame after the lamp went
   off saw through them: conflict 0.23-0.31, above the 12 % limit, so all 113 of them were
   followed but not fused (still "Tracking" on screen, the point count frozen for 18 s). A
   refused frame carved nothing, so nothing ever removed the strays. Those frames held 62 % of
   the recording's raw depth and were placed correctly (median -0.02 mm on the earlier surface).

Smaller costs (replay ablations, coverage of the surface the old fusion saw): the observation
minimum of 3 (27 points of coverage, but part of what it removes is strays), High Detail
0.3 mm (11), depth timing (6), speed gates (about 0).

13 fps is the normal Full-field HD USB packet rate (11.8/s now, 12.5/s in the morning; pose and
depth at 6.3 Hz, half the packets repeat the IR pair). 46 of 745 recorded frames were not
processed, 44 of them in the first 4 s after the start; average 5.8 Hz instead of 6.3.

## 3. Changes

- **A refused frame carves unconfirmed strays** (`scancraft_slam::Tracker::carve_unconfirmed`,
  `DenseMarkerFusion::confirmed_views`, default 3). The registration model (`VoxelMap`) now
  counts per surfel how many frames (views) added to it (`begin_view`, `views`,
  `set_min_views` for seed surfels of an earlier pass, which count as confirmed). A dense-marker
  frame refused for its visibility conflict still fuses nothing, but carves the registration
  surfels it sees through that fewer than 3 frames saw, with the usual carve rule (as many
  misses as observations). Surface three or more frames saw is never touched by a refused
  frame, so a misplaced pose still cannot erase the model. Only passes with the dense marker
  rules (Full-field HD + Marker / Global Marker) take this path.
  - Not adopted: counting only confirmed surfels in the conflict itself. It fused 228 456
    points on the new recording (the gate off gives the same), but on the morning recording it
    let in frames the old gate had refused, one of them 1.6 mm off the laser surface (median
    0.322 -> 0.327 mm).
- **Fusion speed limit 120 mm/s** (was 200; `DepthTiming::pop4_usb`, USB only; the Slow pill
  stays at 80 mm/s). It costs 0.1 point of laser completeness on the morning recording and
  takes the median distance to the laser surface from 0.325 (with the carve change alone) to
  0.307 mm; on the new recording it costs 2.4 points of coverage. Swept: 150 mm/s gave 0.320 mm
  and 69.5 %.
- **Room-light hint** (`scancraft_pipeline::room_light::RoomLight`, `DepthSource::room_light`,
  `TrackingStatus::room_light`): Full-field HD (on-device depth) watches the last second of
  device time (at least 4 frames); when the median IR 99th percentile is >= 64 and the median
  depth coverage < 8 %, the viewport pill says "Too much room light · little depth · dim the
  lights or shade the part" and the status bar "Tracking (too much room light)". The speed
  messages win over it (see the integration review fixes below). On the recordings (frames
  decoded offline, same rule, with every packet or only the new IR pairs): on for 95 % of the
  lamp-lit frames; off 0.3 s after the lamp went off (2 % of the dark frames, all in that
  0.3 s); never on the morning pass. The first version counted 12 frames, which is 1 s when
  repeat packets reach the depth source (Feature) and 2 s when they do not (Marker); a 2 s
  window kept the hint 0.8 s after the lamp went off. The hint names the
  light, not the exposure: exposure had no measurable effect on Full-field depth
  (2026-11-02), and no recording at another exposure exists.
- Unchanged: `min_observations` 3 (2 gives 79.5 % coverage on the new recording but the morning
  median rises to 0.369 mm and the points more than 3 mm off where the laser covers from 0.6 to
  1.1 %), the merge along the normal, the Slow limit, the depth timing.

- **Integration review fixes** (branch `agent/integ-1211`): a refused frame carves only when
  carving is on (`NoiseConfig::carve`), like a fused one; above the fusion limit the status says
  so (`TrackingStatus::too_fast_to_fuse`: pill "Slow down · too fast to add points", status bar
  "Tracking (too fast to add points)"), and both speed messages take precedence over the
  room-light hint, which shows once the speed is fine.
- **Second integration review:** a track-only registration carves nothing (it carved before:
  in a pass with depth timing every refused frame carved twice, once at its IR instant and once
  where it was placed, and frames too fast to fuse or kept out by the live AI mask carved too;
  test `a_refused_track_only_frame_carves_nothing`). The room-light hint stays off while the
  camera is brighter than the measured 3000 us x gain 1 (+25 %): a raised exposure or gain, or
  the Dark / Face preset, brightens the IR image by itself (`ui_viewport::room_light_hint`).

## 4. Numbers

Morning recording against its laser scan (the morning report's rules: fixed Full-field to laser
transform; "under": points whose nearest laser point lies within 1 mm across the laser normal;
completeness: laser points with a Full-field point within 1 mm). New recording: coverage of the
2 mm cells the old fusion (24b9dd6 rules) filled with at least 10 points, and cells outside them
(a rough stray count).

| Replay | Morning points | Median within 10 mm | Within 0.5 mm | Under: median / p90 | Under > 3 mm | Laser completeness | New points | New coverage | New cells outside |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 24b9dd6 (before this morning's fix) (b) | 1 087 300 | 0.915 | 30.9 % | 0.755 / 2.13 | 3.76 % | 85.3 % | 921 540 | 100 % | 14 427 |
| ae6d200 (this morning's fix) | 321 220 | 0.322 | 63.0 % | 0.236 / 0.857 | 0.62 % | 85.1 % | 112 701 | 46.8 % | 1 080 |
| + refused frames carve (200 mm/s) | 321 851 | 0.325 | 62.7 % | 0.238 / 0.881 | 0.63 % | 85.1 % | 225 576 | 71.4 % | 1 661 |
| **+ fusion limit 120 mm/s (this branch)** | **307 108** | **0.307** | **64.6 %** | **0.224 / 0.782** | **0.59 %** | **85.0 %** | **216 723** | **69.0 %** | **1 429** |
| (this branch, min_observations 2) | 384 168 (a) | 0.369 (a) | 58.5 % (a) | 0.258 / 1.074 (a) | 1.10 % (a) | 86.4 % (a) | 268 995 | 79.5 % | 3 816 |

(a) morning columns measured with the carve change at 200 mm/s. (b) morning columns from the morning
report (same rules).

On the new recording the 113 frames after the lamp went off now add surface (70 keyframes fused
there, none refused; before: 0 fused, all 113 refused). The rest of the gap to the old fusion is
the lamp-lit frames' thin depth and the observation minimum. One morning frame without a marker
pose is now `lost` (it aligns by ICP against a slightly different model); before it was
`tracking`.

## 5. What to do at the scanner

- Scan Full-field HD with the room light off or dimmed, or shade the part from lamps; daylight
  and lamps both add IR. The new pill says when the light is too strong.
- Exposure / gain are not the fix for room light (no measured effect on Full-field depth). A
  static test with the lamp on at 500 / 1000 / 2000 / 3000 us would settle whether a short
  exposure helps.
- Keep the speed under the Slow pill (80 mm/s); above 120 mm/s frames are followed but not
  fused.
- Standard accuracy (0.5 mm) shows the surface sooner than High Detail (0.3 mm): fewer points
  per frame need 3 observations each.

## 6. Tests

- `scancraft-slam`: `a_refused_frame_carves_what_one_frame_saw_so_the_conflict_gate_does_not_lock_up`
  (fails without the change), `surface_several_frames_saw_is_not_carved_by_refused_frames`,
  `voxel_map::views_count_frames_not_points_and_only_unconfirmed_surfels_are_carved_below_views`;
  63 passed.
- `scancraft-pipeline`: `room_light` (3 tests, including the measured medians), the speed-limit
  test extended to 150 mm/s; 25 + 12 passed.
- `scancraft` (bins): `full_field_under_room_light_asks_to_dim_the_lights`; 596 passed,
  26 ignored.
- Replays and metrics scripts stay with the private recordings.

## 7. Open

- The start-up loss: 44 frames not processed in the first 4 s (this morning 0.3-1.0 s).
- A refused frame (conflict gate) still shows "Tracking" with no message. The lock-up is not
  gone for good: a stray that 3 frames saw (`confirmed_views`, e.g. the scanner held still for
  about 0.5 s with a repeating room-light stray in one 2.5 mm voxel) counts as confirmed, no
  refused frame carves it, and every later frame that sees through it is refused for the rest of
  the pass. By the rule, not a code error; a pill for long refusal runs (or a decay of the view
  count of surfels that later frames keep seeing through) would close it.
- Rebuilds (discard, reload) do not repeat the carving of refused frames (they are not stored):
  the registration model after a rebuild can hold the strays again. The fused output is the same;
  only later conflict decisions of a continued pass can differ.
- A static exposure test with the lamp on (see section 5); a handheld rescan in the dark with
  this build to confirm on screen.
- Speed limit and room-light thresholds come from two recordings of one scanner; Wi-Fi gets the
  room-light hint but no speed gates (no depth timing measured there).
