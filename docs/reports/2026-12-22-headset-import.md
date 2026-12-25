# Headset scans as rough passes, with detail scans placed on them (2026-12-22)

A VR headset (Steam Frame) with a depth camera makes a quick rough scan of the whole thing; a real
scanner then scans only the small areas that need detail. This change brings the rough scan into
ScanCraft and the detail scans to their places on it. **Everything below was measured on simulated
recordings; no real depth camera recording has been imported yet.**

## What was added

- `crates/scancraft-headset`: reads `.sfscan` recordings (`SFSCAN01`: head pose, 16-bit depth and
  colour per frame) and fuses them at their recorded poses into a 4 mm surface with normals, mm, Z
  up. Points seen by fewer than 3 images are dropped.
- Import Scan takes `.sfscan` files, and marks these passes and the headset app's exported PLY
  (header `comment steamframe-scanner`) as rough (`PassMeta::rough`, pass field `rough_scan`).
- Detail Areas (Align stage; `app_detail.rs`, `ui_detail.rs`): paint an area of any shape with a
  drag, or click for a circle; tick it off; Align Here. An area is what its round spots cover
  together. Saved with the project (`processing.detail_areas`), moved with the rough scan.
- Areas painted in the headset come along with its scan, from the file below.
- `scancraft_align::place_detail`: places a dense patch on the rough surface near the mark.
  `align_robust` is made for passes of similar density and failed or was wrong on nearly all of the
  patches below. The patch is only moved and turned, never scaled.
- `scancraft_align::merge_over_rough`: rough points within 4 mm of a detail point that faces the
  same way are left out; the two are never averaged. A merge without rough passes is unchanged.

Both new entries in the project file are optional; projects without them open as before.

## Areas file of the headset app

`surface-1.areas.json` next to `surface-1.ply` (or `.sfscan`), in the coordinates of the exported
surface; the list's order is the areas' numbers. A file that cannot be read stops the import.

```json
{"format": "steamframe-areas", "version": 1, "units": "millimetres", "axes": "Z up",
 "areas": [{"name": "", "done": false,
            "spots": [{"centre": [30, 30, 40], "normal": [0, 0, 1], "radius_mm": 20}]}]}
```

## Measured (simulated table with a box and a ball, 120 frames of 640 x 480)

| | exact headset poses | poses off by about 3 mm, 0.25 deg |
| --- | --- | --- |
| Surface error, median / 95 % | 0.06 / 0.19 mm | 0.75 / 2.37 mm |
| Detail patch at the box's foot, mean offset | 0.31 mm | 2.34 mm |
| The same after Refine All | 0.03 mm | 2.71 mm |

A detail pass cannot be placed better than the rough scan is at that spot. Fusing took 0.7 s, a
placement about 1 s.

## Files written by the headset app

Three scans of the public Lounge room recording, written by the headset app under a simulated
headset with areas of 98 to 971 spots, import with their areas in the right place. The view used to
cut off everything beyond 5 m, so room scans stayed invisible; it now reaches 100 m.

## Limits

- Merge takes only the object of each pass by default. For a room, turn on the whole scene in the
  Align settings.
- Align Here searches in the ball round the whole area: for a large or long area, scan it as one
  piece, or paint several smaller ones. Only areas up to 70 mm radius were tried.
- An area needs shape: at the box's corner (three equal faces), on the ball and on the flat
  table several placements fit; the proposal then says so and steps through them.
- Two detail passes far apart keep the rough scan's error between them. Where the distance between
  them matters, they need overlap or markers.
- The merged model has a point every 0.5 mm at the details and every 2 to 4 mm elsewhere.
  Reconstruct has not been checked on such a mix; its cell size suits one of the two.
- The recording's colours are kept in the pass, not in the merged model.
