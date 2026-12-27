# Cross Lines without stickers on a real scene (2026-12-27)

The user scanned their desk by hand with Cross Lines + Color (build c5a550b2, over USB, distance range 200-350 mm):
957 pictures over 71 s, no stickers anywhere. The recording is private and stays on their PC; the numbers here come
from replaying it. The live pass placed 306 of 628 pictures and kept 10 809 points.

## What went wrong

1. **The dot model started on unlit pictures.** The first 15 pictures come before the dot projector is on. The matcher
   made 4 200-5 700 points of noise from them, over the start gate (`MIN_DOT_POINTS_TO_START`, 1 500; the first USB
   sessions had 0-330). The model was that noise, and all 938 lit pictures were lost. Which pictures the live worker
   sees first is chance: this live pass began at picture 17 and escaped it.
2. **Tracking saw only the scan's distance range.** The scanner was 300-480 mm from the desk most of the time, so the
   range of 200-350 mm held 0.3 % of the picture at the start and 5-30 % later, while the dots measured 35-60 %.

## The change

`PipelineOptions::wide_dots`, on for every new Cross Lines + Color / Feature capture and recorded with the session
(`wide_dots` in capture.json); a pass without the entry replays as it ran.

- Handheld: the dots are matched over their whole range (200-600 mm). Near and Far then change nothing, and the app
  shows the laser lines' fixed range (150-450 mm) instead. With a turntable the range stays: what is behind the object does not turn with it.
- A dot model is given up for a new one when a lost picture has at least three times the dot points of any picture
  placed so far, as long as the pass has no points of its own yet.

## Result (every recorded picture, range 200-350 mm)

| | placed | first long loss | laser points placed | same surface seen twice, offset (median) |
|---|---|---|---|---|
| Color, before | 15 of 957 (all unlit) | from the first lit picture | 0 | - |
| Color, now | 428 of 957 | 28.4 s | 361 000 | 1.58 mm |
| Feature (dots' shape alone), now | 521 of 957 | 41.8 s | 456 000 | 0.56 mm |

Times count from the first picture, 5 s before the lit ones. The offset compares laser points at least 60 pictures
apart along the local normal; there is no ground truth for this scene.

- **Feature held 504 pictures in a row** (22 to 525), about a metre of desk. The loss came at a transparent plastic bag that
  fills the view; the tracker's conflict check rejects the changing depth behind it. Afterwards the scanner passed only over
  parts of the desk it had not seen, so there was nothing to find again.
- **Color did worse than shape alone.** The colour pictures are dark and noisy in places,
  and the pass was lost there while shape alone went on.

## Open

- Matching the whole range costs time: about 110 ms a picture for the dot depth and tracking on the user's laptop with other work running, against 64 ms in the live
  pass (the dots alone up to 500 mm: 99 ms, with the same pictures placed). Not measured live.
- Color should fall back to shape where the colour pictures are too dark (part of open-issues 4.20).
- Not tried live with this change.
