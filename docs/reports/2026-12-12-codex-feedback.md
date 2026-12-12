# Feedback from the six-pass scan, 2026-12-12

Baseline c641585. All recording measurements use a private copy and the logged frames.
Frame numbers refer to the live CSV unless stated otherwise. Replay matches by device
timestamp because the raw recording includes skipped frames. Counts in the tracking
log are running voxels, distinct from the final exported surface after filtering.

## 1. Cross Lines stopped adding points

Pass 4 replay matched all 1,123 states and poses (maximum translation and rotation
differences both zero to three decimal places). Frame 500 was the last with new
points. The model stayed at 11,043 through frame 1127 while the pose translation
at frames 566 and 1127 changed from z = 56.66 to 160.29 mm. Of the 627 remaining
frames, 607 still reported tracking with zero inliers.

Temporary counters either side of TurntableFilter showed 1,094 crops. The final
494 were all empty despite means of 1,837 and 1,859 input points in the last
200- and 94-frame blocks. The fitted normal (0.269, -0.928, 0.258) even fell
below the configured 0.3 up preference. The plane search can return a nonpreferred
face. The resulting cylinder had radius 58.9 and height 29.3 mm. All 19 saved
object markers were below that plane. Fixed marker poses still update on empty
frames. The laser path already stores eligible frames between keyframes.

Marker-led laser fusion now cuts after the marker fit. A consensus plane from
at least four stationary stickers can replace a contradictory face for fusion
without feeding it back into marker classification. Keep explicit dimensions.
The regression places the part beyond a falsely fitted vertical face and checks
that table points remain excluded.

After correction, pass 4 finished at 116,049 points with one lost frame. The last
row added 43 voxels (115,978 running total). Against live, median pose change was
0 mm, maximum 4.290 mm / 0.981 degrees, with 15 changed states. A table plane is
a lower bound. Check for inclusion of the rotating support on the actual part.
