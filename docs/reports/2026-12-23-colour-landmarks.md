# Colour features that do not move with the surface

Branch `agent/colour-landmarks`, on top of colour tracking stage 2
([2026-12-22-colour-geometry-s2](2026-12-22-colour-geometry-s2.md)) and `dev` of 2026-12-22. Part of the
option `joint`, which stays off by default; the default `fit_weight` stays 8. Checked by replaying five
recorded turntable passes and in the simulator. No scanner was used and nothing was looked at in the app.

An independent review followed the first version. This report describes the version after it (2026-12-24); "first version" means
the one before. What the review found and what became of it is in section 8.

## 1. In short

- **The fault.** A few percent of the colour features do not move with the surface point stored for them. They
  move as if they lay 2-5 mm deeper: highlights and outlines of round shiny parts stay with the axis of the
  part, print is seen through a clear foot. The fit then reads 1-2 % too much turn.
- **What is new.** Every colour landmark carries how unsure its depth is, and its own later sightings say how
  deep it really lies.
- **What it brings on the five recorded passes.** With a high colour weight (32), which shows colour's own error,
  the turn was 1.010-1.021 of the truth on four passes; now it is 1.001-1.006. At the normal weight the 90 % object error falls
  by 23 % on average, most on the controller (5.0 -> 1.6 mm and 4.2 -> 2.7 mm). No frame is lost at either weight.
- **The turn still depends on the colour weight**, less than before, but the error is not gone (table in section 3).
- **Without the rule a low colour weight does as well on these five passes.** The plain joint fit at weight 3 has the same mean
  90 % error (3.34 mm; the rule at weight 8: 3.29 mm). It is worse in the simulator, where 29 of 52 scenes then miss their limit
  against 9 with the rule. The five passes alone do not show that the rule is needed.
- **Where it does not work well.** Scenes with shiny stems still have frames fused more than 3 degrees off: the stems are only known after some
  25 frames, and at two of three places tried with one stem the turn comes out 3-4 % short. Handheld passes do not use the rule.
- **Three of the eight measures are not met** (1, 5 and 6; section 3), and the time per frame (8) could not be shown on a busy PC. The option should stay off.

## 2. What the code does now

**A depth uncertainty in the fit** (`scancraft-slam/src/landmark_depth.rs`, used in `point_to_plane.rs`). A wrong
depth moves a feature along one line in the picture. A match whose depth is unsure counts for less along that
line and fully across it, so it still holds the pose there. No match is dropped for it. The uncertainty is
0.3 mm on plain surface and 3 mm where nothing vouches for the depth: within 4 half-resolution pixels of a missing
depth or of a step over 2 mm, or within 5 mm of a landmark known to lie behind the surface.

This holds in the fit only. Whether a pose is accepted is judged by the whole distance of every match (`residual_px`: support, cost,
contradiction). In the first version the discount was in there too, and unsure landmarks could vouch for a wrong turn.

**A landmark's sightings decide** (`read_depths`, and `scancraft-color/src/landmarks.rs`). A feature that is found
again and goes into a new keyframe stays the same landmark. After every frame that the joint fit decided:

1. One earlier keyframe is chosen, the one that shares many landmarks with the frame and was seen from furthest away. **All
   landmarks are read against this one keyframe.** Every keyframe's pose has its own error, and landmarks read against
   different ones show those errors instead of their depths. The first version did that: it read each one against its own first sighting.
2. The surfaces of the two views are compared (`surface_between`): what do they alone say about the motion between them? The first
   version compared with the model instead, which has the same slow drift as the poses and so always agrees with them.
3. The motion is worked out from the surfaces and the landmarks, where each landmark may be *on the surface*,
   *1-10 mm behind it*, or *a wrong match*. How likely each is, and the pose, are improved in turns. This starts from three places:
   all landmarks on the surface; only those whose depth was sure; the half that seems nearest the camera. The most likely
   result wins.
4. Each landmark is then read against that pose with its own part taken out.
5. What it learned decides how it counts from the next frame on. Known (90 %) to lie behind the surface: it is
   moved back and counts as unsure by at least 1 mm. Known to lie on it: full weight. Not known: not moved, and
   if it is doubtful, 3 mm unsure.

A feature sits up to a pixel beside the corner it was first found on. That offset goes from keyframe to keyframe with the landmark; before, every
hand-over added it to the readings.

**How a group that is wrong together is told from the good ones.** What a camera sees at a surface point can lie *behind* the
measured surface (a reflection in a round part, print under clear plastic), but not in front of it. When two groups disagree, the
pose that puts one of them behind the surface is possible; the pose that puts the other in front of it is not. A unit test shows
this for 15 good and 30 wrong landmarks in one frame, with exact pictures but for half a pixel of noise. **It shows no more than that.** In the scenes with
stems wrong frames are fused (measure 6).

**Turntable only.** The rule goes with the turntable modes. With `all-scope` a handheld pass runs the joint fit without it (section 8, 1).

The rules in `joint.rs` that say which frame is trusted are the same lines as in stage 2, and since the review they again measure the same thing.
The extra token `given-depths` (`anchor,edge,joint,given-depths`) runs the joint fit without the new rule, for comparisons.

Also done: `origin/dev` is merged; the ignored test `replay_local_recording` takes the colour tracker's settings from
`SCANCRAFT_REPLAY_CG_TRACKER`; `tests/pose_hash.rs` prints a hash of all poses and of the cloud, to compare two builds.

## 3. The measures

Base = the branch after merging `dev`, before the new rule. All replays and scenes were run with both.

**Five recorded turntable passes** (true turn from stickers on the turntable). C2, C3: round printed jar with a clear
foot, slow and fast. C60: matt box. XC, XCs: game controller with shiny stems, fast and slow. Object error: how far
points on the object are from where they should be, median / 90 % value in mm.

| Pass | Turn, weight 32: base -> now | Turn, weight 8: base -> now | Object error, weight 8: base -> now | Lost, 8 / 32: base -> now |
| --- | --- | --- | --- | --- |
| C60 | 0.9985 -> 1.0002 | 0.9979 -> 0.9999 | 2.57 / 3.81 -> 2.80 / 4.16 | 0 / 0 -> 0 / 0 |
| C2 | 1.0211 -> 1.0026 | 1.0124 -> 0.9923 | 2.95 / 4.99 -> 3.06 / 4.70 | 0 / 0 -> 0 / 0 |
| C3 | 1.0168 -> 1.0008 | 1.0090 -> 0.9968 | 2.37 / 3.27 -> 2.51 / 3.33 | 0 / 0 -> 0 / 0 |
| XC | 1.0108 -> 1.0026 | 1.0079 -> 1.0000 | 2.83 / 5.02 -> 1.20 / 1.57 | 0 / 4 -> 0 / 0 |
| XCs | 1.0105 -> **1.0057** | 1.0106 -> 0.9987 | 2.96 / 4.24 -> 1.98 / 2.67 | 0 / 0 -> 0 / 0 |

**Read every turn number with a spread of about 0.3-0.5 %** (up to 0.75 % at weight 32), taken from the 60 degree pieces of a pass. One
number just inside or outside a limit of 0.5 % proves little, in either direction: neither C2, which was just outside in the first
version and is inside now, nor XCs, which is just outside now. No number of the rule was chosen by these five passes.

**The turn against the colour weight** (without the rule: measured by the reviewer; with it: this version):

| Pass | Without the rule, weight 3 / 8 / 16 / 32 | With it, weight 3 / 8 / 16 / 32 | From lowest to highest, without -> with |
| --- | --- | --- | --- |
| C60 | 0.9982 / 0.9979 / 0.9986 / 0.9985 | 0.9993 / 0.9999 / 1.0005 / 1.0002 | 0.07 -> 0.12 % |
| C2 | 0.9977 / 1.0124 / 1.0163 / 1.0211 | 0.9878 / 0.9923 / 0.9985 / 1.0026 | 2.34 -> 1.48 % |
| C3 | 0.9978 / 1.0090 / 1.0142 / 1.0168 | 0.9907 / 0.9968 / 0.9998 / 1.0008 | 1.90 -> 1.01 % |
| XC | 1.0003 / 1.0079 / 1.0115 / 1.0108 | 0.9986 / 1.0000 / 1.0024 / 1.0026 | 1.12 -> 0.40 % |
| XCs | 1.0037 / 1.0106 / 1.0122 / 1.0105 | 0.9982 / 0.9987 / 1.0009 / 1.0057 | 0.85 -> 0.75 % |

A colour part without its own error would give the same turn at every weight. What is left moves the turn by 0.4-1.5 % on four passes. So
the error of the colour part is **reduced, by 36-64 % on C2, C3 and XC and little on XCs, not gone**; on the matt box, which had none, it is slightly
larger. With the rule the mean 90 % error is 3.52 mm at weight 3, 3.29 at 8 and 3.52 at 16. At weight 16 XC loses 1 frame (9 without the rule).

**A low colour weight without the rule** (`given-depths`, `fit_weight` 3) is the simple alternative. On the five passes (measured by the
reviewer): turn 0.9982, 0.9977, 0.9978, 1.0003, 1.0037, no frame lost, 90 % error 3.94, 4.32, 3.29, 1.82, 3.34 mm, mean **3.34 mm**. The rule at weight 8: mean
**3.29 mm**. That is no difference. In the simulator there is one, all against the base at weight 8:

| Simulator | Over the limit of measure 5: rule, weight 8 | Over the limit: no rule, weight 3 | Mean 90 % error: base / rule / no rule at weight 3 |
| --- | --- | --- | --- |
| 16 scenes | 7 | 6 | 1.56 / 1.69 / 1.84 mm |
| 36 held-out passes | 2 | 23 | 3.44 / 3.35 / 3.84 mm |

| # | Measure | Limit | Base | First version | Now | Met |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | Turn at weight 32 | 0.995-1.005 on each pass | 0.999-1.021 | 0.9954-1.0061 | 1.0002-1.0057 | **no**: XCs 1.0057, the other four yes |
| 2 | Turn at weight 8 | C60, XC, XCs 0.995-1.005; C2, C3 not below 0.990 | 0.998-1.012 | 0.9939-1.0000 | 0.9999, 1.0000, 0.9987; 0.9923, 0.9968 | yes |
| 3 | Lost frames, both weights | none | 4 (XC, weight 32) | 0 | 0 | yes |
| 4 | Object error, 90 %, weight 8 | no pass more than 0.5 mm worse; mean 15 % better | mean 4.27 mm | 3.29 mm, C3 1.06 mm worse | mean 3.29 mm (23 % better); worst C60, 0.35 mm worse | yes |
| 5 | Existing scenes | no more lost frames, 90 % error at most 0.2 mm above | | 13 of 52 miss it | 7 of 16 scenes and 2 of 36 held-out passes miss it | **no** |
| 6 | New scenes, weight 32 | 1 % too far without the rule, 0.3 % off with it; no frame fused 5 mm or 3 degrees off | 1.046 (stem), 1.010 (foot) | 1.003 and 1.000; 3.89 and 1.37 degrees | 0.973 and 1.000; largest error 3.20 and 1.01 mm, 3.33 and 1.24 degrees | **no**: the stem, turn and angle; the foot yes |
| 7 | Options off, and `anchor,edge` | bit-identical | | identical | all nine scenes identical, both ways | yes |
| 8 | Time per frame, medians | at most 10 % more | see below | | C60: colour tracker +18 %, `slam.register` +18 %; XCs: +2 % and +4 %; `color.detect`, not touched by this change, +19 % and +4 % | **not shown**: over the limit on C60, but untouched code was slower by as much |

### Measure 5: the existing scenes

Base -> now, weight 8, errors in mm. Bold name: over the limit. "Fused wrong" is the harness's own count: keyframes more than 2.5 degrees
or 8 mm from the truth.

| Scene | Turn | Median | 90 % | Largest | Lost | Fused wrong |
| --- | --- | --- | --- | --- | --- | --- |
| **SC2** | 0.993 -> 0.989 | 0.19 -> 0.29 | 0.45 -> 0.71 | 0.63 -> 1.00 | 0 -> 0 | 0 -> 0 |
| **SC3** | 0.990 -> 0.989 | 1.03 -> 1.20 | 2.01 -> 2.31 | 2.26 -> 2.57 | 0 -> 0 | 64 -> 99 |
| SC60 | 0.983 -> 0.984 | 1.60 -> 1.66 | 2.44 -> 2.56 | 2.59 -> 2.71 | 0 -> 0 | 98 -> 93 |
| **SC60n** | 0.963 -> 0.962 | 1.44 -> 1.67 | 2.06 -> 2.52 | 2.30 -> 2.78 | 362 -> 374 | 54 -> 58 |
| **SHT** | 0.995 -> 0.988 | 0.18 -> 0.27 | 0.36 -> 0.59 | 0.60 -> 0.87 | 0 -> 0 | 0 -> 0 |
| **SC2W** | 0.993 -> 0.988 | 0.18 -> 0.38 | 0.49 -> 0.86 | 0.69 -> 1.11 | 0 -> 0 | 0 -> 0 |
| SCS | 0.662 -> 0.662 | 9.04 -> 9.04 | 10.71 -> 10.71 | 25.52 -> 25.52 | 0 -> 0 | 77 -> 77 |
| SXC | 1.000 -> 1.000 | 0.32 -> 0.32 | 0.41 -> 0.41 | 0.52 -> 0.52 | 0 -> 0 | 0 -> 0 |
| SLE | 0.995 -> 0.995 | 0.54 -> 0.52 | 1.14 -> 0.98 | 1.29 -> 1.13 | 0 -> 0 | 4 -> 0 |
| SLU | 0.996 -> 0.997 | 0.34 -> 0.42 | 0.76 -> 0.70 | 0.95 -> 0.77 | 0 -> 0 | 0 -> 0 |
| **SLS** | 0.995 -> 0.994 | 0.35 -> 0.28 | 0.50 -> 0.74 | 0.61 -> 0.77 | 0 -> 0 | 0 -> 0 |
| **SLO** | 0.995 -> 0.994 | 0.40 -> 0.45 | 0.93 -> 1.17 | 1.01 -> 1.22 | 0 -> 0 | 0 -> 0 |
| SLF | 0.993 -> 0.993 | 1.14 -> 1.12 | 1.77 -> 1.78 | 2.08 -> 2.09 | 0 -> 0 | 22 -> 22 |
| SLB | 0.000 -> 0.000 | 0.34 -> 0.39 | 0.42 -> 0.46 | 0.44 -> 0.71 | 52 -> 51 | 0 -> 0 |
| SLC | 1.000 -> 0.999 | 0.05 -> 0.05 | 0.24 -> 0.22 | 0.24 -> 0.22 | 50 -> 50 | 0 -> 0 |
| SHH | 0.998 -> 0.998 | 0.20 -> 0.20 | 0.31 -> 0.31 | 0.35 -> 0.35 | 0 -> 0 | 0 -> 0 |

Held-out passes:

| Scene | Turn | Median | 90 % | Largest | Lost | Fused wrong |
| --- | --- | --- | --- | --- | --- | --- |
| H_-6_210_0.3_11_30_0.3_2 | 0.978 -> 0.980 | 0.97 -> 1.00 | 2.14 -> 2.08 | 2.39 -> 2.33 | 0 -> 0 | 11 -> 10 |
| H_-9_220_0.3_10_55_0.2_0 | 0.986 -> 0.990 | 3.14 -> 2.31 | 5.13 -> 3.56 | 5.95 -> 4.12 | 0 -> 0 | 45 -> 41 |
| H_12_220_0.5_8_40_0.2_0 | 0.986 -> 0.987 | 3.15 -> 3.01 | 5.60 -> 5.23 | 6.27 -> 5.92 | 0 -> 0 | 43 -> 43 |
| H_3_230_0.25_9_40_0.3_0 | 0.991 -> 0.991 | 0.68 -> 0.65 | 0.86 -> 0.85 | 0.91 -> 0.93 | 0 -> 0 | 0 -> 0 |
| H_6_230_0.2_10_0_0.3_1 | 0.985 -> 0.986 | 1.99 -> 2.15 | 3.95 -> 3.78 | 4.32 -> 4.11 | 0 -> 0 | 29 -> 30 |
| H_8_300_0.5_8_40_0.3_0 | 0.975 -> 0.977 | 3.70 -> 3.61 | 6.41 -> 6.26 | 7.33 -> 7.08 | 0 -> 0 | 51 -> 51 |
| H_-10_250_0.45_10_30_0.4_1 | 0.971 -> 0.974 | 1.15 -> 1.76 | 2.16 -> 2.30 | 2.85 -> 2.50 | 38 -> 38 | 6 -> 12 |
| H_-7_280_0.35_9_70_0.4_1 | 0.981 -> 0.985 | 3.52 -> 2.89 | 6.31 -> 5.03 | 6.80 -> 5.45 | 0 -> 0 | 43 -> 42 |
| H_11_235_0.35_6_50_0.3_0 | 0.980 -> 0.980 | 4.11 -> 4.25 | 7.13 -> 6.98 | 8.32 -> 8.10 | 0 -> 0 | 50 -> 50 |
| H_6_200_0.25_12_15_0.2_2 | 0.984 -> 0.985 | 0.61 -> 0.67 | 1.41 -> 1.46 | 1.70 -> 1.78 | 0 -> 0 | 0 -> 0 |
| H_7_215_0.18_9_35_0.2_0 | 0.991 -> 0.990 | 1.27 -> 1.33 | 2.42 -> 2.55 | 2.71 -> 2.83 | 0 -> 0 | 24 -> 25 |
| H_8_330_0.4_8_40_0.2_0 | 0.977 -> 0.977 | 3.70 -> 3.92 | 5.76 -> 5.95 | 6.99 -> 7.21 | 0 -> 0 | 51 -> 51 |
| H_-12_220_0.3_9_40_0.4_1 | 0.981 -> 0.981 | 0.31 -> 0.31 | 0.89 -> 0.84 | 1.20 -> 1.19 | 48 -> 48 | 0 -> 0 |
| H_-7_260_0.2_9_-40_0.3_2 | 0.985 -> 0.986 | 3.06 -> 3.17 | 4.77 -> 4.94 | 5.90 -> 5.68 | 0 -> 0 | 22 -> 22 |
| H_10_300_0.35_12_50_0.4_0 | 1.005 -> 0.992 | 0.01 -> 0.01 | 0.14 -> 0.07 | 0.14 -> 0.07 | 57 -> 57 | 0 -> 0 |
| H_14_230_0.35_9_25_0.3_0 | 0.983 -> 0.985 | 3.21 -> 3.06 | 4.52 -> 4.26 | 5.32 -> 4.90 | 19 -> 19 | 27 -> 26 |
| H_6_240_0.18_10_20_0.3_0 | 0.986 -> 0.986 | 1.78 -> 1.86 | 3.24 -> 3.26 | 3.52 -> 3.53 | 0 -> 0 | 32 -> 34 |
| H_8_215_0.16_8_10_0.3_1 | 0.981 -> 0.981 | 0.46 -> 0.46 | 0.53 -> 0.53 | 0.60 -> 0.61 | 49 -> 49 | 0 -> 0 |
| H_-8_230_0.25_8_25_0.2_0 | 0.986 -> 0.989 | 1.72 -> 1.45 | 3.79 -> 3.05 | 4.19 -> 3.36 | 0 -> 0 | 35 -> 30 |
| H_10_240_0.5_8_35_0.3_2 | 0.982 -> 0.983 | 1.81 -> 1.78 | 3.37 -> 3.31 | 3.79 -> 3.62 | 0 -> 0 | 23 -> 22 |
| H_2_250_0.3_9_20_0.5_2 | 0.985 -> 0.978 | 0.48 -> 0.47 | 0.83 -> 0.94 | 3.19 -> 3.19 | 0 -> 0 | 0 -> 0 |
| H_5_230_0.22_10_50_0.4_1 | 0.983 -> 0.983 | 0.99 -> 0.91 | 2.53 -> 2.31 | 2.70 -> 2.57 | 0 -> 0 | 15 -> 14 |
| H_7_260_0.4_7_10_0.2_0 | 0.982 -> 0.982 | 3.05 -> 2.96 | 5.22 -> 5.02 | 5.80 -> 5.70 | 0 -> 0 | 44 -> 42 |
| H_9_250_0.35_8_60_0.3_1 | 0.986 -> 0.986 | 2.91 -> 2.85 | 4.88 -> 4.85 | 5.40 -> 5.41 | 0 -> 0 | 45 -> 47 |
| **H_-5_290_0.3_8_0_0.5_1** | 0.976 -> 0.974 | 3.79 -> 3.76 | 6.24 -> 6.54 | 6.56 -> 7.00 | 0 -> 0 | 49 -> 49 |
| H_1.5_240_0.25_9_60_0.3_0 | 0.990 -> 0.987 | 0.53 -> 0.40 | 0.80 -> 0.67 | 0.88 -> 0.77 | 0 -> 0 | 0 -> 0 |
| H_4_320_0.4_9_55_0.3_2 | 0.956 -> 0.962 | 1.59 -> 1.68 | 2.77 -> 2.69 | 3.31 -> 3.15 | 0 -> 0 | 19 -> 22 |
| H_6_350_0.6_7_-30_0.2_1 | 0.968 -> 0.969 | 8.56 -> 8.33 | 14.16 -> 13.51 | 15.83 -> 15.09 | 0 -> 0 | 56 -> 55 |
| **H_8_260_0.28_11_-40_0.3_2** | 0.964 -> 0.984 | 2.21 -> 3.42 | 3.36 -> 5.58 | 5.59 -> 6.21 | 34 -> 0 | 0 -> 16 |
| H_9_270_0.3_7_45_0.3_0 | 0.980 -> 0.981 | 3.68 -> 3.40 | 6.06 -> 5.71 | 6.71 -> 6.36 | 0 -> 0 | 50 -> 50 |
| H_-4_250_0.12_9_30_0.3_1 | 0.000 -> 0.000 | 0.00 -> 0.00 | 0.00 -> 0.00 | 0.00 -> 0.00 | 59 -> 59 | 0 -> 0 |
| H_-8_240_0.22_13_35_0.3_2 | 0.000 -> 0.000 | 0.46 -> 0.47 | 0.50 -> 0.48 | 0.58 -> 0.52 | 47 -> 47 | 0 -> 0 |
| H_12_240_0.25_10_20_0.3_0 | 0.985 -> 0.984 | 0.19 -> 0.19 | 0.49 -> 0.51 | 0.50 -> 0.52 | 50 -> 50 | 0 -> 0 |
| H_5_280_0.2_12_30_0.5_0 | 0.974 -> 0.974 | 2.90 -> 2.97 | 4.90 -> 4.98 | 5.47 -> 5.56 | 0 -> 0 | 48 -> 47 |
| H_7_225_0.15_10_45_0.2_0 | 0.995 -> 0.995 | 0.05 -> 0.05 | 0.30 -> 0.30 | 0.30 -> 0.30 | 54 -> 54 | 0 -> 0 |
| H_9_230_0.2_11_30_0.4_1 | 0.989 -> 0.988 | 0.17 -> 0.18 | 0.24 -> 0.26 | 0.48 -> 0.47 | 50 -> 50 | 0 -> 0 |

The misses are 0.23-0.46 mm at 90 %, SC60n also loses 12 frames more, and H_8_260 is 2.22 mm worse: it lost 34 frames before and none now, and its later
frames are 3-6 mm off. That is frames fused at a wrong pose which the base dropped. The base does the same there at weight 3. Over the 36 held-out passes the mean 90 % error goes from 3.44 to
3.35 mm and 471 frames are lost instead of 505; over the 16 scenes it goes from 1.56 to 1.69 mm and 475 instead of 464 are lost.

**Frames fused far from their place:** over the 16 scenes 319 -> 349 (first version 384), over the held-out passes 818 -> 831 (848), over the 48 random
passes of section 4 1607 -> 1528. These errors build up slowly over the turn, they are not jumps, but they go against the rule that nothing is
fused at a wrong pose. Most of them were there before.

**Why the scenes get worse.** Measured with the first version, not repeated: in the simulator the surface fit reads 1-2 % short and the colour matches alone read too far.
With the colour weight raised to 200, so that little of the surface is left, the scenes without any shiny part read:

| Scene | Without the rule | With it |
| --- | --- | --- |
| SC2 | 1.030, 90 % error 3.57 mm | 0.989, 1.40 mm |
| SC2W | 1.022, 2.72 mm | 0.991, 1.10 mm |
| SHT | 1.014, 2.62 mm | 0.993, 1.22 mm |

So the rule makes the colour part better there too, but at weight 8 the two errors no longer cancel. This is not all of it: with
the rule these scenes read 0.7-1.1 % short even at weight 200. Part of the loss is the rule's own: unsure matches near gaps count for less.

### Measure 6: the new scenes

`MockMotion::shiny_stems`: thin round posts on the vase whose highlights stay with the axis of the post, 5 mm behind the
surface the depth camera sees. `MockMotion::clear_foot_mm`: a clear shell round the foot of the vase; the depth camera sees
the shell, the colour camera the print behind it. "Wrong" below: fused more than 5 mm or 3 degrees off.

| Scene | Weight | Turn: base / first version / now | Largest error, mm | Largest angle | Wrong frames of those fused |
| --- | --- | --- | --- | --- | --- |
| Shiny stem | 32 | 1.046 / 1.003 / 0.973 | 9.25 / 4.60 / 3.20 | 8.22 / 3.89 / **3.33** | 67 / 58 / **8** of 116 |
| Shiny stem | 8 | 1.037 / 0.995 / 0.972 | 7.50 / 3.62 / 3.08 | 6.81 / 2.79 / **3.66** | 54 / 0 / **15** of 118 |
| Clear foot | 32 | 1.010 / 1.000 / 1.000 | 1.35 / 1.12 / 1.01 | 1.66 / 1.37 / 1.24 | 0 / 0 / 0 |
| Stem, stop and go | 32 | 1.035 / 1.025 / 1.007 | 5.18 / 4.33 / 3.37 | 4.09 / 3.63 / 2.85 | 18 / 40 / 0 of 69 |
| Stem, stop and go | 8 | 1.028 / 1.015 / 0.980 | 4.49 / 3.66 / 1.68 | 3.29 / 2.84 / 1.23 | 5 / 0 / 0 of 71 |
| Stem, turning back half way | 32 | 1.081 / 0.797 / 0.862 | 4.46 / 4.44 / 2.77 | 3.44 / 3.82 / 2.93 | 13 / 88 / 0 of 118 |
| Stem, turning back half way | 8 | 1.094 / 0.846 / 0.921 | 3.94 / 3.62 / 1.97 | 2.76 / 3.07 / 2.00 | 0 / 1 / 0 of 120 |

(Turning back, the turn ratio is of little use: the way there and the way back mostly cancel.)

**The scene with one stem still misses its limits, and its turn is worse than in the first version** (0.973, was 1.003). At weight 8 it now has 15 wrong frames where the first
version had none; at weight 32 it has 8 where the first had 58. The first version's good turn was partly luck: its angle was 3.9 degrees off in the middle of the
turn and came back later. This error is a wrong turn about the vertical, **not a tilt**, as this report said before.
Now the stem is known after about 25 frames; before that the poses turn about 1.2 degrees too far. From half way on the pose falls back by 0.02 degrees a
frame, at both weights; I did not find out why. Holding the moved landmarks less tightly (3 mm instead of 1 mm) changes it by less than 0.2 degrees.

**All the places tried**, turn and largest error without the rule / first version / now at weight 32, and the turn now at weight 8. Whether such a feature gives too much or too
little turn depends on where it stands. The two kept scenes were chosen for the first version so that the reading without the rule is more than 1 % too large and the
reading with it passes; the others were run afterwards.

| Scene | Vase off the axis, x, y in mm | Degrees a frame | Turn, weight 32 | Largest error, mm, weight 32 | Turn, weight 8 | Fused wrong, weight 32 (harness count) |
| --- | --- | --- | --- | --- | --- | --- |
| **1 stem (kept)** | 20, 0 | 0.75 | 1.046 / 1.003 / **0.973** | 9.25 / 4.60 / 3.20 | 0.972 | 18 |
| **clear foot, 6 mm (kept)** | 34.6, 20 | 0.5 | 1.010 / 1.000 / **1.000** | 1.35 / 1.12 / 1.01 | 0.994 | 0 |
| 1 stem | 34.6, 20 | 0.5 | 1.008 / 0.973 / **0.959** | 2.93 / 1.96 / 3.18 | 0.960 | 35 |
| 2 stems | 0, 40 | 0.5 | 1.057 / 1.017 / **0.994** | 11.39 / 9.88 / 5.99 | 1.026 | 38 |
| 1 stem | 40, 0 | 0.5 | 1.017 / 0.993 / **0.997** | 3.72 / 2.14 / 2.47 | 0.992 | 0 |
| 2 stems | 40, 0 | 0.5 | 1.012 / 1.010 / **0.998** | 4.13 / 3.94 / 3.29 | 0.991 | 25 |
| 3 stems | 40, 0 | 0.5 | 1.034 / 1.034 / **0.995** | 5.52 / 5.25 / 2.47 | 0.988 | 0 |
| 4 stems | 10, 0 | 0.5 | 1.034 / 1.012 / **0.999** | 6.95 / 3.42 / 2.24 | 0.988 | 0 |
| clear foot, 5 mm | 40, 0 | 0.5 | 1.009 / 1.002 / **1.005** | 1.61 / 1.16 / 1.23 | 0.998 | 0 |
| clear foot, 7 mm | 40, 0 | 0.5 | 1.008 / 1.000 / **1.004** | 1.44 / 0.90 / 1.05 | 0.995 | 0 |
| clear foot, 5 mm | 10, 0 | 0.5 | 1.009 / 1.005 / **1.004** | 1.67 / 1.30 / 1.43 | 0.998 | 0 |

**Two to four stems:** the first version brought part of the way or nothing (1.010-1.034); now these scenes read 0.994-0.999 at weight 32. But with two stems 38 and 25 frames are still
fused more than 2.5 degrees off, and in one of the two scenes the pose jumps by 5.5 mm between two frames. One stem at 34.6, 20 is read too short, by more than in the first version (0.959). Low contrast, which the reviewer tried
as well, was not run again. Where most features on the object are highlights, nothing in the matches of one frame tells which group is right.

### Measure 7: nothing else changes

Hash of every pose and of the fused cloud, on nine simulator passes (three Color turntable passes, one of them a small object
on a desk; Color with the object turned by hand; Color with even turn; Marker; Feature; handheld Feature; laser lines). With the options off and with `anchor,edge` the present code gives the same hashes as the merged base, all nine passes each. All passes make 17 or more keyframes except the small object: it stays at its first pose without the joint fit, as before.

`HASH_SPEC= cargo test --release -p scancraft-pipeline --test pose_hash -- --ignored --nocapture`

### Measure 8: time

The PC was busy with other work the whole time. Two passes were replayed five times with the base and with the present code, twice side by side and three times in turns. `color.detect`
is not touched by this change and shows how much of a difference is the PC's load. Middle value of the five pairs, and the range:

| Pass (weight 8) | Colour tracker | `slam.register` | For comparison, `color.detect` |
| --- | --- | --- | --- |
| C60 | +18 % (+5 to +26 %) | +18 % (+1 to +26 %) | +19 % (+13 to +35 %) |
| XCs | +2 % (-22 to +23 %) | +4 % (-39 to +31 %) | +4 % (-45 to +24 %) |

Colour tracker: median over the frames plus the new step (`color.landmarks`, with the comparison of the two surfaces), which takes 0.2-0.6 ms a frame of 10-28 ms. `slam.register`: mean over the frames, because the
replay does not write it per frame. As measured C60 is over the limit of 10 %. The untouched code was slower by as much in the same runs, so I take it for load, but that is not proven: measure 8 has to be
repeated on a quiet PC.

## 4. Random simulator passes

**Seeds 601-624** were meant to be run once, after the last change. They were, with the first version. The rule was changed after that, so this is a **second
run**, and no longer a clean test, though nothing was decided by them. Error in mm, weight 8, base -> now:

| Scene | Turn | Median | 90 % | Largest | Lost | Fused wrong |
| --- | --- | --- | --- | --- | --- | --- |
| H_-10_303_0.26_10_53_0.3_0 | 0.984 -> 0.988 | 0.30 -> 0.25 | 0.42 -> 0.36 | 0.54 -> 0.40 | 48 -> 48 | 0 -> 0 |
| H_-10_282_0.36_7_33_0.3_0 | 0.981 -> 0.982 | 3.69 -> 3.37 | 6.74 -> 6.05 | 7.36 -> 6.69 | 0 -> 0 | 47 -> 46 |
| H_-8_279_0.42_7_6_0.2_2 | 0.977 -> 0.983 | 2.27 -> 1.88 | 4.37 -> 3.47 | 4.69 -> 3.72 | 0 -> 0 | 22 -> 19 |
| H_-3_227_0.36_8_24_0.2_0 | 0.983 -> 0.987 | 0.90 -> 0.75 | 1.61 -> 1.31 | 1.82 -> 1.53 | 0 -> 0 | 4 -> 0 |
| H_2_232_0.47_8_-11_0.4_1 | 0.969 -> 0.974 | 1.68 -> 1.57 | 3.33 -> 3.11 | 3.60 -> 3.23 | 0 -> 0 | 17 -> 16 |
| H_4_290_0.37_7_39_0.3_1 | 0.975 -> 0.979 | 1.93 -> 2.14 | 3.45 -> 3.39 | 3.94 -> 3.79 | 0 -> 0 | 47 -> 49 |
| H_4_310_0.29_11_18_0.4_1 | 0.966 -> 0.966 | 3.07 -> 3.36 | 5.40 -> 5.57 | 5.93 -> 6.08 | 0 -> 0 | 49 -> 51 |
| H_-8_219_0.48_8_-22_0.4_1 | 0.976 -> 0.979 | 6.75 -> 5.72 | 11.97 -> 10.78 | 13.18 -> 11.90 | 0 -> 0 | 49 -> 49 |
| **H_9_321_0.34_7_42_0.3_1** | 0.989 -> 1.002 | 0.30 -> 0.27 | 0.81 -> 0.64 | 0.92 -> 0.82 | 50 -> 51 | 1 -> 0 |
| H_-4_270_0.48_11_-39_0.3_0 | 0.971 -> 0.974 | 4.94 -> 4.47 | 8.75 -> 7.78 | 9.88 -> 8.77 | 0 -> 0 | 45 -> 43 |
| H_10_255_0.52_9_10_0.4_2 | 0.976 -> 0.977 | 3.27 -> 2.88 | 5.73 -> 5.21 | 6.37 -> 5.81 | 0 -> 0 | 27 -> 25 |
| H_-8_231_0.52_10_34_0.2_0 | 0.981 -> 0.984 | 3.29 -> 2.71 | 5.62 -> 4.54 | 6.10 -> 5.11 | 0 -> 0 | 45 -> 43 |
| H_4_252_0.44_9_19_0.3_1 | 0.976 -> 0.980 | 2.29 -> 1.92 | 3.78 -> 3.08 | 4.17 -> 3.41 | 0 -> 0 | 40 -> 38 |
| **H_-5_326_0.38_9_47_0.4_1** | 0.962 -> 0.000 | 2.83 -> 0.63 | 5.71 -> 0.79 | 6.67 -> 0.91 | 0 -> 49 | 49 -> 0 |
| H_-7_295_0.4_9_-23_0.3_1 | 0.976 -> 0.976 | 6.85 -> 6.56 | 11.62 -> 11.21 | 12.89 -> 12.45 | 0 -> 0 | 52 -> 50 |
| H_-5_300_0.6_11_17_0.3_2 | 0.960 -> 0.969 | 2.02 -> 1.61 | 3.87 -> 2.95 | 4.38 -> 3.50 | 0 -> 0 | 23 -> 21 |
| H_8_249_0.58_9_6_0.3_1 | 0.979 -> 0.982 | 4.38 -> 3.68 | 7.54 -> 6.40 | 8.53 -> 7.18 | 0 -> 0 | 50 -> 47 |
| H_-5_309_0.44_11_33_0.4_0 | 0.962 -> 0.965 | 3.31 -> 2.91 | 5.84 -> 5.35 | 6.53 -> 6.23 | 0 -> 0 | 43 -> 45 |
| H_5_287_0.49_7_34_0.2_0 | 0.973 -> 0.975 | 2.82 -> 2.84 | 4.95 -> 4.70 | 5.33 -> 5.13 | 0 -> 0 | 48 -> 49 |
| H_-9_276_0.54_8_3_0.3_0 | 0.976 -> 0.980 | 5.19 -> 4.64 | 9.26 -> 7.90 | 10.20 -> 8.65 | 0 -> 0 | 49 -> 48 |
| **H_4_266_0.29_8_48_0.2_0** | 0.988 -> 0.987 | 1.48 -> 1.67 | 1.81 -> 2.12 | 1.97 -> 2.36 | 0 -> 0 | 36 -> 43 |
| H_-8_274_0.41_11_60_0.3_2 | 0.975 -> 0.981 | 2.56 -> 2.06 | 3.69 -> 3.24 | 4.44 -> 3.60 | 0 -> 0 | 21 -> 20 |
| **H_2_308_0.42_9_-39_0.4_1** | 0.977 -> 0.974 | 2.06 -> 2.52 | 3.79 -> 4.42 | 3.92 -> 4.75 | 0 -> 0 | 26 -> 29 |
| H_-2_241_0.32_11_-5_0.3_2 | 0.985 -> 0.983 | 0.66 -> 0.74 | 1.03 -> 1.08 | 3.37 -> 3.37 | 0 -> 0 | 1 -> 1 |

Mean over the 24: median 2.87 -> 2.55, 90 % value 5.05 -> 4.39, largest 5.70 -> 4.97 mm; frames lost 98 -> 148; fused wrong 791 -> 732. Four passes miss the limit of measure 5. H_-5_326 still loses 49 of its 60 frames, all of which
the base fused, 5.7 mm off at 90 %; the 11 it keeps are within 0.9 mm.

**Seeds 625-648** are new. They were made by the same script, written down before any run (2026-12-24, 16:27) and run once, after the rule was final:

| Scene | Turn | Median | 90 % | Largest | Lost | Fused wrong |
| --- | --- | --- | --- | --- | --- | --- |
| H_6_286_0.46_7_-8_0.3_1 | 0.974 -> 0.976 | 4.90 -> 4.46 | 8.27 -> 7.61 | 9.15 -> 8.37 | 0 -> 0 | 50 -> 49 |
| H_3_226_0.33_8_-26_0.3_0 | 0.981 -> 0.986 | 2.15 -> 1.55 | 3.39 -> 2.58 | 3.95 -> 2.98 | 0 -> 0 | 14 -> 4 |
| H_-7_272_0.55_11_-39_0.3_0 | 0.975 -> 0.978 | 6.98 -> 6.09 | 12.94 -> 11.61 | 14.05 -> 12.79 | 0 -> 0 | 49 -> 49 |
| H_7_318_0.32_11_-23_0.4_2 | 0.976 -> 0.977 | 4.41 -> 3.81 | 7.20 -> 6.50 | 7.81 -> 7.02 | 0 -> 0 | 29 -> 27 |
| H_-7_327_0.54_9_-39_0.2_1 | 0.977 -> 0.977 | 7.57 -> 7.20 | 14.39 -> 13.02 | 15.25 -> 14.50 | 0 -> 0 | 52 -> 51 |
| H_7_309_0.52_10_-5_0.3_0 | 0.973 -> 0.976 | 6.40 -> 5.72 | 9.88 -> 8.99 | 11.38 -> 10.05 | 0 -> 0 | 52 -> 52 |
| H_5_244_0.56_7_17_0.3_0 | 0.970 -> 0.974 | 3.59 -> 2.93 | 6.04 -> 5.09 | 6.67 -> 5.70 | 0 -> 0 | 47 -> 46 |
| H_4_256_0.59_11_4_0.4_0 | 0.972 -> 0.971 | 3.06 -> 2.76 | 5.26 -> 5.03 | 5.95 -> 5.73 | 0 -> 0 | 44 -> 41 |
| H_2_284_0.28_9_27_0.3_1 | 0.976 -> 0.974 | 0.74 -> 0.86 | 1.47 -> 1.54 | 1.81 -> 1.97 | 0 -> 0 | 16 -> 23 |
| H_10_253_0.43_7_-3_0.2_0 | 0.985 -> 0.985 | 4.36 -> 4.13 | 7.16 -> 7.13 | 8.20 -> 8.11 | 0 -> 0 | 47 -> 45 |
| H_-4_263_0.52_9_-37_0.3_0 | 0.976 -> 0.981 | 4.39 -> 3.91 | 7.67 -> 6.48 | 8.56 -> 7.05 | 0 -> 0 | 45 -> 44 |
| H_3_322_0.38_9_-28_0.3_0 | 0.979 -> 0.982 | 3.81 -> 3.44 | 5.18 -> 4.96 | 5.59 -> 5.58 | 0 -> 0 | 42 -> 43 |
| H_3_238_0.26_8_41_0.4_2 | 0.985 -> 0.987 | 0.66 -> 0.58 | 0.99 -> 0.92 | 1.05 -> 1.03 | 0 -> 0 | 0 -> 0 |
| H_3_280_0.44_7_19_0.4_0 | 0.974 -> 0.973 | 2.35 -> 2.38 | 3.68 -> 3.82 | 4.01 -> 4.12 | 0 -> 0 | 47 -> 46 |
| H_4_328_0.43_7_37_0.3_1 | 0.971 -> 0.974 | 3.18 -> 3.07 | 4.74 -> 4.52 | 5.16 -> 4.90 | 0 -> 0 | 56 -> 56 |
| H_5_278_0.26_7_-2_0.3_0 | 0.980 -> 0.980 | 2.50 -> 2.81 | 4.70 -> 4.83 | 5.31 -> 5.44 | 0 -> 0 | 42 -> 43 |
| H_-5_293_0.51_11_16_0.4_2 | 0.962 -> 0.968 | 1.99 -> 1.77 | 3.63 -> 3.07 | 4.25 -> 3.70 | 0 -> 0 | 22 -> 22 |
| H_-2_232_0.49_11_8_0.3_1 | 0.973 -> 0.979 | 0.82 -> 0.85 | 1.65 -> 1.54 | 3.74 -> 3.74 | 0 -> 0 | 3 -> 0 |
| H_-9_302_0.57_10_-30_0.3_0 | 0.972 -> 0.976 | 8.93 -> 8.16 | 16.75 -> 14.89 | 19.10 -> 16.70 | 0 -> 0 | 54 -> 53 |
| H_-9_232_0.27_8_44_0.2_1 | 0.990 -> 0.992 | 2.01 -> 1.72 | 3.49 -> 2.77 | 3.76 -> 3.03 | 0 -> 0 | 38 -> 36 |
| H_8_274_0.56_10_59_0.3_1 | 0.974 -> 0.978 | 1.51 -> 1.43 | 2.89 -> 2.60 | 3.70 -> 3.37 | 28 -> 28 | 17 -> 18 |
| H_7_265_0.56_11_17_0.3_2 | 0.975 -> 0.976 | 2.28 -> 1.96 | 3.87 -> 3.48 | 4.59 -> 4.11 | 0 -> 0 | 24 -> 23 |
| H_10_288_0.32_11_9_0.3_1 | 0.968 -> 0.968 | 0.23 -> 0.19 | 0.33 -> 0.27 | 0.33 -> 0.27 | 55 -> 55 | 0 -> 0 |
| H_-7_280_0.59_8_-26_0.3_2 | 0.975 -> 0.977 | 4.06 -> 3.70 | 6.87 -> 6.28 | 7.53 -> 7.20 | 0 -> 0 | 26 -> 25 |

Mean over the 24: median 3.45 -> 3.15, 90 % value 5.93 -> 5.40, largest 6.70 -> 6.14 mm; frames lost 83 -> 83; fused wrong 816 -> 796. **No pass misses the limit of measure 5**; the worst is 0.14 mm worse at 90 %.

**The recorded Feature passes F2, F3, F75, XF, XFs cannot be used.** Replayed with colour tracking, the tracker found no colour
match in any frame of any of the five, with the base and with the first version: their colour pictures are too dark. They say nothing about the rule. Not repeated.

## 5. Tests

`cargo test --release --no-fail-fast -p scancraft-slam -p scancraft-color -p scancraft-pipeline -p scancraft-driver -p scancraft -- --skip discovery`:
**1100 passed, 0 failed**, 80 ignored (2026-12-24). The two app tests that failed under load with the first version (`a_captured_marker_map_is_saved_reopened_and_two_global_marker_passes_land_in_its_frame`,
`locating_is_judged_on_the_settings_the_capture_runs_with`) passed.

**Ignored scene tests** (`cargo test --release -p scancraft-pipeline --test colour_geometry -- --ignored --nocapture cg_`). Run again after the review:
the 21 that use the joint fit or compare with it; 18 pass, 3 fail. The others, which run without the joint fit, were not repeated; `anchor,edge` and "off" give the same poses to the bit (measure 7).

| Test | Why | On the base |
| --- | --- | --- |
| `cg_landmarks_off_the_surface_post` | known limit, measure 6: turn 0.973, 3.3 degrees | 1.046, 8.2 degrees |
| `cg_sht_plan_error_bounds` | known limit since the first version: 1.36 degrees / 3.53 mm over the whole pass, limits 1.0 / 3.0. It was the last check of `cg_sht_s2_joint` and is a test of its own now, with the same limits; the other checks there pass | passes (0.98 / 2.64) |
| `cg_s2_plan_error_bounds` | known limit of stage 2 | fails too |

`cg_live_lost_pass_is_not_picked_up_wrong`, which failed with the first version (4.01 mm, limit 4.0), passes again (2.50 mm).

New: `cg_landmarks_off_the_surface_on_an_uneven_turntable` and `cg_landmarks_handheld_fuse_nothing_the_plain_fit_drops`; the numbers of the first version fail both.

**Rules taken out one at a time** (the unit tests of `scancraft-slam` and `scancraft-color` were run with each change, then the rule
was put back). The first part was done with the first version, the second after the review:

| Rule taken out | Test that fails |
| --- | --- |
| Unsure depth counts for less along its direction | `an_unsure_landmark_does_not_pull_along_its_depth` |
| Features near a gap or step are found | `a_missing_depth_or_a_step_is_near_within_reach_only` |
| A new landmark near a gap starts unsure | `a_landmark_is_believed_on_what_its_sightings_say`, `a_landmark_stays_the_same_from_keyframe_to_keyframe` |
| A new landmark beside a known deep one starts unsure | `a_landmark_stays_the_same_from_keyframe_to_keyframe` |
| A landmark stays the same over keyframes | `a_landmark_stays_the_same_from_keyframe_to_keyframe` |
| Known deep landmarks are moved back | `a_landmark_is_believed_on_what_its_sightings_say`, `a_landmark_stays_the_same_from_keyframe_to_keyframe` |
| Moved only when known to lie behind | `a_landmark_is_believed_on_what_its_sightings_say` |
| Many readings are not independent | `a_landmark_is_believed_on_what_its_sightings_say` |
| Read without its own part | `a_landmark_has_no_part_in_the_pose_it_is_read_against` |
| Behind the surface is possible, in front is not | `a_larger_wrong_group_does_not_make_the_good_landmarks_wrong` |
| Three starts, the most likely wins | `a_larger_wrong_group_does_not_make_the_good_landmarks_wrong` |
| What was learned goes into the next frame | `from_frame_to_frame_the_wrong_group_loses_its_say` |
| Noise measured across the depth direction | `noisy_matches_make_unsure_readings` |
| Noise measured on the camera's side | `noisy_matches_make_unsure_readings` |
| *After the review:* | |
| Acceptance by the whole residual | `unsure_landmarks_do_not_support_a_wrong_turn` |
| The uncertainty reaches the fit | `the_joint_fit_gets_the_landmarks_where_their_sightings_put_them` |
| The landmark is moved | `the_joint_fit_gets_the_landmarks_where_their_sightings_put_them` |
| The surface has a say, with the right sign (two checks) | `the_surface_of_two_views_shows_what_the_landmarks_agree_to_hide` |
| Matches that did not move are not read | `a_landmark_that_did_not_move_is_not_read` |
| A match too far off is not read | `a_far_match_is_not_read` |
| A wrong match is not the landmark | `a_wrong_match_is_not_the_landmark` |
| The offset beside the first corner is kept | `a_landmark_stays_the_same_from_keyframe_to_keyframe` |
| What a frame showed goes to its own keyframe only | `known_landmarks_do_not_pass_to_the_next_frame` |
| A reset forgets the landmarks | `the_joint_fit_gets_the_landmarks_where_their_sightings_put_them` |

Not covered by a default test: which keyframe the landmarks are read against. `landmark_depths_are_for_the_turntable` covers that handheld passes do without the rule.

## 6. Values tried on the five recorded passes

Three versions of the rule were replayed on them, each on all five passes at weight 8 and 32 (the last also at 3 and 16):

| | Moved back when | Neither on nor behind the surface | Noise of the matches | Read against |
| --- | --- | --- | --- | --- |
| Earliest | 50 % likely behind | 2 % spread over 9 mm | 0.35 px | first sighting, model |
| First version | 90 % likely behind | 1 % spread over 20 mm | measured in every frame, 0.35 px at least | first sighting, model |
| Now | the same | the same | the same | one keyframe and its surface |

The present version was chosen by the simulator scenes with a stem on an uneven turntable, before it was replayed on the five passes, and was not changed after. Tried in the
simulator only and dropped: without the noise measured on the camera's side (handheld 0 wrong frames at weight 8 but 39 at weight 32, and 43 and 92 wrong frames on the stop-and-go and turning-back scenes at
weight 32), without the carried offset (tried before the reading against one keyframe: better with one stem, worse handheld), and with the model's surface instead of the keyframe's (49 wrong frames on the stem scene).

The other numbers: 0.3 mm is the noise of the depth map; 3 mm and 1-10 mm are how far behind such features lie (a stem's
radius, the thickness of a clear part); 4 pixels and 2 mm come from the task and the investigation before it, which measured
them on these same objects; 0.35 px is what aligning a patch leaves on good matches (also measured on them). 5 % and 30 %
(how likely a landmark is off the surface before anything was seen), 5 mm for "the same part", 8 mm^2 for one surface point and the rest are estimates.

## 7. What stays open

- **Is the rule worth it?** On the five recorded passes a colour weight of 3 without it does as well. Only the simulator says otherwise. More recorded objects with a known turn would tell.
- **The surface fit reads round objects short** (1-3 % on its own). It is the larger error in most simulator
  scenes, and the reason to keep the option off. Fix this first, then judge measure 5 again.
- **One stem:** 8 to 15 frames fused more than 3 degrees off, from the slow fall-back in the second half, and a turn 3-4 % short at two of three places; cause not found.
- **Several shiny stems on one object:** the turn at weight 32 is now right within 0.6 % (at weight 8 between 0.988 and 1.026), but two scenes with two stems have 25 and 38 frames fused too far off. The reviewer's idea is to drop a frame when most of its landmarks are unsure or
  behind the surface and the surface does not hold the turn. Not built: on a round object that would drop most frames, and it needs its own measurement.
- **Handheld** with the joint fit (`all-scope`) goes wrong on the scene with two stems without the rule as well (40 of 61 fused frames).
- One random pass loses most of its frames (section 4), and H_8_260 fuses frames 3-6 mm off that the base drops. Not looked into.
- Only three objects, all on a turntable; the jar's foot being clear is the likely reason for its error, not a proven one. A scan of
  the jar with matt tape round the foot, and of the controller with tape round the stems, would show it.
- Not tried: the live scanner, the app.

## 8. The review of the first version, and what was done

| # | Finding | Checked | Result |
| --- | --- | --- | --- |
| 1 | Handheld with two stems, the rule fuses 18 wrong frames the base had lost | holds, reproduced to the bit | The weaker acceptance (2) was not the cause: with the full residual the count stays 58 of 79. The stems were known only after 80-120 frames, because of points 1 and 2 of section 2. With those fixed no wrong frame is fused where the base had lost it, but 40 of 71 fused frames are still wrong (base 40 of 61). The rule brings nothing there, so handheld passes do not use it |
| 2 | Unsure landmarks support poses 3-8 degrees wrong | holds | Discount only in the fit. The lines of `joint.rs` were unchanged, but what they measured was not |
| 3 | The turn still depends on the weight | holds | Weights 3 and 16 added, wording corrected |
| 4 | Without the rule, weight 3 does as well on the five passes | holds | Added, with the simulator at weight 3 |
| 5 | Worse at weight 32 on an uneven turntable | holds | Same cause as 1. Stop and go 40 -> 0, turning back 88 -> 0 wrong frames; both are tests now |
| 6 | No help where highlights dominate | holds | Claim limited to what the unit test shows. The turn with 2-4 stems is better now (0.994-0.999 at weight 32), wrong frames remain; the idea of dropping frames was not built |
| 7 | Two scene tests fail that passed before | holds | The first passes again (2.50 mm). The second is still over its limits (1.36 degrees / 3.53 mm, before 0.98 / 2.64): marked as a known limit, limits unchanged. The surface reads short there and colour no longer hides it |
| 8 | The way through the tracker had no default test | holds | Tests added, section 5 |
| 9 | Pass or fail of measure 1 is within the scatter | holds | Spread given |
| 10 | What an older frame showed could go to a new keyframe | holds | It is handed over directly now, not stored |
