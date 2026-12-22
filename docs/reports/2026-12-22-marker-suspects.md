# Marker line pieces: a suspect mode that keeps and flags what the rules distrust (2026-12-22)

Branch: `agent/j-20261222-122824-abc3` (base `da421f5`; first build `beb811c`, a first round of
review fixes `54c6161`, replaced by `f973a00`; a second review led to this version, §3). Related: [open-issues](../open-issues.md) §3.6;
the reject rules are in [2026-12-16-marker-line-pieces.md](2026-12-16-marker-line-pieces.md).

**State:** built and reviewed twice; checked in simulation and on one published recording (§5), not on the
owner's. **The default for new passes stays off** until the modes are compared on those (§6).

## 1. Problem

The rules of 2026-12-16 reject what they distrust. On the owner's recordings that fixed one pass
(frames more than 2 mm off: 115 -> 10) and made another worse (7 -> 32, up to 17 mm): there the
rules also drop thousands of detections of **real** stickers crossed by a laser line. Thresholds
do not separate the two. The third mode, **suspect**, rejects nothing and flags what the rules
distrust; the tracker then decides what a flagged dot may do.

The aims, in this order: no frame placed wrongly; no more lost frames than with the rules off; no
false marker in the map for good.

## 2. What the code does

**Detector** (`scancraft-markers/src/detect.rs`): `detect_markers` returns the list of the rules
off, bit for bit, with a `suspect` flag per dot. A triangulated marker is suspect when either of
its two detections is (`stereo.rs`).

**Map** (`tracker.rs`): holds markers founded by **trusted** sightings only.

- First map: the trusted markers of the first frame with at least four. After 12 frames without
  one, three are enough. With fewer the pass does not start: a pose that rests on suspect dots alone
  may rest on line pieces.
- A new marker joins on five trusted sightings, exactly as in reject mode. Suspect sightings do not
  count, do not move it, do not keep its candidate alive and do not use up its sighting of a frame.
- Suspect sightings of a map marker carry the pose, but neither move the marker nor count for it.

**Pose.** Dots are matched to the map as with the rules off, suspect or not. Three rules are added:

- **Helpers.** A suspect dot that is not in the map is remembered in a list of its own (never in
  the map, dropped when unseen for 10 frames). When the map markers in view do not fix the pose,
  helpers may complete it (`assisted_fit`), but only if the map markers check it: three map
  markers in good standing fix the pose, or two confirm at least three others. A helper counts once
  it kept its place in the world while the scanner moved; before that only as the fourth marker
  beside three, or where two map markers that are seen trusted in this very frame agree with exactly
  one group of at least three helpers (`checked_fit`; line pieces contradict the two as soon as the
  scanner moves). Helpers never support a relocation.
- **Away from the last pose** at least three trusted dots must be among those that carry the pose:
  for a relocation, for a pose more than 8 frames after the last one, for one that is near only
  because frames without a pose widened the gates, and for the first pose on a stored map
  (`RELOC_MIN_TRUSTED`). Otherwise the pose is only a prior and does not count as tracked.
- **Standing.** A line piece can be trusted by chance and get into the map (in reject mode too). A
  map marker is in good standing while it was seen trusted at least as often as suspect, or while it
  kept its place over 40 mm of motion and was suspect at most four times per trusted sighting. A
  marker beyond that share (a sticker crossed for a while, or a piece) carries a pose beside two better
  ones; or beside one, or with three such markers that kept their place over 40 mm, when at least
  five markers fit it within 0.3 mm RMS.

**Everything that reads the map** (saved maps, map capture, relocation, the turntable split) sees
trusted-founded markers only. In detail: `refine_map` leaves suspect observations out; the
turntable's scene map, its region check, "scanner moved" and motion labels ignore suspect dots, which
are only recognised as table markers; the switch from Handheld to Turntable ignores them.

**Settings.** `marker_line_pieces` (pass field), `capture.json` (`mode`, `requested`) and
`SCANCRAFT_MARKER_LINE_PIECES` = `keep` (off) / `on` (reject) / `suspect`. The constant for new passes
is `NEW_PASS_LINE_PIECES_MODE` in `crates/scancraft-pipeline/src/lib.rs`.

## 3. Review: each finding and its result

### First review

The review looked at `beb811c`. `54c6161` answered H1 and M1-M5 with *provisional map entries*:
suspects entered the map and could be confirmed or removed later. "Now" is `f973a00`; where the
second review changed a result, it is said below. All
numbers are measured here on hand-built detections with 0.06 mm noise unless it says rendered;
"wrong" is more than 2 mm at a point 300 mm in front of the scanner.

| Finding | beb811c | 54c6161 | Now |
| --- | --- | --- | --- |
| **H1** first map cut to 4, one or two hidden (frames fixed of 400, four variants; off 400) | 320 / 20 / 20 / 20 | 400 each | 400 each, but not when they are hidden earlier (second review, 2). Rendered with crossings in frame 0 and two stickers hidden: 28 of 28 (off 28) |
| **M1** 3 trusted + 5 pieces in frame 0 (400 frames; off 18 fixed, 4 of them wrong) | 27 fixed, 11 wrong | 390, 0 wrong | **fixed**: 380, 0 wrong, map = the 8 stickers |
| **M2** pieces in the turntable's scene map | 5 pieces in it | 0, but suspects still voted on the turntable region | **fixed**: 0; the held scanner's motion is the same with and without pieces; no vote on the region |
| **M3** suspect sightings move or remove map markers | 1.27 mm off (3 trusted, 60 suspect at 1.5 mm); removed (9 trusted, 11 suspect at 1.2 mm) | fixed in the refinement, which also deleted the observations | **fixed**: at most 0.44 mm (first case) and 0.10 mm (second), nothing removed. The rest comes from the frames' poses, which the suspects still carry |
| **M4** false dot trusted 1 frame in 12 / 20 | joins (at frames 61 / 101 in the review) | 1 in 12 no; 1 in 20 and 1 in 4 with a still scanner yes | **fixed**: none joins, as in reject mode. 1 in 8 joins in every mode |
| **M5** few stickers in view, moving scanner | lost 478 / 230 of 2400 (75 % suspect, 6 / 9 in view) | lost 115 / 46, but see §4 | **partly**: see §4 |
| **L1** a piece uses up a new sticker's sighting | joins at frame 7-9 instead of 6 | fixed | **fixed**: 6 |
| **L2** turntable first map counts suspects | takes 3 of the 6 trusted and the suspect | fixed | **fixed**: takes all 6 |
| **L3** unmatched suspects weaken a relocation | delayed | delayed | **fixed**: relocates in the first frame with or without 8 pieces |
| **L4** mode values across versions | two different silent fallbacks | same | **fixed**: one reader (`LinePiecesMode::from_file`), unknown = off with a warning; `enabled: true` and the project value `true` mean reject only, so older versions take a suspect pass as off |
| **L5** surviving mutations, missing tests | - | - | **fixed**: §5 |
| **L6** `marker_map_replay` without turntable split, `--mode` against the variable | - | same | **fixed**: split from the scan settings; `--mode` with the variable set is refused |

`54c6161` had two faults the review could not know:

- **It placed frames wrongly.** Line pieces as provisional map entries were followed when trusted
  stickers left the view: up to 510 of 1440 frames wrong in one setting where `beb811c` had none.
- **"Off" was no longer off.** A first map taken one frame late was put at the wrong frame's pose
  (4 mm off at 4 mm per frame).

### Second review

It looked at `f973a00`. All five findings held. Numbers measured here, layouts and flags varied per run.

| Finding | f973a00 | Now |
| --- | --- | --- |
| **1** a relocation on suspect dots alone (two rows, 8 mm jitter, about 12 in view, 75 % suspect, 5 mm/frame) | 9 of 24 runs jump, up to 1290 mm | **fixed**: 0 of 24; frames fixed 2051 -> 1734 of 5760 (part of the 2051 was wrong) |
| **2** two first-map stickers left before the scanner moved 1 mm (4 in the map, 2 hidden; 40 runs of 100 frames) | 40 of 4000 frames; after 30 still frames 1200 | **fixed**: 4000 of 4000; with five line pieces beside them 3952-3964 |
| **3** real map markers suspect for a while (6-12 in view, one trusted per frame) | seen trusted in one frame before: 3585 of 5490 | **fixed**: 5490. With **none** trusted: 540 after one trusted frame (as before), 5654 of 6300 after ten (before 4590) |
| **4** one sticker layout, independent flags | - | **fixed**: tests and tables vary both (§4) |
| **5** helpers kept when the turntable split fits the pose again | by reading | **fixed**: they are dropped. No test: no scene was found that reaches it |

Found while fixing them:

- **Line pieces in the first map after a loss.** They say that the scanner is still where it was
  last seen, so the pose was no relocation and nothing checked it. That was most of the jumps left with
  pieces in the scene: 30 of 800 runs before, 5 now (one in ten sightings of pieces trusted).
- **The first version of these fixes let pieces in**: 12 of 9600 frames wrong where `f973a00` had none
  (two pieces of the first map picked the others as helpers), and 19 of 4000 where it had 3. Hence "seen
  trusted in this very frame" and "at least five markers" in §2.

## 4. Where the aims conflict: many suspect stickers, few in view

A strip of real stickers, each sighting suspect at random, 10 runs, 2400 frames. Fixed frames:

| Suspect share, in view, speed | off | reject | beb811c | 54c6161 | f973a00 | now |
| --- | --- | --- | --- | --- | --- | --- |
| 50 %, 6, 3 mm/frame | 2400 | 8 | 2400 | 2381 | 2360 | 2360 |
| 75 %, 6, 3 mm/frame | 2400 | 1 | 1922 | 2285 | 745 | **744** |
| 75 %, 9, 5 mm/frame | 2400 | 4 | 2170 (4 wrong) | 2354 | 2089 | 1863 |
| 90 %, 6, 3 mm/frame | 2400 | 0 | 244 | 1830 | 34 | 33 |

This is one layout of stickers with independent flags. **At 75 % and more with six stickers in view this
version loses more frames than `beb811c`.** That is the price of the first aim.

**Other layouts, and flags in runs** (20 runs, 4800 frames per entry, now). Real flags come in runs; the
second review measured 1.7 frames on average and up to 49 on the recording of §5.

| Suspect share, view, speed | two rows, independent | two rows, runs of 10 | random places, independent | random places, runs of 10 |
| --- | --- | --- | --- | --- |
| 50 %, 200 mm, 3 mm/frame | 4755 | 3633 | 4526 | 3461 |
| 75 %, 200 mm, 3 mm/frame | 1676 | 914 | 2192 (33 off) | 629 |
| 75 %, 300 mm, 5 mm/frame | 3404 (36 off) | 2847 | 4116 | 3021 (9 off) |
| 90 %, 200 mm, 3 mm/frame | 50 | 232 | 49 | 237 |

200 mm show about six stickers, 300 mm about nine. "Off" frames are more than 2 mm from the truth
through **drift**, not through a wrong match: the map is extended sticker by sticker over 0.7-1.2 m, and
the error grows evenly. The rules off drift too (up to 2.0 mm over 1.2 m with six in view); suspect mode
drifts more (up to 3.8 mm at 35-50 % suspect, 24 runs each) because new stickers join later and on fewer markers. No run of these jumps (before: 5 of
the 320 runs).

The first strip with five line pieces that move along with the scanner (8 % of their sightings
trusted), fixed frames and wrong ones among them, of 2400:

| Share, speed, pieces on | off | beb811c | 54c6161 | f973a00 | now |
| --- | --- | --- | --- | --- | --- |
| 50 %, 3 mm, one edge | 160 (150 wrong) | 625 (137) | 60 (36) | 2118 (0) | 2119 (**0**) |
| 50 %, 3 mm, two edges | 2099 (2089) | 2149 (1661) | 235 (210) | 2128 (0) | 2128 (**0**) |
| 75 %, 1.2 mm, two edges | 2005 (1985) | 2103 (1846) | 693 (397) | 1089 (0) | 711 (**0**) |
| 75 %, 3 mm, two edges | 2099 (2089) | 2078 (1870) | 578 (485) | 628 (0) | 616 (**0**) |

The same over 100 seeds (192 000 frames per line, 50 and 75 % suspect, 1.2 and 3 mm per frame, one and
two edges):

| Sightings of pieces trusted | f973a00 | now | runs that jump, f973a00 -> now (of 800) |
| --- | --- | --- | --- |
| never | 148 524, 0 wrong | 147 686, 0 wrong | 0 -> 0 |
| 1 in 10 | 108 209, 56 wrong | 107 858, 13 wrong | 30 -> 5 |
| 1 in 4 | 82 407, 3555 wrong | 81 905, 3266 wrong | 156 -> 71 |

A sticker suspect in three of four frames and a piece trusted in one of four look the same to the
rules; only the motion tells them apart, and that takes time. A lost frame shows and can be scanned
again, a wrong one ruins the pass.

**Wrong frames that remain.** Pieces stand still for ten frames (the scanner moves exactly along
their laser plane), then slide while stickers leave the view; 4000 frames per setting:

| Sightings of pieces trusted | wrong now | wrong, reject | wrong, off |
| --- | --- | --- | --- |
| never (8 settings) | 0 | 0 | 1761-2887 |
| 1 in 10 (8 settings) | 0-11 | 0 | 1761-2887 |
| 1 in 4 (4 settings) | 12-166 | 1-3 | 1761-2638 |

So "no frame placed wrongly" holds as long as the rules distrust line pieces nearly always. Moving
exactly in the laser plane for longer than ten frames makes it worse (30 frames, one in ten trusted:
22 of 24 000; one in four: 4710). How often the rules trust pieces on real recordings is not known.

## 5. Tests

`crates/scancraft-markers/src/tracker_suspect_tests.rs`: one or more per finding (`h1_`, `m1_` ...
`l5_`), plus sliding pieces, proven helpers that start to slide, pieces trusted in the first frame,
expiring helpers, an unused first map, and the late first map with the rules off. Run against the
older commits, a test of each of H1, M1-M5 and L1-L3 fails on `beb811c`; the plain-strip M5 test
passes there (the one with line pieces fails).

**Second review:** six more tests, each fails on `f973a00`: a relocation, a pose after a gap, stickers
hidden before the scanner moved (also with pieces), the fit of two map markers with helpers, a
stretch of suspect sightings, and other layouts with flags in runs. Two more hold the new rules
back: pieces of the first map neither pick nor carry pieces, and a pose away from the last needs three
trusted dots (relocation, widened gates, stored map). Of 18 single
changes to the new rules 16 are caught; the other two are the dropped helpers of finding 5, and a check
for three helpers that the check of their spread makes redundant.

**Mutations of the first version:** 20 single changes to the new rules (a suspect counts in the first map, the pending first map,
the turntable tier, the region check, the relocation share, the refinement, the scene map; helpers
never expire or count at once; every map marker has a say; and so on) are each caught by at least
one test. The review's surviving ones are among them: the pending first map is filtered, the dots
in the view stay aligned with the markers; the `sightings > 0` guard is gone with the code it was in.

**Off is unchanged:** `tests/line_pieces_off_pinned.rs` is untouched and passes, and 400 random passes
of 120 frames (free, dense with a late map, seeded, stored map, turntable) give the same poses,
maps, observations and refined maps as `da421f5`, compared by a hash over all outputs.

**One real recording:** the Cross Lines + Marker pass of the test set `usb-pop4-v1` (249 frames, a
marker turntable with a still scanner). It was captured with General; for this check a local copy of
its `capture.json` said Dark, so that the rules run. They flag 2672 of 7679 detections (35 %).

| | off | reject | suspect |
| --- | --- | --- | --- |
| frames with a fixed pose | 198 | 195 | 198 |
| map markers at the end | 14 | 14 | 14 |
| largest pose difference to off, mm | - | 0.57 | 0.49 |

Seven stickers of the first frame were suspect there and joined 33 to 72 frames later. The
recording has no false entries, so it shows only that suspect mode costs nothing on it.

**Not from this change:** three app tests fail on `da421f5` in the same way.
`a_continue_is_refused_with_a_reason_when_the_scanner_or_the_mode_cannot_take_it` fails now and then
("This pass is gone": 5 of 42 runs there, 6 of 42 here). The pass strip test
(`the_pass_strip_does_not_follow_a_tab_switch_or_a_cleared_session`) fails now and then (4 of 40 runs
there, 3 of 40 here). The ignored `usb_recordings_replay_to_the_live_poses` fails on `cross-marker`
with identical numbers on both (one state differs, 0.17 mm at most).

## 6. For the owner: comparing off, reject and suspect

Leave `SCANCRAFT_MARKER_LINE_PIECES` unset. `<pass dir>` is a pass folder of a project
(`pass-<id>`, with `raw.bin`, `capture.json` and `calibration/`).

```
# what the detector keeps, drops or flags, per frame and camera
cargo run --release -p scancraft --example marker_line_pieces_replay -- <pass dir> --mode reject  --csv reject.csv
cargo run --release -p scancraft --example marker_line_pieces_replay -- <pass dir> --mode suspect --csv suspect.csv

# map, fixed frames and poses, each against the rules off in the same run
cargo run --release -p scancraft --example marker_map_replay -- <pass dir> --mode reject
cargo run --release -p scancraft --example marker_map_replay -- <pass dir> --mode suspect
```

What to look at in `marker_map_replay`:

- **Frames fixed**, and "only with the rules off": these are the frames the mode loses.
- **Poses apart**: frames where the two runs differ by more than 2 mm. One of them is wrong; with
  on-part entries in the off map it is usually the off run. The existing check against the
  diagnosis's reference run decides.
- **Entries founded only with the rules off**: the false on-part entries should be here, no real
  sticker should.
- **With helpers**: how often suspect dots outside the map were needed.

In `suspect.csv` the column `suspect` gives the number that decides between the modes: the share of
flagged sightings of real stickers and of line pieces (§4). If real stickers are flagged in more
than about half of their frames with few in view, expect lost frames.

To record a new pass in suspect mode, start the app with `SCANCRAFT_MARKER_LINE_PIECES=suspect`.

## 7. Limits

- No recording with line pieces on the part was available here, and none with the Dark preset.
- A new sticker that is suspect in every frame never joins the map (it can be a helper).
- `marker_map_replay` has no depth, so a turntable pass is split by motion and marker layers only.
- The flat lighter patch of §3.6 is not a line piece and is not handled.
- The app does not show which dots are suspect.
