# Tracking benchmark (`tools/eval/track.sh`)

Runs every tracking mode on simulated passes with sensor noise, scores each pass against the exact
truth and writes numbers that another run can be compared with. Use it before and after a change to
tracking, markers, colour tracking or fusion. It needs no scanner, GPU or recording.

**Good numbers do not replace a live test** (see [Limits](#limits)).

## Run and compare

```bash
git worktree add ../scancraft-base origin/dev      # the state to compare with
(cd ../scancraft-base && tools/eval/track.sh --out "$HOME/eval/track-base")
tools/eval/track.sh --out "$HOME/eval/track-mine"
python3 tools/eval/track_compare.py "$HOME/eval/track-base" "$HOME/eval/track-mine"
```

A full run takes 10-19 minutes on 4 cores and 3.6 GB of memory, a quick one 4 minutes, plus the build.
**Never build two worktrees into one target folder:** cargo takes the newer crates of one for those of the
other. `track.sh` notices when it ran in another worktree with the same `CARGO_TARGET_DIR` and adds the
worktree's name to the folder, but it cannot see what you build by hand.

`track.sh` measures the worktree it runs in. `--quick` takes a few cases of every mode, `--cases A,B`
only the named ones (`--list` shows the names), `--trace` adds one CSV per case with a line per
frame. All options: `track.sh --help`.

`track_compare.py` prints what became worse, then what became better, as Markdown tables. Exit 0: no
limit crossed. 1: a limit crossed, or a case is missing. 2: the runs cannot be compared, because the
set, the seed, the noise or a simulated scene (`scene_hash`) differs, or because a file is damaged. Another
commit is of course allowed. `track.sh` removes the old `track.json` before it builds, so a build that
fails leaves nothing to compare.

- **Two runs of one commit give the same numbers**, apart from times. Any difference comes from the
  change you made.
- **The limits** are at least 1.5 times the largest change between noise seeds 1 to 4. A harmless
  change of the code can act like another seed: every number that depends on where frames are missing moves.
  28 of the 39 cases move more than the general limits allow and have limits of
  their own (`UNSTABLE` in `track_compare.py`; marked "own limit" in the table). To set them again, run
  seeds 1 to 4 and use `track_compare.py --spread`.
- **A number that becomes `null` counts as worse.** Exception: in 11 Feature and Color cases another seed alone
  decides whether the pass gets far enough round for the error at 270° and the drift (`COMES_AND_GOES`).
  There the change is listed under "Came or went" and does not decide; look at the tracked share.
- **Four seeds do not cover everything.** A fifth one crossed 43 to 53 limits against them, half of them because the
  turntable filter took the wrong plane, which was a real fault (fixed for the marker modes only,
  `docs/reports/2026-12-22-turntable-plane.md`). So a crossed limit on one seed is a reason to look at
  that case, not a proof that your change is worse.
- **Judge a change to Feature or Color on seeds 1, 2 and 3**, not on one. Most of those passes jump between
  "fine" and "lost" depending on where frames are missing. On a single seed a crossed limit there can be
  chance, and a real change can stay inside the wide limits. Believe what shows on all three.
- **Times** never decide, unless you ask with `--time-limit PCT`. They are only comparable between
  runs with `--jobs 1` on the same kind of machine: colour matching and marker detection use several
  threads themselves.
- **Does it notice faults?** `track.sh --self-check` runs deliberately worse settings (`--fault`) and
  fails if the comparison misses one.
- **Colour + geometry fit:** `--tune anchor,edge` switches it on (it is off by default). `track.sh`
  finds out whether the commit has the option.

## What the numbers mean

The error of a pose is taken after tying the tracker's frame to the object's. For most cases that is
done at the **first tracked frame**, so in marker modes the noise of that one frame is part of every
error. With a stored marker map the error is absolute: the map is tied to the true stickers.

| Key | Meaning |
| --- | --- |
| `rot_worst_deg`, `rot_median_deg` | angle between tracked and true sensor pose, over tracked frames |
| `trans_worst_mm`, `trans_median_mm` | distance between tracked and true sensor position |
| `bad_frames` | tracked frames more than 1° or 5 mm off |
| `err_270_deg`, `err_270_mm` | median error after 255-285° of turn. When the turn closes, a tracker snaps back onto its first surface and hides its drift; this shows it before. `null` if no frame there was tracked |
| `drift_deg_per_turn`, `drift_mm_per_turn` | how far the error moved between frames one full turn apart (mm: at the middle of the object). `null` with fewer than five such pairs, for example when the pass is shorter than a turn or was lost |
| `tracked_share` | tracked frames / frames that could be tracked |
| `first_pose_frame` | first frame with a pose, from 1 |
| `lost`, `lost_longest` | lost frames after the first pose, and the longest run of them |
| `wrong_pose_share` | share of the stored points that came from frames more than 1° or 5 mm off. **The number for "nothing is fused at a wrong place"** |
| `surface_median_mm`, `surface_p95_mm`, `surface_over_1mm_share` | distance of the fused points to the exact shape, without scenery |
| `scenery_share` | "background share": fused points of the table and wall around the turntable. A few are no fault, but 10 points of a percent more cross a limit: then the pass has lost its crop and keeps the room |
| `coverage` | share of the visible object surface that has a fused point within 1.5 mm |
| `map_true`, `map_false` | markers of the map on a true sticker of the object, and all others. Two true ones fewer, or two false ones more, cross a limit |
| `map_usable`, `map_doubtful` | (beside `metrics`) what the app would say about the captured map a case tracks on. The app keeps no map that is not usable; the benchmark tracks on it all the same |
| `frames_fed`, `_dropped`, `_blanked`, `_skipped`, `_rolled_back` | delivered to the pipeline; never arrived; scanner covered; no answer from the pipeline (such as a repeated picture); thrown away by the Auto motion setting |
| `time_ms_median`, `time_ms_p95`, `fusion_wait_ms` | time per frame in the pipeline, and time spent waiting for the background fusion |

**Long losses:** looking for a lost pose takes the tracker several seconds per frame. After 30 lost
frames in a row only every 5th frame is fed until the tracker finds something; the others are counted
as lost (`frames_left_out`). On a scanner they would be left out too, because a slow consumer gets only
the newest frame.

The surface numbers leave the scenery zone out. Two things can hide there, so read them together with

- `wrong_pose_share`: a badly misplaced surface can land in that zone;
- `scenery_share`: a pass with right poses can still store mostly table and wall. `wrong_pose_share`
  stays at 0 then.

Each motion in the file also has a `floor`: how far clean frames at their true pose lie from the exact
shape. Surface errors below it come from the simulator (vase: up to 0.2 mm, other shapes 0.04 mm).

## Cases

A case is a way of tracking on a motion, named `<tracking>-<motion>`, with `-clean` for the few
without noise.

| Motion | |
| --- | --- |
| `hand-slow`, `hand-normal`, `hand-fast` | scanner carried round the object: 0.69°, 1.5°, 3° per frame |
| `table-slow`, `table-normal`, `table-fast` | turntable, scanner on a tripod: 0.5°, 2°, 4° per frame |
| `held`, `held-fast` | turntable at 2°, scanner held: small sway, and 30° / 10° / 20 mm |
| `held-13`, `table-26` | with 13 and 26 more stickers on the table around the turntable |
| `step`, `step-16` | turntable turned in steps of 2.5° and 16° |
| `uneven` | 0 to 4° per frame with two stops |
| `vase` | a vase without flutes: only its texture shows the turn |
| `knock` | handheld, the scanner is 90 mm to the side for 8 frames |
| `covered` | handheld, the scanner is covered for 30 frames while it moves on by 45° |

| Tracking | |
| --- | --- |
| `feature`, `color`, `marker` | the plain modes with the app's settings |
| `marker-usb` | Marker as over USB: each depth image waits for the next marker pose (without the 16 ms lag, which the simulator does not have) |
| `marker-auto` | Marker with the motion setting Auto: starts as handheld, finds out about the turntable |
| `global-build`, `global-true`, `global-captured` | Global Marker: own growing map, stored map of the exact stickers, map captured in a pass before |
| `standin` | Marker with points on two thin lines instead of an image full of depth. **Not** real laser lines |

In no set, only reachable with `--cases`:

- `check-marker-table-91` repeats a row of `crates/scancraft-pipeline/examples/turntable_markers.rs`, to
  compare the two;
- `color-nosupport-table-normal`, `-vase` and `-close` tell the pipeline that there is no turntable
  plane. The colour + geometry options (`--tune`) act on nothing else, and in the other cases a plane
  is always found, so `--tune` changes no other result. Only `-close` is a fair test of them: the camera
  is near and the vase fills the picture. In the other two the still table and wall fill most of it, and
  the pass takes the object for still. `-close` needs a commit that has the options;
- any noisy case with `-clean` appended, to see whether the noise or the motion makes it hard.

### Adding a case

In `crates/scancraft-pipeline/examples/track_bench/cases.rs`: a new motion is a line in `motion()` and
its name in `MOTIONS`; a new case is a line in `all_cases()`. Render turntable motions with
`TurntableContinuous` or `TurntableStep`, never `Auto`: the simulator takes `Auto` for handheld. The
result files of older commits lack the case; the comparison lists it as "only in the new run".

## Noise

`noise.rs`; everything depends only on the seed, the motion and the frame. Only the depth noise (0.25 mm
on a surface seen head-on, more at an angle) comes from a measurement on a POP 4. The rest is assumed:
missing and mixed pixels at depth edges, grey-level noise and flicker of the images, 3 % lost frames
plus one gap of 5, and 0-3 false marker-like dots per frame. Do not tune these to make a mode look good;
after a change of the noise, old results cannot be compared any more.

## Limits

- The images are drawn, not photographed. Real VCSEL and Hybrid images, real laser lines, motion blur
  and the time lag between depth and IR images are not simulated.
- No case turns the object by hand in front of a background that stands still.
- One object, about 20 cm wide, with good shape and texture. A plain or tiny part is harder.
- No IMU, as on a POP 4 with current firmware.
