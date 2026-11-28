# Clean step: object choice stays, one removal preview, Remove Strays, fixed old tools (2026-11-29)

Branch `agent/j-20261128-230644-3114`. This implements proposals P1, P0, P4 and P8 of
[architecture/clean-step.md](../architecture/clean-step.md) §4. Nothing was looked at on screen:
there was no display. The app behaviour is covered by headless unit tests and new `--auto` steps.

## 1. What changed

### P1: the object choice is the user's

- `PassMeta::object_set` is a new flag ("object set by you"). It is saved as the pass field
  `object_set`, in the pass record's unknown fields (`scancraft-io` does not change). It is
  written also when it is `false`. Otherwise `carry_unknown_fields` would copy a `true` from the
  old file when saving over it, and a flag cleared by Reset Cleaning would come back.
- On open the flag only counts for the cleaned surface it was set on: the hex field
  `object_set_surface` holds a fingerprint of that surface. An older version that resets or
  cleans the pass again keeps both fields, and they then no longer match. Older projects have no field, so their passes are
  isolated automatically as before.
- These tools set the flag on the passes they changed:
  - Isolate Object (Apply);
  - AI Segment (Keep Object);
  - Crop;
  - Plane Cut's second step, "Isolate Object", when "Then isolate the object" is on. If you undo
    that step you get the cut alone back, and its object is again isolated on its table.

  These tools do not decide the object and leave the flag as it is:
  - Plane Cut with the isolation off (its cut table already keeps the automatic isolation safe:
    clean-step.md §4 P1);
  - Remove Outliers, Remove Strays and Downsample.

  Reset Cleaning clears the flag. Undo and redo restore it with the pass.
- `isolation::mask_for` handles a flagged pass (`MaskSlot::object_set`): every surfel is the
  object, and the pass's cut table, if any, is the support plane. Nothing is segmented. Align,
  Merge, Make Solid and Reconstruct's listed markers all go through `mask_for`. `marker_use`
  counts every listed marker of such a pass as on the object.
- In Clean with no tool open, a background proposal (`Spec::AutoIsolation`) shows in red what the
  automatic isolation leaves out of the shown passes whose object is not set. A pill says
  "Red: Merge will leave these out · N points". The proposal uses the same mask cache as Merge,
  so it shows exactly what Merge drops. The Selected Pass panel says "Object: Set by you: Merge
  takes the pass as it is".

### P0: one removal preview (`removal.rs`, `app_clean.rs`, renderer)

- A `Proposal` holds one `Part` per target (every shown pass, and the merged model unless the tool
  works on passes only). Each part has:
  - the surface it was decided on, in its own frame;
  - one bit per point, or for Downsample the surface that replaces it;
  - the count it removes;
  - a preview layer: the points placed into the project frame, with the deleted ones marked in
    the packed normal's unused fourth byte (`GpuPoint::marked`).

  The shader tints marked points red (`SceneFrame::removal_colour`, the same mix as Plane Cut's
  tint). Plane Cut keeps its uniform plane tint, which is cheaper while dragging.
- `refresh_proposal` runs every frame. When the open tool's settings, the shown passes, a pass's
  surface or a pass's placement change, it starts one background computation; a newer request
  waits until the running one is in. A stale proposal of the same kind stays drawn while the next
  one is counted, but only over targets whose surface it was made for, and the card then says
  "Counting…".
- Apply puts the current proposal in place exactly as drawn: the job reuses it, or computes it
  when it is not in yet. It goes through `apply_cleaned` as one undo step with the old messages.
  When the computed preview changes nothing, Apply is off and says why ("Nothing to delete at
  these settings", "Nothing is outside the box", "No strays found").
- Tools on the preview: Remove Outliers, Remove Strays, Crop and Downsample (Downsample shows the
  replacing points and "94 k → 21 k points"). Isolate Object's own preview now uses the same red,
  where it used green / grey / red labels, and its card says how many points it deletes. With
  several targets shown, the card shows the total, the count per pass, and which shown targets
  the tool leaves alone and why.

### P4: Remove Strays (Clean, Filter group)

- The tool runs Make Solid's laser-stray test (`scancraft_mesh::solid::behind_strays`) on each
  shown pass's own points, with Make Solid's numbers (2 mm across, 0.4-1.6 mm in front). It uses
  a new public wrapper of `prep::drop_behind_strays`; the test itself is unchanged. The merged
  model is left alone: its passes are mixed, and the test needs one scan.
- "Laser-line passes only" is on by default: Single Line, Cross Lines and Parallel Lines. Imported
  scans count too, because their mode is not known and laser scans are imported. With the box on,
  a pass captured in another mode is listed as "not scanned with laser lines". The ribbon button is disabled and says
  why when no shown pass qualifies.
- **Facing guard**, added after measuring (§2.2): a point the test flags is kept when its own
  normal stands more than 30° across the sheet in front of it (`STRAY_FACING_DEG`).

### P8: the old tools

- **Remove Outliers** now uses Merge's statistical step (`removal::outlier_flags`: the same
  k-nearest mean distance with mean + σ·sd as `scancraft_align::merge`). The defaults are
  12 neighbours and 3 σ (before: 16 and 1.2); the threshold slider goes up to 5 σ. The tooltips
  name Merge's values.
- **Downsample** stays in Clean and shows its result. It warns when the voxel is coarser than
  Merge's pitch (`merge_pitch_mm`, now shared with Merge): "flattens relief. Merge resamples
  anyway; use this only to make a file smaller."
- **Crop Box** draws its 12 edges in the view, with a handle on each face (±X / ±Y / ±Z). A handle
  drags its face along its axis, and the box stays at least 1 mm deep. The outside is red through
  the preview. Crop sets "object set by you".

### Script steps (`--auto`)

- `tool:strays`
- `strays`: Remove Strays on the shown passes, in one step.
- `sor:<k>,<sigma>`
- `strayslaser:<on|off>`
- `voxel:<mm>`
- `cropbox:<min x>,<min y>,<min z>,<max x>,<max y>,<max z>`
- `cropface:<x|y|z>,<min|max>,<mm>`
- `resetcleaning`

Steps now also wait while a preview is being counted, so a `shot` shows its tint.

Example of a screenshot check on Windows, with a project holding one imported pass:

```text
scancraft --open <project> --auto "stage:clean,wait:30,shot:auto-iso.png,tool:outliers,shot:outliers.png,tool:crop,cropface:z,max,-20,shot:crop.png,closetool,tool:strays,strayslaser:off,shot:strays.png,quit"
```

## 2. Measurements (synthetic scenes, `apps/scancraft/src/clean_eval.rs`)

### 2.1 P1: passes cleaned to the part only

The table, clutter and stray points were dropped by the generator's labels, as a perfect Clean
would leave a pass. The table shows part points per pass, then what Merge's input and Make
Solid's input (`pass_input`, `solid_surfels`) keep of them. "Automatic" is what happened before
this change; "object set" is now. The last columns are the merged model of all passes at their
true poses.

| Scene | Pass | Part points | Kept, automatic | Kept, object set | Merged: automatic / object set / whole scene |
| --- | --- | --- | --- | --- | --- |
| `thin_fins` | 1 | 33 200 | 4 138 (12.5 %) | 33 200 | 2 230 / 16 590 / 16 590 |
| `plate_screws_bosses_ribs` | 1 | 32 476 | 32 476 (100 %) | 32 476 | 18 636 / 32 410 / 32 410 |
| | 2 | 42 641 | 7 144 (16.8 %) | 42 641 | |
| `ball_r15_markers` | 1 | 18 815 | 4 338 (23.1 %) | 18 815 | 2 352 / 9 108 / 9 108 |
| `ball_r15_marker_holes` | 1 | 48 356 | 10 632 (22.0 %, plate of 37 724 dropped) | 48 356 | 2 108 / 9 613 / 9 613 |
| `grazing_cylinder_r30` | 1 | 22 790 | 9 775 (42.9 %) | 22 790 | 5 512 / 12 660 / 12 660 |
| `dome_density_steps` | 1 | 39 239 | 29 048 (74.0 %) | 39 239 | 9 235 / 11 405 / 11 405 |
| `dome_r60_noise_010` | 1 | 27 635 | 23 684 (85.7 %) | 27 635 | 11 965 / 13 970 / 13 970 |
| `shell_two_pass` | 1, 2 | 66 325, 97 795 | 100 %, 100 % | all | 72 297 / 72 297 / 72 297 |

Merge's input and Make Solid's input agree in every row. The "automatic" figures reproduce the
audit's figures. With the object set, every pass keeps all its points, and Merge gives the same
model as with "whole scene" on. This is true by construction (`mask_for` keeps everything); the
measurement confirms that every caller goes through it. The test asserts it for every pass.

### 2.2 P4: Remove Strays per pass

Each pass's own points as imported; labels come from the `.labels` files.

| Pass | Strays removed | Part points removed | Table points removed |
| --- | --- | --- | --- |
| `flat_laser_strays` 1, test alone | 2 576 of 2 735 (94 %) | 279 of 38 492 (0.72 %) | 59 |
| `flat_laser_strays` 1, with the facing guard | 2 576 of 2 735 (94 %) | **0** | 0 |
| `shell_two_pass` 2, test alone | 992 of 1 563 (63 %) | 1 299 of 97 795 (1.33 %) | 48 |
| `shell_two_pass` 2, with the facing guard | 983 of 1 563 (63 %) | **161** (0.16 %) | 0 |
| `shell_two_pass` 1 (no strays), test alone / guard | – | 41 / 0 | – |

The same numbers hold when the pass is first cut to part and strays (as after Plane Cut). The
strays test only looks at the pass's own neighbours, and the table does not change it.

**Where the 1.5 % came from.** The brief expected 79 % of the strays for 1.5 % of the part
(1 238 / 1 468). That is not `drop_behind_strays` alone: it is Reconstruct's preparation run on
the pass, with its laser-stray step, which then also runs the off-surface step. Measured here:
1 238 strays for 1 470 part points. The off-surface step on its own takes 340 strays for 100 part
points. `drop_behind_strays` alone takes 992 strays for 1 299 part points. Those part points are:

- not bosses, pilot walls or the second face of thin walls (6 at a wall under 1.8 mm, 28 near a
  screw boss, 39 near a through hole, 65 at the rim, 1 159 elsewhere);
- not next to strays (none within 3 mm of a stray, against 8.5 % of all part points);
- on the surface (relative to the pass's own offset, median +0.02 mm, none more than 0.3 mm
  inside).

They are points on the part's edges whose normals are blended (23-30° off their neighbours'). The
"sheet in front" that condemns them is the other face of the edge: 0.4-1.6 mm away along that
face's own normals, at 87-94° to the point's normal. Real strays face that sheet, or face away
from it, because they are measured from the same view.

Angle between a flagged point's normal and its sheet in front, counts per 10° from 0° to 90°:

| Pass, points | 0-10° | 10-20° | 20-30° | 30-40° | 40-50° | 50-60° | 60-70° | 70-80° | 80-90° |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `flat_laser_strays`, strays | 2 475 | 101 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `flat_laser_strays`, part | 0 | 0 | 0 | 0 | 1 | 0 | 1 | 28 | 249 |
| `shell_two_pass` 2, strays | 882 | 100 | 1 | 1 | 0 | 0 | 0 | 2 | 6 |
| `shell_two_pass` 2, part | 9 | 39 | 112 | 130 | 74 | 18 | 16 | 103 | 798 |

So this is the tool's fault (the test is blind to it). The guard keeps flagged points that stand
more than 30° across. The guard runs in the app only. Make Solid and Reconstruct's preparation
still call the unchanged test, so they still lose those edge points (1 299 of them on the shell,
pass 2).

**Left:** 161 part points on `shell_two_pass` pass 2. Their normals agree with their neighbours'
(7°). A sheet of the same pass lies 1.1 mm in front, 27° from their normals: a real second layer
(139 elsewhere, 17 at the rim, 5 at a 1 mm wall). 37 % of the strays are still missed (580); the
off-surface step would find about 340 of them.

## 3. Tests

- New unit tests in the app:
  - `removal::tests` (5): strays behind a plate, the facing guard, outliers keep a plate's rim at
    3 σ, preview = apply in the project or own frame with keys, downsample replaces.
  - `app::tests` (7): object set keeps all points through Merge, undo and Reset Cleaning;
    Isolate Object and a cut with isolation set the flag, a bare cut does not; saving and reopening
    (written when false, ignored for an uncleaned pass); the Outliers preview equals Apply summed
    over two passes; preview follows settings and the Crop handles; Remove Strays laser-only and
    the merged model; the automatic isolation's proposal in Clean equals what Merge leaves out.
  - Isolate Object's red marks (in `isolation::tests`).
- Renderer: `scene.wgsl` parses and validates with naga (new dev-dependency); round trip of the
  removal mark.
- Checked against the old behaviour by mutation (the new APIs do not exist on the old code). With
  `mask_for` ignoring the flag, and with the old 16 / 1.2 σ defaults, three of the new tests fail:
  object set through Merge, saved flag, and the outliers preview. The facing-guard test asserts
  that the unguarded test flags the line.
- `cargo test --release -p scancraft`: 163 passed, 6 ignored (including the 2 `clean_eval` tests,
  which pass when run with the data). `cargo test --release --workspace`: 606 passed, 0 failed, 18
  ignored. That run started before the review fixes in §6; the app crate was run again after them.
- Both `clean_eval` tests assert their results. P1: every flagged pass keeps all its points, and
  the merge equals the whole-scene merge. P4: `flat_laser_strays` at least 90 % of the strays for
  at most 0.2 % of the part; the shell at least 60 % for at most 0.5 %.

## 4. Open problems and next steps

- **Make Solid and Reconstruct still lose edge points to the unguarded stray test** (1 299 part
  points on `shell_two_pass` pass 2; 279 on `flat_laser_strays`). The same facing guard belongs
  in `prep::drop_behind_strays` (not in this job's scope).
- **Remove Strays misses 37 % of the shell's strays.** Make Solid's off-surface step
  (`prep::drop_off_surface`, 1 mm, 0.15 mm, 4 σ) finds about 340 more. Offering it in Remove
  Strays needs a public wrapper in `scancraft-mesh` (not this job's scope).
- Imported scans are taken by "Laser-line passes only" because their mode is unknown. Revo
  projects record the mode they were scanned in; reading it on import would let full-field imports
  be skipped.
- **Passes whose object is set but that have no Plane Cut have no support plane.** Align's table
  veto (`quality.rs` `below_support`) is then off for them. Isolate Object found a table and
  throws it away on Apply. Keeping that plane as a support-only plane (not as a cut) would bring
  the veto back.
- **Crop and AI Segment are now trusted as the object.** A loose crop that keeps a ring of table,
  or an AI mask that bleeds onto the table, is no longer trimmed by automatic isolation. The red
  preview shows it before Apply, and Isolate Object can still be run afterwards.
- **The facing guard rests on the simulator's stray normals.** The generator copies the surface
  normal and flips it for 83 % of the strays. Check it on the real S3 lattice strays before
  relying on the 30° value.
- Remove Outliers at 12 / 3 σ only takes far points (as Merge does). Small floating clusters need
  Isolate Object or a lower threshold. Downsample's default voxel (0.8 mm) is coarser than the
  default 0.5 mm pitch, so its card always shows the warning at its default.
- Not seen on screen: the red tint, the pill, the Crop box and its handles, the new card rows.
  The `--auto` example above makes the screenshots.
- Reconstruct's "Suppress scan artefacts" still defaults to on. With the strays removed in Clean
  it could default to off, but that needs a `synth_eval --truth-isolation` run with the strays
  dropped first.
- Plane Cut still uses its own uniform tint, not the proposal. It is drawn the same way and is
  cheaper while dragging.

## 5. How to rerun

```text
cargo run --release -p scancraft-synth --example synth_scenes -- $HOME/synth
SCANCRAFT_SYNTH_DATA=$HOME/synth SCANCRAFT_CLEAN_EVAL_OUT=$HOME/eval/clean-step \
  cargo test --release -p scancraft -- --ignored clean_eval --nocapture --test-threads 1
```

`SCANCRAFT_CLEAN_EVAL_SCENES=a,b` picks other scenes for P1. The run takes about 10 s after the
build.

## 6. Review (two independent reviewers, fresh context, given the diff)

| Finding | Verdict | Action |
| --- | --- | --- |
| Dragging a Crop handle panics (`f32::clamp` with min > max) when the box lies beyond ±2000 mm | Confirmed | Fixed: no upper limit while dragging; test with a box at x = 2500 |
| An older version that cleans a pass again carries `object_set: true` onto the new surface | Confirmed | Fixed: the flag is saved with a fingerprint of the cleaned surface; test |
| Reset Cleaning leaves the flagged mask cache when the tracker lock is poisoned | Confirmed (unlikely) | Fixed: the cache is cleared with the flags |
| A proposal job that panics is started again every frame and holds `--auto` scripts | Confirmed (no panic found) | Fixed: recorded as failed for its key |
| Object-set passes without a Plane Cut lose the support plane (Align's table veto) | Confirmed | Open (§4) |
| Remove Strays skips every imported scan by default, so it does nothing on the data it was built for | Confirmed | Fixed: imported scans count as possible laser scans; test |
| P4 eval has no assertions | Confirmed | Fixed: limits per pass |
| Crop and AI Segment now trusted without the automatic isolation safety net | Confirmed, as the brief asks | Kept; noted in §4 |
| Facing guard tuned to the generator's stray normals | Plausible | Noted in §4; needs real data |
| P1 "after" is true by construction | Confirmed | Already said in §2.1; the eval checks that every caller goes through `mask_for` |
| 12 / 3 σ Remove Outliers is close to a no-op; Downsample warns at its default | Confirmed | Kept as the brief asks; noted in §4 |
| `Arc::as_ptr` mask key could collide after a free | Refuted | The layer generation in the same key changes too, and history keeps old slots alive |
