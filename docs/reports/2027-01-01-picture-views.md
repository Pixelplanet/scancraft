# The picture search keeps its own views

A review of the picture search (`2027-01-06-picture-return.md`) found that it borrows the texture
pictures and takes the place saved with each one. This report covers the repair. Simulator data only.

## Good enough, set before measurement

Simulator truth. A stored frame is wrong above 3° or 15 mm.

1. Discard from frame N, then continue at a known side: right place. Continue at the discarded side:
   refused, nothing stored. Both also after save and reopen, and with a discard during a pause.
   Zero wrong stored frames.
2. Restore the discarded frames: their side is found again.
3. Texture pictures of a good Color pass equal version 5 in number and identity. Poses and keyframes
   stay what they are on the base (`465606e1`).
4. A version 5 session continued at a known side: a part with shape is placed right, a round part is
   refused. Never wrong.
5. All tests of `picture_return`, the ignored ones too, pass with their limits.

Limits that stay: 60 MB for 400 views, 25 ms per lost picture on one core, 1 ms median on a tracked
picture. Saved file at most 8 MB for 250 views, read back in at most 0.5 s off the window's thread.
Capture versions 0 to 5 replay as before.

## Baseline on `465606e1`

Release, simulator scene of `tests/common/picture_sessions.rs`. Hashes are over keyframe ids and pose
bits, and over picture frame numbers, times and JPEG bytes.

| Scene, frames | keyframes, hash | v5 pictures, hash | v6 pictures |
|---|---|---|---:|
| turntable with still cube, 260 | 260, `493e714c13d950e9` | 49, `df4b846c7df5488b` | 259 |
| turntable, 260 | 260, `5d61232589ba6f47` | 49, `ce34a3d0daa81b26` | 260 |
| handheld, 80 | 40, `560b5886265461fb` | 12, `2b6e98d3959797be` | 27 |

Keyframes and poses were equal for v5 and v6 in all three.

## Checklist

- [x] (a) Texture pictures back to the version 5 rule; own views in memory
- [x] (b) Frame identity; discard, restore, take-back, live and continued
- [x] (c) Saving and reading
- [x] (d) Passes without a views file
- [x] (e) Report, limit of repeating prints, open issues

## What was built

- **Texture pictures** are stored by the version 5 rule again.
- **Views** (`scancraft-slam/src/picture_views.rs`): the small grey picture, its corners, each corner's
  measured point in the scanner's frame, and the id of its stored frame. No place. The search takes the
  frame's present pose, and only from frames that are kept and belong to the present world. Frame
  identity is the tracker's keyframe id, which is never reused while the tracker lives; frame numbers
  start over in every capture and are not used.
- **During a live pass** any discard, restore or removal drops an answer that waits for its
  confirmation (`Tracker::frames_revision`).
- **Saved** as `pass-<id>/picture_views.bin`, treated like `views.bin` by bundles. Each view carries a
  mark of its frame's points: if an older version tracks the pass again and reuses the ids, the old
  views are not attached to the new frames. Bytes a later version adds to a record are kept.
- **Passes without the file:** views are made from the texture pictures when the pass is continued, also
  for the frames of an old session in a pass that has since got views of its own. Such a view follows the
  frame the picture was taken at. If that frame was not stored, it is searched only while every frame
  near it is kept.
- **Message:** where no two views are neighbours, the shape alone decides and the screen says to start a
  new pass and align it if that finds nothing.

## Measured (release, simulator, one Linux sandbox)

| | measured | limit |
|---|---:|---:|
| memory, 400 views | 23.7 MB | 60 MB |
| search per lost picture, median / worst | 9.6 / 16.4 ms | 25 ms |
| tracked picture (making its view) | 0.48 ms | 1 ms |
| saved file, 250 views of grey noise with 1200 corners each | 7.2 MB | 8 MB |
| reading those 250 back and making them ready, one thread | 0.15 s | 0.5 s |

With the old lowest JPEG quality (25) the noise file was 9.2 MB, so two lower steps were added. Real
pictures stay at the higher qualities.

On the scenes of the baseline table, keyframes, poses and texture pictures of versions 5 and 6 all have
the baseline's version 5 hashes.

How long making views from full-size texture pictures takes at Continue Pass was not measured. It runs
on the scan worker, in parallel.

## Tests, and how each was shown to fail

"Removed" means the named rule was taken out of the source, the test run and seen to fail, and the
source put back.

| Test | Shown to fail with |
|---|---|
| `texture_pictures_are_those_of_version_five` | the old 1.25° selector put back |
| `discarded_frames_give_no_place_and_restored_ones_do` | no discard filter: placed a discarded side |
| `a_discard_reaches_a_search_that_is_under_way` | waiting answer not dropped |
| `picture_views_follow_their_frames` (slam) | no world filter |
| `a_checked_pass_keeps_the_picture_search_views` | Check Pass not carrying the views |
| `a_linked_track_again_result_keeps_its_picture_views` | Track Again not carrying the views |
| `a_frames_fill_is_fused_and_stored_apart_and_a_rebuild_matches` | frame mark not compared |
| `picture_views_are_saved_bounded_and_a_damaged_file_is_ignored` | the old quality steps (size) |
| `leaving_out_keyframes_drops_their_views_instead_of_corrupting_them` | bundle rule removed |
| `an_older_pass_searches_views_made_from_its_texture_pictures` | no derived views; derived views ignoring discards (placed 178° off) |
| `a_picture_between_frames_needs_every_frame_near_it` | the `needs` rule removed |
| `a_version_five_pass_continues_by_shape_or_not_at_all` | the screen not told that the pictures cannot say |
| `a_capture_seeded_from_other_passes_is_not_told_its_pictures_cannot_say` | a Same Position capture counted as a continued one |

Not run against a removed rule: `picture_return_after_project_reload` (ignored test, extended with
discard and restore across save and reopen; it passes) and the new cases of the status pill test.

## Where the result differs from what was asked

- **Version 5 texture pictures are not always 5° apart.** The selector takes a new one after 12 mm of
  camera movement *or* 5°, and keeps the sharpest of four. At the picture search tests' 150 mm the
  views have no neighbours, and criterion 4 holds as written: the wedge is placed by shape, the round
  vase is refused. At the simulator's own distance some pictures are 2.4° apart. Then the search can
  answer, as "What to build" says it should: the round vase **is placed** by its pictures, right within
  3° / 15 mm, not refused. A shaped part seen from a side with only one picture nearby waits there,
  although its shape could have placed it.
- The wedge of criterion 4 is scaled to 0.6. At full size it was not continued by shape at 150 mm in a
  Feature session either.

## Limits

- **A print that repeats exactly** (four equal labels, say) with its other copies not yet scanned: the
  search has seen one copy only and can place a continued or lost pass 90° or 180° off. No picture
  method can tell such copies apart. Once a second copy is in the views, the search refuses.
- A picture whose place is shared with a frame of an earlier world (every world starts at the same pose)
  gives no derived view.
- A damaged views file, or one of a later version, is left out with a log line and removed at the next
  save. The pass then searches views made from its texture pictures.
- The colour tracker's own local map is not part of this work; how it reacts to a discard during a pause
  was not examined.
- Nothing was run on a scanner or on real recordings, and the messages were not looked at in a window.
