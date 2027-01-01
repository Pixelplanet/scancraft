# Review of the joined version: findings and fixes

Three reviews of the join of 2027-01-01 (tracking, app, picture views). All six findings held and
are fixed. The app review had none. Simulator only: no scanner, no recordings, nothing looked at
in a window.

## Tracking 1 (high): the real turntable refused, nothing placed

Held. Where the first session stored the desk below the platter, the platter's top counted as too
large a loss, and the turn got it one frame too late.

- Done: a turn that loses at most 25 % of the stored points in its height band is tried as the
  pass's candidate from the first turn on (`continued.rs` `PassSurface::judge`,
  `turntable.rs`). It is still not adopted for good on that.
- Test: `a_turntable_top_the_first_session_stored_does_not_keep_the_pass_from_being_found`
  (`continue_face_support.rs`). Without the fix 0 of 34 frames are tracked.
- Limit: with the scanner 60 mm farther or 30 mm nearer than in the first session, the reviewed box
  scene still places nothing, with or without this fix.
- Not taken: cropping by depth while the turn is in doubt gave places up to 92° wrong.

## Tracking 2 (high): a continued Color pass needed the scanner where it stood

Held.

- Done: after 3 s of pictures with no proposal that passes the surface check, the checked shape
  search runs on the same frames too (`SHAPE_TOO_AFTER_MS`). "The sides look alike" is not said
  while the pictures can still answer.
- Tests (`picture_return.rs`): `a_continued_pass_is_found_by_a_scanner_that_was_moved`
  (turntable and handheld, nothing placed without the fix),
  `a_round_part_stays_refused_when_the_shape_is_asked_too`.
- Limit: a moved scanner now waits those 3 s. A turntable that keeps running can turn past the
  scanned sides in that time; the pass is then found when a scanned side comes round.
- Not taken: asking `can_ask` for print instead of corners. The time limit covers that case.

## Tracking 3 (low): the joint fit lost frames of a healthy continued pass

Held.

- Done: in a turntable volume, a frame with too few colour matches whose shape holds the pose takes
  the plain fit, as in a first session. A round or flat part stays with the joint fit, which drops it
  (`Tracker::set_joint_needs_matches`).
- Tests: `without_matches_only_a_shape_that_holds_leaves_the_joint_fit` (slam),
  `a_continued_pass_in_its_volume_keeps_the_frames_without_colour_matches` (146 stored, 0 lost;
  without the fix 129 and 3).

## Views 1 (high): hidden views filled the list of 400

Held.

- Done: at the limit, views of discarded frames and earlier worlds go first, and they do not count
  against the room for views made from texture pictures.
- Tests: `hidden_picture_views_make_room_for_new_ones` (slam),
  `hidden_views_leave_room_for_views_from_pictures` (pipeline). Both fail without the fix.
- Consequence: a discarded stretch restored after a long rescan may have lost some of its views.

## Views 2 (medium): one Continue made a sparse older pass uncontinuable elsewhere

Held. Fixed by the change for Tracking 2: the shape is asked again when the views of the continued
stretch do not answer.

- Test: `a_continued_sparse_pass_stays_continuable_at_its_other_sides` (placed on nothing without
  the fix).

## Views 3 (low): a views file that failed to read once was deleted

Held. The texture pictures do not always rebuild the views.

- Done: an unreadable `picture_views.bin` is an unread part like `views.bin` and `places.bin`: named
  at Open, kept by a save, brought along by Save As. Track Again and Check Pass do not need it.
- Tests: the file is added to `a_file_that_cannot_be_read_costs_only_its_part_and_a_save_keeps_it`
  and `a_pass_with_an_unreadable_record_is_not_continued_over_it` (`audit_tests.rs`). Both fail
  without the fix.
- Consequence: Continue Pass is refused for such a pass, as for the other two files. Before, it fell
  back on the texture pictures. With a file that stays damaged, that pass can only be continued after
  `picture_views.bin` is removed by hand; it then makes views from its pictures.

## Not changed

- Noted by the reviews but not counted: a head that says "Tracking" at a wrong angle on a first
  session without support (it stores nothing), a symmetric box half a turn off at an unseen side,
  picture returns without the object-only refusals, and the two app notes on an emptied pass.
- Seen while testing, the same with and without these changes: a continued vase with print on one
  half only, in its turntable volume, stores frames up to 50° / 121 mm wrong where the print ends.
  This is not fixed and is worth its own look.
- `existing_scene_pixels_survive_extra_print_options` (driver) fails on Linux already at the commit
  that added it (`bded2945`): it pins picture hashes that evidently hold on one platform only.
