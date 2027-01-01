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

- Done: a pass whose `picture_views.bin` could not be read no longer loses the file: a save without
  views of its own leaves it, and Save As takes it along. Nothing is asked or refused, as before
  (the existing test of a damaged file expects only a log line), and Continue Pass still works from
  the texture pictures.
- Test: `picture_views_that_cannot_be_read_are_not_removed_by_a_save` (`audit_tests.rs`). Without
  the fix the file is gone after the first save.
- Limit: if such a pass is continued and saved, the views of that session replace the file.

## Second round: the join with the Feature return (same day)

An independent review of `d0739fe1` (six findings), one of its repairs `d315b9fe` (three real) and one of
`577162f6` (one; a near tie of two places still leaves the earlier proposal waiting, as before: neighbouring
views often tie, and the confirming picture has to pass every check itself).
All are repaired; every test named here fails without its repair, except the two marked (*).

| Finding | Repair | Test |
| --- | --- | --- |
| high: on repeated labels one side can score clearly higher only because it was seen from nearer by, so the near-tie check does not refuse it | up to three other sides with a similar thumbnail are fitted as well; if one fits at another pose, the picture is no answer | `a_repeated_label_seen_from_nearer_by_is_not_taken_for_the_right_one` (ignored, slow) |
| high: older captures replayed with the new support check although they were recorded without it | `support_check` in capture.json, `TurntableConfig::trust_any_support` for captures without it; Track Again uses the check | `a_capture_from_before_the_check_still_takes_any_support` (*) |
| medium: a pause after a Feature return beside something still dropped the place | `JointHistory::keep_scene` keeps the lock | `a_pause_after_the_return_keeps_the_place_beside_a_still_block` |
| medium: a Feature pass with its platter in view kept no pictures to come back by | `view_of_image` looks for the corners afterwards | `a_pass_with_its_platter_in_view_keeps_pictures_to_come_back_by` |
| low: thumbnails of Feature passes were not prepared at Continue | prepared | - |
| low: sides of discarded frames filled the list of 120 | they make room | `sides_of_discarded_frames_make_room` |
| high (in the repair): that corner search waited on the tracking thread for the frame's Hybrid HD fill | `Keyframe::measured_points`, which never waits | `measured_points_do_not_wait_for_the_fill` (*) |
| medium: a copy of the print 25 to 75 mm away was neither a neighbour nor a rival | up to four places in that band are fitted too; any fit more than 4° or 25 mm from the answer refuses it | `a_copy_of_the_print_close_by_is_a_rival_too`, `several_places_close_by_are_rivals` |
| low: a refused picture left the earlier proposal waiting | the proposal goes too | - |

The first form of the rival check refused too much: on the simulator's turntable the evenly placed stickers of the
platter fit half a turn on as well, and a continued pass found its place only after 116 pictures
(`a_continued_pass_in_its_volume_keeps_the_frames_without_colour_matches` stored 34 instead of 146). A side now counts
only if it fits all over the picture: at least 88 % of the answer's corners have one of its own within 12 pixels.

| | copies of a print (8 spacings, 233 pictures) | platter stickers (104 pictures) |
| --- | --- | --- |
| matched corners against the answer's | 0.33 to 1.03 | 0.19 to 0.58 |
| thumbnail score against the answer's | 0.85 to 0.99 | 0.62 to 0.79 |
| share of the answer's corners with one near by | 0.94 to 1.00 | 0.42 to 0.81 |

On the private recordings (25 replays) nothing that was placed after `d0739fe1` is lost: 586 of 870 and
316 of 774 pictures of known sides after the two real losses, none wrong, and the good and the dark
scans row for row the same.

## Not changed

- Noted by the reviews but not counted: a head that says "Tracking" at a wrong angle on a first
  session without support (it stores nothing), a symmetric box half a turn off at an unseen side,
  picture returns without the object-only refusals, and the two app notes on an emptied pass.
- Seen while testing, the same with and without these changes: a continued vase with print on one
  half only, in its turntable volume, stores frames up to 50° / 121 mm wrong where the print ends.
  This is not fixed and is worth its own look.
- `existing_scene_pixels_survive_extra_print_options` (driver) fails on Linux already at the commit
  that added it (`bded2945`): it pins picture hashes that evidently hold on one platform only.
