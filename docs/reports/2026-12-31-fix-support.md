# A face of the part must not be taken for the turntable (2026-12-31)

Simulator only; no real recording was used.

## Cause

A continued turntable pass searches for the platter again every 5 frames while it looks for its
place. A plane was accepted by its tilt against straight up (up to 60 degrees off) and its size, so a
sloped face of a wide part passed. The volume built on it cut most of the part away. A first session
does the same when the platter gives no depth.

## What changed

- A support found while locating is a candidate (`scancraft-pipeline/src/continued.rs`). It may cut
  the frames that look for the place only if it stands within 10 degrees of the pass's axis and keeps
  the pass's views. At the lock it also has to keep the pass's surface (at most 5 % under it or
  outside, at most 35 % in its plane) and the part in the placed frame. Otherwise it is dropped, the
  frames stay whole and the search goes on. A later search or correction is checked the same way.
- A support measured in the first session stays trusted.
- Changed after the review: what the next paragraphs say about views, hanging surface and turning
  over holds only as corrected under "After the review".
- Feature and Color passes, first session included: a plane with surface hanging below it (11 mm
  deep or more, a twelfth of the support's own points, outside a level floor and a round rim) is no
  support.

## Checklist

- [x] Wide part with a sloped face, no platter in view, 40 degrees, continued: no region from the
      face (`tests/continue_face_support.rs`; the three face tests fail on the base).
- [x] "No picture lost that the unsplit pass tracks": met against a continued session that never
      crops. One exception to the unsplit pass: the confirming picture at yaw 200. See "Left out".
- [x] Platter seen only in the second session: found and used (passes on the base too).
- [x] Platter seen at 45 degrees in both sessions: accepted (passes on the base too).
- [x] A first session takes such a face too: yes, shown and closed for Feature and Color.
- [x] Crop rule: each new check ends in "no crop" when it refuses.

## Numbers (simulated wedge, first session 34 frames = 41 degrees, to frame 110)

| Case | Base | Now |
| --- | --- | --- |
| Continued, yaw 200 | face taken, drift 27.6 deg / 138 mm | 1 lost, 0.1 deg / 0.6 mm, no region |
| Continued, yaw 225 | 76 of 76 lost | 76 lost, as without any crop; no region |
| Continued, yaws 195, 210, 215 | 23-32 deg off | as without any crop |
| First session, yaw 0 | face taken, 94 lost | no region |
| Unsplit, 66 yaws from 0 to 325 (every 5) | - | 0 lost, under 1 deg, no region |
| Platter in second session only, yaws 180 / 200 | 6.4 / 5.9 deg | 6.4 / 5.9 deg, platter found |
| Platter at 45 degrees in both sessions | accepted | accepted, 1 lost, 0.2 deg / 1.2 mm |

## Left out and limits

- **Placing:** at many yaws of this part (among them 120-160, 205 and 220-230) the continued session
  never finds its place, with or without a crop. That is the locating code, which this task did not
  touch.
- **Marker passes:** the hanging rule does not cover them. Laser-line marker passes got no new check.
- **A face the hanging rule cannot see** (sides under 11 mm, or not in view) can still be taken in a
  first session. A face saved as the platter by an earlier build stays trusted when continued.
- **A real support that is not round** (a square plate, a stand) with its underside or legs in view
  and no rim found would now be refused. No surface is lost, but the background stays in.
- After the part was turned over, the platter stays only where the scanner saw it before (see
  "After the review").
- No version flag: an older recording may replay with a different crop and therefore different poses.
- The 5 %, 35 % and one-twelfth limits come from the simulator scenes; the first two were not varied.
- `MockShape::Wedge` and `MockMotion::camera_elevation_deg` are new in the simulator.

## Tests

- `tests/continue_face_support.rs`: 5 pass. App, Continue and turntable tests: 55 pass, 3 ignored.
- `scancraft-pipeline` and `scancraft-slam`: 636 pass, 54 ignored, 1 fails:
  `handheld_printed_table_...` in `after_pass` (p95 1.646 -> 0.867 mm, wants half). The base fails it
  with the same numbers. No limit was changed.
- `cargo check --release --workspace --exclude scancraft-splat --tests --examples`: passes.

## To measure on real recordings

1. The three split recordings: matched points after the lock, lost pictures, drift. The log says why
   a support was refused (`turntable: support not used` / `rejected, surface hangs below it`).
2. The same recordings whole, and ordinary turntable scans, Feature and Color: the platter must still
   be found. A new "surface hangs below it" line there is the risk to look for.
3. A square or raised support, if one is used.

## After the review

All three findings held. Each has a test that failed before its fix.

1. **A moved scanner lost the pass** (continued at 420 mm: 0 of 76 placed). A support that does not
   fit the pass's views is no longer refused. It takes turns with whole frames (and the pass's own
   cut) while locating and is judged at the lock in the pass's frame, where the scanner's place does
   not matter. Test: `a_moved_scanner_still_finds_the_pass`.
2. **A turned-over part got the old platter back** and lost the side now on top. The first session's
   platter now takes over only from a support parallel to it (a flat top). A measured platter that
   the scanner sees where it stood before (5 degrees, 4 mm) is kept after a turn-over, if it keeps
   this frame's part. Tests: `a_turned_over_part_...`, `..._replaces_a_face_parallel_to_it` (unit
   level; no turned-over part was run end to end).
3. **Round platters on a narrower body and square plates were refused.** Where a level floor is seen
   under a support, what hangs below it is the support's own body. A floor: within 2 degrees and at
   least 30 % of what is seen below. Test: `a_platter_on_a_narrower_body_and_a_square_plate_are_supports`
   (11 of its 12 cases fail without the floor). The wedge tests and the sweep of 66 yaws still take
   no face.

Moved scanner in the simulator, placed pictures of 76, base -> now: 330 and 380 mm 75 -> 75,
420 mm 75 -> 74, 22 degrees elevation 71 -> 71. 300 mm, and 38 degrees or more, place nothing on
either.

Limits:

- A square or raised support with sides of 11 mm or more in view is still refused (no crop) when no
  floor is seen under it, or when its front takes more than 70 % of what is below.
- A flat face parallel to the floor is judged as on the base again. The hanging rule now acts on
  sloped faces only, or where no floor is in view.
- A turned-over part with a moved scanner, or with a platter the first session never measured,
  leaves the frames whole for the rest of the session.
- A continued session that finds no support at all adopts a measured platter as before, also for a
  turned-over part (as the base does).
- The floor limits come from simulator and ray-cast scenes.

Tests after the review: `scancraft-pipeline` and `scancraft-slam` 639 pass, 54 ignored, 1 fails (the
same `after_pass` test, same numbers). App without `check_pass`: 1330 pass, 0 fail, 43 ignored. The
full app suite in one process ran out of memory twice on the 8 GB sandbox (one `check_pass` test
alone takes 4.5 GB); those tests are handheld and build no turntable filter.

