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
- After the part was turned over, a refused platter leaves the frames whole.
- No version flag: an older recording may replay with a different crop and therefore different poses.
- The 5 %, 35 % and one-twelfth limits come from the simulator scenes; the first two were not varied.
- `MockShape::Wedge` and `MockMotion::camera_elevation_deg` are new in the simulator.

## Tests

- `tests/continue_face_support.rs`: 5 pass. App, Continue and turntable tests: 55 pass, 3 ignored.
- `scancraft-pipeline` and `scancraft-slam`: 636 pass, 54 ignored, 1 fails:
  `handheld_printed_table_...` in `after_pass` (p95 1.646 -> 0.867 mm, wants half). AGENTS.md lists
  it as already red; it is a handheld pass. No limit was changed.
- `cargo check --release --workspace --exclude scancraft-splat --tests --examples`: passes.

## To measure on real recordings

1. The three split recordings: matched points after the lock, lost pictures, drift. The log says why
   a support was refused (`turntable: support not used` / `rejected, surface hangs below it`).
2. The same recordings whole, and ordinary turntable scans, Feature and Color: the platter must still
   be found. A new "surface hangs below it" line there is the risk to look for.
3. A square or raised support, if one is used.
