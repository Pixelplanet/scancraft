# Check Pass… in the app, 2026-12-26

## What the user sees

- **Check Pass…** in the pass menu, beside **Track Again…**, checks a finished Feature or Color
  pass's stored frames against each other (`scancraft-refine`): frames that stand at a wrong place
  are found, drift is taken out, or the card says plainly why nothing changed. It never runs by
  itself and never changes a pass without the user's yes.
- When it cannot run, the menu entry is grey and its tooltip says why: the project is busy or a
  scan runs, a result of Check Pass or Track Again waits, an imported scan, no stored frames, a
  pass still being finished, or the library's own refusal (frames placed by markers or laser
  lines, too few stored frames, saved without the empty-space views). The rules about the frames
  are the library's (`refusal_facts`), asked on every frame with counts and flags only — no disk
  access, no tracker lock.
- The run is a background job on a **copy** of the stored frames (the tracker's lock is never held
  while it computes; the window stays smooth), with the library's progress as a bar and one plain
  line, and **Cancel**. A panic in the check is a failed job with a message, not a hanging app.
  Closing the project, the tab or the app while it runs behaves as with Track Again.
- **Nothing changed:** one sentence says whether the pass was **found good** (every frame fits its
  neighbours as stored, none left unchecked), **could not be judged** (a refusal: too few frames
  that fit together, parts that contradict each other with no clear right side) or was **only
  partly checked** (every frame fits its neighbours, but some could not be checked against the
  rest, or the views are too sparse) — never "good" for the last two — and why, with only
  **Close**.
- **Changed:** how many frames moved and how far (median and largest, mm measured at each frame's
  centroid on the surface), how many are set aside as wrong, how many could not be checked, and
  the library's warnings. The view shows **New / Before / Both** as Track Again does. Buttons:
  **Use the Result**, **Reject**. No Keep Both — the check moves the pass's own frames.
- While a changed result waits, the same things are blocked as for Track Again, through one shared
  mechanism (`result_waits` / `result_first`), and the close and quit questions name it
  ("Check Pass — Use the Result or Reject").
- **Use the Result** is one undo step named **Check Pass**: a new tracker is built from
  `report.apply(frames)` by the same rebuild a reopen uses; the old tracker is never touched, so
  **Undo** gives the old pass back bit for bit. Frames set aside are marked discarded, so single
  ones come back in the frame list as today. The pass keeps its coordinates (the first good frame
  does not move); cleaning, object choice and the table cut go with the toast saying
  "clean it again", as Track Again's Replace does. The pass remembers the check in the optional
  `checked_pass` field (date, build, frames moved / set aside / not checked, median and largest
  mm), saved with the project; older versions still open it.
- Afterwards these still work: save, close, reopen (the same surface and poses, byte for byte the
  same frames), bundle, Continue Pass, Track Again (its frame link compares the recorded poses
  with the poses the pass holds **now**), and Check Pass again (it finds nothing to change, or
  says so).

## Every place a pose is stored twice, and what happens to it

| Where | What Check Pass does | Why |
| --- | --- | --- |
| `pass-<id>/keyframes.bin` — the stored frames (pose + packed points) | Rewritten from `report.apply(frames)` on Use the Result: moved frames get their new pose, set-aside frames are marked discarded | That is the check's answer |
| `pass-<id>/views.bin` — each keyframe's free-space view and rebuild data | Unchanged, and still right: the view is nearest-depth cells in the **sensor frame**, so it moves with its frame's pose automatically; the rebuild data is per-frame | A view is what the frame saw from where it stood; only the pose changes |
| `tracking.csv` — the live log, one pose per frame | **Never changed.** The check reads it (each frame's time and session, which stored frame a picture's depth frame became) and writes nothing | It stays the live scan's record, as with Track Again. Track Again's frame link compares against the poses the pass holds now (`RunInput::current_poses`), so it still lands where a checked pass is |
| `capture.json` | Never changed | The live scan's record |
| `pass-<id>/rgb/` — each colour picture's sensor and camera pose (`keyframes.json` + JPEGs) | Each picture moves with the stored frame its depth frame became: the sensor pose by that frame's pose change (`new * old^-1`), the camera pose following from the camera's fixed place on the scanner. A picture whose depth frame is not a stored frame keeps its place, and the toast says how many | The picture belongs to its frame; the colour on the points is built from the moved pictures (`CloudLayer::from_capture`) |
| `pass-<id>/live_mask.bin` — live AI masks and prompts per frame | Unchanged | It holds RLE masks and prompts by frame, no poses |
| `pass-<id>/markers.json` — the marker map | Unchanged | Markers are stored in the pass frame with no frame attribution, and the pass keeps its place |
| `pass-<id>/object.bin`, `cleaned.ply` (+ observations), the table cut | Dropped on Use the Result, as Track Again's Replace does; the toast says "clean it again" when the pass had been cleaned | They were made on the old surface |
| The pass's placement (`transform`, `alignment` in the project file) | Untouched | The pass keeps its coordinates; the first good frame does not move |
| `outputs/merged.ply`, `outputs/mesh.ply` — merged model and meshes | Follow the existing rule for a changed pass (`frames_change`): made from the old surface, they are dropped | The same rule as any change of a pass's frames |
| The project file's optional `checked_pass` field | Written on Use the Result (date, build, frames moved / set aside / not checked, median and largest mm); absent until then | The pass remembers the check; older versions keep it as an unknown field, projects without it open as before |

## Tests

<!-- TEST RESULTS -->

## Times

<!-- TIMES -->

## What is left

- Not tried on real passes or with a real scanner: the app tests run on the simulator; the nine
  private real passes of `2026-12-24-pass-check-real.md` have not been through the button, and the
  card has not been clicked through in a Windows window (screenshots under Xvfb only).
- The check itself decides as the library does (`crates/scancraft-refine/src` unchanged but for
  the plain accessors `refusal_facts`, `Report::judged`, `Report::found_good`); its known limits
  stay the library report's.
- Building the new surface at the end of the run cannot be interrupted: Cancel during it drops the
  result when it lands.
