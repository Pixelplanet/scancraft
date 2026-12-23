# Audit as a first-time user, Connect to Export (2026-12-23)

Read-only audit of `46057e8`: where a user is stuck, told something untrue, or given a result made
from other data than shown. No code was changed.

**How it was checked.** The app crate was not built (too big for the machine), so findings about it are
**read only**: "certain from reading" means the whole path from click to text was followed. Two throwaway
tests in `scancraft-pipeline` were **run** in a scratch copy (findings 4 and 5); they are not
committed. Nothing was seen on screen and no scanner was used.

"(busy file)" = another job is changing this file now.

**Checked afterwards:** the final list is in [Check](#check-second-agent-2026-12-23). It adds two findings and replaces the
severities and some of the fixes below.

| # | Severity | Finding |
| --- | --- | --- |
| 1 | high | Merged model and mesh stay "current" after the passes they came from changed |
| 2 | high | Make Solid builds from other data than the view shows, and brings back what Clean deleted |
| 3 | high | A second Reconstruct takes other passes than the first; unaligned ones go in without a word |
| 4 | medium | Global Marker against a map that is not found: records nothing and says nothing |
| 5 | medium | The depth window stays behind when the mode or the pass changes, and cuts the scan |
| 6 | medium | A continued pass shows the hints of the card's mode, not of its own |
| 7 | medium | "New points are not kept" is untrue, and earlier passes use up the live view |
| 8 | medium | Aligning, resetting or scaling deletes the merged model without saying so |
| 9 | medium | Near and Far do nothing in the laser modes |
| 10 | low | Continue: the strip refuses what the browser allows, and contradicts itself |
| 11 | low | Grey buttons without a reason |
| 12 | low | Wrong labels and messages |

## 1. High: merged model and mesh stay "current" after their passes changed

`apps/scancraft/src/app.rs:4015` (`delete_pass`), `:3864` (`set_frame_discarded`), `:3886`
(`discard_frames_from`), `:2970` (Continue, in `ScanStarted`); `app_project.rs:845` (`set_included`),
`:852` (`set_weight`); `ui_dock.rs:225`. (busy files: `app.rs`, `app_project.rs`)

1. Merge three passes, then notice that Pass 2 is bad. Right-click it, **Delete Pass**.
2. Status: "Deleted Pass 2". The merged model stays, still holding Pass 2's points. The Align dock says
   "All passes are aligned and merged. Next: Clean or Mesh."
3. Reconstruct shows "Input: Merged model · N points", Export "Source: Merged model · N points". The
   file contains the deleted pass. An existing mesh also stays and exports.

The same happens with Discard / Restore Frame, Continue Pass (the merged model stays shown, so the new frames
are not in the mesh), Include in Merge / Leave Out of Merge, and Merge weight. The merged model's "From" row
drops a deleted pass's name (`ui_panels.rs:2267`), hiding that its points are still in there. Nothing marks
a result as outdated.

New against open-issues §1.1: that fix covers cleaning only (`invalidate_after_cleaning`, `app.rs:4424`).

- **Checked:** read; every caller of the three `invalidate_*` functions listed (no hit in the functions
  above). The Delete Pass tests read have no merged model, so none states this as intended.
- **Sure:** certain from reading.
- **Smallest fix:** Delete Pass and Discard / Restore already take an undo snapshot: call
  `invalidate_after_cleaning(&[id], …)` there, with the reasons "Pass 2 was deleted" and "The frames of Pass 2
  changed" (the existing toast adds "deleted the merged model and mesh, which no longer match. Undo
  restores them."). Do it in the two frame functions, not in `JobResult::Rebuilt`, which Undo also uses.
  Continue, Include and weight have no snapshot: keep the result but mark it, in the Results row, the
  Input / Source rows and the dock: "Merged model is older than Pass 1 · Merge again to include the
  changes".

## 2. High: Make Solid builds from other data than the view shows

`app_project.rs:945` (`solid_input`), `ui_panels.rs:1034-1051` (card), `app.rs:369` (`solid_message`),
`app.rs:5320` (Reconstruct's markers). (busy files)

**a) Cleaning of the merged model is lost.** Merge hides the passes, and the dock then recommends "Next:
Clean or Mesh". Clean works on what is shown, the merged model. The user cuts the table away there and runs
**Make Solid**: it takes the uncleaned passes, so whatever automatic isolation keeps of the removed parts
comes back in the solid. The card's note says that the merged model feeds only Reconstruct and Export, but
not that the user's cleaning is ignored; its tooltip calls the merged model "one fused cloud of the same
passes", untrue once it is cleaned.

**b) The solid is made of a pass that is not shown.** Pass 1 is the reference. The user scans Pass 2;
Pass 1 is hidden and Pass 2 is alone in the view, unaligned. Make Solid shows "Input: 1 placed pass", without a
name, and builds the solid from the hidden Pass 1. Neither the card nor the status names Pass 2 as left out
(Merge does: "1 unaligned pass left out").

**c) The same mix in Reconstruct.** "Remove marker stickers (N listed)" counts and removes the markers of the
*placed* passes, also when the input is another, unaligned pass. The shown pass's own stickers stay, and the
other pass's sites, in another frame, are applied to its points.

- **Checked:** read, from the ribbon button to the job. The Input row and the note are known design; new
  are the lost cleaning, the unnamed pass and (c).
- **Sure:** certain from reading. How often (c) cuts a wrong place is not measured (likely rare).
- **Smallest fix:** name the input: "Pass 1 (hidden) · left out, not aligned: Pass 2". When the merged
  model was cleaned, a warning line: "The merged model was cleaned, but Make Solid uses the passes:
  clean them instead, or use Reconstruct." Reconstruct: pass the listed markers only when the input is the
  merged model or all shown passes are placed; else hide the checkbox.

## 3. High: a second Reconstruct takes other passes than the first

`app.rs:3477` (`input_passes`), `:3494` (`working_is_merged`), `:3515` (`working_source`), `:5671` (the mesh hides
the passes); `ui_panels.rs:1007` (Input), `:1696` (Source). (busy files)

1. Three passes, none merged. The user hides Pass 1 and Pass 2 and runs **Reconstruct** on Pass 3: "Input: Scan
   passes · 400,000 points". Right.
2. The mesh appears and hides *every* pass, so now nothing but the mesh is shown.
3. The user opens Reconstruct again with a smaller triangle size. "Nothing visible" means **all** passes: the
   input is now Pass 1 + 2 + 3, also those left out of Merge or not aligned. The label is still "Scan passes";
   only the point count differs. The good mesh is replaced by one of other data.
4. **Point Cloud PLY** after step 2 writes all three passes too. If a hidden merged model exists, both take
   that instead.

**Unaligned passes** go in without a warning, by this path or simply when several are shown (e.g. two imported
scans): each lies in its own frame and they are meshed as one surface. Plane Cut and Isolate Object do warn here
(`plane_scope_note`, `plane_cut.rs:578`).

- **Checked:** read, from Apply through the mesh result to the second input. The code comment ("a result hides
  the passes it was made from") shows the intent; the code hides all and takes all.
- **Sure:** certain from reading.
- **Smallest fix:** keep the ids of the passes (or "merged model") a mesh was made from with the mesh; with
  nothing else shown, use those. Name the passes in Input / Source ("Pass 3"). When more than one goes in and not
  all are placed, warn: "Pass 2 is not aligned: the passes are put together as they lie. Align them first, or
  show only one."

## 4. Medium: Global Marker against a map that is not found records nothing and says nothing

`apps/scancraft/src/ui_viewport.rs:2087` (`pose_led`), `:2142` (`waiting_for`), `:2246`;
`crates/scancraft-pipeline/src/lib.rs:1146`; `crates/scancraft-slam/src/lib.rs:1546`. (busy: tracking crate)

Full-field HD with Global Marker and a chosen map (the one mode without laser lines that offers Global Marker): the
pass starts only on a pose fixed by the map. If the wrong map is chosen, or too few of its markers are in view, every frame is skipped and the
state stays `Idle`. The hint "Waiting for markers · aim at four or more" exists only for the two laser modes. The
user sees the recording running, "Tracking idle" in the status bar, "Tracking Idle · 0.00 mm RMS" in the dock,
and 0 points; nothing names the map or the markers. The scanner is moved around for nothing.

This is what is left of lead 5: with plain **Marker** tracking the existing text is right (see "Refuted").

- **Checked:** **run**: `pipeline_with` with Full-field HD + Global Marker, `GlobalMarkerStep::Track` with a
  12-marker map of another place, 41 simulator frames → 41 × `Idle`, not locating, 0 points. The texts are
  read; the test in `ui_viewport.rs` ("Modes that start on the first frame with geometry keep the plain
  line") covers Full-field + Marker, not this case.
- **Sure:** proven for the tracker, certain from reading for the texts. The mode's badge is "Simulator
  only", therefore not high.
- **Smallest fix:** in the pill and in `waiting_for`, for `Idle` with a stored map, also in Full-field HD:
  "Waiting for the marker map · aim at four or more of its markers"; after 10 s add "or choose another map in
  Scan Setup".

## 5. Medium: the depth window stays behind and cuts the scan

`app.rs:2045` (`fit_depth_window_to_mode`), `:2367` (`new_pass_same_settings`), `:2376`
(`new_pass_other_settings`), `:2838` (`worker_config`); `ui_setup.rs` (`pass_strip`), `ui_panels.rs:2255`.
(busy files: `app.rs`, `ui_panels.rs`)

- **Cross Lines → VCSEL Rapid.** Cross Lines sets 200–350 mm. VCSEL Rapid works at 200–600 mm, but the old
  window lies inside that range, so it stays, with no notice. Everything beyond 350 mm is dropped.
- **Cross Lines → Full-field HD after the exposure was changed.** The preset is skipped, so 200–350 mm
  stays instead of 250–500 mm. The notice says only "Exposure kept; Reset applies the preset."
- **New Pass, Same Settings** ("Start a new pass with this pass's settings"). After a Full-field pass, open Scan
  Setup, try Cross Lines, close, click the button: the pass runs as Full-field HD with Cross Lines' 200–350 mm.
  Exposure and gain also come from the card.
- **Continue Pass** says "Runs on this pass's own settings (…), not the setup's". Window, exposure, gain
  and laser come from the setup. That is the design (R18 in `docs/design/scan-setup/requirements.md`:
  "adjustable inside the pass"), but the text denies it.

The dock does show "Depth 200–350 mm", but nothing says that it does not fit the mode.

- **Checked:** the app side is read. **Run**: Full-field HD through `pipeline_with` on 60 simulator frames gives
  26,501 points with the window 200–350 mm and 0 with 50–90 mm, so the window is a hard limit. The existing
  window test covers only Hybrid HD ↔ Full-field HD.
- **Sure:** certain from reading.
- **Smallest fix:** on a change of scan mode, when the window still equals the outgoing mode's default, set the
  new mode's default and say so with the existing "Depth window set to …" notice; also when the exposure is
  kept. For "Same Settings" take window, exposure and gain from the pass's last capture record (it stores
  `min_mm` / `max_mm`). Continue tooltip: "Runs on this pass's scan mode, tracking, object, motion and
  detail (…); exposure and depth window come from the setup."

## 6. Medium: a continued pass shows the hints of the card's mode

`ui_viewport.rs:534-537`, `ui_shell.rs:511`, `:515`, `app.rs:5989` (`hybrid_too_near`). (busy files: `app.rs`,
`ui_shell.rs`)

The card shows Full-field HD · Feature. The user continues a Cross Lines · Marker pass from the browser. The
capture runs on the pass's mode, but the pill and the status bar judge by `app.scan_config`, the card. So
in the view "Calibrating the laser lines · sweep slowly over the markers", "Waiting for markers · aim at four or more"
and the turntable and two-marker-groups hints never appear, and "Tracking lost" says "aim back at the scanned
area" instead of "at the markers". The other way round, laser hints appear in a Full-field pass.
A continued Hybrid HD pass held because the object is too close does not get "Move back · Object too close to
scan" either, only what tracking shows meanwhile.

- **Checked:** read; `app.capture_mode` already holds the mode that really started, with a comment saying
  so (`app.rs:2941`), but these places do not use it.
- **Sure:** certain from reading. "Locating" and "Slow down" are not affected.
- **Smallest fix:** give these calls the active pass's `meta.scan_config` while a capture runs, and let
  `hybrid_too_near` use `capture_mode`.

## 7. Medium: "new points are not kept" is untrue

`app.rs:3448-3456`, `ui_setup.rs:964`. (busy file: `app.rs`)

The limit (Density, default 3.0 M) is compared with the points of *all* passes, also hidden ones. Setup says
"Maximum points kept per pass." With three earlier passes of 1 M points, a new pass shows nothing while it is
scanned: the status says "Point budget of 3,000,000 reached; new points are not kept" and the pass's count
stays at 0. The user stops or scans again. In fact everything is kept: Stop takes the whole surface from the
tracker (`take_tracker_state`, `app.rs:6081`), and the scan worker never reads the limit.

- **Checked:** read; `point_budget` searched in the app: used only here, in the slider and in the saved
  settings. **Sure:** certain from reading.
- **Smallest fix:** count only the running pass. Status: "Live view full at 3,000,000 points · the capture
  goes on, Stop shows every point". Setup: "Points shown live per pass; the pass keeps all."

## 8. Medium: aligning, resetting or scaling deletes the merged model silently

`app_project.rs:840`, `:1189`, `:1399`, `:2696`. (busy file)

Accept (Align Pass, Align All, Refine All), Reset Alignment and Scale set `self.merged = None` and *then*
call `invalidate_derived`, which can only name what still exists. With a merged model alone there is no
message at all; with a mesh the toast says "deleted the mesh, which no longer match", without the merged
model. A model the user spent time cleaning is gone, and only Undo, which nobody mentions, brings it back.

- **Checked:** read; the one test of this path (`app.rs:9683`) has only a mesh. **Sure:** certain from reading.
- **Smallest fix:** drop the four `self.merged = None` lines and call `invalidate_results(reason, true)`
  (make it `pub(super)`); its text already names both. Also "no longer match" → "no longer matches" for
  one result.

## 9. Medium: Near and Far do nothing in the laser modes

`ui_panels.rs:2374-2375`, `ui_dock.rs:123`, `app.rs:2073`; `crates/scancraft-laser/src/lib.rs:312-313`;
`crates/scancraft-pipeline/src/lib.rs:1648-1649`. (busy files: `app.rs`, `ui_panels.rs`)

In Cross Lines and Single Line the Camera View offers Near and Far, the dock shows "Depth 200–350 mm" and the
notice says "Depth window set to 200–350 mm for Cross Lines." The laser depth source gets no window: it
always uses 150–450 mm. A user who lowers Far to keep the wall or table out gets it anyway. (Cross
Lines + Color uses the window, for the tracking dots only.)

- **Checked:** read: `pipeline_with` builds both laser sources without the window. A simulator run was tried and is
  inconclusive (its laser frames gave no points with either window).
- **Sure:** certain from reading.
- **Smallest fix:** pass the window to `LaserParams::z_min` / `z_max`. Until then, in these modes, disable
  the sliders with "The laser modes use a fixed range of 150–450 mm" and show that range in the dock.

## 10. Low: the strip refuses Continue where the browser allows it

`ui_setup.rs:1359-1387`; `ui_panels.rs:2247-2260`.

After changing the setup, **Continue This Pass** is grey: "The setup differs from this pass's (…). A pass
keeps one scan mode: use New Pass, Other Settings… or set the setup back". Right below it: "Continue uses Pass 1's
own settings." and "The setup now differs: Continue would use …". **Continue Pass** in the browser menu and in
the selected pass runs, on the pass's own settings.

- **Checked:** read. The code comment cites R18 / Q4, but R18 says the strip should state "Continues with
  Pass 2's settings" and *offer* a new pass; it asks for a refusal only when the pass's mode cannot start.
- **Sure:** certain from reading.
- **Smallest fix:** remove the `(None, Some(own))` refusal; replace the last line with "Continues with
  Pass 1's settings (…), not the setup's."

## 11. Low: grey buttons without a reason

`ui-wording.md` §1: "A disabled button … always says why in its tooltip." None of these does:

| Where | Button, when grey | Text to add |
| --- | --- | --- |
| `ui_dock.rs:67`, `:70` | Pause, Stop while starting or stopping (the tooltip says "End the pass (Space)"; the ribbon's Stop works while starting) | "The capture is still starting" / "The capture is stopping"; enable Stop while starting |
| `ui_setup.rs` `map_strip` | Scan the Object; Capture Again | the text of `start_blocked()`; "Connect a scanner first" |
| `ui_ai.rs:340`, `:491` | Install AI Models… | "Another operation is running" / "Stop the capture first" |
| `ui_ai.rs:377`, `:381` | < and > | "First keyframe" / "Last keyframe" / "Propagating: wait or cancel" |
| `ui_ai.rs:415` | Fast 512 px model (its tooltip is a plain hover text on a disabled egui widget, so it does not show) | "Download the 512 px models first" |
| `ui_ai.rs:440`, `:443` | Undo point; Propagate all (tooltip describes only the function) | "No points on this keyframe"; "Click the object on a keyframe first" |
| `ui_ai.rs:161-220` | the AI dialog's buttons while busy | "Another operation is running" |
| `ui_panels.rs:1428`, `:1638`, `:1641` | Undo Last Pick; Fill all; Keep all | "No picks yet"; "Every hole is filled"; "Every hole is kept open" |
| `ui_panels.rs:1234`, `:1530` | Browse… | "A file window is already open" |

- **Checked:** read; `kit::button` still shows `on_hover_text` when grey (it only changes its sense,
  `kit/form.rs:435`), so kit buttons that pass their reason there are fine and not listed.
- **Sure:** certain from reading.

## 12. Low: wrong labels and messages

- **Isolate Object names the wrong input** (`ui_panels.rs:1391`): "Merged model · N points" or "Scan passes ·
  N points" while the tool works on one pass. Use `app.target_name(o.target)`.
- **Save gives the wrong reason** (`app_project.rs:1734`): "Enter a folder or bundle file for the project" also
  while an operation or a capture runs, or with nothing to save. Say the reason of `tool_blocked`, and this
  text only for an empty path.
- **The merged model's tooltip names passes that do not exist** (`ui_panels.rs:556`): "From Pass 3, Pass 7" are
  internal numbers; a renamed or imported pass has another name. Use the names, "deleted pass" for a missing one.
- **"Merged 1 passes"** (`app_project.rs:1549`) → "Merged 1 pass".
- **Include in Merge and Merge weight cannot be undone** (`app_project.rs:845`, `:852`), though `ui-wording.md`
  §4 says "every edit is". Record a step.
- **Clear All is called "Clear Session" in the history** (`app.rs:4066`) → "Clear All".

(busy files: `app.rs`, `app_project.rs`, `ui_panels.rs`)

## Every scan mode with every tracking it allows

The combinations are those of `pop4_modes()`. Read: start checks, notices, hints while waiting and when lost, Continue.

| Scan mode | Feature | Marker | Global Marker | Color |
| --- | --- | --- | --- | --- |
| Full-field HD | sound | sound | no hint while waiting for the map (4) | sound |
| VCSEL Rapid | keeps a laser mode's window (5) | – | – | as Feature (5) |
| Hybrid HD | sound | – | – | sound |
| Cross Lines | – | Near / Far unused (9) | Near / Far unused (9) | window used for the dots only (9) |
| Single Line | – | Near / Far unused (9) | Near / Far unused (9) | – |

Full-field HD can also keep a laser window after a changed exposure (5). Continuing any pass whose mode differs from the
card has finding 6.

## Found sound

- Scan Setup: a choice that moves others says what moved and why; modes USB does not offer carry their reason.
- Cleaning, Reset Cleaning and Merge drop what no longer matches, say so, and Undo restores it.
- Merge names passes taken whole and counts unaligned ones left out.
- A new pass hides the others and says so; a capture ended by a device error says why and what was kept.
- Plane Cut and Isolate Object say which pass they work on when passes are unaligned.
- A placement by a guess stays marked as one in the dock and before Merge.
- Make Reference moves nothing and says so. Opening, importing and adding say what was read and what is next.
- Ribbon buttons always carry a reason.

## Leads refuted or narrowed

- **Lead 5 (Full-field HD + Marker pill): refuted.** A frame without a marker pose is placed by its surface
  (`lib.rs:1172-1200`), so "aim back at the scanned area" is right and nothing waits for markers. Finding 4 is the
  case that remains.
- **Lead 6, Continue:** taking exposure and window from the setup is the design; only the text is wrong.
- **Lead 8, partly:** the kit's grey buttons do show their hover text. `ui_orient.rs:221` is a field, and the note
  below it says to click two points first. `scanner_wifi.rs` gives the reason as a line (Read Again) or in the
  tooltips of Apply and Restart Scanner.
- **"Accept Align All says that the merged model is deleted":** it does not (finding 8).
- Leads 1, 2, 3, 4, 7 and 9 are confirmed (findings 1, 2, 3, 7, 10, 12).

## Check (second agent, 2026-12-23)

Every quoted line was opened and followed from the user's action. No finding is refuted; six need corrections.

| Finding | Verdict | Reason |
| --- | --- | --- |
| 1 | holds | No guard and no message; only cleaning invalidates (§1.1 of open-issues covers just that) |
| 2 | holds with corrections, **medium** | The card does say that the merged model is not used, and its "1 placed pass" is true but unnamed; a solid of the wrong side is visible. Not high |
| 3 | holds with corrections | "None visible = all" is documented in the code, but only for results made from all. The fix must also cover Smooth / Fill / Decimate and opened projects |
| 4 | holds | Rerun with a control: wrong map 41 × `Idle`, 0 points; right map 41 × `Tracking`, 26,405 points |
| 5 | holds with corrections | Keeping a window that fits is intended for a value the user set, not for another mode's default. The audit's run shows a hard limit, not the app's case |
| 6 | holds with corrections | "Waiting for markers" cannot appear in a continued pass with a model: it starts `Lost` and locating (`begin_locating`). "Calibrating" only without stored planes. "Move back" only for turntable passes in `NoSupport` |
| 7 | holds | Stop takes the tracker's full surface; the worker never reads the limit |
| 8 | holds | With a merged model alone `invalidate_results` returns before the toast |
| 9 | holds with corrections | **The proposed fix is wrong:** passing the window would cut surface that is captured today |
| 10 | holds with corrections | The refusal is deliberate and its question (Q4) is open: not a plain bug to remove |
| 11 | holds | The AI dialog's download buttons do read "Working…" while busy, which is part of a reason |
| 12 | holds | The wrong Save reason is reached by saving on close after deleting everything ("Nothing to save yet"); the card's own Save button is blocked before it |

**Run** (throwaway test in a scratch copy, removed): the two `scancraft-pipeline` checks. Finding 4 as above. Window,
Full-field HD, 30 frames: 250–500 mm 17,707 points, 200–350 mm 23,530, 200–270 mm 18,039, 50–90 mm 0. The simulator's
scene lies at 202–380 mm, so it does not show the loss beyond 350 mm.
**Only read:** everything in the app crate, including the two new findings. No window, no scanner.

### Final list, ranked by damage

| # | Severity | Finding | Was |
| --- | --- | --- | --- |
| 1 | high | Undo of a step made before a capture drops the pass captured since, or its new points | new |
| 2 | high | Merged model and mesh stay "current" after their passes changed | 1 |
| 3 | high | A second Reconstruct or export takes other passes than the first | 3 |
| 4 | medium | Make Solid does not say which pass it uses, which it leaves out, or that cleaning is lost | 2, was high |
| 5 | medium | The depth window stays behind when the mode or the pass changes | 5 |
| 6 | medium | "New points are not kept" is untrue; earlier passes use up the live view | 7 |
| 7 | medium | Aligning, resetting or scaling deletes the merged model without saying so | 8 |
| 8 | medium | Export replaces an existing file without asking; both PLY exports share one name | new |
| 9 | medium | Global Marker against a map that is not found: records nothing, says nothing | 4 |
| 10 | medium | Near and Far do nothing in the laser modes | 9 |
| 11 | medium | A continued pass gets the hints of the card's mode | 6 |
| 12 | low | Continue: the strip refuses what the browser allows, and contradicts itself | 10 |
| 13 | low | Grey buttons without a reason | 11 |
| 14 | low | Wrong labels and messages | 12 |

**1. High: Undo drops a newer pass.** `apps/scancraft/src/app.rs:3641` (`restore`), `:3676`, `:3683`; `:3026`
(new pass, no history step). A capture is no history step, but `restore` replaces the whole pass list with the
snapshot's.

- *New pass:* scan Pass 1, Plane Cut, scan Pass 2, Ctrl+Z. The button says "Undo Plane Cut" and the status "Undid
  Plane Cut", but Pass 2 is gone too. Redo brings it back only until the next change; after that only its raw
  recording is left on disk, if raw recording was on. A Redo after a new capture drops the new pass the same way.
- *Continue Pass:* undoing an older step puts the old points in the view, while the tracker keeps the new frames
  (`differs` compares only frames the snapshot knows). Reconstruct and Export then use the old points, Merge, Make
  Solid and Save the new ones.

Sure: certain from reading (every `history.push` / `record` call listed, none in the capture path; no test has a
capture followed by Undo; not in `docs/`). Smallest fix: record a step "Scan Pass N" when a new pass starts and drop
that step if the pass is not kept. In `restore`, let `differs` also be true when the tracker has frames the snapshot
does not know, so the existing `spawn_frames_job` takes the layer from the tracker.

**2. High: stale merged model and mesh.** `app.rs:4015`, `:3864`, `:3886`, `:2970`; `app_project.rs:845`, `:852`.
Delete Pass, Discard / Restore Frame, Continue, Include and Merge weight leave both as they are; Reconstruct and
Export go on using them and the dock says "aligned and merged". Sure: certain from reading. Smallest fix: call
`invalidate_after_cleaning` after the snapshot in the three functions that take one; for the others mark the result
as older than its passes.

**3. High: second Reconstruct takes other passes.** `app.rs:3477`, `:3494`, `:5671`. The mesh hides every pass, and
"nothing shown" then means all passes (or the hidden merged model), unaligned ones too. The label stays "Scan passes";
only the point count differs. Point Cloud PLY does the same. Sure: certain from reading. Smallest fix: keep the source
(pass ids or merged model) with the mesh and use it while nothing else is shown. It must be carried through Smooth,
Fill Holes and Decimate (each makes a new `MeshLayer`), and a mesh from an opened project has none: name the passes in
Input / Source there. Warn when several passes go in and not all are placed.

**4. Medium: Make Solid's input.** `app_project.rs:945`, `ui_panels.rs:1034`, `app.rs:5320`. (b) With Pass 2 shown and
unaligned, the solid is made of the hidden Pass 1; the card says only "1 placed pass". (a) Cleaning of the merged model
is not used. (c) Reconstruct applies the placed passes' marker sites to an unaligned input. Sure: certain from
reading; how often (c) cuts a wrong place is unknown. Smallest fix: name the passes used and left out, warn when the
merged model was cleaned, pass markers only when all input passes are placed.

**5. Medium: depth window.** `app.rs:2045`, `:2367`. Cross Lines to VCSEL Rapid keeps 200–350 mm (mode: 200–600);
to Full-field HD too when the exposure was changed; New Pass, Same Settings takes the card's window, exposure and gain.
The dock shows the window but not that it does not fit. Sure: certain from reading; that the window is a hard limit is
run. Smallest fix: when the window equals the outgoing mode's default, set the new mode's default and say so. Same
Settings: take the three values from the pass's last capture record; without a record keep the card's.

**6. Medium: point budget.** `app.rs:3448`, `ui_setup.rs:964`. The limit counts all passes, stops only the live
view, and the status says the points are lost. A user stops or rescans for nothing. Sure: certain from reading.
Smallest fix: count the running pass only and correct both texts.

**7. Medium: merged model deleted silently.** `app_project.rs:840`, `:1189`, `:1399`, `:2696`. Sure: certain from
reading; a comment in `invalidate_results` knows of the order, but the message is lost. Undo brings the model back.
Smallest fix: remove the four `self.merged = None` and call `invalidate_results(reason, true)`.

**8. Medium: export overwrites.** `app.rs:5439-5465`, `:4228-4246`; `model.rs:166`; `scancraft-io/src/ply.rs:20`,
`:65`. Export writes to the default name (the project's) without checking whether the file exists; only the Browse
dialog can ask. Point Cloud PLY and Mesh PLY have the same extension, so exporting one and then the other leaves only
the second, and both report success. Sure: certain from reading. Smallest fix: name the default cloud file
"<project> points.ply", and show "Replaces the existing file" in the card when the target exists.

**9. Medium: Global Marker without its map.** `ui_viewport.rs:2087`, `:2142`, `:2246`. Sure: run for the tracker, read
for the texts. Smallest fix: the hint "Waiting for the marker map · aim at four or more of its markers", also in
Full-field HD (text only, no change to when a frame is placed).

**10. Medium: Near and Far in the laser modes.** `ui_panels.rs:2374`, `ui_dock.rs:123`, `app.rs:2073`;
`scancraft-pipeline/src/lib.rs:1648`. Sure: certain from reading (`laser_depth` has no window parameter). Smallest fix:
disable the sliders with a reason and show the fixed 150–450 mm (Cross Lines + Color uses the window for its dots:
keep them there and say so). Do **not** pass the window on: its laser default is 200–350 mm, so surface now captured
at 150–200 and 350–450 mm would be lost.

**11. Medium: hints of the card's mode.** `ui_viewport.rs:534`, `ui_shell.rs:511`, `app.rs:5989`. With a Full-field card, a
continued laser + marker pass that is lost says "aim back at the scanned area", though only markers can place it; the
marker-group hints are missing, and so is "Move back" for a Hybrid turntable pass without a found turntable. Sure:
certain from reading. Smallest fix: use the active pass's `scan_config` while a capture runs.

**12. Low: Continue in the strip.** `ui_setup.rs:1357-1387`. Sure: certain from reading. The refusal is deliberate (comment
"R18, Q4") and Q4 is still open in the requirements, so the owner decides whether it goes. Smallest fix until then:
drop the line "Continue would use …", which contradicts the grey button.

**13. Low: grey buttons.** The table in finding 11. Sure: certain from reading. Smallest fix: the texts given there.

**14. Low: labels.** The list in finding 12. Sure: certain from reading. Smallest fix: as given there.
