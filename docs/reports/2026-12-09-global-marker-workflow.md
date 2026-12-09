# Global Marker workflow: marker maps captured, stored, and tracked against

Date: 2026-12-09. Branch `agent/global-markers` (from `origin/dev` `cad67bb`). Simulator only;
no scanner was used.
Related: [`docs/architecture/scan-modes.md`](../architecture/scan-modes.md) §4 item 5,
[`docs/protocol/markers.md`](../protocol/markers.md), [`docs/protocol/revo-marker-framework.md`](../protocol/revo-marker-framework.md).

The user noticed on 2026-12-09 that the app had no way to record the markers of a work area for
later scans (Revo Scan's "Global Markers"). Before this branch Global Marker tracking ran only
its first phase: a growing marker map, the same as Marker tracking. The library parts
(`refine_map`, phase 2 tracking) existed in `scancraft-markers` but nothing used them.

---

## 1. What the user gets

With **Global Marker** tracking chosen, the Scan card shows a **Marker map** section:

| Control | What it does |
| --- | --- |
| **Track against** (list) | The marker map Global Marker captures track against. "None · build one while capturing" keeps the old behaviour (a growing map). A map with fewer than 4 markers is greyed out with its reason. |
| note under it | The chosen map's summary ("14 markers · captured, 0.07 mm · passes captured now land in this map's frame, no alignment needed"), or the two steps when none is chosen. |
| **New map name** | Name for the next captured or imported map (empty: "Marker map 1", "Marker map 2", …). |
| **Capture Marker Map** | Step 1: a capture that keeps only the markers. No surface is computed or fused, no pass and no raw recording are kept. While it runs the section says "Capturing the marker map · N markers in M frames · Stop Capture refines and saves it". **Stop Capture** refines the map over every observation, saves it in the library and chooses it. |
| **Import Revo Markers…** | Revo Scan's `marker_framework.mkf` as a map (named after the Revo project folder, since the file is always called `marker_framework.mkf`). The dialog starts in Revo Scan's projects folder (`%APPDATA%\Revopoint\RevoScan6\Projects`) when it exists. |
| **Delete Marker Map…** | (Danger) Asks first, then deletes the chosen map from the library. Passes already tracked against it keep their copy. |

Step 2 is an ordinary **Start Capture** with Global Marker tracking and a chosen map, in any light
source that offers Global Marker tracking. The pass's world is the map's frame from its first
frame on:

- the first placed pass on a map becomes the reference (as any first pass);
- every later pass on the same map takes that pass's placement at once, shown as aligned by
  **Marker map** (`AlignMethod::MarkerMap`, saved as `"marker_map"`). Align is not needed; Align
  All and Refine still work on such passes as on any other.
- a pass on a map that no placed pass used starts unaligned, as before.

Wording: the glossary reserves **Frame** for a keyframe and avoids "recording" for captures, so
the user-facing name is **marker map** (not "marker frame" as in the task, and not Revo's
"global marker file"). Added to `docs/architecture/ui-wording.md`.

## 2. How it is built

| Layer | Change |
| --- | --- |
| `scancraft-markers::library` (new) | `StoredMarkerMap`: id, name, creation time, origin (`Captured` with frames and refine RMS, or `Imported` with the file name only, no path), and the `MarkerMap`. One JSON file per map (`<id>.markermap.json`), written through a temporary file; `list(dir)` skips unreadable files. `StoredMarkerMap::captured` refines a phase-1 tracker's map from its handles. |
| `scancraft-markers::global::refine_map` | Leaves out observations farther than max(0.3 mm, 4 × median residual) from their marker, from the second round on (§3). New report field `outliers`; markers with fewer than 2 kept observations are dropped. `GlobalMarkerSession::phase2_with` takes a map in memory. |
| `scancraft-slam::Tracker` | `has_model()`, and `follow_pose(hint)`: follow a fixed pose without any geometry (nothing aligned, fused or stored). |
| `scancraft-pipeline` | `PipelineOptions::global_markers: GlobalMarkerStep` = `Build` (default, as before), `CaptureMap`, or `Track(MarkerMap)`. `PassPipeline::markers_only` runs only the marker tracker (no depth source) for the map capture; `marker_handles()` gives the app the map and observations. A pass tracked against a map starts its model only on a **fixed** marker pose: a prior or a frame without markers would otherwise start a world of its own (`tracks_marker_map`, `run`). |
| app worker | `scan_worker(…, MarkerPlan)`: the step and a slot where the worker leaves the marker tracker's handles. |
| app (`app_marker_maps.rs`, new) | `MarkerMaps` (library folder `%LOCALAPPDATA%\ScanCraft\marker-maps`, list, choice, next name, running capture), `capture_marker_map`, `store_captured_marker_map` (at Stop, or when the stream ends by itself), `import_revo_markers`, `choose_marker_map`, `delete_marker_map`, placement of new passes on a map. |
| project | `PassMeta::marker_map: Option<Arc<StoredMarkerMap>>`, saved as `pass-<id>/marker_map.json` (a bundle classes it as core data, so it always travels). An opened project lists its maps even where the library lacks them. Replay of such a pass tracks against the saved map. |
| UI (`ui_marker_maps.rs`, new) | The Scan card section and the delete question; `PickPurpose::ImportMarkers`. |
| simulator | Offers Global Marker tracking (its marker stickers). `MockDevice::with_continuing_orbit()` (tests) lets each capture carry on round the scene where the previous one stopped, instead of starting again at frame 1. |

`--auto` steps (documented at the top of `dev.rs`): `markermap:dir:<folder>`,
`markermap:name:<text>`, `markermap:capture` (`stop` ends it), `markermap:use:<n|none>`,
`markermap:import:<mkf file>`, `markermap:delete`, `markermap:reload`.

## 3. Results on the simulator

Scene: the simulator's handheld orbit round the desk scene, 16 marker stickers on the turntable
top (static here), Full-field HD depth with the rectified IR pair. Truth: the map is matched to the
true sticker centres (Kabsch), which gives the map frame in the simulator's world; each pass pose
is compared with `MockDevice::scan_truth` mapped into that frame.

**Pipeline test** (`crates/scancraft-pipeline/tests/global_marker_map.rs`, 150 capture frames,
two passes of 41 frames each on another part of the orbit, fresh tracker each):

| | before the refine fix | after |
| --- | --- | --- |
| map against the true stickers | RMS 0.57 mm, worst 1.98 mm | RMS 0.064 mm, worst 0.12 mm (13 markers) |
| pass A, worst pose error | — | 0.23° / 0.97 mm, 41 of 41 tracked |
| pass B, worst pose error | — | 0.10° / 0.59 mm, 41 of 41 tracked |

**App test** (`app::tests::a_captured_marker_map_is_saved_reopened_and_two_global_marker_passes_land_in_its_frame`,
the real event loop, worker and simulator device): Capture Marker Map for ≥ 90 frames with
markers, Stop: no pass kept, "Desk saved · 14 markers, 0.07 mm RMS", map 0.058 mm RMS against the
true stickers. The library is opened again from its folder (same map back, byte for byte equal
after reading), chosen, and two captures of 25+ frames each, the scanner moving on between them:

| | alignment | worst pose error against the truth |
| --- | --- | --- |
| first pass | Reference | 0.34° / 1.13 mm (26 tracked frames) |
| second pass | Aligned by Marker map, same transform | 0.21° / 0.91 mm (26 tracked frames) |

Then the project is saved, the library folder deleted, and the project opened in another app:
both passes keep their map and placement, and the map is listed.

**Why the refinement needed the outlier rule.** On the simulator a partly hidden sticker measured
its centre up to 2.8 mm off (most observations 0.05–0.1 mm; diagnostic
`diag_marker_measurement_error`, ignored by default). One such observation added a marker in the
wrong place, and the plain average put several markers 1–2 mm off. With the rule the outliers are
left out (unit test `refinement_leaves_out_observations_millimetres_off`).

## 4. Not done, open

1. **No live scanner test.** The whole workflow ran on the simulator only. Next with the user: a
   POP 4 marker map of a board with stickers, then two passes of an object on it, and the
   distance between the passes where they overlap.
2. **Lost frames during a marker map capture.** In the simulator's handheld orbit about half the
   capture frames get only a prior (82 of 150 fixed in the pipeline test): a sticker that entered
   the growing map off its place keeps every nearby fit above the fixed limit until the
   refinement at the end. Dropping a second worst pair in the tracker fixed it (≥ 120 of 150)
   but broke `a_noisy_near_frame_does_not_hold_the_prediction_back`, a deliberate tracker rule,
   and would change Marker tracking on real recordings, so it is not in this branch. The map
   itself is not hurt (the frames that are fixed carry enough observations).
3. **Drift of the growing map at speed.** With the orbit at 0.02 rad a frame (1.7 times the
   simulator's default) the app-captured map drifted by up to 2.7 mm round the circle and took
   one sticker twice (two ids 3.7 mm apart); the refinement cannot join two ids or close a loop.
   A loop-closing merge of near-duplicate markers before refining would be the fix; until then
   the capture should be slow (the status line says to move round the area).
4. **Revo's Global Markers Library** (`%APPDATA%\Revopoint\RevoScan6\Projects\GlobalMarkerLibrary`)
   is a JSON index (`GlobalMarkerLibrary.revox`, `"global_markers": []` on this PC) and an empty
   `GlobalMarkers` folder: with no entry to look at, its entry format is unknown. Import takes the
   per-project `marker_framework.mkf`, whose layout is verified
   (`docs/protocol/revo-marker-framework.md`). Export to Revo is not built.
5. **Not seen with a real window yet beyond the `--auto` screenshots** (§5). Rename of a library
   map is not offered (the name is set before the capture or import).
6. Maps are per user, not shared between PCs; a project carries copies of the maps its passes
   used.

**Storage for the planned additions (open-issues §4.9).** Maps are named library entries with a
stable id (`<library>/<id>.markermap.json`), and each pass records the map it used (a full copy
with that id in `pass-<id>/marker_map.json`). Unknown fields are ignored on load, so optional
setup geometry (table, board, marker blocks) for the planned Clean subtraction can be added beside
the markers later.

## 5. Screenshots

One `--auto` run of the debug build on the simulator (1500 × 950 points; screenshots outside the
repository):

```
scancraft --mock --auto "size:1500,950,markermap:dir:<scratch>/lib,mode:FullFieldHd/GlobalMarker/General,
  stage:scan,markermap:name:Desk area,markermap:capture,wait:250,shot:…,stop,wait:60,shot:…,
  start,wait:120,stop,wait:40,shot:…,markermap:delete,wait:10,shot:…,quit"
```

- While the map is captured: the pass is called "Marker map capture", fuses no points, and the
  Scan card says "Capturing the marker map · 7 markers in 19 frames · Stop Capture refines and saves
  it". The camera inset shows the markers being tracked.
- After Stop: the status line says "Desk area saved · 6 markers, 0.07 mm RMS · Global Marker
  captures now track against it". "Track against" switches to the new map, and the next name is
  "Marker map 1". The empty capture pass is not kept.
- The next pass (Start, about 120 frames): 55 640 points, placed in the map's frame.
- Delete Marker Map… asks first. Delete is a red `Button::Danger` at the left and Cancel is at
  the right. The first run had Delete as the blue primary button; that is fixed. The modal's
  header icon is the app's general fallback (there is no warning icon in the set). The other
  prompts show the same fallback.
- In the 1500 × 950 window the card scrolls during a capture: the Stop Capture button stays
  visible and Import / Delete move below the fold.

Tests after the last change:

| Suite | Result |
| --- | --- |
| `scancraft-markers` | 51 passed |
| `scancraft-slam` | 31 passed |
| `scancraft-pipeline` | all passed, including `global_marker_map` (2 passed, 1 ignored diagnostic) |
| `scancraft-driver` | 37 passed |
| `scancraft-io` | 69 passed |
| `scancraft` (app) | 423 passed, 13 ignored |
