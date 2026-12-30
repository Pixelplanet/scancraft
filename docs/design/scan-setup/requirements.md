# Scan setup and pass flow: requirements

> **2026-12-11 layout amendment:** The Scan Setup modal layout was simplified in
> `docs/reports/scan-setup-redesign/proposal.md` to reduce clutter: **R1** (Scan mode first,
> Tracking / What you scan / Motion as quieter rows), **R2 / R9** (Motion inline; Detail, Record
> colour, Density folded into `More settings`), **R3 / R4** (fixed-slot dimmed chips/cards with
> 1-click reconcile and derived reason lines), **R5** (3-column Scan mode grid), **R7** (top
> `RECOMMENDED START` banner removed; replaced by `Default` tag + `Reset to Defaults`), **R8a**
> (always-open `About this mode` card replaced by labelled 1-line disclosure + tooltip), and
> **R12** (read-only Camera / AI Mask / Recording raw removed from the modal; they remain in Camera
> View, the Scan card, and Save Project).

Status: design only (2026-12-10, no code changed). Written for the user's rework of the Scan
stage's mode picker and the pass-by-pass scanning flow. Everything marked **[code]** was read in the
source of branch `agent/metro-check` (not run); **[doc]** comes from the named document;
**[H]** is a hypothesis. Wording follows `docs/architecture/ui-wording.md` (Pass, Capture, Title
Case commands, sentence-case notes). Revised 2026-12-10 after an independent review (12 findings, see
the revision list at the end).

## 0. Summary of the findings that shape the design

| # | Finding | Evidence |
| --- | --- | --- |
| F1 | The Scan card lists *Scan mode*, *Tracking*, *Object* as three dropdowns, in that order. A scan mode that does not fit the current tracking is greyed with a reason, but the user must already have picked the tracking to find out what to choose. The three help lines are one sentence each. | `ui_panels.rs::scan_body` 1610-1625, `mode_row` 1719, `scan_modes.rs` `light_help`/`tracking_help`/`object_help` |
| F2 | The Scan card is a floating card **280 pt wide** (`PROPERTIES_WIDTH`) in a window that is at least 1100 x 680. Revo-style large tiles do not fit in it. | `ui_panels.rs:104`, `main.rs:175` |
| F3 | **Continue Pass uses the card's current settings, not the pass's own.** `begin_capture` sends `self.scan_config.clone()` to the scanner also when `continue_pass` is set; the pass's tracker is kept. A user who changes the mode and then clicks Continue Pass gets a pass that mixes two modes, against rule 1 of `scan-sessions.md` §2 ("one pass = one scan mode"). Only the card's lock while a capture runs protects the choice. Also, `meta.scan_config` (weight, pitch, summary) stays the *first* session's config while `capture.json` stores one `scan_config` per segment (`CaptureSegment`), so an existing project may already hold a mixed-mode pass. `continue_scan` checks no device either: the pass's mode may not be startable on the connected scanner or link. | `app.rs:1623-1629`, `1657`, `2069-2092`, `capture.rs` |
| F4 | The mode vocabulary is closed enums with Revo's numbers (`LightSource` 7, `TrackingMode` 4, `ObjectType` 9), their labels are hard-coded in the driver crate, and the explanation texts are hard-coded in the **app** (`scan_modes.rs`), written for POP 4. A driver for another scanner can only choose among these names; it cannot name its own modes, explain them, or declare a requirement (markers, spray). | `crates/scancraft-driver/src/modes.rs`, `apps/scancraft/src/scan_modes.rs` |
| F5 | The compatibility matrix is a flat list of `(light, tracking, object)` triples; the "why not" text is derived in the app by string-building from that list ("Cross Lines needs Marker, Global Marker or Color tracking"). Reasons of the kind "needs markers on the object" or "not over USB yet" exist only as `NotImplemented(String)` of one *mode*, not of a *combination*. | `scan_modes.rs::options`, `ModeSupport` |
| F6 | There is no "recently used" and no preset. The previous choice survives only as `app.scan_config` of the running app. The first start after opening a project begins from the defaults (Full-field HD, Feature, Normal). | `types.rs::ScanConfig::default`, `app.rs::mode_choice` |
| F7 | `Space` starts a capture at once with whatever the card holds (and stops a running one). Any rework must keep it from starting a pass with unseen settings. | `main.rs:335-366` |
| F8 | Saved projects store `ScanConfig` as JSON with the enum **variant names** (`"light": "FullFieldHd"`). The names are the compatibility surface. | `project.rs::scan_config_json` 869 (writes the struct), `project.rs:1078` (reads with `serde_json::from_value(..).unwrap_or_default()`: an unparsable `scan_config` becomes the default silently). The `scancraft-io` fixture holds `scan_config` as a plain `Value`; it is not the compatibility surface. |
| F9 | **`ScanConfig.light` is not a label: it decides what the host does with the frames.** `pipeline_with` picks the depth source by `light` (on-device depth, laser triangulation, host stereo; any other value gives "no depth source for ... yet"); `light` also decides the laser-power slider (`ui_panels.rs:2395`), the pose-led tracking pill wording (`project.rs:395`, `ui_viewport.rs:1351,1415`), Clean's laser handling (`app_clean.rs:18-24`), the merge weight (`project.rs:383`) and `camera_control(light)` (`app.rs:1948`). `scan_modes::preset` calls `scancraft_driver_revopoint::modes::full_field_preset` directly, and `apply_preset` writes POP 4 exposure 3000 µs and a 250-500 mm window for any scanner whose `light` is `FullFieldHd`. A driver-neutral mode model that only adds names and texts leaves all of this keyed on the Revo enum. | `scancraft-pipeline/src/lib.rs:803-815`, `scan_modes.rs:202-207`, `app.rs:1585-1595`, `adding-a-scanner.md` §3.7 |
| F10 | **"Shiny / Metallic" can never be chosen today.** `pop4_modes()` marks `Reflective` as `NotImplemented("Only with the blue laser lines")`, so `options()` greys it for every light source and `can_scan` is false for every combination, although `combinations` lists it with the laser lines. This is a defect to fix (the condition belongs in a combination rule), not a working function. | `revopoint/modes.rs:59-65,92`, `scancraft-driver/src/modes.rs:172` |
| F11 | `reconcile` runs **only on connect** (`app.rs:2019`); the dropdowns just set the field and show a block (`set_mode_choice`). Its tie-break is list order (Full-field, then Feature ...): Full-field/Feature/Dark → Marker gives Full-field/Marker/General and silently drops Dark. `apply_preset` also resets exposure, gain, window and the override whenever light or object changes. | `scan_modes.rs:140-160`, `app.rs:1573-1595` |

## 1. Users and situations

| Persona | Situation | Questions at the moment of choosing | What they need from the picker |
| --- | --- | --- | --- |
| **First-time user** | Just connected a POP 4 (or the simulator), has a part on the desk and Revo Scan's four tracking names mean nothing yet. | What am I scanning and how big? Can the scanner see it without stickers? Is it shiny or dark? Do I have to prepare it (marker stickers, spray, a turntable)? Which is the "just works" choice? | A recommendation on top ("Start here: Feature + Full-field HD, no stickers"), every option says in plain words what it is for and what it needs, and greys itself out with the reason. No term that is not explained on the same screen. |
| **Experienced user, rescanning** | Has scanned this kind of part before, wants the same setup as last time or one change (Dark instead of Normal, 0.3 mm instead of 0.5). | Same as last time? Which setting did I use on that pass? | One click "Same as last pass" / a recent list; the full list one step away; changing one value keeps the rest. |
| **Project with several passes** | Pass 1 is the overall shape with Cross Lines; next a detail (a groove) with Single Line; later the underside after flipping the part. | Does the next pass keep the object in place (Same position) or not (Object moved)? Which mode for this area? Can I add to pass 2 instead of starting pass 3? How did pass 1 go (tracking lost, points)? | After Stop: three clear next steps (continue / new pass same settings / new pass other settings), each pass shows what it was captured with, and the choices for the next pass start from the last pass. |
| **Careful user with a hard part** (shiny metal, black plastic, deep hole, large object) | Knows the material, not the scanner's vocabulary. | Which mode copes with this surface? What do I put on the part? | Ask by *problem* as well as by *mode*: the object type tiles carry "use with" hints; a mode tile says "good for shiny/dark surfaces". |
| **Other-scanner user** | A scanner whose driver is not Revopoint's. | Which modes does *my* scanner have? | The same screen, filled from the driver; no POP 4 word appears. |

## 2. Inventory of what the Scan stage offers today

Nothing in this table may be lost in the rework; the right column says where each function lives
in the new design (section 3 gives the requirement numbers).

| Function | Where it is today | Behaviour | In the new design |
| --- | --- | --- | --- |
| Scan mode (light source) | Scan card dropdown `scan_mode`; `scan_modes::options().lights`; `app.set_mode_choice` | Revo's order; unsupported hidden, not-implemented/invalid greyed with reason; changing it re-applies the preset (exposure, gain, depth window) | Second row of tiles (R1-R3) |
| Tracking mode | dropdown `tracking_mode` | same; Global Marker adds the Marker map section | First row of tiles |
| Object type (preset) | dropdown `object_type` | exposure/gain/depth window preset per (light, object); changing it re-applies the preset. **Shiny / Metallic is greyed for every combination today (F10).** | Third row, "What are you scanning?" (R4) |
| One-line help per option | `light_help`, `tracking_help`, `object_help` under each dropdown | one sentence, POP 4 wording, app side | Driver-supplied descriptions (R5-R8, section 4) |
| Reason when blocked | `mode_blocked()` status line under the rows; `begin_capture` refuses with "Cannot start: ..." | derived from the combination list | Shown on the greyed tile, plus the status line (R3) |
| Point pitch (accuracy) | Scan card, segmented 0.3 / 0.5 / 1.0 mm → `ScanConfig::accuracy` (`AccuracyPreset`) | host-side fusion spacing; High Detail also changes the Reconstruct start for laser passes (`802d980`) | "Detail" row (R9) |
| Motion | Scan card dropdown: Handheld / Turntable, continuous / Turntable, step → `ScanConfig::turntable_mode` | switches the `TurntableFilter` (table + background removed before tracking), sets the tracking basis (Scene / Object, `worker.rs:483`) and the turntable region in `capture.json` (`capture.rs:361`); no scanner control. Not the same as the **Auto Turntable** scan mode (scanner-driven, greyed "Bluetooth not implemented"): Motion = Turntable is a manual turntable the software only filters for | "Detail and Motion" row (R9); the two are explained apart (section 5.2 and R9) |
| Camera: exposure, gain | summary row "Camera" in the card; sliders in the camera inset (`ui_panels.rs::camera_controls` 2363); read-only "Automatic"/"Preset" where the driver says so (`CameraControl`) | live, next-start or preset-only per light source and link; "Changed from the preset. Reset" | Stay in the camera view; summary line in the setup (R12) |
| Laser power | slider in the camera inset, only for Cross Lines / Single Line | `DeviceParam::LaserPower`, also live | stays in the camera view; shown only for modes that have it (driver-reported setting) |
| Depth window (Near / Far) | camera inset sliders; summary in card; disabled while capturing | `Settings::min_mm/max_mm` | stays; default from the mode's recommended distance (R10) |
| Density budget | Scan card section "Density", slider 0.5-10 M points | stops adding points at the budget (`point_budget`) | Advanced section |
| Colour texture | no control; set on connect: `color_texture = has_rgb` (`app.rs:2025`); implied by Color tracking | records the RGB stream for texture/splats | Visible toggle "Record colour" (R11), default as today |
| Live AI mask | Scan card section "AI Mask (Experimental)" `ui_ai.rs::scan_live_ai_controls` (and `ui_ai.rs:475-580`) | install models, "Capture only the locked object", trim edge, Scene (scanner moves / object moves / automatic) rows, Reset Mask, "Held back" HUD, click / box prompts in the Colour view | Stays a section with all of these; listed in the setup summary when on (R12) |
| Marker map (Global Marker) | `ui_marker_maps.rs::marker_map_section`, only when tracking = Global Marker | Track against (library) with the entry **"None · build one while capturing"** (`NO_MAP_LABEL`, `GlobalMarkerStep::Build`: a growing map, surface fused as in Marker tracking; the path every live Global Marker run so far used, HID §7), Capture Marker Map (creates **no pass**, records no raw: `app.rs:1645`, `app_marker_maps.rs:147`), Import Revo Markers…, new map name, **Delete Marker Map…** with its confirmation (`ui_marker_maps.rs:100-135`) | Becomes step 1 / step 2 of the Global Marker tile; the "build while capturing" option and the delete function stay (R13) |
| Next pass: Object moved / Same position | Scan card row "Next pass", only when a pass is already placed → `app.next_start` | Same position seeds the tracker from placed passes and starts "Locating"; Global Marker passes ignore it (map frame) | Part of the pass flow (R15-R17) |
| Start / Stop / Pause / Resume | ribbon group Capture (`ui_shell.rs` 664-695), bottom button `capture_button`, `Space` | Start = new pass; Pause freezes adding points | kept (Start Capture / Stop Capture, Continue Pass as today); the setup summary sits above Start Capture (R15) |
| Continue Pass | pass row context menu and pass properties card button (`ui_panels.rs` 299, 2321) | capture into the same pass and tracker, from its last kept frame; refused for cleaned/imported passes | Offered right after Stop and in the pass list (R16); must use the pass's own settings (R18) |
| Live Preview, Camera Inset | ribbon group Aim | preview without capturing; inset with exposure sliders | unchanged; preview uses the chosen mode |
| Import Scan / Add Project / Clear All | ribbon groups Add Passes, Session | add passes from files/projects, clear | unchanged (not setup) |
| Record raw streams | Save Project card checkbox (`ui_panels.rs:1005`), `prefs.record_raw` (default on) | writes `pass-<id>/raw.bin` etc. | unchanged place; one line in the summary ("Recording raw: on") |
| Project notes | Save Project card | free text | unchanged |
| Tracking pill / status | viewport pill (`ui_viewport.rs:1419`), status bar `ui_shell.rs:528` | "Tracking lost · aim back at ...", "Slow down" | unchanged; see R20 |
| Per-pass facts | `PassMeta`: `scan_config`, `device`, `start`, `marker_map`, `capture` record (`capture.json`, one `scan_config` per segment), `weight` by light source (`default_weight`) | fixed for the pass (but see F3 for continued passes) | shown in the pass list (R19) |
| Other `ScanConfig` fields | `fps`, `rgb_exposure_us`, `rgb_gain` (no control in the card today), `point_budget`, `camera_override` | read by the pipeline / driver | stay as they are; named in the summary only when changed from the default |
| Connect-time behaviour | `app.rs:2017-2025`: `reconcile` of the choice, `color_texture = has_rgb`, Near/Far widened to the device's range, `apply_preset` | runs once per connection | stays; the picker's defaults come from it (R23) |
| While a pass is captured in its own frame | `hidden_for_capture` (`app.rs:883`, `2677`): the other passes are hidden during the capture and restored after | viewport only | unchanged |
| Position fallback and calibration pill | Locating → Unaligned toast when seeding a same-position start fails (`app.rs`); "Calibrating the laser lines · sweep slowly over the markers" pill (`ui_viewport.rs:1415`) | live feedback | unchanged; the pass strip shows the fallback (R17) |
| Scripted use | `--auto` steps `same`, `moved`, `continue...`, scan steps (`dev.rs`) | tests and screenshots | must keep working (R23) |
| Depth source and processing per mode | `scancraft_pipeline::pipeline_with` matches on `config.light` (F9); `camera_control(light)`; `default_weight(light)`; Clean's laser handling | host-side processing the mode needs | moves to a driver-reported processing declaration per scan mode (R29, section 4.2) |
| Simulator | `--mock`, `--mock-modes pop4`; the mock reports its own table or the POP 4's | see R22 | |

## 3. Requirements

Priority: **M** = must, **S** = should, **C** = could. Each requirement is written to be checked by
a test or a screenshot. Staging (section 7) says which requirements belong to which step; the
priorities below are for the whole rework, not for one step.

### 3.1 Order and layout

| # | P | Requirement | Check |
| --- | --- | --- | --- |
| R1 | M | The picker asks in this order: **1 Tracking** (how are frames joined), **2 Scan mode** (how the surface is measured), **3 What you scan** (object preset), **4 Detail and setup**, **5 Extras**. A later row only offers what fits the earlier ones. Tracking first is the order of the constraint (laser lines and Shiny exist only with Marker / Global Marker / Color), but a user who knows the material and not the tracking must be able to start from row 3: the **Shiny** and **Dark** tiles say what they force ("Shiny / metal: laser lines, needs Marker or Color tracking") and choosing one offers the fitting tracking (R3). | Screenshot; test that rows 2-3 are built from the tracking chosen in row 1; test that choosing Shiny with Feature tracking offers the switch. |
| R2 | M | Changing tracking, scan mode or object keeps the other two when they still fit. Otherwise it moves to the **nearest valid** combination and says so in one line ("Scan mode changed to Full-field HD: Cross Lines needs markers"). *Nearest valid* is defined: keep the field the user just changed; then keep as many of the other fields as possible; among ties prefer the combination with the fewest changed *fields the user set explicitly* (object before scan mode), then the driver's list order. Today `reconcile` runs only on connect and breaks ties by list order (F11), so the dropdowns do not move anything; this is new behaviour. Pitch, motion and extras never reset. The camera values (exposure, gain, window) follow the preset only while the user has not changed them (`camera_override`); when they have, the status line says so ("Exposure kept; Reset applies the preset"). | Unit test on a new `reconcile_after_change(changed_field)`; test: Full-field/Feature/Dark → Marker keeps the scan mode and gives General with a message naming Dark; test: a user-set exposure survives a tracking change. |
| R3 | M | An option that does not fit stays visible and greyed, with the reason on the tile itself (one line, not only a tooltip): the exact condition ("Needs Marker, Global Marker or Color tracking"), or why it is unavailable ("Not over USB yet: connect over Wi-Fi", "Not built yet"). Options the hardware does not have at all are hidden. Clicking a greyed tile does nothing but offers the fix when there is one ("Switch tracking to Marker"). The fix is **one** concrete change: the first tracker of the rule's `Requires` list that is available on this scanner and link (list order is the driver's preference; for Cross Lines: Marker, then Global Marker, then Color); if the rule names a scan-mode or preset requirement the fix switches that instead. A rule with no fix shows the reason only. | Test with the POP 4 table: every greyed tile has a reason, none is empty; test: the offered fix, applied, makes the tile enabled. |
| R4 | M | Row 3 is phrased by what the user scans ("Everyday object", "Dark / black", "Shiny / metal", "Face", "Outdoor") and each says what changes (exposure, range, the laser used). Values come from the driver. The Shiny tile must be selectable where the lasers are (today it never is, F10: the fix is to express "only with the laser lines" as a combination rule instead of marking the preset `NotImplemented`). | Labels from the driver; screenshot; test: with Cross Lines + Marker the Shiny preset can start (`can_scan` true) and with Full-field it is greyed with the rule's reason. |
| R5 | M | The setup works in the card's 280 pt width **or** moves to a wider surface (open question Q1). Whichever is chosen, at the 1100 x 680 minimum window no text is cut and no tile overlaps; tile grids wrap (4 per row wide, 2 per row narrow, 1 per row in the card). Measurable: at 1100 x 680 and 1440 x 900, with the longest POP 4 label and reason, no text is clipped (measured with the real font, as UI round 3 did) and no two tile rects intersect. | Screenshots at 1100 x 680 and 1440 x 900 plus a headless layout test of the tile grid. |
| R6 | S | One-line **summary** of the whole choice always visible above Start Capture: "Cross Lines · Marker tracking · Dark · 0.3 mm · handheld". It is the text used for pass names/tooltips (R19). | Test string for the POP 4 combinations. |
| R7 | S | The first time (no pass yet, no recent setup) the picker marks a **recommended start** supplied by the driver and explains it in one sentence. | Test: the template driver without a recommendation shows none. |

### 3.2 What each tile explains

| # | P | Requirement | Check |
| --- | --- | --- | --- |
| R8 | M | Every tracking mode, scan mode and object type shows, from the driver, at least: **name, one-line "use for", "needs"** (marker stickers, spray, turntable, colour camera, a prior marker map, a calibration sweep) and its **availability reason**. The tile shows name, icon and "use for". | Driver conformance check: every offered option has a non-empty name and "use for". |
| R8a | S | The long fields: **"avoid when", speed and detail (a 3-step scale each, plus the measured number when there is one), typical working distance (mm)**, in a tooltip and an "About this mode" panel under the row. Every number or claim in them has a source in the repo docs (section 5 rule); they may be empty for other drivers. | Content review against `scan-modes.md`; conformance check allows empty long fields. |
| R9 | M | **Detail** is one row: point pitch (0.3 / 0.5 / 1.0 mm today) with a words line ("0.3 mm: finest, more points and memory; the sensor noise is about 0.25 mm, finer helps nothing"). **Motion** is one row: Handheld / Turntable (continuous, step) with a line on what it changes (turntable: table and background removed before tracking, the tracking basis becomes the object, no scanner control) and one line that this is a manual turntable, not the scanner's own **Auto Turntable** scan mode (greyed). The two rows are called "Detail and Motion"; "Scan Setup" is the name of the whole choice and of its dialog (Q1). | Screenshot. |
| R10 | S | The **working distance** of the chosen mode (driver-reported, e.g. 250-500 mm, laser lines 200-350 mm) is shown as text and sets the depth window defaults the way presets do today. The **distance shown is the one the pipeline uses**: VCSEL Rapid is clamped to 200-600 mm (`VCSEL_RANGE_MM`, `0x707 200 600` at start), although Revo's table says 300-800 (`modes.md`); the tile shows 200-600 with the note "Revo Scan lists up to 800". A user-changed window is kept when the mode changes only if it still lies inside the new mode's range; otherwise it resets and says so. | Test of `apply_preset` replacement; test that the shown VCSEL range equals the one `pipeline_with` uses. |
| R11 | S | **Record colour** is a visible toggle where the scanner has an RGB camera (today an invisible default). Tracking = Color forces it on and says why; Colour recording changes nothing else, except that Hybrid HD + Feature on a turntable also reads the turn from the pictures (since 2026-12-30). | Test with and without RGB camera. |
| R12 | M | Extras (Camera, AI Mask, Density, Marker map) stay reachable, collapsed by default except those that apply to the chosen tracking; the summary (R6) lists the ones that are on ("AI mask on"). Camera sliders stay in the camera view. | Screenshot; no function of section 2 is unreachable. |
| R13 | M | Global Marker is shown as the two-step flow it is: step 1 **Capture Marker Map** (or Import Revo Markers…), step 2 **Scan the object** against the chosen map; the tile's "needs" line says so. The existing **"None · build one while capturing"** choice stays as a visible, explained option of step 2 ("One-step: the map grows while you scan, as Revo Scan does; every live Global Marker run so far used it, the two-step flow is simulator-tested only"): it is a documented function (`ui_marker_maps.rs:14`, `GlobalMarkerStep::Build`), not a defect, and it is the only path verified on a scanner. What is a defect is that the choice is made silently (today Start Capture with Global Marker and no chosen map runs `MarkerPlan::default()` = `Build`, `app_marker_maps.rs:179-181`, with no word on screen). So: Start Capture with Global Marker shows which of the three it will do (a chosen map: "Tracks against map X"; "No map: builds one while capturing"; a marker map capture), and the "No map" start asks no question. **Delete Marker Map…** with its confirmation stays. A **marker map capture creates no pass**; after its Stop the pass strip (R16) shows the map's result instead (name, markers kept, refine RMS before and after, "Scan the Object" as the next action, "Capture Again"), and a map with too few markers says so as today. | App test with the simulator: a start without a chosen map says "builds one while capturing"; a start with a chosen usable map tracks against it; after a map capture the strip shows the map, no pass is added. |

### 3.3 Recent setups and quick start

| # | P | Requirement | Check |
| --- | --- | --- | --- |
| R14 | S | **Recent setups**: the last 5 distinct (scan mode, tracking, object, pitch, motion, colour) per scanner model, kept in the user's preferences (like `prefs.record_raw`, not in the project). Each entry reads as the R6 summary; one click fills the picker, a second click (or Start) begins. Entries the connected scanner cannot run now are shown greyed with the reason. | Unit test: dedupe, order, cap, other-model entries hidden. |
| R14a | C | **Quick New Scan** (Revo's name for it): a card with the most recent setup and a Start button next to the full picker, so a repeat scan is one click. | Screenshot. |
| R14b | C | The user can pin ("Keep") a recent setup under a name; kept setups are listed first. | |

### 3.4 Pass flow

| # | P | Requirement | Check |
| --- | --- | --- | --- |
| R15 | M | **Start Capture** (today's name; no new "Start Pass" button, see R26) begins a new pass with the setup shown, the summary (R6) above it. `Space` starts a capture only when the setup is valid (as `mode_blocked` decides) and says why when not. Whether `Space` may start the *first* capture after opening a project without showing the setup is open (Q6); until decided it keeps today's behaviour. After a Stop, `Space` starts a new pass as today (`start_scan` clears `continue_pass`) and uses the setup of the pass just captured (R23); the pass strip (R16) does not change that, it only adds the other two ways. | Test: `Space` with a blocked setup shows the reason; with a valid one starts a new pass with the last pass's setup. |
| R15a | S | The first capture in a session with no earlier pass and no recent setup shows the setup (summary and recommended start, R7) before it starts; later captures start at once. (Resolves Q6 in the way I propose; the user decides.) | Test per case. |
| R16 | M | After Stop the Scan card shows a **pass strip** for the pass just captured: name, frames, points, share of lost frames, and exactly these actions: **Continue This Pass**, **New Pass, Same Settings**, **New Pass, Other Settings…**. Continue is disabled with a reason for imported or cleaned passes (as today), and, when the pass's own scan mode cannot be started on the connected scanner and link (R18), for that reason. It also says when the position can no longer be trusted: a continue is allowed only while the object has not moved (`scan-sessions.md` §2 rule 2; the strip shows "Continue only if the object has not moved"). The same three actions are reachable from the pass in the browser. After a Marker Map capture the strip shows the map instead (R13). | App test with the simulator: each action leads to the expected capture. |
| R17 | M | A new pass asks (once, with the last answer preselected) **where the object is**: *Same position* (placed straight onto the project; the pass starts "Locating") or *Object moved* (own frame, aligned afterwards). Global Marker passes against a map need no answer (the map is the frame); the first pass of a project needs none. Today this is a separate row that exists only once a pass is placed; it moves into the start of a new pass. If a Same-position start cannot seed within a few seconds the pass falls back to Unaligned (`scan-sessions.md` §2 rule 3, today a toast): the strip says "Not placed: Align it" in that case. | Test per branch; Global Marker skips; test of the fallback text. |
| R18 | M | **Continue This Pass uses the pass's own settings** (F3), whatever the setup shows. Which fields are fixed and which stay adjustable (proposal, confirm in Q4; `scan-sessions.md` §2 rules 1 and 2 cover only part of it): **fixed for the pass** = scan mode, tracking, object preset, colour on/off (rule 1), plus **Motion** (it changes the tracking basis and the turntable filter) and **Detail / pitch** (the pass's fusion map is built at it); **adjustable inside the pass** = exposure, gain, depth window, laser power (rule 2), density budget, Pause / Resume. A continue sends the pass's fixed fields and the *current* adjustable ones. If the setup differs in a fixed field, the strip says "Continues with Pass 2's settings (Cross Lines · Marker)" and offers "New Pass, Other Settings…" instead. **A continue also needs the pass's own mode to be startable now**: the same scanner (device identity, `PassMeta.device`; calibrations and laser planes are per scanner) and a link that offers the mode (e.g. no Cross Lines over USB without HID, `NO_HID_REASON`); otherwise Continue is disabled with that reason. `mode_blocked()` is evaluated on the pass's config, not the card's. A continue never mixes modes. **Existing projects**: `meta.scan_config` stays the first segment's config and is shown as such; a pass whose `capture.json` segments disagree is labelled "Mixed settings (captured before 2026-12)" with the segments listed, never silently normalised. | Regression test for F3: change the mode, continue, the capture's `ScanConfig` equals the pass's in its fixed fields; test: a continue on another device or an unavailable link is refused with the reason; test: a fixture pass with two differing segments shows the "Mixed" label. |
| R19 | M | A pass shows what it was captured with (the R6 summary) in the browser tooltip, its properties card and the capture record, and how its position was set (reference / same position / object moved / marker map). Exposure, gain and depth window changes inside a pass stay events in its capture record. For a continued pass the summary is the *first* segment's (the pass's fixed fields never change after R18), with the adjustable values of each segment in the capture record. | Screenshot of the properties card; for a pass of one segment the summary equals `capture.json`'s `scan_config`; for a continued pass the fixed fields of every segment equal the summary. |
| R20 | M | **While scanning** the setup is read-only (one summary line with a "Stop to change" reason on each control, as the dropdowns do today) and the screen shows: tracking state pill (existing wording), frame rate, points, pass name, the camera view with exposure/laser controls that the driver reports as live, Pause / Stop. | Screenshot during a simulator capture. |
| R21 | S | **Other settings** for the next pass starts from the last pass's setup with the *scan mode* row focused (typical case: fast Cross Lines for the shape, then Single Line for a detail), and tells which combinations keep Same position possible ("Single Line needs markers: the object must carry them"). | Flow test with the simulator table of the POP 4. |
| R21a | C | A guided "plan" (shape pass, then detail pass) that creates the passes in order. | |

### 3.5 Defaults, devices, keyboard, wording

| # | P | Requirement | Check |
| --- | --- | --- | --- |
| R22 | M | **No scanner connected:** the picker is shown with a note ("Connect a scanner to see what it offers"), tiles are not judged (as `options(None, ..)` does today), Start is disabled with the reason. **Simulator:** it reports its own mode table (`MockDriver`), the picker is built from it exactly as for a real scanner; a simulator built with `--mock-modes pop4` shows the POP 4's. The picker never reads POP 4 knowledge from the app. **This is not true today** and is a migration list, not a statement: `scan_modes::preset` calls `scancraft_driver_revopoint` directly, `apply_preset` writes POP 4 numbers for any `FullFieldHd`, `pipeline_with` matches on `light`, `camera_control(light)` and `default_weight(light)` are keyed on the Revo enum (F9). Each of these moves to a driver-reported value (R29, section 4.3). | Test with the mock table and with `None`; test: a mock scanner whose only mode is a made-up one gets no POP 4 exposure, window or depth source. |
| R23 | M | **Defaults** come from the driver's recommended start (R7); without one the first available combination (today `reconcile`). A reopened project starts from its last pass's setup (its fixed fields, R18), not from the defaults. | Test: open a project whose last pass is Single Line → picker shows it. |
| R24 | S | Keyboard: tiles are a roving-focus group (arrow keys move, Enter/Space chooses, never starts a capture); Tab order follows R1; `Space` outside the picker keeps its start/stop meaning (R15); Esc closes an open modal setup. Checkable: an `--auto` step sequence (focus, arrow ×2, Enter) chooses the third tile and starts nothing; `Space` in a focused tile chooses it and does not start a capture. | `--auto` steps and a headless key-event test. |
| R25 | M | Saved projects open unchanged and new projects open in older builds (F8, section 4.5): the saved `ScanConfig` fields keep their names and values; every new field has its **own** `#[serde(default)]` (`ScanConfig` has no struct-level default, and the app reads it with `unwrap_or_default()`: one unparsable field would turn the whole config into the default silently). A newer project re-saved by an older build loses the new ids and keeps the placeholder `light` (section 4.5); the app says so when it opens such a pass ("Mode names from the project file; this build does not know scan mode `xyz`"). | Round-trip test with a fixture project from `dev`; test: a config with an unknown extra field and a config missing the new fields both parse to the same pass summary. |
| R26 | M | Wording: tiles and the summary use the vendor's own names (Full-field HD, Cross Lines, ...) from the driver; the buttons keep today's names (**Start Capture, Stop Capture, Continue Pass**, plus the strip's **Continue This Pass**, **New Pass, Same Settings**, **New Pass, Other Settings…**); "Setup" is not a bare noun for three things: **Scan Setup** = the whole choice and its dialog, **Detail and Motion** = the row; descriptions are plain, short, no firmware or protocol words ("fmt", "DSP"), no "scan" for "pass", Title Case on buttons, sentence case on notes, every greyed control says why in a tooltip *and* on the tile (R3). New terms go in `ui-wording.md` §3 (Tracking, Scan mode, Scan Setup, Quick New Scan, Recent setups). | A scripted check: every label and note text of the picker passes the wording lint rules that exist (no banned word list match: fmt, DSP, firmware, "scan" for a pass) and a review against `ui-wording.md`. |
| R27 | M | `--auto` script steps used by tests keep working (`same`, `moved`, mode steps in `dev.rs`) and gain steps for tile choice and the pass strip. | `cargo test -p scancraft` still passes. |
| R28 | S | Where a recommendation is tied to a measured limit (e.g. "not handheld-tested", "not over USB yet") the tile says so in the short "avoid when" text, never hides the mode. Honest status beats a clean look. Checkable: each "Status" cell of section 5 cites its source document and the tile text contains no claim stronger than the cited line (a content table in the driver's tests lists text id → source). | Content review (section 5) and the source table. |
| R29 | M | Every scan mode a driver reports **declares what the host must do with its frames**: processing kind (on-device depth / host stereo / line triangulation / none yet), the camera values of each preset (exposure, gain, depth window), its accuracy rank for the merge weight, its camera-control kind per link, and whether it has a laser-power setting. A mode with an undeclared processing kind is shown as "Not available yet" and cannot start (as `pipeline_with` refuses an unknown `light` today). The app and the pipeline choose depth source, slider set, weight, tracking-pill wording and Clean's laser handling from these declarations, never from `light`. | Test: a made-up mode with `HostStereo` gets the stereo depth source; one without a declaration is refused with a reason; no `match config.light` remains outside the Revopoint driver (grep check in the test). |

## 4. Driver-neutral model

### 4.1 What is wrong with the current types

| Today | Problem for other scanners |
| --- | --- |
| `LightSource`, `TrackingMode`, `ObjectType` closed enums, Revo numeric values, labels in the driver crate | A scanner with "Wide Field", "Fine Mode" or "Aperture Priority" cannot say so. Mapping onto the nearest Revo name misleads (a lidar scanner's "Feature" tracking is not Revo's). |
| Descriptions in `apps/scancraft/src/scan_modes.rs` | The app knows POP 4 text; a new driver gets none, or the wrong one. |
| Combination = list of triples | Cannot give a reason per rule; scales as the product of the three lists; cannot say "needs markers". |
| `Availability::NotImplemented(String)` on one mode | A reason that depends on the link (USB) or on a partner (Cross Lines only with markers) has to be string-built in the app. |
| No requirements, no distance, no speed/detail | The new tiles have nothing to show. |
| `ScanConfig.light` selects the depth source, laser-power slider, tracking-pill wording, Clean's laser handling, merge weight and camera control; `scan_modes::preset` calls the Revopoint crate (F9) | Names and texts alone are not enough: a foreign mode carrying a placeholder `light` would get Full-field's on-device depth path, weight 2.0 and POP 4 exposure / window. The model needs a per-mode **processing declaration** (R29). |
| Tracking is "host-side in ScanCraft" (adding-a-scanner §3.3) | Correct: tracking modes are *ScanCraft's* algorithms (Feature = ICP, Marker, Global Marker, Color). A driver does not invent tracking modes; it says which of them its frames support. Only scan modes (and presets) are vendor-specific. |

### 4.2 The picker model

Two layers. **Tracking** stays ScanCraft's vocabulary (the four trackers exist in
`scancraft-slam` / `scancraft-markers`; a new tracker is a new ScanCraft feature). **Scan modes and
object presets** become driver-defined records with stable string ids.

```text
ScanModeCatalog (reported in ScannerCapabilities, replaces ModeSupport's 3 lists)
  scan_modes:   Vec<ScanModeInfo>
  tracking:     Vec<TrackingInfo>          // ScanCraft trackers + this scanner's view of them
  presets:      Vec<PresetInfo>            // object types / materials
  rules:        Vec<ComboRule>             // compatibility with reasons
  recommended:  Option<SetupRef>           // "start here"
  legacy:       LegacyMap                  // enum <-> id for old projects (4.5)

ScanModeInfo { id: "cross_lines", name: "Cross Lines", summary: "...", use_for: "...",
               needs: Vec<Need>, avoid_when: "...", speed: Level, detail: Level,
               distance_mm: Option<(u32,u32)>, availability: Availability,
               icon: IconId, settings: Vec<ModeSetting>,
               processing: Processing,            // what the host does with the frames (R29)
               accuracy_rank: u8,                 // replaces default_weight(light)
               camera: CameraControlByLink }      // replaces camera_control(light)
Processing   = OnDeviceDepth | HostStereo{window_mm} | LineTriangulation{lines} | RawOnly | NotYet(reason)
TrackingInfo { mode: TrackingMode, availability, note: Option<String> }   // driver's reason, e.g. "not over USB yet"
PresetInfo   { id, name, summary, availability, hints,
               camera: Vec<(scan_mode_id, CameraPreset{exposure_us, gain, window_mm})> }   // replaces scan_modes::preset
ComboRule    { when: {scan_mode?, tracking?, preset?},
               then: Allowed | Requires{tracking: [..] | scan_mode: [..]} | Forbidden, reason: String }
Need         = MarkerStickers | Spray | Turntable | ColourCamera | MarkerMap | Text(String)
Level        = Low | Medium | High | Value(f32, unit)
Availability = Available | NotImplemented(reason) | Unsupported            // existing, kept
ModeSetting  { id, label, kind: Slider/Choice/Toggle, live: Live | NextStart | Preset(why) }
```

Rules the app uses (no vendor knowledge):

| Rule | Behaviour |
| --- | --- |
| Row 1 (tracking) | The trackers the driver lists, each with its availability and reason. |
| Row 2 (scan modes) | All visible scan modes; a mode is *enabled* if some rule allows it with the chosen tracking; otherwise greyed with the rule's `reason`, or the generated "Needs X tracking" from `Requires` rules. |
| Row 3 (presets) | Presets allowed with (scan mode, tracking). |
| Matrix empty | "Any combination of available options", as today. |
| Unlisted combination | Today's `combinations` is an **allow-list**: a combination no rule mentions is *refused*, with the generated text of today ("X needs Y tracking" / "not offered with ..."). The catalog keeps that default (`default: Deny`) for POP 4; a driver may set `default: Allow` (the empty-matrix case). The text comes from, in order: the first matching `Forbidden`/`Requires` rule, else the generated text. |
| Rule precedence | `Forbidden` over `Allowed`; the first matching rule's text is the reason. |
| Requirements that name more than trackers | `Requires` may name trackers **or scan modes** (Shiny preset requires a laser-line scan mode; Outdoor requires VCSEL or the laser lines), and a rule on (scan mode, tracking) may restrict the presets (Full-field + Marker: General only). Both are needed to express today's `combinations`. |
| The fix action | The first available entry of the `Requires` list (R3). |
| Tracking vocabulary | Stays ScanCraft's closed enum (Q10): a scanner with device-provided pose, a turntable angle as tracking, or no tracking cannot be described by it; that is a ScanCraft feature (a new tracker kind), not a catalog entry. `supports_marker_tracking` / `supports_feature_tracking` of `ScannerCapabilities` stay as the driver's statement of what its frames allow; `TrackingInfo.availability` is derived from them (a tracker the flags exclude is `Unsupported`) and the conformance kit checks that they agree. |

### 4.3 What changes in `scancraft-driver`

| Change | Detail | Cost / risk |
| --- | --- | --- |
| New `scan_catalog.rs` (or extend `modes.rs`) with the records above | Serde with defaults so an old driver build or a saved capability still deserialises. | Low for the records themselves; the whole of 4.3 is **Medium to High** (see the migration rows below). |
| `ScannerCapabilities::catalog() -> ScanModeCatalog` built from `modes: ModeSupport` when the driver does not fill the catalog | Existing drivers (POP 4, template, mock, replay) keep working unchanged; the catalog is derived from the old lists with the app's current help text moved into the driver crate. | Low, makes the migration incremental. |
| Move the texts (`light_help`, `tracking_help`, `object_help`, labels) out of the app into drivers | The Revopoint driver owns the POP 4 text (section 5); the app owns only generic ones for the four ScanCraft trackers' *algorithm* (what "markers" means) as a fallback. | Medium: wording review. |
| `ScanConfig` gets `scan_mode_id: Option<String>` (new, `#[serde(default)]`) next to the old `light`; `preset_id` likewise | The driver reads the id when set, otherwise maps `light` / `object` as today. | Low. |
| Conformance kit (`conformance.rs`) | New checks: every available option has a non-empty name and `summary`; ids unique; rules refer to listed ids; a `Requires` rule names listed trackers; the recommended setup is startable. | Low. |
| **Processing moves to ids (R29, F9)**: `scancraft_pipeline::pipeline_with` and `pipeline_for` choose the depth source from `ScanModeInfo.processing` (the Revopoint driver maps `full_field_hd` → `OnDeviceDepth`, `cross_lines` → `LineTriangulation{Cross}` ...), not from `config.light` | The `match config.light` in `scancraft-pipeline/src/lib.rs:803-835` (and its VCSEL window clamp) | High: touches the live pipeline; replay and synthetic evaluations must give identical numbers (`tools/eval/run.sh`, `--replay-pass`). |
| `scan_modes::preset` and `apply_preset` read `PresetInfo.camera` of the driver | Removes the `scancraft_driver_revopoint` dependency from `apps/scancraft/src/scan_modes.rs` | Medium. |
| `camera_control(light)` → per scan mode and link | `app.rs:1948`, `ScannerCapabilities::camera_control` | Medium. |
| `default_weight(light)` → `accuracy_rank` | `project.rs:381-388`, `project.rs:383` (merge weight) | Low. |
| Laser-power slider, pose-led tracking pill wording, Clean's laser handling | `ui_panels.rs:2395`, `project.rs:395`, `ui_viewport.rs:1351,1415`, `app_clean.rs:18-24`: ask "does this mode have a laser-power setting / is it pose-led / line data" of the catalog | Medium. |
| `scan_modes::reconcile` / `options` / `mode_blocked` run on the catalog and ids, not on the three enums | `scan_modes.rs`, `app.rs:1598` | Medium. |
| Conformance kit: its start-each-mode check iterates `LightSource::ALL` (`examples/conformance.rs:491`) | It must iterate the catalog's available scan modes, not the Revo list, or a foreign mode is never started by the kit | Low to Medium. |
| Template driver | Shows the catalog with one mode and a note how to describe a mode. | Low. |
| `docs/guides/adding-a-scanner.md` §3.3 | New section "Describing your modes". | Low. |

### 4.4 How the POP 4 driver fills it in

| POP 4 fact | Catalog entry |
| --- | --- |
| `pop4_modes()` triples | `rules`: generated from the same table in `scancraft-driver-revopoint/src/modes.rs` (one source of truth; the old list stays for old callers). |
| Laser lines need markers or colour | `Requires { tracking: [Marker, GlobalMarker, Color] }` for Cross Lines; `[Marker, GlobalMarker]` for Single Line, reason "needs marker stickers on or around the object". |
| Full-field + Marker is General only | `ComboRule` on (full_field_hd, marker or global_marker) allows only preset `general`, reason "Marker tracking with Full-field HD is offered for everyday objects only". |
| USB vs Wi-Fi | `pop4_modes_usb_for(..)` reasons become each option's `availability`/rule reason ("Not over USB yet: connect over Wi-Fi"). The catalog is rebuilt on a link change (the app already re-reads capabilities on connect). |
| Presets with exposure/gain/range (`full_field_preset`) | `distance_mm`, `ModeSetting.live` (`CameraControl` per light source today) and the "Changed from the preset" behaviour. |
| Turntable "Auto Turntable" | `NotImplemented("Turntable control (Bluetooth) not implemented yet")`, shown greyed. |
| Shiny / Metallic | Today `NotImplemented("Only with the blue laser lines")` on the *preset* (F10). In the catalog: preset `shiny` is `Available`, with a rule `Requires { scan_mode: [cross_lines, single_line] }`, reason "Shiny surfaces need the blue laser lines". Outdoor likewise: `Requires { scan_mode: [vcsel_rapid, cross_lines, single_line] }`. |
| `full_field_preset`, `VCSEL_RANGE_MM`, laser start values | `PresetInfo.camera`, `ScanModeInfo.distance_mm` (the clamp the pipeline applies, 200-600 for VCSEL), `Processing` |
| Head, Body, Large Object, Parallel Lines | `Unsupported` → hidden. |

### 4.5 Compatibility with saved projects

| Item | Rule |
| --- | --- |
| `ScanConfig` JSON | Keep `light`, `tracking`, `object` with today's variant names (`"FullFieldHd"`, `"CrossLines"`...) forever; add `scan_mode_id` / `preset_id` as optional. A project written by the new build opens in the old build (extra fields ignored; the old build reads `light`). |
| Another vendor's modes | For an id with no matching enum variant the driver writes the nearest `light` (e.g. `FullFieldHd`) **only as a placeholder**, marked by `scan_mode_id`; the app shows the id's name from the project's own copy of the catalog entry (store `{id, name}` with the pass). A project from a scanner the user no longer has still shows readable names. |
| Pass weights | `default_weight(scan_config.light)` (laser > Full-field > VCSEL) moves to a driver-reported "accuracy rank" per scan mode; fallback as today. |
| Placeholder rule (F9) | The placeholder `light` is read by **old builds only**. A build that knows `scan_mode_id` must never branch on `light` for a pass that has one: depth source, weight, camera control, slider set and pill wording come from the catalog entry of the id (R29). A project from a scanner whose catalog is not available (no connection, driver missing) shows the stored `{id, name}` and the pass **opens read-only for processing that needs the mode** (replay, re-fuse): the app says "Mode `xyz` is not known to this build" rather than treating it as Full-field. |
| Older build re-saves a newer project | `scan_config_json` serialises the struct, so an old build drops `scan_mode_id` / `preset_id` and keeps the placeholder `light`; the pass then looks like the placeholder mode (R25 message). Accepted: documented, and the new fields are a pure addition. |
| Replay / capture records | `capture.json` already stores the scan settings (one per segment); it gains the ids. |
| Tests | A fixture project saved by `dev` today must open with the same summary (R25). |

## 5. Content: explanation texts for the POP 4

Plain language, short. "Status" is the measured state from `scan-modes.md` / `STATUS.md`; the
driver text may not promise more than that. Speed/detail are relative scales within the POP 4:
Full-field HD is the reference. Distances are from Revo's table (`modes.md` §5, §2.1) except VCSEL, where the pipeline's clamp is shown (R10). A claim with no source in the repo docs is not written as a fact (it is marked **[no source]** and either dropped or kept as a question).

### 5.1 Tracking (how frames are joined)

| Tracking | Use for | Needs | Avoid when | Status (measured) |
| --- | --- | --- | --- | --- |
| **Feature** | Objects with shape: figurines, tools, car parts, rocks. No preparation. | Visible shape detail; the scanner moving slowly. | Flat plates, plain cylinders and revolving bodies (frames look the same, tracking slides); large smooth surfaces. | Full-field HD, VCSEL, Hybrid, all on static scenes; handheld: Full-field Feature and Marker only, on firmware v5.3.94 (`scan-modes.md` §3, last paragraph). VCSEL and Hybrid handheld untested. |
| **Marker** | Mechanical parts, flat plates, cubes, cylinders. Also required for the laser lines. | Round marker stickers on or around the object (on a mat or blocks if you cannot mark the part), at least a few always in view. | Parts you must not stick on and cannot stand on a marked mat; very small parts. | Works with Full-field HD (everyday objects only), Cross Lines, Single Line; static scenes, rotating turntable; Full-field + Marker handheld on firmware v5.3.94; laser lines handheld not tested. |
| **Global Marker** | Large objects, or work over several sessions: markers are scanned first into a map, the object is scanned against it. | Marker stickers all around; two steps (marker map, then object). | Small objects (use Marker); a changing marker layout. | Built 2026-12-09, simulator only; not tried on a scanner. |
| **Color** | Objects with clear patterns or colours (printed, painted, textured): flat decorated items where shape alone is not enough. | The colour camera; patterned surface, steady light. | Plain or one-colour objects; dark rooms. | Works on static scenes. Cross Lines + Color on a rotating turntable tracked the static desk, not the object; a moving scanner is untested (STATUS, open item 1). |

### 5.2 Scan modes

| Scan mode | Use for | Needs | Avoid when | Speed / detail | Distance | Status |
| --- | --- | --- | --- | --- | --- | --- |
| **Full-field HD** | Everyday objects: the best all-round choice, finest structured-light detail. | Nothing for Feature/Color; markers for Marker. | Shiny metal and glass: use a laser-line mode (the laser rows of `scan-modes.md` §2 list shiny metal); direct sunlight **[no source]**, dropped. | ~13 fps (12.6-14); high detail | 250-500 mm | Works end to end on Wi-Fi and USB; the only mode handheld-tested (Feature, Marker; v5.3.94). |
| **VCSEL Rapid** | Longer range (the app uses 200-600 mm, Revo's table says up to 800) and dark or outdoor scenes. **Not** the faster mode: ~10 fps against Full-field's 12.6-14. | Nothing (Feature/Color tracking). | Fine detail; over USB (one new image per second, ~1.9 fps live over HID); a turning object with the Dark preset (35 of 40 frames lost in the Wi-Fi run). | ~10 fps; lower detail; host does the stereo | 200-600 mm | Wi-Fi only; static scenes tested; Dark on a turning object poor; Outdoor not verified. |
| **Hybrid HD** | Full-field detail with more robustness on difficult surfaces. | Nothing (Feature/Color tracking). | Speed matters; very fast sweeps. | ~8-12 fps (8 on Wi-Fi, 10-12 on USB); high detail | 250-500 mm | Works on Wi-Fi and USB, static scenes; handheld untested; Face not verified. |
| **Cross Lines** | Shiny metal and dark parts; faster coverage than a single line. | Markers (Marker, Global Marker) or Color tracking; **a calibration sweep**: the line planes are calibrated during the first sweep ("Calibrating the laser lines · sweep slowly over the markers"). Over USB it needs the HID path. | Deep holes and narrow grooves (the lines hide); unmarked parts. | Fast (~15-27 fps), medium detail; about 30 lines | 200-350 mm | Works on static scenes and a rotating turntable; line geometry was wrong until 2026-12-08, live check still open; the factory laser model pairs lines without calibration (not tried live). Dark / Shiny / Outdoor presets of the laser modes not measured over USB. |
| **Single Line** | Fine detail: deep holes, grooves, small features; slower, careful work. | Markers (Marker or Global Marker); the same calibration sweep as Cross Lines. | Big smooth areas (slow); unmarked parts. | Slower coverage, finest detail; one line | 200-350 mm | Static scenes and a turntable; fine-relief fixes of 2026-12-10 not yet checked on the scanner. Dark / Shiny / Outdoor presets not measured over USB. |
| Auto Turntable | A scan driven by the scanner's own turntable (not the manual **Motion = Turntable** row of R9, which only filters the table out). | The Bluetooth turntable. | | | | Not built; shown greyed. |
| Parallel Lines | Not on the POP 4. | | | | | Hidden. |

### 5.3 Object type (what you scan)

| Preset | Use for | Note |
| --- | --- | --- |
| **Normal** | Everyday objects with a matt surface. | Default. |
| **Dark / black** | Black or very dark surfaces; longer exposure, more gain, several frames averaged (Full-field HD). | Slower than Normal. Measured over Wi-Fi in Full-field; laser-mode Dark not measured over USB. |
| **Shiny / metal** | Shiny and metallic surfaces. | Only with the blue laser lines. **Not selectable in the app today (F10)**; the tile must work once the rule moves into the combination table (R4). Whether scanning spray is needed is a user question, Q13. |
| **Face** | A person's face; skin settings. | VCSEL, Hybrid and Full-field only. **Not verified on any mode** (`scan-modes.md` §3, last paragraph). |
| **Outdoor** | Daylight. | VCSEL Rapid or the laser lines only. **Not verified** on any mode; laser Outdoor not measured over USB. |
| Head, Body, Large Object | Not on the POP 4. | Hidden. |

### 5.4 Detail and setup

| Control | Text |
| --- | --- |
| 0.3 mm | "Finest. More points, more memory, slower to process. The sensor's own noise is about 0.25 mm, so finer would only add noise." |
| 0.5 mm | "Balanced (default)." |
| 1.0 mm | "Fast preview of the shape." |
| Handheld | "You move the scanner around the object." |
| Turntable | "The object turns in front of the fixed scanner; the table and background are removed before tracking, and tracking follows the object. Put the markers on the turntable, not on the table. This is a manual turntable; the scanner's own Auto Turntable mode is not built." |

## 6. Open questions for the user

| # | Question | Why it matters |
| --- | --- | --- |
| Q1 | **Where does the picker live?** The Scan card is 280 pt wide: (a) tiles inside the card, two per row, small; (b) a "Set Up Scan…" modal like Revo's New Scan dialog with large tiles, the card only keeping the summary and Start; (c) a wider docked panel for the Scan stage. | Decides R5 and most of the effort. My lean: (b) for choosing, summary in the card. |
| Q2 | Revo's **Quick New Scan** card: do you want it as its own card, or only the recent list and "Same as last pass"? | R14 / R14a. |
| Q3 | Should a **new pass start from the last pass's setup** (as proposed) or from the last *chosen* setup, which can differ when you changed it and did not scan? | R23. |
| Q4 | **Continue This Pass** with changed settings: refuse and offer "New Pass, Other Settings…" (my proposal, R18), or allow a continue with an explicit warning? Changing mode inside one pass breaks the one-pass-one-mode rule (calibration, tracker). Also: which fields are fixed for a pass? Proposed: scan mode, tracking, object, colour, **Motion and Detail** fixed; exposure, gain, window, laser power, density budget adjustable. | Safety against mixing modes; R18. |
| Q5 | **Same position / Object moved**: ask at every new pass (with the last answer preselected) or keep a persistent row? | R17. |
| Q6 | Should **Space** start a capture at all when no setup has been confirmed (first capture after opening a project)? Today it starts at once with what the card holds; R15a proposes showing the setup once. | R15, R15a. |
| Q7 | Recommendations: may the picker **recommend** a mode from questions ("Is it shiny? dark? flat? large?" → suggested setup), or only explain the modes? A questions-first path would help new users but invents advice. | R7, section 1. |
| Q8 | Per-mode settings of Revo (accuracy Standard/High/High-speed, target point distance, scan distance, Quick New Scan values): which of them do you want exposed? Point distance and distance are shown; Revo's "accuracy" is not a ScanCraft setting. | R9, R10. |
| Q9 | Texts about handheld scanning: handheld was measured only for Full-field Feature and Marker, on firmware v5.3.94 (not the current one). Should the tiles say "not tested handheld" (honest, R28) or leave it out until tested? | Content. |
| Q10 | Other scanners: is a **driver-defined list of tracking modes** ever wanted, or are the four ScanCraft trackers enough (my assumption: tracking stays ScanCraft's)? | Section 4.2. |
| Q11 | Where should **recent setups** be kept: per computer (preferences), or in the project so a colleague opening it sees the same list? | R14. |
| Q12 | Are the **Marker map** library controls part of the setup or a separate step before it (a "Prepare" step for Global Marker)? | R13. |
| Q13 | Should the tiles mention **scanning spray / matting** for shiny and dark parts (the user's scan day used spray on metal)? There is no measured comparison in the docs, so the text would be advice, not a result. | Content, section 5. |
| Q14 | **Make Shiny / Metallic selectable now**, as a small code fix before the rework (move "only with the laser lines" from the preset's availability into a combination rule; F10)? It has never worked in the app, and it is the preset the shiny-metal user needs. | R4, step 0 of section 7. |
| Q15 | Keep **"None · build one while capturing"** (one-step Global Marker, the only live-verified path) next to the two-step flow? I propose yes, explained (R13). | R13. |

## 7. Staging

The rework is large for one user and one real driver. Proposed steps, each ending in a state that
works and is testable; later steps may never be built if the earlier ones are enough.

| Step | Content | Requirements |
| --- | --- | --- |
| 0 | Small fixes of existing defects, independent of the picker design: F3 (continue with the pass's own settings, device and link check, mixed-pass label), F10 (Shiny selectable), the silent "no map" Global Marker start made visible, Reconcile-after-change with a message (R2). | R2, R4 (Shiny part), R13 (visibility part), R18 |
| 1 | The picker as it is (Scan card or modal, Q1) with the new order, reasons on tiles, summary, pass strip, texts moved from the app into the Revopoint driver and **derived from `ModeSupport`** (no new catalog types yet). | R1, R3, R5, R6, R8, R8a, R9-R12, R15-R17, R19, R20, R26-R28 |
| 2 | Recent setups, quick start, recommended start. | R7, R14, R14a, R15a, R21, R23 |
| 3 | The driver-neutral catalog: string ids, processing declaration, camera presets, accuracy rank, rules with reasons, compatibility, conformance rework (F9). Only worth doing with a second driver in view. | R22, R29, section 4 |
| 4 | Keyboard group, guided plan, pinned setups. | R24, R21a, R14b |

## 8. Revision after the independent review (2026-12-10)

Findings of the review, and what was done (each checked against the code; all twelve held, in
the details named):

| # | Finding | Action |
| --- | --- | --- |
| 1 | Neutral model not neutral (`light` drives depth source etc.) | Held. F9, R29, §4.1-4.3 (migration rows, cost raised), §4.5 placeholder rule, R22 corrected. |
| 2 | R13 removed the live-tested one-step path | Held. R13 keeps it, inventory lists it and Delete Marker Map, strip after a map capture defined. |
| 3 | Shiny never selectable | Held. F10, R4, §4.4, §5.3, Q14. |
| 4 | Section 5 texts exceeded measured status | Held. VCSEL (not faster, 200-600), Face/Outdoor unverified, handheld Marker corrected, "sunlight" dropped, calibration sweep added. Source rule in §5. |
| 5 | Continue incomplete (fixed fields, device, mixed config) | Held. R18, R19, R16, F3 extended. |
| 6 | Rule model gaps | Held. §4.2 (unlisted default, scan-mode requirements, fix action, tracking vocabulary, capability flags). Tracking stays a closed ScanCraft enum by decision Q10; the limit is stated. |
| 7 | Over-built, priorities, testability | Partly taken. Priorities lowered (R6, R14, R14a, R24; R8 split into M and S), staging added (§7), criteria added for R4, R5, R24, R26, R28. R15 split so Q6 stays open. |
| 8 | Inventory gaps | Held. Added to §2. |
| 9 | Saved-project compatibility | Held. R25, §4.5, F8 citation corrected, conformance kit rework in §4.3. |
| 10 | Wording conflicts | Held. "Start Pass" dropped (R15, R26); "Scan Setup" vs "Detail and Motion". |
| 11 | Pass flow edge cases | Held. R15 (Space after Stop), R16 (object must not have moved), R17 (fallback). |
| 12 | R1 order vs the careful user | Held. R1 says what Shiny/Dark force and offers the fitting tracking; Q7 still open for questions-first advice. |
