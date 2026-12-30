# UI wording and button placement

Rules for every text and action button in the app (`apps/scancraft`). The shared widgets are in
`crates/scancraft-ui/src/kit`. Check new UI against this page.

## 1. Where buttons go

| Situation | Widget | Layout |
| --- | --- | --- |
| A card or modal that asks for a decision (tool cards, alignment proposals, close / quit) | `kit::dialog_footer` (cards), `kit::confirm_modal` (modals) | Primary action at the bottom right, Cancel directly to its left, a destructive action apart at the left |
| The same decision inside a panel body | `kit::action_row` | Same order as the footer |
| A command on a stage panel that starts something (Align All, Export; Start is the ribbon's primary button) | `kit::wide_button` | Full width, one per row; primary style for the next step |
| Destructive command (Delete Pass, Discard Changes) | `Button::Danger` | Red ink and border; last in its group, apart from the others |
| Context menu | `kit::menu_item` | Destructive entries last, after a separator; a disabled entry says why on hover |

All of them use the same button height (`form_button_height`), 6 pt between neighbouring
buttons and 12 pt to the card edge.

A disabled button, ribbon button or menu entry always says why in its tooltip.

## 2. Capitals

- Commands (ribbon labels, buttons, menu entries, tool titles, app-bar tooltips): Title Case,
  "Reset Cleaning", "Delete Pass". An entry that opens a file dialog ends in "…".
- Everything else (notes, tooltips, status messages, row labels): sentence case.

## 3. Glossary

| Word | Meaning | Not |
| --- | --- | --- |
| **Pass** | One item under "Scan passes" in the browser: one continuous capture, or one imported scan file. Tools, alignment and Merge work on passes. | "scan" for the same thing |
| **Scan** | The activity and the Scan stage; the scanner; a scan *file* from outside ("Import Scan… adds a scan file as a new pass"). | |
| **Capture** | Recording frames into a pass: the ribbon's **Start** / **Stop**, "Stop the capture first". | "scanning", "recording" |
| **Frame** | One stored keyframe of a pass. | |
| **Track Again** | Computing a pass again from every recorded frame, with today's tracking ("Track Again…" in the pass menu). The outcome waits as the **new result** until the user decides. | "replay", "re-track", "reprocess" |
| **Check Pass** | Checking a finished pass's stored frames against each other ("Check Pass…" in the pass menu, beside Track Again…): frames at a wrong place are found, drift is taken out, or the card says plainly why nothing changed. It never runs by itself and never changes a pass without the user's yes. | "verify", "validate", "fix pass" |
| **Use the Result** / **Reject** (Check Pass) | The decision on a changed check result: it takes the pass's frames (one undo step named "Check Pass"), or is dropped and the pass stays bit for bit as it was. No Keep Both: the check moves the pass's own frames, it does not make a second pass. | "accept", "apply" |
| **Found good / could not be judged / only partly checked** | The three ways a check can change nothing. "Found good" only when every frame fits its neighbours as stored and none was left unchecked; a pass that was refused says it **could not be judged**; a pass whose frames fit but some could not be checked against the rest (or whose views are too sparse) says it was **only partly checked** — never "good" for either of the last two. | "OK", "passed", "fine" for a pass that could not be judged |
| **Set aside** | A frame the check left out as wrong; it is marked discarded, and single frames come back in the frame list as today. | "deleted", "removed" |
| **Replace** / **Keep Both** / **Reject** | The decision on a new result: it takes the pass's place (one undo step), becomes a pass of its own beside the old one, or is dropped. | "accept", "overwrite", "discard" |
| **Recover** | Making passes of recordings that a crash or an unsaved project left. "Keep" leaves them on disk for later. | "import", "restore" |
| **Merged model** | The point cloud Merge makes from the included passes. | "merge result", "project model" (that is what a pass is aligned onto) |
| **Mesh** | The triangle surface from Reconstruct or Make Solid. | "model", "surface" as a noun for the result |
| **Flat surface** | A planar patch of the scan the plane can be put on: the table, a turntable's top, or a face of the object ("Lowest flat surface found", "A flat surface was found, but it is no table"). | "plane" for the patch itself (the plane is what Plane Cut places), "face" alone |
| **Project** | Everything in one tab; on disk a project folder (`<name>.scancraft` + pass data) or a bundle (one `.scancraftz` file). | "session" |
| **Datum** | A plane, axis or point picked on the model that the project is oriented by ("Onto XY (floor)", "Flip"). | |
| **AI Object** | Finding the object the user marks in a colour picture (a box round it; a click for corrections), on both stages, with one name and one icon (`ai_object::NAME`, `ICON`). On **Clean** it is the tool that keeps the object: one box, then all pictures of the pass are checked by itself, what goes is red, and **Keep Object** deletes it. On **Scan** it is the choice to capture only the object. The object is **chosen** (box or click), **found** or **lost**. Without the models installed its card says what they are for and offers **Install AI Models…**, but only where it can work (a pass with colour pictures, or a scanner with a colour camera): why it cannot is said first. On Scan the ribbon button is pressed while only the object is captured, not while its card is open: off → on and the card opens, on with the card closed → the card opens, on with the card open → off. **Isolate Object** (by shape, without the AI) is a tool of its own. | "AI Mask", "AI Segment", "live AI mask", "segmentation", "mask", "locked", "locking" |
| **Picture** / **all pictures** | A colour picture kept with a pass ("Picture 3 of 40", "Checking all pictures: 12 of 40", "found in 38 of 40 pictures"). | "keyframe", "RGB keyframe", "propagate", "frame" (that is a stored depth frame) |
| **AI models** | The optional download AI Object needs (about 600 MB once), and the name of its dialog. User-facing text says what they are for (`ai_pack::PURPOSE_SENTENCE`), that they run on this PC and that scans and images are not uploaded. It must also name the Microsoft DirectML component's own licence and diagnostics notice: never "sends nothing anywhere" next to that notice. **Faster models** are the small ones that keep up with a running scan. | "AI Pack", "Live Pack", "512 px", "mem4" outside Details; "AI" alone |
| **Capture: Everything / Only the Object** | The choice on the Scan stage: a row in Scan Setup and at the top of AI Object's card. Where the setup cannot do it, "Only the Object" is grey, the reason is under it, and one button changes the setup where one change is enough (**Record Colour**, **Use Handheld**, **Use Full-field HD**). With **Only the Object** a frame without the found object is held (shown, not captured) and counted as **left out**. "Experimental" is only in the ribbon button's tooltip. | "Capture only the locked object", "record only…", "recorded" (it is a capture), "held" in the interface |
| **Choose the Object** / **Choose Again** / **Done** | The buttons round the large colour picture in which the object is chosen on Scan. It opens by itself only before a capture ("Drag a box round the object, or click it") and stays open after the choice until **Done**, **×** or Start; during a capture only the user's press opens it. **Choose Again** forgets the object and asks for another click; an object that is lost is still looked for until that click, so the button's tooltip says that it may be captured again, and the open picture has no Choose Again for it. A switch **Object** / **Not the Object** says what a click means (also Shift or right click). **Capture Everything Instead** ends the choice. | "Reset Mask", "lock", "re-lock" |
| **Details** | The closed fold (`kit::details`) for figures, engine and model names and raw error texts: match, IoU, stability, delay, what the AI runs on, model sizes in pixels. What the user needs for the next step stays outside it, in plain words. | Engine words (SAM, IoU, stability, lag, 512 px, DirectML, adapter) in what is always visible |
| **Scene** (AI Object section on Scan) | What the scanner follows while only the object is captured: **Scanner moves** (the whole picture — desk, wall — keeps the position steady and only the object is captured), **Object moves (turntable)** (the scanner follows the object only, so a still background cannot hold it in place), **Automatic** (starts as the scan settings say and switches when object and picture move differently). The row "Tracking on" says which is in use now: "whole scene" or "object only". Not shown in Hybrid HD, which always tracks the object only when it captures only the object: "Only the object is tracked: turn it by hand, or move the scanner round it." | "tracking mode" (that is Feature / Marker / Color), "basis" in the interface |
| **Offset correction** (Make Solid) | The small moves Make Solid fits to the passes so they agree where they overlap; the reference pass never moves. Shown in the tool card's "Offsets" section and in the status line. | "shift", "align" |
| **Fill / Keep open** (holes) | Choosing hole by hole whether a hole is closed: Fill Holes' rows and a click on a hole's outline pick Fill or Keep open ("Fill all", "Keep all"); Make Solid's **Keep open** marks a place where an opening must stay (the card lists them as "Opening 3 · 2.6 mm radius"). | "select", "deselect", "patch" for the choice |
| **Opening** | A hole through the part that stays open, including the one a kept-open mark cuts. Its size is a radius ("Opening 2 · 2.6 mm radius"). | "bore" in the interface |
| **Marker map** (Global Marker) | The markers around a work area, captured on their own (**Capture Marker Map**, Global Marker step 1) or imported from Revo Scan (**Import Revo Markers…**), refined and kept in the user's marker map library. Global Marker captures **track against** the chosen map, so their passes share its frame ("aligned by Marker map"). | "marker frame" (a frame is a keyframe), "global marker file", "record" |
| **Camera View** | The card at the bottom of the left column (under the pass list) on the Connect and Scan stages, and on any stage while a capture runs, once a scanner is connected: the IR / Depth / Colour image with the Scan stage's distance histogram or the Connect stage's distance gauge and, **to the right of the image** (2026-12-12; stacked above it in windows under 1000 pt wide), its settings (exposure, gain, the laser while lasers capture — **Laser** is the laser exposure in ms, **Power** the laser power level, the row's label in every layout (the 54 pt label column leaves the slider track its width; the hover text says "Laser power (1-10)") —, depth range; always shown, no fold since 2026-12-11; the row the scanner's + / − change has a highlight with an accent bar) and the marker legend under the image. The card is wide and short, so the pass list above it keeps its height. **Capture Focus** (2026-12-15): while a capture runs on the Scan stage the card is one tall column under a one-line **Browser** chip: the large primary image (Colour when the setup tracks or records with colour, else IR; a manual choice is kept), in a window 800 pt tall or more a **second view** (IR / Depth / Off), the settings under the pictures with the depth window as one locked line ("Depth window: … mm (locked during capture)"), the marker legend under the IR picture and the slim histogram along the right edge. **Peek** on the chip opens the pass list over the 3D view, right of the cameras (the inspector moves right of it) and closes with the capture. The ribbon's **Camera View** button (Scan stage) shows and hides it; in notes it is "the Camera View". | "camera inset", "camera preview" in the interface |
| **Marker candidates** | Dots the marker detector saw in the IR image but tracking does not use (the grey circles, "N seen" in the legend). Hidden in the Camera View by default (green = tracking, amber = in 3D but unused); **Display options > Show marker candidates** draws them for diagnosis. Drawing only: counts, status lines and capture files do not change. | "detected markers", "blobs" |
| **Tunnel** (Make Solid) | A handle through the solid where the scan has no data, which the program cannot tell from an opening of the part. The checkbox "Close tunnels where the scan has no data" closes them; what is left is counted as "tunnels or openings". | "through-hole", "real hole", "handle" in the interface |
| **Scan Setup** | The modal dialog (the ribbon button **Scan Setup**; no button on a card) where the capture settings are chosen: **Scan mode** (primary), **Tracking**, **What you scan**, **Motion**, and **More settings** (folded: Detail, Record colour, Density). The ribbon's **context dock** keeps a **summary** of the setup ("Cross Lines · Marker tracking · Shiny / metal · 0.3 mm · handheld"). | "Scan Settings", "Scan modes" for the whole dialog, "mode" for the dialog |
| **Tracking** | How the scanner's position is followed: Feature, Marker, Global Marker, Color. | "tracking mode" in titles |
| **Scan mode** | The light the scanner scans with (Full-field HD, Cross Lines, VCSEL Rapid, ...), previously "Light source". | "light source", "mode" alone |
| **What you scan** | The object preset: **Everyday object**, **Dark / black**, **Shiny / metal**, **Face**, **Outdoor** (the driver gives the names; the saved values are still General / Dark / Reflective / Face / Outdoor). | "Normal", "Reflective", "Surface" in the interface |
| **More settings** | The collapsible fine-tuning drawer at the bottom of Scan Setup: Detail (point pitch), **Record colour**, and Density. Its closed bar shows a labelled summary ("Detail 0.5 mm · Colour on · Density 2.0 M pts"). Record colour is greyed with the driver's reason when the link sends no colour for the mode (and the summary then says AI Object is off). **Motion** (Handheld / Turntable, cont. / Turntable, step) stays inline above it. | "Texture", "Extras" |
| **Turntable support** | “Turntable · No support plane found” means the scanner cannot yet locate the platter or table. Tracking warnings take priority. | |
| **Tracking lost** | The alert while a capture cannot place its frames; nothing is recorded meanwhile. It names what to aim at: “Tracking lost · aim back at the scanned area”, “… at the markers”, or “Tracking lost · aim at the object, not only the table” when the frames show flat surface only (it fits anywhere along itself). “Re-locating…” says that a place was found and is being checked; after two seconds without tracking the alert replaces it. | “searching”, “no tracking” |
| **Hybrid distance** | “No centre depth · Range may show the background” warns that the preview has returns only away from the centre. During an actual near hold, “Move back · Object too close to scan” and the shorter “Too close · Move back” explain why fusion has paused. They come before every tracking message, including “Tracking lost” (the held frames are what makes tracking lost), in the viewport and the status bar; only AI Object's instructions, “Re-locating…” and “Weak projector signal” come first. A short window that cannot show the second view says “Second view needs more height” under the picture when that row fits. | |
| **Second camera view** | “Second view needs more height” appears below the main picture if both feeds cannot fit. | |
| **Finishing the surface** | After Stop, while the last keyframes are still merged into the pass: "Capture stopped · 1,234,567 points so far · finishing the surface…". The final count replaces it. | "fusing", "processing", "draining" |
| **Pass strip** | The strip in the **Pass finished** card (right-hand card slot of the Scan stage) after a capture: **Continue This Pass**, **New Pass, Same Settings**, **New Pass, Other Settings…**. Continue runs on the pass's own settings (scan mode, tracking, object, colour, motion, detail) with the setup's exposure and depth window; it says so when the setup shows others. **New Pass** takes the pass's depth window, exposure, gain and laser settings too. | "Resume", "Add to Pass" |
| **Starting / preparing the scanner** | What the view shows while a stream starts (connect, live preview, capture, Continue): a spinner, the operation, the step the scanner is at and the seconds since the click, "Starting the capture · Switching the scanner to Cross Lines (the scanner reloads, about 6 s)… · 4 s", "Continuing Scan 2 · Stopping the preview…", "Starting the live preview · Waiting for the first frame…", "Reading the scanner's calibration…". Operations: **Connecting**, **Starting the live preview**, **Starting the capture**, **Continuing <pass>**. The app's own steps: **Stopping the preview**, **Waiting until the scanner is free**, **Starting the scanner**; the driver's: **Switching the scanner to <scan mode>** (with "(the scanner reloads, about 6 s)" when the stream format changes) or **Preparing the scanner for <scan mode>**, **Opening the camera stream**, **Waiting for the first frame**, **Setting up the lasers / the projector**, **Starting the colour camera**. | "Waiting for stream", "Loading" |
| **Scanner button** | A press of one of the scanner's own buttons: **Play**, **+**, **−**, **M** (`apps/scancraft/src/scanner_buttons.rs`). Each action says itself in a toast that starts with "Scanner button": "Scanner button: Play · starting the capture" / "· stopping the capture", "Scanner button: Play ignored: the capture is still starting", "Scanner button: Play starts nothing: <the Scan card's reason>", "Scanner button +: Exposure 4.00 ms" (with "· applies when the next scan starts" over USB, "· applies when the capture starts" during the preview, ", the highest" / ", the lowest" at the ends), "Scanner button +: Laser exposure 1.20 ms", "Scanner button +: Gain 3", "Scanner button − does nothing in this mode: <why>", "Scanner button M · +/− now change: Laser exposure (0.95 ms)" (with "· the only setting in this mode" when there is one; "(automatic)" while the scanner still adjusts it: only where the stream has an automatic laser exposure, not in Cross Lines + Color), "Scanner button M: + / − change nothing in this mode: <why>", "Scanner button: unknown (no action yet)". After a laser, VCSEL or Hybrid capture over Wi-Fi (no preview on its own, so no button reaches the app): "Live preview stays off over Wi-Fi after this capture · click Live Preview: the scanner's Play button works only while it runs". Never over a toast that offers a choice (the action still happens); the key code only in the log. | "key" in the interface |
| **Notice** (Scan Setup) | One line after a choice moved other choices to a combination the scanner can scan: "Scan mode changed to Cross Lines and tracking to Marker: Shiny / metal does not go with Full-field HD and Feature tracking." The first sentence names what changed, the second why. | |

| Verb | Use for | Examples |
| --- | --- | --- |
| **Delete** | Removing an item from the project (undoable). | Delete Pass, Delete Merged Model, Delete Mesh |
| **Discard** | Throwing away something that is not kept yet, or leaving a frame out. | Discard Changes (closing a tab), Discard Frame / Restore Frame |
| **Reset** | Going back to the original state of something that stays. | Reset Cleaning, Reset Alignment, Reset (camera preset) |
| **Plane Cut** | Delete what is below a plane you place (the table or turntable); what stood on it comes apart into separate pieces. | Plane Cut, Find Table, "Red points are deleted" |
| **Select Points** (2026-12-28) | Marking points by hand on Clean, then deleting them. **Brush** (round, its size in points, drawn at the pointer), **Lasso** (a free line, closed by itself), **Rectangle**, **Piece** (a click marks the connected piece under it, points linked within 1.5 mm, without the table). A drag **marks**, Shift+drag **erases** marks; Ctrl+drag turns the view, right drag pans, the wheel zooms. **Front only** (default): a point counts when nothing shown lies clearly in front of it in the picture; **Through** marks hidden points too. **What goes**: **The marked points** (default) or **Everything else** — only Everything else sets the pass's object ("object set by you"). The marks are **strokes**; Ctrl+Z or **Undo last stroke** takes the last one back while the tool is open. Leaving the tool drops the marks; they also go when the shown passes change (the card says so). **Action** (2026-12-29): **Delete** (default), **Flatten** (the marks onto a fitted **plane** or **cylinder**, **Auto** suggests; a fit that does not hold is refused with a sentence with numbers), **Smooth** (the noise out along the normals, one **Strength**), **Fill Gap** (points inside the marks continuing the surroundings, **Widest gap**; filled points carry confidence 0, are saved with the pass and stay out of alignment). A repair is a **preview** first — marked points orange, brighter by how far they move, filled points teal — then **Apply** as one undo step. | "paint", "selection" for the marks, "erase" for deleting points (Apply deletes; Shift+drag erases marks) |
| **Clear All** | Deleting every pass and result at once. | |
| **Accept / Reject** | Deciding on a proposal the app previews (Align Pass, Align All, Refine All). | not "Discard" |
| **Flip** | Turning the selected pass half way round about one of the axes of its own box (Long, Middle, Short axis), then fitting it from there. | "Mirror", "Rotate 180°" |
| **Move / Turn** | Placing the selected pass by numbers or arrow keys along and about the project's axes, then fitting it from there. | "Nudge", "Transform" |
| **Two Sides** | Placing the selected pass as the other side of a wall whose thickness the user gives. | "Offset align" |
| **Fit from here** | The checkbox of Flip and Move / Turn: on, Apply fits the surfaces from where the pass is shown; off, the pass stays exactly there. | "Snap", "Auto-fit" |
| **By hand** | The method of a pass placed with Flip, Move / Turn or Two Sides. A placement no fit confirmed is a guess, never Good: "Placed by hand · check it in the view", in the status line "Scan 2 is placed by hand". | "Manual" |
| **Nearest to yours** | The first placement of a fit from where the user put the pass, when another one fits as well: "Placement 1 of 2 · nearest to yours". It need not be the best one. The other reads "84 %", or "scores higher" (never more than 100 %), and "Ambiguous · another placement fits better". | "Best" |
| **Apply / Cancel** | A tool card that changes points or the mesh. Apply runs the tool with the settings shown. | not "OK" |
| **Connect, Export, Save, Align** | Cards whose action has its own name use it as the primary button. | |
| **Orient** | Turning and moving the whole project frame so the model sits square to the world axes, base on the grid. Not "align" — alignment places passes onto each other. | Auto Orient, Orient by Datums, "orient the project" |
| **Scale** | Giving an imported pass its true size from lengths measured on it. | Scale from Lengths…, "× 1.2016" |
| **Import Scan…** | Adding scan files (PLY, OBJ, STL) as new passes. | |
| **Add Project…** | Appending the passes of another ScanCraft project. | |
| **New Project / Open Project… / Save Project…** | Project files; New and Open use a new tab. The Save card has one line for the **Name**, one for the folder to **Save in** (Browse…), and **Save as**: Project folder or Bundle (one file). **Open Project Folder… / Add Project Folder…** (right-click on the app bar's Open / Add) pick the folder itself. | "file name", "path" |
| **Save Anyway / Save As…** | The answers when the project file or bundle was saved by someone else since it was opened here ("Changed by Someone Else"): Save Anyway (destructive) replaces their version, Save As… opens the Save card with a free name and keeps both. | "Overwrite", "Force" |
| **Save As…** (close / quit) | A project without a name has no place to save into: the close and quit questions offer Save As…, which opens the Save card and then finishes the close / quit. A named one saves to the default place directly and the button says Save. Save All on quit asks each project without a name in turn. | "Save", which would have nowhere to go |
| **Reference** | The pass that defines the project frame; the other passes are placed relative to it. Make Reference (a pass's context menu) changes it. | "base", "anchor" |
| **Accept / Keep Whole Pass** (Clean) | The automatic object choice Clean previews: Accept makes exactly the points it keeps the pass's object, Keep Whole Pass says the pass holds only the object (Merge takes every point). Merge uses the automatic choice if nothing is pressed. | "Confirm", "OK" |
| **Take Over / Open Read-Only** | The answers when another computer has the project open ("Project in Use"): Take Over (destructive) takes its lock, Open Read-Only opens a copy that is saved only to a new place; the tab is named "… (read-only)". Never offered for a ScanCraft running on this computer. | "Break lock", "Steal" |
| **Save (app bar) / its arrow** | The Save button saves at once where the project lives (a named, never-saved one: the default place under its name); a project without a name opens the Save card. The narrow arrow beside it (or a right-click on the button) opens **Save As…**, the same card, for another name or place, bundle contents, notes and raw recording. | "Save As" for the button itself |
| **Double-click a tab / Rename…** | Names a project that has never been saved: the tab's text becomes a field, Enter or a click elsewhere takes the name, Esc leaves the old one. A saved project is renamed by Save As… instead. | "Rename" on a saved project |
| **Another Project Is There** | The question when a new project is saved where another one already is: Save Anyway renames the other project's folder and keeps it (another bundle is replaced; the question says that), Save As… proposes a free name. | |
| **Close / Quit** | Close a tab; quit the app. | |
| **Back / Discard Result** (close / quit) | A waiting Track Again or Check Pass result is something closing or quitting would drop. The question names it in one sentence ("Track Again — Replace, Keep Both or Reject", "Check Pass — Use the Result or Reject"), says "unsaved changes" only where there are some, and offers no Save (saving the project does not keep the result). Its buttons are **Back** (keep the result) and **Discard Result** (give it up; anything else unsaved is asked about next). Replace, Keep Both and Reject stay on the Track Again card, Use the Result and Reject on the Check Pass card. A Windows session end holds for a waiting result the way it holds for unsaved work. | "Quit Anyway", "Cancel" |
| **Include in Merge / Leave Out of Merge** | Whether Merge uses a pass. | |
| **Shown / hidden** | The eye in the browser. Tools work on shown passes. | "visible" |

Fixed phrases for why something is disabled:

- "Another operation is running"
- "Stop the capture first"
- "Connect a scanner first"
- "Accept or reject the proposed alignment first" (a proposal waits)
- "Replace, keep or reject the new result first" (a result of Track Again waits)
- "Use or reject the check result first" (a changed result of Check Pass waits)
- "Apply or cancel the open tool first" (the live preview of Flip, Move / Turn or Two Sides is no
  proposal)
- "The capture is still starting" / "The capture is stopping"
- "The … could not be read: open the project again before tracking this pass again" (Track Again)
- "A file window is already open" (Browse…, Import…)
- "The laser modes use a fixed range of 150–450 mm" (Near and Far)

A kit button (`kit::button`, `kit::wide_button`) is only drawn grey: egui does not count it as
disabled and never shows `on_disabled_hover_text` on it. Give its reason with
`ui_panels::grey_because` or `on_hover_text`.

## 4. Notes and tooltips

- A panel or card ends in at most one note of one or two lines: what the tool does, or what to
  do next.
- What a single setting does goes into that setting's tooltip.
- Do not write "undoable" in notes: every edit is.
- An input or source names what goes in: "Merged model", "Pass 3", "Pass 1, Pass 2 and 2 more"; never
  "Scan passes" alone. Several passes of which some are not aligned: "Pass 2 is not aligned: the passes
  are put together as they lie. Align them first, or show only one."
- A step that makes a result outdated says what it deleted and why: "Pass 2 was deleted: deleted the
  merged model and mesh, which no longer match. Undo restores them." The reason names the pass.
  One result alone is singular: "deleted the merged model, which no longer matches. Undo restores it."
- Make Solid names what it takes and what it does not: "Pass 1, Pass 2", "Left out: Pass 4 (not
  aligned)", also in its status line. A pass that is gone is a "deleted pass" ("From Pass 1, deleted pass").
- The live view's limit costs no point, and the message says so: "Live view full at 3,000,000 points ·
  the capture goes on, Stop shows every point".
- A capture that waits says for what and what to do: "Waiting for the marker map · aim at four or more of
  its markers", after 10 s also "or choose another map in Scan Setup". Hints are about the pass that
  runs, never about what the Scan card shows.
- "Depth window" is what Near and Far set. Where they change nothing the fixed range is shown, and no
  message says that the window was set.
- An export card says "Replaces the existing file" when its target is there. A point cloud is proposed as
  "<project> points.ply", a mesh as "<project>.ply".
- A refused save says "Not saved: " and the real reason ("Not saved: stop the capture first").
- A save that finds a recorder still active says "the capture files are still being written; nothing
  was saved or moved — save again when the capture has stopped", not that a prefix was saved.
- A raw recording that cannot be staged stops the save before anything is published: "the raw
  recordings in <folder> could not be staged in <place> (<reason>); nothing was published — the
  originals stay in staging". A later note that they stayed after a complete save says to save again;
  neither message says the recording was moved or deleted.
- An interrupted save is explained in one plain sentence, not as a generic "cleanup", and it never
  leaves the user unable to save again. A save is written whole into its own folder first and then
  swapped in file by file — the old file into the save folder, then the new one into its place, the
  project file last. A save that cannot finish while the app runs goes back at once and says
  "<file> could not be put in place (<reason>); the project on disk is unchanged" — it never claims
  the scan is saved. An unfinished swap exists after a crash or a power loss, or when a running save
  could not put its files back either: the open finishes
  it when every staged file is whole ("the last save was interrupted and has been finished now; the
  project is complete"), or puts the old files back when every old file is there ("… could not be
  finished; it has been put back — the project is as it was before that save"), finishing being
  preferred; a file another program holds is retried for about two seconds, then the sentence says
  "<file> is used by another program; try again". What fits neither is moved aside as
  "unfinished-save-<date>-<n>" next to the project, with one sentence — "the project may hold files
  of two saves; <name> holds the rest of the interrupted save — keep that folder until the project
  has been checked" — and saving and opening work again from then on; the folder is never called
  deleted, and later opens do not mention it again. A save says "saved" only when its own swap has
  finished. A folder of a program that may still be running is left untouched and says so: "<who>
  may still be saving this project; nothing was touched — wait for it to end, then try again". A
  read-only open writes nothing and says which whole state it read; where the files are partly in
  place it refuses and says that opening normally (with the lock) sorts it out.
- Undo and Redo of a capture say what became of the scan: "Undid Scan Pass 2 · Pass 2 is out of the
  project · Redo brings it back".
- Values carry their unit; a size says what is measured ("mm rim" for the length around a hole).
- Make Solid's offset summary says what it did with each pass in one line: "Scan 3 moved 0.15 mm
  along its surface". A correction it did not apply is one short line — "correction refused",
  "correction reduced to fit the other passes" or "correction replaced by an offset-only
  correction" — with the full reason in its tooltip; a further refusal after the pass already
  moved says "further correction refused". "Worst pair: … mm RMS" is the pair of passes that
  agreed worst before → after. The card lists every line; the status line shows the problems
  first, at most four, and "… and N more in the Make Solid card". Nothing is shown when no
  correction ran (one pass, or offsets off).
- Merge says which passes it took whole because isolation is not sure: "Scan 1 taken whole
  (isolation not sure: check it in Clean)" — the same passes Clean marks "not sure".
- The AI models are explained wherever they are offered (AI Object's cards on Clean and Scan, the
  AI Models dialog and the installer's "Download the AI models (about 600 MB) on first start" task)
  with the same two sentences: what they do, and that they download about 600 MB once and run on
  this PC without uploading scans or images. That sentence names the bundled Microsoft DirectML
  component's own licence and diagnostics notice (which the dialog shows in full), so the two are
  never read as a contradiction. The installer's checkbox is the consent; the app starts the same
  verified download on its next start and shows the licence notices in the dialog.
- The box comes first in every text of AI Object: a click alone often finds one part of an object with several
  colours (28 of 100 random clicks found the whole object, report `2026-12-27-ai-object-easy.md`).
- AI Object on Clean says what it is doing in one line: "Drag a box round the object in the picture", "Looking
  for the object…", "Checking all pictures: 12 of 40" (with **Cancel Search**), "Marking the
  points…", "Object found: Keep Object deletes the red points". After a cancel or an error: the
  plain reason and **Try Again**; the raw error is under Details. A click beside the object is taken
  back: "Nothing found there: drag a box closely round the object, or choose another picture". The result
  counts what is kept, what is deleted (red), how much of it is in no picture with the object, and in
  how many pictures the object was found; when that is fewer than half, a warning says so and Keep
  Object still works. Found in none: Keep Object is grey with that reason.
- AI Object on Scan has one state (`app_only_object::ObjectState`), and the dock, the card, the
  colour picture's caption and the alert say it in their own length: "Choose the object" (nothing
  is captured until then), "Getting the AI ready…", "Looking for the object…", "Object chosen:
  press Start" ("Same object as the last pass" while that pass is in the project), "Object found:
  only it is captured", "Object lost: nothing is captured". The alert has the button that goes on
  (**Choose the Object**, **Choose Again**). A setup that cannot do it is said as what happens:
  "The next pass is captured whole · colour is off for this scan", also while the AI models are
  missing (never "nothing is captured" beside it).
- After Stop the status line and the Pass finished strip say what AI Object left out, the biggest
  reason first: "Capture stopped · 41 200 points · 120 frames left out: 80 while the object was
  lost, 40 before the object was found". Nothing captured at all is a warning with its reason.
- After an install the app goes on with what the user wanted: Clean's tool starts, Scan switches to
  Only the Object and asks for the click. Where the faster models did not come with it, the status
  line keeps that warning, and the card on Scan says "The faster models are missing: a scan of only
  the object would lag". A failed download or install says so in plain words; the
  raw reason is under Details in the AI Models dialog, from both cards (**AI Models…**). Removing
  the models asks first.
- Without a suitable graphics card both cards say that the AI runs on the processor: a long pass can
  take several minutes in Clean, and a scan of only the object may capture nothing.
- After Keep Object the toast names the next pass without a chosen object: "Scan 1: kept 120,000 of
  300,000 points · Scan 2 has no object chosen yet", with **Next Pass**.
- A pass placed against passes it shares no surface with (the two faces of a thin wall) says so
  where its result is shown (Align card, Align All pass and pair rows, the selected pass): the
  row "Found by: Through the wall" and the line "Placed as the other side of a 3.7 mm wall" (one
  decimal, never "found through the wall" in the line, which is the preview status's own
  wording: "Aligned Scan 2 as the other side of a 3.7 mm wall"). Its tooltip gives the measured
  thickness and spread, the share of the pass paired, and how many of the thicknesses tried found
  it. A weak one (found at one thickness only, under half of a pass paired, or not a Good fit)
  is a guess, never Good: "weak match through a wall" is its label, "Weak match through a wall ·
  not a confident result" its headline, and the status line says "placed through a wall on weak
  evidence · check it before Merge".
- The thickness of such a wall is only said as a plain number when it is known. Where the scans leave
  it open the line gives the range: "Placed as the other side of a wall, about 1.7 mm · the scans allow
  0.8 to 6.6 mm", and the placement is a guess ("wall thickness open"). The field **Wall thickness** (mm,
  empty = "found by Align") takes the measured one and **Place Again** aligns with it; then the line
  says "3.0 mm wall, your thickness". Say "the thickness you gave", never "typed", "known" or "caliper".
  A wall whose range was never worked out (placed by an older version) is "wall thickness not checked".
- How well the place *along* such a wall is known has a line of its own when it is 0.7 mm or worse: "Along the
  wall the place is known to about 1.8 mm". It is information, not a doubt: the verdict stays.
- Fill Holes names its holes by their size in the card, "Hole 4 · 31 mm rim · 5.0 mm across"
  (rim = boundary length, across = diameter), and its note says how to choose: "Click a hole in
  the view (or its row) to fill it or keep it open."
- Make Solid says in the status line how many marked places it kept open ("1 place kept open"),
  after the hole and marker counts. A mark that cut nothing is not counted, with its own reason:
  a mark off the part (or in an opening the solid already had) "lies outside the solid", and a
  mark with no usable direction (no normal or radius) "could not be cut": "1 of 2 places kept
  open: 1 mark lies outside the solid", "1 of 3 places kept open: 1 mark lies outside the solid,
  1 mark could not be cut", "no place could be cut open: 2 marks could not be cut".
- Make Solid's status line ends with what is left of the tunnels, after the offset problems. The
  count leaves out the places kept open (and open pieces of a solid that is not watertight). With
  "Close tunnels where the scan has no data" off: "6 tunnels or openings · turn on "Close tunnels
  where the scan has no data" if some are not in the part" (the status line names the checkbox by
  its full label). With it on: "2 tunnels closed · Undo if one was an opening", "6 tunnels closed,
  4 tunnels or openings left · Undo if one was an opening", "no tunnel could be closed · 6 tunnels
  or openings left". Nothing when there is no tunnel.

## 4. Window layout words (2026-12-11)

| Word | Meaning | Not |
| --- | --- | --- |
| **Dock** (context dock) | The free right end of the ribbon card: the stage's state in two or three lines (Scan: setup summary, depth / recording line, the reason Start is blocked or "Next: …"; Align: reference and aligned count, guess warning, **Settings**; Clean: works on, the automatic-object **Accept / Keep Whole Pass**; Mesh: mesh facts, **Offsets**; Export: source and file; Connect: scanner facts, **Scanner details…**). Reasons and warnings wrap; the setup line is cut with an ellipsis and complete in its tooltip. | "sidebar", "properties" in the interface |
| **Tool card** | The card at the top right while a tool, an alignment proposal, **Pass finished** / **AI Object** (Scan) or the scanner list / details (Connect) has something to show. Nothing is on the right otherwise. | "properties", "settings panel" |
| **Inspector** | The card next to the left column for the selected pass, the merged model or a keyframe: **Details…** in the browser's context menu, a keyframe row, or automatically on the Align stage for a pass with a problem. | "Selected pass card in the sidebar" |
| **Next step** | The ribbon button with an accent outline: the stage's next action (Find Scanners / Connect, Start, Align All then Merge, Plane Cut, Reconstruct, the chosen export format). | "default button" |

### 1.x Removed words (2026-12-12)

| Removed | Why |
| --- | --- |
| **Next pass**, **Object moved**, **Same position** (dock, Scan card, Scan Setup, `--auto` `same` / `moved` steps) | Every new pass is a completely fresh scan: its own frame, placed afterwards on the Align stage. Only **Continue Pass** assumes the object has not moved, and says so. The dock says "placed afterwards on the Align tab" once passes are placed; the notes and toasts say "start a new pass" where they used to say "Object moved". |
