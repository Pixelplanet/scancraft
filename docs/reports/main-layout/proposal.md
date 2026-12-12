# Main-window layout: the right sidebar moves into the top bar

Status: **proposal, 2026-12-11; implemented in a reduced form the same day (§9–§11); second round after the product owner's feedback on 2026-12-12 (§13).** The
design in §0–§8 is the original proposal; §9 lists which points of the UX review were taken,
§10 the points not taken with reasons, §11 what the implementation does and what is left.
The "before" screenshots `01`–`16` show the old window; the "after" screenshots are `after-*.png`. Written from the code at `6af626f` and from
screenshots of that build (`scancraft --mock --mock-modes pop4 --auto …` under Xvfb, software
rendering; the 16 PNGs in this folder, produced with the steps listed in §8).
The Scan Setup dialog (`docs/reports/scan-setup-redesign/`) stays exactly as it is.

## 0. Summary

1. The window is already "floating cards over a full-window 3D scene" (`ui_viewport.rs::central`):
   ribbon card on top, **Browser + Camera View** in a left column, a **Properties card** (280 pt
   wide, `ui_panels.rs::properties`) on the right with the stage's settings. The right card is
   permanent: every stage has one, even when it only repeats the ribbon (Align All) or the
   browser (Selected pass).
2. **Proposal:** remove the permanent right card. Its content goes to five places:
   - a **context dock**: the free right end of the ribbon card (it is 40–60 % empty on every
     stage): one flexible group with the stage's summary rows, its warnings and its decision
     buttons (Scan: setup summary, Next pass, the reason Start is blocked; Clean: works-on and the
     automatic-object Accept / Keep Whole Pass; Align: aligned count, guess warnings, settings
     popover; Mesh: mesh facts; Connect: scanner picker and facts);
   - a **tool card**: today's tool form, but a floating card at the top right that exists **only
     while a tool or a pending proposal is open** (Plane Cut, Make Solid, Reconstruct, Export,
     Accept / Reject of Align All, …). Same bodies, same footer, same Esc;
   - an **inspector card** next to the left column for "Selected pass / Merged model / Frame"
     (opened from the browser, not on every click);
   - two **small transient cards**: "Pass finished" (the pass strip after Stop) above the
     navigation bar, and the Scanner Wi-Fi card (a tool card);
   - **popovers** from dock / ribbon buttons for the rarely used settings (AI Mask, Merge
     settings, Use whole scene, scanner facts and capabilities).
3. **Left column:** one column, one width, two panes with a fixed priority: the **Camera View
   keeps its height** (it only ever shrinks by a fixed ladder with the window height); the
   **pass list takes what is left and scrolls inside**. The "Frames (n)" row under every pass
   goes (frames are listed on demand), so 8 passes need 8 rows, not 16. On stages that have no
   use for the camera (Clean, Align, Mesh, Export) the Camera View is not shown and the pass list
   gets the whole column.
4. **Top bar clean-up:** 13 of today's 52 buttons leave, merge or move (§3.4): the two
   always-disabled placeholders (Markers, Deviation), the duplicates (Import Scan / Add Project
   in the ribbon, Start-Pause-Stop, Connect / Disconnect, workspace card vs. connection pill,
   four export buttons), *Pass Colours* (a display option, goes to the view menu) and the rare
   destructive ones (Clear All, Delete Mesh), which move into menus.
5. **Viewport:** +294 pt of free width on every stage without an open tool (1440 wide: 884 →
   1178 pt between the cards, 61 % → 82 %; 1100 wide: 544 → 838 pt, 49 % → 76 %).
6. Risks are mostly layout tests and `--auto` steps with absolute coordinates (§6); none of the
   keyboard shortcuts depends on the sidebar.

## 1. The current window (measured)

Screenshots: `01-connect.png` … `16-export-card.png` (1440 × 900 unless the name says otherwise).

| Part | Where | Size | Code |
| --- | --- | --- | --- |
| App bar | top | 34 pt | `ui_shell.rs::app_bar` |
| Workspace card (scanner) | top left | 88 × 117 | `workspace_card` |
| Ribbon card: stage tabs (30) + button groups (86) | top | 117 pt high, up to the right edge | `ribbon`, `ribbon_groups`, `kit/ribbon.rs` |
| Browser | left, under the ribbon | 248 wide, up to the Camera View | `ui_panels.rs::browser` |
| Camera View | bottom left | image 220–400 wide + 28 gauge; ≈ 400 high at 1440 × 900, 350 at 1280 × 720 | `ui_viewport.rs::camera_inset` |
| Properties card ("sidebar") | right, from y ≈ 270 (under the axis triad) | 280 wide, as tall as its content (scrolls) | `ui_panels.rs::properties` |
| Navigation bar, status pill | bottom centre | — | `ui_viewport.rs` |
| Status bar | bottom | 24 pt | `status_bar` |

**What the screenshots show**

- The ribbon card is 1331 pt wide at 1440 and its buttons end at x = 685 (Scan), 808 (Align),
  632 (Clean), 520 (Mesh), 440 (Connect): there is 500–900 pt of unused ribbon on every stage.
- The right card is a stack of sections that each exist elsewhere too: *Camera* summary
  (duplicates the Camera View), *Align All* button (duplicates the ribbon), *Selected pass*
  (duplicates browser row + context menu), *Density* (duplicates Scan Setup → More settings).
- **The Camera View is shown on every stage** once a scanner is connected (see `09-clean.png`,
  `13-mesh.png`, `15-export.png`): 400 pt of the left column for an image nobody needs while
  cleaning or meshing.
- **Camera View vs. pass list.** Both cards live in one column. The Browser is whatever is left
  above the Camera View (`browser_bottom = inset_top − gap`, minimum 120 pt). The Camera View
  image width is `inset_size_limits`: at most 62 % of the content height minus the settings
  block, so a taller settings block (laser modes add rows) or a shorter window makes the image
  smaller (by the code; I did not run a laser mode); the browser gets the remainder.
  - I could **not reproduce a direct dependence on the pass count** with the simulator: image
    width is identical with 2 and 8 passes at 1440 × 900 (`02`, `05`) and at 1280 × 720
    (`06`, `07`). What does grow with passes is the browser: every pass is two rows (pass +
    "Frames (n)"), 8 passes are 16 rows ≈ 420 pt, but the list shows only 4 of the 8 passes at 1440 × 900,
    about 1½ at 1280 × 720 and 1 at 1100 × 680 (`05`, `07`, `08`), and scrolls inside a card
    that is only 120–290 pt high. If the product owner's impression is "the list pushes my preview
    down / makes it smaller", the likely sources are this squeeze (list and preview compete for
    one column) and the laser-mode settings rows; the proposal removes the competition rather
    than tuning it. Please confirm with the product owner which window size and scanner mode
    showed it (open question 1).
- Scan stage, after Stop (`04-scan-after-stop.png`): the right card is already too tall: pass
  finished strip + Next pass + Scan Setup summary + Camera + AI Mask + Density + Start Capture;
  the card scrolls and "Scan Setup" is half hidden behind the pinned footer.

## 2. Inventory

Frequency: **E** every scan / every project, **S** sometimes, **R** rarely.
"dup" = the same function exists a second time elsewhere in the window.

### 2.1 App bar (all stages)

| Element | What | Use | Note |
| --- | --- | --- | --- |
| Undo / Redo | step back / forward (Ctrl+Z / Ctrl+Y) | E | keep |
| History | timeline of steps | S | keep |
| New / Open / Save | project files (Open: right-click for folder) | E | keep (will become a *File* menu at < 1200 pt) |
| Import Scan, Add Project | add passes from files / other projects | S | **dup** of the Scan ribbon's *Add Passes* group; the app bar is where they stay |
| Project tabs | one tab per open project | E | keep |
| Connection pill | scanner state, click → Connect tab | E | **dup** of workspace card, browser device row and Connect stage |

### 2.2 Ribbon buttons per stage (`ribbon_groups`)

| Stage / group | Button | What | Use | Note |
| --- | --- | --- | --- | --- |
| Workspace card | scanner card | scanner name + link, click → Connect | E | dup of the pill (merge into one) |
| Connect / Device | Find Scanners | UDP + USB search | E | |
| | Connect | connect to the scanner picked in the card | E | merge with Disconnect into one toggle |
| | Connect by IP | form (address) | R | |
| | Disconnect | | S | **dup** (card button + ribbon + pill menu) |
| Connect / Simulator | Simulated Scanner | built-in simulator | S (R for users) | |
| Scan / Capture | Scan Setup | opens the setup dialog | E | |
| | Start | new pass (Space) | E | **dup** of the card's Start Capture |
| | Pause | pause / resume adding points | S | only meaningful while capturing |
| | Stop | stop (Space) | E | **dup** of the card's Stop Capture; Start and Stop are never both enabled |
| Scan / Aim | Live Preview | camera image without capturing | E | |
| | Camera View | show / hide the Camera View | S | **dup** of the card's "Show Camera View" |
| Scan / Add Passes | Import Scan | PLY / OBJ / STL | S | **dup** of app bar |
| | Add Project | passes of other projects | R | **dup** of app bar |
| Scan / Session | Clear All | remove every pass and result | R | destructive, one click |
| Align / Register | Align All | all passes against each other | E | **dup** of card button |
| | Align Pass | selected / next unaligned | S | also in the pass context menu |
| | Point Pairs | manual alignment | S | also in the context menu |
| | Markers | — | – | **always disabled** placeholder |
| Align / Project | Refine All | joint fine-tune | S | |
| | Merge | fuse the included passes | E | |
| Align / Orient | Auto Orient, Datums, Scale | orient / scale the project | S / R / R | |
| Align / Inspect | Pass Colours | pass colours on this tab | S | a **display** option, not a command |
| | Deviation | — | – | **always disabled** placeholder |
| Clean / Filter | Plane Cut | cut the table | E | |
| | Isolate Object | keep the object | E | |
| | AI Segment | SAM 2.1 object pick | S | |
| | Outliers, Remove Strays, Crop Box, Downsample | filters | S, S (laser only), R, R | |
| Clean / Reset | Reset Cleaning | back to as-scanned | S | also in the pass context menu |
| Mesh / Create | Reconstruct, Make Solid | surface / watertight solid | E (one of the two) | |
| Mesh / Refine | Smooth, Decimate, Fill Holes | | S, S, S | |
| Mesh / Manage | Delete Mesh | | R | undo covers it |
| Export / Points, Mesh | Point Cloud PLY, Mesh PLY, OBJ, STL | open the export card | E (one) | **dup** among themselves: the card has a *Format* dropdown, so four buttons are four presets of one form |

### 2.3 Right sidebar per stage (`stage_body`, `tool_body`, `selection_section`)

The card title is the stage ("Scanner", "Scan Settings", "Alignment", "Cleaning", "Mesh",
"Export") or the open tool. "Selected pass" is appended to every stage's card.

| Stage | Element | What | Use | New place |
| --- | --- | --- | --- | --- |
| Connect (not connected) | Found scanners list + Connect + Find Scanners | pick and connect | E | dock: scanner picker + Connect |
| Connect (connected) | Model, Vendor, Serial, Firmware, Link, Depth, Range | facts | R | dock one-liner + popover (all rows) |
| | Capabilities (fold) | IMU, RGB, turntable, markers | R | same popover |
| | Scanner Wi-Fi (fold) | own network / join a network, Apply, Restart Scanner | R | tool card "Scanner Wi-Fi" from a ribbon button |
| | Disconnect | | S | dock toggle |
| Scan | Pass strip (after Stop) | stats, Continue This Pass / New Pass Same / Other Settings | E | "Pass finished" card above the nav bar |
| | Next pass: Object moved / Same position | segmented + explanation | E | dock |
| | Scan Setup summary + Change Setup… | one-paragraph summary, depth window, raw recording | E | dock (summary line + the ribbon's Scan Setup) |
| | Marker map status (Global Marker) | which map | S | dock line (only with Global Marker) |
| | "Connect a scanner…" / mode-blocked warning | why nothing can start | E when it applies | dock line, amber |
| | Camera (fold) | exposure / gain / depth range summary | – | **delete**: duplicate of the Camera View |
| | AI Mask (experimental) | live mask controls, install | S | popover from an "AI Mask" Aim button |
| | Density (fold) | point budget | R | **delete**: it is in Scan Setup → More settings |
| | Start Capture / Stop Capture + reason line | the primary action, pinned footer; the line above says why it is disabled or "Space starts…" | E | the ribbon's Start / Stop (one button, primary style when ready) + the reason line in the dock |
| Align | Reference, Aligned x of y, To align | summary | E | dock |
| | "Placed by a guess…" warning | amber | S (important) | dock chip + tooltip, amber dots stay in the browser |
| | Note (what to do next) | one sentence | E | dock second line |
| | Align All | primary button | E | **delete** (ribbon has it) |
| | Object: Use whole scene | checkbox | R | popover "Settings" in the dock |
| | Merge: remove outliers, threshold | | R | same popover (also from the Merge button's drop arrow) |
| | Live tracking | state, RMS (only during a capture) | S | Scan dock's recording line |
| | Proposal (Align Pass / Align All / Orient): rows, Next Placement, **Accept / Reject** | decision | E | **tool card** (decision card), unchanged body |
| | Point Pairs, Datums, Scale forms | tools | S, R, R | tool card |
| Clean | Works on, Points, Cleaned x of y | summary | E | dock |
| | Note (tools work per pass) | | – | tooltip of the dock's (i) |
| | Object: automatic choice → Accept / Keep Whole Pass | decision | E when shown | dock banner (two buttons) |
| | Tool forms: Plane Cut, Isolate, AI Segment, Outliers, Strays, Crop, Downsample | tool settings + Apply / Cancel | E / E / S / S / S / R / R | tool card |
| Mesh | Vertices, Triangles, Area, Volume, Watertight | mesh facts | S | dock one-liner + popover |
| | Offsets (after Make Solid) | corrections | S | tool card of Make Solid + the same popover |
| | Tool forms: Reconstruct, Make Solid, Smooth, Decimate, Fill Holes | | E / E / S / S / S | tool card |
| Export | Format, File, Source, notes, Export button | | E | tool card (one *Export…* button opens it) |
| all | Selected pass: name, source, points, size, setup, alignment + quality rows, Both ways, Object, Cleaning, Merge weight, Include in Merge, Continue Pass, Scale from Lengths…, Reset Cleaning, Keep Whole Pass, Convert Metres to mm | inspector | S (Align: E) | inspector card |
| all | Merged model: points, from, summary | | S | inspector card |
| all | Frame: keep / discard a keyframe | | R | inspector card |
| all | Save Project | already a centred modal | S | unchanged |

### 2.4 Left column

| Element | What | Use | Note |
| --- | --- | --- | --- |
| Browser: scanner row | state, click selects | S | dup of pill and workspace card |
| Browser: Scan passes | eye, rows, status dot, context menu (Continue, Align, Make Reference, Include, Delete …) | E | |
| Browser: "Frames (n)" row under every pass | expandable list of keyframes | R | doubles the list height; moves to the inspector / context menu |
| Browser: Results (Merged model, Mesh) | | E | keep |
| Camera View: image, IR / Depth / Colour, gauge, marker legend | | E on Connect / Scan, never elsewhere | show only there |
| Camera View: exposure, gain, near, far, laser rows | settings | E | keep, in the Camera View |

## 3. Proposed layout

### 3.1 Principles

1. **One permanent thing per place.** Stage tabs and tools in the ribbon, the stage's *state* in
   the dock at the ribbon's right end, objects in the left column, everything else only while
   it is in use.
2. **Nothing that explains a disabled or risky action moves away from that action.** The
   reason Start is blocked sits beside the Start button, not in a card that may be scrolled.
3. **No layout shift.** The dock is one fixed-height group; its content changes, its size does not.
4. **The Camera View is never smaller because of the list.** The list yields to the camera, and
   the camera yields only to the window height, in fixed steps (§3.3).
5. **Reuse the bodies.** `tool_body`, `selection_section`, `align_body`'s proposal part, the
   Scan card parts (`summary_block`, `pass_strip`, `next_pass_row`) stay functions; only the
   frames they are drawn in change. Wording stays as in `ui-wording.md`.

### 3.2 Window anatomy at 1440 × 900 (Scan, ready to capture, one tool-free state)

```
+--------------------------------------------------------------------------------------------------+
| ScanCraft | undo redo hist | new open save | import add | [ demo ● x ]            ( POP 4 connected)|  34
+---------+----------------------------------------------------------------------------------------+
|         | Connect  [Scan]  Clean  Align  Mesh  Export                                            |
| POP 4   +-------------------------------+--------------------------+-----------------------------+
| USB     |  Capture            Aim       |  Setup                                                 |
|         | [Setup] [> Start] [||]  [Preview] [Camera] [AI Mask v]   Full-field HD . Feature .     | 117
|         |                                |  Everyday . 0.5 mm . handheld . colour        (i)     |
|         |                                |  Next pass  (Object moved | Same position)            |
+---------+--------------------------------+---------------------------------------------------------+
| Browser            90,014 pts |                                                  [triad]         |
|  POP 4             preview .  |                                                                   |
|  v Scan passes            2   |                                                                   |
|    v Pass 1         46,699 .  |                                                                   |
|    v Pass 2 (fl.)   43,315 .  |                   3D view                                         |
|  v Results                0   |                (all of it, no card on the right)                  |
|     Merge or mesh to add ...  |                                                                   |
+-------------------------------+                                                                   |
| Camera       [IR|Depth|Colour]|                                                                   |
| Exposure ----o---- 3.00 ms    |                                                                   |
| Gain     o--------- 1         |                                                                   |
| Near     ---o------ 250 mm    |                                                                   |
| Far      --o------- 500 mm    |                                                                   |
| +--------------------+ ||     |                  ( . Live preview )                               |
| |  camera image      | ||     |              [ orbit pan zoom fit home ... ]                      |
| +--------------------+ ||     |                                                                   |
+-------------------------------+-------------------------------------------------------------------+
| Connected to POP 4                                      Tracking - | 15 fps | 90,014 points | ...   |  24
+--------------------------------------------------------------------------------------------------+
```

The left column is **one** column of **one** width (today 248 for the browser and 290–400 for the
camera, so the right edges do not line up). It takes the Camera View's width (220–400, the
existing grip keeps resizing it); the browser stretches to the same width, which also gives the
pass names more room.

With a tool open the **tool card** appears at the top right, in the place the old card started
(under the triad), the same 280 pt width, with the same header, body, scroll and pinned
Apply / Cancel footer. It is the only thing on the right, and only while open.

### 3.3 The left column: how it shares its height

Two panes in one column, between the ribbon and the status bar (height *H*; at 1440 × 900
*H* = 703, at 1280 × 720 *H* = 525, at 1100 × 680 *H* = 485):

| Rule | Detail |
| --- | --- |
| **Camera View has priority and a fixed height.** | Its natural height depends only on its width, its settings rows (4; 5–7 in laser modes) and the marker legend: ≈ 400 pt at width 290 at 1440 × 900. The pass list never takes from it. |
| **The pass list is the remainder and scrolls inside** (`ScrollArea`, its header stays). | At 1440 × 900 that is ≈ 290 pt = 9 rows; with the "Frames (n)" rows gone, 8 passes + scanner + group + results = 12 rows scroll by 3 rows, and the selected row is scrolled into view. |
| **Camera ladder for short windows** (decided by *H* only, never by the pass count): | (1) *H* ≥ 640: full Camera View at the user's width, min 220. (2) *H* < 640 (1280 × 720 is 525): the settings fold into a gear popover on the Camera header (the row the scanner's + / − change stays visible as a one-line chip), image keeps its size: ≈ 215 pt high, list ≈ 300 pt = 10 rows. (3) *H* < 420: the Camera View is a header strip (40 pt) that opens as an overlay over the list ("swap"). |
| **Only on stages that need it.** | Camera View shown on **Connect** and **Scan**, and on any stage while a preview or capture runs (so it is never hidden from a running capture). On Clean, Align, Mesh, Export the pass list takes the whole column (≈ 650 pt = 25 rows at 1440 × 900). The ribbon's *Camera View* button still shows / hides it by hand; that choice is remembered per stage type (Scan stages vs. others). |
| **Browser rows.** | No "Frames (n)" row per pass. A pass row keeps eye, name, point count, status dot, context menu; double-click or the context menu entry *Frames…* opens the frame list in the inspector card. |
| **Pass count never moves the Camera View.** | It is anchored to the column's bottom and its size is not an input to the list's size. |

### 3.4 Top-bar button changes

Counted against the 52 buttons today (app bar 8, workspace card 1, ribbon 43).

| Change | Buttons | Why |
| --- | --- | --- |
| **Remove** (disabled placeholders) | Align: *Markers*, *Deviation* | never enabled; they take 2 × 70 pt of the busiest ribbon. Re-add when the function exists. |
| **Remove** (duplicate of the app bar) | Scan: *Import Scan*, *Add Project* (the *Add Passes* group goes) | the app bar has both; the empty-view hint names *Import Scan…* |
| **Move to a menu with confirmation** | *Clear All* → app bar *File ▾ → Clear Project…*; *Delete Mesh* → context menu of the Mesh row in the browser | rare and destructive; Undo exists for the mesh |
| **Merge** | Scan: *Start* + *Pause* + *Stop* → *Start / Stop* (one button, primary when ready; *Pause* only while capturing); Connect: *Connect* + *Disconnect* → one toggle; *workspace card* and *connection pill* → one (pill) | the opposite states are never both enabled |
| **Merge** | Export: *Point Cloud PLY*, *Mesh PLY*, *OBJ*, *STL* → *Export…* (the card has the Format dropdown) | four presets of one form |
| **Move (is a display option)** | Align: *Pass Colours* → the viewport's display menu (last button of the navigation bar) | not a command |
| **Move into the dock** | the sidebar's Start Capture reason, summary, Next pass, Align / Clean / Mesh summaries | §3.5 |
| **New** | Scan: *AI Mask ▾* in *Aim* (popover with today's AI Mask section); Connect: *Scanner Wi-Fi…*; Align: a *⚙* in the dock (settings popover) | where the sidebar's rare sections go |
| Keep | the other 39 | |

Net: 52 → 39 buttons, plus 3 new popover entries. Ribbon width needed (button ≈ 62–70 pt):
Scan 370 + dock (min 380) = 750; Align 520 + dock (min 300) = 820; Clean 530 + dock 300 = 830;
all fit the 991 pt a 1100-wide window gives the ribbon card.

### 3.5 The context dock, per stage

The dock is the rightmost, flexible group of the ribbon card (same 86 pt height, a caption like
the other groups: *Setup*, *State*). It has **two text lines + one action row at most**; a
longer text is ellipsised and complete in its tooltip and in the **(i)** popover that holds the
full rows (today's rows, unchanged). Warnings use the status-line colours of today
(`t.warning`, `t.error`).

**Connect**
```
| Device                            | Simulator | Scanner                                              |
| [Find] [Connect by IP] [Wi-Fi...] | [Sim.]    | [ POP 4 . USB v ]  [ Connect ]        not connected  |
|                                   |           | None found yet: Find Scanners, by IP or Simulated.   |
connected:
|                                   |           | POP 4 . USB . firmware 5.3.99 . 150-400 mm       (i) |
|                                   |           | [ Disconnect ]                                       |
```
(i) = Model, Vendor, Serial, Firmware, Link, Depth, Range + Capabilities (the facts rows).

**Scan** (ready / blocked / capturing)
```
| Capture                | Aim                          | Setup                                                    |
| [Setup] [> Start] [||] | [Preview] [Camera] [AI Mask] | Cross Lines . Marker . Shiny / metal . 0.3 mm . handheld |
|                        |                              | ! Connect a scanner first.            <- Start's reason  |
|                        |                              | Next pass: ( Object moved | Same position )        (i)  |
capturing:
|                        |                              | * Recording Pass 3 . 80,088 points . 51 frames          |
|                        |                              | Tracking OK . 0.08 mm RMS . loss: none      [ Stop ]    |
```
- **Start's disabled reason** sits on the dock's second line in amber and is the tooltip of the
  disabled ribbon button (as `rb` does today); when nothing blocks: "Space starts a new pass with
  the setup above." in dim text, exactly the text of `capture_button`.
- The *Start* ribbon button takes the primary (accent) style while it can start, so the primary
  action keeps its weight although it is no longer a full-width button.
- Marker map status (Global Marker) and the "Mixed settings" notice replace the second line when
  they apply.
- (i) shows the pass-strip-free parts: depth window, recording state, density.
- **Pass finished card** (after Stop; today the first block of the Scan card): a card of 360 pt
  centred above the navigation bar, same content (name, "Not aligned", frames, points, keyframes,
  the three buttons Continue This Pass / New Pass, Same Settings / New Pass, Other Settings…, the
  Continue hint). It closes with × or when a capture starts, another stage opens or a pass is
  selected; the dock's *Next pass* control stays visible next to it.

**Clean**
```
| Filter  [Plane][Isolate][AI Seg][Outliers][Strays][Crop][Downsample] | Reset | State                          |
|                                                                      | [Reset]| Works on Pass 1, Pass 2 . 90,014 pts |
|                                                                      |        | Cleaned 0 of 2             (i)       |
automatic object choice pending (banner replaces the second line):
|                                                                               | Pass 1: Merge uses the automatic object.   |
|                                                                               | [ Accept ]  [ Keep Whole Pass ]            |
```

**Align**
```
| Register ... | Project ... | Orient ... | State                                                       |
|              |             |            | Reference Pass 1 . Aligned 1 of 2 . To align: Pass 2   (i) |
|              |             |            | ! Placed by a guess: Pass 3 - check before Merge     [gear]|
```
[gear] = popover *Align settings*: Use whole scene, Merge (remove outliers, threshold, the weight
note). The *Merge* ribbon button gets a ▾ that opens the same popover's Merge part.
A pending proposal (Align Pass, Align All, Refine, Auto Orient) opens the **tool card** with
today's rows and Accept / Reject; the dock then says "Proposal: see the card".

**Mesh**
```
| Create ... | Refine ... | State                                                   |
|            |            | 120,340 triangles . 3.2 cm2 . watertight . 12.1 cm3 (i)|
|            |            | (none) "Reconstruct builds a surface from the merged model..." |
```
**Export**
```
| Export        | State                                                                    |
| [ Export... ] | Merged model . 90,014 points -> E:\...\part.ply                    (i)  |
```

### 3.6 Tool card (transient) and decision cards

- One mechanism for every form: `properties()` stays, but returns `Rect::NOTHING` unless
  `app.tool.is_some()` or a proposal (`align_preview`, `poses_preview`, `orient_preview`) is
  pending. Position: top right under the triad (as now), max height = free height above the
  navigation bar, pinned footer (Apply / Cancel or Accept / Reject), × and Esc close it.
- Tool-opened state is the same as today (`app.tool`); a tool opened from the ribbon button
  toggles it as today.
- A form of ≤ 3 rows (Outliers, Downsample, Smooth, Decimate, Connect by IP) could later be a
  popover under its ribbon button; not in the first step (two mechanisms double the layout
  tests).
- The viewport reservations that tools make today (Point Pairs split view and AI Segment split
  view keep clear of `PROPERTIES_WIDTH`; Plane Cut handles; the navigation bar's centring) keep
  using the tool card's rectangle **only while it is open**; with no tool they use the whole
  width.

### 3.7 Inspector card (Selected pass / Merged model / Frame)

- Opened by: the pass row's *Details…* (context menu and the ⓘ that appears on hover),
  Enter / double-click on the row, and automatically when a pass is selected **on the Align
  stage** (its alignment quality, Merge weight and Include in Merge are what that stage is
  about); closed by ×, Esc, or leaving the stage.
- Position: floating, directly right of the left column at the top of the viewport (so it never
  meets the tool card at the right edge); width 280, scrolls.
- Body: today's `selection_section` (and `frame_body`), unchanged. The browser row keeps the
  alignment dot and the tooltip with the same facts.

### 3.8 Where each status text and warning lives

| Text today (sidebar) | Where it lives now | Why there |
| --- | --- | --- |
| Start Capture's reason ("Connect a scanner first", mode blocked, …) | dock line 2 (amber) + tooltip of the disabled ribbon *Start* | next to the button; also still the status-bar toast when Space is pressed |
| "Space starts a new pass with the setup above." | dock line 2 when nothing blocks | |
| Scan Setup summary, depth window, recording | dock line 1 + (i) | |
| Pass finished strip | Pass finished card | needs room for three buttons |
| Next pass: where is the object? | dock segmented control | |
| Align: Reference / Aligned / To align / guess warning | dock | the warning is amber and stays visible on all Align tool states |
| Align proposal rows, Ambiguous, Placement n of m, Accept / Reject | tool card (decision) | same body and the same footer rule |
| Clean: Works on / Points / Cleaned | dock | |
| Clean: automatic object, Accept / Keep Whole Pass | dock banner | a pending decision, like the Align proposal |
| Tool-blocked reason (`tool_blocked`, a status line at the top of every form) | tool card top (unchanged) + tooltip of the ribbon button (`rb`, unchanged) | |
| Mesh facts, Offsets | dock + (i); Offsets also in the Make Solid card | |
| Export "Saves to…", "mesh not in this export" | tool card (unchanged) | |
| Scanner facts, Capabilities, Wi-Fi | (i) popover; Wi-Fi tool card | |
| Selected pass rows and warnings (Weakly held, Placed by a guess, Object not sure → Keep Whole Pass) | inspector card; the same two warnings also in the dock when they concern the Align summary | |
| Plane Cut toast, status bar line, viewport status pill, scan progress | unchanged (viewport / status bar) | |

### 3.9 Small windows

| Window | Left column | Top | Right |
| --- | --- | --- | --- |
| **1440 × 900** | Camera View full (≈ 400), list ≈ 9 rows | ribbon 117, dock 380–750 wide | free; tool card 280 on demand |
| **1280 × 720** | *H* = 525: camera ladder step 2 (settings in the gear popover, ≈ 215 high), list ≈ 10 rows | dock ≥ 380 wide on Scan (ribbon card 1171 wide, groups 370) | free; tool card top-aligned, up to 410 pt high, scrolls |
| **1100 × 680** | *H* = 485: ladder step 2, list ≈ 8 rows; the column is 220 wide (camera minimum) | the ribbon card is 991 wide: Scan 370 + dock 620; Align 520 + dock 470, Clean 530 + dock 460; at < 1000 the group captions are dropped and the ribbon is 14 pt lower-profile (103); the dock shows line 1 only, line 2 as an amber chip | the tool card 280 wide leaves 540 pt of 3D view; the inspector and the tool card are never open together at this width (opening one closes the other) |
| **< 1000 wide** | out of scope (today it is already cramped) | the app bar's file buttons fold into a *File ▾* menu | |

Both the viewport (the 3D view is drawn full window already) and the camera centre can use the
freed width: optional second step, shift the orbit centre to the middle of the free area so the
model is not drawn behind the left column.

### 3.10 What changes for the viewport

- 3D view area without a tool open: 1440 → **1178** pt between the left column and the right edge
  (was 884), 1280 → 1018 (was 724), 1100 → 838 (was 544).
- The right edge no longer reserves 294 pt in `inset_size_limits`, the navigation bar's centring,
  Point Pairs / AI Segment split panes and the toast; they use the tool card only while it is
  open.

## 4. How this answers the product owner's points

| Request | Answer |
| --- | --- |
| "get rid of the permanent sidebar" | §3: dock + transient tool card + inspector; nothing permanent on the right |
| "move these buttons and functions into the top bar where we have plenty of space" | the dock uses the empty right of the ribbon card (§3.5) |
| "rework which buttons we need up there at all" | §3.4: 13 buttons removed / merged / moved to menus, 3 popover entries added |
| "preview must not shrink because of the pass list" | §3.3: fixed priority, list scrolls in the remainder, no Frames rows, no camera on stages that do not use it |

## 5. Implementation steps (each a reviewable chunk, each keeps the build green)

1. **Left column** (`ui_viewport.rs`, `ui_panels.rs::browser`): column height budget, camera
   ladder, no Frames row, `inset_size_limits` without `PROPERTIES_WIDTH`, camera only on Connect /
   Scan. Smallest, independent, fixes the product owner's finding on its own.
2. **Tool card only while open** (`properties` returns nothing otherwise; stage bodies not yet
   removed, they move in step 3).
3. **Dock** (new `kit::ribbon` group kind that hosts a closure; `ui_dock.rs` with one function
   per stage reusing `summary_block`, `next_pass_row`, `align_body` rows, `clean_body`, `mesh_body`,
   `connect_body`); delete the sidebar sections that are duplicates (Camera, Density, Align All).
4. **Ribbon clean-up** (§3.4) including *Start / Stop* merge, export merge, menus and the
   confirmation for Clear Project.
5. **Pass finished card, inspector card, popovers** (AI Mask, Align settings, scanner facts).
6. Tests, `--auto` steps, docs, screenshots (below).

## 6. Risks

| Risk | Detail | Mitigation |
| --- | --- | --- |
| **Layout tests** | `app.rs` calls `ui_panels::properties` (2 tests: Save Project returns `Rect::NOTHING`, the card rect), `selection_for_test` (2), `tool_form_for_test` (1), `mesh_card_for_test`, `camera_inset_for_test` / `InsetLayout` / `INSET_*` (≈ 8 tests: settings above image, default footprint, clamp, sliders share a track, "small window keeps settings shown" → becomes the ladder), `ui_shell::ribbon_groups` (the disabled-reason rule) and `ribbon`, `PROPERTIES_WIDTH` in a text-width test (`app.rs:9568`). About 25 of the 339 `app.rs` tests; the other ~65 `ui_*` references are state helpers (`status_text`, `laser_summary`, `camera_controls`, `refined_verdict`, …) that do not move. | keep the body functions and test helpers; rewrite the 8 camera-inset tests for the ladder; keep `ribbon_groups` as the single source of button state so the "disabled button carries its reason" test still runs unchanged |
| **Texts pinned by tests or docs** | button texts "Start Capture", "Stop Capture", "Change Setup…", "Show Camera View", card titles "Scan Settings", "Alignment", "Cleaning"; `docs/architecture/ui-wording.md` defines *Camera View* ("bottom left"), *Scan Setup* ("Scan card"), *Pass strip* ("in the Scan card") and the button rule "Start Capture … `kit::wide_button` full width" | decide the new names first (open question 3); update the glossary in the same step; keep the strings where the functions are reused |
| **`--auto` steps** | most steps call app methods (`start`, `stop`, `strip:`, `setupstart`, `space`, `tool:`, `accept`) and survive. Steps with **absolute window coordinates** do not: `drag:x,y,dx,dy` (Plane Cut / Crop handles, camera), `rclick:x,y`, `hover:x,y`, `liveclick:` / `livebox:` (the Camera View image), and every recorded screenshot recipe that used them (docs/reports, pool jobs). | none of the proposed moves changes the 3D view's own geometry for drags in the middle; document the moved cards; add `--auto` steps `dock:<…>` only where a click is really needed (e.g. open the inspector) instead of coordinates |
| **Keyboard** | Space (start / stop, `shortcuts`), F (fit), Esc (closes display menu, then the tool), Ctrl+Z / Y, Plane Cut Up / Down; none is bound to the sidebar. Esc must also close the new popovers / inspector (order: popover → inspector → tool). `egui_wants_keyboard_input` stays the guard while a text field in the dock (scanner picker, marker map name) is focused. | add the popover and inspector to the Esc chain; test it |
| **Shared layout constants** | `PROPERTIES_WIDTH` is used by `central` for the Point Pairs and AI Segment split areas, the navigation bar's `nav_area`, `inset_size_limits` (`room_w`) and the toast; `Cards::new` positions the ribbon. | one `RightReserve` value (0 or the tool card width) read by all of them |
| **Ribbon widget** | `kit::ribbon_card` paints fixed groups of icon buttons; the dock needs text, a segmented control and buttons inside a group, wrapped text and tooltips, at a fixed height. That is the largest new piece of kit code. | a `RibbonGroup::Custom` that hands a child `Ui` of the group's rectangle to a closure; the existing hit-testing / disabled-reason code stays for buttons |
| **Ribbon crowding at ≤ 1100** | Align (520) and Clean (530) leave 460–470 pt for the dock | dock collapses to one line + chip below 1000 pt (§3.9); verified only on paper, a prototype screenshot at 1100 must come before the step is approved |
| **Discoverability** | users who find a setting in a card (Merge outliers, Use whole scene) now find it behind a ⚙ / ▾; AI Mask was a visible section | label the buttons (*AI Mask ▾*, *Align settings*), keep the tooltips of the sidebar notes, and put a badge dot on the ⚙ when a setting differs from its default |
| **Pending decisions hidden** | an Align proposal or the automatic-object choice must not be missed once the card is not permanent | both open their card / banner automatically (as today), the stage tab gets the existing amber dot; Merge stays blocked while a proposal is pending (unchanged) |
| **Not verified** | no real scanner (none here), no Windows window; screenshots are Linux / Xvfb software rendering of the simulator; the pass-count dependence of the Camera View was not reproduced (§1) | prototype the left column first (step 1) and let the product owner see it on his machine |

## 7. Open questions for the product owner

1. On which window size and with which scanner mode did the preview shrink with the number of
   passes? (I could not reproduce a change of the image size with 2 vs 8 passes at 1440 × 900 or
   1280 × 720 in the simulator.)
2. Should the inspector open automatically when a pass is selected on the Align stage (proposed),
   or only on request everywhere?
3. Are *Setup* and *State* good captions for the dock groups, or should the dock take the stage
   name (*Scan*, *Clean*, …)?
4. *Camera View* on Clean / Align / Mesh / Export: hidden (proposed) or kept, collapsed to its
   header?
5. Do you want the *Pass finished* strip to stay until dismissed (proposed) or fade after a
   few seconds?
6. The Align ribbon has no room for *Markers* and *Deviation* until they exist: remove (proposed)
   or keep as disabled stubs?

## 8. How the screenshots were made

Linux, `Xvfb :99` (1600 × 1000), `WINIT_UNIX_BACKEND=x11`, `LIBGL_ALWAYS_SOFTWARE=1`, `WAYLAND_DISPLAY`
unset, `target/release/scancraft --mock --mock-modes pop4 [--open <demo project>] --auto
"size:W,H,wait:40,<steps>,shot:<png>,quit"`; the demo project from `scancraft --demo-project <dir>`
(2 passes; 8 passes: `addproject:<dir>` three times). Compressed with `pngquant --quality=40-70`.

| File | Stage / state | Steps after `size` |
| --- | --- | --- |
| `01-connect.png` | Connect, simulator connected | `stage:connect` |
| `02-scan-2passes.png`, `02a-scan-1pass.png` | Scan, ready (2 passes) / one pass just captured | `stage:scan` / `stage:scan,start,wait:90,stop,wait:60` |
| `03-scan-capturing.png` | Scan, capturing | `stage:scan,start,wait:90` |
| `04-scan-after-stop.png` | Scan after Stop: the pass strip | `…,start,wait:90,stop,wait:90` |
| `05`, `07` | Scan with 8 passes at 1440 × 900 and 1280 × 720 | `addproject:<dir>` ×3, `stage:scan` |
| `06`, `08` | Scan, 2 passes at 1280 × 720 and 1100 × 680 | `stage:scan` |
| `09`, `10` | Clean; Clean with the Plane Cut card | `stage:clean` / `…,tool:planecut` |
| `11`, `12` | Align; Align All proposal | `stage:align` / `…,alignall,wait:400` |
| `13`, `14` | Mesh; Make Solid card | `stage:mesh` / `…,tool:makesolid` |
| `15`, `16` | Export; Export card | `stage:export` / `…,tool:export` |

The simulator names itself "Virtual Pro 3D"; no serial number or personal data is on screen
(the Connect card shows the simulator's placeholder serial).

## 9. UX review: points taken

A UX reviewer read §0–§8 (20 findings: 5 high, 9 medium, 5 low). What changed in the proposal and
in the implementation:

| Point | What was done |
| --- | --- |
| **H1** the settings fold undoes an owner decision | **Taken, the ladder is gone.** The Camera View's settings are never folded. The image is the elastic part (`inset_size_limits`: window height minus a list floor of 150 pt, image width 220–400, continuous, no thresholds). Where even the smallest image (220 pt) and its settings leave less than 150 pt, as in a 1100 × 680 window (about 125 pt there), the list keeps a hard minimum of 120 pt and scrolls; the image is not made smaller than 220 pt. §3.3 step 2 (gear popover) is withdrawn. |
| **H2** the cause of the shrinking preview is not established | **Taken.** Step 1 no longer claims to fix it. A test (`the_camera_view_does_not_depend_on_the_pass_count`) renders the whole `central` layout at 1440×900, 1280×720 and 1100×680 with 0, 2 and 20 passes and compares the Camera View rectangle; the list is checked to stay above it. Open question 1 stays open. One real cause was found and removed: the pass list was placed from the Camera View's rectangle of the *previous* frame (one-frame lag); the camera is now placed first. |
| **H3** the camera exception for a running preview | **Taken, variant (b).** The Camera View is wanted on Connect and Scan and on any stage while a *capture* runs (`camera_view_wanted`); a preview alone does not keep it on Clean / Align / Mesh / Export. The ribbon's *Camera View* button keeps its meaning on Scan. No per-stage hidden flag. |
| **H4** no primary action | **Taken, partly.** `RibbonButton::primary` (accent outline, only while enabled); `primary_id` names one next step per stage (Find Scanners / Connect, Start, Align All then Merge, Plane Cut, Reconstruct, the chosen export format). The dock's second line says what comes next ("Next: …", the old note texts). Not taken: opening the Export card by default; merging the four export buttons (§10). |
| **H5** the dock is a new widget, `ribbon_card` drops groups silently | **Taken.** `ribbon_card_with_dock` reserves the dock's least width first (`DOCK_MIN_WIDTH` = 420 pt); groups that do not fit go to a *More* menu (disabled entries keep their reason) instead of being dropped; the dock draws in a child `Ui`. Kit test `the_dock_keeps_its_least_width_and_the_buttons_give_way_to_a_more_menu`. The mock-ups are real egui output (`after-*.png`), not ASCII. |
| **M1** the scan summary loses state | **Taken.** The dock's first line is the setup summary, the second always shows the depth window, *Recording raw: on / off*, the laser setting and the Global Marker plan; everything is also in the tooltip. |
| **M2** the reason Start is blocked must not be cut | **Taken.** Reasons and warnings wrap and are never ellipsised (`reason()`), the setup line is the one that is cut. |
| **M3** Next pass loses its explanation | **Taken.** A few words stay next to the control ("→ aligned afterwards on the Align tab" / "→ finds its place on the scanned passes"), the full sentence is the tooltip. |
| **M4** Pass finished card covers the model | **Taken.** It is not centred over the navigation bar: it uses the right-hand card slot (Scan has no tool there), with × to close; it comes back after the next Stop. |
| **M5** the navigation bar must not jump | **Taken.** The navigation bar and the stream-start pill are centred between the left column and the window edge and ignore the tool card. Only the split views (Point Pairs, AI Segment) reserve the card, and only while their tool is open. The orbit-centre shift is not done (§11). |
| **M6** the inspector is a sidebar again | **Taken.** It opens on request (*Details…* in the pass and Merged-model context menus, double-click on the Merged model, a selected keyframe) and by itself only on the Align stage for a pass with a problem (placed by a guess, weakly held), once per selection; never over a tool card. |
| **M7** a dropdown for scanners | **Taken, as a card.** On Connect with no scanner the found-scanner list is the card at the right (the stage's whole job); connected, the dock shows the facts and *Scanner details…* opens the card (facts, capabilities, Wi-Fi, Disconnect). |
| **M8** Start/Pause/Stop shift | **Taken, simpler than proposed.** The three buttons stay (disabled when they do not apply); nothing appears or disappears. |
| **M9** moves that hide functions | **Taken.** *Add Passes*, *Clear All*, *Delete Mesh* and *Pass Colours* stay where they were. Align's settings are a labelled *Settings · object only / whole scene* button with a dot when they differ from the defaults. |
| **L1** keyboard | Esc closes, in order: display menu, tool, inspector (popups close themselves). Space is unchanged. A test for Space after a dock click and a Tab-order check were **not** done. |
| **L3** teaching text | **Taken** through the dock's "Next: …" line per stage. |
| **L5** names | Q6 agreed: *Markers* and *Deviation* are removed. The dock has no caption. |
| Tests / `--auto` | Old step names keep working (`strip:`, `setupstart`, `tool:` … call app methods). Tests for the new structure are listed in §11. |

## 10. UX review: points not taken, with reasons

| Point | Why not |
| --- | --- |
| **H4** open the Export card when the Export stage opens; **§3.4** merge the four export buttons into *Export…* | An open card hides the view the moment the stage opens, and the review itself notes that one button hides STL and OBJ. The four format buttons stay; the chosen format is the stage's primary button and the dock names the file. |
| **M9** *File ▾* menu with *Clear Project…*, moving *Clear All* / *Delete Mesh* into menus | Needs a new menu and a confirmation flow; that is a separate change with its own tests. Both buttons stay in the ribbon, as the review's fallback says. |
| **§3.4** merge Connect / Disconnect and the workspace card with the connection pill | Both pairs are cheap duplicates, but merging them touches the Connect tests and the pill's click behaviour; not needed for the sidebar's removal. Left for a later clean-up (the dock now shows the connection facts as well). |
| **M5** shift the orbit centre to the free area | A camera change (`app_view.rs`, fit / home view, tests of both). Left as a follow-up; the scene is drawn full window as before. |
| **L2** put the tool card right under the ribbon (triad moves) | The triad's corner is part of the view navigation (click targets, tests); the card keeps its place under the triad. |
| **L4** Copy button for the serial and firmware | Small, but a clipboard call from the card; not needed now. |
| **H2** "ask the owner before step 1" | The question stays open in §7; the left-column change is independent of the answer (it removes the competition either way) and has a test. |
| **H5** mock-ups at 1100 for Align and Clean before building | The dock was built directly and checked on real screenshots (`after-*.png`). |

## 11. Implementation (this branch)

**What changed in the app**
- `ui_dock.rs` (new): the context dock per stage (Connect, Scan idle / capturing, Align, Clean, Mesh, Export), with the Align *Settings* popover, the Mesh *Offsets* popover, Next pass control and the Clean *Accept / Keep Whole Pass* banner.
- `kit/ribbon.rs`: `primary`, `ribbon_card_with_dock`, *More* menu.
- `ui_panels.rs`: `properties()` returns nothing unless a tool, an Align / orient proposal, the Scan stage's *Pass finished* / *AI Mask* card or the Connect scanner card has something to show; `inspector()` (Selected pass / Merged model / Frame); the stage bodies for Scan (Camera summary, Density, Start Capture footer), Align (rows, Align All button, Object / Merge sections), Clean and Mesh moved or deleted (Camera summary and Density were duplicates; Start Capture is the ribbon's Start; the rest is in the dock).
- `ui_viewport.rs`: Camera View placed first and sized from the window only, list in the remainder, one column width, `camera_view_wanted`, navigation bar / progress pill independent of the tool card.
- `ui_shell.rs`: *AI Mask* button in *Aim*, placeholders removed, `primary_id`.
- Browser: passes are collapsed by default (the *Frames (n)* row is one click away), *Details…* entries.

**Tests**: see `result.md` of the run for counts. New: Camera View independent of the pass count (3 window sizes × 0 / 2 / 20 passes), Camera View per stage, right card only when needed, dock texts (Start's reason, Align next step, Clean, Mesh, Export), one next step per stage and no placeholders, dock least width and *More* menu (kit). One test was removed because its subject was deleted: `camera_section_collapses_when_inset_shown_and_expands_when_hidden` tested the Scan card's *Camera* summary section (a duplicate of the Camera View, removed on purpose).

**Not done**: §10, the orbit-centre shift, a Tab-order / Space-after-dock-click test, a Windows window and real scanner check, Laser-mode check of the Camera View (settings rows), a one-line dock mode below 1000 pt (the dock has its least width of 420 pt and the buttons go to *More* instead), `docs/architecture/ui-wording.md` was updated for the Camera View, summary, pass strip and the new dock / tool card / inspector words.

### Final test run (this branch)

`cargo test -p scancraft --bins`: 606 passed, 0 failed, 24 ignored. `cargo test -p scancraft-ui`: 21 passed.
Known limit: at 1100x680 the pass list shows about 1.5-3 rows (Camera View minimum image 220 pt plus the
always-shown settings); the list scrolls and the Camera View no longer depends on the pass count.

## 12. Second review round (14 findings: 5 medium, 9 low)

An independent code review of the first implementation found no lost function but fourteen
problems. What was done:

| # | Finding | Result |
| --- | --- | --- |
| 1 | A live AI mask left on was visible only in the closed AI Mask card | **Fixed.** The dock says "Live AI mask is on…" / "…models are not installed: nothing is captured…" / the off-reason, on the Scan stage idle and while capturing; the ribbon's AI Mask button is pressed while the mask is on (not only while its card is open); the card's section is always open. |
| 2 | The setup notice and "Colour off: …" were shown nowhere after the dialog closed | **Fixed.** Both are lines of the Scan dock. |
| 3 | × of the Scan card closed Pass finished and AI Mask together; wrong title | **Fixed.** Title is "Pass finished" while that strip shows, × closes one part per press, the one the title names (`close_scan_card`, test). |
| 4 | The dock could cut its reasons at 420 pt | **Fixed as a fallback, not by more room.** The reason comes first; whatever does not fit the fixed height scrolls (thin bar) instead of being cut. The test checks that every line is laid out at 420 × 81 pt; it cannot see a clip, so the scroll bar was checked on a screenshot only for the idle case. |
| 5 | List below 150 pt at 1100 × 680 | **Stated, not changed.** The smallest image (220 pt) with all its settings leaves about 125 pt there; the hard minimum is 120 pt and the test pins both numbers. Making the image smaller than 220 pt would cramp the settings the owner wants unfolded. |
| 6 | Dead code | **Removed:** `mesh_body` (its offsets test now calls `offsets_section`), `marker_map_section`, the `frame` and `scan_footer` plumbing of `properties`. |
| 7 | Raw egui buttons / checkbox / slider in the dock | **Fixed:** `kit::button`, `kit::checkbox`, `kit::slider_row`, `kit::note`; Accept is the primary button again. |
| 8 | Popover button ids shifted with the lines before them | **Fixed:** `push_id` per popover. |
| 9 | Capture status only on the Scan stage | **Fixed:** while a capture runs, every stage's dock shows its state and Pause / Resume / Stop. |
| 10 | Compact Scan dock dropped the info line | **Partly:** the info line is the summary's tooltip when the dock is compact and Start is blocked; the live-mask line shows in both forms. |
| 11 | Inspector open state sticky | **Fixed** for a selection with no inspector (it ends the request). Esc also closes the Scan card (one part per press) and the scanner card. |
| 12 | Camera View width never grew back | **Fixed:** `fit_inset_width` remembers the width a small window cut. **Not done:** the one-frame lag of the nav bar after a stage change. |
| 13 | Docs | **Fixed:** wording table, screenshot names, §9 H1. `scanner_buttons.rs` has "Scan card" only in comments. |
| 14 | Test gaps | New tests: dock at 420 pt with the long set of lines, live mask in dock and button, capture on another stage, close order, inspector, Camera View grows back. **Still without a test:** a click in the More menu, the Esc order, popover state across a dock change. |

Screenshots refreshed after this round: `after-04` to `after-11` and `after-14` (rebuilt with the changes), new `after-21-scan-live-mask-on-card-closed.png` (a mask left on is in the dock while the card is closed). `after-01`–`03`, `12`, `13`, `15`–`20` were not re-taken; only small details differ there (the Scanner details button and the Clean *Accept* now use the kit buttons). A capture seen from another stage (finding 9) was not screenshotted: capturing in the Xvfb software renderer runs at a crawl; a test covers it.

Test run of this round: `cargo test -p scancraft --bins` 612 tests: 611 passed on the full run, 1 load-flaky simulator capture test failed (`locating_is_judged_on_the_settings_the_capture_runs_with`) and passed alone; `cargo test -p scancraft-ui` 21 passed.

## 13. Round 2 (product owner's feedback, 2026-12-12)

The owner, after seeing the first round: the sidebar is gone, so the camera settings can sit to
the right of the camera image again (more height for the pass list); the 3D view should be centred
in the free space; and the "Object moved / Same position" choice is not needed, because every new
pass is treated as a completely fresh scan anyway. All three are done.

### 13.1 Camera View: settings right of the image

- `ui_viewport.rs::camera_inset(…, side)`: in windows at least `SIDE_BY_SIDE_MIN_VIEW_W` = 1000 pt wide the card is
  header (title + IR / Depth / Colour) over two columns: left the image with its distance gauge and the
  marker legend under it, right the settings (`SIDE_SETTINGS_W` = 270 pt: Exposure, Gain, the laser
  rows, Near / Far, the *Changed from the preset* line; the scanner-button row stays marked with
  `kit::marked`). Below 1000 pt the old stacked layout (settings above the image) is the fallback.
- Sizes: the image keeps 5:4 and 220-400 pt wide (default 288); the card takes at most half the
  window's width (`SIDE_MAX_SHARE`) and is cut by height so the pass list keeps `LIST_FLOOR_H`
  (150 pt, hard minimum 120). Nothing depends on the pass count (the existing test over 0 / 2 / 20
  passes at four window sizes passes unchanged).
- Measured (Xvfb, 8 passes, screenshots `round2-03` to `round2-07`): the card is 275 pt high at
  1280 × 720 (it was about 350 pt stacked in `after-09`) and the pass list shows 6 rows there and at
  1100 × 680 (round 1: 3 rows at 1280 × 720, 1.5-3 at 1100 × 680). The laser mode (Cross Lines +
  Marker adds *Laser power*) fits in the same card; a test checks the card, the settings and the list
  floor at the three window sizes.
- The pass list above the card has the card's width (one column). That is wider than its rows need
  (the list is 248 pt wide on stages without a Camera View); the alternative, a narrower list with a
  ragged left column, was not built. A wide column costs 3D-view width, which the next point gives
  back by centring.

### 13.2 3D view centred in the free space

- `scancraft_render::Camera` has `free: FreeView { centre, half }` (NDC): `projection_matrix`
  moves the principal point to the free centre (`z_axis.x/y -= centre`), so everything that
  projects or unprojects (drawing, picking, the triad, Plane Cut and Crop Box handles) stays
  consistent without a change; `fit_bounding_box` frames the bounding sphere inside the free
  part's smaller side. Orbit and pan still turn about `target`, which is now drawn at the free centre.
- `ui_viewport.rs::central`: the free part is the viewport between the right edge of the left
  column (and the inspector when open) and the left edge of the tool card (when open); it is
  measured at the end of each frame (`app.free_view`, `free_view_of`) and applied at the start of
  the next one. Centre and width are eased over about 0.17 s, so a card opening slides the scene
  instead of jumping it. When the free part would be narrower than 15 % of the window the whole
  viewport is used (was 30 %, which dropped the centring exactly where it matters: at 1100x680 the
  Camera View column plus a 280 pt right card leave about 22 %). Known limit: Fit uses the free part
  of the previous frame, so the very first Fit after opening a project (nothing measured yet) frames
  for the whole viewport, and a card that opens later (the Pass finished card after Stop) does not
  trigger a refit: press F / Home to frame again. The Point Pairs and AI Segment split views draw the camera in
  panes of their own and use the plain camera.
- Home / F / the fit after a step / the auto-framing of a capture all go through
  `fit_bounding_box`, so they centre in the free part without a change of their own.
- Tests: render crate (principal point, unprojection, fit in a narrow free part); app
  (`the_scene_is_centred_in_the_free_part_of_the_viewport`: free part from the column's edge, target
  at the free centre, pick round trip, a tool card narrows it).

### 13.3 "Object moved / Same position" removed

- The dock control (wide and compact forms), the Scan card / setup mentions, the `--auto` steps
  `same` and `moved` and the wording are gone. The dock's idle line says "Next: Start (Space)
  captures a new pass with this setup, placed afterwards on the Align tab." once passes are placed.
- Behaviour: a **new pass is always a fresh scan** (`PassStart::Moved`, own frame, unaligned or
  Reference, or in the stored marker map's frame for Global Marker). **Continue Pass** is unchanged: it
  assumes the object has not moved and locates on the pass's own data before it fuses.
- Removed code (cleanly separable): `ScanCraftApp::next_start`, the seeded-tracker start of a
  new pass (`seed_tracker`, `seed_progress`, `project::seed_from` / `seed_views`, the set-up marker
  helpers `same_setup_markers` / `same_setup_unplaced`, the "Same position cannot be used" start
  blocks, `ScanUpdate::seed`). Kept on purpose: `PassStart::SamePosition` and
  `AlignMethod::SamePosition` (an older project that has them still opens: the start is read and
  ignored for behaviour, the alignment method shows as before), `AlignState::Locating`, and the tracker / pipeline / replay support for seeded sessions
  (old recordings replay; no longer started by the app).
- Tests: the Same Position tests were replaced where the behaviour still exists: a new pass after a
  placed pass is a fresh scan (own frame, not seeded, no `locating` rows, not blocked for lack of
  markers: `a_new_pass_is_a_fresh_scan_in_a_frame_of_its_own`, `a_new_pass_is_never_blocked_by_the_passes_before_it`,
  the hide-earlier-passes test). Deleted with their subject: the Same Position locate, the
  unaligned-set-up refusal and the cleaned-pass-seeds-a-Same-Position-pass tests.

### 13.4 Screenshots (Xvfb, simulator; `round2-*.png`)

| File | State |
| --- | --- |
| `round2-01-scan-idle.png` | Scan, ready, 1440 × 900, 2 passes |
| `round2-02-scan-capturing.png` | Scan, capturing |
| `round2-03/04/05-scan-8passes-*.png` | Scan, 8 passes at 1440 × 900, 1280 × 720, 1100 × 680 |
| `round2-06/07-scan-laser-mode-*.png` | Cross Lines + Marker (Laser power row) at 1280 × 720 and 1100 × 680 |
| `round2-08-clean-plane-cut-card.png` | Clean with the Plane Cut card: the part is centred between the browser and the card |
| `round2-09-scan-narrow-stacked-900x640.png` | the stacked fallback below 1000 pt |
| `round2-10-scan-pass-finished-1100x680.png` | Scan at 1100 × 680 after Stop: the Pass finished card at the right leaves about a fifth of the view; the part is centred in it (review finding 1) |

Made as in §8 (`mode:CrossLines/Marker` for the laser mode; `addproject:` three times for 8 passes).

### 13.5 Not done / limits

- No real window or scanner check on Windows (Linux Xvfb with software rendering only; no scanner).
- Below 1000 pt wide the Camera View is stacked as in round 1 and the pass list is short again (900 × 640: the list shows no pass row, only its header).
- The list above the Camera View is as wide as the card (see 13.1).
- The vertical free part is not measured (the ribbon is outside the viewport; the navigation bar at the bottom is not counted).
- Comments about "Same Position" remain in the tracker, pipeline, replay and capture-record code and docs that describe the seeded-session support kept for old recordings.

### 13.6 Test run

`cargo test -p scancraft --bins`: 637 tests (24 ignored). Full runs on this 6-core Linux sandbox had
5-7 load-flaky simulator-capture failures each time (a different set every run: "timed out waiting
for frames to be tracked", "the scanner stopped sending frames"); every one passed when rerun alone,
and a run with `--test-threads=3` left 608 passed + 5 of those. `cargo test -p scancraft-ui` 21 passed,
`cargo test -p scancraft-render` 15 passed (2 new), `cargo check --workspace --all-targets` clean.

### 13.6 Review of round 2 (2026-12-12) and what was done

Fixed: the 30 % floor of the free part (now 15 %, width eased too; round2-10), the IR / Depth /
Colour switch sits over the image column in the side layout (not over the settings), the
`SIDE_MAX_SHARE` comment states the real overshoot (about 53 % at 1000 pt with the smallest image),
the `Locating` alignment state and its Stop-time branches removed (nothing sets it any more), the
unused `room` parameters, stale comments, the fresh-scan test checks points and frames, the app test
goes through the cursor ray and an orbit and covers a 1100 pt card case. Not changed: Fit's use of
the previous frame's free part (limit written in §13.2); the AI-Mask / Pass-finished card opening
after Stop does not refit; the 270 pt settings column keeps the laser sliders short (about 60 pt) at
1100 x 680 — usable, and widening it costs the pass list height again; "No table found" under
Deletes in Plane Cut (round2-08) is scrolled by the card, as before this round. `PassStart`,
`Tracker::seed_model` / `drop_seed` and `SeedView` stay for old recordings and replays.
