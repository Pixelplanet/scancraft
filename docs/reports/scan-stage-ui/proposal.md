# Scan stage UI rework: proposal

Status: **implemented on branch `agent/j-20261215-181140-1abd`, 2026-12-15** — see §6 "Implementation". The text above is the original proposal.
Base: `agent/hybrid-color` (`dd0e063`), with three small `--auto` screenshot steps added in `apps/scancraft/src/dev.rs` (`cameraview`, `tracking`, `turntable`; zero runtime change).

## 0. Summary

1. **What broke.** Adding the 120 pt distance histogram inside the existing Camera View image slot shrank the live image to **194 × 155 pt** at 1440×900 (45% of its pre-histogram area) and **140 × 112 pt** at 1100×680 (36% of pre-histogram area — smaller than the histogram beside it). On a real POP 4 16:9 colour stream (`1280×720`), that shrinks further to **194 × 109 pt** and **140 × 79 pt**, leaving tall dead black bars above and below the image. Meanwhile, the Camera View card still occupies 42–50% of the window width, and tracking warnings ("Tracking lost", "Turntable: no table found, keeping the whole view") sit in a small dark pill at the bottom edge of the 3D view.
2. **Three alternatives** are mocked up at 1440×900 and 1100×680 (§3):
   - **Option A — Camera Rail + Slim Vertical Histogram + Right-Side Passes.** Dedicated left camera rail (Colour above IR/Depth + camera controls), a 60–64 pt vertical histogram strip between the cameras and the 3D view, and passes in a collapsible right-side card.
   - **Option B — Capture Focus + Slim Edge Histogram (recommended).** Keeps the familiar top-left Browser + bottom-left Camera View while idle, but moves the histogram into a slim 56 pt bar outside the image slot so the image immediately returns to full size (**288 × 230 pt** at 1440×900). During capture, the Browser collapses to a 30 pt header chip and the locked Near/Far sliders collapse to one line, letting the left column expand into a large Colour view (**320 × 256 pt**), an optional IR/Depth view below it, a tall 60 pt histogram along the right edge, and a **1,016 pt** (71% wide) 3D view.
   - **Option C — Compact Scan Bar + Tabbed Left Dock.** Replaces the 86 pt Scan ribbon body with a 48 pt Scan strip (+38 pt height everywhere) and puts Cameras and Passes in a tabbed left dock beside a 68 pt vertical histogram.
3. **Recommendation (§4).** **Option B**, paired with a prominent top-centre viewport alert banner for tracking loss / slow down / turntable fallback and event-driven repaints so 10–14 fps modes (Hybrid HD + Color) stop burning GPU work at 60 Hz. It splits into four reviewable, test-green implementation chunks (§4.2) with explicit updated assertions for every affected layout test (§4.3).

---

## 1. Current state (screenshots and measurements)

All 13 screenshots below were captured on Linux with `scancraft --mock --mock-modes pop4` under `Xvfb` (software GL, 1:1 pt-to-px) on the two-pass demo project (`scancraft --demo-project`), configured to **Hybrid HD · Color tracking · Everyday object · 200–600 mm** with the Camera View switched to **Colour**.

### 1.1 Measured sizes (in pt)

Window chrome outside the viewport: App bar **34 pt** (top), Status bar **24 pt** (bottom; wraps to ~38 pt at 900 wide), Workspace + Ribbon cards **117 pt** + **7 pt** top/bottom gaps (`cards.bottom = 131 pt` inside the viewport).

| Window | Layout | Content H | Camera card (W × H) | Pre-histogram image (5:4) | Current image slot | Current fitted 5:4 image (% window) | Current fitted 16:9 RGB (% window) | Histogram (W × H) | 3D free view (W × H, % width) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **1440 × 900** | side-by-side | 704 | 606 × 274 (42.1% W) | 288 × 230 (66,355 pt²) | 194 × 230 | **194 × 155** (2.32%, **45%** of before) | **194 × 109** (1.63%) | 120 × 230 (2.13%) | 813 × 704 (**56.5% W**) |
| **1280 × 720** | side-by-side | 524 | 606 × 274 (47.3% W) | 288 × 230 (66,355 pt²) | 194 × 230 | **194 × 155** (3.27%, **45%** of before) | **194 × 109** (2.30%) | 120 × 230 (3.00%) | 653 × 524 (**51.0% W**) |
| **1100 × 680** | side-by-side | 484 | 552 × 231 (50.2% W) | 234 × 187 (43,805 pt²) | 140 × 187 | **140 × 112** (2.10%, **36%** of before) | **140 × 79** (1.47%) | 120 × 187 (3.00%) | 527 × 484 (**47.9% W**) |
| **900 × 640** | stacked (< 1000) | 444 | 260 × 365 (28.9% W) | 220 × 176 (38,720 pt²) | 126 × 176 | **126 × 101** (2.21%, **33%** of before) | **126 × 71** (1.55%) | 120 × 176 (3.67%) | 619 × 444 (**68.8% W**) |

**Key problems visible in the measurements and screenshots:**

1. **The histogram cannibalises the image slot.** `distance_histogram::WIDTH` (120 pt) is carved out of `image_col_w = inset_width + 30 pt` (`apps/scancraft/src/ui_viewport.rs:1303-1308`). At 1100×680 the histogram (22,464 pt²) is **43% larger** than the 5:4 camera image beside it (15,680 pt²), and more than **2× larger** than a 16:9 RGB feed (11,025 pt²). At 900×640 it is **66% larger** than the 5:4 image.
2. **Wide card, narrow image, dead space.** At 1440×900 the Camera View card is 606 pt wide (42% of the window), pushing the 3D free view's left edge to `x = 620 pt` from top to bottom (`free_view_of` uses `camera_rect.right().max(browser_bounds.right())`). Yet the Browser above it is only 248 pt wide — leaving a 358 × 420 pt L-shaped gap of unused viewport above the settings column, plus 75–121 pt of dead vertical letterboxing inside the image slot and ~100 pt of blank panel below the four sliders.
3. **Only one camera feed at a time.** Users must toggle `IR | Depth | Colour`. During Hybrid HD + Color or laser + colour capture, you cannot watch the lit colour view and check IR speckle / marker dots at the same time.
4. **Tracking and turntable alerts sit too low and too quiet.** Both *"Tracking lost · aim back at the scanned area"* and *"Turntable: no table found, keeping the whole view"* appear in a small dark-backed pill tucked just above the bottom navigation bar (`kit::viewport_status`), plus 11 pt text in the top-right dock and the 24 pt status bar. When your eyes are on the 3D view and camera image at 10–14 fps, a tracking loss is easy to miss for several frames.
5. **Narrow stacked layout overlaps the Browser.** At 900×640 (`current-13`), the Browser keeps its 120 pt hard floor while the stacked Camera View needs 365 pt in 444 pt of content height, so the Camera View climbs **41 pt over the Browser's pass list** (`Scan passes 3` is cut in half), and the ribbon hides `Aim` (`Live Preview`, `Camera View`, `AI Mask`) behind `More`.
6. **60 Hz repaints during 10–14 fps capture.** `main.rs:574-576` schedules `request_repaint_after(16 ms)` whenever `capture != Capture::Idle || previewing`, and `app.rs:3123-3140` uploads IR, Depth, and Colour textures on every update even though only one is drawn.

### 1.2 Current-state screenshots

#### 1440 × 900

| Scan idle (Live Preview on) | Capturing (Hybrid HD + Color, histogram visible) |
| --- | --- |
| ![Idle 1440x900](current-01-idle-preview-1440x900.png) | ![Capture 1440x900](current-02-hybrid-color-capture-1440x900.png) |

| Capturing with tracking lost | Turntable "no table found" message |
| --- | --- |
| ![Tracking lost 1440x900](current-03-tracking-lost-1440x900.png) | ![Turntable no table 1440x900](current-04-turntable-no-table-1440x900.png) |

#### 1280 × 720

| Scan idle (Live Preview on) | Capturing (Hybrid HD + Color) |
| --- | --- |
| ![Idle 1280x720](current-05-idle-preview-1280x720.png) | ![Capture 1280x720](current-06-hybrid-color-capture-1280x720.png) |

| Capturing with tracking lost | Turntable "no table found" message |
| --- | --- |
| ![Tracking lost 1280x720](current-07-tracking-lost-1280x720.png) | ![Turntable no table 1280x720](current-08-turntable-no-table-1280x720.png) |

#### 1100 × 680 and narrow stacked (900 × 640)

| Scan idle (1100 × 680) | Capturing in Hybrid HD + Color (1100 × 680) |
| --- | --- |
| ![Idle 1100x680](current-09-idle-preview-1100x680.png) | ![Capture 1100x680](current-10-hybrid-color-capture-1100x680.png) |

| Tracking lost (1100 × 680) | Turntable "no table found" (1100 × 680) |
| --- | --- |
| ![Tracking lost 1100x680](current-11-tracking-lost-1100x680.png) | ![Turntable no table 1100x680](current-12-turntable-no-table-1100x680.png) |

| Narrow stacked layout (900 × 640) — Camera View climbs 41 pt over Browser; image is 126 × 101 pt |
| --- |
| ![Narrow stacked 900x640](current-13-narrow-stacked-900x640.png) |

*Recipe:* `scancraft --mock --mock-modes pop4 --open <demo> --auto "size:W,H,stage:scan,mode:hybridhd/color/general,cameraview:color,..."` under `Xvfb` with `WINIT_UNIX_BACKEND=x11 LIBGL_ALWAYS_SOFTWARE=1`; compressed with `pngquant`.

---

## 2. Inventory of the Scan stage today

Frequency while actively scanning:
- **Always** — needed continuously while aiming or moving the scanner.
- **At setup** — checked or changed between passes, before pressing Start (or right after Stop).
- **Rarely** — occasional housekeeping or project management.

| Element | What it shows or controls | Current location | Code | Need while scanning |
| --- | --- | --- | --- | --- |
| **Live 3D view** | Fused point cloud of active pass (plus grid, marker map) | Central viewport (free area right of Camera View) | `ui_viewport.rs::central` | **Always** |
| **Colour camera image** | Lit RGB feed; click/drag target for Live AI mask | Camera View (bottom-left, behind `IR \| Depth \| Colour` switch) | `ui_viewport.rs::camera_inset` | **Always** |
| **IR / Depth camera image** | Raw IR (with marker rings) or depth colourmap | Camera View (same single slot as Colour) | `ui_viewport.rs::camera_inset` | **Always** (in marker/laser/feature modes); **At setup** (when checking Colour) |
| **Distance histogram** | 32-bin vertical distribution, mm ticks, 5 quality bands, Too near / Too far % | Inside Camera View image slot (120 pt wide) | `distance_histogram.rs::show` | **Always** |
| **Tracking / turntable alert pill** | Tracking lost, Slow down, Too fast to fuse, Room light, Calibrating lasers, Locating, Live AI prompt, *"Turntable: no table found, keeping the whole view"*, Recording pass name | Small dark pill above bottom navigation bar | `ui_viewport.rs:328-376` | **Always** |
| **Start / Pause / Stop** | Start new pass (`Space`), Pause/Resume, Stop (`Space`) | Scan ribbon (*Capture* group); Space shortcut | `ui_shell.rs:715-739` | **Always** (Start/Stop via Space or button; Pause occasionally) |
| **Exposure / Gain / Laser sliders** | Depth exposure, gain, laser exposure, laser power; scanner `+`/`−`/`M` active row highlighted (`kit::marked`), USB next-start note, Reset | Camera View right column (270 pt) or stacked above image (< 1000 pt) | `ui_panels.rs::camera_controls` | **Always** on Wi-Fi / **At setup** on USB (USB applies on next start) |
| **Near / Far depth sliders** | Capture depth window (e.g. 200–600 mm); disabled during capture | Camera View right column (below Exposure/Gain) | `ui_panels.rs:2282-2289` | **At setup** (locked while capturing) |
| **Marker legend** | Counts of tracking / table / unused / seen marker dots | Under camera image (22 pt row, marker modes only) | `ui_viewport.rs::marker_legend` | **Always** (marker modes only) |
| **Live capture counters** | Active pass name, points, frames, tracking state + RMS, Global Marker map count | Ribbon context dock (top-right) + Status bar (bottom) | `ui_dock.rs::scan_live`, `ui_shell.rs::status_bar` | **Always** (glanceable) |
| **FPS & average distance** | Incoming / processed fps, marker update rate, median distance mm | Status bar (bottom-right) | `ui_shell.rs:503-527` | **Always** (glanceable) |
| **Scan Setup dialog + summary** | Scan mode, Tracking, What you scan, Motion, Detail, Record colour, Density, Global Marker map | Ribbon button (*Scan Setup*) → modal; 1-line summary + depth + raw-recording state in ribbon dock | `ui_setup.rs`, `ui_dock.rs::scan` | **At setup** |
| **Live Preview toggle** | Streams camera without capturing | Scan ribbon (*Aim* group) | `ui_shell.rs:744-759` | **At setup** |
| **Camera View toggle & resize grip** | Show/hide Camera View; drag corner to resize width (220–400 pt) | Scan ribbon (*Aim* group); top-right corner of Camera View | `ui_shell.rs:760-767`, `ui_viewport.rs:1399` | **At setup** |
| **Pass finished card (Pass strip)** | Stats of pass just stopped + *Continue This Pass*, *New Pass, Same Settings*, *New Pass, Other Settings…* | Right-hand tool card slot (after Stop only) | `ui_setup.rs::pass_strip`, `ui_panels.rs:627` | **At setup** (right after Stop) |
| **Live AI mask card & status** | Toggle *Capture only the locked object*, SAM 2.1 IoU/lag, trim edge, Scene choice, *Reset Mask*, model install | Scan ribbon (*AI Mask*) → right-hand tool card; on-state warning in dock; caption over Colour image | `ui_ai.rs::scan_live_ai_controls`, `ui_dock.rs:162` | **At setup** (setup/reset); **Always** (caption on Colour image when enabled) |
| **Browser (Pass list)** | Scanner row, Scan passes (eye, alignment dot, point count, rename/continue/delete context menu), expandable Frames, Results | Floating card top-left (248 pt wide) | `ui_panels.rs::browser` | **At setup** (hide/show passes, Continue Pass); **Rarely** mid-capture |
| **Viewport navigation bar & triad** | Orbit/Pan/Zoom, Fit (`F`), Home, Top, Grid, Display options; axis triad | Bottom-centre over 3D view; top-right under ribbon | `ui_viewport.rs:278-323` | **At setup** (between passes); **Rarely** mid-capture (auto-framing handles view) |
| **Add Passes (Import Scan, Add Project)** | Import PLY/OBJ/STL or append another project's passes | Scan ribbon (*Add Passes* group, duplicates app bar) | `ui_shell.rs:778-784` | **Rarely** |
| **Clear All** | Remove every pass and result | Scan ribbon (*Session* group) | `ui_shell.rs:785-795` | **Rarely** |
| **Workspace card + Connection pill** | Connected scanner name & link (click → Connect stage) | Top-left of ribbon (88 × 117 pt) + App bar right | `ui_shell.rs:590, 108` | **Rarely** (once scanning) |
| **Scanner button toasts** | Confirmation of physical Play / + / − / M presses | Top-centre toast below ribbon | `ui_viewport.rs::toast` | **Always** (transient when pressed) |

**Takeaway from the inventory:** Everything marked **Always** (3D view, Colour image, IR/Depth image, Distance histogram, Tracking/Turntable alerts, Exposure/Gain/Laser) currently shares a squeezed bottom-left corner and bottom-edge pill, while **At setup / Rarely** chrome (Browser pass list, locked Near/Far sliders, empty settings margin, Import/Add/Clear ribbon groups) keeps its full idle footprint throughout capture.

---

## 3. Three alternative layouts

All three designs obey `docs/architecture/ui-wording.md` and satisfy the core requirement: **the primary camera image is at least as large as before the histogram was added (≥ 288 × 230 pt at 1440×900, ≥ 234 × 187 pt at 1100×680), and the distance histogram lives as a slim vertical bar outside the image slot.**

### Slim vertical histogram design (shared across all three options)

Instead of a 120 pt card with wide inside text labels ("Too near", "Excellent", "Good", "Far", "Too far") stamped across the bars, the slim bar is **56–68 pt wide**:
- Left gutter (22–24 pt): mm ticks (`200`, `250`, `350`, `400`, `500`, `600`).
- Bar column (32–40 pt): 5 softly tinted distance bands (amber / green / green / dim / amber) with horizontal 32-bin bars drawn across them.
- Top and bottom headers: compact outside-window readouts (`↑ 8%` in amber when > 0, `↓ 2%` in dim; full `"Too near 8% / Too far 2%"` and band names in the hover tooltip, plus optional short band tags at ≥ 64 pt).
- When running tall beside the camera stack (450–670 pt high), each of the 32 bins is 14–20 pt tall — easy to read from arm's length while holding the scanner.

### 3.1 Option A — Dedicated Camera Rail + Slim Vertical Histogram + Right-Side Passes

*Separates live scanning telemetry (left) from project passes (right), echoing Revo Scan 6's left-cameras → tall-histogram → large-3D-view reading flow while keeping ScanCraft's 117 pt ribbon and dark card chrome.*

| Element | Where it goes |
| --- | --- |
| **Colour image** | Top of the left Camera Rail: **296 × 237 pt** at 1440×900 (primary card, always visible when scanner has RGB; Live AI mask clicks here). |
| **Depth / IR image** | Middle of the left Camera Rail at 1440×900: **296 × 196 pt** with `IR \| Depth` toggle and marker legend underneath. At 1100×680, folded into one **248 × 198 pt** `Colour \| IR \| Depth` card so controls stay unfolded. |
| **Distance histogram** | Standalone slim vertical strip (**64 pt** at 1440×900; **60 pt** at 1100×680), full viewport content height (**704 pt** / **484 pt**), placed between the Camera Rail and the 3D view. |
| **3D view** | Full remaining right area: **1,002 × 704 pt** (70% W) while capturing at 1440×900; **714 × 484 pt** (65% W) at 1100×680. |
| **Tracking / turntable state** | High-contrast **top-centre alert banner** over the 3D view (red for Tracking lost, amber for Slow down / Turntable no-table) plus a 3 pt coloured viewport frame border on Tracking lost. |
| **Controls** | Ribbon unchanged (117 pt, Scan Setup, Start/Pause/Stop, Preview, Camera, AI Mask, Context Dock). Exposure / Gain / Laser / Near / Far stay unfolded in the bottom card of the left rail. |
| **Passes (Browser)** | Moves to a collapsible **248 pt right-hand drawer** on the Scan stage (shares the right slot with *Pass finished* and *AI Mask*). |
| **Capturing vs. idle** | While idle, the right-hand Passes drawer is open (3D view gets 781 pt at 1440×900). On Start, it auto-collapses to a 28 pt edge tab on the right so the 3D view opens to 1,002 pt; Stop re-opens it with the *Pass finished* strip. |
| **Small windows (< 1000 pt)** | Left rail narrows to 236 pt (single 220 × 176 pt image + controls), slim histogram 52 pt, Passes stays behind the right tab — zero overlap with the Browser. |

| 1440 × 900 (Capturing) | 1100 × 680 (Capturing) |
| --- | --- |
| ![Option A 1440x900](mockup-a-1440x900.png) | ![Option A 1100x680](mockup-a-1100x680.png) |

**Pros:** Full-height histogram; dual live cameras at 1440×900; zero competition between passes and cameras.
**Cons:** Moving the Browser from the left (Connect, Clean, Align, Mesh, Export) to the right *only* on Scan breaks spatial memory across stages and creates slot contention with *Pass finished* and *AI Mask*.

---

### 3.2 Option B — Capture Focus + Slim Edge Histogram (Recommended)

*Keeps the exact ScanCraft shell and left-side Browser while idle, fixes the histogram squeeze immediately, and transitions cleanly into a wide dual-camera capture layout when Start is pressed.*

| Element | Idle (setting up / reviewing passes) | Capturing (Capture Focus) |
| --- | --- | --- |
| **Passes (Browser)** | Same top-left card (`248 pt` wide, `≥ 427 pt` tall at 1440×900 — 10+ rows). Never moves to the other side of the window. | Auto-collapses to a **30 pt header chip** at top-left (`▸ Browser · 3 passes (90k + 142.8k pts) · Peek`). Clicking *Peek* expands it temporarily as an overlay without resizing the cameras. |
| **Colour image** | Bottom-left Camera View with its full pre-histogram **288 × 230 pt** (1440×900) / **240 × 192 pt** (1100×680) slot (`IR \| Depth \| Colour` switch). | Expands into the freed left column (**336 pt** at 1440×900; **280 pt** at 1100×680): **320 × 256 pt** Colour image at 1440×900 (**2.7×** today's area!), **264 × 211 pt** at 1100×680 (**3.6×** today's area!). |
| **Depth / IR image** | Same `IR \| Depth \| Colour` switch in Camera View. | At 1440×900 (`H ≥ 640`), a **Secondary Feed** (`320 × 178 pt`, toggle `IR \| Depth \| Off`) sits directly below the Colour image, showing IR marker rings or depth alongside lit RGB. At 1100×680 (`H < 640`), single **264 × 211 pt** view with `Colour \| IR \| Depth` switch so controls stay visible. |
| **Distance histogram** | Slim **56 pt** vertical bar placed **outside** the image slot (between image and settings column); card width stays 600 pt (6 pt *narrower* than today because settings tighten 270 → 228 pt). | Tall slim **60 pt** bar (56 pt at 1100×680) running the full height of the Camera Focus card (**667 pt** / **447 pt**) between the camera column and the 3D view. |
| **3D view** | **819 × 704 pt** (57% W) at 1440×900; **540 × 484 pt** (49% W) at 1100×680. | **1,016 × 704 pt** (**70.6% W**) at 1440×900 (+203 pt wider than today!); **736 × 484 pt** (**66.9% W**) at 1100×680 (+209 pt wider than today!). |
| **Tracking / turntable state** | Quiet *Live preview* pill above bottom navigation bar (unchanged). | Prominent **top-centre viewport alert banner** (34 pt tall, high-contrast red/amber fill + dot) for *Tracking lost*, *Slow down*, *Too fast to fuse*, *Room light*, *Calibrating*, *Locating*, *Live AI prompt*, and *Turntable: no table found, keeping the whole view*, plus a subtle 3 pt viewport border tint on Tracking lost / warning. Plain *"Recording · Pass N"* stays in the dock so the viewport stays clean when tracking is healthy! |
| **Controls** | Ribbon unchanged (117 pt). Exposure, Gain, Laser, Near, Far always unfolded right of the histogram (`kit::marked` on `+`/`−` row). | Only live-adjustable controls (**Exposure, Gain, Laser**) stay as sliders under the camera(s); locked **Near / Far** collapse into a single summary line (`Depth window: 200–600 mm (locked during capture)`), saving ~56 pt vertically. |
| **Small windows (< 1000 pt)** | Settings stack above image as today, **but** the slim 52 pt histogram sits beside a **236 × 189 pt** image (card width 300 pt) instead of stealing 120 pt from a 220 pt slot; and `inset_size_limits` reserves Browser's 120 pt minimum cleanly when idle (or collapses Browser to the 30 pt chip while capturing — fixing the 900×640 overlap completely!). | Same Capture Focus card at 248 pt wide (232 × 186 pt image) + 52 pt histogram → 572 pt 3D view at 900×640, zero Browser overlap! |

| 1440 × 900 (Idle — familiar shell, full 288 × 230 image) | 1440 × 900 (Capturing — Capture Focus, dual feeds, 71% 3D view) |
| --- | --- |
| ![Option B idle 1440x900](mockup-b-idle-1440x900.png) | ![Option B capture 1440x900](mockup-b-capture-1440x900.png) |

| 1100 × 680 (Capturing — 264 × 211 image + 56 pt histogram + 67% 3D view + Turntable alert) |
| --- |
| ![Option B capture 1100x680](mockup-b-1100x680.png) |

**Pros:** Preserves Browser location across all six stages; keeps the 117 pt ribbon and `ui_dock` intact; immediately doubles/triples camera image area in *both* idle and capture; gives dual live cameras at 1440×900 and +200 pt of 3D view width while capturing; eliminates the 900×640 Browser overlap; builds in small, low-risk steps.
**Cons:** Introduces a deliberate layout transition on Start/Stop (eased via the existing `eased_free_view` 0.17 s animation so the 3D view glides smoothly instead of snapping).

---

### 3.3 Option C — Compact Scan Bar + Tabbed Left Dock

*Reworks the Scan stage chrome itself: replaces the 86 pt Scan ribbon body with a single 48 pt action bar to reclaim 38 pt of vertical height across the whole window, and merges Cameras and Passes into a tabbed left dock.*

| Element | Where it goes |
| --- | --- |
| **Top bar** | 34 pt App Bar + 30 pt Stage Tabs + **48 pt Scan Action Strip** (`[Setup: Hybrid HD · Color · 200–600 mm ▾]`, `[Start/Stop]`, `[Pause]`, `[Preview]`, `[AI Mask]`, `[Passes]`, live counters on right). Reclaims **38 pt** vertically (`content_h` rises 704 → 743 pt at 1440×900, 484 → 523 pt at 1100×680). |
| **Colour & IR/Depth images** | Inside the **Cameras** tab of the left dock (320 pt at 1440×900; 260 pt at 1100×680): **304 × 243 pt** Colour + **304 × 192 pt** IR/Depth at 1440×900; **244 × 195 pt** tabbed feed at 1100×680. |
| **Distance histogram** | Full-height slim vertical bar (**68 pt** at 1440×900; **60 pt** at 1100×680) directly right of the dock (**743 pt** / **523 pt** tall). |
| **3D view** | **1,024 × 743 pt** (71.1% W) at 1440×900; **752 × 523 pt** (68.4% W) at 1100×680. |
| **Tracking / turntable state** | Same high-contrast top-centre viewport alert banner + 3 pt viewport border tint. |
| **Controls** | Exposure, Gain, Laser, Near, Far stay unfolded at the bottom of the Cameras tab. Import Scan / Add Project remain in the App Bar; Clear All moves to a menu. |
| **Passes** | Second tab (`Passes (3)`) in the left dock (auto-switches to *Cameras* on Start, back or toast-prompted on Stop; *Pass finished* appears in the right tool card). |
| **Small windows (< 1000 pt)** | Dock narrows to 240 pt (224 × 179 pt image + controls), 52 pt histogram, 580 × 483 pt 3D view; action strip collapses secondary labels to icons. |

| 1440 × 900 (Capturing) | 1100 × 680 (Capturing) |
| --- | --- |
| ![Option C 1440x900](mockup-c-1440x900.png) | ![Option C 1100x680](mockup-c-1100x680.png) |

**Pros:** Maximum 3D view height (+38 pt) and cleanest overall Scan silhouette; never stacks Browser and Camera View vertically.
**Cons:** Breaks the consistent 117 pt ribbon height when switching Connect ↔ Scan ↔ Clean (the viewport jumps vertically by 38 pt); hides the pass list behind a tab even while idle; drops the Workspace card on Scan; requires the largest refactor (`kit::Cards`, `ui_shell::ribbon`, `ui_dock`).

---

### 3.4 Comparison at a glance (Capturing in Hybrid HD + Color)

| Metric | Current | Option A (Camera Rail) | **Option B (Capture Focus)** | Option C (Compact Bar) |
| --- | ---: | ---: | ---: | ---: |
| **1440×900 Colour image (5:4)** | 194 × 155 (30k pt²) | 296 × 237 (70k pt²) | **320 × 256 (82k pt², 2.7×)** | 304 × 243 (74k pt²) |
| **1440×900 Simultaneous IR/Depth** | No (toggle only) | Yes (296 × 196) | **Yes (320 × 178, optional Off)** | Yes (304 × 192) |
| **1440×900 Distance histogram** | 120 × 230 (inside image) | 64 × 704 (full height) | **60 × 667 (full camera height)** | 68 × 743 (full height) |
| **1440×900 3D free view** | 813 × 704 (56.5% W) | 1,002 × 704 (69.6% W) | **1,016 × 704 (70.6% W)** | 1,024 × 743 (71.1% W) |
| **1100×680 Colour image (5:4)** | 140 × 112 (16k pt²) | 248 × 198 (49k pt²) | **264 × 211 (56k pt², 3.6×)** | 244 × 195 (48k pt²) |
| **1100×680 3D free view** | 527 × 484 (47.9% W) | 714 × 484 (64.9% W) | **736 × 484 (66.9% W)** | 752 × 523 (68.4% W) |
| **Browser stays top-left across stages** | Yes | No (moves right on Scan) | **Yes (collapses to chip on capture)** | Tabbed |
| **Ribbon height consistent across stages** | Yes (117 pt) | Yes (117 pt) | **Yes (117 pt)** | No (jumps 117 ↔ 78 pt) |
| **900×640 Browser overlap fixed** | No (41 pt overlap) | Yes | **Yes** | Yes |

---

## 4. Recommendation and implementation plan

### 4.1 Why Option B (Capture Focus + Slim Edge Histogram)

1. **Directly fixes the owner's #1 complaint in both idle and capture.** Moving the histogram out of the image slot into a slim 56–60 pt bar restores the full 288 × 230 pt image while idle and grows it to **320 × 256 pt** (1440×900) / **264 × 211 pt** (1100×680) during capture. Even a 16:9 POP 4 colour image becomes **320 × 180 pt** at 1440×900 (2.7× today's area, with zero wasted side width).
2. **Shows Colour and IR/Depth together when there is height.** At 1440×900 during capture, the Colour image stays large on top while an IR/Depth secondary feed sits directly below (toggleable to `Off` if the user wants an even larger single feed or less GPU texture work).
3. **Makes distance and tracking state unmistakable at arm's length.** The tall 60 pt vertical histogram runs along the boundary between the camera column and the 3D view (where the eye naturally scans between camera and 3D model). Tracking lost, Slow down, and *"Turntable: no table found, keeping the whole view"* move to a high-contrast **top-centre viewport banner** (plus a 3 pt coloured viewport frame on Tracking lost / warning) while healthy *"Recording · Pass N"* stays quietly in the dock so the viewport has zero noise when everything is fine.
4. **Gives the live 3D view +200 pt of width during capture without breaking other stages.** Collapsing the Browser to a 30 pt chip and collapsing locked Near/Far sliders to one line reclaims the left column only while capturing — every stage keeps the same 117 pt ribbon and top-left Browser location.
5. **Respects 10–14 fps Hybrid HD + Color performance.** Adding selective texture uploads (only call `TextureHandle::set` for feeds actually visible — never upload unused IR/Depth/Colour buffers) and waking repaints from incoming `ScanUpdate` messages / user input / active easing (instead of unconditional 16 ms polling in `main.rs:575`) removes ~4× redundant GPU redraws per second on software/integrated GPUs without making camera orbit or sliders feel sluggish.

### 4.2 Reviewable implementation chunks (each keeps tests green)

1. **Chunk 1 — Slim distance histogram outside the image slot (idle & narrow fix).**
   - Change `distance_histogram::WIDTH` from `120.0` to `56.0` (compact ticks + bars + `↑/↓ %` header/footer; full band names in hover tooltip and when height/width allow).
   - In `ui_viewport.rs::camera_inset`, give `image_col_w = w + 4.0 + distance_w` instead of subtracting `distance_w` from `w`, and tighten `SIDE_SETTINGS_W` from `270.0` to `228.0` (checking laser slider tracks remain ≥ 55 pt) so total idle card width stays ≤ 600 pt at 1440×900 and ≤ 540 pt at 1100×680.
   - Fix the 900×640 stacked overlap by clamping stacked image height against `content_h - 120.0` (hard Browser floor) when idle.
   - Update `camera_view_*` layout tests (§4.3). *Owner can already test this on a POP 4 after Chunk 1 alone!*
2. **Chunk 2 — Top-centre viewport alert banner for tracking & turntable warnings.**
   - Split `ui_viewport.rs:328-376` into two distinct levels:
     - **Actionable alerts** during capture (*Tracking lost*, *Slow down*, *Too fast to fuse*, *Room light*, *Calibrating*, *Locating*, *Live AI prompt*, *Turntable: no table found, keeping the whole view*) render as a high-contrast top-centre banner (`kit::viewport_alert`, 34 pt tall, red/amber fill + stroke) below the ribbon, centred in the free 3D view, with a subtle 3 pt border stroke around the free 3D view on error/warning.
     - **Passive states** (*Live preview*, *Paused*, *Starting*, *Stopping*, Clean auto-isolation) keep the bottom pill above the nav bar; healthy *"Recording · Pass N"* stays in the dock and status bar so the 3D view stays unobstructed.
   - Add headless layout tests verifying alert placement inside the free 3D view and priority order (Tracking lost > Slow down > Turntable no-support).
3. **Chunk 3 — Capture Focus mode (collapsible Browser chip + dual-camera rail + locked Near/Far collapse).**
   - While `app.capture != Capture::Idle && app.stage == Stage::Scan`, collapse `ui_panels::browser` to a 30 pt top-left chip (`Browser · N passes · Peek`, clickable to open a temporary overlay).
   - Switch Camera View into vertical Capture Focus column (`336 pt` at `W ≥ 1200`, `280 pt` at `1000 ≤ W < 1200`, `248 pt` at `W < 1000`) with primary Colour (or IR if no RGB), optional Secondary Feed (`IR | Depth | Off`) when `content_h ≥ 600`, unfolded live controls (Exposure / Gain / Laser with `kit::marked`), 1-line locked depth-window readout (`Depth 200–600 mm`), and a full-height slim vertical histogram (`60 pt` / `56 pt`) along its right edge.
   - Auto-select Colour as primary when entering a Color-tracking or RGB-enabled pass (remembering manual overrides).
   - Add Capture Focus headless tests at 1440×900, 1280×720, 1100×680, and 900×640.
4. **Chunk 4 — Low-fps redraw & texture-upload efficiency.**
   - Pass an `egui::Context` wake handle (or repaint notifier) to the scan/preview update channel so `main.rs` requests immediate repaint on arriving `ScanUpdate`s instead of blind 16 ms polling while `capture != Idle` with no pointer/keyboard/easing activity (keeping a 250 ms fallback timer for elapsed-time spinners/toasts).
   - In `app.rs::poll_updates`, store the latest pending `ColorImage` per feed and upload only the texture(s) actually rendered in the current layout (Colour only, IR/Depth only, or both in dual-camera Capture Focus).
   - Benchmark frame CPU/GPU time and verify no missed UI updates in tests.

### 4.3 Layout tests that will need updated assertions

Every test below lives in `apps/scancraft/src/app.rs` (lines 6819–7477). Never relax assertions — replace them with strict invariants for the new layout:

| Test | Current assertion | New assertion after rework |
| --- | --- | --- |
| `camera_view_histogram_shares_the_image_slot` | `fitted.right() < layout.image.right()` (histogram steals width from `layout.image`). | **Replace with `camera_view_histogram_sits_beside_full_image`**: assert `layout.histogram.left() >= layout.image.right() + 3.0`, `layout.histogram.width() <= 64.0`, fitted 5:4 image fills `layout.image` (`(fitted.width() - layout.image.width()).abs() < 1.0`), and outside-window labels (`↑ 33%` / `↓ 33%` or full tooltip) render without clipping at 900, 1100, and 1600 wide. |
| `camera_view_default_footprint_is_wide_and_short` | `l.card.width() <= 0.4 * 1600.0`, `l.card.height() <= 300.0`, `l.image.width() == INSET_DEFAULT_W` (288), side-by-side at least 100 pt shorter than stacked. | Keep all idle assertions **and** assert `l.fitted.unwrap().width() >= INSET_DEFAULT_W - 1.0` (proving the histogram no longer shrinks the image!), plus add a Capture Focus assertion: during capture at 1440×900, primary image width ≥ 315 pt, card width ≤ 410 pt (including slim histogram), leaving ≥ 70% of window width free. |
| `camera_view_settings_sit_right_of_the_image_and_the_legend_below_it` | `r.left() >= l.image.right() + 20.0`, `l.settings.left() >= l.image.right() + 20.0`, legend in image column. | Update idle check to assert `l.settings.left() >= l.histogram.right() + 6.0` (settings right of the slim histogram, not overlapping it) and legend under the image; add a separate Capture Focus assertion checking live sliders sit *below* the camera image(s) inside the left column and locked Near/Far collapse to one readout line. |
| `camera_view_stacks_its_settings_above_the_image_in_a_narrow_window` | At 900×560, sliders above `l.image` (`r.bottom() <= l.image.top()`), `l.card.width() <= 340.0`. | Keep sliders-above-image and `l.card.width() <= 340.0`, **and** assert `l.fitted.unwrap().width() >= 220.0` (slim histogram sits beside the image without crushing it below `INSET_MIN_W`) and `l.card.top() >= 120.0 + SHELL_GAP` in full `central` at 900×640 (no Browser overlap!). |
| `camera_view_width_is_clamped_to_its_range_and_settings_stay_shown_in_a_small_window` | Clamps to `[INSET_MIN_W, INSET_MAX_W]`, `l.settings.left() >= l.image.right()`, `l.settings.height() <= 160.0`. | Keep clamp and height bounds; update `l.settings.left() >= l.histogram.right()` on `Stage::Scan` (and `>= l.image.right() + GAUGE_W` on `Stage::Connect`). |
| `camera_inset_sliders_share_one_track_length` | All sliders in `camera_controls` share equal track width inside `SIDE_SETTINGS_W`. | Keep equal-track assertion at the tightened `SIDE_SETTINGS_W = 228.0` **and** assert minimum track length ≥ 55 pt so laser modes stay comfortably draggable. |
| `the_camera_view_does_not_depend_on_the_pass_count` | At 1440×900, 1280×720, 1100×680, 1100×620 with 0 / 2 / 20 passes: list above camera, camera rect invariant. | Keep identical invariant for **idle** (and add 900×640 to prove no overlap), plus verify that during **capture** the Browser collapses to the ≤ 34 pt chip regardless of 0 / 2 / 20 passes and the Capture Focus column rect is invariant. |
| `the_laser_rows_fit_beside_the_image_at_the_small_window_sizes` | Cross Lines + Marker rows fit inside `SIDE_SETTINGS_W` at 1440×900, 1280×720, 1100×680. | Keep for idle with tightened `SIDE_SETTINGS_W = 228.0` and slim histogram; also assert all laser rows (Laser + Laser power + note) fit below the image in Capture Focus at 1100×680 without clipping. |
| `the_scene_is_centred_in_the_free_part_of_the_viewport` | `browser.width() < inset_rect.width()` when idle; free view starts right of left column. | Keep for idle; add a Capture Focus check that `free.half.x >= 0.68` at 1440×900 (wider free 3D view during capture than idle!) and that the top-centre tracking alert banner stays centred on `free.centre.x` without colliding with the triad. |
| `the_live_mask_caption_wraps_inside_the_image_and_the_legend_fits_at_the_minimum_width` | Caption wraps inside `fitted`, legend fits `row.right()`. | Keep unchanged — verify it passes with the wider `fitted` rect and slim histogram at `INSET_MIN_W`. |

---

## 5. Open questions for the owner

1. **Default camera feed in Colour modes (Hybrid HD + Color, Full-field + Color, Cross Lines + Color):** Should Capture Focus default to **Colour** as the large primary image (with IR/Depth as the secondary feed below on tall windows, or behind a tab on short windows), rather than starting on IR as today?
   - *Suggested answer:* **Yes** — default to Colour whenever the active setup records or tracks with colour, and default to IR in depth-only / laser-marker modes; remember manual toggles within the session.
2. **Secondary IR/Depth feed during capture on 1440×900:** Do you want both Colour (320 × 256 pt) and IR/Depth (320 × 178 pt) visible simultaneously during capture (proposed in Option B), or one extra-large single camera image (~340 × 272 pt) with quick tabs?
   - *Suggested answer:* **Both visible by default at window height ≥ 800 pt**, with an `Off` toggle in the secondary header (one click to collapse it and save texture uploads / enlarge the primary view).
3. **Histogram band labels on the slim 56–60 pt bar:** Is colour-coded bands + mm scale (`200 250 350 400 500 600`) + top/bottom `↑ 8% / ↓ 2%` (full words on hover) clear enough while scanning, or do you want the words *Too near / Excellent / Good / Far / Too far* printed inside the bar (which requires ~88–96 pt width instead of 56–60 pt)?
   - *Suggested answer:* **Slim 56–60 pt with colour bands, mm ticks, and `↑/↓ %`** (plus a subtle green highlight on the *Excellent* band), so the camera image and 3D view get the width; full labels stay in the tooltip.
4. **Browser auto-collapse during capture (Option B):** Are you happy with the Browser collapsing to a 30 pt clickable chip (`▸ Browser · 3 passes · Peek`) while capturing and reopening automatically on Stop, or do you ever toggle earlier passes' eyes *while* actively moving the scanner?
   - *Suggested answer:* **Auto-collapse on Start, reopen on Stop**, with one-click *Peek* overlay if you ever need to toggle a pass's eye mid-capture (or while paused).
5. **Tracking lost peripheral cue:** Beside the red top-centre alert banner, do you want a subtle **3 pt red border around the 3D viewport** while tracking is lost (so you notice it out of the corner of your eye without reading text)?
   - *Suggested answer:* **Yes** for *Tracking lost* (red) and *Slow down* / *Turntable: no table found* (amber), kept thin (3 pt) and non-flashing so it catches peripheral vision without distracting at 10–14 fps.

---

## 6. Implementation

Option B was built as the four chunks of §4.2, one commit each (`79767f6`, `669fb84`, `95e766b`, `5b36145`). Scanning, tracking, driver and pipeline behaviour are unchanged. The owner's answers to §5 were the suggested ones.

### 6.1 What was built

| Chunk | Where |
| --- | --- |
| 1. Slim histogram outside the image slot | `distance_histogram.rs:110` `show` (mm ticks, tinted bands, best band highlighted, `↑ n%` / `↓ n%` readouts at top and bottom; `tooltip` :75 has the full band names, `readouts` :95). Widths 56 / 60 (focus) / 52 (narrow): `ui_viewport.rs:71` `distance_strip_w`. Side-by-side vs stacked card: `ui_viewport.rs:1346` `inset_layout_side` (between 800 and 1000 pt it falls back to side-by-side when the stacked card would leave the Browser under 120 pt, which fixes the 900×640 overlap). Slider tracks stay ≥ 55 pt: `kit::compact` (`kit/form.rs:75`), `SIDE_SETTINGS_W = 234` (`ui_viewport.rs:31`), laser row label "Power". |
| 2. Alert banner and border | `kit/chrome.rs:265` `AlertLevel`, `:303` `viewport_alert`, `:319` `viewport_border` (3 pt, no animation). `ui_viewport.rs:495` `viewport_notice` (Tracking lost = red, Slow down and "Turntable: no table found" = amber, priority lost > slow > turntable), `:541` `alert_banner_at` (centred on the free 3D view, clear of the axis triad, wraps). The toast sits under the banner. The healthy "Recording" pill was dropped (dock and status bar show it). |
| 3. Capture Focus | `ui_viewport.rs:1420` `focus_wanted`, `:1458` `primary_view` (Colour when the setup tracks or records colour, IR otherwise; a manual switch is kept, `sync_inset_view` :51), `:1480` `secondary_view`, `:1497` `focus_geometry`, `:1656` `camera_inset` (focus branch, `secondary_header` :1622 with the `Off` toggle, `view_switch` :1590, `draw_distance_strip` :1572). Second feed only when the view is ≥ 742 pt high (window ≥ 800, `DUAL_FEED_MIN_VIEW_H` :1397). Locked Near/Far become one line: `ui_panels.rs:2281` `camera_controls_with`. Browser chip and Peek overlay: `ui_panels.rs:167` `browser_chip`, wired in `central` (`ui_viewport.rs:91`; Peek `PEEK_MAX_H` 420 pt, drawn over the 3D view, cameras do not move; reset when the capture ends). |
| 4. Repaints and uploads | `app.rs:3228` `repaint_after` (16 ms only for animation and busy states, 250 ms watchdog while streaming, `None` when idle), `:3165` `update_channel` (a forwarder task wakes the window once per arriving update), `:3239` `poll_updates` (returns whether data arrived), `:3204` `upload_feed_textures` and `:88` `FeedSet` (only the feeds a card draws are uploaded; pending images are kept so a feed shown later appears at once), `:3185` `feed_size`. `main.rs` uses `repaint_after` instead of the old always-on rule. |
| Dev steps | `dev.rs`: `peek[:off]`, `second:ir\|depth\|colour\|off`; `cameraview` marks the view choice as manual. |

### 6.2 Measured sizes (pt), before and after

"After" is measured by the layout tests on the final code (window height minus the 58 pt app and status bars). Colour is shown as the mock's 5:4 and as a real POP 4 16:9 stream.

| Window | State | Image before | Image after | Card after | Histogram | 3D free view |
| --- | --- | --- | --- | --- | --- | --- |
| 1440×900 | idle 5:4 / 16:9 | 194×155 | **288×230** / 288×162 | 598×274 | 56×230 | 828 (57.5 %) |
| 1440×900 | capturing 5:4 | 194×155 | **320×256** + second 225×180 | 394×594 | 60×584 | 1032 (71.7 %) |
| 1440×900 | capturing 16:9 | 194×109 | **320×180** + second 225×180 | 394×518 | 60×508 | 1032 |
| 1280×720 | idle 5:4 / 16:9 | — | 288×230 / 288×162 | 598×274 | 56×230 | 668 (52.2 %) |
| 1280×720 | capturing 5:4 / 16:9 | — | 320×256 / 320×180, no second feed | 394×384 / 394×308 | 60 | 872 (68.1 %) |
| 1100×680 | idle 5:4 / 16:9 | 140×112 | **242×194** / 242×136 | 552×238 | 56×194 | 534 (48.5 %) |
| 1100×680 | capturing 5:4 / 16:9 | 140×112 | 264×211 / 264×148 | 334×353 / 334×290 | 56 | 752 (68.4 %) |
| 900×640 | idle 5:4 / 16:9 | 126×101 | 220×176 / 220×124 | 530×220 | 56×176 | 356 (39.6 %) |
| 900×640 | capturing 5:4 / 16:9 | 126×101 | 232×186 / 232×130 | 298×328 / 298×272 | 52 | 588 (65.3 %) |

The proposal predicted 288×230 idle, 320×256 capturing and about 1,016 pt (71 %) of 3D view at 1440×900; the build is within a few pt of all three (1,032 pt for the 3D view).

### 6.3 Tests

New or changed tests are in `apps/scancraft/src/app.rs` (about lines 7121–7850). Changed per §4.3, strict instead of relaxed: `camera_view_histogram_sits_beside_full_image` (replaces `…shares_the_image_slot`; histogram outside the image slot at 900 / 1100 / 1600 wide, `↑ 33%` / `↓ 33%` and tooltip), `camera_view_default_footprint…` (full-width image), the stacked, settings-right-of-image, clamp, pass-count (now also 900×640 and the 120 pt floor) and laser-row tests (tracks ≥ 55 pt). New:

- alert and border: `tracking_lost_is_a_red_banner_and_border_over_the_free_part_of_the_3d_view`, `slow_down_and_no_table_are_amber_and_the_priority_is_lost_then_slow_then_turntable`, `passive_states_keep_the_quiet_pill_and_no_banner_or_border`, `a_toast_sits_under_the_alert_banner`;
- image sizes idle vs capturing and letterboxing: `the_camera_image_grows_while_capturing_and_matches_the_proposal_sizes`, `a_16_9_colour_feed_is_letterboxed_exactly_idle_and_capturing`, `the_second_feed_needs_a_tall_window_and_can_be_turned_off`;
- primary feed per mode: `the_primary_feed_follows_the_setup_until_the_user_chooses`, `clicking_the_view_switch_is_a_manual_choice`;
- Browser chip and Peek: `the_browser_is_a_chip_while_capturing_and_comes_back_on_stop`, `peek_opens_the_list_over_the_3d_view_without_resizing_the_cameras`, `capture_focus_locks_the_depth_window_to_one_line_and_keeps_the_laser_rows`;
- repaint policy: `a_streaming_frame_without_new_data_asks_for_no_quick_repaint`, `an_arriving_update_wakes_the_window_and_nothing_else_does`, `only_the_feeds_a_card_shows_are_uploaded`, `the_card_reports_which_feeds_it_draws`, `a_feed_not_shown_yet_is_still_offered_as_the_second_view`.

Summary lines of the final runs are in §6.6.

### 6.4 After screenshots

`after-01` … `after-15` in this folder: idle, Hybrid HD + Color capturing, tracking lost and turntable no table at 1440×900 (01–04), 1280×720 (05–08) and 1100×680 (09–12); 13 narrow capturing and 14 narrow idle at 900×640; 15 Peek open while capturing at 1440×900; 16–20 from the review rounds (marker capture with the legend at 1440×900 and 1100×680, Peek and the inspector open while capturing at 1440×900 and 1280×720, the inspector open while capturing at 1100×680). Generated on Linux (Xvfb, software GL) with `scancraft --mock --mock-modes pop4 --open <demo project> --auto "size:W,H,…"`. All were looked at: no overlap, clipping or unreadable text. The simulator pass shows no points under software GL, so the 3D view is empty, as in the `current-*` set.

### 6.5 Differences from the mockups, and why

- **Second feed** is a strip capped at 16:9 (225×180 for the 5:4 IR) rather than the mockup's 320×178; it appears only when a picture of that feed exists and the window is ≥ 800 pt high.
- **Primary slot follows the feed's aspect while capturing** (a 16:9 colour stream gets 320×180, not a 5:4 slot with bars). The idle slot stays 5:4 so the card does not jump on connect.
- **The Capture Focus card is anchored under the chip** (top), not at the bottom, so there is no gap above it.
- **The "Recording · Pass N" bottom pill is gone**; the alert banner replaces the warning pills, and passive states (Paused, Starting, Stopping, preview, busy) keep the bottom pill.
- **900×640 idle** uses the side-by-side card (3D view 40 % wide) instead of a stacked one, because the stacked card pushed the Browser under 120 pt; this is the overlap the review of the proposal asked about.
- **Peek** is placed to the right of the camera column and capped at 420 pt high.
- **"Laser power" row is labelled "Power"** (hover shows the full name) so the sliders keep ≥ 55 pt tracks in the 234 pt column.
- **A 250 ms watchdog repaint stays** while a capture or preview streams, so a stalled stream is noticed. Everything else is event driven.
- **No 16:9 screenshot**: the simulator's colour feed is 5:4. 16:9 is covered by the layout tests only.
- **Repaint rate not measured on screen.** Scripted `--auto` runs force a redraw every 16 ms by design (`main.rs`, `dev.rs`), so the reduction cannot be shown with the screenshot harness; it is covered by the policy tests above. A live check on a real 10–14 fps capture (frames per second drawn, GPU load) is still open.

### 6.6 Test runs

Linux sandbox, Rust 1.99.1, release profile. Several app tests wait for the simulator with timeouts and fail only when the whole suite runs in parallel on the loaded machine; each failure passed when run alone, and a full run passed with no failure.

```
cargo test --release --no-fail-fast -p scancraft-ui
test result: ok. 21 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out

cargo test --release --no-fail-fast -p scancraft --bin scancraft -- --skip discovery
run 1: test result: FAILED. 645 passed; 6 failed; 28 ignored; 0 measured; 2 filtered out; finished in 260.65s
run 2: test result: ok.     651 passed; 0 failed; 19 ignored (name-filtered rerun of the same suite)
run 3: test result: FAILED. 650 passed; 1 failed; 28 ignored; 0 measured; 2 filtered out; finished in 246.21s
```

Further full runs of this branch: 648 passed / 3 failed (twice, different tests each time). The base commit (`50a40c2`, the same suite without the new tests) showed the same pattern in the same sandbox: run A 634 passed / 0 failed, run B 630 passed / 4 failed (`the_live_ai_mask_card_is_open_with_the_models_installed…`, `a_captured_marker_map_is_saved_reopened…`, `a_pass_recorded_but_never_saved_keeps_its_id…`, `continuing_a_pass_tracked_on_the_object_keeps_it_on_the_object…`). So these are existing load-flaky capture/recording tests ("timed out waiting for frames to be tracked", "the scanner stopped sending frames"), not caused by this branch; a different set fails in each run, and every one that was rerun alone passed (for example `raw_recording_can_be_turned_off_and_the_simulator_is_not_recorded_by_default` 4 of 4, 1.2 s). The new layout, alert, Peek and repaint tests take 0.02-0.6 s each and passed in every run.

### 6.7 Review

An independent review of §6 found two medium and seven low points. What is in the tree:

- **Peek over the inspector (medium), fixed.** `ui_viewport.rs` (`central`, `peek_bounds_right`): while a capture runs and Peek is open the inspector starts right of the pass list instead of at the cameras' right edge, where the list also sits. Test `peek_and_the_inspector_never_cover_each_other_while_capturing` (1440×900, 1280×720, 1100×680: inspector right of the cameras, list and inspector do not intersect, the cameras do not move, the inspector returns next to the cameras when Peek closes); it failed before (list `[408,131]-[656,352]` against inspector `[408,131]-[688,251]`). Screenshot `after-18-peek-inspector-capturing-1440x900.png`.
- **Marker legend gone in Capture Focus on a Colour primary (medium), fixed.** `ui_viewport.rs` (`focus_geometry`, `legend_under_second`, the Capture Focus column in `camera_inset`): in marker modes the legend is drawn under the IR picture, which is the second feed when Colour or Depth is primary, else under the primary (IR second feed off, no IR picture, or a window under 800 pt). The height is reserved in `focus_geometry` for either place (2 pt more when it sits under the second feed, whose trailing gap it replaces). Test `the_marker_legend_stays_while_capturing_whichever_feed_is_primary` (Colour and IR primary at 1440×900, 1100×680, 900×640: legend present, under the right slot, inside the card, above the settings, text inside the row, card inside the window); it failed before ("the legend is drawn while capturing"). Screenshots `after-16-marker-capture-1440x900.png` (legend under the IR second feed) and `after-17-marker-capture-1100x680.png` (legend under the Colour primary, no second feed).
- **Update forwarder (low), fixed.** `app.rs` (`update_channel`): the repaint is requested before the send as well as after, so a full 4-deep queue cannot delay the wake until the watchdog.
- **Wording (low), changed in the glossary.** `docs/architecture/ui-wording.md`, entry *Camera View*: Capture Focus, the Browser chip and Peek, the second view, the locked depth-window line, and the compact row label "Power" (hover "Laser power") are described.
- **Not changed, still true:** the second feed is capped at 16:9, so the 5:4 IR picture leaves side bars (finding 3); the locked depth line wraps to two lines at 1100 pt and below and its test checks the text, not the height (5); the banner and border use the previous frame's free view for one frame after Start or a resize (6); a Colour second feed does not forward live-AI clicks or captions (7). The last one only matters with live AI on, IR as the manual primary and Colour as the second view.
- Screenshots 01–15 are the ones of §6.4: this change does not alter their states (no marker overlay, no inspector open).

Test runs after the review fixes (same sandbox, release):

```
cargo test --release --no-fail-fast -p scancraft-ui
test result: ok. 21 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out

cargo test --release --no-fail-fast -p scancraft --bin scancraft -- --skip discovery
test result: FAILED. 649 passed; 4 failed; 28 ignored; 0 measured; 2 filtered out; finished in 276.27s
  failed under load: a_new_pass_hides_the_earlier_ones_but_continuing_does_not, a_reopened_scanned_pass_shows_the_same_automatic_object_choice,
  continue_pass_merges_the_capture_map_into_the_pass_marker_list, continuing_a_pass_after_the_card_changed_runs_on_the_passs_own_settings
rerun of those four together: 3 passed, 1 failed (the reopened-pass test); that test alone: ok. 1 passed (2.67 s)
```

The failures are capture / replay tests ("the scanner stopped sending frames") of the load-flaky kind described above, none touches the Camera View. Both new tests pass in the full run.

#### Second review round

- **Inspector height in Capture Focus (medium), fixed.** The inspector was given the pass list's 120 pt minimum because the camera card is wider than the Browser column (`inspector_bottom = browser_bottom`). In Capture Focus nothing sits above it, so it now runs down to the navigation bar's pill like the Peek list (`ui_viewport.rs:472`); the navigation bar's rectangle is kept in `ScanCraftApp::nav_rect` (`ui_viewport.rs:346`, `app.rs:781`) so the test can check against it. `peek_and_the_inspector_never_cover_each_other_while_capturing` now asserts, at 1440×900 / 1280×720 / 1100×680: inspector height at least 300 / 200 / 180 pt, right of the cameras and the chip, clear of the navigation bar, list and inspector disjoint and ordered cameras | list | inspector with Peek open, the cameras unmoved, and after Peek closes the inspector has exactly the rectangle it had before (the old closing check held for almost any layout). It failed before: inspector `[408,131]-[688,251]`, 120 pt high. Screenshots `after-18` (1440×900, Peek open), `after-19` (1280×720, Peek open), `after-20` (1100×680, no Peek).
- **Forwarder queue (low), fixed.** `app.rs:3171` `update_channel`: the forwarder now holds no update; it reserves the one place in the window's queue (capacity 1) before it takes the next update from the worker's channel (capacity 4). The worker's `ui.capacity() > 0` test therefore turns false when the window takes nothing, as before (at most 4 queued for the worker plus 1 for the window, instead of 4 + 4 + 1 in flight), and each update still wakes the window. Test `the_wake_forwarder_keeps_the_workers_backpressure`: 20 sends without polling, at most 5 accepted and `capacity() == 0`; one poll gives room again. Before: 9 accepted.
- **Stale feed picture when idle (low), fixed.** `app.rs:3207` `upload_pending`, `app.rs:3243` in `repaint_after`: while a feed the card shows still has a picture waiting for its texture upload, one more frame is requested (`ANIMATION_FRAME`), so a feed switch or the first frame of a newly shown feed with no stream running does not wait for the next mouse move. Test `a_feed_switch_with_a_waiting_picture_draws_once_more_while_idle` (quiet before, one frame after the switch, quiet after the upload).
- **"Power" label (low), glossary changed.** The code says "Power" in every layout (`ui_panels.rs:2379`); the 54 pt label column would shorten the slider track for "Laser power" (tracks must stay ≥ 55 pt, tested). The glossary (`ui-wording.md`, *Camera View*) now says the same: **Laser** the exposure in ms, **Power** the level in every layout, hover "Laser power (1-10)".
- **Test tidy (low).** `the_primary_feed_follows_the_setup_until_the_user_chooses` (`app.rs:7601`): the unused `seg_colour` is gone and the manual choice now comes from a real click on the Colour segment of the switch.
- **Red patch at the bottom left of `after-16` (the first version).** Not pinned to a cause, and probably not UI: it lay under the camera card (so in the 3D view's layer), was filled with scene colour and sat on the red world X axis. It did not return in 11 later runs of the same script (two retakes, four more runs, the new set), and the new `after-16` has only the thin axis line. The point sprites have a constant pixel size (`scene.wgsl`), so a close point cannot blow up. Treated as a software-GL rendering fluke of the 3D view; if it shows on a real GPU it is a renderer question, not a layout one.

Test runs after this round (release, same sandbox):

```
cargo test --release --no-fail-fast -p scancraft-ui
test result: ok. 21 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out

cargo test --release --no-fail-fast -p scancraft --bin scancraft -- --skip discovery
run 1: test result: FAILED. 651 passed; 4 failed; 28 ignored; 0 measured; 2 filtered out; finished in 268.27s
       (mock_capture_with_color_populates_rgb_keyframes_by_default, raw_recording_can_be_turned_off_and_the_simulator_is_not_recorded_by_default,
        review_no_reprojection_on_ui, scanner_button_play_starts_and_stops_a_capture; the four rerun together: 9 passed, 0 failed)
run 2 (--test-threads=3): test result: FAILED. 653 passed; 2 failed; 28 ignored; 0 measured; 2 filtered out; finished in 315.34s
       (a_stop_keeps_the_frame_the_worker_had_queued_in_the_capture_files, review_continued_colour_preserves_each_image_and_pose; each run alone 3 of 3: ok)
```

The failures are the simulator capture / recording tests that time out under load ("the scanner stopped sending frames"), a different set each run, as in §6.6 and on the base commit; they do not use the window's update forwarder (`repaint` is unset in them). New tests of this round: `peek_and_the_inspector_never_cover_each_other_while_capturing` (rewritten), `the_wake_forwarder_keeps_the_workers_backpressure`, `a_feed_switch_with_a_waiting_picture_draws_once_more_while_idle`; the first two failed before the fixes (checked by reverting the fixes), the third was written with its fix.
