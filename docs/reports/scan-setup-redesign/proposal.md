# Scan Setup Redesign Proposal

Status: **proposal only** (no product code changed). Written 2026-12-11 in response to the product
owner's feedback on the Scan Setup modal (`apps/scancraft/src/ui_setup.rs`,
`apps/scancraft/src/scan_modes.rs`, `apps/scancraft/src/ui_panels.rs`).

> **Product owner's complaint:**
> "It's way too busy now, too much information on one screen, so a new user just wouldn't know
> where to even look. It needs a clearer structure so you see which sections you actually need to
> interact with. We can also get rid of the top part where it tells you to just start with
> Full-field HD."

---

## 1. Current Screen: Screenshots & Complete Element Inventory

Screenshots of the current UI were captured in this sandbox with the real binary using the
built-in POP 4 simulator (`scancraft --mock --mock-modes pop4 --auto ...`, 1440×900, compressed
with `pngquant`):

| Screenshot | What it shows |
| --- | --- |
| [`current-01-top-fullfield.png`](current-01-top-fullfield.png) | Top half of the Scan Setup modal (Full-field HD + Feature). Sections 3, 4, and 5 are completely below the fold even at 1440×900. |
| [`current-02-bottom-fullfield.png`](current-02-bottom-fullfield.png) | Lower half after scrolling (`setupscroll:900`): lower Scan mode tiles, `About this mode`, `3 What you scan` (with tooltip showing internal doc paths), `4 Detail and Motion`, `5 Extras`. |
| [`current-03-laser-marker.png`](current-03-laser-marker.png) | Cross Lines + Marker + Shiny / metal after clicking a tile fix (`Adjusted` banner + `RECOMMENDED START` banner both stacked at the top). |
| [`current-04-global-marker.png`](current-04-global-marker.png) | Global Marker selected: inline Step 1 / Step 2 Marker Map panel pushes Section 2 even further down. |
| [`current-05-scan-card-camera.png`](current-05-scan-card-camera.png) | Scan stage with Scan Setup closed: Scan card (`Scan Settings` / `Scan Setup` summary + `CAMERA` + `AI MASK` + `DENSITY` + `Start Capture`) alongside Camera View with `kit::marked` highlight on `Exposure`. |

### 1.1 Scan Setup modal (`apps/scancraft/src/ui_setup.rs::scan_setup_modal`), in top-to-bottom order

| # | Element | Code location | What it is for | How often a user needs it |
| --- | --- | --- | --- | --- |
| 1 | **Header bar**: title `"Scan Setup"`, device + link chip (`Model · Transport` or `No scanner connected`), subtitle hint (`"Choose how frames are joined, then how the surface is measured"`), close `×` button | `setup_header` (L721–748) | Identifies the modal, shows which scanner/link is active, closes the modal. | Every scan (chip + close); subtitle is **never: info only**. |
| 2 | **Conditional notice banners**: `No scanner` (+ `Go to Connect`), `Capturing` (locked), `Adjusted` (what moved + optional `Reset` button) | `setup_body` (L778–797) | Alerts when disconnected, capturing, or when a pick auto-reconciled another field / kept user exposure. | Sometimes (only appears when triggered). |
| 3 | **`RECOMMENDED START` banner**: blue-accented card showing `"Feature · Full-field HD · Everyday object"`, 1-line `why`, and `"Selected"` / `"Use Recommended"` button | `setup_body` (L800–824) | Shortcut to reset to the driver's default combination. | **Rarely / never** (already the default; explicitly requested to be removed). |
| 4 | **Section `1 Tracking`** heading + hint (`"How frames are joined — choose one first"`) + 4 large tiles (`Feature`, `Marker`, `Global Marker`, `Color`) | `setup_body` (L826–835), `tracking_tiles` (L296–316) | Picks the tracking algorithm. Each tile renders icon, title, badge (`Start here`, `Simulator only`, `Handheld untested`), 2–3 lines of `use_for`, 2–3 lines of `Needs: ...`, plus tooltip (`Avoid when`, `Status`, `Source`). | **Every scan** (or when switching between shaped parts vs markers). |
| 5 | **Tracking info box** (`Avoid when` + `Status`) | `setup_body` (L836–843) | Full-width bordered panel below Tracking repeating caution & dev test status (e.g. `"scanner version 5.3.94"`, `"built 2026-12-09"`). | **Never: info only**. |
| 6 | **Global Marker two-step panel** (only when `Tracking == GlobalMarker`): `Step 1 · Capture or Import Marker Map` (name field, `Capture Marker Map`, `Import Revo Markers…`, `Delete Marker Map…`) + `Step 2 · Scan the Object (Track against)` (saved map radios + `None · build one while capturing`) | `global_marker_panel` (L497–569) | Manages reusable marker maps and chooses one-step vs two-step Global Marker capture. | **Sometimes** (every time Global Marker is used). |
| 7 | **Section `2 Scan mode`** heading + hint (`"How the surface is measured — N fit X tracking"`) + 6 large tiles (`Full-field HD`, `VCSEL Rapid`, `Hybrid HD`, `Cross Lines`, `Single Line`, `Auto Turntable`) | `setup_body` (L849–862), `light_tiles` (L318–338) | Picks the scanner's light source / depth pipeline. Each tile renders icon, title, working distance (`250–500 mm`), badge (`Handheld untested`), `use_for`, `Needs: ...`, and when invalid/unavailable: yellow reason + blue `→ Switch …` fix link. | **Every scan** (primary mode choice). |
| 8 | **`About this mode — <title>` panel**: 2-column bordered card with `Use for`, `Needs`, `Avoid when`, `Status`, `Speed` (3-dot meter + text), `Detail` (3-dot meter + text), `Distance` + `distance_note` | `about_mode` (L461–493) | Detailed reference card for the selected scan mode; repeats `Use for` and `Needs` verbatim from the tile directly above it. | **Never: info only**. |
| 9 | **Section `3 What you scan`** heading + hint (`"Surface preset — sets exposure, gain and depth window"`) + 5 tiles (`Everyday object`, `Dark / black`, `Shiny / metal`, `Face`, `Outdoor`) | `setup_body` (L868–877), `object_tiles` (L340–359) | Picks the surface/material preset (exposure, gain, depth window, threshold). Greyed tiles show yellow reason + blue `→ Switch …` fix link; `Face` and `Outdoor` carry amber `Unverified` badges. | **Sometimes** (everyday default covers most scans; Dark/Shiny when part material demands it). |
| 10 | **Section `4 Detail and Motion`** heading + hint (`"Host-side fusion and filtering"`) + 3 side-by-side cards: **Detail (point pitch)** (`0.3 / 0.5 / 1.0 mm` + prose), **Motion** (`Handheld / Turntable, cont. / Turntable, step` + prose), **Record colour** (checkbox + prose/lock reason) | `detail_and_motion` (L572–638) | Sets fusion point spacing, turntable filtering/basis, and RGB texture capture. | **Sometimes** (Detail & Motion are set per project/rig; Record colour is set once and left). |
| 11 | **Section `5 Extras`** heading + collapsed fold `Camera, AI Mask, Density`: read-only `Camera` summary + note, read-only `AI Mask` On/Off + warning + note, interactive **Density** slider (`0.5–10.0 M pts`), read-only `Recording raw` On/Off | `extras` (L641–660) | Shows read-only status of settings owned by other panels, plus the point-budget slider. | **Rarely** (Density slider); Camera / AI Mask / Recording raw are **never: info only** here. |
| 12 | **Sticky footer**: `SETUP <one-line summary>` + optional status/Global Marker plan on the left; `Close` and `Start Capture` on the right | `setup_footer` (L896–928) | Confirms the full active configuration and starts capture (or closes and keeps changes). | **Every scan**. |

### 1.2 Related elements in the Scan card (`ui_panels.rs::scan_body`, `ui_setup.rs`)

| Element | Code location | What it is for | Frequency / overlap |
| --- | --- | --- | --- |
| **Pass strip** (after Stop): stats + `Continue This Pass`, `New Pass, Same Settings`, `New Pass, Other Settings…` | `ui_setup.rs::pass_strip` (L1021–1103) | Post-capture next step. | Every multi-pass session (keep as-is). |
| **Next pass: where is the object?** (`Object moved` / `Same position`) | `ui_setup.rs::next_pass_row` (L984–1017) | Placement for subsequent passes. | Every pass after Pass 1 (keep as-is). |
| **Scan Setup summary block** + `Scan Setup…` / `Change Setup…` button | `ui_setup.rs::summary_block` (L934–981) | Shows current setup summary + depth window + raw recording + Global Marker / AI mask notes; opens Scan Setup modal. | Every scan (keep, minor wording fix on card header `Scan Settings` → `Scan`). |
| **Camera** section (open by default) | `ui_panels.rs::scan_body` (L1619–1635) | Read-only Exposure, Laser, Depth + `Show Camera View` button. | Duplicates Camera View when Camera View is already open (keep `Show Camera View` when closed; could be collapsed by default when Camera View is visible). |
| **AI Mask (Experimental)** & **Density** sections | `ui_panels.rs::scan_body` (L1636–1645) | Live AI mask controls & point-budget slider (duplicated in Scan Setup Section 5). | Rarely / sometimes. |
| **Start Capture** / **Stop Capture** pinned button | `ui_panels.rs::capture_button` (L1654–1683) | Starts/stops capture (`Space`). | Every scan (keep as-is). |

---

## 2. Diagnosis: Why the Current Screen Feels Overwhelming

1. **Above-the-fold overload**: At 1440×900 (`current-01-top-fullfield.png`), the modal displays
   roughly 350 words of prose, 10 large tiles, 2 full-width info panels, 5 amber badges, and 3
   yellow/blue warning blocks — yet Sections 3 (`What you scan`), 4 (`Detail and Motion`), and 5
   (`Extras`) are **completely hidden below the fold**. At 1100×680 the user has to scroll more
   than two full screen heights to see all five sections.
2. **The `RECOMMENDED START` banner competes with real controls**: It sits at the very top with a
   full blue accent border (the same visual weight as a selected tile), pushing Section 1 down by
   ~72 pt even when the recommended setup is already selected (`Selected` disabled button).
3. **Heavy duplication of passive prose**:
   - `About this mode — Full-field HD` repeats `Use for` and `Needs` word-for-word from the
     selected tile immediately above it.
   - The Tracking info box (`Avoid when` + `Status`) wedges a full-width bordered card between
     Step 1 and Step 2, visually breaking the step progression.
   - Developer verification notes (`"scanner version 5.3.94"`, `"built 2026-12-09"`) and internal
     repository paths (`"Source: docs/architecture/scan-modes.md §3; docs/protocol/modes.md §5"` in
     tooltips, visible in `current-02-bottom-fullfield.png`) appear in user-facing UI.
4. **Invalid and unbuilt options occupy full-size tiles**:
   - With `Feature` tracking active, `Cross Lines`, `Single Line`, and unimplemented
     `Auto Turntable` consume an entire 3-tile row (half of Section 2's area).
   - In Section 3 (`What you scan`), `Shiny / metal` and `Outdoor` carry 3 extra lines of yellow
     warning + blue fix text, stretching all 5 tiles in the row to ~130 pt tall even though
     `Everyday object` only has 4 words.
   - With `Full-field HD + Marker`, 4 of the 5 surface tiles are greyed out.
5. **Badge fatigue**: Almost every option carries an amber warning chip (`Handheld untested`,
   `Simulator only`, `Unverified`). When 6 out of 10 tiles are flagged amber, warnings lose
   meaning and create visual noise.
6. **Interactive vs read-only sections are mixed**: Section `5 Extras` gets a numbered step circle
   just like Tracking and Scan mode, yet 3 of its 4 rows (`Camera`, `AI Mask`, `Recording raw`) are
   read-only pointers to other panels.
7. **"Tracking first" fights the user's mental model**: New users think *"I want to scan a shiny
   metal part with Cross Lines"* or *"I want Full-field HD"*, not *"I want Marker tracking"*. Because
   `Feature` is selected by default, `Cross Lines` and `Single Line` appear greyed out on first
   open, forcing the user to read yellow error text and click a small `→ Switch tracking to Marker`
   link just to pick a laser mode.

---

## 3. Proposed New Structure

### 3.1 Core structural changes

1. **Remove the `RECOMMENDED START` banner** completely. Full-field HD + Feature + Everyday object
   is already the initial default; no top banner is needed.
2. **Three clear interactive steps + one collapsed fine-tuning drawer** — fits on **one screen**
   at 1100×680 with zero scrolling for normal modes:
   - **Step 1 · Scan mode** (what light/sensor mode to scan with) — every *available* mode on the
     connected scanner and link is immediately clickable. No mode is ever greyed out because of a
     previous tracking selection.
   - **Step 2 · Tracking** (how frames are joined) — shows **only the tracking modes valid for the
     chosen Scan mode** (2 to 4 compact cards in one row). When `Global Marker` is chosen, its
     two-step Marker Map panel opens right below Step 2.
   - **Step 3 · Surface** (object preset: `Everyday object`, `Dark / black`, `Shiny / metal`,
     `Face`, `Outdoor`) — rendered as a **single row of compact selectable chips** showing **only
     the presets valid for `(Scan mode, Tracking)`**. When on a non-laser mode, a single subtle
     hint line below the chips says where `Shiny / metal` lives (`"Scanning shiny metal? Pick Cross
     Lines or Single Line in step 1."`) with a quick link — no giant greyed tiles.
   - **Collapsible `More settings` bar** (collapsed by default) — shows a live one-line summary of
     its contents (`0.5 mm · Handheld · Colour on · 2.0 M pts`, or an amber callout if Colour is
     forced off by the link). Expanding it reveals **Detail (point pitch)**, **Motion**, **Record
     colour**, and **Density**.
3. **Compact tiles (2 lines max)** + **progressive disclosure for reference details**:
   - Each Scan mode tile shows only:
     - Line 1: Icon + **Title** + working distance (`250–500 mm`) on the right.
     - Line 2: One short sentence of what it is for.
     - Optional subtle pill *only* for actionable physical requirements (e.g. `Needs markers` on
       Cross Lines / Single Line).
   - Remove the standalone `About this mode` card and Tracking `Avoid when / Status` box.
   - Move `Avoid when`, `Speed` / `Detail` ratings, and verification caveats (`Handheld untested`,
     `Simulator only`, `Unverified`) into:
     1. The tile's **hover tooltip** (plain user language, **no internal repo `Source:` file paths**).
     2. A compact, single-line **`ⓘ Mode details ▸`** disclosure tucked quietly at the bottom-right
        of Step 1 (collapsed by default; clicking it expands Speed / Detail / Distance / Avoid when
        for the selected mode if a user wants to read them).
4. **Compact treatment of unavailable modes**:
   - Modes unavailable on the current **link** (e.g. `VCSEL Rapid` over USB, or `Cross Lines` /
     `Single Line` over USB when the HID interface cannot be opened) are **not** full-height tiles.
     They appear in a single muted strip right beneath Step 1:
     `Unavailable over USB: VCSEL Rapid (connect over Wi-Fi)` (with full reason on hover or inline
     if short).
   - Unimplemented hardware modes (`Auto Turntable`) sit in a single dim line or collapsed note
     (`Not yet available: Auto Turntable`) rather than taking a full tile slot.
5. **Remove read-only `Extras` from Scan Setup**:
   - `Camera`, `AI Mask`, and `Recording raw` are removed from the Scan Setup modal because they
     cannot be edited there (Camera lives in Camera View, AI Mask in the Scan card, Recording raw
     in Save Project).
   - **Exception**: if Live AI mask is enabled and will be turned off because Colour is off for the
     chosen mode/link, show that one-line warning next to `Record colour` (and in the collapsed
     `More settings` summary line / footer) so the user is never surprised.
   - **Density** moves into `More settings` (keeping it editable in both Scan Setup and the Scan
     card).
6. **Reconciliation still keeps the choice always valid**:
   - Picking a Scan mode in Step 1 keeps the current Tracking and Surface if valid; otherwise
     `reconcile_after_change(Field::Light)` moves Tracking/Surface to the nearest valid pair and
     shows the compact 1-line `Adjusted` notice at the top (e.g., `"Tracking changed to Marker:
     Cross Lines does not go with Feature tracking."`).
   - Picking a Tracking mode in Step 2 keeps Surface if valid; otherwise moves Surface (e.g.,
     Full-field + Feature + Dark → Marker moves Surface to `Everyday object` with the 1-line
     `Adjusted` notice).

---

## 4. Layout Sketches per State

All sketches target 1100×680 minimum width (modal width ~1020 pt; 3 columns for 5 modes = 3 + 2
balanced, or 2 columns on narrow widths) and fit **without scrolling** in States A, B, D, E.

### State A: Full-field HD + Feature (Wi-Fi — default opening state)

```text
+---------------------------------------------------------------------------------------------------+
| Scan Setup   [Revopoint POP 4 · Wi-Fi (192.168.x.x)]                                          [X] |
+---------------------------------------------------------------------------------------------------+
|                                                                                                   |
| (1) Scan mode                                                                 [i] Mode details >  |
| +------------------------------+ +------------------------------+ +-----------------------------+ |
| | [*] Full-field HD  250-500mm | | [ ] VCSEL Rapid    200-600mm | | [ ] Hybrid HD    250-500mm  | |
| | Best all-round detail for    | | Longer range; dark or        | | Full-field detail with      | |
| | everyday objects.            | | outdoor scenes.              | | dot-projector robustness.   | |
| +------------------------------+ +------------------------------+ +-----------------------------+ |
| +------------------------------+ +------------------------------+                                 |
| | [ ] Cross Lines    200-350mm | | [ ] Single Line    200-350mm |                                 |
| | Shiny metal & dark parts.    | | Deep holes, grooves & small  |                                 |
| | [Needs markers]              | | features. [Needs markers]    |                                 |
| +------------------------------+ +------------------------------+                                 |
|   Not yet available: Auto Turntable (Bluetooth turntable)                                         |
|                                                                                                   |
| (2) Tracking   How frames are joined                                                              |
| +----------------------+ +----------------------+ +----------------------+ +--------------------+ |
| | (*) Feature          | | ( ) Marker           | | ( ) Global Marker    | | ( ) Color          | |
| | By object shape.     | | By marker stickers.  | | Reusable marker map. | | By colour/pattern. | |
| +----------------------+ +----------------------+ +----------------------+ +--------------------+ |
|                                                                                                   |
| (3) Surface    Exposure & depth preset                                                            |
| [ (*) Everyday object ]  [ ( ) Dark / black ]  [ ( ) Face ]                                       |
|   Scanning shiny metal or outdoors? Pick Cross Lines or Single Line in step 1.                    |
|                                                                                                   |
| +-----------------------------------------------------------------------------------------------+ |
| | > More settings     0.5 mm · Handheld · Colour on · 2.0 M pts                                 | |
| +-----------------------------------------------------------------------------------------------+ |
|                                                                                                   |
+---------------------------------------------------------------------------------------------------+
| SETUP  Full-field HD · Feature tracking · Everyday object · 0.5 mm · handheld · colour            |
|                                                                        [ Close ]  [Start Capture] |
+---------------------------------------------------------------------------------------------------+
```

When the user clicks `> More settings`, the drawer expands in place:

```text
| +-----------------------------------------------------------------------------------------------+ |
| | v More settings     0.5 mm · Handheld · Colour on · 2.0 M pts                                 | |
| |                                                                                               | |
| |  Detail (point pitch)          Motion                                   Colour                | |
| |  [ 0.3 mm |*0.5 mm*| 1.0 mm ]  [*Handheld*| Turntable, cont. | Step ]   [x] Record colour     | |
| |  Balanced (default).           You move the scanner around the object.  Captures surface      | |
| |                                                                         texture.              | |
| |  Density   [========o-------------------] 2.0 M pts                                           | |
| +-----------------------------------------------------------------------------------------------+ |
```

### State B: Laser mode — Cross Lines + Marker + Shiny / metal (Wi-Fi)

Notice how **only the 3 valid trackers** appear in Step 2 (no Feature tile cluttering the row),
and **Shiny / metal** is immediately selectable in Step 3 without yellow warnings or fix links:

```text
+---------------------------------------------------------------------------------------------------+
| Scan Setup   [Revopoint POP 4 · Wi-Fi (192.168.x.x)]                                          [X] |
+---------------------------------------------------------------------------------------------------+
| [i] Adjusted  Tracking changed to Marker: Cross Lines does not go with Feature tracking.          |
|               Depth window set to 200-350 mm for Cross Lines.                                     |
|                                                                                                   |
| (1) Scan mode                                                                 [i] Mode details >  |
| +------------------------------+ +------------------------------+ +-----------------------------+ |
| | [ ] Full-field HD  250-500mm | | [ ] VCSEL Rapid    200-600mm | | [ ] Hybrid HD    250-500mm  | |
| | Best all-round detail for    | | Longer range; dark or        | | Full-field detail with      | |
| | everyday objects.            | | outdoor scenes.              | | dot-projector robustness.   | |
| +------------------------------+ +------------------------------+ +-----------------------------+ |
| +------------------------------+ +------------------------------+                                 |
| | [*] Cross Lines    200-350mm | | [ ] Single Line    200-350mm |                                 |
| | Shiny metal & dark parts.    | | Deep holes, grooves & small  |                                 |
| | [Needs markers]              | | features. [Needs markers]    |                                 |
| +------------------------------+ +------------------------------+                                 |
|   Not yet available: Auto Turntable (Bluetooth turntable)                                         |
|                                                                                                   |
| (2) Tracking   Available for Cross Lines                                                          |
| +----------------------------+ +----------------------------+ +---------------------------------+ |
| | (*) Marker                 | | ( ) Global Marker          | | ( ) Color                       | |
| | Marker stickers on/around  | | Reusable marker map for    | | Patterned surface (lines + dots | |
| | the object.                | | large parts / multi-pass.  | | stream).                        | |
| +----------------------------+ +----------------------------+ +---------------------------------+ |
|                                                                                                   |
| (3) Surface    Exposure & depth preset                                                            |
| [ ( ) Everyday object ]  [ ( ) Dark / black ]  [ (*) Shiny / metal ]  [ ( ) Outdoor ]             |
|                                                                                                   |
| +-----------------------------------------------------------------------------------------------+ |
| | > More settings     0.5 mm · Handheld · Colour on · 2.0 M pts                                 | |
| +-----------------------------------------------------------------------------------------------+ |
|                                                                                                   |
+---------------------------------------------------------------------------------------------------+
| SETUP  Cross Lines · Marker tracking · Shiny / metal · 0.5 mm · handheld · colour                 |
|                                                                        [ Close ]  [Start Capture] |
+---------------------------------------------------------------------------------------------------+
```

*(Note: If the user switches from Cross Lines to **Full-field HD** while **Marker** tracking is
selected, Step 3 shows `[ (*) Everyday object ]` with a muted note `"Marker tracking uses Everyday
object."` — no 4 greyed-out tiles.)*

### State C: Global Marker (Cross Lines + Global Marker, Wi-Fi)

Selecting `Global Marker` in Step 2 reveals the existing two-step Marker Map panel directly beneath
Step 2. Everything else stays compact so the full modal still fits cleanly at 1440×900:

```text
| (2) Tracking   Available for Cross Lines                                                          |
| +----------------------------+ +----------------------------+ +---------------------------------+ |
| | ( ) Marker                 | | (*) Global Marker          | | ( ) Color                       | |
| | Marker stickers on/around  | | Reusable marker map for    | | Patterned surface (lines + dots | |
| | the object.                | | large parts / multi-pass.  | | stream).                        | |
| +----------------------------+ +----------------------------+ +---------------------------------+ |
|   +--------------------------------------------+ +----------------------------------------------+ |
|   | Step 1 · Capture or Import Marker Map      | | Step 2 · Track against                       | |
|   | New map: [ Marker map 1                  ] | | ( ) Desk (24 markers · 0.14 mm RMS)          | |
|   | [Capture Marker Map] [Import Revo Markers…]| | (*) None · build one while capturing         | |
|   |                      [Delete Marker Map…]  | |     One-step: map grows while you scan.      | |
|   +--------------------------------------------+ +----------------------------------------------+ |
|                                                                                                   |
| (3) Surface    Exposure & depth preset                                                            |
| [ (*) Everyday object ]  [ ( ) Dark / black ]  [ ( ) Shiny / metal ]  [ ( ) Outdoor ]             |
...
+---------------------------------------------------------------------------------------------------+
| SETUP  Cross Lines · Global Marker tracking · Everyday object · 0.5 mm · handheld · colour        |
|        No map chosen: builds one while capturing                       [ Close ]  [Start Capture] |
+---------------------------------------------------------------------------------------------------+
```

### State D: Scanner connected over USB (with HID — normal USB connection)

Over USB with HID (`pop4_modes_usb_for(true)`), `Full-field HD`, `Hybrid HD`, `Cross Lines`, and
`Single Line` are available; `VCSEL Rapid` is unavailable on USB. Instead of a greyed giant tile,
`VCSEL Rapid` moves to a single muted `Unavailable over USB` strip directly below the 4 active
tiles:

```text
+---------------------------------------------------------------------------------------------------+
| Scan Setup   [Revopoint POP 4 · USB]                                                          [X] |
+---------------------------------------------------------------------------------------------------+
|                                                                                                   |
| (1) Scan mode                                                                 [i] Mode details >  |
| +--------------------------------------------+ +------------------------------------------------+ |
| | [*] Full-field HD                250-500mm | | [ ] Hybrid HD                        250-500mm | |
| | Best all-round detail for everyday         | | Full-field detail with dot-projector           | |
| | objects.                                   | | robustness.                                    | |
| +--------------------------------------------+ +------------------------------------------------+ |
| +--------------------------------------------+ +------------------------------------------------+ |
| | [ ] Cross Lines                  200-350mm | | [ ] Single Line                      200-350mm | |
| | Shiny metal & dark parts. [Needs markers]  | | Deep holes, grooves & small features.          | |
| |                                            | | [Needs markers]                                | |
| +--------------------------------------------+ +------------------------------------------------+ |
|   Unavailable over USB: VCSEL Rapid — not over USB yet (~1 frame/s; connect over Wi-Fi)           |
|   Not yet available: Auto Turntable (Bluetooth turntable)                                         |
|                                                                                                   |
| (2) Tracking   How frames are joined                                                              |
| +----------------------+ +----------------------+ +----------------------+ +--------------------+ |
| | (*) Feature          | | ( ) Marker           | | ( ) Global Marker    | | ( ) Color          | |
| | By object shape.     | | By marker stickers.  | | Reusable marker map. | | By colour/pattern. | |
| +----------------------+ +----------------------+ +----------------------+ +--------------------+ |
|                                                                                                   |
| (3) Surface    Exposure & depth preset                                                            |
| [ (*) Everyday object ]  [ ( ) Dark / black ]  [ ( ) Face ]                                       |
|   Scanning shiny metal or outdoors? Pick Cross Lines or Single Line in step 1.                    |
|                                                                                                   |
| +-----------------------------------------------------------------------------------------------+ |
| | > More settings     0.5 mm · Handheld · Colour on · 2.0 M pts                                 | |
| +-----------------------------------------------------------------------------------------------+ |
|                                                                                                   |
+---------------------------------------------------------------------------------------------------+
| SETUP  Full-field HD · Feature tracking · Everyday object · 0.5 mm · handheld · colour            |
|                                                                        [ Close ]  [Start Capture] |
+---------------------------------------------------------------------------------------------------+
```

*(If a USB mode does not send colour — `color_off_reason` is `Some(...)` — the collapsed bar reads
`> More settings   0.5 mm · Handheld · Colour off (no colour on this link) · 2.0 M pts` in amber,
and expanding it shows the disabled `Record colour` checkbox with the driver's exact reason.)*

### State E: Mode unavailable on the link (USB without HID — laser modes + VCSEL blocked)

When connected over USB without the HID interface (`pop4_modes_usb_for(false)`), only
`Full-field HD` and `Hybrid HD` are available; `VCSEL Rapid`, `Cross Lines`, and `Single Line` are
unavailable on this link. The active grid stays clean (2 tiles), and all link-blocked modes are
grouped in one compact muted box below Step 1 with the exact reason — no 3 dead tiles with broken
fix links:

```text
+---------------------------------------------------------------------------------------------------+
| Scan Setup   [Revopoint POP 4 · USB]                                                          [X] |
+---------------------------------------------------------------------------------------------------+
|                                                                                                   |
| (1) Scan mode                                                                 [i] Mode details >  |
| +--------------------------------------------+ +------------------------------------------------+ |
| | [*] Full-field HD                250-500mm | | [ ] Hybrid HD                        250-500mm | |
| | Best all-round detail for everyday         | | Full-field detail with dot-projector           | |
| | objects.                                   | | robustness.                                    | |
| +--------------------------------------------+ +------------------------------------------------+ |
| +-----------------------------------------------------------------------------------------------+ |
| | Unavailable on this USB link (connect over Wi-Fi):                                            | |
| |  · VCSEL Rapid — not over USB yet (~1 frame/s)                                                | |
| |  · Cross Lines, Single Line — scanner HID command interface could not be opened               | |
| +-----------------------------------------------------------------------------------------------+ |
|   Not yet available: Auto Turntable (Bluetooth turntable)                                         |
|                                                                                                   |
| (2) Tracking   How frames are joined                                                              |
| +----------------------+ +----------------------+ +----------------------+ +--------------------+ |
| | (*) Feature          | | ( ) Marker           | | ( ) Global Marker    | | ( ) Color          | |
| | By object shape.     | | By marker stickers.  | | Reusable marker map. | | By colour/pattern. | |
| +----------------------+ +----------------------+ +----------------------+ +--------------------+ |
|                                                                                                   |
| (3) Surface    Exposure & depth preset                                                            |
| [ (*) Everyday object ]  [ ( ) Dark / black ]  [ ( ) Face ]                                       |
|                                                                                                   |
| +-----------------------------------------------------------------------------------------------+ |
| | > More settings     0.5 mm · Handheld · Colour on · 2.0 M pts                                 | |
| +-----------------------------------------------------------------------------------------------+ |
|                                                                                                   |
+---------------------------------------------------------------------------------------------------+
| SETUP  Full-field HD · Feature tracking · Everyday object · 0.5 mm · handheld · colour            |
|                                                                        [ Close ]  [Start Capture] |
+---------------------------------------------------------------------------------------------------+
```

### Other states (unchanged semantics, same compact layout)
- **No scanner connected**: Warning notice at top (`No scanner · Connect a scanner to see what it
  offers. [Go to Connect]`), all generic modes/trackers/surfaces shown unjudged, `Start Capture`
  disabled with `"Connect a scanner first"`.
- **Capturing (locked)**: Warning notice at top (`Capturing · The setup is locked while a capture
  runs. Stop the capture to change it.`), all controls non-interactive, `Start Capture` disabled.

---

## 5. What Moves Where, and What Is Removed

Every capability the driver supports remains reachable; nothing becomes impossible to set.

| Current element | Disposition | Where it lives in the redesign |
| --- | --- | --- |
| `RECOMMENDED START` top banner | **Removed** | Gone. Default selection on first open is already the driver's recommended setup. |
| Tracking `Avoid when` / `Status` box | **Moved** | Hover tooltip on each Tracking card (plain wording, no `Source:` file path). |
| `About this mode — <title>` panel | **Moved & collapsed** | Hover tooltip on each Scan mode tile + compact `ⓘ Mode details ▸` disclosure in Step 1 header (closed by default). |
| `Handheld untested` / `Simulator only` / `Unverified` badges on every tile | **Moved** | Hover tooltip and `ⓘ Mode details ▸` panel (no amber badge clutter across the main grid). |
| `Source: docs/...` lines in tooltips | **Removed from UI** | Keep `ModeText::source` in the driver struct for conformance tests (`mode_texts.rs`), but stop appending `Source: ...` to `tip_of()` in `ui_setup.rs`. |
| Step order (`1 Tracking → 2 Scan mode → 3 What you scan`) | **Reordered** | `1 Scan mode → 2 Tracking → 3 Surface`. |
| Greyed-out incompatible Tracking & Surface tiles (with `→ Switch…`) | **Simplified** | Steps 2 and 3 show only options valid for the selected Scan mode; a 1-line hint under Surface points to laser modes for `Shiny / metal` / `Outdoor`. |
| Greyed-out link-blocked modes (`VCSEL Rapid` over USB, lasers without HID) | **Compacted** | Single muted `Unavailable over USB` strip directly below Step 1 tiles (full reason preserved). |
| Unbuilt `Auto Turntable` tile | **Compacted** | Single dim line `Not yet available: Auto Turntable (Bluetooth turntable)` below Step 1. |
| `4 Detail and Motion` (Detail, Motion, Record colour) | **Folded** | Inside collapsible `More settings` bar (collapsed by default with live summary line). |
| `5 Extras → Density` slider | **Moved** | Inside collapsible `More settings` bar (also remains in Scan card). |
| `5 Extras → Camera`, `AI Mask`, `Recording raw` read-only rows | **Removed from Scan Setup** | Camera stays in Camera View (and Scan card summary), AI Mask in Scan card, Recording raw in Save Project. Live AI mask-off warning stays visible next to `Record colour` and in the `More settings` summary when triggered. |
| Global Marker Step 1 / Step 2 panel | **Kept** | Inline under Step 2 when `Global Marker` is selected (all actions preserved: Capture, Import, Delete, map list, `None · build one while capturing`). |
| Sticky footer (`SETUP` summary, `Close`, `Start Capture`) | **Kept** | Unchanged structure and button placement (`kit::action_row`). |
| Scan card header `"Scan Settings"` | **Minor wording fix** | Rename card title to `"Scan"` (or `"Capture"`) so it matches `docs/architecture/ui-wording.md` §3 (`Not: "Scan Settings"`). |

---

## 6. Wording Alignment (`docs/architecture/ui-wording.md`)

- **Section titles**: Use short, plain nouns in sentence case (matching `ui-wording.md` §2):
  `Scan mode`, `Tracking`, `Surface`, `More settings`.
- **Commands**: Keep Title Case and existing names (`Start Capture`, `Close`, `Capture Marker Map`,
  `Import Revo Markers…`, `Delete Marker Map…`, `Go to Connect`, `Reset`).
- **Remove internal dev jargon from visible UI**:
  - Do not render `ModeText::source` (`Source: docs/architecture/scan-modes.md §3`) in user
    tooltips.
  - Shorten `ModeText::status` wording where it leaks internal history (`"built 2026-12-09"`,
    `"scanner version 5.3.94"`, `"fixed, live check open"`) into plain user-facing caveats inside
    tooltips / `Mode details` (e.g., `"Tested on static scenes and turntables; handheld motion not
    yet tested."`).
- **Update `docs/architecture/ui-wording.md` §3** when implementing:
  - Update the **Scan Setup** entry to reflect the new order (`1 Scan mode, 2 Tracking, 3 Surface,
    More settings`).
  - Replace **What you scan** / **Detail and Motion** entries with **Surface** and **More
    settings** (keeping the driver preset names `Everyday object`, `Dark / black`, `Shiny / metal`,
    `Face`, `Outdoor`).

---

## 7. Interaction Between Scan Setup, Scanner Buttons, and `kit::marked`

The scanner's physical buttons (`Play`, `+`, `−`, `M` — `apps/scancraft/src/scanner_buttons.rs`)
and the Camera View's marked row (`kit::marked` in `apps/scancraft/src/ui_panels.rs::camera_controls`)
interact with Scan Setup in four concrete ways:

1. **Changing Scan mode or Tracking in Scan Setup updates `kit::marked` immediately**:
   - `app.step_target()` checks whether the user's last `M`-button choice (`app.step_choice`) still
     matches `app.settings_mode()` (`(light, tracking)`). When Scan Setup changes either field,
     `step_target()` resets to `default_step_target()`:
     - **Full-field HD (Wi-Fi or USB), VCSEL Rapid (Wi-Fi), Hybrid HD (Wi-Fi)**: `kit::marked`
       highlights **Exposure** in Camera View (`M` cycles `Exposure → Gain`).
     - **Cross Lines / Single Line (Wi-Fi or USB)**: camera exposure/gain are `CameraControl::Preset`,
       so `kit::marked` moves to **Laser** (laser exposure `0xb08`), the setting that captures the
       points (`M` reports `"the only setting in this mode"`).
     - **Hybrid HD over USB**: exposure and gain are `CameraControl::Preset` and there is no laser
       setting, so `step_targets()` is empty and **no row is marked** (`+` / `−` / `M` show a toast
       explaining why).
   - Because Scan Setup applies choices on click, the Camera View behind the modal updates its rows
     and `kit::marked` bar right away; when the user closes Scan Setup (or clicks `Start Capture`),
     the highlight is already on the right slider.
2. **Camera sliders and `kit::marked` stay exclusively in Camera View**:
   - Removing the read-only `Camera` rows from Scan Setup's old `Extras` section avoids having two
     places talking about exposure/laser while only Camera View shows the live IR/depth image and
     the `kit::marked` accent bar.
   - If the user previously adjusted Exposure/Gain (via Camera View slider or scanner `+`/`−`,
     setting `camera_override = true`) and then changes Scan mode or Surface in Scan Setup, the
     existing `Adjusted · Exposure kept [Reset]` notice banner at the top of Scan Setup continues
     to protect their manual value and offer one-click `Reset`.
3. **While Scan Setup is open**:
   - `Play` on the scanner is refused (`scanner_buttons.rs::play_refusal`: `"Scan Setup is open;
     start from there"`), matching `Space` being blocked behind the modal (`main.rs:424`).
   - `+` / `−` / `M` during a live preview still update `scan_config` / `step_choice` and emit
     toasts; this behavior is unchanged by the layout redesign.
4. **Link timing differences (Wi-Fi vs USB)**:
   - Over Wi-Fi, Full-field HD exposure/gain and plain laser exposure apply live during capture;
     over USB, they apply at the next start (`CameraControl::NextStart`). Camera View already shows
     this note directly under the marked slider — Scan Setup does not need to repeat it.

---

## 8. Implementation Risks & Test / `--auto` Impact

Before writing product code in the follow-up implementation step, check these pinned surfaces:

### 8.1 Unit tests that pin current structure or wording
- **`apps/scancraft/src/scan_modes.rs`**:
  - `pop4_hides_unsupported_and_explains_the_rest` (L383): asserts `Auto Turntable` is in `o.lights`
    with `"Not available yet..."`. Still passes if `options()` keeps returning all non-unsupported
    options and `ui_setup.rs` partitions `enabled` vs `unavailable` for display.
  - `invalid_combinations_get_a_hint` (L406) & `shiny_is_offered_with_the_laser_lines_only` (L469)
    & `every_greyed_tile_says_why_and_its_fix_makes_it_pickable` (L483): pin the old "Tracking
    first" `options()` behavior where `o.lights` is filtered by `c.tracking` and greyed tiles carry
    `fix` strings (`"Switch scan mode to Cross Lines and tracking to Marker"`). If `options()` is
    updated to "Scan mode first", these tests must be updated to match the new hierarchy (Scan mode
    judged by availability only; Tracking judged by Scan mode; Surface judged by Scan mode +
    Tracking).
- **`apps/scancraft/src/ui_setup.rs`**:
  - `tiles_never_clip_or_overlap_at_the_smallest_and_largest_dialog` (L1186),
    `a_tile_grid_is_drawn_in_the_room_it_has` (L1231),
    `the_tile_texts_use_the_users_words` (L1252): call `tracking_tiles`, `light_tiles`,
    `object_tiles`, `layout_tile`, `tile_grid`. Keep these headless layout + banned-word tests and
    extend them to cover the compact Surface chip row and the `Unavailable` strip.
- **`crates/scancraft-driver-revopoint/src/mode_texts.rs`**:
  - `every_option_the_pop4_offers_has_a_text` (L312) asserts `info.recommended.is_some()`. Keep
    `ModeInfo::recommended` in the driver (it still supplies the default initial choice on connect,
    R23) — simply stop rendering the `RECOMMENDED START` banner in `ui_setup.rs`.
  - `no_laser_text_prints_a_frame_rate_and_untested_modes_say_so` (L380) pins badge text on
    `ModeText::badge`. If badges move from the tile face to tooltip / `Mode details`, keep
    `ModeText::badge` populated so driver tests stay green and only change how `ui_setup.rs` renders
    it.
- **`apps/scancraft/src/app.rs`**:
  - Scan Setup tests (L17733–18041) test `choose_mode`, `continue_refusal`, `global_marker_plan`,
    `record_colour`, `start_scan_from_ui`, `camera_override` notice. None of these pin the modal's
    visual layout, so they should pass untouched.

### 8.2 `--auto` script steps (`apps/scancraft/src/dev.rs`)
- `scansetup`, `closesetup`, `setupscroll:<px>`, `setupdetail:<0.3|0.5|1.0>`,
  `setupmotion:<handheld|turntable|step>`, `setupcolour:<on|off>`, `setupreset`, `setupstart`,
  `strip:<continue|same|other>`: **no breakage** — all drive `ScanCraftApp` methods directly.
- **`setuptile:<tracking|light|object>:<name>` and `setupfix:<row>:<name>`** (`dev.rs` L577–582,
  L791–818):
  - `setuptile:light:CrossLines` will now **succeed directly** even when `Feature` tracking is
    active (previously it was refused as greyed out and required `setupfix:light:CrossLines`).
  - `setupfix` will become a no-op / fallback alias to `choose_mode` if greyed incompatible tiles
    are removed from Steps 2 and 3. Keep `setupfix` working in `dev.rs` (accepting any available
    option via `choose_mode`) so existing screenshot scripts do not break.
  - Add an optional `setupmore:<open|closed>` (or `setupdetails:<open|closed>`) step for
    screenshotting the expanded `More settings` drawer.

### 8.3 Superseded requirements in `docs/design/scan-setup/requirements.md`
Implementing this proposal intentionally revises four earlier design decisions from
`docs/design/scan-setup/requirements.md` (2026-12-10):
- **R1** (Tracking first → **Scan mode first**).
- **R3** (Greyed incompatible tiles in rows 2–3 with `→ Switch…` → **show only valid choices** in
  Steps 2–3; keep link-unavailable modes in a compact strip).
- **R7** (Top `RECOMMENDED START` banner → **removed** per product owner; driver recommendation
  still sets the initial default per R23).
- **R8a** (Always-open `About this mode` card → **tooltip + collapsed `Mode details` disclosure**).
