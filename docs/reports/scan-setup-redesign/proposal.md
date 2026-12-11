# Scan Setup Redesign Proposal

Status: **revised after UX review and implemented** (2026-12-11). Written in response to the
product owner's feedback on the Scan Setup modal (`apps/scancraft/src/ui_setup.rs`,
`apps/scancraft/src/scan_modes.rs`, `apps/scancraft/src/ui_panels.rs`), then revised to address
the UX review findings (H1–H4, M1–M7, L1–L4).

> **Product owner's complaint:**
> "It's way too busy now, too much information on one screen, so a new user just wouldn't know
> where to even look. It needs a clearer structure so you see which sections you actually need to
> interact with. We can also get rid of the top part where it tells you to just start with
> Full-field HD."

---

## 1. Current Screen: Screenshots & Complete Element Inventory

Before-screenshots of the original UI were captured with the real binary using the built-in POP 4
simulator (`scancraft --mock --mock-modes pop4 --auto ...`, 1440×900, compressed with `pngquant`):

| Screenshot | What it shows |
| --- | --- |
| [`current-01-top-fullfield.png`](current-01-top-fullfield.png) | Top half of the Scan Setup modal (Full-field HD + Feature). Sections 3, 4, and 5 are completely below the fold even at 1440×900. |
| [`current-02-bottom-fullfield.png`](current-02-bottom-fullfield.png) | Lower half after scrolling (`setupscroll:900`): lower Scan mode tiles, `About this mode`, `3 What you scan` (with tooltip showing internal doc paths), `4 Detail and Motion`, `5 Extras`. |
| [`current-03-laser-marker.png`](current-03-laser-marker.png) | Cross Lines + Marker + Shiny / metal after clicking a tile fix (`Adjusted` banner + `RECOMMENDED START` banner both stacked at the top). |
| [`current-04-global-marker.png`](current-04-global-marker.png) | Global Marker selected: inline Step 1 / Step 2 Marker Map panel pushes Section 2 even further down. |
| [`current-05-scan-card-camera.png`](current-05-scan-card-camera.png) | Scan stage with Scan Setup closed: Scan card (`Scan Settings` / `Scan Setup` summary + `CAMERA` + `AI MASK` + `DENSITY` + `Start Capture`) alongside Camera View with `kit::marked` highlight on `Exposure`. |

After-screenshots of the implemented redesign (`scancraft --mock --mock-modes pop4 --auto ...`,
compressed with `pngquant`):

| Screenshot | What it shows |
| --- | --- |
| [`after-01-fullfield-1440x900.png`](after-01-fullfield-1440x900.png) | Default opening state at 1440×900: Scan mode 3+2 grid, labelled mode details bar, fixed-slot Tracking cards, What you scan chips with derived hint, inline Motion, folded More settings bar, and sticky footer with `Reset to Defaults` — all on one screen with no scroll. |
| [`after-02-fullfield-1100x680.png`](after-02-fullfield-1100x680.png) | Minimum window size (1100×680): balanced 3+2 Scan mode grid, Tracking, What you scan, and sticky footer (`Motion` and `More settings` scroll smoothly below). |
| [`after-03-laser-marker.png`](after-03-laser-marker.png) | Cross Lines picked directly from default: Tracking auto-reconciles to Marker (`Adjusted` tag on Tracking + footer-attached `Adjusted` bar with zero tile shift), quiet handheld-untested caption, `Feature` dimmed in its fixed slot, and Camera View's `kit::marked` accent bar moved to `Laser power`. |
| [`after-04-more-open.png`](after-04-more-open.png) | `More settings` drawer expanded (Detail point pitch, Record colour, Density). |
| [`after-05-global-marker.png`](after-05-global-marker.png) | Global Marker selected with inline Step 1 / Step 2 Marker Map panel and `"No map chosen: builds one while capturing"` in the sticky footer. |

### 1.1 Original Scan Setup modal (`apps/scancraft/src/ui_setup.rs::scan_setup_modal`), in top-to-bottom order

| # | Element | Code location | What it is for | How often a user needs it |
| --- | --- | --- | --- | --- |
| 1 | **Header bar**: title `"Scan Setup"`, device + link chip (`Model · Transport` or `No scanner connected`), subtitle hint, close `×` button | `setup_header` (L721–748) | Identifies the modal, shows which scanner/link is active, closes the modal. | Every scan (chip + close); subtitle is **never: info only**. |
| 2 | **Conditional notice banners**: `No scanner` (+ `Go to Connect`), `Capturing` (locked), `Adjusted` (what moved + optional `Reset` button) | `setup_body` (L778–797) | Alerts when disconnected, capturing, or when a pick auto-reconciled another field / kept user exposure. | Sometimes (only appears when triggered). |
| 3 | **`RECOMMENDED START` banner**: blue-accented card showing `"Feature · Full-field HD · Everyday object"`, 1-line `why`, and `"Selected"` / `"Use Recommended"` button | `setup_body` (L800–824) | Shortcut to reset to the driver's default combination. | **Rarely / never** (already the default; explicitly requested to be removed). |
| 4 | **Section `1 Tracking`** heading + hint + 4 large tiles (`Feature`, `Marker`, `Global Marker`, `Color`) | `setup_body` (L826–835), `tracking_tiles` (L296–316) | Picks the tracking algorithm. Each tile renders icon, title, badge (`Start here`, `Simulator only`, `Handheld untested`), 2–3 lines of `use_for`, 2–3 lines of `Needs: ...`, plus tooltip (`Avoid when`, `Status`, `Source`). | **Every scan** (or when switching between shaped parts vs markers). |
| 5 | **Tracking info box** (`Avoid when` + `Status`) | `setup_body` (L836–843) | Full-width bordered panel below Tracking repeating caution & dev test status (`"scanner version 5.3.94"`, `"built 2026-12-09"`). | **Never: info only**. |
| 6 | **Global Marker two-step panel** (only when `Tracking == GlobalMarker`): Step 1 (name field, `Capture Marker Map`, `Import Revo Markers…`, `Delete Marker Map…`) + Step 2 (saved map radios + `None · build one while capturing`) | `global_marker_panel` (L497–569) | Manages reusable marker maps and chooses one-step vs two-step Global Marker capture. | **Sometimes** (every time Global Marker is used). |
| 7 | **Section `2 Scan mode`** heading + hint + 6 large tiles (`Full-field HD`, `VCSEL Rapid`, `Hybrid HD`, `Cross Lines`, `Single Line`, `Auto Turntable`) | `setup_body` (L849–862), `light_tiles` (L318–338) | Picks the scanner's light source / depth pipeline. Each tile renders icon, title, working distance, badge (`Handheld untested`), `use_for`, `Needs: ...`, and when invalid/unavailable: yellow reason + blue `→ Switch …` fix link. | **Every scan** (primary mode choice). |
| 8 | **`About this mode — <title>` panel**: 2-column bordered card with `Use for`, `Needs`, `Avoid when`, `Status`, `Speed`, `Detail`, `Distance` | `about_mode` (L461–493) | Detailed reference card for the selected scan mode; repeats `Use for` and `Needs` verbatim from the tile directly above it. | **Never: info only**. |
| 9 | **Section `3 What you scan`** heading + hint + 5 tiles (`Everyday object`, `Dark / black`, `Shiny / metal`, `Face`, `Outdoor`) | `setup_body` (L868–877), `object_tiles` (L340–359) | Picks the object preset (exposure, gain, depth window, threshold). Greyed tiles show yellow reason + blue `→ Switch …` fix link; `Face` and `Outdoor` carry amber `Unverified` badges. | **Sometimes** (Everyday default covers most scans; Dark/Shiny when material demands it). |
| 10 | **Section `4 Detail and Motion`** heading + hint + 3 side-by-side cards: **Detail (point pitch)**, **Motion**, **Record colour** | `detail_and_motion` (L572–638) | Sets fusion point spacing, turntable filtering/basis, and RGB texture capture. | **Sometimes** (Motion is a real decision for turntable users; Detail & Colour are set less often). |
| 11 | **Section `5 Extras`** heading + collapsed fold `Camera, AI Mask, Density`: read-only `Camera`, `AI Mask`, `Recording raw` + interactive **Density** slider | `extras` (L641–660) | Shows read-only status of settings owned by other panels, plus the point-budget slider. | **Rarely** (Density slider); Camera / AI Mask / Recording raw are **never: info only** here. |
| 12 | **Sticky footer**: `SETUP <one-line summary>` + optional status/Global Marker plan on the left; `Close` and `Start Capture` on the right | `setup_footer` (L896–928) | Confirms the full active configuration and starts capture (or closes and keeps changes). | **Every scan**. |

### 1.2 Related elements in the Scan card (`ui_panels.rs::scan_body`, `ui_setup.rs`)

| Element | Code location | What it is for | Frequency / overlap |
| --- | --- | --- | --- |
| **Pass strip** (after Stop) | `ui_setup.rs::pass_strip` | Post-capture next step (`Continue This Pass`, `New Pass, Same Settings`, `New Pass, Other Settings…`). | Every multi-pass session (unchanged; expert repeat-scan fast path). |
| **Next pass: where is the object?** | `ui_setup.rs::next_pass_row` | Placement for subsequent passes (`Object moved` / `Same position`). | Every pass after Pass 1 (unchanged). |
| **Scan Setup summary block** + `Scan Setup…` / `Change Setup…` | `ui_setup.rs::summary_block` | Shows current setup summary + depth window + raw recording + Global Marker / AI mask notes; opens Scan Setup modal. | Every scan (unchanged). |
| **Camera** section | `ui_panels.rs::scan_body` | Read-only Exposure, Laser, Depth + `Show Camera View` button. | Duplicates Camera View when Camera View is open → collapse by default when Camera View is visible, and add 1 muted line `"Scanner + / − change: <target>"` (M6, L4). |
| **AI Mask (Experimental)** & **Density** sections | `ui_panels.rs::scan_body` | Live AI mask controls & point-budget slider (`app.settings.point_budget`, same underlying field as `More settings → Density`). | Rarely / sometimes. |
| **Start Capture** / **Stop Capture** pinned button | `ui_panels.rs::capture_button` | Starts/stops capture (`Space`). | Every scan (unchanged). |

---

## 2. Diagnosis: Why the Current Screen Feels Overwhelming

1. **Above-the-fold overload**: At 1440×900 (`current-01-top-fullfield.png`), Sections 3, 4, and 5
   are completely below the fold behind ~350 words of prose, 10 giant tiles, and 2 full-width
   info cards.
2. **The `RECOMMENDED START` banner competes with real controls**: Blue accent border identical to
   a selected tile, sitting at the top even when the recommended setup is already selected.
3. **Heavy duplication of passive prose**: `About this mode` repeats `Use for` and `Needs` verbatim
   from the tile above it; the Tracking `Avoid when / Status` box splits Step 1 from Step 2;
   internal paths (`Source: docs/architecture/scan-modes.md §3`) leak into user tooltips.
4. **Invalid and unbuilt options occupy full-size tiles**: `Cross Lines`, `Single Line`, and
   unbuilt `Auto Turntable` consume half of Section 2 when Feature is active; `Shiny / metal` and
   `Outdoor` stretch all 5 object tiles to ~130 pt tall.
5. **Badge fatigue**: `Handheld untested` appears on 6 of 10 tiles, drowning out real cautions like
   `Simulator only` and `Unverified`.
6. **Interactive vs read-only sections are mixed**: Section 5 (`Extras`) gets a numbered step
   circle for 3 read-only status rows plus 1 slider.
7. **"Tracking first" fights the user's mental model**: Laser modes appear greyed out on first open
   because `Feature` is selected by default.

---

## 3. Proposed New Structure (Revised after UX Review)

### 3.1 Visual hierarchy & layout rules

1. **Remove the `RECOMMENDED START` banner** completely. Keep `ModeInfo::recommended` in the
   driver for initial defaults (R23), and surface two quiet cues instead (**H1**):
   - A small `Default` tag in the title row of the driver's default Scan mode tile and Tracking
     card (replaces `Start here`; costs no vertical space).
   - A subtle `Reset to Defaults` button in the footer (left side, disabled with tooltip `"Already
     the defaults"` when current; hidden if the driver has no `recommended`).
2. **Primary decision vs "adjust if needed" rows** (**H1, M2**):
   - **Scan mode** is the clearly primary decision at the top — a crisp heading and a balanced
     3-column tile grid (`cols.min(3)` so 5 modes lay out **3 + 2** at ~325 pt per tile instead of
     5 narrow tall columns, **M3**). Every *available* scan mode on the connected scanner and link
     is immediately clickable.
   - **Tracking** (`Feature`, `Marker`, `Global Marker`, `Color`) is a quieter secondary row
     directly below ("Adjust if needed — Feature fits most objects"). All offered trackers stay in
     **fixed slots** (no layout jump, **H2**). Valid trackers show 2 concise lines (what it does +
     short `Needs:`). Excluded trackers stay in place, dimmed, with a 1-line muted reason (`"Not
     with Cross Lines"`); clicking one reconciles via `choose_mode` and switches Scan mode.
   - **What you scan** (keeping the glossary term, not `Surface`, **M5**) is a quieter single row
     of **fixed-slot compact chips** (`Everyday object`, `Dark / black`, `Shiny / metal`, `Face`,
     `Outdoor`) — all 5 stay visible so the layout never jumps and the "I know my material" path
     (e.g. clicking `Shiny / metal` directly from default) takes **1 click** (**H2, H3**). Invalid
     chips are dimmed; clicking any grey chip reconciles directly (`choose_mode(Field::Object, …)`).
     A single compact muted line below the chips shows the derived exclusion reason(s) from
     `ModeSupport::is_valid_combination` (never hard-coded, **H4**).
   - **Motion** (`Handheld` | `Turntable, cont.` | `Turntable, step`) stays **inline** as one
     compact row right under `What you scan` (**M2**), because choosing Turntable vs Handheld
     changes tracking behaviour and table removal and should not be hidden in a drawer.
   - **More settings** (collapsible bar, closed by default) folds **Detail (point pitch)**,
     **Record colour**, and **Density** (`app.settings.point_budget`, same field as the Scan card,
     **L4**). Its closed header shows a **labelled live summary** (**M2**):
     `▸ More settings   Detail 0.5 mm · Colour on · Density 2.0 M pts`
     When Colour is forced off by the link or Live AI mask will be disabled because Colour is off,
     the summary flags it in amber (and shows the exact reason when expanded).
3. **Progressive disclosure for mode details & caveats** (**M1, M4**):
   - Keep `Caution` badges visible on the tile/chip **only** for `Simulator only` (Global Marker)
     and `Unverified` (Face, Outdoor) — at most 2–3 visible so they stay meaningful (**M1**).
   - Remove `Handheld untested` badges from the tiles; instead, when the *selected* scan mode or
     tracking mode carries `"Handheld untested"` and Motion is `Handheld`, show one quiet muted
     line under Scan mode: `"Handheld use is not tested with this mode."` (**M1**).
   - Replace the always-open `About this mode` card with a **labelled disclosure strip** directly
     under the Scan mode tiles (**M4**):
     `▸ Full-field HD · About 13 fps · High detail · Avoid: shiny metal and glass`
     Clicking it expands the full Speed/Detail dot meters, working distance note, and status.
   - Stop appending `Source: docs/...` to user tooltips (`tip_of()`).
4. **Compact strip for link-unavailable and unbuilt modes** (**L1, L2**):
   - Modes that are `NotImplemented` on the current link (e.g. `VCSEL Rapid` over USB, or
     `Cross Lines` / `Single Line` over USB without HID) or not built yet (`Auto Turntable`) do not
     occupy full tiles. They are grouped by reason into one compact muted strip below Scan mode,
     truncated to 1 line per group with the full driver reason on hover (**L1, L2**).
5. **Cascade visibility without layout jump** (**H3**):
   - When a click reconciles another field (e.g., picking `Cross Lines` moves Tracking to `Marker`,
     or picking `Shiny / metal` moves Scan mode to `Cross Lines` and Tracking to `Marker`), the
     `Adjusted` notice (with `Reset` button if user exposure was kept) renders in a dedicated
     banner **attached to the top of the sticky footer**, NOT above Step 1 — so tiles never shift
     down under the user's pointer.
   - Any section whose value was auto-moved on the last click gets a subtle `Adjusted` accent tag
     in its heading until the next click.
6. **Honest height expectations at 1100×680** (**M3**):
   - States A, D, and E fit cleanly at 1440×900 without scrolling, and fit tightly at 1100×680
     (verified by headless height measurement in `ui_setup::tests`). States with the inline Global
     Marker Step 1/2 panel (State C) or an expanded `More settings` / `Mode details` drawer scroll
     smoothly inside the modal's scroll area while keeping the sticky footer (and `Start Capture`)
     always visible.
   - Note: R14 ("Recent setups") is not built yet; this redesign keeps the expert repeat-scan fast
     path (`New Pass, Same Settings` on the Scan card) unchanged (**L4**).

---

## 4. Layout Sketches per State

### State A: Full-field HD + Feature (Wi-Fi — default opening state)

```text
+---------------------------------------------------------------------------------------------------+
| Scan Setup   [Revopoint POP 4 · Wi-Fi (192.168.x.x)]                                          [X] |
+---------------------------------------------------------------------------------------------------+
| Scan mode                                                                                         |
| +------------------------------+ +------------------------------+ +-----------------------------+ |
| | [*] Full-field HD   [Default]| | [ ] VCSEL Rapid    200-600mm | | [ ] Hybrid HD    250-500mm  | |
| | 250-500 mm · Everyday objects| | Longer range; dark or        | | Full-field detail with more | |
| | finest structured-light.     | | outdoor scenes.              | | robustness on hard parts.   | |
| +------------------------------+ +------------------------------+ +-----------------------------+ |
| +------------------------------+ +------------------------------+                                 |
| | [ ] Cross Lines    200-350mm | | [ ] Single Line    200-350mm |                                 |
| | Shiny metal & dark parts;    | | Deep holes, grooves & small  |                                 |
| | faster coverage.             | | features; slower, careful.   |                                 |
| +------------------------------+ +------------------------------+                                 |
| > Full-field HD · About 13 fps · High detail · Avoid: shiny metal and glass                       |
|   Unavailable: Auto Turntable (Bluetooth turntable not implemented yet)                           |
|                                                                                                   |
| Tracking   Adjust if needed — Feature fits most objects                                           |
| +--------------------+ +--------------------+ +-------------------------+ +---------------------+ |
| | (*) Feature [Def.] | | ( ) Marker         | | ( ) Global Marker [Sim] | | ( ) Color           | |
| | Shape of the part. | | Marker stickers.   | | Reusable marker map.    | | Pattern / colour.   | |
| | Needs: shape detail| | Needs: stickers    | | Needs: stickers + map   | | Needs: colour cam   | |
| +--------------------+ +--------------------+ +-------------------------+ +---------------------+ |
|                                                                                                   |
| What you scan   Everyday object fits most scans                                                   |
| [ (*) Everyday object ] [ ( ) Dark / black ] [ ( ) Shiny / metal (dim) ] [ ( ) Face [Unv] ]       |
| [ ( ) Outdoor (dim) [Unv] ]                                                                       |
|   Shiny / metal needs Cross Lines or Single Line · Outdoor needs VCSEL Rapid, Cross Lines or ...  |
|                                                                                                   |
| Motion   [ (*) Handheld | ( ) Turntable, cont. | ( ) Turntable, step ]  Move scanner around part. |
|                                                                                                   |
| > More settings   Detail 0.5 mm · Colour on · Density 2.0 M pts                                   |
+---------------------------------------------------------------------------------------------------+
| SETUP  Full-field HD · Feature tracking · Everyday object · 0.5 mm · handheld · colour            |
| [Reset to Defaults]                                                    [ Close ]  [Start Capture] |
+---------------------------------------------------------------------------------------------------+
```

### State B: Laser mode — Cross Lines + Marker (Wi-Fi)

Clicking **Cross Lines** from the default gives `Cross Lines · Marker · Everyday object` in **1
click** (Tracking auto-moves from Feature to Marker; `Adjusted` strip appears above the footer,
never shifting the tiles above). Clicking **Shiny / metal** directly from the default gives
`Cross Lines · Marker · Shiny / metal` in **1 click**!

```text
| Scan mode                                                                                         |
| [ Full-field HD ] [ VCSEL Rapid ] [ Hybrid HD ]                                                   |
| [ (*) Cross Lines 200-350mm ] [ Single Line 200-350mm ]                                           |
| > Cross Lines · Fast · Medium detail · Avoid: deep holes and narrow grooves                       |
|   Handheld use is not tested with this mode.                                                      |
|                                                                                                   |
| Tracking  [Adjusted]                                                                              |
| +--------------------+ +--------------------+ +-------------------------+ +---------------------+ |
| | ( ) Feature (dim)  | | (*) Marker         | | ( ) Global Marker [Sim] | | ( ) Color           | |
| | Not with Cross     | | Marker stickers.   | | Reusable marker map.    | | Pattern / colour.   | |
| | Lines (click->FF)  | | Needs: stickers    | | Needs: stickers + map   | | Needs: colour cam   | |
| +--------------------+ +--------------------+ +-------------------------+ +---------------------+ |
|                                                                                                   |
| What you scan                                                                                     |
| [ (*) Everyday object ] [ ( ) Dark / black ] [ ( ) Shiny / metal ] [ ( ) Face (dim) [Unv] ]       |
| [ ( ) Outdoor [Unv] ]                                                                             |
|   Face needs Full-field HD, VCSEL Rapid or Hybrid HD.                                             |
|                                                                                                   |
| Motion   [ (*) Handheld | ( ) Turntable, cont. | ( ) Turntable, step ]  Move scanner around part. |
| > More settings   Detail 0.5 mm · Colour on · Density 2.0 M pts                                   |
+---------------------------------------------------------------------------------------------------+
| Adjusted  Tracking changed to Marker: Cross Lines does not go with Feature tracking.              |
|           Depth window set to 200-350 mm for Cross Lines.                                         |
| SETUP  Cross Lines · Marker tracking · Everyday object · 0.5 mm · handheld · colour               |
| [Reset to Defaults]                                                    [ Close ]  [Start Capture] |
+---------------------------------------------------------------------------------------------------+
```

### State C: Global Marker (Cross Lines + Global Marker, Wi-Fi)

Selecting `Global Marker` in Tracking expands the existing Step 1 / Step 2 Marker Map panel
directly beneath Tracking (scrolls smoothly inside the body while keeping the sticky footer and
`"No map chosen: builds one while capturing"` status visible).

### State D: Scanner connected over USB (with HID)

4 available Scan mode tiles lay out cleanly in **2 + 2** (`Full-field HD`, `Hybrid HD`,
`Cross Lines`, `Single Line`). `VCSEL Rapid` and `Auto Turntable` sit in the compact muted
`Unavailable` strip below Scan mode:

```text
| Scan mode                                                                                         |
| +--------------------------------------------+ +------------------------------------------------+ |
| | [*] Full-field HD                [Default] | | [ ] Hybrid HD                        250-500mm | |
| +--------------------------------------------+ +------------------------------------------------+ |
| +--------------------------------------------+ +------------------------------------------------+ |
| | [ ] Cross Lines                  200-350mm | | [ ] Single Line                      200-350mm | |
| +--------------------------------------------+ +------------------------------------------------+ |
| > Full-field HD · About 13 fps · High detail · Avoid: shiny metal and glass                       |
|   Unavailable: VCSEL Rapid (not over USB yet, connect over Wi-Fi) · Auto Turntable (not built)    |
```

### State E: Mode unavailable on the link (USB without HID)

Only `Full-field HD` and `Hybrid HD` are in the active Scan mode row. Link-blocked modes are
grouped by reason in the muted `Unavailable` strip, truncated to one line per group with the full
`NO_HID_REASON` on hover (**L1**):

```text
| Scan mode                                                                                         |
| +--------------------------------------------+ +------------------------------------------------+ |
| | [*] Full-field HD                [Default] | | [ ] Hybrid HD                        250-500mm | |
| +--------------------------------------------+ +------------------------------------------------+ |
| > Full-field HD · About 13 fps · High detail · Avoid: shiny metal and glass                       |
|   Unavailable on this link:                                                                       |
|   · VCSEL Rapid — not over USB yet (~1 frame/s; connect over Wi-Fi)                               |
|   · Cross Lines, Single Line — scanner HID interface could not be opened (connect over Wi-Fi)     |
|   · Auto Turntable — Bluetooth turntable not implemented yet                                      |
```

---

## 5. What Moves Where, and What Is Removed

| Current element | Disposition | Where it lives in the redesign |
| --- | --- | --- |
| `RECOMMENDED START` top banner | **Removed** | Gone. Replaced by quiet `Default` tag on default tile/card + `Reset to Defaults` footer button (**H1**). |
| Tracking `Avoid when` / `Status` box | **Moved** | Hover tooltip on each Tracking card (no `Source:` path). |
| `About this mode — <title>` panel | **Collapsed** | Labelled 1-line disclosure directly under Scan mode (`▸ Full-field HD · About 13 fps · High detail · Avoid: …`, **M4**). |
| `Handheld untested` badges on 6 tiles | **Consolidated** | Shown once as a quiet caption under Scan mode when selected mode is untested handheld and Motion is Handheld (**M1**). |
| `Simulator only` / `Unverified` badges | **Kept** | Visible on the Global Marker card and Face / Outdoor chips (**M1**). |
| `Source: docs/...` lines in tooltips | **Removed from UI** | Kept in `ModeText::source` for driver conformance tests; omitted in `tip_of()`. |
| Step order (`Tracking → Scan mode → What you scan`) | **Reordered** | `Scan mode` (primary) → `Tracking` → `What you scan` → `Motion` → `More settings` (collapsed). |
| Incompatible Tracking & What you scan options | **Fixed slots, dimmed** | Stay visible in fixed positions (no layout jump), dimmed with 1-line derived reason; clicking reconciles immediately (**H2, H4**). |
| Link-unavailable & unbuilt modes | **Compacted** | Grouped in one muted `Unavailable` strip below Scan mode, 1 line per reason, full text on hover (**L1, L2**). |
| `4 Detail and Motion` | **Split** | `Motion` stays inline; `Detail` and `Record colour` fold into `More settings` with labelled summary (**M2**). |
| `5 Extras → Density` slider | **Moved** | Inside `More settings` (same underlying `point_budget` as Scan card's `Density`, **L4**). |
| `5 Extras → Camera`, `AI Mask`, `Recording raw` | **Removed from modal** | Live in Camera View / Scan card / Save Project. Live AI mask-off warning stays visible in `More settings` and footer. |
| `Adjusted` notice banner | **Repositioned** | Attached to top of sticky footer so tiles never jump under the cursor (**H3**). |
| Scan card `Camera` section | **Collapsed when Camera View open** | Collapses by default when `app.show_inset` is true; adds `"Scanner + / − change: <target>"` line (**M6, L4**). |

---

## 6. Interaction Between Scan Setup, Scanner Buttons, and `kit::marked`

1. **Mode changes update `kit::marked` immediately**: `app.step_target()` is keyed on
   `(light, tracking)` (`scanner_buttons.rs:293`). Changing Scan mode or Tracking in Scan Setup
   resets `M`'s override to `default_step_target()` (Exposure for Full-field/VCSEL/Hybrid on Wi-Fi;
   Laser exposure for Cross Lines / Single Line; none for Hybrid over USB where `CameraControl::Preset`).
   Changing `What you scan` (Object) does not reset `step_choice`.
2. **Visible cue for `+` / `−` target** (**M6**): Because the modal partly covers Camera View, the
   Scan card's Camera section (and the Scan Setup footer tooltip) shows one quiet line from
   `app.step_target()`: `"Scanner + / − change: Exposure"` / `"Scanner + / − change: Laser exposure"`
   / `"Scanner + / −: none in this mode"`. No mode-change toasts fire while Scan Setup is open.
3. **While Scan Setup is open**: `Play` on the scanner is refused (`"Scan Setup is open; start from
   there"`), matching `Space` being blocked behind the modal.
4. **User exposure protection**: If `camera_override` is active, the `Adjusted` notice above the
   footer keeps the `Reset` button so the user can return to the preset.

---

## 7. Review Points Not Taken

- **Partial M5 — Changing `TrackingMode::Color`'s label from `"Color"` to `"Colour"`**:
  `TrackingMode::label()` lives in `crates/scancraft-driver/src/modes.rs` and is pinned by driver
  and protocol tests (`"Color"` matches Revo Scan's vendor mode name, which `requirements.md` R26
  explicitly preserves while ScanCraft's own UI controls use British `"Record colour"`). Kept
  `"Color"` for the tracking mode name to avoid breaking driver-level expectations and vendor
  terminology consistency.

---

## 8. Test & `--auto` Impact and Superseded Requirements

- **`scan_modes::options()`** stays intact for existing tests (`invalid_combinations_get_a_hint`,
  `shiny_is_offered_with_the_laser_lines_only`, `every_greyed_tile_says_why_and_its_fix_makes_it_pickable`,
  **L3**). A new **`scan_modes::options_scan_first()`** powers the redesigned dialog (Scan mode
  judged by availability only; Tracking judged by Scan mode; Object judged by Scan mode +
  Tracking, with every disabled option carrying its derived reason and `fix`).
- **`--auto` steps (`apps/scancraft/src/dev.rs`)**: `setuptile` uses `options_scan_first()` so
  `setuptile:light:CrossLines` works directly from Feature; `setupfix` stays as a working alias
  (reconciling via `choose_mode`); added `setupmore:<open|closed>` and `setupdetails:<open|closed>`.
- **Superseded requirements in `docs/design/scan-setup/requirements.md`** (**M7**):
  - **R1**: Tracking-first order → Scan mode first (primary), then Tracking, What you scan, Motion,
    More settings.
  - **R2 / R9**: "Detail and Motion" group split — Motion stays inline; Detail, Record colour, and
    Density fold into `More settings`.
  - **R3 / R4**: Invalid Tracking/Object options stay in fixed slots, dimmed with a derived 1-line
    reason and 1-click reconcile (no multi-line yellow/blue warning blocks inside every tile).
  - **R5**: Scan mode grid capped at 3 columns (`3 + 2` for 5 modes) instead of 4–5 narrow columns.
  - **R7**: Top `RECOMMENDED START` banner removed; replaced by `Default` tag + `Reset to Defaults`.
  - **R8a**: Always-open `About this mode` card replaced by labelled 1-line disclosure + tooltip.
  - **R12**: Read-only Camera / AI Mask / Recording raw removed from the modal; all remain
    reachable in Camera View, the Scan card, and Save Project.
