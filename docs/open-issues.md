# Open issues and requested features (2026-11-24, top list refreshed 2026-12-17)

Started after merging branch `feature/clean-per-pass-meshing` into `main` (commit 3151b3d).
The numbering is kept so links from other notes still work. Each item says whether it is open,
partly done or done, with the report that decided it; long finished sections were shortened and
their detail now lives in the report named beside them.

Section 1 is a code review, section 2 mesher / Clean / alignment measurements, section 3 what the
user found in the app, section 4 planned features. Line numbers in the oldest text refer to commit
3151b3d and are historical.

**2026-12-17:** [STATUS.md](STATUS.md) is the one-page summary (done / open, grouped by what the
work needs). The list directly below is the state for release 0.4.0; the 2026-12-04 list after it
is kept for its details, with items 1 and 8 superseded.

## State on 2026-12-17 (release 0.4.0 head, most user impact first)

1. **Moving-scanner tests are still the main gap** ([HANDOFF](HANDOFF.md) §5,
   [scan-modes.md](architecture/scan-modes.md) §3 "With a moving scanner"). Done: Full-field HD +
   Marker (USB hand-held on v5.3.99, 2026-12-11), Full-field HD + Feature (Wi-Fi, old v5.3.94
   only), Cross Lines + Marker (six-pass scan 2026-12-12) and Hybrid HD + Color and + Feature
   (hand-held over USB 2026-12-15, before the tracking gates: Color lost tracking, Feature judged
   not good with two stream stalls of about 3 s; not retested,
   [report](reports/2026-12-15-hybrid-color.md)). Not scanned moving: VCSEL Rapid, Single Line,
   Cross Lines + Color, Full-field + Color, Full-field + Feature on v5.3.99.
2. **Live checks of what is only simulated or replayed:** the Global Marker workflow
   (simulator and one offline replay), turntable scanning with markers on turntable and table
   ([report](reports/2026-12-12-turntable-markers.md) §6), the factory laser model (no
   calibration; replays only, `docs/protocol/laser.md` §4), the POP 4 USB identity check
   ([report](reports/2026-12-16-pop4-identity-guard.md): unit-tested, not run on Windows with a
   real POP 4), plug / unplug over USB, Apply + restart in Scanner Wi-Fi (§4.3, §4.8).
3. **Marker line-piece rules are off by default** (§3.6): on the top pass they dropped real
   stickers crossed by a laser line (7 -> 32 frames over 2 mm, up to 17 mm). Next: spare round,
   bright candidates, rerun the three passes.
4. **Release 0.4.0 is a draft** ([notes](releases/v0.4.0.md), [steps](releases/CHECKLIST.md)):
   the `[check]` marks need the owner's tests; after the release the old workflow artifacts with
   the GPL-derived decoder are deleted and §4.13 closed.
5. **Alignment help when automatic alignment fails** (§4.14, planned): the thin-wall path
   ([report](reports/2026-12-15-thin-wall-align.md)) is merged; AI alignment, AI point placement
   and manual tools are not built.
6. **Items 2-7 and 9-10 of the 2026-12-04 list below are unchanged** (Make Solid rim handles and
   screw holes, laser-lattice suppression, trimmed-rim and turned-over plates, isolation on plates,
   live AI mask on a POP 4 and in the host-depth modes, AI agent catalogue, installer paths).

## State on 2026-12-04 (ten open items, most user impact first; items 1 and 8 superseded above)

1. **Moving-scanner tests are still the main gap** ([HANDOFF](HANDOFF.md) §5): only Full-field HD
   with Feature/Marker tracking was tried handheld, on the older firmware v5.3.94. VCSEL, Hybrid,
   the laser modes and Color tracking have never run with a moving scanner on v5.3.99, where the
   IMU is off. A recording plus a headless replay is the analysis route; replay tools still cover
   Full-field only.
2. **Thin rim slits/handles in Make Solid's solid** (genus 10 on the real shell). The handle
   surgery ("Close tunnels") reaches genus 4 in 5-7 s but is off by default (user decision
   2026-12-03) because it also closes real holes scanned from one side: §2.9,
   [report](reports/2026-12-03-solid-surgery.md).
3. **Bracket screw holes stay closed in the solid.** The Poisson solve closes a small clear hole
   through a thin wall; the hole filler is not the cause and cannot keep it open without bore-wall
   evidence: §2.9, [report](reports/2026-12-01-solid-holes.md).
4. **Reconstruct's laser-lattice suppression still depends on the support radius** (one pit at the
   upper hinge, boss C's recess flipping; measured before the 2026-11-29 relief change and not
   re-swept since), and a few marker sites remain (M36, M43, S2-M44, S2-M12): §2.4,
   [relief report](reports/2026-11-29-relief.md).
5. **Alignment of a trimmed-rim pass is now flagged and re-fitted, not shown Good** (S1 on the
   real shell: 1.736 -> 0.756 mm from the marker fit, flagged "held weakly"); on turned-over
   plates neither offered alternative is right, and a wrong member scoring Fair can still pull a
   neighbour in the first round: §2.8 item 2, §2.9 item 1,
   [align-rim-slide report](reports/2026-12-03-align-rim-slide.md),
   [align-consistency report](reports/2026-12-02-align-consistency.md).
6. **Automatic isolation still guesses on plates and table-less bases** (a plate object on a
   table is missed while the table is kept; the ball's base plate is dropped; floating clutter
   above the cut band joins): §2.5, §2.8 item 4, §2.9 item 4,
   [table-isolate fix](reports/2026-12-02-table-isolate-fix.md).
7. **Live AI masking in the Scan stage + fast 512 / cached post-scan AI Segment (`agent/ai-live-mask`, 2026-12-06):**
   Tested end-to-end on real GPU (`AMD Radeon(TM) 890M Graphics`, DirectML) and simulator/test projects (`reports/2026-12-06-ai-live-mask.md`). Fixed Turntable `NoDepth` bug, added pose-warping + Z-buffer occlusion check + separable age erosion + 800 ms lag cap (`1024-fp32` `0.0%` leak across all 7 simulator scenarios; `512-mem2-fp16` `110–121 ms/f`, `0.0%` leak on Vase orbit & turntable), wired GitHub pre-release `ai-models-sam21-v1` `.tar.gz` downloads (`1024 + mem2-fp16 + mem2-fp32` + ORT/DirectML `"about 600 MB"` default, `mem4` on request, exact size + SHA-256 + same-volume staging + atomic swap, Hugging Face fallback for `1024 px`), cached variant selection & file mtimes (`90.6×` inspect speedup, `2.5–2.8 s` warm loads), recorded `pass-<id>/live_mask.bin` with deterministic `--replay-pass` replay, added vision-encoder feature caching (`4.8×`–`12.8×` faster follow-up clicks), background keyframe decode, click queueing, live-mask seeding, 512/1024 toggle, and Propagate All Cancel + progress. Still open: POP 4 hardware scan with colour enabled, and host-depth modes (VCSEL/Hybrid/Laser; design documented): §3.4, §4.6.
8. **USB: phase 3 is built and merged (Full-field HD on Windows, with a scripted app run over
   USB); the review's findings and the field tests are open.** The
   [phase 3 review](reports/2026-12-03-usb-phase3-review.md) lists 3 medium and 9 low findings;
   the two low ones about the docs are done (§4.3), the code fixes belong to the USB session and
   most need the scanner. Plug / unplug and a scan with a
   moving scanner have not been tried; colour, Hybrid 640x2560 and the flat-target check are open
   on the device: §4.3.
9. **AI agent tool catalogue is a design**: the alignment use case needs a fine-detail check before
   it can be recommended, and `holes.through` / `view.render` are missing: §4.4,
   [report](reports/2026-12-02-ai-tools.md).
10. **Installer / Windows paths not verified here**: the AI-model download task was not compiled
    or run, and no real double-click of a project file has been tried; the icon wiring was built
    and checked on Windows by the icon job: §4.1, §4.6, §3.5,
    [ai-entry open points](reports/2026-12-02-ai-entry.md).

Also planned, **not started** (it waits for the user): mesh edit tools, brush-painted areas
before Make Solid (§4.7). It is listed here so it is not lost, not because work has begun.

Every remaining measurement is on synthetic scenes plus the three Revo scans, and GUI changes
are covered by headless tests in the pool (§2.5, §2.8, §3.5).

Fixed since the last refresh (details at each heading): 1.1-1.4, 1.6, 1.7, 2.2 (creases),
3.1, 3.2, 3.3, the Clean step's P0/P1/P4/P8 (§2.6), relief (§2.8 item 1), Align All ambiguity
(§2.8 item 2), Make Solid's tilt correction (§2.8 item 3), automatic isolation (§2.8 item 4),
and most of the 2026-12-01 UI list (§3.5). Fixed or built by the 2026-12-03 merges: a trimmed-rim
pass is re-fitted and flagged weakly held instead of shown Good (`978422a`, §2.9 item 1);
"Both ways" is saved with the placement and a whole-pass object choice belongs to the points it
was judged on (`d3de214`, `21c0403`); Make Solid's tunnel surgery is local (5-7 s, genus 10 -> 4)
and, by user decision, **off by default** (`bb064ec`, `c6b7fc2`); the live AI mask no longer
records background before the first click (`c1b2b15`); a scripted app run over USB works on
Windows for Full-field HD (`039589a`, `4fa5cfa`; not yet tried by hand in the window).

## 1. Bugs found by code review

Three reviewers read the merged commit, and each finding was then checked by a second agent
that tried to refute it. Only the findings that survived are listed.

### 1.1 Cleaning or resetting a pass leaves the merged model and the mesh stale (high)

**Done 2026-11-25.** `apply_cleaned` and `reset_cleaning_of` call `invalidate_after_cleaning`:
the merged model goes when it contains a changed pass, the mesh always goes, one toast names
both and Undo restores them; Reset Cleaning keeps a hidden pass hidden. Tests:
`cleaning_a_pass_drops_the_merged_model_and_mesh_made_from_it`,
`cleaning_only_the_merged_model_keeps_it_and_drops_the_mesh`,
`a_cleaned_pass_is_not_dropped_from_a_merge_it_is_not_in`.

### 1.2 A cleaned pass is ignored when the next pass starts at "Same Position" (medium)

**Done 2026-11-25; moot since 2026-12-12** (the Same Position start was removed from the app: every new pass is a fresh scan, see `docs/reports/main-layout/proposal.md` §13). `seed_tracker` had an `Edited` arm (the cleaned surface as points, the kept
keyframes as views); a failed seed now says the pass starts unaligned. Test
`a_cleaned_pass_seeds_a_same_position_pass`.

### 1.3 Stray-point filter in the new mesher keeps points far off the surface (medium)

**Done 2026-11-25.** The filter evaluates leave-one-out (`Field::eval_excluding`); on the test
54 of 54 strays are removed (20 before). On the two-pass shell at app defaults 3 518 points go
instead of 819 and loops drop 395 → 381. Test
`implicit_surface_drops_stray_points_up_to_the_support_radius`.

### 1.4 Open Project choice is lost if the app became busy while the dialog was open (low)

**Done 2026-11-25.** The picked project is kept (`pending_open`) and opened as soon as the app
is free, with a message. Test `a_project_picked_while_busy_opens_once_the_app_is_free`.

### 1.5 New mesher's memory grows with point count × up to 216 (low, per user)

`implicit.rs:432-442` emits (2·band)³ grid corners per input point (64 at band 2, 216 at
band 3) into one `Vec` and only deduplicates afterwards.

| Points | Triangle size | Band | Corner list |
| --- | --- | --- | --- |
| 3 M (default budget) | 0.7 mm (default) | 2 | 2.3 GB |
| 3 M | 0.3 mm (slider minimum) | 3 | 7.8 GB |

The sort and the lookup map come on top of that. **The user considers this acceptable for
now** (8 GB is a normal amount for a 3D-scanning machine). If it is fixed later, deduplicate
per block or per cell instead of collecting everything. Still the case on 2026-12-03:
`band_corners` collects every point's corners into one `Vec` and dedups afterwards
(`crates/scancraft-mesh/src/implicit.rs:1622-1636`).

### 1.6 `mesh_project` example does not use the app's defaults (low)

**Done 2026-11-25.** Defaults are now cell 0.7, smooth 4, sigma 0.5144 (the app's).

### 1.7 Filling a very large hole takes minutes (low)

**Done 2026-11-25.** `FAIR_DIRECT_MAX` is 1 500 000, so holes up to the slider maximum use the
direct Cholesky solve: a 1 193 mm hole (199 000 new vertices) fills in 28 s, a 1 029 mm hole in
14 s; the 1.3 M-triangle bench is unchanged (0.57 s, watertight). PCG remains for larger patches.

Two further claims were checked and rejected (Fill Holes on inconsistently oriented meshes,
which no app tool produces; and `keep_largest` sparing one loop per mesh, which is the
documented behaviour).

## 2. New mesher compared with the old one

### 2.1 Setup

- **Data:** the three Revo Scan scans of the thin shell part, as a saved project with the
  current alignment.
- **Tool:** `examples/mesh_project.rs`.
- **Outputs** (on the original PC, not in the repository): `E:\Claude\eval\mesh-rework\`.
  The side-by-side close-up is `compare_app_defaults.png`.

| App defaults (0.7 mm, 4 smoothing passes) | Old (`--method legacy`) | New (RIMLS) |
| --- | --- | --- |
| Roughness, mean / p90 (lower = smoother) | 2.53° / 6.11° | **1.52° / 2.46°** |
| Vertex to scan points, median / p95 | 0.31 / 0.68 mm | **0.30 / 0.54 mm** |
| Boundary loops (holes) | **1 302** | 2 103 |
| Time (reconstruct + smooth) | 0.5 s | 4.6 s |

At 1.0 mm cells and 2 smoothing passes (the example's old defaults), the new mesher left
74 184 boundary loops, nearly all single-cell pinholes, against 625 for the old one. At
detail 4 that drops to 1 212.

### 2.2 What it looks like

**Done 2026-11-25 (second PC), as far as it could be checked there; confirmed on the original
PC 2026-11-26.** The user, who owns the part, says its outer top is smooth: what the first
review called "moulded lettering" is a lattice of cross-line laser strays in S3, not geometry
(see 2.3). Five causes were measured and fixed in `implicit.rs`:

1. corners beyond the support radius next to a step stayed unknown → `Field::eval_corner` uses a
   wider kernel (356 inner open edges → 0);
2. "spacing" was too small → `point_spacing` measures the pitch from density (pits 0.73 → 0.06 mm);
3. a sparse second layer at pen marks → `dense_layers` drops it (both wall faces and relief stay);
4. the thin-wall side test trusted one normal → the near-equal points vote (pinholes 87 → 52);
5. stair-stepped rims → `round_open_edges` (rim waviness 0.24 → below 0.1 mm).

Two-pass shell at app defaults (0.7 mm, 4 smoothing passes): loops 110 → 123, roughness
2.65° → 1.64°, vertex-to-scan median/p95 0.277/0.573 → 0.273/0.523 mm, 5 403 points dropped,
1.3 s. Fill Holes' crease was fixed by `HoleFiller::blend_rings` (roughness after Fill Holes
2.76° → 2.63°); the pinholes' cause is fixed above, so it should not be used to hide them.
Fine relief was addressed again by the [2026-11-29 relief report](reports/2026-11-29-relief.md)
(emboss/engraving 42/21 % → 97/85 % on the synthetic scenes; §2.8 item 1). The old "before"
list is retired; the remaining mesher failures are ranked in §2.5 and §2.9.

### 2.3 Laser artefacts and marker sites on the Revo shell scans (2026-11-26, original PC)

Ground truth from the user: the part's top is smooth. Everything on it in our meshes is either a
marker sticker site or an artefact of the cross-line laser mode the three scans were made in.
Real geometry: rim, edges, the hinge brackets with their screw holes, screw bosses, ribs.

**What the artefacts are (measured, harness in `E:\Claude\eval\mesh-fixes\scripts\harness.py`):**

1. **Laser-line lattice in S3 (inside scan), the former "lettering".** Two families of curved
   lines, 9–12 mm apart, about 2 mm wide, near the upper hinge. They are stray points
   0.6–1.0 mm *behind* the inner surface, inside the wall, with an empty gap in between; 83 % face
   the wrong way. They are already in Revo's `raw_preview.ply`. S2 covers the same area cleanly.
   The new mesher turned them into pits up to 1 mm deep (relief std 0.31 mm).
2. **S3's grazing fringe on the outer face near the lower rim:** streaks of ±0.5 mm along the laser
   lines, 4 × as rough as S1 there.
3. **Fine straight hatching** 0.02–0.05 mm over S1 and S2 (also in Revo's fused cloud).
4. **S3 sits 0.17 mm above S2** (inner face) and 0.10 mm above S1 (outer face): steps where the
   coverage changes from one scan to the other.

Marker stickers are flat plateaus 0.37–0.46 mm high, flat to r ≈ 4–4.5 mm, back on the surface at
r ≈ 5.5–6 mm. The mkf radius of 3 mm is only the white dot. Some S2 stickers have an empty ring at
r 6–9 mm round them.

**What was changed** (branch `agent/mesh-fixes`):

- **Reconstruct** prepares the merged points first (`scancraft_mesh::prepare_points`, settings
  "Suppress scan artefacts" and "Remove marker stickers", both on by default). It drops points off
  their sheet and ghost layers (the Make Solid clean-up), then cuts every listed sticker and
  refills it from the ring. After meshing, the sites are faired.
- **Marker sites (both tools):**
  - The cut is at least 6.5 mm. It grows over an empty ring round the sticker (up to 5 mm more,
    measured by occupancy). Sites that are only partly covered (near the rim) are patched only
    where the scan has surface.
  - Where a quadric leaves a rough annulus, the ring fit is a cubic.
  - Mesh fairing now puts the patch on the fit plus the residual of the mesh in a 2 mm band
    beyond the cut, interpolated inwards. Before, it blended a 2 mm band onto the fit, which left
    a visible ring.
  - Revo entries with a radius below 2 mm are not stickers and are ignored.
- **Make Solid:**
  - drops laser strays in each scan's own points (`prep::drop_behind_strays`: a denser sheet of
    the same scan 0.4–1.6 mm in front of them with an empty gap);
  - removes S3's offset (`equalise_scan_offsets`: only the scan that is offset the same way
    against every scan it overlaps is moved, and a moved scan is a reference from then on);
  - drops the rougher scan where another scan covers the same sheet much more smoothly
    (`drop_rough_layers`);
  - smooths with the feature-preserving smoother (4 steps) before the marker fairing.
- **Screw holes (Make Solid):**
  - A detected round "hole" whose rim goes on down as a bore wall is no marker. Before, the
    bracket's screw hole was detected as one and patched shut.
  - A detected hole needs plain sheet all round it.
  - The hole filler leaves round openings open when their axis is clear of points on both sides.

**Results** (harness; Reconstruct = app defaults, 0.7 mm, 4 smoothing passes; before = main
11c54c4, after = `agent/mesh-fixes`; outputs in `E:\Claude\eval\mesh-fixes\v6`):

| | Reconstruct before | after | Make Solid before | after |
| --- | --- | --- | --- | --- |
| Inner lattice window, relief std / p99 (mm) | 0.307 / 1.004 | **0.004 / 0.010** (app path 0.013 / 0.038) | 0.015 / 0.059 | **0.005 / 0.020** |
| Outer S3 band | 0.005 / 0.013 | 0.005 / 0.013 | 0.015 / 0.055 | 0.011 / 0.039 |
| Outer plain top | 0.004 / 0.010 | 0.004 / 0.010 | 0.006 / 0.016 | 0.004 / 0.011 |
| Marker disc vs ring fit, median outer / inner (mm) | +0.40 / +0.36 | **+0.010 / +0.002** | +0.004 / +0.005 | +0.014 / +0.007 |
| Bracket screw hole, free radius (raw S3 2.62 mm) | 0.54 (app path: 2.20 after) | 0.54 | 0.17 (closed) | **1.44 (open)** |
| Boss recess depth A / B / C / D (raw 1.9–2.6 mm) | 0.86 / −0.15 / −0.27 / −0.20 | 1.24 / −0.13 / −0.26 / −0.23 | 2.14 / 1.82 / 1.77 / 1.73 | 2.20 / 1.94 / 1.54 / 1.69 |

For scale: one good scan's own relief is 0.018–0.038 mm. Make Solid on the three scans now takes
33 s (was 30 s), with a peak working set of 1.0 GB. The result is watertight and has genus 11
(was 24).

Comparison images (grazing light): `E:\Claude\eval\mesh-fixes\compare_top.png` (outside top with
five markers, the inside lattice, two marker close-ups) and `compare_bracket_hole.png`. In them:

- The raised sticker rings are gone in Reconstruct, and the 1 mm pits of the lattice are gone.
- The disc outlines are gone in Make Solid; the screw hole measured 1.44 mm open at that time,
  but the 2026-12-01 solid-holes report showed the solve closes it (see "Still open").

**Update 2026-11-27, from the user:** the round "depressions" are flat fills. Every spot where a
sticker was is a hole in the scan, and the fill is a flat spot. This shows in both of our solids
and also in Revo Scan's own result. On the curved dome a flat spot looks like a dent under light.
The 0.06–0.20 mm offsets the harness found at seven outer sites match this: a flat 11 mm disc on a
surface of radius R sinks by r²/2R, 0.15 mm at R = 100 mm. The fills now continue the curvature
round them. What changed, the per-site numbers and what remains are in 2.4.

**Still open (status 2026-12-03):**

- **Marker sites:** see 2.4. The [marker-sites report](reports/2026-11-29-marker-sites.md)
  improved them (Reconstruct 53 → 96 of 119 sites pass, Make Solid 64 → 82; the app now calls
  `marker_sites`). Left: M36's rim bulge, faint domes at M43 / S2-M44 in Reconstruct, the S2-M12
  disc, and cut-out thresholds tuned on synthetic exports only.
- **Faint dots of the S3 lattice in the solid** are still visible under grazing light (relief
  p99 0.020 mm; [relief report](reports/2026-11-29-relief.md)).
- **Bracket screw holes in the solid stay closed.** The [solid-holes report](reports/2026-12-01-solid-holes.md)
  showed the Poisson solve closes a small clear hole through a thin wall (free radius 0.00 mm);
  the hole filler is not the cause. The earlier 1.44 mm came from the plain `through_bore`
  criterion, which also made tunnels from one-sided data gaps. No change was committed.
- **Make Solid caps screw-boss pilots** and **Reconstruct still fills some boss recesses**; the
  [holes report](reports/2026-11-29-mesh-holes.md) improved the widths (boss-2 2.16 → 2.58 mm,
  still 2 caps in Make Solid) — §2.5 item 7.
- **Reconstruct's laser-stray filter is off** (`PrepareConfig::laser_strays`); Make Solid runs the
  layer-plane guard per scan (S3 strays kept 4 %, wrongly flagged surface 12 %,
  2026-11-29 fix). Reconstruct's preparation still sees the merged points (§2.5 item 6).
- **Isolate Object cut a sticker out of S2** (a 20 mm data gap round S2-M13, then a ring of beads
  in the solid). The automatic isolation's real masks are unchanged since then
  ([clean-iso report](reports/2026-11-30-fix-clean-iso.md)). Open.
- **The 0.1 mm "rounded-rectangle" line on the outer dome is real** (user, 2026-11-27). The part
  is painted in two colours, and a white stripe covers the boundary between them. It is a real
  feature and must be kept, not smoothed away.

**Trade-off** (test `prepare_keeps_small_relief`): the preparation keeps relief on a plain sheet,
such as the mesher test's synthetic ribs, with "Suppress scan artefacts" on or off. It does drop
narrow relief that stands 0.6–2.5 mm in front of or behind a thin wall when its thickness
disagrees with the wall map. Turn the setting off for parts with fine engraving.
`implicit_surface_keeps_small_relief_without_pits` is unchanged.

### 2.4 Marker-site fills that continue the curvature (2026-11-27, with the review fixes)

**Status 2026-12-03:** this section's fills still stand. The
[marker-sites report](reports/2026-11-29-marker-sites.md) later fixed the empty-halo and
Fused-cut-out sites (`solid::marker_sites`; the app switched to it on 2026-11-29) and the
[relief report](reports/2026-11-29-relief.md) re-measured the lattice. The residue below is
still open.

**What the user saw:** round depressions at the marker sites, in our solids and in Revo Scan's own
mesh: the sticker hides the surface, the hole is filled with a flat spot, and on a dome a flat
disc looks like a dent. The rounded-rectangle line on the outside is real (two paint colours under
a white stripe) and is kept.

**What was measured first** (`E:\Claude\eval\mesh-curv`, scripts in `scripts\`): Revo's mesh has
flat fills (flatness ratio 0.54–0.76 at the clean sites). Ours did not at the clean sites (ratio
0.9–1.2, centre within 0.02 mm of the surface's own continuation). The sites that showed were the
rim sites (M1, M4, M36, M43, S2-M4), the curvature-band and flange sites (M6, M16, M20, M21, the
rc-12 site S2-M12/S3-M22), and every fill was smoother than the scanned surface round it.

**What changed** (`crates/scancraft-mesh/src/solid/sitefit.rs`, `markers.rs`; first pass 41e7b72,
review fixes after it):
- **Ring fit:** samples must face like the fit (normal within 20°) and lie within 3 σ of it, σ from
  the MAD. The quadric is a conic: its quadratic part enters as the sag 2Q / (1 + sqrt(1 − 2κ|Q|)),
  κ its largest principal curvature. That is exact on a sphere or a cylinder of any radius. A plain
  quadric missed the centre of a small ball by r⁴/8R³: +0.11 mm at R 15 mm, +0.06 at R 20.
- **Two ring fits:** one trimmed against the quadric plus the band's low orders (a curvature band is
  not taken for noise), and a plain one trimmed against the quadric alone. The plain fit drops a
  feature beside the cut and is the fill wherever the band is not continued.
- **Curvature bands:** where the 4.5 mm band next to the cut is plain sheet all round, the band's
  low angular orders (m ≤ 3) are continued into the cut with value and slope (A r^m + B r^(m+2)).
  Two extra tests since the review:
  - the orders must explain clearly more than they would explain of plain noise (σ sqrt(k / n)).
    A fixed 0.01 mm let noise of 0.1–0.2 mm switch them on, and the fill got 3–6 × worse;
  - inside the cut the continuation must stay within the range it has on the cut against the plain
    fit. The slope of a narrow ridge beside the cut, carried over 6.5 mm, dug a dent of 0.1–0.2 mm at
    the centre. Where more than half of the slope has to go, the band is not continued.
- **Partial sites (rims):**
  - The patch stays within 0.4 mm of the convex hull of the sheet. Cut points count as sheet only in
    the outer 0.4 mm of the cut. Further in they may be the sticker's edge ramp or a thin sticker,
    which over a rim widened the hull out to the sticker's edge (422 fill points past the rim).
  - The patch keeps behind surface going down in the cut (a rim's side face) only where at least six
    such points lie in directions without annulus surface. One stray below the sheet used to leave a
    wedge of the sheet empty.
- **Fairing** (`fair_sites`):
  - The mesh inside the cut goes onto the site's fill surface from the scan points, met by the mesh
    round the cut (`SiteSurface::met_by`). A site that was kept or left to the solve (no fill surface)
    is faired onto a fit of the mesh ring, as before 41e7b72. A kept sticker stayed 0.33 mm proud.
  - Quality check again for every site: the mesh ring's RMS against a robust quadric must be
    ≤ 0.1 mm with 60 % kept. M4 (0.120) and M36 (0.166) are left as meshed again. Their folded rim
    edges are gone. `FairOutcome::ring_rms_mm` reports that RMS (it was always 0).
  - `met_by` carries in, over the whole cut, only the band samples within 3 σ of the band's median.
    The rest (a rim's rolled edge) is carried in only near the cut, decaying over 1 mm. Carried over
    the whole cut it sank M1 by 0.1 mm.
  - Weights fade smoothly (offset 0.6–0.8 mm, normal 18–25°). Vertices toward directions where the
    mesh round the cut is not on the target (a rolled edge) are left alone near the cut. A vertex
    more than 0.3 mm below the target at a rim site fades out by 0.5 mm. Hard limits had moved one
    vertex of a rolled edge fully and left its neighbour.
- **Reconstruct:** band slopes stay off (`PrepareConfig`); the merged model has no pass ids.
- **Reconstruct's spacing:** `implicit::point_spacing` takes every point (up to 400 000) and the mean
  of the middle fifth of their values. The per-point value is a count within a radius, so it comes in
  steps of about 1 %. The median of a step sample jumped by one step when 64 fill points went
  (0.65 → 0.64 mm, support radius 2.0 → 1.9 mm), and that flipped the laser-lattice suppression.

**Per site, final** (`E:\Claude\eval\mesh-curv\e2e-final`). Two references, because each fails
somewhere:
- *self*: patch centre minus the biharmonic fill of the output's own band (mm), then the flatness
  ratio (1 = continues the curvature). Biased where the band holds a rolled rim (M1, M4, M36).
- *raw*: median height within 1.5 mm of the axis above a robust quadric of the raw scan's ring
  7.5–14 mm, normal within 37° (mm). Biased on curvature bands (M16, M20, M21: about +0.1–0.24 in
  every output) and at rims with little ring (M36).

| site | self, solid v7 → final | self, Reconstruct v7 → final | raw, solid v7 / 41e7b72 / final | raw, Reconstruct v7 / 41e7b72 / final |
| --- | --- | --- | --- | --- |
| M1 (rim) | −0.029 → −0.148 | +0.048 → +0.006 | −0.006 / −0.134 / **−0.007** | −0.020 / −0.070 / **−0.009** |
| M2 | +0.019 → +0.021 | +0.009 → +0.009 | −0.005 / −0.008 / −0.010 | +0.031 / +0.036 / +0.036 |
| M3 | +0.008 → +0.016 | +0.016 → +0.025 | +0.015 / +0.029 / +0.020 | +0.006 / +0.017 / +0.014 |
| M4 (rim) | −0.195 → −0.083 | −0.025 → +0.045 | −0.327 / −0.175 / **−0.035** | −0.184 / −0.087 / **+0.013** |
| M5 | +0.013 → +0.005 | +0.004 → −0.000 | −0.008 / −0.011 / −0.012 | −0.001 / −0.006 / −0.007 |
| M6 (flange) | +0.115 → +0.070 | +0.008 → −0.030 | +0.146 / +0.075 / +0.075 | +0.234 / +0.199 / +0.196 |
| M7 | +0.006 → −0.001 | −0.009 → −0.013 | +0.004 / −0.009 / −0.006 | −0.002 / −0.006 / −0.006 |
| M14 | −0.000 → −0.008 | −0.023 → −0.025 | −0.007 / −0.012 / −0.012 | −0.012 / −0.015 / −0.013 |
| M16 (band) | −0.013 → −0.014 | +0.014 → +0.017 | (+0.10 all) | (+0.10 all) |
| M20 (band) | +0.027 → +0.016 | +0.036 → +0.016 | (+0.22 all) | (+0.20–0.22 all) |
| M21 (band) | −0.001 → +0.003 | +0.049 → +0.039 | (+0.17–0.24 all) | (+0.19–0.24 all) |
| M22 | +0.014 → +0.020 | −0.012 → −0.007 | −0.004 / −0.015 / −0.000 | −0.006 / −0.001 / +0.000 |
| M36 (rim) | −0.455 → −0.339 | −0.375 → −0.405 | (−1.0 all) | (−0.8 to −1.0 all) |
| M43 | −0.135 → −0.088 | −0.002 → −0.015 | +0.128 / +0.091 / +0.091 | +0.241 / +0.348 / +0.219 |
| S2-M4 | −0.088 → −0.054 | −0.007 → +0.034 | −0.304 / −0.219 / −0.220 | −0.055 / −0.006 / −0.013 |
| S2-M7 | +0.007 → +0.008 | −0.033 → −0.028 | −0.006 / +0.012 / +0.011 | +0.151 / +0.149 / +0.151 |
| S2-M12 (rc 12) | +0.077 → +0.091 | +0.328 → +0.262 | −0.350 / −0.359 / −0.360 | −0.295 / −0.284 / −0.313 |
| S2-M20 | −0.008 → −0.007 | −0.004 → −0.019 | +0.009 / +0.003 / +0.003 | +0.185 / +0.165 / +0.166 |
| S2-M44 | −0.005 → +0.007 | +0.110 → +0.125 | +0.031 / +0.058 / +0.058 | +0.165 / +0.177 / +0.182 |
| S2-M61 | −0.059 → −0.025 | −0.019 → −0.002 | – | – |

(The raw column of the inner sites and of M43 also carries the offset between the output and the
raw scan round the cut, e.g. S2-M4 −0.25 mm at 7.5–8.5 mm in the solid, where S3 is equalised.)
Under grazing light (`compare_sites.png`): M1 and M4 show no disc and no dent any more in either
output (v7: a bump with an edge line at M1, a dark disc at M4).

**Real features** (harness, v7 / 41e7b72 / final):

| | Make Solid | Reconstruct |
| --- | --- | --- |
| Inner lattice window, relief std / p99 (mm) | 0.005 / 0.020, all three | 0.013 / 0.038 · 0.071 / 0.418 · **0.022 / 0.049** |
| Bracket screw hole, free radius (mm) | 1.44, all three | 2.20 · 2.42 · **2.20** |
| Boss recess A / B / C / D (mm) | 2.20 / 1.94 / 1.54 / 1.69, all three | C: 0.90 · −0.21 · **0.34**; A 0.25, B 0.79, D −0.08 |
| Bottom crease, peak to peak (mm) | 0.066, all three | 0.093, all three |
| Openings (Reconstruct) | – | 119 · 144 · **134** |

The solid stays watertight, one component, genus 11. Make Solid takes 30 s.

**Tests:** 13 new tests, each fails on 41e7b72: a narrow ridge beside the cut (fill and solid);
noise 0.12–0.2 mm on a sphere; balls R 15–30 and cylinders R 10–15; one stray below the sheet at a
rim site; a sticker over a rim without a side face (thick and thin); a sticker on a rough ring, kept
or filled; a site left to the solve; the fairing's ring check and report; a rim's rolled edge carried
into the cut; a rolled edge inside the cut not folded; Reconstruct on a ball R 20 with its default
settings; the spacing estimate with a few points fewer. `cargo test --release -p scancraft-mesh -p
scancraft`: 89 and 88 (3 ignored) pass; the end-to-end test passes.

**Still not right:**
- **Reconstruct's stray suppression still depends on the support radius (status 2026-12-03: not
  re-swept after the 2026-11-29 relief change).** The spacing is stable
  now (0.647 mm on the Revo merge, the same with or without the marker fills), but a sweep shows the
  laser-lattice result changes with it: one pit at the upper hinge (−0.6 mm, 8 samples) at
  0.645–0.648 mm, −0.3 mm at 0.650–0.660 (as in v7), four pits at 0.640. Boss C's recess flips between −0.27 and +0.90 mm over
  0.64–0.68 mm. v7's good values sat at 0.652 by chance. The cause is a gap in the inner face with
  laser strays behind it: `dense_layers` compares counts within 1.5 spacings, where the face has few
  points. A wider radius (2.5 spacings) removed them in a Python model; not tried in the mesher.
- **M36:** the rim bulge stays (no side face under the overhanging sticker; the patch now ends at the
  rim, but the bulge is in the data round it).
- **M43, S2-M44 in Reconstruct:** faint domes (+0.1 mm against the band), as in v7.
- **S2-M12 (rc 12):** still a large smooth disc, +0.26 mm in Reconstruct.
- **The 1 mm rib beside a cut** (synthetic, h 1, sigma 2, 3 mm outside): the ring's cubic follows the
  rib and lowers the centre by 0.08 mm (old code −0.03, 41e7b72 −0.13).
- **M16 fold count:** 36 triangles above 60° within 8 mm, v7 20. They are needle triangles of
  0.0001 mm² from the marching cubes, not visible.
- **Fills are smoother than the scanned texture round them** (left as decided, no noise added).

### 2.5 What the synthetic scenes show (2026-11-28, branch `agent/synth-scenes`)

30 synthetic scenes with an exact truth (`crates/scancraft-synth`, README there; the catalogue
has grown since, see §2.9 item 5): plates, vents,
a perforated grille, plates with screw holes / bosses / ribs, domes, balls, cylinders, a saddle,
a cup, a block with edges, fine relief, fins, the shell like the Revo part (also standing on its
rim). The simulated scanner was checked against S1-S3's `raw_preview.ply` with
`examples/synth_realism.rs` (4 points per mm², normals 5° median, noise 0.025 mm correlated over
0.55 mm, the stickers' dot measured and their black ring thin, empty or with an empty halo to
9-12 mm, tables with clutter under most parts, passes 0.05-0.15 mm deep or tilted 0.22-0.25°
against each other). The `*_marker_holes` scenes model Revo's Fused export (sites cut to 5.5 mm,
no table). Every scene went through the app's pipeline with its defaults (`synth_eval`, passes at
their true poses) twice: with the app's isolation, and with the table and clutter dropped by the
generator's labels (`--truth-isolation`, to measure the meshers alone).

Results: `E:\Claude\eval\synth\results.txt` (app isolation), `E:\Claude\eval\synth\truth_iso\results.txt`
(label isolation), failures by kind in `failures.txt` beside each, one-page overviews
`E:\Claude\eval\synth\overview.png` and `overview_truth_isolation.png`, renders in `img\` and
`truth_iso\img\`. Make Solid stays watertight on every scene.

**Before the meshers: object isolation on a table with clutter (app isolation, `results.txt`).**

- A plate lying on a table is "plane-like" and is never taken as the object, so a marker block or
  the can is: `perforated_grille` keeps 5 648 of 93 626 points (27 446 part points dropped in each
  pass; both meshes empty), `relief_fine` keeps the can (70 036 part points dropped),
  `plate_screws_bosses_ribs` pass 1 keeps 5 719 (31 137 part points dropped). `flat_markers` and
  `flat_laser_strays` keep everything (table and clutter in the mesh), `flat_vents` falls back to
  everything (Make Solid genus 75 for 5: the table closes the slots).
- It depends on where the clutter stands: moving the marker block 4 mm turned `perforated_grille`
  from "plate kept" into "marker block kept".
- Where the part is found, table pieces at the contact come back with it: Make Solid with 5
  components and genus 11 on `box_edges` (truth 1 and 0), 5 / genus 3 on `cylinder_r15_markers`,
  5 / genus 7 on `thin_fins`, 7 on `shell_two_pass`.
- Without a table (`ball_r15_marker_holes`) the plate under the ball is dropped (37 724 points), as
  in the first run.
- Images: `img\perforated_grille__overview.png`, `img\relief_fine__overview.png`,
  `img\box_edges__overview_tilted.png`, `img\flat_vents__slot-6.png` (table inside the slot).

**What Plane Cut fixes (2026-11-28, branch `agent/clean-plane`; tool and rules in
[architecture/clean-step.md](architecture/clean-step.md) §3).** The table is cut by a plane the
user sees and can move, the cut is kept with the pass, and isolation then chooses among the
pieces that stood on that table: a plate lying flat may be the object, objects standing on the
table never join it, so the choice no longer depends on where the clutter stands. Passes as
imported (`synth_plane_cut`, `E:\Claude\eval\clean-plane\synth-final\results.txt`), part points
kept (of all part points), then table and clutter points kept:

| Pass | Import isolation | Old Remove Plane + isolation | Plane Cut 0.5 mm + isolation |
| --- | --- | --- | --- |
| `perforated_grille` top / bottom | 0 of 27 446 / 27 506, 5 648 / 5 641 | 0, 4 099 / 4 106 | 25 844 / 25 918, 0 |
| `relief_fine` | 0 of 72 215, 14 434 (the can) | 0, 12 582 | 71 043, 0 |
| `plate_screws_bosses_ribs` top / bottom | 0 of 32 476, 5 719 / 42 621 of 42 641, 11 574 | 0, 4 255 / 0, 5 082 | 32 376 / 42 032, 0 |
| `flat_vents` top / bottom | everything (84 500 / 84 969 table) | 0, 4 765 / 4 920 | 46 804 / 48 312, 0 |
| `flat_markers` | everything (76 957 table) | 0, 4 989 | 36 008, 0 |
| `box_edges` upright / turned over | 34 999 / 33 805, 9 465 / 9 236 | 33 579 / 33 001, 7 474 / 7 049 | 34 768 / 33 703, 0 |
| `cylinder_r15_markers` | 21 095, 8 865 | 20 952, 7 344 | 21 034, 0 |
| `cup_rim_partial` | 63 048, 941 | 61 366, 0 | 62 486, 0 |
| `shell_on_rim` | 66 179, 10 915 | 63 756, 8 339 | 65 414, 0 |
| grille, marker block 4 mm nearer (1.8 mm from the plate) | 27 159, 12 880 (block joined) | 0, 4 099 | 25 628, 0 |
| real S3 inside scan (no labels: points kept) | 335 321 | – | 333 953 (99.6 % of the import's object) |

All 16 checked passes at the time pass (part >= 98 % of the part above margin + 0.1 mm, no
clutter piece, the same choice at 0.3 / 0.5 / 1.0 mm and with the block moved 4 mm either way,
table fit within 0.006 mm and 0.02°); every other pass with a table also keeps only the part.
The 2026-12-03 eval-coverage scenes made it 18 checked passes (§2.9 item 5). The part points
missing are the lowest rows within the margin (0.3-5.8 %). Make Solid (pieces / genus):
`box_edges` 5 / 11 -> 1 / 0, `flat_vents` 5 / 75 -> 1 / 5, `perforated_grille` 1 / 0 -> 1 / 141,
`cylinder_r15_markers` 5 / 3 -> 1 / 0, all as the truth. Still open: the table pieces at the
contact and the plate under the ball come from the automatic isolation of passes that were not
cut (only a pass whose object the user set is final, §2.6 item 1); a scan with no table whose
base is a plate (`ball_r15_marker_holes`) has the plate taken as the table.

**Mesher failures to work on, ranked (label isolation, `truth_iso\`).**

Status 2026-12-03: this is the 2026-11-28 baseline. Items 1, 5 and 8 were improved by the
[marker-sites report](reports/2026-11-29-marker-sites.md); 3 by
[mesh-holes](reports/2026-11-29-mesh-holes.md); 4 by [relief](reports/2026-11-29-relief.md);
6 by the layer-plane stray guard; 9 by [mesh-edge-holes](reports/2026-11-29-mesh-edge-holes.md).
Items 2, 7 and 10 and the residues named in each item remain open.

1. **Partly done 2026-11-29** (marker-sites: Reconstruct 53 → 96 of 119 sites pass, Make Solid
   64 → 82). **Sticker sites with an empty halo (S2's pattern) are left partly open by Reconstruct.** It
   cuts and refills the disc but leaves the empty ring round it: 17 of 21 halo sites on curved
   surfaces fail, 29 % of the site open in the median, up to 54 % (`dome_r60_markers` M4-r18 30 %,
   M8-r33 41 %, `dome_density_steps` M8-r33 54 %, `grazing_cylinder_r30` M4-65 45 %,
   `cylinder_r15_markers` M4-80 20 %). Make Solid closes them but 13 of 21 are off, median
   |centre| 0.17 mm, worst 0.26 (`saddle_markers` M4 +0.20 with a 0.22 mm ring). Sites whose ring
   is only thin (S1) mostly pass in Reconstruct (6 of 58 curved fail). Images:
   `truth_iso\img\dome_r60_markers__M4-r18.png`, `__M8-r33.png`, `truth_iso\img\saddle_markers__M4.png`.
2. **Still open 2026-12-03, part done.** Make Solid's `equalise_offsets` (merged 2026-12-01)
   removes the constant offset and fits a tilt, but on the real scans the tilt is refused (S2 by
   the pair check, S3 by the 0.4 mm cap) so only the offset-only fallback acts
   ([solid-tilt report](reports/2026-11-30-fix-solid-tilt-2.md)). Reconstruct keeps a constant offset (`flat_two_pass_offset`:
   pass-2-only surface -0.12 mm, sites -0.07 to -0.14; shell inside -0.147) and a tilt
   (`flat_two_pass_tilt`: pass-2-only +0.235, sites up to +0.29, top relief std 0.094 mm). Make
   Solid removes the constant offset (handled) but not the tilt (pass-2-only +0.137, sites +0.11 to
   +0.19), and on the shell it moves the outside pass by -0.075 while the inside stays at -0.142:
   0 of 18 features. Images: `truth_iso\img\flat_two_pass_tilt__overview.png`, `__M2.png`,
   `truth_iso\img\shell_two_pass__overview_tilted.png`.
3. **Mostly done 2026-11-29** (mesh-holes: Reconstruct 1.5 mm holes 0.52 → 1.40 mm, 3 mm holes
   2.80 → 3.10; Make Solid 1.00 → 1.48 and 2.72 → 3.04; screw-hole walls present). Residues:
   ±0.05-0.17 mm; the vent plate's slots are now 0.1 mm wide (1.5 → 1.60, 2 → 2.12; cause not
   investigated); Make Solid's shell pilots still cap. Baseline:
   **holes and slots close or come out narrow** (checked with `through` probes along the axis).
   Reconstruct closed 93 of 99 holes of 1.5 mm (0.52 mm where open) and 6 of 36 of 3 mm (2.80),
   5 of 18 louvre stations (1.76 for 2), slot 1.5 at 3 of 5 stations (1.10 wide), slot 3 2.79, 4
   3.77; 3 of the 4 screw holes in the 2 mm plate have no walls at mid-thickness. Make Solid keeps every hole
   open but narrow at mid-thickness: 1.5 -> 1.00, 3 -> 2.72, slot 1.5 -> 1.32, screw holes 3.2 ->
   2.96-2.97 and 4.5 -> 4.26-4.29 (the shell's 3.2 holes 3.42-3.89, wide). Images:
   `truth_iso\img\perforated_grille__holes-1.5.png`, `truth_iso\img\flat_vents__slot-1.5.png`.
4. **Done for Reconstruct 2026-11-29** (relief: emboss 42 → 97 %, engraving 21 → 85 %; the real
   shell's laser lattice stays suppressed, boss B's recess 0.47 → 2.07 mm of raw 2.1). Open:
   Make Solid is unchanged (74 / 63 / 38 / 84 %) and the shell's stripe fails all 8 probes there;
   Reconstruct's `relief_fine` bumps are still 20 %. Baseline: **fine relief is flattened**
   (`relief_fine`, 0.25 mm spacing): Reconstruct keeps 41 % of the
   0.3 mm emboss, 20 % of the 0.4 mm engraving, 19 % of the 0.2 mm bumps, 74 % of the 0.1 mm
   stripe; Make Solid 74 / 63 / 38 / 84 %. The shell's stripe fails all 8 probes in Make Solid.
   Images: `truth_iso\img\relief_fine__emboss.png`, `__bumps.png`.
5. **Partly done 2026-11-29** (marker-sites: Make Solid 64 → 82 of 119 sites pass; 20 sites are
   still off by more than 0.05 mm). **Make Solid is thrown by correlated noise on curved marker
   sites**: thin-ring sites on curved
   surfaces 25 of 58 fail (median |centre| 0.047, at the 0.05 limit), the noise series falls to
   41 of 93 probes at 0.05 mm (Reconstruct 83), and every dome rim fails 7-8 of 8 probes (0.26 mm
   from the edge line; Reconstruct 0.01). Images: `truth_iso\img\dome_r60_noise_005__overview.png`,
   `truth_iso\img\dome_r60_markers__rim.png`.
6. **Partly done (Make Solid) 2026-11-29.** The layer-plane guard in `drop_behind_strays` keeps
   4 % of S3's real strays and wrongly flags 12 % of surface (the stored-normal guard kept 47 %
   and genus rose to 19). Open: Reconstruct's preparation keeps 1 896 of the 1 966 strays the merge leaves
   on the plate (96 %; its stray filter drops none) and 1 646 of 1 930 on the shell, where a stray
   layer is left under 25 % of the window with pits to -0.48 mm. Make Solid's plate in the window
   is wavy (relief std 0.062 mm, pits -0.25) and its made-up bottom lies at the stray depth (inner
   sheet under 100 % of the window). Images: `truth_iso\img\flat_laser_strays__strays.png`,
   `truth_iso\img\shell_two_pass__wall.png`.
7. **Partly done 2026-11-29** (mesh-holes: Reconstruct's pilot 2.16 → 2.58 mm; Make Solid's
   shell pilots still cap, 0 of 4 probes). **Screw bosses**: Reconstruct caps the through pilot (2 extra surfaces, 2.16 mm for 2.5) and
   loses the shell's pilot walls; Make Solid caps the shell's pilots (3 extra surfaces, 1.98-2.07
   mm) and the plate's through pilot. Images: `truth_iso\img\shell_two_pass__boss-1.png`,
   `truth_iso\img\plate_screws_bosses_ribs__boss-2.png`.
8. **Done 2026-11-29** (marker-sites: cut-outs, curved 0 → 28 of 37 pass in Reconstruct, flat
   0 → 7 of 8; Make Solid 24 → 30 of 37; the app calls `marker_sites` since 2026-11-29).
   Baseline: **cut-out sites of a Fused export**: Reconstruct left all 45 open (`markers_on_surface` keeps a
   marker only with a point within 3 mm; a 5.5 mm cut has none); Make Solid's hole filling leaves
   20 of 45 off (R 15 ball -0.07 to -0.08, flat rings 0.05-0.07, the saddle's band sites). This
   happens only with the Fused export: every listed marker in a raw preview has dot points 0.05-0.9
   mm from its centre. Images: `truth_iso\img\flat_marker_holes__M7.png`,
   `truth_iso\img\ball_r15_marker_holes__M3-45.png`.
9. **Partly done 2026-11-29** (mesh-edge-holes: boundary loops over 30 scenes 747 → 546; the
   convex-edge rounding and sparse-face rules). Open: `cup_rim_partial` 68 loops and
   `shell_two_pass` 113 miss their targets; thin convex features slightly rounder. Baseline:
   **edges**: the 0.5 mm fillet comes out 1.02 (Reconstruct) / 0.86 mm (Make Solid), the box step
   has a 0.30 / 0.17 mm bead at its concave edge, plate edges are rounded 0.25-0.4 mm with beads of
   0.13-0.16 mm in Make Solid (the corrected bead measure; the first run's 0.3-0.6 mm were slot
   walls). Images: `truth_iso\img\box_edges__step.png`, `__edge-fillet-0.5.png`.
10. **Still open 2026-12-03.** **Thin fins**: the 0.6 mm fin fails 3 (Reconstruct) / 2 (Make Solid) of 5 probes, edges 0.3-0.4
    mm off. Image: `truth_iso\img\thin_fins__fin-0.6.png`.

**Alignment check:** Auto Align (geometry only) still puts the second pass of every symmetric part
180° round (7 scenes). The 2026-12-02 align-consistency work is about Align All's direction check,
not Auto Align's ranking; see §2.8 item 2 and §2.9.

**What passes:** kept sites whose ring is only thin, on flat and large-radius surfaces (R 65 barrel
7 of 8 features in both meshes); the dome surfaces and the density steps in Reconstruct; Make Solid's
removal of a constant offset between overlapping passes; Make Solid's topology wherever isolation
is clean (genus exact for the grille's 141 holes, the vents' 5 slots, the plate's 5 holes).

**Corrections to the first run's numbers** (metric fixes): the 0.28-0.6 mm "beads beside slot
edges" were slot walls measured against the far edge's rounding; the knurl's "169 % kept" was a
sign error (it is raised relief); relief is now measured against the base 1.6 mm clear of the
feature (the first run halved the emboss); "preparation keeps 2 781 of 6 753 strays" credited the
merge's resampling to the preparation (it removes 3-15 % of what it receives); the blind pilots
were never measured; the hole probes could not see caps; "pass offset handled" ignored a shared
bias.

**Follow-up (2026-11-28, branch `agent/clean-plane`): Plane Cut in the Clean stage**, the
numbers are under problem 1 above, the tool in [architecture/clean-step.md](architecture/clean-step.md).
A review of the first version found and fixed: the table normal turned down on a turntable with
the desk and its wall in view (Apply deleted the part); a disc or board under the object lost to
the table below it (it stayed attached to the object); pieces of one part split by a scan gap were
never joined when one dipped within 1 mm of the cut (S3 kept 191 647 of 335 321 points, "not
sure"); a flipped, tilted or grid cut was saved as the pass's table (Merge then kept the whole
table); the card went stale when passes were shown or hidden (count, "different tables" warning,
Apply check) and stuck on "Finding the table…" after Find Table with nothing shown; Flip gave
the wrong directions and the Up key moved a flipped plane down; the arrow sat over the part and
took orbit drags; a failed pick turned Pick Surface off; Choose Object undid the isolation before
refusing; "Tilt X" / "Tilt Y" were not the X and Y axes.

### 2.6 The Clean step: audit items and what is left (status 2026-12-03)

From the read-only Clean audit (`E:\Claude\eval\clean-plane\audit\`); details, numbers and the
order to build in: [architecture/clean-step.md](architecture/clean-step.md) §4.

1. **Done 2026-11-29** (P1; [clean-step report](reports/2026-11-29-clean-step.md)). The object
   choice of Isolate Object, AI Segment, Crop or a cut with isolation is final for that pass
   (`PassMeta::object_set`, saved with a surface fingerprint); `mask_for` keeps the whole pass,
   and Clean shows in red what the automatic isolation would drop. Left: Crop and AI Segment are
   now trusted, so a loose crop or a mask bleeding onto the table is no longer trimmed (the red
   preview shows it); an object-set pass with no Plane Cut loses Align's table veto.
2. **Done 2026-11-29** (P0/P8). One proposal per Clean tool (Remove Outliers, Remove Strays, Crop,
   Downsample, Isolate Object) tints in red exactly what Apply deletes; Crop draws its box and
   face handles; Apply uses the drawn proposal.
3. **Done 2026-11-29** (P8): Remove Outliers defaults to Merge's 12 / 3 σ and previews its
   removal. (It still only takes far points; small floating clusters need Isolate Object or a
   lower threshold.)
4. **Done 2026-11-29** (P4): Clean's Remove Strays runs Make Solid's test per pass, with the
   facing guard. Left: it misses 37 % of the shell's strays (Make Solid's off-surface step finds
   about 340 more and is not offered in Clean); imported scans count as possible laser scans.
5. **Still open 2026-12-03.** Misregistered overlaps go into Merge unseen: a per-pass offset map
   measures the synthetic offset (-0.126 mm) and tilt (0.240°) well; nothing shows them before
   Merge (P5). Make Solid's tilt correction (§2.8 item 3) acts later, at mesh time.
6. **Plane Cut limits (partly done).** Tilted scans now find their table
   ([table-tilt report](reports/2026-12-01-table-tilt.md)), the turntable/fragment joins were fixed
   ([table-isolate](reports/2026-12-01-table-isolate.md),
   [fix](reports/2026-12-02-table-isolate-fix.md)), an object's own flat face is no longer a table
   and a cut that would delete the body starts at the grid
   ([safety net](reports/2026-12-02-integration-review-fixes.md) §4). Open: with the desk larger
   than the turntable top the plane can still start on the desk (a 10-15 mm desk ring round a
   turntable is refused; 20 mm and 5 mm are accepted — a pinned trade-off); a plate carrying
   something more than 10 mm tall is taken as a board; the plane's position is not on the undo
   stack (the applied cut is one step). Seen on screen on Windows 2026-12-02
   ([status](reports/2026-12-02-status.md)).

### 2.7 After the overnight jobs of 2026-11-29

Reports: `docs/reports/2026-11-29-{clean-step,mesh-holes,marker-sites,align}.md`; follow-ups the same
day: `2026-11-29-app-followups.md`, `2026-11-29-mesh-edge-holes.md`.

1. **Reconstruct edge pinholes** (regression of the holes/slots change) — mostly fixed: boundary
   loops over 30 scenes 747 → 546 (before the holes change 982). Still open: `cup_rim_partial`
   68 loops (was 34 before the holes change: sparse rim top, corners within noise above it) and
   `shell_two_pass` 113 (110). Thin convex features are slightly rounder (thin_fins fin-1 edge
   distance 0.256 → 0.393 mm; `round_convex_edges: false` restores the old field). Thresholds tuned
   on synthetic data only. On the three real Revo scans (app path, part only): loops 139 → 124,
   rim pinholes 60 → 47, surfaces, markers and run time unchanged; openings split up along the
   sparsely scanned edge near x 114 / y 95 (6 → 16 loops); convex edges 0.01-0.03 mm rounder (up to
   0.6 mm at a few rim and rib spots); boss B recess 0.57 → 0.47 mm (raw 2.1 mm). The app's
   Reconstruct shows lattice relief 0.040 / 0.174 mm (std / p99) where `mesh_project` gives 0.004
   (already before; isolated, sparser merge).
2. ~~App still uses the old 3 mm marker rule~~ — done (app follow-ups); `markers_on_surface` now
   calls `scancraft_mesh::solid::marker_sites` (`app_project.rs:140-147`).
3. ~~Alignment ambiguity is not shown~~ — done for Align Pass and Align All: `GraphEdge` carries
   `ambiguity` (`graph.rs:73-97`), the app shows per-pass rivals and "Placement 2 of 8", and an
   accepted guess stays marked (`placement_doubt`). The wording/library residues are in §2.8
   item 2 and §2.9.
4. ~~Remove Strays' red preview is hidden~~ — done (marks drawn 2 mm towards the eye; strays deeper
   than that stay hidden).
5. ~~Plane Cut toast~~ — done ("stays after Undo" was not reproduced; likely causes fixed).
6. ~~Facing guard only in the app~~ — replaced by the layer-plane guard in `drop_behind_strays`
   (S3 strays kept 4 %, wrongly flagged surface 12 %). Open: boss B of the shell loses ~0.15 mm
   height in Make Solid with every guard variant; `plate_screws_bosses_ribs` flags 42 part points
   (stored-normal guard: 23).
7. Smaller open points of the reports (status 2026-12-03): Make Solid caps screw-boss pilots
   (§2.5 item 7); Make Solid slots now 1.60 / 2.12 mm for 1.5 / 2.0 on the vent plate (0.1 mm
   too wide; cause not investigated, §2.5 item 3); ridge beside a marker site (`saddle_markers`
   M4, open); passes with the object set but no Plane Cut lose Align's table veto (open); marker
   cut-out thresholds and the meshers' thresholds are tuned on synthetic data only (open);
   Isolate Object keeps only the boss of `plate_screws_bosses_ribs` lying on a table (§2.5; the
   table-isolate reports changed the fragment join, not this scene).

### 2.8 After the server-side chains of 2026-11-29

Four agent-pool chains (build → code review [+ measurement re-check] → fix → re-review), reports
`docs/reports/2026-11-29-{solid-tilt,relief,align-all,clean-isolation}.md`. Checked locally on
2026-11-30 on the three real Revo scans and in the app (numbers and images outside the repo:
`E:\Claude\eval\chains-check\`). **All four are merged into `dev`**: relief and align-all on
2026-11-30, solid-tilt and clean-iso on 2026-12-01 as one squash commit each. The 2026-12-02
align-consistency work is in §2.9.

1. **Reconstruct fine relief (merged).** Synthetic: emboss / engraving kept 42 / 21 % → 97 / 85 %,
   boundary loops 546 → 547. Real shell, app path: the laser lattice does not come back (window
   0.014 / 0.039 mm outside one existing pit, unchanged), boss B recess 0.47 → 2.07 mm (raw 2.1),
   roughness weighted by edge length 1.31° → 1.36° (unweighted 1.41° → 1.86°: the new edge
   refinement adds short edges). Open: boss B comes out 0.2-0.3 mm too tall (2.85 → 3.09 mm, raw
   2.78) with a new terrace ring; rim loops under 2 mm 56 → 61 (`mesh_project` part loops
   121 → 138); the S1-M36 sticker opening edge is jagged; `mesh_project`'s inner plain window
   creased (mean dihedral 0.67° → 1.00°); triangles +6.6 %; synthetic `shell_on_rim` hole 1
   3.227 → 3.369 mm (truth 3.2), beads at rims 8 → 12 features. `refine_levels` (default 2)
   should be judged on its own.
2. **Align All ambiguity (merged).** Real scans: poses, verdicts and merge identical, no pass
   flagged. The UI faults seen on screen are fixed by `agent/align-ui` (2026-11-30, local,
   merged): an accepted ambiguous or alternative placement stays a guess (`PlacementDoubt` on
   `AlignState::Aligned`, saved as the optional pass field `placement_doubt` with its pose; verdict
   never Good, amber dot and rows, "Placed by a guess" line; Point Pairs, a clear Align Pass result
   or Make Reference decide it, Refine All keeps it), for Align All and Align Pass; Align All that
   places nothing keeps its card with the rejected pairs; pass names on their own line
   (`kit::item_heading`, `kit::status_row`); wording. Still open:
   - an accepted Align Pass result that the reverse check contradicted (Poor) or whose directions
     disagree reads by its fit alone after Accept (the check is not saved; pre-existing). The
     reverse-ICP "Both ways" row itself now says it was checked by reverse ICP
     (2026-12-02 integration review fixes);
   - with three passes a pass row's "Ambiguous (100 %)" (worst pair on its route) can sit next to
     its own "Placement · 77 %"; "Alternative placement (100 % of the best)" reads oddly; a
     rejected pair still shows an amber Ambiguous sub-line; "rejected, not connected to the
     reference" for a pair that may fit well; the amber dot is the same for "Not aligned" and a
     guess; Selected pass "Size" is measured in project axes;
   - align library: on the turned-over plates neither offered placement is right (the plate's
     98 % rival hardly overlaps), so Next Placement switches between two wrong poses (Align All
     keeps one rival per pass, Align Pass up to 8); Align Pass 81 % vs Align All 84 % for the
     same pair; on `main` flat_vents at default isolation places nothing in Align All (the
     clean-iso branch placed it at 84 %; not re-measured since clean-iso was merged). The
     2026-12-02 align-consistency work changed the direction check but not these: §2.9 item 1.
3. **Make Solid tilt between passes (merged 2026-12-01 as one squash commit after two fix chains).**
   `equalise_offsets` fits tilt and depth bias per scan, checks every pair after each round, limits
   the lever arm, and falls back to the old offset-only shift when the full correction is refused.
   Real Revo scans: genus 10, 1 component, 0/0 after repair, wall 3.018 mm, the same solid as
   before (round 1 without the fallback: genus 17; the first build: 22). **Open:** on the real
   part the tilt itself is never applied (S2 refused by the pair check, S3 by the 0.4 mm
   translation cap, its 0.41 mm lying across the overlap); only the offset-only fallback acts there.
   Synthetic: 5 multi-pass scenes better, none worse; Make Solid about 9 % slower. Since 2026-12-01 the app
   passes its reference pass as `anchor_scan` and lists the corrections in the Mesh card (Offsets).
   Reports `docs/reports/2026-11-30-fix-solid-tilt.md`, `2026-11-30-fix-solid-tilt-2.md`.
4. **Automatic isolation (merged 2026-11-30 as one squash commit, fix chain
   `agent/j-20261130-105702-4f8b`).** `OnlyThePlane` no longer depends on clutter: a plane keeping
   < 30 % is unsure only when its band lies mostly under the kept piece's convex hull
   (`PlaneEvidence::outside_share`, line 0.75); unsure `OnlyThePlane` / `PlateEdge` with < 50 % kept
   keeps the whole pass by default (`whole_by_default`). Real raw scans: S2 no longer flagged
   (outside share 0.915), S1-S3 masks byte-identical to before. Synthetic: `perforated_grille`
   part-only pass goes into Merge whole, 0 of 33 raw passes flagged, Plane Cut 16 of 16. Open: the
   thresholds (0.75, 30 %, 50 %) come from synthetic scenes plus S1-S3; one small feature or one
   thin rib on a large plate is taken as a part on a table (the red preview shows the cut); raw
   passes of plates lying on a table keep the table; `PlateEdge` with the whole-pass default is only
   unit-tested; report `docs/reports/2026-11-30-fix-clean-iso.md`.

### 2.9 After the 2026-12-01/02 chains and the 2026-12-03 jobs

Status 2026-12-03. Sources: the reports named in each item. All branches are merged on this
branch; the run that integrated them is
[2026-12-02-integration.md](reports/2026-12-02-integration.md) (workspace 858 passed at that
point; later merges raised it, see the latest report's test counts).

1. **Alignment after the consistency fix** ([align-consistency](reports/2026-12-02-align-consistency.md)).
   Align All no longer rejects a correct pose because an unseeded reverse search failed; the
   seeded reverse ICP confirms it. Open:
   - **done 2026-12-03:** the placed S1 after the trimmed-rim cases used to be **1.2-1.9 mm from
     the marker fit** and shown Good. Align All now re-fits every free placed pass against the
     union of the others (`scancraft_align::refit_weak_placements`, shared by the app and the
     real-data harness): a pass the union moves more than 1.2 mm RMS and that fits at least as
     well is moved, flagged "held weakly" (never Good, warning dot, status line, saved with the
     placement). On the real trimmed S1 the marker offset went 1.736 -> 0.756 mm
     ([align-rim-slide](reports/2026-12-03-align-rim-slide.md), verification fixes). Still open:
     the 1.2 mm limit is fixed (not scaled by the pass), a wrong member that scores Fair stays in
     the others' unions (the second round undoes most of it, the pass stays flagged), and the
     false-positive check over the synthetic scenes (ignored test, `SCANCRAFT_SYNTH_DATA`) has
     only 4 correct placements to judge by (0 flagged) on the 14 multi-pass scenes;
   - **done 2026-12-03:** Align Pass's "Both ways" row used the seeded check but was not saved
     after Accept; it is now saved with the placement
     ([ui-round-4](reports/2026-12-03-ui-round-4.md)). Align Pass shows Good where it showed
     Uncertain for such a pair, because the seeded check confirms it (kept);
   - the probe's Clean emulation isolates before cleaning while the app cleans the imported pass
     and isolates at Align, so outlier counts differ a little (the failure mode is the same);
   - `VoxelFilter`'s order is per process; a reproducibility bug found on the way is fixed with a
     unit test.
2. **Make Solid's holes and rim tunnels** ([solid-holes](reports/2026-12-01-solid-holes.md),
   [rim-slits](reports/2026-12-02-rim-slits.md),
   [rim-slits-2](reports/2026-12-02-rim-slits-2.md)). Open:
   - the bracket screw holes are closed by the Poisson solve, not the filler; keeping them open
     needs synthetic bore-wall points plus a guard against turning one-sided data gaps into
     tunnels, or a per-pair fill decision;
   - genus 10 is mostly made by the solve from the raw data (8 with `HOLES=0`). The handle
     surgery ("Close tunnels", app option) is **off by default** (user decision 2026-12-03: it also
     closes real holes scanned from one side, 5 of 12 plate variants in the through-hole sweep, and
     nothing in the data tells them apart; automatic steps must leave the user the choice). Attempts are
     local (5-7 s on these three scans, was 32-38 s), caps are the hole filler's Liepa
     triangulation checked against the surface instead of a fan, and a cut is kept only when the
     removed surface is at most 30 % measured (the real
     invented tunnels are 0.12-0.25, a one-sided through-hole 0.34). On the real shell it reaches
     **genus 4**. Limits: the guard is calibrated on these scans and the synthetic one-sided
     scenes, and the through-hole sweep shows it closing real one-sided holes on ordinary plates
     (5 of 12 variants: the reason it is off by default);
     one synthetic join scene (`cut_join_shell`) gets a worse distance metric (0.40 -> 1.61 mm
     at the 99th percentile) although its genus improves; a loop over 200 edges (a very small
     solve cell) refuses the cut; a cap can still fold on a ragged non-planar loop (or the two
     mouths' caps cross), which the finish stage's relaxer removes (0 after repair) — refusing
     such cuts would lose four of the five tunnels;
   - five handles remain with the surgery on; three are visible only at patch radii 8-12 mm.
3. **Choosing holes to fill / keep open** ([hole-select](reports/2026-12-02-hole-select.md)).
   Fill Holes has a hole picker (card list, viewport outlines, size labels) and Make Solid has
   Keep Open places, saved with the pass. Open: the "brush" is a click-to-toggle selection, not a
   painted mask; Make Solid's cut is symmetric along the site normal; the radius estimated from
   the points is the visible gap (1.7 mm at the bracket hole for a ~2.6 mm screw); kept sites
   live in the project frame and a later single-pass clean/re-align leaves them where they were
   (refused loudly by the status); not seen in a window.
4. **Isolation and Plane Cut follow-ups** ([table-tilt](reports/2026-12-01-table-tilt.md),
   [table-isolate](reports/2026-12-01-table-isolate.md),
   [table-isolate fix](reports/2026-12-02-table-isolate-fix.md),
   [integration review fixes](reports/2026-12-02-integration-review-fixes.md) §4). Open: on S2,
   847 points kept beyond the import isolation come from disconnected upper-shell patches within
   `join_gap_mm` 6 mm; floating clutter that stays entirely above the cut band and within the
   join gap still joins; the band is a hard 1.0 mm threshold; a thin flat object lying at the cut
   cannot be told from table residue; a turntable with a 10-15 mm desk ring is refused (20 mm and
   5 mm accepted — pinned as a trade-off, and the grid start loses only the desk's own surface);
   the safety net's body share is 17-32 % for turntables and 78 % for the tapered body it targets.
5. **Evaluation coverage and the scanner guide** ([eval-coverage](reports/2026-12-03-eval-coverage.md),
   [scanner guide](reports/2026-12-03-scanner-guide.md)). New: Plane Cut join scenes
   (`cut_join_shell`, `cut_join_table`; `synth_plane_cut` 16 → 18 passes) and the Align All
   direction-check scenes plus a trimmed-rim real-data test, so the paths the integration added
   are visible in the chain's numbers. The guide's own limits: the conformance kit cannot judge
   geometry (phase 2's flat-target RMS stays mandatory), `pause_quiet` may need raising on
   buffered hardware, `declared_modes` starts real emitters (`--skip-modes`/`--gentle` first),
   the kit's stop/disconnect checks are host actions that previously wedged the POP 4, and the
   template's recording format has no decoder in `replay.rs` yet. No real third-party driver was
   written, so the phase estimates are from the POP 4 history.
6. **Small residues from the 2026-12-01/02 reports** (not blockers):
   - [app-processing](reports/2026-12-01-app-processing.md): the Mesh card's Offsets section was
     not seen on a screen; Merge names a whole-taken pass only when the merge's own mask shows
     points removed.
   - [scan-capture](reports/2026-12-01-scan-capture.md): simulator and headless app tests only (no
     scanner); a panicking scan worker poisons the pass's tracker mutex and its capture files are
     not written once more; an early-stopped start can leave an empty `pass-<n>/raw.bin` in the
     staging folder (skipped for the next pass id, not cleaned); after a device error the app sends
     Stop, but a media server that no longer answers still needs the `sync`+`reboot` recovery.
   - [eval-speed](reports/2026-11-30-eval-speed.md): the speed-up is 1.3x, not 6x (a scene already
     uses Rayon; more processes only fill the serial gaps); `--jobs auto` uses the CPU count on
     Windows (the memory limit is Linux-only); a run still pays the cold build; a save in the
     instant after Stop could miss the last capture-log row (harmless, every later write and save
     sees it).

### 2.10 Align flips one of the scraper scans by 180° (user, 2026-12-08) — fixed on the isolated part

The scraper was turned over between R1 and R2. They share only the edges. Align used to
fold the back onto the front, 179° off and Good. R3 sees both faces and gives the reference
for this test. The markers stayed on the turntable when the part moved.

- **2026-12-22** — Align now tries the turned-over placement and compares outlines and
  free space ([report](reports/2026-12-22-align-flip.md)). On the isolated part R2 on R1
  came within 0.27° and 0.15 mm. The [manual Flip tool](reports/2026-12-22-manual-align-tools.md)
  is also built. See §4.14 for the other hand tools.
- **Still open** — A leftover turntable can dominate the fit. Clean the scans first.
  Find Table missed R1's turntable after the table was cut away. Pick Surface found it.
  Hand tools ([report](reports/2026-12-22-manual-align-tools.md) §12): a drifted Move / Turn fit on a
  bare perforated plate can still read Good, folds can hide in noise, and Flip is slow on large passes.
  Since 2026-12-31 ([report](reports/2026-12-31-fix-app.md)) a turn of 45° or more typed into Move /
  Turn has the old placement as a rival, and a weak hold stays while a hand fit ends within 20° / 25 mm
  (also in Two Sides). **To measure on real passes:** right half turns that now read Ambiguous, the time
  of Apply, and amber on passes moved onto the right place.
- **Half turns of nearly symmetric parts, 2026-12-30** ([report](reports/2026-12-29-align-honest.md), branch
  `agent/align-honest`): when each pass misses one end, the part turned by 180 degrees can overlap more than
  the right placement and read Good. A Good rival that fits the shared surface as closely now makes the
  result ambiguous. Over 960 simulated cases wrong and Good falls 16 -> 10, right and Good 203 -> 201. On the 480
  cases the rule had never seen it catches only 1 of 9. **Open:** the search mostly does not find the right
  placement there: it would have to try the half turn moved along the part by the length of the missing end.
- **Turned placements moved along the part, 2026-12-31** ([report](reports/2026-12-31-align-missing-end.md)):
  built, and **off by default** (`RobustConfig::moved_turns`); with it off nothing changed. The reason above
  is only part of the fault. With it on, the right placement is proposed for 8 of the nine wrong-and-Good
  cases (before 5) but comes first in 1: score grows with overlap, so the judgement keeps the wrong one.
  Twelve turned-over parts with one end missing fail before and after (0 of 12): they fold face onto face,
  with or without the missing end. Switched on, 18 right results of the sweep lose their Good, 8 become wrong,
  and Align All puts one raw scraper scan 178 degrees over and calls it Good. **Open:** the judgement, not the
  search: count openings against a placement for one face too, not only through a wall.

- **Keyframe free space, 2027-01-01** ([measurement](reports/2027-01-01-align-sees-through.md)).
  With the original cameras and a measured table, five of the eight wrong winners of the nine
  with moved turns have **zero** points seen through by two cameras at 0.5 mm margin.
  Four have none even with one camera. On the twelve, the folds often contradict the views,
  but other wrong placements can survive with more overlap than the right one. A clean
  free-space test cannot settle a half turn. The diagnostic is in `align_honest through`.
  No change to the judge or the app. Moved turns stay off.

**2026-12-25, Align All's tree order and verdicts** ([report](reports/2026-12-25-align-contested.md)):
the wrong Good has two causes, both now acted on in `scancraft-align`. (a) The tree took an overlap
confirmed only by the seeded reverse ICP before a wall pair found in both directions; the order now
follows the confirmation evidence and the cycle rule throws out the weaker-evidence pair — the
thin-dome case passes on Linux too (pass 2 at 0.30 deg / 0.84 mm instead of 1.27 deg / 7.12 mm Good).
(b) A pass placed through a pair that was not itself Good is a guess, never Good
(`GraphResult::uncertain`), and a pass contradicted by a Good confirmed pair rejected as a cycle is
`contested`, never Good, with the sentence "Another pair of scans says this pass lies elsewhere".
In that report’s scraper run with the new isolation, the 179 deg placement still happened (no pair finds the right pose — the
turntable disc makes the flip fit well), but it now reads as a guess instead of Good; on the synthetic
catalogue the one wrong-and-Good pass (a 180 deg flip) is fixed and no right placement loses its Good.
Pooled over the catalogue, 40 new dome/tray scenes and the scraper rows, wrong-and-Good falls 11 to 8
(the 8 that remain are symmetric-scene flips whose own pairs read Good) and 2 of 35 right placements
lose their Good — over the 2 % the request wanted, so rule (c) ships in its own-edge form (an
inheriting variant measured twice the cost and caught nothing extra); the report §3 states the miss.
Open: the pair search itself still does not find the right pose on those rows, and
`reverse_icp_may_confirm` still lets a seeded local ICP confirm a pair the unseeded reverse search
contradicts (rim-only placements rely on it) — observed, not changed.

### 2.11 Meshing on real ScanCraft recordings (2026-12-23, reviewed 2026-12-24)

Seven private recordings, the published Revo sets and the synthetic catalogue, `dev`'s mesher against
the fixes for ScanCraft's own scan noise
([report](reports/2026-12-23-mesh-own-recordings.md), numbers in its section 9).

- **Fixed:**
  - Merge's statistical outlier filter (`crates/scancraft-align/src/merge.rs`) keeps faces whose points
    lie further apart than the rest of the part, whichever way they look and however small their share
    of the cloud is (`own_laser_box` Reconstruct `lost 1.49 % -> 0.03 %`, `holes 341 -> 51 mm²`).
  - Reconstruct no longer goes down in pits to laser strays 0.5-1 mm behind a rough surface
    (`hangs_off_a_sheet` in `crates/scancraft-mesh/src/implicit.rs`).
  - Reconstruct's support radius follows the noise only up to `MAX_SUPPORT_REACH` = 2.1 times the radius
    the point spacing asks for; without a limit it flattened a dense, rough Full-field scan.
- **Still open:**
  - Merge deletes sparse faces of fewer than about 100 points when the cloud is not sparse in that whole
    direction, and it now **keeps loose sheets of strays** of that size (nothing in the points tells
    them from a face): Clean has to remove them. A message that names separate pieces would help.
  - `apps/scancraft/src/removal.rs::outlier_flags` (Remove Outliers) still has the plain limit without
    the rule for sparse faces, so on a merged model it marks faces Merge has kept. It needs normals.
  - Full-field scans in Reconstruct: about 30 pits stay on flat faces, and a fringe less than 1.5 mm wide
    at open rims has no points under it (`76 -> 370 mm²` of mesh on one scan). Make Solid shows faint
    outlines on flat faces there; not looked into.
    **Causes measured 2026-12-29** ([report](reports/2026-12-29-mesh-pits.md)): the pits are
    `Field::free_space` opening the surface down to small clusters of tilted points 0.5-2.5 mm behind a
    flat face (on the new `own_ff_flat_fine` 12 such points cause all four pits over 0.4 mm); the fringe
    is the corner-knownness band (1.5 spacings, twice that on a sparse face) continued past the last
    points at an open rim. New scenes `own_ff_flat`, `own_ff_flat_quiet`, `own_ff_flat_fine` and the tool
    `synth_pits` reproduce and count both. **Pits on flat faces: partly fixed on `agent/mesh-pits`** (not
    merged): points under a sheet that carries on in front of them are no wall (`Field::sheet_goes_on`). No pit
    over 0.4 mm stays on `own_ff_flat_fine`, and `perforated_grille` keeps its 258 probes; on two rough
    Full-field recordings 31 -> 19 and 32 -> 21 pits stay, with half the open edges. **The fringe is partly
    fixed on `agent/mesh-rims`** (not merged, on top of `agent/mesh-pits`, [report](reports/2026-12-30-mesh-rims.md)): the part of
    it that curls under is cut off (`SurfaceConfig::peel_rims`; patches facing away from the scan 259 -> 119 on twelve real
    scans, no scanned surface lost, a third less invented surface on 56 scenes). Pits at the foot of steps and bosses (`own_ff_box`, `own_ff_plate`) have another cause and stay.
  - A Full-field scan with little noise has more small pits than with `dev` (over 0.5 mm²: 17 -> 35).
    2026-12-29: **not reproduced** — a plain plate with the same little-noise frame model
    (`own_ff_flat_quiet`) has no pit, so the real scan has something there the simulator does not model;
    the flat-face pits themselves are reproduced on `own_ff_flat_fine` (17 pits, deepest 2.53 mm).
    The guard of `agent/mesh-pits` changes nothing there (35 -> 34): 26 of the 34 are no pits but skin that curls under at long
    open rims, part of the fringe. Cut off on `agent/mesh-rims`: 34 -> 3.
  - (Done 2026-12-31: the largest opening of every separate piece stays open.) Fill Holes closes the outer border of a small loose piece by default ("Keep the largest opening" leaves out only
    the longest loop of the whole mesh, `HolePreview::size_choice`, `HoleFiller::fill`). Reconstruct leaves more such pieces
    since `agent/mesh-rims` (58 -> 95 on twelve scans). Leave out the longest loop of every piece.
  - `own_laser_dome_strays`: Make Solid lies 0.03 mm too far in where strays face the way the surface does
    (0.004 mm out without them).
  - `scraper` keeps detached turntable/table scraps beside the part in isolation (`comp 6 / 5`).

## 3. Found by the user in the app

### 3.1 New Project throws away the open project without asking

**Done 2026-11-25** (`apps/scancraft/src/app_tabs.rs`). Projects open as tabs (name, unsaved dot,
×); switching waits until nothing runs; history is per tab; New Project opens a new tab, Open
Project a new tab unless the current one is empty; closing/quit asks Save / Discard / Cancel and
Save All saves every changed tab; Add Project works from another open tab; previews do not mark
a project changed. Tests: `new_project_opens_a_tab_and_keeps_the_open_one`,
`closing_a_tab_with_unsaved_changes_asks_first`, `save_and_close_closes_only_after_saving`,
`tabs_cannot_switch_while_a_job_runs`, `previews_do_not_mark_the_project_changed`.

### 3.2 Confirm / Apply buttons are not in a consistent place

**Done 2026-11-25** (`crates/scancraft-ui/src/kit`). One button rule: `Button::Danger` for
destructive commands, `Actions` + `action_row` / `dialog_footer` put the primary at the right
edge, Cancel to its left; `confirm_modal`, `menu_item` (every disabled entry says why),
`close_button`, `note_with_tip`; wording glossary in `docs/architecture/ui-wording.md`; every
disabled ribbon/app-bar button shows its reason; the tab strip ellipsises and has an overflow
menu. New `--auto` steps for screenshots (`tool:`, `closetool`, `size:`, `rename:`, `askquit`,
`selectnode:`, `rclick:`, `hover:`). Remaining: the camera-controls Reset link stays inline.

### 3.3 History timeline for Undo / Redo

**Done 2026-11-25.** Layers share points, mesh and GPU copies (`Arc`), so a step stores only what
it replaced; the history is bounded by 2 GiB of geometry and 200 steps. The History button opens
a timeline (`ui_history.rs`): every step with its age, current position highlighted, click to
jump (one restore); alignment/transform changes are listed, view changes are not. 2026-12-01:
a history jump keeps the view (`model::tests::the_timeline_keeps_the_view_of_each_state`).
2026-12-31 (`reports/2026-12-31-fix-undo.md`): a full history says when Undo no longer reaches a
Track Again or Check Pass, and Continue, Undo and Restore keep the frames of different scan starts
apart. Open: frames restored after a false still-background alarm have no colour pictures; the
Browser offers Restore also where it will be refused; not tried on a scanner or in the window.

### 3.4 Live AI masking in Scan stage — real GPU run, pose warp, `live_mask.bin` replay, and UI workflow done (2026-12-06)

Follow-up `agent/ai-live-mask` (`docs/reports/2026-12-06-ai-live-mask.md`) closed the main open items from `c1b2b15` (measured on `AMD Radeon(TM) 890M Graphics`, DirectML 1.15.4 + ORT 1.24.4):

- **`live_mask.bin` + deterministic replay: done.** Optional `pass-<id>/live_mask.bin` (`SCLMASK\0` v1) stores prompts, byte-RLE SAM masks, and per-frame gate decisions (`Hold`/`Masked`/`TrackOnly` + `erode_px`), saved/packed as `Item::Core` without changing project format versions, and replayed through the same pose-warped `gate` in `--replay-pass` (`an_ai_masked_simulator_pass_records_live_masks_and_replays_identically`: `< 0.05 mm`, `state_differs == 0`).
- **Real SAM 2.1 GPU run + `--auto` UI check: done.** Exercised via real-GPU benchmarks and `--release` `--auto` screenshots (`liveai`, `liveclick`, preview, capture, `aisegment`, `aipack`).
- **Motion following + edge erosion + Turntable fix: done.** Fixed `cuts_depth` for `TurntableContinuous`/`TurntableStep` + `FullFieldHd`; warped masks via `pose_history` + `mask_depth` Z-buffer occlusion check (`z > z_m + 15 mm` rejected); separable `O(W*H)` age erosion (`"Trim mask edge when lagging"` toggle); time-based `MAX_MASK_LAG_MS = 800` ms; inset automatically switches to `Colour`, maps clicks to the displayed frame (`recent_rgb` ring buffer), and displays ms/f + mask age. `1024-fp32` reached `0.0%` background leak across all 7 simulator scenarios (`still`, `orbit15`/`pop4`, `turntable`); `512-mem2-fp16` reached `110–121 ms/f` with `0.0%` leak on all Vase scenarios.

**Still open:**
- Real POP 4 hardware capture with the colour camera enabled (tested on `Virtual Pro 3D` and recorded `ai-desk-scene`).
- Host-depth modes (VCSEL / Hybrid / laser lines) still hold `NoDepth`; design documented in `docs/reports/2026-12-06-ai-live-mask.md` §4.2.

### 3.5 UI cleanup pass (after the 2026-12-01 test session; status 2026-12-03)

The user collects on-screen problems while testing the 0.3.0 build; the GUI checks of 2026-12-01
found these (screenshots outside the repo: `E:\Claude\eval\gui-pass\shots`, `E:\Claude\eval\integ\shots`).
Status 2026-12-03 after [UI round](reports/2026-12-01-ui-round.md),
[round 2](reports/2026-12-01-ui-round-2.md) and
[round 3](reports/2026-12-03-ui-round-3.md):

- **Done 2026-12-01:** slider track/value lengths line up (`kit::slider` reserves a shared
  "0000.00 mm" sample; ui-round item 9); long labels wrap (`kit::checkbox`), the Export path
  field gets the row's width, and Make Solid's marker option wraps; the status line after Make
  Solid wraps and grows; the export path carries a full-path tooltip; Save Project is a centred
  modal; a short tool card keeps its height.
- **Done 2026-12-02:** the app icon is the laser-scanned cube suite (`packaging/icons/`,
  `scancraft.ico`/`.png`, window icon and app-bar mark).
- **Done 2026-12-03:** Setup can close a running ScanCraft (`WM_QUERYENDSESSION` answered; the
  refused close wakes the loop; a quit-without-saving waits for a running capture's normal stop);
  this is compile-checked for Windows but not run there.
- **Done 2026-12-06 (on Windows, branch `agent/ui-residues`):** [`2026-12-06-ui-residues-flaky.md`](reports/2026-12-06-ui-residues-flaky.md)
  - Fixed load-flaky lock/recovery tests (`dead_pid()` replaced by `NEVER_A_PID` and kept `process_started_ms`; `liveness_from` maps unreadable live start times to `Unknown`; 20/20 under load).
  - Exact reopen of scanned passes (`views.bin` persists quantised `FreeSpaceView`, registration sample and adapted `coarse_voxels`; live fusion fuses quantised surfels; `ObjectMask` v4 keys captured passes by keyframe identity with nearest-neighbour label transfer and key-checked `Object` row). Older projects without `views.bin` still open and rebuild cleanly. Both reopen/continue tests pass 20/20 under concurrent workspace load (`< 0.05 mm` and `reloaded_fused == live_fused`).
  - Verified all remaining UI round 4 / §3.5 items in Windows `--auto` windows (`revo-shell-v1` 3-pass Align All `"composed via ..."`, `Plane Cut` at `1600x1000` & `1280x720`, History, bundle tab, Selected pass rows, and Radeon 890M GPU frame times for `Remove Outliers`: `17.68 ms/f` / `56.6 fps` on 683k points).
  - Fixed the Plane Cut `"Deletes"` row to use growing `kit::status_row`, renamed the capture-details `"Captured with"` row to `"Software"`, and let tabs expand beyond `220 pt` into free strip room (`tab_widths` in `ui_shell.rs`, verified on `"Shell part outside long bundle name"` without ellipsis).
- **Open, from the user's test day 2026-12-10 (for the next batch of changes):**
  - The Inno Setup installer window opens behind other windows; the user has to bring it to the
    front by hand.
  - ScanCraft opens in a normal window; it should start maximised (keep a size the user chose
    later if the window state gets saved).
  - The Camera View width is not saved between sessions (2026-12-10 Camera View change).
- **Open, from the user's Cross Lines + Marker scan 2026-12-15 (for the Scan stage UI rework):**
  - **Done 2026-12-16** ([`2026-12-16-marker-candidates-ui.md`](reports/2026-12-16-marker-candidates-ui.md)):
    the grey circles are hidden by default; **Display options > Show marker candidates** (saved in
    `settings.json`, `--auto` step `candidates[:on|off]`) draws them again. Drawing only: the
    legend's "N seen", status lines and capture files are unchanged. The original report:
    The camera view constantly shows grey circles: blobs the marker detector finds in the image
    but that never become markers (`OverlayKind::Detected`, drawn as grey outlines by
    `ui_viewport.rs::paint_marker_dots`). On a sprayed part with the laser lines they are mostly
    not markers at all, so to the user they are only noise. Show only what tracking uses
    (green) and, if useful, triangulated markers (amber); drop the detected-only circles from the
    preview, or keep them behind a diagnostics switch. Not urgent; do it with the Scan stage UI
    rework. Related: false marker-map entries on the part in the same scan (diagnosis running
    2026-12-15).

### 3.6 False marker-map entries from laser lines on the part (user scan 2026-12-15) - detector fix implemented, off by default (2026-12-17)

**2026-12-17 local check on the private recordings (outputs outside the repo,
`scancraft-eval/release-0.4/`):** replays with the rules off and on, compared with the diagnosis's
reference run that drops every on-part detection: bottom pass 5 frames > 2 mm off 115 -> 10 (the
fix works); bottom pass 6 7 -> 6 (no change); **top pass 3 7 -> 32, up to 17 mm** (worse). The top
pass has no on-part entries to remove, but the rules reject 1205 bright (peak >= 150) round
(>= 0.75) candidates there, mostly `line-crossing` / `line-arms`: real stickers crossed by a laser
line. So `marker_line_pieces_default` is false until the crossing rules keep a round sticker under
a line; `SCANCRAFT_MARKER_LINE_PIECES=on` turns them on for new passes. Next: make `line-crossing` /
`line-arms` spare candidates that are round and bright apart from the line, rerun the three passes.

Cross Lines + Marker, Dark preset, a sprayed thin metal shell with **no markers on the part** (all
on blocks around it). The bottom passes' maps still held 26 / 13 entries on the part (the top
pass none). Diagnosed locally on the private recording (tools and images outside the repo,
branch `agent/marker-diag`, not pushed):
- **Rim row (most entries):** every laser line crossing the ~1 mm step along the part's rolled
  rim leaves a short, widened line piece (peak 56-111 vs 162-255 for real stickers, 2-3.6 mm).
  It survives `remove_thin_lines` (`scancraft-markers/src/detect.rs`: too short for a line, too
  wide for the 7x7 opening), triangulates onto the real surface and is promoted after 5 sightings.
  One blob per line, so a comb along the edge that slides 1.4-2.8 mm per frame with the scanner;
  map entries stay >= `merge_mm` (5 mm) apart and differ between passes. Not spray gaps.
- **Glue lumps (owner's glue, real geometry):** the line segment on top of a 3-4 mm lump, offset
  from the base line, is taken for a 5-7 mm marker.
- One flat lighter patch (thin spray, residue or a glue film: open).
- **Impact:** about 97 frames of one pass placed 4 mm (median, up to 21 mm) wrong, mostly sliding
  along the surface (part surface accuracy unchanged); the other pass 5 frames. Not the cause of
  that pass's lost frames (few real markers in view) and not the cause of the project's
  alignment failure (thin wall, open-issues 4.14 / thin-wall report).
- **Fix implemented (2026-12-16, [report](reports/2026-12-16-marker-line-pieces.md), first build
  `agent/j-20261216-145835-7bbc`, review round `agent/j-20261216-161942-bc6a`):** rules in the
  marker detector (`crates/scancraft-markers/src/detect.rs`), **on only for Cross Lines + Dark**
  (`MarkerTrackerConfig::cross_lines_dark()`, where they were diagnosed). General / Reflective /
  Outdoor / Single Line / Parallel Lines and every rectified mode detect exactly as before (pinned
  by `tests/line_pieces_off_pinned.rs` against the detector of commit `99cef95`).
  - **Line-piece continuation rule (A):** a candidate whose bright region continues outward as a
    narrow laser ridge (or lies on a found line) is rejected unless it is `on_line_peak_margin`
    (45) above that line, or saturated and wide.
  - **Image line level rule (B):** peak >= `min(line level + line_peak_margin (50), line_peak_ceiling (150))`.
  - **Round-with-dark-ring rescue (never rejects):** a candidate the rules above reject is kept
    when it is round (minor/major >= 0.7), has a dark ring all round and is >= 1.3x the local line
    level. All margins are `DetectorConfig` / `MarkerTrackerConfig::raw_*` fields; the numbers are
    the owner's to tune (below).
  - **Versioned:** optional pass field `marker_line_pieces` (new Cross Lines + Dark passes have it;
    older passes do not and continue, rebuild and replay with the old detector), per session in
    `capture.json` (`settings.marker_line_pieces`: enabled, every parameter, the environment value).
    `--replay-pass` uses the session's own setting.
  - **A/B switch `SCANCRAFT_MARKER_LINE_PIECES`** (read once per process): `keep` = rules off for
    everything, `on` = rules on for Cross Lines + Dark passes captured without them (old
    recordings), unset = the pass's own setting.
  - Synthetic tests: rim steps, glue-lump segments and curved arcs rejected; real stickers (3-6 mm,
    162-255, crossed, at the edge, 60/75 degrees) kept at the same centre; small (1.5-2 mm), blurred
    and dim (120-165) stickers with soft halos next to lines of 85-160, crossed and not
    (`small_dim_round_stickers_are_kept_next_to_lines_crossed_or_not`). Limits and numbers in the
    report (a sticker under ~1.3x the lines cannot be told from a line piece; 1.5-2 mm stickers
    with a line through them are weak in the old detector too).
- **To check locally by the owner on the 9 private recordings:** run
  `cargo run --release -p scancraft --example marker_line_pieces_replay -- <pass dir> --csv out.csv`
  (per frame: the line level, accepted markers with peak / size / roundness / ring, candidates each
  rule rejected, round-rule rescues and the old detections the new rules lost) and
  `marker_map_replay` for the map entries.
  - The false map entries `26 / 13` and wrong-pose frames `~97 / 5` should drop; check the flat
    lighter patch.
  - **No real marker lost or delayed**: look at the `LOST` lines and at the lowest accepted peaks;
    take the margins from the measured line levels (the summary prints their distribution) and tune
    with `--line-margin`, `--ceiling`, `--on-line-margin`, `--round-ratio`, `--roundness`, `--ring`.
  - Whether the General / Single Line recordings need rules of their own (none now) is open until
    a measured General recording exists.
  - Still open: Make Solid must not flatten real glue geometry if any non-line patch still enters
    a map; grey detected-only preview circles (§3.5).

## 4. Planned for later

### 4.1 A real project file that opens with a double-click (user, 2026-11-26) — done (steps 1 and 2)

**Done 2026-11-26/27; not tried by a real double-click.** A project is a folder with
`<name>.scancraft` (older `project.json` folders still open) or one `.scancraftz` bundle (ZIP64,
stored entries, SHA-256 manifest) that the app unpacks into a working folder while its tab is
open and writes back on Save. Open Project takes either; the Save card saves as a folder or a
bundle and moves the tab; a project is locked while open (another PC asks Take Over / Open
Read-Only; a bundle changed behind the app asks Save Anyway / Save As…); working folders left by
a crash are offered for recovery; `scancraft.exe <path>` opens a project and a second start hands
it to the running app (one app per user, so two apps never stream). Unknown project-file fields
are kept; paths outside the project folder are refused; raw recordings and the fields of later
versions survive a read-only copy and a save elsewhere. Bundle contents and the working-folder
root are kept in `%LOCALAPPDATA%\ScanCraft\settings.json`. The old PowerShell installer
registered both types (replaced by the Inno Setup installer on 2026-12-01). Layout and decisions:
[architecture/scan-sessions.md](architecture/scan-sessions.md) §8; the step 1/2 status notes and
the 2026-11-26/27 review fixes are in git history and the session log.

**Not done:** lazy extraction (a bundle is fully unpacked at disk speed); a real Settings window
(the bundle options live in the Save card); Take Over when *saving* into a folder or bundle
another PC holds (it is refused naming the holder; Save As works); a real double-click test of
the single-instance hand-over and the file association; an Explorer thumbnail; >65 535 entries
and a >4 GiB bundle on a real disk (a 4 GiB entry is tested in memory only).

### 4.2 Capture records: what a scanned pass keeps for later tests (2026-11-28) — done, gaps listed

**Done 2026-11-28** (merged; layout [scan-sessions.md](architecture/scan-sessions.md) §8, replay
[HANDOFF.md](HANDOFF.md) §4). Every pass recorded with a real scanner keeps its raw wire streams
(`raw.bin`, `raw_rgb.bin`), `capture.json` (build + commit, device with a serial hash, settings,
setup commands, counts, turntable region), `tracking.csv`, `calibration/` (serial blanked),
project notes, processing parameters and history. `--replay-pass` reproduces the live poses
(< 0.0001 mm on the simulator and a POP 4 recording). Proven on the simulator and a POP 4
Full-field recording; the 2026-12-01 [scan-capture report](reports/2026-12-01-scan-capture.md)
made a save wait for the scan worker and ended a capture on a device error.

Still not recorded, and why:
- **IMU samples between frames**: only the sample delivered with each frame (`tracking.csv`);
  firmware v5.3.99 reports the IMU off, so there is nothing to record today.
- **Same Position seeds**: a seeded pass replays in its own frame (the record says `seeded`).
- **Live AI masks** applied to frames before tracking are not stored (the record says `live_ai`).
- **Colour pairing by arrival time**: the replay pairs by time stamp only (same result unless the
  RGB stream lagged; matters for Color tracking only).
- **Parameters of each processing step**: the settings at save time and the history labels are
  kept, not each step's own parameters.
- **Raw frames dropped by a slow disk** are counted per session, not listed; a replay skips them.
- The previous build bundles `raw_rgb.bin` as a core file and does not copy `capture.json`,
  `tracking.csv` and `calibration/` when it saves a project to another place.
- The GUI `--replay` still takes only a marker recording + `camparam.yaml`; replaying a pass in
  the window is not built.

The 2026-11-28 review found ways to lose or mix up recordings (a recording replaced a file with
data, an earlier writer, staged moves, continued sessions, crash leftovers, replay sessions,
laser planes); all were fixed with tests, listed in the report and the session log. The serial
hash is an HMAC with a per-PC key.

### 4.3 POP 4 over USB (2026-12-01/03) — phases 0-3 done for Full-field HD, review findings and field tests open

Plan and evidence: [architecture/usb-transport.md](architecture/usb-transport.md), captures
`docs/protocol/captures/2026-12-01-usb-probe.md`, `…-usb-streams.md` and
[2026-12-03-usb-phase3.md](protocol/captures/2026-12-03-usb-phase3.md). Phases 0-2 merged in
`cb7d7af`; phase 3 in `039589a` with review fixes `4dd99d5` and the frame-counter / app script
steps `4fa5cfa`.

- **Works over Windows' own drivers:** the control API (the scanner's `zx_cmd.cgi` through the
  UVC extension unit's root shell), the file channel (calibration), and Full-field HD depth at
  12.4-12.7 fps (Wi-Fi: 6.5) with Wi-Fi accuracy (0.19 mm cylinder RMS on a can).
- **Phase 3 done (2026-12-03, Windows only):** Media Foundation / KS binding in
  `crates/scancraft-driver-revopoint/src/usb/windows.rs`, USB discovery, connect. Full-field HD
  with Feature or Marker tracking: 12.6 fps, 0 lost, first frame after ~6 s. **A scripted app run
  over USB worked** (find, connect, preview, scan, save, exact replay of 33 frames, 0.000 mm;
  capture note §2.6).
- **Review ([phase 3 review](reports/2026-12-03-usb-phase3-review.md), 3 medium, 9 low): mostly
  done 2026-12-04** ([app fixes](reports/2026-12-04-usb-app-review-fixes.md), capture note
  `2026-12-04-usb-modes.md` §5): a failed source waits `REOPEN_DELAY`, stable connect order and
  `connect:<text>`, `disconnect` then `quit` waits, the USB stop waits for the reader, a silent or
  unplugged source ends the stream after 30 s and the app says so, scripts are read back before
  `sh`. **USB restart works (2026-12-06):** `sync` + `reboot` sent through the USB shell restart
  the scanner (camera back after ~12 s); the app's Restart Scanner (Scanner Wi-Fi section,
  `ScannerDevice::restart` → `Control::reboot_now`) uses it over both links. The hung-media-server
  recovery has not been tried that way yet. **Still open:** no automated test of the USB stream lifecycle, the 30 s
  give-up not checked with a real unplug.
- **Done, review (2026-12-04 docs refresh):** HANDOFF §3 now says what to do when the media
  server hangs over USB (Stop / Disconnect, wait about ten seconds, then a power cycle; the
  Wi-Fi restart if the scanner is also on Wi-Fi), and the docs agree that a scripted app run over
  USB worked. The USB restart was found on 2026-12-06 (above).
- **Done 2026-12-04 (capture note §2-3):** colour over USB (next to the depth stream, pairs as
  over Wi-Fi, Color tracking for Full-field and Hybrid) and Hybrid HD over USB (640x2560,
  ~10.6 fps).
- **Open, needs the scanner:** plug / unplug while the app runs, a scan with a moving scanner,
  VCSEL over USB (~2.3 fps in another layout, not enabled), the extension unit that dies until a
  power cycle after some laser starts (`0x800703E3`, cause open, capture note §6), a flat-target
  check, and the transport shown in the app's device list (not looked at in a window).
- **POP 4 USB identity guard (`2207:110C` shared with MetroX, 2026-12-16) — unit-tested and
  Windows cross-compile checked; real check on Windows with a POP 4 is pending (owner runs it
  locally).** `src/usb/identify.rs` decides `2207:110C` identity from read-only `MI_00` `Y16 `
  frame sizes and rejects known non-POP 4 XU selector 6 firmware majors (`v2.x` MetroX) before
  `list()` returns them or `open()` opens HID / writes any XU selector / sends shell commands;
  report [2026-12-16-pop4-identity-guard.md](reports/2026-12-16-pop4-identity-guard.md).
- **Laser modes over USB (2026-12-05, branch `agent/usb-laser`, capture note
  `2026-12-04-usb-modes.md` §6-8):** Cross Lines + Marker tracks on a static scene (fill LED 120,
  markers found between the lines). Single Line: the line shows only at fill LED 38 (now fixed
  for Single Line), its plane is checked against the scanner and calibrated again when wrong;
  live geometry in 270 of 300 frames. **Single Line + Marker tracks on a static scene since
  2026-12-06** (§8a there): a guard on far marker poses (fixed only with >= 6 inliers and half
  the markers seen, a far prior never grows the map; the gate grows with frames since the last
  pose and a far pose seen in 3 frames in a row with good fits is fixed, so a gap does not lock
  the scanner out), Single Line marker settings (contrast 10, 2 px blur,
  fit limit 0.3 mm), the map starts only from a frame with 4 markers in 3D, raw-pair stereo
  limits 600 mm / 8 mm, one worst marker dropped from a fit over the limit. Live recording: 674
  fixed poses, 1 keyframe, max 1.1 mm off. **Open:** a moving Single Line + Marker scan, a slow
  map drift with 5-6 markers (`default120`: up to 2.6 mm, existing), and the laser-mode tracker
  keeps "Tracking" without a pose update when no fixed pose comes (sparse path).
- **`kabsch_align` was wrong for coplanar points (found 2026-12-06, branch `agent/usb-laser`;
  done 2026-12-06, branch `agent/kabsch-exact`).** The old `svd_3x3` took the column of the
  smallest singular value as it came (a fallback axis or float noise, not orthogonal to the other
  two) and fixed handedness on column 2 although the Jacobi SVD does not sort: three exact point
  pairs came out up to 75 mm / ~80 deg off. The exact solver is now the only one
  (`kabsch_align` / `svd_3x3`, old path deleted) and every caller uses it: `scancraft-markers`,
  `scancraft-align` `global.rs` (RANSAC) and `markers.rs`, `scancraft-slam` `icp.rs`.
  Why the switch alone moved S1->S3 to 0.31 deg / 1.58 mm from the marker fit: of `align_robust`'s
  six runs only S3 onto S1 at the coarsest grid (10.03 mm) changed. With exact hypotheses its
  RANSAC found a second near-right start, the two coarse starts scored 0.1168 / 0.1153, and
  `align_global` refined only the first: fine score 0.65 / RMSE 0.227 mm / 1.89 mm from the
  markers, where the second gives 0.70 / 0.127 mm / 0.63 mm (the old solver had only that one
  near-right start, so it passed by luck). Fix: `align_global` refines every coarse start scoring
  >= 0.5 of the best (at most 3) and keeps the best fine result. Measured (before -> after, pose vs
  marker fit): `real_data` S1->S3 0.632 -> 0.632 mm, S2->S3 0.360 -> 0.182 mm, fused clouds S1->S3
  0.811 -> 0.440 mm and S2->S3 0.139 -> 0.203 mm, all four pass with the limits unchanged;
  `real_data_trim` S1<->S3 0.756 -> 0.725 mm, S2<->S3 0.360 -> 0.182 mm, but its S3->S1 edge is
  now confirmed by both unseeded directions instead of the seeded reverse ICP, so that test
  accepts either (the synthetic rim pair still takes the reverse-ICP path). `tools/eval/run.sh
  --quick --real-align`: no synthetic scene, Plane Cut or isolation number changed; align
  consistency 3 of 3 (`align_no_overlap` disagreement 84 deg -> 5 deg / 5 mm, still rejected,
  now flagged ambiguous; `align_rim_trimmed` still rejected); Make Solid of the Revo scans genus
  10 as before. Workspace tests 1107 passed, 0 failed.

- **Cross Lines + Marker over USB gave scattered points (user, 2026-12-08) — fixed in
  `dev` (2026-12-09), live check open.** The 2026-12-04/07 USB laser checks judged tracking only.
  The cached cross plane set had collapsed to 2 real planes and paired most lines wrongly (18 % of
  the line points within 10 mm of Revo's cloud). Marker passes now calibrate the full fan from
  marker-verified pairings and reject collapsed sets: median 0.21 mm from Revo on the replayed
  scraper scan. [Report](reports/2026-12-08-laser-planes-usb.md). Open: the live check, Cross
  Lines + Color (no markers) on the old calibration, the Wi-Fi geometry share.
- **Live check of that fix (user, 2026-12-09), Cross Lines + Marker over a dark table:**
  - *Never left "Calibrating the laser lines".* The lines were too faint on the dark table with
    the General preset (median 5 line pairings per frame; the scraper scan with the same settings:
    749); only 3 marker sightings in 1 700 frames had a line near them, and the calibration needs
    80 per family. Over USB the laser exposure stays at the preset's start value (the automatic
    exposure hangs the scanner). Now the pill says "Laser lines too faint to calibrate · use the
    Dark preset or a lighter surface" (`LaserLineDepth::lines_too_faint`, `TrackingStatus::laser_faint`).
    Open: whether the Dark preset is enough there, and a laser exposure the user can set for a USB
    scan.
  - *Floating markers:* wrong left/right pairings joined the marker map on their first sighting
    (121 of 207 map markers more than 3 mm off the table, up to 109 mm; the 61 markers seen 30 times
    or more were all within 2 mm, so no drift). A new marker now joins after 5 sightings at the
    same place, each after the scanner moved (`MarkerTrackerConfig::new_marker_sightings`): 7 of 69 off on the replay.
  - *Second live check (user, 2026-12-09, build with the two fixes above):* markers almost all in
    place (about 3 wrong after a tracking loss), but the calibration again never finished, and
    nothing showed how far it was. Replay of that pass (General preset, dark table): 3 900 frames,
    one line family stuck at 31 of 80 marker-verified pairings from frame 300 on. Lines reached a
    marker 1 400 times (24 000 times in 1 800 frames on the scraper); where they did, the depths
    agree (no bias), so the light is the limit, not the check. Three wider checks were measured and
    **not** kept (a line seen only beside the marker disc: interpolated across it, carried over the
    gap from one side, two chain pieces joined across the marker): at most 306 instead of 227
    pairings, and the one-sided and joined variants gave poor planes (1.1-1.3 mm median against
    Revo's scraper scan instead of 0.24 mm; diff kept outside the repo,
    `eval/2026-12-09-flat-table/marker-crossing-experiment.diff`). Now the pill and the status bar
    show the progress ("Calibrating the laser lines 45 % · sweep slowly over the markers",
    `TrackingStatus::laser_progress`), and a calibration whose missing family gains fewer than 5
    pairings in 300 frames with markers counts as too faint ("Laser lines too faint to calibrate
    (45 %) · use the Dark preset or a lighter surface"); on the replay that shows from frame 600,
    the scraper never shows it. The replay's marker map also holds 5-12 markers ~110 mm off the
    table, seen 10-29 times each (the markers seen 30 times or more are all on it): very probably
    a block of markers placed by a wrong pose after a tracking loss. Open, together with the Dark
    preset check.
  - *Third live check (user, 2026-12-09):* the calibration finished, but slowly, the percentage
    fell from over 90 % to about 80 % several times, and the scan is full of strays. The stored set
    had 9 + 8 planes (from 181 + 272 pairings; the scraper scan's 4 300 give 23 + 25): the one
    refinement of that time waited 1 500 frames and then stored what it had for good. A line
    whose plane is missing takes a partner that fits another plane, and the same wrong pairing
    repeats over several frames, so the strays come in sheets that the surface filter keeps.
    Single-frame points in passes 3/4 of that session: stored set 14.5 %, a 27 + 45 set from all of
    pass 2's markers 10-11 %. Now (branch `agent/laser-planes-keep`): the marker-verified pairings
    are kept per scanner beside the plane cache (`laser_pairings_cross_<key>.json`,
    `scancraft_laser::pairings`, 24 points per line); a set is refined every 100 more pairings per
    family, also in later marker passes, and is final at 800 per family (then only loaded); a
    stored set without the pairings file counts as unfinished. The shown percentage never goes
    back (the first attempt fills 90 %, lines needed after a refused attempt the rest up to 99 %).
    Open: strays from wrong pairings while the set is still unfinished (a cross-frame check, a
    wrong pairing repeats consistently); the stray tool `cloud_vs_reference` (branch
    `agent/stray-metric`) needs a reference scan of the same object.
    - *Fix (2026-12-09, branch `agent/j-20261209-193750-8db5`):* the fusion output of a pose-led
      (laser-line) pass now needs **each surfel's own** observations spread out by at least 4 mm
      (`SurfaceFilter::min_view_spread_mm`, `scancraft_slam::POSE_LED_MIN_VIEW_SPREAD_MM`), in
      addition to confidence/support. The spread is the farthest scanner position from the first
      one plus `VIEW_ROTATION_MM_PER_RAD` (300 mm) times the largest viewing-direction change, so
      rotation counts too. Per surfel, not per neighbourhood: real surface next to a wrong-pairing
      sheet no longer vouches for it (the first per-neighbourhood version removed only ~1 % of the
      output; the live check measured 98 416 -> 97 263 and 92 366 -> 90 907 points). A scanner held
      still adds nothing however many frames it repeats. Dense depth sources (Full-field HD,
      VCSEL, Hybrid) keep exactly the old output (the rule is off for them, tested). Also, ending a
      pass writes the marker-verified pairings collected since the last save
      (`PAIRINGS_SAVE_EVERY` was the only writer, so a pass that collected fewer lost them); a
      refinement still running is waited for (up to 10 s) and applied, else the stored set stays
      not final and the next pass refines it. Real-data re-measurement on the recordings open.
  - *Factory laser model (2026-12-09, later):* `metroExtra.bin` (written to the scanner by Revo's
    one-time glass-plate calibration) is decoded (`scancraft_laser::metro`, laser.md §4) and pairs
    the lines directly (`PairingMode::Metro`, now the default when the scanner gives the model; no
    marker calibration needed). With the per-surfel view-spread output rule, replays of the two
    passes of 2026-12-09 evening: model pairing one consistent surface (79 024 / 77 363 points),
    the best plane set (48 planes) 76 870 / 63 767 points with a shifted second copy of the inner
    ring in the late frames; before both changes 98 416 / 92 366 points with stray lines all round
    (single-frame points 6.8 % / 5.7 %, now 0.5 %). Not yet tried live.
  - *Setup could not close ScanCraft* while its Save question was open: the question stayed
    behind Setup. A refused close request now brings the window to the front (restore, a
    topmost toggle, focus, taskbar flash: `main.rs::come_forward`). Not yet tried with Setup.
  - *USB command channel hung* at the first start ("HID write not taken within 5 s") and later
    "device not connected"; Disconnect and Connect in the app brought it back. **User request:**
    a lost or hung USB connection must recover by itself (reconnect without manual steps).
    Not started.
  - *Every laser frame fused, and no calibration in factory-model mode (2026-12-09, branch
    `agent/j-20261209-215813-663d`).* Live: Single Line processed 2 046 frames in 86 s but only
    631 added points (Cross Lines 1 144 of 2 011); the tracker fused keyframes only (3 mm / 2°
    gate), and a laser frame shows a new line, so every skipped frame lost a line. Now pose-led
    passes fuse and store **every** tracked frame; keyframes stay the 3 mm / 2° subset and are
    still what re-location, seed views and a reopened project's views use. The fused non-keyframe
    frames are saved in `keyframes.bin` (new flag bit, old readers see them as keyframes) and
    rebuilt on open, so a reopened pass has the same model. Dense depth modes are unchanged
    (tested). Measured tracking + fusion: 0.47 ms per frame (600 points, fusion flushed), so the
    2046-frame pass adds about one second in total. In `PairingMode::Metro` the stored-set check,
    the "calibrating it again" path and every plane/pairings write are skipped; frames give points
    from the first one. Single Line uses the model's single-line record (`MetroModel::single_plane`)
    for its plane when the model has it, with the calibrated plane as the fallback. Tests:
    `pose_led_passes_store_every_fused_frame_but_only_keyframes_on_the_gate`,
    `dense_depth_passes_still_store_keyframes_only`,
    `a_pose_led_frame_fuses_well_inside_a_frame_interval`, and
    `metro_no_calibration::metro_mode_needs_no_calibration_and_writes_nothing` (synthetic lines).
    **To check on the user's PC:** replay a Single Line and a Cross Lines pass and compare frames
    that add points and points per second (before: about 31 % and 57 %), and a live Metro pass:
    the first frame must give points, and no "Calibrating" message may appear.
    Memory: a long laser pass now stores its whole cloud in the project's keyframes file (about
    16 bytes per point; 2 000 frames of 500 points is ~16 MB per pass) and for very long passes the
    stored-frame list grows on the tracking thread — watch it on an hour-long scan.

  - *Small relief edges on laser lines (2026-12-10, branch `agent/j-20261210-125247-9161`).*
    Single Line was losing the fine detail it should give. Found and fixed: a split right line
    gave a left chain two partners on the *same* plane and the chain was dropped
    (`ambiguous_chains`); a candidate only partly on its light plane was rejected whole; the
    candidate's middle-row probe failed when the break fell on the middle row (so the pair was
    dropped); Single Line normals could come from the light sheet; pose-led frames under 10
    registration voxels
    were not fused, and every frame was thinned to 0.3 mm cubes in the sensor frame. Now:
    collinear right-chain halves are joined (gap <= 8 rows, continuation within 2 px of the
    chain's slope), same-plane alternatives keep the better half, >= 35 % of a candidate on the
    plane keeps the in-plane part (only that band is kept), the middle-row probe looks up to 8
    rows past a break, a joined break wider than 3 rows is no longer bridged by `Chain::u_at`,
    normals
    are grouped per light line and a PCA normal within 25 deg of the sheet is vetoed, a trace
    >= 10 mm (5 mm at first, see below) with a marker pose is fused, laser frames keep their samples, and the driver's lost
    frames (full app queue, replaced newest-frame slot) are written to `capture.json`
    (`frames.device_unsent`, `frames.latest_replaced`) and the log. Synthetic 0.25 mm step:
    joined trace 139 points (63 + 64 on the two levels), median step 0.245 mm, 2 ramped points;
    without joining one half is kept (69 points). Steger 1.5/1.5, 1.5/1.0 and 1.0/1.0 all ramp
    the jog over 1.3 rows, centre noise 0.011 / 0.013 / 0.018 px, so the default stays 1.5/1.5.
    **To check on the user's PC:** replay the Single Line pass with the app example `laser_pass_stats` (named `laser_frame_stats` until 2026-12-16)
    (`RAW_PLY=1`): G depth and edge width in `raw_world.ply` and `surface.ply`, chains dropped
    per frame (`ambiguous_chains`), and that a short-trace pass now fuses.
  - **2026-12-10, checked on the user's recordings (local replay, data outside the repo):**
    - The G logo on the part's foot is sunk 0.16-0.17 mm. It is in every frame's raw points and
      in the fused surfels with that depth; the edge is ~1 mm wide already in the raw points.
      Reconstruct at 0.7 mm / 4 smoothing steps widened it to 1.6-1.8 mm; High Detail laser
      passes now start at 0.35 mm / 2 steps (`mesh_detail_defaults`).
    - **Detail limit = marker pose jitter.** On the plain foot one frame's line points scatter
      0.016 mm about their own fit, but whole frames sit 0.07 mm (Single Line), 0.09 mm (Cross
      Lines, 28 fps) and 0.15 mm (Cross Lines, 79 fps with `SCANCRAFT_LASER_FRAME_US=11000`)
      apart. Not related to scanner speed; consecutive frames jump 0.055 mm (white noise), a
      little less with more markers in view. Next: smooth the pose over neighbouring frames
      and/or refine each frame's pose against the model.
    - Frame rate over USB: 0x910 16000 gave ~55 fps, 11000 ~75 fps sent / 64 processed, no
      wedge. Revo uses 7000 (~104 fps).
    - The short-trace rule at 5 mm raised loose pieces in the output from 1.6 % to 4.0 % on the
      79 fps pass; 10 mm keeps it at 1.6 %. Diagnostic switches for replays:
      `SCANCRAFT_LASER_MIN_TRACE_MM`, `SCANCRAFT_LASER_THIN=1`, `SCANCRAFT_LASER_PARTIAL`,
      `SCANCRAFT_LASER_JOIN=0`.

  - **Serial step at 100 fps (2026-12-10, branch `agent/j-20261210-153552-b636`).** The user's
    104 fps Cross Lines + Marker scan was processed at 58 % because the sequential part took
    9.6 ms a frame. Now 0.19 ms median in the pipeline and 0.56 ms for the whole worker loop on the
    recorded pass; the frame pool (~55 ms a frame of marker detection and line extraction, ~5.5
    cores at 100 fps) is the limit. Report with the per-stage table and what is open:
    [reports/2026-12-10-serial-step.md](reports/2026-12-10-serial-step.md). **To check on the
    user's PC:** a 100 fps scan, then `frames.skipped_for_newer` in `capture.json` and the
    `incoming` / `processed` rates in the Scan card.

### 4.4 AI agent tool catalogue (MCP) (2026-12-02) — design, not built

[architecture/ai-agent-tools.md](architecture/ai-agent-tools.md) and
[report](reports/2026-12-02-ai-tools.md): 63 tools in six safety classes (Inspect 12, Judge 7,
Act 39, Scanner 5, plus the driver's root shell which is never exposed), one MCP server with a
headless and a bridged front, thin wrappers over one command layer (`dev.rs`'s `--auto` steps are
the seed). Measured use cases: an agent loop that only reads tool output fixed 2 of 6 alignments
the default gets wrong but broke 2 and worsened 1; the Plane Cut margin policy keeps 0.3-3.5
percentage points more part on 37 of 43 synthetic passes but keeps 50 k flat table points on real
S2; it did not beat Make Solid's default cell size. Next steps (§7 of the report): add the
fine-detail check inside wall pairs before recommending the alignment rule (today 2 fixed /
3 broken); add a table-point judge and re-run the Plane Cut margin (the real 0.2 mm band is 90 %
flat on S2); add `holes.through` and `view.render`; build the Inspector group and the first
read-only server; decide the scanner approval UX (it is inherited, not built).

### 4.5 Scanner bring-up manual and conformance kit (2026-12-03) — done, limits listed

[docs/guides/adding-a-scanner.md](guides/adding-a-scanner.md),
[checklist](guides/scanner-bringup-checklist.md) and the
[report](reports/2026-12-03-scanner-guide.md). The kit (`examples/conformance.rs`) was validated
with a broken fake for each of the 11 checks (18 tests), and a template driver
(`scancraft-driver-template`) shows the contract. Limits: the kit cannot judge geometry (phase 2's flat-target RMS and known-size checks
remain mandatory); `pause_quiet` may need raising on buffered hardware; `declared_modes` starts
real emitters (`--skip-modes` / `--gentle` for a first hardware run); the kit's stop/disconnect
checks are the host actions that previously wedged the POP 4's media server; the template's
recording format has no decoder in `apps/scancraft/src/replay.rs` yet; no real third-party driver
was written, so the phase estimates come from the POP 4 history.

### 4.6 AI features entry, 512 px pack, and post-scan AI Segment (2026-12-06 / 2026-12-07) — Windows GPU run & `ai-models-sam21-v1` download wired

[Reports](reports/2026-12-02-ai-entry.md), [2026-12-06](reports/2026-12-06-ai-live-mask.md). Windows DirectML run & UI modal verified (`--release` + `--auto`). Added `(len, mtime)` SHA-256 `hash-cache.json`, DXGI driver version + persistent `selection-cache.json` (`inspect_pack` `217.5 -> 2.4 ms`, warm loads `~2.5–2.8 s`), background live engine warm-up, manual live variant override + `Re-run Benchmark`, and wired GitHub pre-release `ai-models-sam21-v1` `.tar.gz` archives (`1024 + mem2-fp16 + mem2-fp32` + ORT/DirectML `"about 600 MB"` default, `mem4` on request, exact byte-size + SHA-256 check, same-volume staging + atomic swap, Hugging Face fallback for `1024 px`, updated installer/modal sizes). Post-scan `Tool::AiSegment` now opens asynchronously (`4.9 ms`), caches per-keyframe vision encoder features (`92.7 ms` 1024 / `35.0 ms` 512 warm clicks), queues clicks while busy, seeds from `live_mask.bin`, offers a 512/1024 toggle (`2.6 s` Propagate All at `99.91%` 3D agreement), and supports Propagate All Cancel + progress. **Open:** end-to-end Windows installer first-run check and live POP 4 scan with colour enabled.

### 4.7 Mesh edit tools: brush-painted areas before Make Solid (user, 2026-12-03) — planned, not started

The user wants proper edit tools for the meshed part, so a user can fix what the automatic steps
got wrong before the part becomes a solid (see the rule in §2.9: automatic steps leave the user
the choice). Ideas so far:
- **Paint an area** on the mesh with a brush (size, falloff, add/remove, grow/shrink the
  selection) and **apply one of our functions only there**: smoothing first, then others such as
  Fill Holes / keep open, marker-site fill, laser-stray suppression, "Close tunnels" at a place,
  removing a piece.
- **Simple local brushes:** smooth where the user paints, flatten, relax; more to be collected.
- Undo per stroke or per applied step, through the existing history.

Design points to settle first:
- **Make Solid is built from the points today, not from the mesh** (`solid::build_solid` on
  the placed passes). The edits have to reach the solid, either as edited points or areas handed
  to Make Solid (e.g. painted keep-smooth or keep-open regions), or by a Make Solid route that
  starts from the edited mesh.
- What a painted area is in the project (saved per mesh or per pass, and whether it survives a
  new Reconstruct).
- A brush and an area selection on the mesh: viewport picking (`apps/scancraft/src/ui_viewport.rs`)
  finds points, planes and Fill Holes' holes so far, with no painted triangle area.

**Timing (user):** not started on purpose. It waits until the new agent-pool features are in, and
until we have worked out how best to use them in our development work.

### 4.8 Scanner Wi-Fi mode: own access point or join a network (user, 2026-12-05) — built 2026-12-06, merged into `dev`

**2026-12-06, later:** live switch to the access point and back over USB worked, and the user
scanned over the scanner's own network ([wifi-modes.md](protocol/wifi-modes.md) §3.1). ScanCraft
now has a **Scanner Wi-Fi** section on the Connect stage: own network on/off with its password
(or open), join an existing network (name + password, or open), Apply, Restart Scanner
(§3.2 there). Not yet done: the Apply path live on the scanner from the app window (the
`printf` write path is checked by `examples/wifi_settings.rs selftest`), the restart followed by
Find Scanners in the scanner's own network, both modes on together.

**2026-12-06:** [protocol/wifi-modes.md](protocol/wifi-modes.md). Two independent flags read once at
boot: `#OnOff=enable|disable` in `/data/wpa_supplicant.config` (join a network on `wlan0`, DHCP)
and in `/data/hostapd.conf` (own AP on `wlan1`, `192.168.179.1`; on when the flag is missing; a
failing hostapd falls back to the open factory AP). Revo writes these files with
`setApNetworkingInfo` / `setTerminalNetworkingInfo`. Both can be written over USB, and USB stays a
way back whatever the Wi-Fi config. Open: a live switch (with or without Revo), whether both modes
run together, what stops Wi-Fi while USB is connected. Original questions:

Revo Scan 6 lets the user switch the POP 4 between broadcasting its own Wi-Fi (access point) and
joining an existing network. The user wants the same in ScanCraft, so a scanner can be used
wirelessly where no network is nearby. To find out:
- How Revo switches it: which `zx_cmd.cgi` query (or USB extension-unit command) it sends, from
  a capture of Revo changing the mode and from Revo's own logs (`%LOCALAPPDATA%\Revopoint\RevoScan6\logs`);
  what the scanner's root shell shows for its Wi-Fi setup (`device-internals.md`: `system_cmd`).
- Whether it can be switched over USB, which the user needs because the scanner is on either
  Wi-Fi or USB, never both at once (2026-12-04), and which transport the scanner falls back to
  if a switch fails (so it cannot be locked out).
- What the access-point mode's address and discovery look like for the driver (UDP discovery,
  `Control::new(ip)`), and whether it keeps the media rates of station mode.
- Public repository: no network names, passwords or MAC addresses in commits or notes.

### 4.9 Global Marker setups: several saved, and subtracted in Clean (user, 2026-12-09) — planned, after the basic workflow

Follows the basic Global Marker workflow (record a marker frame, track later passes against it;
built on the simulator, §4.10). Two additions for later:

- **Several saved setups.** (Partly built in §4.10: a library of named marker maps to pick
  from, delete and Revo `marker_framework.mkf` import; rename, GlobalMarkerLibrary import and a
  suggestion from the visible markers are still open.) Users with more than one scan area they use regularly (a turntable
  board, a bench, a fixture) need a named library of marker frames to pick from, plus rename,
  delete and import (for example Revo's `marker_framework.mkf` or GlobalMarkerLibrary). The scan
  should say which setup a pass used, and perhaps suggest one when the visible markers match it.
- **Clean subtracts the whole setup.** A saved setup also keeps the geometry of the setup itself
  (the table or board surface, marker blocks, fixtures), recorded once with it. The Clean step can
  then remove it from every pass tracked against that setup in one step: the table surface and the
  marker carriers, not only the sticker sites. This needs a margin rule so the part's underside
  that touches the table is kept, and it should be one undoable step with the red removal preview
  like the other Clean tools.

### 4.10 Global Marker workflow: a marker map for later scans (user, 2026-12-09) — built on the simulator, scanner test open

Capture Marker Map / Import Revo Markers… keep a marker map in the user's library; Global Marker
captures track against the chosen map, and later passes on the same map take the first one's
placement without Align. Report: `docs/reports/2026-12-09-global-marker-workflow.md`. Open:

- a POP 4 test with the user (map of a board with stickers, two passes of an object on it);
- Revo's Global Markers Library entries (format unknown, the library on this PC is empty); export
  to Revo.

**Done 2026-12-24** (branch `agent/j-20261224-083524-e6e9`, report
`docs/reports/2026-12-24-marker-map-doubles.md`):

- the growing map no longer takes a sticker twice in the easy cases: `global.rs::join_doubles`
  joins candidate pairs before `refine_map`, never for entries seen together in one frame.
  **Review step 4 corrected this claim** (see below): drifted doubles after a loop closure were
  almost never joined by the first rule;
- lost capture frames: normal speed 50 -> 22 of 207 total, by `tracker.rs::repair_contradicted`
  (an entry that 3 frames in a row contradict while the others agree is placed again from its
  observations; phase 1 only). The fast-speed losses are a different cause (young map, 3-5
  inliers < reloc_min_inliers = 6, relocation confirmation never fires — a bootstrap
  chicken-and-egg) and are open;
- `library.rs::rename_in` renames a stored map (id stays, file follows the name, atomic write,
  never overwrites). Library only; the app does not call it yet.

**Step E (same branch, commits `61b0a03d`/`2e3ba22c`/`fafb4163`)** — the repair's orbit-case
regression root-caused and fixed: old observations of a re-placed entry stayed in the recorded
frames and pulled the final refinement back (round 0 has no outlier rejection). Fixes: the
repair drops the entry's old observations on re-placement (fresh list), and
`global.rs::prune_weak_entries` leaves entries with <5 kept observations or median residual
>3x the map median out of the stored map. All 40 measured cases (main + orbit, seeds 1-8)
within target: worst within dev + 0.02 mm, no entry >1 mm off, lost not above dev.

Still open from that work: the fast-speed lost-frame cause (above); the app wiring of
`rename_in`; the POP 4 test above.

**Review steps 1-4 (same branch, 2026-12-24)** — an independent review's findings, each fixed
with a test that fails without the fix; details in the report's review sections. Step 4
(map-code-5) replaced the double-join rule: case 1 (the frames of both entries share >= 3 other
stickers — the once-refined map decides, join within the noise) and case 2 (all candidate pairs
of a closure tested together, at least 3, whole-map refinement without outlier rejection, RMS
back at the noise level and both sides of every pair on the joined place, else drop the worst
pair and repeat). Measured on the new drifted-loop scene: 7 re-entered stickers after a
closure — old code joined 0 in all 8 configs (worst distance error 18.8-24.4 mm), new code
resolves all (one entry per sticker, worst 0.05-0.30 mm); stickers on the two faces of a plate
never join (with both acceptance guards off the trial wrongly joins all 6 opposite pairs,
measured). **Still open**: a closure with only 1-2 re-entered stickers and no shared stickers is
not joined (case 2's minimum of 3 pairs is essential for safety; measured: at 0.05 mm noise
joined 0 in all 4 two-double configs, worst 26 mm; at 0.15 mm case 1 joins them in 3 of 4 — a
noise-dependent gray zone, documented, not tuned).

**Review step 5 (same branch, 2026-12-24)** — honest measuring: the example
`marker_map_capture` now also counts missing stickers (a true sticker seen in >= 10 frames with
no stored entry within 8 mm, and how many of those the growing map had held), and all report
tables were re-measured dev beside branch with the entries column, plus 16 captures with fresh
seeds 20-35 once. New open point found by those columns: **the branch leaves out one correct
sticker** (seen >= 10 frames, held by the growing map) in normal seeds 6, 7, 8 and orbit-0.02
seeds 1, 4; dev does it in normal seed 7 and orbit-0.035 seeds 3, 7. Not fixed — the pruning
that removes wrong entries also removes these. The measuring example needs a small edit to
compile on dev (named in the report: `RefineReport::joined` and `MarkerTrackerConfig::repair_map`
do not exist there).

**Open from the 2026-12-31 review repairs** (`docs/reports/2026-12-31-fix-rest.md`):

- **Stickers on the two faces of a sheet of 1 mm or less can still become one entry** (rest of
  review markers-2, simulator only). 0.5 mm is below case 2's 0.25 mm limit
  (`JOIN_CASE2_APART_MM`), and case 1's own limit (6 x RMS, at most 1 mm) takes 0.5-1 mm on noisy
  captures. That 0.25 mm limit is not yet checked on real captures: too tight would leave loop
  doubles standing.
- **One pair of different stickers can still stop loop doubles from joining** (simulator): when
  it ends under case 2's 1 mm side limit with its halves apart, all judged pairs of that trial
  stay two (the safe direction, nothing warns). See "After the review" in the report.
- Storing a long marker map capture still refines on the window's thread, for seconds on captures
  of several minutes. The case-2 trials now share a budget of 100 rounds (markers-1); the first
  and the final refinement are as before.
- **Walking round a still turntable counts as a turn** (review markers-3, dense modes, simulator):
  after 90 degrees the table's stickers join the part's map, and the lowered plane is not raised
  again. Asking for a clean turn about one fixed axis (commit `2e592990`, reverted) stopped that,
  but then hand-held passes before a running turntable lost the verdict (plane lowered in 6 of 12
  runs instead of 10): a hand's sway there is larger than the walk's. The ignored test
  `walking_round_a_turntable_at_rest_is_no_turn` shows the fault.

### 4.11 Every scan mode done, then fine-tuned; test objects per tracking mode (user, 2026-12-12) — planned

The user's order: handheld scanning works (many tests with Full-field HD and the lasers + Marker
over USB). Next, turntable scanning with markers on the turntable **and** on the table it stands on
(two marker groups: the table's group gives the scanner's motion, the turntable's group the
object's; either or both may move, as long as each group has enough markers; branch
`agent/turntable-markers`). Then the remaining USB modes (live plan in
`docs/reports/2026-12-11-usb-missing-modes.md`), so that every mode works and can be fine-tuned.
Turning the object by hand with Feature / Color tracking plus AI segmentation comes after that.

Test objects to settle (proposal, to be agreed with the user):
- **Feature tracking:** objects with lots of distinct 3D shape and no symmetry, 10-30 cm: a shoe, a
  figurine or toy, a gnarled piece of wood or a rock, a crumpled-paper object, a power tool. Hard
  cases on purpose: a plain bowl or cylinder (should fail or warn), a flat plate (slides).
- **Color tracking:** objects whose shape alone is ambiguous but whose surface carries a busy
  print: a printed cereal box, a book with a cover, a mug or bottle with a label, a printed
  cylinder; hard cases: a single-colour box (should fail or warn), a glossy print (reflections).
- One object for both, scanned with every mode, as the shared reference (a laser + marker scan as
  ground truth, as done for the Google device on 2026-12-11).

### 4.12 Reuse across scanners: what is generic and what is POP-4-specific (user, 2026-12-12) — planned, after 4.11

Once every POP 4 mode works, go through the findings and code (tracking, fusion, depth timing,
marker grouping, room-light hint, scanner buttons, start/stop sequences, safety rules, the
evaluation tools) and sort them into: generic logic every scanner with the same hardware gets
(marker tracking, feature/colour tracking, fusion, turntable, AI segmentation, evaluation), and
scanner-specific facts a driver supplies (streams and their timing, depth-to-IR lag, exposure
ranges and steps, button codes, presets, which modes exist on which link). The aim: a new scanner
needs only its driver and a capability description, not a second copy of the tracking and
scanning logic. Inputs: `docs/guides/adding-a-scanner.md`, the conformance kit, the
`scancraft-driver` capability types. Output: a list of what moves behind the driver interface and
what stays generic, then the refactor.

### 4.13 Published builds that contain the old GPL-derived QuickLZ decoder (2026-12-12) — releases deleted

Until branch `agent/qlz-replace`, `crates/scancraft-driver-revopoint/src/quicklz.rs` was a close
translation of the GPL QuickLZ 1.5.0 C decoder, linked into every build under an MIT/Apache-only
notice. Published assets built with it: `v0.1.0-2026-11-17` (`scancraft-0.1.0-windows-x64.zip`),
`v0.2.0` (`scancraft-0.2.0-windows-x64.zip`, `ScanCraft-Setup-0.2.0.exe`),
`test-0.3.0-2026-12-01` (`scancraft-0.3.0-windows-x64.zip`, `ScanCraft-Setup-0.3.0.exe`) and the
draft `build-fffda02` (Windows zip and setup, `scancraft-0.3.0-linux-x64.tar.gz`), plus any local
dev builds.

**Done 2026-12-12 (user decision):** the four releases and their assets were deleted; their git
tags stay (they only mark source commits). Still on GitHub: the workflow artifacts of the
2026-12-01..03 runs on `main` and `dev` (`scancraft-windows-*`, built from the old decoder;
they expire after 90 days unless deleted). The next release, from `main` with the new decoder,
replaces them.

**Open (2026-12-17):** release 0.4.0 (draft notes `releases/v0.4.0.md`, steps
`releases/CHECKLIST.md`) is the release that replaces them. When it is published, add its commit
here, delete the old `scancraft-windows-*` artifacts with the owner's OK
(`gh api -X DELETE repos/Pixelplanet/scancraft/actions/artifacts/<id>`) and close this item.

### 4.14 Help for when automatic alignment and cleanup fail (owner, 2026-12-15) — planned, not started

The owner's words, shortened: *"when alignment does not work I want an AI to do it; when cleanup or
meshing does not work I want tools to fix the points myself."* Four requests, none built. They
come from the thin bent shell scanned from the top and the bottom (§2.8 / the thin-wall
alignment, [report](reports/2026-12-15-thin-wall-align.md)), where the built-in alignment found
nothing and the owner aligned the passes by hand-made offset clouds.

1. **AI alignment fallback.** When the built-in alignment fails (Poor, unconfirmed, ambiguous, or
   no placement), the AI agent aligns the passes itself: it looks at the passes (renders, sections,
   offset maps), proposes placements, and checks each with the measures the library already has
   (`align.report`, `align.compare`, wall thickness, outline check, both directions). It may call
   `align.pairs` / the manual tools of item 3. Needs the Judge tools of
   `docs/architecture/ai-agent-tools.md` §2.2 and a safety rule that an agent placement is never
   shown as Good: it stays a `PlacementDoubt` until the user accepts.
2. **AI point placement.** A tool for the agent to place points at given coordinates (with
   normals) to fill gaps in a point cloud. Placed points are marked **synthetic** (a per-point
   flag saved with the pass), the placement is one undo step, they are drawn in their own colour,
   and they are **excluded from measurements** (alignment quality, wall thickness, surface
   deviation, the mesh report) unless the user accepts them. Meshing may use them only after
   acceptance. Design in `ai-agent-tools.md` §2.5 (`points.add`).
   *Review of the thin-wall alignment (report §7):* Align All now looks for a through-wall edge only
   between groups of passes the ordinary edges leave apart, so a two-face project with several
   passes per face searches about one pair per pair of groups; an edge between passes that are
   connected anyway is not looked for. The "two sides of a wall" request below is still the way to
   force it for one pair.
3. **User alignment tools for when automatic alignment fails.** Manual placement (move / rotate
   handles, numeric entry), **flip by 180° about a chosen axis** (the request already in §2.10,
   with ICP refinement from there), **"these are two sides of a wall"** (the user tells the
   aligner the pass is the other face: it runs the thin-wall search with the thickness range the
   user gives or the wall pairs they pick, instead of the automatic gate), and point pairs
   (exists: Point Pairs; make it work between passes with no shared surface by letting the user
   pick the same feature on the two faces, e.g. a marker block).
   *Done 2026-12-24 (branch `agent/wall-thickness`, [report](reports/2026-12-24-wall-thickness.md)):* a
   placement through a wall carries the range of thicknesses the scans allow; an open one is a guess in
   Align Pass, Align All and for the passes that hang on it, and a measured thickness can be given
   ("Wall thickness" on the Align card). *Open:*
   - the card has not been looked at in the window;
   - the limits of the range were tuned on synthetic sheets, and only two real parts were checked;
   - on a gentle bend a wrong reading is not noticed (4 mm off is accepted in 32 % of the builder's synthetic
     pairs and in 47 % of the reviewer's);
   - on a dome, a cylinder or a fold the pass can lie 1-2 mm off along the wall, on a cylinder up to 6 mm, whatever
     the thickness: the card tells it (2 mm at most), the verdict can stay Good;
   - the same synthetic dome, turned in its own frame, is mostly placed turned over instead of through the wall
     (Uncertain, never Good);
   - the range assumes an even wall: on parts whose steep sides are thinner a "decided" thickness was up to 1.35 mm off;
   - in a project saved before, a pass that hangs on another pass's wall is not marked itself (the wall's own pass is).
4. **User point cloud repair tools for when automatic cleanup or meshing fails.** Select (brush,
   box, lasso, connected piece) and then delete, move along the normal, flatten to a fitted plane
   or cylinder, smooth, fill a selected gap with a fitted patch, and mark a region "keep" or
   "ignore" for the mesher. Related: §4.7 (brush-painted areas before Make Solid), which is the
   mesh-side half of the same idea.
   *Done 2026-12-28 (branch `agent/j-20261227-220039-4565`, [report](reports/2026-12-28-select-points.md)):*
   **Select Points** on Clean marks points by hand (Brush, Lasso, Rectangle, Piece) and deletes
   the marked ones or everything else, with the shared red preview and count, Front only or
   Through, Grow / Shrink / Invert / Clear, Ctrl+Z for the last stroke, Apply as one undo step;
   the points that stay keep position, normal, colour and observation count bit for bit.
   *Done 2026-12-29 (branch `agent/j-20261229-223939-fded`, [report](reports/2026-12-29-repair-points.md)):*
   **Flatten, Smooth, Fill Gap** as actions of the same tool: the marked points move onto a fitted
   plane or cylinder (Auto suggests; a fit that does not hold is refused with a sentence with
   numbers), the noise comes out along the normals with one strength setting (no shrink on a
   cylinder, no step at the marked area's edge, a real step inside stays), and a gap inside the
   marks fills with points that continue the surroundings at their spacing, with normals and
   colour. Each is a preview first (marked points orange, brighter by how far they move; filled
   teal), then Apply as one undo step; unmarked points stay bit for bit the same; clouds without
   normals get them estimated near the marks. Filled points carry confidence 0.0, are saved with
   the pass (survive save, open, undo) and are dropped from the alignment input. Also fixed: the
   brush size is kept for the session, long button labels get their width ("Rectangle" is not cut
   off), and the tool stays open with an empty selection after Apply. Measured on synthetic
   patches (report): smooth cuts noise 0.05→0.017 / 0.15→0.046 mm RMS, border like inside; fill
   sits within 0.02 mm of the truth; 200 k marked points preview in under a second on 5 M points.
   *Still open:* move along the normal, mark a region "keep" or "ignore" for the mesher; filled
   points show teal in every preview and while the tool sits idle with Delete, but with a repair
   action and no marks (right after Apply) no preview is up and they render as ordinary points
   until the next mark; Select Points not tried on a real scanner; §4.7 untouched.

All four need the commands to exist as undoable app commands first (`ai-agent-tools.md` §1.2);
items 3 and 4 are useful without any AI.

### 4.15 Ideas from the Sirgio Datum study (owner agreed, 2026-12-16) — planned, start 2026-12-17

Source: `docs/reports/2026-12-16-sirgio-datum-study.md` (branch `agent/j-20261216-081703-ae98`).
Sirgio Datum is GPL-3.0 (except its MIT `capture/`): implement every item from our own design,
never copy or translate their code. The owner sees the most gain in item 1.
1. **Closed on 2026-12-28: not built.** A CPU volume was compared with today's fusion on recordings
   (`docs/reports/2026-12-28-tsdf-real.md`; code on `agent/tsdf-real`, not merged). It gives fewer
   stray sheets but loses real surface: 6 points less of a laser-scanned part found, 26 % less
   surface on four handheld scans of a game controller, at the same median error. The plan was:
   **GPU TSDF fusion as an optional backend** (high value, high effort): a dense truncated
   signed-distance volume integrated on the GPU (wgpu, any Vulkan / DX12 GPU incl. the Radeon 890M
   iGPU), with a plain CPU implementation as the reference the GPU result is tested against;
   explicit handling of unknown space (no false inner shell); memory budget reported (dense volumes
   grow fast: ~2.4 GB at 600^3); used for fast preview / offline fusion and as a second opinion next
   to the surfel model, not as a replacement of keyframes / multi-pass. Touches
   `crates/scancraft-slam` (fusion), `scancraft-pipeline`, `scancraft-mesh`, `docs/architecture/scan-sessions.md`.
   Measure on the shared Revo sets and the owner's recordings: surface distance, coverage, holes,
   time per frame, memory.
2. **Truth-based quality metrics** (high value, medium effort): pose error on synthetic sequences,
   surface distance / roughness, observed coverage, hole area, false geometry and failure /
   ambiguity rate as standard outputs of the eval tools (`scancraft-synth`, `scancraft-align/tests`,
   `tools/eval`), not only frame counts and RMSE.
3. **POP 4 exposure study** (medium value, needs the scanner): valid depth and saturation per
   material (white spray, black, shiny metal) over exposure / gain, settings recorded per frame;
   whether bracketed exposures could fill dark and bright areas without motion artefacts.
4. **Flip / near-tie regression set for alignment — built 2026-12-22.**
   [The tests](reports/2026-12-22-align-flip.md) cover free space, outlines and weak margins
   in `scancraft-align/tests/near_ties.rs`, `real_data_scraper.rs` and the four scenes of
   `scancraft-synth`’s `synth_near_ties`. See §2.10 and §4.14.
5. Later, only with demand: a guided inspection / repair workflow (measurements, primitive fits,
   parametric parts) and a read-only phone status view of a running scan.

### 4.16 Found by the tracking benchmark and the live speed review (2026-12-22) — open

- **Table taken for the turntable** (benchmark noise seed 5, all five `table-normal` marker cases): the plane lies
  8 mm below the disc, a quarter of the cloud is background. Code: `turntable.rs`, `estimate_region_detailed`.
  The rule of 2026-12-30 ([still-crop](reports/2026-12-30-still-crop.md)) does not help here: it is only for passes without a found region.
- **Feature after missing frames:** finished and reviewed on branch `agent/tracking-recovery-3`, not merged
  ([part 3](reports/2026-12-24-recover-after-loss-3.md), section Review). By hand no wrong frame is left on two private recordings with marker truth. On 13 unseen
  handheld replays 34 returns after more than a second are right and 3 wrong (`dev` 10 and 19). Open:
  - Fast frames by hand (3 to 6° each) put one unseen pass about 15° off in ordinary tracking, which `dev` survives; 314 frames are far off there (200 allowed). Lead: the
    plain fit of `dev` in ordinary tracking.
  - A round smooth part on the platter drifts and still comes back in wrong places at times (4 of 14 long returns at new gap places, `dev` 17 of 17). This needs colour.
  - By hand two sides that differ by less than the noise, or by a small boss, can be mixed up (made-up scenes only).
  - A piece of 30 mm or more put down during a pause keeps the pass lost while it is in view.
  - In the simulator a part held in the hand and moved fast still goes wrong after missing frames (93 of 914 frames, `dev` 233), and more than half of the passes that are not by hand end lost.
  - Milliseconds per frame on a quiet PC. The counted fitting work is 1.45 to 1.59 times that of `dev`, counted before the review.
  - Not seen in the window or on a scanner: the alert after two seconds and "aim at the object, not only the table".
- **Color after missing frames:** still accepts wrong poses or stays lost. The new search is off for Color. Switched on in the tests it
  placed more frames right and lost fewer, by hand and on the turntable; it should come together with a colour check.
- **A capture stopped within its first frames may lose its pass** when the worker holds the tracker at that moment.
  Read in `finish_capture`, not seen ([live-speed](reports/2026-12-22-live-speed.md), Review).
- **Live speed on the scanner:** only recordings were used so far.

### 4.17 A full Settings window (user, 2026-12-25) — DONE 2026-12-27

One Settings window (gear button in the app bar, its menu "Settings…", Ctrl+comma): sections on
the left (Projects, Scanning, Export, AI models), the settings on the right in a scroll area,
Close button and Esc. Ten settings, each with a what-it-is-for line and a Reset shown only while
it differs from its default; changes apply and store at once. Report:
`docs/reports/2026-12-27-settings-window.md`.

- Projects: default project folder, default form (folder/bundle), what a bundle holds, unpack
  folder, record raw streams. Scanning: scanner IP (the same value as the Connect card), show
  marker candidates (the same switch as Display options), marker map library folder. Export:
  default folder and format. AI models: status/size/variant/folder rows plus buttons that open
  the existing AI Models card (install/remove/variant/folder are not duplicated).
- One value, one place: the cards read and write the same `Prefs` fields. A default set in
  Settings is never overwritten by a single save or export (`note_card_save_saved` skips the
  last-choice marks while a default is set; the Save card starts at the default folder and form
  every time it opens; while none is set the last choice is kept as before).
- Folder changes never move or delete files; a missing folder is offered to be created, an
  unwritable one is refused with the reason; the unpack folder applies to the next bundle
  opened; a changed marker map folder shows its maps at once.
- `settings.json`: unknown fields kept, a damaged file set aside with one message, written
  through a temporary file, and a JSON-level three-way merge so two instances never lose each
  other's change (a reset key is removed from the disk file unless another instance changed it
  meanwhile). Old files load unchanged.
- While a scan or job runs, the settings that would disturb it are disabled with the reason
  (record raw during a capture, unpack folder during a job, marker map folder during a map
  capture).
- Script steps for screenshots: `settings[:section]`, `settingsclose`, `setting:<key>:<value>`,
  `settingreset:<key>`.
- Review 2026-12-27 (nine findings, all held and fixed in `f7c99246`..`81e045e0`; report section
  "After the review"): the default export format applies at start, after a change and when a card
  closes; Reset respects the running-state block (button disabled with the reason); a save never
  drops settings (no file or a damaged one writes the whole settings and says so, an unreadable
  one refuses); two instances keep both changes (field-level merge, working-folder roots
  reconciled into the past roots); choosing the folder already shown stores it as the setting;
  Choose… for the unpack folder goes through the same checks as typing; folder fields commit only
  on Enter or a real edit (Esc and window close discard); `--connect` keeps only a valid IP; the
  Open dialog starts at the default folder after a start.
- Open: not clicked through in a real window on the owner's PC yet (layout verified by
  measured-rect tests at 1280x720 and 1920x1080); a reset that meets a newer value another
  instance wrote meanwhile keeps that newer value.

### 4.18 Found by the rehearsals of the 2026-12-26 test build (2026-12-25) — partly fixed 2026-12-26

Two testers used the app on the simulator and on synthetic parts before the build. Fixed in it: Continue Pass
by shape could go on at a wrong side, up to half a turn off (it now takes a place only on the checks of a
return after a long loss, and none at all when a stored view of the part could be taken for one of another
side); frames without any depth still read "Tracking". Fixed on 2026-12-26 (report
`docs/reports/2026-12-26-continue-turntable.md`): the platter found at another height (A), the turntable
stopped during a loss (B), the 4-8 s first frame (C, now bounded to ~150 ms a frame in the tests), and a
smooth round part not refused (D, now refused by a turned-frame check, `f137b8ae` + `0ff46a0d`).
Left open:

- **Continue Pass by shape, what it still cannot do.** Fixed 2026-12-26 (point D, same report): a smooth
  round part is now refused. The cause was that point-to-plane tracking cannot see a turn about a surface
  of revolution, so the pose slides and the whole pass stores one keyframe (measured on the simulator:
  cylinder r 32 h 64, arcs 100/180, two noise levels, handheld and platter, 1 keyframe, pose span 0.0
  degrees); the stored-view look-alike check then has no two views far enough apart to compare and never
  fired (the tester's 48 of 48 cases went on 53-173 degrees off; reproduced: every continued side locked
  on the second frame 29-150 degrees off). The tracker now asks at the lock attempt whether the frame
  would fit just as well turned about a model axis, and refuses when it would; a frame that shows a
  handle or relief fits visibly worse turned and is still placed (a mug is found at the sides that show
  its handle, under 5 mm / 3 degrees). Still open: the return-after-a-loss path runs only the stored-view
  check, not the turned-frame check; a side that no view of the pass shows is not found (as intended:
  turn a known side to the scanner); a side that the pass never saw and that looks like a known one but for
  a detail is now refused (section E of the report), one of exactly the same shape (a plain box scanned over a
  short arc) can still lock wrong: only colour or markers can tell; a very shallow relief may still be refused; on the flat-end cylinder scene a
  wide shallow flat still locks about 40 degrees wrong at low noise and the handle and slot are still
  over-refused there (measured 2026-12-26, byte-identical before and after the fix — pre-existing, see
  the report's D section). A known side is
  refused as well when the frame fits worse than is usual for the pass, because the pass itself has
  drifted there.
- **A return that agrees with the platter's rate is taken although other sides look the same.**
  After a loss on the turntable, a place that fits the platter's expected turn is accepted even when
  other sides look alike; if the platter was turned by hand meanwhile, the return is 60-180 degrees
  off (box with a rib: 3 of 6 cases, measured 2026-12-26). It was so before the Continue work. The
  decision should come from the colour of the sides (branch `agent/colour-place`), not from the rate.
- **The turned-frame check on an empty pair list refuses right places on platter scenes** (measured
  2026-12-26, agent pool job j-20261226-134827-87b6, report section F). Running the check whenever the
  stored-view pair list is empty (point 1 of that job, `2bd00012`) fixed the off-centre round part
  (probe_round "platter off 25" arc 180: 26 of 32 wrong -> 0, all refused) and eliminated 94 wrong
  locks in probe_continue for 11 right ones, but on the platter scenes of
  `continue_pass_on_a_platter_in_numbers` it refuses right places at known sides where nothing wrong
  was locked before: three things 28 -> 19 right, uneven 19 -> 11, box 8 -> 0, box off centre 13 -> 4,
  jar + small box 2 -> 0 (wrong 0 in all those rows, before and after). Cause: on a flat platter a fit
  turned about the vertical axis keeps its point-to-plane share within the local margin (0.10) — the
  displaced object points keep their height above the platter and become outliers, but the objects are
  under ~10 % of the frame's points (the frame is mostly platter), so the share drop stays inside
  `TURN_LOCAL_MARGIN` and `fits_turned` calls the frame "alike turned". Tried and measured inert (not
  committed): requiring the turned fit to pass the visibility-conflict gate too — the platter
  dominates the agree count, so the conflict fraction stays under the 0.08 limit and not one row of
  probe_round / probe_continue / both number tables / the slam suite changed. Also analyzed and NOT
  worth trying as-is: an rmse criterion (rmse is computed over inliers only, and the displaced points
  are outliers, so the turned rmse stays at the noise level — same blindness class). Levers that do
  see the displacement: a share margin that scales with the frame's own noise instead of the fixed
  0.10 (the point-2 own-roughness idea — a fixed tighter margin would let noise alone clear a smooth
  round part at high noise and re-open the point-1 wrong locks), the visibility conflict counted over
  the object surfels only (the dominant planar surface excluded from both counts), or the turned
  agreement computed over the object region only.
- ~~**Memory while saving a long session.** All pictures of all passes are built in memory: 7.3 GB on a 15-pass
  session.~~ — done 2026-12-26 ([report](reports/2026-12-26-save-memory.md), branches
  `agent/j-20261225-215824-67b9` and `agent/j-20261226-010203-e1ad`): a save now streams each pass's
  files one keyframe at a time from the data the app holds (shared `Arc`, one pass's snapshot under its
  tracker lock) instead of building a second copy of every pass's keyframes, views, clouds, merged model
  and mesh. Measured on simulated projects: the save's peak over idle was +207.8 MB at 10 passes before,
  +13.8 MB now (9 % of idle; target 15 %), and it no longer grows with the number of passes (+579.0 MB →
  +35.7 MB on a larger 10-pass project). The files are byte for byte the same (folders and `.scancraftz`
  bundles, A/B compared).
- ~~**The first interrupted-save clean-up could delete the only good copy.**~~ — fixed and twice
  redesigned (`agent/j-20261226-010203-e1ad`, `agent/j-20261226-054114-ffea`,
  `agent/j-20261226-113236-2cf8`) after independent reviews, because a user must always be able to
  save again. The design now ([report](reports/2026-12-26-save-memory.md)): a save streams the whole
  new set into its own folder `.scancraft-save-<id>/` (memory target unchanged), writes the record
  (`commit.json`, format 2: paths, lengths, whole-content SHA-256 of every staged and old file,
  place stamps, owner, project file last) and swaps file by file — old file into the save folder's
  `old/`, then the new one into its place, project file last. **A save that cannot finish while the
  app runs goes back at once** (held files retried about two seconds) and says the project on disk
  is unchanged; an unfinished swap exists only after a crash or a power loss. Open (with the lock)
  and every save settle a found record first: finish when every staged file is whole, put back when
  every old file is there (finishing preferred); what fits neither is moved aside as
  `unfinished-save-<date>-<n>/` with one plain sentence — never blocks, never read as project, not
  bundled, not mentioned again. One record at a time; a folder of a program that may still be
  running is left untouched and refuses with one sentence; a record of a newer format refuses.
  Read-only open writes nothing and certifies a whole state or refuses a mix. Raw recordings are
  linked or copied before the project file, originals removed only after the whole save succeeded;
  a failed save removes what it staged (the originals stay in staging); a recorder registers before
  opening its file and a save refuses while one is active; the user's own files and nested projects
  are never touched. The stop/failure matrices cover every hooked `fsutil` operation of
  `project::save_carrying` (overwrite/first save/Save As/add/remove/identical project JSON, two
  interrupted saves in a row, an app version in between), and after every case a clean Save must
  succeed and leave exactly its own files. **Open:** equivalent per-operation stop/fail matrices for
  the app's ZIP rewrite and raw-copy sequences, and re-measuring the tester's real 15-pass session
  in the app.
  Since 2026-12-31 ([report](reports/2026-12-31-fix-app.md)) a save or bundle write that fails on a
  full drive says so, with the free room and what to do, and so do the copies of raw recordings and
  pass folders that stop a save. **Open:** try it, and a switched-off network folder
  during a capture, on Windows.

### 4.19 Hybrid HD, handheld: what the 2026-12-26 test scans showed (2026-12-26) — open

Report: `docs/reports/2026-12-26-hybrid-quality.md`. Fixed on `agent/hybrid-quality`: rough clouds (one-layer fusion)
and holes on dark paint (the dots fill them, fused only). Left open:

- **Dark paint** is read much better on `agent/faint-stripes` (2026-12-29, `docs/reports/2026-12-29-faint-stripes.md`):
  63-73 % of it is right within 1 mm (before 25-65 %). Not merged, not tried live. Glossy black and a higher weight for
  the filled points are open, and one wedge of table 5-6 mm too high at the end of a recording (too few pictures after it).
- **Dots in tracking.** Dark objects lose tracking because most of their pixels are missing there. Letting the dots
  track needs a guard against flat surroundings on which a frame can slide.
- **Closer than 200 mm** the part leaves the depth window. The app warns (Too close), but goes on tracking the desk.
- **Loose specks** beside steep edges, where the dots see into shadow.
- **One-layer fusion for Full-field HD, VCSEL and Full-field + Marker** is not measured.
- **The object turned by hand** in front of a scanner that stands still: tried on two recordings with the AI mask
  (`docs/reports/2026-12-26-hand-turned-ai-mask.md`). Built on `agent/hand-turned`: Track Again with "Track only the
  object", and the live AI mask in Hybrid HD, about a quarter of a second behind. The clouds agree with normal passes to
  about 0.1 mm. Not tried with the scanner. Open: round objects drift (only their colour shows the turn); about the last
  half second of a live pass is not used.
- **Live, by hand: a wrong place was sometimes kept** (2026-12-27) — fixed on `agent/combined-1227`. The cause was not
  the return after a loss but a slip in a fast turn: within three pictures the object lay 17-25 degrees off, with about
  twice the usual residual, and was fused there. Such a place is now followed but not stored until the object fits as
  before, and given up after 20 pictures (`docs/reports/2026-12-27-hand-turned-slip.md`). Open: the pictures held back
  leave the new side without a model, so a turn to a side never seen can lose the object more easily.

### 4.20 One tracking mode that uses whatever is in view (user, 2026-12-26) — studied, nothing decided

The user's question: now that several tracking modes work, could one "universal" mode track whatever it finds, sometimes
markers, sometimes shape or colour, sometimes a mix? Could a laser pass be tracked by features, and which other
combinations make sense?

Study: `docs/reports/2026-12-26-universal-tracking.md` on `agent/j-20261226-191549-aaff` (simulator only, no app
change). Its answer: use several clues on the same part, but keep the tracking choices. In 1 152 simulated frames the
combination placed 645 and none wrong; the best fixed choice, known only afterwards, kept 900. A growing marker map with
stickers on the block and on the desk accepted 60 wrong poses. Proposed order:

1. The preview suggests a mode and says why; the user still says what moves.
2. Full-field HD with markers: bridge short gaps in a recorded pass by shape, with a second check when the stickers come
   back. The first step that needs code, offline only.
3. Cross Lines: try the existing stream that also projects dots before tracking on the raw infrared picture. Single Line
   stays on markers.

### 4.21 Check Pass… in the app (2026-12-26) — built on the simulator; real passes and the Windows window open

The pass check (`scancraft-refine`, reports `2026-12-24-pass-check-real.md`) has its button: "Check Pass…"
in the pass menu beside "Track Again…", disabled with the library's own refusal as its tooltip. The run is
a background job on a copy of the stored frames with the library's progress and Cancel; the answer says in
plain words whether the pass was found good, could not be judged, was only partly checked, or what changed (frames moved and how far,
set aside, not checked, the library's warnings), with New / Before / Both and Use the Result / Reject. Using
it is one undo step named "Check Pass" on a new tracker built from `report.apply(frames)`; the pass keeps its
coordinates, cleaning and the table cut go with "clean it again", colour pictures move with their frames, and
the pass remembers the check in the optional project-file field `checked_pass`. Design and the table of every
place a pose is stored twice: `docs/architecture/scan-sessions.md` "Check Pass", report
`docs/reports/2026-12-26-check-pass-button.md`, pictures `docs/design/check-pass/`.

Open:

- **Not tried on real passes or with a real scanner.** The app tests run on the simulator (a turned group of
  frames repaired, undo/redo bit for bit, save/reopen/bundle, Continue Pass, Track Again after, colour
  pictures, every refusal); the nine private real passes of the library report have not been through the
  button, and the card has not been clicked through in a Windows window (screenshots under Xvfb at
  1600×1000 and 1024×700, `docs/design/check-pass/`).
- **The check judges a part that would be set aside against right pairs of this pass whose views
  differ as much** (report `2026-12-26-check-pass-button.md`, section "Gaps and drift"): fit alone may
  set it aside only where the pass measured such pairs, seen-through against their share, and where it
  measured none the part stays where it is stored. Linking, grouping, solving, the main part and
  `max_set_aside` are the base check's; no rule looks at gaps. Known limits: a side turned 12° across a
  long gap, or 90° on the block scenes, can be left not checked when the pass's own right pairs at that
  view difference fit or see through as poorly (the app gap test and the review matrix count these); a
  10° jump half-way and a half pass turned by 72° can still be left wrong or worse while reported as
  changed (finding 6 of the third review).

Repaired 2026-12-31 on constructed cases and the simulator only, not measured on recordings (report
`docs/reports/2026-12-31-fix-check-pass.md`, with the list of what to measure): the turntable judge no longer
refuses a repair because another stretch could not come closer; pictures that cannot see a move no longer refuse
it; the drift check follows a refusal and places jumps; refusals say why; pictures of discarded frames and frames
without a log row are no longer paired by guess.

Left out of that repair:

- **Coverage in long passes (judge-4).** The fix would accept the run 792 to 819 of the recording HC1, which failed
  only on coverage and made frames 798 to 800 worse. Such passes now at least get the drift check.
- **Votes above 300 pictures (judge-5).** Fixing it changes which pairs vote on measured passes. It is rare, and only
  a gain is lost.
- **A good main frame condemned on few points (refine-core-2).** A real fault, but the fix changes which frames the
  shape check sets aside on measured passes and weakens its guard against half-turned runs. Count on recordings first
  how many frames `prove_main_places` condemns.
- **Carrying a correction to discarded frames (refine-core-3).** It would change the exported poses of discarded
  frames. It is rare, and Undo helps.

### 4.22 Crash with a pass of more than 5.6 million points (user, 2026-12-27) — fixed

The app ended right after a Hybrid HD pass of 5.75 million points was stopped: all points of a layer were in one
graphics buffer that grows in powers of two, and 335 MB is over wgpu's default limit (256 MB). In every version
up to 0.4.0. Nothing recorded was lost. Now a layer's points are split over buffers of 4.2 million points, meshes may
use as large a buffer as the graphics card takes, and a graphics error nobody handles no longer ends the
app: the scene that caused it is left out until something else is shown, with a message. Tests on the real graphics
card in `crates/scancraft-render/src/scene.rs` (skipped without one).

Open: a mesh over the graphics card's own limit is not drawn and only the log says so.

### 4.23 Cross Lines without stickers: the user's desk scan (2026-12-27) — two causes fixed, live check open

`docs/reports/2026-12-27-cross-lines-desk.md`. The dot tracker could start on pictures from before the projector was lit (then
every later picture was lost), and it saw only the scan's distance range. Now a handheld pass tracks on all the dots reach
and gives up a model of unlit pictures (`PipelineOptions::wide_dots`, recorded per session). Replayed, shape alone places 521 of
957 pictures (before: none of the lit ones) with one long loss, at a transparent bag.

Open: Color is worse than shape alone where the colour pictures are dark; the time per picture live; a longer turntable pass
(open issue 1 of `docs/reports/2026-12-27-cross-lines-feature.md`).

### 4.24 Hybrid HD, handheld: pictures lost because the fringes are older than the dots (2026-12-27) — fixed, not tried live

The fringe images are taken about 30 ms before the dots. A moving scanner shifts them against each other by up to 6 px, and
the matcher looked only 1.5 px around the dots' match, so whole pictures lost their depth. Now the shift is measured
per picture (`crates/scancraft-hybrid/src/movement.rs`, `docs/reports/2026-12-27-hybrid-time-gap.md`). Four handheld
passes: 390 lost pictures -> 164, about 12 % more points. New passes record the rule; older ones replay as they ran, and
Track Again uses it.

Measured since (`docs/reports/2026-12-27-hybrid-instant.md`, by GPT Astra, no code): the colour picture is taken 1 to 5 ms before the
fringes, not 30, so colour lies where it belongs. The four fringe pictures span 20 ms; movement leaves a ripple of about 0.07 mm at
50 mm/s and 0.17 mm at 170 mm/s in one picture, below its noise (0.28 to 0.36 mm). Correcting either changed the scatter of the
four finished handheld clouds by less than 1 % on average, so both were dropped. Neither is the reason for rough clouds.

**Open, found on the way: turntable passes stand on a knife's edge.** The same slow recordings, with depth changes far below the
noise: one pass (Feature, nothing lost) came out up to 11 degrees elsewhere, another (Color) lost 183 instead of 34 pictures.
As recorded, the four Color passes lie 1.7 to 5.6 degrees rms from a steady turn and one of three Feature passes 3.4 (a check
only, never a pose).

### 4.25 Continue Pass cannot locate a dot-tracked Cross Lines pass (review F3, 2026-12-27) — fixed, not tried live

The dot tracker was given the fused laser lines to find its place in, but sees dense dot depth: 0 of 479 pictures
placed on a desk recording cut in two, with Color and with Feature. Now the pass keeps the corners of its colour
pictures with their surface points (`pass-<id>/places.bin`, setting `dot_place`); a continued capture is placed by
them and checked by the surface. On the same recording it finds its place with the 2nd picture and places the
47 pictures the uncut run places too (tracked as Feature: median 0.9 mm, worst 1.8 mm from it; looking back at earlier parts
0.1 mm, worst 1.4). The recording is a USB Color one, so it has colour pictures; a USB Feature pass had none until it was
made to record colour as well (same evening). A pass without this file is refused with the reason, and so is every
turntable pass in this mode. Numbers and why the shape alone is
not enough: `docs/reports/2026-12-27-cross-lines-feature.md`, last section.

Open:

- Not tried on the scanner. The colour stream starts about 3 s after the depth; no place is found before that.
- Cross Lines + Feature **with colour over USB** is new and untried: the requests are those of Cross Lines + Color (ran clean),
  but it is the first thing to check (report, section 7, item 0).
- A print that repeats (two labels of the same kind, wallpaper): when the pass has seen only one copy and the scanner looks at the
  other, the place found is off by the distance between them, and a flat surface does not show it. Pictures cannot tell.
- A plain surface close up has few corners: some places need 10-50 pictures or are not found (nothing is added then).
- Cross Lines + Color takes the scanner's projected light for features of the scene; its poses drift by up to 36 mm
  from those of Feature on this recording, with and without a stop.
- A continued Color capture that loses its place does not come back by the pictures of the captures before (they are
  used only at its start): 99 of 214 pictures placed when going on at an early part.
- Turntable passes in this mode cannot be continued: on the laser lines they never find their place (simulator, 0 pictures
  in 32 runs), and the desk in their pictures stands still while the object turns.

### 4.26 AI Object: easier to reach and use (owner, 2026-12-27) — built, tried with the real models and the simulator, real scan open

The owner's wish: "better integration of the AI object segmentation … more userfriendly to reach and use". Built on
`agent/ai-easy`: one name and icon on both stages, one box round the object in Clean instead of three steps (lost pictures have no
vote, everything that goes is red and counted, every way out stops the run), the engine's figures in a closed Details
fold. On Scan: Capture Everything / Only the Object in Scan Setup and in the card, a large colour picture to mark the
object in, one state behind every message, what was left out and why after Stop, the object forgotten with the scanner
and the project. Report: [2026-12-27-ai-object-easy](reports/2026-12-27-ai-object-easy.md). Names and texts:
`docs/architecture/ui-wording.md` (AI Object, Picture, AI models, Details, Capture, Choose the Object).

Open:

- **Try it with the scanner**: whether the live preview keeps up with the larger picture (also over Wi-Fi), how much of a
  neighbour comes along while the mask is late, and the message for a computer without a suitable graphics card.
- **"Not the Object" while scanning** names the object by one point of what was found, so it may shrink to a part; Clean
  uses the box of what was found.
- Clean's 3D view while the tool is open (only its pass shown) has no test of its own.

Decided for later, not in this round:

- **A better answer to a single click.** Asking again with a box round the first answer, up to four times, found the
  whole object for 57 instead of 28 of 100 clicks (small models, Python test); a box drawn by the user is still far better.
- **Clicking the object in the 3D view** instead of in a picture.
- **A proposed object without a click** (what stands in the middle, or on the table).
- **Taking the object over to the next aligned pass**, so that only the first pass needs a click.
- **The download with progress and Cancel in a slot of its own**, so that other work goes on meanwhile.
- **Try Again on the processor** when the graphics card fails.
- **Exclude Area while scanning** (from an older, never merged branch of November): the reverse of Only the Object. The
  clicked thing (a hand, a holder) is cut out and everything else is captured.

### 4.27 GenCAD and GenCAD-3D: from a scan to an editable CAD model? (user, 2026-12-27) — idea, to be looked into later

The user wants to know whether these two AI models could do something for us. A first look at the papers and project
pages, nothing tried:

- **GenCAD-3D** (geometry to CAD) is the one that fits: it takes a point cloud (4,096 points in training), one with
  normals, or a mesh of 2,000-4,000 vertices, and writes a CAD program. Its authors also tested it on 51 printed and laser-scanned
  parts; the paper reports about 59 % command accuracy and 16 % invalid programs there (numbers from a summary of
  the paper, to be checked). Code under the MIT licence, weights on Hugging Face (their licence not checked).
  [Page](https://gencad3d.github.io), [paper](https://arxiv.org/abs/2509.15246), [code](https://github.com/yunomi-git/GenCAD-3D).
- **GenCAD** (one picture to CAD) was not tested on photos of real objects, and its code states no licence, so none
  of it may be copied. [Page](https://gencad.github.io), [paper](https://arxiv.org/abs/2409.16294).
- Both know only sketches of lines, arcs and circles that are extruded, up to 60 commands (stated for GenCAD-3D): no
  revolves, no fillets. That suits brackets, plates and housings, not free-form parts like a controller or a bent shell.

What would have to be found out: the licence of the weights and the training data; the time per part on a normal graphics
card (trained on an 80 GB one); what comes out for our own scans of a simple bracket, and how far its surfaces
are from the scan. A cheap first test needs no change in ScanCraft: export a cleaned mesh, reduce it, run their code on
a PC with a strong graphics card. Useful at best as a proposal that ScanCraft then fits to the
scan and measures (planes, cylinders and axes already come from `scancraft-align::fit`), never as the result itself. Related:
the scan-to-CAD line in `docs/architecture/merge-and-ai.md`.

### 4.28 Turntable passes: the capture region depends on the frame it is taken from (2026-12-28) — open, found on the simulator

Found while looking into a test that failed on a busy computer
(`track_again_keeps_the_motion_the_run_ended_with`: it compared with the live pass; it now compares
with the same recording scanned as if the part stood still). One simulator recording (Marker, Auto
motion, 1 degree a frame, 26 table stickers, static wall behind the turntable), tracked again with
the turntable switch set to different frames:

| switch at | region radius | points | what is in it |
| --- | --- | --- | --- |
| 660 / 720 / 780 ms | 191-193 mm | 94-97 k | part, platter **and a piece of the static wall** |
| 840 / 900 / 1080 / 1200 ms | 141-149 mm | 49-54 k | part and platter |
| 960 ms | 117 mm, plane 7 mm higher (the platter's top) | 22 k | part, without the platter |

- The part (vase, cylinder, block) is there in every case. What comes and goes is scenery: the wall
  does not turn with the part, so where it gets in it is fused in the wrong place.
- Open: take the region from several frames, or drop what does not turn with the part. Not looked at:
  whether the region varies as much on real turntable recordings.
- 2026-12-30: without any region (the real black platter) what does not turn with the part is now left out of the
  fused cloud ([still-crop](reports/2026-12-30-still-crop.md)). A pass with a found region stays as it was, so the table above still holds.
  Tried on real recordings (sections 6 and 7 there): from 240 degrees of tracked turn on most of the surroundings go and nothing of the part. Open: a live
  scan with it; perhaps the same rule inside a found region.

### 4.29 Turntable + Color/Feature: with the object outside the depth range the pass follows the still background (2026-12-29) — fixed for Full-field HD; Hybrid HD built 2026-12-31 on the simulator, real scans to be checked

Seen in the five recordings of 2026-12-15 (range 250-500 mm, box nearer than that): the pass says "tracking" and the poses
stand still while the colour pictures turn. Numbers in `docs/reports/2026-12-28-turntable-firm.md`, last section. The range is
200-600 mm since then, so it needs an object nearer or farther than that and something still within it. Idea: colour matches
that move steadily while the shape stands still should end as lost, with a hint about the distance.

**Second real case (2026-12-30, Hybrid HD + Feature, game controller on the turntable, USB): part too near, still cup behind it.**
The turntable's axis stood 248 mm from the scanner, so the part (radius 86 mm) came as near as about 169 mm in every turn, below the
200 mm the mode measures from; a white cup behind it gave 76 % of all points. The pose was right for 25 s, then followed the cup: from
30 to 57 s every frame counted as tracking while the angle ran 20 to 80 degrees behind the platter, and all of it was fused; 1,127 of
2,647 frames were lost. The same part with the axis at 318 mm (2026-12-20, cup 49 % of the points) lost none of 1,675. With everything
beyond 315 mm cut off in a replay (cup and cube gone) the first 30 s keep 44 of 583 frames, so a crop of the background does not save a
part that stands too near. Open: (1) say it while scanning: once the axis is known, axis distance minus part radius against the near limit ("Move the scanner
about 7 cm back"); today only frames that are mostly too near are held (184 here) — **built 2026-12-31**, see
 `docs/reports/2026-12-31-distance-hint.md`, not tried live; it is silent where the platter is seen (to do). (2) the still-background
 notice covers Hybrid HD with Color, and with Feature when colour is recorded (`docs/reports/2026-12-31-background-notice-hybrid.md`):
 it speaks when the print turns and the poses do not follow it, or when the pictures move where nothing is measured and the poses stand
 still; the wrong frames go out with their pictures, and nothing is fused until the poses are proven again. Three reviews, their findings
 fixed (`docs/reports/2026-12-31-notice-fixes.md`), among them the POP 4's finer colour picture. Not in a test build yet.

**Fourth real case: dark pictures (replays of 2026-12-31).** Five Hybrid HD + Color turntable passes of 15 December, taken without the white
lamp (median brightness 16 of 255, with the lamp 65-85). In two of them a printed jar turns about 2 degrees/s for 26-34 s and every frame is
"tracking" (624 of 624, 406 of 451) with poses that stand still (0.02-0.17 degrees/s): the present version (31b) follows the still things
behind it. The colour tracker has no support in a single frame (512 of 624 `RefusedWeak`, too few features with depth), so the shape leads
from start to end and nothing says so. The still-background notice does not speak either: it needs the same features. A box in a third
pass is missed the same way for 194 frames before it gets lost; in a fourth the notice takes the wrong start out. To do: (a) find the
print in dark pictures (feature threshold by the picture's own contrast), (b) in Color on a turntable say when no picture has helped for
some seconds ("too dark or too little print") instead of a plain "Tracking". Both change tracking: replay the twelve good recordings.

**Third real case (same day, scanner moved back: axis at 322 mm, tilt 20 degrees, cup taken away).** Only a cube of about 4 cm was left
standing beside the turntable, at 375-400 mm: 18 % of the points. It was enough: 556 of 2,528 frames tracked, the angle ran at 1.9 instead
of 4.2 degrees per second from the first second. A replay with everything beyond 370 mm cut off tracks 2,491 of 2,528, so here the still
crop is the remedy, and it has to work from the first seconds, before the poses are right.
**What is left then is a silent slip:** in the 16 s in which the controller's dark back faces the scanner (3,500 points on the part, 18,000
from the front) the angle advances at 1.0-2.6 degrees per second while every frame counts as tracking; 37 degrees are missing, and again one
turn later. The lamp does not cost points there (one turn each: 9,700 with, 9,400 without; back 3,500 and 3,200). On 2026-12-20 the same cube
stood on the turntable below that back and turned with it: never fewer than 8,900 points, no slip. (3) **Done the same day for passes that
record colour** (`agent/feature-pictures`, `docs/reports/2026-12-30-feature-pictures.md`): a Feature pass in Hybrid HD on a turntable reads
the turn from its lit pictures as a Color pass does. This recording, cut at 370 mm: 2,524 of 2,528 frames, no slip, and Check Pass closes
the turn (4.3 -> 0.07 mm). Still open: without Record colour, in Full-field HD and by hand the shape alone can slide unnoticed, and with
the cube in view (nothing cut) half of the frames are lost in both modes.

Fixed on `agent/j-20261229-223954-8b0f` (report `docs/reports/2026-12-29-still-background.md`): the still-background notice
(`crates/scancraft-pipeline/src/still_background.rs`) samples the pass's pictures on device time and alarms when matches move
steadily, have no depth in the scan's range, and the scanner's pose does not explain the motion (proven only through matches
with measured in-range depth). The frames end as lost, nothing more is fused, the keyframes fused since the last honest
interval are discarded (restorable in the Browser), and the user gets one plain sentence with the measured distance when
known. It runs on turntable Color/Feature **Full-field HD** passes only and is recorded per session in the capture settings,
so older passes replay as they were made. Simulator: far-box tracked-wrong 419 -> 73 and near-vase 152 -> 22 over 3 seeds;
25 honest rows and all 39 tracking-benchmark cases identical with the notice off and on; 0.27 ms/frame honest,
0.89 ms/frame worst case.

Open limits (as of 2026-12-30; Hybrid HD is covered since 2026-12-31, see point 2 above — it is never held, so it needs no depth image
there, and a match beside measured surface no longer counts as blind): Hybrid HD is not covered. The five recordings of 2026-12-15 that opened this item were Hybrid HD
(HANDOFF, "Moving scanner"), and its host stereo does see a plain part inside the window (~81 % of the frame's depth
pixels valid, measured with the gate lifted in a scratch copy) — the earlier "identical signatures" defence was wrong
and is corrected in the report. With the gate lifted the notice alarmed only on honest Hybrid rows whose notice-off
baseline was already broken (median pose error 10-120 deg) and stayed quiet on every right-tracking row, but two
things still block enabling: the held path passes no depth image for Hybrid HD (`still_background_frame_depth` is
Full-field HD only), so `judge` can never return Release and an alarmed Hybrid pass would hold until the pass ends;
and the alarming matches are rim/occlusion-edge pixels, so the stated reason "the moving surface has no depth in
range" would be wrong where host stereo has depth. Direction: give the held path the host-stereo depth image and make
the blind test neighbourhood-aware (a match is blind only when no in-range depth lies within R px of it). Also open:
one near-vase Color seed of 3 is not noticed (the tracker loses before the evidence accumulates); the notice judges
only while the pass claims to track; no live scanner check yet.

Review 2026-12-30, fixes on the same branch (report "After the review"): the release after a too-near alarm now restarts
the turntable region search and the pose estimator when nothing was kept, so the pass scans the part that came back into
range (before: it idled silently, the region found around the wrong scene cutting the part away); the sampling gap stays
short when half or fewer of the reference's features still match, so a fast turn and a turn after a still start are noticed
(far vase 4 deg from the first frame, far box still-then-4 deg, far vase still-then-1/2 deg, all pinned by tests); Track
Again's answer names the frames the notice held and the keyframes it took out. Still open: the far vase at 4 deg after a
still stretch on some noise seeds is misread as a passer-by (the walker heuristic's centroid test on a sparse, changing
match set shifts past its limit) and the tracker keeps following the background there — fix direction per-pair consistency
or an extent-aware walker test, to be measured on real passer-by scenes first; a steadily scrolling background behind a
still, correctly tracked part raises the same signature as the part itself out of range (picture and depth cannot separate
the two; a fix needs the turntable region, is the moving group inside the part's volume) — pinned by a unit test as a
documented limit; the tracking benchmark off against on was run on this branch after the fixes (full set, seed 1, 39
cases): all 39 exactly the same quality numbers, no limit crossed.

Second review 2026-12-30 (report "Second review"): the release that restarts the world frame now also voids the colour
keyframes taken in the ended frame — the pipeline resets the recorder, the worker and app clear the pass's copies, the
replay clears its pictures (pipeline and app tests, mutation-proven); before, a stale keyframe at the old pose skipped
the first in-range colour frames and was projected onto the new model on Stop. The turntable-volume fix proposed for
the scrolling-background false alarm was measured unsafe (no region on the far-box alarms; a region built around the
wrong scene on the near-vase alarms) and not implemented — the limit stays pinned by its unit test. A
descriptor-stability gate tried for the far-vase still-then-4-deg miss was refuted (the symmetric vase chains 22/25
and 31/34 descriptors; near-vase seed 1 never reaches the walker test at all) and reverted — that miss stays open with
the measurements in the report. `honest_scenes_stay_quiet` now classifies every baseline (6 clean / 1 lagging / 17
broken of 24 Full-field HD rows, zero alarms, zero changed) and the gated-off Hybrid row no longer counts as evidence;
the fast-turn test's near-scene bound is per-case (noticed, or zero wrong frames, or the one pinned near-vase seed-1
miss at 14 wrong).

Repair of 2026-12-31 ([fix-tracking](reports/2026-12-31-fix-tracking.md), simulator and unit tests only): when the notice
finds that the poses stand, it takes back from where they began to look wrong (also across a lost picture); a colour map
that the take-back emptied is found again once the poses are proven, or the screen says that colour is lost; two
thresholds follow the large colour picture. Also there: a continued turntable pass no longer cuts off what lies above or
outside the old volume, and the joint fit keeps the still scene across a pause. Open: the list "To measure on real
recordings" in that report; in ordinary turntable Color passes there is no keyframe print to fill an emptied colour
window from (only hand-turned passes keep one).

### 4.30 Left out of the 2026-12-31 repair plan ([report](reports/2026-12-31-fix-app.md)) — open

- A save never reports success while a file it had to remove stays (pinned by tests; nothing is lost).
- An interrupted bundle recovery keeps its copy; cleaning it up needs new state in the tab and the
  working folder.
- A speed fix in Windows code that could not be run.
- Flatten by the normal rule would leave the steep sides of a bump standing: not changed.
- Two Sides does not carry "contested" over (needs a new field).
- The memory estimate of old trackers in the history is coarse; steps drop later than they could.
- Turntable recordings after a Track Again result for the object alone: compare poses, held frames,
  points left out and the one-layer choice with an untouched pass, on real recordings.
