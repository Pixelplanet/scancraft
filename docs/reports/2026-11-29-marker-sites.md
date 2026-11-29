# Marker sites: halos, curved sheets and cut-outs (2026-11-29, branch `agent/j-20261128-230656-d02c`)

Task: every listed marker site that is a hole in the scan must be filled flush with the true surface
(curvature continued) by Reconstruct and Make Solid: sites with an empty halo on curved surfaces,
sites with a thin ring, and the cut-outs of Revo's Fused export (`*_marker_holes`), without filling
real holes (screw holes, bores, slots). Numbers below are from `synth_eval --truth-isolation
--no-align` on the 30 synthetic scenes (generated with the repository's `synth_scenes`), baseline =
the base commit `cbdf027`, "after" = the last commit of this branch.

## What changed

| Where | Change |
| --- | --- |
| `crates/scancraft-mesh/src/solid/sites.rs` (new) | `marker_sites(&[ListedMarker], surfels)` decides which listed markers are sites. As before: a point within 3 mm of the centre, radius not below 2 mm. New: **cut-outs**. A marker with nothing within 3 mm is a site when the cloud round it is a round hole of a sticker's size in a sheet (16 directions, at least 10 with surface facing like the sheet, nearest-but-one surface point at 4.5-7 mm mean radius and within 2 mm of round, nothing but the far face in the middle 3.5 mm, no wall facing the axis along the rim). `cutout_normal` gives the sheet normal. Exported as `scancraft_mesh::solid::{marker_sites, ListedMarker}`. |
| `solid/markers.rs`: `Sheet` | The height windows of the cut, the annulus, the widening of the cut over an empty halo and the mesh fairing were taken round the **tangent plane**, so on a curved part the far side of the annulus and the reference ring of the halo test lay outside them (on R 60 the halo test had 5-23 % occupancy where 50-65 % is true: `widen_over_sparse_rings` never ran, and the partial-cover rule then left up to half the site open). They are now taken round a coarse robust conic of the sheet fitted to the points facing the site (staged windows 9 -> 16.5 mm; later stages admit only samples whose normal agrees with the fit so far, so a crease's other face, a base plate under a ball, stays out; the neighbours' sticker points are left out). Flat sheets get exactly the old windows (`Sheet::FLAT`, early out). |
| `solid/markers.rs`: `Quadric::fit_conic` | The conic fit (exact on spheres and cylinders) started its fixed point from the plain quadric's curvature, which overshoots on a wide ring of a ball (centre +0.44 mm on R 15). The curvature kappa is now searched (grid, then golden section) with the other terms fitted for each value. |
| `solid/markers.rs`: cut-outs | A site without a sticker in it (nothing within 4.5 mm of the centre, nothing standing 0.25 mm proud) whose annulus RMS exceeds 1.2 x `fit_rms_max_mm` is left to the solve and the hole filler instead of filled from a ring fit that is a guess (1-1.4 mm wrong beside a crease). |
| Query radii | `site_cut`, `site_fit` and `fair_one` look for points in a ball that includes the sheet's sag (a ball of R 15 lies 5.7 mm off the plane at r 11.5). |
| `crates/scancraft-synth` | `app_pipeline::markers_on_surface` mirrors the app after the switch to `marker_sites` (`OLD_THREE_MM_RULE=1` gives the old 3 mm rule for before/after runs; scene generation untouched). The known-failure test `known_failure_cut_out_marker_sites_are_filled` is now `cut_out_marker_sites_are_filled` and passes (and fails with `OLD_THREE_MM_RULE=1`). New: example `marker_debug` (cut radius, annulus coverage, fill points against the truth, radial occupancy per site) and `scripts/marker_sites.py` (per-site report of two eval runs, `--failing`, `--data` for totals by kind of site). |

## App change that is still to do (not done here: `apps/**` belongs to another worker)

`apps/scancraft/src/app_project.rs::markers_on_surface` (about line 114) keeps the old 3 mm rule.
Replace its body by a call into the library and keep the signature:

```rust
pub fn markers_on_surface(map: &[PassMarker], surfels: impl Iterator<Item = (Vec3, Vec3)>) -> Vec<Option<Vec3>> {
    let listed: Vec<scancraft_mesh::solid::ListedMarker> = map
        .iter()
        .map(|m| scancraft_mesh::solid::ListedMarker { centre: m.centre, normal: m.normal, radius_mm: m.radius_mm })
        .collect();
    scancraft_mesh::solid::marker_sites(&listed, surfels)
}
```

`MARKER_ON_SURFACE_MM` and `MIN_STICKER_RADIUS_MM` are then also in `scancraft_mesh::solid::sites`
(same values, 3.0 and 2.0). The app's test `markers_on_surface_matches_a_brute_force_search`
pins the 3 mm rule and needs a cut-out case or a different oracle (the cut-out behaviour is tested in
`solid::sites::tests`). Until this is done the real app still drops cut-outs: **all gains below for
cut-outs only show in the app after this change**; the halo / curvature gains need no app change.

## Measurements (per-site, label isolation, Reconstruct and Make Solid)

Pass = the eval's own checks (open share <= 2 %, |centre| <= 0.05 mm, site RMS <= 0.05, ring <= 0.05,
curvature followed, probes). Totals over the 15 requested scenes (119 sites):

| | Reconstruct before | Reconstruct after | Make Solid before | Make Solid after |
| --- | --- | --- | --- | --- |
| sites passing | 53 | 96 | 64 | 82 |
| sites left open (> 2 %) | 59 | 10 | 2 | 2 |
| median open share of the open ones | 0.88 | 0.13 | 0.36 | 0.36 |
| centre off by > 0.05 mm | 12 | 10 | 31 | 20 |
| median abs centre error | 0.005 | 0.005 | 0.017 | 0.011 |

By kind (curved scenes = all but `flat_*`, `plate_*`, `shell_*`; `--data` option of the script):

| Kind | Reconstruct before -> after | Make Solid before -> after |
| --- | --- | --- |
| cut-outs, curved (37) | 0 -> 28 pass, 37 -> 4 open | 24 -> 30 pass, 8 -> 3 centre > 0.05 |
| cut-outs, flat (8) | 0 -> 7 pass | 1 -> 8 pass, median centre 0.033 -> 0.007 |
| halo sites, curved (23) | 12 -> 19 pass, 11 -> 3 open | 11 -> 14 pass, 7 -> 6 centre > 0.05, median 0.032 -> 0.011 |
| thin-ring sites, curved (7) | 6 -> 6 | 5 -> 6 pass |
| plain sites, curved (21) | 18 -> 19 | 10 -> 11 |

(The task text counted 58 thin-ring and 21 halo sites: that count includes the `flat_`, `plate_`
and `shell_` scenes and the table markers; here only the sites on the part itself count.)

The named cases:

| Site | Before (Reconstruct / Make Solid) | After |
| --- | --- | --- |
| `dome_r60_markers` M4-r18, halo 9.75 | open 0.30 / ok | ok / ok |
| `dome_r60_markers` M8-r33, halo 12 | open 0.41, centre -0.092, 0/9 / ok | ok (+0.005) / ok |
| `dome_density_steps` M8-r33 | open 0.54 / +0.046 | ok in Reconstruct (+0.004); Make Solid +0.055 (the whole neighbourhood is +0.05: the solve, not the site) |
| `grazing_cylinder_r30` M4-65 | open 0.45 / -0.171, 0/9 | open 0.28 (data ends there) / -0.034, 7/9 |
| `saddle_markers` M4 (halo 9.75, ridge in the ring) | +0.204 / +0.198 | +0.208 / +0.208 (**not fixed**) |
| `ball_r15_markers` M1..M5 | 3 of 5 failing / 5 failing | M1-top only (+0.046) / M1..M4 ok, M5-62 -0.054 |
| `*_marker_holes`, all 45 cut-outs | 45 open (0 pass) / 25 pass, 10 centre > 0.05 | 35 pass, 5 open, 2 centre > 0.05 / 38 pass, 0 open, 3 centre > 0.05 |

Probes passed (all features of the scene), before -> after (of the total after):

| Scene | Reconstruct | Make Solid |
| --- | --- | --- |
| dome_r60_markers | 81 -> 90 / 93 | 78 -> 82 / 93 |
| dome_r60_marker_holes | 9 -> 84 / 93 | 84 -> 84 / 93 |
| dome_density_steps | 93 -> 95 / 99 | 57 -> 67 / 99 |
| grazing_cylinder_r30 | 42 -> 42 / 50 | 31 -> 38 / 50 |
| saddle_markers | 53 -> 52 / 77 | 54 -> 56 / 77 |
| saddle_marker_holes | 5 -> 62 / 77 | 62 -> 68 / 77 |
| ball_r15_markers | 46 -> 66 / 72 | 30 -> 58 / 72 |
| ball_r15_marker_holes | 3 -> 54 / 72 | 30 -> 58 / 72 |
| cylinder_r15_markers | 59 -> 58 / 61 | 53 -> 51 / 61 |
| cylinder_r15_marker_holes | 6 -> 59 / 61 | 47 -> 57 / 61 |
| cylinder_r65_markers | 69 -> 69 / 70 | 68 -> 68 / 70 |
| cylinder_r65_marker_holes | 5 -> 68 / 70 | 68 -> 68 / 70 |
| flat_markers | 81 -> 81 / 85 | 81 -> 81 / 85 |
| flat_marker_holes | 8 -> 80 / 85 | 39 -> 81 / 85 |
| plate_screws_bosses_ribs | 63 -> 63 / 75 | 66 -> 66 / 75 |
| shell_two_pass | 74 -> 75 / 135 | 24 -> 26 / 135 |

**Screw holes and bosses are unchanged** (`plate_screws_bosses_ribs`: the same probes, the same
diameters 2.97 / 2.96 / 4.29 / 4.26 mm in Make Solid; `shell_two_pass`: screw_hole-1 in Reconstruct
1 -> 3 of 3, the rest the same). No hole of the plate was filled, no marker of that scene is a
cut-out. The old `solid/holes.rs` through-bore rule was not touched; cut-out recognition has its own
bore test (a 5.5 mm bore wall facing the axis is no cut-out).

Run time (all 30 scenes, sum of the per-scene stage seconds, 4 cores): Reconstruct 18.4 -> 27.2 s,
Make Solid 175.8 -> 214.8 s (the coarse sheet and the curvature search; flat sites stop early).

## What still fails (after)

- **Ridge beside a site** (`saddle_markers` M4, M7-band, M8-band; `saddle_marker_holes` M7/M8-band):
  the ring holds a 0.8 mm ridge the quadric cannot follow and the fill ignores it (+-0.05 .. 0.27 mm).
  M8-band went from 21 % open to closed but 0.05 mm worse in the centre in Reconstruct (the cut
  now widens over the halo to 12 mm, as it should; the fill cannot carry the ridge). The band
  continuation (`sitefit.rs`, m <= 3 angular orders) is too coarse for an 8 mm wide ridge on a 12 mm
  circle. In Make Solid the cut-out band sites M7/M8 were +0.003 / +0.07 mm through the generic hole
  filler and are +0.098 / +0.14 now: a **regression** for these two sites (the other 43 cut-outs
  improve).
- **Data limits:** `grazing_cylinder_r30` M5-75 (no points near the centre: 64 % open, partial rule),
  `cylinder_r15_markers` M4-80 (11 % open), `flat_markers` M8-edge (13 %), sites that touch the end of
  the scan: the patch stays inside the sheet that was seen (deliberate, `PartialCover`).
- **Cut-outs touching the edge of the part:** `dome_r60_marker_holes` M7-r33 (13 % open) and M9-rim
  (38 %), `flat_marker_holes` M8-edge (12 %), `cylinder_r15_marker_holes` M6-end (13 %): recognised and
  filled, the strip along the rim stays open (same partial rule).
- **Ball R 15** (sticker 11 mm on a ball of 30 mm): `ball_r15_marker_holes` M1-top 34 % open, M2-45 +0.077,
  Make Solid `ball_r15_marker_holes` M1-top +0.10. The tangent chart of a height field is at its
  limit there (the sheet tilts 56 degrees at the end of the annulus).
- **Make Solid on density steps / noise** (`dome_density_steps` M1-M5, M7, M8): the fill points are
  within 0.01 mm of the truth in all sites (`marker_debug`), the solve is +0.05 mm round them too:
  not the marker stage.
- **`shell_two_pass`** (pass offset between outside and inside scan, open-issues §2.2): unchanged;
  O6-end got worse in Reconstruct (+0.134 -> +0.218) because the cut now widens (halo) over the
  rim; I1-I3, O7 are the pass offset.
- `cylinder_r15_markers` M6-end in Make Solid +0.020 -> -0.040, `M5-80` -0.04 (unchanged).

## Reviews (two fresh-context reviewers on the diff; verdicts after checking)

1. *App not wired* (both): true and by scope (`apps/**` is not mine); described above. Doc comments
   corrected (`sites.rs`, `app_pipeline.rs` said the app already called it).
2. *Query radii ignore the sag* (correctness): **confirmed** (ball R 15, annulus points at r > 11.3
   were outside the 12.65 mm ball). Fixed (`Sheet::sag`).
3. *`cutout` flag applies to every site with no point within 4.5 mm* (both): **confirmed**: a sticker
   whose dot is missing but whose raised ring is there would have been left uncut under a rough ring.
   Fixed (nothing standing 0.25 mm above the sheet either); test
   `a_sticker_without_its_dot_and_a_rough_ring_is_still_cut`.
4. *Sign of the rim normal and the far face of thin parts* (correctness): **confirmed**. The rim normal
   now comes from the 120 nearest points beyond the hole; the far face (facing away) no longer
   counts as "something in the hole". A thin part scanned from both sides with *no* listed normal or a
   normal pointing into the part still gets the far face's sign when that is nearer (documented in
   the test).
5. *Memory of `around`* (correctness): confirmed; markers with a point within 3 mm drop their list.
6. *Golden-section bracket* (correctness, low): widened to +-30 %.
7. *Crease / base plate in the coarse sheet* (regression review, `ball_r15` M5-62: Make Solid -0.98 mm
   crater): **confirmed and reproduced** after the first query-radius fix (+0.41 in the raw ball). Fixed
   by letting later stages of the coarse fit admit only samples facing like the fit so far (the base
   plate's normal is 50 degrees off the ball's there); M5-62 is now ok in both meshers in both
   scenes.
8. *Cut-out thresholds are tuned to the synthetic export* (regression review): **plausible, not
   verifiable here**. No real Fused export was available; the thresholds (radius 4.5-7 mm, round to
   2 mm, 10 of 16 directions) have a margin of 1-1.5 mm over the synthetic 5.5 mm model, a failure
   means "marker not recognised" (the old behaviour), not a wrong fill.
9. *A real hole of 5.5 mm with a shallow floor, scanned poorly, could pass the bore test* (regression
   review, medium): possible only with a *listed marker* at that spot (Revo lists stickers). Not
   guarded further; the Make Solid detector (`detect_at`) has its own `bore_wall` rule.
10. *Runtime* (both): measured, +47 % Reconstruct, +22 % Make Solid on the synthetic scenes; not
    optimised further.
11. *Tests that cannot fail on old code* (regression review): checked by copying the behaviour tests into a
    worktree of the base commit and running them there:

    | Test | Old code |
    | --- | --- |
    | `eval_tests::cut_out_marker_sites_are_filled` (un-ignored) | fails (`OLD_THREE_MM_RULE=1`, and the old app rule) |
    | `an_empty_halo_on_a_curved_sheet_is_filled_to_its_edge` | **fails** (0 fill points in the halo) |
    | `the_conic_fit_is_exact_on_a_wide_ring_of_a_ball` | **fails** (worst 0.041 mm at the ring to 11 mm; 0.30 mm at 13 mm before the golden-section step) |
    | `a_sticker_without_its_dot_and_a_rough_ring_is_still_cut` | fails in its second half (a cut-out with a rough ring was filled) |
    | `a_sticker_on_a_15_mm_ball_is_filled_on_the_sphere` | **passes** on old code: a guard against the wide-ring conic failure when the cut widens, not a discriminating test |
    | `solid::sites::tests::*`, `the_coarse_sheet_follows_a_ball...` | new API, do not exist on old code |

## Rerun

```text
cargo run --release -p scancraft-synth --example synth_scenes -- $HOME/synth
cargo run --release -p scancraft-synth --example synth_eval -- $HOME/synth $HOME/eval/after --truth-isolation --no-align
OLD_THREE_MM_RULE=1 ... synth_eval ... $HOME/eval/old-rule     # the app's 3 mm rule (the baseline also needs the old mesh crate)
python3 -I crates/scancraft-synth/scripts/marker_sites.py $HOME/eval/before $HOME/eval/after --failing --data=$HOME/synth
cargo run --release -p scancraft-synth --example marker_debug -- $HOME/synth/dome_r60_markers [site filter]
cargo test --release -p scancraft-mesh -p scancraft-synth
```

## Next steps

- Switch the app to `marker_sites` (above), then check a real Fused export of the shell part.
- A ridge-aware fill: continue the ring residual of a narrow ridge biharmonically (more than 3 orders,
  or the hole filler's ring interpolation) for sites with rough rings, instead of the quadric.
- Let a cut-out use its own cut radius (hole + 0.5 mm instead of 6.5): fewer good points removed,
  less extrapolation (needs a field on `Marker`, which the app builds).
- Cache the coarse sheet per site between `cut_and_fill`, `widen_over_sparse_rings` and the fairing.
