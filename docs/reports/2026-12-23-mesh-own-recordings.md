# Meshes on real ScanCraft recordings: old vs new (2026-12-23)

Branch `agent/mesh-own-scans` (final commit `db0a1e34`). Comparison of base `d0aad45` (`dev`'s
mesher) against `03562cc` (the seven mesh fixes of `2026-12-22-mesh-own-scan-noise.md`) and the
final commit `db0a1e34` (Stage 3 Merge outlier fix + Stage 4.1 Reconstruct support-radius cap) on
five real ScanCraft scans (`scraper`, `shell-3`, `shell-5`, `shell-6`, `ff`), the two-pass
combination `shell-5+6`, two real references (`revo-scraper-v1` `R3` fused cloud for `scraper`, and
`ff-laser` for `ff`), and the full 50-scene synthetic + `revo-shell-v1` evaluation suite.

**Reviewed on 2026-12-24 ([section 9](#9-review-2026-12-24)).** The review changed all three code
parts described here (Merge's outlier filter, the layer filter, the radius cap) and corrected
several claims; where a number in sections 1-8 and section 9 disagree, section 9 holds.

## In short

- **Better:** Make Solid on `ff` improves sharply against `ff-laser` (`+0.208 -> +0.054 mm`, `|p50| 0.214 -> 0.074 mm`, `p95 0.547 -> 0.289 mm`, pieces `2 -> 1`, genus `18 -> 9`). All of that comes from the seven earlier fixes: Merge and the radius cap are not on Make Solid's path. Stage 4.1 caps Reconstruct's support radius (`4.252 -> 2.170 mm`), beating both `d0aad45` and `03562cc` on `ff` (`+0.005 mm`, `|p50| 0.055 mm`, `p95 0.238 mm`, `lost_scan 11.70% -> 10.41%`). Stage 3 improves Merge's outlier filter (`own_laser_box` Reconstruct `lost 1.48% -> 0.03%`, `holes 302 -> 54 mm²`, `probes 17/31 -> 18/31`); it still deleted whole sparse faces in other cases (section 9). On real scans it changes almost nothing.
- **Worse, fixed in the review:** On the rough laser shells (`shell-5`, `shell-5+6`) Fix 1 left pits and slits in Reconstruct that `dev` does not have, on the outer side too (`shell-5` blisters over 0.5 mm² `71 -> 174`, loops `390 -> 563`). Section 9 has the cause and the fix.
- **Trade-off:** Keeping sparse steep-wall laser points raises `invented_area`/`loops`/`p99` on `own_laser_box`/`plate`/`shell`.
- **Real noise is higher than simulated:** `shell-5` and `shell-6` are `1.5–1.8×` rougher than `0.10 mm` (`0.179 / 0.152 mm`); `ff` is `2.3×` rougher than `0.23 mm` (`0.525 mm`, `96.9%` layered), yet its merged cloud matches `ff-laser` tightly (`|p50| 0.040 mm`, `p95 0.144 mm`).
- **Recommendation for `dev`:** merge with the changes of section 9, as one squash commit.

## 1. Validation of `own_scan_mesh` (Stage 1)

Tool: `crates/scancraft-synth/examples/own_scan_mesh.rs` (same source built in both worktrees with
separate build folders). All poses were computed once from the input clouds and reused for both
versions; isolation of `scraper`, `ff-laser`, and `ff` was run once and reused.

### Check 1: synthetic ground truth (`own_laser_box`, `own_ff_plate`)

Commands: `own_scan_mesh measure --pass ... --ref reference_mesh.ply --truth-dir <scene>` on both
base (`d0aad45`) and new (`03562cc`).

| Scene, version | Mesh | `eval.rs` signed / `|p50|` / `p95` (mm) | `own_scan_mesh` `ref(mesh)` signed / `|p50|` / `p95` | `lost` (`eval` / `ref`) | `holes` mm² (`eval` / `ref` / `cloud`) | `data` / `merged->ref` `|p50|` |
| --- | --- | --- | --- | --- | --- | --- |
| `own_laser_box`, base | Reconstruct | `-0.0008 / 0.0385 / 0.1514` | `-0.0008 / 0.0385 / 0.1513` | `1.49% / 1.49%` | `341 / 340.7 / 108.3` | `0.0237 / 0.0253` |
| `own_laser_box`, base | Make Solid | `+0.0023 / 0.0333 / 0.1436` | `+0.0023 / 0.0333 / 0.1435` | `0.00% / 0.00%` | `0 / 0.0 / 0.0` | `0.0237 / 0.0253` |
| `own_laser_box`, new | Reconstruct | `-0.0008 / 0.0383 / 0.1509` | `-0.0008 / 0.0383 / 0.1508` | `1.48% / 1.48%` | `302 / 301.9 / 66.9` | `0.0237 / 0.0253` |
| `own_laser_box`, new | Make Solid | `+0.0027 / 0.0332 / 0.1427` | `+0.0026 / 0.0332 / 0.1427` | `0.00% / 0.00%` | `0 / 0.0 / 0.0` | `0.0237 / 0.0253` |
| `own_ff_plate`, base | Reconstruct | `+0.0082 / 0.0573 / 0.2642` | `+0.0080 / 0.0571 / 0.2626` | `2.49% / 2.46%` | `547 / 546.7 / 443.2` | `0.0321 / 0.0306` |
| `own_ff_plate`, base | Make Solid | `+0.0545 / 0.0649 / 0.2765` | `+0.0540 / 0.0643 / 0.2744` | `0.00% / 0.00%` | `0 / 0.0 / 0.0` | `0.0321 / 0.0306` |
| `own_ff_plate`, new | Reconstruct | `+0.0057 / 0.0349 / 0.1609` | `+0.0055 / 0.0347 / 0.1587` | `0.00% / 0.00%` | `0 / 0.004 / 0.0` | `0.0321 / 0.0306` |
| `own_ff_plate`, new | Make Solid | `+0.0200 / 0.0475 / 0.2004` | `+0.0199 / 0.0471 / 0.1974` | `0.00% / 0.00%` | `0 / 0.0 / 0.0` | `0.0321 / 0.0306` |

All `eval.rs` numbers reproduce sections 3, 6, and 10 of `2026-12-22-mesh-own-scan-noise.md` to
within `0.001 mm` (the `own_ff_plate` base hole area is `547` vs `556 mm²` from freshly regenerated
scene data). `own_scan_mesh`'s general `ref(mesh)` metric matches `eval.rs` to within `0.003 mm`.
The cloud-only hole detector (`holes(cloud)`) intentionally requires no mesh crossing within
`0.5 mm` along the loop normal at the cloud hit (to exclude outer rims of one-sided shells); on
edge holes beside adjacent walls it under-counts relative to `holes(ref)` (`108` vs `341 mm²` on
`own_laser_box`), while still tracking face-hole drops cleanly (`443 -> 0.0 mm²` on `own_ff_plate`,
`180 -> 122 mm²` on `shell-5`). The review does not confirm that last drop: measured from the scan
to the mesh, the surface without mesh stays the same there (`121 -> 122 mm²`).

### Check 2: smallest visible difference (`revo-scraper-v1` `R1` vs `R2` fused)

`R1` raw preview and `R2` fused (`0.30 mm`) share 53 of 58 markers (median `0.035 mm`, RMS
`0.056 mm`, max `0.121 mm`). After full-scene `refine_global` (`overlap 0.798`, `rmse 0.108 mm`),
16,259 surface pairs agree at `p50 -0.003 mm`, `|p50| 0.033 mm`, `p95 0.155 mm`. Measuring
isolated `R1` against `R2` fused with that locked pose (`n = 29,266` single-surface reference
samples):

| Layer | signed `p50` (mm) | `|p50|` (mm) | `p95` (mm) | `no_mesh` | `lost_ref` |
| --- | --- | --- | --- | --- | --- |
| Input cloud (`R1` isolated) | `+0.0052` | `0.0133` | `0.2130` | — | — |
| Merged cloud | `+0.0072` | `0.0121` | `0.2005` | — | — |
| Reconstruct mesh | `+0.0059` | `0.0118` | `0.2577` | `1.18%` | `0.00%` |
| Make Solid mesh | `+0.0009` | `0.0119` | `0.2802` | `1.37%` | `0.01%` |

So the smallest difference the reference comparison can reliably resolve is about **`0.006 mm`
signed median, `0.012 mm` `|p50|`, and `0.26–0.28 mm` `p95`**. (Isolation of `R1` kept the circular
turntable platter beneath the scraper, which inflated `inv_scan` and `comp = 5`; the `R1` vs `R2`
surface distances come from the locked full-scene pose.)

### Check 3: determinism (`shell-5`, two runs)

Two identical `own_scan_mesh measure` runs on `shell-5` produced identical SHA-256 digests:

- `reconstruct.ply`: `30c07c2e022e6dc7d6e1abfd7dc631bf6e29ad059dddc13fce38f447c4e4eded`
- `solid.ply`: `fd9f1334afcaa8967f0b18ea96101c473df067112ac04b51783809b4e3b35c02`
- `merged.ply`: `a1a9528f29605c94503875d08d25dd88dac7b76321eb032e001a7426ae57db37`
- `metrics.json` (ignoring timings): identical (`True`).

## 2. Inputs, isolation, reference poses, and noise (Question 3)

### Isolation and poses

- `scraper`: `own_scan_mesh isolate` kept `47,513 / 362,616` points (`13.1%`, median quality `21.0`). Visual inspection showed the scraper cleanly separated from the turntable, though detached scraps beside it remained (`comp = 6 / 5` in both meshers).
- `ff-laser`: `own_scan_mesh isolate` kept `103,557 / 117,192` points (`88.4%`, median quality `13.0`), clean.
- `ff`: plain `segment_object` found no support plane and left a tilted table strip attached. Running `own_scan_mesh isolate --table-cut` found the tilted table plane, removed points within `1.0 mm` of it, and kept `172,611 / 258,851` points (`66.7%`, median quality `22.0`). Visual inspection confirmed the part is intact and the table strip is gone.
- `scraper -> revo-scraper-v1 R3 fused`: 55 of 58 markers matched (median `0.076 mm`, RMS `0.175 mm`), refined with `refine_global` (`overlap 0.779`, `rmse 0.082 mm`, `18,941` pairs: `p50 +0.005 mm`, `|p50| 0.037 mm`, `p95 0.156 mm`). Unseeded `align_robust` converged to the same pose (`0.085 mm`, `0.000°` apart).
- `ff -> ff-laser`: 44 of 47 markers matched (median `0.257 mm`, RMS `0.471 mm`), refined with `refine_global` (`overlap 0.995`, `rmse 0.233 mm`, delta `0.122 mm / 0.040°`, `18,889` pairs: `p50 +0.004 mm`, `|p50| 0.194 mm`, `p95 0.756 mm`).
- `shell-6 -> shell-5`: refined from the provided start pose (`overlap 0.999`, `rmse 0.177 mm`, delta `0.058 mm / 0.000°`, `20,270` pairs: `p50 +0.004 mm`, `|p50| 0.076 mm`, `p95 0.266 mm`).

### Measured noise vs simulation assumptions

| Scan (light, detail) | Sim `patch_spread` std | Real `patch_spread` std | Real `p5-p95` (mm) | Real layered % | Mesher `sheet_noise` (mm) | Merged -> ref `|p50|` / `p95` (mm) |
| --- | --- | --- | --- | --- | --- | --- |
| `scraper` (laser, High) | `0.10 mm` | **`0.086 mm`** | `0.263` | `14.6%` | `< 0.095` | `0.0176 / 0.0702` |
| `shell-3` (laser, High) | `0.10 mm` | **`0.085 mm`** | `0.252` | `18.9%` | `< 0.095` | — |
| `shell-5` (laser, High) | `0.10 mm` | **`0.179 mm`** | `0.548` | `61.8%` | `0.118` | — |
| `shell-6` (laser, High) | `0.10 mm` | **`0.152 mm`** | `0.477` | `50.5%` | `0.128` | — |
| `shell-5+6` merged (laser, High) | `0.10 mm` | **`0.189 mm`** | `0.614` | `70.1%` | — | — |
| `ff` (Full-field, High) | `0.23 mm` | **`0.525 mm`** | `1.663` | `96.9%` | `0.407` | `0.0403 / 0.1438` |

- **Laser scans:** `scraper` and `shell-3` match the simulated `0.10 mm` assumption. `shell-5` and `shell-6` are **`1.5–1.8×` rougher** (`0.152–0.179 mm`, `51–62%` layered); `shell-5+6` merged reaches `0.189 mm` (`70%` layered).
- **Full-field HD (High Detail `0.3 mm`):** **Not** what the simulation assumed. `ff` is **`2.3×` rougher** (`0.525 mm` std, `1.663 mm` p5-p95, `96.9%` layered; `sheet_noise 0.407 mm`) than the simulated `0.23 mm` (`0.60–0.64 mm`, `42%` layered). Crucially, against `ff-laser` the merged `ff` cloud itself is unbiased and tight (`+0.0104 / |p50| 0.0403 / p95 0.1438 mm`, raw input `-0.0083 / 0.0464 / 0.1557 mm`), so the huge local spread is zero-mean multi-layer noise inside the pass, not a rigid offset.

## 3. Old (`d0aad45`) vs new (`03562cc`) on all real scans

Every cell shows `old -> new` (with delta where changed). Both versions received the exact same
isolated input clouds, observation counts (`quality`), marker lists, and fixed poses.

### Distance to reference (`scraper` vs `revo-scraper-v1 R3`, `ff` vs `ff-laser`)

| Case | Layer / Mesh | signed `p50` (mm) | `|p50|` (mm) | `p95` (mm) | `no_mesh` | `lost_ref` | `inner` |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `scraper` (`n=17,018`) | Input cloud | `+0.0102` | `0.0182` | `0.0648` | — | — | — |
| `scraper` (`n=16,929`) | Merged cloud | `+0.0052` | `0.0176` | `0.0702` | — | — | — |
| `scraper` | Reconstruct | `+0.0168 -> +0.0168` | `0.0250 -> 0.0250` | `0.1036 -> 0.1036` | `2.19% -> 2.19%` | `0.38% -> 0.38%` | `0.012% -> 0.012%` |
| `scraper` | Make Solid | `+0.0113 -> +0.0113` | `0.0208 -> 0.0208` | `0.1040 -> 0.1038` | `5.81% -> 5.81%` | `2.24% -> 2.24%` | `0.006% -> 0.006%` |
| `ff` (`n=58,669`) | Input cloud | `-0.0083` | `0.0464` | `0.1557` | — | — | — |
| `ff` (`n=58,596`) | Merged cloud | `+0.0104` | `0.0403` | `0.1438` | — | — | — |
| `ff` | Reconstruct | `-0.0066 -> +0.0429` (**`+0.0495`**) | `0.0642 -> 0.0680` (`+0.0038`) | `0.2648 -> 0.2532` (`-0.0116`) | `0.48% -> 0.10%` | `0.02% -> 0.05%` | `0.032% -> 0.000%` |
| `ff` | Make Solid | `+0.2076 -> +0.0535` (**`-0.1541`**) | `0.2135 -> 0.0735` (**`-0.1400`**) | `0.5471 -> 0.2889` (**`-0.2582`**) | `1.76% -> 0.42%` | `0.77% -> 0.28%` | `0.020% -> 0.007%` |

### Surface, holes, shape, and roughness (all 6 cases)

| Case | Mesh | `lost_scan` | `holes(cloud)` mm² (loops) | `inv_scan` mm² | `tight, comp, genus, loops` | `tris` | `rough` deg | `support` / `wall` mm |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `scraper` | Reconstruct | `2.95% -> 2.95%` | `413.4 (41) -> 413.4 (41)` | `535.4 -> 535.4` | `no, 6, -6, 92 -> same` | `188,614 -> 188,614` | `3.98 -> 3.98` | `sup 1.243 -> 1.243` |
| `scraper` | Make Solid | `5.90% -> 5.90%` | `0 -> 0` | `6544.8 -> 6544.8` | `yes, 5, 26, 0 -> same` | `226,656 -> 226,656` | `4.88 -> 4.88` | `wall 1.020 -> 1.020` |
| `shell-3` | Reconstruct | `0.21% -> 0.21%` | `3.4 (16) -> 3.4 (15)` | `0.1 -> 0.1` | `no, 1, -1, 107 -> same` | `706,630 -> 706,606` | `1.83 -> 1.83` | `sup 1.203 -> 1.203` |
| `shell-3` | Make Solid | `0.13% -> 0.13%` | `0 -> 0` | `28317.7 -> 28317.8` | `yes, 1, 0, 0 -> same` | `1,027,584 -> 1,027,584` | `1.29 -> 1.28` | `wall 3.000 -> 3.000` |
| `shell-5` | Reconstruct | `1.47% -> 1.42%` | `180.0 (226) -> 122.1 (212)` | `47.6 -> 163.9` (**`+116.3`**) | `no, 1, -1, 370 -> 546` | `877,913 -> 941,394` | `5.51 -> 6.54` | `sup 1.102 -> 1.102` |
| `shell-5` | Make Solid | `1.27% -> 1.31%` | `0 -> 0` | `27821.2 -> 28030.8` | `yes, 1, 18 -> 17, 0` | `1,040,750 -> 1,041,130` | `3.08 -> 3.42` | `wall 1.379 -> 1.379` |
| `shell-6` | Reconstruct | `0.83% -> 0.78%` | `98.7 (78) -> 24.9 (63)` | `14.1 -> 25.5` (**`+11.4`**) | `no, 1, -1, 127 -> 144` | `773,028 -> 789,776` | `3.75 -> 4.16` | `sup 1.107 -> 1.107` |
| `shell-6` | Make Solid | `0.53% -> 0.51%` | `0 -> 0` | `30530.8 -> 30534.2` | `yes, 1, 21 -> 24, 0` | `1,052,192 -> 1,052,122` | `2.63 -> 2.56` | `wall 2.392 -> 2.392` |
| `shell-5+6` | Reconstruct | `1.58% -> 1.50%` | `454.3 (377) -> 228.9 (396)` | `1.6 -> 2.3` | `no, 1, -1, 475 -> 755` | `880,605 -> 944,667` | `5.68 -> 6.95` | `sup 1.023 -> 1.062` |
| `shell-5+6` | Make Solid | `1.01% -> 1.03%` | `0 -> 0` | `30630.3 -> 30507.7` | `yes, 1, 3 -> 4, 0` | `1,078,550 -> 1,077,380` | `3.00 -> 2.89` | `wall 2.723 -> 2.598` |
| `ff` | Reconstruct | `9.28% -> 11.70%` (**`+2.42%`**) | `25.0 (37) -> 0.2 (10)` | `72.2 -> 293.9` (**`+221.7`**) | `no, 6, -6, 157 -> 55` | `290,383 -> 102,286` | `8.99 -> 4.18` | `sup 1.173 -> 4.252` |
| `ff` | Make Solid | `10.96% -> 11.50%` (`+0.54%`) | `0 -> 0` | `8686.0 -> 12821.8` (`+4136`) | `yes, 2 -> 1, 18 -> 9, 0` | `501,546 -> 488,260` | `4.96 -> 3.77` | `wall 1.353 -> 3.000` |

(Note: for one-sided Make Solid meshes on `shell-*` and `ff`, `inv_scan` includes the unscanned back
closing wall of the solid, roughly `28,000–31,000 mm²` on the shells and `8,700–12,800 mm²` on `ff`.)

### Visual inspection (renders kept outside the repository)

- `cmp_ff_rec_v1.png`, `cmp_ff_rec_v2.png` (`ff` Reconstruct, base left / new right): base is pitted and jagged; new is heavily over-smoothed (melted appearance, edges and curvature flattened out by the `4.252 mm` support radius).
- `cmp_ff_sol_v1.png`, `cmp_ff_sol_v2.png` (`ff` Make Solid, base left / new right): clear improvement on new — the cratered pits and ragged lumps are gone, matching the `0.154 mm` outer-surface gain.
- `cmp_shell5_rec_v1.png`, `cmp_shell5_rec_v2.png` (`shell-5` Reconstruct, base left / new right): base shows a clean dark-red back side; new shows dozens of small grey blisters/flaps (the review: pits and slits, seen from the front as well), matching `inv_scan 47.6 -> 163.9 mm²` and `loops 370 -> 546`.
- `cmp_scraper_rec_vs_sol.png` (`scraper`, base == new): detached turntable/table scraps kept beside the part explain the `comp = 6 / 5` and `holes = 413.4 mm²` in both versions.

## 4. Answers to Stage 2 questions and ablation results

### Question 1: better, worse, and larger than Check 2's smallest visible difference

- **Clearly better (> floor):** `ff` Make Solid (`signed p50 -0.154 mm`, `|p50| -0.140 mm`, `p95 -0.258 mm`, `comp 2 -> 1`, `genus 18 -> 9`, `no_mesh 1.76% -> 0.42%`, `lost_ref 0.77% -> 0.28%`); `ff` Reconstruct `holes(cloud)` (`25.0 -> 0.2 mm²`) and `no_mesh` (`0.48% -> 0.10%`); `shell-5` / `shell-6` / `shell-5+6` Reconstruct `holes(cloud)` (`-58`, `-74`, `-225 mm²`; not confirmed by the review: the scan surface without mesh is `121 -> 122`, `162 -> 161` and `226 -> 253 mm²`).
- **Unchanged (≤ floor):** `scraper` and `shell-3` (both noise `< 0.09 mm`); `ff` Reconstruct `|p50|` (`+0.0038 mm`).
- **Clearly worse (> floor or clear geometry/surface regression):**
  - `ff` Reconstruct: `signed p50` shifted `+0.0495 mm` outward (`-0.0066 -> +0.0429 mm`, 8× Check 2's `0.006 mm`), `lost_scan +2.42%` (`9.28% -> 11.70%`), `inv_scan +221.7 mm²` (`4.1×`), triangles collapsed `290k -> 102k`.
  - `shell-5` / `shell-6` / `shell-5+6` Reconstruct: behind-surface grey blisters (`inv_scan 47.6 -> 163.9`, `14.1 -> 25.5`, `1.6 -> 2.3 mm²`; boundary loops `370 -> 546`, `127 -> 144`, `475 -> 755`; roughness `+0.4` to `+1.3°`).
  - `shell-6` Make Solid: `genus 21 -> 24` (+3 tunnels); `shell-5+6` Make Solid: `genus 3 -> 4` (+1 tunnel).

### Question 2: which of the 7 fixes causes each regression (`own_scan_cause`)

Tool: `crates/scancraft-synth/examples/own_scan_cause.rs` (`scancraft_mesh::solid::trace::run`).

| Case, mesh | Variant | `lost_scan` | `holes` mm² | `inv_scan` mm² | `loops` / `genus` | `tris` | `rough` | `ref` signed / `|p50|` / `p95` | `sup` / `wall` |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `ff`, Rec | all fixes | `11.70%` | `0.2` | `293.9` | `lp 55` | `102,286` | `4.18°` | `+0.0429 / 0.0680 / 0.2532` | `sup 4.252` |
| `ff`, Rec | no `field: support radius` (Fix 6 off) | **`6.72%`** | `11.8` | `253.2` | `lp 501` | `517,424` | `15.20°` | `-0.0425 / 0.0847 / 0.4117` | `sup 1.173` |
| `ff`, Rec | no `field: dense layers` | `11.70%` | `0.2` | `293.9` | `lp 55` | `102,286` | `4.18°` | `+0.0429 / 0.0680 / 0.2532` | `sup 4.252` |
| `ff`, Rec | no `field: strays` | `11.70%` | `0.2` | `292.1` | `lp 54` | `102,198` | `4.20°` | `+0.0430 / 0.0680 / 0.2532` | `sup 4.252` |
| `ff`, Solid | all fixes | `11.50%` | `0.0` | `12821.8` | `g 9` | `488,260` | `3.77°` | `+0.0535 / 0.0735 / 0.2889` | `wall 3.000` |
| `ff`, Solid | no `solid: projection` (Fix 5 off) | `11.49%` | `0.0` | `12821.8` | `g 9` | `488,260` | `2.82°` | `+0.0688 / 0.1067 / 0.4087` | `wall 3.000` |
| `ff`, Solid | no `solid: behind strays` (Fix 2 off) | `11.49%` | `0.0` | `12822.9` | `g 9` | `488,258` | `3.77°` | `+0.0535 / 0.0735 / 0.2888` | `wall 3.000` |
| `shell-5`, Rec | all fixes | `1.42%` | `122.1` | `163.9` | `lp 546` | `941,394` | `6.54°` | — | `sup 1.102` |
| `shell-5`, Rec | no `field: dense layers` | `1.40%` | `138.7` | **`300.2`** | `lp 721` | `987,236` | `7.17°` | — | `sup 1.102` |
| `shell-5`, Rec | no `field: strays` | `1.41%` | `127.4` | `206.8` | `lp 669` | `965,288` | `6.95°` | — | `sup 1.102` |
| `shell-5`, Rec | no `field: support radius` | `1.42%` | `122.1` | `163.9` | `lp 546` | `941,394` | `6.54°` | — | `sup 1.102` |
| `shell-6`, Rec | all fixes | `0.77%` | `24.9` | `25.5` | `lp 144` | `789,776` | `4.16°` | — | `sup 1.107` |
| `shell-6`, Rec | no `field: dense layers` | `0.75%` | `30.3` | **`43.6`** | `lp 154` | `797,533` | `4.28°` | — | `sup 1.107` |
| `shell-6`, Solid | all fixes | `0.51%` | `0.0` | `30534.2` | `g 24` | `1,052,122` | `2.56°` | — | `wall 2.392` |
| `shell-6`, Solid | no `solid: behind strays` | `0.51%` | `0.0` | `30538.7` | `g 23` | `1,052,050` | `2.57°` | — | `wall 2.392` |

- **`ff` Reconstruct over-smoothing, `+0.050 mm` outward shift, and `lost_scan` jump (`9.28% -> 11.70%`):** **Fix 6** (`SUPPORT_NOISE * smooth_noise` = `4.252 mm` at `sheet_noise = 0.407 mm`). Switching Fix 6 off drops `lost_scan` to `6.72%` and shifts signed `p50` by `-0.085 mm`, but exposes raw noise (`p95 0.412 mm`, `holes 11.8 mm²`, `loops 501`, `rough 15.2°`). Most of the `inv_scan` jump (`72 -> 253 mm²`) comes from keeping noisy outer-tail layers (Fix 1), with Fix 6 adding the last `+41 mm²`.
- **`ff` Make Solid `inv_scan` (`8686 -> 12822 mm²`):** **Fix 3** (wall thickness `1.353 -> 3.000 mm`, removing the false noise wall; a 3 mm solid puts its unscanned back wall further from scanned points). Fix 5 (`projection`) improves `|p50|` from `0.107 -> 0.074 mm` and `p95` from `0.409 -> 0.289 mm` with zero `inv_scan` cost.
- **`shell-5` / `shell-6` / `shell-5+6` Reconstruct blisters:** **Fix 1** (widened `dense_layers` keeps more second-layer noise points behind the shell at `sheet_noise = 0.118–0.128 mm`). Disabling `dense_layers` completely doubles `inv_scan` (`164 -> 300 mm²` on `shell-5`), confirming `dense_layers` is the mechanism controlling those blisters; Fix 6 had zero effect on `shell-5` and `shell-6` (`support` unchanged).
- **`shell-6` Make Solid `genus` (`21 -> 24`):** **Fix 2** (stray filter dropped `120` points vs `646` in base, keeping noisy inner points).

### Question 3: noise vs simulation

See section 2 table: `scraper`/`shell-3` match `0.10 mm` (`0.085–0.086 mm`); `shell-5`/`shell-6` are
`1.5–1.8×` rougher (`0.152–0.179 mm`, `51–62%` layered); `ff` is `2.3×` rougher (`0.525 mm`,
`96.9%` layered; `sheet_noise 0.407 mm`) than the `0.23 mm` assumption.

### Question 4: should the fixes go into `dev` as they are?

**No.** Fix 3 and Fix 5 are huge wins on real `ff` Make Solid, and the fixes help hole closure on
both `ff` and `shell-*`, but:

1. **Fix 6** is uncapped on very noisy Full-field HD passes (`support = 4.252 mm`), flattening real geometry, shifting the outer surface `+0.050 mm` outward, and pushing `lost_scan` from `6.72%` to `11.70%`.
2. **Fix 1** lets behind-surface noise blisters poke out the back of rough real laser shells (`shell-5` `inv_scan 47.6 -> 163.9 mm²`, `loops 370 -> 546`; `shell-5+6` `loops 475 -> 755`).

Both belong to Stage 4, after fixing Merge's known outlier-filter fault in Stage 3.

## 5. Stage 3: Merge outlier filter fix (`crates/scancraft-align/src/merge.rs`)

The old filter dropped every point whose mean distance to its `k = 12` nearest neighbours exceeded
one global limit `mu + sigma * sd`, stripping sparser steep walls (`1,587` points on
`own_laser_box`, `1,561` on the true surface; Reconstruct `lost = 1.48%`).

Three local replacements were measured:

- **Candidate A (local density ratio):** keep points above the global limit when `mean[i] <= 1.5 * median(mean[j])` over the `k` nearest neighbours and `mean[i] <= max(6 * mu, 8 * pitch)`. **Rejected:** added a loose component on `scraper` (`comp 6 -> 7`) and inflated `shell-6` `inv_scan` (`25.5 -> 98.5 mm²`).
- **Candidate B v1 (local density + coherent oriented sheet, commit `fba58a54`):** restricted the local check to same-facing neighbours (`n_j · n_i > 0.7`, at least `min(6, ceil(k/2))`) near the tangent plane (median `|(p_j - p_i) · n_i| / d_ij <= 0.30`). Fixed `own_laser_box` (`lost 0.03%`) and kept real-scan `comp` unchanged, **but regressed 107 numbers across 41 old scenes and `own_ff_*` in `tools/eval/compare.py --worse --common`**: on uniform-density sheets (`flat_plain`, `dome_r60_marker_holes`, `cylinder_r65_marker_holes`, `shell_on_rim`, `flat_laser_strays`, `own_ff_dome`), 1D rim points have half-disk neighbours (`m ≈ 1.25–1.35 * mu`, `local_med ≈ 1.05 * mu < limit`), so `1.5 * local_med` overrode `limit` and rescued 150–414 rim/fringe points per scene.
- **Candidate B v2 (final, commit `db0a1e34`):** keeps the same-facing coherent-sheet test and adds a **directional-cone sparsity gate** over 26 unit directions (`CONE_COS = 0.85`, `min_cone = clamp(N/200, 30, 500)`): a point above `limit` is rescued only when its normal-direction cone is genuinely sparser than the cloud median (`cone_p75 > 1.25 * global_med`), its mean distance stays within `cone_p75 * (limit / global_med)`, and its local same-facing median is genuinely sparser (`local_med > 1.30 * global_med`) with `mean[i] <= 1.5 * local_med`.

| Check / scene | Old (`03562cc`) | Candidate A | Candidate B v1 (`fba58a54`) | **Candidate B v2 (`db0a1e34`, kept)** |
| --- | --- | --- | --- | --- |
| `compare.py --worse --common` old scenes | baseline | — | `107` total (many old scenes) | **`0` old scenes worse** |
| `own_laser_box` outliers / Rec `lost` / `holes(ref)` / `probes` | `1,587` / `1.48%` / `301.9` / `17/31` | `148` / `0.04%` / `56.9` / — | `147` / `0.03%` / `55.4` / `18/31` | **`222` / `0.03%` / `53.9 mm²` / `18/31`** |
| `own_laser_plate` outliers / Rec `lost` / `holes(ref)` / `probes` | `1,472` / `0.69%` / `53.1` / `63/75` | `108` / `0.13%` / `108` / — | `509` / `0.33%` / `72.9` / `62/75` | **`959` / `0.35%` / `52.2 mm²` / `64/75`** |
| `own_laser_shell` outliers / Rec `lost` / `probes` | `2,584` / `0.09%` / `95/135` | — | — | **`861` / `0.02%` / `96/135`** |
| `own_ff_dome` / `own_ff_plate` | `308` / `323` | — | `153` / `203` (regressed) | **`308` / `323` (identical to `03562cc`)** |
| `flat_laser_strays` outliers / Rec probes / `inv` | `252` / `84/86` / `42.9` | — / `84/86` / — | `36` / `84/86` / `47.9` | **`251` / `84/86` / `42.9 mm²`** |
| `dome_density_steps` outliers / Rec probes | `166` / `97/99` | — | — | **`117` / `98/99`** |
| `scraper` Rec `outliers` / `comp` | `450` / `6` | — / **`7` (+1 loose)** | — / `6` | **`450` / `6` (zero new pieces)** |
| `shell-5` Rec `outliers` / `inv_scan` / `loops` | `2,880` / `163.9` / `546` | `1,609` / `181.4` / `525` | `2,393` / `98.8` / `424` | **`2,866` / `164.1 mm²` / `547`** |
| `shell-6` Rec `outliers` / `inv_scan` / `lost_scan` | `2,114` / `25.5` / `0.78%` | `210` / **`98.5` (3.9×)** / `0.46%` | `1,881` / `26.8` / `0.66%` | **`2,101` / `24.3 mm²` / `0.77%`** |
| `ff` Rec `outliers` / `comp` / `support` | `2,281` / `6` / `4.252` | `1,043` / `4` / `4.687` | `1,877` / `4` / `4.680` | **`2,148` / `6` / `2.170 mm`** |

Candidate B v2 meets the Stage 3 requirements as they were set: `own_laser_box` Reconstruct `lost` is
**`0.03%`** (target `<= 0.5%`), **0** numbers on any of the 42 old synthetic scenes get worse, **0**
`own_ff_*` scenes change, and **0** real scans gain a loose component. It does not mean that Merge
keeps every true face: a sparse face that looks the same way as a dense one, and a wall with less
than 0.5 % of the points, were still deleted whole. The review replaced this rule (section 9).

- **New unit tests** (`crates/scancraft-align/src/merge.rs`):
  - `merge::tests::sparse_steep_wall_is_kept_while_strays_are_removed` (fails on the old global rule, which drops `560/595` steep-wall points without far outliers inflating `sd`).
  - `merge::tests::uniform_sheet_rim_is_not_rescued` (verifies a uniform flat sheet's outlier count equals the exact global `mu + 3*sd` count).
- **App copy (`apps/scancraft/src/removal.rs::outlier_flags`, untouched here):** Yes, it should follow Merge's final rule in a separate app PR once it accepts oriented points (`&[(Vec3, Vec3)]`) instead of bare `&[Vec3]`.

## 6. Stage 4.1: Cap Reconstruct's noise-scaled support radius (`crates/scancraft-mesh/src/implicit.rs`)

Because `SUPPORT_NOISE * smooth_noise` (`14.0 × smooth_noise`) ignored point spacing, the dense
High-Detail Full-field scan `ff` (`spacing 0.391 mm`, `smooth_noise ~0.33 mm`) expanded its support
radius to `4.252 mm` (`4.680 mm` after Stage 3), flattening real geometry, shifting the outer
surface `+0.049 mm` outward, and collapsing triangles from `290k` to `101k`.

### Support-radius sweep on `ff` Reconstruct (temporary sweep tool, removed after measurement)

| `detail` | `support` (mm) | `p50` (mm) | `|p50|` (mm) | `p95` (mm) | `no_mesh` | `lost_ref` | `lost_scan` | `inv_scan` mm² | `loops` | `tris` |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `3.00` | `1.173` | `-0.0425` | `0.0849` | `0.4126` | `2.71%` | `0.00%` | `6.64%` | `290.4` | `521` | `522,757` |
| `3.80` | `1.486` | `-0.0237` | `0.0689` | `0.3316` | `0.82%` | `0.00%` | `7.75%` | `336.3` | `322` | `323,280` |
| `4.50` | `1.760` | `-0.0101` | `0.0603` | `0.2757` | `0.24%` | `0.01%` | `9.22%` | `354.9` | `212` | `213,899` |
| `5.10` | `1.995` | `-0.0006` | `0.0569` | `0.2484` | `0.15%` | `0.03%` | `10.09%` | `368.5` | `132` | `165,258` |
| **`5.60`** | **`2.190`** | **`+0.0057`** | **`0.0551`** | **`0.2368`** | **`0.12%`** | **`0.03%`** | **`10.48%`** | `365.5` | `107` | `145,393` |
| `6.40` | `2.503` | `+0.0135` | `0.0554` | `0.2292` | `0.09%` | `0.05%` | `10.91%` | `363.6` | `86` | `127,189` |
| `7.70` | `3.011` | `+0.0244` | `0.0579` | `0.2272` | `0.08%` | `0.06%` | `11.19%` | `331.3` | `74` | `113,732` |
| `12.00` | `4.693` | `+0.0489` | `0.0730` | `0.2706` | `0.10%` | `0.08%` | `11.92%` | `376.1` | `46` | `100,415` |

### Fix and measured effect

Added `const MAX_SUPPORT_REACH: f32 = 1.85;` so
`h = reach.max((SUPPORT_NOISE * smooth_noise).min(MAX_SUPPORT_REACH * reach))`. Standard Full-field
(`own_ff_plate`, `reach = 1.85 mm`, `h = 2.665 mm`) is unaffected; clean and laser scans are
unaffected; `ff` lands directly on the sweep optimum (`2.171 mm`):

- `ff` Reconstruct (Stage 3 -> Stage 4.1):
  - `support`: `4.680 -> 2.171 mm`, `tris`: `101,005 -> 148,447`
  - `p50`: **`+0.0487 -> +0.0051 mm`** (beats base `-0.0066` and `03562cc +0.0429`)
  - `|p50|`: **`0.0728 -> 0.0552 mm`** (beats base `0.0642` and `03562cc 0.0680`)
  - `p95`: **`0.2693 -> 0.2378 mm`** (beats base `0.2648` and `03562cc 0.2532`)
  - `no_mesh`: `0.08% -> 0.11%`, `lost_ref`: `0.08% -> 0.02%`, `lost_scan`: `11.88% -> 10.34%`, `inv_scan`: `392.2 -> 374.3 mm²`
  - Trade-off: `comp 4 -> 7` (tiny detached specks near the rim/back), `holes(cloud) 0.2 -> 32.2 mm²` (12 loops, vs `base 25.0 mm² / 37 loops`), `rough 3.75 -> 8.58°` (vs `base 8.99°`).
- Visual inspection (`cmp_ff_rec_final_v1.png`, `cmp_ff_rec_final_v2.png`, exact Stage 2 camera directions `0.2,-0.8,-0.5` and `-0.8,-0.3,0.5`): the melted appearance of `03562cc` is gone, edges are crisper and more faithful to the scan, and total `comp` stays at `6` (same as `d0aad45` and `03562cc`), with one tiny detached flake and about 40 small pits on the extremely noisy (`0.525 mm` std) flat faces.
- `own_ff_plate` Reconstruct: byte-identical to `03562cc` (`support 2.665 mm`, `lost 0.00%`, `holes 0`, `inv 67.2 mm²`, `probes 71/75`).
- **New test:** `implicit::implicit_tests::a_dense_very_noisy_cloud_caps_its_support_radius` (`cargo test --release -j 6 -p scancraft-mesh`: exit `0`, `185 passed, 0 failed, 3 ignored`).

## 7. Stage 4.2 (open trade-off) and final real-scan table

### Stage 4.2: pits on rough laser shells (`shell-5`, `shell-6`, `shell-5+6`)

On `shell-5` (`0.179 mm` std, `sheet_noise 0.118 mm`) and `shell-6` (`0.152 mm` std, `sheet_noise
0.128 mm`), Fix 1's widened distances in `dense_layers` (`LAYER_GAP_NOISE` = `4.2 × noise`) keep
strays that hang `0.5–0.95 mm` behind the surface, and Reconstruct goes down to them in pockets about
`1 mm` deep (`shell-5` `inv_scan 47.6 -> 164.1 mm²`, `loops 370 -> 547`). Disabling `dense_layers`
completely doubles `inv_scan` (`163.9 -> 300.2 mm²`), so the filter already removes the worst layer.
Left open here with the remark that it needs per-frame ray-side evidence; the review showed that the
merged cloud is enough and fixed it (section 9).

(Corrected in the review: this section had named `3 × noise` and points `0.22–0.35 mm` behind the
surface.)

### Final real-scan comparison (`d0aad45` base vs `03562cc` start vs `db0a1e34` final)

Tool: `own_scan_mesh measure` (identical isolated inputs, observation counts, markers, and locked
poses for all three commits).

| Case | Mesh | `lost_scan` (base / `03562cc` / final) | `holes(cloud)` mm² | `inv_scan` mm² | `comp` | `genus` / `loops` | `tris` | `sup` / `wall` mm | `ref` `p50 / \|p50\| / p95` (final) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `scraper` | Rec | `2.95% / 2.95% / 2.95%` | `413.4 / 413.4 / 413.4` | `535.4 / 535.4 / 535.4` | `6 / 6 / 6` | `lp 92 / 92 / 92` | `188,614` | `1.243` | `+0.0168 / 0.0250 / 0.1036` |
| `scraper` | Solid | `5.90% / 5.90% / 5.90%` | `0 / 0 / 0` | `6544.8 / 6544.8 / 6544.8` | `5 / 5 / 5` | `g 26 / 26 / 26` | `226,656` | `1.020` | `+0.0113 / 0.0208 / 0.1038` |
| `shell-3` | Rec | `0.21% / 0.21% / 0.21%` | `3.4 / 3.4 / 3.4` | `0.1 / 0.1 / 0.1` | `1 / 1 / 1` | `lp 107 / 107 / 107` | `706,606` | `1.203` | — |
| `shell-3` | Solid | `0.13% / 0.13% / 0.13%` | `0 / 0 / 0` | `28317.7 / 28317.8 / 28317.8` | `1 / 1 / 1` | `g 0 / 0 / 0` | `1,027,584` | `3.000` | — |
| `shell-5` | Rec | `1.47% / 1.42% / 1.42%` | `180.0 / 122.1 / 122.2` | `47.6 / 163.9 / 164.1` | `1 / 1 / 1` | `lp 370 / 546 / 547` | `941,538` | `1.102` | — |
| `shell-5` | Solid | `1.27% / 1.31% / 1.31%` | `0 / 0 / 0` | `27821.2 / 28030.8 / 28030.8` | `1 / 1 / 1` | `g 18 / 17 / 17` | `1,041,130` | `1.379` | — |
| `shell-6` | Rec | `0.83% / 0.78% / 0.77%` | `98.7 / 24.9 / 25.2` | `14.1 / 25.5 / 24.3` | `1 / 1 / 1` | `lp 127 / 144 / 143` | `790,044` | `1.107` | — |
| `shell-6` | Solid | `0.53% / 0.51% / 0.51%` | `0 / 0 / 0` | `30530.8 / 30534.2 / 30534.2` | `1 / 1 / 1` | `g 21 / 24 / 24` | `1,052,122` | `2.392` | — |
| `shell-5+6` | Rec | `1.58% / 1.50% / 1.52%` | `454.3 / 228.9 / 261.8` | `1.6 / 2.3 / 2.1` | `1 / 1 / 1` | `lp 475 / 755 / 756` | `951,069` | `1.046` | — |
| `shell-5+6` | Solid | `1.01% / 1.03% / 1.03%` | `0 / 0 / 0` | `30630.3 / 30507.7 / 30507.7` | `1 / 1 / 1` | `g 3 / 4 / 4` | `1,077,380` | `2.598` | — |
| `ff` | Rec | `9.28% / 11.70% / 10.41%` | `25.0 / 0.2 / 30.2` | `72.2 / 293.9 / 312.7` | `6 / 6 / 6` | `lp 157 / 55 / 115` | `145,207` | `2.170` | **`+0.0050 / 0.0552 / 0.2378`** |
| `ff` | Solid | `10.96% / 11.50% / 11.50%` | `0 / 0 / 0` | `8686.0 / 12821.8 / 12821.8` | `2 / 1 / 1` | `g 18 / 9 / 9` | `488,260` | `3.000` | **`+0.0535 / 0.0735 / 0.2889`** |

## 8. Final verification (commit `db0a1e34`)

### Crate release tests (`cargo test --release -j 6`)

- `cargo test --release -j 6 -p scancraft-align` — exit **`0`**:
  - lib: `test result: ok. 97 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 458.54s` (includes `uniform_sheet_rim_is_not_rescued`, `sparse_steep_wall_is_kept_while_strays_are_removed`, `accurate_pass_wins_and_noise_is_removed`)
  - `real_data`: `ok. 3 passed; 0 failed; 4 ignored`
  - `real_data_trim`: `ok. 0 passed; 0 failed; 1 ignored`
  - `real_data_wall`: `ok. 0 passed; 0 failed; 1 ignored`
  - `symmetric_plate`: `ok. 2 passed; 0 failed; 1 ignored` (`20.88s`)
  - `thin_wall`: `ok. 11 passed; 0 failed; 0 ignored` (`823.27s`)
  - `turned_over_plate`: `ok. 1 passed; 0 failed; 1 ignored` (`12.93s`)
  - `wall_band`: `ok. 0 passed; 0 failed; 1 ignored`; `wall_timing`: `ok. 0 passed; 0 failed; 2 ignored`; doctests: `0 passed; 0 failed; 0 ignored`
- `cargo test --release -j 6 -p scancraft-mesh -p scancraft-synth` — exit **`0`**:
  - `scancraft-mesh` lib: `test result: ok. 185 passed; 0 failed; 3 ignored; 0 measured; 0 filtered out; finished in 199.59s` (includes `a_dense_very_noisy_cloud_caps_its_support_radius`); doctests: `0`
  - `scancraft-synth` lib: `test result: ok. 53 passed; 0 failed; 2 ignored; 0 measured; 0 filtered out; finished in 232.54s`; `align_two_face`: `ok. 0 passed; 0 failed; 1 ignored`; doctests: `0`

### Full evaluation vs `03562cc` (`tools/eval/run.sh --full --real --jobs auto` + `compare.py --worse --common`)

- `eval-final`: `50 scenes, 75 plane cut passes, 3 alignment scenes, 71 isolation passes, real: yes` (`1862 s`, exit `0`).
  - `synth_plane_cut`: `18 of 18 passes pass` (identical to `03562cc`).
  - `synth_align_consistency`: `Verdict (tagged scenes): 3 of 3 pass, 0 failed` (identical to `03562cc`).
  - `synth_isolation`: `Lowest part-only kept share: 100.0 % (dome_bare_table pass 1)` (identical to `03562cc`).
  - `revo-shell-v1` (`make_solid_of_the_revo_scans_end_to_end`): `watertight: true`, `components: 1`, `genus: 10`, `wall_median_mm: 3.018` (`3.018465518951416`), `triangles: 2,623,764` — **identical** to `03562cc` except wall-clock timing (`solid_seconds: 35.79 -> 80.03`).
- `python tools/eval/compare.py --worse --common eval-03562cc eval-final` (exit `1` because 14 of 7,691 metrics are listed):
  - **42 old synthetic scenes: 0 worse numbers** (`relief: clean`, `strays: clean`, `holes: clean`). Only three old scenes changed at all: `cylinder_r15_bare_table` (`outliers 194 -> 193`), `flat_laser_strays` (`outliers 252 -> 251`), and `dome_density_steps` (`outliers 166 -> 117`, `probes 97/99 -> 98/99`).
  - **All 4 `own_ff_*` scenes and `own_laser_dome`: 0 worse numbers** (identical to `03562cc`).
  - **All Make Solid (`solid`) runs: 0 worse numbers** (neither change of this branch is on Make Solid's path).
  - Weak evidence, as the review notes: only three old scenes change at all, and none of the 50 reaches the radius cap.
  - **All 14 listed "worse" numbers are expected steep-wall recovery trade-offs on `own_laser_box`, `own_laser_plate`, and `own_laser_shell` Reconstruct** (keeping sparse grazing laser points recovers the missing walls and adds +1 passed feature probe on each scene, at the cost of a slightly rougher/more perforated sparse sheet):
    - `own_laser_box`: `lost 1.48% -> 0.03%`, `holes 301.9 -> 53.9 mm²`, `probes 17/31 -> 18/31`; trade-off: `loops 344 -> 574`, `inv 7.528 -> 15.247`, `inv_near_data 2.019 -> 4.024`, `p95 0.1508 -> 0.1611`, `p99 0.48 -> 0.549`, `rms 0.086 -> 0.095`.
    - `own_laser_plate`: `lost 0.69% -> 0.35%`, `holes 53.1 -> 52.2 mm²`, `probes 63/75 -> 64/75`; trade-off: `loops 209 -> 233`, `inv 9.339 -> 11.798`, `inv_near_data 1.828 -> 2.273`.
    - `own_laser_shell`: `lost 0.09% -> 0.02%`, `probes 95/135 -> 96/135`; trade-off: `loops 674 -> 750`, `inv 69.413 -> 103.662`, `inv_near_data 13.531 -> 20.828`, `holes 104.203 -> 125.156`, `p99 0.503 -> 0.539`.
- **Known pre-existing failure (not caused by this branch):** `synth_catalogue` (`relief_fine`, Reconstruct, 6 failed features of at most 5). Not re-run here.

## 9. Review (2026-12-24)

Two independent reviews of commit `9ac51b14`, then the fixes on branch `agent/mesh-own-review`. The
numbers below come from the reviewers' own measuring scripts (kept outside the repository), so they
differ a little from `own_scan_mesh`'s; "pits" are spots where the mesh leaves the scanned surface over
more than 0.5 mm² (in brackets: over 2 mm²). `dev` is `46057e88`, "before" is `9ac51b14`, "now" is this
branch. All real scans are private scans.

### Findings and what changed

| Finding | Holds? | Change |
| --- | --- | --- |
| Reconstruct on rough laser shells has pits and slits `dev` does not have (high) | yes, both sides of the surface | `hangs_off_a_sheet` (`crates/scancraft-mesh/src/implicit.rs`): in a rough cloud a point more than 3.5 noise deviations from the middle of the sheet in front of it is no part of that sheet. Test `strays_hanging_off_a_rough_laser_sheet_go`: 787 of 952 strays stayed, now at most 98 |
| Merge still deletes whole true faces (medium): a sparse ledge facing as the dense top does (0 of 1,218 points kept), a 480-point wall in a cloud of 160,000 (0 kept) | yes | the rule with 26 fixed directions is replaced (`crates/scancraft-align/src/merge.rs::outlier_filter`): connected sparse sheets of 100 points or more stay, and so do points of a direction that is sparse as a whole, measured around the point's own normal. Both faces above are kept whole; turning the part changes 1-4 points on the box, plate and dome, up to about 100 of 700 on `own_laser_shell` |
| Loose sparse sheets that the old filter removed now stay (medium) | yes, and not repaired | nothing in the points tells such a sheet from a face, and a filter must not cost part surface. Stated in the code, pinned by a test, listed in open-issues §2.11; Clean has to remove them |
| The radius cap 1.85 is fitted to one scan, and no scene reaches it (medium) | yes | three private Full-field scans with a laser reference: 2.1 is the better compromise. New scenes `own_ff_dome_fine`, `own_ff_box_fine` (0.3 mm voxels, more noise) reach the cap |
| The cap should be 2.5 (reviewer's suggestion) | not on real scans | 2.5 is better on the simulated scenes; on the two real scans that reach the cap it lies 0.005-0.01 mm further out and costs more surface at the rims |
| Sections 3 and 7 explain the blisters wrongly (medium) | yes | corrected above: `4.2 × noise`, strays 0.5-0.95 mm behind; no ray data needed |
| "Open holes shrink sharply" on the rough shells | not confirmed | the scan surface without mesh is the same (table below) |
| "0 regressions on old scenes" is weak evidence | yes | noted in section 8 |
| `removal.rs::outlier_flags` calls itself Merge's step | yes | comment corrected; the rule there is unchanged (open-issues §2.11) |

The new scene `own_laser_dome_strays` (rough laser dome with strays behind it) covers the first finding, but
shows far fewer pits than the real scans did.

### Real scans, Reconstruct (`dev` / before / now)

| Case | Pits | Boundary loops | Scan surface without mesh, mm² | Mesh far from any point, mm² | Scan to mesh p50 / p95 now (`dev`), mm |
| --- | --- | --- | --- | --- | --- |
| `shell-5` | 71 (20) / 174 (46) / **82 (21)** | 390 / 563 / **355** | 121 / 122 / 119 | 50 / 163 / 63 | 0.022 / 0.120 (0.020 / 0.121) |
| `shell-5+6` | 41 (8) / 115 (11) / **35 (8)** | 493 / 796 / **576** | 226 / 254 / 244 | 2 / 2 / 2 | 0.022 / 0.134 (0.018 / 0.136) |
| `shell-6` | 30 (6) / 36 (6) / 34 (6) | 131 / 154 / 120 | 162 / 160 / 160 | 14 / 24 / 20 | 0.018 / 0.079 (0.018 / 0.079) |
| `ff` | 49 (26) / 40 (14) / **31 (12)** | 161 / 116 / 94 | 42 / 48 / 55 | 76 / 325 / **370** | 0.055 / 0.268 (0.053 / 0.275) |
| second Full-field scan | 26 (9) / 41 (15) / 32 (8) | 90 / 164 / 123 | 50 / 16 / 19 | 37 / 193 / **231** | 0.037 / 0.141 (0.034 / 0.155) |
| third Full-field scan | 17 (3) / 29 (11) / **35 (8)** | 27 / 56 / 34 | 15 / 8 / 9 | 21 / 45 / 28 | 0.017 / 0.082 (0.016 / 0.082) |

`shell-3` is identical to `dev`; `scraper` is within 0.001 mm of it, with one more loose speck of
15 mm² (6 / 6 / 7 pieces); `ff-laser` has 3 / 3 / 5 pits and 8 / 10 / 11 mm² without mesh. Make Solid on
`shell-6`, `ff` and `scraper` is byte-identical before and now.

Full-field scans against a laser scan of the same part (`dev` / before / now):

| Case | Signed median, mm | Median distance, mm | p95, mm | Reference without mesh, % | Pits |
| --- | --- | --- | --- | --- | --- |
| `ff` | -0.016 / -0.011 / **-0.003** | 0.060 / 0.053 / 0.051 | 0.235 / 0.224 / 0.216 | 0.12 / 0.08 / 0.10 | 49 / 40 / 31 |
| second scan | -0.012 / -0.004 / -0.001 | 0.047 / 0.045 / 0.045 | **0.206 / 0.232 / 0.232** | 0.35 / 0.25 / 0.30 | 26 / 41 / 32 |
| third scan (does not reach the cap) | -0.006 / -0.007 / -0.006 | 0.035 / 0.037 / 0.037 | 0.247 / 0.233 / 0.236 | 0.35 / 0.26 / 0.32 | **17 / 29 / 35** |

So the gain over `dev` on Full-field scans is clear on `ff` only. On the second scan the surface lies
nearer the true place in the middle but p95 is worse, on the third there are twice as many small pits, and
on the first two the mesh reaches further past the open rims.

### Synthetic scenes, Reconstruct (`--truth-isolation --no-align --no-solid`)

44 scenes, 41 of them also in `dev`'s run. Against `dev` 28 of 1,443 numbers are worse, all of them in
`own_*` scenes (loops, invented area, p95 / p99 where walls are now kept); the relief, strays and holes
groups are clean. Against "before" 13 are worse, one of them in an old scene (`cylinder_r15_bare_table`,
p99 `0.296 -> 0.308 mm`).

| Scene | `dev` / before / now |
| --- | --- |
| `own_laser_box` | lost 1.49 / 0.03 / 0.03 %; holes 341 / 54 / 51 mm²; true surface points dropped by Merge 1,445 / 195 / 188 |
| `own_laser_plate` | lost 0.75 / 0.35 / 0.23 %; dropped 1,203 / 762 / 463; holes 55 / 52 / **104 mm²** (missing rim is now an enclosed hole) |
| `own_laser_shell` | lost 0.10 / 0.02 / 0.02 %; dropped 2,132 / 671 / 422 |
| `own_ff_plate` | lost 2.49 / 0.00 / 0.00 %; p95 0.264 / 0.161 / 0.159 mm |
| `own_ff_box_fine` (new) | before -> now: median distance 0.057 -> 0.053, p95 0.204 -> 0.189 mm, invented 319 -> 260 mm², holes 0.1 -> **9.8 mm²** |
| `own_ff_dome_fine` (new) | before -> now: median distance 0.058 -> 0.052, p95 0.196 -> 0.173 mm |
| `own_laser_dome_strays` (new) | before -> now: invented 4.9 -> 2.3 mm², loops 72 -> 64, p99 0.302 -> 0.277 mm |

### Tests (release, `RAYON_NUM_THREADS=6`, loaded PC)

- `scancraft-mesh`: 187 passed, 3 ignored. `scancraft-synth`: 53 passed, 2 ignored (plus the ignored
  alignment test).
- `scancraft-align`: unit tests 101 passed in the last run; `real_data` 3, `symmetric_plate` 2,
  `thin_wall` 11, `turned_over_plate` 1 passed. In two earlier full runs one unit test failed,
  `fit::tests::a_large_surface_indexes_and_fits_fast`: it has a limit of 30 s and took 201 and 474 s, against
  0.2-0.6 s otherwise. `fit.rs` is unchanged and does not use Merge; quick tests wait behind long ones in the
  shared thread pool (also with `dev`'s `merge.rs`: 12 of them took over 60 s). One run with `dev`'s `merge.rs`
  passed, so it is not shown that `dev` fails the same way.
- Merge's new rule was changed on purpose in eight ways, one at a time; the tests notice all but one (the
  minimum of three neighbours on the same face).

### Not settled

- What stays open is in open-issues §2.11: loose sheets, faces under about 100 points, `removal.rs`, the
  pits and the invented fringe on Full-field scans, Make Solid 0.03 mm too far in on
  `own_laser_dome_strays`.
- The cap rests on two private scans and on simulation.
- `shell-5+6` Reconstruct of `9ac51b14` has 960,585 triangles in the review and 951,069 in section 7; not
  explained.
- Run times were measured on a loaded PC and mean little: Merge's filter took 7.8 s instead of 7.4 s on
  2.9 million points, Reconstruct of `shell-5` showed no difference.
- The app was neither built nor started for the review. Synthetic Make Solid, plane cut, alignment and
  isolation were not run again over the whole catalogue.
