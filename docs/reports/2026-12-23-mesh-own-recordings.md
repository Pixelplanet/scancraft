# Meshes on real ScanCraft recordings: old vs new (2026-12-23)

Branch `agent/mesh-own-scans`. Comparison of base `d0aad45` (`dev`'s mesher) against `03562cc`
(the seven mesh fixes of `2026-12-22-mesh-own-scan-noise.md`) on five real ScanCraft scans
(`scraper`, `shell-3`, `shell-5`, `shell-6`, `ff`), the two-pass combination `shell-5+6`, and
two real references (`revo-scraper-v1` `R3` fused cloud for `scraper`, and `ff-laser` for `ff`).

## In short

- **Better:** Make Solid on `ff` improves sharply against `ff-laser` (signed median `+0.208 -> +0.054 mm`, `|p50| 0.214 -> 0.074 mm`, `p95 0.547 -> 0.289 mm`, pieces `2 -> 1`, genus `18 -> 9`), and Reconstruct cuts open-hole area on `ff` (`25.0 -> 0.2 mm²`), `shell-5` (`180.0 -> 122.1 mm²`), `shell-6` (`98.7 -> 24.9 mm²`) and `shell-5+6` (`454.3 -> 228.9 mm²`).
- **Worse:** On `ff` Reconstruct, Fix 6 expands the support radius to **`4.252 mm`** (triangles collapse `290k -> 102k`), shifting the outer surface `+0.050 mm` outward (`-0.007 -> +0.043 mm`), raising `lost_scan` (`9.28% -> 11.70%`, `6.72%` without Fix 6) and `inv_scan` (`72 -> 294 mm²`). On `shell-5`/`shell-6`/`shell-5+6` Reconstruct, Fix 1 leaves behind-surface noise blisters poking through the back of the shell (`shell-5` `inv_scan 47.6 -> 163.9 mm²`, loops `370 -> 546`). `shell-6` Make Solid gains 3 tunnels (`21 -> 24`).
- **Real noise is higher than simulated:** `shell-5` and `shell-6` are `1.5–1.8×` rougher than the `0.10 mm` laser assumption (`0.179 / 0.152 mm`); `ff` is `2.3×` rougher than the `0.23 mm` Full-field assumption (`0.525 mm`, `96.9%` layered), though its merged cloud agrees closely with `ff-laser` (`|p50| 0.040 mm`, `p95 0.144 mm`).
- **Still open:** Merge's outlier filter (Stage 3), the two real-scan regressions above (Stage 4), and `scraper`'s pre-existing isolation/surface losses (`lost_scan 2.95% / 5.90%`, `comp 6 / 5`).
- **Recommendation for `dev`:** **No — do not merge as-is.** Fix the uncapped support radius (Fix 6) on rough Full-field HD scans and the behind-surface blisters (Fix 1) on rough laser scans first.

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
`180 -> 122 mm²` on `shell-5`).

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

- `scraper`: `own_scan_mesh isolate` kept `47,513 / 362,616` points (`13.1%`, median quality `21.0`). Visual inspection showed the scraper cleanly separated from the turntable, though detached scraps below the handle remained (`comp = 6 / 5` in both meshers).
- `ff-laser`: `own_scan_mesh isolate` kept `103,557 / 117,192` points (`88.4%`, median quality `13.0`), clean.
- `ff`: plain `segment_object` found no support plane and left a tilted table strip attached. Running `own_scan_mesh isolate --table-cut` found the tilted table plane (`n = (-0.214, -0.600, 0.771)`), removed points within `1.0 mm` of it, and kept `172,611 / 258,851` points (`66.7%`, median quality `22.0`). Visual inspection confirmed the round cap and keyhole plate are intact and the table strip is gone.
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

- `cmp_ff_rec_v1.png`, `cmp_ff_rec_v2.png` (`ff` Reconstruct, base left / new right): base is pitted and jagged around the keyhole cutout; new is heavily over-smoothed (melted appearance, crisp rim and cap curvature flattened out by the `4.252 mm` support radius).
- `cmp_ff_sol_v1.png`, `cmp_ff_sol_v2.png` (`ff` Make Solid, base left / new right): clear improvement on new — the cratered pits and ragged lumps across the keyhole plate and cap rim are gone, matching the `0.154 mm` outer-surface gain.
- `cmp_shell5_rec_v1.png`, `cmp_shell5_rec_v2.png` (`shell-5` Reconstruct, base left / new right): base shows a clean dark-red back side; new shows dozens of small grey blisters/flaps protruding through the back of the shell, matching `inv_scan 47.6 -> 163.9 mm²` and `loops 370 -> 546`.
- `cmp_scraper_rec_vs_sol.png` (`scraper`, base == new): detached turntable/table scraps kept below the scraper explain the `comp = 6 / 5` and `holes = 413.4 mm²` in both versions.

## 4. Answers to Stage 2 questions and ablation results

### Question 1: better, worse, and larger than Check 2's smallest visible difference

- **Clearly better (> floor):** `ff` Make Solid (`signed p50 -0.154 mm`, `|p50| -0.140 mm`, `p95 -0.258 mm`, `comp 2 -> 1`, `genus 18 -> 9`, `no_mesh 1.76% -> 0.42%`, `lost_ref 0.77% -> 0.28%`); `ff` Reconstruct `holes(cloud)` (`25.0 -> 0.2 mm²`) and `no_mesh` (`0.48% -> 0.10%`); `shell-5` / `shell-6` / `shell-5+6` Reconstruct `holes(cloud)` (`-58`, `-74`, `-225 mm²`).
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

Two local replacements were measured:

- **Candidate A (local density ratio):** keep points above the global limit when `mean[i] <= 1.5 * median(mean[j])` over the `k` nearest neighbours and `mean[i] <= max(6 * mu, 8 * pitch)`.
- **Candidate B (local density + coherent oriented sheet):** same local ratio and global cap, restricted to same-facing neighbours (`n_j · n_i > 0.7`, at least `min(6, ceil(k/2))`) that lie near the point's tangent plane (median `|(p_j - p_i) · n_i| / d_ij <= 0.30`).

| Check / scan | Old (`03562cc`) | Candidate A | **Candidate B (kept)** |
| --- | --- | --- | --- |
| `accurate_pass_wins_and_noise_is_removed` | — | `0/295` strays, mean err `0.123 mm` | **`0/295` strays, mean err `0.116 mm`** |
| `own_laser_box` outliers / Rec `lost` / `holes(ref)` | `1,587` / `1.48%` / `301.9` | `148` / `0.04%` / `56.9` | **`147` / `0.03%` / `55.4 mm²`** |
| `own_laser_plate` outliers / Rec `lost` / `holes(ref)` | `1,472` / `0.69%` / `53` | `108` / `0.13%` / `108` | **`509` / `0.33%` / `72.9 mm²`** |
| `flat_laser_strays` Rec probes / `inside_area` | — (checked in §7) | `84/86` / `29.2 mm²` | **`84/86` / `29.2 mm²`, rms `0.049 mm`, p99 `0.454 mm`** |
| `scraper` Rec `comp` / `lost_scan` / `holes(cloud)` | `6` / `2.95%` / `413.4` | **`7` (+1 loose)** / `2.48%` / `35.8` | **`6` / `2.66%` / `29.6 mm²`** |
| `shell-3` Rec `outliers` / `lost_scan` / `loops` | `2,630` / `0.21%` / `107` | `46` / `0.13%` / `74` | **`717` / `0.13%` / `74`** |
| `shell-5` Rec `outliers` / `inv_scan` / `loops` | `2,880` / `163.9` / `546` | `1,609` / `181.4` / `525` | **`2,393` / `98.8 mm²` / `424`** |
| `shell-6` Rec `outliers` / `inv_scan` / `lost_scan` | `2114` / `25.5` / `0.78%` | `210` / **`98.5` (3.9×)** / `0.46%` | **`1,881` / `26.8 mm²` / `0.66%`** |
| `ff` Rec `outliers` / `comp` / `support` | `2,281` / `6` / `4.252` | `1,043` / `4` / `4.687` | **`1,877` / `4` / `4.680 mm`** |

Candidate B meets the `own_laser_box <= 0.5%` target (`0.03%`), adds **zero** loose pieces on any
real scan (Candidate A added one on `scraper`), keeps `shell-6` clean (`inv_scan 26.8` vs A's
`98.5 mm²`), and cuts `shell-5`'s Reconstruct blisters sharply (`inv_scan 163.9 -> 98.8 mm²`,
`loops 546 -> 424`). Note `ff` Reconstruct's `support` grew slightly (`4.252 -> 4.680 mm`),
addressed next in Stage 4.

- **New test:** `merge::tests::sparse_steep_wall_is_kept_while_strays_are_removed` (`with_floating=false`: `wall 595/595`, `behind 0/40`; `with_floating=true`: `wall 595/595`, `floating 0/25`, `behind 0/40`). Without far outliers inflating `sd`, the old global `mu + 3 * sd` threshold drops `560/595` of the steep-wall points (`scipy.spatial.cKDTree` check: `mu=0.498, sd=0.225, limit=1.172 mm`, wall median `1.251 mm`).
- **Tests:** `cargo test --release -j 6 -p scancraft-align` exit `0` (`96 passed` lib, `3 passed / 4 ignored` `real_data`, `2 passed` `symmetric_plate`, `11 passed` `thin_wall`, `1 passed` `turned_over_plate`, `0 failed`).
- **App copy (`apps/scancraft/src/removal.rs::outlier_flags`, untouched here):** Yes, it should follow Merge's new rule. Today it is an exact copy of the old global `mu + sigma * sd` rule taking `&[Vec3]` without normals; updating it to accept oriented points (`&[(Vec3, Vec3)]`) lets it reuse Candidate B directly (falling back to Candidate A only when normals are missing).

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
- Visual inspection (`cmp_ff_rec_s41_v1.png`, `cmp_ff_rec_s41_v2.png`): the melted appearance is gone; the cap and keyhole plate rims are crisper and more faithful to the scan, with a small detached flake above the plate edge and minor surface pitting on the extremely noisy (`0.525 mm` std) keyhole face.
- `own_ff_plate` Reconstruct: `support 2.665 mm`, `signed +0.0057 / |p50| 0.0349 / p95 0.1603`, `lost 0.00%`, `holes 0`, `inv 57` (down from `67` in `03562cc`). One feature probe flipped (`failed 5 -> 6`, from Stage 3 Merge keeping 120 more points; checked in §8).
- **New test:** `implicit::implicit_tests::a_dense_very_noisy_cloud_caps_its_support_radius` (`cargo test --release -j 6 -p scancraft-mesh`: exit `0`, `185 passed, 0 failed, 3 ignored`).
