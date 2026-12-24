# Remove the scanning setup from a pass — library and proof (2026-12-24)

Job j-20261224-083528-f594, branch `agent/j-20261224-083528-f594`. Library function and proof
only, no app change and no UI (open-issues §4.9, second point).

## What was built

`crates/scancraft-fusion/src/setup.rs` (new), exported from `lib.rs`:

```rust
remove_setup(points, normals, setup_points, setup_normals, config, cancel) -> SetupRemoval
```

- **Fine placement**: trimmed point-to-plane ICP (bulk median/MAD trim, Huber weights) from pass
  points that lie on the setup; refuses beyond 1.5 mm / 0.5° with a plain reason. The residual is
  measured along the setup's local plane normal (PCA plane fitted on the full-resolution setup
  cloud around the nearest facing candidate, cached per setup point).
- **Which points are setup**: near the setup surface measured along its normal, facing the same
  way; the limit follows the measured noise (4σ, clamped 0.2–1.0 mm).
- **Side walls / thin parts**: the facing test keeps walls whose normal is well away from the
  setup's; a 3 mm plate's top stays completely (test `thin_plate_top_stays_completely`).
- **Unrecorded setup**: no surface there means not setup (measured 100 % kept in the matrix).
- **Crumbs**: loose pieces under 30 points near the setup with no part within 3 mm, flagged
  separately (`SetupRemoval::crumb`).
- **Wrong setup**: refused when the setup's above-table features (blocks, fixtures) are not
  covered by removed pass points.
- Cancel works; empty/NaN/duplicate/placeholder-normal input never panics (tests).

Proof harness `crates/scancraft-fusion/tests/support/mod.rs`: raycast renderer with exact truth
per point (setup kind vs part), table + 3 marker blocks + L-fixture, 6 parts (box, 3 mm plate,
lying cylinder, dome, bracket, part touching the fixture), noise 0.05/0.15 mm, offsets 0 / 0.3 /
0.5 mm and 0 / 0.2°, visibilities 100/50/20 % of the setup, moved block (+5 mm) and wrong setup
(blocks +25 mm, fixture mirrored). Tests in `tests/setup.rs` (12 tests); the full 108-case matrix
per seed runs as the ignored driver `tests/setup_matrix.rs`.

## Measured results (seed 1, full matrix, 108 cases + 4 safety cases)

| target | result |
|---|---|
| Part points >1 mm from table wrongly removed | 0.0000 % in every case (target ≤ 0.1 %) |
| Lowest 1 mm of side walls kept | 100 % in every case (target ≥ 70 %) |
| Setup points removed where recorded | 99.9–100 % (target ≥ 98 %) |
| Unrecorded setup kept | 100 % in every case |
| Correction, full visibility | ≤ 0.05 mm and ≤ 0.03° in all 36 Full cases (target met) |
| Correction, Mid/Low visibility | not always met: worst 0.31 mm / 0.10° (Low, part touching the fixture, noise 0.15); 24 of 108 cases over target, all of them correction-only |
| Moved block | 100 % of its points off the recorded setup kept; the rest of the setup 99.9 % removed |
| Wrong setup / offset beyond limits | refused, 0 points removed |
| 1M vs 1M points | 12.4 s on this 4-core VM (target 5 s — NOT met) |

## What was not met, and why

- **Correction at Low/Mid visibility** (20–50 % of the setup seen, close-ups on the part): the
  correction is under-constrained there (few correspondences, weak rotation leverage). Full
  visibility meets the target everywhere; the classification targets hold at every visibility.
- **1M vs 1M in 5 s**: measured 12.4 s (was 15.6 s before the fit-sample cap of 200 000 points).
  The remaining cost is the per-iteration matching over the fine fit sample plus the
  classification pass; a faster grid or a coarser-to-fine schedule is the next step.
- **Moved block, raw share**: only 36 % of all moved-block points are kept, because its bottom
  face still lies on the recorded table strip and its top is coplanar with the old block's top
  where they overlap — those points are genuinely on the recorded setup surface and the rules
  remove them. The meaningful check (points off any recorded surface) is 100 % kept.

## Key findings while debugging (measured, not guessed)

- Trimming the best-fitting 40 % of residuals selects the noise-lucky subset and centers the trim
  near zero whatever the transform — it eats the offset signal (fixed point 0.35 mm off). Bulk
  median/MAD over all matches fixed it.
- A coarse (2 mm) voxel subsample of the setup for fitting biased the correction by 0.15 mm: the
  noisy voxel key splits the surface into noise-conditioned layers and the nearest-candidate
  pick prefers one. A 0.5 mm subsample (below the point pitch, effectively no selection) converges
  to 0.008–0.03 mm.
- The residual must run along the setup plane normal only; averaging in the pass normal injected
  its noise and biased the fixed point by 0.16 mm.
- The wrong-setup check's dominant plane must be refined on plane inliers that also face like the
  plane; the table's own side faces otherwise tilt it ~1°, which over a 160 mm table moved edge
  points 2 mm off the plane and made them count as "features" (wrong setup passed at 94 %
  coverage). Features are now one-sided (above the dominant plane).
- Test-harness bug found on the way: the wrong-setup case originally rendered the pass on the
  same (wrong) scene as the recording, so pass and setup agreed perfectly. Fixed with
  `run_case_scenes` (record scene ≠ pass scene).

## Rule on/off checks (each rule's test fails without it)

| rule | switched off | observed (measured this session) |
|---|---|---|
| crumb rule | `crumb_max_points = 0` | crumbs 133 -> 0 (`crumbs_are_flagged_separately` fails) |
| wrong-setup check | `min_feature_coverage = 0` | wrong setup not refused, 106 080 points removed (`feature_coverage_refuses_the_wrong_setup` fails) |
| correction limits | `max_correction_mm/deg = 100` | 2 mm / 1° offset accepted, 121 491 points removed (`offset_beyond_the_limits_is_refused` fails) |
| fine fit sample | `fit_sample_mm = 2.0` | correction error 0.15 mm at 0.3 mm offset, was 0.008 (`correction_within_target…` fails) |
| bulk trim | best-40 % trim | fixed point 0.35 mm off at 0.3 mm offset (measured during debugging) |
| setup-normal residual | mean of both normals | fixed point 0.16 mm off (measured during debugging) |

Not cleanly demonstrated: the facing test on/off. On the box case at noise 0.05 the removal count
barely changes (121 469 vs 121 460) because the along-normal limit alone already keeps the walls
there; at noise 0.15 (limit 0.6 mm) the facing test is what keeps wall points within the limit.
A dedicated on/off measurement for the facing rule is still open.

## Tests run

- `cargo test --release -j 4 -p scancraft-fusion -- --skip discovery`: 56 lib + 12 setup tests,
  0 failed (exit 0).
- `cargo test --release -j 4 -p scancraft-synth -- --skip discovery`: 34 passed, 2 ignored,
  0 failed (exit 0).
- Full matrix seed 1 via the ignored driver: 108 cases, 24 failing — all correction-accuracy at
  Mid/Low visibility, classification targets green everywhere; moved-block and wrong-setup cases
  pass. Seeds 2–3 and the final seeds 4–6 were NOT run (time limit); the brief's "run seeds 4–6
  once at the end" is therefore not done.

## Files

- `crates/scancraft-fusion/src/setup.rs` (new), `lib.rs` (one `mod` + `pub use`).
- `crates/scancraft-fusion/tests/support/mod.rs`, `tests/setup.rs`, `tests/setup_matrix.rs`
  (ignored dev driver).
- This report, open-issues §4.9, one AGENTS.md log line.

Branch `agent/j-20261224-083528-f594`.
