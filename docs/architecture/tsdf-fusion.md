# TSDF fusion (`crates/scancraft-tsdf`)

A second way to turn the depth frames of a pass into a surface, next to the surfel model: a sparse
truncated signed distance volume (TSDF) with one distance field per world direction. It is meant as
an optional mesh tool after the scan and later as a live preview. It replaces neither keyframes nor
passes.

**Status (2026-12-22):** the CPU reference and its tests exist. Nothing in the app uses it. The
comparison with the surfel path on synthetic scans (stage 1) decides whether it goes on to recorded
passes (stage 2), a GPU version (stage 3) and the app (stage 4).

The rules below are fixed: every backend follows them, and results are compared with
`CpuVolume`. The design comes from published papers only (Curless & Levoy 1996, KinectFusion 2011,
Voxel Hashing 2013, Bylow 2013, Voxblox 2017, directional TSDF by Splietker & Behnke 2019). No code
from GPL projects was read or used.

Lengths are millimetres. Sensor axes: +X right, +Y depth, +Z up. `h` is the voxel size.

## 1. Data

```rust
#[repr(C)]
pub struct Voxel { pub s: i32,    // sum of floor(sd * 1024 + 0.5): signed distances in 1/1024 mm
                   pub nf: u32 }  // surface votes N in the low 16 bits, free votes F in the high 16
pub struct SlotKey { pub brick: IVec3, pub dir: u8 }  // dir 0..5 = +X -X +Y -Y +Z -Z (world)
```

- A **brick** is 8³ voxels, a **slot** is one direction of one brick: 4,096 bytes. Voxel `(x, y, z)`
  is entry `x + 8 * (y + 8 * z)` and sits at `(brick * 8 + (x, y, z)) * h`.
- Six directions keep the two faces of a thin wall apart. In a single field they cancel each other.
- Every frame has weight 1. At most 65,535 frames go into one volume, so nothing saturates.
- **Any frame order gives the same words, and `unfuse` gives the words of a volume that never saw
  the frame, but only while the slot set is fixed before the first frame.** A volume that gets slots
  as frames arrive must not un-fuse: clear it and fuse the kept frames again.
- Bricks lie within ±65,536 on every axis (±209 m at 0.4 mm). Surface beyond that can only come from
  a broken pose and gets no slots.

| `h` | 0.4 (default) | 0.5 | 0.7 | 1.0 (preview only) |
|---|---|---|---|---|
| τ = 1.75 h + 0.5 (truncation) | 1.2 | 1.375 | 1.725 | 2.25 |

## 2. Frame preparation (`prepare_frame`)

Input: the depth image the tracker was given, the points that were really fused (sensor frame,
before thinning), the tracker's `EdgeFilter`, the pose.

1. Each fused point is projected to its pixel. It matches if the depths agree within
   `max(0.02 mm, 0.6 * scale)`. The scale is 0.01 mm per unit on the POP 4 and 0.1 mm in the
   simulator, hence a tolerance in mm. The first matching point of a pixel counts.
2. Every pixel becomes one of:
   - **unknown** (raw 0): no depth, or rejected by the edge filter over the full depth range. The
     edge filter wins over a fused point. This happens where the background lies beyond the
     tracker's range: the tracker does not see that step, this filter does.
   - **free votes only** (raw kept, mask 0): measured, but not fused (cropped, masked, out of range),
     seen flatter than cos 0.17 (about 80°), or without a real normal.
   - **surface**: matched by a fused point.
3. `DepthMap::to_point_cloud_with` uses the viewing direction as the normal where it finds no
   neighbours to take tangents from. A normal parallel to the ray (1 - cos < 1e-6) at a pixel without
   fused neighbours 2 px away in one image direction is such a fallback. It does not vote.
4. The **direction mask** has bit d set if the world normal's component along d is within 0.10 of the
   largest. A surface near 45° therefore votes in two or three directions.
5. A texel is 8 bytes: `raw | mask << 16`, and the sensor-frame normal, octahedral with 16 + 16 bits
   (0..65534, so that the axes are exact).

`PrepStats` counts fused points, matched points, grazing pixels, fallback normals and pixels with
free votes only. `fused_points - matched` are the points that cannot vote, such as those held back
from an earlier frame.

## 3. Kernel (one voxel of one slot)

```text
q = Minv * p                                   // sensor frame
if q.y < 50 return
fu = fx*q.x/q.y + cx;  fv = cy - fy*q.z/q.y;  u = floor(fu+0.5);  v = floor(fv+0.5)
if outside the image or raw(u,v) == 0 return   // unknown, never free
d  = bilinear if all 4 neighbours are measured and max-min <= 1.5 + 0.004*depth(u,v), else depth(u,v)
r  = d - q.y
if mask(u,v) == 0 { if r > tau and r > 1.0 + 0.004*d { F += 1 }  return }
on = q / q.y;  n = normal(u,v);  G = max(-n.on, 0.05*|on|);  cos = -n.on/|on|
sd = r * G                                     // distance to the measured plane, + in front
if sd > tau { if r > 1.0 + 0.004*d { F += 1 }  return }
if sd < -tau return                            // behind the surface is unknown
if bit dir is not in mask(u,v) return
if |r| > 1.5*tau {                             // slanted view: does the plane reach this far?
    foot = q - n*sd;  (u2,v2) = pixel of foot
    if outside or raw(u2,v2) == 0 return
    if |depth(u2,v2) - foot.y| * cos > 0.4 return
}
s += floor(sd*1024 + 0.5);  N += 1             // un-fuse: the same, subtracted
```

`Minv` is computed once, in f64, and handed over as 12 f32. Always `floor(x + 0.5)`, never `round`.
`CpuVolume` skips bricks outside the viewing pyramid or far behind the deepest pixel; a test checks
that no skipped brick would have changed. `tests/kernel.rs` holds the volume to a second kernel written
in f64 from the rules above, and `votes_worked_out_by_hand` has single voxels on both sides of every
limit. Another backend should pass both.

## 4. Slots (`touched_slots`, `SlotCounter`, `plan_slots`)

- Every second pixel (checkerboard) with a mask takes the box round `p ± n*τ`, padded by 0.5 h, and
  claims every brick in it once per direction bit.
- Over a pass, bricks touched by only one frame are dropped. Their surface area is reported
  (`lost_area_mm2`).
- `plan_slots` starts at the wanted voxel size and steps through 0.4, 0.5, 0.7 mm until the expected
  peak fits the budget. Otherwise it refuses with `OverBudget` and the numbers of the coarsest step.
  `LADDER_MM` may only hold sizes that passed the stage 1 comparison. A voxel size outside 0.1 to 5 mm
  is refused (`BadVoxelSize`).
- Frames need not be prepared again for another voxel size: the texels do not depend on it, and the
  volume uses its own voxel size.

## 5. From six directions to one field (`resolve_layer`)

- A direction is valid if `N >= max(min_obs, 0.25 * largest N)` and `F <= 2 N`. Its value is
  `s / (1024 N)`. `min_obs` is 2. Without the 25 % rule two stray votes outweigh a hundred good ones.
- Reference: the smallest value that is not negative, or else the negative value nearest to zero. The
  result is the mean, weighted with N, of the valid values within 0.5 h of the reference.
- No valid direction: `+INFINITY` (seen through) if the largest F is at least 2 and above the largest
  N, otherwise `NaN` (unknown).

## 6. Mesh (`mesh`, `scancraft_mesh::BlockMesher`)

- A cell with a `NaN` corner makes no triangle, so no inner shell is invented.
- A `+INFINITY` corner counts as `+h`, but only if the cell also has a finite corner outside
  (>= 0). The surface closes against free space only right beside a measured crossing.
- Bricks are resolved and meshed in layers along x, two layers in memory at a time. `BlockMesher` is
  also what `MarchingCubes` runs on; a test holds its output bit for bit to the earlier code.
- Pieces with fewer than 24 triangles are dropped and their area is reported. There is no limit
  relative to the largest piece.

## 7. Memory

Slots alone, KB per mm² of surface, measured by `large_sheets_match_the_memory_table` on 450 x 300 mm
and 900 x 600 mm sheets with both faces scanned:

| | 0.4 | 0.5 | 0.7 | 1.0 |
|---|---|---|---|---|
| Sheet flat on a world axis | 0.79 | 0.51 | 0.26 | 0.13 |
| 45° about one axis | 2.26 | 1.09 | 0.58 | 0.28 |
| Normal (1,1,1), the worst | 3.45 | 2.22 | 0.92 | 0.46 |
| 450 x 300 mm, both faces (270,000 mm²) | 0.22-0.95 GB | 0.14-0.61 | 0.07-0.25 | 0.04-0.13 |
| 900 x 600 mm, both faces (1.08 M mm²) | 0.9-3.8 GB | 0.6-2.4 | 0.3-1.0 | 0.1-0.5 |

A 280 x 180 x 90 mm box with 3 mm walls (150 frames, 0.4 mm) needs 56,700 slots = 233 MB lying flat and
67,800 = 279 MB turned.

**The budget covers the peak:** slots, the two resolved layers, prepared frames kept in RAM
(2.62 MB each), GPU readback, and the mesh with the mesher's lists. The mesh is estimated from the
seen surface: `area * |n|₁ / h²` vertices and about 100 bytes per vertex while small pieces are
filtered out, which came to 0.5-0.9 of the slots. `PeakEstimate` lists the parts.
`peak_memory_matches_the_estimate` counts the real allocations: the expected peak was 0.99 to 1.07 of
them without the frames on exact frames. With 0.2 mm of noise and pose errors of 0.45 mm / 0.1° it was
1.09 to 1.25 (0.4 mm voxels): the errors spread one surface over more bricks, whose mean areas are added
up. That is the safe side, but such a pass can end at 0.5 mm although 0.4 would just have fitted. A face
that lies exactly on a plane of voxels gets up to twice the vertices (0.82 in the worst case tried). `TsdfReport::measured_peak_bytes` is added up from buffer sizes and was
within 0.2 % of the allocator.

Offline budget: 2 GiB or a quarter of the RAM, whichever is less; 1 GiB if the RAM size is unknown.
Preview: 256 MiB.

## 8. Speed (CPU)

Box above, 6 threads at low priority on a PC that was busy with other work: preparing a frame
5 ms, finding its slots 7 ms, integrating 102 ms (flat) and 124 ms (turned). Resolving and meshing the
whole volume took 0.5 s for 4.8 M triangles.

## 9. Passes with too few views

The weak spot is few votes per spot, not scanning from one side: with a realistic pose error such
passes build false surface inside the part. `TsdfReport::votes` is a histogram of the surface voxels
(measured within h/2 of the surface, each spot once) by the votes of their best direction. Surface
that the two-frame rule left out counts as one vote, and a pass without any surface as 100 % too few.
`share_below(n)` gives the share under n votes, and `check_votes(max_share)` refuses with
`TooFewViews`.

The rule is **frozen**: refuse a pass if more than `MAX_FEW_VOTES_SHARE` = 40 % of its surface has
fewer than `FEW_VOTES` = 23 votes. It comes from calibration seeds 1-8 of the comparison
(`docs/reports/2026-12-22-tsdf-stage1.md` §4): it refuses cases 5, 6 and 15 and accepts case 23.
It is on the careful side: it also refuses three dense cases whose surface is good (fins turned
to the grid diagonal, fins with bad frames, fins with mixed edge pixels). Votes count frames, not
independent directions.

## 10. Accuracy of the reference without noise

| Case | Result |
|---|---|
| Plane, 10 frames at 0°, 30°, 60°, along a world axis and tilted | bias at most 0.0001 mm, p99 at most 0.0012 mm |
| Principal point at 170.6 px | bias below 0.0001 mm, p99 0.0011 mm |
| Plane at 75°, voxels in the ±τ band | all have the full 10 votes |
| 1 mm sheet, 40 frames all round | bias at most 0.0010 mm, p99 at most 0.014 mm, both faces, no extra layer |
| Thin plate seen up to 70°; from 75° only; from 78° only | mesh ends 0.35 / 0.34 / 0.18 mm past the rim at most (1.1 and 1.3 mm from 75° and 78° without the foot-point test) |
| 2 mm plate seen from above only | nothing deeper than 0.19 mm, no underside |

## 11. Tried and rejected

Measured with the design's prototype on synthetic frames, before this crate.

- **One field for all directions:** +0.09 mm bias on 1 mm sheet and metres of open edge.
- **Truncation of 3 mm:** +0.4 mm on a 2 mm sheet.
- **Distance along the ray** instead of to the plane: 4.0 m of open edge against 0.7 m.
- **A fixed limit on the ray distance** instead of the foot point: 1.5 τ starves slanted views, 3 τ grows
  50-150 mm² of false surface past the rims of sheets.
- **Free space treated as unknown:** 320-350 mm of open edge against 20-80 mm. **Free space that always
  closes a cell:** five times the false surface in a scene with a table.
- **A dense volume:** 6.9 GB for a 600 mm part at 0.5 mm.
- **Weights by angle or distance:** left out because weight 1 keeps removal simple. Untested, not
  disproved: small integer weights would still allow exact removal.

Not in this version: laser modes (they have no depth image), colour, refining poses against the volume.
