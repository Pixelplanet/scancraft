# 2026-12-10: `metroExtra.bin` decoded — the POP 4's factory laser model

The file `/data/camparam_blue/metroExtra.bin` (42 624 B) was downloaded from the scanner at every
connect but its meaning was open (`docs/protocol/laser.md` §4, "not decoded"). It is now decoded:
it is a **per-line UV-to-UV model in the rectified blue stereo frame**, not a set of light planes.
It reproduces Revo's own calibration images to 0.15–0.6 px, and the planes fitted from it agree
with ScanCraft's independently calibrated 48-plane set to 0.24° / 0.22 mm (medians).

All work used the private `revo-calib/` folder in the checkout (Revo's own calibration of the
user's scanner). Nothing from that folder is in this repository; only derived layout facts,
formulas and error statistics are recorded here.

## 1. What the file is

`RPACalibLaserLog.txt` (14:21–14:23 on 2026-06-19) shows Revo fitting, per laser direction, 15
lines; each line is split into five segments along `x` in `[0, 1024]`, every segment fitted from a
few hundred detected centres in the left *and* right images (`leftFinalRes size 15 rightFinalRes
size 15`, `multi laser type: UV2UV_SEGMENT`). The header timestamp of `metroExtra.bin` is
`20260619142306`, the same minute. So the file is the result of that run.

The model maps a point of a laser line in one rectified image to the column of the same 3D point
in the other image, at the same rectified row. This is what makes it usable for pairing and depth
without the online plane calibration.

## 2. Layout (confirmed)

Little-endian; `[C]` on the 42 624-byte version on this scanner.

| bytes | content |
|---|---|
| 0 | 18 B serial, NUL padded (never printed, never committed) |
| 18 | 14 B timestamp, ASCII digits `20260619142306` |
| 32 | `u32` `0x000a0309` (its low byte is the log's `extraParamVersion 9`) |
| 36 | 8 B opaque section header of direction 0 |
| 44 | 30 blocks × 704 B |
| — | 10 B separator `0x0a 0x00` + 8 B header of the next section |
| — | 30 blocks × 704 B (direction 1, its own 8 B header) |
| — | 10 B separator `0x0a 0x00` + 8 B header of the single-line record |
| 42 304 | 320 B: 40 `f64` single-line record (direction 2) |

The earlier note "the second half (from double 2641) is not doubles" was an alignment artefact:
the 10-byte separators shift the doubles by 2 bytes, so the first section's doubles start at
offset 44 (≡4 mod 8) and the later ones at ≡0 mod 8. After each separator the data is contiguous
doubles again.

A **block** (88 `f64`):

- doubles 0–39: five `(v0, v1, c0..c5)` bands of group 0;
- doubles 40–79: five bands of group 1;
- doubles 80–87: four `(u, v)` anchor points.

The bands are `v ∈ 0–204.8, 204.8–409.6, …, 819.2–1024.0`. A band is

```text
x' = c0*x^2 + c1*x*v + c2*v^2 + c3*x + c4*v + c5
```

with `x` the column in the other image and `v` the row, both in the rectified blue frame
(`mapparamL.bin`/`mapparamR.bin`, principal points from `pL`/`pR`; `v_R = v_L`). Group 0 gives
the left column from a right column, group 1 the right column from a left column.

Every section has 30 blocks, but blocks 15–29 repeat blocks 0–14's first group bit-for-bit; their
second group is that first group shifted by ~1.2 px in `c5`, and their anchor points are shifted
(shifted in `u`). That matches the log's two
calibration stages ("origin"/"returned"); the usable model is the first 15 blocks.

Blocks 0–14 of a section are the 15 lines ordered by their left column at mid-height (about
one line pitch apart; monotonic for both directions on this scanner), so a detected line's index
is its rank across the image.

The single-line record is: left initial plane, left fitted plane, four anchors, right initial
plane, right fitted plane, four anchors. A plane is
`X = c0*Y^2 + c1*Y*Z + c2*Z^2 + c3*Y + c4*Z + c5` in mm, rectified blue left frame.

## 3. How the meaning was found

1. **The single-line record was the Rosetta stone.** Its six coefficients match the app's
   independently measured D2 plane (X ≈ 59.3 mm, Y slope 0.021). Intersecting the `chkD2` left
   line with that plane and projecting into the right image put **85 %** of the samples on the
   right laser line, at the observed column, at Z = 234–257 mm. That fixed the coordinate frame
   (rectified blue left) and the plane formula.
2. **The same formula applied to the cross blocks fails.** `X = c0*Y^2+…+c5` with the cross
   coefficients places the planes hundreds of mm from the projector and gives chance-level
   right-image agreement. A conic `f(u,v)=0` in raw or rectified pixels puts ≲4 % of its samples on
   bright pixels (chance). Polynomials in `(u, disparity)` or `(u, depth)` also fail. A global
   affine fit of line positions cannot reproduce the bands' slopes (they vary 1.1–1.6 while the
   image lines are parallel within ±5 %).
3. **The UV-to-UV reading fits.** Treating group 0 as `u_L = f(u_R, v)` and group 1 as
   `u_R = g(u_L, v)` in the rectified frame, with the bands selected by `v`, reproduces the detected
   right lines to a fraction of a pixel (§4). Raw pixels are off by tens of pixels; the rectified
   frame is required.
4. **Direction assignment.** Section 0 matches `chkD0` and section 1 `chkD1`, both with their own
   first 15 blocks; the duplicated 15–29 blocks do not improve anything.

## 4. Residuals on Revo's calibration images

Method: Steger centres (`scancraft_laser::steger`) linked into chains, rectified with the file's
`mapparamL/R.bin`; for each left chain the model predicts the right column for every line, and the
closest right chain is taken as the partner. Chains ≥50 points, all three plate poses of each
direction (Revo's `Image{0,1,2}`):

| direction | image | chains ≤3 px | median | 90 % | outliers |
|---|---|---|---|---|---|
| 0 (`chkD0`) | 0 | 49 | **0.61 px** | 1.26 px | 12 |
| 0 | 1 | 42 | **0.61 px** | 0.83 px | 6 |
| 0 | 2 | 11 | **0.58 px** | 0.74 px | 4 |
| 1 (`chkD1`) | 0 | 44 | **0.35 px** | 0.88 px | 20 |
| 1 | 1 | 20 | **0.40 px** | 0.81 px | 10 |
| 1 | 2 | 4 | **0.54 px** | 0.81 px | 6 |

The residuals are the same at all three plate distances/poses, which is the point of a UV-to-UV
model: it does not depend on the object. Images 1–2 simply show fewer long chains (part of each
line leaves the frame).

The longer chains reach 0.15–0.3 px; a group-1 prediction as stored has a constant bias of
~1.7 px (direction 0) / ~0.4 px (direction 1), so the tool inverts group 0 numerically (the
quadratic in `u_R`, root nearest the left column). Outliers are short chain fragments split by the
plate's coded markers that found a neighbouring line's partner; they do not indicate a wrong
model.

Independent earlier check in Python with a simple parabola peak detector gave the same picture:
0.2–0.9 px for the inverse group.

## 5. Planes and the 48-plane set

Evaluating the model on a `(u, v)` grid, triangulating (`f` = 1482.669, cxL = 340.440,
cxR = 950.008, cy = 485.670, baseline = 118.63 mm) and fitting a plane per line gives 15 planes per
direction. They form an exact fan:

| direction | common point (mm) | plane residual rms |
|---|---|---|
| 0 | (47.3, 7.0, −0.6) | 0.10 mm |
| 1 | (51.2, 0.0, 0.1) | 0.10 mm |

The apex is the projector. Against `scancraft_planes_48.json` (ScanCraft's calibration of the same
scanner from a real scan; 23 + 25 planes):

- normal difference median **0.24°** (max 2.18°),
- offset difference median **0.22 mm** (max 1.48 mm) over all 30 model planes,
- family signs agree: direction 0 → family −1, direction 1 → family +1 (the app's
  rectified-slope convention).

The single-line record's left plane agrees with the app's independent D2 plane (normal (-1, 0.021, 0.001), offset -59.07 mm) to 0.26 mm in offset and 0.7 % in the Y slope.

## 6. Code and tool

- `crates/scancraft-laser/src/metro.rs`: `MetroModel::parse`, `MetroBlock::left_from_right`,
  `right_from_left`, `right_from_left_refined`, `MetroModel::right_candidates` /
  `left_candidates` (predicted partner column for all 15 lines — what pairing needs),
  `MetroModel::planes(&Rectified)` (one `LaserPlane` per line, ready for `LaserPlaneSet`).
  Unit tests build synthetic files (two sections, 15 or 30 blocks, the single record, truncation
  and band errors) and check a synthetic fronto-parallel plane is recovered.
- Verification tool:

  ```bash
  cargo run -p scancraft-driver-revopoint --example metro_extra -- <calibration folder>
  ```

  `<calibration folder>` is Revo's `BLUE` folder (or its parent): it finds
  `camparam/{camparam.yaml,mapparamL.bin,mapparamR.bin,metroExtra.bin}`,
  `laserPlane/chkD0|chkD1/Image{L,R}0.bmp` and `scancraft_planes_48.json` when present. It prints
  the decoded model, the model planes, the agreement with the reference set and the per-chain
  residuals. The serial is never printed.

Not wired into the live app: `docs/STATUS.md`/open issues stay as they are for that step.

## 7. Open points and assumptions

- The four anchor points per block are undecoded. They do not lie on the detected lines in raw or
  rectified coordinates; most likely they are the fit's initial samples ("initial parameters" in
  the log). Not used.
- The 8-byte section headers differ per direction (one byte distinguishes the two cross
  directions and the single-line record) but are not further decoded.
- The duplication of blocks 0–14 as 15–29 is a fact; calling the two sets the calibration's
  "origin" and "returned" stages is a hypothesis consistent with the log.
- The quadratic is verified against detections only near the laser lines. The plane fit samples a
  grid and agrees with the reference, but before the model replaces the marker-verified online
  planes on a live scanner it should be compared on a recorded Cross Lines pass (marker depth
  check, as in `examples/laser_vs_markers.rs`).
- The file's own version word is `0x000a0309`; the log calls the structure version 8/9. A future
  firmware may change the block count or add sections; the parser tolerates 15 or 30 blocks per
  section and requires the single-line record to be exactly 40 doubles.
