# The picture search keeps its own views

A review of the picture search (`2027-01-06-picture-return.md`) found that it borrows the texture
pictures and takes the place saved with each one. This report covers the repair. Simulator data only.

## Good enough, set before measurement

Simulator truth. A stored frame is wrong above 3° or 15 mm.

1. Discard from frame N, then continue at a known side: right place. Continue at the discarded side:
   refused, nothing stored. Both also after save and reopen, and with a discard during a pause.
   Zero wrong stored frames.
2. Restore the discarded frames: their side is found again.
3. Texture pictures of a good Color pass equal version 5 in number and identity. Poses and keyframes
   stay what they are on the base (`465606e1`).
4. A version 5 session continued at a known side: a part with shape is placed right, a round part is
   refused. Never wrong.
5. All tests of `picture_return`, the ignored ones too, pass with their limits.

Limits that stay: 60 MB for 400 views, 25 ms per lost picture on one core, 1 ms median on a tracked
picture. Saved file at most 8 MB for 250 views, read back in at most 0.5 s off the window's thread.
Capture versions 0 to 5 replay as before.

## Baseline on `465606e1`

Release, simulator scene of `tests/common/picture_sessions.rs`. Hashes are over keyframe ids and pose
bits, and over picture frame numbers, times and JPEG bytes.

| Scene, frames | keyframes, hash | v5 pictures, hash | v6 pictures |
|---|---|---|---:|
| turntable with still cube, 260 | 260, `493e714c13d950e9` | 49, `df4b846c7df5488b` | 259 |
| turntable, 260 | 260, `5d61232589ba6f47` | 49, `ce34a3d0daa81b26` | 260 |
| handheld, 80 | 40, `560b5886265461fb` | 12, `2b6e98d3959797be` | 27 |

Keyframes and poses were equal for v5 and v6 in all three.

## Checklist

- [x] (a) Texture pictures back to the version 5 rule; own views in memory
- [x] (b) Frame identity; discard, restore, take-back, live and continued
- [x] (c) Saving and reading
- [ ] (d) Passes without a views file
- [ ] (e) Report, limit of repeating prints, open issues
