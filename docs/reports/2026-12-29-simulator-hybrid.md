# The simulator sends real-looking Hybrid HD pictures (2026-12-29)

Branch `agent/j-20261229-091822-14a4`. Code: `crates/scancraft-driver/src/mock_hybrid.rs`, small
hooks in `crates/scancraft-driver/src/mock.rs`.

## Checklist

- [ ] 1. Virtual projector fixed to the simulated scanner, between the two cameras; both cameras see the same dot and stripe on the same point
- [ ] 2. Dots: fixed random pattern without repeats, 2-4 camera pixels wide; stripes: sine, ~14 camera px period at 300 mm, four quarter-period steps in the order and sign `PhaseMap::from_images` expects
- [ ] 3. Brightness like the real pictures: black level ~17 grey, stripe swing ~6 grey ordinary / up to 20 bright / less on dark and slanted, light noise fixed per frame number; no pattern where the projector does not reach
- [ ] 4. `scan_frame` in Hybrid HD fills `ir` and `fringes`; `MockMotion` option for the stripes showing the scene N ms before the dots (off by default); marker stickers stay visible
- [ ] 5. Recordings keep the stripes (`encode_main_record`, `decode_recording`); older recordings still open
- [ ] 6. Tests in `scancraft-driver` and `scancraft-pipeline/tests`, each failing with the old pictures
- [ ] a. Depth from the pictures vs the simulator's own depth (turntable, handheld, desk scenes): >= 85 % filled, half within 0.15 mm, 95 % within 0.6 mm, on surface both cameras and the projector see, > 3 px from an edge
- [ ] b. Full turntable turn in Hybrid HD with Color and with Feature: no lost picture, turn within 1 % of the truth
- [ ] c. All other modes send the same pictures as before, bit for bit (test over several frames of each mode, sums pinned from the code before the change)
- [ ] d. Drawing one Hybrid HD picture takes at most 1.6x as long as before (each camera ray traced once, reused for all pictures)
- [ ] Final checks: `cargo test --release -p scancraft-driver`, `-p scancraft-hybrid`, `-p scancraft-pipeline`, `-p scancraft` (all `-- --skip discovery`), `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`
- [ ] App/pipeline tests that now see different pictures: investigated, report says why
- [ ] Session line in AGENTS.md

## 1. The problem

(To be written.)

## 2. What was built

(To be written.)

## 3. Measurements

(To be written: a, b, c, d.)

## 4. Tests and what they pin

(To be written.)

## 5. Tests that see different pictures now

(To be written.)

## 6. Open

(To be written.)
