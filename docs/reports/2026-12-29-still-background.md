# Color and Feature on the turntable must not follow the still background (2026-12-29)

Branch `agent/j-20261229-223954-8b0f` (base `agent/next-1231`). Open-issues 4.29: in five real
recordings the part on the turntable stood outside the depth range; the depth showed only what
stands still, the pass said "tracking" and its poses stood still while the part turned in the
colour pictures. Everything fused in such a pass is worthless and the user sees it only at the
end.

## Checklist

- [ ] 1. The case rebuilt in the simulator (part nearer and farther than the depth range, desk and wall inside it; Color and Feature, Hybrid HD and Full-field HD, 0.5 / 1 / 4 degrees a frame, five noise seeds); how many frames are "tracked" at a wrong pose today written down
- [ ] 2. Noticed while scanning: pictures that change steadily while the shape says "nothing moves" are not tracking; the frames end as lost, nothing more is fused, one plain sentence tells the user what to do (move the scanner nearer or farther, with the distance if known); what was fused wrongly before it was noticed does not stay in the pass without a word
- [ ] 3. Quiet in every honest case (turntable still at the start, stops, changes speed; plain part without texture; hand or person moving in the background; screen or lamp flickering; scanner moved by hand around a still part; markers on the turntable); false alarms measured over the tracking benchmark and all turntable tests: zero, and no tracked frame lost that was right before
- [ ] 4. Costs at most 1 ms per frame on average; measured
- [ ] 5. Old recordings replay as they were made (capture settings, `COLOUR_GEOMETRY_VERSION_FOR_NEW_PASSES`)
- [ ] 6. Final checks: all tests of the touched crates, all app tests, `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`; every fix has a test that fails without it; committed and pushed

## 1. The case today

(to be measured)

## 2. The detector

(to be written)

## 3. The pipeline

(to be written)

## 4. The app

(to be written)

## 5. False alarms and cost

(to be measured)

## 6. Limits

(to be written)
