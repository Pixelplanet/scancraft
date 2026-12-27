# One picture may wait for the live AI mask (2026-12-27)

Status: in progress. This file holds the checklist first; the write-up follows when the work is done.

Brief: the live AI mask drops a picture that arrives while the AI is busy (`apps/scancraft/src/live_ai.rs`,
`sync_channel(0)` + `try_send`). Let ONE picture wait instead, but only while the AI keeps up with the
scanner. Basis: `docs/reports/2026-12-27-ai-speed.md` sections 3 and 6 (a picture every 47 ms, the AI
needs 48 and 33 ms in turns, 42 on average, about 20 % of the pictures get no mask of their own).

## Checklist

- [ ] 1. One picture may wait for the AI; the AI takes it as soon as it is free, without the next call from the scan worker; never more than one.
- [ ] 2. Only while the AI keeps up: smoothed measured time per picture against the smoothed measured distance between pictures, first pictures after loading left out; not keeping up = exactly today's behaviour; two different limits against flapping; limits written down below.
- [ ] 3. A second picture while one waits: keep the older or take the newer, decided by reasoning and by the test of point 6, written down below.
- [ ] 4. Nothing else gets worse: click/box/reset never lost, never on the wrong picture, never twice; a new lock (epoch) makes a waiting picture of the old one worthless; Stop, Pause, a finished pass, AI Object off, a lost AI thread and a panic in the model leave no waiting picture behind and never hang; answers stay in picture order; lockstep (tests, replay) unchanged; the reply channel no longer drops a second reply.
- [ ] 5. The record counts the pictures that waited (new optional field beside `frames_skipped_busy` in capture.json, old files load unchanged); a replay of a recorded pass still gives the recorded result.
- [ ] 6. Tests without a graphics card, stand-in model whose times the test controls, no real-time dependence (channels / test clock, no sleeps): 48/33 ms in turns at one picture every 47 ms (before: some lost, after: none); a 120 ms AI behaves exactly as today and its masks are not older; a speed that changes fast -> slow -> fast; every point of 4; each new test shown to fail without the change.
- [ ] 7. This report finished (what changed, limits and why, before/after table from the simulated times, what was not tried), section 6 of the speed report updated (one line), a session line added to AGENTS.md.
- [ ] Final checks: `cargo test --release -p scancraft -- --skip discovery` all green, and `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests` exit 0.

## Write-up

(to be filled in)
