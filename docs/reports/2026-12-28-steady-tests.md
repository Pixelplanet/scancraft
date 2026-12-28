# Steady tests: app tests that fail only when the computer is busy (2026-12-28)

Job j-20261227-214851-4cdb. Branch `agent/j-20261227-214851-4cdb` (base `agent/ai-easy`).
Machine: 4 cores, 7 GiB RAM, Linux. Build: `CARGO_INCREMENTAL=0`, `--release`, `-j 4`,
tests with `-- --skip discovery`. Busy = 4 busy loops (one per core) plus
`--test-threads 8` (twice the cores).

Checklist (a line is ticked only when done, tested, committed and pushed):

- [ ] 1. Six busy full-suite runs; every failing test listed with count and message.
- [ ] 2. Root cause named for each failure; decision test-fault or app-fault.
- [ ] 3. Causes fixed (condition waits, channels, own files; no longer fixed waits, no retries,
  no ignored tests, no weaker assertions).
- [ ] 4. Proof: six busy full runs again plus 30 busy runs of each changed test; zero failures,
  or what is left and why.
- [ ] 5. Timing: full-suite duration and the 20 longest tests (table).
- [ ] 6. Final checks: full app suite, tests of every other crate touched,
  `cargo check --target x86_64-pc-windows-gnu -p scancraft --tests`.
- [ ] 7. AGENTS.md session line; report committed and pushed.

## 1. The busy runs (fill in)

## 2. Causes (fill in)

## 3. Fixes (fill in)

## 4. Proof (fill in)

## 5. Timing (fill in)

## 6. Final checks (fill in)
