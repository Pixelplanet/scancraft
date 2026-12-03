# Status documents refreshed (2026-12-04)

Docs only. Each status claim was checked against `git log` on `dev` (head `521fdf1`) and the named report.

## Changes and evidence

| File | Change | Evidence |
| --- | --- | --- |
| `docs/open-issues.md` | Top list renamed "State on 2026-12-04"; item 7 (live AI mask: gating merged, open: mask not recorded, no real SAM 2.1 / GPU / scanner run, gestures not clicked through, host-depth modes held); item 8 (USB phase 3 merged, review findings and field tests open); §4.7 mentioned as planned, not started; "Fixed since" paragraph extended | `c1b2b15`, `c6b7fc2`, `bb064ec`, `978422a`, `d3de214`, `21c0403`, `039589a`, `4fa5cfa`; [live-ai-mask](2026-12-03-live-ai-mask.md) "Not verified", "Next steps", review fixes 1-5; [usb-phase3-review](2026-12-03-usb-phase3-review.md); §4.7 text ("not started on purpose") |
| `docs/open-issues.md` §3.4 | Rewritten: three gaps marked done, remaining open points listed | live-ai-mask report as above |
| `docs/open-issues.md` §4.3 | Phase 3 done, scripted app run, review findings, open field tests | capture note §2.6, review |
| `docs/protocol/captures/2026-12-03-usb-phase3.md` §3 | "app not checked" replaced by what the scripted run showed; plug/unplug and moving scan open; review linked | same note §2.6 |
| `docs/architecture/usb-transport.md` | Phase 4 paragraph agrees with §2.6 | same |
| `AGENTS.md` | "Status / Next Steps" USB sentence corrected; one new session-log entry appended (no old entry touched) | same |
| `docs/HANDOFF.md` | Update block 2026-12-04 (merges, the two user decisions, §4.7, dev builds); §5 USB paragraph; §3 gap sentence on USB recovery (no tool invented) | review ("HANDOFF §3 has no USB recovery"); AGENTS 2026-12-03 evening entry for the decisions |
| `docs/README.md` | 2026-12-03 reports and USB review added; handover marked as a dated note; usb-transport and open-issues descriptions updated | file list of `docs/reports/` |
| `packaging/cross/README.md` | Section "Dev build as a pool script step" with the given command, `DRY_RUN=1` and licence notes | `dev_release.sh` lines 8, 117-118; `build_windows.sh` licence check |

## Not verified

- No code was run; USB and AI claims rest on the reports and capture note, not on a re-test.
- The pool command was copied from the brief and not executed.
- The "5 of 12 plate variants" figure comes from the AGENTS.md session log, not re-measured.
- HANDOFF §6 USB bullet already agreed with the evidence and was left as is.

## Review fixes

- **F1, dev build command:** `packaging/cross/README.md` now runs `packaging/cross/setup_wine.sh`
  before `dev_release.sh`, with the reason: the installer needs Wine and a fresh sandbox has none.
  Without it `build_windows.sh` prints "no Wine found" and builds no installer, and
  `dev_release.sh` exits 1 ("missing ...exe"), also with `DRY_RUN=1` (`dev_release.sh` lines
  90-92 run before the release step's `DRY_RUN` check, line 117). The handover note
  `docs/handover/2026-12-03-for-the-usb-session.md` §4 now points to that command instead of a
  shortened copy (second round: the copy lacked the apt step for clang, lld, llvm and Xvfb).
- **F3, USB restart:** HANDOFF §3 now says: over USB with Wi-Fi off there is no restart yet; if
  the media server hangs, Stop / Disconnect in the app, then power-cycle the scanner; if the
  scanner is also on Wi-Fi, `tools/scanner/scanner_reboot.sh <ip>` works as before. The other
  rules of §3 are unchanged. The AGENTS.md 2026-12-04 entry was changed to match. Second round:
  §3 says to wait about ten seconds after Disconnect before the power cycle (the app says
  "Disconnected" at once while the stop sequence still runs, `app.rs` `disconnect()`), and
  open-issues §4.3 keeps the missing USB restart open (only the docs finding is done).
- **F4, review counts:** the review lists 3 distinct medium findings (its item 4 repeats item 1)
  and 9 low ones. Every quote (HANDOFF §1, open-issues top list and §4.3, the phase 3 capture
  note §3, docs/README.md, this branch's AGENTS.md entry) and the review's own header now say
  3 medium, 9 low (12 distinct findings; second round: the review header now says one medium and
  one low were raised twice, 1 refuted). The two low findings this branch resolves (HANDOFF §3
  had no USB recovery; the docs disagreed on whether the app was tried over USB) are marked done
  in open-issues §4.3.
- **F5:** open-issues "Fixed since" says a scripted app run over USB works, not yet tried by hand
  in the window.
- **F6:** the HANDOFF update block says "merged since the note below, or confirmed after it".
- **F7:** the licence note says to set `SCANCRAFT_ACCEPT_MSVC_LICENSE=1` only if you accept
  Microsoft's terms yourself; the project owner has, for the agent pool's builds.
- **F8:** docs/README.md lists this report in its own "2026-12-04 reports" row.
- The 2026-12-04 date of this refresh was kept on purpose (the brief asked for it).
