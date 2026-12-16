# Release 0.4.0 licence packaging and checks

Release staging now generates `THIRD-PARTY-LICENSES.html` per shipped executable package and places embedded font notices in `licenses/`. The graph roots are the app plus the packages for `mode_check`, `live_scan`, `stream_probe`, `merge_ply`, and `solid_ply`. `scancraft-splat` is not a root and does not affect the checks. `cargo-deny --exclude-dev` skips dev-only dependencies. `self_cell` is explicitly used under Apache-2.0; GPL, LGPL, AGPL, and unlisted licences are denied. Public Windows releases require MSVC because GNU runtime notices are not staged.

## Verification

- `cargo deny` 0.18.4 returned `licenses ok` for the app and each shipped tool package. It reports an unmatched `self_cell` exception for three tool package roots where `self_cell` is absent; the app root uses the exception and passes. `cargo-about` is pinned to 0.6.6 and runs with `--fail`.
- `build_linux_tarball.sh` completed. The archive includes the app, `ATTRIBUTION.md`, `LICENSE-MIT`, `LICENSE-APACHE`, generated notices, desktop files, and `licenses/` with IBM Plex Sans/Mono, OFL, UFL, Hack, and emoji-icon-font texts. Linux notices cover `zstd-sys`, `ring`, `webpki-roots`, `tiny-skia`, and `foldhash`.
- `build_windows.sh` completed for `x86_64-pc-windows-msvc` with SDK 10.0.26100 and CRT 14.44.17.14. Both the zip and Inno Setup installer were produced. PE checks passed, including the static CRT, GUI subsystem, icons, and embedded commit hash. The Windows notices cover `zstd-sys`, `ring`, `webpki-roots`, `tiny-skia`, `foldhash`, and `clipboard-win`; all six font licence files are present in the zip and installer staging tree.
- Checked the published `scancraft-ai-sam21-tiny-512-mem2-fp16.tar.gz` archive from `/tmp`: its SHA-256 matches the pinned manifest and it contains `LICENSE` and `NOTICE`. The archive was removed after inspection.
- Cargo-about requests to `clearlydefined.io` failed in this sandbox and produced warnings; strict generation still succeeded using local crate licence metadata.

The binaries and output packages are under `/tmp/scancraft-target-*` and `/tmp/scancraft-release-*`, not in the repository. No program behavior changed.

## Push status

The release implementation and review fixes are committed on `agent/j-20261216-153633-56cd`. The CI workflow update could not be pushed; no PR was opened.

## Review

- Fixed the Windows release script to read the epaint font licence files from the locked package source reported by `cargo metadata`, use Windows-target dependency notices, and decode generated HTML as UTF-8.
- Fixed `scancraft_check_licenses` so its manifest paths resolve from the repository regardless of the caller's working directory.
- The workflow CI update is not in this pushed tree. GitHub rejected the earlier commit containing `.github/workflows/windows.yml` because the available token lacks `workflow` scope.
- Verification: Windows PowerShell is unavailable in this sandbox, so the Windows script edits were reviewed statically. `scancraft_check_licenses` passed from `/tmp` for all four release roots. `cargo about generate` completed for the app's `x86_64-pc-windows-msvc` target with `--fail`; ClearlyDefined requests were unavailable, so local licence metadata was used.
