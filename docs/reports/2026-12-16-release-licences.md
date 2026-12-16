# Release 0.4.0 licence packaging and checks

This change generates third-party licence notices during release staging, includes the licence files for embedded fonts, and checks licences before release builds. The notice roots are the `scancraft` app and the packages that provide `mode_check`, `live_scan`, `stream_probe`, `merge_ply`, and the optional `solid_ply` tool. Other workspace crates, including `scancraft-splat`, are not graph roots. `cargo-deny --exclude-dev` prevents tests and unrelated dev dependencies from affecting executable-package checks. The allow-list rejects copyleft or unknown licences; `self_cell` is explicitly selected under Apache-2.0.

Windows release output is MSVC-only because the release does not package MinGW runtime notices. The optional AI models and runtime remain opt-in downloads and are described in `apps/scancraft/ATTRIBUTION.md`.

## Verification

- `cargo deny check licenses` is run separately for each shipped executable package; initial checks passed with cargo-deny 0.18.4.
- `cargo about` 0.6.6 generates a combined HTML notice file from per-package dependency graphs. Direct requests to `clearlydefined.io` were blocked in this sandbox; cargo-about reports that warning and uses packaged local licence metadata. Generation is strict (`--fail`).
- Linux and Windows cross-release builds are running in external `/tmp` output and target directories. Package contents and representative crate coverage will be recorded here when they finish.

Linux package check: `build_linux_tarball.sh` completed successfully. The tarball contains `ATTRIBUTION.md`, `LICENSE-MIT`, `LICENSE-APACHE`, `THIRD-PARTY-LICENSES.html`, `licenses/` with IBM Plex Sans/Mono, OFL, UFL, Hack, and emoji-icon-font licence texts, plus the app and desktop integration files. Its generated notices contain `zstd-sys`, `ring`, `webpki-roots`, `tiny-skia`, and `foldhash`. `clipboard-win` is Windows-only and is expected in the Windows target notice file, not the Linux tarball.

The Windows MSVC cross-build is in progress. Push currently fails because GitHub refuses workflow-file updates with the available token (`workflow` scope is missing); no PR was opened.

AI model archive audit: downloaded the published `scancraft-ai-sam21-tiny-512-mem2-fp16.tar.gz` to `/tmp`, verified SHA-256 `a44af851d4386ad1e66db64c10209583f09e571358eeae4e849f350d0a91aec3` against the pinned manifest, and confirmed the archive contains both `LICENSE` and `NOTICE`. The temporary archive was removed.

Windows MSVC app and all five shipped tool executables compiled successfully with the pinned SDK 10.0.26100 / CRT 14.44.17.14. The generated `THIRD-PARTY-LICENSES.html` in the Windows zip contains every requested representative crate: `zstd-sys`, `ring`, `webpki-roots`, `tiny-skia`, `foldhash`, and `clipboard-win`. All six IBM Plex / epaint font licence files are also present. The first PE check compared the binary's embedded Git commit with a commit amended after compilation, so I am rebuilding from the final commit before the final package verification. The zip is staged; Inno Setup packaging remains to be rerun after that rebuild.
