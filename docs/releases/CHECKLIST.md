# Cutting a public release (first used for 0.4.0)

A release is a push of `dev` to `main` and a tag `v<version>`; `.github/workflows/windows.yml`
then builds the zip and installer and publishes the GitHub release with the notes from
`docs/releases/v<version>.md`. `main` only takes `dev` after the checks below and the owner's OK.

## Before the merge into `main`
1. Every change meant for the release is merged into `dev` (for 0.4.0: `agent/integ-1216`, the
   POP 4 identity guard, the marker line-piece rule, hidden marker candidates, the capture-test
   fixes, `agent/release-prep`, licence notices, docs refresh).
2. `Cargo.toml` `[workspace.package] version` is the release version, `Cargo.lock` updated.
3. Windows tests on the owner's PC:
   `cargo test --release --workspace --lib --bins --tests --no-fail-fast` (the discovery test is
   ignored by default). Replays of the owner's recordings (`recorded_tracking_respects_registration_gates`)
   match the last accepted numbers.
4. A manual run of the Windows workflow on `dev` (`gh workflow run windows.yml --ref dev`) passes;
   download its installer and install it over the previous version on a clean-ish PC.
5. Packages carry `LICENSE-MIT`, `LICENSE-APACHE`, `ATTRIBUTION.md`, the generated third-party
   notices and `licenses/` (fonts); `cargo deny check licenses` passes.
6. Privacy: no device serials (`[0-9A-Z]{8,}S00E1B` other than placeholders), user names, e-mails
   other than noreply, Wi-Fi data, recordings or calibration copies in the tree.
7. User-facing docs say what this version does: `README.md`, `packaging/windows/README.txt`,
   `docs/HANDOFF.md` §1, `docs/architecture/scan-modes.md`, `docs/STATUS.md`, `docs/open-issues.md`.
8. `docs/releases/v<version>.md` is final: no "DRAFT", no `[check]`, no "Pending merge" (the tag
   build refuses otherwise).

## Release
9. Owner's OK. Merge `dev` into `main` (author `Pixelplanet <Pixelplanet@users.noreply.github.com>`),
   push, wait for the `main` build.
10. Tag `v<version>` on that commit and push the tag. A tag with a `-` (e.g. `v0.4.0-rc1`) is
    published as a pre-release.

## After
11. Download the published installer, check its SHA-256 against the workflow log, install it once.
12. Old workflow artifacts that must not stay public (for 0.4.0: the seven `scancraft-windows-*`
    artifacts of 2026-12-01..03 built with the GPL-derived decoder, open-issues 4.13) are deleted
    with the owner's OK: `gh api -X DELETE repos/Pixelplanet/scancraft/actions/artifacts/<id>`.
13. Close the matching open-issues items and add a session-log line in AGENTS.md.
