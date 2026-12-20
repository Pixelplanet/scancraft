#!/usr/bin/env bash
# Shared release-time checks and notices for the exact shipped Rust executable roots.
set -euo pipefail

scancraft_require_about() {
    command -v cargo-about >/dev/null 2>&1 || {
        echo 'cargo-about is required; install it with: cargo install cargo-about --locked --version 0.6.6' >&2
        return 1
    }
    if ! cargo about --version | grep -q '0\.6\.6'; then
        echo 'cargo-about 0.6.6 is required; install it with: cargo install cargo-about --locked --version 0.6.6' >&2
        return 1
    fi
}
scancraft_check_licenses() {
    command -v cargo-deny >/dev/null 2>&1 || {
        echo 'cargo-deny is required; install it with: cargo install cargo-deny --locked --version 0.18.4' >&2
        return 1
    }
    if ! cargo deny --version | grep -q '0\.18\.4'; then
        echo 'cargo-deny 0.18.4 is required; install it with: cargo install cargo-deny --locked --version 0.18.4' >&2
        return 1
    fi
    local manifest repo
    repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
    (
        cd "$repo"
        for manifest in apps/scancraft/Cargo.toml crates/scancraft-driver-revopoint/Cargo.toml \
            crates/scancraft-align/Cargo.toml crates/scancraft-mesh/Cargo.toml; do
            cargo deny --manifest-path "$manifest" check licenses --exclude-dev
        done
    )
}

scancraft_generate_notices() {
    local target="$1" stage="$2" tmp font_root license
    scancraft_require_about
    tmp="$(mktemp -d)"
    trap 'rm -rf "$tmp"; trap - RETURN' RETURN
    {
        echo '<!doctype html><html><head><meta charset="utf-8"><title>ScanCraft third-party licences</title>'
        echo '<style>body{font:16px sans-serif;max-width:1000px;margin:2em auto;padding:0 1em}pre{white-space:pre-wrap}section{border-top:1px solid #888;padding:1em 0}</style></head><body>'
        echo '<h1>Third-party licences</h1><p>Dependencies of the release executables, grouped by executable package.</p>'
    } > "$stage/THIRD-PARTY-LICENSES.html"
    local -a manifests=(apps/scancraft/Cargo.toml crates/scancraft-driver-revopoint/Cargo.toml crates/scancraft-align/Cargo.toml crates/scancraft-mesh/Cargo.toml)
    local manifest label
    for manifest in "${manifests[@]}"; do
        [ "$manifest" = crates/scancraft-mesh/Cargo.toml ] && [ ! -f crates/scancraft-mesh/examples/solid_ply.rs ] && continue
        label="${manifest#*/}"; label="${label%/Cargo.toml}"
        cargo about generate --manifest-path "$manifest" --target "$target" --locked --fail about.hbs -o "$tmp/licenses.html"
        printf '<h2>%s</h2>\n' "$label" >> "$stage/THIRD-PARTY-LICENSES.html"
        cat "$tmp/licenses.html" >> "$stage/THIRD-PARTY-LICENSES.html"
    done
    echo '</body></html>' >> "$stage/THIRD-PARTY-LICENSES.html"

    mkdir -p "$stage/licenses"
    cp crates/scancraft-ui/assets/fonts/OFL-IBMPlexSans.txt "$stage/licenses/"
    cp crates/scancraft-ui/assets/fonts/OFL-IBMPlexMono.txt "$stage/licenses/"
    font_root="$(find "${CARGO_HOME:-$HOME/.cargo}/registry/src" -path '*/epaint_default_fonts-0.36.2/fonts' -type d -print -quit 2>/dev/null)"
    [ -n "$font_root" ] || { echo 'epaint_default_fonts 0.36.2 source missing; run cargo fetch first' >&2; return 1; }
    for license in OFL.txt UFL.txt Hack-Regular.txt emoji-icon-font-mit-license.txt; do
        [ -f "$font_root/$license" ] || { echo "missing epaint font licence: $font_root/$license" >&2; return 1; }
        cp "$font_root/$license" "$stage/licenses/"
    done
}
