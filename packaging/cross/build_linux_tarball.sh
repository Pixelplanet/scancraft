#!/usr/bin/env bash
# Native Linux x86-64 build of the app as scancraft-<version>-linux-x64.tar.gz, with the desktop
# entry, MIME types and the icon theme from packaging/icons/linux. No Wine, no Docker.
#
#   packaging/cross/build_linux_tarball.sh            # output in ~/dist-windows (OUT)
#
# Install by hand: tar xzf <archive>; cp -r scancraft-<v>/share/* ~/.local/share/;
# cp scancraft-<v>/bin/scancraft ~/.local/bin/. Needs the usual egui/wgpu runtime libraries
# (Vulkan or GL driver) on the target system; the build needs only a C toolchain.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
OUT="${OUT:-$HOME/dist-windows}"
TARGET_DIR="${TARGET_DIR:-$HOME/target}"
mkdir -p "$OUT"
. "$HOME/.cargo/env" 2>/dev/null || true
export CARGO_TARGET_DIR="$TARGET_DIR"
cd "$repo"
. "$here/licences.sh"
scancraft_require_about
scancraft_check_licenses
t0=$(date +%s)
cargo build --release -p scancraft -j"$(nproc)"
t1=$(date +%s)
version="$(sed -n 's/^version *= *"\([^"]*\)".*/\1/p' Cargo.toml | head -1)"
name="scancraft-$version-linux-x64"
stage="$OUT/$name"
rm -rf "$stage"
mkdir -p "$stage/bin" "$stage/share/applications" "$stage/share/mime/packages" "$stage/share/icons"
install -m 0755 "$TARGET_DIR/release/scancraft" "$stage/bin/scancraft"
install -m 0644 packaging/icons/linux/scancraft.desktop "$stage/share/applications/"
install -m 0644 packaging/icons/linux/scancraft-mime.xml "$stage/share/mime/packages/"
cp -r packaging/icons/linux/hicolor "$stage/share/icons/"
install -m 0644 LICENSE-MIT LICENSE-APACHE apps/scancraft/ATTRIBUTION.md "$stage/"
scancraft_generate_notices x86_64-unknown-linux-gnu "$stage"
printf '%s\n%s\n' "$version" "$(date +%Y-%m-%d)" > "$stage/VERSION.txt"
tar -C "$OUT" -czf "$OUT/$name.tar.gz" "$name"
(cd "$OUT" && sha256sum "$name.tar.gz")
t2=$(date +%s)
printf 'linux cargo build %d s, tarball %d s\n' "$((t1 - t0))" "$((t2 - t1))" | tee -a "$OUT/timings.txt"
ls -la "$OUT/$name.tar.gz"
