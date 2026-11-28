#!/usr/bin/env bash
# Prepares an agent-pool worker (Debian 13, x86_64) to build and test ScanCraft.
# Idempotent and non-interactive. Installs a C toolchain and Rust (stable), then
# pre-fetches the crates. It does not build anything.
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

SUDO=""
if [ "$(id -u)" -ne 0 ]; then SUDO="sudo"; fi

# 1. System packages. The workspace (including the egui/wgpu app) links with
#    just a C compiler; no X11/Wayland/GTK dev packages were needed on Linux.
need_apt=0
for tool in cc make pkg-config git curl; do
  command -v "$tool" >/dev/null 2>&1 || need_apt=1
done
if [ "$need_apt" -eq 1 ]; then
  export DEBIAN_FRONTEND=noninteractive
  $SUDO apt-get update -qq || true
  # A mirror hiccup can fail an unrelated optional upgrade (locales); the
  # tools are what matters, so verify them below instead of trusting the exit code.
  $SUDO apt-get install -y --no-install-recommends \
    build-essential pkg-config git curl ca-certificates || true
  for tool in cc make pkg-config git curl; do
    command -v "$tool" >/dev/null 2>&1 || { echo "setup: $tool missing after apt" >&2; exit 1; }
  done
fi

# 2. Rust (stable, minimal profile).
if [ -f "$HOME/.cargo/env" ]; then . "$HOME/.cargo/env"; fi
if ! command -v cargo >/dev/null 2>&1; then
  curl -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal --default-toolchain stable
  . "$HOME/.cargo/env"
fi
# Make cargo available to later shells (idempotent).
if [ -w /etc/sandbox-persistent.sh ] || [ ! -e /etc/sandbox-persistent.sh -a -w /etc ]; then
  grep -qs 'cargo/env' /etc/sandbox-persistent.sh 2>/dev/null || \
    echo '[ -f "$HOME/.cargo/env" ] && . "$HOME/.cargo/env"' >> /etc/sandbox-persistent.sh
fi

# 3. Pre-fetch crates.
cargo fetch --locked

rustc --version
cargo --version
