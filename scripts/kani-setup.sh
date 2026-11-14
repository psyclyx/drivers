#!/usr/bin/env bash
# One-time install of Kani into ~/.cargo/bin and ~/.kani.
# The installer crate is built with the project's pinned stable toolchain
# (so no rustup-managed stable is needed); `cargo kani setup` then uses
# rustup only to fetch Kani's pinned nightly.
set -euo pipefail
cd "$(dirname "$0")/.."
KANI_VERSION=0.68.0
if ! "$HOME/.cargo/bin/cargo-kani" --version 2>/dev/null | grep -q "$KANI_VERSION"; then
  nix-shell -A shell --run "cargo install --locked kani-verifier@$KANI_VERSION"
fi
nix-shell -A kaniShell --run 'cargo kani setup && cargo kani --version'
