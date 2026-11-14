#!/usr/bin/env bash
# The full gate. Everything a change must pass before it is done.
set -euo pipefail
cd "$(dirname "$0")/.."
run() { echo "==> $*"; nix-shell -A shell --run "$*"; }
run 'cargo fmt --all -- --check'
run 'cargo clippy --workspace --all-targets -- -D warnings'
run 'cargo test --workspace'
run 'cargo doc --workspace --no-deps'
for crate in $(ls crates | grep '^pure-' | grep -v -- '-model$' | grep -v '^pure-sim$'); do
  run "cargo build -p $crate --target wasm32-unknown-unknown"
  run "cargo build -p $crate --target x86_64-unknown-none"
done
run 'cargo build -p hal-baremetal --target x86_64-unknown-none'
run 'cargo build -p hal-baremetal --target aarch64-unknown-none'
if command -v "$HOME/.cargo/bin/cargo-kani" >/dev/null 2>&1; then
  for crate in $(ls crates | grep '^pure-'| grep -v -- '-model$' | grep -v '^pure-sim$'); do
    echo "==> kani $crate"; scripts/kani.sh -p "$crate"
  done
else
  echo "(kani not installed; run scripts/kani-setup.sh)"
fi
echo "ALL GREEN"
