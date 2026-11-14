#!/usr/bin/env bash
# Run Kani proofs. Usage: scripts/kani.sh -p pure-hw [--harness name]
# Uses a separate target dir because Kani's nightly must not share artifacts
# with the stable toolchain.
set -euo pipefail
cd "$(dirname "$0")/.."
nix-shell -A kaniShell --run "cargo kani --target-dir target/kani $*"
