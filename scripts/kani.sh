#!/usr/bin/env bash
# Run Kani proofs. Usage: scripts/kani.sh -p <crate> [--harness name] [kani args]
# Each crate gets its own target dir so crates can be verified in parallel
# (Kani's GOTO artifacts are not safe to share), and harnesses within a
# crate run in parallel (-j).
set -euo pipefail
cd "$(dirname "$0")/.."
crate=""
args=()
while (($#)); do
  case "$1" in
    -p) crate="$2"; shift 2 ;;
    *) args+=("$1"); shift ;;
  esac
done
[[ -n "$crate" ]] || { echo "usage: scripts/kani.sh -p <crate> [kani args]" >&2; exit 2; }
jobs=${KANI_JOBS:-$(( $(nproc) / 4 > 1 ? $(nproc) / 4 : 1 ))}
nix-shell -A kaniShell --run "cargo kani -p $crate --target-dir target/kani/$crate -j $jobs --output-format=terse ${args[*]:-}"
