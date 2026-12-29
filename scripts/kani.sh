#!/usr/bin/env bash
# Run Kani proofs. Usage: scripts/kani.sh -p <crate> [--harness name] [kani args]
# <crate> is a package, lib or dependency-key name (`nvme`, `halos-nvme`);
# `--package <package>` takes the exact package name and skips the lookup
# (scripts/check.sh uses it). Each crate gets its own target dir so crates
# can be verified in parallel (Kani's GOTO artifacts are not safe to share),
# and harnesses within a crate run in parallel (-j).
# Stubbing lets a proof replace a std function by its definition.
set -euo pipefail
cd "$(dirname "$0")/.."
crate=""
pkg=""
args=()
while (($#)); do
  case "$1" in
    -p) crate="$2"; shift 2 ;;
    --package) pkg="$2"; shift 2 ;;
    *) args+=("$1"); shift ;;
  esac
done
[[ -n "$crate" || -n "$pkg" ]] || { echo "usage: scripts/kani.sh -p <crate> [kani args]" >&2; exit 2; }
[[ -n "$pkg" ]] || pkg=$(scripts/crates.sh resolve "$crate")
jobs=${KANI_JOBS:-$(( $(nproc) / 4 > 1 ? $(nproc) / 4 : 1 ))}
nix-shell -A kaniShell --run "cargo kani -p $pkg --target-dir target/kani/$pkg -j $jobs -Z stubbing --output-format=terse ${args[*]:-}"
