#!/usr/bin/env bash
# Print "<crate> <fingerprint>" once per distinct package name given. The
# fingerprint covers what a Kani run of the crate depends on: src/ and
# Cargo.toml of the crate and of every normal (non-dev) path dependency,
# the Kani scripts and the cargo-kani binary. check.sh skips a crate whose
# fingerprint matches its last passing run. Run inside the nix shell (needs cargo).
# Paths count from the repository root, so a proof holds in any worktree.
set -euo pipefail
cd "$(dirname "$0")/.."
kani_bin=$(sha256sum "$HOME/.cargo/bin/cargo-kani" 2>/dev/null | cut -c1-16 || echo none)
scripts=$(cat scripts/kani.sh scripts/kani-fingerprint.sh | sha256sum | cut -c1-16)
for c in $(printf "%s\n" "$@" | sort -u); do
  dirs=$(cargo tree -p "$c" -e normal --prefix none -f '{p}' 2>/dev/null |
    grep -oE '\(/[^)]+\)' | tr -d '()' | sort -u)
  # No dependency list (cargo failed): never treat the crate as cached.
  [[ -n "$dirs" ]] || { echo "$c none"; continue; }
  h=$({
    for d in $dirs; do
      find "$d/src" "$d/Cargo.toml" -type f -print0 2>/dev/null | sort -z | xargs -0 -r sha256sum | sed "s,  $PWD/,  ,"
    done
    echo "$kani_bin $scripts"
  } | sha256sum | cut -c1-16)
  echo "$c $h"
done
