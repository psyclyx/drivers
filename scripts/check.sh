#!/usr/bin/env bash
# The gate.
#
#   scripts/check.sh              full: fmt, clippy, tests, docs, all targets, Kani (parallel)
#   scripts/check.sh --fast       fmt, clippy, tests, targets; no docs, no Kani
#   scripts/check.sh -p <crate>   scope clippy/tests/targets/Kani to <crate> (+ its -model)
#
# Iterate with `--fast -p <crate>`; run the full gate once before declaring done.
# QEMU scenarios are a separate step: scripts/qemu-run.sh.
set -euo pipefail
cd "$(dirname "$0")/.."

fast=0; crate=""
while (($#)); do
  case "$1" in
    --fast) fast=1; shift ;;
    -p) crate="$2"; shift 2 ;;
    *) echo "unknown arg $1" >&2; exit 2 ;;
  esac
done

# Workspace members (explicit list in the root Cargo.toml), driver crates only.
pure_crates() { grep -oE '"crates/pure-[^"]+"' Cargo.toml | tr -d '"' | sed 's#crates/##' | grep -v -- '-model$' | grep -v '^pure-sim$'; }| grep '^pure-' | grep -v -- '-model$' | grep -v '^pure-sim$'; }
if [[ -n "$crate" ]]; then
  pkgs="-p $crate"; [[ -d crates/$crate-model ]] && pkgs="$pkgs -p $crate-model"
  nostd_crates="$crate"
else
  pkgs="--workspace"
  nostd_crates=$(pure_crates)
fi
nostd_pkgs=$(for c in $nostd_crates; do printf -- '-p %s ' "$c"; done)

t0=$(date +%s)
step() { local name=$1; shift; local s=$(date +%s); echo "==> $name"; "$@"; echo "    ($(( $(date +%s) - s ))s)"; }
inshell() { nix-shell -A shell --run "$*"; }

step fmt     inshell 'cargo fmt --all -- --check'
step clippy  inshell "cargo clippy $pkgs --all-targets -- -D warnings"
# nextest runs test binaries in parallel; doctests still go through cargo test.
step tests   inshell "cargo nextest run $pkgs --no-fail-fast && cargo test $pkgs --doc"
step wasm32  inshell "cargo build $nostd_pkgs --target wasm32-unknown-unknown"
step nostd   inshell "cargo build $nostd_pkgs -p hal-baremetal --target x86_64-unknown-none"
if [[ -z "$crate" ]]; then
  step aarch64 inshell 'cargo build -p hal-baremetal --target aarch64-unknown-none'
fi

if (( ! fast )); then
  step docs inshell "cargo doc $pkgs --no-deps"
  if [[ -x "$HOME/.cargo/bin/cargo-kani" ]]; then
    echo "==> kani ($(echo $nostd_crates | wc -w) crates in parallel)"
    s=$(date +%s); fail=0; pids=(); names=()
    kani_crates="$nostd_crates"
    mkdir -p target/kani/logs
    for c in $kani_crates; do
      ( scripts/kani.sh -p "$c" > "target/kani/logs/$c.log" 2>&1 ) & pids+=($!); names+=("$c")
    done
    for i in "${!pids[@]}"; do
      if wait "${pids[$i]}"; then
        printf '    %-14s %s\n' "${names[$i]}" "$(grep -E '^Complete -' "target/kani/logs/${names[$i]}.log" | tail -1)"
      else
        fail=1; printf '    %-14s FAILED (see target/kani/logs/%s.log)\n' "${names[$i]}" "${names[$i]}"
        grep -E 'Verification failed|FAILED|error' "target/kani/logs/${names[$i]}.log" | head -5
      fi
    done
    echo "    ($(( $(date +%s) - s ))s)"
    (( fail )) && { echo "KANI FAILED"; exit 1; }
  else
    echo "(kani not installed; run scripts/kani-setup.sh)"
  fi
fi
echo "ALL GREEN ($(( $(date +%s) - t0 ))s)"
