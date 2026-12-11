#!/usr/bin/env bash
# The gate.
#
#   scripts/check.sh              full: fmt, clippy, tests, docs, all targets, Kani
#                                 (Kani skips crates unchanged since their last pass;
#                                 KANI_FORCE=1 re-proves all; KANI_PAR/KANI_JOBS size the pool)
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
pure_crates() { grep -oE '"crates/pure-[^"]+"' Cargo.toml | tr -d '"' | sed 's#crates/##' | grep -v -- '-model$' | grep -v '^pure-sim$' | sort -u; }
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
  # Docs build alongside Kani (separate target dirs); warnings fail the gate.
  s_doc=$(date +%s)
  ( inshell "RUSTDOCFLAGS='-D warnings' cargo doc $pkgs --no-deps" > target/doc.log 2>&1 ) & doc_pid=$!
  fail=0
  if [[ -x "$HOME/.cargo/bin/cargo-kani" ]]; then
    # Kani: skip crates whose sources (and their path deps') match the last
    # passing run (KANI_FORCE=1 re-proves everything); run the rest through
    # a pool sized so crates x solvers per crate ~= cores.
    mkdir -p target/kani/logs target/kani/stamps
    s=$(date +%s)
    inshell "scripts/kani-fingerprint.sh $(echo $nostd_crates)" > target/kani/fingerprints
    todo=(); cached=0
    while read -r c fp; do
      if [[ -z "${KANI_FORCE:-}" && "$fp" != none && -f "target/kani/stamps/$c" && "$(cat "target/kani/stamps/$c")" == "$fp" ]]; then
        cached=$((cached + 1))
      else
        todo+=("$c")
      fi
    done < target/kani/fingerprints
    export KANI_JOBS=${KANI_JOBS:-4}
    par=${KANI_PAR:-$(( $(nproc) / KANI_JOBS > 1 ? $(nproc) / KANI_JOBS : 1 ))}
    echo "==> kani (${#todo[@]} to prove, $cached unchanged since last pass; $par crates x $KANI_JOBS solvers)"
    for c in "${todo[@]}"; do
      while (( $(jobs -rp | wc -l) >= par + 1 )); do wait -n || true; done
      (
        if scripts/kani.sh -p "$c" > "target/kani/logs/$c.log" 2>&1; then
          grep "^$c " target/kani/fingerprints | cut -d' ' -f2 > "target/kani/stamps/$c"
          printf '    %-20s %s\n' "$c" "$(grep -E '^Complete -' "target/kani/logs/$c.log" | tail -1)"
        else
          rm -f "target/kani/stamps/$c"
          printf '    %-20s FAILED (see target/kani/logs/%s.log)\n' "$c" "$c"
          grep -E 'Verification failed|FAILED|error' "target/kani/logs/$c.log" | head -5
          exit 1
        fi
      ) &
    done
    # Wait for every Kani job (the doc job is waited on separately below).
    for p in $(jobs -rp); do
      [[ "$p" == "$doc_pid" ]] && continue
      wait "$p" || fail=1
    done
    echo "    ($(( $(date +%s) - s ))s)"
  else
    echo "(kani not installed; run scripts/kani-setup.sh)"
  fi
  echo "==> docs"
  if wait "$doc_pid"; then echo "    ($(( $(date +%s) - s_doc ))s, alongside kani)"; else
    fail=1; grep -E '^(warning|error)' -A6 target/doc.log | head -40; echo "DOCS FAILED"
  fi
  (( fail )) && { echo "GATE FAILED"; exit 1; }
fi
echo "ALL GREEN ($(( $(date +%s) - t0 ))s)"
