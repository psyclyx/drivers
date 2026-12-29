#!/usr/bin/env bash
# Assert that the halos-hw abstractions compile to single memory instructions
# on x86_64. Fails if any probe contains more than a handful of instructions
# or any call.
set -euo pipefail
cd "$(dirname "$0")/.."
check() {
  local fn=$1 max=$2
  local asm
  asm=$(nix-shell -A shell --run "cargo asm -q -p hal-baremetal --lib --simplify --release 'probes::$fn' 2>/dev/null" \
        | grep -vE '^\s*(\.|$|probes|[a-zA-Z_.$0-9]+:)' | grep -vE '^\s*[;#]' )
  local n; n=$(printf '%s\n' "$asm" | grep -c . || true)
  echo "== $fn ($n instructions)"; printf '%s\n' "$asm"
  if printf '%s\n' "$asm" | grep -qE '\bcall\b'; then echo "FAIL: $fn contains a call"; exit 1; fi
  if (( n > max )); then echo "FAIL: $fn has $n instructions (max $max)"; exit 1; fi
}
check doorbell_write 4
check cqe_status_read 4
check descriptor_write 4
check port_write 5
echo "asm-check OK"
