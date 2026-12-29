#!/usr/bin/env bash
# Check what halos-bochs drew is what QEMU shows: boot harness/boot-qemu with
# only the bochs scenario (feature bochs-hold keeps the test pattern up for
# a few seconds), take a QMP `screendump` of the bochs-display while it is
# held, checksum the PPM the way the guest checksums its frame, and compare
# with the BOCHS_FRAME_FNV1A line the guest printed.
#
#   scripts/qemu-screendump.sh            # build, run, compare; exit 0 on match
#   scripts/qemu-screendump.sh --keep     # also leave the PPM in $BOOT_QEMU_IMG_DIR
#
# Needs socat (in the nix shell). Not part of scripts/qemu-run.sh: it owns
# the QEMU monitor for the whole run.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -z "${IN_NIX_SHELL:-}" ]; then
  exec nix-shell "$ROOT/default.nix" -A shell --run "$(printf '%q ' "$0" "$@")"
fi

KEEP=0
[ "${1:-}" = --keep ] && KEEP=1
IMG_DIR="${BOOT_QEMU_IMG_DIR:-/tmp/boot-qemu}"
mkdir -p "$IMG_DIR"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
SOCK="$WORK/qmp.sock"
LOG="$WORK/serial.log"
PPM="$WORK/screen.ppm"

(cd "$ROOT" && cargo build -q -p halos-bochs-model --example ppm_checksum)

"$ROOT/scripts/qemu-run.sh" --features bochs,bochs-hold -- -qmp "unix:$SOCK,server=on,wait=off" >"$LOG" 2>&1 &
QEMU_PID=$!

for _ in $(seq 1 600); do
  grep -q '^BOCHS_HOLD' "$LOG" 2>/dev/null && break
  if ! kill -0 "$QEMU_PID" 2>/dev/null; then break; fi
  sleep 0.1
done
if ! grep -q '^BOCHS_HOLD' "$LOG"; then
  cat "$LOG" >&2
  echo "==> screendump: the guest never reached the hold point" >&2
  exit 1
fi

printf '%s\n' '{"execute":"qmp_capabilities"}' \
  "{\"execute\":\"screendump\",\"arguments\":{\"device\":\"bochs0\",\"filename\":\"$PPM\"}}" |
  socat -t 2 - "UNIX-CONNECT:$SOCK" >"$WORK/qmp.out"
wait "$QEMU_PID" || { cat "$LOG" >&2; echo "==> screendump: boot-qemu failed" >&2; exit 1; }

want="$(grep -o 'BOCHS_FRAME_FNV1A=[^ ]* [0-9x]*' "$LOG" | head -1 | sed 's/BOCHS_FRAME_FNV1A=//')"
[ -f "$PPM" ] || { cat "$WORK/qmp.out" >&2; echo "==> screendump: no PPM written" >&2; exit 1; }
got="$("$ROOT/target/debug/examples/ppm_checksum" "$PPM")"
[ "$KEEP" = 1 ] && cp "$PPM" "$IMG_DIR/bochs-screendump.ppm"
echo "==> guest frame:  $want"
echo "==> screendump:   $got"
if [ "$want" = "$got" ]; then
  echo "==> screendump: MATCH"
else
  echo "==> screendump: MISMATCH" >&2
  exit 1
fi
