#!/usr/bin/env bash
# Build crates/boot-qemu and run it on QEMU's virt machine with an NVMe
# controller, an xHCI controller (with a USB mass-storage device) and an ICH9
# AHCI controller (with a SATA disk) attached.
#
#   scripts/qemu-run.sh                 # release build, run, exit code = result
#   scripts/qemu-run.sh --debug         # debug profile
#   scripts/qemu-run.sh --features ""      # milestone 1 only (no driver crates)
#   scripts/qemu-run.sh --features nvme,xhci,ahci,mmu
#   scripts/qemu-run.sh --no-build      # run the existing binary
#   scripts/qemu-run.sh -- -d guest_errors   # extra QEMU arguments
#   scripts/qemu-run.sh --runner <elf>  # used by `cargo run` inside the crate
#
# Environment: BOOT_QEMU_TIMEOUT (seconds, default 60), BOOT_QEMU_IMG_DIR
# (backing images, default /tmp/boot-qemu), BOOT_QEMU_FEATURES (default
# features), BOOT_QEMU_GDB=1 (add -s -S and wait for gdb on :1234).
#
# Exit status: 0 all scenarios passed, 1 a scenario failed or the guest
# panicked, 2 the guest took a CPU exception, 124 timeout, anything else is
# QEMU or the build failing.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CRATE="$ROOT/crates/boot-qemu"
IMG_DIR="${BOOT_QEMU_IMG_DIR:-/tmp/boot-qemu}"
TIMEOUT="${BOOT_QEMU_TIMEOUT:-60}"
# Both driver crates integrate; run their scenarios by default. Set
# BOOT_QEMU_FEATURES= (empty) or --features "" for milestone 1 only.
FEATURES="${BOOT_QEMU_FEATURES-nvme,xhci,ahci,e1000e,hda,virtio}"
PROFILE=release
BUILD=1
ELF=""
EXTRA=()

while [ $# -gt 0 ]; do
  case "$1" in
    --debug) PROFILE=debug; shift ;;
    --release) PROFILE=release; shift ;;
    --features) FEATURES="$2"; shift 2 ;;
    --no-build) BUILD=0; shift ;;
    --runner) BUILD=0; ELF="$2"; shift 2 ;;
    --) shift; EXTRA+=("$@"); break ;;
    -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 64 ;;
  esac
done

# Run a command inside the project's nix shell unless we are already in it.
in_shell() {
  if [ -n "${IN_NIX_SHELL:-}" ]; then
    "$@"
  else
    nix-shell "$ROOT/default.nix" -A shell --run "$(printf '%q ' "$@")"
  fi
}

if [ "$BUILD" = 1 ]; then
  args=(cargo build)
  [ "$PROFILE" = release ] && args+=(--release)
  [ -n "$FEATURES" ] && args+=(--features "$FEATURES")
  echo "==> (cd crates/boot-qemu && ${args[*]})" >&2
  (cd "$CRATE" && in_shell "${args[@]}")
fi
[ -n "$ELF" ] || ELF="$CRATE/target/aarch64-unknown-none/$PROFILE/boot-qemu"
[ -f "$ELF" ] || { echo "no binary at $ELF" >&2; exit 66; }

mkdir -p "$IMG_DIR"
[ -f "$IMG_DIR/nvme.img" ] || truncate -s 64M "$IMG_DIR/nvme.img"
[ -f "$IMG_DIR/usb.img" ] || truncate -s 16M "$IMG_DIR/usb.img"
[ -f "$IMG_DIR/sata.img" ] || truncate -s 64M "$IMG_DIR/sata.img"
[ -f "$IMG_DIR/vblk.img" ] || truncate -s 64M "$IMG_DIR/vblk.img"
[ -f "$IMG_DIR/vblkp.img" ] || truncate -s 64M "$IMG_DIR/vblkp.img"

# highmem=off puts the PCIe ECAM at 0x3f000000 and the MMIO window at
# 0x10000000..0x3eff0000, both 32-bit; the harness hardcodes this map.
qemu=(
  qemu-system-aarch64
  -M virt,highmem=off -cpu cortex-a57 -smp 1 -m 512M
  -display none -nodefaults -serial stdio -monitor none
  -no-reboot
  -semihosting-config enable=on,target=native
  -kernel "$ELF"
  -device nvme,drive=d0,serial=deadbeef
  -drive if=none,id=d0,file="$IMG_DIR/nvme.img",format=raw
  -device qemu-xhci,id=xhci
  -device usb-storage,bus=xhci.0,drive=u0
  -drive if=none,id=u0,file="$IMG_DIR/usb.img",format=raw
  -device ich9-ahci,id=ahci0
  -device ide-hd,drive=hd0,bus=ahci0.0
  -drive if=none,id=hd0,file="$IMG_DIR/sata.img",format=raw
  -device e1000e,netdev=n0
  -netdev user,id=n0
  -device virtio-blk-pci,drive=vblk,disable-legacy=on
  -drive if=none,id=vblk,file="$IMG_DIR/vblk.img",format=raw
  -device virtio-blk-pci,drive=vblkp,disable-legacy=on,packed=on
  -drive if=none,id=vblkp,file="$IMG_DIR/vblkp.img",format=raw
  -device virtio-net-pci,netdev=vn,disable-legacy=on
  -netdev user,id=vn
  -device intel-hda,id=hda0
  -device hda-duplex,bus=hda0.0,audiodev=snd0
  -audiodev none,id=snd0
)
[ "${BOOT_QEMU_GDB:-0}" = 1 ] && qemu+=(-s -S)
qemu+=("${EXTRA[@]}")

echo "==> timeout $TIMEOUT ${qemu[*]}" >&2
set +e
in_shell timeout --foreground "$TIMEOUT" "${qemu[@]}"
status=$?
set -e
case $status in
  0) echo "==> boot-qemu: PASS" >&2 ;;
  1) echo "==> boot-qemu: FAIL (scenario failed or guest panicked)" >&2 ;;
  2) echo "==> boot-qemu: FAIL (guest took an exception)" >&2 ;;
  124) echo "==> boot-qemu: TIMEOUT after ${TIMEOUT}s" >&2 ;;
  *) echo "==> boot-qemu: qemu exited with $status" >&2 ;;
esac
exit $status
