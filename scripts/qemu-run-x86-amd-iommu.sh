#!/usr/bin/env bash
# Build harness/boot-qemu-x86 with the AMD IOMMU scenario and run it on a
# q35 machine with `-device amd-iommu` and an NVMe controller. QEMU allows
# one IOMMU per machine and scripts/qemu-run-x86.sh's machine has
# intel-iommu, so this is a second, small invocation (that script calls
# this one after its own run passes).
#
#   scripts/qemu-run-x86-amd-iommu.sh             # release build, run, exit code = result
#   scripts/qemu-run-x86-amd-iommu.sh --debug     # debug profile
#   scripts/qemu-run-x86-amd-iommu.sh --no-build  # run the existing binary
#   scripts/qemu-run-x86-amd-iommu.sh -- -d guest_errors   # extra QEMU arguments
#
# The build has its own target directory (harness/boot-qemu-x86/target/amd-iommu)
# so it never replaces the main run's binary. Environment:
# BOOT_QEMU_X86_AMD_FEATURES (default "amd-iommu", which brings nvme),
# BOOT_QEMU_X86_TIMEOUT (seconds, default 90).
#
# Exit status as scripts/qemu-run-x86.sh: 0 pass, 1 a scenario failed, 2 a
# CPU exception, 3 no debug-exit, 124 timeout.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CRATE="$ROOT/harness/boot-qemu-x86"
TARGET_DIR="$CRATE/target/amd-iommu"
TIMEOUT="${BOOT_QEMU_X86_TIMEOUT:-90}"
FEATURES="${BOOT_QEMU_X86_AMD_FEATURES-amd-iommu}"
PROFILE=release
BUILD=1
EXTRA=()

while [ $# -gt 0 ]; do
  case "$1" in
    --debug) PROFILE=debug; shift ;;
    --release) PROFILE=release; shift ;;
    --no-build) BUILD=0; shift ;;
    --) shift; EXTRA+=("$@"); break ;;
    -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 64 ;;
  esac
done

in_shell() {
  if [ -n "${IN_NIX_SHELL:-}" ]; then
    "$@"
  else
    nix-shell "$ROOT/default.nix" -A shell --run "$(printf '%q ' "$@")"
  fi
}

if [ "$BUILD" = 1 ]; then
  args=(cargo build --target-dir "$TARGET_DIR")
  [ "$PROFILE" = release ] && args+=(--release)
  [ -n "$FEATURES" ] && args+=(--features "$FEATURES")
  echo "==> (cd harness/boot-qemu-x86 && ${args[*]})" >&2
  (cd "$CRATE" && in_shell "${args[@]}")
fi
ELF="$TARGET_DIR/x86_64-unknown-none/$PROFILE/boot-qemu-x86"
[ -f "$ELF" ] || { echo "no binary at $ELF" >&2; exit 66; }
BIN="$ELF.bin"
in_shell objcopy -O binary "$ELF" "$BIN"

IMG_DIR="$(mktemp -d -t boot-qemu-x86-amd.XXXXXX)"
trap 'rm -rf "$IMG_DIR"' EXIT
truncate -s 64M "$IMG_DIR/nvme.img" "$IMG_DIR/vblk.img"

qemu=(
  qemu-system-x86_64
  -M q35 -smp 1 -m 512M
  -device amd-iommu,dma-remap=on,intremap=off   # halos-amd-iommu (IVRS, registers at 0xfed80000); translation stays off outside its scenario
  -display none -nodefaults -serial stdio -serial null -monitor none
  -no-reboot
  -device isa-debug-exit,iobase=0xf4,iosize=0x4
  -kernel "$BIN"
  -device nvme,drive=d0,serial=deadbeef
  -drive if=none,id=d0,file="$IMG_DIR/nvme.img",format=raw
  # The devices the basics scenario pci_enumerate expects (AHCI is built in);
  # behind the IOMMU but never attached, so their DMA stays untranslated.
  -device e1000e,netdev=n0
  -netdev user,id=n0
  -device intel-hda,id=hda0
  -device hda-duplex,bus=hda0.0,audiodev=snd0
  -audiodev none,id=snd0
  -device virtio-blk-pci,drive=vblk,disable-legacy=on
  -drive if=none,id=vblk,file="$IMG_DIR/vblk.img",format=raw
  -device virtio-net-pci,netdev=vn,disable-legacy=on
  -netdev user,id=vn
)
qemu+=("${EXTRA[@]}")

echo "==> timeout $TIMEOUT ${qemu[*]}" >&2
set +e
in_shell timeout --foreground "$TIMEOUT" "${qemu[@]}"
status=$?
set -e
case $status in
  33) echo "==> boot-qemu-x86 (amd-iommu): PASS" >&2; exit 0 ;;
  35) echo "==> boot-qemu-x86 (amd-iommu): FAIL (scenario failed or guest panicked)" >&2; exit 1 ;;
  37) echo "==> boot-qemu-x86 (amd-iommu): FAIL (guest took an exception)" >&2; exit 2 ;;
  0) echo "==> boot-qemu-x86 (amd-iommu): FAIL (QEMU exited before the guest reached debug-exit)" >&2; exit 3 ;;
  124) echo "==> boot-qemu-x86 (amd-iommu): TIMEOUT after ${TIMEOUT}s" >&2; exit 124 ;;
  *) echo "==> boot-qemu-x86 (amd-iommu): qemu exited with $status" >&2; exit $status ;;
esac
