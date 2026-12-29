#!/usr/bin/env bash
# Build harness/boot-qemu and run it on QEMU's virt machine with an NVMe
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
# (backing images, kept; default: a fresh directory per run, removed on
# exit, so concurrent runs never share a disk image), BOOT_QEMU_FEATURES
# (default features), BOOT_QEMU_GDB=1 (add -s -S and wait for gdb on :1234).
#
# Exit status: 0 all scenarios passed, 1 a scenario failed or the guest
# panicked, 2 the guest took a CPU exception, 124 timeout, anything else is
# QEMU or the build failing.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CRATE="$ROOT/harness/boot-qemu"
IMG_DIR="${BOOT_QEMU_IMG_DIR:-}"
TIMEOUT="${BOOT_QEMU_TIMEOUT:-60}"
# Both driver crates integrate; run their scenarios by default. Set
# BOOT_QEMU_FEATURES= (empty) or --features "" for milestone 1 only.
FEATURES="${BOOT_QEMU_FEATURES-nvme,xhci,ahci,e1000e,igb,hda,virtio,usb,usb-classes,arm-timer,pl011,pl031,gic,pci,ufs,bochs,concurrent,smmu-v3}"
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
    -h|--help) sed -n '2,21p' "$0"; exit 0 ;;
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
  echo "==> (cd harness/boot-qemu && ${args[*]})" >&2
  (cd "$CRATE" && in_shell "${args[@]}")
fi
[ -n "$ELF" ] || ELF="$CRATE/target/aarch64-unknown-none/$PROFILE/boot-qemu"
[ -f "$ELF" ] || { echo "no binary at $ELF" >&2; exit 66; }

# A per-run image directory unless the caller names one: two runs sharing
# /tmp/boot-qemu/*.img would write each other's disks.
if [ -z "$IMG_DIR" ]; then
  IMG_DIR="$(mktemp -d -t boot-qemu.XXXXXX)"
  trap 'rm -rf "$IMG_DIR"' EXIT
fi
mkdir -p "$IMG_DIR"
[ -f "$IMG_DIR/nvme.img" ] || truncate -s 64M "$IMG_DIR/nvme.img"
[ -f "$IMG_DIR/usb.img" ] || truncate -s 16M "$IMG_DIR/usb.img"
[ -f "$IMG_DIR/uas.img" ] || truncate -s 16M "$IMG_DIR/uas.img"
[ -f "$IMG_DIR/sata.img" ] || truncate -s 64M "$IMG_DIR/sata.img"
[ -f "$IMG_DIR/vblk.img" ] || truncate -s 64M "$IMG_DIR/vblk.img"
[ -f "$IMG_DIR/vblkp.img" ] || truncate -s 64M "$IMG_DIR/vblkp.img"
[ -f "$IMG_DIR/mblk.img" ] || truncate -s 16M "$IMG_DIR/mblk.img"
[ -f "$IMG_DIR/vscsi.img" ] || truncate -s 16M "$IMG_DIR/vscsi.img"
[ -f "$IMG_DIR/ufs.img" ] || truncate -s 16M "$IMG_DIR/ufs.img"
[ -f "$IMG_DIR/ufsmcq.img" ] || truncate -s 16M "$IMG_DIR/ufsmcq.img"

# highmem=off puts the PCIe ECAM at 0x3f000000 and the MMIO window at
# 0x10000000..0x3eff0000, both 32-bit; the harness hardcodes this map.
qemu=(
  qemu-system-aarch64
  -M virt,highmem=off,gic-version=3,iommu=smmuv3 -cpu cortex-a57 -smp 1 -m 512M
  -display none -nodefaults -serial stdio -monitor none
  -serial null
  -no-reboot
  -semihosting-config enable=on,target=native
  -kernel "$ELF"
  -device igb,netdev=ig0,addr=0x2 -netdev user,id=ig0   # VFs sit at devfn+0x80: keep the PF in a low slot
  -device nvme,drive=d0,serial=deadbeef
  -drive if=none,id=d0,file="$IMG_DIR/nvme.img",format=raw
  -device qemu-xhci,id=xhci
  -device usb-storage,bus=xhci.0,drive=u0
  -device usb-kbd,bus=xhci.0
  -drive if=none,id=u0,file="$IMG_DIR/usb.img",format=raw
  -device qemu-xhci,id=xhci2   # usb-classes: UAS (streams) on its own controller
  -device usb-uas,bus=xhci2.0,id=uas
  -device scsi-hd,bus=uas.0,scsi-id=0,lun=0,drive=uasd
  -drive if=none,id=uasd,file="$IMG_DIR/uas.img",format=raw
  -device usb-audio,bus=xhci.0,audiodev=snd1   # usb-classes: UAC1 audio (isoch)
  -audiodev none,id=snd1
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
  -device virtio-rng-device
  -device virtio-blk-device,drive=mblk
  -drive if=none,id=mblk,file="$IMG_DIR/mblk.img",format=raw
  -device virtio-rng-pci,disable-legacy=on
  -device virtio-serial-pci,id=vser,disable-legacy=on
  -device virtconsole,bus=vser.0,chardev=vcon
  -chardev file,id=vcon,path="$IMG_DIR/virtconsole.out"
  -device virtio-scsi-pci,id=vscsi,disable-legacy=on
  -device scsi-hd,bus=vscsi.0,drive=vsd
  -drive if=none,id=vsd,file="$IMG_DIR/vscsi.img",format=raw
  -device virtio-keyboard-pci,disable-legacy=on
  -device virtio-tablet-pci,disable-legacy=on
  -device virtio-balloon-pci,disable-legacy=on
  -device virtio-gpu-pci,disable-legacy=on
  -device intel-hda,id=hda0
  -device hda-duplex,bus=hda0.0,audiodev=snd0
  -audiodev none,id=snd0
  -device pcie-root-port,id=rp0,chassis=1,slot=1,addr=0x1e   # halos-pci: hotplug slot
  -device pci-testdev,bus=rp0
  -device ufs,serial=ufs0,id=ufs0 -device ufs-lu,drive=ufs0d,bus=ufs0   # halos-ufs: legacy doorbell
  -drive if=none,id=ufs0d,file="$IMG_DIR/ufs.img",format=raw
  -device ufs,serial=ufs1,id=ufs1,mcq=on,mcq-maxq=2 -device ufs-lu,drive=ufs1d,bus=ufs1   # halos-ufs: MCQ
  -drive if=none,id=ufs1d,file="$IMG_DIR/ufsmcq.img",format=raw
  -device bochs-display,id=bochs0,xres=800,yres=600   # halos-bochs: DISPI over MMIO, EDID preferred 800x600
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
