#!/usr/bin/env bash
# Build harness/boot-qemu-x86 and run it on QEMU's q35 machine with an NVMe
# controller, the built-in ICH9 AHCI (with a SATA disk), an e1000e, an Intel
# HDA controller with a codec, virtio-blk (split and packed) and virtio-net
# attached, plus IPMI KCS and BT interfaces for the platform scenarios. The
# PC platform devices (PIT, HPET, RTC/CMOS, i8042, COM2) are part of q35.
#
#   scripts/qemu-run-x86.sh                 # release build, run, exit code = result
#   scripts/qemu-run-x86.sh --debug         # debug profile
#   scripts/qemu-run-x86.sh --features ""   # basics only (no driver crates)
#   scripts/qemu-run-x86.sh --features nvme,ahci
#   scripts/qemu-run-x86.sh --no-build      # run the existing binary
#   scripts/qemu-run-x86.sh -- -d int,guest_errors   # extra QEMU arguments
#   scripts/qemu-run-x86.sh --runner <elf>  # used by `cargo run` inside the crate
#
# Environment: BOOT_QEMU_X86_TIMEOUT (seconds, default 90),
# BOOT_QEMU_X86_IMG_DIR or BOOT_QEMU_IMG_DIR (backing images, kept; default:
# a fresh directory per run, removed on exit, so concurrent runs never share
# a disk image),
# BOOT_QEMU_X86_FEATURES (default features), BOOT_QEMU_X86_GDB=1 (add -s -S
# and wait for gdb on :1234).
#
# Exit status: 0 all scenarios passed, 1 a scenario failed or the guest
# panicked, 2 the guest took a CPU exception, 3 QEMU exited without the
# guest reaching the debug-exit device (triple fault, reset), 124 timeout,
# anything else is QEMU or the build failing.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CRATE="$ROOT/harness/boot-qemu-x86"
IMG_DIR="${BOOT_QEMU_X86_IMG_DIR:-${BOOT_QEMU_IMG_DIR:-}}"
TIMEOUT="${BOOT_QEMU_X86_TIMEOUT:-90}"
FEATURES="${BOOT_QEMU_X86_FEATURES-nvme,ahci,e1000e,hda,virtio,pit,hpet,apic,rtc-cmos,i8042,uart8250,ipmi,tpm,sdhci,i2c-i801,intel-iommu,bochs,megaraid-sas,concurrent}"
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
    -h|--help) sed -n '2,26p' "$0"; exit 0 ;;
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
  echo "==> (cd harness/boot-qemu-x86 && ${args[*]})" >&2
  (cd "$CRATE" && in_shell "${args[@]}")
fi
[ -n "$ELF" ] || ELF="$CRATE/target/x86_64-unknown-none/$PROFILE/boot-qemu-x86"
[ -f "$ELF" ] || { echo "no binary at $ELF" >&2; exit 66; }

# QEMU's Multiboot loader refuses ELF64 ("Cannot load x86-64 image, give a
# 32bit one"), so flatten the image; the header's a.out kludge fields tell
# the loader where it goes.
BIN="$ELF.bin"
in_shell objcopy -O binary "$ELF" "$BIN"

# Everything this run creates and removes on exit (the image directory
# unless the caller named one, the swtpm state).
CLEANUP=()
trap 'rm -rf ${CLEANUP[@]+"${CLEANUP[@]}"}' EXIT
# A per-run image directory unless the caller names one: two runs sharing
# /tmp/boot-qemu-x86/*.img would write each other's disks.
if [ -z "$IMG_DIR" ]; then
  IMG_DIR="$(mktemp -d -t boot-qemu-x86.XXXXXX)"
  CLEANUP+=("$IMG_DIR")
fi
mkdir -p "$IMG_DIR"
[ -f "$IMG_DIR/nvme.img" ] || truncate -s 64M "$IMG_DIR/nvme.img"
[ -f "$IMG_DIR/sata.img" ] || truncate -s 64M "$IMG_DIR/sata.img"
[ -f "$IMG_DIR/vblk.img" ] || truncate -s 64M "$IMG_DIR/vblk.img"
[ -f "$IMG_DIR/vblkp.img" ] || truncate -s 64M "$IMG_DIR/vblkp.img"
[ -f "$IMG_DIR/sd.img" ] || truncate -s 64M "$IMG_DIR/sd.img"
[ -f "$IMG_DIR/megasas.img" ] || truncate -s 64M "$IMG_DIR/megasas.img"

qemu=(
  qemu-system-x86_64
  -M q35 -smp 1 -m 512M
  -device intel-iommu,intremap=off,caching-mode=on   # halos-intel-iommu (DMAR at 0xfed90000); translation stays off outside its scenario
  -display none -nodefaults -serial stdio -serial null -monitor none
  -no-reboot
  -device isa-debug-exit,iobase=0xf4,iosize=0x4
  -kernel "$BIN"
  -device nvme,drive=d0,serial=deadbeef
  -drive if=none,id=d0,file="$IMG_DIR/nvme.img",format=raw
  -device ide-hd,drive=hd0,bus=ide.0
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
  -device ipmi-bmc-sim,id=bmc0
  -device isa-ipmi-kcs,bmc=bmc0,ioport=0xca2
  -device ipmi-bmc-sim,id=bmc1
  -device isa-ipmi-bt,bmc=bmc1,ioport=0xe4
  -device sdhci-pci,id=sdhci0
  -device sd-card,drive=sd0
  -drive if=none,id=sd0,file="$IMG_DIR/sd.img",format=raw
  -device megasas-gen2,id=mr0
  -device scsi-hd,drive=mr0d,bus=mr0.0,scsi-id=0
  -drive if=none,id=mr0d,file="$IMG_DIR/megasas.img",format=raw
  -device VGA   # halos-bochs: -vga std, DISPI over the 0x1ce/0x1cf ports
)
[ "${BOOT_QEMU_X86_GDB:-0}" = 1 ] && qemu+=(-s -S)
# TPM 2.0 (tpm-tis at 0xfed40000) backed by swtpm in a temp dir; without
# swtpm the tpm scenario skips itself.
if [[ ",$FEATURES," == *,tpm,* ]] && in_shell sh -c 'command -v swtpm' >/dev/null 2>&1; then
  TPM_DIR="$(mktemp -d)"; CLEANUP+=("$TPM_DIR")
  in_shell swtpm socket --tpm2 --tpmstate dir="$TPM_DIR" --ctrl type=unixio,path="$TPM_DIR/sock" --terminate >/dev/null 2>&1 &
  for _ in $(seq 100); do [ -S "$TPM_DIR/sock" ] && break; sleep 0.1; done
  qemu+=(-chardev socket,id=chrtpm,path="$TPM_DIR/sock" -tpmdev emulator,id=tpm0,chardev=chrtpm -device tpm-tis,tpmdev=tpm0)
fi
qemu+=("${EXTRA[@]}")

echo "==> timeout $TIMEOUT ${qemu[*]}" >&2
set +e
in_shell timeout --foreground "$TIMEOUT" "${qemu[@]}"
status=$?
set -e
# QEMU allows one IOMMU per machine and this one has intel-iommu: the AMD IOMMU
# scenario is a second, small run (scripts/qemu-run-x86-amd-iommu.sh) after a
# passing build-and-run with the IOMMU scenarios on; BOOT_QEMU_X86_AMD=0 skips it.
if [ "$status" = 33 ] && [ "$BUILD" = 1 ] && [ "${BOOT_QEMU_X86_AMD:-1}" = 1 ] && [[ ",$FEATURES," == *,intel-iommu,* ]]; then "$ROOT/scripts/qemu-run-x86-amd-iommu.sh" $([ "$PROFILE" = debug ] && echo --debug) || status=35; fi
# isa-debug-exit exits with (value << 1) | 1: the guest writes 0x10 / 0x11 /
# 0x12 (PASS / FAIL / EXCEPTION), so QEMU exits 33 / 35 / 37; QEMU's own
# failure to start is 1.
case $status in
  33) echo "==> boot-qemu-x86: PASS" >&2; exit 0 ;;
  35) echo "==> boot-qemu-x86: FAIL (scenario failed or guest panicked)" >&2; exit 1 ;;
  37) echo "==> boot-qemu-x86: FAIL (guest took an exception)" >&2; exit 2 ;;
  0) echo "==> boot-qemu-x86: FAIL (QEMU exited before the guest reached debug-exit: reset or triple fault?)" >&2; exit 3 ;;
  124) echo "==> boot-qemu-x86: TIMEOUT after ${TIMEOUT}s" >&2; exit 124 ;;
  *) echo "==> boot-qemu-x86: qemu exited with $status" >&2; exit $status ;;
esac
