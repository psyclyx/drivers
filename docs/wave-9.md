# Wave 9

Branch `wave-8` (wave 8 is finishing on the same tree; it is committed
together after the gate). The standing instructions are
`docs/agent-brief.md`; this file adds what is specific to the wave.
`docs/completion-gaps.md` lists what "complete" still lacks per crate;
delete your line there when it lands.

| Lane | Crates | Test |
|---|---|---|
| A | `drivers/net/tg3` (+ model) | M |
| B | `drivers/net/bnxt` (+ model) | M |
| C | `drivers/storage/mpt3sas` (+ model) | Q x86 if QEMU's `mptsas1068` fits the MPI shape, else M |
| D | `drivers/storage/smartpqi` (+ model) | M |
| E | `drivers/storage/megaraid-sas`: the Fusion (Invader+) interface | M (QEMU's megasas is MFI only) |
| F | `drivers/net/mlx5`: flow steering, ACCESS_REG | M |
| G | Chipset quirks: `subsys/pci` fixups, USB legacy handoff, AHCI/xHCI chipset rows | Q (existing scenarios) |

## Shared rules for this wave

- Lanes C and D are SCSI hosts: use `spec/scsi` and `scsi-model` as
  megaraid-sas and usb-uas do. Lane E owns `drivers/storage/megaraid-sas`;
  lane C does not touch it (MPI and MFI are different interfaces).
- Lane G audits Linux's chipset-level quirks and lands what a driver in
  this workspace needs, in the crate that owns the device:
  `drivers/pci/quirks.c` rows relevant to devices we drive (as data in
  `subsys/pci`, applied through `PciConfig` at enumeration), USB BIOS
  handoff (`drivers/usb/host/pci-quirks.c`: xHCI USBLEGSUP handoff, Intel
  EHCI→xHCI port switching (`usb_enable_intel_xhci_ports`), AMD
  prefetch/PLL quirks where xhci needs them) in `drivers/usb/xhci`, and
  AHCI chipset rows (`ahci.c` board table, `ahci_pci_tbl` quirks) in
  `drivers/storage/ahci`. Check what each crate already has first; the
  roadmap row is done when the audit table (Linux quirk → where it lives
  here, or why it does not apply) is in `subsys/pci/README.md`.
- Shared files (root `Cargo.toml`, root `README.md`, `docs/roadmap.md`,
  `docs/completion-gaps.md`, `ARCHITECTURE.md`, harness and run scripts):
  re-read immediately before each edit, one-line additions, never reorder
  or reformat, and never run repo-wide `treefmt` (format only your crates
  with `cargo fmt -p`). Waiting: never `while pgrep -f ...` (it matches the
  waiting shell itself); wait on a PID or a file. Do not commit. Do not run
  benchmarks.
