# drivers

Pure, verified, high-performance Rust reimplementations of Linux device
drivers that any kernel can embed, and that compile to WebAssembly.

A driver here never touches hardware, memory it did not receive, time, or a
lock. It is a state machine over plain data; every effect goes through a trait
the caller implements. The hardware knowledge comes from the Linux sources
(register sequences, timeouts, quirks); Linux's concurrency, allocation and
scheduling do not come along.

See [`ARCHITECTURE.md`](ARCHITECTURE.md) for the contract and
[`CLAUDE.md`](CLAUDE.md) for the working rules.

## Layout

| Crate              | Role                                                             |
|--------------------|------------------------------------------------------------------|
| `pure-hw`          | The boundary: `Mmio`, `DmaBuffer`, `Hal`, `PciConfig` + `Capabilities`, typed registers, verified ring math and `DescRing`, `wait_bit`, `Segment`, `ByteSource`, `flags!`, `PciId`, `NopHal`. `no_std`, no deps, no unsafe |
| `pure-sim`         | Deterministic simulator: virtual clock, bus memory, device-model trait (interrupt line and MSI-X vectors), dword register shim, PCI configuration bytes, access trace and its scans |
| `hal-baremetal`    | Caller-side reference: volatile MMIO, coherent DMA, busy-wait clock. Where the `unsafe` lives |
| `pure-nvme`        | NVMe PCIe host driver (`drivers/nvme/host/pci.c`, `core.c`)      |
| `pure-nvme-model`  | Software NVMe controller for tests, fuzzing, wasm demo           |
| `pure-xhci`        | xHCI USB3 host controller driver (`drivers/usb/host/xhci*.c`)    |
| `pure-xhci-model`  | Software xHC with root hub and virtual USB devices               |
| `pure-ahci`        | SATA AHCI host driver (`drivers/ata/{ahci,libahci,libata-core,libata-eh}.c`) |
| `pure-ahci-model`  | Software HBA with a disk model, NCQ, fault injection             |
| `pure-e1000e`      | Intel gigabit Ethernet driver (`drivers/net/ethernet/intel/e1000e/`) |
| `pure-e1000e-model`| Software 82574L with PHY, EEPROM and frame injection             |
| `pure-virtio`      | virtio PCI transport, split/packed virtqueues, net and blk (`drivers/virtio/`, `virtio_net.c`, `virtio_blk.c`) |
| `pure-virtio-model`| Software modern-transport device with net and blk backends       |
| `pure-hda`         | Intel HD Audio controller + codec driver with the scoped generic parser (`sound/hda/{core,common,controllers/intel.c,codecs/generic.c}`) |
| `pure-hda-model`   | Software HDA controller with a virtual codec and stream DMA       |
| `boot-qemu`        | Bare-metal aarch64 image running the drivers against QEMU's devices |

## Getting started

```sh
direnv allow                 # or: nix-shell -A shell
cargo test --workspace
scripts/check.sh             # full gate: fmt, clippy, tests, wasm + bare-metal builds, Kani
scripts/asm-check.sh         # proves a doorbell write is one store
```

Kani proofs: `scripts/kani-setup.sh` once, then `scripts/kani.sh -p <crate>`.

## What "verified" means here

Every pure function has a property test against an executable model and,
where its inputs are bounded, a Kani proof that is actually run. Every driver
is exercised end to end against a device model derived from the spec with
fault injection, and against QEMU's device models on bare metal. The tiers
are defined in `ARCHITECTURE.md`; each driver's README says which tier each
component reaches.

## What "fast" means here

The abstractions are generic parameters, so after monomorphisation a driver's
MMIO write *is* the caller's volatile store. `scripts/asm-check.sh` asserts
it, and each driver benchmarks its data path against a no-op HAL.

```text
probes::doorbell_write:          ; Window<VolatileMmio> + Reg::at(queue, 8)
    mov  rax, [rdi]
    add  rax, [rdi + 16]
    mov  dword ptr [rax + 8*rsi + 4096], edx
    ret
```
