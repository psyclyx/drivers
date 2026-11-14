# Architecture

Pure, verified, kernel-agnostic reimplementations of Linux device drivers in
Rust. "Pure" means: the driver is a state machine over plain data, and every
effect on the world is a trait method the caller implements. "Verified" means:
every pure function has a mechanised argument for its correctness, and the
driver as a whole is exercised against a device model under property testing.

## Why

Linux drivers are the most battle-tested descriptions of how real hardware
behaves, and they are locked to one kernel. The hardware knowledge (register
layouts, initialisation ordering, quirks, error recovery) is portable; the
locking, allocation, scheduling and interrupt plumbing is not. We separate the
two so that the first can be reused by any kernel, hypervisor, unikernel,
firmware or simulator, including one compiled to WebAssembly.

## The contract

A driver crate in this workspace:

1. is `#![no_std]`, has **no dependencies** except `pure-hw`, and uses
   `#![forbid(unsafe_code)]`;
2. never allocates. Memory for queues, descriptors and tables is handed in by
   the caller as a `DmaBuffer`; payload buffers never pass through the driver
   at all, only their `BusAddr`;
3. never blocks, never spins, never sleeps on its own. Data-path operations are
   synchronous and return immediately (`WouldBlock`-style results, never a
   wait). Control-path operations are `async fn` whose only source of
   `Pending` is `Hal::sleep`, which the caller implements however it likes;
4. contains **no lock, no atomic, no interior mutability, no thread**. State is
   split into values the caller can own separately (typically one per hardware
   queue) and every mutation takes `&mut self`. The caller chooses the
   synchronisation: a spinlock, a per-CPU slot, a single-threaded executor;
5. is generic over the caller's types: registers through `Mmio`, shared
   memory through `DmaBuffer`, time through `Hal::now`/`Hal::sleep`,
   barriers through `Hal::fence`, and diagnostics through `log!`. Each value
   is generic over exactly what it touches (`D: DmaBuffer` for a ring,
   `M: Mmio` for a register block, `H: Hal` for anything that waits or
   fences); a value that owns both registers and memory may bundle them as
   `H::Mmio`/`H::Dma`. Memory ordering is the driver's: it issues every
   `Fence` Linux's `wmb()`/`writel()`/`rmb()` imply, and the caller only
   implements them;
6. imposes no cost on the caller. Every abstraction is a generic parameter
   resolved at compile time; `#[inline]` on everything small; no `dyn`; no
   bounds checks the type system or a verified invariant can remove. Each
   driver ships a benchmark of its data path against a no-op `Hal` and the
   number is in its README;
7. encodes what Linux *knows*, not how Linux *works*. Quirk tables,
   initialisation sequences, timeout values, and error recovery policy come
   from the Linux source (see `reference/linux/`). Workqueues, tasklets,
   `blk-mq`, `spin_lock_irqsave`, `dma_alloc_coherent`, `msleep` do not: find
   the pure decision underneath and expose it.

## Layers inside a driver crate

```
crates/pure-<dev>/
  src/
    lib.rs          public API; the concurrency contract in the crate docs
    regs.rs         register map: `Reg<_>` consts and `bitfield!` types
    wire/           on-the-wire data: commands, descriptors, completions,
                    identify structures. Pure encode/decode over bytes.
                    Property-tested round trips; Kani proofs where bounded.
    queue.rs        ring state machines over `DmaBuffer` + `Ring`/`PhaseRing`
    ctrl.rs         control path: async reset / init / shutdown / recovery
    io.rs           data path: sync submit / complete
    quirks.rs       vendor/device-ID keyed behaviour tables, from Linux
    error.rs
  tests/            scenario tests against the device model
  benches/          criterion: data path against a no-op Hal
  README.md         what is implemented, what is verified, how fast
crates/pure-<dev>-model/   device model implementing `pure_sim::Device`
```

The `wire/` layer must be usable on its own: a reader of a packet capture or
a fuzzer wants the parsers without the driver.

Every driver crate reads the same way:

* `Controller::new(.., cfg: Config)` attaches: it reads capability
  registers and validates the caller's configuration, changing nothing on
  the device. `Config::for_pci(..)` fills a `Config` with Linux's defaults
  for a PCI function (its quirk table row and `Timeouts::LINUX`); it is
  infallible where Linux binds any class-matched device (NVMe, xHCI) and
  `Option`/`Result` where Linux's table may not bind (AHCI, e1000e, virtio,
  HDA). Its arguments are whatever Linux's table is keyed on (an id; id,
  revision and `HCIVERSION`; id, class and subsystem; id, subsystem and
  revision), and `Config::for_pci_config(&impl PciConfig, ..)` beside it
  reads everything configuration space holds (`pure_hw::PciId::read_from`,
  `read_subsystem_from`, `read_revision_from`, `read_class_from`) and takes
  only what it does not. `Controller::config()`, `quirks()`, `timeouts()`
  and `mmio()` read it back.
* Configuration space is the caller's (`pure_hw::PciConfig`, bound to one
  function); what Linux does to it at probe time is a `Controller` method
  taking `&impl PciConfig` (`pure_hda::Controller::init_pci` for
  `azx_init_pci`, `pure_e1000e::Controller::flush_desc_rings` for
  `e1000_flush_desc_rings`, `pure_virtio::pci::cap::discover` for
  `vp_modern_probe`), never a value the caller has to read and pass in.
  Quirks keyed on DMI strings stay the caller's (`nvme::quirks::vendor_combination_quirks`).
* A device with more than one register interface for one lifecycle (virtio's
  modern capabilities and legacy I/O block) puts the register access behind
  a crate trait (`pure_virtio::Transport`) whose methods are plain accesses
  and keeps one `Controller<X: Transport>` with the waits and the state
  machine; `Controller::new(xport, cfg)`. A new interface (virtio-mmio) is
  a new implementation of the trait and nothing else.
* A command ring with a response ring (NVMe admin SQ/CQ, xHCI command ring
  + event ring, HDA CORB/RIRB) is the "command channel" shape: a
  synchronous producer/consumer pair that never waits (`submit`/`push`
  and `completions`/`poll`/`update_rirb`, each fencing for itself), an
  `async fn` (`admin_command`, `command`, `exec_verb`) that submits, polls
  under one `Timeouts` bound and matches the response the device's way
  (cid, TRB address, per-codec count), and Linux's escalation ladder on a
  timeout spelled as `Error` variants or controller state (NVMe
  `Abort` → reset; xHCI `CommandAborted`/`CommandRingStuck`; HDA polling
  mode → bus reset → single-command mode), with the outstanding count
  reset so a lost response cannot block the next command.
* `quirks.rs` declares its flag set with `pure_hw::flags!` (bit numbers
  identical to Linux's) and keys its lookup on `pure_hw::PciId`: `pci_quirks`
  when Linux's table maps an id to a flag set, `board_for` when it maps an
  id to a board (flags plus per-board behaviour).
* Every bounded control-path wait takes its bound from the `Timeouts` value
  in `Config` (`LINUX` holds Linux's numbers; a bound `x` polled every
  `x_poll`; fixed delays live there too; bounds derived from device
  registers are pure functions next to it); tests shorten it, kernels do
  not. A wait for one register field is `pure_hw::wait::wait_bit`/`wait_field`
  (which reports an all-ones read as the device being gone); anything else
  is `wait_for` with a probe closure.
* Errors are an enum with `Timeout { waiting_for: Wait, timeout }` (the
  crate's `Wait` names what was polled and implements `Display`),
  `ControllerGone` (a register read all ones), `Invalid(Invalid)` for
  rejected arguments (with `BufferTooSmall { need, have }` and
  `BufferMisaligned { align }` for ring and table memory), and
  `Unsupported`. Device-fault variants keep the spec's name
  (`ControllerFatal`/CFS, `ControllerError`/HCE, `PortError`/PxIS).
* A caller describes payload as `pure_hw::Segment { addr, len }` scatter
  elements; the driver turns them into PRPs, PRDT entries or descriptors
  and never sees the bytes.
* A host-produced descriptor ring with a tail register is a
  `pure_hw::DescRing` (NVMe SQ, e1000e Tx/Rx): slot claim, entry write with
  `sync_for_device`, `needs_doorbell`, fence-then-store `ring_doorbell`.
  Rings with another geometry (xHCI's segmented TRB rings with Link TRBs,
  AHCI's mask-addressed command slots) keep their own index type next to it.
* The lifecycle is spelled in the device's and Linux's terms (`enable`,
  `run`, `up`, `start_engine`...), and every `lib.rs` carries a "Lifecycle"
  table mapping the shared stages to its methods: **attach** (`new`),
  **handoff** (from firmware, where the spec has one), **reset** (to the
  spec's known state), **configure** (program caller memory into the
  device), **start**/**stop** (the data path runs or is quiesced),
  **recover** (after a device-reported fault).
* Fields of DMA'd spec structures are read through `pure_hw::ByteSource`,
  so the same accessor runs over a `DmaBuffer` and over a `&[u8]`.
* Diagnostics go through `log!` with the crate name as prefix (`"nvme: "`,
  `"xhci: "`).
* The bench and unit tests measure against `pure_hw::NopHal` with
  `ArrayMmio` and `HostDma`; no crate writes its own no-op `Hal`.

Every device model reads the same way too: `ModelConfig` + `XModel::new` +
`config()`, `inject(..)` for faults, `vanish()` to leave the bus,
`Device::irq_asserted` for its interrupt line and `Device::asserted_vectors`
when it emulates MSI-X (the default reports vector 0 on the line), the
`pure_sim::regfile::DwordRegs` shim under `Device` when its registers are
dwords, and `pure_sim::pci::ConfigBytes` when a driver reads its
configuration space. Scenario tests share `pure_sim::trace::{find_write,
count_writes, writes}` for register-order assertions and
`Sim::asserted_vectors()` beside `Sim::irq_asserted()`.

## Verification tiers

Each driver's README states which tier each component reaches.

| Tier | Means                                                             |
|------|-------------------------------------------------------------------|
| T0   | `#![forbid(unsafe_code)]`, clippy pedantic clean, builds for wasm32 and `*-unknown-none` |
| T1   | Property tests (proptest) against an executable model; Miri clean |
| T2   | Scenario tests against a device model derived from the spec, including fault injection (timeouts, bad completions, device resets) |
| T3   | Kani bounded proofs of pure functions (`#[cfg(kani)]` harnesses, run with `cargo kani`) |
| T4   | Trace equivalence with Linux: the register access sequence for a scenario matches what the Linux driver emits against the same model |

Kani is not packaged in nixpkgs, so it has its own shell: run
`scripts/kani-setup.sh` once, then `scripts/kani.sh -p <crate>` (or
`scripts/check.sh` for the whole gate). Harnesses live in each crate's
`src/proofs.rs` under `#[cfg(kani)]`.

## Performance

The abstractions are the caller's own code after monomorphisation. We prove
it rather than assert it:

* `benches/` measure submit/complete (or tx/rx) per operation against a `Hal`
  whose MMIO is a plain array write;
* `cargo asm` spot checks confirm a doorbell write is one store and a
  completion poll is one load plus a compare;
* no driver function on the data path formats, logs, or takes a `Duration`.

## Simulation and wasm

`pure-sim` provides a virtual clock, bus memory, an access trace and a
`Device` trait. A device model lives next to each driver. The same driver +
model pair builds to `wasm32-wasip1` and runs under `wasmtime` as a
demonstration that nothing in the stack assumes an OS.
