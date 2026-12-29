# Architecture

Pure, verified, kernel-agnostic reimplementations of Linux device drivers in
Rust. "Pure" means: the driver is a state machine over plain data, and every
effect on the world is a trait method the caller implements. "Verified" means:
every pure function has a mechanised argument for its correctness, and the
driver as a whole is exercised against a device model under property testing,
auditing and fault injection.

## Why

Linux drivers are the most battle-tested descriptions of how real hardware
behaves, and they are locked to one kernel. The hardware knowledge (register
layouts, initialisation ordering, quirks, error recovery) is portable; the
locking, allocation, scheduling and interrupt plumbing is not. We separate the
two so that the first can be reused by any kernel, hypervisor, unikernel,
firmware or simulator, including one compiled to WebAssembly.

## The contract

A driver crate in this workspace:

1. sits in a layer and depends only downward (below). It is `#![no_std]`
   and `#![forbid(unsafe_code)]`;
2. never allocates. Memory for queues, descriptors and tables is handed in by
   the caller as a `DmaBuffer` and handed back by `into_buffers`; payload
   buffers never pass through the driver at all, only their `Segment`s;
3. never blocks, never spins, never sleeps on its own. Data-path operations
   are synchronous and return immediately. Control-path operations are
   `async fn` whose only source of `Pending` is `Sleep::sleep`, which the
   caller implements however it likes. A sleep **may complete early** (on an
   interrupt, spuriously): every wait re-checks its condition and measures
   its bound on `Clock::now`, so a poll interval is a latency bound, not a
   schedule. A blocking sleep (a synchronous boot) is the embedder's choice;
4. contains **no lock, no atomic, no interior mutability, no thread**. State
   is split into values the caller can own separately, in up to three
   contexts (control, data, irq; see "Execution model"), and every mutation
   takes `&mut self`. The caller chooses the synchronisation;
5. is generic over the caller's types and asks for the narrowest effect:
   registers through `M: Mmio`, shared memory through `D: DmaBuffer`, time
   through `Clock`, waiting through `Sleep`, ordering through `Barrier`,
   diagnostics through `Diag` (`log!` and `hw::Event`s); `Hal` is the
   blanket alias of `Sleep + Barrier + Diag`. Memory ordering is the
   driver's: it issues every `Fence` Linux's `wmb()`/`writel()`/`rmb()`
   imply, and the caller only implements them;
6. imposes no cost on the caller. Every abstraction is a generic parameter
   resolved at compile time; `#[inline]` on everything small; no `dyn`; no
   bounds checks the type system or a verified invariant can remove;
   observation costs nothing unless the caller turns it on;
7. encodes what Linux *knows*, not how Linux *works*. Quirk tables,
   initialisation sequences, timeout values and error-recovery policy come
   from the Linux source (`reference/linux/`) and are data in `Config`.
   Workqueues, tasklets, `blk-mq`, `spin_lock_irqsave`,
   `dma_alloc_coherent`, `msleep`, errno and flag words do not: find the
   pure decision underneath and expose it.

## Layers of the workspace

| Layer (role) | Charter: one sentence a change is tested against | May depend on | Examples |
|--------------|--------------------------------------------------|---------------|---------|
| `base/` (`core`) | The vocabulary every driver is written in: effect traits, verified primitives over them, the bus *views* a function driver needs, and the observation hooks. | `hw` → nothing; `probe` → `hw`; `sim` (std) → `hw`, `probe` | `hw`, `probe`, `sim` |
| `spec/` (`spec`) | Pure codecs and arithmetic of **one** external specification; no device registers, no waiting. | `hw` | `scsi` (+ `scsi-model`), `hid`, `fb`, `eth`, `rtc`, `spi-nor`, `sff`, `nvme-spec`, `hda-spec`, `mpi2`, `qmi`, `dsc`, `usb-pd` |
| `subsys/` (`subsys`) | A core that owns a bus or protocol state machine and defines the trait drivers plug into. | `hw`, `spec` | `pci`, `usb`, `i2c`, `bt-hci`, `iommu`, `mhi`, `spi`, `spmi`, `clock`, `regulator`, `ipc`, `gpu` |
| `drivers/<class>/` family (`family`) | Register-level logic shared by one vendor's device family. | `hw`, `spec` | `intel-eth`, `libie`, `realtek`, `hda-core`, `coresight`, `gs-mailbox`, `qcom-gsi` |
| `drivers/<class>/<dev>/` (`driver`) | One device or device family's driver. | `hw`, `spec`, its family, the subsys(es) it plugs into | everything else under `drivers/` |
| `*/model/` (`model`, std) | A software device for tests, fuzzing and wasm demos. | anything below `harness` | `scsi-model`, `usb-model`, `qcom-geni-model` |
| `harness/` (`harness`) | Bare-metal embedders and the QEMU scenarios. | anything | `hal-baremetal`, `scenarios`, `boot-qemu`, `boot-qemu-x86` |

* **Never driver → driver.** Two drivers that need the same thing get it
  from the lowest layer whose charter fits.
* "Plugs into" means implements or consumes that subsys's trait (xhci
  implements `usb::HostController`; btusb implements `bt_hci::Transport`).
* A PCI function driver does not depend on `subsys/pci`: it talks to its own
  configuration space through `hw::pci` (`PciConfig`, `PciKey`, capability
  walks, PCIe field codecs, MSI-X). An embedder with its own PCI core
  implements one trait and never links ours.
* No re-exports of dependencies; cargo features only add edges these rules
  allow (virtio's device classes, usb's class drivers).
* A module belongs in `hw` only if it is an effect trait, a verified
  primitive over them, a function-side bus view or the shared error and
  observation vocabulary, **and** two families use it.
* Every crate declares `[package.metadata.drivers] role`; scripts read it,
  and `scripts/crates.sh deps` fails the gate on a forbidden edge.
* `halos` (role `facade`) re-exports every `no_std` crate at
  `halos::pure::drivers::<crate>`, one feature each. Kernels, harnesses and
  other code above the drivers name them through it; crates inside the
  layers name each other directly, because `halos` depends on them.
  `scripts/halos.sh` writes it, and the gate fails if it is out of date.

### Composing a platform device

A platform driver receives a mapped register window, bus port or firmware
endpoint and its configuration. The caller supplies board wiring and
physical resources. A reusable SoC driver owns the block revision, field
encodings and register sequences. Subsystems hold shared ownership rules
such as clock votes or outstanding DMA transfers.

For example, `nt36672c` uses the `spi` and `touch` contracts. A caller can
give it a port from `qcom-geni` and coordinate the reset line through
`touch-power`. The [integration test](drivers/input/touch-power/tests/incell.rs)
can link all three drivers and their models. The production crates
link only the contracts they use. More examples appear in the
[SoC driver guide](docs/soc-drivers.md).

GPU drivers add rules of their own: see [GPU driver design](docs/gpu-design.md).

## Layers inside a driver crate

```
drivers/<class>/<dev>/        package `halos-<dev>`, lib `<dev>`, `pub const DEVICE`
  src/
    lib.rs          public API; Layers, Who owns what, Concurrency, Lifecycle tables
    regs.rs         `hw::regs!` map: `Reg<_>` consts, `bitfield!` types, a `RegMap`
    wire/           on-the-wire data: commands, descriptors, completions,
                    identify structures. Pure encode/decode over bytes.
    queue.rs        ring state machines over `DmaBuffer` + `Ring`/`DescRing`
    ctrl.rs         control path: `Config`, `Timeouts`, `Retries`; async
                    attach / reset / configure / recover; `IrqHandle`
    io.rs           data path: sync submit / complete
    quirks.rs       `flags!` sets and Linux's tables keyed on `PciKey`
    error.rs        one `hw::errors!` table
    proofs.rs       Kani harnesses (`#[cfg(kani)]`)
  tests/            scenarios against the model; `audit.rs` (fences, syncs,
                    surprise removal); `send.rs` or a Send test
  benches/          data path against `NopHal`
  README.md         scope, Linux files, tiers, future sizes, known gaps
  model/            `halos-<dev>-model`: a `sim::Device`
```

The `wire/` layer must be usable on its own: a reader of a packet capture or
a fuzzer wants the parsers without the driver.

## Every driver crate reads the same way

* `Controller::new(.., cfg: Config)` attaches: it validates and reads
  capability registers, changing nothing on the device.
  `Config::for_pci(PciKey, ..what configuration space lacks) -> Option<Self>`
  fills Linux's defaults (its table row, `Timeouts::LINUX`,
  `Retries::LINUX`); `None` when Linux's table would not bind. The caller
  writes `Config::for_pci(PciKey::read_from(&cfg))`.
* Configuration space is the caller's (`hw::PciConfig`, bound to one
  function); what Linux does to it at probe time is a `Controller` method
  taking `&impl PciConfig` (`hda::Controller::init_pci`,
  `e1000e::Controller::flush_desc_rings`).
* Quirks are resolved once at attach (`quirks_for` id → flags, `board_for`
  id → board) and never mutated; a quirk that selects a value becomes a
  field; a quirk that masks capabilities is a table; chip-version ladders
  are rows of a per-version info table. What the driver learns at run time
  is a separate `Detected` value, so configuration and observation never mix.
* Every bounded wait goes through `hw::wait` with a crate `Wait` label and a
  `Bound { limit, poll }` from `Config.timeouts` (`wait::bit`/`field` for a
  register field, `until` for a closure, `backoff` for a doubling interval,
  `Paced` for an awaited look). `?` turns the outcome into
  `Error::Timeout { waiting_for, timeout }` (with the last register value)
  or `Error::Gone` (an all-ones read).
* Errors are `hw::Error<Vocab>` from one `hw::errors!` table: `Timeout`,
  `Gone`, `Invalid(_)`, `Unsupported(_)`, `Device(_)` (spec-named faults:
  CFS, HCE, PxIS, command status). `Error::kind()` classifies every driver's
  errors the same way.
* `Error::live` turns an all-ones read into `Gone`, only for a register that
  cannot hold all ones. `Error::from_bus` turns a failure of the bus or
  provider below into the driver's own error and keeps `Gone`.
* A command ring with a response ring (NVMe admin, xHCI command/event, HDA
  CORB/RIRB) is a "command channel": a public synchronous producer/consumer
  pair that never waits (`submit_admin`/`poll_admin`, `submit_verb`/
  `poll_verb`, each fencing for itself), plus an `async fn` wrapper that
  submits, polls under one bound and matches the response; Linux's
  escalation ladder is a `Recovery` policy and an `Escalation` the caller
  sees.
* A host-produced descriptor ring with a tail register is a `hw::DescRing`;
  command slots are a `hw::TagSet`; rings with another geometry (xHCI TRB
  segments, virtqueues, CORB/RIRB) keep their own index type.
* A device with several register interfaces for one lifecycle (virtio's
  modern, legacy and MMIO transports) puts them behind a crate trait and
  keeps one `Controller<X: Transport>`.
* `State` implements `Staged` via `hw::staged!`; transitions go through
  `lifecycle::enter`, and `lib.rs` maps the shared stages (**attach**,
  **handoff**, **reset**, **configure**, **start**/**stop**, **recover**)
  to the device's verbs in its Lifecycle table.
* Fields of DMA'd spec structures are read through `hw::ByteSource`.
* `log!` messages carry no prefix: the sink adds `DEVICE`. A result Linux
  discards goes through `hw::ignore`, which reports `Event::Ignored`.

Every device model reads the same way too: `ModelConfig` + `config()`,
`inject(..)` for device-level faults, `vanish()` (a `sim::Presence`),
`Device::irq_asserted`/`asserted_vectors`, handlers over `cx: &mut Ctx`
with free-running state computed from `cx.now()`, `DwordRegs` for dword
files, `pci::ConfigBytes` for configuration space, and the driver's `regs`
for offsets.

## Execution model

The rule: **the driver never chooses the caller's concurrency.** It exposes
values that can live in different contexts, waits that end when the caller
says so, and sync primitives under every async convenience.

| Context | Owns | Calls | May wait / log |
|---------|------|-------|----------------|
| control | `Controller<M, D>`: configuration, lifecycle state, command channel | `async fn` over `H: Sleep + Diag` (+ `Barrier`) | yes |
| data | queue values (`IoQueuePair`, `TxQueue`, `Stream`, transfer rings) | sync, `B: Barrier` | no |
| irq | `IrqHandle<M>` (`Clone`; register handle + masks fixed at attach) | `take_irq(&self) -> Irq`: read and acknowledge, return plain data | no: it has no `hal`, so it cannot log |

* The owner applies an `Irq` with `ctrl.on_irq(irq)` or hands it to the
  queue that owns the completion. A long control operation never holds the
  value the IRQ or data path needs.
* **Sync primitives under async conveniences.** An operation that can last
  seconds and shares a value with concurrent work is a submit/poll pair or a
  state machine (`PortMachine::on_status`, bt-hci `Demux::push`, ipmi
  `step(now)`), and the `async fn` is a thin wrapper. An IPC-driven embedder
  uses the primitives and never holds a future across messages.
* **No forced executor.** A future is a value. `hw::exec::step` polls it
  once with a no-op waker; `hw::exec::Task` holds a pinned future and its
  output; with `Sleep::Delay = hw::time::Deadline` (`hal-baremetal`'s
  `PollingHal`) a sleeping driver yields instead of blocking. One loop with
  no executor, no alloc and no threads brings up several devices
  concurrently while doing other boot work; the `concurrent_bring_up` QEMU
  scenario gates that claim on both machines. An interrupt-driven embedder
  wakes a device's sleeping futures from its handler; an executor embedder
  names its own timer as `Sleep::Delay`.
* **Timer-shaped work returns a deadline** (the NIC `watchdog` returns
  `next: Instant` with its result) instead of sleeping; the caller
  schedules it.
* **`Send`.** Driver types hold no `Rc`, `Cell` or raw pointer, so they
  are `Send` iff the caller's `M`/`D`/`H` are; `Sleep::Delay` is a named
  type so a generic embedder can require it `Send`. Each family proves its
  control futures `Send` with `hw::testing::assert_send`. Futures borrow
  `&mut Controller` and `&H`: the borrow is the exclusion. A `'static`
  executor writes `async move { ctrl.enable(&hal).await?; Ok(ctrl) }`.
  The subsys async traits (`usb::HostController`, `i2c::I2c`,
  `bt_hci::Transport`) keep return-position `impl Future`; concrete
  instantiations get `Send` by auto-trait leakage.
* **Reclaim and placement.** Buffers come back with `into_buffers`;
  queues expose `state()`/`from_parts` (indices only, `DescRing::restore`),
  so control, data and irq values can live in different processes, each
  with its own `Mmio` mapping (which may be an IPC proxy).

## Observability

Instrumentation comes from wrapping the effect traits and from data the
drivers already have, never from per-driver code.

* **Adapters** (`base/probe`, `no_std`, no alloc): `Traced` (`Mmio`,
  `PortIo`), `TracedConfig` (`PciConfig`), `TracedDma`, `TracedHal` record
  every access, fence, DMA access and sync, sleep, event and log line into a
  caller `Sink` (`CellRing`, `LogSink`, or `sim`'s). Wrapping is a type
  change at the embedder's construction site; unwrapped, there is no code.
* **Events** from `hw`: `Event::Waited` (label, bound, elapsed, outcome,
  last value) at the end of every wait, `Event::Entered` at every lifecycle
  transition, `Event::Ignored` for every discarded result. They cost nothing
  unless `Diag::events_enabled()`; no event comes from a data path or IRQ
  path.
* **Data:** `regs!` maps give tracing register and field names and tell the
  fence auditor which registers never publish memory; `Timeouts` give each
  wait label its bound; `flags!` tables name quirks.
* **Analysers** are pure functions over a trace, in a test, a kernel debug
  shell or offline: `audit::fences` (a register write that may overtake a
  DMA write), `audit::sync` (bytes published without `sync_for_device`,
  device-written bytes read without `sync_for_cpu`; per buffer when the
  transport says what a doorbell publishes), `decode`, `metrics`, `query`.
* **Fault injection** at the effect boundary, against any device including
  real silicon: `Faulty`/`FaultyConfig` with `Removal`/`GoneAfter`,
  `Stuck`, `DropWrites`, `Flip`; `FaultyHal` with clock jumps and early
  sleeps. A model's `inject(..)` stays for faults only the device can
  express.

## Verification tiers

Each driver's README states which tier each component reaches.

| Tier | Means                                                             |
|------|-------------------------------------------------------------------|
| T0   | `#![forbid(unsafe_code)]`, clippy clean, builds for wasm32 and `*-unknown-none` |
| T1   | Property tests (proptest) against an executable model; Miri clean |
| T2   | Scenario tests against a device model derived from the spec, including fault injection; clean `probe` fence and sync audits; the surprise-removal sweep (`Removal` at every access of bring-up ends `Gone`, never a panic or hang) |
| T3   | Kani bounded proofs of pure functions (`#[cfg(kani)]` harnesses in `src/proofs.rs`) |
| T4   | Trace equivalence with Linux: the register access sequence for a scenario matches what the Linux driver emits against the same model |

Kani is not packaged in nixpkgs, so it has its own shell: run
`scripts/kani-setup.sh` once, then `scripts/kani.sh -p <crate>` (or
`scripts/check.sh` for the whole gate).

## Performance

The abstractions are the caller's own code after monomorphisation, and that
is a design property, checked rather than re-measured:

* `scripts/asm-check.sh` asserts a doorbell write is one store and a
  completion poll one load plus a compare;
* no driver function on the data path formats, logs, waits, allocates or
  takes a `Duration`; events and logs are gated off by default;
* `benches/` (against `NopHal`) compile in every gate; READMEs keep the
  numbers where they were measured.

## Simulation and wasm

`sim` provides a virtual clock, bus memory and the `Device` trait (handlers
over a `Ctx` that derefs to the bus and knows `now`). `Sim` implements the
effect traits and records everything as `probe` records, so the auditors,
decoders and queries run on simulated traces exactly as on captures from
hardware; `Sim::run_within` drives a future with a virtual-time hang guard.
A device model lives next to each driver. The same driver + model pair
builds to `wasm32-wasip1` and runs under `wasmtime` as a demonstration that
nothing in the stack assumes an OS.
