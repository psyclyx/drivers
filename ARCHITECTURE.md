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

* `Controller::new(..)` attaches: it reads capability registers and
  validates the caller's configuration, changing nothing on the device.
* `quirks.rs` declares its flag set with `pure_hw::flags!` (bit numbers
  identical to Linux's) and keys its lookup on `pure_hw::PciId`.
* Every bounded control-path wait takes its bound from a `Timeouts` value
  whose `LINUX` constant holds Linux's numbers (bounds derived from device
  registers are pure functions next to it); tests shorten it, kernels do not.
* Fields of DMA'd spec structures are read through `pure_hw::ByteSource`,
  so the same accessor runs over a `DmaBuffer` and over a `&[u8]`.
* Diagnostics go through `log!` with the crate name as prefix (`"nvme: "`,
  `"xhci: "`).
* The bench and unit tests measure against `pure_hw::NopHal` with
  `ArrayMmio` and `HostDma`; no crate writes its own no-op `Hal`.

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
