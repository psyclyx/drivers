# drivers

Pure, verified, high-performance Rust reimplementations of Linux device
drivers, written so any kernel (or a wasm host) can embed them. Read
`ARCHITECTURE.md` first; it is the contract. This file is the working guide.

## Commands

All tooling comes from the Nix shell; prefix commands with
`nix-shell -A shell --run '...'` (or let direnv load it). `-p` takes the
bare name (`nvme`, `bt-hci`) or the package name (`halos-nvme`).

```
scripts/check.sh --fast -p <crate>           # iterate: fmt, deps, clippy, tests, wasm32 + bare targets for one crate and its models (~30 s)
scripts/check.sh                             # the gate: + docs and Kani for every no_std crate (~20 min cold on 16 cores, minutes once proofs are cached)
scripts/qemu-run.sh                          # aarch64 bare-metal scenarios against QEMU (~1 min)
scripts/qemu-run-x86.sh                      # x86_64 (q35) scenarios (~1 min)
scripts/asm-check.sh                         # codegen probes: a doorbell is one store
scripts/kani.sh -p <crate>                   # Kani proofs (after scripts/kani-setup.sh once)
scripts/crates.sh deps                       # D2 dependency rules (part of check.sh)
scripts/halos.sh                             # after adding a crate or feature: regenerate halos/ (halos::pure::drivers)
miri test -p <crate>                         # nightly Miri (wrapper script)
cargo fmt --all && treefmt                   # before committing
```

Benchmarks compile as part of clippy `--all-targets`; nobody runs them as
part of a change. Performance is a design property (allocation-free,
branch-light, inlined data paths, proved by `asm-check`), not a number
re-measured per edit.

## Rules for driver crates

- `#![no_std]`, `#![forbid(unsafe_code)]`. Dependencies only as
  ARCHITECTURE.md's layer rules allow: `hw`, `spec` crates, the crate's
  family crate, the subsys it plugs into; never another driver. Each
  `Cargo.toml` declares `[package.metadata.drivers] role`; `scripts/crates.sh
  deps` enforces the edges. Dev-dependencies (`proptest`, `criterion`,
  `sim`, `probe`, models) are fine.
- No `alloc`, no `static mut`, no atomics, no `Cell`/`RefCell`, no locks.
  If you think you need one, the state is split wrong: find the value the
  caller should own.
- Effects take the narrowest bound: generic over `M: Mmio` and
  `D: DmaBuffer` (never through the `Hal`); data path `B: Barrier`; a wait
  `H: Sleep + Diag`; `H: Hal` (the blanket alias of `Sleep + Barrier +
  Diag`) only where a method waits *and* publishes memory; the IRQ entry
  takes no `hal` at all.
- Data path: sync, `#[inline]`, no waiting, no formatting, no `Duration`.
- Control path: `async fn`, only `Sleep::sleep` yields. Every wait is
  labelled and bounded: `hw::wait::bit`/`field` (one register field; all
  ones is `Gone`), `wait::until` (a probe closure), `wait::backoff` (a
  doubling interval), or a `wait::Paced` loop when the look is itself
  awaited (an MDIO read, an SD command, a codec verb). Each takes a crate
  `Wait` label and a `Bound`, and its error converts with `?`. Never a
  hand-written sleep loop. Configuration space is waited on through
  `hw::pci::ConfigMmio`.
- Tunables are `Config`: `Timeouts` (in `ctrl.rs`; `Bound` for a polled
  wait, `Duration` for a fixed delay, `const LINUX`, no `Default`), retry
  counts in `Retries` (`Retries::LINUX`), fixed capacities as const
  generics the caller picks, Linux's escalation ladders as a `Recovery`
  policy plus an `Escalation` value returned to the caller. Bounds computed
  from device registers are pure functions beside `Timeouts`.
- Shared shapes, so a reader of one driver can read the next:
  - `Controller::new(.., cfg: Config)` touches nothing.
    `Config::for_pci(PciKey, ..) -> Option<Self>` fills Linux's defaults
    (callers write `Config::for_pci(PciKey::read_from(&cfg))`); anything
    Linux does to configuration space at probe is a `Controller` method
    taking `&impl PciConfig` (`init_pci`, `flush_desc_rings`).
  - Errors are one `hw::errors!` table (`Wait`, `Invalid`, `Unsupported`,
    `Fault`) giving `hw::Error<Vocab>`: `Timeout { waiting_for, timeout }`,
    `Gone`, `Invalid(_)`, `Unsupported(_)`, `Device(_)`; `kind()` classifies
    any driver's error. No errno, no `&'static str` errors.
  - Registers come from a `hw::regs!` map (names and bit positions match
    Linux's `#define`s; `unordered` marks registers that never publish
    memory); the model imports the same `regs`.
  - Interrupts: `irq_handle()` returns an `IrqHandle` (register handle +
    masks, `Clone`); `take_irq(&self) -> Irq` reads and acknowledges and
    returns plain data; the owner applies it with `on_irq(irq)` or hands
    it to the queue that owns the completion.
  - Long operations sharing a value with concurrent work are a sync
    submit/poll pair (NVMe admin, HDA verbs, USB port machine, bt-hci
    `Demux`) with the `async fn` as a thin wrapper.
  - Every value that takes a `DmaBuffer` by value gives it back with
    `into_buffers(self)` (or `into_buffer`); queues expose `state()` /
    `from_parts(buffers, state)` where their state is only indices
    (`DescRing::restore`).
  - Quirks: a `hw::flags!` set keyed on `PciKey` (`quirks_for` id → flags,
    `board_for` id → board), resolved once at attach and never mutated;
    what the driver discovers at run time goes in a separate `Detected`
    value. Chip-version ladders are rows of a per-version info table.
  - Lifecycle: `State` gets `hw::staged!` (variant → shared `Stage`), every
    transition goes through `lifecycle::enter`; `lib.rs` has the
    "Lifecycle" table (attach / handoff / reset / configure / start / stop
    / recover) and the same headings as the other drivers.
  - `log!(hal, Level, ..)` with no prefix: `lib.rs` declares `pub const
    DEVICE: &str = "<dir name>";` and the sink prefixes. A result Linux
    ignores goes through `hw::ignore(hal, Wait::X, r)` (with its `// linux:`
    citation), never `let _ =`.
  - Payload arrives as `hw::Segment`s; a host-produced ring with a tail
    register is a `hw::DescRing`; command slots are a `hw::TagSet`;
    DMA'd spec structures are read through `hw::ByteSource`; a device with
    several register interfaces puts them behind a crate trait and keeps
    one `Controller<X: Transport>`.
- Fences are the driver's job. A method that hands memory to the device
  (doorbell, cycle-bit flip, descriptor publish) issues `Fence::DmaWrite`
  itself; a method that reads device-written memory issues `Fence::DmaRead`
  after the ownership check, with `DmaBuffer::sync_for_*` around those
  accesses. The caller never has to remember a barrier.
- Instrumentation is the caller's: never add tracing, counters or debug
  logging to a driver. If `probe` cannot see something, add an
  `hw::Event` or a register-map attribute.
- Register names and bit positions come from the spec and match the Linux
  `#define`s. Cite the Linux file and function you derived a sequence or
  quirk from in a doc comment (`// linux: nvme_pci_enable()`).
- Do not port Linux structure. `struct nvme_dev` with 40 fields and a
  workqueue is not a design; it is the residue of one. Carve by ownership
  and concurrency domain.
- Every pure function (encode/decode, index math, size computation) gets a
  proptest against a model and, where the input is bounded, a `#[cfg(kani)]`
  harness in `src/proofs.rs` (`#[cfg(kani)] mod proofs;` in lib.rs). Bound
  symbolic widths *before* doing arithmetic on them in `kani::assume`, and
  give loops an explicit `#[kani::unwind(n)]`. Harnesses move with the code
  they prove; the count never drops.
- Every driver crate has a README stating: scope, the Linux files it
  covers, verification tier per component, the sizes of its main control
  futures, benchmark numbers where available, known gaps.

## Tests and models

- Every driver has `tests/audit.rs`: its main bring-up (and data path) run
  over the model with `probe::audit::fences` and `probe::audit::sync`
  against its `regs!` map, asserting no findings; and a surprise-removal
  sweep: `probe::Faulty` with a `probe::fault::Removal` at every access
  index of bring-up, under `Sim::run_within`, which must end `Gone` (or
  `Ok` having lost no reads), never panic or hang. A finding is fixed in
  the driver with the test as its regression.
- Each family checks its main control futures are `Send` with
  `hw::testing::assert_send` over `NopHal`, `hw::testing::ZeroMmio` /
  `ZeroConfig` and `HostDma` (never `ArrayMmio`: it is `Cell`-based).
- Benches and unit tests use `hw::NopHal` with `ArrayMmio`/`HostDma`, never
  a private no-op `Hal` or register stub.
- Models: `ModelConfig` + `config()`, `inject(..)` for device-level faults,
  `vanish()` (through `sim::Presence`), `Device::asserted_vectors` when the
  model emulates MSI-X, `sim::regfile::DwordRegs` for a dword register file,
  `sim::pci::ConfigBytes` for configuration space; handlers take
  `cx: &mut Ctx` and free-running counters read `cx.now()`. A model decodes
  with the driver's `regs`/`wire` but writes its behaviour independently.
  Spec-level targets come from the spec crate's model (`scsi-model`).
- Tests use `probe::query` (re-exported as `sim::trace`) for trace
  assertions, never hand-matched `Access` values; `sim.events()` lists
  every wait, transition and ignored result. `tests/common/mod.rs` keeps
  `world`/`world_with`/`bring_up` and exactly one `fast()` `Timeouts`.

## Working in this repo

- Layout: `base/` (`hw`, `probe`, `sim`), `spec/`, `subsys/`,
  `drivers/<class>/<dev>/` with the model in `model/`, `harness/`. The
  layer table in ARCHITECTURE.md decides where shared code lives: the
  lowest layer whose charter it fits.
- Reference Linux sources live in `reference/linux/` (sparse, gitignored).
  Add paths with `git -C reference/linux sparse-checkout add <path>`.
- The workspace member list in the root `Cargo.toml` is explicit. Register a
  new crate (and its model, and its `[workspace.dependencies]` key) as soon
  as it loads, keep it loadable, and never leave a registered crate without
  a `lib.rs`.
- `hw`, `probe` and `sim` are shared. Changes must be additive and small,
  keep every crate building, and be described in your final report. Prefer
  a new module or method over altering an existing trait's signature. When
  a driver needs an abstraction a second family will also need, lift it
  into the lowest fitting layer with tests (and proofs).
- Iterate with `scripts/check.sh --fast -p <crate>`; run the full
  `scripts/check.sh` and both QEMU scripts once before declaring anything
  done. Never run two Kani invocations for the same crate at once. Stop
  only processes you started, by PID.
