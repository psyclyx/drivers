# drivers

Pure, verified, high-performance Rust reimplementations of Linux device
drivers, written so any kernel (or a wasm host) can embed them. Read
`ARCHITECTURE.md` first; it is the contract. This file is the working guide.

## Commands

All tooling comes from the Nix shell; prefix commands with
`nix-shell -A shell --run '...'` (or let direnv load it).

```
cargo test --workspace                       # tests + doctests
cargo clippy --workspace --all-targets       # must be warning-free
cargo build -p <crate> --target wasm32-unknown-unknown   # driver crates must build
cargo build -p <crate> --target x86_64-unknown-none       # ... and here
cargo bench -p <crate>                       # data-path benchmarks
miri test -p <crate>                         # nightly Miri (wrapper script)
scripts/kani.sh -p <crate>                   # Kani proofs (after scripts/kani-setup.sh once)
scripts/check.sh --fast -p <crate>           # iterate: fmt, clippy, tests, targets for one crate (~30 s)
scripts/check.sh                             # the whole gate incl. docs and parallel Kani (~5 min)
scripts/qemu-run.sh                          # bare-metal scenarios against QEMU (~1 min)
cargo fmt --all && treefmt                   # before committing
```

## Rules for driver crates

- `#![no_std]`, `#![forbid(unsafe_code)]`, zero dependencies beyond `pure-hw`.
  Dev-dependencies (`proptest`, `criterion`, `pure-sim`, the model crate) are fine.
- No `alloc`, no `static mut`, no atomics, no `Cell`/`RefCell`, no locks.
  If you think you need one, the state is split wrong: find the value the
  caller should own.
- Data path: sync, `#[inline]`, no waiting, no formatting, no `Duration`.
- Control path: `async fn`, only `Hal::sleep` yields, timeouts via
  `pure_hw::wait::wait_bit`/`wait_field` (one register field) or `wait_for`
  (anything else), measured on `Hal::now`. Every static bound and fixed
  delay lives in a `Timeouts` struct with a `LINUX` constant, carried in
  `Config.timeouts` (bound `x`, poll interval `x_poll`); bounds computed
  from device registers are pure functions beside it.
- Shared shapes, so a reader of one driver can read the next: the
  constructor is `Controller::new(.., cfg: Config)` and touches nothing;
  `Config::for_pci(<Linux's table key>)` fills Linux's defaults and
  `Config::for_pci_config(&impl PciConfig, ..)` reads the key from
  configuration space; anything Linux does to configuration space at probe
  is a `Controller` method taking `&impl PciConfig` (`init_pci`,
  `flush_desc_rings`); the quirk set is a `pure_hw::flags!` type keyed on
  `pure_hw::PciId` (`pci_quirks` for id → flags tables, `board_for` for id →
  board tables); payload arrives as `pure_hw::Segment`s; a host-produced ring
  with a tail register is a `pure_hw::DescRing`; a device with several
  register interfaces puts them behind a crate trait and keeps one
  `Controller<X: Transport>`; a command ring with a response ring follows
  the "command channel" shape in ARCHITECTURE.md; the error enum has
  `Timeout { waiting_for: Wait, .. }`, `ControllerGone`, `Invalid(Invalid)`,
  `Unsupported`; `lib.rs` has a "Lifecycle" table (attach / handoff / reset /
  configure / start / stop / recover) and the same headings as the other
  five; DMA'd spec structures are read through `pure_hw::ByteSource`; `log!`
  messages start with the crate name (`"nvme: "`, `"xhci: "`); benches and
  unit tests use `pure_hw::NopHal` with `ArrayMmio`/`HostDma`, never a
  private no-op `Hal`.
- Device models: `ModelConfig` + `config()`, `inject(..)`, `vanish()`,
  `Device::asserted_vectors` when the model emulates MSI-X, and
  `pure_sim::regfile::DwordRegs` under `Device` for a dword register file;
  the model decodes with the driver's `wire` module but writes its
  behaviour independently. Tests use `pure_sim::trace::*` for trace
  assertions and `pure_sim::pci::ConfigBytes` for a configuration space;
  `tests/common/mod.rs` keeps `world`/`world_with`/`bring_up`.
- Fences are the driver's job. A method that hands memory to the device
  (doorbell, cycle-bit flip, descriptor publish) takes `hal: &H` and issues
  `Fence::DmaWrite` itself; a method that reads device-written memory issues
  `Fence::DmaRead` after the ownership check. Call `DmaBuffer::sync_for_*`
  around those accesses. The caller never has to remember a barrier.
- Register names and bit positions come from the spec and match the Linux
  `#define`s so a reader can cross-reference. Cite the Linux file and function
  you derived a sequence or quirk from in a doc comment (`// linux: nvme_pci_enable()`).
- Do not port Linux structure. `struct nvme_dev` with 40 fields and a
  workqueue is not a design; it is the residue of one. Carve by ownership
  and concurrency domain.
- Every pure function (encode/decode, index math, size computation) gets a
  proptest against a model and, where the input is bounded, a `#[cfg(kani)]`
  proof harness in `src/proofs.rs` (declare `#[cfg(kani)] mod proofs;` in
  lib.rs). Run them with `scripts/kani.sh -p <crate>`; `pure-hw/src/proofs.rs`
  shows the style. Bound symbolic widths *before* doing arithmetic on them in
  `kani::assume`, and give loops an explicit `#[kani::unwind(n)]`.
- Every driver crate has a README stating: scope, what Linux files it covers,
  verification tier per component, benchmark numbers, known gaps.

## Working in this repo

- Reference Linux sources live in `reference/linux/` (sparse, gitignored).
  Add paths with `git -C reference/linux sparse-checkout add <path>`.
- The workspace member list in the root `Cargo.toml` is explicit. Register a
  new crate (and its model) there as soon as it loads, keep it loadable, and
  never leave a registered crate without a `lib.rs`.
- `pure-hw` is shared. Changes to it must be additive and small, keep every
  crate building, and be described in your final report. Prefer adding a new
  module over altering an existing trait's signature.
- Refactor as you go: when a driver needs an abstraction a second driver will
  also need, lift it into `pure-hw` with tests.
- Iterate with `scripts/check.sh --fast -p <crate>`; run the full
  `scripts/check.sh` and `scripts/qemu-run.sh` once before declaring anything
  done. Never run two Kani invocations for the same crate at once.
