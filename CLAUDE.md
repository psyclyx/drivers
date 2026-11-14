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
scripts/check.sh                             # the whole gate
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
  `pure_hw::wait::wait_for` measured on `Hal::now`.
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
- `pure-hw` is shared. Changes to it must be additive and small, keep every
  crate building, and be described in your final report. Prefer adding a new
  module over altering an existing trait's signature.
- Refactor as you go: when a driver needs an abstraction a second driver will
  also need, lift it into `pure-hw` with tests.
- Run the full gate before declaring anything done: tests, clippy, both
  bare-metal targets, fmt.
