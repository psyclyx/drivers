# Brief for a driver-crate author

You are building one crate family in this workspace. This file is the
standing instructions; your task message gives the scope. Work until the
scope is complete and the gate passes. Do not stop to ask questions; make
reasonable decisions and record them in the README. Do not run `git commit`.

## Read first, in this order

1. `CLAUDE.md` (binding rules and conventions), `ARCHITECTURE.md`.
2. `docs/cohesion-pass-3.md` "Conventions" section, then skim passes 1–2.
3. All of `base/hw/src` and `base/sim/src`.
4. The two existing crates closest to yours (named in your task), fully:
   `src/`, `tests/common/mod.rs`, `benches/`, `README.md`, and the model.
5. `harness/boot-qemu/src/scenarios/<closest>.rs` for a real integration.

## Tooling

Every cargo command runs inside `nix-shell -A shell --run '...'` from the
repo root. Iterate with `scripts/check.sh --fast -p <crate>` (about 30 s).
Before reporting run the full `scripts/check.sh` (about 5 min; runs Kani for
every crate in parallel) and `scripts/qemu-run.sh` (about 1 min). Never run
two Kani invocations for the same crate concurrently. Stop only processes you
started, by PID (never `pkill cbmc`/`pkill kani`). Don't wait on a process
with `while pgrep -f '<pattern>'`: the shell running the loop has the pattern
in its own command line, so the loop never ends; wait on the PID or run the
job in the background and take its completion. `scripts/asm-check.sh`
checks codegen probes. Linux sources: `reference/linux/` (sparse; add paths
with `git -C reference/linux sparse-checkout add <path>`).

## Deliverables (the shape every crate has)

- `drivers/<class>/<dev>/` (package `pure-<dev>`, lib `<dev>`): `regs.rs`,
  `wire/` (pure codecs with proptests), data path (sync, `#[inline]`),
  control path (`async`, `wait_bit`), `ctrl.rs` with
  `Controller::new(.., Config)`, `Config::for_pci`/`for_pci_config`,
  `Timeouts::LINUX`, `quirks.rs` (Linux tables as `const`, `flags!`),
  `error.rs` per the shared shape, `proofs.rs` (Kani; run them), `lib.rs`
  docs with the shared headings and the Lifecycle table, `tests/` (scenario
  tests against the model incl. fault injection, property tests),
  `benches/` (`NopHal` + `ArrayMmio` + `HostDma`), `README.md` (Scope, Linux
  files covered, Layout and ownership, Verification tier table with actual
  counts, Performance numbers, Integrating, Known gaps).
- `drivers/<class>/<dev>/model/` (`pure-<dev>-model`): `sim::Device` model per
  the model conventions, `examples/<dev>_wasm_demo.rs` that builds for
  `wasm32-wasip1` and runs under `wasmtime`.
- A `boot-qemu` scenario when QEMU emulates the device:
  `harness/boot-qemu/src/scenarios/<dev>.rs` behind a cargo feature `<dev>`.
  Several authors work concurrently: re-read `scenarios/mod.rs`,
  `harness/boot-qemu/Cargo.toml` and `scripts/qemu-run.sh` immediately
  before each edit, make one-line additions only, never reorder or
  reformat them, and do not touch other scenario files or the boot-qemu core
  (`boot.rs`, `pci.rs`, `dma.rs`, `hal.rs`, `runner.rs`) unless your task
  says you own it. Poll-only unless your task says interrupts are available.
- Root `README.md`: add one table row per crate (one-line edit).
- Root `Cargo.toml`: the workspace member list is explicit, not a glob. Add
  your crate (and its model) there, one line each in its layer group, plus its
  `[workspace.dependencies]` entry, as soon as it has a `Cargo.toml` (with
  `[lib] name` and `[package.metadata.drivers] role`) and a `src/lib.rs`, and
  keep it loadable from then on (a lib.rs that only declares modules is fine).
  A directory that is not registered is ignored; a registered crate that fails
  to load stops every author's cargo, so never leave one half-written.

## Non-negotiables

`#![no_std]`, `#![forbid(unsafe_code)]`, no deps beyond `pure-hw`, no
alloc/locks/atomics/`Cell`; fences are the driver's; every nontrivial
sequence cites the spec section or Linux function; carve by ownership (no
god struct); `pure-hw`/`pure-sim` changes additive only and listed in your
report; data path measured, with the number in the README.

## Final report

What is implemented; API shape and ownership; verification per component
(test counts, Kani harness count, Miri, wasm, QEMU); bench numbers;
`pure-hw`/`pure-sim` changes; QEMU output; known gaps; anything the next
author or the cohesion pass must know.
