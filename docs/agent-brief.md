# Brief for a driver-crate author

You are building one crate family in this workspace. This file is the
standing instructions; your task message gives the scope. Work until the
scope is complete and the gate passes. Do not stop to ask questions; make
reasonable decisions and record them in the README. Do not run `git commit`.

## Read first, in this order

1. `CLAUDE.md` (binding rules and the shared shapes), `ARCHITECTURE.md`
   (layers, execution model, observability).
2. `docs/cohesion-pass-4.md` §2 (the decisions and why), then its Phase 2A
   notes (the `hw` API as built). Earlier passes are history.
3. `base/hw/README.md` and `base/probe/README.md` (the API tours), then
   `base/hw/src` and `base/sim/src` as needed.
4. The two existing crates closest to yours (named in your task), fully:
   `src/`, `tests/common/mod.rs`, `tests/audit.rs`, `benches/`,
   `README.md`, and the model. `drivers/timer/pit` is the smallest complete
   example; `drivers/storage/nvme` the largest.
5. `harness/scenarios/src/<closest>.rs` and `harness/scenarios/README.md`
   for a real integration.

## Tooling

Every cargo command runs inside `nix-shell -A shell --run '...'` from the
repo root (no python; use perl/sed or an editor). Iterate with
`scripts/check.sh --fast -p <crate>` (about 30 s; bare names work). Before
reporting run the full `scripts/check.sh` (about 5 min; Kani for every
crate in parallel), `scripts/qemu-run.sh` and `scripts/qemu-run-x86.sh`
(about 1 min each; per-run image directories, so concurrent runs are safe)
and `scripts/asm-check.sh`. Do not run benchmarks; they must compile.
Linux sources: `reference/linux/` (sparse; add paths with
`git -C reference/linux sparse-checkout add <path>`).

Process hygiene, because several authors share the machine:

* Never run two Kani invocations for the same crate concurrently.
* Stop only processes you started, by PID (never `pkill cbmc`/`pkill kani`).
* Don't wait with `while pgrep -f '<pattern>'`: the shell running the loop
  has the pattern in its own command line, so it never ends; wait on the
  PID or run the job in the background and take its completion.
* Use `git -c core.fsmonitor=false status` / `diff`; the fsmonitor has
  reported stale trees after mass moves.
* Other authors share the cargo target dir; a build waiting on the lock is
  normal. Scope checks with `-p` when another crate is mid-edit.

## Deliverables (the shape every crate has)

- `drivers/<class>/<dev>/` (package `halos-<dev>`, `[lib] name = "<dev>"`,
  `[package.metadata.drivers] role = "driver"`), depending only on `hw`,
  `spec` crates, its family and the subsys it plugs into:
  - `lib.rs`: `pub const DEVICE: &str = "<dev>";`, the shared headings
    (Layers, Who owns what, Concurrency contract, Lifecycle table, Wiring
    it into a kernel), `#[cfg(kani)] mod proofs;`.
  - `regs.rs`: a `hw::regs!` map with Linux's names (`unordered` on
    registers that never publish memory).
  - `wire/`: pure codecs with proptests (and Kani where bounded).
  - `error.rs`: one `hw::errors!` table (`Wait`, `Invalid`, `Unsupported`,
    `Fault`).
  - `ctrl.rs`: `Controller::new(.., Config)` touching nothing;
    `Config::for_pci(PciKey, ..) -> Option<Self>`; `Timeouts` (`Bound`s and
    fixed `Duration`s, `const LINUX`); `Retries` if Linux retries;
    `State` with `hw::staged!` and `lifecycle::enter`; `irq_handle()` /
    `take_irq` / `on_irq` if the device interrupts; `into_buffers` for
    every value holding a `DmaBuffer`.
  - Waits only through `hw::wait::{bit, field, until, backoff, Paced}` with
    a label and a `Bound`; results Linux ignores through `hw::ignore`.
  - `quirks.rs`: `flags!` sets and `const` tables keyed on `PciKey`,
    resolved once; run-time findings in a `Detected` value.
  - `proofs.rs`: Kani harnesses; run them.
  - `tests/`: scenarios against the model incl. fault injection and
    property tests; `tests/audit.rs` with `probe::audit::{fences, sync}`
    clean over bring-up and the data path, and the surprise-removal sweep
    (`probe::Faulty` + `probe::fault::Removal` at every access index, under
    `Sim::run_within`); a `Send` test of the main control futures over
    `NopHal` + `hw::testing::{ZeroMmio, ZeroConfig}` + `HostDma`.
  - `benches/` (`NopHal` + `ArrayMmio` + `HostDma`).
  - `README.md`: Scope, Linux files covered, Layout and ownership,
    Verification tier table with actual counts, control-future sizes,
    benchmark numbers where available, Integrating, Known gaps.
- `drivers/<class>/<dev>/model/` (`halos-<dev>-model`, role `model`,
  `model-of = "halos-<dev>"`): a `sim::Device` per the model conventions in
  CLAUDE.md, importing the driver's `regs`, plus
  `examples/<dev>_wasm_demo.rs` that builds for `wasm32-wasip1` and runs
  under `wasmtime`.
- A QEMU scenario when QEMU emulates the device: `harness/scenarios/src/<dev>.rs`
  behind a `qemu-scenarios` feature `<dev>`, enabled in whichever boot
  crate (and `scripts/qemu-run*.sh` feature list) runs it. Several authors
  work concurrently: re-read `harness/scenarios/src/lib.rs`, the boot
  crates' `Cargo.toml` and the `qemu-run*.sh` feature lists immediately
  before each edit, make one-line additions only, never reorder or reformat
  them, and do not touch other scenario files or the boot crates' cores
  unless your task says you own them. Poll-only unless your task says
  interrupts are available.
- Root `README.md`: one table row per crate (model in the same row).
- Root `Cargo.toml`: the member list is explicit. Add your crate and its
  model, one line each in its layer group, plus `[workspace.dependencies]`
  keys, as soon as each has a `Cargo.toml` and a `src/lib.rs`, and keep it
  loadable from then on. A registered crate that fails to load stops every
  author's cargo, so never leave one half-written.

## Non-negotiables

`#![no_std]`, `#![forbid(unsafe_code)]`; dependency edges only as D2
allows (never driver → driver; `scripts/crates.sh deps` checks); no
alloc/locks/atomics/`Cell`; fences and `sync_for_*` are the driver's; every
nontrivial sequence cites the spec section or Linux function; carve by
ownership (no god struct, no ported `struct xxx_hw`/ops tables/flag words);
every tunable in `Config` (no literal retry loops or sleeps); no
`quirks |=` after attach; no errno or string errors; no instrumentation
code in drivers (if `probe` cannot see something, propose an `hw::Event` or
a register-map attribute); `hw`/`probe`/`sim` changes additive only and
listed in your report.

## Final report

What is implemented; API shape and ownership (which values live in which
context); the dependency edges the crate introduced; verification per
component (test counts, Kani harness count, Miri, wasm, audit and removal
sweep results, QEMU PASS lines); control-future sizes; `hw`/`probe`/`sim`
changes and any new `hw::Event` or register-map attribute; known gaps;
anything the next author must know.
