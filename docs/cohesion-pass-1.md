# Cohesion pass 1

`pure-nvme` and `pure-xhci` were written concurrently against `pure-hw`. This
is the inventory of where they invented the same thing twice or shaped the
same thing differently, with the decision taken for each. Line numbers are
from the tree at commit `4e4e83c` (before this pass).

Legend: **lift** = moved into `pure-hw`; **unify** = made consistent in place;
**leave** = deliberately kept as is, with the reason.

## 1. Duplicated concepts

| # | Finding | Evidence | Decision |
|---|---------|----------|----------|
| 1.1 | PCI vendor/device id type exists in nvme only; xhci passes two `u16`s. | `pure-nvme/src/quirks.rs:168` `PciId { vendor, device }`; `pure-xhci/src/quirks.rs:360` `pci_quirks(vendor_id, device_id, revision, hci_version)`; `boot-qemu/src/scenarios/xhci.rs:97`. | **lift** `pure_hw::pci::PciId`. nvme re-exports it; xhci `pci_quirks(id: PciId, revision, hci_version)`. A NIC or AHCI driver keys its quirk table on the same pair. |
| 1.2 | Quirk bitset newtype written twice with different method names: nvme `Quirks(u32)` with `contains/intersects/with/without/is_empty`, `ALL` table and a Debug that lists names; xhci `Quirks(u64)` with `has/any/with`, derived Debug (prints a number). | `pure-nvme/src/quirks.rs:26-160`; `pure-xhci/src/quirks.rs:19-214`; the printed form reaches users via `log!`/`println!` (`boot-qemu/src/scenarios/xhci.rs:102`). | **lift** a `pure_hw::flags!` macro generating the newtype, named consts, `ALL`, `NONE`, `contains/intersects/with/without/is_empty`, `BitOr`, and a name-listing `Debug`. Both drivers declare `Quirks` with it; xhci call sites renamed `has`→`contains`, `any`→`intersects`. |
| 1.3 | Quirk *lookup* shape differs: nvme is a table of rows with first-match-wins; xhci is a `const fn` if-chain. | `quirks.rs` in both. | **leave**. Each mirrors the Linux source it was derived from (`nvme_id_table` is a table; `xhci_pci_quirks()` is an if-chain), which is the point of the crates. |
| 1.4 | Controller lifecycle state: nvme has `State {New, Disabled, Ready, ShutDown, Failed}` + `Health`; xhci has no cached state and reads `USBSTS` each time. | `pure-nvme/src/ctrl.rs:105-130`; `pure-xhci/src/ctrl.rs:140-153`. | **leave**. NVMe admin commands are legal only in `Ready` and the controller owns the admin queue, so the state is real driver state; xHCI's `Controller` is immutable after construction and the hardware state (HCH/CNR/HCE) is authoritative. Documented in both lib.rs under the same heading. |
| 1.5 | "Issue a command and await its completion with timeout": nvme `admin_command` polls its own CQ; xhci `command` polls a caller-supplied mailbox closure. Both are `wait_for` with an `Option<Result>` probe. | `pure-nvme/src/ctrl.rs:648-732`; `pure-xhci/src/ctrl.rs:623-668`. | **leave** the two shapes (the completion source differs because the ownership model differs: NVMe's admin CQ is private to the control path, xHCI's event ring is shared with every slot). `wait_for` is already the single waiting primitive in both. |
| 1.6 | Doorbell + fence contract differs: nvme fences inside `SubmissionQueue::ring_doorbell(hal, ..)`; xhci `Doorbells::ring` cannot fence and every caller must remember `hal.fence(DmaWrite)` first. Worse, `TrbRing::commit` flips the first TRB's cycle bit with no fence before it (Linux `giveback_first_trb` has `wmb()`), and `TrbRing::write_trb` writes the control dword without a fence (Linux `queue_trb` has `wmb()` before `field[3]`). xhci also never calls `DmaBuffer::sync_for_device/sync_for_cpu` on ring memory; nvme does. | `pure-nvme/src/queue.rs:166-172`; `pure-xhci/src/xfer.rs:987-1000`, `ring.rs:355-362`, `ring.rs:414-419`; `grep sync_for crates/pure-xhci/src` = 3 hits, all in `mem.rs`. | **unify** on nvme's rule: *the driver issues the fence; the caller never has to*. `TrbRing` TRB writes take `hal`, `sync_for_device` and fence before the control dword; `commit` fences before the cycle flip; `Doorbells::ring(hal, ..)`/`ring_command(hal)` fence then store; `EventRing` reads `sync_for_cpu`. `queue_bulk`/`queue_control`/`cancel`/`CommandRing::submit` gain a `hal` parameter. This is a behaviour fix on weakly ordered hosts; zero cost on the bench `Hal` (fences inline to nothing). |
| 1.7 | Completion matching by identifier: nvme cid, xhci `CommandToken` (slot index + address) and `token: u32` for TDs. | `pure-nvme/src/ctrl.rs:737-778`; `pure-xhci/src/ctrl.rs:1058-1151`. | **leave**. Different devices identify completions differently (NVMe by host-chosen cid, xHCI by TRB pointer). |
| 1.8 | Register-block discovery via `Window`: xhci uses it for op/rt/db/port/interrupter blocks; nvme has a flat BAR and uses `Reg` consts. | `pure-xhci/src/ctrl.rs:250-277`. | **leave**; NVMe genuinely has one flat block. |
| 1.9 | Byte-source abstraction: nvme `wire::bytes::{ByteSource, DmaBytes}` reads identify fields from a `DmaBuffer` or `&[u8]` without copying 4 KiB. xhci has none (contexts are 32 bytes and copied whole). | `pure-nvme/src/wire/bytes.rs`. | **lift** `pure_hw::bytes::{ByteSource, DmaBytes}`. It is substrate-level (a view of bytes by offset, implemented for slices, arrays and `DmaBuffer`), and AHCI identify (512 B) or any descriptor-blob reader needs exactly it. `pure_nvme::wire::bytes` keeps `trim_ascii` and re-exports the trait. |
| 1.10 | Timeout tables: xhci has `Timeouts { .. }` with `Timeouts::LINUX` and `Controller::set_timeouts`; nvme has loose `pub const`s (`ADMIN_TIMEOUT`, `READY_POLL_INTERVAL`, `ADMIN_POLL_INTERVAL`, `FATAL_CHECK_INTERVAL`, `SHUTDOWN_TIMEOUT_*`) plus `Config.admin_timeout`. | `pure-xhci/src/ctrl.rs:44-110`; `pure-nvme/src/ctrl.rs:50-72`, `Config.admin_timeout` at `ctrl.rs:153`. | **unify**: nvme gets `ctrl::Timeouts` with `Timeouts::LINUX`, carried in `Config.timeouts`. Values that come from device registers (`CAP.TO`, `RTD3E`) stay as the pure functions `ready_timeout`/`Timeouts::shutdown`. |
| 1.11 | Interrupt mask/unmask: nvme `io::mask_vector`/`unmask_vector` free fns *and* `Controller::mask_vector`/`unmask_vector` wrappers; xhci `Interrupter::enable/disable`. | `pure-nvme/src/io.rs:297-305`, `ctrl.rs:1136-1142`. | **leave**. Device-specific registers (INTMS/INTMC vs IMAN). The nvme double surface is small and both are reachable from the contexts that need them (IRQ handler holds the pair's regs; control task holds the controller). |
| 1.12 | Error shapes: nvme `Error::Timeout { waiting_for: Wait, timeout }`, `ControllerFatal { csts }`, `Command { opcode, status }`, `UnexpectedCompletion` (**never constructed**); xhci `Error::Timeout(Timeout)`, `ControllerError`, `Command(code)`, `UnmatchedEvent`, `CommandMismatch`. xhci `command()` returns `NotHalted` when the controller *is* halted. | `pure-nvme/src/error.rs:44-50` (dead variant); `pure-xhci/src/ctrl.rs:628-631`. | **unify** the shared part: both wrap `pure_hw::Timeout`, both have `ControllerGone`. Remove nvme's dead `UnexpectedCompletion` (the data path reports `is_desynced()` instead, by design). Add xhci `Error::Halted` and return it from `command()`. Device-fault vocabulary (`ControllerFatal`/CFS vs `ControllerError`/HCE) stays spec-named. |
| 1.13 | `log!` message prefixes: nvme `"nvme: ..."`; xhci mixes `"xHCI ..."` and `"xHCI: ..."`. | `grep log! crates/pure-*/src`. | **unify**: `"<crate>: "` lowercase, i.e. `"xhci: "`. Recorded in CLAUDE.md. |
| 1.14 | No-op `Hal` for benches/tests written three times: nvme bench `BenchHal`, xhci bench `NopHal` **plus its own `ArrayMmio` and `SharedDma`** (duplicating `pure_hw::ArrayMmio`), nvme `queue.rs` test `TestHal`. | `pure-nvme/benches/io.rs:25-45`; `pure-xhci/benches/datapath.rs:36-140`; `pure-nvme/src/queue.rs:319-335`. | **lift** `pure_hw::hal::NopHal<M, D>`. Both benches use it with `pure_hw::ArrayMmio` and `HostDma`; the xhci bench's private `ArrayMmio`/`SharedDma` go away (an `Interrupter::ring_mut()`/`EventRing::buffer_mut()` accessor lets the bench play the controller, as nvme's `cq_mut().buffer_mut()` does). nvme's fence-counting `TestHal` stays: it is a test double with behaviour. |
| 1.15 | Model register files with RO/RW1C/RW1S semantics are hand-written in both models. | `pure-nvme-model/src/lib.rs:498-530`; `pure-xhci-model/src/lib.rs:572-776`, `layout.rs:60`. | **leave**. Nearly every register write in both models has device-specific side effects; a generic `RegFile` would cover only the masking and force a rewrite of two 1k-line models the drivers are tested against. Candidate for a later pass if a third model repeats the pattern. |

## 2. Inconsistent naming or shape

| # | Finding | Evidence | Decision |
|---|---------|----------|----------|
| 2.1 | Constructor: nvme `Controller::new`, xhci `Controller::probe`. Both read capability registers, validate, change nothing. | `pure-nvme/src/ctrl.rs:230`; `pure-xhci/src/ctrl.rs:164`. | **unify** on `new` (Rust's name; both are fallible constructors). xhci call sites, README, lib docs and `boot-qemu` updated. |
| 2.2 | Completion iteration: nvme `IoQueuePair::completions(hal)` is an iterator that publishes the CQ head on drop; xhci `Interrupter` requires `begin()`, `while let Some(ev) = poll(hal)`, `finish()` (or `drain(hal, f)`). | `pure-nvme/src/io.rs:208-214`; `pure-xhci/src/xfer.rs:1121-1177`. | **unify**: add `Interrupter::events(hal)` returning an iterator that calls `begin()` on construction and `finish()` on drop; `drain` is implemented with it. `begin/poll/finish` stay public for handlers that need the split (the test pump's "poll without EINT" path uses them). |
| 2.3 | `Slot` (pure-hw) vs raw `u32` indices in xhci `RingIndex`. | `pure-hw/src/ring.rs:14`; `pure-xhci/src/ring.rs:36-230`. | **leave**. `RingIndex` indices are global TRB numbers over a segmented ring with links, a different geometry from `Ring`; wrapping them in `Slot` would be cosmetic. |
| 2.4 | How `H::Mmio` handles are obtained: nvme `IoQueuePair<H: Hal>` stores `H::Mmio` and offers `Controller::mmio_handle()` (needs `Clone`); xhci types are generic over `M: Mmio` / `D: DmaBuffer` directly and offer `doorbells()` (borrowing), `doorbells_on(m)`, `interrupter_window(m, n)`. ARCHITECTURE item 5 says "generic over `H: Hal` ... through `H::Mmio`". | `pure-nvme/src/io.rs:78-88`, `ctrl.rs:361-367`; `pure-xhci/src/ctrl.rs:147,262-277`. | **leave** the generics (both are valid: a type is generic over exactly what it touches; nvme bundles through `H` because one value owns both), **unify** the accessor name: nvme `Controller::regs()` (unused) becomes `mmio()` like xhci. ARCHITECTURE item 5 reworded to describe both forms. |
| 2.5 | Quirk method names `has`/`any` vs `contains`/`intersects`. | see 1.2 | **unify** via `flags!`. |
| 2.6 | Read-modify-write of registers: `Mmio::modify` exists in pure-hw and is used nowhere; xhci spells out read/with/write eight times. | `pure-hw/src/mmio.rs:72-79`; `pure-xhci/src/xfer.rs:1079-1127`, `ctrl.rs:539-547`. | **unify**: xhci `Interrupter` and `Controller::program` use `modify`. |

## 3. Things that belong in `pure-hw`

| # | Finding | Decision |
|---|---------|----------|
| 3.1 | `PciId` | **lift** (1.1). |
| 3.2 | Quirk/flag bitset macro | **lift** (1.2). |
| 3.3 | `ByteSource`/`DmaBytes` | **lift** (1.9). |
| 3.4 | `NopHal` | **lift** (1.14). |
| 3.5 | Descriptor ring with typed entry size over `DmaBuffer` (nvme `SubmissionQueue<D>` minus the `Sqe` type is what an e1000e TX ring is). | **leave** for now: one user. `Ring`/`PhaseRing`/`Slot` already carry the verified index math; the DMA shell is 40 lines and NVMe-specific in `reclaim`/`rung_tail`. Revisit when the NIC exists. |
| 3.6 | "wait for register bit with timeout": `wait_for` is used for every bounded wait in both crates (2 sites nvme, 7 xhci); the `Option<Result<T, E>>` probe idiom is shared. | **leave**: already uniform; no new helper. |

## 4. `pure-hw` items unused or awkward (usage counted outside `pure-hw`)

| Item | Uses | Decision |
|------|------|----------|
| `Window::inner`, `Window::base`, `Window::into_inner` | 0 | **remove**. A `Window` is a view; no one unwraps it. |
| `Field::overlaps` | 0 (the macro's overlap check uses `mask_u64`) | **remove**. |
| `BusAddr::align_down` | 0 | **remove**. |
| `pure_hw::prelude` | 0 (both drivers import explicitly; it also re-exported `Duration`, which is odd) | **remove**. |
| `Mmio::modify` | 0 | **keep and use** (2.6). |
| `Fence::Full` | 0 driver uses, 1 caller impl | **keep**: part of the caller contract (`mb()`). |
| `Field::max`, `Field::mask`, `mask_u64`, `fmt_fields`, `Reg::at`, `Slot::offset`, `Ring::set_tail`, `PhaseRing::*`, `DmaBuffer::bus_addr_at`, `ArrayMmio::word/set_word`, `block_on`, `HostDma`, `Instant::since` | used (drivers, probes, tests, boot-qemu, demos) | keep. |

## 5. Residual Linux structure

| Finding | Decision |
|---------|----------|
| nvme `Controller<H>` has 13 fields. | **leave**: all belong to one concurrency domain (the control task) and one lifetime; the data path is already split into `IoQueuePair`. |
| nvme `admin_command` returns a synthetic `Timeout { after: 0 }` when the admin SQ is full. | **leave**, noted: it is unreachable unless the controller never reports `SQHD`; a dedicated variant would be an API addition for an impossible path. |
| xhci `Controller::run/stop` take `&Interrupter` (mirrors `xhci_run`). | **leave**: the interrupter enable belongs in the run sequence; the caller still owns the value. |
| `&mut self` vs `&self`: xhci `Controller` is `&self` throughout (register-only), nvme `Controller` is `&mut self` for anything touching state; both correct. | **leave**. |

## 6. Doc coherence

Both `lib.rs` docs restructured to the same headings in the same order: Layers; Who owns what; Concurrency contract; Waiting; Wiring it into a kernel. Both READMEs use: Scope; Layout and ownership; Verification; Performance; Integrating; Known gaps. ARCHITECTURE.md gains the shared concepts (`PciId`, `flags!`, `bytes`, `NopHal`), the fence rule, and a reworded contract item 5. CLAUDE.md gains the conventions this pass fixed (constructor name, `Timeouts`, log prefix, fence ownership, bench `Hal`).

## Benchmarks (before)

`cargo bench`, release profile, x86_64, this machine:

| pure-nvme `io` | ns |
|---|---|
| build_command | 6.83 |
| submit_only | 5.83 |
| submit_complete | 11.80 |
| poll_empty | 0.635 |

| pure-xhci `datapath` | ns |
|---|---|
| bulk_queue_doorbell | 30.6 |
| event_poll_complete | 30.9 |
| bulk_round_trip | 64.8 |
| trb_encode | 2.71 |
| trb_decode | 7.28 |

"After" numbers are appended at the end of the pass.

## Benchmarks (after)

Same machine, same profile, run twice for pure-nvme (the first run showed a
+3.7% swing on `submit_complete` that the second did not reproduce; nothing
on the nvme data path changed, see the codegen check below).

| pure-nvme `io` | before | after (run 1 / run 2) |
|---|---|---|
| build_command | 6.83 | 6.59 / 6.75 |
| submit_only | 5.83 | 5.93 / 5.90 |
| submit_complete | 11.80 | 12.24 / 11.92 |
| poll_empty | 0.635 | 0.633 / 0.632 |

| pure-xhci `datapath` | before | after |
|---|---|---|
| bulk_queue_doorbell | 30.6 | 28.3 |
| event_poll_complete | 30.9 | 30.4 |
| bulk_round_trip | 64.8 | 58.9 |
| trb_encode | 2.71 | 2.71 |
| trb_decode | 7.28 | 7.24 |

The xhci gains come from the bench itself: it now measures against
`pure_hw::ArrayMmio` (a const-size array, so the doorbell index check folds
away) instead of a private `Box<[Cell<u32>]>`, and the fence that used to be
a separate call in the bench body is now inside `queue_bulk`/`ring` where it
inlines to nothing against `NopHal`.

Codegen check (`cargo rustc --release --bench .. -- --emit asm`, HEAD built in
a worktree versus the working tree):

* pure-nvme `probe_submit`: instruction-for-instruction identical.
* pure-xhci `doorbell_probe`: HEAD was `cmpq $2050,%rsi; jb; movl $3,8196(%rdi); retq`
  plus a panic path; now it is `movl $3, 8196(%rdi); retq`.
* `scripts/asm-check.sh`: OK (unchanged probes, 4 instructions each).

## Gate

`scripts/check.sh`: ALL GREEN (fmt, clippy `-D warnings`, 53 + 39 nvme
tests, 54 + 48 xhci tests, docs, wasm32 and x86_64-unknown-none builds,
Kani 8/8 pure-hw (two new: `flags_set_algebra`,
`byte_source_accessors_are_little_endian`), 10/10 pure-nvme, 15/15
pure-xhci). `scripts/qemu-run.sh`: 7/7 PASS. Both wasm demos build for
`wasm32-wasip1` and run under wasmtime.

## `pure-hw` API changes

Added:

* `pci::PciId` (re-exported at the root).
* `flags!` macro (`flags` module).
* `bytes::{ByteSource, DmaBytes}` (re-exported at the root).
* `hal::NopHal<M, D>` (re-exported at the root).

Removed (all had zero uses outside `pure-hw`):

* `Window::inner`, `Window::base`, `Window::into_inner`.
* `Field::overlaps`, and the `Bits::and`/`Bits::any` trait methods that
  existed only for it.
* `BusAddr::align_down`.
* the `prelude` module.

Unchanged traits: `Mmio`, `DmaBuffer`, `Hal` keep their signatures.

## Driver API changes a kernel integrator sees

pure-nvme:

* `ctrl::Timeouts` (+ `Config::timeouts`, `Controller::timeouts()`); the
  loose `ADMIN_TIMEOUT`/`IO_TIMEOUT`/`SHUTDOWN_TIMEOUT_*`/`*_INTERVAL`
  constants and `shutdown_timeout()` are gone (`Timeouts::LINUX`,
  `Timeouts::shutdown(rtd3e)`).
* `Controller::regs()` is `Controller::mmio()`.
* `Error::UnexpectedCompletion` removed (was never constructed).
* `quirks::PciId` is now `pure_hw::PciId` (same shape; re-exported).

pure-xhci:

* `Controller::probe` is `Controller::new`.
* `pci_quirks(PciId, revision, hci_version)`, `dma_mask_bits(PciId, ..)`.
* `Quirks::has`/`any` are `contains`/`intersects`; `Quirks` has `ALL`,
  `without`, `is_empty` and a name-listing `Debug`.
* Fences moved into the driver: `TransferRing::queue_bulk(hal, ..)`,
  `queue_control(hal, ..)`, `cancel(hal, ..)`, `CommandRing::submit(hal, ..)`,
  `cancel(hal, ..)`, `TrbRing::{push, push_raw, push_td_trb, commit, to_noop}(hal, ..)`,
  `Doorbells::ring(hal, ..)`, `ring_command(hal)`. Callers delete their
  `hal.fence(DmaWrite)` lines.
* `Interrupter::events(hal)` iterator (+ `xfer::Events`), `ring_mut()`;
  `EventRing::{buffer, buffer_mut}`.
* `Error::Halted` (returned by `command` on a halted controller, where
  `NotHalted` was returned before).
