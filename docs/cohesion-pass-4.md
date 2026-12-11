# Cohesion pass 4: structure, naming, boilerplate, execution model

Passes 1–3 unified six drivers in place. The workspace now has 38 driver
crates, 33 models, two boot harnesses and about 237k lines of driver
`src/`. This pass is not another in-place unification. It changes:

* the shape of the tree;
* the names;
* the dependency rules;
* the effect traits;
* how diagnostics reach the caller.

The aim is that the next 40 drivers cost less, and that every driver gets
tracing, auditing, metrics and fault injection without writing any of it.

This document is the plan. It was written against `e276385` plus the
uncommitted wave 4–5 tree (the display and USB II agents were still
finishing). Line numbers are from that tree. Section 1 is what is wrong.
Section 2 is what we do about it. Section 3 is the order in which agents
do it. Section 4 lists the edits to the standing docs.

Legend in Section 1: **→ Dn** points at the decision that resolves a
finding.

---

## 0. The decisions on one page

1. **Five layers, each with a charter.**
   * `base` holds the effect traits and verified primitives: `hw`, `probe`, `sim`.
   * `spec` holds pure codecs of one external specification: `scsi`, `hid`, `fb`, `eth`, `rtc`.
   * `subsys` holds the cores that other drivers plug into: `pci`, `usb`, `i2c`, `bt-hci`.
   * `drivers/<class>/` holds the drivers. A *family* crate (`intel-eth`) may sit beside the drivers that share it.
   * `harness` holds the bare-metal harnesses and the shared QEMU scenarios.

   A model lives in `model/` inside its driver's directory (D1–D3).
2. **Dependencies point down the layers only** (D2).
   * A driver may depend on:
     * `hw`;
     * `spec` crates;
     * its own family crate;
     * the subsys(es) it plugs into.
   * A driver never depends on another driver.
   * A subsys never depends on a driver. This fixes `pure-usb → pure-xhci`.
3. **Naming.** The owner picks one of three options (D4). The recommendation is **B**:
   * keep a prefixed *package* name (the identity on crates.io);
   * give every crate a bare `[lib] name` and a bare workspace dependency key;
   * drop the prefix from directories.

   Code reads `use nvme::Controller;` and `hw.workspace = true`. The prefix appears once per crate.
4. **The effect traits split by capability** (D5).
   * `Hal` becomes `Clock + Sleep + Barrier + Diag`.
   * `Sleep` gets a nameable future (a GAT) so generic embedders can require `Send`.
   * `Hal` loses its `Mmio`/`Dma` associated types. Drivers are generic over `M` and `D`. The data path asks only for `Barrier`.
5. **Three execution contexts per driver, where the hardware allows** (D5).
   * *control*: owns the `Controller`, `async`.
   * *data*: owns queues, sync.
   * *irq*: a register-only `IrqHandle` with `take_irq(&self) -> Irq`. It is sync, takes no `hal` and so cannot log, and holds no driver state.

   A long control operation never holds the value the IRQ path or the data path needs.
6. **No forced executor, no forced synchronous boot** (D5).
   * Control paths stay `async fn`. They are the only portable resumable computation in `no_std` Rust.
   * `hw::exec::{step, Deadline}` and a `harness` scenario prove that one loop with no executor can bring up several devices concurrently.
   * Operations that last seconds and share a value with concurrent work become a sync submit/poll pair, with the `async fn` as a thin wrapper. Affected: NVMe admin, HDA verbs, USB enumeration, BT-HCI.
7. **Instrumentation comes from wrapping effect traits and from data, never from per-driver code** (D6).
   * The new `probe` crate has tracing `Mmio`/`PortIo`/`DmaBuffer`/`Hal` adapters, a fence/sync auditor, register-name decoding from a declarative register map, metrics, and fault-injection adapters.
   * Drivers emit two kinds of structured events, both through `hw`:
     * wait outcomes, from the one `wait` choke point;
     * lifecycle transitions.
   * Both cost nothing when unobserved.
8. **Boilerplate becomes data** (D7). This removes roughly 6–8k lines.
   * **Errors:** the shared error shape becomes one generic `hw::Error<V>`. An `hw::errors!` table supplies the vocabulary and messages.
   * **Waits:** `Bound { limit, poll }` replaces `x`/`x_poll` pairs. Waits are labelled and `?`-convertible, so the error-mapping glue goes.
   * **Register maps:** a declarative `hw::regs!` map gives tracing its names.
   * **PCI keys:** a `PciKey` removes 15 `for_pci_config` one-liners.
   * **Log prefixes:** these come from `crate::DEVICE`.
   * **Quirks:** quirk sets are resolved once by table and never mutated.
9. **Linux-isms out** (D8).
   * No `errno()` and no `&'static str` errors.
   * Every retry count and literal delay goes into `Config`.
   * Chip-version ladders become per-version info rows.
   * Linux's `struct xxx_hw` / ops-table / flag-word ports are carved by ownership.
10. **Phases** (Section 3).
    * **0:** naming decision.
    * **1:** one agent, mechanical restructure, nothing else running.
    * **2:** `hw` foundation (one agent), then harness and `probe` (two agents in parallel).
    * **3:** eight family agents in parallel.
    * **4:** cross-family follow-ups.
    * **5:** shim removal, docs, final gate.

---

## 1. Findings

### 1.1 Boilerplate, ranked by lines that a declarative or shared form removes

Counts are from `wc`/`grep`/`awk` over all 38 driver crates and 33 models.
The "removable" column is our estimate after the decisions in D7. It is
not a promise; Phase 5 measures the actual number.

| # | What | Where / how much | Example | Removable | → |
|---|------|------------------|---------|-----------|---|
| B1 | **Error plumbing.** | 36 `error.rs` hold 7,966 non-test lines. Of those, 111 `Display` impls are 1,846 lines with about 742 hand-written arms. 103 `From` impls are 569 lines. Helpers `from_wait` (×19) and `timed_out` (×10), plus ufs `wait_err`, total 231 lines. | `from_wait` is byte-identical in 19 crates (`pure-pit/src/error.rs:66-79`). The same four Display arms ("unsupported: {u}", "invalid argument: {i}", "{timeout} waiting for {waiting_for}") appear in 16–20 crates. nvme defines `Display for Wait`/`Invalid` and then prints them with `{:?}` (`pure-nvme/src/error.rs:181,190,201-263`). | ~3,500 | D7.1 |
| B2 | **Wait call glue.** | 102 direct `wait_*` calls, 51 local `.wait_bit(` and 19 local `.wait(` wrappers, about 1,819 lines of call expressions. 199 `t.x_poll` references and 107 `let t = self.cfg.timeouts;` lines. 140 lines of `WaitError::`/`from_wait` mapping outside `error.rs`, plus 32 `Err(t) =>` arms. | The four NIC crates copy a 16-line `Hw::wait_bit` and a 14-line `Hw::wait`, identical between igb and igc (`pure-{e1000e,igb,igc,r8169}/src/hw.rs`). gic `dist.rs:134-148` = `rdist.rs:117-131`. Hand-matched `WaitError` appears in `hda/ctrl.rs:670`, `nvme/ctrl.rs:628` and `ufs/ctrl.rs:743`. | ~1,000 | D7.2 |
| B3 | **`Timeouts` structs.** | 31 structs, 2,380 lines, 513 fields. 144 of the fields are `*_poll` twins of another field. 48 copies of `impl Default { Self::LINUX }`. 24 `fast()`/`short_timeouts()` test helpers (211 lines). | e1000e `Timeouts` has 73 fields (`hw.rs:28-301`) and r8169 has 51. | ~600 (the `_poll` twins become `Bound`; drop `Default`) | D7.2 |
| B4 | **Log prefixes and wait diagnostics.** | 544 `log!` calls over 2,100 lines. 522 of them start with a hand-typed `"crate: "`. The prefixes are inconsistent: `uas:` vs `usb-uas:`, `usb-storage:` inside `pure-usb`, `ioapic:` inside `pure-apic`. Many logs only restate a wait outcome ("device not ready; aborting {what}, CSTS={:#x}", `nvme/ctrl.rs:637`). | | ~400 | D6, D7.5 |
| B5 | **Test scaffolding.** | 35 `tests/common/mod.rs`, 6,049 lines. `world`/`world_with`/`bring_up`/`ms`/`us` alone are 586 lines. 31 copies of `BusAddr(0x1000_0000)`. 33 test files hand-match `Access::Read/Write` (48 inline sites) instead of using `pure_sim::trace`. The NIC crates each redefine `rings`, `rx_buffers`, `wait_link`, `frame`, `transmit`. | | ~900 | D6, D7.6 |
| B6 | **Boot harness duplication.** | `boot-qemu` and `boot-qemu-x86` duplicate about 2,300 lines. `runner.rs` and `scenarios/arp.rs` are identical. `nvme.rs`/`ahci.rs`/`e1000e.rs`/`hda.rs` differ in 2–4 lines each. `virtio.rs` differs in 31 lines and `pci.rs` in 165. Each also has a private PCI enumerator (~550 lines × 2) that duplicates `pure-pci`, and a raw console that duplicates `pure-uart8250`/`pure-pl011`. | | ~2,500 | D3, Phase 2B |
| B7 | **Intel Ethernet copies.** | igb vs igc: 59 functions / 579 lines at ≥0.9 similarity, 85 / 1,061 lines at ≥0.7, and 23 async functions / 420 lines at ≥0.6. e1000e adds about 260 lines of NVM/EERD/RAR/semaphore overlap. Topics: advanced descriptors, RSS, ITR, MTA/RAR, flow-control resolution, MDIC, EERD, semaphores, `le64`, Kani harnesses. | `update_itr` igb `irq.rs:205` = igc `irq.rs:165` (47 lines, identical). `resolve_fc` igb `:596` = igc `:234`. | ~1,500 | D2, Phase 3-F2 |
| B8 | **Model scaffolding.** | 4,279 lines of fixed scaffolding across 33 models. 30 models open `mmio_read` with a vanish guard; the flag name varies (`gone` ×42, `vanished` ×12) and the bounds test varies. Seven `DwordRegs` impls are 7-line delegates. Six models re-type register offsets as hex instead of importing the driver's `regs` (pl031, rtc-cmos, sdhci, xhci, virtio, usb). | | ~500 | D7.6 |
| B9 | **PCI glue.** | 15 identical `for_pci_config` one-liners (`Self::for_pci(PciId::read_from(cfg))`). `0x8086` is defined 14 times. The `for_pci` key and return shape diverge 6 ways (I3). | | ~150 | D7.4 |
| B10 | **Small shared algorithms.** | Calendar arithmetic, ~150 lines × 2 (`pl031/wire/time.rs`, `rtc-cmos/wire/time.rs`). BCD × 3. Bitmap tag allocators × 4 plus drain iterators × 3, ~90 lines (ahci `port.rs:414-433,829-840`, ufs `list.rs:307-325,454-462`, `mcq.rs:482-500`, `tmf.rs:98-115`). Ethernet CRC × 4. Extended-capability walk × 2 (igc `ctrl.rs:1694-1711` copies `pure-pci/caps.rs:80-130` and says why). PCIe DEVCTL helpers × 2 (r8169 `pcie.rs` vs `pure-pci/device.rs:555`). | | ~500 | D7.7 |
| B11 | **Accessors and crate docs.** | 422 lines of `config()/quirks()/timeouts()/mmio()` accessors. 3,695 lines of `//!` docs, of which the shared table scaffolding is about 1,200. | | 0 (kept, see 2.9) | – |
| B12 | **Register maps and quirk tables.** | 14,314 + 13,137 lines. This is mostly data and should stay data. The problem is not the size but that tooling cannot see it: tracing cannot name registers, and the fence auditor cannot tell a doorbell from a configuration write. | | 0; gains a machine-readable form | D7.3 |

### 1.2 Linux-isms, ranked by how much they constrain a caller

| # | Finding | Evidence | → |
|---|---------|----------|---|
| L1 | **Chip-version `match` ladders instead of per-version data.** | e1000e has 32 `match` on mac type and 195 `MacType` references; nested `Family::I82571 => match mac` at `ctrl.rs:1461`. r8169 has 17 ladders, 280 `MacVersion` references and 21 `in_range`: `ctrl.rs:661-695` (quiesce), `837-850` (jumbo), `hw_start.rs:1321` (rxcfg). Per-family files keep Linux's file and function naming (`i82571.rs`/`ich8lan.rs`, `get_cfg_done_82571`, `led_on_82574`). | D8.4 |
| L2 | **Quirk sets mutated after attach, and quirks mixed with runtime state.** | `xhci/ctrl.rs:234` (`cfg.quirks |= SPURIOUS_SUCCESS`), `nvme/ctrl.rs:909`, `igb/quirks.rs:228`, `bt-hci/ctrl.rs:634`, `i2c-hid/ctrl.rs:372`, `uart8250/ctrl.rs:581-650`, sdhci `ctrl.rs:1625` (`|= BROKEN_ADMA` after a failure). e1000e `Quirks(u64)` merges `flags` and `flags2` with run-time state; members are marked "set at run time" at `quirks.rs:60-111`. | D8.3 |
| L3 | **Quirk handling as control flow.** | About 560 `.contains(Quirks::…)` sites. Worst offenders: sdhci 73, virtio 53, uas 44, e1000e 43, ahci 39. ahci `ctrl.rs:374-401` has ten consecutive `if cap.is_set(X) && q.contains(NO_X) { cap = cap.without(X) }`; that is a table. sdhci `new` (`ctrl.rs:432-624`) is a run of `if q.contains`. xhci `pci_quirks` (`quirks.rs:366`) is an if-chain, not a table. | D8.3 |
| L4 | **Policy constants in code that belong in `Config`.** | ufs has 7 retry constants (`ctrl.rs:59-71`, used at 11 sites); its `err_handler` (`eh.rs:494-530`) owns the whole escalation loop. i8042 `SELFTEST_RETRIES`/`CTR_READ_ATTEMPTS` (`ctrl.rs:105,108`). ahci `for _ in 0..5` (`ctrl.rs:562`) and `tries = 5` (`1111`), with debounce `Duration`s at `ctrl.rs:76-92`. xhci `MAX_SOFT_RETRY` (`xfer.rs:42`). tpm `RETRY=50` and literal intervals (`tis.rs:79-80`). e1000e has 6 literal loops and 3 literal sleeps. igc `next_watchdog()` hard-codes 1 s / 2 s (`ctrl.rs:418-422`). usb hub `nerrors < 10` (`hub.rs:1371`). bt-hci `MAX_CONNECTIONS = 8` fixed into a type (`ctrl.rs:442`). r8169 ring ceiling of 256 (`wire/mod.rs:29`). | D8.2 |
| L5 | **Linux structure ported whole.** | `Hw<'a, H>` = `struct e1000_hw *hw`, threaded through 192 (e1000e), 82 (igb), 57 (igc) and 92 (r8169) functions, plus `&Semaphore` through 86/36/23. `Phy`/`Mac`/`Nvm` are documented as "`struct e1000_phy_info`, minus the function pointers" (e1000e `phy.rs:479`, 25 fields). uas `CmdState` copies the Linux `cmdinfo->state` bits with a work list (`tags.rs:17-44`, `uas.rs:283,469,895`). i8042 `ps2.rs:92-97` flag word (`struct ps2dev`). uart8250 `Controller` is "the shadow state Linux keeps in `struct uart_8250_port`" (`ctrl.rs:205-233`). ipmi `SystemInterface` = `struct si_sm_handlers` with `step(elapsed_us: u64)`. r8169 `FwAccess::delay_ms(u16)` = `msleep`. hda fixups (`codec/fixup.rs`) port `struct hda_fixup` chaining by index. | D8.5 |
| L6 | **errno-shaped errors.** | `pure_i2c::ErrorKind::errno() -> i32` (`pure-i2c/src/error.rs:44-61`) and `AbortSource::errno()` (`i2c-designware/src/abort.rs:173-186`). `Config(&'static str)`/`Unsupported(&'static str)` in e1000e, igb, igc and r8169 (the analogue of `-E1000_ERR_CONFIG`). i801's `Failed` is "what Linux returned". `Hub::irq` returns `Some(0)` as a sentinel (`usb/hub.rs:1358-1378`). xhci `Unsupported` is a unit variant that does not say what is unsupported. | D8.1 |
| L7 | **Results discarded silently because Linux ignores them.** | `let _ = ….await` sites: e1000e 16, i8042 14, usb 6, igb 6, ufs 5, plus ahci, xhci, uas, bt-hci. Example: e1000e `phy.rs:1712` "Linux ignores the return values here". | D8.6 |
| L8 | **Linux verbs as API names.** | Public `probe` methods in bochs, btusb, hda codec, i2c-hid, i8042, igc (separate from `new`), pl031, tpm, usb-audio, usb-ncm, uas and the virtio device modules. `watchdog()` as a method (e1000e/igb/igc). | D8.7 |

Linux register names, bit positions and `// linux:` citations are **not**
findings; they stay.

### 1.3 Inconsistencies between crates

| # | Finding | → |
|---|---------|---|
| I1 | `Controller<H: Hal>` (nvme, hda, sdhci, e1000e, igb, igc, r8169) vs `Controller<M: Mmio>` (xhci, ahci, ufs, hpet, pit, i8042). ahci mixes `Controller<M>` with `Port<H>`. | D5.1 |
| I2 | The IRQ entry has 9 names: `handle_irq`, `handle_icr`, `isr`, `irq`, `irq_status`, `poll`, `poll_irq`, `service`, `check_intr`. `isr` means "the interrupt-service register" in apic but "service the interrupt" in i2c-designware and virtio. | D5.2 |
| I3 | `for_pci` takes 6 different keys: `PciId`; `&PciIdentity` (ahci); `(id, subsystem, revision)`; `(id, Option<id>)`; `(id, rev, hciver)`; `class: u32`. It returns 4 different shapes: `Self`, `Option`, `Result`, and `Option<Result>` (sdhci). ARCHITECTURE.md says e1000e returns `Option`; it returns `Result`. Quirk lookups are named `pci_quirks`/`board_for`/`quirks_for`/`lookup`. | D7.4 |
| I4 | `Unsupported` comes in three forms: a typed enum, `&'static str` (4 NIC crates), and a unit variant (xhci). `new` returns `Self`, `Result<Self, Invalid>` or `Result<Self, Error>` with no rule. | D7.1 |
| I5 | Where `Timeouts` lives: `hw.rs` (NICs) vs `ctrl.rs` (all others). | D7.2 |
| I6 | Models: `gone` vs `vanished`; the bounds constant varies; 12 models have private `Stats`, 9 count `bad_width`. xhci-model, btusb-model and i2c-model have no `Fault`/`inject`/`vanish`. pure-i2c-model has no `pure-sim` at all. | D7.6 |
| I7 | `Device::clocked()` is overridden by 5 models (arm-timer, apic, gic, pci, pl031). Five more (hpet, pit, rtc-cmos, tpm, ipmi) have free-running time state but advance only at `tick`, so register reads see stale time. | D7.6 |
| I8 | The dependency rule in CLAUDE.md and ARCHITECTURE.md ("only `pure-hw`") is broken by 11 crates. 5 of them depend on another driver crate (usb → xhci; uas, ncm, audio → usb; btusb → usb + bt-hci). Four re-exports (`pub use pure_scsi`, `pub use pure_fb`) let code reach dependencies under other names. | D2 |

### 1.4 Execution-model problems

These come from reading every control and IRQ signature in 19 drivers and
both embedders.

| # | Problem | Evidence | → |
|---|---------|----------|---|
| X1 | **The IRQ entry needs `&mut` of the value a long `async fn` holds across `Hal::sleep`.** While the control operation runs, the interrupt cannot be serviced through the driver. | nvme `poll_admin(&mut self)` (`ctrl.rs:826`) vs `enable` (2 × `CAP.TO` up to 128 s each; with `CAP.CRWMS`, `CRTO.CRWMT` allows ~9 h) and `admin_command` (60 s). e1000e/igb/igc `handle_icr(&mut self)` vs `watchdog`/`reset`: an LSC interrupt arriving during `watchdog` cannot be acknowledged. hda `handle_irq(&mut self)` vs `exec_verb`: stream period interrupts are not dispatched while a verb is pending. ufs `check_errors(&mut self)` vs `bring_up`/`err_handler`. r8169 `handle_irq(&mut self, _hal)` touches only registers. | D5.2 |
| X2 | **One `Hal` must name both register and memory types.** `trait Hal { type Mmio; type Dma; .. }` (`hal.rs:105-109`). | Seven drivers fix both to one `H`. Per-call buffers must be `H::Dma`: nvme `identify_controller(.., buf: &mut H::Dma)`, ahci `identify`/`recover_ncq`, r8169 `dump_counters`. The data path takes `hal: &H` only to fence, so the whole Hal must be reachable (and `Sync`) from IRQ context. A no-DMA driver (pit) must still name a `Dma` type in `NopHal<M, D>`. | D5.1 |
| X3 | **`Send` cannot be required generically, and the reference embedder is `!Send`.** | `fn sleep(&self, d) -> impl Future + '_` has no nameable type, so `H: Hal + Send` does not make a driver future provably `Send` in generic code. The same holds for `usb::HostController`, `i2c::I2c::transfer`, the bt-hci `Transport` and the tpm `Interface`, which is `#[allow(async_fn_in_trait)]`. `hal-baremetal` `VolatileMmio`/`CoherentDma` hold raw pointers without `unsafe impl Send/Sync` (`lib.rs:41-44,116-120`), so every QEMU-instantiated driver is `!Send`. | D5.4 |
| X4 | **Synchronous boot is the only path anyone exercises.** | `BusyWaitHal::sleep` spins and returns `ready(())` (`hal-baremetal/src/lib.rs:223-229`). Both harnesses wrap every control call in `block_on` (170 + 140 sites) and run scenarios serially. There is no `join`, executor, or second task anywhere. Concurrent bring-up, IRQ-driven waiting and `Pending` futures are untested by any embedder. | D5.3 |
| X5 | **A long operation monopolises a shared bus value.** | usb: `XhciHost` owns every device and every `HostController` op is `&mut` (`host.rs:180-392`); `port_connect` holds the host for a 2 s debounce plus 5 s control timeouts with retries (`enumerate.rs:705`). The 64-entry completion inbox and the 8-slot command mailbox **drop silently** when full (`xhci.rs:58,150-171`). bt-hci: inbound ACL during `inquiry`/`le_scan`/`create_connection` (up to ~61 s) goes into a 2 KiB backlog and is dropped when full (`ctrl.rs:331,547`). ufs: `exec_dev_cmd(&self, hal, q: &mut Q, ..)` borrows the only data queue for 1.5 s per query attempt; `McqQueues` borrows every MCQ queue for `bring_up`. | D5.5 |
| X6 | **IRQ paths that cannot run in IRQ context.** | sdhci `poll` returns `Err(Idle)` before acknowledging `INT_STATUS` when no request is in flight (`io.rs:636-638`). A card-detect interrupt is therefore never acked, a level-triggered storm risk, and `poll` formats logs (`io.rs:677,692,709,754`). apic `IoApic::eoi/mask/unmask(&mut self)` on a chip every CPU shares (`ioapic.rs:193-215`). gic `Distributor::mask` is `async` (waits on `RWP`, `dist.rs:252`). nvme `poll_admin` logs (`ctrl.rs:777,793`). | D5.2 |
| X7 | **DMA memory cannot be reclaimed.** | There is no `into_*` on nvme `Controller`/`IoQueuePair`, all xhci types, virtio queues, NIC `TxQueue`/`RxQueue` (although `DescRing::into_buffer` exists underneath), ahci `Port` or ufs lists. usb `into_parts` drops slot memory. A kernel that tears a device down leaks the buffers or must keep shadow copies. | D5.6 |
| X8 | **Timer-shaped work sleeps instead of returning a deadline.** | The e1000e/igb/igc `watchdog` methods; igc `next_watchdog()` with literal durations. | D5.3, D8.2 |

What is already right, and is kept:

* No driver has global state, a lock, an atomic or `static mut`.
* nvme, xhci, the NICs and virtio separate the data path from the controller.
* xhci's `CommandContext` already borrows only the command ring and an event sink.
* The data paths do not log.

### 1.5 Cohesion candidates other agents flagged, with the decision for each

| # | Candidate | Decision | → |
|---|-----------|----------|---|
| C1 | PCIe extended-capability walk duplicated in igc, because drivers cannot depend on `pure-pci` | Move `ExtCapabilities`/`find_ext_capability` from `pure-pci/caps.rs` **down** into `hw::pci`. `pure-pci` re-exports them and igc deletes its copy. Do the same for the PCIe capability field codecs that r8169 copies (READRQ/MPS encoding, CLKREQ). Function drivers keep needing only a `PciConfig` view, not the bus core. | D2, D7.7 |
| C2 | `ConfigBytes` is 256 bytes; igc-model built a 4 KiB `ExtConfig` | `sim::pci::ConfigBytes<const N: usize = 4096>` with `add_ext_capability`. igc-model's `ExtConfig` is deleted. | D7.6 |
| C3 | Tag bitmap shared by UFS and AHCI | `hw::tags::TagSet` (u32/u64 masks: reserve lowest free under a mask, release, drain-completed iterator), with Kani proofs. Users: ahci port slots, ufs list/MCQ/TMF. Not nvme: I/O cids are the caller's, and the admin cid is a counter. Not uas: it scans entries with per-command state; the USB agent decides. | D7.7 |
| C4 | Shared Intel Ethernet crate vs "drivers depend only on pure-hw" | **Two crates.** (1) `spec/eth`, generic IEEE 802.3 with nothing Intel-specific: `MacAddr`, Ethernet CRC (LE/BE), multicast hash input, pause resolution (`resolve_fc` is Annex 28B), clause-22/45 MII register names and bitfields, `LinkSpeed`/`Duplex`, the Toeplitz key and RETA defaults. r8169 and virtio-net use it too. (2) `drivers/net/intel-eth`, a *family* crate: advanced Rx/Tx descriptor codecs, the ITR algorithm, IVAR, MTA/RAR word packing, the MDIC protocol, EERD, SW/FW semaphores, statistics accumulation. igb and igc use it; e1000e uses the NVM/RAR/semaphore parts and keeps its legacy/extended descriptors. ixgbe will use it later. | D1, D2 |
| C5 | Shared HID report-descriptor crate for i2c-hid and usb | **`spec/hid`.** This is new code, not a merge: only i2c-hid has a report-descriptor parser (`wire/rdesc.rs`, 379 lines), and usb is boot-protocol only. Seed it from i2c-hid's parser plus the class-request vocabulary both transports use (`ReportType`, SET_IDLE/GET_REPORT) and the boot keyboard/mouse reports from `pure-usb/wire/hid.rs`. | D1 |
| C6 | ahci/usb using pure-scsi | ahci builds no CDBs; ATAPI passes raw `ACMD` bytes, so there is no change. All driver users already go through `scsi`. The duplication is in the **models**: usb-model has a private `fixed_sense` and raw opcodes, and BOT, UAS, virtio and ufs models each emulate a disk LUN. Create `spec/scsi/model` (`scsi-model`, std), a SCSI disk target, and have the four models use it. | D1 |
| C7 | virtio-gpu using fb format helpers | Yes: a virtio `FORMAT_*` ↔ `fb::Format` mapping. `virtio` gains cargo features per device class: `gpu` pulls `fb`, `scsi` pulls `scsi`. | D2 |
| C8 | `Device::clocked()` in pure-sim | **Remove it.** `Device` methods take `cx: &mut Ctx` (bus plus `now`) instead of `bus: &mut Bus`. `Ctx` derefs to `Bus`, so model bodies don't change. Models compute free-running counters from `cx.now` at the access. This also fixes the five stale-time models (I7). | D7.6 |
| C9 | The dependency rule itself | Replaced by the layer rules in D2. | D2 |
| C10 | `pure-usb` → `pure-xhci` (a subsys depending on a driver) | Move `pure-usb/src/xhci.rs` (`XhciHost`, 1,635 lines) into the xhci crate as module `hcd` behind feature `usb`. The driver then depends on the subsys it plugs into. | D2 |

---

## 2. Decisions

### D1. Crate taxonomy

Every crate has exactly one role, recorded in its manifest as
`[package.metadata.drivers] role = "<role>"`. Scripts read the role and
never infer it from the name or path.

| Role | Charter: one sentence a reviewer can test a change against | `no_std` | Deps allowed | Members |
|------|----------------------------------------------------------|---------|--------------|---------|
| `core` | The vocabulary every driver is written in: effect traits, verified primitives over them, the bus *views* a function driver needs, and the observation hooks. | yes (except `sim`) | none (`hw`); `hw` (`probe`); `hw` + `probe` (`sim`, std) | `hw`, `probe`, `sim` |
| `spec` | Pure codecs and arithmetic of **one** external specification. No device registers, no waiting, no `Hal`. | yes | `hw` | `scsi`, `hid`, `fb`, `eth`, `rtc` (+ `scsi-model`, std) |
| `subsys` | A core that owns a bus or protocol state machine and defines the trait drivers plug into. | yes | `hw`, `spec` | `pci`, `usb`, `i2c`, `bt-hci` |
| `family` | Register-level logic shared by drivers for one vendor's device family. | yes | `hw`, `spec` | `intel-eth` |
| `driver` | One device or device family's driver. | yes | `hw`, `spec`, its family, the subsys(es) it plugs into | everything under `drivers/` |
| `model` | A software device for tests, fuzzing and wasm demos. | no (std) | anything below `harness`, including other models | `*/model/` |
| `harness` | Bare-metal embedders and the QEMU scenarios. | n/a | anything | `hal-baremetal`, `scenarios`, `boot-qemu`, `boot-qemu-x86` |

What `hw` may contain, so that it does not become a grab-bag. A module
belongs in `hw` only if it is one of the following, and it must be used
by at least two driver families:

* an effect trait: `mmio`, `portio`, `dma`, `hal`;
* a verified primitive over those traits: `bits`, `flags`, `ring`, `tags`, `wait`, `bytes`, `exec`, `time`;
* a *function-side* bus view: `pci`, `amba`;
* the shared error and observation vocabulary: `error`, `event`, `lifecycle`, `regmap`.

Anything bus-owner-side, such as enumeration, resource assignment, AER or
hotplug, belongs in a subsys.

Two decisions on placement:

* **virtio stays one crate**, `drivers/virtio/virtio`. Its device classes become cargo features (`net`, `blk`, `scsi`, `gpu`, `console`, `rng`, `input`, `balloon`; all on by default) rather than 8 crates. The core (transports, virtqueues, features; ~6.4k lines) and the devices (~8k) share one model. A 104-line `virtio-rng` crate would cost a README, a bench, proofs and a tier table for nothing.
* **USB class drivers bundled in `pure-usb`** (Bulk-Only storage, boot HID) become features `storage` (→ `scsi`) and `hid` (→ `hid`). This keeps the subsys's mandatory dependencies at `hw` only.

The rule for both: a subsys or multi-class driver may host class modules
behind features when they share its model. Otherwise they are separate
crates.

### D2. Dependency rules

```
harness ─▶ anything
model   ─▶ driver(s) it models (for `wire`), sim, probe, spec, other models
driver  ─▶ hw, spec/*, its family, the subsys(es) it plugs into
family  ─▶ hw, spec/*
subsys  ─▶ hw, spec/*
spec    ─▶ hw
probe   ─▶ hw
sim     ─▶ hw, probe
hw      ─▶ (nothing)
```

* **Never driver → driver.** If two drivers need the same thing, it is a `spec`, `family`, `subsys` or `hw` item. Choose the lowest layer whose charter it fits.
* **"Plugs into" means the driver implements or consumes that subsys's trait.** Examples: xhci implements `usb::HostController`; a USB class driver consumes it; an I2C adapter implements `i2c::I2c`; btusb implements `bt_hci::Transport`.
* **A PCI function driver does not depend on `subsys/pci`.** It talks to its own configuration space through `hw::pci` (`PciConfig`, ids, standard and extended capability walks, the PCIe capability field codecs, MSI-X table). An embedder with its own PCI core, such as a Linux-style monolith, implements one trait and never links our bus core.
* **No re-exports of dependencies** (`pub use pure_scsi`, `pub use pure_fb`). Each crate depends on what it names.
* **Cargo features may only add dependencies within these rules.**
* **Enforcement.** `scripts/check.sh` gains a `deps` step: `cargo metadata` plus `jq` checks every edge against the role table above. A new crate that breaks a rule fails the gate, not a review.

### D3. Directory layout

Directories drop the prefix. A model lives in `model/` inside its
driver's directory, and Cargo excludes nested packages from `cargo
package`. Directories group drivers by **device class**, which is what a
kernel exposes, not by bus. The bus is a dependency, not a directory.

```
Cargo.toml  Cargo.lock  README.md  ARCHITECTURE.md  CLAUDE.md
docs/  scripts/  nix/  reference/  default.nix  treefmt.toml
base/
  hw/                         pure-hw
  probe/                      pure-probe              (new, Phase 2C)
  sim/                        pure-sim
spec/
  scsi/            model/     pure-scsi               + pure-scsi-model (new, P3-F8)
  hid/                        pure-hid                (new, P3-F4)
  fb/                         pure-fb
  eth/                        pure-eth                (new, P3-F2)
  rtc/                        pure-rtc                (new, P3-F5)
subsys/
  pci/             model/     pure-pci                + pure-pci-model
  usb/             model/     pure-usb                + pure-usb-model (also models uas/ncm/audio devices)
  i2c/             model/     pure-i2c                + pure-i2c-model
  bt-hci/          model/     pure-bt-hci             + pure-bt-hci-model
drivers/
  storage/
    nvme/          model/     pure-nvme               + pure-nvme-model
    ahci/          model/     pure-ahci               + pure-ahci-model
    ufs/           model/     pure-ufs                + pure-ufs-model
    sdhci/         model/     pure-sdhci              + pure-sdhci-model
    usb-uas/                  pure-usb-uas            (device model lives in subsys/usb/model)
  net/
    intel-eth/                pure-intel-eth          (new family crate, P3-F2)
    e1000e/        model/     pure-e1000e             + pure-e1000e-model
    igb/           model/     pure-igb                + pure-igb-model
    igc/           model/     pure-igc                + pure-igc-model
    r8169/         model/     pure-r8169              + pure-r8169-model
    usb-ncm/                  pure-usb-ncm
  usb/
    xhci/          model/     pure-xhci               + pure-xhci-model
  sound/
    hda/           model/     pure-hda                + pure-hda-model
    usb-audio/                pure-usb-audio
  display/
    bochs/         model/     pure-bochs              + pure-bochs-model
    simplefb/      model/     pure-simplefb           + pure-simplefb-model
  input/
    i8042/         model/     pure-i8042              + pure-i8042-model
    i2c-hid/       model/     pure-i2c-hid            + pure-i2c-hid-model
  serial/
    uart8250/      model/     pure-uart8250           + pure-uart8250-model
    pl011/         model/     pure-pl011              + pure-pl011-model
  timer/
    pit/           model/     pure-pit                + pure-pit-model
    hpet/          model/     pure-hpet               + pure-hpet-model
    arm-timer/     model/     pure-arm-timer          + pure-arm-timer-model
  irq/
    apic/          model/     pure-apic               + pure-apic-model
    gic/           model/     pure-gic                + pure-gic-model
  rtc/
    rtc-cmos/      model/     pure-rtc-cmos           + pure-rtc-cmos-model
    pl031/         model/     pure-pl031              + pure-pl031-model
  i2c/
    i2c-designware/ model/    pure-i2c-designware     + pure-i2c-designware-model
    i2c-i801/      model/     pure-i2c-i801           + pure-i2c-i801-model
  bluetooth/
    btusb/         model/     pure-btusb              + pure-btusb-model
  security/
    tpm/           model/     pure-tpm                + pure-tpm-model
  bmc/
    ipmi/          model/     pure-ipmi               + pure-ipmi-model
  virtio/
    virtio/        model/     pure-virtio             + pure-virtio-model
harness/
  hal-baremetal/              hal-baremetal
  scenarios/                  qemu-scenarios          (new, Phase 2B: arch-neutral scenarios + runner)
  boot-qemu/                  boot-qemu               (aarch64 virt; own [workspace])
  boot-qemu-x86/              boot-qemu-x86           (q35; own [workspace])
```

The package names are shown with the current prefix. Under naming option
A they lose it; under B they keep it (or take the chosen shorter
prefix); see D4.

Directory names equal the package name minus the prefix, even when that
repeats the class (`drivers/i2c/i2c-designware`), so that `-p` and the
path can be read off each other.

The root `members` list stays explicit (the reason for that has not
changed), but it is grouped by layer with one line per crate.

### D4. Naming: three options for the owner

**Constraints any choice must meet.**

* **crates.io names are global.** Short words like `hw`, `sim`, `pci`, `usb`, `nvme`, `scsi`, `virtio`, `fb` and `hid` are almost certainly taken or squatted; check before relying on any of them. Publishing needs a distinctive *package* name.
* **Cargo refuses two workspace members with the same package name.** An embedder who vendors our crates as members of a workspace that already has `pci` gets an error. Non-member path or git dependencies with the same package name are allowed, but `-p pci` then becomes ambiguous.
* **The extern name `use` sees is the `[lib] name`.** It defaults to the package name with `-` → `_`. A consumer can override it per dependency with `alias = { package = "real-name", .. }`. This is how an embedder resolves a clash with its own `hw` or `pci` crate, whatever we choose.
* **Two different crates with the same lib name can coexist in one build graph.** rustc disambiguates them. Only a crate that depends on both must rename one. The one cost is a `cargo doc` output-collision warning when both are documented in one workspace.
* **A bare lib name collides with a local module of the same name** in `use` paths ("ambiguous name"). Today: the `hw` module in e1000e/igb/igc/r8169, the `scsi` module in virtio, and the `probe` module in btusb. Phase 1 renames those modules: `hw` → `ctx`, btusb `probe` → `bind`. In virtio it writes `::scsi::` instead.

**Option A: bare names everywhere** (package = lib = directory).

```toml
# root Cargo.toml
[workspace.dependencies]
hw   = { path = "base/hw" }
sim  = { path = "base/sim" }
nvme = { path = "drivers/storage/nvme" }
nvme-model = { path = "drivers/storage/nvme/model" }

# drivers/storage/nvme/Cargo.toml
[package]
name = "nvme"
[dependencies]
hw.workspace = true
[dev-dependencies]
sim.workspace = true
nvme-model.workspace = true
```
```rust
use hw::{Mmio, DmaBuffer};
use nvme::{Config, Controller};
```

* `cargo test -p nvme`.
* Cleanest to read.
* Cannot be published under these names.
* An embedder vendoring us next to its own `pci` crate in one workspace gets a hard error and must rename *our* package.

**Option B (recommended): prefixed package, bare lib and dependency key.**

```toml
# root Cargo.toml: the prefix appears here, once per crate
[workspace.dependencies]
hw   = { package = "pure-hw",   path = "base/hw" }
sim  = { package = "pure-sim",  path = "base/sim" }
nvme = { package = "pure-nvme", path = "drivers/storage/nvme" }
nvme-model = { package = "pure-nvme-model", path = "drivers/storage/nvme/model" }

# drivers/storage/nvme/Cargo.toml
[package]
name = "pure-nvme"
[lib]
name = "nvme"
[package.metadata.drivers]
role = "driver"
[dependencies]
hw.workspace = true
[dev-dependencies]
sim.workspace = true
nvme-model.workspace = true
```
```rust
use hw::{Mmio, DmaBuffer};
use nvme::{Config, Controller};
use nvme_model::{ModelConfig, NvmeModel};
```
```toml
# an embedder whose kernel already has a `hw` crate
[dependencies]
nvme     = { package = "pure-nvme", git = "https://github.com/psyclyx/drivers" }
pure-hw  = { package = "pure-hw",   git = "https://github.com/psyclyx/drivers" }  # dependency key renames: `use pure_hw::..`
```

* Code, directories and dependency lines are bare.
* The prefix shows only in `[package] name`, the root table and `cargo -p`. Scripts accept `-p nvme` and map lib name to package name through metadata.
* Publishable.
* Never collides with an embedder's member names.
* The cost: a package/lib mismatch. A reader who runs `cargo add pure-nvme` writes `use nvme`. This is unusual but legal and documented.

**Option C: keep today's names, nest the directories only.**

```toml
[workspace.dependencies]
pure-hw   = { path = "base/hw" }
pure-nvme = { path = "drivers/storage/nvme" }
# drivers/storage/nvme/Cargo.toml
[package]
name = "pure-nvme"
[dependencies]
pure-hw.workspace = true
```
```rust
use pure_hw::{Mmio, DmaBuffer};
use pure_nvme::{Config, Controller};
```

* Least churn: no `.rs` edits in Phase 1.
* The prefix stays everywhere the owner dislikes it.

**A shorter prefix** (for example a 2–4 letter project word) can replace
`pure-` under B or C. It must be checked on crates.io. Avoid `pd-`
(USB Power Delivery) and `drv-` (Oxide Hubris's convention).

**Recommendation: B with `pure-` kept as the package prefix.** It is
already the project's published identity, and B confines it to one line
per crate. A rebrand is independent and can happen later by editing only
the root table and the `[package] name` lines. The rest of this document
uses B's spelling (`hw::`, `nvme::`). Under A or C, Phase 1 applies the
other spelling and every later phase is unchanged.

### D5. Execution model

The guiding rule: **the driver never chooses the caller's concurrency.**

* It exposes values that can live in different contexts.
* It exposes waits that complete when the caller says so.
* It exposes sync primitives under every async convenience.

**D5.1 Split `Hal` by capability; drop its associated types.**

```rust
pub trait Clock   { fn now(&self) -> Instant; }
pub trait Sleep: Clock {
    /// Nameable so a generic embedder can bound `for<'a> H::Delay<'a>: Send`.
    type Delay<'a>: Future<Output = ()> + 'a where Self: 'a;
    /// May complete early (on an interrupt, spuriously); drivers re-check.
    fn sleep(&self, d: Duration) -> Self::Delay<'_>;
}
pub trait Barrier { fn fence(&self, f: Fence); }
pub trait Diag {
    fn log(&self, level: Level, device: &'static str, args: fmt::Arguments<'_>) {}
    fn log_enabled(&self, level: Level) -> bool { level < Level::Debug }
    fn event(&self, e: &Event<'_>) {}
}
pub trait Hal: Sleep + Barrier + Diag {}          // blanket impl (Phase 5)
impl<T: Sleep + Barrier + Diag + ?Sized> Hal for T {}
```

* Drivers become `Controller<M: Mmio, D: DmaBuffer>`. Methods take the narrowest bound:
  * data path: `B: Barrier`;
  * waits: `H: Sleep + Diag`;
  * IRQ entry: nothing.
* Per-call buffers are a generic `D2: DmaBuffer`, not `H::Dma`.
* `NopHal` loses its type parameters.
* **Implementor burden.** There are 8 `Hal` impls today (sim, hal-baremetal, two boot crates, NopHal, two test hals, nvme's `TestHal`). For a nameable future, `hw` ships two ready ones:
  * `core::future::Ready<()>`, for embedders whose sleep blocks;
  * `hw::time::Deadline<'a, C>`, which is `Pending` until the clock passes the deadline and registers no waker, for poll-loop embedders.

  An executor-based embedder names its own timer type (`embassy_time::Timer`, `tokio::time::Sleep`, …).
* **Transition.** Phase 2A adds the four traits and keeps `trait Hal: Sleep + Barrier + Diag { type Mmio; type Dma; }`, so every driver still compiles. Phase 3 moves the drivers off `H::Mmio`/`H::Dma`. Phase 5 deletes the associated types and makes `Hal` the blanket alias.

**D5.2 Three contexts: control, data, irq.**

| Context | Owns | Calls | May wait / log |
|---------|------|-------|----------------|
| control | `Controller<M, D>` (configuration, lifecycle state, command channel) | `async fn` over `H: Sleep + Diag` | yes |
| data | queue values (`IoQueuePair`, `TxQueue`, `Stream`, `TransferRing`) | sync, `B: Barrier` | no |
| irq | `IrqHandle<M>`: `Clone`, register handle plus the masks fixed at attach | `take_irq(&self) -> Irq` (read and acknowledge the cause registers, return a plain `Copy` value) | no: it has no `hal` |

* The owner applies the result, either as `ctrl.on_irq(irq)` (state updates such as `get_link_status`, RX restart) or by handing `irq` to the queue that owns the completion. Because `take_irq` has no `Diag` parameter, "no formatting in IRQ context" is enforced by the type system, not by review.
* **Names are fixed** (resolves I2):
  * `irq_handle()` creates the handle;
  * `take_irq` reads and acks;
  * `on_irq` applies.
  * `irq_status(&self)` stays as a non-acknowledging peek where the spec has one.
* **Per-driver fixes:**
  * nvme: the admin vector's IRQ only wakes; `poll_admin` stays on the control value and no longer logs.
  * e1000e/igb/igc: `handle_icr` → `take_irq` + `on_irq`. The `RX_NEEDS_RESTART` RCTL write reads `STATUS.LU` instead of driver state.
  * r8169: `handle_irq` → `take_irq`.
  * hda: `handle_irq` is split. Stream bits go to the `Stream`s and RIRB bits to the controller.
  * ufs: `check_errors` → `take_irq` + `on_irq`.
  * sdhci: `take_irq` acks `INT_STATUS` with or without a request in flight; card-detect becomes `Irq::card_changed`. No logs.
  * apic: `IoApic::{eoi, mask, unmask}` take `&self`. The pre-0x20 RMW EOI is documented as needing the caller's per-IOAPIC exclusion, which is now visible in the signature (`&self` plus a doc'd invariant), not hidden behind `&mut`.
  * gic: `mask` gains a sync `mask_nowait(&self)` returning a token, plus `wait_rwp` as the async half.
* Where the hardware has one interrupt register and no separable state (pit, rtc-cmos, uart8250), the `Controller` can serve as its own handle when `M: Clone`. The names stay the same.

**D5.3 No forced executor, no forced synchronous boot, no forced granularity.**

* **Keep `async fn` for control paths.** The alternative, hand-written state machines per operation, would triple the control-path code. It would also make every embedder drive a different state-machine API, and gain nothing that `poll` on a future does not already give.
* **A future is a value.** An embedder with no executor polls it itself. `hw::exec` adds:
  ```rust
  /// Poll once with a no-op waker. The caller re-polls when it likes.
  pub fn step<F: Future + ?Sized>(f: Pin<&mut F>) -> Poll<F::Output>;
  /// Holds a pinned future and its output so a boot loop can poll many.
  pub struct Task<F: Future> { .. }  // `poll(&mut self) -> bool`, `take() -> Option<F::Output>`
  ```
  Together with `Sleep::Delay = Deadline`, this lets a boot loop run many bring-ups concurrently, interleaved with any other boot work, with no executor, no alloc and no threads:
  ```rust
  let hal = PollingHal::new(clock);                  // sleep() = Deadline
  let mut a = pin!(nvme_bring_up(&mut nvme, &hal));
  let mut b = pin!(ahci_bring_up(&mut ahci, &hal));
  let mut c = pin!(xhci_bring_up(&mut xhci, &hal));
  loop {
      let done = [step(a.as_mut()), step(b.as_mut()), step(c.as_mut())]; // (Task tracks Ready)
      kernel.other_boot_work();
      if all_ready(&done) { break }
  }
  ```
  The harness gets exactly this as a scenario (Phase 2B), so "concurrent bring-up without an executor" is a gated claim, not a sentence.
* **`Sleep::sleep` may complete early.** This is now in the trait contract. An interrupt-driven embedder wakes a device's sleeping futures from its IRQ, and `wait` re-checks the condition. So polling granularity is the caller's choice: `Bound::poll` is an upper bound on latency, not a schedule.
* **A blocking `sleep` (today's `BusyWaitHal`) still works** and gives a synchronous boot. That is the embedder's choice, no longer the only path.
* **Timer-shaped work returns a deadline instead of sleeping.** `watchdog(&mut self, hal, now) -> Instant` (the next time it wants to run) replaces igc's `next_watchdog()` constants. The caller schedules it however it schedules everything else.

**D5.4 `Send` and `'static`.**

* **Driver types are `Send` iff the caller's `M`/`D` are.** Drivers hold no `Rc`, `Cell` or raw pointers. Each family adds a compile-time test (`hw::testing::assert_send(&fut)`) that its main control futures are `Send` over `NopHal`/`ArrayMmio`/`HostDma`.
* **`hal-baremetal` gets `unsafe impl Send + Sync` for `VolatileMmio`/`CoherentDma`,** each with its safety argument: MMIO is the device's own concurrency; coherent DMA is caller-partitioned. That is the caller's side of the boundary, where `unsafe` already lives.
* **Futures borrow `&mut Controller` and `&H`; this is deliberate.** The borrow *is* the exclusion, so no lock is needed. A `'static`-spawn executor writes `async move { ctrl.enable(&hal).await?; Ok(ctrl) }`. ARCHITECTURE.md documents the pattern.
* **The subsys async traits** (`usb::HostController`, `i2c::I2c`, `bt_hci::Transport`, `tpm::Interface`) keep return-position `impl Future`. Converting them to GATs would make every adapter name its futures, for a benefit only generic embedders see. We revisit when return-type notation is stable. Concrete instantiations already get `Send` by auto-trait leakage.
* **Each driver README records the sizes of its main control futures** (`size_of_val`). An embedder that pins them in statics needs the number.

**D5.5 Long operations on shared values: sync primitives first, `async` as convenience.**

* **nvme.**
  * `submit_admin(&mut self, b: &B, sqe) -> Result<Cid>` and `poll_admin(&mut self, b) -> Completions` are the primitives.
  * `admin_command` becomes the documented 15-line wrapper.
  * An IPC-driven embedder (driver in its own process, commands arriving as messages) uses the primitives directly. It never holds a future across messages.
* **hda.** `exec_verb` splits the same way, over CORB/RIRB `push`/`update_rirb`. The command-mode escalation ladder (polling → bus reset → single command) becomes an `Escalation` value returned to the caller. The `allow_*` booleans become one `Config.verb_recovery` policy (D8.2).
* **usb.**
  * `impl<HC: HostController> HostController for &mut HC`, so a class driver can borrow the host and not own it.
  * The command mailbox and completion inbox stop dropping silently: a full inbox makes `poll` return `Backpressure`, and the caller drains before polling again.
  * `port_connect` is driven by a sync `PortMachine::on_status(now, status, change) -> Action`. Debounce, reset and address steps become actions the caller performs. The 2 s debounce becomes a deadline, not a held borrow.
  * `enumerate::port_connect` remains as the async wrapper.
* **bt-hci.**
  * `Controller` splits into `Control` (commands, inquiry, scan, connect) and `Data` (ACL/SCO/ISO send and receive, credits). Both are fed by one sync `Demux::push(packet)` that routes events to `Control` and data to `Data`.
  * The 2 KiB backlog goes away. `MAX_CONNECTIONS` becomes a const generic on `Data` that the caller picks.
* **ufs.** Device-management queries use the reserved tag through a `DevCmdSlot` value split off the transfer list at construction. A query borrows the slot, not the queue. `bring_up` takes `&mut [HwQueue]` only for the steps that program queues.

**D5.6 DMA hand-off and reclaim.**

* Every value that takes a `DmaBuffer` by value has `into_buffers(self) -> (..)` (or `into_buffer` when it holds one) that returns them. `DescRing::into_buffer` is already underneath.
* Buffer-per-region stays. AHCI's three regions per port and xHCI's ring plus ERST have different alignment and lifetime rules, and caller allocators differ.
* A driver never asks for a buffer it could carve from one it already has, when the spec puts the regions in one allocation (nvme's SQ/CQ stay separate: the spec allows them anywhere).

**D5.7 Microkernels and split address spaces.** These follow from D5.1–D5.6:

* Control, data and irq are separate values, each generic over only what it touches. They can live in different processes, each with its own `Mmio` mapping (`M: Clone` handles; `IrqHandle` is plain data plus a register handle).
* `Mmio` may be an IPC proxy. `probe` metrics report MMIO accesses per operation, which is the number a microkernel cares about.
* Data-path values expose their indices as a `Copy` snapshot (`state()`/`from_parts(buffers, state)`) where state is only ring indices (NVMe queue pair, virtqueue, NIC rings). A queue can then move between contexts with no driver involvement.

### D6. Instrumentation architecture

Nothing in this section adds code to a driver beyond what D7 already
removes. Every facility comes from one of three places.

**1. Wrapping the effect traits (`base/probe`, `no_std`, no alloc).**

* **Adapters.** `Traced<M, S>` (implements `Mmio` and `PortIo`), `TracedDma<D, S>` (implements `DmaBuffer`; records writes, reads and `sync_for_*` ranges) and `TracedHal<H, S>` (records fences, sleeps, events and logs). Each takes a caller sink `S: Sink` and a small region tag. Wrapping is a type change at the embedder's construction site. Without wrapping there is no code at all. With wrapping, it costs the sink call.
* **`Record`.** One enum covers MMIO and port accesses (tag, offset, width, value, direction), fences, DMA writes, reads and syncs (buffer tag, range), sleeps, and the `hw::Event`s below. Timestamps come from `Clock`.
* **Sinks.** `Sink::record(&self, at: Instant, r: &Record)` is the caller's. `probe` provides `CellRing<N>` (single-context ring buffer; `probe` is not a driver crate, so `Cell` is allowed) and `LogSink<H: Diag>` (formats through the caller's logger). `sim` provides a `Vec` sink.
* **Analysers.** These are pure functions over `&[Record]`. They run in tests, in a kernel's debug shell, or offline over a captured ring:
  * `audit::fences`: any MMIO write after a DMA write to a buffer without an intervening `Fence::DmaWrite` is a violation, unless the register map marks the register `ordered: false`.
  * `audit::sync`: every byte written to a buffer is covered by a `sync_for_device` before the next fence; every device-written byte read is covered by a `sync_for_cpu` since the last doorbell.
  * `decode::with(&RegMap)`: prints `wr32 CC <- {EN=1 CSS=0 MPS=0 IOSQES=6 IOCQES=4}`.
  * `metrics::Counters`: MMIO reads and writes per operation, fences, time slept, and per wait label the count, total and max elapsed against the bound.
  * `query`: today's `find_write`/`count_writes`/`writes` generalised, so the same assertions run on simulated traces and real-hardware captures.
* **Fault injection.** `Faulty<M, P: Plan>` wraps `Mmio`:
  * `GoneAfter { accesses }` (all-ones from then on: surprise removal);
  * `Stuck { offset, mask, value }`;
  * `DropWrites { offset }`;
  * `Flip { offset, bit, after }`.

  `FaultyHal<H>` adds clock jumps and early sleep returns. These work against **any** device, including real silicon in a lab, and against every model without per-model code. Model-level `inject(..)` stays for semantic device faults (a bad completion, a malformed descriptor) that only the model can express.

**2. Two structured events drivers already emit implicitly, through `hw`.**

```rust
#[non_exhaustive]
pub enum Event<'a> {
    /// Emitted once by `hw::wait` at the end of every bounded wait.
    Waited { device: &'static str, what: &'static str, bound: Bound,
             elapsed: Duration, outcome: Outcome /* Ready | TimedOut { last: Option<u64> } | Gone */ },
    /// Emitted by `hw::lifecycle::enter`.
    Entered { device: &'static str, from: &'static str, to: &'static str, stage: Stage },
    /// Emitted by `hw::ignore` where Linux discards a result (D8.6).
    Ignored { device: &'static str, what: &'static str, error: fmt::Arguments<'a> },
}
```

* **Every bounded wait in every driver** already goes through `hw::wait`. Once that function takes a label (D7.2), timeout diagnostics come for free:
  * which wait;
  * its bound;
  * how long it took;
  * the last register value it saw.

  This replaces per-driver "timed out, CSTS=…" logs.
* **Lifecycle transitions** go through `hw::lifecycle::enter(hal, &mut self.state, to)`. Each crate's `State` implements `Staged` (a `Label` plus `fn stage(self) -> Stage`, where `Stage` is the shared attach/handoff/reset/configure/running/stopped/failed vocabulary of the Lifecycle tables). So "log every state change of every driver" is one `Diag::event` impl.
* **Cost when unobserved.** `Diag::event`'s default is an empty `#[inline]` method, and `Event` is built only inside it. In release with `NopHal` or a caller that ignores events, no code is emitted. `asm-check` keeps proving the data path is untouched, and no event is ever emitted from the data path or the IRQ path.

**3. Data the drivers already have, made machine-readable.**

* Register maps (`hw::regs!`, D7.3) give tracing names, give the fence auditor the `ordered` attribute, and give models one source of offsets.
* `Timeouts` values give each wait label its bound for metrics.
* Quirk tables (`flags!` `ALL` with Linux names) let a sink print why a path was taken.

**What this replaces.**

| Today | After |
|-------|-------|
| `pure_sim::trace` and its 48 hand-written `Access` matches | `probe::query` |
| `Sim`'s private `Access` log | `Sim` implements `Sink` |
| Per-driver timeout logs | `Event::Waited` |
| The ad-hoc `Stats` in btusb, bt-hci and uas | Stay as protocol counters; MMIO and wait metrics come from `probe` |

### D7. Declarative and data-driven forms, and what the macros look like

The test for a macro: **a reader who has never seen its definition can
read the invocation as a table.** Every macro below takes rows and emits
items a reader would have written by hand. None of them hides control
flow. There are no proc macros, so `hw` keeps zero dependencies.

#### D7.1 Errors: one shared shape plus a vocabulary table

```rust
// in hw::error
pub trait Vocabulary: 'static {
    type Wait: Label;            type Invalid: Copy + Eq + Debug + Display;
    type Unsupported: Copy + Eq + Debug + Display;   type Fault: Copy + Eq + Debug + Display;
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<V: Vocabulary> {
    Timeout { waiting_for: V::Wait, timeout: Timeout },   // `Timeout` now carries `last`
    Gone,                                                 // was `ControllerGone`
    Invalid(V::Invalid),
    Unsupported(V::Unsupported),
    Device(V::Fault),                                     // CFS, HCE, PxIS, command status …
}
impl<V: Vocabulary> Error<V> { pub fn kind(&self) -> Kind { /* Timeout|Gone|Invalid|Unsupported|Device */ } }
impl<V: Vocabulary> From<Waited<V::Wait>> for Error<V> { /* Gone → Gone; Timeout → Timeout */ }
impl<V: Vocabulary> Display for Error<V> { /* one impl: "{device}: {timeout} waiting for {what}" … */ }
```

`hw::errors!` declares a crate's vocabulary. It emits the marker type,
the four enums with `Display`, `Label` (variant name as `&'static str`)
and `From<Invalid|Unsupported|Fault> for Error`, plus the aliases
`pub type Error = hw::Error<Vocab>;` and `pub type Result<T>`. Variant
construction and matching through the alias are unchanged
(`Error::Timeout { .. }`, `Error::Gone`).

* Extra top-level variants fold in by meaning:
  * nvme `Command { opcode, status }` → `Fault`;
  * nvme `State { .. }` and `Prp(..)` → `Invalid`;
  * ufs `Issue`/`Busy`/`Dead` → `Fault`.
* `Kind` gives every embedder one cross-driver classification, without errno and without per-driver matching.

#### D7.2 Waits: `Bound`, labels, `?`

```rust
pub struct Bound { pub limit: Duration, pub poll: Duration }   // const fn new(limit, poll)
pub async fn wait<H: Sleep + Diag + ?Sized, W: Label, T>(
    hal: &H, what: W, bound: Bound, probe: impl FnMut() -> Option<T>) -> Result<T, Waited<W>>;
pub async fn wait_field<..>(hal, what, mmio, reg, field, want, bound) -> Result<R, Waited<W>>; // and wait_bit
```

* **Effect on `Timeouts`.** Every `x` + `x_poll` pair becomes one `x: Bound`. Fixed delays stay `Duration`. `impl Default for Timeouts` is dropped (48 copies); `LINUX` is the name. Constructors read `Timeouts::LINUX` explicitly. `hw::time::{s, ms, us}` are `const fn` so the `LINUX` table reads as a table.
* **`Timeouts` lives in `ctrl.rs`** in every crate (resolves I5).
* **Test helpers.** Tests use `Timeouts { x: Bound::new(ms(5), us(10)), ..Timeouts::LINUX }`. Each crate keeps exactly one `fast()` in `tests/common`.
* **Call sites become one line plus `?`.** The four copies of the NIC `Hw::wait`/`wait_bit` wrappers, the 19 `from_wait` and the 10 `timed_out` helpers, and the 140 mapping lines all disappear.

#### D7.3 Register maps: `hw::regs!`

```rust
hw::regs! {
    /// The 8254's four byte ports (`include/linux/i8253.h`).
    pub map PIT {
        /// Channel 0's counter (port 0x40): the system tick.
        PIT_CH0: u8 @ 0x0;
        PIT_CH1: u8 @ 0x1;
        PIT_CH2: u8 @ 0x2;
        /// The control word register (write-only).
        PIT_MODE: ControlWord @ 0x3;
        /// The same port with `SC == 3`: the read-back command.
        PIT_READBACK: ReadBack @ 0x3;
    }
}
```

* **What it emits.** The `pub const PIT_CH0: Reg<u8> = Reg::new(0x0);` items a reader expects (unchanged API), plus `pub const PIT: RegMap = &[RegInfo { name: "PIT_CH0", offset: 0x0, width: W8, fields: <u8 as Fields>::FIELDS, ordered: true }, ..]`.
* **Annotations.** Row annotations cover what tooling needs:
  * `[n × stride]` for register arrays;
  * `[region]` for open-ended doorbell areas such as NVMe's `0x1000..`, with a run-time stride;
  * `[unordered]` for registers that never publish memory (audit D6).
* **Field names.** `bitfield!` gains an associated `FIELDS: &[FieldInfo]`. It already generates that list for `debug-fields`.
* **Models** import the same `regs` instead of hex literals (B8).

#### D7.4 PCI keys

* `hw::pci::PciKey { id, subsystem, revision, class }` comes with `PciKey::read_from(&impl PciConfig)`.
* `Config::for_pci(key: PciKey, ..what config space lacks) -> Option<Self>` everywhere:
  * `Option` because Linux's table may not bind;
  * the infallible class-matched drivers (nvme, xhci) still return `Some`.
* `for_pci_config` is deleted (15 one-liners). Callers write `Config::for_pci(PciKey::read_from(cfg))`.
* Quirk lookups are named `quirks_for(key)` (id → flags) and `board_for(key)` (id → board).
* `hw::pci::vendor::{INTEL, AMD, …}` (from `pci_ids.h`) ends the 14 copies of `0x8086`.

#### D7.5 Log prefixes

* `log!(hal, Warn, "bad crto:{:#x}", x)` expands to `Diag::log(hal, Level::Warn, crate::DEVICE, format_args!(..))`. Each `lib.rs` declares `pub(crate) const DEVICE: &str = "nvme";` once, and the compiler names it if it is missing.
* The 522 hand-typed prefixes go, as do the inconsistent ones.
* A sink can filter by device.

#### D7.6 Models and tests

* **`Device` methods take `cx: &mut Ctx`** (`Deref<Target = Bus>`, plus `now`). `clocked()` is gone (C8).
* **`sim::Presence`** (`present: bool`, `size`) with `guard(offset, width) -> Option<u64>` replaces 30 hand-written vanish guards. `vanish()` stays the API.
* **`sim::pci::ConfigBytes<N = 4096>`** (C2).
* **`sim::DMA_BASE`** replaces 31 `BusAddr(0x1000_0000)` literals.
* **Test conventions.** `tests/common` keeps `world`/`world_with`/`bring_up` (CLAUDE.md requires them). `world_with` always takes `(ModelConfig, Config)` by value.
* **NIC test helpers** shared across e1000e/igb/igc (`rings`, `rx_buffers`, `wait_link`, `frame`, `transmit`) move into the `intel-eth` family crate's `testing` module behind a `testing` feature that only dev-dependencies enable.

#### D7.7 Lifted primitives

| Primitive | Replaces |
|-----------|----------|
| `hw::tags::TagSet` | C3 |
| `hw::pci::{ExtCapabilities, find_ext_capability, pcie::{readrq_code, mps_code, Devctl, Lnkctl}}` | C1 |
| `spec/rtc` (`RtcTime`, civil-days arithmetic, BCD) | rtc-cmos, pl031, the ipmi BCD variant |
| `spec/eth` | C4 |
| `hw::ignore` | D8.6 |

Each lifted primitive brings its proptests and Kani harnesses with it.
New harnesses:

* the `TagSet` reserve/drain invariants;
* the ext-cap walk terminating within 480 headers;
* the civil-days round trip over the RTC range.

#### D7.8 Before and after: `pure-pit` (small driver)

**Before** (`error.rs`, 125 lines; `ctrl.rs` `Timeouts` 30 lines; `verify_counting` 23 lines):

```rust
// error.rs: Error, Wait, Invalid, Unsupported, 2×From, from_wait,
// 4×Display, core::error::Error, Result: 125 lines, abridged here
pub enum Error { Timeout { waiting_for: Wait, timeout: Timeout }, ControllerGone,
                 Invalid(Invalid), Unsupported(Unsupported) }
impl Error { pub const fn from_wait(what: Wait, e: WaitError) -> Self { match e {
    WaitError::Gone => Error::ControllerGone,
    WaitError::Timeout(t) => Error::Timeout { waiting_for: what, timeout: t } } } }
impl core::fmt::Display for Error { /* 4 arms */ }
impl core::fmt::Display for Wait { /* 1 arm */ }
impl core::fmt::Display for Invalid { /* 3 arms */ }
impl core::fmt::Display for Unsupported { /* 2 arms */ }
impl From<Invalid> for Error { .. }  impl From<Unsupported> for Error { .. }

// ctrl.rs
pub struct Timeouts { pub counting: Duration, pub counting_poll: Duration,
                      pub calibrate: Duration, pub calibrate2: Duration }
impl Timeouts { pub const LINUX: Self = Self {
    counting: Duration::from_millis(1), counting_poll: Duration::from_micros(10),
    calibrate: Duration::from_millis(10), calibrate2: Duration::from_millis(50) }; }
impl Default for Timeouts { fn default() -> Self { Self::LINUX } }

pub async fn verify_counting<H: Hal>(&self, hal: &H, channel: Channel) -> Result<u16> {
    let t = self.cfg.timeouts;
    let first = self.read_count(channel);
    let regs = self;
    wait_for(hal, t.counting, t.counting_poll, || {
        let c = regs.read_count(channel);
        (c != first).then_some(c)
    })
    .await
    .map_err(|e| {
        if first == 0xffff { Error::ControllerGone }
        else { Error::Timeout { waiting_for: Wait::Counting, timeout: e } }
    })?;
    Ok(first)
}
```

**After:**

```rust
// error.rs: the whole file (~40 lines with docs)
hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// arch/x86/kernel/i8253.c: "Modern chipsets can disable the PIT clock".
        Counting => "the latched count to change",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// Below 19 Hz, or zero.
        Frequency(u32) => "tick rate {} Hz has no 16-bit latch",
        /// `clockevents_config_and_register(.., 0xF, 0x7FFF)`.
        Delta(u16) => "one-shot delta {} outside 0xf..=0x7fff",
        Channel(u8) => "no channel {}",
    }
    /// What this driver does not do.
    pub enum Unsupported {
        Bcd => "BCD counting",
        ReadBack => "read-back on an 8253",
    }
    // no `enum Fault`: the PIT reports nothing (defaults to `hw::NoFault`)
}

// ctrl.rs
pub struct Timeouts {
    /// verify_counting: the latched count to change (Linux trusts the chipset).
    pub counting: Bound,
    /// `CAL_MS`, `CAL2_MS`: the pit_calibrate_tsc() windows.
    pub calibrate: Duration,
    pub calibrate2: Duration,
}
impl Timeouts {
    pub const LINUX: Self = Self { counting: Bound::new(ms(1), us(10)),
                                   calibrate: ms(10), calibrate2: ms(50) };
}

pub async fn verify_counting<H: Sleep + Diag>(&self, hal: &H, channel: Channel) -> Result<u16> {
    let first = self.read_count(channel);
    wait(hal, Wait::Counting, self.cfg.timeouts.counting, || {
        let c = self.read_count(channel);
        (c != first).then_some(c)
    })
    .await
    .map_err(|e| if first == 0xffff { Error::Gone } else { e.into() })?;
    Ok(first)
}
```

`regs.rs` becomes the `hw::regs!` block in D7.3. The four `bitfield!`
types are unchanged. A `Traced<PortWindow<_>>` around the caller's ports
now prints `wr8 PIT_MODE <- {SC=0 RW=3 MODE=2 BCD=0}`. Missing the
counting bound now produces `Event::Waited { device: "pit", what:
"Counting", outcome: TimedOut { last: None }, .. }` with no `log!` in the
driver. Net: about 125 + 30 → 40 + 12 lines, and the crate gains tracing,
names and wait metrics.

#### D7.9 Before and after: `pure-nvme` lifecycle (big driver)

**Before** (`ctrl.rs:462-654`, abridged): state handled by hand at every
exit, per-wait logging, and hand-matched `WaitError`.

```rust
pub async fn enable(&mut self, hal: &H) -> Result<(), Error> {
    let csts = self.csts();
    if csts.is_gone() { self.state = State::Failed; return Err(Error::ControllerGone); }
    … clear NSSRO …
    self.disable_inner(hal).await?;
    self.admin.reset();
    self.regs.write(AQA, ..); self.regs.write(ASQ, ..); self.regs.write(ACQ, ..);
    self.enable_inner(hal).await?;
    self.state = State::Ready;
    log!(hal, Info, "nvme: controller enabled (VS {}.{}.{}, MQES {}, DSTRD {}, quirks {:?})", …);
    Ok(())
}
async fn disable_inner(&mut self, hal: &H) -> Result<(), Error> {
    self.cc = self.cc.with(Cc::SHN, CC_SHN_NONE).with(Cc::EN, 0);
    self.regs.write(CC, self.cc);
    if self.cfg.quirks.contains(Quirks::DELAY_BEFORE_CHK_RDY) {
        hal.sleep(quirks::DELAY_BEFORE_CHK_RDY).await;          // linux: msleep(NVME_QUIRK_DELAY_AMOUNT)
    }
    let to = self.cap.get(Cap::TO) as u32;
    self.wait_csts(hal, Csts::RDY, 0, ready_timeout(to), Wait::NotReady).await
}
async fn wait_csts(&mut self, hal: &H, field: Field<u32>, want: u32,
                   timeout: Duration, what: Wait) -> Result<(), Error> {
    let poll = self.cfg.timeouts.ready_poll;
    match wait_field(hal, &self.regs, CSTS, field, want, timeout, poll).await {
        Ok(_) => Ok(()),
        Err(WaitError::Gone) => { self.state = State::Failed; Err(Error::ControllerGone) }
        Err(WaitError::Timeout(t)) => {
            self.state = State::Failed;
            let csts = self.csts();
            log!(hal, Error, "nvme: device not ready; aborting {:?}, CSTS={:#x}", what, csts.raw());
            if csts.is_set(Csts::CFS) { Err(Error::ControllerFatal { csts: csts.raw() }) }
            else { Err(Error::Timeout { waiting_for: what, timeout: t }) }
        }
    }
}
```

**After:**

```rust
impl hw::Staged for State {          // the Lifecycle table's stages, as data
    fn stage(self) -> Stage { match self {
        State::New => Stage::Attached,  State::Disabled => Stage::Reset,
        State::Ready => Stage::Running, State::ShutDown => Stage::Stopped,
        State::Failed => Stage::Failed } }
}

pub async fn enable<H: Sleep + Barrier + Diag>(&mut self, hal: &H) -> Result<()> {
    self.guard(hal, async |c| {
        if c.csts().is_gone() { return Err(Error::Gone) }
        … clear NSSRO …
        c.disable_inner(hal).await?;
        c.program_admin_queue();                    // AQA, ASQ, ACQ
        c.enable_inner(hal).await
    }).await?;
    lifecycle::enter(hal, &mut self.state, State::Ready);   // Event::Entered{nvme, Disabled→Ready}
    log!(hal, Info, "enabled (VS {}, MQES {}, DSTRD {}, quirks {:?})", self.vs, …);
    Ok(())
}
async fn disable_inner<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
    self.cc = self.cc.with(Cc::SHN, CC_SHN_NONE).with(Cc::EN, 0);
    self.regs.write(CC, self.cc);
    if let Some(d) = self.params.delay_before_chk_rdy { hal.sleep(d).await }  // quirk resolved to a value
    self.wait_csts(hal, Wait::NotReady, Csts::RDY, 0, self.ready_limit()).await
}
async fn wait_csts<H: Sleep + Diag>(&self, hal: &H, what: Wait, field: Field<u32>,
                                    want: u32, limit: Duration) -> Result<()> {
    let bound = Bound::new(limit, self.cfg.timeouts.ready_poll);
    wait_field(hal, what, &self.regs, CSTS, field, want, bound).await
        .map(drop).map_err(|e| self.fatal_or(e.into()))
}
/// A wait that timed out on a controller reporting CFS failed because of the CFS.
fn fatal_or(&self, e: Error) -> Error {
    let csts = self.csts();
    if matches!(e, Error::Timeout { .. }) && csts.is_set(Csts::CFS) { Fault::Fatal { csts }.into() } else { e }
}
/// Run a control step; any error enters `Failed` (one place, not one per exit).
async fn guard<H: Diag, T>(&mut self, hal: &H, f: impl AsyncFnOnce(&mut Self) -> Result<T>) -> Result<T> {
    let r = f(self).await;
    if r.is_err() { lifecycle::enter(hal, &mut self.state, State::Failed) }
    r
}
```

What moved where:

| Before | After |
|--------|-------|
| `self.state = State::Failed` at 7 exits | one `guard` |
| per-wait `log!` with the CSTS value | `Event::Waited { outcome: TimedOut { last: Some(csts) } }` from `wait_field` |
| `WaitError` matching | `?`/`into()` |
| the quirk flag | a value resolved at attach (`params.delay_before_chk_rdy`, D8.3) |
| "nvme: " | `crate::DEVICE` |

The Lifecycle table in `lib.rs` stays prose: it is for humans. The
`Staged` impl is the same table for machines.

### D8. Linux-isms: rules and their application

* **D8.1 No errno, no strings.**
  * Delete `ErrorKind::errno()` and `AbortSource::errno()`. A Linux glue layer maps `Kind`/`ErrorKind` itself, and the mapping table moves to the i2c README.
  * Replace the NIC crates' `Config(&str)`/`Unsupported(&str)` with typed variants.
  * Replace `Hub::irq`'s `Some(0)` sentinel with an enum.
  * Give xhci's `Unsupported` a payload.
* **D8.2 Every tunable is `Config`.**
  * Retry counts go into `Config.retries: Retries` (with `Retries::LINUX`), following pure-usb's existing shape.
  * Literal sleeps and loop bounds go into `Timeouts`.
  * Fixed capacities become const generics the caller picks (bt-hci connections, the r8169 ring ceiling).
  * Escalation ladders that Linux runs inside the driver (ufs `err_handler`, hda command-mode fallback) return the next step (`Escalation`) and stop after one step when `Config.recovery = Recovery::Manual`. `Recovery::Linux` keeps today's automatic ladder, so the default behaviour does not change.
  * Applies to every item listed in L4.
* **D8.3 Quirks are resolved once, by table, and read as values.**
  * (a) `Quirks` is computed at attach from the id tables, and at identify for identify-keyed tables. It is never mutated after that. What a driver discovers at run time (uart8250 `Bugs`, sdhci "ADMA failed", xhci spurious success, e1000e's run-time `flags2`) goes in a separate `Detected` value, so the caller can always tell configuration from observation.
  * (b) A quirk that selects a value resolves to a field of a `Params` struct at attach, such as `delay_before_chk_rdy: Option<Duration>` or `io_sqe_shift`. The flag stays for display and cross-reference; code reads the value.
  * (c) A quirk that masks capabilities is a table:
    ```rust
    const CAP_MASKS: &[(Quirks, Field<u32>, Mask)] = &[
        (Quirks::BIT32_ONLY, Cap::S64A,  Mask::Clear),
        (Quirks::NO_NCQ,     Cap::SNCQ,  Mask::Clear),
        (Quirks::YES_NCQ,    Cap::SNCQ,  Mask::Set),
        …                                                  // ahci ctrl.rs:374-401, 10 rows
    ];
    ```
  * (d) Chip-version ladders become per-version info rows, one `const` table keyed on `MacType`/`MacVersion`. Each column names a behaviour (`quiesce: Quiesce::{Npq, StopReq, RxDvGate}`, `jumbo: Jumbo::{..}`, `rxcfg: u32`), and code reads `self.chip.quiesce`. Sequences that genuinely differ stay code: one function per variant, chosen by the enum in the row, never a nested `match` on the version. Applies to e1000e (32 ladders) and r8169 (17 ladders plus 21 `in_range`). r8169's `MacOp`/`OnVersions` programs are the model to extend.
  * (e) The xhci `pci_quirks` if-chain becomes a table.
* **D8.4 The Intel family is carved by concern, not by Linux file.**
  * `intel-eth` gets one module per hardware concern: `mdic`, `nvm`, `semaphore`, `descriptors`, `itr`, `rss`, `filters`, `stats`.
  * e1000e's `i82571.rs`/`ich8lan.rs` dissolve into those modules plus e1000e's own per-concern modules keyed by the info rows. Function names say what the function does, not which chip (`get_cfg_done_82571` → `nvm::wait_cfg_done` with the row's `cfg_done: CfgDone::Eemngctl`).
  * The `Hw<'a, H>` context shrinks to what each concern needs (register handle, sleep).
* **D8.5 Linux flag-words and work lists become typed state.**
  * uas `CmdState` bits → `enum CmdPhase` per tag, with an explicit pending-action list.
  * i8042 `ps2` flags → `enum Ps2State`.
  * The uart8250 shadow registers stay. They are the hardware's write-only registers, which is a hardware fact, not a Linux one. The struct is documented by what it mirrors, not by `struct uart_8250_port`.
  * ipmi `SystemInterface` methods are renamed to the lifecycle words, and `step` takes `now: Instant`, not elapsed microseconds.
  * r8169 `FwAccess::delay_ms` → `Sleep`.
  * hda fixups keep their tables and callbacks (that is Linux's knowledge). Index chaining becomes slices of fixups.
* **D8.6 No silent discards.** `hw::ignore(hal, Wait::X /* or a label */, result)` replaces `let _ = …await` where Linux ignores a return. It emits `Event::Ignored` and is otherwise a no-op. The `// linux:` citation stays beside it.
* **D8.7 Names.**
  * Public `probe` methods become `attach` (constructor-like), `identify` (reads the device) or `detect` (presence test), by what they do.
  * igc's separate `probe()` folds into `new` plus `identify`.
  * `watchdog` keeps its name but returns its next deadline (D5.3).

### D9. Not changed, and why

* **`Reg`, `bitfield!` and `flags!` are unchanged.** They are readable, verified and cheap. `regs!` emits the same `Reg` consts.
* **No proc macros.** `hw` keeps zero dependencies and fast builds, and a `macro_rules!` table is greppable.
* **Accessors (`config()`, `quirks()`, …) stay hand-written.** That is 422 lines, but a macro would hide part of the public API from a reader.
* **The Lifecycle, Who-owns-what and Concurrency sections of `lib.rs` stay prose.** They are the reader's map. `Staged` makes the stages machine-readable without replacing the table.
* **The private ring types stay:**
  * xhci's segmented TRB rings with link TRBs;
  * the HDA CORB/RIRB;
  * virtio split/packed.

  Their geometry differs from `DescRing`, and pass 2 already recorded why.
* **Per-model wasm demos stay.** They are documentation of each device, 4,140 lines of scripts with no shared logic worth lifting. Only the header boilerplate is trimmed.
* **virtio is one crate with features, not eight crates** (D1).
* **PCI function drivers do not depend on `subsys/pci`** (D2).
* **No `Carve`/sub-buffer abstraction for DMA** (D5.6).
* **The subsys async traits keep RPITIT** (D5.4).
* **`Timeouts::LINUX` keeps its name.** It states where the numbers came from.

---

## 3. Execution plan

### Ground rules for every phase

* **The gate**, before any phase is declared done:
  * `scripts/check.sh` (full: fmt, clippy `-D warnings`, nextest and doctests, docs, wasm32 and `x86_64-unknown-none` builds, the new `deps` rule check, Kani for every no_std crate);
  * `scripts/qemu-run.sh`;
  * `scripts/qemu-run-x86.sh`;
  * `scripts/asm-check.sh`.

  All four must pass. A phase agent iterates with `--fast -p`.
* Performance is a design property: keep data paths allocation-free, branch-light and inlined, and check that the benches still compile (they're built by clippy --all-targets); no benchmark runs are required.
* **Kani** stays green. Harnesses move with the code they prove; none is deleted without a replacement.
* **Ownership** is by directory. An agent edits only what its brief lists, plus one-line registrations in shared files (root `members`, `[workspace.dependencies]`, harness feature lists, `qemu-run*.sh`, root README rows). It re-reads a shared file immediately before each edit.
* **No `git commit`** by agents. The owner commits between phases.

Sizes: **S** < 500 lines changed, **M** 500–2,000, **L** 2,000–6,000, **XL** > 6,000 (mostly mechanical).

### Phase 0: preconditions (owner)

* The display and USB II agents have finished. The tree passes the full gate. The owner commits.
* The owner picks a naming option from D4 (A, B or C, and the prefix word).

### Phase 1: mechanical restructure (one agent, nothing else running)

**Brief.** Apply D3 and the chosen D4 option, and nothing else. No behaviour change.

1. `git mv` every crate to its D3 path, with models into `model/`. Do not create the new crates yet.
2. **Root `Cargo.toml`:**
   * the `members` list grouped by layer;
   * `exclude = ["harness/boot-qemu", "harness/boot-qemu-x86"]`;
   * a `[workspace.dependencies]` entry for **every** internal crate, in the chosen spelling.

   **Every crate `Cargo.toml`:** every `path = "../pure-x"` becomes `x.workspace = true`, and each gets `[package.metadata.drivers] role`. Under A or B, add `[lib] name` and rename the dependency keys.
3. **The two boot crates.** Fix their dependency paths, their own `Cargo.lock`s and `.cargo/config.toml` runner paths (`../../scripts/…` becomes `../../../scripts/…`), and the feature lists.
4. **Under A or B, sed the Rust paths.** `pure_x::` → `x::` across all `.rs` and `.md` files, including doc comments and `examples/` headers. Rename the colliding local modules: `hw` → `ctx` in e1000e/igb/igc/r8169, btusb `probe` → `bind`; virtio uses `::scsi::`. Remove the four `pub use pure_scsi`/`pub use pure_fb` re-exports and point users at the real crate.
5. **Scripts** derive crate sets from `cargo metadata --no-deps --format-version 1 | jq` by `role`, not from names. Add `jq` to `nix/shell.nix`.
   * `check.sh`: the no_std set is roles {core minus sim, spec, subsys, family, driver}. `-p <name>` accepts the lib or package name and adds its model through `metadata.drivers.model-of`. Add the new `deps` step (D2).
   * `kani.sh`, `asm-check.sh`, `qemu-run*.sh`, `qemu-screendump.sh`: paths and package names.
6. **Docs:** path references in `README.md` (table regrouped by layer), `ARCHITECTURE.md`, `docs/agent-brief.md`, the crate READMEs and the boot READMEs. Historical cohesion-pass docs are not rewritten.

**Acceptance.** The full gate passes. `git diff --stat -M` shows renames, Cargo.toml edits and path seds only. `cargo test --workspace` reports the same test count as before the move. Kani harness count unchanged. Both QEMU runs show the same PASS list.

**Size: XL, but mechanical.** About 73 directory moves and about 110 manifests. Under A or B, a sed over about 1,500 files.

### Phase 2A: the `hw` foundation (one agent, exclusive)

Must land before everything else in Phases 2B, 2C and 3.

**Owns:** `base/hw`, `base/sim` (API only), `harness/hal-baremetal`, the boot crates' `hal.rs`, and every `Hal` impl. It may touch other crates only mechanically to keep them compiling: `Device` signatures and `Sleep` impls.

* **`hw`:**
  * D5.1 traits, with `Hal` keeping its associated types for now;
  * `exec::{step, Task}`, `time::{Deadline, s, ms, us}`;
  * `Bound`, `Label`, labelled `wait`/`wait_field`/`wait_bit` returning `Waited<W>`. The old signatures are kept as `#[deprecated]` shims until Phase 5;
  * `Timeout { after, last }`;
  * `Error<V>` + `Vocabulary` + `Kind` + `errors!`;
  * `Event`, `Diag::event`, `lifecycle::{Stage, Staged, enter}`, `ignore`;
  * `regs!` + `RegMap`/`RegInfo`, and `bitfield!`'s `FIELDS`;
  * `tags::TagSet`;
  * `pci::{ExtCapabilities, find_ext_capability, pcie::*, PciKey, vendor}`. `subsys/pci` switches to re-exporting the walk;
  * `log!` with `crate::DEVICE`: add the const to every crate, a one-line edit each;
  * `testing::assert_send`.
* **`sim`:** `Ctx` in `Device` (mechanical signature edit in all 33 models), `clocked` removed (the 5 models use `cx.now`), `ConfigBytes<N>`, `Presence`, `DMA_BASE`.
* **`hal-baremetal`:** `Send`/`Sync` impls with safety comments; `PollingHal` (sleep = `Deadline`).

**Acceptance.** Gate green. **No driver behaviour change:** test counts are equal and QEMU output is identical apart from log-prefix formatting. `asm-check` instruction counts unchanged. New Kani harnesses for `TagSet`, the ext-cap walk bound and `Bound` arithmetic. `hw` README documents the charter of D1.

**Size: L.**

### Phase 2B and 2C (two agents in parallel, after 2A)

**2B: harness.** Owns `harness/*`.

* Create `harness/scenarios` (`qemu-scenarios`: the arch-neutral scenarios and the runner). Both boot crates depend on it, and the duplicated scenario files are deleted.
* Replace the private PCI enumerators with `subsys/pci`.
* Use `pure-uart8250`/`pure-pl011` for the consoles.
* Add the **concurrent bring-up scenario** on both architectures: nvme + ahci + virtio-blk on aarch64; nvme + ahci + hda on x86. It runs on `PollingHal` with `hw::exec::Task` and a round-robin loop that also does unrelated work, and asserts that all three complete with interleaved progress.
* Add the `Send` compile tests over `hal-baremetal` types.

Acceptance: gate green, the same PASS list plus the new scenario. About −2,300 lines. **Size: M.**

**2C: `probe`.** Owns `base/probe` and `base/sim` (tracing internals only; its API stays compatible).

* Create `base/probe` per D6: adapters, `Record`, sinks, `audit::{fences, sync}`, `decode`, `metrics`, `query`, `Faulty`/`FaultyHal`, all with proptests.
* Re-base `Sim` on `probe` records. `Sim` now records DMA writes and syncs too.
* `sim::trace` becomes a thin re-export of `probe::query`.
* Add one end-to-end test that runs `audit::fences` over the pure-nvme scenario via `tests/` in `probe`, with nvme as a dev-dependency.

Acceptance: gate green; the auditor finds an injected missing fence in a deliberately broken test driver. **Size: L.**

### Phase 3: family migrations (eight agents in parallel, after 2A; 2B and 2C may still be running)

**Every family agent applies to each crate it owns:**

* D5.1: drivers generic over `M`/`D`, no `H::Mmio`/`H::Dma`, narrowest bounds.
* D5.2: `IrqHandle`/`take_irq`/`on_irq`.
* D5.6: `into_buffers`.
* D7.1: `errors!`.
* D7.2: `Bound`, labelled waits, delete the local wait wrappers and `from_wait`.
* D7.3: `regs!`; models import `regs`.
* D7.4: `PciKey`/`for_pci`.
* D7.5: drop the log prefixes.
* D7.6: test and model conventions.
* `Staged` for each `State`.
* The D8 rules within its crates.
* README updates (tiers, future sizes).

Its own scenario files in `harness/scenarios` are part of its ownership.

**The family-specific items:**

| Agent | Owns | Family-specific items | Size |
|-------|------|-----------------------|------|
| **F1 storage** | nvme, ahci, ufs, sdhci (+ models) | TagSet in ahci and ufs. nvme `submit_admin`/`poll_admin` primitives (D5.5) and quirk → `Params`. ahci `CAP_MASKS` table, retry and debounce constants → `Config`. ufs retries → `Config.retries`, `DevCmdSlot`, `err_handler` → `Escalation`. sdhci idle-IRQ ack, no logs in the IRQ path, `Detected`. | L |
| **F2 net** | e1000e, igb, igc, r8169, usb-ncm's Ethernet bits only through `eth` (+ models); creates `spec/eth`, `drivers/net/intel-eth` | C4 split. D8.3d info rows for e1000e and r8169. D8.4 carving. typed errors (D8.1). igc ext caps from `hw::pci`, `ExtConfig` deleted. r8169 PCIe helpers from `hw::pci::pcie`. `watchdog` deadlines. NIC test helpers into `intel-eth::testing`. | XL |
| **F3 usb + bluetooth** | usb, xhci, usb-uas, usb-ncm, usb-audio, btusb, bt-hci (+ usb-model, xhci-model, bt-hci-model, btusb-model) | C10 (`XhciHost` → `xhci::hcd`). `&mut HC` impl, lossless inbox, `PortMachine` (D5.5). usb class features. Descriptor-walk duplicates → `usb::DescriptorHeaders`/`common_endpoints`. uas `CmdPhase`. bt-hci `Control`/`Data`/`Demux`. This is the biggest; it may split into F3a (usb core + xhci) and F3b (classes + bluetooth) if the owner has a ninth slot, with F3a landing the `HostController` changes first. | XL |
| **F4 i2c + hid** | i2c, i2c-designware, i2c-i801, i2c-hid (+ models, i2c-model); creates `spec/hid` | D8.1 (no `errno()`; i801 `Failed` gets real variants). `spec/hid` seeded from i2c-hid's `rdesc` plus the shared class vocabulary; i2c-hid uses it. `i2c-model` gains `sim`. | M |
| **F5 x86 platform + RTC** | pit, hpet, apic, rtc-cmos, pl031, uart8250, i8042 (+ models); creates `spec/rtc` | Calendar and BCD → `spec/rtc`. apic `IoApic` `&self`. i8042 retries → `Config`, `Ps2State`. uart8250 `Detected` (`Bugs`). hpet/pit/rtc-cmos models use `cx.now`. | M |
| **F6 ARM platform + firmware interfaces** | gic, arm-timer, pl011, tpm, ipmi (+ models) | gic `mask_nowait`/`wait_rwp`. tpm `RETRY` and intervals → `Config`. ipmi `step(now)`, renames. pl011 logs get a device prefix. | M |
| **F7 sound, display, virtio** | hda, virtio, fb, bochs, simplefb (+ models) | hda verb submit/poll split, `Escalation`, stream IRQs to `Stream`s. virtio device features (C7), gpu ↔ `fb::Format`, the 8 near-identical `wait` closures → one `exec_on(vq, token, bound)` helper. bochs and simplefb follow the D7 forms. | L |
| **F8 pci + scsi** | subsys/pci (+ model), spec/scsi; creates `spec/scsi/model` | pci adopts all D7 forms and the CRS back-off → `Timeouts`. `scsi-model` (SCSI disk target) with tests. Adoption by the usb, virtio and ufs models happens in Phase 4. | M |

**Acceptance per agent.**

* Gate green.
* The crate-level checklist in a final report: zero `H::Mmio`/`H::Dma`, zero `from_wait`/`timed_out`, zero hand-typed log prefixes, zero `quirks |=` after attach, zero literal retry loops, one `IrqHandle` per interrupting device.
* Kani harness count ≥ before.
* `src/` lines measured before and after and reported.

### Phase 4: cross-family follow-ups (up to six agents in parallel, after Phase 3 and 2C)

| Agent | Work | Size |
|-------|------|------|
| P4-a (F3's crates) | pure-usb `hid` feature on `spec/hid`; usb-model BOT and UAS disks on `scsi-model` | M |
| P4-b (F1's models) | ufs-model on `scsi-model` | S |
| P4-c (F7's models) | virtio-model on `scsi-model` | S |
| P4-d (F6's ipmi) | ipmi BCD on `spec/rtc` | S |
| P4-e (all families, one agent per family as in Phase 3) | One `probe` audit test per driver: run its main bring-up scenario under `TracedHal` + `TracedDma` + `Traced` and assert `audit::fences` and `audit::sync` are clean. Run its fault plans (`GoneAfter` at every access index of attach, bounded by a proptest) and assert `Error::Gone`/`Kind::Gone` with no panic. | M per family |
| P4-f | `harness/scenarios` turns on a `LogSink` + `metrics` summary at the end of each QEMU run: per-device wait counts, max elapsed per label, MMIO per operation | S |

Expect P4-e to find real fence and sync gaps. Each one is fixed in the
owning crate with a regression test.

### Phase 5: shims, docs, final gate (one agent, nothing else running)

* Delete the deprecated `wait_*` shims and `Hal`'s associated types, and make `Hal` the blanket alias.
* Update CLAUDE.md, ARCHITECTURE.md and the agent brief per Section 4.
* Regenerate the root README table.
* Write the outcome appendix to this document: lines before and after per category of 1.1, the Kani count, the audit findings.
* Run the full gate.

**Size: M.**

### Ordering summary

```
Phase 0 ─▶ Phase 1 ─▶ 2A ─┬─▶ 2B ─────────────────────┐
                          ├─▶ 2C ──────────────┐      │
                          └─▶ F1 … F8 (parallel)┴─▶ Phase 4 ─▶ Phase 5
```

---

## 4. Updates to the standing documents (describe; Phase 5 makes them)

**CLAUDE.md**

* **Commands:** `-p <name>` takes bare names. Add the `deps` gate step.
* **"Rules for driver crates", first bullet:** "zero dependencies beyond `pure-hw`" becomes "dependencies only as D2 allows: `hw`, `spec` crates, its family crate, the subsys it plugs into; never another driver". The role is declared in `[package.metadata.drivers]`.
* **Control path:** waits are `hw::wait`/`wait_field`/`wait_bit` with a `Wait` label and a `Bound`, and their errors convert with `?`. `Timeouts` lives in `ctrl.rs`, holds `Bound`s and plain `Duration`s, and has no `Default`. Retry counts live in `Config.retries`. Fixed capacities are const generics.
* **Shared shapes:**
  * `Config::for_pci(PciKey, ..) -> Option<Self>`; no `for_pci_config`.
  * Errors via `hw::errors!` (`Timeout`, `Gone`, `Invalid`, `Unsupported`, `Device`).
  * `irq_handle`/`take_irq`/`on_irq`.
  * `into_buffers`.
  * `State: Staged`, with transitions through `lifecycle::enter`.
  * `log!` without a prefix and `pub(crate) const DEVICE`.
  * Quirks resolved once by table, with run-time findings in `Detected`.
  * Ignored results through `hw::ignore`.
  * Register maps through `hw::regs!`.
* **Effect bounds:** generic over `M: Mmio`/`D: DmaBuffer`, never `H::Mmio`. Data path `B: Barrier`; waits `H: Sleep + Diag`; the IRQ entry takes no `hal`.
* **Device models:** `Device` takes `cx: &mut Ctx`. `sim::Presence` for vanish. `ConfigBytes<N>`. Models import the driver's `regs`.
* **New bullet:** "Instrumentation is the caller's: never add tracing, counters or debug logging to a driver; if `probe` cannot see something, add an `hw::Event` or a register-map attribute."
* **Working in this repo:** the tree layout (D3) and where a new crate goes; "the role table in ARCHITECTURE.md decides where shared code lives".

**ARCHITECTURE.md**

* **"The contract":**
  * Rule 1 is restated as the layer and dependency rules (D1–D2 tables).
  * Rule 3 adds: `Sleep` may complete early; a blocking sleep is the embedder's choice.
  * Rule 4 adds the three contexts (D5.2).
  * Rule 5 lists the split traits.
* **"Layers inside a driver crate":** new paths (`drivers/<class>/<dev>/`, `model/`). `regs.rs` uses `regs!`. `error.rs` is an `errors!` table.
* **New section "Execution model":**
  * contexts;
  * `Task`/`step`/`Deadline`;
  * concurrent bring-up without an executor;
  * the `async move` pattern for `'static` executors;
  * `Send` rules;
  * sync primitives under every long `async fn`;
  * deadlines instead of timer tasks;
  * reclaim;
  * microkernel placement.
* **New section "Observability"** (D6): the adapters, events, analysers, fault plans, and the zero-cost argument.
* **"Every driver crate reads the same way":** updated per the CLAUDE.md shapes above. The `for_pci` paragraph is rewritten around `PciKey`. The "command channel" paragraph adds that the sync pair is public API.
* **"Verification tiers":** T2 gains "passes `probe` fence and sync audits and the `GoneAfter` sweep".
* **"Simulation and wasm":** `Ctx`, and `Sim` recording through `probe`.

**docs/agent-brief.md**

* **"Read first":** add `docs/cohesion-pass-4.md` §2 (the decisions) in place of pass 3's conventions list. Add `base/probe`.
* **"Deliverables":** new paths. Model at `<driver>/model/`. Scenario in `harness/scenarios/<dev>.rs` behind a feature of `qemu-scenarios`, registered in whichever boot crate runs it. The `errors!`/`regs!`/`Bound` forms. An audit test (Phase 4 shape). README records future sizes.
* **"Non-negotiables":** the dependency rule restated per D2; "no instrumentation code in drivers"; "no `quirks |=` after attach"; "every tunable in `Config`".
* **"Final report":** add the D2 dependency edges the crate introduced, and any new `hw::Event` or register-map attribute it needed.

---

## Phase 2A notes (the `hw` foundation as built)

Phase 3 agents: this section is the API you write against. Where it
differs from Section 2, this section wins. `base/hw/README.md` has the
tour; every item below has a rustdoc example.

### What landed

| Item | Where | Signature / shape |
|------|-------|-------------------|
| Split effect traits | `hw::hal` (re-exported at the root) | `Clock { now }`, `Sleep: Clock { type Delay<'a>; sleep(d) -> Delay }`, `Barrier { fence }`, `Diag { log(level, device, args), log_enabled, events_enabled, event }`, `Hal: Sleep + Barrier + Diag { type Mmio; type Dma }` |
| Time | `hw::time` | `Instant` (moved; `hw::Instant` unchanged), `const fn s/ms/us/ns`, `Deadline<'a, C: Clock>` (`at`, `after`) |
| No-executor polling | `hw::exec` | `step(Pin<&mut F>) -> Poll`, `Task<'a, F> { new(Pin<&mut F>), poll() -> bool, is_done(), take() }` |
| Labelled waits | `hw::wait` | `until(hal, what, bound, probe)`, `field(hal, what, mmio, reg, field, want, bound)`, `bit(hal, what, mmio, reg, bit, want, bound)` → `Result<T, Waited<W>>`; `Bound { limit, poll }` (`new`, `with_limit`, `deadline`, `max_probes`); `Waited::{TimedOut { what, timeout }, Gone { what }}` |
| Old waits | `hw::wait::{wait_for, wait_field, wait_bit, WaitError}` | unchanged behaviour, `#[deprecated]`, emit no events |
| Errors | `hw::error` | `Timeout { after, last: Option<u64> }` + `Timeout::new(after)`; `Error<V: Vocabulary> { Timeout { waiting_for, timeout }, Gone, Invalid, Unsupported, Device }`; `Kind`; `Never`; `From<Waited<V::Wait>>`; `errors!` |
| Events | `hw::event` | `Label { const DEVICE; fn name(&self) }`, `Event::{Waited, Entered, Ignored}` (`#[non_exhaustive]`, `Display`), `Outcome`, `ignore(hal, what, result)` |
| Lifecycle | `hw::lifecycle` | `Stage::{Attached, Handoff, Reset, Configured, Running, Stopped, Failed}`, `Staged: Label`, `enter(hal, &mut state, to)`, `staged!` |
| Register maps | `hw::regmap` | `regs!`, `RegMap = &'static [RegInfo]`, `RegInfo { name, offset, width, fields, shape, ordered }`, `Width`, `Shape::{One, Array, Region}`, `FieldInfo`, `Fields` (implemented by `bitfield!` and the integers), `lookup(map, offset) -> Option<Hit>` |
| Tags | `hw::tags` | `TagSet<T: Mask = u32>` (`with_count`, `with_usable`, `reserve`, `reserve_in`, `reserve_tag`, `release`, `release_mask`, `take_all`, `drain(done) -> Drain`), `Drain::of(mask)` |
| PCI | `hw::pci` | `ExtCapability`, `ExtCapabilities`, `ext_capabilities`, `find_ext_capability`, `ext_cap_{id,ver,next,header}`, `PCI_CFG_SPACE_{SIZE,EXP_SIZE}`, `PCI_FIND_EXT_CAP_TTL`; `PciKey { id, subsystem, revision, class }` (`new`, `with_*`, `read_from`); `pci::vendor::*`; `pci::pcie::{ExpCap, Devctl, Lnkctl, mps_code, readrq_code, mps_bytes, PCI_EXP_*}` |
| Logging | `hw::log!` | expands to `Diag::log(hal, level, crate::DEVICE, format_args!(..))` behind `log_enabled` |
| Tests | `hw::testing` | `assert_send(&T)`, `assert_sync(&T)` |
| Sim | `sim` | `Ctx` (`Deref<Target = Bus>`, `now()`, `wake_at`, `new`, `at`, `set_now`); `Device::{mmio_read, mmio_write}(&mut self, cx: &mut Ctx, ..)`, `Device::tick(&mut self, cx) -> Option<Instant>`; `clocked()` gone; `catch_up(model, cx)`; `Presence { new, vanish, is_present, guard, accepts }`; `DMA_BASE`; `pci::ConfigBytes<const N = 256>` with `ConfigBytes::extended()` (4 KiB) and `add_ext_capability`; `Sim::{events, device_logs, sleep}`; `with_device` hands the closure `&mut Ctx` |
| Bare metal | `hal-baremetal` | `PollingHal<C>` (`Delay = Deadline`); `Send`/`Sync` for `VolatileMmio`/`CoherentDma` with safety arguments |

### Decisions that differ from the plan, and why

* **The labelled waits are `wait::until`/`wait::field`/`wait::bit`**, not
  `wait`/`wait_field`/`wait_bit`: the old names stay occupied by the
  deprecated shims until Phase 5, and a renamed-later API would make every
  Phase 3 call site change twice. Module-qualified, they read as what they
  do (`wait::bit(hal, Wait::Ready, &regs, CSTS, Csts::RDY, true, t.ready)`),
  and Phase 5 only deletes the shims.
* **`Label` carries the device** (`const DEVICE`), so `Event::Waited` and
  `Event::Entered` can name it; `errors!` and `staged!` fill it from
  `crate::DEVICE`.
* **`Diag::events_enabled()`** (default `false`) gates every event, like
  `log_enabled` gates logs. An event cannot be "built only inside
  `Diag::event`": its elapsed time needs a clock read the wait would not
  otherwise make. With the gate, an unobserved wait costs exactly what it
  did before.
* **`DEVICE` is `pub const`**, named after the crate directory (the `-p`
  name: `"usb-uas"`, `"bt-hci"`, `"i2c-designware"`), declared in every
  driver and subsys crate. Public, so an embedder can filter on
  `nvme::DEVICE` and crates that do not log yet get no dead-code warning.
* **`hw::Error`'s `Display` has no device prefix.** The log sink and the
  embedder add the device; an error formatted into a `log!` line would
  otherwise say it twice.
* **`regs!` rows are `NAME: Type = offset[, attr]*;`**, not
  `NAME: Type @ offset`: `macro_rules!` cannot follow a type fragment with
  `@`. The row now reads like the `const` it expands to. The attributes
  `array(count, stride)`, `region` and `unordered` are literally the
  `RegInfo` builder methods of the same name.
* **`bitfield!`'s width-erased field list is `<T as regmap::Fields>::INFO`**:
  `bitfield!` already had an inherent `FIELDS` of a different type, which
  stays.
* **`staged!`** writes `Label` + `Staged` for a `State` enum as a
  `Variant => Stage` table (variants with payloads match as `Variant { .. }`),
  instead of a hand-written `impl Staged`.
* **`ConfigBytes`'s default size stays 256.** Making it 4096 would turn
  reads of `0x100..0xfff` from all ones into zeros in every existing test
  (no extended space → an empty extended list), a behaviour change.
  `ConfigBytes::extended()` is the 4 KiB space; `ConfigBytes::new()` is
  unchanged.
* **`Device::tick(&mut self, cx)` drops its `now` argument** (`cx.now()`),
  and `Sim::with_device` hands its closure `&mut Ctx` too, so a model has
  one context everywhere. The five models that overrode `clocked()`
  (arm-timer, apic, gic, pci, pl031) call `sim::catch_up(self, cx)` at the
  top of `mmio_read`/`mmio_write`: the same tick-before-access, except that
  the returned schedule can only bring the next tick forward
  (`Ctx::wake_at`), never cancel one. F5/F6 may compute their counters
  from `cx.now()` directly and drop the call.
* **`time::Deadline` calls `wake_by_ref` before returning `Pending`**, so
  under a real executor it busy-yields instead of never being polled
  again. Under `exec::step`'s no-op waker this costs nothing.
* **`exec::Task` holds `Pin<&mut F>`**: the caller pins the future
  (`let f = pin!(..); Task::new(f)`), so `hw` needs neither `unsafe` nor
  allocation.
* **`pci::pcie::ExpCap::modify_*` always write** (Linux
  `pcie_capability_clear_and_set_word`). r8169's write-only-if-changed is
  r8169's to keep if F2 wants it.
* **`subsys/pci`** re-exports the walk, the header codecs, the
  configuration-space sizes and `mps_code`/`mps_bytes` from `hw::pci`; its
  `PcieCap` (with the v1-capability rules) stays.
* **Transitional log format.** The QEMU harnesses print
  `  [I nvme] nvme: controller enabled` until Phase 3 removes the
  hand-typed prefixes; after it, `  [I nvme] controller enabled`. `Sim::logs()`
  still returns the message alone, so no test changed.
* **`QemuHal` has inherent `now`/`sleep`** so harness scenarios call them
  without importing `Clock`/`Sleep` (2B may keep or drop this).

### What Phase 3 agents must know

* Crates still calling the old waits carry
  `#![allow(deprecated)]` under a "Cohesion pass 4" comment at their root
  (lib, test, example and boot-crate roots). Remove it when the crate is
  migrated; the build then lists anything missed.
* `errors!` uses `crate::DEVICE` (present in every driver and subsys
  crate). Its tuple rows pass every field positionally and the message
  must use each (`Port(u8) => "port {} …"`); struct rows capture by name
  (`{need}`). It emits `pub` items: an `error` module that is private must
  re-export `Error` and `Result` (and `Vocab` if it appears in public
  signatures).
* `Error::ControllerGone` becomes `Error::Gone`; extra top-level variants
  fold into `Invalid`/`Unsupported`/`Device` per D7.1.
* `Timeout` gained `last`; construct it with `Timeout::new(after)` or
  match it with `Timeout { after, .. }`. Labelled register waits fill
  `last`, so tests comparing whole timeouts from them need the value (or
  `..`).
* Drop the `"crate: "` prefix from every `log!` message; the sink adds it.
* Device models: handlers take `cx: &mut Ctx`; DMA through `cx` as before
  (`Deref` to `Bus`); a model unit test builds `Ctx::new(BusAddr(0))` and
  ticks with `model.tick(cx.at(t))`. Use `Presence` for the vanish guard and
  `DMA_BASE` in tests.
* Events in tests: `sim.events()` lists every wait, transition and
  ignored result as one line each (`"nvme: wait NotReady timed out after
  …"`), useful for asserting that a driver took the path you think.

## Phase 2C notes (`probe` as built)

`base/probe/README.md` is the tour; this is what Phase 3/4 agents use.

* **`sim` records everything as `probe` records.** `Sim::records() ->
  Vec<probe::Stamped>` has register accesses (tag `sim::MMIO_TAG`),
  fences, `SimDma` reads/writes/`sync_for_*` (tag `sim::DMA_TAG`, with
  bus address), sleeps, events and log lines. `Sim::trace()` is unchanged
  (the register-and-fence projection, `Vec<sim::Access>`); `sim::Access`
  implements `probe::AsRecord`, and `sim::trace::{find_write,
  count_writes}` are `probe::query`'s (generic over `&[T: AsRecord]`), so
  existing tests compile unchanged. `Sim` implements `probe::Sink`;
  `sim::VecSink` is a `Vec` sink for adapter tests outside a `Sim`.
* **Auditing a driver in its own tests** (dev-dependency on `probe`):
  `probe::audit::fences(&sim.records(), MAP)` and `probe::audit::sync(..)`
  where `MAP` is the crate's `hw::regs!` map (`&[]` until it has one:
  every register write then counts as a doorbell). Print a finding with
  `probe::decode::with(MAP).span(&t, f.dma, f.write)`. A test that fills
  a data buffer itself should `sync_for_device` it (and `sync_for_cpu`
  before reading one back), as a block layer would, or the sync audit
  flags the test.
* **Fault injection without model code**: drivers generic over `M: Mmio`
  take `probe::Faulty::new(mmio, GoneAfter { accesses })` (also `Stuck`,
  `DropWrites`, `Flip`, tuples of them); any `Hal` takes
  `probe::FaultyHal::new(hal).jump(reads, by)` / `.early_sleeps(k)` (`k >=
  2` under `sim`).
* **Findings for Phase 4** (`base/probe/tests/nvme_audit.rs`): pure-nvme
  writes `CC` (EN=0, `disable_inner`) and `AQA` after zeroing the admin CQ
  (`CompletionQueue::new`, `AdminQueues::reset` in `Controller::enable`)
  with no `Fence::DmaWrite` between; Linux's `writel()` implies it. The
  sync audit is clean. The test pins the two findings; the fix turns it
  into `assert_eq!(unfenced, [])`.
* **D2**: `scripts/crates.sh deps` needed no change: `probe` is `core`
  (core → core is allowed; the no_std → std rule and cargo's cycle check
  already give the D2 order hw ← probe ← sim). `probe`'s dev-dependencies
  on `nvme`/`nvme-model`/`sim` are dev edges, allowed.

## Outcome (Phase 5)

Measured, not estimated: `docs/measure/measure.sh` (bash + a perl comment/test
stripper) run over `4ce0405` (the wave-5 tree the plan counted) and over
the final pass-4 tree. Its definitions reproduce §1.1's baseline exactly
(B1 7,966/111/1,846/103/569, B2 102/51/19, B3 31/513/144/48, B4 544/2,100,
B5 35/6,049/31, B9 15/14, B12 14,314/13,137), so the columns compare.
"Driver code" is the 38 crates that exist in both trees (drivers, subsys,
`fb`, `scsi`), non-test `src/` lines, comments ignored.

### Boilerplate by category (§1.1)

| # | What was counted | Before | After | Δ |
|---|------------------|-------:|------:|--:|
| B1 | `error.rs` non-test lines | 7,966 | 4,605 | −3,361 |
| | hand-written `Display` impls in `error.rs` (count / lines) | 111 / 1,846 | 18 / 221 | −1,625 lines |
| | `From` impls in `error.rs` (count / lines) | 103 / 569 | 47 / 371 | −198 lines |
| | `from_wait` / `timed_out` / `wait_err` helpers (lines) | 253 | 0 | −253 |
| | shared cost: `hw::error` (non-test) | 19 | 482 | +463 |
| B2 | pre-label `wait_*` calls (lines) | 750 | 0 | −750 |
| | local `.wait_bit(` / `.wait(` calls and wrapper fns (lines) | 720 | 0 | −720 |
| | labelled `wait::*` calls (count / lines) + `Paced` loops | — | 146 / 1,196 + 11 | +1,207 |
| | `.x_poll` references / `let t = ..timeouts` lines | 203 / 133 | 25 / 83 | −228 |
| | `WaitError` mapping lines outside `error.rs` + `Err(t) =>` arms | 68 | 0 | −68 |
| | shared cost: `hw::wait` (non-test) | 114 | 792 | +678 |
| B3 | `Timeouts` struct lines / fields / `_poll` twins | 1,371 / 513 / 144 | 1,185 / 393 / 15 | −186 / −120 / −129 |
| | `impl Timeouts` lines | 792 | 662 | −130 |
| | `impl Default { LINUX }` copies | 48 | 4 | −44 |
| | `fast()`-style test helpers (count / lines) | 29 / 246 | 38 / 334 | +88 |
| B4 | `log!` calls / lines | 544 / 2,100 | 423 / 1,443 | −121 / −657 |
| | messages with a hand-typed `"crate: "` prefix | 544 | 2 | −542 |
| B5 | `tests/common/mod.rs` lines | 6,049 | 6,365 | +316 |
| | `world`/`world_with`/`bring_up`/`ms`/`us` helpers (lines) | 777 | 723 | −54 |
| | `BusAddr(0x1000_0000)` literals | 86 | 8 | −78 |
| | hand-matched `Access::Read/Write` sites in tests | 99 | 76 | −23 |
| B6 | boot harness lines (boot-qemu + boot-qemu-x86 + scenarios) | 15,238 | 12,306 | −2,932 |
| | lines identical between the two boot crates | 3,687 | 140 | −3,547 |
| B7 | igb / igc / e1000e `src` lines | 10,835 / 9,452 / 15,505 | 8,909 / 7,694 / 16,315 | −1,926 / −1,758 / +810 |
| | igb–igc functions with identical bodies (lines) | 379 | 181 | −198 |
| | shared cost: `intel-eth` + `spec/eth` | — | 4,090 + 1,951 | +6,041 |
| B8 | model `gone`/`vanished` flags / guard files | 32 / 30 | 2 / 2 | −30 / −28 |
| | `DwordRegs` delegate lines | 601 | 577 | −24 |
| | hex register consts re-typed in models | 98 | 55 | −43 |
| | shared cost: `sim` | 1,165 | 1,738 | +573 |
| B9 | `for_pci_config` fns (lines) / `0x8086` definitions | 81 / 14 | 0 / 3 | −81 / −11 |
| B10 | driver-local calendar / BCD / tag-mask / CRC / ext-cap walk copies | 13 / 5 / 4 / 6 / 4 | 0 / 0 / 0 / 1 / 0 | −31 (now in `spec/rtc`, `TagSet`, `spec/eth`, `hw::pci`) |
| B11 | `//!` lines in `lib.rs` / accessor lines | 3,695 / 330 | 4,020 / 337 | +325 / +7 (kept by D9; Lifecycle tables grew) |
| B12 | `regs.rs` / `quirks.rs` non-test lines | 14,314 / 13,137 | 14,686 / 13,022 | +372 / −115 (now 43 machine-readable `regs!` maps) |

Reading it honestly:

* The per-driver boilerplate the plan targeted went: error plumbing
  −3,361 lines in `error.rs` (≈ −2,900 net of `hw::error`), hand-typed log
  prefixes 544 → 2, `from_wait`-style glue and pre-label waits to zero,
  boot-crate duplication −3,547 identical lines, model vanish guards 30 → 2.
* Waits (B2) are **net about +400** once `hw::wait` is counted: the
  labelled forms cost a label and a `Bound` per call, and `hw::wait` gained
  `Paced`, `backoff`, events and their proofs. What was bought is not
  lines: every wait now reports `Event::Waited` with its bound and last
  value, and all-ones is `Gone` everywhere.
* The Intel family (B7) is **net about +3,200**: `intel-eth` and
  `spec/eth` are full codecs with proptests and 21 + Kani harnesses, not
  just the removed copies; e1000e grew (+810) with its info rows and the
  MDIC/NVM adoption. r8169 grew +796 the same way.
* Test scaffolding (B5) grew: `tests/` across the 38 crates went
  45,769 → 56,600 lines, almost all of it the audit and surprise-removal
  sweeps.
* Totals: driver code 205,983 → 206,872 non-test lines (+889) with four
  new shared crates (6,530 non-test lines) on top; models 43,627 → 46,072;
  harness 15,238 → 12,306; `hw` 4,428 → 9,128, `sim` 1,165 → 1,738,
  `probe` 0 → 3,178. The plan's "6–8k lines removed" did not happen in net
  terms; the removed boilerplate was re-spent on shared, verified forms and
  on audits.

### Verification counts

* **Kani harnesses** (`#[kani::proof]`, whole tree): 473 → 526. Drivers
  458 → 459, new spec/family crates 0 → 41, `hw` 15 → 24. No crate's count
  dropped; moved harnesses (pci back-off → `hw::wait::Backoff` plus a pci
  schedule harness, three HID harnesses usb → `spec/hid`) kept their
  totals.
* **Tests**: 2,851 (nextest, workspace, all passing) at the end of Phase 5, plus doctests. No
  count was recorded for `4ce0405`; as a static proxy, `#[test]`
  attributes went 2,467 → 2,865 (proptest-generated cases not counted).

### What the audits found (Phases 2C–5)

Every DMA driver has a `probe::audit::{fences, sync}` test against its
`regs!` map and every register-driven driver a surprise-removal sweep at
every access of bring-up (and of the data path where cheap). Each finding
was fixed in the driver with the test as its regression.

* **Missing write fences** (a register write that could overtake the DMA
  writes it publishes; Linux's `writel()` implies the barrier): nvme ×3
  (`CC`/`AQA` after zeroing the admin CQ, queue delete), hda ×2, ahci,
  ufs (MCQ enable), sdhci (ADMA table), e1000e, igb, igc, r8169, virtio
  (queue setup), xhci (`DCBAAP`/`CRCR`/`ERSTBA`).
* **Missing cache maintenance** (`sync_for_device`/`sync_for_cpu`): xhci
  (contexts, rings, DCBAA, scratchpad, ERST), r8169 (descriptor reads), usb
  Bulk-Only (the extra CBW byte).
* **Data corruption**: sdhci without Auto CMD23 reused the previous
  request's ADMA table after a manual CMD23.
* **Surprise removal** (an all-ones read taken as data or status, a wait
  spinning out its bound, or a hang): nvme, ahci, ufs, sdhci, pci (phantom
  functions; Phase 5: `enable`/`set_master`/`intx`/`disable` and the
  DEVCTL/PMCSR/ACS/PTM/AER read-modify-writes, including an FLR that
  `set_mps` could start on a removed device; DPC's busy wait), e1000e, igb,
  igc, r8169, virtio, bochs, i801, designware, xhci (a removed controller
  looked halted), usb, uas, pit, hpet, arm-timer, apic, gic, rtc-cmos,
  pl031 and pl011 (Phase 5: a cell gone at attach is `Gone`, not "not a
  PL0xx"), ipmi, uart8250, i8042, tpm.
* **Other fixes on the way**: pci SR-IOV disable used the wrong delay;
  RRS-stuck functions no longer abort enumeration.

### Phase 5: what landed and what was decided

* **Shims removed.** The deprecated `wait_for`/`wait_field`/`wait_bit` and
  `WaitError` are gone; `Hal` is the blanket alias of
  `Sleep + Barrier + Diag` with no associated types; `NopHal` lost its type
  parameters (so `testing::SendHal` went with them); 418
  `Sleep + Barrier + Diag` bounds became `Hal`. The `Hal` impls in `sim`,
  `probe`, `hal-baremetal` and the harness were deleted (the blanket
  covers them).
* **New shared forms**: `testing::ZeroConfig`; `AmbaId::identify` with
  `NotAmba::{Gone, NotPrimeCell}`; `DescRing::restore`/`PhaseRing::restore`
  (Kani-proved; nvme's queue restore stopped replaying claims);
  `Paced::not_yet_in`/`expired`; `Sim::run_within` (replaced 18 local hang guards); `probe::Removal` (shared-counter removal plan, replaced the
  local ones), `FaultyConfig`/`TracedConfig` (`PciConfig` adapters);
  `audit::sync(..).publishing(..)` (per-buffer read rule; btusb's hand
  filter deleted, the usb model's doorbell now carries the range).
* **Adopted**: pci `backoff.rs` deleted for `wait::backoff`, config-space
  waits through `ConfigMmio`; ipmi `exec`, r8169 PHY waits on `Paced`;
  igb statistics on `intel_eth::stats` and its removal sweep extended over
  the data path, down and reset; class drivers generic over the raw
  configuration size; three HID Kani harnesses moved to `spec/hid`; gic
  model decodes through the driver's maps; virtio class features gate
  their wire modules, error rows and proofs; hda vendor ids from
  `hw::pci::vendor`; the QEMU runs print a per-device wait summary
  (P4-f, without per-operation MMIO counts).
* **Decided against**: a ufs dedicated device-management hardware queue
  (works without driver support; Linux uses the reserved tag of a shared
  queue as this driver does); turning e1000e's ~40 remaining
  `mac >= pch_*` checks into table columns (one reader each, and it would
  break line-by-line comparison with Linux). Open items with reasons are in
  `docs/cohesion-pass-4-inbox.md`.

**Final gate (Phase 5):** `scripts/check.sh` ALL GREEN (fmt, deps,
clippy, 2,851 tests + doctests, wasm32 and bare-metal builds, docs, Kani
for every no_std crate); `scripts/qemu-run.sh` 34/34;
`scripts/qemu-run-x86.sh` 25/25; `scripts/asm-check.sh` OK.
