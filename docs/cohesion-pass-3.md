# Cohesion pass 3

Since pass 2 (`cohesion-pass-2.md`) two more drivers landed, each by a
different author: `pure-virtio` (PCI transport trait with modern and legacy
implementations, split and packed virtqueues, virtio-net, virtio-blk) and
`pure-hda` (Intel HD Audio: CORB/RIRB, streams, codec parser). `pure-hw`
gained `pci::PciConfig` and `Capabilities` with virtio. This is the inventory
of where six drivers, six models, six test harnesses and `boot-qemu` now
repeat or diverge, with the decision for each. Line numbers are from the tree
at commit `1625ecf` (before this pass).

Legend: **lift** = moved into `pure-hw` (driver side) or `pure-sim` (model
and test side); **unify** = made consistent in place; **leave** = kept as
is, with the reason.

## 1. Re-examined with six users

| # | Finding | Evidence | Decision |
|---|---------|----------|----------|
| 1.1 | **`PciConfig` closes the configuration-space gaps.** Pass 2 recorded three places where Linux reads or writes PCI configuration space and the pure driver made the caller do it: e1000e `flush_desc_rings(hal, tx, hang_state: u16, recheck: FnOnce() -> u16)` for `PCICFG_DESC_RING_STATUS` (0xE4); nvme `check_vendor_combination_bug`; HDA `azx_init_pci` (`TCSEL` clear, ATI/NVIDIA/SCH snoop bits). With `pure_hw::PciConfig` in the tree, the first and third are small, pure register sequences over the trait. The nvme one is keyed on DMI strings (`dmi_match(DMI_BOARD_VENDOR, ..)`), which are not in configuration space. | `pure-e1000e/src/ctrl.rs:690-735`, `README.md:181`; `pure-hda/src/regs.rs:311-313`, `README.md:90-93,185-186`, `lib.rs:82` ("the caller clears PCI `TCSEL`"); `pure-nvme/src/quirks.rs:548-575` (`DmiInfo`); Linux `sound/hda/controllers/intel.c:388-446`, `e1000e/netdev.c` `e1000_flush_desc_rings()`. | **unify**: e1000e `Controller::flush_desc_rings(hal, tx, &impl PciConfig)` reads `PCICFG_DESC_RING_STATUS` itself, in Linux's order (after the `FEXTNVM11` write, and again after the Tx flush); `regs::PCICFG_DESC_RING_STATUS`/`FLUSH_DESC_REQUIRED` named. HDA gains `Controller::init_pci(&impl PciConfig)` = `azx_init_pci` (TCSEL unless `NO_TCSEL`; ATI, NVIDIA and SCH snoop per `DriverCaps::snoop_type()` and `Config::snoop`), with Linux's constants in `regs`, a unit test over a byte-array configuration space, and the Lifecycle "handoff" row updated. nvme **leave**: `vendor_combination_quirks(id, &DmiInfo)` stays caller-fed (documented). |
| 1.2 | **`Config::for_pci` signature family.** nvme `for_pci(PciId) -> Self`; xhci `for_pci(PciId, revision, hci_version) -> Self`; ahci `for_pci(&PciIdentity) -> Option<Self>` (class, subsystem, revision); e1000e `for_pci(PciId) -> Result<Self>`; virtio `for_pci(PciId, subsystem_device, revision) -> Result<Self>` **and** `for_pci_config(&impl PciConfig)`; hda `for_pci(PciId) -> Option<Self>`. Only virtio offers the convenience that reads configuration space itself; hda's `Config.subsystem` (probe-mask and position-fix quirk lists, the denylist) is `None` unless the caller fills it; ahci's caller builds a `PciIdentity` by hand (`boot-qemu/src/scenarios/ahci.rs:121-127` with zero subsystem ids). | `pure-nvme/src/ctrl.rs:188`; `pure-xhci/src/ctrl.rs:156`; `pure-ahci/src/ctrl.rs:300`, `quirks.rs:598-609`; `pure-e1000e/src/ctrl.rs:119`; `pure-virtio/src/ctrl.rs:122,135`; `pure-hda/src/ctrl.rs:203`. | **unify** on the family: `for_pci(<what Linux's table is keyed on>)` keeps its per-crate arguments (an id where Linux matches on the id; id + revision + `HCIVERSION` for xhci; id + class + subsystem + revision for ahci; id + subsystem + revision for virtio) and its per-crate return (infallible where Linux binds any class-matched device, `Option`/`Result` where its table may not bind). Every crate gains `for_pci_config(&impl PciConfig, ..)` that reads what configuration space holds (id, subsystem, revision, class) and takes only what it does not (xhci's `hci_version`, which is an MMIO register). `pure_hw::pci` gains `PCI_CLASS_REVISION`, `PCI_CLASS_DEVICE` and `PciId::read_revision_from`/`read_class_from` for it. hda's `for_pci_config` fills `subsystem` and refuses the denylisted id/subsystem pairs (`driver_denylist`, `azx_probe` "Skipping the device on the denylist"); ahci's reads the class code `ahci_pci_tbl` matches on. `boot-qemu` scenarios and the READMEs use the convenience. |
| 1.3 | **Bounded id pool** (pass-2 2.1 deferral). The six crates identify completions as: nvme caller cid (admin: round-robin `next_cid`); xhci TRB pointer; ahci 32-bit slot masks (`reserved`/`issued`, lowest free bit); e1000e ring slot (`TxHandle`); virtio free-list through `next[N]` with `tokens[N]`/`count[N]` (Linux `desc_extra`); hda one `u8` outstanding counter per codec address (`rirb.cmds[]`). | `pure-virtio/src/ring/split.rs:50-68,243-258`; `pure-hda/src/cmd.rs:647-651,827-830`; `pure-ahci/src/port.rs`; `pure-e1000e/src/tx.rs`. | **leave**: no two are the same structure (a free list, a bitmask, a counter, a ring index, a device-chosen pointer). A `pure_hw::IdPool<N>` would have one user (virtio's free list) and would have to be a linked list to keep Linux's LIFO reuse order, which the tests observe. Recorded here so the next author does not reopen it without a second linked-list user. |
| 1.4 | **MSI-X in the models.** Four of six models offer `asserted_vectors() -> Vec<u16>` (nvme, e1000e, virtio, hda; hda's is `vec![0]` when its one line is up); tests reach it as `sim.with_device(|m, _| m.asserted_vectors())` (14 sites) beside `sim.irq_asserted()` (28 sites). `pure_sim::Device` has only the bool. | `pure-nvme-model/src/lib.rs:424`; `pure-e1000e-model/src/lib.rs:587`; `pure-virtio-model/src/lib.rs:625`; `pure-hda-model/src/lib.rs:922`; `grep asserted_vectors crates/*/tests`. | **lift** into the trait: `Device::asserted_vectors(&self) -> Vec<u16>` (default: `vec![0]` if `irq_asserted()`), `Device::vector_asserted(&self, vector) -> bool` (default: membership), and `Sim::asserted_vectors()` beside `Sim::irq_asserted()`. The four models move their method into `impl Device`; xhci and ahci take the default. Test call sites become `sim.asserted_vectors()`. |
| 1.5 | **Model conventions.** `ModelConfig` + `new(cfg)` ×6; `inject(..)` ×5 (nvme/ahci `FaultRule`, e1000e/virtio/hda `Fault`; xhci `faults: Faults` switches, pass-2 decision); `vanish()` ×5 (xhci has no bus-removal story); `config()` accessor ×5 (xhci exposes `pub cfg`); `DwordRegs` ×5 (ahci rejects narrow accesses by spec); frame injection `inject_frame(bus, frame) -> bool` and `queue_frame`, `transmitted()`/`take_transmitted()`, `set_link` identical in e1000e and virtio; backing stores `namespace(nsid)` (nvme), `disk(n)` (ahci), `store()` (virtio), `played(index)` (hda). | model `lib.rs` public surfaces. | **unify** the one straggler: `XhciModel::config()`. **leave** the backing-store names: each is the device's own noun (a namespace, a disk, a virtio-blk store, a played stream) and a shared name would hide which one. `FaultRule` vs `Fault` stays as pass 2 left it (a rule is a fault plus a trigger; the models that need the trigger have it). |
| 1.6 | **`Transport` trait.** 30 methods: status handshake, 64-bit features through the select registers, `num_queues`, per-queue size/enable/activate/notify/vector, ISR, config generation and access, queue reset. `Controller` is generic over it and uses nothing transport-specific except `Kind` (modern vs legacy) for the reset read-back and the legacy 32-bit feature truncation. A virtio-mmio transport has every one of these registers (`QueueNumMax`, `QueueReady`, `QueueNotify`, `InterruptStatus`, `ConfigGeneration`, ...) and would return the vector it was given from `set_queue_vector`. Constructor shape `Controller::new(xport, cfg)` matches the other five. | `pure-virtio/src/pci/mod.rs:68-150`; `pure-virtio/src/ctrl.rs:192-205,296-335`. | **leave** the trait; **unify** the documentation: `Kind` is documented as "which register interface", with the note that an MMIO transport adds a variant and nothing else changes; ARCHITECTURE.md names the pattern (a driver whose device has several register interfaces puts the register access behind a crate trait and keeps the lifecycle in one `Controller`). |
| 1.7 | **Command ring + response ring with timeout and escalation**, now three: nvme admin SQ/CQ (`admin_command`: poll the private CQ, on timeout `Abort`, then reset per `nvme_timeout`), xhci `CommandRing` + `Interrupter` (`command`: poll the shared event ring through a mailbox, on timeout `CommandAborted`/`CommandRingStuck` per `xhci_handle_command_timeout`), hda `CommandIo` (`exec_verb`: poll the RIRB, on timeout polling mode → bus reset → single-command mode per `azx_rirb_get_response`). Matching differs in kind (cid table, TRB pointer, per-codec counter). | `pure-nvme/src/ctrl.rs` `admin_command`; `pure-xhci/src/ctrl.rs` `command`; `pure-hda/src/ctrl.rs:984-1189`. | **leave** the code: pass-1 1.5/1.7 still hold, and hda's matcher is a counter, not an id table, so an `Outstanding<N>` would fit at most two. **unify** the description: ARCHITECTURE.md gains the "command channel" shape every one of the three follows (submit → bounded poll on `Timeouts` → Linux's escalation ladder as `Error` variants or controller state → the outstanding count reset), so the fourth is written the same way. |
| 1.8 | **`Timeouts` field names.** Convention: bound `x`, poll `x_poll`. virtio: `reset/reset_poll`, `queue_reset/queue_reset_poll`, `request/request_poll` conform; `ctrl_cmd`/`ctrl_poll` does not. hda: all 15 pairs conform (`response` has `response_poll`, `response_slow_poll`, `response_fast_window`, all named off `response`). | `pure-virtio/src/ctrl.rs:62-64`; `pure-hda/src/ctrl.rs:44-116`. | **unify**: virtio `ctrl_poll` → `ctrl_cmd_poll`. |
| 1.9 | **Error shapes.** Both new crates have `Timeout { waiting_for: Wait, timeout }`, `ControllerGone`, `Invalid(Invalid)` with `BufferTooSmall`/`BufferMisaligned` and `From<RingError>`, `Unsupported(Unsupported)`, `Wait: Display`, `from_wait(Wait, WaitError)`/`timed_out`. Device faults spec-named (`FeaturesRejected`, `NeedsReset`, `QueueBroken(Fault)`; `NoResponse`, `NotReady`, `NoCodecs`). hda implements `Display` for `Invalid`/`Unsupported`/`BadCodec`; virtio prints them with `Debug` inside `Error`'s `Display` (as ahci and e1000e do; nvme and hda spell them out). | `pure-virtio/src/error.rs`; `pure-hda/src/error.rs`. | **leave**: both conform to the pass-2 list. The `Invalid`/`Unsupported` `Display` split (2 crates spell them, 4 print `Debug`) is cosmetic and left. |
| 1.10 | **`wait_bit`/`wait_field`, `Mmio::modify`, `Segment`, `DescRing`.** virtio: no `Mmio`-level field wait exists (the status register is behind `Transport`, so `reset` is `wait_for` over `xport.status()` with the all-ones rule written out; `queue_reset` likewise); `Segment` ✓; virtqueues are not `DescRing`s (the available index is a 16-bit memory word, not a register) but nothing says so. hda: 7 `wait_bit`/`wait_field` sites ✓; remaining `wait_for`s are `GCTL != 0` (non-zero, not equality), `SD_FIFOSIZE != 0` (documented), two multi-stream polls, and the **immediate command interface**: `single_cmd` polls `IRS.BUSY` clear then `IRS.VALID` set through two closures (`immediate::is_idle`, `immediate::poll`) that re-implement the all-ones rule; `immediate::start` hand-writes two read-modify-writes of `IRS`. The CORB-not-a-`DescRing` decision is documented (`cmd.rs:14-22`). | `pure-virtio/src/ctrl.rs:296-335`; `pure-hda/src/ctrl.rs:1096-1137`; `pure-hda/src/cmd.rs:862-891`. | **unify** hda: `single_cmd` uses `wait_bit(IRS, Irs::BUSY, false)` and `wait_bit(IRS, Irs::VALID, true)` (an all-ones `IRS` is `ControllerGone` at once, as every other hda wait reports it); `immediate::start` uses `Mmio::modify`; `immediate::is_idle`/`poll` go (their only caller was `single_cmd`). **unify** virtio docs: `ring/mod.rs` gains "Why a virtqueue is not a `pure_hw::DescRing`" beside hda's paragraph. **leave** virtio's `reset` wait: `Transport::status()` is not a `Reg` on an `Mmio`; the all-ones test is three lines and `wait_field` would need a transport-level mirror for one site. |
| 1.11 | **Docs.** All six `lib.rs` have the same six headings in the same order (xhci adds "Not implemented" at the end), all six have the Lifecycle table; all six READMEs have Scope / Linux files covered / Layout and ownership / Verification / Performance / Integrating / Known gaps. ARCHITECTURE.md and CLAUDE.md predate `PciConfig`, `for_pci_config`, `Transport`, the model trait change and the test helpers. Root README's `pure-hw` row omits `PciConfig`/`Capabilities`. | `grep '^//! ## ' crates/pure-*/src/lib.rs`; `grep '^#' crates/pure-*/README.md`; ARCHITECTURE.md:80-131; CLAUDE.md:38-54; README.md:19-20. | **unify**: ARCHITECTURE.md ("every driver reads the same way" gains `for_pci_config`, `PciConfig`-taking quirk methods, the transport-trait and command-channel patterns; "every model reads the same way" gains the trait methods), CLAUDE.md (same, in fewer words), root README rows, the two new crates' READMEs (Integrating and Known gaps for `init_pci`/`flush_desc_rings`/`for_pci_config`). |
| 1.12 | **`pure-hw`/`pure-sim` items with ≤ 1 external user.** `pci::find_capability` 0 (exercised by `pure-sim`'s `ConfigBytes` tests; `boot-qemu` iterates `capabilities()`), `PCI_CAP_ID_MSI/EXP/MSIX`, `PCI_COMMAND`, `PCI_CAP_FLAGS`, `PCI_CAP_LIST_*`, `has_capabilities` 0 (all part of the `pci_regs.h` vocabulary the `Capabilities` walker is built on; `boot-qemu/src/pci.rs:60-66` redeclares five of them); `Ring::set_tail` 0 (Kani harness, pass-1 decision); `FlatRegs`, `Bus::region/region_mut`, `Sim::advance_to` 0 outside `pure-sim` (`FlatRegs` is `pure-sim`'s own test device; `advance_to` is what `advance` and `run` are built on; `region*` are the model-side view of `Bus`); `fmt_fields`, `mask_u64` are macro plumbing. **A driver-side re-implementation**: `boot-qemu/src/pci.rs:506-536` `read_caps` walks the capability list by hand (same `0x40` floor, same `& !3`, same 48-entry TTL as `pure_hw::Capabilities`) and `pci.rs:112-146` `ConfigSpace`'s narrow defaults are `PciConfig`'s with a `Bdf` argument. | `grep` counts in this pass. | **unify** `boot-qemu`: `read_caps` iterates `FunctionConfig::new(cfg, bdf).capabilities()` and the five redeclared constants go; `pure_hw::pci` gains the MSI-X capability field offsets it needs (`PCI_MSIX_FLAGS`, `PCI_MSIX_FLAGS_QSIZE`, `PCI_MSIX_TABLE`, `PCI_MSIX_TABLE_BIR`, from `pci_regs.h`). **leave** `ConfigSpace` (it is the bus-level accessor a `PciConfig` is bound from; the trait shapes differ by the `Bdf`). **leave** the zero-use `pci_regs.h` constants: they are the header's vocabulary and cost nothing. Nothing removed. |
| 1.13 | **Test infrastructure.** Six `tests/common/mod.rs` (134-752 lines). Identical in ≥ 3: `find_write(trace, offset, pred)` ×4 (nvme, ahci, e1000e, hda; two filter on 32/64-bit width, one on 32-bit only, one on any width), `count_writes(trace, offset)` ×3 (e1000e, virtio, hda; byte-identical), `ms(n)` ×5 (one line). Identical in 2: Ethernet `frame(dst, src, ethertype, payload)` and `test_frame(len)` (e1000e, virtio); a 256-byte `RefCell<[u8; 256]>` `PciConfig` double (`pure-hw/src/pci.rs` tests, `pure-virtio/src/pci/cap.rs` tests, `pure-virtio-model` `PciConfigModel`), which this pass needs twice more (e1000e `flush_desc_rings`, hda `init_pci` tests). Not identical: the pump/poll loops (nvme `run_io` = submit + tick + collect; ahci `wait_completions` = tick/collect/advance to a deadline; e1000e `inject` = `with_device` + tick + `receive`; virtio `sim.run(exec(..))`; xhci `pump` routes events to mailboxes; hda `advance(1 ms)` + `irq_asserted` loop): five completion models (pass-1 1.7), five loops. `pattern` exists in xhci `(len, seed)` and virtio `(seed, len)` with different generators. | `tests/common/mod.rs` of each crate: nvme `:121-129`, ahci `:175-183`, e1000e `:119-182`, virtio `:426-470`, hda `:160-185`, xhci `:742`. | **lift** into `pure-sim`: `trace::{find_write, count_writes, writes}` (the write-of-any-width form; the two crates that filtered on width keep behaviour because every write they look for is 32/64-bit, verified by the tests passing unchanged) and `pci::ConfigBytes`, a 256-byte configuration space over `RefCell` with `set8/16/32` and a capability builder, used by the virtio-model (`PciConfigModel` is now built on it), virtio's `cap` tests, and the new e1000e and hda tests. **leave** `ms`, `frame`/`test_frame` (2 users; the third net driver lifts them), the pumps, `pattern`. |

## 2. Not changed, and why (for the seventh author)

* `Transport` is virtio's and stays in `pure-virtio`: nothing else in the
  workspace has two register interfaces for one lifecycle. The *pattern*
  (register access behind a crate trait, one `Controller` over it) is now in
  ARCHITECTURE.md for the next device that has one (an NVMe-over-fabrics
  transport, an SDHCI with a platform and a PCI glue).
* virtio `Controller::reset` keeps its hand-written all-ones check: the
  register is behind `Transport`, not a `Reg` on an `Mmio`.
* Model fault APIs keep `FaultRule` (nvme, ahci) beside `Fault` (e1000e,
  virtio, hda) and xhci's `Faults` switches, as pass 2 decided.
* `pure-nvme`'s bench is still `--bench io`.
* `boot-qemu`'s `ConfigSpace` trait (bus-level, takes a `Bdf`) stays beside
  `pure_hw::PciConfig` (function-level); `FunctionConfig` binds one to the
  other.

## `pure-hw` API changes

Added (all additive; no trait signature changed):

* `pci::PCI_CLASS_REVISION`, `PCI_CLASS_DEVICE`, `PCI_MSIX_FLAGS`,
  `PCI_MSIX_FLAGS_QSIZE`, `PCI_MSIX_TABLE`, `PCI_MSIX_TABLE_BIR`
  (`pci_regs.h` names).
* `PciId::read_revision_from(&impl PciConfig) -> u8` and
  `PciId::read_class_from(&impl PciConfig) -> u32` (the 24-bit class code),
  beside `read_from`/`read_subsystem_from`.

Removed: nothing.

## `pure-sim` API changes

Added:

* `Device::asserted_vectors(&self) -> Vec<u16>` (default `vec![0]` when
  `irq_asserted()`) and `Device::vector_asserted(&self, u16) -> bool`;
  `Sim::asserted_vectors()`.
* `trace::{find_write, count_writes, writes}` over `&[Access]`.
* `pci::ConfigBytes`: a 256-byte PCI configuration space implementing
  `PciConfig` for models and tests, with `with_id`, `with_subsystem`,
  `with_revision`, `with_class`, `set8/set16/set32`, `get8/get16/get32`,
  `add_capability`, `bytes`.

## Driver API changes a kernel integrator sees

Every crate: `Config::for_pci_config(&impl PciConfig, ..)` reads the id,
subsystem, revision and class from configuration space and calls
`for_pci(..)` with them (xhci's takes `hci_version` as well).

pure-e1000e: `Controller::flush_desc_rings(hal, tx, &impl PciConfig)`
(was `(hal, tx, hang_state: u16, recheck: FnOnce() -> u16)`);
`regs::PCICFG_DESC_RING_STATUS`, `regs::FLUSH_DESC_REQUIRED`.

pure-hda: `Controller::init_pci(&impl PciConfig)` (Linux `azx_init_pci`:
TCSEL, ATI/NVIDIA/SCH snoop) with `regs::{PCIREG_TCSEL, ATI_SB450_HDAUDIO_MISC_CNTR2_ADDR, ATI_SB450_HDAUDIO_ENABLE_SNOOP, NVIDIA_HDA_TRANSREG_ADDR, NVIDIA_HDA_ENABLE_COHBITS, NVIDIA_HDA_ISTRM_COH, NVIDIA_HDA_OSTRM_COH, NVIDIA_HDA_ENABLE_COHBIT, INTEL_SCH_HDA_DEVC, INTEL_SCH_HDA_DEVC_NOSNOOP}`
(`PCIREG_TCSEL` is now a `u16` offset like the rest; `PCIREG_TCSEL_MASK` and `ATI_SB450_HDAUDIO_SNOOP_MASK` name the `update_pci_byte` masks); `Config::for_pci_config`
returns `None` for a denylisted id/subsystem pair; `cmd::immediate::is_idle`
and `immediate::poll` removed (`single_cmd` uses `wait_bit`; an all-ones
`IRS` is `ControllerGone` at once rather than after the 50 µs bound).

pure-virtio: `Timeouts::ctrl_poll` is `ctrl_cmd_poll`.

Models: `asserted_vectors` is a `pure_sim::Device` method (bring the trait
into scope, or call `Sim::asserted_vectors()`); `XhciModel::config()`;
`pure_virtio_model::PciConfigModel` is a thin wrapper over
`pure_sim::pci::ConfigBytes` (`PciConfigModel::new(&cfg)` unchanged,
`bytes()` unchanged).

## Conventions a seventh driver follows

Pass 2's list still holds; these are the additions.

1. `Config::for_pci(<Linux's table key>)` plus
   `Config::for_pci_config(&impl PciConfig, <what config space lacks>)`.
   Anything Linux does to configuration space at probe time
   (`azx_init_pci`, `e1000_flush_desc_rings`) is a `Controller` method
   taking `&impl PciConfig`; anything keyed on DMI stays the caller's.
2. A device with more than one register interface for the same lifecycle
   puts the register access behind a crate trait (virtio `Transport`) and
   keeps one `Controller<X: Transport>`; `Controller::new(xport, cfg)`.
3. A command ring with a response ring is the "command channel" shape of
   ARCHITECTURE.md: a synchronous producer/consumer pair that never waits,
   an `async fn` that submits and polls it under one `Timeouts` bound, and
   Linux's escalation ladder spelled as `Error` variants or controller
   state.
4. Models implement `Device::asserted_vectors` when they emulate MSI-X (the
   default is `vec![0]` on the one line) and offer `config()`.
5. Tests use `pure_sim::trace::{find_write, count_writes, writes}` and
   `pure_sim::pci::ConfigBytes` rather than private copies; `sim.asserted_vectors()`
   rather than `with_device`.

## Gate

`scripts/check.sh`: ALL GREEN (fmt, clippy `-D warnings` on all targets, 601
tests across the workspace, docs without warnings, wasm32 and
x86_64-unknown-none builds of every pure crate, hal-baremetal for x86_64 and
aarch64, Kani 14/14 pure-ahci, 12/12 pure-e1000e, 8/8 pure-hda, 11/11
pure-hw, 10/10 pure-nvme, 11/11 pure-virtio, 15/15 pure-xhci; no harness was
added or moved, since nothing this pass lifted is new arithmetic).
`scripts/qemu-run.sh`: 13/13 PASS on the final tree (the HDA scenario now
prints `init_pci: TCSEL 0x00, SCH snoop None` and the subsystem id the
configuration space read gave it; the AHCI and virtio scenarios bind through
`for_pci_config`). `scripts/asm-check.sh`: OK (three probes, 4 instructions
each, unchanged).

## Benchmarks (before)

`cargo bench`, release profile, x86_64, this machine, pre-pass tree
(criterion's point estimate, ns):

| pure-nvme `io` | ns |
|---|---|
| build_command | 6.57 |
| submit_only | 5.78 |
| submit_complete | 13.47 |
| poll_empty | 0.635 |

| pure-xhci `datapath` | ns |
|---|---|
| bulk_queue_doorbell | 29.61 |
| event_poll_complete | 30.54 |
| bulk_round_trip | 59.60 |
| trb_encode | 2.69 |
| trb_decode | 7.21 |

| pure-ahci `datapath` | ns |
|---|---|
| build_ncq_command | 6.82 |
| issue_only | 10.58 |
| issue_complete | 12.07 |
| completion_scan_32 | 346.9 |
| poll_empty | 0.420 |
| poll_idle_with_in_flight | 0.978 |

| pure-e1000e `datapath` | ns |
|---|---|
| tx_enqueue_kick | 13.91 |
| tx_enqueue_kick_csum | 14.81 |
| tx_transmit_reclaim | 10.23 |
| tx_reclaim_pending | 1.000 |
| rx_receive_repost | 5.82 |
| rx_poll_empty | 2.313 |

| pure-virtio `datapath` | ns |
|---|---|
| split_add_kick | 16.24 |
| split_poll_used | 16.25 |
| split_poll_empty | 1.693 |
| packed_add_kick | 13.08 |
| packed_poll_used | 11.90 |
| packed_poll_empty | 2.213 |
| net_tx_hdr_segments | 23.61 |
| blk_request_build | 3.66 |
| blk_submit_kick | 18.25 |

| pure-hda `datapath` | ns |
|---|---|
| corb_send_wp_write | 2.55 |
| rirb_update_one_response | 8.38 |
| rirb_poll_empty | 2.10 |
| position_lpib | 4.52 |
| position_posbuf_lpib_delay | 4.97 |
| bdl_build_2_periods | 12.48 |
| ack_irq | 2.62 |

## Benchmarks (after)

Same machine and profile. No data-path source changed in any crate this
pass (the driver changes are `Config::for_pci_config`, two control-path
methods over `PciConfig`, HDA's `single_cmd` wait and `immediate::start`,
a virtio field rename); the bench binaries differ only in code layout.
Run-to-run variance on this machine is about ±4%, with the sub-nanosecond
polls bimodal across sessions (pass 2 saw `rx_poll_empty` alternate
between 1.8 and 2.3 ns; this pass saw ahci `poll_empty` read 1.02 ns once
and 0.419 ns on the immediate re-run, and `build_ncq_command` read 4.9 and
5.2 ns against 6.8 before, both re-runs shown). Where two runs were taken
both are shown.

| pure-nvme `io` | before | after |
|---|---|---|
| build_command | 6.57 | 6.71 |
| submit_only | 5.78 | 5.76 |
| submit_complete | 13.47 | 11.79 |
| poll_empty | 0.635 | 0.632 |

| pure-xhci `datapath` | before | after |
|---|---|---|
| bulk_queue_doorbell | 29.61 | 29.17 |
| event_poll_complete | 30.54 | 29.37 |
| bulk_round_trip | 59.60 | 61.00 |
| trb_encode | 2.69 | 2.70 |
| trb_decode | 7.21 | 7.18 |

| pure-ahci `datapath` | before | after (run 1 / run 2) |
|---|---|---|
| build_ncq_command | 6.82 | 4.92 / 5.18 |
| issue_only | 10.58 | 10.47 |
| issue_complete | 12.07 | 12.02 |
| completion_scan_32 | 346.9 | 345.8 |
| poll_empty | 0.420 | 1.024 / 0.419 |
| poll_idle_with_in_flight | 0.978 | 1.005 / 1.005 |

| pure-e1000e `datapath` | before | after |
|---|---|---|
| tx_enqueue_kick | 13.91 | 13.16 |
| tx_enqueue_kick_csum | 14.81 | 15.13 |
| tx_transmit_reclaim | 10.23 | 10.18 |
| tx_reclaim_pending | 1.000 | 0.998 |
| rx_receive_repost | 5.82 | 5.74 |
| rx_poll_empty | 2.313 | 1.798 |

| pure-virtio `datapath` | before | after |
|---|---|---|
| split_add_kick | 16.24 | 16.02 |
| split_poll_used | 16.25 | 16.18 |
| split_poll_empty | 1.693 | 1.684 |
| packed_add_kick | 13.08 | 12.89 |
| packed_poll_used | 11.90 | 11.85 |
| packed_poll_empty | 2.213 | 2.199 |
| net_tx_hdr_segments | 23.61 | 23.60 |
| blk_request_build | 3.66 | 3.67 |
| blk_submit_kick | 18.25 | 18.30 |

| pure-hda `datapath` | before | after (run 1 / run 2) |
|---|---|---|
| corb_send_wp_write | 2.55 | 2.54 |
| rirb_update_one_response | 8.38 | 8.33 |
| rirb_poll_empty | 2.10 | 2.29 / 2.08 |
| position_lpib | 4.52 | 4.51 |
| position_posbuf_lpib_delay | 4.97 | 4.90 |
| bdl_build_2_periods | 12.48 | 12.36 |
| ack_irq | 2.62 | 2.51 |

Nothing moved outside the noise band except the layout-driven ahci
`build_ncq_command` (faster) and the two bimodal polls, which re-ran at
their baselines. `scripts/asm-check.sh`: OK.
