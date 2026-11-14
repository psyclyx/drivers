# Cohesion pass 2

Since pass 1 (`cohesion-pass-1.md`) two more drivers landed, each by a
different author: `pure-ahci` (SATA: per-port command slots, FIS codecs) and
`pure-e1000e` (NIC: Tx/Rx descriptor rings, PHY/NVM/semaphore protocols).
This is the inventory of where the four drivers and four models invented the
same thing again or shaped the same thing differently, with the decision for
each. Line numbers are from the tree at commit `6034c46` (before this pass).

Legend: **lift** = moved into `pure-hw` (driver side) or `pure-sim` (model
side); **unify** = made consistent in place; **leave** = kept as is, with the
reason.

## 1. Re-examined from pass 1

| # | Finding | Evidence | Decision |
|---|---------|----------|----------|
| 1.1 | **Descriptor ring over `DmaBuffer` with a fixed entry size** (pass-1 3.5) now has three users with the same shell: `Ring` + buffer + "tail the device has seen" + slot write with `sync_for_device` + fence-then-store publish. nvme `SubmissionQueue { buf, ring, entry_shift, rung_tail }` with `push`/`needs_doorbell`/`ring_doorbell`/`reclaim`; e1000e `TxQueue { buf, ring, rung_tail, .. }` with `write_desc`/`needs_kick`/`kick`; e1000e `RxQueue { buf, ring, rung_tail, .. }` with `refill`/`needs_kick`/`kick`. All three check the buffer the same way (`BufferTooSmall`, `BufferMisaligned`). | `pure-nvme/src/queue.rs:76-198`; `pure-e1000e/src/tx.rs:186-213,273-278,415-438`; `pure-e1000e/src/rx.rs:204-240,306-351`; `check_queue_buffer`/`check_ring`/`check_rx_ring`. | **lift** `pure_hw::ring::DescRing<D>`: `new(buf, size, entry_size, align)`, `claim`, `write`, `offset`, `needs_doorbell`, `ring_doorbell(hal, mmio, reg)`, `set_head`, `pop`, `reset`, buffer accessors, with its `Ring` FIFO proptest extended to bytes-land-at-slot and Kani `desc_ring_offsets_and_doorbell`. nvme `SubmissionQueue` and e1000e `TxQueue`/`RxQueue` are now typed shells over it. Geometries that differ stay out: AHCI's 32-slot command list is mask-addressed, not a FIFO (1.3); xHCI's segmented ring with Link TRBs keeps `RingIndex`/`TrbRing`. |
| 1.2 | **Model register files** (pass-1 1.15), now four. The *masking* part is small and model-specific (nvme: 5 side-effect-free writes out of 13 offsets; xhci: USBSTS/IMAN/ERDP RW1C plus masks, ~8 of 20 arms; ahci: IS/PxIS/PxSERR/PxSNTF RW1C, PxSACT/PxCI W1S, CAP/PxCMD RO masks, ~9 of 25 arms; e1000e: ICR RW1C, IMS W1S, IMC W1C-on-IMS, 3 of 20 arms) and the storage differs (typed fields / `Vec` of interrupter sets / a `PortRegs` struct per port / a flat word store). A generic attribute table would replace one-line `x &= !v` arms with equally long table rows and force four storage rewrites. What *is* identical is the access-width shim: nvme, xhci and e1000e each hand-write the same 20 lines turning `(offset, Width)` reads/writes into dword reads/writes (64-bit split, sub-dword shift and merge). | `pure-nvme-model/src/lib.rs:1328-1359`; `pure-xhci-model/src/lib.rs:804-842`; `pure-e1000e-model/src/lib.rs:1124-1161`; ahci rejects non-32-bit accesses (`:1163-1192`). | **lift** the width shim as `pure_sim::regfile::{read_dwords, write_dwords}` (adopted by the three dword models; ahci keeps its "32-bit only" stance, which is the AHCI spec's). **leave** the attribute masks: nearly every write in all four models is side-effecting and the few that are not are one-liners. |

## 2. Duplicated concepts

| # | Finding | Evidence | Decision |
|---|---------|----------|----------|
| 2.1 | **Slot/tag masks.** AHCI `Port` keeps `reserved`/`issued`/`ncq_in_flight`/`pio_in` masks; `reserve` hands out the lowest free bit; `Completions` walks set bits with `trailing_zeros`. nvme leaves cids to the caller (Linux: blk-mq tags) except the admin queue's round-robin `alloc_cid`; xHCI identifies by TRB pointer; e1000e by `TxHandle`. The mask arithmetic `slot_mask(n)`/`low_bits(n)` is written three times (ahci `port.rs`, `ctrl.rs`, the ahci model) and is exactly `<u32 as pure_hw::Bits>::low_mask(n)`, already Kani-proved. | `pure-ahci/src/port.rs:425-460,815-824`; `pure-ahci/src/ctrl.rs:699-701`; `pure-ahci-model/src/lib.rs:1247`; `pure-nvme/src/ctrl.rs:216-224`. | **leave** the pool: one real allocator user; NVMe's I/O cids are the caller's by design (its README says so) and the admin queue is round-robin by Linux's choice, which the model tests observe; xHCI and e1000e do not allocate ids at all. A `pure_hw` bit pool would have one user. **unify** the mask arithmetic on `Bits::low_mask` (three copies removed; the ahci Kani harness `port_base_and_slot_mask` now covers `Port`'s use of it). |
| 2.2 | **Wait for a register field.** 46 bounded waits across the four crates; 27 are the same shape: read one register, test one field against a wanted value, retry every `poll` until `timeout`, with nvme and xhci also treating an all-ones read as "device gone" (Linux `nvme_wait_ready`: `csts == ~0`; `xhci_handshake`: `result == ~(u32)0` → `-ENODEV`). nvme wraps it as `wait_csts`/`wait_csts_field`, xhci as `handshake32(offset, done)`, ahci writes `wait_for` + closure each time, e1000e wraps `wait_for` as `Hw::wait(Wait, ..)`. The rest (admin/command completion polls, AHCI `wait_ready` with its slow-link warning, debounce, e1000e's write-then-read-back semaphore latches) are genuinely different. | nvme `ctrl.rs:606-662` (3 sites); xhci `ctrl.rs:325-344` + 8 `handshake32` callers + `:376` (BIOS semaphore); ahci `ctrl.rs:577,588,619,814,866,938,1211` (7); e1000e `nvm.rs:175`, `phy.rs:653,1201`, `sem.rs:172,236,271`, `i82571.rs:113`, `ich8lan.rs:215,244,464,1414,1750`, `mac.rs:815`, `ctrl.rs:1329` (14). | **lift** `pure_hw::wait::{wait_field, wait_bit, WaitError}` over a new `bits::Register` trait (implemented by every `bitfield!` type and the primitives) so the call is `wait_bit(hal, mmio, CSTS, Csts::RDY, true, timeout, poll)`. `WaitError::Gone` is the all-ones rule both Linux drivers use. Migrated: nvme 3, xhci 9, ahci 7, e1000e 13 sites (32 total). e1000e's `Hw::wait` stays for the non-field probes (flash cycles through the flash window, the `EEMNGCTL` mask poll, the write-then-read-back semaphore latches) and gains `Hw::wait_bit`; ahci keeps `wait_for` for `wait_ready` (its slow-link warning) and `exec_internal` (two registers). |
| 2.3 | **`Segment { addr, len }`** for scatter lists: nvme `prp::Segment { addr: BusAddr, len: usize }`, ahci `port::Segment { addr, len: u32 }`, e1000e `tx::Segment { addr, len: u32 }`. xHCI's `BulkRequest { buffer, len }` is one buffer the driver chunks itself, not a scatter element. | `pure-nvme/src/prp.rs:47-67`; `pure-ahci/src/port.rs:86-102`; `pure-e1000e/src/tx.rs:48-64`. | **lift** `pure_hw::dma::Segment { addr: BusAddr, len: u32 }` (Linux `struct scatterlist` lengths are `unsigned int`). nvme's `usize` becomes `u32` (`end()` stays `u64`); the three crates re-export it from their old paths. xHCI **leave**: a TD is one buffer, the TRB split is the driver's. |
| 2.4 | **`Timeouts`.** Four structs, each with `LINUX` and `Default = LINUX`. Carried in `Config.timeouts` by nvme, ahci (copied into `PortConfig`), e1000e; xhci has no `Config` and uses `Controller::set_timeouts`. xhci also has five literal durations outside its `Timeouts` (`from_micros(10)` BIOS poll, `from_millis(1)` Intel HCRST delay, `from_millis(2)` SetAddress recovery, `from_millis(10)` port-reset poll, `from_millis(36)` link-training poll). | `pure-xhci/src/ctrl.rs:46-110,183-186,379,482,796,1323,1345`; CLAUDE.md names both carriers. | **unify** on `Config.timeouts`: xhci gets `ctrl::Config { quirks, timeouts }` with `Config::new(quirks)` and `Config::for_pci(id, revision, hci_version)`; `Controller::new(mmio, cfg)`; `set_timeouts` removed. The five literals become `Timeouts` fields (`bios_handoff_poll`, `intel_reset_delay`, `set_address_recovery`, `port_reset_poll`, `link_training_poll`). Field naming convention recorded: `<wait>` for the bound, `<wait>_poll` for its interval. |
| 2.5 | **Error enums.** Timeout: nvme/ahci/e1000e `Timeout { waiting_for: Wait, timeout }`, xhci `Timeout(Timeout)` with no `Wait`. Device gone: `ControllerGone` (nvme, xhci), `HbaGone` (ahci), `DeviceGone` (e1000e). Invalid argument: `Invalid(Invalid)` ×3, xhci unit `InvalidArgument` (15 sites, no detail). `Unsupported`: payload differs (enum / enum / `&'static str` / unit) but the name agrees. `Wait` `Display`: nvme and ahci implement it, e1000e prints `Debug`. | `pure-xhci/src/error.rs:16-68`; `pure-ahci/src/error.rs:27`; `pure-e1000e/src/error.rs:83`; `grep InvalidArgument pure-xhci/src` = 15. | **unify**: every crate's device-vanished variant is `ControllerGone` (the type is `Controller` in all four); xhci `Error::Timeout { waiting_for: Wait, timeout }` with an xhci `Wait` enum, and `Error::Invalid(Invalid)` with an xhci `Invalid` enum carrying what the other three carry (`BufferTooSmall`, `BufferMisaligned`, ids out of range); e1000e `Wait` gains `Display`. Device-fault vocabulary (`ControllerFatal`/CFS, `ControllerError`/HCE, `PortError`/PxIS, `PhyHung`) stays spec-named, as pass 1 decided. |
| 2.6 | **PCI lookup names.** nvme `quirks::pci_quirks(PciId) -> Quirks` + `Config::for_pci(PciId)`; xhci `quirks::pci_quirks(PciId, rev, hci_version) -> Quirks`, no `Config`; ahci `quirks::pci_quirks(PciId) -> Option<&PciQuirk>` (a table *row*), `board_for(&PciIdentity) -> Option<Board>`, `Config::for_board`; e1000e `board_for(PciId) -> Option<Board>`, `Config::for_pci(PciId) -> Result<Config>`. | `pure-nvme/src/quirks.rs:468`, `ctrl.rs:188`; `pure-xhci/src/quirks.rs:366`; `pure-ahci/src/quirks.rs:634,642`, `ctrl.rs:285`; `pure-e1000e/src/quirks.rs:700`, `ctrl.rs:119`. | **unify** on one entry point per crate, `Config::for_pci(..)`: nvme (unchanged), xhci (new), ahci (`for_pci(&PciIdentity) -> Option<Config>`, `for_board` kept as the step under it), e1000e (unchanged). Table lookups keep their Linux shape and the two names that already agree pairwise: `pci_quirks` (nvme, xhci: id → flag set) and `board_for` (ahci, e1000e: id → board). ahci's row lookup is renamed `pci_row` so `pci_quirks` means one thing. Return types differ (infallible where Linux binds any class-matched device, `Option`/`Result` where its table may not bind). |
| 2.7 | **Lifecycle verbs.** nvme `new / enable / identify_* / create_io_queue_pair / delete_io_queue_pair / shutdown / disable`; xhci `new / bios_handoff / halt / reset / program / run / stop`; ahci `Controller::new / bios_handoff / reset / enable_interrupts`, `Port::init / reset_link / identify / configure / stop_engine`; e1000e `new / reset / configure / up / down / release_hw_control`. | each `lib.rs` "Wiring it into a kernel". | **leave** the verbs and **unify** the documentation: the stages that are the same get shared names in ARCHITECTURE.md (attach, handoff, reset, configure, start, stop, recover) and every `lib.rs` gets a "Lifecycle" table mapping those stages to its methods and the Linux functions they mirror. Renaming `run`→`up` or `enable`→`reset` would cut the cross-reference to `xhci_run`/`e1000e_up`/`nvme_enable_ctrl` that is the crates' purpose. The constructor shape is unified: every `Controller::new` takes `cfg: Config` last (xhci joins). nvme and xhci gain `config()` like ahci and e1000e. |
| 2.8 | **Doorbell verb on queues.** nvme `ring_doorbell`/`needs_doorbell`; e1000e `kick`/`needs_kick`; xhci `Doorbells::ring`. | `pure-e1000e/src/tx.rs:276,428`, `rx.rs:309,341`. | **unify** e1000e on `ring_doorbell`/`needs_doorbell` (the `DescRing` method names, and CLAUDE.md's word). xhci `Doorbells::ring` stays: it is the doorbell *array*, not a ring's tail publish. |
| 2.9 | **Model fault/hotplug API.** Fault injection: nvme `inject(FaultRule)`, ahci `inject(FaultRule)`, e1000e `inject(Fault)`, xhci `faults: Faults` (bool switches). Device vanishes: nvme `vanish()`, ahci `set_gone(bool)`, e1000e `inject(Fault::Vanish)`, xhci none. MSI-X: nvme `asserted_vectors() -> Vec<u16>`, e1000e `asserted_vectors() -> Vec<u8>`; xhci and ahci emulate one line. | model `lib.rs` files; `pure-ahci/tests/bringup.rs:179`; `pure-e1000e/tests/faults.rs:201`. | **unify** `vanish()` on the three models that can (ahci `set_gone` → `vanish`, e1000e `Fault::Vanish` → `vanish()`), `asserted_vectors() -> Vec<u16>` on both MSI-X models. **leave** `pure_sim::Device::irq_asserted` as the one line: two models emulate MSI-X, below the threshold for a trait method; `asserted_vectors` is the model-side convention for the next one. |

## 3. Things a driver re-implements that `pure-hw` offers

| # | Finding | Evidence | Decision |
|---|---------|----------|----------|
| 3.1 | e1000e `ReadU8` extension trait for a one-byte `DmaBuffer` read. | `pure-e1000e/src/tx.rs:577-586`, used at `tx.rs:402,460,477`, `rx.rs:369-371`. | **lift** `DmaBuffer::read_u8`/`write_u8` default methods; the trait goes. |
| 3.2 | Hand-rolled read-modify-write where `Mmio::modify` applies: xhci `halt`, `start`, `reset`, `run`, `bios_handoff` (USBLEGCTLSTS); ahci `wake_link`. | `pure-xhci/src/ctrl.rs:399-402,423-424,448-449,458-459,479-480,559-560`; `pure-ahci/src/ctrl.rs:2051-2052`. | **unify**: `modify`. Same one read and one write. |
| 3.3 | xhci `PortStatus::*_changed` test literal bit numbers (`1 << 17`) instead of the `Portsc` fields two lines away. | `pure-xhci/src/ctrl.rs:1389-1414`. | **unify**: `Portsc::CSC.mask()` etc. |
| 3.4 | `pure-hw` items with zero external users: none new. `Ring::set_tail` (0 driver uses; the Kani harness builds arbitrary states with it) and `Fence::Full` (caller contract) stay, as pass 1 decided. `Mmio::window` has 3 users (xhci `regs`, boot-qemu). | `grep` over drivers, models, tests, boot-qemu. | **leave**. |

## 4. Docs

| # | Finding | Decision |
|---|---------|----------|
| 4.1 | lib.rs headings agree (Layers / Who owns what / Concurrency contract / Waiting / Wiring it into a kernel); none has a lifecycle map. | **unify**: add "Lifecycle" to all four (2.7). |
| 4.2 | READMEs: nvme/ahci/e1000e use Scope / Layout and ownership / Verification / Performance / Integrating / Known gaps; xhci adds a stale "Gate status" section and lists Kani harnesses twice. | **unify**: xhci README folds the gate line into Verification like the others. Bench tables refreshed from this pass's runs where they changed. |
| 4.3 | ARCHITECTURE.md "every driver reads the same way" predates `Config`, `Segment`, `DescRing`, `wait_bit`, the error shape and the lifecycle stages. CLAUDE.md names two `Timeouts` carriers. Root README's `pure-hw` row lists what pass 1 lifted. | **unify**: all three updated. |

## 5. Not changed, and why (for the fifth author)

* The bench in `pure-nvme` is still `--bench io` while the other three are
  `--bench datapath`: the gate commands name it; renaming would only move a
  word. A new driver's bench is `datapath`.
* `tests/common` differ in size (xhci's harness routes events to mailboxes
  because xHCI's interrupter is shared by every ring); the three simple ones
  share the `world(cfg) -> (Sim, Controller)`, `world_with`, `bring_up`
  shape, which a new crate should copy.
* `IoQueuePair::completions` / `Port::completions` (iterators) versus
  e1000e `reclaim(&handle)` + `receive()` and xhci `complete(&event)`: four
  completion models because four devices identify completions differently
  (pass-1 1.7).
* AHCI's per-port `Timeouts` copy inside `PortConfig`: the port is a
  separately owned value and needs its bounds without borrowing the
  controller.

## `pure-hw` API changes

Added (all additive; no trait signature changed):

* `dma::Segment { addr: BusAddr, len: u32 }` with `new`, `end`, `is_empty`
  (re-exported at the root).
* `DmaBuffer::read_u8` / `write_u8` default methods.
* `bits::Register` trait (`Raw`, `raw`, `from_raw`, `is_all_ones`),
  implemented by the primitives and by every `bitfield!` type.
* `ring::DescRing<D, S: EntryShift = DynShift>` and `ring::RingError`
  (re-exported at the root), with a proptest against the FIFO-plus-memory
  model and the Kani harness `desc_ring_offsets_and_doorbell`. The entry
  size is a type: `ConstShift<N>` when the driver fixes it (e1000e's 16-byte
  descriptors: the slot offset folds to a constant shift, as it did before
  the lift), `DynShift(n)` when the device decides it (NVMe's 64/128-byte
  SQEs). The first version used a runtime field for both and cost e1000e
  +11% on `tx_enqueue_kick_csum`; the type parameter removed it.
* `wait::wait_field`, `wait::wait_bit`, `wait::WaitError` (re-exported at
  the root with `wait_for`), with unit tests over `NopHal` and a
  tick-counting `Hal`.
* Kani `segment_and_register_basics`.

Removed: nothing. (`Ring::set_tail` and `Fence::Full` stay, as pass 1
decided; `Mmio::window` has three users.)

## `pure-sim` API changes

Added: `regfile::DwordRegs` (`read_dword`/`write_dword` plus the derived
`read_dwords`/`write_dwords` width shim), adopted by the nvme, xhci and
e1000e models. `Device::irq_asserted` documents the `asserted_vectors()`
convention for MSI-X models.

## Driver API changes a kernel integrator sees

pure-nvme:

* `prp::Segment` is `pure_hw::Segment` (`len` is `u32`, was `usize`); still
  re-exported from `pure_nvme::prp` and the root.
* `queue::SubmissionQueue` is a shell over `pure_hw::DescRing<D, DynShift>`;
  same methods (`entry_shift()` is no longer `const fn`).
* `Controller::config()`.
* `error::Invalid: From<pure_hw::RingError>`.

pure-xhci:

* `ctrl::Config { quirks, timeouts }` with `Config::new(quirks)` and
  `Config::for_pci(id, revision, hci_version)`; `Controller::new(mmio, cfg)`
  (was `(mmio, quirks)`); `Controller::set_timeouts` removed;
  `Controller::config()`.
* `Timeouts` gains `bios_handoff_poll`, `port_reset_poll`,
  `link_training_poll`, `intel_reset_delay`, `set_address_recovery`
  (the five literals that were in the code).
* `Error::Timeout { waiting_for: Wait, timeout }` (was `Timeout(Timeout)`)
  with `error::Wait`; `Error::Invalid(Invalid)` (was the unit
  `InvalidArgument`) with `error::Invalid { BufferTooSmall, BufferMisaligned,
  RingGeometry, SlotId, ScratchpadIndex, NotUsb3Port }`; `From<Timeout>`
  for `Error` removed (use `Error::timed_out(Wait, Timeout)`).
* `regs::CRCR_LO` / `CrcrLo`: the 32-bit view Linux polls `CRR` through.
* `PortStatus::*_changed` are no longer `const fn` (they use the `Portsc`
  fields instead of literal bit numbers).

pure-ahci:

* `port::Segment` is `pure_hw::Segment` (same shape); still re-exported.
* `Error::HbaGone` is `Error::ControllerGone`.
* `Config::for_pci(&PciIdentity) -> Option<Config>`; `quirks::pci_quirks`
  (the table row) is `quirks::pci_row`; `board_for` and `Config::for_board`
  unchanged.
* `port::slot_mask` removed (`<u32 as pure_hw::Bits>::low_mask`).

pure-e1000e:

* `tx::Segment` is `pure_hw::Segment` (same shape); still re-exported.
* `TxQueue::kick`/`needs_kick` and `RxQueue::kick`/`needs_kick` are
  `ring_doorbell`/`needs_doorbell`; both queues are shells over
  `pure_hw::DescRing<D, ConstShift<4>>` (`len_bytes()` is no longer
  `const fn`).
* `Error::DeviceGone` is `Error::ControllerGone`; `error::Wait` implements
  `Display`; `Error::from_wait(Wait, WaitError)`.
* `Hw::wait_bit(what, reg, bit, want, bound, poll)` beside `Hw::wait`.
* `wire::DESC_SHIFT`.

Models: `AhciModel::set_gone(bool)` is `vanish()`; `E1000eModel` gains
`vanish()` and loses `Fault::Vanish`; `E1000eModel::asserted_vectors`
returns `Vec<u16>` like the nvme model's.

Call sites moved to `wait_bit`/`wait_field`: nvme 3, xhci 9 (8 `handshake32`
plus the BIOS semaphore), ahci 7, e1000e 13.

## Conventions a fifth driver (virtio, Intel HDA) follows

Everything below is what the four existing crates now do; ARCHITECTURE.md
and CLAUDE.md say the same in fewer words.

1. `Controller::new(mmio, .., cfg: Config)` reads capabilities and writes
   nothing. `Config` carries `quirks` and `timeouts: Timeouts` (plus the
   device's knobs); `Config::for_pci(..)` fills Linux's defaults from the
   quirk table. Expose `config()`, `quirks()`, `timeouts()`, `mmio()`.
2. `quirks.rs`: a `pure_hw::flags!` set with Linux's bit numbers; the
   lookup is `pci_quirks(PciId, ..) -> Quirks` if Linux's table yields flags,
   `board_for(..) -> Option<Board>` if it yields a board. A virtio driver
   keys on the virtio device id the same way.
3. `Timeouts` with `LINUX` and `Default = LINUX`: every bound `x` with its
   poll `x_poll`, every fixed delay, nothing literal in the code. Register
   field waits are `pure_hw::wait::wait_bit`/`wait_field` (wrap them once in
   a crate helper that maps `WaitError` to your `Error`); other probes are
   `wait_for`.
4. `Error`: `Timeout { waiting_for: Wait, timeout }` with a `Wait` enum
   that implements `Display`; `ControllerGone`; `Invalid(Invalid)` with
   `BufferTooSmall { need, have }` and `BufferMisaligned { align }` (and
   `From<pure_hw::RingError>`); `Unsupported`; device faults named as the
   spec names them. `Display` and `core::error::Error` on all of them.
5. Payload arrives as `pure_hw::Segment`s (re-export it from the module that
   consumes them). A host-produced ring with a tail register (a virtqueue's
   descriptor table is *not* one; an HDA stream's BDL is not one either, but
   a virtio-modern "available ring" index publish is close) is a
   `pure_hw::DescRing<D, ConstShift<N>>` when the entry size is the spec's,
   `DynShift` when the device picks it. Ring-publishing methods are
   `ring_doorbell`/`needs_doorbell` and take `hal` to fence.
6. Reads of one byte or LE words from `DmaBuffer` use `read_u8`/
   `read_u16_le`/..; register read-modify-write uses `Mmio::modify`; bit
   tests use `bitfield!` fields, not literals.
7. `lib.rs` headings: Layers; Who owns what; Concurrency contract; Waiting;
   Lifecycle (attach / handoff / reset / configure / start / stop / recover,
   mapped to your methods and the Linux functions); Wiring it into a kernel.
   README: Scope (with "Linux files covered"); Layout and ownership;
   Verification (tiers per component, Kani harness names, Miri line);
   Performance (bench table from `benches/datapath.rs` against `NopHal` +
   `ArrayMmio` + `HostDma`); Integrating; Known gaps.
8. The model: `ModelConfig`, `XModel::new`, `inject(..)` for faults,
   `vanish()`, `asserted_vectors() -> Vec<u16>` if it emulates MSI-X,
   `pure_sim::regfile::DwordRegs` under `Device` when registers are dwords;
   decode with the driver's `wire`, behave independently.
9. `tests/common/mod.rs`: `world(ModelConfig) -> (Sim, Controller)`,
   `world_with(cfg, config)`, `bring_up(..)`, fast `Timeouts` for the fault
   tests. Scenario tests in `tests/{bringup,io|datapath,faults}.rs`, a
   `prop_*` test against a shadow model, Kani harnesses in `src/proofs.rs`.
10. A `boot-qemu` scenario and a `wasm` demo, both using `Config::for_pci`.

## Gate

`scripts/check.sh`: ALL GREEN (fmt, clippy `-D warnings`, 403 tests across
the workspace, docs without warnings, wasm32 and x86_64-unknown-none builds
of every pure crate, hal-baremetal for x86_64 and aarch64, Kani 14/14
pure-ahci, 12/12 pure-e1000e, 10/10 pure-hw (two new:
`desc_ring_offsets_and_doorbell`, `segment_and_register_basics`), 10/10
pure-nvme, 15/15 pure-xhci). `scripts/qemu-run.sh`: 9/9 PASS on the final
tree. `scripts/asm-check.sh`: OK. The four wasm demos build for
`wasm32-wasip1` and run under wasmtime.

## Benchmarks (before)

`cargo bench`, release profile, x86_64, this machine, pre-pass tree
(criterion's point estimate):

| pure-nvme `io` | ns |
|---|---|
| build_command | 6.55 |
| submit_only | 5.71 |
| submit_complete | 12.01 |
| poll_empty | 0.632 |

| pure-xhci `datapath` | ns |
|---|---|
| bulk_queue_doorbell | 28.41 |
| event_poll_complete | 30.28 |
| bulk_round_trip | 60.53 |
| trb_encode | 2.69 |
| trb_decode | 7.29 |

| pure-ahci `datapath` | ns |
|---|---|
| build_ncq_command | 7.05 |
| issue_only | 10.48 |
| issue_complete | 11.86 |
| completion_scan_32 | 345.8 |
| poll_empty | 0.418 |
| poll_idle_with_in_flight | 0.987 |

| pure-e1000e `datapath` | ns |
|---|---|
| tx_enqueue_kick | 13.12 |
| tx_enqueue_kick_csum | 14.62 |
| tx_transmit_reclaim | 9.97 |
| tx_reclaim_pending | 1.027 |
| rx_receive_repost | 5.94 |
| rx_poll_empty | 2.317 |

## Benchmarks (after)

Same machine and profile. Run-to-run variance on this machine is about
±4% (e1000e `tx_enqueue_kick` measured 13.75 and 13.25 ns in two
consecutive runs of the same binary; `rx_poll_empty` alternates between
1.8 and 2.3 ns across sessions, before and after alike), so differences
inside that band are noise. Where two runs were taken both are shown.

| pure-nvme `io` | before | after |
|---|---|---|
| build_command | 6.55 | 6.79 / 6.60 |
| submit_only | 5.71 | 5.75 / 5.70 |
| submit_complete | 12.01 | 11.84 / 12.06 |
| poll_empty | 0.632 | 0.640 / 0.638 |

| pure-xhci `datapath` | before | after |
|---|---|---|
| bulk_queue_doorbell | 28.41 | 29.05 |
| event_poll_complete | 30.28 | 29.49 |
| bulk_round_trip | 60.53 | 61.08 |
| trb_encode | 2.69 | 2.70 |
| trb_decode | 7.29 | 7.22 |

| pure-ahci `datapath` | before | after |
|---|---|---|
| build_ncq_command | 7.05 | 7.22 |
| issue_only | 10.48 | 10.49 |
| issue_complete | 11.86 | 12.12 |
| completion_scan_32 | 345.8 | 346.1 |
| poll_empty | 0.418 | 0.421 |
| poll_idle_with_in_flight | 0.987 | 0.994 |

| pure-e1000e `datapath` | before | after (run 1 / run 2) |
|---|---|---|
| tx_enqueue_kick | 13.12 | 13.75 / 13.25 |
| tx_enqueue_kick_csum | 14.62 | 14.68 / 15.26 |
| tx_transmit_reclaim | 9.97 | 10.09 / 10.21 |
| tx_reclaim_pending | 1.027 | 0.988 / 0.981 |
| rx_receive_repost | 5.94 | 5.80 / 5.75 |
| rx_poll_empty | 2.317 | 2.306 / 1.813 |

No xHCI or AHCI data-path code changed in this pass (their numbers are a
noise reference). The nvme SQ and the e1000e Tx/Rx rings now go through
`DescRing`; with the entry shift a type parameter their codegen is the
constant shift it was. `scripts/asm-check.sh`: OK (the three probes are 4
instructions each, as before).
