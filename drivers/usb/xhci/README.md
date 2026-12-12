# pure-xhci

A pure, verified, `no_std` reimplementation of the Linux xHCI (USB 3 host
controller) driver over [`pure-hw`](../../../base/hw). No allocation, no
`unsafe`, no locks, no atomics; every register, every byte of shared
memory and every wait goes through a trait the caller implements.

It is the hardware half of a USB stack: it brings a controller up,
enumerates devices far enough to run control and bulk/interrupt transfers
on them, and recovers from the errors the controller reports. Hubs, class
drivers and request queueing policy belong to a USB core on top: with feature
`usb`, module `hcd` (`XhciHost`) implements [`pure-usb`](../../../subsys/usb)'s
`HostController` over this crate (moved here from `pure-usb` in cohesion
pass 4: a driver may depend on a subsystem, not the reverse).

## Scope

| Area | Implemented |
|------|-------------|
| Registers | Capability (CAPLENGTH/HCIVERSION as one dword, HCSPARAMS1-3, HCCPARAMS1/2, DBOFF, RTSOFF), operational (USBCMD, USBSTS, PAGESIZE, DNCTRL, CRCR, DCBAAP, CONFIG), port register sets (PORTSC with RO/RWS/RW1S/RW1C discipline via `Portsc::neutral`, PORTPMSC, PORTLI, PORTHLPMC), runtime (MFINDEX, interrupter sets), doorbells, extended capability walk (Supported Protocol with PSI speed decode, USB Legacy Support). |
| Wire | Every TRB type (transfer, command, event) with completion codes; Slot, Endpoint, Input Control contexts at 32 and 64 bytes; Stream Contexts and the `xhci_alloc_streams` sizing rule (`stream_sizing`); ERST entries; TD Size per spec 4.11.2.4 (1.0+, 0.96, MediaTek rules); 64 KiB chunking; USB chapter 9 descriptors and standard requests. |
| Rings | Segmented command/transfer rings with Link TRBs, Toggle Cycle, chain-across-link, first-TRB cycle handoff; event ring consumer with ERDP/EHB. |
| Control path | BIOS handoff (`USBLEGSUP`, SMI disable), chipset configuration-space work after every reset (`Controller::init_pci`: Intel EHCI→xHCI port routing, ASMedia ASM1042A flow control), halt, reset (HCRST, CNR), register programming in Linux's order, run/stop, command ring with every command (Enable/Disable Slot, Address Device with BSR, Configure Endpoint, Evaluate Context, Reset/Stop Endpoint, Set TR Dequeue Pointer, Reset Device, No Op), command timeout with CRCR.CA abort and restart, ports (reset, warm reset, power, link state, change bits, speed decode), control transfers. |
| Data path | Bulk/interrupt TDs across TRB/segment/link boundaries with the TD-fragment alignment rule, Event Data TRBs, isochronous TDs (`queue_isoch`: Isoch TRB with TBC/TLBPC per `xhci_get_burst_count`/`xhci_get_last_burst_packet_count`, SIA or Frame ID; errors never halt an isoch ring; a TD skipped by a Missed Service is reported as `Completion::Skipped`; late events ignored), control TDs (Setup/Data/Status with TRT and direction rules), Transfer Event classification (short packet, stall, babble, transaction error with soft retry, stopped variants, spurious success), cancellation after Stop Endpoint, interrupter service loop. |
| Quirks | Linux `xhci_pci_quirks()` as a `const` table of rows (`PCI_QUIRKS`, one row per `if` of Linux, read by `quirks_for(PciKey, hci)`; a proptest checks it against the old if-chain transcription) (bit-compatible with `xhci->quirks`), with the flags that change register/TRB behaviour implemented: `LINK_TRB_QUIRK`, `NEC_HOST`, `SPURIOUS_SUCCESS`, `INTEL_HOST`, `MTK_HOST`, `NO_64BIT_SUPPORT`, `BROKEN_PORT_PED`, `LIMIT_ENDPOINT_INTERVAL_7/9`, `ZERO_64B_REGS`, `WRITE_64_HI_LO`, `ETRON_HOST`, `NO_SOFT_RETRY`, `RESET_TO_DEFAULT`, `ZHAOXIN_HOST`, `TRB_OVERFETCH` (advisory), `EP_LIMIT_QUIRK` (advisory). `ASMEDIA_MODIFY_FLOWCONTROL` (in `init_pci`). The rest are kept and documented as not applicable here. |
| Interrupts | `Controller::irq_handle(bar, msi) -> IrqHandle` (Clone, plain data), `IrqHandle::take_irq() -> Irq` (USBSTS classify, EINT and IMAN.IP acknowledged, no hal, no log), `XhciHost::on_irq(hal, irq)`; `irq_status()` is the non-acknowledging peek. |
| HCD (`hcd.rs`, feature `usb`) | `XhciHost<M, D, SLOTS, EPS, Q = 64>`: `xhci_get_port_status`/`xhci_hub_control` for the root hub; `xhci_alloc_dev`, `xhci_setup_device` (BSR and real address), `xhci_check_ep0_maxpacket`, `xhci_check_bandwidth`, `xhci_update_hub_device`, `xhci_discover_or_reset_device`, `xhci_free_dev`, `xhci_endpoint_reset`; streams (`xhci_alloc_streams`/`xhci_free_streams` over the slot's spare rings, per-stream routing and Set TR Dequeue); isochronous TDs; per-transfer cancel (`xhci_urb_dequeue` for one TD); `URB_ZERO_PACKET` as a zero-length second TD; a `Q`-entry completion queue and 8-entry command mailbox that never drop (a full one leaves events on the event ring: `Polled::Backpressure`); `into_parts` returns every slot's memory. |

Linux files covered: `drivers/usb/host/xhci.c`, `xhci.h`, `xhci-caps.h`,
`xhci-port.h`, `xhci-ext-caps.h`, `xhci-ring.c`, `xhci-mem.c`,
`xhci-hub.c`, `xhci-pci.c`, `pci-quirks.c` (xHCI handoff, `usb_enable_intel_xhci_ports()`, `usb_asmedia_modifyflowcontrol()`),
`include/uapi/linux/usb/ch9.h`. Every nontrivial decision cites the Linux
function or the xHCI 1.2 section it came from.

## Layout and ownership

```
src/lib.rs      crate docs: layers, ownership, the concurrency contract, kernel wiring
src/regs.rs     register map, capabilities, port protocol map
src/wire/       trb.rs context.rs erst.rs td.rs usb.rs  (pure codec)
src/ring.rs     RingIndex (pure), TrbRing, EventRing
src/mem.rs      Dcbaa, Scratchpad, DeviceContext, InputContext
src/ctrl.rs     Controller, Config, Timeouts, CommandRing, CommandContext, Port (async)
src/xfer.rs     TransferRing, Interrupter, Events, Doorbells (sync, #[inline])
src/quirks.rs   Quirks (hw::flags!), the PCI_QUIRKS table, quirks_for(PciKey, hci) under Config::for_pci, dma_mask_bits()
src/hcd.rs      XhciHost, SlotMemory, HostParts (feature "usb")
src/error.rs    hw::errors! vocabulary (Wait, Invalid, Fault)
src/proofs.rs   Kani harnesses (cfg(kani))
tests/          scenario tests against pure-xhci-model through pure-sim
benches/        criterion data-path benchmark against hw::NopHal + ArrayMmio
```

Values the caller owns separately, each `&mut self` on mutation:

* `Controller<M>`: registers + parsed capabilities + port map + quirks.
  Immutable after `Controller::new`; `&self` everywhere; share freely. No
  cached lifecycle state: USBSTS is read when it matters.
* `CommandRing<D>`: owned by the control task. Commands are `async fn`s
  taking a `CommandContext { hal, ring, events }`, where `events` is the
  mailbox of Command Completion Events the interrupt handler forwards.
* `Interrupter<M, D>`: one per vector, owned by its handler.
  `intr.events(hal)` iterates the decoded `Event`s of one service pass and
  publishes the dequeue pointer when dropped; the handler routes them.
* `TransferRing<D>`: one per endpoint, owned by whoever submits.
  `queue_bulk`/`queue_control` write TRBs and hand the TD to the controller
  (fenced); the caller rings `Doorbells::ring(hal, ..)` (fenced);
  `complete` consumes the endpoint's Transfer Events.
* `Dcbaa`, `Scratchpad`, `DeviceContext`, `InputContext`: controller-read
  memory, owned by the slot manager.

The interrupt handler never touches a ring it does not own: it forwards
events as `Copy` values. That is the whole concurrency story; the kernel
picks the mailbox. Fences are the driver's: the caller only implements
`Hal::fence`.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::trb`, `wire::context`, `wire::erst`, `wire::usb` | T0 T1 T3 | proptest round trips for every TRB/context/descriptor; Kani: `trb_bytes_roundtrip`, `code_and_type_roundtrip`, `setup_packet_roundtrip`, `endpoint_commands_roundtrip`, `slot_context_roundtrip`, `endpoint_context_roundtrip`, `dci_in_range`, `stream_context_roundtrip`, `stream_sizing_is_consistent`; proptest: Stream Context round trip, `stream_sizing` against the `xhci_alloc_streams` limits |
| `wire::td` (TD Size, 64 KiB chunking) | T0 T1 T3 | proptest against the spec formula; isoch TBC/TLBPC reassemble the packet count (proptest); Kani: `td_size_bounded_and_zero_on_last`, `td_size_matches_formula`, `len_to_boundary_hits_boundary`, `count_trbs_sound`, `chunks_cover_and_do_not_cross`, `isoch_burst_fields_describe_the_td`, `isoch_packets_cover_the_buffer` |
| `ring::RingIndex` | T0 T1 T3 | proptest vs. a walk model; Kani: `ring_index_push_invariants`, `ring_index_distance_matches_walk` |
| `ring::TrbRing`, `ring::EventRing` | T0 T1 T2 | unit tests over `HostDma`; every scenario test |
| `regs`, `quirks` | T0 T1 | unit tests; `hw::regs!` maps (`XHCI_CAP`, `XHCI_OP` with the port sets, `XHCI_RT` with the interrupter sets, `XHCI_DB`), whose offsets the model uses; quirk table spot-checked against `xhci-pci.c` and proptested against the if-chain it replaced |
| `hcd` (feature `usb`) | T0 T2 | 2 unit tests (PORTSC -> ch11, completion codes), 9 scenarios against `pure-xhci-model` through `pure-usb`: full/high/super enumeration and configuration, bulk loopback 0..70000 bytes, stall + CLEAR_HALT, NAK timeout + cancel, disconnect and slot reuse, streams, isochronous, `ZERO_PACKET`, a 2-entry completion queue under 4 completions (`Backpressure`, each exactly once, also through `IrqHandle` + `on_irq`), cancel one of three queued transfers; `Send` of the main futures (`tests/send.rs`) |
| `xfer::TransferRing` | T0 T1 T2 | unit tests for every completion class; isoch TD layout (Isoch + chained Normal, SIA vs Frame ID) and isoch completion rules (no halt, Missed Service skip, late events ignored); loopback across links/wraps, random sizes and offsets (proptest), stall/stop/disconnect/soft-retry scenarios |
| `xfer::Interrupter` | T0 T2 | every scenario; event ring full handling |
| `ctrl` (bring-up, commands, ports) | T0 T2 T4 | BIOS handoff (released / forced / absent), `init_pci` against the model's configuration space (`xhci_model::pci::XhciPciConfig`; `tests/pci.rs`: Intel routing applied within the masks, skipped without a companion, on the Sony VAIO and on other vendors; the ASMedia two-transfer sequence, a stuck write bit ignored with an `Ignored` event, all ones `Gone` at once, a removal sweep over every configuration access), halt/reset/init/run; `init_register_order_matches_linux` asserts the register write sequence of `xhci_gen_setup` -> `xhci_init` -> `xhci_run`; command timeout + abort + restart, abort without stop event, stuck ring; HCE; 32- and 64-byte contexts; every device speed; fault injection through `XhciModel::inject` (stuck ring, dropped events, forced codes, HCE) and `vanish` (every wait reports `Gone` at once, `take_irq` says `Gone`) |
| `mem` | T0 T1 T2 | unit tests at both context sizes; scenarios |
| Fences, syncs, surprise removal (cohesion pass 4, P4-e) | T2 | `tests/audit.rs`: `probe::audit::{fences, sync}` over the whole BAR (the four `regs!` maps placed at CAPLENGTH, RTSOFF, DBOFF, arrays sized to the controller) for bring-up, enumeration and bulk loopback at three ring geometries (one 256-TRB segment; 4-TRB segments wrapping across links; chained links), and a command abort and restart; `tests/hcd.rs` and `tests/recovery.rs` assert the same after every USB-core scenario (streams, isochronous, stall, cancel, disconnect, zero-length packet, backpressure) and recovery scenario. `tests/gone.rs` (feature `usb`): the BAR in `probe::Faulty` with `GoneAfter { accesses: k }` for every `k` of a clean probe path (attach, handoff, halt, reset, program, run, root hub, enumeration, configuration, a bulk loopback; high and SuperSpeed): every run ends `Gone`, none panics or hangs (bounded in virtual time); removal after the last doorbell may finish `Ok` with the data checked |

T0 holds for the crate: `#![forbid(unsafe_code)]`, clippy pedantic clean
(`cargo clippy --workspace --all-targets`), builds for
`wasm32-unknown-unknown`, `x86_64-unknown-none`, `aarch64-unknown-none`.
The driver + model + simulator also build for `wasm32-wasip1` and run under
wasmtime (`drivers/usb/xhci/model/examples/xhci_wasm_demo.rs`).

Kani (`scripts/kani.sh -p pure-xhci`): 19 harnesses (unchanged by pass 4) in `src/proofs.rs`, all
verified (the longest, `endpoint_commands_roundtrip`, takes 17 s):
`td_size_bounded_and_zero_on_last`, `td_size_matches_formula`,
`len_to_boundary_hits_boundary`, `count_trbs_sound`,
`chunks_cover_and_do_not_cross`, `trb_bytes_roundtrip`,
`code_and_type_roundtrip`, `setup_packet_roundtrip`,
`endpoint_commands_roundtrip`, `slot_context_roundtrip`,
`endpoint_context_roundtrip`, `dci_in_range`,
`ring_index_push_invariants_two_per_segment`,
`ring_index_push_invariants_four_per_segment`,
`ring_index_distance_matches_walk`, `isoch_burst_fields_describe_the_td`,
`isoch_packets_cover_the_buffer`, `stream_sizing_is_consistent`,
`stream_context_roundtrip` (the four added with streams and isochronous
support each verify in under a second).

Streams and isochronous TDs are also exercised end to end through
`hcd::XhciHost` against `pure-xhci-model` (which models primary
Stream Context Arrays, stream doorbells and Set TR Dequeue per stream, and
an isochronous loopback pair on its device) and against QEMU.

Miri: `PROPTEST_CASES=8 MIRIFLAGS=-Zmiri-disable-isolation miri test -p
pure-xhci --lib` is clean (isolation off because proptest calls `getcwd`
for its regression files; not a property of this crate).

The whole gate (`scripts/check.sh`) covers this crate like the other three:
tests, clippy, fmt, the wasm32 and bare-metal builds, Kani; the
`xhci_wasm_demo` example builds for `wasm32-wasip1` and enumerates and
loops back 3000 bytes under wasmtime.

The model (`pure-xhci-model`) takes its register offsets from this
crate's `regs!` maps and writes every bit field, TRB and context encoding
from the specification itself, not through this crate's `wire` module, so
the two are independent descriptions of the same layout. It follows the
model conventions: `ModelConfig` + `config()`, `inject(Fault)`, `vanish()`
(through `sim::Presence`).

Counts: 117 tests without features (112 before Phase 4 of cohesion pass
4: 4 audit tests and 1 recovery test added), 131 with `usb` (124 before:
plus the 2 removal sweeps); all pass under `cargo nextest run -p pure-xhci
--features usb`.

### Cohesion pass 4, Phase 4: audit and surprise-removal findings

Each was found by the tests above and is pinned by them.

* **Zeroed memory never cleaned to the device.** `Dcbaa::new`,
  `Scratchpad::new`, `DeviceContext::new`/`clear`, `InputContext::new`/
  `clear_endpoints`, `TrbRing::new`/`reset`, `EventRing::new`/`reset` and
  `Interrupter::new` (the ERST) wrote controller-read memory with no
  `sync_for_device`, nor did `Dcbaa::set`/`clear`/`set_scratchpad` and
  `Scratchpad::set`. On a non-coherent machine the controller could read
  stale cycle bits and pointers, and a dirty line written back later
  could overwrite what the controller wrote into a device context or the
  event ring. Linux gets zeroed coherent memory from
  `dma_alloc_coherent`; each now syncs what it wrote.
* **Pointers published before what they point at.** `Controller::program`
  (CONFIG, CRCR, DCBAAP) and `Interrupter::program` (ERSTSZ, ERSTBA, ERDP)
  wrote the registers with no `Fence::DmaWrite` after the DCBAA,
  scratchpad array, command ring and ERST were filled: the controller
  could fetch them before the writes landed. Linux's `writel()` carries
  the barrier. Both now take `hal: &impl Barrier` and fence first (an API
  change: `ctrl.program(hal, &dcbaa, &cmd_ring)`,
  `intr.program(hal, write_hi_lo)`). `bios_handoff` and `halt` fence
  before their first register write too (`writel()` again), so rings a
  caller prepares before bring-up can never be overtaken.
* **Controller-owned memory read without `sync_for_cpu`.**
  `TrbRing::read_trb` (completion matching, the link-TRB rewrite,
  `to_noop`), `InputContext::{control, slot, endpoint}` and `Dcbaa::get`
  read memory handed to the controller with no `sync_for_cpu`; each now
  syncs (a no-op on coherent machines).
* `ERDP` is `unordered` in `XHCI_RT`: it hands event-ring space back to
  the controller and publishes no CPU write.
* **A vanished controller looked halted.** `Controller::command` checked
  `USBSTS.HCH` first, and an all-ones `USBSTS` has it set, so a command
  to a removed controller returned `Invalid(Halted)`; through `XhciHost`
  the USB core saw a host error (`Host(0)`) and enumeration failed with
  `NoConfigurations` or a transfer error instead of `Gone`. Linux's
  `xhci_handshake` returns `-ENODEV` for all ones and the host is marked
  dying (`-ESHUTDOWN` from then on). An all-ones `USBSTS` is now `Gone`
  (`tests/recovery.rs` `command_on_a_vanished_controller_is_gone`). With
  `pure-usb`'s `transfer_msg` fix, a bulk transfer to a removed
  controller reports `ControllerGone` instead of `Timeout`.

Future sizes (debug build, `tests/send.rs`, over `NopHal`, `HostDma` and
`Sync` registers): `Controller::reset` 512 bytes, `bios_handoff` 480,
`init_pci` 544, `command` 664; `XhciHost::control` 1120, `configure_endpoints` 1008,
`cancel_transfer` 944. All are `Send` when the caller's types are.

Real hardware: the `boot-qemu` crate in this workspace runs this driver on
bare-metal aarch64 against QEMU's `qemu-xhci` through enumeration (not
maintained here).

## Performance

`cargo bench -p pure-xhci --bench datapath`, release profile (LTO fat,
codegen-units 1), x86_64, against `hw::NopHal` with `ArrayMmio` (a
`Cell<u32>` array) and `HostDma` (a `Vec<u8>`).
Measured before cohesion pass 4 and not re-run since:

| Benchmark | ns/op | What it covers |
|-----------|------:|----------------|
| `bulk_queue_doorbell` | 28 | `TransferRing::queue_bulk` (one TRB: plan, encode, write 16 bytes, fence, hand over the cycle bit, FIFO push), `Doorbells::ring` (fence, doorbell store) |
| `event_poll_complete` | 30 | `Interrupter::poll` (cycle-bit load, fence, 16-byte read, decode) + `TransferRing::complete` (TD match, length arithmetic, retire) |
| `bulk_round_trip` | 59 | both of the above plus the benchmark writing the event as the controller would |
| `trb_encode` | 2.7 | `Normal::encode` |
| `trb_decode` | 7.2 | `Event::decode` of a Transfer Event |

The doorbell write, from `cargo rustc --bench datapath --release -- --emit asm`
(`doorbell_probe`, slot 1, DCI 3; the fence is the bench `Hal`'s no-op and the
const-size array's index check folds away):

```asm
movl    $3, 8196(%rdi)       ; the doorbell: one 32-bit store
retq
```

The driver contributes exactly the store; `hal-baremetal`'s probes show the
same single instruction over a raw pointer (`scripts/asm-check.sh`).

## Integrating

See the crate docs (`cargo doc -p pure-xhci --open`, module `xhci`)
for the wiring sketch. The short version:

1. `Controller::new(bar, Config::for_pci(PciKey::read_from(&pci_config), hciversion)?)`
   (`quirks_for` is the table underneath). `ctrl.quirks()` is the
   configured set plus what attach detected (`ctrl.detected()`: the
   version-derived `SPURIOUS_SUCCESS`); use it for every ring. Shorten
   `cfg.timeouts` (`Timeouts::LINUX`) only in tests.
2. `ctrl.bios_handoff(hal, force).await`, `ctrl.halt(hal).await`,
   `ctrl.reset(hal).await`, `ctrl.init_pci(hal, &pci_config).await` (after
   every reset; set `cfg.intel_ehci_companion` when the scan found an Intel
   EHCI controller).
3. Allocate `Dcbaa`, `Scratchpad` + `page_size()` pages, `CommandRing`,
   `EventRing` + ERST, wrap the interrupter register window:
   `Interrupter::new(ctrl.interrupter_window(bar, 0), ring, erst, quirks)`.
4. `ctrl.program(hal, &dcbaa, &cmd_ring)`, `intr.program(hal, write_hi_lo)` (each fences first),
   `ctrl.run(hal, &intr, 40_000).await`.
5. Interrupt handler: `irq = handle.take_irq()` (`handle =
   ctrl.irq_handle(bar, msi)`, made once), then on the owner
   `for ev in intr.events(hal) { route(ev) }` (or `intr.drain_while(hal,
   take)` to stop at an event there is no room for; with `XhciHost`,
   `host.on_irq(hal, irq)`).
6. Per device: `port.reset(hal).await`, `enable_slot`, `Dcbaa::set`,
   `InputContext::prepare_address`, `address_device(.., bsr = true)`,
   GET_DESCRIPTOR(8) via `control_transfer`,
   `InputContext::prepare_address_update(ep0.dequeue_pointer())`,
   `address_device(.., bsr = false)`, `prepare_ep0_max_packet` +
   `evaluate_context` if the descriptor disagrees, descriptors,
   `EndpointContext::from_descriptor` per endpoint, `prepare_configure`,
   `configure_endpoint`, SET_CONFIGURATION.
7. Data: `ring.queue_bulk(hal, &req)`, `doorbells.ring(hal, slot, dci, 0)`
   (both fence; the caller never does); on each forwarded `TransferEvent`,
   `ring.complete(&ev)` and act on `Completion`/`Recovery`.

Memory rules the caller must respect: rings, contexts, DCBAA and ERST are
64-byte aligned (`TrbRing`/`EventRing`/context constructors check);
segment buffers do not cross 64 KiB boundaries (a page-aligned page is
fine); scratchpad pages are page-aligned, page-sized and zeroed; with
`Quirks::TRB_OVERFETCH` leave a segment of slack after each ring; with
`Quirks::NO_64BIT_SUPPORT` (or `!ctrl.ac64()`) keep every bus address
below 4 GiB; `dma_mask_bits` gives Linux's answer.

## Known gaps

* Streams: the pieces are here (`StreamContext`, `stream_sizing`, Set TR
  Dequeue with a stream ID, doorbells with one); the stream endpoint state
  machine (arrays, per-stream rings, routing) lives in `hcd::XhciHost`. Secondary stream arrays are not supported.
* Isochronous: `queue_isoch` queues one TD per call (no multi-frame URBs,
  no Block Event Interrupt batching, no `XHCI_AVOID_BEI`); an error in the
  middle of a multi-TRB isoch TD retires it at once (Linux waits for the
  final event); no isoch bandwidth or IST-based scheduling-threshold logic.
* Secondary interrupters: their registers can be programmed through
  `Interrupter`, but only interrupter 0 is exercised.
* The Debug Capability (`xhci-dbgcap.c`), USB 2/3 link power management,
  suspend/resume (`xhci_suspend`/`xhci_resume`), bandwidth accounting
  (`XHCI_SW_BW_CHECKING`), hub TT (split transaction) handling beyond the
  slot context fields, the Get Port Bandwidth result decode.
* Immediate Data (IDT) payloads: payload never passes through the driver,
  only bus addresses, so small OUT transfers are not inlined into TRBs as
  Linux does.
* The 64-byte-boundary bounce buffer Linux uses when a TD fragment cannot
  be aligned by shortening a TRB: this crate pads with a No Op instead;
  the one case where that cannot work (a short first TRB before a link on
  segments of fewer than three payload TRBs) is excluded by requiring
  segments of at least four TRBs.
* `XhciHost`: one interrupter; no soft retry of transaction errors (Linux
  issues the soft Reset Endpoint from its event handler; here a
  transaction error halts and is reported, the `HostController` halt
  rule); `reset_endpoint` on an endpoint that is not halted does not
  reset the data toggle; command waits use this crate's `Timeouts::command`
  rather than the core's bound; a waiter on one endpoint cannot progress
  while other endpoints' completions fill the queue (drain them); no
  external hub has been run over xHCI (only over the usb model); streams
  need contiguous spare `SlotMemory` rings.
* `Unsupported`: the old payload-less variant was never constructed, so
  the vocabulary has no `Unsupported` block (`hw::error::Never`).
  `Controller` has no cached lifecycle state (USBSTS is authoritative), so
  there is no `State`/`staged!`.
* FS isochronous `Interval` above 15 is clamped (Linux writes 16..18 into
  an 8-bit field whose valid range is 0..15).


## Chipset quirks (`pci-quirks.c`)

What `drivers/usb/host/pci-quirks.c` does for an xHC, and where it is here:

| Linux | Here |
|-------|------|
| `quirk_usb_handoff_xhci()`: USBLEGSUP handoff (1 s, forced on timeout), SMI disable, TI TUSB73x0 / Renesas forced handoff, CNR wait, halt | `Controller::bios_handoff(hal, force)` |
| `usb_enable_intel_xhci_ports()` (from the handoff and `xhci_pci_resume()`) | `Controller::init_pci` → `switch_intel_ports`, with `Config::intel_ehci_companion` standing for Linux's `for_each_pci_dev()` search; the Sony VAIO `104d:90a8` exception kept |
| `usb_disable_xhci_ports()` (only when Linux is built without xHCI) | not applicable: this driver is the xHCI driver |
| `usb_asmedia_modifyflowcontrol()` (from `xhci_reset()`/`xhci_resume()` under `XHCI_ASMEDIA_MODIFY_FLOWCONTROL`) | `Controller::init_pci`, the 1000 × 50 µs poll as `Timeouts::asmedia_write` |
| AMD PLL (`usb_amd_quirk_pll*`, `XHCI_AMD_PLL_FIX`) | not implemented: isochronous-only, and needs the chipset SMBus/PM registers of another function (`usb_amd_find_chipset_info()`); the flag stays advisory |
| AMD prefetch (`sb800_prefetch()`, `usb_amd_prefetch_quirk()`) | not applicable: EHCI/OHCI only |
| `usb_amd_hang_symptom_quirk()`, `usb_hcd_amd_remote_wakeup_quirk()` | not applicable: OHCI/EHCI |
| `usb_amd_pt_check_port()` (`XHCI_U2_DISABLE_WAKE`) | not implemented: remote wake on suspend is not implemented here |
| SSIC port unused (`xhci_ssic_port_unused_quirk()`, xhci-pci.c) | not implemented: suspend only |
| `quirk_usb_early_handoff()` skips (Netlogic `0x184e`, Raspberry Pi 4 VL805 under `brcm,bcm2711-pcie`) | the caller's: it decides whether to call `bios_handoff` (the RPi skip needs the device tree) |
| UHCI/OHCI/EHCI handoffs | not applicable: no such driver in this workspace |
