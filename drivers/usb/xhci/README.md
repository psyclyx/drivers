# halos-xhci

A pure, verified, `no_std` reimplementation of the Linux xHCI (USB 3 host
controller) driver over [`halos-hw`](../../../base/hw). No allocation, no
`unsafe`, no locks, no atomics; every register, every byte of shared
memory and every wait goes through a trait the caller implements.

It is the hardware half of a USB stack: it brings a controller up,
enumerates devices far enough to run control and bulk/interrupt transfers
on them, and recovers from the errors the controller reports. Hubs, class
drivers and request queueing policy belong to a USB core on top: with feature
`usb`, module `hcd` (`XhciHost`) implements [`halos-usb`](../../../subsys/usb)'s
`HostController` over this crate (moved here from `halos-usb` in cohesion
pass 4: a driver may depend on a subsystem, not the reverse).

## Scope

| Area | Implemented |
|------|-------------|
| Registers | Capability (CAPLENGTH/HCIVERSION as one dword, HCSPARAMS1-3, HCCPARAMS1/2, DBOFF, RTSOFF), operational (USBCMD, USBSTS, PAGESIZE, DNCTRL, CRCR, DCBAAP, CONFIG), port register sets (PORTSC with RO/RWS/RW1S/RW1C discipline via `Portsc::neutral`, PORTPMSC, PORTLI, PORTHLPMC), runtime (MFINDEX, interrupter sets), doorbells, extended capability walk (Supported Protocol with PSI speed decode, USB Legacy Support). |
| Wire | Every TRB type (transfer, command, event) with completion codes; Slot, Endpoint, Input Control contexts at 32 and 64 bytes; Stream Contexts and the `xhci_alloc_streams` sizing rule (`stream_sizing`); ERST entries; TD Size per spec 4.11.2.4 (1.0+, 0.96, MediaTek rules); 64 KiB chunking; USB chapter 9 descriptors and standard requests. |
| Rings | Segmented command/transfer rings with Link TRBs, Toggle Cycle, chain-across-link, first-TRB cycle handoff; event ring consumer with ERDP/EHB. |
| Control path | BIOS handoff (`USBLEGSUP`, SMI disable), chipset configuration-space work after every reset (`Controller::init_pci`: Intel EHCI→xHCI port routing, ASMedia ASM1042A flow control), halt, reset (HCRST, CNR), register programming in Linux's order, run/stop, command ring with every command (Enable/Disable Slot, Address Device with BSR, Configure Endpoint, Evaluate Context, Reset/Stop Endpoint, Set TR Dequeue Pointer, Reset Device, No Op), command timeout with CRCR.CA abort and restart, ports (reset, warm reset, power, link state, change bits, speed decode), control transfers. |
| Data path | Bulk/interrupt TDs across TRB/segment/link boundaries with the TD-fragment alignment rule, Event Data TRBs, isochronous TDs (`queue_isoch`: Isoch TRB with TBC/TLBPC per `xhci_get_burst_count`/`xhci_get_last_burst_packet_count`, SIA or Frame ID; errors never halt an isoch ring; a TD skipped by a Missed Service is reported as `Completion::Skipped`; late events ignored), control TDs (Setup/Data/Status with TRT and direction rules), Transfer Event classification (short packet, stall, babble, transaction error with soft retry, stopped variants, spurious success), cancellation after Stop Endpoint, interrupter service loop. |
| Quirks | Linux `xhci_pci_quirks()` as a `const` table of rows (`PCI_QUIRKS`, one row per `if` of Linux, read by `quirks_for(PciKey, hci)`; a proptest checks it against the old if-chain transcription) (bit-compatible with `xhci->quirks`), with the flags that change register/TRB behaviour implemented: `LINK_TRB_QUIRK`, `NEC_HOST`, `SPURIOUS_SUCCESS`, `INTEL_HOST`, `MTK_HOST`, `NO_64BIT_SUPPORT`, `BROKEN_PORT_PED`, `LIMIT_ENDPOINT_INTERVAL_7/9`, `ZERO_64B_REGS`, `WRITE_64_HI_LO`, `ETRON_HOST`, `NO_SOFT_RETRY`, `RESET_TO_DEFAULT`, `ZHAOXIN_HOST`, `TRB_OVERFETCH` (advisory), `EP_LIMIT_QUIRK` (advisory). `ASMEDIA_MODIFY_FLOWCONTROL` (in `init_pci`). Power management uses `SLOW_SUSPEND`, `SUSPEND_DELAY`, `SNPS_BROKEN_SUSPEND`, `RESET_ON_RESUME`, `MISSING_CAS`, `LPM_SUPPORT` and `HW_LPM_DISABLE`. |
| Power | Controller Save State and Restore State, context loss and reset, USB 2/3 wake polarity, suspended root hubs, USB 2 Resume signalling, BESL/HIRD, USB 3 U1/U2 timeouts and maximum exit latency via Evaluate Context. |
| External transfer producer | Fresh isochronous ring handoff, secondary interrupter setup, bounded cleanup and endpoint reclaim. |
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
src/power.rs    SavedState, SuspendedPorts, PortSet, Resume
src/lpm.rs      USB 2 and USB 3 root link policy and register programming
src/xfer/       Secondary external event ring
src/hcd/        offload, power, topology and endpoint toggle handling
src/quirks.rs   Quirks (hw::flags!), the PCI_QUIRKS table, quirks_for(PciKey, hci) under Config::for_pci, dma_mask_bits()
src/hcd.rs      XhciHost, SlotMemory, HostParts (feature "usb")
src/error.rs    hw::errors! vocabulary (Wait, Invalid, Fault)
src/proofs.rs   Kani harnesses (cfg(kani))
tests/          scenario tests against halos-xhci-model through halos-sim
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

## Interrupt delivery and isochronous scheduling

`Interrupter::set_enabled` verifies IMAN.IE while preserving a pending
event. The host and delegated interrupt paths use this checked operation.
`enable` and `disable` remain available for low-level callers. A primary
IRQ acknowledgement flushes the EINT write or the IMAN.IP W1C and
reports `Irq::Gone` on all ones. Pass fatal or removed IRQs to `on_irq`
to block new submissions. A failed IMAN or final ERDP readback during
polling also freezes the host. Inspect `requires_reset` before reusing
buffers. Quiesce the IRQ owner before controller reset or BAR handoff.

An isochronous transfer describes one service interval. Query
`XhciHost::isoch_timing` for its negotiated byte limit, interval
exponent, contiguous frame capability and the controller's latest
MFINDEX sample. `IsochWindow::recommended` aligns the earliest request
to an interval boundary with ten extra microframes of lead time.
`submit_isoch_batch` validates the payloads, ring space and every
requested Frame ID before publishing anything. Frame IDs wrap every
2048 ms. The first legal frame follows the rounded-up IST. The last
legal frame is 895 frames ahead. Without CFC only the first idle TD
can carry an explicit frame. Continue an outstanding stream with
`IsochStart::Asap`.

Each TD produces a completion. The producer withholds the first cycle
bit until every TD has been written, then rings the doorbell once.
On xHCI 1.0 and later the HCD uses Block Event Interrupt on intermediate
TDs, capped at half the primary event ring and at eight TDs for
`AVOID_BEI`. A low-level `TransferRing::queue_isoch_batch` caller
assigns Frame IDs and rings the doorbell. Keep DMA mapped through
`Completion::Partial`. A nonterminal isochronous error preserves the
first faulty fragment's status and progress until a final event, an
event for a later TD or explicit cancellation establishes ownership.

## Hub children and command recovery

Register the hub with `Hub::configure` before enabling its children.
The HCD checks the live parent, downstream speed, port count, route,
and single or multi-TT identity before allocating each slot. Tear down
children before resetting or disabling a hub. Hub-only Configure
Endpoint commands retain the highest active DCI, including the status
interrupt endpoint. For an idle bulk or interrupt endpoint,
`enumerate::clear_halt` stops it and drops and re-adds its context to
reset the data toggle or sequence. A hardware stall uses Reset Endpoint
and Set TR Dequeue Pointer.

Finish or cancel active TDs, drain completions and free streams before
changing endpoint configurations. A rejected command leaves the
previous configuration, stream arrays and DCBAA entry intact. A
failed Set TR Dequeue during cancellation retains the TD for retry.
`XhciHost::requires_reset` covers controller errors, removal, cancelled
command waits after publication and lost command completions. Keep the DMA buffers mapped, stop external
producers and halt and reset the controller before rebuilding the host.
The lower-level `Controller::command` reports command-ring recovery
separately from slot ownership. A recovered command ring alone cannot
prove that a timed-out device command had no effect.

## Suspend and delegated transfers

* Serialize power management with all ring owners, mask the external IRQ
  source and stop polling the hubs. Keep every buffer mapped including the
  scratchpad array and pages. The host's controller registers remain
  accessible through the final CSS handshake and must be accessible again
  before resume.
* With `usb` enabled, `XhciHost::suspend` rejects outstanding data and
  delegated transfer rings, stops running endpoints with EP0 last, arms
  per-port wake and enters controller suspend. Finish `resume` before
  serving IRQs. On retained resume the host reads each occupied physical
  root before restarting endpoints. A disconnected, reset or replaced
  device and its descendants return `TransferError::Disconnected`.
  Preserve connect and reset changes until this check. Retire affected
  slots from the leaves up with `disable_device` before sleeping again
  or re-enumerating. Poll downstream hub changes separately.
  `Resume::Reset` leaves a halted host. Recover the buffers
  through `into_parts`, rebuild its state and re-enumerate lost devices.
  Reset and rebuild after an interrupted transition with `suspended()` set.
* With separately owned rings, stop active endpoints, call `suspend_ports`
  and then `suspend`. Supply a fresh `SavedState<N>` covering all used
  interrupters from zero through `N - 1`. A successful retained `resume`
  needs `resume_ports` and fresh endpoint doorbells on surviving links.
  Check `Portsc::retains_slot` on each occupied root before ringing it.
  Even an enabled U0 link can have reconnected while the host slept.
  Keep the caller-owned `SuspendedPorts` across attempts to unwind partial
  port changes. Wake policy includes any platform port exclusions.
* The USB core supplies BOS capabilities and determines eligibility.
  `Usb2Lpm::plan` encodes HIRD and BESL. `Usb3Lpm::plan` checks periodic
  service intervals, topology and SEL/PEL limits, then derives hub
  timeouts and MEL for the enabled states. The HCD extensions disable
  the timeouts before changing the slot MEL and applying a new plan.
* For an external producer call `lend_isoch` on a fresh, idle endpoint.
  `XhciHost` implements `usb::host::IsochOffload`. Its `SharedRing`
  is the shared `IsochRing` with xHCI speed codes and bus addresses.
  Keep the remote DMA mappings
  and transfer ring pinned, with events routed to its own interrupter.
  `Controller::secondary` prepares the event ring and ERST. `start`
  publishes them and optionally enables interrupt delivery. After the
  remote stops, `reclaim_isoch` resets the host dequeue pointer, and
  `Secondary::stop` acknowledges and detaches the event ring. Cleanup
  checks ERDP against the owned buffer and scans at most one revolution.
  Reclaim all secondary rings before suspending the HCD.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::trb`, `wire::context`, `wire::erst`, `wire::usb` | T0 T1 T3 | proptest round trips for every TRB/context/descriptor; Kani: `trb_bytes_roundtrip`, `code_and_type_roundtrip`, `setup_packet_roundtrip`, `endpoint_commands_roundtrip`, `slot_context_roundtrip`, `endpoint_context_roundtrip`, `dci_in_range`, `stream_context_roundtrip`, `stream_sizing_is_consistent`; proptest: Stream Context round trip, `stream_sizing` against the `xhci_alloc_streams` limits |
| `wire::td` (TD Size, 64 KiB chunking) | T0 T1 T3 | proptest against the spec formula; isoch TBC/TLBPC reassemble the packet count (proptest); Kani: `td_size_bounded_and_zero_on_last`, `td_size_matches_formula`,
`context_entries_include_retained_endpoints`, `data_stage_fits_controller`, `len_to_boundary_hits_boundary`, `count_trbs_sound`, `chunks_cover_and_do_not_cross`, `isoch_burst_fields_describe_the_td`, `isoch_packets_cover_the_buffer` |
| `ring::RingIndex` | T0 T1 T3 | proptest vs. a walk model; Kani: `ring_index_push_invariants`, `ring_index_distance_matches_walk` |
| `ring::TrbRing`, `ring::EventRing` | T0 T1 T2 | unit tests over `HostDma`; every scenario test |
| `regs`, `quirks` | T0 T1 | unit tests; `hw::regs!` maps (`XHCI_CAP`, `XHCI_OP` with the port sets, `XHCI_RT` with the interrupter sets, `XHCI_DB`), whose offsets the model uses; quirk table spot-checked against `xhci-pci.c` and proptested against the if-chain it replaced |
| `hcd` (feature `usb`) | T0 T2 | 2 unit tests (PORTSC -> ch11, completion codes), 27 scenarios against `halos-xhci-model` through `halos-usb`: full/high/super enumeration and configuration, bulk loopback 0..70000 bytes, stall + CLEAR_HALT, NAK timeout + cancel, disconnect and slot reuse, streams, isochronous, `ZERO_PACKET`, a 2-entry completion queue under 4 completions (`Backpressure`, each exactly once, also through `IrqHandle` + `on_irq`), cancel one of three queued transfers, suspend and restart both links, replacement during sleep and failed suspend rollback, slot MEL updates and external isochronous traffic to a secondary event ring; `Send` of the main futures (`tests/send.rs`) |
| `power`, `lpm`, `xfer::Secondary` | T2 T3 | 13 tests including 4 property tests, retained and lost state, early wake, stuck handshakes, link timeouts, secondary ERDP bounds, DMA audits and removal at every register access. Four Kani proofs for slot retention, wake bits, HIRD and USB 3 timeouts. |
| `xfer::TransferRing` | T0 T1 T2 | unit tests for every completion class; isoch TD layout (Isoch + chained Normal, SIA vs Frame ID) and isoch completion rules (no halt, Missed Service skip, late events ignored); loopback across links/wraps, random sizes and offsets (proptest), stall/stop/disconnect/soft-retry scenarios |
| `xfer::Interrupter` | T0 T2 | every scenario; event ring full handling |
| `ctrl` (bring-up, commands, ports) | T0 T2 T4 | BIOS handoff (released / forced / absent), `init_pci` against the model's configuration space (`xhci_model::pci::XhciPciConfig`; `tests/pci.rs`: Intel routing applied within the masks, skipped without a companion, on the Sony VAIO and on other vendors; the ASMedia two-transfer sequence, a stuck write bit ignored with an `Ignored` event, all ones `Gone` at once, a removal sweep over every configuration access), halt/reset/init/run; `init_register_order_matches_linux` asserts the register write sequence of `xhci_gen_setup` -> `xhci_init` -> `xhci_run`; command timeout + abort + restart, abort without stop event, stuck ring; HCE; 32- and 64-byte contexts; every device speed; fault injection through `XhciModel::inject` (stuck ring, dropped events, forced codes, HCE) and `vanish` (every wait reports `Gone` at once, `take_irq` says `Gone`) |
| `mem` | T0 T1 T2 | unit tests at both context sizes; scenarios |
| Fences, syncs, surprise removal (cohesion pass 4, P4-e) | T2 | `tests/audit.rs`: `probe::audit::{fences, sync}` over the whole BAR (the four `regs!` maps placed at CAPLENGTH, RTSOFF, DBOFF, arrays sized to the controller) for bring-up, enumeration and bulk loopback at three ring geometries (one 256-TRB segment; 4-TRB segments wrapping across links; chained links), and a command abort and restart; `tests/hcd.rs` and `tests/recovery.rs` assert the same after every USB-core scenario (streams, isochronous, stall, cancel, disconnect, zero-length packet, backpressure) and recovery scenario. `tests/gone.rs` (feature `usb`): the BAR in `probe::Faulty` with `GoneAfter { accesses: k }` for every `k` of a clean probe path (attach, handoff, halt, reset, program, run, root hub, enumeration, configuration, suspend, resume, a bulk loopback at high speed and SuperSpeed): every run ends `Gone`, none panics or hangs (bounded in virtual time); removal after the last doorbell may finish `Ok` with the data checked |

T0 holds for the crate: `#![forbid(unsafe_code)]`, clippy pedantic clean
(`cargo clippy --workspace --all-targets`), builds for
`wasm32-unknown-unknown`, `x86_64-unknown-none`, `aarch64-unknown-none`.
The driver + model + simulator also build for `wasm32-wasip1` and run under
wasmtime (`drivers/usb/xhci/model/examples/xhci_wasm_demo.rs`).

`src/proofs.rs` contains 27 Kani harnesses. These cover
`isoch_service_bounds`, `context_entries_include_retained_endpoints`,
`data_stage_fits_controller`, `td_size_bounded_and_zero_on_last`, `td_size_matches_formula`,
`len_to_boundary_hits_boundary`, `count_trbs_sound`,
`chunks_cover_and_do_not_cross`, `trb_bytes_roundtrip`,
`code_and_type_roundtrip`, `setup_packet_roundtrip`,
`endpoint_commands_roundtrip`, `slot_context_roundtrip`,
`endpoint_context_roundtrip`, `dci_in_range`,
`ring_index_push_invariants_two_per_segment`,
`ring_index_push_invariants_four_per_segment`,
`ring_index_distance_matches_walk`, `isoch_burst_fields_describe_the_td`,
`isoch_packets_cover_the_buffer`, `stream_sizing_is_consistent`,
`stream_context_roundtrip`, `wake_controls_only`, `changed_port_never_retains_old_slot`,
`hird_threshold_and_saturation`, `link_timeout_and_maximum_exit` and
`port_reset_writes`.

The controller model schedules Frame IDs and SIA against virtual time
and treats chained fragments as one service interval. New HCD tests
cover frame wrap, IST and CFC, interrupt suppression, per-TD completions,
future-frame cancellation and a late terminal event after a transaction
error. The IRQ suite injects removal at five ordinary and three
auto-cleared acknowledgement accesses, checks rejected mask writes
and verifies that a failed readback stops further ring service.

The prior Miri run covered 90 tests in `--features usb --lib --test hcd --test power
--test send` with `PROPTEST_CASES=4` and `MIRIFLAGS=-Zmiri-disable-isolation`.
Proptest calls `getcwd` to locate its regression files. Later Miri
runs passed all 102 library, HCD and Send tests with every feature,
19 recovery tests, the seven class and hub scenarios and the focused
retention property. After adding the retained reset requests, Miri
passed all eight reset tests, ten initialization tests, eight quirk
tests, both Send tests, the HCD reset case, four controller recovery
cases and lost-power resume. Both class tests and all five hub tests
also passed under Miri with the corrected model clock.

The gate (`scripts/check.sh`) covers tests, clippy, fmt, wasm32 and
bare-metal builds and Kani. The `xhci_wasm_demo` example builds for `wasm32-wasip1` and enumerates and
loops back 3000 bytes, saves and restores state and resumes on USB wake under Wasmtime.

The model (`halos-xhci-model`) takes its register offsets from this
crate's `regs!` maps and writes every bit field, TRB and context encoding
from the specification itself, not through this crate's `wire` module, so
the two are independent descriptions of the same layout. It follows the
model conventions: `ModelConfig` + `config()`, `inject(Fault)`, `vanish()`
(through `sim::Presence`). Removal also deasserts pending interrupts
and prevents delayed port events from reaching the DMA ring.

The optional `classes` feature of `halos-xhci-model` accepts a
`usb_model::VirtualDevice` via `VirtualDevice::with_function`. Class
configuration and control requests use the same handlers as the USB
core's scenarios. Inspect state with `function_mut()` and `class_mut`.
The event, transfer, command rings and port registers remain in the
xHCI model. See the class scenarios in `model/tests/classes.rs`.
`xhci_model::fixture::enumerate` initializes a simulated HCD and
enumerates one device for class and offload tests. Both the AoC USB
and Qualcomm UAUDIO integrations use this route.

`fixture::enumerate_port` adds children on active external hubs.
`slot_function_mut` resolves their current USB functions. The controller
model checks configured hub slots and TT information at Address Device,
uses the current port enables and addresses at transfer time, and retries
an interrupt NAK after the programmed interval. `model/tests/hub.rs`
covers xHCI 0.95, 1.0 and 1.1, 32-byte and 64-byte contexts, USB 2
single and multi-TT hubs, a split transaction through port 17, nested
full-speed and SuperSpeed hubs, HID and SCSI data, child reset, removal,
replacement, disconnect during sleep and concurrent sibling traffic. The shared `audit` module
checks ordering and DMA cache maintenance. Its `BAR` constant supplies
the fixed model layout for larger maps such as the DWC3 aperture.
Use `audit::bar_map` to validate each controller's geometry.

The driver passes 162 tests without features, plus one model test.
With `usb` enabled the driver passes 194 tests, including enumeration
and removal sweeps at high speed and SuperSpeed (538 register
accesses each). The separate 78-access reset sweep includes checked
ring programming, a warm port reset and shutdown. The `classes` model
adds seven scenarios.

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
  `halos-usb`'s `transfer_msg` fix, a bulk transfer to a removed
  controller reports `ControllerGone` instead of `Timeout`.

Debug futures in `tests/send.rs` use `NopHal`, `HostDma` and `Sync`
registers. `Controller::reset` takes 544 bytes, `HostReset::finish`
504, `PortReset::finish` 248, `bios_handoff` 480, `init_pci` 544 and
`command` 704. `XhciHost::control` takes 1296, `configure_endpoints`
1096 and `cancel_transfer` 1072. Controller suspend and resume take
528 and 648 bytes, port suspend and resume 352 and 448, wake wait 224,
USB 2 L1 setup 256. HCD suspend and resume take 920 and 688 bytes,
USB 2 and 3 LPM setup 952 and 896, isochronous reclaim 952. All are
`Send` when the caller's types are.

The AArch64 `boot-qemu` harness checks register access, enumeration,
storage and keyboard traffic, UAS streams and USB audio playback
against QEMU's `qemu-xhci`. These are emulated controller tests.

## Performance

`cargo bench -p halos-xhci --bench datapath`, release profile (LTO fat,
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

See the crate docs (`cargo doc -p halos-xhci --open`, module `xhci`)
for the wiring sketch. The short version:

1. `Controller::new(bar, Config::for_pci(PciKey::read_from(&pci_config), hciversion)?)`
   (`quirks_for` is the table underneath). `ctrl.quirks()` is the
   configured set plus what attach detected (`ctrl.detected()`: the
   version-derived `SPURIOUS_SUCCESS`); use it for every ring. Shorten
   `cfg.timeouts` (`Timeouts::LINUX`) only in tests.
2. `ctrl.bios_handoff(hal, force).await`, `ctrl.halt(hal).await`,
   `ctrl.reset(hal).await`, `ctrl.init_pci(hal, &pci_config).await` (after
   every reset; set `cfg.intel_ehci_companion` when the scan found an Intel
   EHCI controller). When the reset wait can be cancelled, keep
   `let mut reset = ctrl.begin_reset(hal)?` and retry
   `reset.finish(hal).await` with the same clock. Serialize all BAR
   access through completion. This protects the Intel quiet interval
   and avoids replaying HCRST. A new reset while Run/Stop is already
   asserted fails even if HCHalted has yet to clear.
3. Allocate `Dcbaa`, `Scratchpad` + `page_size()` pages, `CommandRing`,
   `EventRing` + ERST, wrap the interrupter register window:
   `Interrupter::new(ctrl.interrupter_window(bar, 0), ring, erst, quirks)`.
4. `ctrl.program_checked(hal, &dcbaa, &cmd_ring)?` before programming
   the interrupter with `intr.program(hal, write_hi_lo)` and starting
   with `ctrl.run(hal, &intr, 40_000).await`. Check the grant for each
   scratchpad page and context separately. If readback fails, keep
   every buffer pinned until reset or isolation. CRCR does not
   expose its pointer for readback. The original `program` entry
   remains available for callers providing their own checks.
5. Interrupt handler: `irq = handle.take_irq()` (`handle =
   ctrl.irq_handle(bar, msi)`, made once), then on the owner
   `for ev in intr.events(hal) { route(ev) }` (or `intr.drain_while(hal,
   take)` to stop at an event there is no room for; with `XhciHost`,
   `host.on_irq(hal, irq)`).
6. For cancellable port resets, post `port.begin_reset(hal)?` or
   `port.begin_warm_reset(hal)?` and retain the resulting `PortReset`
   through `finish(hal).await`. This keeps the initial and recovery
   delays and avoids acknowledging stale PRC or WRC while reset is active.
   Otherwise use `port.reset(hal).await`. Continue with `enable_slot`,
   `Dcbaa::set`,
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
below 4 GiB. `dma_mask_bits` gives Linux's answer. The submission
path checks that the transfer's last byte fits the 32- or 64-bit
aperture. The caller enforces any tighter DMA mask.

## Known gaps

* Streams: the pieces are here (`StreamContext`, `stream_sizing`, Set TR
  Dequeue with a stream ID, doorbells with one); the stream endpoint state
  machine (arrays, per-stream rings, routing) lives in `hcd::XhciHost`. Secondary stream arrays are not supported.
* Isochronous transfers use the ordinary TBC and TLBPC fields. Extended
  TBC and SuperSpeedPlus isochronous companion payloads above 64 KiB
  are unsupported. The controller admits bandwidth at Configure Endpoint.
  The model has no host-wide periodic bandwidth scheduler.
* The externally consumed secondary event ring uses one contiguous
  segment. The HCD's own event consumer uses interrupter zero. Reclaim
  external rings before suspending or removing their device.
* Power management currently requires quiescent HCD transfers. USB link
  programming in the HCD targets directly attached devices. External hub
  power requests, wake exceptions and regulator control belong to the
  owner. The model checks retained register images and wakes. These
  paths have no physical hardware verification.
* The Debug Capability (`xhci-dbgcap.c`), bandwidth accounting
  (`XHCI_SW_BW_CHECKING`), and Get Port Bandwidth result decode.
  The model checks routes and TT contexts at the transaction level.
  It does not simulate the on-wire split schedule. Ports above fifteen
  that share a route nibble require a distinguishing TT port in the model.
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
  rule). Command waits use this crate's `Timeouts::command` bound. A
  waiter on one endpoint cannot progress while other endpoints'
  completions fill the queue. Drain those completions first. Streams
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
| `usb_amd_pt_check_port()` (`XHCI_U2_DISABLE_WAKE`) | Platform owner supplies the affected port mask to `suspend_ports` |
| SSIC port unused (`xhci_ssic_port_unused_quirk()`, xhci-pci.c) | not implemented: suspend only |
| `quirk_usb_early_handoff()` skips (Netlogic `0x184e`, Raspberry Pi 4 VL805 under `brcm,bcm2711-pcie`) | the caller's: it decides whether to call `bios_handoff` (the RPi skip needs the device tree) |
| UHCI/OHCI/EHCI handoffs | not applicable: no such driver in this workspace |
