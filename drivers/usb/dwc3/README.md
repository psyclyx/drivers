# halos-dwc3

A pure, verified, `no_std` reimplementation of the Linux driver for the
Synopsys DesignWare USB3 dual-role controller (`drivers/usb/dwc3`: DWC_usb3,
DWC_usb31, DWC_usb32/DWC_usb4) over [`halos-hw`](../../../base/hw): core
bring-up, the event buffer and its `GEVNTCOUNT` handshake, the dual-role
switch, device ("gadget") mode with every endpoint command, TRB rings as
data-path values (bulk, interrupt, isochronous started by frame number,
bulk streams), TX FIFO resizing, the control endpoint's SETUP/DATA/STATUS
machine, and the PCI glue tables (`dwc3-pci.c`, `dwc3-haps.c`). No
allocation, no locks, no atomics, no `unsafe`.

In host role the controller *is* an xHCI: dwc3 selects the role, powers
the root ports off and hands the xHCI register window
(`Controller::xhci_window`, `0x0..0x8000` of the block) and the properties
`xhci-plat` would get (`XhciHandoff`) to the caller, whose xHCI driver
drives it. `tests/role.rs` brings `halos-xhci` up over that window (a dev
dependency only: there is no driver-to-driver edge).

Builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the same
code drives the model under `wasmtime`
(`model/examples/dwc3_wasm_demo.rs`: enumeration, a bulk loopback, a role
switch). QEMU has no DWC3 device model: the crate is model-only (roadmap
"M").

## Scope

| Implemented | Where |
|-------------|-------|
| The global, device and OTG registers of `core.h` (`hw::regs!` map `DWC3`, `bitfield!` types with Linux's names; only `DEPCMD`, `DGCMD` and the event buffer address may publish memory) and the xHCI registers dwc3 itself touches | `regs.rs` |
| `struct dwc3_trb` (`Trb`, control/size words, `TrbType`, `TrbStatus`, the Link TRB) and the ring arithmetic (`dwc3_ep_inc_trb`, `dwc3_ep_prev_trb`, `dwc3_calc_trbs_left`) | `wire/trb.rs` |
| `union dwc3_event` (`Event::{Endpoint, Device, Other}`, `DepEvt`, `DevEvt`, every `DWC3_DEPEVT_*`/`DWC3_DEVICE_EVENT_*`, status bits, `enum dwc3_link_state`), decode and encode | `wire/event.rs` |
| Endpoint commands as values (`EpCmd` → `DEPCMDPAR0..2` + `DEPCMD`, the No Response Update Transfer, `CmdStatus`, `CmdDone` with the resource index), `dwc3_gadget_set_ep_config()`'s parameters (`EpConfig`), generic commands, the SET_SEL payload and periodic parameter | `wire/cmd.rs` |
| `dwc3_core_is_valid()` (`Version` with `DWC3_VER_IS`/`_PRIOR`/`_WITHIN`/`VER_TYPE_IS_WITHIN` and every revision constant), `GHWPARAMS0..9` decode, `dwc3_gadget_setup_nump()`, `dwc3_ref_clk_period()`'s fixed-point arithmetic, `dwc3_check_params()`, `__dwc3_gadget_set_speed()`'s `DCFG.SPEED`, Connect Done speeds, `dwc3_has_imod()` | `wire/hwparams.rs` |
| `dwc3_config_threshold()`'s three register layouts | `wire/threshold.rs` |
| Isochronous (micro)frame arithmetic: `DWC3_ALIGN_FRAME()`, the XferNotReady frame refreshed from `DSTS.SOFFN` with its 14-bit rollover, the attempt schedule ("at least 500us"), STAR 9001202023's probe frames and the bits-15:14 decision table, the high-speed `PCM1` packet count, `usb_endpoint_maxp_mult()` | `wire/isoc.rs` |
| TX FIFO sizing: `dwc3_gadget_calc_tx_fifo_size()` (before/after 2.90a), `dwc3_gadget_calc_ram_depth()` (single-port RAM), the per-endpoint want (burst, mult, two for USB 2 bulk, `tx-fifo-max-num`), `dwc3_gadget_resize_tx_fifos()`'s placement as a `FifoBudget`, `dwc3_gadget_check_config()` | `wire/fifo.rs` |
| The `snps,*` properties of `dwc3_get_properties()` as a `Quirks` set (35 booleans) and `Properties` values with Linux's defaults; `dwc3_pci_id_table` (40 Intel ids + AMD NL and Mendocino, with their software nodes, the BXT `_DSM` and Baytrail ULPI-refclock notes) and `dwc3_haps_id_table` (with the class match) → `Board` | `quirks.rs` |
| `Controller`: attach (`dwc3_core_is_valid`, `dwc3_cache_hwparams`, `dwc3_get_num_ports` for host-only cores, `dwc3_get_dr_mode`, `dwc3_check_params`, no writes), `init` (`dwc3_core_init`: SS/HS PHY interface setup with every PHY quirk, ULPI transceiver delay, core soft reset with the version's bound and the DWC_usb31 PHY delay, GUID, `dwc3_core_setup_global_control` with its STARs, power-down scale, frame length and reference clock, SoC bus request info, the event buffer, `GUCTL1/2/3` and `LLUCTL` workarounds, thresholds), `start` (`dwc3_core_init_mode`), `set_role` (`__dwc3_set_mode` with `GCTL.CORESOFTRESET`, event buffer cleanup/setup, `dwc3_host_init`: root ports powered off, `xhci-plat` properties, `GUCTL3.SPLITDISABLE`; `dwc3_host_exit`), `host_started` (`dwc3_xhci_plat_start`), `exit` (`dwc3_core_exit_mode`), the error-recovery ladder (`dwc3_err_recovery_work`, `DWC3_ERR_RECOVERY_MAX`) | `ctrl.rs` |
| `EventBuffer` (`dwc3_event_buffers_setup`/`_cleanup`, a `Batch` of events read in place, acknowledged and unmasked on drop, IMOD re-armed) and `IrqHandle::take_irq` (`dwc3_check_event_buf`: count, mask, the count-overflow recovery) | `event.rs` |
| `Gadget`: `DEPCMD` as submit/poll + `async command` with the `GUSB2PHYCFG` `SUSPHY`/`ENBLSLPM` bracket (`PhyGuard`), generic commands, `connect` (`dwc3_gadget_soft_connect`: soft reset, event buffer, `__dwc3_gadget_start`: IMOD, NUMP, `IGNSTRMPP`, MST, `DEPSTARTCFG`, ep0/ep1, first SETUP, `DEVTEN`, PHY suspend; `dwc3_gadget_run_stop` with the speed), `disconnect` (`dwc3_gadget_soft_disconnect`: delayed status, the SETUP-phase wait, Run/Stop with the events acknowledged meanwhile), the device events (reset with its STARs and stall clearing, Connect Done with USB 2 LPM/HIRD/NYET, disconnect with the link state request, link state change, suspend, wakeup), the ep0 machine (`dwc3_ep0_*`: SETUP inspection, GET_STATUS, SET/CLEAR_FEATURE for device/interface/endpoint incl. U1/U2 and test mode, SET_ADDRESS, SET_CONFIGURATION with `DEPSTARTCFG` 2 and U1/U2 accept, SET_SEL with `SET_PERIODIC_PAR`, SET_ISOCH_DELAY, delegation, data stages with the bounce buffer for unaligned OUT and ZLPs, status stages, delayed status, wrong-direction and setup-pending stalls, stall and restart), endpoint `enable` (TX FIFO resize, stream-capable `DEPCFG`, the no-op Start Transfer for bulk/interrupt, ended at once for streams; isochronous never prestarted)/`disable`/`flush`/`kick` (No Response Update; a responding Update on isochronous; Start Transfer with the stream id; `DWC3_EP_WAIT_TRANSFER_COMPLETE`)/`poll_start`/`dequeue`/`set_halt`/`set_wedge`/`clear_halt`/`finish_clear_halt` (refused on isochronous); `start_isoc` (`__dwc3_gadget_start_isoc`: `DWC3_EP_PENDING_REQUEST`, the DSTS refresh, `DWC3_ISOC_MAX_RETRIES` Start Transfers into the future on Bus Expiry then End Transfer, a failing start giving the requests back; `dwc3_gadget_start_isoc_quirk` for DWC_usb31 ≤ 1.70a at USB 2 speeds unless `snps,dis-start-transfer-quirk`), `end_transfer`, `restart_stream` (`dwc3_nostream_work`: primed / ignore-next / wait-transfer-complete checks, `DGCMD` Set Endpoint Prime on DWC_usb32 1.00a+, else End Transfer and the delayed start), `check_config` and the `GTXFIFOSIZ` clear at SET_CONFIGURATION (`tx-fifo-resize`) | `gadget.rs` |
| `Endpoint<D, N>`: the ring with its Link TRB, `queue` (linear and scatter-gather, `CSP`, `ISP_IMI`, `IOC`/`no_interrupt`, `CHN`, the extra bounce TRB: `RequestShape`; isochronous `ISOCHRONOUS_FIRST`/`ISOCHRONOUS` TRBs with `PCM1` at high speed; stream id in `SID_SOFN`, `LST` and MST's `CSP`: `TrbFlags`), `on_event` (reclaim exactly as `dwc3_gadget_ep_reclaim_completed_trb`, HWO cleared by software on short chains, bounce TRBs skipped, cancelled requests skipped after End Transfer, the pending clear stall; the isochronous frame from XferNotReady/XferInProgress and each request's `frame_number` from `SID_SOFN`, `-EXDEV`, the dry-ring End Transfer; XferComplete ending a stream's transfer; StreamEvt Found/Prime/NoStream and `DWC3_EP_IGNORE_NEXT_NOSTREAM`), `with_streams` | `ep.rs` |

### Linux files covered

`drivers/usb/dwc3/core.h` (registers, events, revisions, `dwc3_mdwidth`),
`core.c` (`dwc3_get_dr_mode`, `dwc3_enable_susphy`, `dwc3_set_prtcap`,
`__dwc3_set_mode`, `dwc3_core_soft_reset`, `dwc3_frame_length_adjustment`,
`dwc3_ref_clk_period`, `dwc3_event_buffers_setup`/`_cleanup`,
`dwc3_cache_hwparams`, `dwc3_config_soc_bus`, `dwc3_ss_phy_setup`,
`dwc3_hs_phy_setup`, `dwc3_ulpi_setup`, `dwc3_core_is_valid`,
`dwc3_core_setup_global_control`, `dwc3_set_power_down_clk_scale`,
`dwc3_config_threshold`, `dwc3_core_init`, `dwc3_core_init_mode`,
`dwc3_core_exit_mode`, `dwc3_get_properties`, `dwc3_has_imod`,
`dwc3_check_params`, `dwc3_get_num_ports`, `dwc3_set_incr_burst_type` and
retained host `dwc3_suspend_common` / `dwc3_resume_common`),
`gadget.c` (including `__dwc3_gadget_wakeup`, `dwc3_gadget_func_wakeup`,
`dwc3_gadget_suspend` and `dwc3_gadget_resume`),
`gadget.h`, `ep0.c` (all of it), `drd.c` (`dwc3_usb_role_switch_set`,
`dwc3_setup_role_switch`, `dwc3_drd_notifier` as `set_role`; not the OTG
block), `host.c` (`dwc3_power_off_all_roothub_ports`, `dwc3_host_init`'s
properties, `dwc3_xhci_plat_start`, `dwc3_host_exit`), `dwc3-pci.c` and
`dwc3-haps.c` (tables and software nodes).

The mobile fixed-byte FIFO allocator follows the MSM implementation
of `dwc3_gadget_resize_tx_fifos`. The offload commands follow
`dwc3-msm.c`, `gsi_configure_ep` and `__dwc3_msm_ep_queue`.

### Decisions and deviations

* **The gadget-side abstraction stays here.** `subsys/usb` is the host USB
  core (`drivers/usb/core`); a UDC interface (Linux's `usb_gadget_ops` /
  `usb_ep_ops` and the composite layer) is a different subsystem, and with
  one UDC there is nothing to abstract over yet. The shapes are the
  candidates for a lift: `Gadget::{enable, disable, kick, dequeue,
  set_halt, clear_halt, reply}`, `Endpoint::{queue, on_event}`,
  `Handled`/`Setup`/`Reply`/`Completion`. Lift when a second UDC (cdns3,
  chipidea, dwc2) or a gadget function crate arrives. dwc3 depends on
  `halos-usb` (no default features) for chapter 9 only (`SetupPacket`,
  `EndpointDescriptor`, `Speed`, request and feature numbers).
* **Every SETUP the driver does not answer itself is delegated and
  answered with `Gadget::reply`.** Linux calls the gadget driver's
  `setup()` synchronously, which usually queues the data stage before
  returning; here the reply may come later, so every delegated request
  runs Linux's "delayed status" path (the status stage waits for the
  reply). SET/CLEAR_FEATURE(ENDPOINT_HALT) on a non-control endpoint is
  delegated (`Delegated::Halt`) because the endpoint's requests belong to
  its owner; the owner calls `set_halt`/`clear_halt(protocol = true)` and
  replies.
* **Endpoint commands go through `&mut Gadget`.** At USB 2 speeds Linux
  clears `GUSB2PHYCFG.SUSPHY`/`ENBLSLPM` around each command (a global
  read-modify-write under `dwc->lock`); the endpoints' rings and requests
  are separate values, the commands are not. `DEPCMD.CMDACT`, which Linux
  spins on (5000 reads), is a sleeping poll in `command()`; `kick`
  never waits (a No Response Update Transfer, or a Start Transfer
  collected by the next `kick`/`poll_start`).
* **End Transfer and EP0.** The controller can wait indefinitely for
  DMA of an incoming SETUP. [`gadget/stop.rs`](src/gadget/stop.rs)
  implements `DWC3_EP_DELAY_STOP`. An interrupting stop requested
  during data or status is issued after the next SETUP TRB is armed.
  Delayed status allows configuration changes immediately.
  `delayed_stops()` gives the pending physical endpoint mask and
  `resume_stops` continues a dropped poll or retries a rejected command.
  Continue dispatching endpoint events until `ep.end_pending()` is false.
  `flush` and `disable` use silent End Transfer. Service EP0 and retry
  on `Invalid::Ep0Phase`. Dispatch a pending End Transfer completion and
  retry on `Invalid::CommandBusy`. The driver collects an unpolled start
  before stopping it. A rejected or timed-out stop keeps ownership of
  the DMA mapping. Retry a cancelled flush to finish polling and wait
  the required settle time. An unresponsive core needs platform reset
  before releasing memory.
* **DMA address limits.** Controller setup checks event, control and
  endpoint rings against `GHWPARAMS0.AWIDTH`. Each request's segments
  are checked for full address coverage and 24-bit TRB lengths before
  publishing its first TRB. Externally tagged addresses used by a DMA
  bridge remain the bridge owner's responsibility.
* **Events are read in place.** Linux copies them in its hard IRQ to a
  cache because the thread runs under another lock; here `take_irq` only
  masks and the event owner reads them, acknowledging what it consumed
  when the `Batch` drops.
* **A request's TRBs all go on the ring at once**; when they do not fit,
  `queue` returns `RingFull` (Linux keeps the request on `pending_list`).
  Given-back requests' TRBs are skipped on `flush`/`disable` so the ring
  stays usable without a re-enable (Linux leaves them to the next
  `__dwc3_gadget_ep_enable`).
* `dwc3_core_init` tests the `maximum-speed` *property* for
  `GUCTL1.DEV_FORCE_20_CLK_FOR_30_CLK` and `LLUCTL.FORCE_GEN1` (before
  `dwc3_check_params` resolves an unknown one); kept. Linux's link-state
  handler compares the `DSTS` speed code with `USB_SPEED_SUPER` (5), which
  only SuperSpeedPlus matches, before reporting U1 as a suspend; kept.
* `Controller::new` refuses a `dr_mode` the core was not synthesised for
  (`Unsupported(Role)`) where Linux's kernel config would; OTG without a
  role switch or cable notifier needs the OTG block, which is not
  implemented (`Unsupported(OtgBlock)`).
* **Isochronous and stream follow-ups are the endpoint owner's.** Linux
  reacts to an endpoint event inside `dwc3_endpoint_interrupt()` with
  `dwc->lock` held; here `Endpoint::on_event` touches no register and
  says what is due in its `EpUpdate`: `start_isoc` (XferNotReady with
  the frame: call `Gadget::start_isoc`), `end_transfer` (the isochronous
  ring ran dry), `restart` (a stream's transfer completed or an End
  Transfer finished with requests behind it: `kick`), `nostream` (call
  `restart_stream` after `Timeouts::nostream_restart`; Linux's delayed
  work, and as in Linux a prime meanwhile makes it a no-op). A request
  Linux's completion callback would re-queue before the dry check is
  queued by the owner after `on_event`; `end_transfer` is then only
  advice: queue and kick instead, unless the interval was missed
  (`Status::MissedIsoc`), when Linux ends the transfer anyway.
* `start_isoc` does not restart a transfer that is started or ending
  (Linux would issue a Start Transfer that fails with No Resource);
  it ignores an XferNotReady while disconnected as Linux does.
* **Stream endpoints refuse to queue behind an `is_last` request**
  (`Invalid::StreamTransfer`) on cores without multi-stream transfers:
  Linux keeps such requests on `pending_list` ("Don't prepare beyond a
  transfer") until XferComplete; here every queued request is on the
  ring, so the caller retries after the completion.
* After enable, a stream endpoint's NoStream (caused by ending the no-op
  transfer) schedules a restart that finds `IGNORE_NEXT_NOSTREAM` set. In
  Linux a second NoStream before that work runs does not reschedule it,
  so a stream rejected in the first `nostream_restart` waits for the
  host's prime; the owner here may reschedule, and the tests wait the
  first one out.
* TX FIFO resizing reads `GTXFIFOSIZ(0)` once per endpoint where Linux
  reads it twice on single-port-RAM cores; `check_config` is the
  composite layer's call (`usb_gadget_check_config()`), the clear runs at
  SET_CONFIGURATION in the Address state, as in `ep0.c`.
* `GUID` gets `"pure"` instead of `LINUX_VERSION_CODE`.

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, concurrency, waiting, Lifecycle, kernel wiring
src/regs.rs       hw::regs! map DWC3 and bitfields; the xHCI registers host.c touches
src/wire/         trb, event, cmd, hwparams, threshold, isoc, fifo (pure)
src/quirks.rs     Quirks (flags!), Properties, Board, the PCI tables, board_for
src/ctrl.rs       Config/Timeouts/Retries, State (staged!), Detected, Controller, Role/RoleChange,
                  XhciHandoff/XhciProps, soft_reset, enable_susphy, count_ports, Escalation
src/ctrl/         host window and checked role transitions
src/event.rs      EventBuffer, Batch, IrqHandle, Irq
src/gadget.rs     Gadget, GadgetInfo, GadgetState (staged!), UsbState, PhyGuard, Handled, Setup,
                  Delegated, Reply, Ep0Done, Kick, IsocStart, ClearHalt, Submitted
src/gadget/       startup, transfer stops, power and external DMA
src/ep.rs         Endpoint<D, N>, Request, RequestShape, TrbFlags, Completion, Status, EpUpdate
src/proofs.rs     Kani harnesses
model/            halos-dwc3-model: Dwc3Model (sim::Device), ModelConfig, Fault, HostResult, pci_config
```

| Context | Value | Calls |
|---------|-------|-------|
| control | `Controller<M>` (464 bytes) | `init`, `start`, `set_role` (`async`, `H: Sleep + Diag`); `exit`, `host_started`, `escalation` (sync) |
| event | `EventBuffer<M, D>`; `Gadget<M, D>` (ep0 memory inline when `D` is) | `batch` (sync); `handle`, `reply`, `connect`, `disconnect`, endpoint `enable`/`disable`/`flush`/`dequeue`/halts (`async`, `H: Hal`); `kick`, `submit`/`poll`, `poll_start` (sync, `B: Barrier`) |
| data | `Endpoint<D, N>` (one per endpoint; 4568 bytes for `N = 16` with an inline 4 KiB ring) | `queue` (`B: Barrier`), `on_event` (no `hal`) |
| irq | `IrqHandle<M>` (`Clone`) | `take_irq(&self) -> Irq` |

Memory the caller provides: the event buffer (4096 bytes, `EVENT_BUFFERS_SIZE`),
ep0's memory (2048 bytes: two TRBs, a 512-byte reply buffer, the 1 KiB
bounce buffer every endpoint's alignment TRBs use) and one 4096-byte
ring per endpoint, all given back by `into_buffer`.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::trb` | T3 | proptests: round trip, `trbs_left` equals walking the ring for every pair of slots; Kani `next_prev_inverse`, `trbs_left_steps`, `trb_roundtrip` |
| `wire::event` | T3 | proptests: decode total, re-encode keeps exactly the defined bits; known words; Kani `event_decode_total` |
| `wire::cmd` | T3 | proptests of every `DEPCFG` field and command encoding; Linux's ep0 and bulk parameters pinned; Kani `ep_config_fields`, `command_encoding`, `sel_and_connect_speed` |
| `wire::hwparams` | T3 | unit tests (identification of every IP, NUMP, 19.2 MHz reference clock, `dwc3_check_params`); proptests; Kani `nump_bounded`, `ref_clk_fields_fit`, `version_comparisons` |
| `wire::threshold`, `ctrl::power_down_scale` | T3 | proptest; Kani `threshold_keeps_other_bits`, `power_down_scale_field_only` |
| `ep::RequestShape`, `ep::TrbFlags`, `gadget::PhyGuard` | T3 | proptests of the bracket, every TRB control-word combination, isochronous shapes ignoring `zero`; unit tests of high-speed isochronous TRBs (`PCM1`), the reported frame, stream TRBs (`SID_SOFN`, `LST`, MST's `CSP`), StreamEvt priming; Kani `request_shape` (every packet size), `request_shape_isoc`, `trb_flags_rules`, `phy_guard_balanced` |
| `wire::isoc`, `wire::fifo` | T3 | Linux's worked values; proptests (alignment, refresh never backwards, the probe decision against a model of the erratum, FIFOs inside the RAM); Kani `isoc_align_frame`, `isoc_refresh_frame`, `isoc_quirk_combo`, `isoc_pcm1`, `fifo_resize_in_ram` |
| `quirks` | T1 | 40 Intel ids, unique; AMD, Mendocino, HAPS (class match) rows |
| `Controller`, `EventBuffer`, `Gadget`, `Endpoint` against the model | T2 | `tests/gadget.rs` (12: bring-up registers, high-speed and SuperSpeed enumeration, driver-answered GET_STATUS, U1 enable, SET_SEL, unsupported requests stalling and ep0 recovering, an unaligned OUT data stage through the bounce buffer, bulk OUT short/aligned/unaligned, bulk IN with and without ZLP, 300 transfers round the ring, halt and clear through ep0, dequeue through End Transfer, bus reset and disconnect, soft disconnect and reconnect, a failing command), `tests/role.rs` (7: role switch device → host → device with `halos-xhci` halting and resetting over the handed-off window, host `dr_mode`, host-only port counting, gadget-only refusal, no role switch on Intel ids, OTG without a role source, AMD Mendocino), `tests/faults.rs` (13 tests covering a foreign controller, gone at attach, event DMA and IRQ shutdown on removal, stuck soft reset, DWC_usb31 1.70a/1.90a reset bounds and workarounds, Run/Stop never running or halting, a stuck endpoint command with the PHY bracket restored, the IRQ mask handshake, event-count overflow and the recovery ladder, AMD PHY quirks, version workarounds, clock/bus properties), `tests/prop.rs` (random sequences of OUT/IN transfers, lengths around packet boundaries, 1-3 segment requests, ZLPs), `tests/isoc.rs` (8: high-speed IN started from XferNotReady at an interval-aligned frame and refilled with Update Transfer, each request's frame, the dry-ring End Transfer; SuperSpeed OUT one packet per microframe; XferNotReady with nothing queued then `Kick::IsocStart`; five Bus Expiries, End Transfer and the restart on the next XferNotReady; a missed interval `-EXDEV`; STAR 9001202023 with the true bits 'b00, 'b01, 'b10; the wrong bits without the workaround; no halts), `tests/streams.rs` (5: IN stream found and ended by `LST`, then the next stream; refusal behind `is_last`; OUT stream; a priming host; a host that never primes and Linux's End Transfer restart; DWC_usb32 Set Endpoint Prime), `tests/fifo.rs` (3: `check_config`, the SET_CONFIGURATION clear and the resized FIFO after ep0's with one and two packets, untouched without the property). The model refuses (and the tests assert none of) isochronous Start Transfer without XferNotReady, an interval not starting `ISOCHRONOUS_FIRST`, stream ids not matching the TRBs, FIFOs outside the RAM |
| Role changes | T1 / T2 / T3 | Nine tests in `tests/transition.rs` include cancellation during both resets, refused stores, halted-owner checks, retry, 165 handoff accesses, 17 host-only capability accesses and comparison against `xhci::regs::Portsc`. Kani checks neutral power writes and register bounds. |
| Interrupted gadget startup | T2 | Four tests in `tests/startup.rs` resume and abort at the soft reset and all six EP0 commands. They check retained PHY guards, ring identity, late completion, DMA audits and 41 removal points. |
| EP0 races and command lifetime | T2 | `tests/stop.rs` covers SETUP preemption of data and status, two deferred stops, late command rejection, cancellation during Run/Stop, transfer starts, interrupting and silent ends, unpolled kicks, pinned rings after timeout, external DMA commands and barrier audits |
| DMA range and frame counter | T3 | `tests/dma.rs` checks 32/36/40/64-bit spans, oversized segments, short control replies, high DMA, SOFFN rollover and removal. Property test and `dma_endpoint_range` proof check the entire range |
| Host and gadget PM, offload | T2 | `tests/mobile.rs` covers retained host sleep, surprise removal during PM, gadget reconnect, host-authorized wake, stuck link handoff, per-interface wake retry, reset, both interrupt routes and DMA audits |
| Burst selection, offload fields, fixed TX FIFO arithmetic | T3 | 2 property tests in `tests/mobile.rs` and 3 Kani harnesses |
| audits | T2 | `tests/audit.rs`: `probe::audit::{fences, sync}` clean over bring-up, enumeration, an OUT data stage, endpoint enable, bulk OUT and IN, a dequeue, flush and soft disconnect; and over an isochronous IN transfer (XferNotReady start, Update Transfer refills, the dry-ring End Transfer) and a bulk stream from enable to `LST`; surprise removal at every one of the 259 register accesses of bring-up + connect + bus reset + GET_DESCRIPTOR + SET_ADDRESS ends `Gone`, or `Ok` only past the last read |
| futures | T1 | `tests/send.rs`: every control future `Send` over `PresetMmio`/`ZeroMmio` + `HostDma` + `NopHal` |
| everything | T0 | `forbid(unsafe_code)`, clippy pedantic clean, `wasm32-unknown-unknown` and `x86_64-unknown-none`; Miri clean on the driver and all integration suites (`PROPTEST_CASES=4 MIRIFLAGS=-Zmiri-disable-isolation miri test -p halos-dwc3`) |

42 unit tests (19 proptests), 93 integration tests (12 gadget,
7 role, 13 faults, 1 property, 3 audit, 1 send, 8 isoc, 5 streams, 3
fifo, 10 mobile, 1 serial, 9 stop, 5 DMA, 11 transition, 4 startup),
1 model unit test, 26 Kani
harnesses (`scripts/kani.sh -p dwc3`).

For a dual-role integration, enable the model's optional `stack` feature.
`fixture::Memory` reserves physical pages and maps them through an
active `iommu::lease::Lease`. Install a permission-aware `sim::DmaPages`
snapshot from the matching stream before issuing USB traffic. Refresh
it after restoring the translation. `fixture::Stack` runs the gadget
and xHCI owners over the same register window, including enumeration
and bulk transfers in each role. `fixture::REGISTERS` combines the
two register maps for DMA and fence checks. The Exynos and MSM
wrappers use this fixture in their `tests/dma.rs` suites.

### What the audits found (fixed, each with its test as the regression)

* A TRB's first twelve bytes were published by the `HWO` ordering fence
  before their `sync_for_device` (non-coherent DMA could fetch a stale
  body): the body is now synced, fenced, then the control word written
  and synced (`Endpoint::write_trb`, ep0 alike).
* Event entries were synced once per batch; handling one may make the
  controller write the next before it is read. Each entry is now synced
  as it is read.
* The PHY bracket's restore read `GUSB2PHYCFG` as all ones after a
  removal, ORed the saved bits in and wrote it back, and the command
  reported success: the bracket now reports `Gone`.
* (Found by `tests/streams.rs`, not an audit.) A Start Transfer `kick`
  left uncollected was collected after the stream's transfer had already
  ended with XferComplete, and marked the endpoint started again, so the
  next stream got an Update Transfer instead of a Start. The endpoint now
  records that the transfer was superseded (`start_superseded`).

### Control-future sizes

`tests/send.rs` (debug, `NopHal`, `ZeroMmio`/`PresetMmio`, `HostDma`):
`Controller::init` 592 bytes, `start` 560, `set_role` 528,
`suspend_host` 112. `Gadget::connect` 520, `disconnect` 1032,
`handle` 720, `reply` 528, `enable` 416, `disable` 440, `clear_halt`
424, `dequeue` 352, `start_isoc` 512, `resume_stops` 288, `flush` 368,
`end_transfer` 376, `restart_stream` 432, `suspend` 1088, `resume` 552,
`remote_wakeup` 488, `function_wakeup` 504, `flush_function_wakes` 456,
`enable_offload` 376, `start_offload` 280, `finish_offload_start` 248,
`disable_offload` 328. `Controller` is 480 bytes, `Endpoint<_, 16>`
4568 and `Gadget` 2832.

### Benchmarks

`benches/datapath.rs` (`NopHal`, `ArrayMmio`, `HostDma`): queue + reap of
one request, the No Response Update Transfer kick with the PHY bracket, a
16-event batch, event decode, TRB encode. Compiled in every gate; no
numbers recorded yet.

## Two serial functions

[`tests/serial.rs`](tests/serial.rs) exercises the vendor serial
interfaces used by `f_dm.c` and `f_dm1.c`. They share the same vendor
class, subclass and protocol and use separate bulk IN and OUT endpoints.
The model host enumerates both at full, high and SuperSpeed, including
endpoint companions. A repeated SET_INTERFACE reactivates one pair while
the other's OUT transfer remains posted. SET_CONFIGURATION zero drains
both. The composite owner chooses function numbering, strings, payload
routing and serial device bindings.

## Integrating

```text
probe:     cfg = Config::for_pci(PciKey::read_from(&pci))?  (or Config::new(Properties { .. }) from DT/ACPI)
           ctrl = Controller::new(bar, cfg)?; ev = EventBuffer::new(bar, dma(4096), ctrl.detected().imod_interval)?
           ctrl.init(hal, &mut ev).await?
           match ctrl.start(hal, &mut ev).await? {
             Host(h)  => xhci over ctrl.xhci_window() with h.props; then ctrl.host_started_checked()?
             Device   => g = ctrl.gadget(bar, dma(2048))?; g.connect(hal, &mut ev).await? }
irq:       if irq.take_irq() == Irq::Events { wake the event task }        // Overflow => ctrl.escalation(..)
events:    for e in ev.batch(hal)? { match g.handle(hal, e).await? {
             Setup(s)       => g.reply(hal, Reply::In{..} | Out{..} | Status | Stall).await?
             Endpoint(e)    => u = owner(e.ep).on_event(&e, &mut complete)
                               clear_stall_due => g.finish_clear_halt; restart => g.kick
                               start_isoc => g.start_isoc(..); end_transfer => g.end_transfer(..)
                               nostream => after Timeouts::nostream_restart, g.restart_stream(..)
             Reset | Disconnected => g.flush(hal, &mut ep, &mut complete).await? for each ep
             .. } }
configure: g.check_config(in_eps)?   (tx-fifo-resize)
           ep = Endpoint::new(dma(4096), desc, max_burst)?[.with_streams()?]; g.enable(hal, &mut ep).await?
data:      ep.queue(hal, &Request::new(&segments, cookie)[.on_stream(id, is_last)])?; g.kick(hal, &mut ep)?
           isochronous: Kick::IsocWait (XferNotReady will start it) or Kick::IsocStart => g.start_isoc(..)
roles:     flush/disable endpoints; g.disconnect(hal, &mut ev, &mut deliver).await?
           ctrl.set_role(hal, Role::Host | Role::Device, &mut ev).await?
```

### Role changes and cancellation

Stop the old transport, synchronize interrupts and retain clocks, PHY
votes and event mappings throughout a role change. `set_role` and
`exit_checked` reject a running device or host before touching its
resources. The new role becomes available after the mode, reset,
PHY policy and event ring or host handoff have succeeded. Host port
power writes preserve wake settings and leave pending changes for
xHCI. `ports_powered_off` counts observed low power bits. A controller
with no per-port switch may report fewer than the port count.

An interrupted transition remains in `State::Initializing`. Retry
`init` for an interrupted initialization, `set_role` with the pending
`switching_to` target for an interrupted switch, or `suspend_host`
when `suspending_host` is set. Minimum clock settling times start
again on retry. A reset already issued is polled to completion.
`after_reset` is for an externally reset, DMA-isolated controller.

`Gadget::starting` tracks a new connection through soft reset, EP0
commands and Run/Stop. Retry `connect` or `resume` using the same
event ring. To cancel the connection call `disconnect`. Before
Run/Stop this collects the active command and resets the device to
retire the SETUP buffer without attaching. Retry an interrupted
disconnect. Keep all DMA pinned until completion or external
isolation, including after a command timeout.

### SM8850

`Config::SM8850` is `dwc3@a600000` of the OnePlus 15: OTG through a role
switch, SuperSpeed at most, no USB 2 LPM in either role, no U1 or U2, three
host interrupters, TX FIFO resizing by the mainline rule, and
`Timeouts::host_exit`, 200 ms between the end of a host session and the
role change (`dwc3-msm-ops.c` `exit_dwc3_host_exit`). Its wrapper,
[dwc3-msm](../dwc3-msm/README.md), drives its own L2 handshake, so
`suspend_host` stays unused: the vendor hook `entry_dwc3_suspend_common`
switches the same step off.

### Power and offload integration

* `Properties::tx_fifo_bytes` selects fixed-budget FIFO sizing with
  `TX_FIFO_RESIZE`. The default uses the synthesized RAM. The optional
  `IncrBurst` and `DISABLE_CLK_GATING` properties set bus burst length
  and force the core clock on.
* A host suspends xHCI before `suspend_host` and restores it after
  `resume_host`. Skip the core calls on wrappers that drive their own L2
  handshake. `Gadget::can_retain` checks configured state, link, ep0
  and event count for a wrapper's retained gadget path. The wrapper
  synchronizes IRQs and external clients and protects against races.
* For full power loss, disable gadget endpoints, `suspend` the gadget,
  synchronize the IRQ and clean up the event buffer. Restore the core
  and role after power-up, then `resume` the gadget. The original
  pull-up choice determines whether it reconnects.
* Call `set_wakeup_configured` when the configuration supports remote
  wake. `remote_wakeup` also requires host arming. It initiates
  Recovery with a bounded link-command handshake. Completion is an
  event. For SuperSpeed, the composite owner checks the delegated
  FUNCTION_SUSPEND authorization before `function_wakeup`. Requests
  made in U3 coalesce by interface until U0. A failed device
  notification leaves that interface queued for `flush_function_wakes`.
* `enable_offload` configures a bulk endpoint that may be reserved from
  the software ring allocator. An external bridge, such as
  [MSM DBM or GSI](../dwc3-msm/README.md), owns the descriptors and any
  additional interrupter. After synchronizing its ring, use
  `start_offload` and `update_offload`. An interrupted start can be
  resumed with `finish_offload_start`. Quiesce the bridge before
  `disable_offload` and keep all mappings pinned until then.

## Known gaps

* Multiple ordinary gadget event rings. Hardware offload interrupters
  are mapped by the corresponding bridge.
* Isochronous requests span one service interval. `Gadget::frame` reads
  the current 14-bit frame or microframe counter, and each completion
  reports its own frame. On stream endpoints the
  `DWC3_EP_PENDING_REQUEST`-style deferral of requests behind `is_last`
  is the caller's (`Invalid::StreamTransfer`). The model's host is one
  transfer at a time (a front-of-queue isochronous or stream transfer
  blocks the others) and does not model stream ERDY timing.
* The OTG block (`dwc3_otg_*`, ID-pin events); roles come from the
  caller (a role switch or cable notifier, as `usb-role-switch`/extcon).
* Hibernation, test-mode packet generation beyond programming
  `DCTL.TSTCTRL`, `GDBGFIFOSPACE`, and the ULPI bus. The platform
  owns the PHYs, clocks, resets and runtime PM scheduling.
* External offload transport is modeled at the endpoint-command
  boundary. Physical DMA bridge traffic needs hardware validation.
* The core driver of the OnePlus 15 is the one of its GKI kernel (6.12),
  which is not in the reference trees. `Config::SM8850` comes from the
  device tree and from the glue's hooks (`dwc3-msm-ops.c`); the core was
  compared with mainline only.
* No QEMU scenario (QEMU has no DWC3); no T4.
