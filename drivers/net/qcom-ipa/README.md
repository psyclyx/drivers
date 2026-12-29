# halos-qcom-ipa

Qualcomm IP Accelerator 4.11 and 5.5 application-processor controller, packet
queues, firmware interface, embedded modem handshake and restart.
[`halos-qcom-gsi`](../qcom-gsi/) owns the GSI 2.11 or 5.x execution environment
and each DMA ring. [`halos-ipa`](../../../spec/ipa/) defines packet
status, classification rules, immediate commands, NAT and counters.
[`halos-qmi`](../../../spec/qmi/) supplies the IPA v01 service codecs.

Hardware and sequencing references include the Linux
[register map](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/reg/ipa_reg-v4.11.c),
[initialization](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/ipa_main.c),
[endpoint driver](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/ipa_endpoint.c),
[immediate commands](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/ipa_cmd.c),
[memory layout checks](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/ipa_mem.c),
[table management](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/ipa_table.c),
[interrupts](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/ipa_interrupt.c),
[firmware control](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/ipa_uc.c),
[QMI](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/ipa_qmi.c),
[SMP2P](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/ipa_smp2p.c) and
[modem recovery](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/ipa_modem.c).
Downstream references include
[IPA HAL](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipahal),
[firmware monitoring](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa_uc.c),
[statistics](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa_hw_stats.c),
[restart](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa.c),
[WDI2](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa_uc_wdi.c),
[channel control](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa_client.c),
[USB offload](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_clients/ipa_usb.c),
[tethering](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/teth_bridge.c),
[endpoint timing](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa_utils.c),
[modem service](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa_qmi_service.c) and
[embedded filtering](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/rmnet_ipa.c).

## Versions

`Version` picks one of two rows. `Controller::new` takes 4.11 and
`Controller::versioned` takes either. IPA 5.5 is an extension by row, not
another crate. Endpoint words, immediate commands, the microcontroller
interface, the modem service and every lifecycle in this file are the same,
and the 4.11 row performs the accesses it did before.

| Changed in 5.5 | Where |
| --- | --- |
| Most register addresses, endpoint stride `0x80`, 36 endpoints | [`regs::v5`](src/regs/v5.rs), [`row.rs`](src/row.rs) |
| Bitmaps for wake, drop and aggregation have two words | the `_wide` methods, `suspended_high`, `dropped_high`, `close_high` |
| Rule header, filter bitmap, packet status and a 36-bit tag | [`halos-ipa`](../../../spec/ipa/), `List::build_v5`, `records_for` |
| One classifier cache, separate filter and route tuples | `flush_for`, `tuple` |
| Eight resource groups and a transmitter per consumer | [`v5.rs`](src/v5.rs) |
| Unit errors reported as one fatal cause | `Causes::ERRORS_V5` |
| No count of open coalescing frames | `suspend` closes them before the first stop |
| MAP commands follow the modem's routes, not direct DMA | `data::control::routed` |
| Longer memory description | `Controller::describe`, `Request::Describe` |

Methods that take or return 32 bits still work on 5.5 and cover endpoints
0 to 31. Use the `_wide` ones once a high endpoint is in use. A
`Wake::Endpoint(0)` or `Wake::Aggregate(0)` means only high endpoints have
work. `waking` and `active_wide` name them.

The 5.5 values come from the
[SM8850 dataipa driver](https://github.com/LineageOS/android_kernel_oneplus_sm8850-modules/tree/68e2422e0ef71e3938f5b545256b53e4807093de/qcom/opensource/dataipa/drivers/platform/msm)
(`ipa_utils.c`, `ipahal/ipahal_reg.c`, `dump/ipa5.5/ipa_hwio.h`, `ipa_dp.c`,
`ipa_qmi_service.c`) and
[Linux](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/reg/ipa_reg-v5.5.c).
Where the two disagree, on resource limits and the SRAM layout, the row
follows the driver of the phone.

[`sm8850`](src/sm8850.rs) holds what the OnePlus 15 firmware and device tree
fix: SRAM areas, endpoint and channel numbers, clock and bus votes, SMP2P
bits and the firmware identifier. `sm8850::pipes` returns all 18 endpoints
of a data call. Give each its queue with `Queues::versioned` and the channel
from `Row::channel`, and call `Queues::low_latency` for endpoints 10 and 33.
The host loads `ipa_fws` itself and keeps the SMP2P handshake of
`modem::signals`. Set `Config::delay` to `Delay::Flow`.

## Integration and ownership

Supply separate IPA, SRAM and GSI MMIO views, power, firmware, clock and
interconnect votes, wired interrupts, mapped DMA storage and peer channels.
The caller selects endpoint ownership, resource groups, QSB limits, timing
policy, execution environments and channel assignments. Keep a single
control owner and one exclusive owner for each queue. The driver has no
allocator or executor dependency.

1. Construct a `Layout` from the firmware contract. Partition offsets
   begin at usable SRAM. `mapped` includes the hardware reservation at
   the beginning. Count only guard words that fit in the free space before
   a partition. The driver rejects overlap, including guards that would
   clobber a preceding PDN slot. Keep AP and modem header spaces and
   processing contexts contiguous within their respective pairs.
2. Bind the layout, endpoints and fabric in `Config`. Use
   `Controller::configure` to validate hardware limits and program AP bus
   resources, clocks, SRAM guards, tuples and interrupts before firmware
   handoff. Select the optional exact revision check from platform data.
3. Load and authenticate a caller-provided trusted image or wait for the
   remote boot owner. The PAS integration test uses synthetic signed-image
   metadata. Follow the GSI handoff sequence and call `Controller::handoff`
   with the live engine. Wait for the microcontroller interrupt with
   `wait_uc` or use `adopt_uc` after a confirmed retained boot. The modem
   handshake can start after configuration even when the modem is still
   responsible for loading the microcontroller. `Controller::modem` leaves
   out the optional restart flag until the microcontroller is ready.
4. Create a command queue, reserve command payloads, one permanently
   pinned empty rule and at least `Controller::scratch_size()` bytes of
   staging memory. Run `initialize` to clear local memory and populate the
   hashed and plain roots for both IP families. Post LAN receive buffers,
   then call `start` to program the default exception and fragment route.
5. Start additional GSI groups and bind `Data` to a caller-owned slot pool.
   Submit individual packets or batch `stage` and `publish`. The group
   checks pipe direction, channel, buffers and receive geometry. Include
   maximum spill in the buffer size for soft aggregation. `poll` returns a
   slot and completion code. Read successful receive data through the
   borrowed `Frame`, optionally using `records` to separate packet status,
   payload and trailer. Repost after consumption. Coalescing completions
   use GCI cookies and can arrive out of order.
6. For live updates, prepare a `tables::List` or a validated SRAM pointer.
   `install` and `set_pointer` invalidate hardware hash caches. Pin old and
   new DMA lists through successful retirement. `drain` sends a fresh
   48-bit tag and waits for both the command completion and matching LAN
   status. It forwards unrelated records to the caller before recycling
   their slots. Keep the LAN group dedicated to this operation.
7. Stop all producers, finish any outstanding command and drain, then
   `quiesce`. Release groups, reap any `cancelled` leases, stop GSI and
   `shutdown` the controller before returning mappings to the embedding.
   On uncertain hardware failure, keep mappings pinned until a confirmed
   external reset. Notify IPA, GSI and all affected queues with `lost`.

All waits are bounded. A dropped future leaves the command owner holding
its buffers. Finish a submitted batch with `Commands::finish`. Resume a
pending pipeline drain using the same owner and tag. An interrupt
handler may collect snapshots with `IrqHandle` and deliver them in order
through `on_irq`. Serialize it with control waits that poll the same
registers. Consume wake, packet-drop and firmware notifications promptly.

Use `request_uc` for firmware commands, `channel_empty` for bounded empty
checks, and `notify_fatal` for final state capture. The optional
`monitor::Monitor` takes a separate mailbox mapping and pinned event and
command buffers. It reports bandwidth, quota and head-of-line blocking.
Retain the monitor ring until firmware no longer accesses it.
`statistics` sets up quota, drop, tethering and numbered rule counters.
`sample` takes a bounded snapshot with optional clear. Enable numbered
counters only on supported platforms. Systems using wireless client
accounting instead obtain tethering statistics from the Wi-Fi client. Decode before
reusing command staging. Raw command batches remain available for NAT,
PDN, tracking and other explicitly managed tables.

## Shared memory and address spaces

Attach each translated context to its own domain. Supply that domain,
the IPA DMA width, coherency and streaming allocator reservation to
`smmu::Bank::new`. AP and microcontroller plans cannot overlap even a
single byte of that reservation. `additional` checks AP or WLAN device
memory. `imem` describes integrated SRAM. Use `Filters::ensure` with the
modem's actual SMEM target and agreed size to obtain item 497. The
downstream fallback is `FILTER_BYTES`. Never resize the allocation
during a modem restart. Supply the physical base of the entire SMEM
region to `Bank::filters`, even if the CPU accesses the allocation at
a different bus address.

Review and authorize every whole page in `Entry::mapping`, including
any neighboring bytes on the first and last page. Only the exact
`Entry::segment` is payload. Use `registers`, `peer` and `scatter`
for peripheral windows and attached buffers. Only the outer ends of
a contiguous scatterlist can include padding. `Bank::lease` also takes
precomputed `iommu::lease::Mapping` records from a peripheral and
preserves their permissions. Keep mappings exclusive. Complete
`activate` before DMA handoff, keep them through retained suspend and
call `release` after isolation. Retry a cancelled lease operation on
the same domain and invalidation channel. On failure release any
acquired prefix before freeing the backing storage.

## Gathered transfers and page-backed downlink

The [downstream data path](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa_dp.c)
uses GSI chains to submit fragmented WAN packets. Use
`Data::fragment_limit` for the TLV and prefetch bound. Fill a separate
slot for each `Fragment`. `stage_gather` validates the full chain and
`send_gather` also publishes it. A single completion identifies the
first slot, total length and fragment count. Completion or cancellation
returns all slots. Supply the ordered fragment list separately when
tracking higher-level packet ownership.

For split receives wrap the pool in `data::pages::Pages`. Set the mode
for each channel. `Lan` treats an end-of-buffer as a complete receive,
`Single` drops a split frame through its terminator, and `Pages` joins
interleaved page completions by lane and virtual event ID. Set the DMA
size and full aggregate limit and keep sufficient pages posted.
`Step::More` retains that page. At `Step::Ready`, inspect the drop
reason and consume a valid `packet` through `ByteSource`, `parts` or
`copy`. Zero reported bytes are discarded because no payload extent
was confirmed. Oversize and exhausted chains drop through their next
terminator. Call `release` to return all held slots in wire order.
After a confirmed channel reset or release, `discard` also returns
unfinished chains and outstanding descriptors.

## Clock and interconnect demand

Use `pm::Manager` with a platform-provided clock plan and dedicated
clock and interconnect requests. The policy follows
[ipa_pm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa_pm.c)
and [the controller's clock table](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa.c).
Client and exception masks use zero-based indices. Each active
independent client contributes its own throughput. The AP and modem
groups each contribute one shared rate. Matching the largest pair of
remaining rates accounts for traffic between clients. The first
matching exception selects the three inclusive thresholds for the
four operating points. A passive client contributes demand while
another client holds the clock.

1. Call `throughput` and `activate`, then `begin`. Satisfy each
   `pending` vote with the corresponding `path` or `clock` binding.
   The manager raises average and peak bandwidth before a clock change
   and lowers any excess afterwards. Start traffic once `settled`.
2. Stop traffic before reducing demand. Use `deactivate` for immediate
   release or `defer` to keep clocks active for short bursts. Service
   `deadline` with `tick`. Use `pm::DEFERRED` for the downstream 100 ms
   interval. Resolve deferred actions with `flush` before suspend.
   Submit changes with `begin` and finish all votes. Keep a separate
   active client for retention handshaking until hardware is quiet.
3. `selection` exposes AP wake holds. Use `wake_clients` to route a
   suspend interrupt to the registered consumers. Reapply the operating
   point before resume touches hardware.

Cancellation and failures retain the current step. Recover a failed
provider, then retry with the same consumer, path and clock IDs.
After isolation `withdraw` schedules unconditional clock and path
releases, even if a preceding request has uncertain status. Finish
those steps before reusing the bindings.

## Low-latency MAP commands

The [dedicated control path](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/rmnet_ctl_ipa.c)
uses separate GSI groups. Configure the producer for direct DMA to the
modem consumer and the receiver for whole commands with
`data::control::{producer,consumer}`. Bind the two running, empty
`Data` pools with `Link::for_modem` after the two-sided modem handshake.
It verifies readiness before posting any descriptors and snapshots the
binding generation for the new `ipc::Packet` lease. Both pools must fit
the corresponding descriptor and event rings. The link posts all incoming
buffers. `Link::new` also supports a host managing readiness and restart
notifications externally.

Lend this `ipc::Packet` transport to a MAP control client. It checks
the command envelope in both directions. A short destination leaves
the response available for retry. Split and malformed transfers
return errors and consume the offending frame. A busy TX ring leaves
the command with the caller. Keep power active while polling or
sending and call `reap` until `outstanding` reaches zero. Place both
groups from `groups` in the appropriate retention order. Dropping a
link leaves its queues with the caller. Stop the channels and reclaim
cancelled descriptors before recycling the backing memory.

On service loss isolate and retire the link before resetting the modem.
Quiesce DMA and create another link over freshly started queues. Using
the same modem controller lets generation-aware MAP clients reject
stale commands even when the channel numbers have been reused. Callers
replacing the controller must explicitly notify all clients of the loss.

## Retained suspend

The sequence follows [ipa3_suspend_apps_pipes](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa_utils.c) and
[IPA runtime PM](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/ipa_power.c).
Stop new producers, finish DMA, perform any required tagged drain and
service pending work. Leave receive storage posted. Release peripheral
offload contexts. Arm all active AP receivers with `interrupts`. Borrow
one `queue_mut().group()` per GSI event ring. Supply the coalescing
group first, then the remaining consumer groups and finally the producer
groups. Every allocated AP channel must be represented. Combine only
channels of the same direction on one event ring.

`Controller::suspend` pauses these groups without changing their DMA
bindings. It checks for new completions, open aggregates, coalescing
frames and wake requests. `Timeouts::retention` defaults to the downstream
one-millisecond hold after stopping coalescing and other receivers.
A returned `Wake` means all paused groups have restarted. Handle the
reason and retry later. On `Ok(None)` keep queue mappings, SRAM,
firmware and register state retained. The host serializes IRQ handling,
arms the wake line and rechecks `pending_wake` before gating clocks.
After restoring power call `resume`, service the IRQ and consume
`notifications`. Resume also aborts an incomplete suspend. Retry any
cancelled transition with the original groups in the same order.
Use the reset recovery sequence if the hardware lost state.

## Modem and external peripherals

Advertise `modem::HOST` on a QRTR socket and connect a separate port
to `modem::MODEM`. Bind `Link` to the trusted peer node and provide all
four packet buffers. Queue `Request::Initialize` using the memory
description from `Controller::modem`. Alternate `client` and `server` in
`wait` when both endpoints share one router. Match a client reply with
`complete`. Poll both endpoints after readiness for subscriptions,
configuration, filter requests, quota notifications and firewall status.
Only a successfully published response changes host-service state.
Retain a pending operation over timeout and resume with `finish`.
Use one transport boot for client and server. A generation change on
either side revokes both before transmitting work from the previous peer.
A blocked server response can also be retried. Call `disconnect` on
out-of-band service withdrawal. Failure of either transport freezes
both endpoints, scrubs packet buffers and invalidates subscriptions.
Inspect `interruption` before `reset` for the unfinished command and
any held server work, queued response or uncertain publication. Treat
a transport error during publication as potentially delivered. A lost
first readiness indication requires another registration after reset.

A held `Order::Install` can be checked with `Controller::filters`. Choose
the peer's actual `Encoding` explicitly. Verify mux, translation and
firewall selectors with local policy before accepting the request.
Build each nonempty bank, replace or withdraw all four pointers, and
keep replaced mappings pinned through a tagged drain. The plan creates
receipts for legacy handle and extended rule-ID responses, plus a
separate installation notification. If any update fails, keep the
source stopped while restoring or finishing affected pointer updates.

`modem::signals::Clock` publishes the active clock snapshot through
SMP2P and returns unrelated events. Retain the embedding's runtime
power vote while `held`, including on partial publication. During
modem shutdown, stop AP data producers and run
`modem::recovery::Recovery` with the affected environment and any
AP producers whose filters the modem controls. Include live USB bridge
consumers in `Restart::close` for immediate drop during shutdown.
Recovery arms the remote consumers without changing their timers, halts
both remote directions when `halt` is set, closes selected aggregates,
withdraws filters, routes and status destinations, drains and clears
modem-only SRAM. Retain the recovery owner across cancellation.
After shutdown call `Controller::rearm_modem` with the remote execution
environment and the mask of still-connected bridge consumers. This
reasserts consumer drop and restores the USB timer. Reset the session
and clock report. Enable firmware retention only for a confirmed
modem-only restart. After handshaking, restore AP status destinations
before restarting those data queues.

For WDI2 and xDCI use `external::External`. Bind a local data pipe
and the peripheral's own mappings. The Wi-Fi producer derives the
metadata register in dwords. `WDI_AGGREGATION` supplies the downstream
consumer policy. Forward GSI doorbells to the peripheral. Preserve
the peer's descriptor leases until both sides have stopped. Modem
forced-clear suspension retains its transaction and stop progress on
timeout. An in-progress clear cannot move to a new binding generation.
Use `offline` only after a confirmed modem reset.

For modem-configured RMNET or MBIM tethering, use `Pipe::bridge` for
each local xDCI channel. Give the producer a filter slot when required.
The AP assigns resource groups, programs the producer sequencer and
selects the consumer's DDR master. The modem supplies header processing,
packet rules and status destinations. Exclude these pipes from AP status
restoration and the GPI retention groups. The IPA 4.11 USB consumer uses
a 31 ms blocking timer while active and immediate drop during teardown.

1. Connect the external rings and doorbells with USB submission stopped.
   Supply the StartTransfer resource through `External::resource`.
2. Call `External::start` before enabling any peer doorbell. Choose
   `Delay::UsbFlow` for the first endpoint-delay workaround. The AP waits
   for both the generic command reply and GSI channel state FLOW_CONTROL.
   The modem later releases this primary hold. This policy skips endpoint
   delay on local WDI2 and skips remote producer flow commands on restart.
   `Delay::Flow` also holds the USB bridge and requests remote producer
   flow control during restart. `Delay::Endpoint` uses the endpoint
   register. With `Delay::External` the caller supplies the hold.
3. Keep descriptors unpublished on error or cancellation. Retry `start`
   to finish a pending hold, or drain it with `stop`. For a live producer,
   suspend under modem forced clear. After confirmed modem loss, `offline`
   clears secondary endpoint delay before a local stop. After modem setup,
   restart with the same procedure. A full engine reset requires `lost`.

## Verification

[T1 properties](tests/) cover packet extensions and scatter lists.
[T2 model tests](tests/) cover pipe setup and modem restart.
[T3 Kani proofs](src/proofs.rs) cover readiness and subscription lifetime.

| Path | Evidence |
| --- | --- |
| Layout, register fields and limits | 7 tests including 3 property tests |
| Controller, interrupts and recovery | 10 tests, including the hardware profile, subword accesses and DMA faults |
| Packet queues, tags and aggregate parsing | 5 tests |
| Uplink scatter/gather and downlink pages | 10 tests including 2 property tests, interleaved vectors, wrap and a negative cache audit |
| SMEM, context banks and peer mappings | 9 tests including a property test, rollback and all 132 TCSR and SMMUv2 MMIO boundaries |
| Firmware commands and monitor | 5 tests |
| Classification, NAT and statistics | 5 tests |
| Modem handshake, filters and peripheral offload | 29 tests, including both packet endpoints, lost server work, retained clear ownership, [USB bridge rings](tests/modem/bridge/usb.rs), [modem restart](tests/modem/bridge/restart.rs) and all 385 IPA and GSI removal points during bridge setup, use and release |
| Modem-only restart | 4 tests with cancellation across all batches |
| Low-latency MAP control | 4 tests covering direct routing, retries, backpressure, split frames and endpoint validation |
| Client clocks and interconnect | 9 tests including property checks and failure at all 59 RPM votes through the Qualcomm ICC and RPM clock providers |
| Power, setup and firmware boot | 3 tests including PAS and 40-access SMP2P, SMEM and IPCC removal |
| Client and server over QRTR, GLINK, SMEM and IPCC | 4 tests with 62 and 68 removal boundaries plus 81 across peer withdrawal and 99 across GLINK reboot with fresh data-path clearing |
| Retained suspend | 6 tests with late receive, rollback, interrupted stops and starts, mixed GPI and GCI traffic, DMA and fence audits |
| AP control, SRAM, command DMA and retention | 1 ordering audit and removal sweep over 225 MMIO accesses |
| Future sizes and Send | 1 test |
| IPA 5.5 with the SM8850 endpoints | [18 tests](tests/v5.rs): documented register words, both downlinks with aggregates, the low-latency pair, routed MAP commands, classification, both interrupt banks, suspend with a wake on endpoint 33, modem restart, refused features, and a removal sweep over all 314 MMIO accesses |
| Kani | 32 harnesses for service loss, demand matching, thresholds, timers, bus vote ordering, DMA apertures, page budgets, scatter/gather, geometry, fields, counters, signals, firmware, retained group ownership and modem prerequisites |

130 native tests cover the paths above. The [RMNET integration](../rmnet/README.md#verification)
also exercises both control queues across a modem restart.

Debug x86-64 futures using host DMA, zero MMIO and `NopHal` occupy
856 bytes for initialization, 224 for firmware readiness, 280 for
firmware requests, 336 for an empty-channel check, 264 for quiesce,
408 for a tagged drain, 360 for a local read, 896 for statistics,
792 for table reset, 592 for a modem call, 248 for its handshake,
64 for a signal poll, 584 for a complete recovery invocation, 456
for external setup, 480 for external start, 600 for offline recovery,
616 for assisted peripheral suspend, 800 for retained
suspend, 624 for resume and 488 for the SMEM filter request. A clock vote takes
184 bytes and an interconnect vote takes 200 in the model tests. The
[WASI example](model/examples/qcom_ipa_wasm_demo.rs) delivers an
exception, drains the pipeline and releases both groups. The Criterion
target is compiled without benchmark measurements.

## Limits

The register and descriptor targets are IPA 4.11 with GSI 2.11 and IPA 5.5
with GSI 5.x. The 5.5 row is model-only. No SM8850 has run it.

Not implemented on 5.5, and refused where a caller could ask for it:

- External rings and USB bridge pipes (`Unsupported::Version`). The modem's
  forced clear names endpoints in a longer bitmap, and Wi-Fi uses WDI3.
- NAT and connection tracking are untested there, WIGIG, segmentation
  offload, policing and the rule extension half-word are absent.
- An immediate packet command cannot name an endpoint above 31.
- Statistics cover endpoints 0 to 31. The upper bank stays disabled.

The simulator drives the production GSI ring code, tracks DMA
ownership and evaluates a subset of routing and classification
equations. It does not execute supplied firmware or emulate a full
radio, network stack, NAT engine or external peripheral. External
MHI service provisioning, WDI3 and network policy are outside this
driver. Real firmware interoperability, clock-domain sequencing,
cache coherency and sustained throughput require hardware validation.
