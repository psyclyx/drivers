# halos-brcmfmac (`brcmfmac`)

## Scope and sources

PCIe fullmac on BCM4390 and BCM4394 with the NCI interconnect and
Cortex-A7. The driver includes module signals, firmware loading,
message queues, runtime power management, Ethernet, station and AP
controls, Wi-Fi Direct, Wi-Fi Aware and the Wondertap virtual interface. It depends on `hw`,
`gpio`, `eth`, `wlan`, `raw-ip` and `wondertap`.

| Linux source | Coverage |
|---|---|
| `dhd_custom_google.c` and `dhd_linux_platdev.c` | Module enable readback, minimum power intervals and optional out-of-band signals |
| `wb_regon_coordinator.c` and `wb_regon_coordinator.h` | WLAN and Bluetooth power interlock, download order and fatal reset acknowledgment |
| `include/bootrommem.h` and `include/bcmerror.h` | Boot ROM verification report and terminal error codes |
| `dhd_custom_cis.c` and `siutils.c` | Read-only BCM4390 CIS vendor and type tuples for host image selection |
| `nciutils.c`, `siutils.c` and `include/nci.h` | BOOKER EROM discovery, shared wrapper handling, RAM banks and core reset |
| `dhd_pcie.c`, `include/pcie_core.h` and `include/pcicfg.h` | PCI registers, BAR windows, backplane power, chip workarounds, boot, IPC handoff, doorbells, interrupts and D3 |
| `bcmutils.c`, `fwpkg_utils.c` and `include/bootrommem.h` | NVRAM, reverse-TLV image packages, signature, entropy and ROM verification memory |
| `dhd_msgbuf.c`, `dhd_flowring.c`, `include/bcmpcie.h` and `include/bcmmsgbuf.h` | PCIe API revisions 7 and 9, common rings, dynamic TX rings, DMA and device indices, control and packet completions |
| `dhd_pno.c`, `wl_cfgscan.c` and `include/wlioctl.h` | Scheduled preferred networks (PFN), version discovery, scan address privacy and full result events |
| `dhd_linux.c`, `wl_cfg80211.c` and `include/wlioctl.h` | Per-station beacon and roaming timers, RSSI threshold configuration and event decoding |
| `wl_cfgtwt.c`, `wldev_common.c` and `include/{bcmevent,wlioctl}.h` | Target wake time commands, service statistics, MLO link selection and asynchronous scheduler notifications |
| `dhd_rtt.c`, `include/wlioctl.h`, `include/ftm_ioctl.h` and `include/802.11az.h` | Connected-station FTM sessions, command revisions 3 and 4 and timing notifications |
| `wl_cfgp2p.c`, `wl_cfg80211.c`, `include/{wlioctl,wlioctl_defs,bcmevent}.h` | Wi-Fi Direct discovery states and scans, management frame metadata, vendor IEs, Group Owner negotiation, actframe v1 and v2, early dwell release, group interface and power commands |
| `wl_cfgnan.c`, `wl_cfgvendor.c`, `include/bcmiov.h` and `include/nan.h` | NAN batches, extended masks, capability limits, discovery attributes, follow-ups and open unicast paths |
| `wl_cfgscan.c`, `wl_cfg80211.c`, `wl_cfgvif.c` and `wldev_common.c` | WLC and iovar requests, scan, association, EHT and multi-link station support, security, virtual interfaces and infrastructure AP |
| `bcmwifi_channels.c`, `bcmevent.c`, `include/bcmevent.h` and `include/wlioctl.h` | Chanspec through 320 MHz, event framing, versioned scan reports and key layouts |
| `dhd_linux_{rx,tx}.c`, `dhd_linux.c`, `wl_android.c` and `dhd_custom_google.c` | Checksum tags, native ART data, IF notifications and Wondertap v1.4 |
| `dhd_common.c`, `dhd_linux.c` and mainline `brcmfmac/cfg80211.c` | Regulatory and transmit cap blobs, multicast, ARP, neighbor discovery, keep-alive, GTK rekey, APF transfer and wake-on-WLAN |

## Layout and ownership

`signals`, `ctrl` and `loader` handle the optional GPIOs, PCI resource
lifetime and boot protocol. `wire` contains device-memory and DMA
layouts, wire messages and independent WLAN codecs. `device` owns
running queues. Its `submit` and `complete` modules keep a packet ID
live until the matching completion. `device::power` handles device
wake, deep sleep and the PCI D3 handshake. `device::station` layers
bounded command transactions and high-level configuration over the
same control ring.

The caller retains ownership of mapped packet buffers. A host cookie
identifies each payload. The driver owns the DMA arena and optional
command staging buffers until consumed by `into_buffers`. No driver
allocations or global mutable state. The separate model uses synthetic
addresses, reverse TLVs, DMA and an optional firmware command interpreter.

## Integration

1. Configure module supplies, pins and reference clock. If the module
   exposes WL_REG_ON, claim the GPIOs and use `Signals::power_on`
   before PCIe enumeration. `Signals::claim` requires pads configured
   for GPIO mode. Use push-pull enable and device-wake outputs with
   reliable immediate readback. For different banks, use `gpio::output::Pair`.
   On cancellation keep the supplies until `Signals::power_off` completes.
   Enumerate the PCI function, reserve and map at least 16 KiB of BAR0
   and the second memory resource, normally PCI BAR2. Configure the
   platform IOMMU and the bus-visible DMA mask before enabling DMA.
2. Select `Config::for_pci`, then `Controller::new` and `prepare`.
   The device must start cold or externally reset. The driver enables
   memory decode, saves window selectors, halts the CPU, enumerates
   NCI and enables bus mastering. Provide the same function for every
   configuration operation. The driver acquires the ARM backplane
   domain, withdraws the common domain's reset vote and on PCIe cores
   from revision 68 holds an independent DAR request until reading the
   shared IPC description at `start`. It restores the previous ARM vote
   across sleep, and all original votes at `stop`. If an update fails,
   keep MMIO live through `stop` or isolate externally and use
   `release_removed`. Only this driver may change the selected bits. With the BCM4390 chip and a BAR0 mapping
   of at least 20 KiB, `module` can read the optional vendor and type
   tuple pair before download. Supply the actual mapped BAR0 byte count.
   This operation restores the previous secondary window. Retry a failed
   restoration here or call `stop`. No module table or image selection is
   built in. On BCM4394 there is no corresponding CIS aperture in the
   Linux table and `module` returns None without touching hardware.
3. Supply an authorized binary and any detached signature, or parse a
   combined package. Supply packed calibration variables, optionally
   through `wire::firmware::variables`, and 128 fresh CSPRNG bytes for
   each boot. ROM authentication requires the signature. Protect DMA
   and MMIO traces containing entropy or credentials. The driver never
   selects firmware or derives regulatory policy. A signed boot timeout
   captures `Controller::verification` while the report is still valid.
   A terminal BL_E_* error becomes `Fault::Verification`. An empty or
   intermediate report cannot satisfy the readiness handshake.
4. Use `boot`, `shared` and `Arena::new` to size a contiguous IOVA
   mapping aligned to 128 bytes. The live shared and index structures
   must fit in the top TCM aperture. IPC 9 also requires a version 1
   early initialization record with state INIT_END, as checked by
   `dhdpcie_ewp_do_init` and `dhdpcie_ewphw_chk_fwstate`. IPC 8 is
   incompatible with this host and IPC 10 exceeds its advertised ABI.
   A smaller download aperture is
   supported by switching windows during upload. Supply one `Flow` per
   TX ring and one `Slot` per concurrently posted buffer or TX payload.
   Establish an interrupt route, construct `Device` and call `start`.
   Use `Wake::External` with the device-wake line asserted.
5. Obtain a fresh `irq_handle` after each `prepare`. Acknowledge the
   device in `IrqHandle::take_irq` before completing the parent IRQ.
   Synchronize the handler before gating PCI or reset. Deliver the result
   through `on_irq` and process it on the serialized owner. Poll
   control, transmit and receive rings to a caller-defined work budget.
   Drain `take_mailbox` for the shared-memory protocol. With a busy
   completion marker use `poll_synced` or return to the poll loop later.
   A malformed entry retains its mapping for recovery. On an unexplained
   interrupt or timeout, call `check_firmware` while the BARs are live.
   It verifies shared status, pointer, version, firmware identity and
   retained host capabilities. This catches a restart which republishes
   the same image and pointer with unconfigured queues.
   An intact record cannot prove CPU progress. When firmware offers
   extended trap indications, the arena reserves 4 KiB for them. Keep
   this area below 4 GiB to enable DMA notification as specified for
   `pciedev_shared_t::host_trap_addr`. Check the started arena's
   `trap_offset` to see whether it was enabled. Poll and submit both
   check its halt word. The host leaves crash data uninterpreted.
6. Synchronize writable buffers for device access and post them with
   `Buffer::Event` or `Buffer::Receive` before enabling traffic. Reserve
   headroom according to `Shared::rx_offset`. Synchronize for CPU after
   completion and apply its validated offset and length. Only interpret
   firmware events from event completions. Keep Ethernet and firmware
   messages on separate paths. Refill buffers as they return.
7. Raw `ioctl` accepts a mapped command and requires an independently
   posted `Buffer::Response`. Its ACK releases input, then the reply
   releases a response buffer. For typed operations use `Control` and
   independent input and response DMA mappings, up to 2008 and 8192
   bytes. The session exclusively manages response posts and forwards
   unrelated control completions to the supplied callback. On command
   cancellation or timeout, bind the same radio and call `finish` with
   the original output capacity or stop. A partial multi-command
   sequence requires reconfiguration before proceeding.
8. Load platform-approved CLM and transmit cap data as required, set
   country, subscribe to events and bring the MAC up. Query the scan and
   join versions or choose a known firmware ABI. Use `scan` followed by
   `Event::scan`, select a network and negotiated RSN suites, configure
   `security` and issue `join`. Firmware commands acknowledge requests.
   Events report actual association. For a host supplicant process
   EAPOL and complete its final TX before installing temporal keys.
   For firmware authentication use `supplicant` and `master`. The
   caller determines when to open the controlled network port.
9. Create a `FlowKey` per outbound interface, priority and destination.
   Await a successful `Completion::Flow` before posting Ethernet frames.
   For `transmit` supply the Ethernet header separately and DMA-map only the payload.
   Use `flush`, `suspend_flow`, `resume_flow` or `delete` as appropriate.
   Delete completion can precede the last TX completion. Check `Free`
   before recycling a ring. To create a secondary AP, wait for its IF
   event and bind the returned interface and BSS IDs. Configure AP
   parameters and credentials before enabling its SSID. Quiesce traffic
   and delete its flows before bringing the BSS down and removing it.
10. Use `allow_sleep` and `answer_sleep` with in-band wake. External
    signals use `allow_external_sleep` and `wake_external`. Park queue
    access until wake completes. After a failed external wake pin
    transition retry `wake_external`. Firmware traps require shutdown and
    a new boot. Verify the mask and source through the driver before link
    or parent IRQ changes. Configure optional protocol offloads
    and wake triggers while active. `suspend` drains queued control
    notifications before publishing D3. Poll the remaining entries and
    settle any sleep request if this returns `Invalid::Busy`. Treat a
    failed mailbox flush or a lost firmware identity as a failed session.
    Keep mappings pinned through isolation. After `suspend` confirms D3, the
    caller masks MSI and can use `save_pci` before D3hot. An optional
    WL_HOST_WAKE remains useful with in-band device wake. With parent
    delivery serialized, call `Signals::arm_host` after D3 acknowledgment
    and before disabling PCIe. Resume immediately on a pending wake.
    During sleep use the GPIO bank's detached handle for the host edge
    or `Signals::take_host` in the worker. Latch short pulses even if
    the line has deasserted. Mask a level parent before completing the
    interrupt. Use `Signals::mask_host` and synchronize with the top
    half on resume. Keep the host-wake GPIO bank powered throughout.
    The PCI snapshot retains the type 0 registers, conventional MSI and Broadcom
    selectors including BAR1_WIN. Keep all mappings reserved. In D0
    use `restore_pci` with the same function, then restore device wake
    and call `resume`. A failed restore retains the original snapshot
    for a retry. Platforms supplying their own PCI retention mechanism
    can omit both snapshot calls.
11. Stop new work, synchronize interrupts, stop the device and drain
    PCI DMA. If the link failed, isolate DMA externally before calling
    `release_removed`. Recover outstanding mappings from `outstanding`
    or the caller's slot records, then recover DMA storage through
    `into_buffers`. To reuse the same allocations after an isolated
    shutdown, reset retained command storage with `Control::reset_stopped`,
    then call `Device::drain_stopped` to recover every outstanding ID
    and any unacknowledged command input. Reset externally as required
    by the module, restore power and PCI, and call `Device::reload` with
    a fresh image and entropy. Verify the new sizes before `start`.
    Bind a new IRQ handle, reapply all station configuration and reopen
    flows. An interrupted reload requires another stop.

## Signal monitoring and station sleep

1. For each associated interface, subscribe to `Kind::RSSI_LQM`,
   prepost event DMA buffers and call `Session::rssi_monitor` with a
   `wire::wl::signal::Window` in dBm. Allow for RX headroom and 78
   bytes of event data including framing. `Event::rssi` validates the
   v1 reading. Match its interface, peer and current association before
   using it. Pass `None` to stop the monitor at disconnect.
2. Read `Session::beacon_timing` while the association is stable, or
   convert a single `Session::bss` result to `signal::Timing`. Use
   `Timing::sleep` with host-supplied time limits, negotiated listen
   interval and requested DTIM count. `Interval::Longest` applies only
   the time limit. Check that missing multicast and broadcast frames
   is acceptable before skipping any DTIMs.
3. Apply the resulting profile to `Session::listen` before transport
   suspend. This writes `bcn_li_dtim`, `lpas`, `bcn_to_dly` and the
   optional `bcn_li_bcn` in that order. `Lpas::Unsupported` means
   firmware declined the optional low-power scanning setting.
   On other failures, drain an outstanding command if necessary and
   reapply the complete profile before entering sleep. Use
   `Listen::awake` on resume. Select `signal::Wake::EveryBeacon` for
   a primary or sole station and `Concurrent` for a second station
   when supported. `Firmware` omits the every-beacon override entirely.

## Suspend packet filtering

On a fresh interface, call `Session::packet_filter` with scratch space
for the NUL-terminated capability list. Missing APF support returns
`None`. Keep one handle per interface. Select a trusted filter for the
reported instruction-set version and combined memory limit. Use
`load_filter` and `Blob::SCRATCH` bytes for the chunked transfer.
The host supplies the program and interprets its counters.

Before suspending, call `filtering(true)` after other users of packet
filter mode have agreed to forward on match. Disable with `filtering(false)`
after wake. Read the disabled slot with `filter_memory` and a buffer of
`Limits::response` bytes. Re-arm explicitly if another sleep is due.
Disable before replacing the image or deleting it with `delete_filter`.

After cancellation or timeout, finish any pending command with
`finish_filter`. If the phase is `Partial`, restart at chunk zero.
For `Mode(on)`, repeat `filtering(on)` to complete the global mode change
without sending a duplicate enable. Discard the handle on firmware
replacement after draining or isolating DMA.

## Scheduled discovery

Build a `wire::wl::pfn::Plan` from the host's SSID filters, channel
list and scan interval. Use `Format::for_major` with the WLC major
version. Legacy numbers cannot represent 6 GHz channels. Subscribe to
`Mask::preferred`, post event buffers and, when requested, enable
firmware address randomization with `Session::scan_privacy`.
To select specific scan classes, preflight `wire::wl::scan::Address::encode`
before enabling, then call `Session::scan_address` before starting any
scan. `Address::LINUX` supplies DHD's 46 randomized bits for disconnected
and explicit host scans. Use `Scans::PREFERRED` for associated PFN scans
and `Address::from_keep_mask` for host-provided byte selections. The two
address-class bits stay fixed. Drain any outstanding command and disable
privacy on configuration failure.

Construct `device::station::pfn::Schedule` and provide its `workspace`
bytes to `Session::apply_preferred`. This sequence disables and clears
old filters, queries the timing ABI, programs network and channel lists
and enables discovery. Only a version query returning BCME_UNSUPPORTED
falls back to v2. An interrupted command remains reserved. Resume the
same operation, or call `Schedule::stop` and apply again to drain the
interrupted reply before cleanup. For split workers, use
`begin_preferred` and `finish_preferred` on the same control owner.
After firmware replacement clear old reservations with `reset_stopped`
and invalidate the schedule with `after_reset`.

`Event::preferred` decodes full BSS reports, completion status and
found or lost batches. The latter validates the entire list before
exposing records. Events lack a host scan ID. Serialize replacements
and drain stale events before accepting reports for a new request.
Association remains a separate operation.

## Wi-Fi Direct

Use one `device::station::p2p::Controller` per radio. Give it a host
selected discovery address, a caller-owned `Slot` array (empty for
discovery alone) and the maximum wait for IF and link events.
Configure AP/STA concurrency on the primary MAC via `p2p_concurrency`
while down if necessary. Bring it up and subscribe to `Mask::p2p()`.
The host arbitrates coexistence with other roles and keeps the MAC
awake for discovery. The driver rejects a second owner and concurrent
Wondertap use.

1. Bind `Controller::port` to the same control mappings, radio and
   callback throughout. Have the callback consume unrelated completions,
   synchronize event buffers, parse `Event`, and return the matching
   `wire::wl::p2p::Signal` if present. `start` checks firmware support
   and AP/STA mode, programs the discovery address, activates the
   discovery BSS, queries its index and sets the probe-response privacy
   bit. Re-enter `start` to retry the current step or `stop` to unwind.
2. Publish each `Request` with `begin` and use `finish` for completion.
   After cancellation or timeout call `finish` again on the same port.
   Keep the control ring exclusive and replenish preposted event slots
   during long operations. While a request or confirming event is
   outstanding, new commands, flow creation, deep sleep and D3 are
   blocked. A rejected operation leaves the prior binding available.
3. Install discovery `Element`s before requesting a listen dwell or
   selecting `Mode::Discovery` for a `Search`. The scan uses the current
   phase's inline SSID, an unpadded channel list and firmware scan ABI
   v1 through v4. Match ESCAN_RESULT records by sync ID. Match listen
   expiry on the discovery BSS. Select the next mode explicitly.
   `Frame::parse` returns v1 through v3 management RX metadata and the
   received frame bytes. Drain old events before reusing a sync ID or
   interface address.
4. Use `Add` and await both the reply and IF event. The firmware
   provides distinct BSS and data indices. Verify the MAC mapping with
   `Verify`, then bind an ordinary session to `Binding::interface` and
   call `with_bss` with the returned BSS. Use the normal join or AP,
   key and data interfaces. The host handles provisioning. Group
   owners can set a requested, repeating or beacon-relative notice of
   absence and configure the opportunistic power-save window.
5. Drain the group's traffic, keys and flow rings before changing role
   or deleting it. Disconnect clients and wait for link down. For an
   owner, `Disable` waits for the firmware link-down indication before
   `Delete`. Use a separate BSS shutdown when `p2p_ifdis` is unsupported.
   Drop old bindings after each change. Remove every group before
   `stop`. A missing or inconsistent confirmed interface requires reset.
   After isolation and hardware reset call `after_reset` and follow
   the ordinary control and ring reset sequence.

### Group Owner negotiation

The [negotiation tests](tests/p2p/negotiation.rs) cover both roles.
`Session::wlc_version` reads the firmware interface and EPI revisions.
Use `Session::p2p_format` before starting discovery. The command uses
channel numbers below WLC 14 and chanspec thereafter. Legacy actframe
needs 1828 bytes of scratch and room for the BSS-scoped iovar in both
control mappings. Version 2 needs at most 244 bytes of scratch.

1. Require explicit agreement with the intended peer. For initiation,
   use a fresh scan ID and call `Candidate::approved` on the matching
   partial ESCAN_RESULT and approved device address. Finish discovery
   activity and drain stale notifications before transmission. The
   controller checks the BSS and latest scan ID again and consumes the
   observation on publication. For a received request, first match the
   approved address to `Incoming::parse`.
2. Prepost three event buffers, or two for the final message. Include
   space for peer frames, RX metadata, headroom and event framing.
   Select one permitted operating channel and an approved exchange
   channel. Call `Port::negotiate` with `Negotiation::Request` or
   `Response`. Drive `finish` through the WLC reply, transmit status
   and off-channel release. Continue to return `Signal::parse` results
   while waiting. Early matching peer replies are available through
   `incoming`. Route later replies from the normal event loop.
3. To accept a successful response, submit `Negotiation::Confirmation`
   and call `finish`. Use `agreement(None)` for the initiator or
   `agreement(Some(confirmation))` on the responding side. An agreed
   group provides the owner's SSID and channel, role, peer interface
   and a matching `add` request. Provision separately before traffic.
4. After refusal, timeout or host withdrawal use `cancel_negotiation`.
   If changing, resume `finish` to reclaim the pending transaction.
   The driver shortens a held dwell with `actframe_abort` on early
   reply, failed unicast or explicit cancellation. The firmware events
   do not guarantee a packet ID. Keep discovery exclusive through the
   release event, including across cancellation and rejected aborts.
   Reset and isolate a radio that never releases the channel.

Only new groups using the push-button method selector and one
host-approved 20 MHz channel in 2.4 or 5 GHz are supported. The host
supplies consent, identities, availability and regulatory policy. RX
versions 1 and 2 lack the destination and BSSID available on v3.

## Wi-Fi Aware

Use `wire::wl::nan::Batch::new` for a sequence of commands in one
direction. Prepare `Batch::bytes` scratch bytes and
`Batch::response_bytes` response bytes. `Session::begin_nan` publishes
one batch over the primary control channel. Reserve that channel until
`finish_nan` has consumed the reply. Retry the same exchange after
cancellation while `Exchange::pending` is true. An inner firmware error
reports the zero-based index, command ID and signed 32-bit status in
`Fault::Nan`. Earlier commands may have run. After a firmware restart
discard old operations and rebuild the module and subscriptions.

1. Post event buffers. Add `Mask::nan` and `Kind::IF` to WLC event
   subscriptions. Call `Command::Init(true)` before querying `Version`,
   `Capabilities`, `Control`, `Control2` and the current `Events` mask.
   Use `Capabilities::permits` for per-command limits. Track live counts
   separately.
2. Preserve required control bits and enable reasons in the NAN mask.
   Set the host's management address, cluster and election values as
   required, then issue `Enable(true)`. Dispatch `Event::nan` even while
   waiting for control replies. A start event confirms cluster state.
3. Use `Service` for publication and subscription, `FollowUp` for peer
   messages, and `Suspend` and `Cancel` for service lifetime. Match
   transmit completions by token. Discovery results borrow the event
   DMA bytes through their last attribute and descriptor.
4. For open unicast, use `create_interface` with `Role::Nan` and wait
   for matching IF confirmation. `Open` and `Respond` use GET_VAR.
   Inspect the incoming peer, role, security mode and status before
   responding. Wait for a successful path confirmation before creating
   data flow rings on the returned interface. Drain traffic and delete
   flows before `Close` and interface removal. Disable cluster activity
   before `Init(false)`.

The host supplies service hashes, instance IDs, channel and coexistence
policy and fresh local addresses. It decides which requests to accept
and when to rotate identities. Secure data paths, pairing, ranging,
multicast paths and cryptographic key handling are outside this API.

## Fine timing measurements

Use `device::station::ftm` for one IEEE 802.11mc burst with the current
access point on the primary interface. Keep the association awake and
serialize access to the global PROXD service, including other users of
the firmware ranging engine. The driver holds off device sleep while it
owns the exchange. Keep the same queues and control DMA until release.

1. Enable `event::Kind::PROXD` in the event mask. Post buffers for both
   the burst and session notifications. Each needs `Config::event_bytes()`
   plus the 74-byte envelope and RX headroom. Both can arrive before the
   command acknowledgement.
2. Use `ftm_api` to read the WLC major and verify support with firmware.
   WLC 12 through 15 use `Api::V3` and WLC 16 and later use `V4`.
   Supply the expected BSSID, a free host slot and 2 to 31 frames.
   Hold the slot until outstanding
   events have drained. Leave the RRM, NAN and CHRE slot ranges alone.
3. Call `begin_ftm` with the available BSS scratch size and await
   `start_ftm`. Firmware must report the requested BSSID and the FTM
   responder bit in its extended capabilities. The driver checks the
   channel and association again before starting. Preserve the command
   and all event payloads when a wait is interrupted.
4. Decode `ftm::Notice` from WLC events. Deliver early events in order
   via `observe_ftm` once startup succeeds. Keep the DMA backing each
   borrowed notice alive. Firmware can supply an inline average or an
   average followed by detailed samples. Time is in picoseconds. The
   summary retains the raw distance in 1/256 metre units.
5. Call `close_ftm` on completion, timeout, cancellation, disconnection
   or roaming. On link loss, call `Exchange::cancel` first, even for a
   reconnect to the same BSSID or a terminal event. Discard any result
   if the link changes during close. The driver releases the engine and
   checks the current BSS before publishing a completed measurement.
   Retry an interrupted close unless `Exchange::closed` is true. On
   removal, follow the normal isolation and queue-drain procedure.

This path excludes one-way estimates, 802.11az negotiation, responder
mode, NAN ranging and off-channel peers. See the [queue tests](tests/ftm.rs)
and [report layouts](tests/ftm/protocol.rs).

## Target wake time

The `wire::wl::twt` types implement individual station agreements
through `twt` and `link:twt` iovars. These schedules control radio
service periods independently of PCIe power state.

1. On the associated station, subscribe to `Kind::TWT` using
   `event::Mask::set` and prepost event buffers. Provide space for
   firmware RX headroom, the 74-byte event envelope and trailer, and
   the largest notification. TWT setup needs another 56 bytes.
   The driver checks every posted slot before initiating a change.
   Replenish the buffers when unrelated traffic consumes them.
2. Submit `Command::Capabilities` and `Command::Range` through
   `Session::begin_twt`. Retain the returned exchange until
   `finish_twt` consumes its reply. Supply `Command::response_bytes`
   of scratch to finish. Statistics queries need 616 bytes of
   command, response and result space. Ordinary queries return the
   current capabilities and timing limits.
3. Supply limits from this association and a permitted request to
   `Command::Configure`. Durations and intervals are in microseconds.
   Equal endpoints request a fixed value. Other ranges use the
   overflow-safe midpoint. A new configuration uses the auto ID.
   To update, supply the ID from the previous successful event.
   For MLO derive `twt::Link` from a current operative link. The
   local index selects the command destination while the AP link
   ID identifies the event. Index zero uses the unscoped command.
4. Setup, update, suspend, resume and teardown return a submission
   confirmation. Retain any early `Event::twt` notification delivered
   by the command callback. Match the confirmation and reported
   operation via `Session::matches_twt` and inspect the event status
   and reason. Process unsolicited changes, such as a peer teardown,
   independently. Firmware supplies no host transaction sequence in
   these events. Serialize changes and drain stale reports before
   reusing IDs. Drop confirmations after disconnect or radio reset.
5. Read or read-and-clear `Command::Stats` for an agreement. The
   iterator validates the entire v2 array, including configuration
   IDs, before exposing a record. The model explicitly opens and
   closes service periods and counts unicast TX and RX from the DMA
   queues while a period is open.

## Multi-link stations

Probe with `Session::mlo_capabilities`. A zero maximum or unsupported
firmware means the ordinary station path applies. For an EHT-capable
station, use `Capabilities::configuration` with the MLD's local address
and check each derived link address against other virtual interfaces.
The single-link case uses the MLD address. The host selects compatible
security, association parameters and regulatory policy.

Before `join`, select station EHT with `station_eht` and supply automatic
link configuration with `configure_mlo`. Use `Join::mld` for the AP's
MLD address when targeting one with join version 3. Retain event buffers
for `Mask::station` and use `wire::wl::mlo::Station::observe` to collect
link routes. The ordinary `event::Link` remains the association tracker.
Refresh the MLO station with `Session::mlo_status` after association,
roam or link changes. Reconfiguration can leave holes in the local
indices. The AP link IDs and local indices are distinct.

`mlo_active` reads beacon and data routing. Save the original value before
temporarily changing it with `set_mlo_active`. To leave, disconnect, drain
the link events and withdraw the configuration. Clear the station state
on disconnect and discard it entirely on reset. On a cancelled command
drain the pending response as for any other control. Re-query status after
a lost event. The status response lacks the route indices, so an unknown
route requires an event before use.

## Shared Bluetooth power

For modules requiring WBRC, initialize `combo::Coordinator` with both
radios off. One serialized owner wraps each transport's bounded startup
and shutdown in `start` and `stop`. Use `BCM4390_GAP` for the 20 ms
interlock between disabling either function and either power-up.
Complete WLAN firmware startup first, then enable and patch the Bluetooth
controller through its own UART owner. WLAN can subsequently stop while
Bluetooth remains active.

An interrupted operation can leave a radio in `Status::Recover`.
Stop that radio before any new startup. On a fatal WLAN error use
`fatal`. If Bluetooth needs a reset, quiesce its UART, power it off
and acknowledge the reset by finishing its `stop` callback before WLAN
teardown. Protect all resources until the relevant transport has stopped.
The caller retains driver-specific diagnostics and supplies the GPIO,
UART, PCIe and firmware operations. There is no process or character
device protocol in this path.

## Extended work items

Select only the desired `TxTags` offered by `Shared::extensions`.
Use the identical selection for `Arena::with_tags` and
`Device::start_extended`. These tags change the stride of every flow
ring. Plain TX items clear all padding and unused tags on each reuse.
For TCP or UDP checksums, seed the transport field with the
uncomplemented pseudo-header sum, for example by calling
`raw_ip::repair` with `Checksum::Partial`. Derive `Checksum::partial`
from the final bytes, then post this exact mapped datagram using
`transmit_checksum`. Finish IPv6 extension chains, fragmented packets
and VLAN-tagged packets in software.

For firmware advertising `host_sfhllc`, `Session::discover_offloads`
reads the `cap` iovar and records both that feature and `rco`. The
settings survive sleep. Drain a stopped device and discover them again
after firmware restart. Reserve `HostFrame::PREFIX` bytes before the
network payload. `HostFrame::prepare` fills the 802.3 header and
LLC/SNAP prefix and synchronizes the complete segment for DMA.
`transmit_llc` retains the original Ethernet II header in TXPOST and
marks the mapped bytes as a complete frame. Use `Checksum::partial` on
the network payload alone. ART keeps its QoS header in the extended
item and signals the capability without adding an Ethernet prefix.

Check RX completion status before trusting the hardware checksum
indication. `Completion::receive_kind` distinguishes an Ethernet frame
from a radiotap packet or a portion of one.

## Aggregated work items

IPC 9 firmware can offer paired RXPOST, TX completion aggregation and
RX completion aggregation independently. Start with
`Controller::aggregate_offer` and pass a subset of `modes()` to
`Device::start_aggregated` alongside the TX tags. This path requires
byte writes to TCM. Ordinary `start` and `start_extended` retain
one-packet work items. The aggregate capability never changes
descriptor strides.

A paired `post_pair` publishes two complete receive buffers at once.
Use `post` for an odd buffer. Keep the DMA ranges disjoint. Each
completion head contains up to four TX IDs or two RX records. A single
continuation can add six TX IDs or five RX records, including across
index zero. These formats require DMA indices without XOR or sequence
trailers. Firmware maxima outside those bounds leave that direction
unavailable.

Poll until empty or reschedule on budget expiry. Each call returns
one packet. `Pending` includes a head whose continuation has not
arrived. The driver validates all IDs, lengths and flow ownership
before releasing the first mapping and returns the ring slots on the
last. Drain partial batches before sleep. After shutdown,
`drain_stopped` recovers only unreported packet IDs. RX checksum
indications are normalized to the ordinary completion format.
Aggregated TX records carry a shared signed completion status and
the low byte supplies the packet fate.

## Wondertap

1. Select `TxTags::ART` and authorize the radio settings. Supply an
   enabled MAC with no conflicting active interfaces, scans or flows.
   Subscribe to `Kind::IF` and post event buffers, including one for
   rollback. Hold the radio awake. The provider blocks sleep from
   beginning a transaction through successful teardown.
2. Retain one `device::station::art::Art` with the supported
   `interface_create` version, the approved country mapping and the
   approved restore mapping. Use `Art::port` with this radio, its
   `Control` and the completion callback. Synchronize and return
   `wire::wl::art::Notice::parse` results for successful IF events.
   Forward unrelated messages normally.
3. Use `wondertap::Controller::start`. The provider sets the country,
   creates the dedicated virtual interface, matches IF identity and
   BSS index, programs the channel and BSSID filter and enables TX
   and RX. A fixed rate follows activation. Adaptive selection
   supports changing the maximum preamble live. Other live changes
   require reopening. On timeout or cancellation keep both owners and
   both DMA mappings, refill any consumed event buffers, and resume
   the transaction. An uncertain interface after a malformed reply
   requires a physical reset.
4. Use the negotiated binding, `art_key`, `create` and
   `transmit_art`. Supply a typed QoS transmit header and DMA-map
   the data body. Wait for the TX completion. On receive, match each
   completion with `art_fragment` and feed the indicated bytes to
   `wondertap::Receiver`. Enforce authorization and replay policy
   before delivery.
5. Drain all traffic and delete the flow rings. Stop the Wondertap
   controller with the same provider. Confirm removal and restoration
   of the original country before releasing the power reference.
   A definitive failure after partial teardown can be retried by
   resuming the rejected phase. After a physical reset and DMA
   isolation use `after_reset` on both owners.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Whole crate | T0 | no_std, unsafe forbidden, bare metal, wasm32, clippy and docs |
| Layouts and codecs | T3 / T1 | Thirty-one Kani harnesses, four examples and eight properties for DMA spans, cursor wrap, bank arithmetic, descriptor fields, lengths, channels, EHT feature preservation, link address derivation, scan-address masks, APF snapshot bounds, NAN masks and descriptor bounds, P2P interface notifications, absence schedules, actframe size, WLC revision fields, timing units and slot bounds, TWT arithmetic, statistics bounds, DTIM limits, signed RSSI thresholds and malformed inputs |
| Module metadata | T1 / T2 | Six tests cover erased words, malformed and truncated tuples, arbitrary binary vendor IDs, gate and selector recovery and all 44 removal points |
| Discovery and boot | T2 | Nine tests including ROM signature requirements, error reports across apertures, corruption and stalled transitions |
| Packet queues | T2 | Ten tests covering index styles, marker delays, flow transitions, invalid lengths, cookies, queue wrap, backpressure and removal with delayed DMA |
| Shared power and signals | T1 / T2 | Seven tests including cross-bank GPIO and H:4 patch download, reset ordering, interrupted callbacks, edge and level IRQs, 57-access removal and a state sequence property |
| Sleep | T2 | Eighteen tests covering independent backplane and DAR requests, failed readbacks, retained votes, stale D3 replies, in-band and external wake, Exynos GPIO, pin and interrupt mask readback, stale doorbells, cancellation, traps, D3, retained PCIe and removal |
| Control and firmware | T2 | Ten tests covering identity, regulatory updates, scans, join, AP interfaces, key slots, protocol offloads, interleaved events and cancellation |
| Signal monitoring and beacon timing | T1 / T2 | Eight tests with two properties, concurrent stations, deferred DMA across D3, sequence interruption, reapplication, optional control rejection and all 77 removal points |
| Suspend packet filter | T1 / T2 | Eight tests including a framing property check capacity, chunk boundaries, mode retry, stable data snapshots, cancellation, reset and removal at 60 points |
| Scheduled discovery | T1 / T2 | Nine tests including two properties cover timing v2/v3, query fallback, binary names, channel and RSSI filters, event framing, cancellation at each command, reboot and 45 removal points |
| Scan address | T1 / T2 | Four tests including a keep-mask property check prefix preservation, scan classes, delayed completion, rejection and cleanup |
| Wi-Fi Direct | T1 / T2 | Fifteen tests including two properties, discovery and management RX, group client and owner DMA, early and late IF, link-down ordering, setup failures, sleep exclusion, cancellation, reboot and 88 removal points |
| Group Owner negotiation | T1 / T2 | Eleven tests including two properties, both action ABIs, consent and replay checks, interrupted dwell, rejected commands, status order, client flow DMA, reset and 123 removal positions |
| Wi-Fi Aware | T1 / T2 | Nine tests including two properties, fullmac command and event DMA, service messages, NDI and bidirectional data traffic, 32-bit subcommand rejection, cancellation, reboot and 25 removal points |
| Fine timing | T1 / T2 / T3 | Thirteen tests, including reconnect cancellation, the firmware version query, two properties and 71 device removal boundaries. Kani covers host slots, event capacity and interval units. The C configuration and XTLV routines and firmware headers supplied 107,520 matching command vectors. Compiled firmware header layouts agreed with the decoder on 196,608 reports and 3,244,032 samples. |
| Target wake time | T1 / T2 | Ten tests including two properties, setup and update on distinct MLO IDs and indices, suspension, resume, early rejection, teardown, service counters from bidirectional traffic, cancellation, undersized event buffers, reboot and all 57 removal points |
| Multi-link station | T1 / T2 | Six tests including two properties cover three-link join, power, EHT flags, feature rejection, partial changes, route ordering, malformed snapshots and disconnect |
| Extended TX and RX | T1 / T2 | Nine tests cover all four strides, stale-tag prevention, TCP and UDP checksums for both IP families, host LLC/SNAP, capability parsing and malformed extensions |
| Aggregation | T1 / T2 | Nine tests for IPC negotiation, paired range publication, aggregate header bounds, mixed rings, wrap, ownership across deletion, incomplete and malformed continuations, stalled D3 and same-image restart |
| Wondertap | T2 | Twelve tests including early and late IF events, all seven setup failures for both modes, reset, cancellation, DMA audit and 451 removal positions |
| Recovery | T2 | Seven tests cover early initialization, trap DMA addressability, descriptor overlap, isolation, input ACK, outstanding TX/RX/command cancellation, post-boot reuse and loss of firmware in D3 or in-band sleep |
| Integration | T2 | PCI enumeration and BAR assignment on the Exynos root port model, 64-bit inbound translation through the port and SysMMU v9 model, D3hot with both link retention and power-off, register and DMA audits and removal sweeps at 580 legacy mailbox and 597 aggregated control-ring accesses including in-band deep sleep |
| Future placement | T1 | One Send test |

204 tests including ordinary and aggregated PCI traffic.

The PCI integration captures a direction-specific `sim::DmaPages`
snapshot after programming the ATU and page tables. The WLAN model
reads and writes the physical allocations through that route. The test
denies DMA during sleep, walks the tables again after resume and verifies
command and Ethernet traffic across ring wraps with split and host-built headers. Unmapping and flushing
the live domain prevents later translation. This tests the register and
descriptor protocols in simulation.

`brcmfmac_wasm_demo` in Wasmtime boots synthetic firmware, joins a BSS,
opens an extended flow and verifies a UDP checksum after offload and paired receive. Debug futures with `NopHal`
and zero-access providers measured 744 bytes for prepare, 720 for boot, 816 for reload,
224 for poll_synced, 264 for allow_sleep and answer_sleep, 416 for wake
and resume, 392 for suspend, 656 for version, 776 for security, 728 for
load, 672 for beacon timing and listen settings, 608 for RSSI monitoring,
680 for NAN and TWT, 864 for FTM with external BSS scratch,
600 for ART, 672 for WLC version, 696 for both the P2P format and FTM
version queries, 632 for P2P start and stop, 656 for P2P command
completion, 760 for stop and 104 and 24 for combo start and stop.
The Criterion serializer benchmark builds.
No timings recorded.

Miri ran the original 66 tests including the DMA and Wondertap removal
sweeps with four cases per property. Later Miri runs covered 109 cases
across control, data, sleep, boot and recovery, all nine scheduled scan
tests, four address privacy tests, eight packet-filter tests and all
nine NAN tests. A further pass covered 36 boot, wire, power and retained
PCI tests after the independent cold-boot vote changes. Miri also
passed all 15 Wi-Fi Direct, ten target wake time and eight station signal
and sleep tests, including the three removal sweeps. A further pass reran
the send checks and 19 Wondertap and NAN tests after sharing interface
ownership checks.

## Known gaps

The transport targets NCI with PCIe core revision 64 and newer on the
listed chip family. The older multi-domain reload workaround for
other chip families is outside this path. It advertises up to PCIe API revision 9 and uses
five common rings with one TX payload segment. Optional extended work
items support transport checksums and the v1.4 ART provider. ART
requires firmware-generated radiotap headers. Host conversion of
vendor RX status, scheduled channel hopping, other Wondertap providers,
aggregated TX submissions, host SCB, special
debug rings, Bluetooth logging and device-side firmware updates remain
outside this path. The typed station and AP paths use one selected pairwise cipher and AKM.
Advanced firmware extensions can use raw iovars. Batched GSCAN, broadcast TWT scheduling, multi-link AP, host-managed link scheduling,
persistent Wi-Fi Direct groups, service provisioning and an authenticator or supplicant in
host software are outside these helpers. The model uses test data and
does not implement a radio, APF execution, a cryptographic verifier or real firmware.
Physical power, RF performance, secure ROM behavior and firmware branch
compatibility have not been tested on hardware.
