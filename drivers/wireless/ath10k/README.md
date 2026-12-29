# halos-ath10k (`ath10k`)

Qualcomm WCN3990 integrated SNOC WLAN. The driver runs the 64-bit CE,
HTC, WMI-TLV and HTT v3 protocols. Its runtime dependencies are `hw`,
`iommu`, `qmi`, `qca-fw`, `wlan`, `eth` and the `qcom-gsi` family.

## Scope and sources

Linux sources under `drivers/net/wireless/ath/ath10k` unless indicated.

| Source | Implementation |
|---|---|
| `snoc.c`, `qmi.c`, `core.c` | `target` provides 12 CE settings, 21 routes and 12 shadow registers for WLFW. `board` selects API-2 records or a standalone blob by QMI identity. |
| `ce.c`, `ce.h`, `hw.c` | `regs` and `ce` implement descriptor rings, 35-bit addressing, DDR indices, gathers, shadow doorbells and IRQ snapshots. |
| `htc.c`, `htc.h` | `htc` establishes services and enforces the WCN3990 single-credit policy. |
| `wmi-tlv.c`, `wmi-tlv.h`, `wmi.c`, `wmi.h` | `wmi` negotiates ABI, services and host memory, encodes commands and handles events. |
| `mac.c`, `wow.c` | Virtual interfaces, peer state, MLME, keys, scan, WMM, power management, bitmap translation and preferred networks. |
| `htt.h`, `htt_tx.c`, `htt_rx.c`, `rx_desc.h` | `htt` implements 64-bit bank and RX configuration, six-fragment MSDU TX, completion accounting, v2 RX descriptors, ordered, sequential, fragmented and offloaded reception. |
| `wmi-tlv.c`, `spectral.c`, `spectral_common.h`, Qualcomm `wmi_unified_cp_stats_tlv.c`, `htt_fw_stats.c`, `htt_stats.h`, `htt_ppdu_stats.h`, `wlan_defs.h` and `pktlog_ac_fmt.h` | Counter requests and fragmented reports, peer histograms, diagnostic subscriptions, packet log, FFT and DFS notifications. |
| Qualcomm `wma_features.c` and `wmi_tlv_defs.h` | `wmi::wake::Report` handles bitmap IDs, captured packets, embedded notifications and group-key refresh metadata. |
| Qualcomm `if_snoc.c`, `wlan_hdd_driver_ops.c`, `wlan_pmo_suspend_resume.c`, `wmi_unified_pmo_tlv.c`, `wmi_unified_tlv.c`, `htc_recv.c` and `fw-api/fw/{htc.h,wmi_unified.h,wmi_tlv_defs.h}` | `wmi::offload` provides address resolution, GTK refresh, keep-alive, multicast, hardware and wake filters. Wireless sleep handles HTC refusal, initial wake and D0 firmware variants. |
| Qualcomm `qcacld-3.0/core/dp/htt`, `txrx/ol_txrx_ipa.c`, `ipa/core/src/wlan_ipa_core.c`, `ce_service.c` and `fw-api/fw/{htt,wdi_ipa}.h` | `wdi` drives 64-bit WDI2, including the second receive ring, CE5, vdev steering, statistics and quotas. |
| Qualcomm `qca-wifi-host-cmn/wmi/src/wmi_unified_nan_tlv.c`, `qcacld-3.0/components/nan/core/src/nan_main.c`, `fw-api/fw/{wlan_nan_msg.h,wlan_nan_msg_common_v2.h,wmi_services.h,wmi_tlv_defs.h}` and Android `legacy/qcwcn/wifi_hal/nan_{req,ind,rsp}.cpp` | `wmi::nan` handles autonomous Wi-Fi Aware discovery. `wmi::ndp` establishes and releases an in-band data path. |
| Qualcomm `drivers/staging/qca-wifi-host-cmn/hif/src/ce/ce_assignment.h` and `drivers/staging/fw-api/fw/wmi_unified.h` | Adrastea host resources, extension service segments and key, peer and virtual interface confirmations. |

The ICNSS2 transport follows Qualcomm
`qca-wifi-host-cmn/hif/src/ce/{ce_main.c,ce_service_legacy.c,ce_internal.h}`,
`qdf/linux/src/i_qdf_nbuf.h`, `qcacld-3.0/core/dp/htt/{htt.c,htt_h2t.c,htt_internal.h,htt_tx.c,rx_desc.h}`,
`core/dp/ol/inc/{cfg_legacy_dp.h,ol_htt_tx_api.h}`,
`qca-wifi-host-cmn/htc/htc_send.c`, `core/dp/txrx/ol_tx_ll_fastpath.c`
and `fw-api/fw/{htc_services.h,htt.h,wmi_services.h,wmi_unified.h}`.

The companion `ath10k-model` walks actual DMA rings on the simulation
bus. Its default mode loops payloads back. `ModelConfig::firmware()`
runs a synthetic firmware peer including resource and command checks,
HTT DMA, WDI2 transfers, interface management and sleep.

## Select the transport ABI

Use `Profile::Ath10k` for the upstream SNOC protocol. This remains the
default for `target::configuration()`, `Controller::new`, `htt::Data::new`
and `htt::Layout::bytes`.

For 64-bit ICNSS2 Adrastea firmware with the HeliumPlus descriptor,
choose `Profile::ADRASTEA` or supply `Profile::Adrastea` with the desired
steering, indication limit and extended status settings. Keep that
profile fixed across all of the following calls.

* Pass `profile.configuration()` to WLFW, including the WDI service on
  CE5. Use `Config::ADRASTEA` for host queue sizes, with 128 CE2 entries.
* Call `Controller::with_profile` and `htt::Data::with_profile`.
  Size the receive allocation with `cfg.rx.bytes_for(profile)` where
  `cfg` is the HTT configuration. Slots are 2,112 bytes each. A normal
  packet starts at byte 552, leaving 1,560 bytes before any continuation.
  Compact offload retains its seven-byte prefix. The shared WDI2 mapping
  covers the entire posted pool.
* Start the controller as usual. It posts CE destination indices through
  the second bank of shadow registers. It connects HTT on CE1, CE9 and
  CE10, even with steering disabled. Each accepts only its assigned EID.
  The fragment bank message takes 52 bytes. Before arming RX, HTT 3.31
  or newer receives RFS_CONFIG. The default disables steering and allows
  32 records per ordered indication. Steering requires firmware reorder.
  Limits of 4 through 32 are representable. The reference recommends
  powers of two of at least 8. No PHY readings are reported when extended
  status is off. Enable extended status for the packet-log layout.
* Use `Packet::prefetch_for(profile)` when planning the first DMA mapping.
  TXCOMPACT downloads up to 64 bytes without word padding.
  `Data::transmit_ethernet` accepts the Ethernet header copied before
  mapping, and programs the matching HTT subtype, CE packet type, header
  offset and classification bit. Use `Data::transmit` with CE classification
  disabled. Keep data and extension descriptors pinned through completion.
* For TX_FRM, older targets count the entire download in the HTC length
  field. If firmware advertises service 176, INIT selects flag1 bit 19
  and TX_FRM excludes the eight-byte HTC header like other HTT commands.
  `Controller::start_wmi` applies this choice upon each successful READY.
  Standalone HTC owners can use `Htc::set_uniform_htt_length` after
  negotiating the same option.

The host supplies firmware with the negotiated SNOC WMI-TLV services and
selects the ABI. The controller rejects mismatched receive profiles before
publishing descriptors. A version failure or a refused endpoint requires
isolation before reclaiming the queues.

## Integration and ownership

1. Establish subsystem power and the WLFW session. For host-provided
   board data use `board::Identity::select` with caller-provided files.
   Supply `profile.configuration()` to the WLFW client for mission mode.
   `tests/stack.rs` demonstrates the ordering with `qcom-icnss`.
2. Map the SNOC register window. Allocate disjoint, persistent DMA
   regions within the 35-bit bus mask. Supply `ce::Buffers` in
   `Engine::ALL` order with `Depths::bytes` per pipe, aligned to eight
   bytes. Provide `target::INDEX_BYTES` of coherent DDR index storage.
   CE4 is polled. CE5 and CE8 are reserved for accelerator traffic,
   CE6 for firmware and CE7 for diagnostics.
3. Allocate the HTT extension bank, RX pool and coherent allocation
   index per `htt::Buffers` and `htt::Config`. Set reordering according
   to firmware capabilities. For a staged startup, inspect SERVICE_READY
   through `wmi::Advertisement` before selecting the HTT layout.
   Supply a mapped host memory arena in `wmi::Firmware`. Its required
   size depends on the firmware requests. Use low addresses unless the
   target advertises extended addressing. Each host memory request
   receives one contiguous device-visible extent. The contiguous flag
   works with both explicit counts and firmware table sizes.
4. Construct `Controller` and provide separate `target::FRAME` receive
   and transmit workspaces. `start` configures CE, negotiates HTC,
   waits for WMI resources, initializes them and establishes HTT.
   The controller checks the CE descriptor and staging areas, DDR
   indices, WMI arena, HTT bank, receive pool and allocation word for
   address collisions. A cancelled startup can continue with the same
   owners, addresses and parameters. Keep these reservations exclusive
   until isolation even after failed startup. Payload submission and WDI2
   binding reject aliases of the retained areas. The host must prevent
   overlapping physical backing across disjoint IOVAs. For a static SMMU
   plan, install `iommu::lease::Lease` first and use `Lease::remap` with
   the physical DMA allocations. Keep every mapping live through the
   last command, completion or reset.
5. Keep one `wmi::Management` from `Firmware::management` per session.
   Serialize all controls. `issue` submits one command and waits for
   its matching confirmation where applicable. `submit` offers the
   synchronous path. Use `pending` and `finish` across cancellation.
   Commands with no response are ordered by the WMI endpoint. Use an
   echo as an explicit barrier. `observe` handles a frame from direct
   controller polling. The manager's own `poll` and control callbacks
   already perform this bookkeeping.
6. For station operation, program the domain and allowed channels,
   create an interface, scan, add the peer, start its channel, associate
   and activate the BSS. The host MLME supplies negotiated parameters,
   security material and regulatory limits. AP mode additionally accepts
   beacon and probe response templates. `tests/management.rs` exercises
   both paths. Key submission clears its command scratch immediately.
   CE3 staging remains mapped through a returned target credit or
   isolation, accounting for the early CE3 read-index update.
7. Deliver [`Rx::Htt`](src/htc.rs) frames to `htt::Data::process` during
   polling and control callbacks. Respect `tx_enabled`, host peer and
   per-TID restrictions. Synchronize TX payloads before submission. Pin
   them through HTT or WMI completion. A CE completion alone only
   releases the transport descriptor. Copy retained RX payloads during
   the callback. The receive ring is replenished on delivery.
8. Take per-line IRQ snapshots via `irq_handle` and pass them to
   `on_irq`. Reacquire the handle after `after_reset`. Earlier captures
   are ignored. A shared parent can use `take_owned` with a mask of the
   host's enabled CE lines. Configuration and quiesce read back each
   interrupt mask. A failed write requires recovery before unmasking
   the parent. The IRQ handle drains posted acknowledgements and returns
   the remaining bitmap for other owners. Service ready queues with a
   host budget. On engine failure, mask host interrupts, stop the remote
   and isolate its DMA. A latched all-ones read produces `Error::Gone`.
   On an ICNSS early-crash or fatal indication, exclude further interrupts
   and call `Controller::removed`. This stops submissions and quiesce
   attempts without touching the inaccessible register window. Retain
   every DMA buffer until the remote is isolated.
   With `Config::sleeps`, as for ICNSS2, the target may sleep whenever no CE
   interrupt is pending, and an access to a CE register then faults the bus.
   The driver touches them only in `take_irq` after `configure`. Do not call
   `pending` or `take_owned`, and mask the external interrupts for `quiesce`,
   which leaves the CE masks as they are.
9. Drain data and management statuses and stop any active scan before
   suspend. Configure wake triggers, filters or networks and select
   `Sleep::Wireless`. With the parent masked and synchronized and
   the bus active, call `Controller::wake_pending`. This clears the CE2
   suspend interrupt and checks the descriptor, pending vector and
   previously consumed wake notifications without consuming a fresh
   event. Resume immediately on `true`, or enable CE2 as the
   level-sensitive host wake source. Retain the SNOC link, CE mappings
   and power votes through suspend. WLFW power save is a separate
   optional extension. If used, request it after the handshake and
   release it before disarming the wake route and resuming the target.
10. For shutdown, optionally use `Sleep::Target(true)`, call `quiesce`,
    switch WLAN mode off and isolate. Call `after_reset` on controller,
    firmware, HTT and management owners. The last two report outstanding
    payload IDs. Return mappings with `into_buffer` or `into_buffers`.
    A staged startup, WMI management owner, HTT and WDI binding and IRQ
    snapshot are tied to the controller's reset count and exclusive
    read-index table. Do not mix address spaces or use an old object with
    a new controller that reuses both. The caller still matches raw
    `observe` or `process` events to their originating session.
11. On a WLFW restart indication, exclude external interrupts, quiesce
    the copy engines if accessible and send `restart_ack`. Retain all
    mappings and power grants until isolation. After `after_reset`,
    complete any SMMU invalidations, start a fresh WLFW connection,
    restore power and grants and use `start` with the new session.
    Reestablish all virtual interfaces and keys.

## Wi-Fi Aware

Use [`Management::nan`](src/wmi/nan/state.rs) to construct a request and
`Management::issue` to submit it. Query `Operation::Capabilities` for
firmware limits, enable the engine with the host's approved cluster
range and bands, then register finite subscriptions or publications.
Subscriptions are passive. Publishers reply to requests by unicast and
do not automatically accept data connections. Publication and
subscription IDs have independent namespaces. Check the original
session, service and peer for each match. Firmware can withdraw handles
and matches during sleep. Enable `Triggers::NAN` to receive embedded
discovery notices on the normal wake path.

[The data path example](tests/management/path.rs) uses the following
sequence with the NAN and NAN data services enabled.

1. Create a `Role::NanData` interface (NDI). Add its own address as a
   default peer, start on an approved channel with an empty SSID and
   bring it up with its own BSSID and AID zero.
2. After a known peer agrees to connect, supply the current subscription
   handle, matched instance and discovery address to `Management::initiate`.
   Only the latest live in-band match can be used. The controller rechecks
   that match on submission. A successful command allocates a path ID.
3. When the initiator indication supplies a data address in
   `Management::path`, add that peer with `Kind::NanData`. Wait for
   positive confirmation and the HTT peer mapping. Check `tx_enabled`
   and `data_peer` before submitting Ethernet frames. Process HTT
   completions as usual. A service timeout does not tear down an
   established connection.
4. Drain traffic and issue `Management::end_path`. Both firmware ACK
   and end indication are required. For a peer disconnect, the matching
   end indication suffices. Drain any remaining completions, remove the
   data peer, bring the NDI down, remove the self peer, stop and delete
   the interface. Cancel services or disable discovery when finished.

This path requires the autonomous NAN discovery ABI. Targets requiring
a separate host-owned discovery vdev are rejected. The initiator
supports one open path per NDI, with firmware-selected scheduling and
no responder negotiation, pairing, authentication or encryption. The
host supplies peer approval, IP configuration and application security.

## Regulatory commands and station roaming

Use [`Request::Regulatory`](src/wmi/regulatory/mod.rs) for cellular
coexistence, country discovery, country selection and SAR limits.
A discovery event reports a suggestion from a received beacon. A
country change is asynchronous. Wait for the requested PHY and a
successful status, collect both bands and any FCC per-channel records,
then intersect those rules with host policy before programming the
scan list or bringing up a BSS. Stop discovery before deleting its
vdev. The host supplies approved SAR profiles, power values in half-dBm
or SAR 2.0 table indices. Check target capabilities before selecting a
SAR protocol. Only SAR 2.0 has a commit confirmation. `Query` delivers
effective limits through the event callback.

Use [`Request::Roam`](src/wmi/roam/mod.rs) on an associated station.
Configure eligible channels, network, filters, scan timers and thresholds
before enabling a periodic or signal-triggered scan plan. Use absolute
dBm where `Feature::Dbm` is set and firmware-relative levels otherwise.
Solicited channel reports and scan statistics share the management
completion owner. The channel cache also arrives unsolicited at
disconnect. Optional mode confirmation leaves a pending operation until
a matching extended roam notification. Stop the plan before `Down`.
RSSI monitors, neighbor report requests and BSS transition configuration
are independent. Firmware performs discovery. The host selects the AP
and performs any association and key changes.

## Firmware sleep services

[`wmi::offload::Operation`](src/wmi/offload/mod.rs) selects per-vdev
services. Apply them through `Request::Offload`. The address table holds
two IPv4 entries and up to 16 IPv6 neighbor tuples. Each family replaces
its previous table. For multicast, select single entries or a list of up
to 240 addresses. Beacon changes, action categories, router advertisement
thresholds and hardware filtering are independent. Use the full four-word
`Operation::Wake` for firmware supporting extended wake events.

The caller supplies negotiated GTK session material. After a successful
association, enable refresh, order the requests with `Request::Echo` and
enter sleep. `Sleep::Wireless` keeps the link active with no extra flags.
For system sleep use `Sleep::Policy` with `pause_interface: false` and
`WowFlags::SYSTEM`. Add `HTC_WAKE` to request explicit HTC wake or
supply DTIM options when supported.
`Sleep::D0` requires its own advertised service and disable acknowledgement.
A refused suspend returns the reason and restores the running state.
Suspend delivers old CE2 notifications before requesting sleep. A
continuously refilling queue returns `Invalid::Busy` without posting.
While `Suspending` or `Resuming` the sleep owner has exclusive use of
the transport. After cancellation continue the same operation to receive
the outstanding reply. Ordinary polling or sending would risk losing
an untagged acknowledgement, so both return `Invalid::State` during
that interval. Initial HTC or WMI wake events and detailed WoW reports
received after publication are retained across cancellation and observer
errors until a fresh suspend or reset. During the handoff `Error::Gone`
from either hardware or the observer puts the controller in `Removed`.
Keep DMA pinned until isolation.

[`wmi::wake::Report::parse`](src/wmi/wake/report.rs) takes the original
`Rx::Wmi` bytes of a `WOW_WAKEUP_HOST` in the handoff callback. Copy any
needed packet or nested event before returning. The decoder strips
alignment padding using the captured packet's length prefix, checks
embedded event tags against the wake reason and verifies any repeated
vdev. It handles data and management frame prefixes, bitmap matches,
roaming, signal thresholds, peer kickout, channel switch, preferred
network scan completion, disconnect and GTK refresh status. Unknown
reasons retain their fixed summary. The four-word format permits a
global wake. Extended reports require a local vdev.

The driver records the fixed wake acknowledgement independently of
the optional details. If decoding them fails after resume was posted,
retry `resume` to finish draining without sending a duplicate command.
Treat any pre-suspend report from the CE2 flush as an older notification.
After wake use `Gtk::Status` and check `Port::refresh` and `rekey_failed`.
The driver retains counters and flags. Clear receive scratch after processing
the optional key-bearing status extension. Disable refresh before leaving
the BSS. Direct encoders leave command scratch clearing to the caller.

## Firmware status and on-channel measurements

Use `Request::Statistics` or `PeerActivity` and collect all corresponding
events through the regular poll path. These commands are asynchronous
and omit a transaction ID, so serialize related queries. Use the final
page indicator if available. Tables and variable histogram extents are
validated before the first record is exposed. The `Topics` event
advertises firmware diagnostic IDs. Select the desired subset with
`Subscribe`. Use `PacketLog` with a negotiated HTC log endpoint or
`HttLog` on firmware that delivers logs through HTT. Choose the target
packet header with `wmi::diag::Layout`.

`Data::statistics` sends a counter query on CE4. Retain a unique cookie
until all reports for the query finish. `htt::stats::Collector` can
assemble one counter or extended family across interleaved pages.
Use HTT 3.36 or newer for extended counters and 3.42 or newer for PPDU
telemetry. Consume unsolicited events with the usual `Report::Notice`
callback. Payloads are borrowed for that callback only.

For spectral sampling, start a vdev on an authorized channel and send
the four operations returned by `wmi::spectral::Config::sequence` in
order. `Management::spectral` tracks publication, including across
cancellation. Use an echo to order changes. The reservation persists
until `Operation::Disable`, which must precede a retune, stop or system
suspend. `Event::Phy` provides clocked reports, FFT bins, chain noise
and an optional Linux packed sample encoder. Forward DFS indications to
the host channel manager.

## Passive reception and TX metadata

Use `Role::Monitor`, `Start::monitor` on an authorized channel, then
`Up` with the local interface address and zero association ID. This
role can share the station MAC. The management owner never enables TX
for a monitor. Keep normal data submission subject to `tx_enabled`.
Select `Format::Raw` during initialization for intact MAC frames.
`htt::radio::Stream` tracks PPDU boundaries and decodes legacy, HT
and VHT rates. Use one stream per ordered source and pass each
delivery to `observe` exactly once. `Received::radiotap` emits
validated raw frames with the original FCS. Failed or decapsulated
traffic exposes no raw monitor payload. The timestamp is the low
32-bit PPDU end time. Supply an updated noise floor when available.

`htt::completion::Completions` validates retries, timestamps, ACK
RSSI, TSF and PHY extension lengths before releasing tags. Read
`details` on a decoded event before passing it to `Data::process` if
extended per-ID information is needed.

## External Wi-Fi acceleration

With firmware reorder and HTT 3.17 or newer, use [`wdi::Offload`](src/wdi/mod.rs).
The [integration test](tests/wdi/ipa.rs) connects the WLAN host, both
real IPA external endpoints and GSI channels.

1. Use `wdi::Config::layout` with the negotiated HTT ring depth. Allocate
   TX completion, CE5, RX ready, RX2 return, coherent index and shared
   TX pool mappings. Align GSI rings to their byte sizes. The TX IDs
   must be disjoint from the host bank. With the supplied WMI INIT,
   use the standard `Config::LINUX` partition at 3,000 and keep host IDs
   below it. Firmware falls back to this partition even when it supports
   the larger space at 8,192 (see `fw-api/fw/htt_common.h`).
   Use `prepare_for` with the running
   controller and data owner before DMA. The separate `prepare` entry
   point requires the caller to check those owners until `bind`.
2. Map the shared TX pool and `Data::receive_slots` at identical IOVAs
   in both domains. Translate rings and writebacks individually with
   `Aliases` or use `Resources::shared`. Map the native CE5 producer
   word in the IPA domain. `Resources::peers` validates both directions.
   `Offload::ipa_plan` builds `iommu::lease::Mapping` entries from the
   installed WLAN translations and physical WMAC base. Reserve one slot
   per IPA page for fragmented backing, or eight for contiguous backing.
   It requires disjoint physical and IPA pages, matching offsets and a
   WLAN granule at least as large as the IPA granule. Authorize each
   entire page including neighboring bytes. Activate an `iommu::lease::Lease`
   with the resulting slice and retain it through teardown.
3. Configure IPA TX as a consumer. `wdi::wire::tx_header` constructs
   the 28-byte fragment, interface and Ethernet header. Use a
   little-endian packet length at byte zero with 14 additional bytes.
   The RX producer uses Ethernet II. IPA supplies the metadata register.
4. Connect both external endpoints. Map their GSI transfer doorbells
   in the WLAN aperture. `DoorbellPlan::new` constructs the reverse
   mappings for one or two physical GSI pages. Pass `bells()` only after
   the WLAN lease is active. `bind` programs CE5 and sends the HTT resource
   block. Start both external channels, `enable` firmware and select
   each active interface with `wmi::Request::Ipa`. Forward side traffic
   during waits to `Management::observe` and the normal dispatcher.
   `Offload::finish` resumes a pending operation. HTT 3.32 adds sharing
   counters, byte quotas and unsolicited threshold reports.
5. Deselect steering before bringing down a vdev. `pause` stops new RX
   traffic before suspending TX. Stop or suspend GSI after the firmware
   confirms both operations. For target sleep retain the reservation,
   restore GSI before calling `enable` and keep the HTT pool pinned.
   For teardown or faults, isolate both masters before `after_reset` or
   releasing mappings. A firmware pause alone retains DMA ownership.
   Release the GSI, IPA and WLAN mappings in reverse order. If an
   invalidation is interrupted, retain the lease and finish its pending
   flush before reusing memory. The [two-stream test](tests/wdi/mapping.rs)
   uses two attached SMMUv2 contexts on the same simulated bus.
   `qcom_ipa::smmu::Bank::lease` checks the expanded mappings against
   the IPA streaming pool before either peer can issue DMA. The test
   covers a one-byte collision at every mapped range end and routes
   firmware doorbell writes through the WLAN tables. It reads a received
   packet through the IPA tables, including read-only access checks and
   post-release faults.

## Verification

| Component | Tier | Coverage |
|---|---|---|
| Whole crate | T0 | no_std, forbidden unsafe code, clippy, bare metal, wasm32 and docs |
| CE, HTT and WMI arithmetic | T3 | Twenty-seven Kani harnesses for steering bounds and geometry, compact CE attributes, mapping overlap, GSI word translation, addresses, descriptor round trips, queue indexing, aggregation, prefetch, completion bounds, table requests, bitmap translation, scan identity, WDI geometry, quota encoding, response framing, beacon masks, solicited-node derivation, packed counter bounds, SAR selectors, signal thresholds, WoW packet bounds, discovery field lengths, handle indices, service command size and NDP end record bounds |
| Wire and board formats | T1 | Twenty tests including twelve properties, explicit geometry, padded wake data and embedded event comparisons |
| CE and HTC | T2 | Thirteen tests for queue wrapping, route checks, credits, interrupt ownership, delayed command release, timeouts and faults |
| ICNSS2 Adrastea | T1, T2 | [Thirteen tests](tests/adrastea.rs) including two properties, exact CE and HTT fields, TX length negotiation across firmware replacement, steering and endpoint failures, receive geometry, offload, stale status, cancelled setup and WDI2 recycling |
| HTT | T2 | Seventeen tests for bank and ring setup, TX gather, completion ownership, RX formats, wraparound, aggregate errors and invalid addresses |
| Firmware and MLME | T2 | Thirty-eight tests for handoff ownership, CE2 wake before and after ACK, stale wake reports and suspend replies, observer errors, removal during sleep transitions, service negotiation, host memory sizing, cancellation, ordinary station and AP operation, key completion, passive monitor operation, management frames, flow control, power-offload policy and sleep |
| Wi-Fi Aware | T2 | Seventeen tests including five properties, active and wake event comparisons, peer acceptance and refusal, Ethernet traffic over HTT, cancelled and reordered teardown and removal at all 350 accesses |
| Regulatory and roaming | T2 | Sixteen tests including two properties for discovery, coexistence, SAR, channel rules, solicited replies, RSSI, candidate tables and handoff to host policy |
| Telemetry | T2 | Sixteen tests including two properties for counter paging, nested lengths, queue delivery, subscriptions, HTT fragments, packet logs, DFS and spectral samples |
| DMA and IRQ ownership | T2 | Eleven tests including interrupted startup, IRQ demultiplexing, mask readback, stale owners, queued faults across reset, crash isolation and removal at all 11 interrupt accesses |
| WDI2 | T2 | Eighteen tests including two properties, IOVA alias checks, cancellation, wraparound, quotas, dual IPA endpoints, independent SMMUv2 tables, fragmented backing, DMA audit and removal at all 283 accesses |
| End to end | T2 | Five ICNSS handoff tests including mapped restart, three receive engines and wake, and five audit tests, with removal at all 245 transport, 278 upstream and 287 Adrastea full-stack MMIO accesses |
| Future placement | T1 | One Send test |

The mapped restart test programs an SMMU v2 domain, captures device
translations into `sim::DmaPages` and runs the SNOC model's DMA against
physical allocations. It verifies WLAN commands, TX, RX, an interrupted
packet, WLFW restart and new service handoff, stale IRQ rejection,
system sleep with a retained link, CE2 wake without extra QMI messages
and traffic after wake. The test withdraws and reinstalls the mappings
and checks both DMA traces and the mock platform's held resources.
[Replacement during TX](tests/stack/link.rs) restarts the GLINK
transport under a running WLFW service without a shutdown notice.
After rediscovery at the same address, the host rejects stale state
and retains the old packet and memory assignments until isolation.
New WLFW handshakes restore traffic through the same SMMU tables,
CE rings and mapped buffers.

The `ath10k_wasm_demo` example runs synthetic startup, scan, cancel,
echo, WDI2 activation, counters and pause, wireless wake and shutdown under Wasmtime. Debug futures measured
on x86-64 with `NopHal` were 816 bytes for start, 544 for start_htc,
696 for start_wmi and start_htt, 280 for drain, 904 for issue,
608 for finish, 584 for suspend and 504 for resume. WDI2 futures were
624 bytes for bind, 848 for enable and pause, 672 for issue and 536 for
finish. Criterion CE source,
HTT bank and completion benchmarks compile. No timings recorded.
All 190 tests passed natively. A prior Miri run passed 134 tests
with four cases per property. A further 59 Miri cases covered wake,
ownership, transport and mapped restart. Focused Miri runs passed
16 sleep, wake report and mapped restart cases and all 17 Wi-Fi Aware
cases with four cases per property, including the entire 350-access
data path removal sweep. The 13 Adrastea ABI tests and the three-engine
mapped restart test also passed Miri with four cases per property.
The WDI2, transport and full-stack removal sweeps run natively.

## Known gaps

The host provides remote firmware boot and authentication, regulatory
and SAR policy, packet queues, MLME, key negotiation, multicast
management decryption, network stack integration, physical memory,
domain attachment, DMA routing and isolation. The implementation targets the SNOC TLV ABI. PCIe, USB and
SDIO ath10k transports, legacy WMI dialects, factory
test, agile spectral capture, autonomous credential handoff, target-specific
debug dictionaries and DSRC power extensions are outside this crate. Unknown WMI
and HTT messages are available for host processing. The model checks
wire and ownership behavior with synthetic traffic. RF and physical
device behavior have not been tested.
