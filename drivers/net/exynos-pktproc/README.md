# Samsung CPIF packet processor

`halos-exynos-pktproc` drives the modem packet processor queues described
by `radio/samsung/s5400/link_{rx,tx}_pktproc.{c,h}`. The network interface
is a set of channel-addressed raw IP datagrams. The packed descriptors
and queue records live in `cpif::pktproc`.

## Integration

1. Supply the shared memory window and its modem-visible base. Give each
   direction disjoint regions for information, descriptors and data slots.
   `Config::layout` checks bounds, queue counts, compressed 36-bit bases,
   and space for every slot and descriptor. Use coherent or uncached
   mappings for queue cursor words shared across processors.
2. Call `prepare` with the peer quiescent, before it reads the queue
   counts. On INIT_START call `arm` to publish downlink offers before
   PIF_INIT_DONE. The peer writes its uplink end-bit policy and quota.
   Call `start` on PHONE_START after checking CP capabilities. A
   single-stage peer can call `start` directly after negotiation. An
   invalid quota preserves the current handoff state for retry.
3. Use `port` as an `ipc::Datagram` endpoint. The address is a PDP
   channel ID. On a multi-queue receive interface the owner selects the
   queue indicated by the interrupt. Drain the queue, then re-enable
   its interrupt. The host owns MSI allocation and power management.
4. Send `notification` to the CPIF IPC owner after one or more uplink
   publications. This is the same SEND_RAW flag used by the legacy
   queues. Call `notified` only once that owner has accepted the request.
   Check `tx_pending` before entering a low-power link state.
5. Quiesce peer DMA before `stop` and `into_buffer`. After link loss
   use the PCIe or CPIF owner's reset indication. Ordinary RAM retains
   its contents through a disconnect. Prepare a fresh generation and
   clear any active aggregate state before restarting.

## Interrupt handoff

Both `Controller` and `pages::Paged` support `irq_handle` once armed.
For exclusive queues reserve one independent MSI at the firmware-selected
vector in each root bank. Pass their `hw::MsiMsg` values in queue order.
The ordinary CPIF message and status vectors stay separate. Acknowledge
a bank with the root-port handler and pass each captured message to
`IrqHandle::take_irq`. With shared interrupts, pass an empty vector
slice and call `IrqHandle::shared` with the CPIF flags. SEND_RAW can
also refer to the legacy raw queue. Leave those flags available to CPIF.

Retain the mask until the worker has processed the snapshot. Once
started, `on_irq` reports a bit per ready queue. It observes the signalled
cursors without consuming packets. Keep scheduled work across a budget
limit. After draining, unmask and call `on_irq` once more with the same
snapshot to catch arrivals during the masked interval. Synchronize
handlers and retire all snapshots before relinquishing the mappings.
A new generation rejects stale snapshots. The [split-bank test](tests/irq.rs)
uses four receive queues on an Exynos PCIe root port alongside a conventional
MSI range.

## Data paths

Downlink v1 uses one modem-managed ring. V2 supports up to four
modem-managed or AP-posted queues. In socket mode the driver checks
that the returned address matches the exact offered slot and front
padding. In ring mode the entire payload must fit within the queue's
region. Both modes check channel, length and cursor movement before
exposing a `View` or copying bytes. A short destination preserves the
entry. `discard` recycles a malformed completion without using its
address. The receive segment is valid only until the owner releases
the slot.

`split_port` reconstructs individual TCP or UDP packets from a hardware
aggregate using `raw-ip`. Keep one `Splitter` and its header buffer per
queue. The first segment must carry successful hardware checksums and
each continuation must be the next completion on the same channel and
queue in this generation. A non-wrapping sequence counts consumed and
discarded slots, so even skipping a full lap cannot reconnect a stale
header. Fixed-window and paged queues apply the same check before
copying. A `Port` reports its generation through `ipc::Datagram`. Reconstructed
packets receive updated lengths, checksums, IPv4 identifiers and TCP
sequence numbers. Discarding a malformed aggregate requires resetting
its splitter.

Uplink supports one normal queue or a pair with optional pure TCP ACK
steering. `stage` copies into a fixed shared slot. `tx_slot` and
`stage_slot` support caller-filled slots by bus segment. `publish`
commits the group under the negotiated quota, with the final bit set
by the host or left to the modem. When negotiated, the 76-byte CP
trailer is included in the reported size and cleared before release.

## Dynamic receive pages

`pages::Paged` implements the PCIe SysMMU path in
`link_device_pcie_iommu.c`. Allocate only the fixed prefix through
the end of the descriptors. Reserve the following IOVA aperture for
packet pages. Pass a receive-only `Config` to `Storage::new` and
`Paged::new`. Use `Config::uplink_window` to run the ordinary uplink
over a separately mapped subwindow.

1. Use `Downlink::for_pages` with the domain's minimum page size,
   front padding, aligned stack tailroom and page fragment cache size.
   It rounds the slot stride up to a power of two, retains one empty
   slot plus the fragment margin and trims any partial posting units.
   A caller with precomputed values can provide the fields directly.
   `Storage` reports the
   control prefix length, mapping unit and number of table entries.
   On a shared CPIF domain use the already installed static mapping
   owner's `active_domain` until all receive pages are retired.
2. Call `prepare` and inspect `space`. It returns the largest contiguous
   whole-page run that fits without crossing the ring end or overwriting
   a live mapping. Supply an exclusive physical segment with `post`.
   The caller handles synchronization for these external payloads.
   The driver synchronizes descriptors and publishes the fore cursor
   only after the page is visible through the domain.
3. Apply every pending invalidation with `flush`, or submit `pending`
   on the host's invalidation queue and confirm with `applied`. A failed
   or cancelled flush retains the exact record. Resume it after channel
   recovery. Do not reissue a successful page-table operation.
4. After posting one or more runs to every queue call `arm` and `start`
   at the normal CPIF handshake points. `receive` supplies a verified
   segment within the corresponding page. `Frame::copy` can reconstruct
   hardware aggregates from a synchronized byte source.
5. `retire` unmaps a page after its last completion has been consumed.
   The backing allocation stays reserved through the flush and all
   network-stack references. Post replacement pages independently.
   After peer isolation call `stop` and retire all remaining pages.
   Check `released` before returning the prefix or domain.

## Verification

| Tier | Coverage |
| --- | --- |
| T0 | Bare metal, wasm32, no_std, clippy and docs |
| T1 | Region validation, slot selection and four properties |
| T2 | DMA model reads queue records, fills offers and validates data, end markers and quota |
| T2 | Both RX modes, v1 and v2, queue wrap, poisoned cursors, malformed completions, reset and peer removal |
| T2 | TCP and IPv6 UDP reconstruction, probe sync and fence audits, explicit cursor ordering |
| T2 | Variable page runs through PCIe SysMMU-v9, delayed publication, cancellation, corruption and unmap |
| T2 | Dedicated and shared routing, early and stale events, masked arrivals and simultaneous control interrupts |
| T3 | Kani checks ring arithmetic, TX and RX ownership, region bounds, page space, aggregate continuity and MSI selection |

36 native tests and eight Kani harnesses. The WASI demo exchanges an
IPv6 packet. Packet operations are synchronous. The optional flush
future measures 80 bytes in the host debug Send test. Criterion
builds without recorded timings.

## Limits

Page allocation, static IOMMU mappings, packet scheduler policy, the
optional DIT engine and OS packet buffers belong to other components. The caller
supplies front padding, slot stride and the reserve needed by its
mappings. No physical hardware validation.
