# halos-aoc-channel

## Scope and Linux reference

Reusable numbered message channels on top of AoC packet services.
[`aoc_channel_dev.c`](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/aoc/aoc_channel_dev.c)
defines the channel prefix, control commands, service pairs, pending
message thresholds, host wake requests, suspend preparation and shared
memory notifications. The supported services are USF, CHRE and
Bluetooth, each with a wake and a non-wake lane.

## Integration

1. Keep one `Controller` for all channel services of the same AoC.
   Supply one 1024-byte physical packet buffer, an array of `Channel`
   objects and a private ring of `Slot` storage for each. A ring has
   one fewer usable entries than its slot count. Configure `Flow` with
   headroom for packets already in flight. `Flow::linux` converts a
   Linux threshold to explicit block and unblock counts.
2. Start dispatch. Open the physical queue matching `Endpoint::name`.
   Pass that queue to `open` with a free channel slot. The returned
   nonzero ID is unique across opens, service families and resets on
   this controller. Linux starts the global counter at one and
   increments before allocation. This implementation follows that
   ordering and skips IDs with deferred stale closes.
3. Bind `port` with the same opening queue to use the channel as an
   `ipc::Packet`. Each nonblocking operation performs at most one
   underlying queue access. Incoming packets can use either physical
   lane of their service. Pump both on service interrupts. Each
   `pump` call publishes a deferred command or receives one packet.
   Inspect the returned step and route wake requests with
   `take_wakes` and `wake_duration`.
4. Drain private inboxes with `receive` or the packet adapter.
   Logical messages can be empty. Short destination buffers leave the
   packet queued. A full inbox or oversized logical message is reported
   through `Step::Dropped` and a one-shot loss error before the next
   delivery. A different service family cannot inject data into a
   channel through a matching ID.
5. Service flow changes and stale-channel closes with `service` or
   `flush` on the indicated physical endpoint. Do this after reads
   even if no further interrupt arrives. BLOCK is sent on the ingress
   lane and UNBLOCK on the opening lane. An unsent transition can be
   cancelled by a later change in occupancy.
6. For USF, forward shared-memory service IRQs with `doorbell`.
   A subscribed channel gets a private count delta in `poll`.
   Use the wake-capable USF queue for `power` on suspend and resume.
7. Close each channel via its opening queue and stop. A queue-full
   timeout leaves the caller free to retry. Transport failure marks
   the controller failed. After the old AoC services and pending
   traffic have been discarded, use `after_reset` and reopen.
   All physical lanes must agree on `Packet::generation`. A mismatch
   fails the controller before any cached message can reach a fresh
   endpoint. Logical ports forward the physical boot generation.
   Explicitly reset on controller replacement or service withdrawal
   within a boot.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Packet layout and queues | T1/T3 | Wire vectors, randomized framing and FIFO tests, six Kani harnesses |
| Multiplexing | T2 | Separate firmware queues, flow hysteresis, malformed traffic, service isolation, stale IDs, wake filtering, power and doorbell accounting |
| AoC transport | T2 | Real paired service adapters over simulated DMA and mailbox, fence and sync audits, surprise removal at 16 MMIO accesses |

`aoc_channel_model::fixture::exercise` connects a packet peer to the
driver, simulated queue memory and mailbox for downstream client tests.
The same fixture provides `restart` for watchdog recovery across fresh
instances of a peer and `sweep` for removal at every mailbox access in a
complete exercise or restart.

15 tests passed natively and under Miri with four property cases. The WASI example handles a
reply and a non-wake message through a single logical endpoint.
Debug x86-64 future sizes in bytes are 256 for open, 248 for close and
240 each for power and flush. Criterion targets cover framing and
header decoding. No measurements.

## Known gaps

Control commands have no reply in this protocol. Success records
publication to the physical queue. The host supplies the correct
physical service, mailbox and wake policy. This layer reports
shared-memory notifications without assuming a vendor buffer layout.
Payload interpretation belongs to the service client. Verification
has used simulation only.
