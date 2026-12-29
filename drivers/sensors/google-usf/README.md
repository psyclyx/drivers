# halos-google-usf

## Scope and protocol evidence

A host client for USF sensor servers over an ordered packet channel.
The Linux [AoC channel transport](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/aoc/aoc_channel_dev.c)
defines the service names, channel header and wake routing. The payload
ABI follows the independently published [USF protocol notes](https://github.com/derekross/omamobile/blob/e698a36418b209f28ed97301628d192c43e965fa/device/cheetah/USF-PROTOCOL.md)
and the [FlatBuffers binary format](https://flatbuffers.dev/internals/).
The notes describe a specific library version by static analysis.
They offer no hardware validation. Verify compatibility with the running
hub before changing registry contents or sending time or display updates.

## Integration

1. Open the `com.google.usf` logical channel through `aoc-channel` and
   lend its `ipc::Packet` port to this driver. For non-wake operation
   also open the sibling `.non_wake_up` channel. USF uses
   a 1,012-byte MTU by default. The transport handles the channel prefix.
2. Supply `Buffers` for one complete outgoing request, a physical packet,
   an inbound assembly, retained response payload and subscription slots.
   Size request and assembly for the longest messages including envelopes.
   Give `Controller::new` a distinct instance identifier, then call
   `start`. With both channels open, use `Controller::paired` and add a
   second assembly buffer. No hardware access occurs during construction.
3. `Command::Lookup` resolves service UUIDs through server manager 1.
   Other handles come from the peer. Read the root with `Registry` when
   needed. `Set` writes a group of properties and `Load` sends exact
   caller-provided script bytes and filters. The caller owns provenance,
   order, panel metadata and when to publish the loaded property.
4. Use `List` and `Info` to discover sensors and their reporting limits.
   Preserve unknown sensor types. `Time` and `ClockPair::midpoint`
   estimate clock correlation. Choose host time only with valid hub
   synchronization. Alternatively, `google_aoc::Controller::correlate`
   applies the live [directory offset](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/aoc/aoc.c)
   and platform divider to an architectural counter sample alongside
   host boottime. Use `ClockPair::from_aoc_24m576` with this sample only
   for a 24.576 MHz hub matching the fixed-point coefficient in the notes.
   `Display` sends externally computed panel telemetry.
5. Start a reporter using the discovered sensor and a `Sampling` policy.
   Continuous periods and maximum latency use nanoseconds. The default
   constructor requests in-band delivery in hub time. `Change` uses the
   existing reporter ID. Each successful change replaces the subscription
   token. `Stop` retains the old token until a successful reply.
6. For single-channel operation, call `advance` between commands. On a
   pair, use `begin` and lend the port selected by `pending_lane` to
   `finish`. Start and change default to the sampling policy's lane,
   stop uses the accepted reporter's lane and other commands use wake.
   Use `begin_on` to override this routing. Pump `advance_on` on either
   channel to service queued events. Only the selected lane can publish
   the command or accept a matching reply.
7. `Notice::Samples` delivers a compact matrix and matches its ID, type and low client word against the live
   slots. An unknown owner remains visible, including after stop.
   `Sample::values` preserves binary32 fields. For example,
   `value.scaled(1000)` produces a checked integer in thousandths of the
   firmware unit. `Active` requests current activity and later changes.
   Decode known activity event payloads with `Activity::parse`.

## Ordering and recovery

- `execute` combines `begin` and `finish`. One request may be outstanding.
  Publication progresses one physical datagram at a time. Timeouts and
  dropped futures preserve the request key and publication offset.
  `cancel_unsent` works before any publication. Otherwise resume with
  `finish` or complete a real transport reset before reuse.
- Replies must echo both the opcode and request ID. Stale, duplicate
  and unsolicited traffic is delivered separately. A successful start
  installs its lease before processing a following report in the same
  batch. A malformed suffix cannot roll back an accepted prefix.
- Fragment offset zero replaces any partial assembly. Further fragments
  must be contiguous and repeat the total. Reassembled messages may
  contain batches. There is one fragment stream per channel. Nested
  fragments are rejected. Batch nesting is bounded to four levels with a
  separate count budget shared across reassembly and dispatch.
- Handle inbound requests with `try_reply` for single-datagram responses.
  Reserve reply storage for the longest expected return payload. A size
  error there occurs after the peer may have executed the operation.
- Call `lost` on service withdrawal. A boot change on either channel,
  transport errors and ambiguous
  successful reporter allocations also transition to `Failed`, discard
  payloads on both lanes and move the last acknowledged subscriptions
  to `quarantined()`. Inspect `publication()` before reset for the request
  identity, lane and confirmed lower bound on logical bytes sent. After
  confirmed peer reset and queue teardown use `after_reset`, reopen,
  rediscover and recreate reporters. Request IDs keep advancing. Never
  reuse old server handles across a restart. `stop` requires no active
  reporters or retained transaction. Close the logical channel afterwards.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Framing and samples | T1, T3 | Independently generated C++ descriptor, compact formats 1 and 2, hostile lengths, random matrices and eight Kani harnesses |
| Client lifecycle | T2 | Stateful peer, dynamic directory, registry updates, time and display fields, stale leases, cancellation, full duplex, malformed batches, paired non-wake requests, interleaved fragments and split requests |
| Transport | T2 | Real channel, AoC queue and mailbox adapters, DMA sync and fence audits, surprise removal sweep across 22 MMIO accesses plus 42 during mid-fragment watchdog reset and reporter replacement |

33 tests passed natively and under Miri with four property cases. The WASI example discovers a synthetic accelerometer,
reads one compact row and releases the subscription. Debug x86-64
future sizes are 392 bytes for `execute` and 256 for `finish`. Criterion
targets cover sampling command construction and matrix conversion.

## Known gaps

The protocol notes infer range, resolution, some FIFO fields, clock
domain, SyncTime field order and the role of several sensor flags.
The driver exposes the two unconfirmed SensorInfo bits by slot number.
It makes no assumptions about units, board sensors, panel calibration,
registry files or when a sensor becomes available. Shared-memory sample
transport, registration of alternate sample channels and vendor algorithms
remain outside this client. Raw extensions retain unrecognized payloads.
Tests use synthetic data and simulated devices only.
