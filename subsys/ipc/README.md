# halos-ipc

Nonblocking interfaces for packet and stream endpoints, with bounded
control message waits and a checked two-span circular-buffer split.

## Integration

Expose an already bound service as `Packet` or `Stream`. A successful
packet send queues exactly one message. Lack of space returns false
and a short receive buffer keeps the message available. `Datagram`
retains the sender for replies on a multi-peer port. Stream calls
can make partial progress. Check occupancy before consuming input
when an overrun must be reported. The transport owns the remote
lifecycle, channel binding, barriers, cache management and doorbells.

Reporting packet, datagram and stream endpoints return a stable boot identifier
from `generation`. Forward it through adapters. Use one `Binding` per
transport and check `bind(endpoint.generation())` on every new lease.
A changed generation or a switch between reporting and legacy endpoints
fails the check without replacing the prior binding. Invalidate all
session state before `Binding::reset`. Legacy endpoints return `None`
and require explicit reset notification. Service withdrawal during a
boot remains a protocol event. Discard bindings on controller replacement
because separate instances can reuse boot identifiers.
`ipc_model::Boot` lets endpoint tests vary these identifiers.

Use `Cyclic` on a mapped byte ring with wrapping producer and
consumer counters. Sample `cyclic::Snapshot` before filling a prefix
of the available output. Call `publish(snapshot, bytes)` only after
initializing the bytes. The provider checks for intervening local
changes and orders data before committing the new producer. Input can
overwrite old data without advancing the host consumer. Track progress
from consecutive remote counts within the same service lifetime, less
than 2^32 bytes apart. Keep each snapshot with its issuing controller.
Providers assign distinct `channel` identifiers and change the
`generation` on reset, including when all addresses and counters
repeat. Invalidate all observations on reset. DMA
ownership and memory access remain provider responsibilities.

Use `Rpc<N>` for firmware services with fixed-size word arrays and a
single matched reply. The endpoint handles tags, deadlines and late
replies. A cancelled request can still execute on the remote processor.

Use `Signals` for edge-triggered service words. Each poll takes the
pending edges from one subscription. A masked update preserves unrelated
output pins. Use `StateTable` for shared arrays with explicit publication
and level sampling.

Use `qmi::Channel` for serialized requests on a connected packet
port. The QMI layer correlates transaction and message IDs, dispatches
indications and unmatched traffic through a callback, and retains
publication state across cancellation. On timeout resume `finish`, or
explicitly abandon a published command. The service codec checks the
returned status. If an unsolicited indication needs an acknowledgement
during a command, allocate its independent header with `auxiliary` and
route the reply through the notice callback. The lower transport owns QRTR addressing, discovery,
flow control and peer loss. See the
[Linux QMI transaction API](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/qmi_interface.c).

For typed services, `qmi::radio::Client` checks the service and
method number, clears request bytes after publication and exposes
matched negative replies separately from transport errors.
An independent side exchange can carry an abort or notification ACK.
Drain its reply through the notice handler before beginning another
command. A side response cannot retire the main command. Call
`clear` after consuming private reply data or `into_buffers` when
releasing the client. Other copies, including those in transport queues,
remain the caller's responsibility.

On service withdrawal call `Channel::disconnect` or `Client::disconnect`
to revoke the endpoint. Transport failures also revoke it. The first
transport access fixes the boot identity for all primary and side traffic.
Use `Channel::verify_transport` before sending service-specific replies
outside `step`. Use `Client::verify_transport` before consulting a cached
result from a typed service on a new lease. A generation change
disconnects the channel before any
queued reply or acknowledgement can reach a new boot. The channel
scrubs both packet buffers and keeps only the pending header and phase.
The typed client also records the side operation. Inspect `interruption()`
before `reset` to distinguish unpublished, uncertain publication,
accepted and replied requests on both paths. This retains only headers.
Do not replay a command whose execution is possible. Drain stale messages
and quiesce the old peer before opening a new port.

See the message operations in
[Linux RPMsg](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/rpmsg/qcom_glink_native.c)
and the queues and rings in
[AoC IPC](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/aoc_ipc/aoc_ipc_core.c).

Use `ipc_model::Interrupted` with `sim::Interruption` to cancel a
firmware RPC before submission or after it has executed. Keep the same
endpoint and counter when retrying.

## Verification

All 39 tests passed natively and under Miri with four cases per property.

Nine endpoint tests cover datagram peer identity, backpressure, short
buffers, removal, boot identity, overflow, interrupted RPCs,
arbitrary ring spans and Send futures. Both wait futures are
304 bytes on a debug x86-64 build. Two T3 Kani harnesses prove boot
binding stability and span bounds through the entire address range. `ipc_wasm_demo`
exercises loopback.

Ten additional native tests cover QMI dispatch, invalid
encoders, cancellation, backpressure, removal, auxiliary messages, late replies and interrupted exchanges. Three
Kani harnesses check publication against arbitrary transaction IDs and
reported lengths, plus separation of primary and auxiliary IDs. Debug x86-64 Send futures with a modeled queue are
360 bytes for `call` and 288 for `finish`.

Fourteen typed client tests cover service matching, raw completion,
both side response orders, stale and malformed packets, failure recovery, buffer clearing,
publication phase at disconnect, boot changes before a side send or a cached reply
and the 288-byte `finish` future.
Three Kani harnesses check service isolation, interrupted request
identity and buffer contents after release.

Six mapped-ring tests cover overwrites, stale ownership, fault
injection, service reuse after restart, independent counter and cursor wraps and arbitrary geometry.
Two Kani harnesses prove bounded publication and admissibility after
concurrent consumption.
