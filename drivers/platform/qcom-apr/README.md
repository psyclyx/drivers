# halos-qcom-apr

Shares one Qualcomm APR packet transport among service clients. Routes
use the local service and the complete 16-bit application port. Clients
own their tokens, DSP-side session handles and service payloads. Use
separate routers for the ADSP audio channel and modem DSP channel.

The wire codec is [apr](../../../spec/apr). The routing and reset
references are [apr.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/ipc/apr.c) and
[apr.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/include/ipc/apr.h), including `apr_register`,
`apr_cb_func`, `apr_send_pkt` and `apr_reset`.

## Integration

1. Supply one `Endpoint` for each client, a list of disjoint route
   patterns, optional `Slot` buffers and a shared scratch buffer. The
   scratch buffer must cover the largest datagram from any service.
   Overlapping patterns on different endpoints are rejected.
2. Open the packet transport and call `start`. Lease each endpoint
   through `port`. The lease implements `ipc::Packet`. Use `AUDIO`
   for the AVCS, AFE, ADM and ASM client. `VOICE` selects every ADSP
   voice session, while `voice(index)` selects a single session across
   MVM, CVS and CVP. The host may also bind exact ports or masks.
3. Serialize the leases. `pump` routes at most one message.
   `wait` adds caller-supplied polling bounds. A packet receive
   first tries its local queue, then pumps one datagram. The next packet
   might belong to a different client. Poll every active port.
4. If a queue fills or its next slot is too small, `blocked` identifies
   the endpoint that must drain. A zero-slot endpoint always receives
   directly from scratch. `peek` reports the header and required length.
   A short client buffer leaves the datagram available for retry.
   Reserve enough slots for other services to make progress during the
   longest synchronous operation or use split-phase commands.
5. Drain all clients and queued data before `stop`. A remote reset
   event or transport removal invalidates every endpoint. Call `lost`
   on out-of-band subsystem restart. Reopen the transport and rebuild
   client state before restarting the router. APR ports forward the
   boot generation advertised by the underlying transport. A change in
   generation or reporting support discards queued and held replies.
   Invalidate the router explicitly on controller replacement and
   service withdrawal within a boot.

The router preserves complete packets, including extension words.
Malformed frames, foreign domains and unbound services are discarded.
The explicit pump reports each case. Bound ports record the discarded
result through `hw::ignore`. Source and destination service numbers
must match on transmit. On receive the local destination selects the
client, which validates the exact remote service and command identity.

## Verification and limits

| [T1 properties](tests/router.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Variable packet lengths | Delivery and DSP restart | Port selection and full queues |

Seventeen native tests cover route conflicts, session masks, foreign and
invalid input, endpoint isolation, capacity, ordering, oversize retry,
removal, backpressure, wait timeouts and reset. The model provides a
finite packet queue, generic command replies, manually driven service
traffic and error injection. Four Kani harnesses check disjoint routes,
overlap witnesses, exact port matching and FIFO preservation.

Direct removal covers eight interleaved send and receive operations.
A second sweep covers all five accesses of real Q6 audio discovery with
a pending voice reply. The production GLINK, SMEM and IPCC path runs
the synchronization and barrier audits and a 57-access removal sweep.
The debug x86-64 `wait` future is Send and occupies 296 bytes. The WASI
example demonstrates reverse-order consumption across two ports. The
Criterion target covers dispatch plus delivery.

The embedding owns channel discovery, receive intents, service access
policy and remote scheduling. A blocked endpoint can hold up the
whole channel. The integration tests use simulated peers and do not
exercise physical DSP firmware.
