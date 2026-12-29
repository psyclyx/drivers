# halos-qcom-gpr

Shares one Qualcomm GPR packet channel among clients by host port. On the
SM8850 it is the `adsp_apps` GLINK channel of the audio DSP (`qcom,gpr`).
The embedding owns the channel. Clients own tokens, module instances and
payloads.

This is a new crate and not a row of [`halos-qcom-apr`](../qcom-apr).
Addresses have one 32-bit port and no service number, one client takes all
unclaimed ports, and no message announces a reset.

Status: model-only. The wire codec is [`halos-gpr`](../../../spec/gpr).
Sources: OnePlus SM8850 modules `68e2422e`, `audio-kernel/ipc/gpr-lite.c`
(`gpr_callback`, `gpr_send_pkt`), `ipc/audio-pkt.c`, and mainline
`drivers/soc/qcom/apr.c` (`gpr_do_rx_callback`).

## Use

1. Give each client an `Endpoint` with its selectors and optional `Slot`
   buffers. `AUDIO` holds the two ports of the vendor kernel. `USER`
   selects every port that no other endpoint names. Overlapping
   selectors are rejected.
2. Open the channel and call `start`. Lease an endpoint through `port`.
   The lease implements `ipc::Packet`. It sends only from its own ports
   and only to the remote domain of the router.
3. `pump` routes at most one packet. If a queue is full, `blocked` names
   the endpoint that must drain. A short client buffer leaves the packet
   for a retry.
4. After a DSP restart the transport generation changes. The router then
   discards all queues and returns `Gone`. Reopen the channel and call
   `start` again.

| Behaviour | Linux | Here |
| --- | --- | --- |
| Port without a service | Goes to `audio-pkt` | `Route::Rest`, or `Step::Unbound` |
| Send before the DSP framework is ready | `-ENETRESET` | The client asks for readiness first ([`halos-q6apm`](../../sound/q6apm)) |
| Queue limit | None, one socket buffer per packet | Caller slots, then backpressure to the channel |

| Component | Tier | Evidence |
| --- | --- | --- |
| Selectors, queues | T1, T3 | 1 property test, 4 Kani harnesses |
| Routing, reset, faults | T2 | 11 model tests |
| Removal, fences, DMA | T2 | Direct sweep, GLINK, SMEM and IPCC sweep with audit |

Known gaps: user-space access rules, the character device of `audio-pkt`
and channel discovery belong to the embedding. The peers are simulated.
