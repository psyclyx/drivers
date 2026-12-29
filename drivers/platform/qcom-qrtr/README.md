# halos-qcom-qrtr

QRTR end node for a Qualcomm IPCRTR message channel. See
[net/qrtr](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/net/qrtr)
and the QMI name service integration in `drivers/soc/qcom/qmi_interface.c`
at that revision. The same files of the OnePlus SM8850 tree
(Linux 6.12) have the same frames, credit window and commands. There a
remote processor can bridge others, so the peer also announces servers of
other nodes. They are kept and used like its own, and go with its BYE.

## Integration

Supply a shared link, one pair of scratch frames, and local `Endpoint`s
with caller-owned datagram slots. The two controller capacities determine
the number of remote services and tracked transmit windows. Mark local
servers with `serving`. Start the link, then use `connect` for service
discovery or `bind` for a known address. A borrowed `port` implements
`ipc::Packet` for clients. A borrowed `socket` implements `ipc::Datagram`
for servers. Use the raw `pump` API for interrupt-driven dispatch.

Drain a full queue to let a retained packet through. Return to the
dispatcher after a confirmed receive to send RESUME_TX. Reconnect
clients after a remote service is withdrawn. After a transport reset,
call `after_reset` to invalidate every endpoint before restarting
discovery. The router checks `Packet::generation` on each transport
borrow, even before using cached addresses. Connected ports and server sockets forward
the transport generation. A mismatch returns `Gone` and retains the
old state until explicit recovery. Discard bindings when replacing
the underlying controller or using a legacy transport. This is a
single-edge endpoint. The host is responsible for routing between edges.

## Verification

| [T1 properties](tests/prop.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Registrations and pending traffic | GLINK withdrawal and reconnect | Flow credits |

Native tests cover compact and v1 framing, initial announcements, QMI
exchange through modeled GLINK, SMEM and IPCC, multiple peers, full
queues, retry, per-destination credit, processor departure, stale boot rejection, malformed
packets, bridged nodes and shutdown. Property tests compare registrations against an
ordered map. Kani checks flow arithmetic. The WASI demo exercises
discovery through shutdown. Criterion covers credit and packet parsing.
Client tests can use `qcom_qrtr_model::fixture::batch` for multiple
datagrams per request. `fixture::Socket(p)` presents a connected client
port as a one-peer `ipc::Datagram` for `PEER` and forwards transport
generations. `fixture::restart` exercises withdrawal and
rediscovery of a service or node while keeping the GLINK edge online.
The model switches responders and reuses addresses. Three fragmented
replies on a single receive intent exercise all 72 and 74 removal
boundaries for service and node replacement. A 13-request batch test
checks RESUME_TX across the transmit window at 125 boundaries.
`fixture::reboot` runs the same addressed client across two GLINK
boots. It verifies stale transport rejection and requires fresh router
discovery. The pending-reply test covers all 87 removal boundaries.
`fixture::restart` with `Restart::Transport` uses this flow and hands
`Phase::Replaced` the fresh port while clients still hold old tickets.
The client checks that boot changes invalidate state even without an
earlier service withdrawal. `Phase::After` can then exercise explicit
recovery. `fixture::server_restart` exercises the same two-boot setup for
a local service, including registration after an unread request at all
84 MMIO boundaries.

Debug x86-64 Send futures are 264 bytes for start and stop, 320 for connect.
Hardware interoperability still needs a running modem or DSP.
