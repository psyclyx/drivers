# halos-rmnet

A reusable physical MAP link with virtual raw IP interfaces. It works with packet endpoints or caller-managed DMA queues. The data path supports plain MAP, v4 directional checksum metadata and v5 checksum and coalescing extensions.

## Bringing up a link

1. Allocate `Tables` for the interface, bearer and flow counts required by the host. Choose `Config::LINUX` or `Config::SM8850` plus legacy, QMI or in-band flow control. The host owns modem boot, clocks, DMA setup, service discovery, queue capacity and subscription policy.
2. Bind one `Client` to each connected service endpoint. DPM opens a mapping between physical endpoints and data pipes. WDA negotiates raw IP, aggregation and checksum limits. Use `Format::negotiated` to reject absent limits or incompatible modes. When an embedding platform already negotiated the format it can supply equivalent explicit limits.
3. Call `Controller::start` and `bind` with each mux ID, MTU and optional subscription. For QMI DFC, issue bind and registration requests. In-band DFC queues a MAP configuration for the separate control port. Use `activate` and `map` to assign host-selected QoS marks and IP versions to bearer slots.
4. Use `Client::step` to receive notifications while idle. `execute` and `finish` pace service exchanges, match transactions and retain requests across dropped futures and timeouts. If an intervening indication generates feedback, publish it before calling `finish` again.
5. Apply idle policy using `desired_power`. A successful WDA mode reply updates the controller. On wake the in-band mode generates queries. In QMI mode issue a fresh status query. Use `tick` at the host's timer deadlines for query expiry and the low-grant watchdog.
6. Drain feedback, end markers and active queries, exit power saving, quiesce both physical paths and stop the link. Close DPM ports. On a forced disconnect isolate old DMA and endpoints, call `lost` on the controller and `disconnect` on each client. Inspect `interruption()` to reconcile operations that might have run. Reset clients after draining stale traffic, then call `stop` before binding fresh endpoints.

Keep each service client with the controller that first used it. An outstanding request and a DFC subscription belong to one active link. Rebind DFC after an orderly restart and query fresh grants. Idle DPM and WDA endpoints can span ordinary setup and teardown. A forced loss retires all three. A transport boot change invalidates each client on access even when QRTR reuses its addresses. A stale client rejects later requests, replies and indications before accessing the endpoint.

## Packet and credit ownership

`Controller::bind_path` pins the generation of each attached endpoint. Bind both paths before admitting work. For direct DMA, check the current generation before borrowing an aggregate or feedback loan, and keep that binding stable until publication. For `ipc::Packet` endpoints, `try_send`, `try_receive` and `try_control` check the binding on every attempt. A change of generation or generation support on either path invalidates both paths and all saved grants, commands and receive cursors. Signal `lost` explicitly on a service withdrawal, controller replacement or legacy link restart. Quiesce the old queues before restarting.

`Controller::batch` reserves uplink credit as it appends packets into host storage. A positive grant admits a whole packet, with optional separate ACK credit. `ready` covers timing, capacity and priority boundaries. Publish using `try_send` or copy `wire` to an accepted DMA submission and call `commit`. A dropped, unpublished batch returns its reservations. Priority packets bypass batching. A busy endpoint retains the batch unchanged.

`Controller::gather` uses the same admission and credit rules with a byte budget. Supply separate prefix storage to each `push`. Use the returned `Split` to submit the encoded prefix, its selected range of the original packet and the zero padding, in that order. A completed checksum needs only a MAP prefix. Checksum offload also places the rewritten IP and transport headers there and leaves the payload in its original buffer. Submit the resulting fragments as one DMA transaction, then `commit`. Keep all backing storage until completion. The receive cursor accepts a scatterlist or page-backed aggregate implementing `hw::ByteSource`.

`Controller::receive` checks aggregate boundaries before dispatch. Use the same controller for the resulting cursor and keep all source bytes stable. Packet errors consume only the offending frame. A pending response pauses command delivery at the original offset. Ordinary packets expose integrity metadata. Fragments and restricted transports need network-stack processing. A v4 UDP packet without a checksum remains distinguishable from hardware verification.

For coalesced traffic, iterate individual packets or request same-size runs with `next_run`. `Member::rewrite` repairs copied headers over a borrowed payload. `copy` materializes both. Multi-packet runs need a segmentation consumer and carry a partial checksum seed when checksummed. IP options, extension headers, empty segments and failures prevent grouping. Failed members cannot be rebuilt into apparently valid packets.

Drain `feedback` before another control update or transmit batch. Each loan identifies the data or control path. A dropped loan keeps the original transaction available. QMI DFC generates threshold and disable events. MAP DFC tracks configuration and query responses by transaction, adjusts grants by bytes still in flight and defers matching end-marker responses until credit exhaustion or replacement.

The dedicated MAP control port accepts the [IPA low-latency channel](../qcom-ipa/README.md#low-latency-map-commands). Pass its `Link` to `Feedback::try_send` for `Path::Control`. Use `Controller::try_control` to receive a whole response and process it. Use `Controller::try_receive` for data and in-band commands. On `Invalid::Receive`, check the endpoint and retry a short read with a larger buffer. A short destination leaves the packet queued. Retain the control port and its power vote while processing outstanding requests.

## SM8850

`Config::SM8850` is `Config::LINUX` with `Commands::Extended`, the MAP command set of the OnePlus 15's modem over IPA 5.5. Compared with `datarmnet/core` of its kernel ([sm8850-modules](https://github.com/LineageOS/android_kernel_oneplus_sm8850-modules)):

| Change | Source |
|---|---|
| A grant indication, and an end marker for a bearer the host does not know, are acknowledged on the control channel, no longer in band | `rmnet_qmap.c` `rmnet_qmap_cmd_handler`, `dfc_qmap.c` `dfc_qmap_set_end_marker` |
| An end marker confirmation on v5 uplink has the next-header bit and a four-byte checksum header, which the length field leaves out | `dfc_qmap.c` `dfc_qmap_send_end_marker_cnf` |
| Commands 31, 32, 34 and 40 to 44 take no reply (`Command::Ignored`) | `rmnet_qmap.c` |
| Command 35 reports pending uplink bytes on the data path, without a reply (`Command::Pending`) | `rmnet_descriptor.c` `rmnet_frag_process_pb_ind` |
| An unknown command on the data path gets no reply | `rmnet_map_command.c` `rmnet_map_command` |
| Any TCP segment without payload passes a blocked bidirectional bearer, not only a plain ACK | `qmi_rmnet.c` `_qmi_rmnet_is_tcp_ack` |

Query, configuration, the QMI acknowledgement (command 4), aggregation limits, timers and the coalescing header are the same in both kernels.

Known gaps on this phone, none of which the modem needs for traffic on the default channel:

- Moving a bearer to the low-latency channel: commands 25 and 26, a channel per bearer and an aggregate per channel. `Indication::low_latency` reports the modem's wish. An end marker is always confirmed on the data path given by `Path::Data`. Command 25 or 26 from the modem is refused.
- MAP power save (command 14) and the WDA power save TLVs 0x10 to 0x12.
- The uplink segmentation header (type 3) and the `aps_prio` bit of the checksum header.

## Scope and references

The caller supplies policy for addresses, traffic classification and network delivery. This driver expects a complete physical transfer per receive call. It leaves IP reassembly, the separate optional QoS encapsulation header, external USB and PCIe transports and persistent modem configuration to other layers. No hardware execution or carrier registration was performed.

The protocol references are [Linux MAP data](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ethernet/qualcomm/rmnet/rmnet_map_data.c), [coalescing and checksum handling](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/datarmnet/core/rmnet_descriptor.c), [QMI grants](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/datarmnet/core/dfc_qmi.c), [control-port grants](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/datarmnet/core/dfc_qmap.c) and [power and queue management](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/datarmnet/core/qmi_rmnet.c). The [QMI codec](../../../spec/qmi/README.md) documents DPM, WDA and DFC source layouts.

## Verification

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Split MAP frames and checksum handling | Multiplexed traffic and link reset | Credit limits and packet ownership |

`scripts/check.sh -p rmnet` passes 64 tests and eleven Kani harnesses. The tests cover all framing modes, TCP and UDP over both IP versions, late acknowledgements, interleaved notifications, cancellation, grant arithmetic, checksum faults, DMA-backed loopback and power transitions. The peer model supports truncation, stale and missing responses, service rejection, transport faults and removal.

The direct DFC test removes the service at all eight accesses. WDA and DFC each run through the real QRTR, GLINK, SMEM and IPCC drivers with a 62-access sweep. Mid-query DFC service and node restarts exercise 71 and 73 accesses. A GLINK reboot with reused QRTR addresses exercises 91. Recycled mux and bearer numbers cannot inherit an old grant or power acknowledgement. The real IPA and GSI data queues run a separate eight-access removal sweep with DMA sync and fence audits. The dual-stack gathered uplink and page-backed receive loop sweeps 22 more accesses. Configuration, grant queries, short reads, modem restart and stale publication rejection over the low-latency control queues sweep all 38 accesses. Kani covers independent packet bindings, service ownership, split packet bounds, negotiated limits, admission gates, reservation arithmetic, threshold reporting, deferred markers, adjusted grants, timeout identity and link disable.

The WDA execute and finish futures are `Send` and measure 400 and 256 bytes in the native test build. The `rmnet_wasm_demo` example negotiates v5 and loops a checksum-offloaded UDP packet back through the modem model. The Criterion target compiles separately for aggregate transmit and receive.
