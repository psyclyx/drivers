# halos-raw-ip

Allocation-free raw IPv4 and IPv6 inspection, Internet checksums and packet reconstruction for modem offload. The parser accepts a stable `hw::ByteSource`, including a synchronized DMA view. Keep the source and any derived geometry together.

- `Packet::parse` gives the declared packet size, network header length, protocol, addresses and fragment details. The IPv6 walker handles hop-by-hop, routing, fragment, authentication and destination headers.
- `Headers::parse` also checks TCP or UDP bounds. `is_tcp_ack` recognizes a pure ACK, including options. `is_tcp_bare` accepts any TCP packet without payload, the rule of the SM8850 `qmi_rmnet.c`. `verify` distinguishes failures in IPv4 or transport checksums and an absent IPv4 UDP checksum.
- `Headers::template` handles an aggregate whose embedded length fields describe one member. Supply a validated payload range per member. `rewrite` adjusts copied headers while retaining scattered payload ownership. `segment` copies one member into a caller buffer. `repair` recalculates a complete packet in place.
- Set `Segment.id` to the IPv4 identification increment and `Segment.offset` to the preceding TCP payload byte count. Only the last segment retains FIN and PSH. Only the starting segment retains CWR. `Checksum::Partial` supplies a pseudo-header seed for a device that will complete the checksum.

The caller handles fragment reassembly, authenticated traffic, offload error metadata, sequence policy and network delivery. A checksum calculation over a rebuilt packet cannot establish that the device received the original bytes intact. The transport helpers exclude IPv6 jumbograms, address-changing routing options, IPsec and non-atomic fragments. They assume TCP data traffic for segmentation.

## References

See [IPv4](https://www.rfc-editor.org/rfc/rfc791.html), [IPv6](https://www.rfc-editor.org/rfc/rfc8200.html), [UDP](https://www.rfc-editor.org/rfc/rfc768.html), [TCP](https://www.rfc-editor.org/rfc/rfc9293.html) and [Internet checksum arithmetic](https://www.rfc-editor.org/rfc/rfc1071.html). The driver interfaces correspond to [QMAP coalescing](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/datarmnet/core/rmnet_map_data.c), [CPIF LRO](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/radio/samsung/s5400/link_rx_pktproc.c) and [ACK prioritization](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/radio/samsung/s5400/net_io_device.c).

## Verification

`scripts/check.sh -p raw-ip` passes 11 tests and seven Kani harnesses. The IPv4 properties compare against `halos-eth`. Other checks include a known IPv6 UDP vector, odd scatter splits, fragments, extension chains, missing and negative-zero checksums, sequence wrap, preflight errors and arbitrary input. The suite also passes Miri with four cases per property. Proofs cover folding, byte order, scatter carry, constrained IPv4 TCP and UDP boundaries, IPv6 TCP extent and output size arithmetic.
