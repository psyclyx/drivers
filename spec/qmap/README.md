# halos-qmap

Allocation-free Qualcomm multiplexing and aggregation framing for physical links and modem control endpoints. A `Mode` is the negotiated direction and checksum format. Select plain MAP for control-only links, separate uplink and downlink modes for v4, or v5 where the common header identifies optional metadata.

- `Mode::parse` expects one complete frame. `Mode::frames` walks an aggregate over a stable `hw::ByteSource`, including a synchronized DMA window. An error stops the walk at `consumed()`. `Mode::size` needs only the common header and the v5 discriminator when present.
- `Envelope::new` checks length, flags and insertion offsets. `prepare` returns payload space in an output buffer. `prefix` and `suffix` work independently around a borrowed payload. Padding goes in the MAP length and precedes any checksum trailer.
- `coal::Coalesced::segments` validates all length groups against the shared IP and transport header size before returning any packet offsets. `next_run` isolates checksum failures. The error bitmap extends through all six slots, even if fewer lengths are active. `recheck` identifies the single-packet completion cases that need a software checksum.
- `control::Command` retains unrecognized numbers and can generate a padded echo response. Flow transitions carry an IP family, sequence and QoS ID. Burst markers preserve the two wire orders. The enclosing transaction is presented in network order, including marker formats that use a native little-endian value.
- `dfc::Packet` encodes and decodes v1 configuration, grants, link status, queries and end markers. Match a response against the request with `answers`. `write_v5` adds the checksum header an SM8850 modem expects on an end marker confirmation in v5 uplink (sm8850 `dfc_qmap.c` `qmapv5_dfc_end_marker_cnf`). `Mode::V5` still rejects an extension on a received command, as the kernels never look for one.
- `control::Pending` is the pending-bytes report (command 35) new in the SM8850 kernel.

The consumer supplies synchronized storage, keeps the bytes stable, checks network-layer integrity, applies grant and marker policy, and manages request timeouts and retries. A nested or unknown v5 extension fails closed. For QMI-based grants, `dfc::Event` generates version 2 threshold and end-of-data acknowledgements on the MAP link. The QMI service wire format is separate.

## References

The layouts correspond to [MAP definitions](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/datarmnet/core/rmnet_map.h), [descriptor handling](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/datarmnet/core/rmnet_descriptor.c), [QMI grant acknowledgements](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/datarmnet/core/dfc_qmi.c), [in-band DFC](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/datarmnet/core/dfc_qmap.c) and [Linux MAP checksum handling](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ethernet/qualcomm/rmnet/rmnet_map_data.c).

The same files of the SM8850 kernel (`datarmnet/core` of `android_kernel_oneplus_sm8850-modules`) use the same headers. Known gaps there: the uplink segmentation header (type 3), the `aps_prio` bit of the checksum header, the low-latency switch commands (25, 26) and MAP power save (14).

## Verification

Run `scripts/check.sh -p qmap`. The 23 tests include literal wire vectors, DMA aggregates, invalid offsets and lengths, truncated batches, marker byte orders, DFC reply correlation and generated segment boundaries. Seven Kani harnesses cover header geometry, padding, checksum fields, command bits, length-group accounting and a two-group segmentation case. The same tests pass Miri with four cases per property.
