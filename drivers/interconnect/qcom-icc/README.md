# halos-qcom-icc

## Scope

Holi interconnect routing, RPM bandwidth, clock scheduling and register
programming. Covers all 104 ports, 19 remote resources, 17 System NoC
and seven BIMC QoS banks in [holi.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/interconnect/qcom/holi.c).
The binding and topology tables are GPL-2.0-only. See
[icc-rpm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/interconnect/qcom/icc-rpm.c),
[qnoc-qos.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/interconnect/qcom/qnoc-qos.c) and
[upstream BIMC register programming](https://github.com/torvalds/linux/blob/master/drivers/interconnect/qcom/icc-rpm.c).

## Layout and ownership

`route` uses a bounded breadth-first search and keeps every bridge in
the result. `vote` aggregates average and peak traffic independently for
sleep and active. Averages add, peaks take the maximum. Clock demand
uses the larger of scaled average per channel and unscaled peak,
divided by port width and rounded up to whole hertz. The firmware
bandwidth key receives the unscaled sum as a 64-bit value. `ctrl` raises
clocks first and lowers them last. Partial updates retain the previous
client table for replay. `qos` uses masked updates to preserve unrelated
bits and verifies all four health levels before enabling fixed priority.
A mismatched field reports `Fault::Readback` with the register offset.
Keep the clocks available for `restore` after a rejected write.

## Integrating

Pass independent BIMC and System NoC apertures. Enable auxiliary clocks
during `start` and `restore`. Give the controller a dedicated client port
of a shared clock manager and access to the same RPM transport. Start
with `Config::HOLI`, set per-fabric utilization and keepalive policy and
install initial requests before `sync`. Lower CPU and device throughput
before withdrawing bandwidth. Flush deferred RPM sleep votes before
power collapse. `Controller::port` lends a fixed route and client to
an `interconnect::Path` consumer. Zero bandwidth withdraws that slot.

`Controller::ports` groups distinct slots in binding order. Supply the
complete `[Bandwidth; P]` to `interconnect::Path::request`, for instance a
UFS data route and a CPU register route. One plan aggregates them with
the other clients. Publication of the client table is atomic. RPM and
clock messages can reach hardware individually. On transport failure
or cancellation `pending()` holds the requested vector and `committed()`
still shows the last successful one. Recover the transport and the
clock provider (available via `clocks()`) first. Then call `retry` to
replay the committed state and resubmit the pending changes, or
`restore` to discard them after a successful replay. Validation errors
before any I/O leave no pending vector. Dropping the group discards
its pending data without withdrawing votes or recovering the controller.

## Verification

| [T1 properties](tests/paths.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Port identity and bandwidth aggregation | Path votes and provider failures | Binding indices and client isolation |

Nineteen tests check 1,505 reachable endpoint pairs, route order, concurrent
UFS and display traffic, clock handoff with RPMCC, recovery after an isolated QoS bank,
multi-path cancellation and replay, and 69 BIMC, 51 System NoC and
1,207 GLINK/IPCC removal points. Kani covers slot validation, bindings and
minimum display clocks here and aggregation in `interconnect`. Debug x86-64 futures over
the models measure 928 bytes for start and restore, 976 for apply, 960
for sync, 536 for stop and 1,144 for a path request. Two grouped paths use
1,224 for a request, 1,248 for retry and 968 for restore.
Includes a WASI demo and Criterion benchmarks
for routing and aggregation.

An independent comparison used the LineageOS Holi tables and compiled
`qcom_icc_rpm_aggregate` and clock arithmetic. Across 65,536 sets of
concurrent requests on 43 paths, all 2,490,368 bandwidth votes matched.
For 174,108 of 786,432 clock requests the ceiling was one hertz higher
than the kernel's truncated rate. Of those, 65 rounded to the next kHz.
The [minimum-rate tests](tests/paths.rs) check the exact inequality for
each port and the 28,000.625 Hz boundary through RPMCC.

## Known gaps

The Holi vendor BIMC health and enable writes interchange mask and
value arguments. This driver uses the upstream field positions with the
three-bit priorities of the Holi table. Hardware confirmation of those
fields and sleep transition behavior is outstanding. Clock votes are
requested minima. Arbitration and delivered bandwidth are hardware
dependent.
