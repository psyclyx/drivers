# halos-qcom-sleep-stats

Qualcomm SMEM sleep statistics acquisition and residency accounting.
The references are
[subsystem_sleep_stats.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/subsystem_sleep_stats.c) and
[rpmh_master_stat.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/rpmh_master_stat.c). The
[wire codec](../../../spec/rpmh-stats) checks timestamp and interval
arithmetic. The [Oplus sensor driver](../../sensors/oplus-sensors)
shares the single-record acquisition path.

## Mapping and synchronization

Resolve each SMEM allocation using the caller-selected partition.
Pass the offset and unpadded length from the SMEM item together with
its identity in a `Binding`. Two hosts can publish the same item
number in separate partitions. Use one controller per underlying
mapping. Supply the matching architectural counter frequency in Hz.

`stable` returns one record after two equal synchronized reads.
`Controller::collect` scans all records before and after a common
timer read. Every successful batch shares the same tick. If any
record changed, the entire scan repeats under one deadline. A failed
timer read, inconsistent timestamp, timeout or cancelled wait preserves
the previous complete batch. Two equal scans cannot detect every
torn write on hardware lacking a sequence field. Use the appropriate
producer synchronization and cache operations for the platform.

An ongoing sleep interval contributes time up to the observation
tick. The collector reports a baseline, repeated observation, valid
period or discontinuity. It never synthesizes a counter wrap. Invalidate
an affected item before reusing it across a processor restart. Detach
and re-resolve the bindings after an SMEM generation change.

## Verification

| [T1 properties](tests/controller.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Item extents and unaligned publication | Shared statistics and mapping loss | Sample separation and generation tracking |

12 tests cover unaligned offsets, private partitions, open intervals,
changing data, cancellation, overflow, processor reset, atomic batch
publication and timer loss at three accesses. The SMEM integration
audits DMA and fence ordering and surprise removal at 15 register
accesses. Five Kani harnesses check payload extents, record overlap,
initial observations, resets and monotone intervals. The debug x86-64
Send futures with `NopHal` and host DMA use 248 bytes for collect and
336 for stable. See the [WASI example](model/examples/qcom_sleep_stats_wasm_demo.rs).

The model uses synthetic firmware records and a simulated timer.
No physical residency or timing measurements were taken. The host owns
APSS profile events and any separate MMIO sleep or DDR counters.
