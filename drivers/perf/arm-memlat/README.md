# arm-memlat

Pinned Arm PMU and AMU monitoring for CPU-driven cache, fabric and DDR
requests. One `Controller` produces a per-CPU snapshot for multiple
governors. A host supplies the event selection, workload thresholds,
clock mappings, cadence and CPU membership. No topology is built in.

## Reference behavior

| Source | Coverage |
| --- | --- |
| [Qualcomm arm-memlat-mon](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/devfreq/arm-memlat-mon.c) and [governor_memlat](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/devfreq/governor_memlat.c) | Shared pinned events, idle totals, compute floor, stall and writeback filters, whole-MHz ceiling lookup |
| [Google monitor](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/devfreq/google/arm-memlat-mon.c), [memory](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/devfreq/google/governor_memlat.c) and [DSU](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/devfreq/google/governor_dsulat.c) | PMU and AMU counters, whole-MHz floor lookup, L2/L3 selection, idle filtering, DSU to BCI votes |
| [gs_perf_mon](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/performance/gs_perf_mon/gs_perf_mon.c) and [GS latency governors](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/performance/lat_governors) | Tick and backup cadence, per-cluster thresholds, kHz floor, base and latency curves, linked secondary rates |
| [devfreq_icc](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/devfreq/devfreq_icc.c) | DDR operating point and peak through `interconnect::Path`, L3 hertz through `clock::Provider` |

## Integration

Use `Config::periodic` for caller-scheduled samples. Set `ticks` and
`timeout_us` for a tick-driven monitor. Select `Decrease::Restart` for GS
reset semantics. Preserve cumulative PMU counts with `Decrease::Wrap`
and explicitly rebaseline after power loss with `wake`. A read error
retains the previous baseline. An interval of less than a microsecond
is deferred, and no votes are produced for a zero cycle count.

Convert percent thresholds to basis points before passing them in.
Use one governor per output. Apply `aggregate` over active CPU samples
from the same measurement period. Linked clock increases take effect
after their dependencies, and decreases go first. On interruption,
recover the provider and manager first, then call `Votes::recover`.
Release the clock with a zero target and the DDR path with `None`.

## Verification and limits

| [T1 properties](tests/fields.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Counter arithmetic and filtering | Sampling and frequency votes | Rate units and minimum votes |

Properties and five Kani harnesses cover field selection, counter
differences, rounding, division bounds and rate units. A separate replay
checked the lookup against a linear scan of 34 reference curves from 0
through 4,000,000 kHz. The timed PMU model covers idle access, hotplug,
partial opens, missing events, cancellation and 450 access boundaries
with the fence and sync audits. Integration tests reach the EPSS L3,
GS DVFS and Qualcomm interconnect drivers. A WASI demo drives a DDR
vote. Debug x86-64 futures over the models are 312 bytes for apply, 304
for recovery and 216 for a path vote. Criterion targets cover the
integer ratios and table lookup. No measured timings or silicon tests.

The host provides scheduling and notification delivery, including
backup wakeups and CPU placement. Only monotone frequency maps with
distinct keys at the selected resolution are accepted. Binding
unavailable events fails explicitly. Sampling without a complete
counter group is unsupported.
