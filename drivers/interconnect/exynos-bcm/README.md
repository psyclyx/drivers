# halos-exynos-bcm

Samsung bus cycle monitoring over the five-word DBGC mailbox plugin.
References in LineageOS include the [firmware commands](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/exynos-bcm_dbg.c),
[PPMU event scheduler](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/exynos-bcm_dbg-ppmu.c)
and [dump reader](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/exynos-bcm_dbg-dump.c).

## Integration

Supply the number of IPs, a physically contiguous buffer accessible to
firmware below 4 GiB, and exclusive access to the BCM service over
`ipc::Rpc<5>`. Open the `exynos_dbgc` channel using `NAME` and `WORDS`.
`configure` checks for an existing owner before publishing the region.
The caller supplies stream IDs, initial selectors, gates and filters.
Use firmware ordinals for power notifications.

For performance monitoring use `Config::perf` and a `Group` per IP.
Four counters accept multi-bit events. Narrow events use the remaining
four first. An independent cycle counter and eight per-event peak bits
share the same snapshot. Read each counter from a single `Samples` view,
then drop the view before taking the next snapshot. Establish a new
baseline when changing events. Use `read` for maxima and `delta` for
wrapping cumulative values.

For interval, manual or once mode, stop before reading the trace. Records
follow a host timestamp. The reader uses the validity bit documented by
[the dump ABI](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/soc/google/exynos-bcm_dbg-dump.h)
and the seven-bit IP mask used by the dump reader. It returns physical
slots. Use sequence numbers to order a wrapped capture. Keep the mapping
alive during suspend and recovery. After a cancelled command, finish the
outstanding transport ticket, recover the BCM service and reconfigure.

## Verification

T1 checks event allocation against the Linux algorithm across all 256
occupancies, including random groups, atomic failure, typed settings,
and truncated and overflowed sample extents. T2 uses the DBGC mailbox
model, fault injection and firmware writes to DMA memory. It exercises
one-shot and circular sampling, simultaneous counters, power transitions,
rejection, cancellation and removal across 344 accesses. T3 covers
DMA bounds, slot selection and command packing in eight Kani harnesses.
The WASI demo takes an accumulator snapshot. No physical tests.

The [control test](tests/controls.rs) checks that a full session with
`Sync` registers is `Send`. With an open DBGC port, x86-64 debug futures
occupy 800 bytes for configure, 680 for group, 576 each for start,
snapshot and stop, and 624 for recovery.
