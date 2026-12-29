# halos-exynos-seclog

## Scope and Linux files

Register the non-secure log area with the Exynos monitor. Deliver raw
records from eight per-CPU slots, including the timestamp and explicit
length. The register frame follows
[exynos-smc.h](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/linux/soc/samsung/exynos-smc.h).
Counter layout, bounds and alignment follow
[exynos-seclog.h](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/soc/google/exynos-seclog.h).
The IRQ, worker and per-loader status codes follow
[exynos-seclog.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/exynos-seclog.c).
The driver checks both ends of each CPU slot before reading a message.
It preserves arbitrary bytes, including zeroes.

## Layout and ownership

The caller owns interrupt routing, firmware authorization and the
reserved memory. Use one physically contiguous 512 KiB region aligned
to 4 KiB. Its physical address must fit the SMC32 convention through
the last byte. Use coherent or uncached storage with atomic access to
the aligned 32-bit counters. Keep the mapping pinned across a failed
transport exchange, an unknown result or a duplicate registration.
The monitor has no unregister call. Use `after_reset` and `into_buffer`
once firmware has stopped accessing the region.

## Integrating

Install a rising-edge handler that queues a worker. Register the area
with the platform hardware interrupt number. A successful `Report`
can still contain status information for seven loaders. Run `on_irq`
to find CPUs with data, then `pop` a bounded number of records. Run
the worker again while work remains. The host advances the read counter
only after a complete copy. Retry changed snapshots and short output.
Use `discard` to retire a malformed batch after investigation, or
`set_enabled(false)` to discard on each interrupt. Serialized consumers
must keep using the same controller until reset.

## Verification

| Tier | Coverage |
| --- | --- |
| T1 | Generated message sequences, SMCCC return width and loader status fields |
| T2 | 13 tests in total, including two publication races, slot isolation, counter rollover, corrupted records, ownership, fence and sync audits, both monitor removal boundaries and Miri |
| T3 | Four Kani proofs for the registration frame, record bounds, counter movement and loader replies |
| Reference | C fixtures built from the Linux header and worker traversal matched 65,536 records, 4,209,613 payload bytes and 128 final slot headers |

The WASI example registers a simulated monitor, consumes one message
and reclaims the mapping. All operations are synchronous. The benchmark
compiles without a timing run.

## Known gaps

The firmware implementation and IRQ controller are external. Access
policy, filtering, printing, debugfs and worker scheduling belong to
the host. The reader assumes a producer that publishes counters after
data and leaves unread payloads stable. No physical monitor was tested.
