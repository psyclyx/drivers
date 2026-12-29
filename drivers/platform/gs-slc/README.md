# halos-gs-slc

ACPM system-level cache partition allocation, resizing and counter
management. Derived from [slc_acpm.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/pt/slc_acpm.c)
and [slc_pmon.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/pt/slc_pmon.c).

Supply the allocation granule and two service channels. Apply the
returned cache attribute to the client mappings separately. Drain
notifications in bounded batches, release counters before teardown
and quiesce clients before releasing their partition. After a lost
allocation reply, reconcile ownership with firmware before reuse.
The driver leaves eviction policy, mappings and counter selection
to the platform.

T1 covers sizes, attributes and PMON field packing. T2 checks allocation,
changes, notifications, discovery and counters over the firmware
model. The mailbox audit sweeps 170 removal positions. T3 proves packed
resize and allocation fields. [Control futures](tests/cache.rs) over an
eight-word ACPM queue are `Send` with `Sync` registers. In an x86-64
debug build they take 584 bytes for allocation, 696 for resize, 480
for polling and 496 for counters. The benchmark is compile-only. The model exercises
firmware behavior without simulating actual cache hits or misses.
