# halos-gs-boot-metrics

## Scope

Read-only Google SoC non-secure SRAM timing records. The
[firmware layout](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/pixel-boot-metrics.h) and
[Linux reader](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/pixel-boot-metrics.c)
define phase markers, the packed time field and suspend and resume
intervals.

## Integration

Supply the mapped SRAM region with its size and a word-aligned byte
offset. Take a snapshot after the boot or power transition completes.
The first zero entry terminates the table. The raw producer index is
available separately. A second read checks the header and consumed
words for changes. The driver rejects capacities above 30 and records
that do not fit the resource.

Use `Snapshot::find` for individual milestones and `suspend` or
`resume` for the kernel reports. `Route::Direct` covers GS201 and
Zuma. `Route::ViaBl2` covers the additional GS101 warm boot steps.
Select the BL2 GSA image tags for the firmware generation.

The time field stores 23 bits in steps of eight firmware ticks.
`Interval::Linux` matches the sysfs rollover modulus of 67,108,857.
`Interval::Counter` uses 67,108,864, one full counter period.
A missing endpoint yields `None`. A recorded zero is a valid time.

## Verification

| Component | Evidence |
| --- | --- |
| T1 | Four properties cover all word fields, interval arithmetic, SRAM placement and table prefixes |
| T2 | Both routes, wrap, duplicate tags, unknown data, truncated maps, concurrent writes, audit and surprise removal across all 64 reads |
| T3 | Four Kani harnesses cover the bit partition, marker bounds, both wrap conventions and the bounds of the SRAM table |

Ten native tests also passed under Miri with four cases per property.
A differential run compiled the linked Linux reader and compared
1,200,000 reported intervals from 100,000 generated records and
25,165,824 pairs spanning every possible starting timestamp.
The WASI example observes suspend across rollover. The Criterion
interval benchmark is compile-only. All methods are synchronous.

## Known gaps

The layout has no atomic publication sequence. A repeated read cannot
detect a paused writer or a change that was undone between samples.
Counter frequency, multiple wraps and time-unit conversion are left
to the caller. Verification used the model and Linux code.
