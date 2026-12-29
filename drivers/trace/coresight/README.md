# halos-coresight

Common CoreSight register management for trace sources, links and
sinks. The [LineageOS CoreSight core](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight.c)
and [Android management definitions](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/drivers/hwtracing/coresight/coresight-priv.h)
supply the claim protocol and software lock ordering. The
[Linux trace ID definitions](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/hwtracing/coresight/coresight-trace-id.h) reserve ID 0 and
0x70 through 0x7f.

`Claim` also works over fallible system register transports. If a write
fails after changing ownership, release can still reconcile the tag.
Only a confirmed claim grants programming access.

Use one `Component` for each register aperture. Claim before programming.
`access` opens a guarded programming window. Dropping the guard issues
the closing barrier and restores the software lock, including on errors
or cancellation. Release only after stopping and flushing the device.
On contention the driver leaves other owners' tags alone. Neither a
software lock nor a claim supplies hardware authorization.

For host-exclusive platform windows with unimplemented claim tags, use
`Access::platform`. It checks for conflicts before and after opening the
software lock and leaves the claim registers untouched.

Use one `Ids` set for all sources contributing to the same output.
Reserve fixed IDs first. Allocate within each source's field width and
keep IDs unique until the stream and its buffered records have drained.

`Ports` shares reference accounting across links and aggregators.
Commit the changed counts only after successful port programming.

Eleven tests include a T1 allocation property against a set model and a T2
race, interrupted claim writes, host-exclusive window conflict, stuck lock, failed release, lockless component, AMBA identity and
a 20-access audit with removal. Three T3 Kani harnesses check ID bounds,
reservations and port 31 at full mask width. The tests also passed under Miri and the WASI example
completed a claim and release. No control futures or benchmarks. These
checks use a software component model. The host owns access permission,
clocks and local serialization.
