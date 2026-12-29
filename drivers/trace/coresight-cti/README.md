# halos-coresight-cti

CoreSight cross trigger interface for trace trigger links. The
[LineageOS CTI driver](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-cti.c)
describes the Qualcomm integration. [Android CTI](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/drivers/hwtracing/coresight/coresight-cti-core.c)
and its [connection parsing](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/drivers/hwtracing/coresight/coresight-cti-platform.c)
describe the other AMBA IDs, channel masks, reserved output filters
and power restoration. See [Linux ECT](https://docs.kernel.org/trace/coresight/coresight-ect.html)
for the relationship between trigger lines, channels and the CTM.

Pass the connected input and output masks, immutable output filter
and assigned channels as `Wiring`. The host provides clocks, pin
multiplexing and an authorized register page. Identify through the
component or supply the peripheral ID from firmware. The driver
checks DEVID. The legacy Qualcomm fallback has 32 triggers and four
channels. An already running interface stays with its existing owner.

Start the receiving interface first. Connect its output to a channel
before connecting the sending input. Associations are idempotent.
Serialize changes and coordinate shared users in the host. A closed
gate isolates the matrix while keeping local delivery. `drive` sets
or clears a level or sends one pulse. Clear the interrupt source
before acknowledging a latched output. Suspend restores the gates to
their reset state, clears application levels and releases the hardware.
Resume reprograms the saved image with the interface disabled, then
activates it. Stop also discards the saved image.

Ten tests include T1 signal filtering and geometry, T2 matrix routing,
interrupt acknowledgment, power loss, lost writes and a 264-access
removal audit. Two CTI models drive a QDSS ETR sink through FLUSHIN.
The test checks that the gate blocks the flush, then permits it and
leaves the last complete record in memory. Three T3 Kani harnesses
cover identification, permissions and single-bit changes. All tests
passed under Miri. The WASI example demonstrates local delivery.
No control futures. The benchmark compiles without running. These
checks use simulated components.
