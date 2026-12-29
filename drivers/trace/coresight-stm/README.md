# halos-coresight-stm

System Trace Macrocell driver for STM32 and STM500. The control
sequence and stimulus accesses follow the [LineageOS STM](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-stm.c),
[Android STM](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/drivers/hwtracing/coresight/coresight-stm.c)
and [Linux basic protocol](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/stm/p_basic.c).
The optional [Open System Trace format](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-ost.c)
takes caller-supplied metadata.

Provide a 4 KiB control page, a separate stimulus window starting at
channel zero, a unique ATB ID and the usable channel count. The STM
reports the hardware limit. The accessible port count may be smaller.
For example, the Qualcomm implementation exports 32 channels. A 32-bit
enable mask repeats for each group of 32. The default timing is invariant.
Guaranteed writes can stall the producer when trace cannot drain.
Enable `native64` only on a mapping implementing a single 64-bit store.
A split store would be two different transactions. Supply any hardware
event bank, enable mask and trigger subset in `Events`.

Start the downstream sink first. `packet` issues one stimulus write.
`basic` timestamps the first fragment and closes the record with a flag.
`ost` emits a marked four-byte header, metadata, body and timestamped
tail. `frame` emits version
0.3 of that format, which the [SM8850 kernel](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850)
writes (`drivers/hwtracing/stm/p_ost.c`): a 24-byte data header with no
task name for `Producer::Ftrace`, none for `Producer::Diag`. Serialize writers sharing one channel. These are posted writes.
A successful return checks component ownership and does not confirm
delivery to the sink. Quiesce producers before updating ports or stopping.
Keep power and the ID reserved during a pending stop and retry on timeout.

Eleven tests cover T1 address flags and fragmentation, T2 32- and 64-bit
mappings, unaligned payloads, port groups, event triggers, ignored
writes, a cancelled drain and a 101-access removal sweep. All passed under Miri before the SM8850 additions. Three T3 Kani harnesses cover addresses, port bounds and
transfer widths. The Linux C expressions matched 1,048,576 stimulus
addresses and 65,536 OST headers. The WASI example sends a seven-byte
record. Stop is a Send future measuring 432 bytes on the native target.
Benchmarks compile without running. The tests use a software STM.

The control sequence was compared with `coresight-stm.c` of the SM8850 and is
the same.

## Known gaps

`Controller` takes the claim tag. No Linux STM driver does, and whether the
SM8850 part implements the tag is not known.
