# halos-qcom-tsens

## Scope

TSENS 2.6 SROT and TM controllers, following
[tsens2xxx.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/thermal/tsens2xxx.c) and
[msm-tsens.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/thermal/msm-tsens.c).
Includes sensor discovery, signed conversion, transient reads, trip
arming, critical and watchdog latches, the freezing comparator and
secure firmware recovery.

Version 2 blocks of the OnePlus 15 (SM8850), `qcom,tsens-v2`, are a
revision of the same block and a row of this crate, `Config::V2`. They
follow the vendor `drivers/thermal/qcom/tsens.c` and `tsens-v2.c`. Seven
controllers, `tsens0` to `tsens6`, use it. Linux does not wait for the
first round there, so `start` does not either, and
`Reader::sample_now` relies on the valid bit of a sample.
From version 3.1 the block keeps the highest and lowest temperature of
all sensors: see `Controller::peaks`. `resume` programs the trips again
after a power loss.

## Integration

Supply one controller per SROT/TM pair and pass every member of a
shared firmware reset to `recover`. A first-round timeout can trigger
this operation. The API keeps the choice explicit because firmware
reset affects other controllers. Serialize register configuration with
interrupt service. Acknowledge edge-triggered zero crossings at the
parent and use `zero` for status. Forward `Events::escalate` to platform
watchdog policy. Reconfigure one-shot trips after handling a crossing.
Convert a `thermal::Window` to `Trips` to mask absent boundaries.
`Trips::pack` checks the order again after quantization.
Use `Controller::thermometer` to lend a calibrated sensor to a generic
thermal consumer. After three unqualified readings with no consecutive
match, `sample` returns the first value with `Quality::Unstable` and
the thermal adapter reports a device fault.

A consumer that only wants temperatures uses `Reader`. It needs no
hand-off and never writes, so its registers can be mapped read-only.

Replace IRQ handles after handback or any group reset. A queued event
from a previous handoff is rejected. While an IRQ is queued, other
sensors may change their thresholds. Programming the same masked
comparator returns `Pending` until the worker handles its event. If
rearming fails, retry the affected trip configuration. The driver
checks stable mask and threshold fields and restores the old pair
after an unsuccessful change. After failed rollback use group recovery
or stop. A failed handback retains the original settings for retry.

## Verification

| [T1 properties](tests/control.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Signed samples and reserved bits | Threshold interrupts and stale samples | Trip masks and reading quality |

26 tests cover all signed fields, one-shot masks, stale events, combined
watchdog and critical IRQs, removal at 88 access boundaries and group
reset via the Qualcomm SCM and ARM SMCCC models. The group tests cover
aborted, delayed and rejected resets. [IRQ tests](tests/control.rs)
queue a delivery through a partner reset, service independent sensors
out of order and inject ignored writes during programming, service
and handback. Five Kani harnesses check signed conversion, the peak words, redundant
read selection and field isolation. An external comparison with
`tsens2xxx.c` matched 1,048,576 status sequences and 819,002 single
threshold updates across the signed range. On debug x86-64 the sample future is
456 bytes. Group recovery over the service model is 632 bytes.
WASI raises a high trip. Criterion covers conversion and trip encoding.

## Known gaps

Sensor calibration and critical trip selection remain with firmware.
Silicon-specific thermal policy and fuse-based policy offsets belong to
the platform. Actual watchdog escalation timing, firmware reset and
physical sensor accuracy need hardware validation. The cold interrupt of version 2 is not
wired on the OnePlus 15 and is left out. Raising trips by a fuse value is
policy of the platform.
