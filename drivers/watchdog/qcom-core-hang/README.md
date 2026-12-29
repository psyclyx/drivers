# halos-qcom-core-hang

Qualcomm per-core hang detection through the
[SCM register interface](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/firmware/qcom_scm-smc.c).
The [LineageOS driver](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/core_hang_detect.c) exposes PMU event selection,
a nonzero stall threshold and an enable bit.

## Integration

Supply one protected address pair per participating CPU. Sparse maps are
allowed. The caller reserves the resources, configures the PMU events and
chooses when to arm monitoring. `start` reads the original settings. Each
`Change` can update one or more fields on every monitor. The selector
must fit PMU_MUX_MASK_BITS. Rejecting inputs above 15 preserves bit 8.

A running detector is disarmed before a change. The controller checks
the disabled state, verifies any threshold write and reads back the
control word. A threshold of all ones is valid. Loss of access is
reported through SCM. Other control bits are preserved from live reads.

After a lost reply, cancellation or register power loss, use `recover`
to reach the requested settings. `sample` reads the hardware and `target`
reports the intended settings during a partial transition. `stop` restores
the individual values observed on entry. Retry an interrupted stop with
`stop`. The host retains control of system recovery and reporting.

## Verification

T1 tests sparse maps, field bounds and updates. T2 exercises every lost
and rejected reply in a 34-call sequence, ignored writes, cancellation,
register loss and an SCM transport removal sweep over 74 accesses.
T3 covers control masking, thresholds and disjoint resources. The WASI
demo arms one bank, reads it and releases it. Criterion builds readback
and update benchmarks. Debug x86-64 Send futures occupy 328 bytes for
start, 552 for apply and 488 each for recovery and stop with three CPU
slots and the model transport. No physical testing.
