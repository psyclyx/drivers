# halos-qcom-wdt

APSS watchdog with bark and bite timers. Register layout and barriers
follow [qcom_soc_wdt.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/qcom_soc_wdt.c).
Service intervals, suspend handling and panic margins follow
[qcom_wdt_core.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/qcom_wdt_core.c).
The elapsed field uses [get_wdog_sts](https://android.googlesource.com/kernel/msm/%2B/ae4f69de891bc8b8c4c673abe298646e6c15d06a/drivers/soc/qcom/watchdog_v2.c),
and the boot cause follows [qcom-wdt.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/watchdog/qcom-wdt.c).

A matching firmware timer is refreshed in place. Reconfiguration validates
both thresholds before stopping the counter. An invalid or oversized
panic interval leaves the running configuration in place. The caller
owns IRQ masking and periodic service, including any optional
`watchdog::Round` for CPU or userspace replies. A warning is sampled by
the IRQ handle and rechecked by its owner. Reset requests arm hardware
and return a deadline so the kernel can implement its fallback.

T1 covers threshold conversion. T2 tests virtual-time expiry, context loss,
readback, reset causes, liveness, a WASI example and the MMIO audit and
removal sweep. T3 verifies the status fields. All entry points are
synchronous. The conversion bench is compile-only. A simulated bite
latches the reset cause. Physical resets and firmware-owned secure
watchdogs are outside the model.
