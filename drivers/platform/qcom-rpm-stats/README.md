# halos-qcom-rpm-stats

Read-only RPM observations, following [soc_sleep_stats.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/soc_sleep_stats.c),
[rpm_master_stat.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/rpm_master_stat.c) and
[boot_stats.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/boot_stats.c). The readers are independent. Supply
mapped RAM and clock rates. The operating system owns the names and
presentation of each master and any additional software boot markers.

The location helper composes the physical record address as firmware
does. Validate it against the device resource before mapping it. A
second read rejects visible firmware changes across a snapshot. This
cannot detect a writer paused in the middle of an update. Tagged SoC
residency records and crystal oscillator counters share the
`rpmh-stats` time arithmetic. The SCLK reader permits rollover at
32.768 kHz and bounds a stuck or unstable clock.

T1 checks slot arithmetic and record decoding. T2 covers updates
during reads, clock wrap, a stuck counter, the MMIO audit and removal
sweep and a WASI residency example. T3 verifies pointer arithmetic.
On x86-64 debug the only control future, `Boot::ticks`, is 216 bytes.
The decoding benchmark is compile-only.
