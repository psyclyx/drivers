# halos-exynos-mct

Clocksource and per-CPU clock events for Samsung's MCT v3, following
[exynos_mct_v3.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/clocksource/exynos_mct_v3.c)
and its [register definitions](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/clocksource/exynos_mct_v3.h).

Use the actual divider and mapped aperture. The 12-channel layout has
a 0x100 stride from 0x200. Six comparators fit within 0x800 bytes
and the last one requires at least 0xd1c bytes. IRQ counts alone do
not describe a safe aperture. A clockevent-only user leaves the counter
reader unregistered. Use an independent timer for the enable handshake.
Preserve the source frequency if unowned comparators are in use.

T1 checks oscillator compensation, delta conversion and sparse
allocation. T2 covers virtual periodic and single events, domain
crossings, fault recovery, counter rollover, hot-unplug at each access,
MMIO ordering and WASI. T3 verifies the aperture and cycle limits.
The x86-64 debug futures are 640 bytes for start, 600 for suspend,
624 for resume, 616 for stop, 456 for arm and 408 for shutdown. The
cycle calculation benchmark is compile-only.

The model advances the oscillator at its nominal divided rate.
It stores the compensation registers without simulating RTC drift
or a physical source change during power collapse.
