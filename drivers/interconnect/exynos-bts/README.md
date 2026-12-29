# halos-exynos-bts

Per-bank traffic shaping and memory clock reservations, following
[exynos-btsopsgs.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/bts/exynos-btsopsgs.c),
[regs-btsgs.h](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/bts/regs-btsgs.h) and
[exynos-bts.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/bts/exynos-bts.c).

A controller manages one aperture. IP supports AXI priority, outstanding
transactions, backpressure and both urgent sources. SCI supports a
second core priority aperture. TREX, SMC and BUSC program thresholds.
Internal channel assignments survive power loss through replay. The
DREX placeholder in the reference has no register operations.

Supply scenario profiles and mapping sizes from platform data. Each
absent profile selects that bank's default. Select a scenario even
while a domain is suspended, then call `start` after the next power-up.
The platform owns power sequencing and interrupt delivery on other
devices. A read of all ones is reserved for removal in control and
internal VC registers. Timeout and paired maximum fields accept all ones.

The bandwidth governor accepts `interconnect::Traffic` in bytes per
second. `exynos_bts::Bandwidth` names that same type. Lend one
`Governor::port` to a directional `interconnect::Path` consumer. It rounds up to kB/s
before the Linux integer divisions, counts each local network separately
on Zuma and votes for MIF and INT through `clock::Pair`. The BUS1
curve maps zero throughput to the lowest INT floor. To release both
votes use `stop`. On cancellation recover the provider first, then
restore the old plan. Clock IDs, the frequency curve and client routes
are caller data. Firmware limits can cap actual rates.

T1 checks arbitration, register fields, latency and bandwidth arithmetic.
T2 exercises six block types, blocked writes, power cycles, failed and
cancelled transactions, ACPM DVFS integration, a WASI classification
example and 155 removal positions in the register audit. The model
evaluates individual priority and pressure decisions without modeling
DRAM scheduling. T3 covers SCI fields, priorities, latency limits and
clock units. Register control is synchronous. On x86-64 debug the clock
model yields 488-byte set, 368-byte restore and 392-byte stop futures.
Criterion targets are compile-only. Verification uses simulated hardware.
