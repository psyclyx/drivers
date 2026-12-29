# halos-exynos-wdt

S3C2410 watchdog with the window and debug controls in
[Samsung's Zuma implementation](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/watchdog/s3c2410_wdt.c).
Supply a primary mapping and optionally the second cluster's mapping.
The caller chooses the primary cluster and provides both the rate
clock and a `watchdog::Router`. The Exynos PMU provides this routing
through Arm monitor calls.

`start` saves timer state and PMU routing, then programs each window
and reload before enabling counting. A companion warning never refreshes
the primary. `restart` arms a short unconditional reset and leaves the
warning timer stopped. `stop` restores the routing and keeps both
watchdogs disabled. Retry it following an interrupted transition.

## CPU progress

[`heartbeat::Monitor`](src/heartbeat.rs) implements the
[GS per-CPU watchdog](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/hardlockup-watchdog.c).
Set `Policy` from the platform's sampling interval, opportunity count
and effective panic policy. Schedule a pinned timer on each participating
core, call `online` with the initial clock reading, and serialize `tick`
notifications. Stop the timer before `offline`, including when suspending
the last CPU. Each core periodically checks its next online peer. The
monitor returns one alert per stall and leaves the response to the host.

## Verification

T1 checks timer quantization, divider range and the warning ratio.
T2 uses two virtual timer windows and the PMU model, including firmware
fault injection, suspend, reset, access auditing and removal. The WASI
example exercises the paired interrupt. T3 proves control fields, warning counts,
peer selection and sampling deadlines. All 15 tests passed under Miri,
including 109 removal points. The CPU monitor matched the Linux C routines
over 1,048,576 transitions, including 49,395 stall reports across 64
sampling policies. Operations are synchronous and the timing bench
is compile-only. The model latches interrupts and counts reset requests.
Actual reset propagation, debugger gating, and out-of-window writes
are outside the model.
