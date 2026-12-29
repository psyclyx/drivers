# halos-gs-tmu

Tensor TMU v3 thermal service and pending-probe MMIO, from
[gs_tmu_v3.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/thermal/samsung/gs_tmu_v3.c) and
[exynos_acpm_tmu.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/thermal/samsung/exynos_acpm_tmu.c).

Configure and service each zone through the four-word ACPM plugin.
Use the read-only monitor to find asserted probes in interrupt context,
then service the owning zones from the worker. The caller provides the
zone mapping, trips and governor parameters. Firmware controls the
sensors and clears events. Recovery after an interrupted residency
snapshot thaws the firmware counters. Trace decoding takes a stable
caller-owned SRAM copy.

Use `calibration::Calibration` with a decoded ECT THERMAL or PIDTM
entry. Apply offsets to the original trip template. Preserve the
returned hotplug and limit latches in the worker. Their inputs are
whole degrees Celsius. The optional host `pi::Pi` loop uses
millidegrees and milliwatts. Its integral limit is the Q10 word
stored by the Linux driver. Shift a platform integer limit left
by ten, or use the raw ECT word. The firmware path programs gains
through `Zone::select` and publishes the selection last. Give either
the firmware or host control of the loop at a time. A failed write
can leave partial gains, so repeat the sequence before enabling.

For a live change on an enabled zone with trip handling active,
use `Calibration::thresholds` with the original template and signed
millidegree offsets, then `Zone::retune`. Firmware keeps the initial
hysteresis, even when an offset lowers the rise below its width.
The driver pauses the trip control or, on older firmware, the whole
zone. On interruption restore the transport promptly, call
`Controller::thaw` and retry with absolute thresholds.

Use `Zone::mpmm` for the firmware release level, throttle level and
per-core enable byte. This byte is distinct from `Policy::mpmm`, which
selects firmware control. Bind the CPU set and level register with
`mpmm::Cluster`. Convert physical CPU subsets with `local`, and use
`status` on a shared SYSREG_CPUCL0 view to read the hardware level
and local mask. See the [cluster registers](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/soc/google/gs_tmu_v3.h).
Repeat all three firmware writes after an interrupted change.

T1 covers messages, signed coefficients, tables and trace samples.
T2 includes trip handling, per-probe read faults, shared-line scanning,
an ACPM mailbox, six MPMM cancellation points, three rejected commands,
all three CPU register banks and snapshot failure at each command.
Live trip tests interrupt both firmware paths at 14 RPC boundaries.
Removal sweeps cover the 16 monitor reads and both cluster reads.
T3 checks signed offsets, CPU mask translation, LUT round trips, message fields, hysteresis,
PI bounds and governor selection.

[Zone control](tests/plugin.rs) and [governor](tests/calibration.rs)
futures over a four-word ACPM queue are `Send` with `Sync` registers.
In an x86-64 debug build they take 552 bytes for init, 496 for service,
664 for residency, 568 for governor selection, 472 for MPMM, 528 for
retuning and 504 for stop.

Criterion builds without running. A differential test against the compiled Linux PI routine
matched one million samples. An independent comparison of 21 thermal
commands against the compiled Linux routines matched all 1,376,256
four-word requests. The fixtures use synthetic ECT values.
Sensor accuracy and thermal response remain unverified on hardware.
