# pure-qcom-bwmon

## Scope

Qualcomm BIMC v4 (MON2). Implements the timed sampling and IRQ paths of
[bimc-bwmon.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/devfreq/bimc-bwmon.c).
For the two-bit action encoding see
[icc-bwmon.c](https://github.com/torvalds/linux/blob/master/drivers/soc/qcom/icc-bwmon.c).
The controller exposes traffic in bytes and bytes per second.
An optional `Governor` implements hardware-window feedback following
[governor_bw_hwmon.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/devfreq/governor_bw_hwmon.c).
It tracks rising traffic, zone ceilings, recent high rates, repeated peaks,
idle hysteresis and downward smoothing. The interconnect provider applies
the OPP-rounded peak and step-rounded sustained request.

## Integration

Supply separate local and global views. Serialize global enable edits
when multiple monitors share a bank. The IRQ handle masks the local
source pending service by the controller. The controller freezes
sampling, combines additional crossings, and acknowledges the monitor
before clearing the global port. Polling uses the same capture path.
The timer, count unit, filter and throttle all come from the caller.

For adaptive sampling, set `Tuning::LINUX` fields and supply the peak
operating points. Initialize with the current peak in MiB/s. Pass
`Governor::zones` to `Controller::start`. Use `regulate` to drain a
window and rearm in one stopped interval. Call `Governor::flush` on a
dedicated interconnect port before accepting the next sample. An
interrupted flush retains its demand. Recover the provider and retry
the flush. Stop sampling before calling `Governor::release`.

## Verification

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Zone precedence and sample conversion | Window counters and interrupt clearing | Event selection and counter widths |

Sixteen tests cover rate conversions, filtered traffic,
interrupt races, rejected enable writes, suspend and resume, adaptive votes through
the Qualcomm ICC driver, cancellation and removal at all 152 register
boundaries. Kani covers zone selection, count extension, rate conversion,
feedback limits and smoothing. Register control is synchronous. x86-64
debug futures over the path model measure 192 bytes for flush and 232
for release.
WASI runs a timed high-zone sample. Criterion covers zone selection
and peak conversion.

## Known gaps

The model exercises timer and counter logic with synthetic transfers.
Counter granularity, throttle behavior and interrupt latency remain
unverified on hardware. V1, V2, V3 and V5 register layouts differ.
