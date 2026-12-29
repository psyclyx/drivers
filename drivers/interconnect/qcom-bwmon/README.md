# halos-qcom-bwmon

## Scope

Qualcomm BIMC v4 (MON2) and v5 (MON3). Implements the timed sampling and IRQ paths of
[bimc-bwmon.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/devfreq/bimc-bwmon.c).
For the two-bit action encoding see
[icc-bwmon.c](https://github.com/torvalds/linux/blob/master/drivers/soc/qcom/icc-bwmon.c).
Version 5 follows `drivers/soc/qcom/dcvs/bwmon.c` and `bwmon.h` of the
OnePlus 15 kernel and `icc-bwmon.c` for its 20-bit window field. It is the
same programming model in another register order, so it is a second
`regs::Layout` and `Controller::v5` in this crate. It has its own interrupt
instead of the global bank, no throttle field, and clear registers that
have to be written back to zero.

On the OnePlus 15 (SM8850) `ddr@31091000` is version 5 with SPI 81.
`llcc-gold` (0x310b3400, global 0x310b3300) and `llcc-prime` (0x310b7400,
global 0x310b7300) are version 4 with port 0 in their own global banks and
one shared interrupt, SPI 581: offer it to both handles. All count 64 KiB
at 19.2 MHz.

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

Nineteen tests cover rate conversions, filtered traffic,
interrupt races, rejected enable writes, suspend and resume, adaptive votes through
the Qualcomm ICC driver, cancellation and removal at all 152 register
boundaries of version 4 and at all 86 of version 5. Kani covers zone selection, count extension, rate conversion,
feedback limits and smoothing. Register control is synchronous. x86-64
debug futures over the path model measure 192 bytes for flush and 232
for release.
WASI runs a timed high-zone sample. Criterion covers zone selection
and peak conversion.

## Known gaps

The model exercises timer and counter logic with synthetic transfers.
Counter granularity, throttle behavior and interrupt latency remain
unverified on hardware. V1, V2 and V3 have another programming
model and are not covered. `icc-bwmon.c` declares the thresholds and peaks
as 12-bit fields, the vendor driver writes up to 16 bits at 64 KiB per
count. The driver follows the vendor. The secondary memory-latency vote of
the vendor governor (`qcom,secondary-map`) is left to the caller.
