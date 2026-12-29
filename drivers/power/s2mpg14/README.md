# halos-s2mpg14

Samsung S2MPG14 main and S2MPG15 secondary PMICs. Bind one banked
I²C bus per chip. The ACPM integration test exercises both devices
sharing a mailbox through independent Speedy channel selectors.

| Component | LineageOS reference |
| --- | --- |
| Identification and IRQ dispatch | [S2MPG14 core](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/mfd/s2mpg14-core.c), [IRQ](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/mfd/s2mpg14-irq.c), [S2MPG15 core](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/mfd/s2mpg15-core.c), [notifier](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/mfd/s2mpg15-notifier.c) |
| Pin and key controls | [GPIO](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/mfd/s2mpg1415-gpio.c), [power key](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/input/keyboard/s2mpg14-key.c) |
| Rails and mode selectors | [main regulator](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/regulator/s2mpg14-regulator.c), [secondary regulator](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/regulator/s2mpg15-regulator.c) |
| Time, alarm and reset | [RTC](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/rtc/rtc-s2mpg14.c) |
| Power, current and temperature | [main meter](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/regulator/s2mpg14-powermeter.c), [secondary meter](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/regulator/s2mpg15-powermeter.c), [thermistors](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/thermal/google/s2mpg15_spmic_thermal.c) |

The platform assigns rail and pin ownership, ADC inputs and calibration.
Drain read-to-clear sources from a serialized worker. A failed read may
already have consumed some events. Coordinate thermistor setup with
meter sampling because the reset interrupts the accumulation interval.
`Timeouts::LINUX` provides the RTC, meter reset and channel settling
delays. If thermistor setup or a shared meter reset is interrupted,
quiesce the bus. Finish `recover_ntc`, `stop` or `start` before using
the meter. The controller waits out an acknowledged write's original
delay. A missing reply requires a full delay from recovery. When
thermistors were involved the controller leaves the inputs disabled
and restores and verifies the shared measurement fields and filters.
A meter-only reset completes the enable without changing the filters.
The model checks digital sequencing. Electrical limits, pack policy and
the actual thermal response are outside the model.
Use [`odpm::Plan`](src/odpm.rs) to select twelve power inputs, the
internal and external rates, shunt resistances and a set of channels to
disconnect during sleep. Start one `Counter` per PMIC. Schedule captures
early enough to finish before `deadline` with a clock that includes
suspend. A start discards the inherited interval. A refresh commits all
twelve totals together. Suspend snapshots before disconnecting the
selected inputs. Resume restores their routing and excludes them from
the sleep interval. Shared buck monitors stay enabled for other channels.
Use `filtered` for current or power readings without consuming energy.

The [Linux ODPM driver](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/iio/power/odpm.c)
estimates the internal sampling rate from the time between capture
commands. The counter exposes the same estimate and the reason for
using a nominal rate. On `Source::Fast`, coordinate `reset_meter` with
the thermistor user. A reset waits for fresh conversions before restoring
the filters. Call `Counter::start` after reset, NTC reconfiguration,
an interrupted capture or a failed routing change. Totals retain any
complete interval, including one committed immediately before a failed
suspend. Do not run independent accumulator requests between captures.

The [energy tests](tests/odpm.rs) cover all 79 regulator outputs,
104 suspension points and 17 failed firmware commands. A separate
comparison with the Linux meter and ODPM functions matched all 524,288
intervals across 79 internal and six external inputs. It checked
resolutions, sampling frequency, reset decisions and energy in
microjoules. The model latches injected sums and consumes each interval
once. It cannot measure shunt tolerance or real oscillator drift.

All active thermistors share one first-conversion deadline. Filtering
stays bypassed until every selected input has a nonzero code. Readings
from disabled inputs are rejected. Supply a calibration curve in ADC
codes to `ntc::Thermometer`. Conversion rounds toward the hotter point
before reducing trip codes to their top eight bits. The Google conversion
functions gave identical results for 4,096 ADC codes and 158,268 trip
temperatures within the reference curve.

Program an independently specified hot limit with `ntc_fault`.
Use `ntc_warnings` for a fixed `thermal::Window` without touching the
fault setting. Missing edges select calibration endpoints. The caller
owns the interrupt mask in this mode. For a change between disjoint
windows the driver moves the outward comparator first so a partially
written pair stays ordered.

For dynamic windows call `watch_ntc` with the enabled thermal trips.
It takes over both warning bits on the selected channel and preserves
all other interrupt sources. Look at `Watch::needs_poll` on every
sample. When a trip and the observation share a comparator byte, or
both warnings would quantize to one code, schedule fresh conversions
and repeat the call. Keep the parent masked through recovery and
service pending events before unmasking. Restart with `start` if
a mask update failed or was interrupted. The independent hardware
fault continues to use its original limit.

For diagnostics, `ntc::Monitor` retains five distinct readings. Set the
outlier limit explicitly. Its optional 30-second hold affects only
`Reading::reported`. A first reading has no previous sample to substitute.
Use `Reading::temperature` or `thermal::Sensor` for thermal control.

RTC scratch byte one holds [USB status](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/power/mitigation/google_bcl_votable.c)
and the [overcurrent timeout](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/power/mitigation/google_bcl_core.c).
Use `retained` at boot and `update_retained` to replace only the
requested flags. The update verifies the selected bits and retries missed
writes at 5 ms intervals for up to 20 ms. A bus error returns immediately.
Recover the adapter and repeat the request after cancellation.

The main PMIC has two RTC comparators. Program the selected fields
with `set_alarm`. Enable delivery with `alarm_irq_enable` and check
`Slot::source` in the event word. Both comparators use the same update
strobe. Each operation refreshes the shadow before staging a change and
checks the committed bytes. Retry interrupted programming to finish the
selected slot. Read pending status before draining the interrupt group.
Interrupt updates verify the implemented mask bits with the parent
masked. If a mask update is interrupted, recover the bus and use
`start` to restore the last confirmed enables before retrying.

The [mailbox test](tests/acpm.rs) advances the PMIC clock through the
ACPM service, including a leap-day rollover, a masked pending alarm and
a daily wakeup. The model latches comparator and periodic signals in
INT2 until the group is read. It uses that latch for the alarm status
bits. Electrical timing and alarm pulse duration need hardware checks.

Configure power-control selectors, buck protection, warning comparators
and reset timers only for fields the caller owns. Read back a comparator
with `warning_config`. All these writes verify the fields they change.
Retry a failed table update in full. Earlier ACPM commands may already
have taken effect. The two PMIC register images matched the Linux
regulator routines for 131,072 configurations, including the reference
device-tree settings. [Fault tests](tests/protection.rs) cover every
routing and protection byte, all eight routing commands across both
chips and 32 interrupted comparator transfers.

The controller implements `gpio::Input` and `gpio::Output` on the
borrowed PMIC bus. Program a local output with `Controller::pin`
before driving it. An output read checks the latch. For a second
device on a different bus, see the [camera supply integration](../slg51002/tests/supplies.rs).

Use `supply::Switch::new(chip, rail, Mode::Normal)` to lend an
already voltage-configured rail as a `regulator::Level`. The Linux
[initial mode mapping](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/regulator/s2mpg14-regulator.c#L34-L46)
uses normal mode for an initial value of zero on a subsequent enable.
`Mode::Off` disables the rail directly. Keep one switch
per physical output and borrow `supply::Power { pmic, bus }` once for all
outputs on that chip. Zero withdraws a request, one enables the selected
mode. Ensure the corresponding external control remains active before
using `Standby` or `Mif`. To arbitrate multiple users of one rail, start
with a withdrawn supply, use `regulator::Manager` per rail and reconcile
an interrupted write or settle with `Manager::recover` before reusing it.

Use `supply::Levels::new(switch, voltages)` when consumers vote for
different minimum voltages. Each positive level indexes one entry in
ascending selector order, starting at one. Every consumer sharing a rail
must tolerate the higher levels. The provider verifies both selector and
mode. A slew rate in an entry also enables ramp delays. Keep the provider
and controller after cancellation. The PMIC retains the delay for direct
operations and shared votes. Quiesce an interrupted transfer before
retrying. After a lost reply, allow the full interval from recovery.
If only the wait was interrupted, the driver finishes the original
deadline before another rail write, start or stop. To wait explicitly,
call `Controller::settle`. Recheck the register after a lost reply.

An external comparison with the compiled regulator tables on both
chips matched all 79 descriptors, 10,368 selectors and 244 initial
mode encodings supported by the hardware fields. The test excluded
standby and MIF requests on outputs with only one enable bit.

T1 covers rail selectors, time and meter conversion. T2 includes both
PMICs over ACPM, GPIO, alarms, thermal trips, overcurrent events, parent
level reassertion, VGPIO receiver loss and a four-access interrupt audit
with removal. Supply tests exercise all 79 outputs, shared registers,
readback failures, cancellation and recovery. Thermistor tests interrupt
all 21 bus transfers, retry interrupted cleanup and detect an ignored
sampling-rate change. The [timing tests](tests/ntc_timing.rs) check
four inter-write delays, interrupted recovery, reset on both PMICs
and interaction with an unfinished regulator enable. Warning and
fault writes cover 17 interruptions.
Dynamic monitoring retries 16 more, including interrupt mask recovery.
The [clock tests](tests/clock.rs)
interrupt 19 transfers of a two-phase alarm change. Retained flag
updates cover two interruption points and a 421-access ACPM removal
sweep. There are 73 tests and 11
Kani harnesses with T3 proofs for packed fields, event limits, switch level
selection, ordered voltages, warning encoding, RTC interrupt masks, retained flags,
frequency selection, warning order, channel masks and filtered sample bounds.
The benchmark compiles with all targets.

The [PMIC](tests/acpm.rs) and [energy counter](tests/odpm.rs) control
futures are `Send` with `Sync` registers. Sizes in bytes on x86-64 in
a debug build include the Speedy PMIC adapter and a four-word ACPM queue.

| Operations | Bytes in the same order |
| --- | --- |
| Start, stop, events | 1024, 1008, 840 |
| Read time, update retained data, program alarm, mask alarm | 856, 888, 1000, 1008 |
| Regulator mode, switch, voltage | 832, 864, 984 |
| Accumulation, thermistor setup | 1096, 1120 |
| Warnings, fault, rearm | 904, 824, 1128 |
| Energy counter start, refresh, suspend, resume | 1080, 1184, 1192, 1208 |
