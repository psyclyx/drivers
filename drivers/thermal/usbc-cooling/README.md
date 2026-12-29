# halos-usbc-cooling

## Scope and layout

Type-C connector thermal isolation and unplug qualification. The
reference is [Google usbc_cooling_dev.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/usb/typec/tcpm/google/usbc_cooling_dev.c).

`timing` classifies an optional cached thermal zone, measures the
unplug interval and handles clock saturation. `ctrl` accepts a binary
thermal vote or a missing reading, drives `charger::Gate` and reports
alarm deadlines, trip, hysteresis and clearance times.

Adopt a known port state. Block immediately on hot or stale samples.
Once cool, briefly enable contact detection with the inlet inhibited.
Every positive contact edge revokes the unplug interval, even when the
cable disappears again before the next alarm. An early negative reading
cannot qualify unplug. A new hot vote cancels the probe. After two or
more negative observations spanning strictly more than the configured
interval, restore normal role handling. A completed release produces one
notification. Stop or recover isolates the port.

## Verification

Eleven tests. T1 exercises signed thermostat inputs. Three T3 Kani
harnesses check hysteresis, strict unplug qualification and clock
overflow. T2 includes timed CC and VBUS detection, transient reattach,
missing readings, repeated trips, cancellation, removal and a failed
release. The integrated test uses MAX77759, simulated GPIO and an Exynos
USI I²C adapter. It audits fences and syncs and removes the controller
at each of 3790 MMIO accesses from startup through trip, two contact
checks, release and shutdown. Debug x86-64 Send futures over the contact
model measure 376 bytes for step and 320 for stop. The WASI demo runs
a full cooling cycle. The Criterion target builds thermal vote and
connection notification benchmarks.

## Known gaps

The host owns thermal calibration, voting, wakeup alarms, external
power isolation and physical notifications. Continuous unplug depends
on these notifications reaching the worker. The clock must advance
through suspend. No physical connector, charger or thermal validation.
