# halos-qpnp

## Scope

Qualcomm PMIC peripheral drivers over any `spmi::Spmi` adapter. Each function borrows the bus in a worker.
All references below are in the
[LineageOS SM4350 kernel](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers).

| Component | Linux source | Behavior |
| --- | --- | --- |
| PM6350 PON | `input/misc/qpnp-power-on.c` | generation, debounce, pulls, power and RESIN reports |
| PMIC GPIO | `pinctrl/qcom/pinctrl-spmi-gpio.c` | bank geometry, direction, output, pulls, buffers and voltage source |
| PMK8350 RTC | `rtc/rtc-pm8xxx.c` | coherent seconds, calendar, clock enable, write gate and one-shot alarm |
| PM7250B vibrator | `leds/leds-qpnp-vibrator-ldo.c` | millivolt setpoint, bounded ready wait, deadline and stop |
| Temperature | [qcom-spmi-temp-alarm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/thermal/qcom/qcom-spmi-temp-alarm.c) | Gen1 and Gen2 comparators, hysteresis, ADC acquisition and critical trips |
| SDAM | `nvmem/qcom-spmi-sdam.c` | byte windows, block sizing and protected metadata |
| SM8850 PMICs | `thermal/qcom/qcom-spmi-temp-alarm.c`, `pinctrl/qcom/pinctrl-spmi-gpio.c`, `soc/qcom/pmic-ecid.c` in the SM8850 vendor kernel | GPIO banks, independent temperature stages, die identity |
| Restart reason | `power/reset/qcom-reboot-reason.c` in the SM8850 vendor kernel | reason for the boot firmware, with the Oplus codes |
| Voltage adjustment | `soc/qcom/qcom_voltage_adj.c` in the SM8850 vendor kernel | rail voltage indices for the next boot |

Supply the slave IDs, peripheral pages, interrupt routes, key mapping,
RTC write permission and voltage limit from platform data. Keep the
comparator enabled for wake. Program only cells assigned to the caller.

Schedule `Vibrator::service` at the returned deadline. A stale timer
after a retrigger leaves the later request running. The driver checks both
voltage bytes before enabling the LDO and verifies the enable bit after
each change. After cancellation or a failed stop, call `stop` again as
soon as the adapter recovers. An outstanding deadline remains visible
until the LDO is confirmed off.

For a latched key interrupt use `Controller::reporter` and keep one
`input::Reporter` per PON. It reads the configured debounce period from
the PON or separate Gen3 PBS page. Only power key events after a release
are suppressed. `Report::Tap` represents a press and release that already
finished before the worker could read the input. Poll with `keys` for
raw levels. Restart the reporter after changing the debounce interval.

For an ordinary GPIO use `Pin::configure`. For a mux or electrical
change, populate just those fields in `pins::Settings` and use
`Pin::apply`. The driver validates the probed subtype before writing.
The 4CH and 8CH versions share direction and output fields. LV and MV
have separate output selectors, FUNC3 and FUNC4 and ATEST routing.
DTEST inputs and outputs use distinct encodings on the two layouts.
The output value selects inversion when a hardware function drives
the pin. `Pin::set` accepts only an enabled software output.

`Pin::disable` sets high impedance. Request `enabled: Some(true)` to
reconnect the pad after loading new fields. Each changed field is
read back. Use `Pin::save` before a handoff and retain the image until
`Pin::restore` succeeds, including across worker cancellation.

SDAM implements `nvmem::Reader` and `nvmem::Writer` over the shared
SPMI adapter. Cell offsets are absolute PMIC bytes beginning at 0x40.
For a candidate child page `monitor::Sdam::probe_typed` first checks
peripheral type 0x2e as in Linux `qpnp-smb5.c`, then sizes the window.
Use `probe` directly for an already identified provider.

## RTC alarms

[PMK8350](tests/clock.rs) uses separate clock and alarm pages. Enable
the counter with `start`, then program the comparator with `set_alarm`.
The driver checks its readback before unmasking. Use `alarm_irq_enable`
to arm a stored deadline or to cancel and clear it. On a fired alarm
take the arbiter interrupt, run `Clock::ack` from the bus worker, then
call the arbiter's `on_irq`. Acknowledgement leaves the deadline intact.
The model connects both pages to one wrapping counter, feeding the
interrupt through the QPNP latch and the SPMI arbiter.

Keep `allow_set` false on platforms that reserve time setting to
firmware. When authorized, `set_time` saves both enables before gating
the clock. If `needs_time` is true after an error or cancellation,
recover the bus and retry `set_time` with a fresh timestamp. The
original enables remain saved until both have been restored. Retry a
failed alarm update or acknowledgement before unmasking its parent.

## Temperature alarms

Use `monitor::Thermal` for read-only stage snapshots. `TempAlarm` also
handles interrupt-driven sampling, critical trip programming and a
`thermal::Zones` cache. Select the source and control policy explicitly.

* `Stages` reports a stage-based estimate with 2 °C hysteresis on
  transitions. Stage zero at startup uses Linux's 37 °C initial estimate.
* `Adc` reads the stage then requests a conversion through
  `thermal::Sensor`, for example `qcom_vadc::channel::Thermometer`.
  A nonzero stage sets a lower bound on the sample. The cache stays
  empty until the first successful conversion.
* `Observe` preserves firmware configuration. `Hardware` programs the
  comparator while retaining autonomous shutdown. Only use
  `Supervised` with a running thermal worker that handles critical trips.
  It follows Linux's revision limits on transferring stage-two shutdown
  responsibility to that worker.

The driver verifies comparator enable before a handoff and preserves
unrelated bits. It initializes the estimate against the selected
threshold. The Linux startup sequence samples the old threshold first.
Mask the parent interrupt and stop before suspending the worker.
After a cancelled request, recover the bus and ADC then call `stop`.
Keep the worker active until stop confirms the PMIC has resumed
autonomous shutdown. Retry a failed stop. Restore with `start`.

## SM8850 PMICs

`pins::Pmic` gives the GPIO bank of PMK8850, PMH0101, PMH0110, PMIH010x,
PMH0104, PMD802x and PMR735D. Subtypes 0x12 to 0x15 use the LV and MV
layouts of the older parts.

`StageAlarm` drives the two blocks whose stages have separate thresholds.
Gen2 v2 takes three DAC codes in steps of 0.625 °C. The lite block has
two thresholds of four steps each and its middle stage has no comparator.
`TempAlarm` rejects both blocks, as its single threshold field is at a
different register there. `ident::Ecid` reads the 12-byte die identity.

## Restart reason

`restart::RestartReason` stores why the phone restarts, for example
`Reason::Recovery` or `Reason::Bootloader`. The record is bits 1 to 7 of
byte 0x48 in `sdam@7100` of PMK8850, slave ID 0 on the first bus. The
PMK8350 and PMK8550 device trees describe the same cell.

| Codes | Commands |
| --- | --- |
| 0x01 to 0x06 | `recovery`, `bootloader`, `rtc`, `dm-verity device corrupted`, `dm-verity enforcing`, `keys clear` |
| 0x21 to 0x26 | `silence`, `sau`, `rf`, `wlan`, `mos`, `ftm` |
| 0x27 to 0x2a | `kernel`, `modem`, `android`, `safe` |
| 0x2b to 0x2d | `sbllowmemtest`, `sblmemtest`, `usermemaging` |
| 0x3e | `other` |

To restart into a mode:

1. Get the reason with `Reason::from_command`.
2. Await `write` while the SPMI bus still works, before shutting devices
   down. Linux does this in a reboot notifier of priority 255, ahead of
   `device_shutdown`.
3. Quiesce the devices, then call `Controller::system_reset` of
   [psci](../../power/psci). Linux resets last, from its restart handler, with
   `SYSTEM_RESET` unless a warm reboot was asked for.

Bit 0 must be kept: the cell is `bits = <1 7>`, and the NVMEM core reads the
byte first to preserve it. No source says what the bit is for.

Differences from Linux: the byte is read back, and errors are returned.
Linux ignores a failed write and restarts anyway. An unknown command is
`Invalid::RestartCommand`, where Oplus stores `other`. A caller that wants
that passes `Reason::Other`.

A restart without a command stores nothing in Linux, so an old reason stays
unless the firmware clears it. Whether it does is not in the source. `edl` is
not a reason: `qcom-dload-mode.c` requests that mode through the secure
monitor. What the firmware does for the Oplus codes is unknown, and 0x2e is
one it stores itself after a failed memory test, by a comment in the table.

## Voltage adjustment

`voltage::VoltageAdjust` reads and writes the SDAM byte of PMK8850 that asks
the boot firmware for other rail voltages. It has one index for the CPU rails
and one for the other rails, each 0 to 7 with a valid bit.

The caller must name the `Row`. The OnePlus 15 node only says `qcom,vadj`.
Linux has no register for that entry and returns `-ENODEV`, so its driver
does nothing on the phone. The register for SM8850 comes from the
`qcom,vadj-canoe` entry: 0x7151. Do not try another row. The one of Malabar,
0x7176, is the `alarm-log` cell in the phone's device tree.

`set_next_boot` is the only call that writes. **It changes rail voltages at
the next boot and may keep the phone from booting.** Nothing in the source
says:

- which voltage or offset an index stands for, or whether index 0 is the
  normal voltage
- which rails belong to the global index
- whether the firmware of this phone reads the record, checks it against the
  chip, or clears it after use
- how to take a request back. Linux always sets both valid bits

After a write `read` returns the request, not the voltages in force. Unlike
Linux, `set_next_boot` reads the byte back, and `read` tells an index without
its valid bit apart from index 0.

## Verification

61 native tests and eleven Kani harnesses. The SM8850 parts are model-only:
nothing here ran on the phone. T1 and T3 cover addressing,
ranges, stage bounds, threshold selection, hysteresis, key timing and
motor rounding. GPIO tests cover mux encoding, open-drain release,
locked fields and interruption at all 39 handoff transfers. With zeroed
pad state a comparison against `pmic_gpio_set_mux` and
`pmic_gpio_config_set` matched the final control bytes for 130,135
valid requests and the rejection of 66,482 invalid requests. T2 exercises key sequences, GPIO, RTC rollover, motor,
SDAM, ignored control writes and cancellation at 18 thermal commands.
RTC tests interrupt all 12 time-setting transfers with an idle comparator
and all 17 with an armed comparator.
Motor tests interrupt all 13 transfers across start, retrigger and stop,
delay replies past the deadline and simulate ignored writes. Key tests
reject ignored pull and debounce settings before reporting any input.
The two arbiter audits check ordering and removal at 312 PMIC accesses
and 84 accesses through the combined alarm and ADC drivers.
The voltage record is tested with every pair of indices, each row, a lost
write, bus errors, a drop after both transfers and removal at 23 accesses
through the v8 arbiter.
The restart reason is tested with every command and both values of bit 0,
every stored byte, a lost write, bus errors, a drop after each of its three
transfers and removal at 23 accesses through the same arbiter.
A differential run matched the linked Linux thermal functions for
3,200,160 threshold settings and 15,728,640 temperature readings.

| Send future on debug x86-64 over the SPMI arbiter | Bytes |
| --- | --- |
| PON start, keys, reporter, dispatch | 816, 616, 608, 672 |
| GPIO probe, GPIO apply, RTC read, motor start | 584, 888, 632, 832 |
| RTC set, alarm set, enable and acknowledge | 768, 784, 752, 752 |
| Alarm start, critical trip, stop | 880, 888, 744 |
| Stage estimate, ADC-backed sample | 656, 1,072 |
| Voltage record write, read | 632, 608 |
| Restart reason write, read | 624, 608 |

Criterion builds LDO and thermal benchmarks. `qpnp_wasm_demo`
reads a power key and observes a temperature transition.

## Known gaps

The PMIC watchdog node of the OnePlus 15 (`pon_pmicwd@1500`) is not driven. No
published driver binds `oplus,pmicwd_qpnp-power-on`. `qpnp-power-on.c` only
prints the two timer registers in the bark interrupt and then panics, the
node has no interrupt, and `qpnp_pon_wd_config` refuses Gen3 blocks.

See [qcom-pshold](../../power/qcom-pshold) for watchdog routing and
reset programming. PBS triggers and motor overdrive are outside this driver.
The caller handles parent interrupts, bus serialization, analog
calibration and thermal policy. No T4 device results.
