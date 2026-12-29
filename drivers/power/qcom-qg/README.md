# halos-qcom-qg

## Scope and layout

Qualcomm PMIC5 QG, including PM7250B, over any `spmi::Spmi` adapter.
The [LineageOS Qualcomm power drivers](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/power/supply/qcom)
supply the register and measurement definitions.

| Layer | Reference | Coverage |
| --- | --- | --- |
| `ctrl`, `wire` | `qpnp-qg.c`, `qg-util.c`, `qg-reg.h`, `qg-defs.h` | ADC ranges, presence, sticky events, S2 cadence, sleep thresholds, parallel sense, voltage, burst current, OCV, ESR, FIFO and signed accumulator |
| `profile`, `parallel` | `qg_config_s2_state`, `qg_parallel_status_update` | Fast, low and sleep cadence, thresholds and shunt handoff |
| `sdam` | `qg-sdam.c`, `qg_store_soc_params` | Shutdown record, flash OCV, boot voltage, cycle buckets, learned capacity, ESR deltas and age |
| `lut`, `boot` | `qg-battery-profile.c`, `qg-profile-lib.c`, `battery-profile-loader.c`, `qg_determine_pon_soc` | Resistance and age lookup, OCV, capacity, slope, Y/Z coefficients and PM7250B startup |
| `charge` | `qg-profile-lib.c`, `qg-soc.c` | Optional OCV interpolation and signed charge integration |
| `soc` | `qg-soc.c`, `qg_charge_full_update` | Taper, low voltage, discharge correction, alarms and full hold |
| `learning` | `fg-alg.c`, `qg_parse_cl_dt` | Eight cycle buckets, charge qualification, full and weighted capacity learning |
| `remaining` | `fg-alg.c`, `qg_get_ttf_param`, `qg_get_power` | Power, time to full and time to empty |

Use only the QG-assigned retention page. Select an OCV curve for
the actual battery and temperature. The gauge reports positive
discharge current. `Charge::pack` combines the estimate with a
recent sample and an external temperature in millidegrees Celsius.
The resulting `charger::Pack` uses positive charge current. Account
for each FIFO or partial batch once. The caller controls
pulse eligibility, cooling time and filtering across
measurements. Recover interrupted holds through `start`.

After verifying the current pack identity, use `Controller::flash_supply`
for a WLED or camera pulse. Provide the retained `Storage`, RTC seconds
and a maximum acceptable age. This combines a qualified OCV and internal
resistance with a fresh held current sample in `charger::Battery` units.
Discard the result after the pulse or any pack change. Missing, expired,
future or zero-source records return `None`.

After draining any sticky removal and discarding the old pack data,
pass the ADC5 `channel::Bias` adapter and the ratiometric BAT_ID
channel to `Controller::battery_id`. Presence and sticky removal are
checked on both sides of the conversion without clearing events.
A ground or open reading returns `None`. Any removal invalidates
the reading, even if the next pack is already present.

`lut::BatteryId` exposes the measured microvolts and resistance in
ohms. Use its `profile` method for a caller-supplied list of nominal
resistances in kΩ. Qualcomm profile lookup rounds down and Oplus
rounds to nearest. When the resistance is already known,
`lut::select` applies the Qualcomm convention. Use only pack data
approved for the attached cell. Give each voltage table its own temperature axis in
whole degrees Celsius and descending SOC rows in basis points.
`lut::Ocv` consumes 100 µV units. FCC tables use mAh. Provide a
millidegree temperature to each lookup. For PM7250B, pass S7, the
charge and discharge curves, float and cutoff thresholds and a
qualified shutdown record with RTC time to `boot::Limits::estimate`.
Without a reliable RTC or pack match omit the record. Store a fresh
snapshot separately after writing the selected monotonic SOC.

Call `setup_ocv` during full PMIC5 gauge initialization. `wait_ready`
retrieves S7 on insertion. The explicit `reset` path needs an idle
charging system and a rested cell. Service sticky events before sleep.
`suspend` returns any preceding FIFO samples. On `resume` check pack
events and the latched completion, drain pending work, then `retime`
when ready. Sleep exit current is programmed relative to entry.

`parallel::Sensor` implements `charger::secondary::Sense` for a gauge
sharing the primary PMIC bus. Choose shunt wiring explicitly. The shunt
and cadence handoffs freeze the measurement engine once, capture the
old FIFO and partial accumulator, then change and verify the fields.
After interruption, release the hold through `start`. The sensor
delivers completed batches on retry. Direct callers should consume
`take_interrupted` once. Discard data from a removed pack.

Inspect `Storage::marker` before loading history. `clear_pack` erases
the QG pack region on explicit request. It preserves the separate PBS
boot voltage. History updates commit the marker after readback. Keep
a copy for retry on failure. Shutdown records have a separate VALID
flag and can be invalidated without changing counters.

## Reporting and learning

Use one `soc::Tracker` per pack. Seed it from qualified power-on or
retained data. Give `observe` one system estimate per fresh sample. The
system estimate describes usable charge. The raw battery estimate drives
the optional discharge correction. Both use basis points. Pass the
charger state and time including sleep to `poll` on status changes and
at the next alarm. A full hold can keep the displayed percentage at
100 while the monotonic register falls. A recharge request is a hint
for the charger owner. Check eligibility independently.

Write `Report::monotonic` with `Controller::set_soc`. `Controller::soc`
reads it back, for a client that only displays what the last owner left.
With `Controller::observe` such a client needs no write access at all.
`Controller::since` gives it the completed FIFO entries to count the charge
itself. Retry the same
value on a bus error. Use `Report::percent` for display. Configure
voltage and taper scaling only from the pack limits. The interpolation
multiplies in 64 bits. This avoids signed overflow in the C taper
calculation when the current spans several amperes.

Use `learning::Cycles` on charger and monotonic SOC changes. Its
bucket counts saturate at 65,535. Supply a continuous coulomb count
and raw battery SOC to `learning::Capacity` for learning. Choose
ordinary or weighted learning and the appropriate qualification
limits. Abort on a counter reset. Stage the result in the same
`History` as the cycle counts before committing. Initialize a new
learner from the retained mAh value after a restart. An unfinished
charge excursion and sub-mAh precision do not survive the restart.

`remaining::Estimator` uses a ten-sample median and the normal
constant-current and constant-voltage model. Supply the effective
capacity, resistance, charge voltage and termination current. Pass
charger changes to `power` and schedule fresh readings at `next`.
The first delay is 35 seconds after connection or 5 after removal.
A 500 mA change relative to the median restarts current sampling at
one-second intervals. Time estimates are for display.

## Verification

65 tests and 13 Kani harnesses. T1 and T3 cover cadence, conversion,
charge scaling and SOC. T2 uses `halos-qcom-qg-model` for both ranges,
measurement holds, sticky interrupts, signed accumulator, absent pack,
ESR and S7 timeout, shunt cancellation, timed scaling, cycle learning, interrupted retention
writes, power-on selection, sleep voltage to FIFO integration and estimator resets.
[Pack identification](tests/identity.rs) covers both rounding choices, an
intervening battery swap and cancellation after all seven transfers.
The conversion matched `qpnp-qg.c` on all 65,536 ADC words and every
microvolt from zero through 1,875,000 in an external comparison.
Seven removal sweeps on the PMIC arbiter cover 943 MMIO accesses with
fence and sync audits. Debug x86-64 Send futures measure 784 bytes
for start, 920 for configuration, 1000 for snapshot, 936 for ESR,
800 for retention writes, 992 for flash supply, 952 for shunt transfer, 1072 for suspend,
688 for resume, 1048 for reset and 808 for history writes. Criterion
builds sample and interpolation benchmarks. The WASI example measures
net discharge over a partial FIFO.

## Known gaps

No QG Lite, voltage-only mode, userspace battery algorithm, pack
authentication, stepped voltage charging estimates or shutdown policy. The interpolation
and integration helpers require caller-supplied data and a validated
start point. No physical calibration or pack tests.
