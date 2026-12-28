# pure-qcom-pmic-telemetry

## Scope

Three records that Qualcomm PMIC firmware keeps in SDAM pages, as found on
the OnePlus 15. The sources are in the SM8850 vendor kernel.

| Module | Record | Linux |
| --- | --- | --- |
| `power` | accumulated power of up to 23 rails | `drivers/powercap/qcom/qti_power_telemetry.c` |
| `panel` | current samples of the AMOLED panel supply in PMD802x | `drivers/hwmon/qti_amoled_ecm.c` |
| `battery` | histogram and extremes of the battery temperature | `drivers/hwmon/qti_btl.c` |

This is a new crate: no other driver has these records, and `qpnp` only
gives raw access to an SDAM page.

## Integration

**Power.** `start` reads which rails are measured and turns the record on.
Call `update` on the first interrupt and `overflow` on the second one, which
must wake the system. `average_uw` is the mean between the last two readings.
`energy_uj` goes on across overflows.

**Panel.** The supply page and the three sample pages are on different SPMI
buses, so `identify` takes the bus of the supply and the other calls the bus
of the samples. Call `collect` with the page index on each page interrupt,
join the batches and take the mean. Stop before the panel turns off.

**Battery.** The firmware logs without the CPU. Codes are ADC5 Gen4
thermistor codes. Convert them with the curve that `pull_up` names.

After an error or a dropped call in a `Changing` state use `stop`, then
`start`. A failed `update` changes nothing.

## Differences from Linux

- Linux repeats a power reading without limit while the firmware restarts
  the record. Here it fails after eight tries.
- Linux divides by the number of whole periods between two readings, which
  is zero for close readings. Here the elapsed time is used and there is no
  mean for no time.
- After an overflow Linux compares the restarted counter with the old one.
  Here the old value becomes zero.
- Linux skips the last panel sample of a page but counts it.
- Linux stores its panel mean at offset 0x61, which is also the position
  register of the third page. Here the mean is only returned.

## Verification

Nine tests and two Kani harnesses, all model-only: nothing ran on the phone.
They cover all three records, restarts during a reading, writes that do not
latch, bus errors, a drop after each transfer of `overflow`, `collect` and
`configure`, and removal at each of 317 accesses through both buses of the
v8 arbiter, with the fence and sync audits. Futures over the arbiter measure
1000 bytes for `overflow`, 920 for `collect` and 888 for `configure`.
`qcom_pmic_telemetry_wasm_demo` reads two rails and the panel.

## Known gaps

- `bob-channels`, whose rails use another period. The phone does not set it.
- The panel supply of PM8350B, which needs register enables.
- The unit of the panel current. Linux names it mA, but nothing confirms it.
- The panel position is taken as the last written sample, as Linux counts it.
- The export of the power data to other processors through SMEM.
