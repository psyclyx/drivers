# halos-smb1396

Single or paired Qualcomm SMB1396 divide-by-two charge pumps.
[LineageOS smb1398-charger.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/power/supply/qcom/smb1398-charger.c) matches both SMB1396
roles. The crate covers their revision handling, input current DACs,
overvoltage setup, software switching and synchronization, live and
latched status, TEMP and IIN feedback, suspend and shutdown. The
[SMB1398 ADC scale](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/iio/adc/qcom-vadc-common.c)
lives in `halos-qcom-vadc`.

## Integration

* Map the primary and optional secondary to slave IDs on
  `halos-qcom-i2c-pmic`. Its interrupt domain uses `wire::IRQ_PAGES`.
  Pass the second and third bytes to `on_irq` before acknowledging
  their individual latches. `take_irqs` consumes the raw bits.
* Supply hard limits for this power path. Linux applies a 105 percent
  trim to its internal vote. The caller's separate budget caps the
  trimmed result. The driver rounds down to 50 mA multiples and
  disables the path below the allowed range. It reads back the DACs
  before allowing a switch. Check `wait_switching` after `apply` and
  use `disable` or `stop` if the source fails to start.
* Use `measure` with a lazy ADC conversion scaled via
  `Temperature::Smb1398`. Recover the adapter and call `restore_sensor`
  if canceled in `Sensing`. After other interrupted updates, quiesce
  with `stop`, then start again. The caller must control external
  SMB_EN and remove upstream permission on a bus failure.
* `secondary::Converter` implements `charger::secondary::Device`.
  Set the output topology, taper pairing vote and startup bound.
  The primary must keep SMB_EN low throughout `prepare`. The driver
  verifies switch ownership and OVP, presets both DACs, then checks
  physical permission and the selected input before allowing a switch.
  Monitor with `check` and lower the external line before `stop`.
  The converter does not set the pack voltage. Keep the main CV loop
  and independent SOC, battery and thermal protection active.
  In VBAT mode an additional limit of half the available battery
  current applies. VPH mode receives no separate battery current.
  PPS, QC3 and wireless grants require a qualified source below the
  14 V option. Apply all tighter limits externally. QC3 uses only the
  primary converter and a settled current budget.
* The optional taper worker returns one set of votes per tick. The
  owner coordinates SMB5, negotiated input limits, SOC, pack selection
  and thermal policy. It resets taper progress on disconnect.

## Verification

- Twenty-four tests and five Kani harnesses. T1 proptests and T3 Kani check current splitting, input budgets,
  status, feedback arithmetic and taper behavior.
- T2 models both converters, the shared analog pin, dropped writes,
  startup timeouts, cancellation and the I²C IRQ domain. Tests run
  actual ADC5 conversions through a separate SPMI model. The GENI
  tests audit 1,559 standalone accesses and 2,768 through a grant,
  with removal at every boundary. A WASI demo
  programs the pair and measures secondary current.
- Debug x86-64 GENI futures in bytes are 1464 for start, 1568 for
  apply, 1512 for wait, 1560 for measure with a ready ADC future,
  and 1464 for stop. Grant preparation, permission and monitoring
  measure 1720, 1776 and 1712 bytes.

No physical or benchmark measurements. The model checks switching
and pin selection digitally. The SMB1394 variants, SMB1398 pre-regulator
role and Linux power-supply voting framework are outside this driver.
