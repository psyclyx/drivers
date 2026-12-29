# halos-qcom-i2c-pmic

The bridge implements the QPNP register and interrupt portions of
[drivers/mfd/qcom-i2c-pmic.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/mfd/qcom-i2c-pmic.c).
Assign each I²C target a logical slave ID by its position in the address
list. A child uses the same `spmi::Peripheral` methods it uses with the
SPMI arbiter. Reads use a repeated START. Register numbers are big
endian and payload order belongs to the peripheral.

The optional interrupt controller snapshots the original sense and
enable masks. It supports STAT training, all five polarities, independent
wake routing and recoverable updates. The bridge verifies the enable
mask and reads back the complete sense configuration before enabling a
changed source. An I²C error, dropped write or cancellation can leave
`State::Updating`. Keep the host IRQ masked, drain the bus and call
`restore` to replay the last confirmed runtime settings. Poll `pending`
again after recovery and resume. Call `stop` to restore the handoff
configuration. The owner supplies parent IRQ masking,
the order of the summary bits and any pin and power sequencing. The
domain assumes exclusive ownership of those pages' interrupt registers.

## Verification

- T1 and T3 check framing, spans and summary addressing with proptest
  and Kani. Shared polarity proofs live in `halos-spmi`.
- T2 exercises nested latches, wake masks, interrupted STAT training,
  multiple summary bytes, address NAK retries and dropped mask and sense
  writes. The 12 tests cover 65 cancellation points and removal at each
  of 312 GENI register accesses. The model also runs under WASI.
- The x86-64 debug GENI futures are 1280 B for `start`, 1272 B for
  `configure`, 1288 B for `pending` and 1336 B for `stop` with two pages.
- No physical bus measurements or benchmark results. The model samples
  external levels at transfer boundaries and does not simulate analog
  pin timing.
