# halos-qcom-vadc

## Scope and layout

SPMI ADC5 including the charger variant, ADC7, TM5/TM7 threshold
monitors, and the ADC5 Gen3 and Gen4 mailbox. Source paths refer to the
[LineageOS SM4350 drivers](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers).

| Layer | File | Coverage |
| --- | --- | --- |
| `ctrl`, `wire` | `iio/adc/qcom-spmi-adc5.c` | Revision, mux, remote SID, acquisition, decimation, averaging, calibration, bounded EOC and fault handling |
| `scale` | `iio/adc/qcom-vadc-common.{c,h}` | Voltage, signed current, die, charger, PMIC5 and PMIC7 SMB, SMB1398 TEMP and current feedback, NTC curves and raw trip thresholds |
| `ntc` | `iio/adc/qcom-vadc-common.c`, `thermal/qcom/adc-tm-common.c` | NTCG104EF104 and Alium transfers, Oplus variants, inverse thresholds and temperature events |
| `monitor` | `thermal/qcom/adc-tm{5,7}.c` | Shared and per-slot intervals, threshold programming, TM7 handshake, sample hold and IRQ service |
| `mailbox` | `iio/adc/qcom-spmi-adc5-gen3.c` of the SM8850 vendor kernel | ADC5 Gen3 and Gen4 conversions and threshold slots through SDAM pages |

The caller supplies channel assignments, divider ratios, sensor types
and hardware slots. TM5 timers are shared. Use TM7 for remote slave
selection. The driver reads back stable mux, settling, calibration and
threshold fields. Self-clearing commands still require a reliable bus.
After a failed or interrupted handshake, retry the same programming
operation or disable the affected slot before servicing interrupts.

Mask the parent while draining a bank. `take_irq` captures every fired
slot before consuming any edges. TM5 masks the fired edges with
readback. TM7 freezes samples and tracks the two status clears
separately. A replacement window may mask a latched direction. TM7
clears it without reporting a trip and leaves unowned slots alone.
Disable a slot before assigning it to a different input.
After adapter recovery retry `take_irq` even if the IRQ
line is quiet. A held TM7 bank is released on retry. `pending` tells
whether a data hold or saved delivery prevents reprogramming. Disabling
a slot discards only its events. Stop before handing off the bank.
Like the hardware, each bit coalesces repeated crossings until cleared.

`Controller` implements `adc::Voltage`. Bind an absolute
`channel::Voltage` with a physical channel and its divider. The
conversion is fresh for each request. For ADC5 pins measured against
the 1.875 V pull-up rail, lend the converter through `channel::Bias`
and pass a ratiometric `Channel`. This path can supply a
[QG pack identification](../../power/qcom-qg/tests/identity.rs)
measurement. For ADC7 resistance by ratio use the raw API or an NTC
transfer.

For voltage-coded straps, give `scale::Ladder` the platform's ordered
millivolt ranges and pass the raw reading with its prescale to `decode`.
A gap yields no match. Shared endpoints select the first band, as in
[device_info.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/oplus/device_info/device_info.c).
The caller maps the resulting index to an identifier.

For a thermal consumer, lend the running engine to
`channel::Thermometer` and call `thermal::Sensor::temperature` on
the same bus. Use absolute calibration for die and charger inputs,
ratiometric for resistance curves and the channel calibration for
millivolt curves. Supply the sensor's divider and transfer function.

### NTC inputs and trips

Choose a matching `ntc::Scale` for the monitor. Its `input()` supplies
the matching single-shot transfer. ADC5 conversions use millivolt
knots. Select `ntc::FINE` for the one-degree variant. TM5 always
uses the five-degree table in microvolts. ADC7 and TM7 both use a
100 kΩ pull-up. `Tm7` uses millidegrees. `Tm7Linux` preserves the
downstream ABI of 1024 units per degree, including a value of 25,600
at 100 kΩ. Use the same units for trips, readings and consumers.

For an ADC5 battery thermistor, select `Temperature::Battery` and the
appropriate `ntc::Battery` input. Each transfer rounds toward the
colder knot in tenths of a degree before returning millidegrees. Supply
a custom curve for a different sensor or pack.

Pass `ntc::Trips` to `Monitor::arm_thermal` for a ratiometric channel.
The hardware compares voltages or ratios, so rising temperature trips
the low comparator. Use `Scale::event` to read both directions and
the captured sample. Out-of-table thresholds return an error. The
Linux timer selectors are 1 for TM5 and 2 for TM7. IIO-only providers
use `Thermometer` directly and need no comparator bank.

## ADC5 Gen3 and Gen4

On these the PMIC firmware owns the converters. `Mailbox` writes requests
into shared memory pages of the primary PMIC and rings a doorbell. It is a
module here and not a crate of its own because the codes, dividers and
sensor curves are those of ADC7, and drivers do not depend on each other.

Give `Mailbox::new` the pages in device tree order. A channel ID is the
virtual channel of the device tree: input, slave and, on Gen4, bus. Slot 0
is for `read`. Slots 1 to 8N-1 take periodic measurements with `arm` or
`arm_thermal`. Call `take_irq` with the page whose interrupt fired. A
crossed slot stays armed, so give it a new window. Slots stopped by a
converter fault are requested again.

A read that failed or was dropped is collected by the next one, so its
sample is never returned for another channel. In the worst case that costs
the 500 ms conversion deadline. Poll reads with the page interrupt masked.
Linux also completes them from the interrupt.

Gen4 ratios have 16 bits: use `ntc::Scale::Gen4` or `Gen4Linux`. Gen3 uses
the `Tm7` scales. `Temperature::{Die, DieLite, Charger7}` cover the other
sensors of the OnePlus 15. This part is model-only: it has not run on the
phone.

## Verification

47 tests and twelve Kani harnesses. T1 and T3 exercise acquisition fields,
range checks, scaling, negative currents, interpolation and inverse
conversions. T2 uses `halos-qcom-vadc-model` to check local and remote
conversions, stalled requests, faults, comparator ownership and cleanup
after a failed held read. The three fence and sync audits use the SPMI
arbiter, with removal at 65, 165 and 109 MMIO accesses. Debug x86-64
futures over that adapter measure 600 bytes for start, 952 for a sample,
968 for arm, 880 for interrupt handling, 1024 for calibrated voltage
and 992 for temperature. Criterion builds temperature and resistance
benchmarks. The WASI example reads a remote channel.

The [NTC tests](tests/ntc.rs) exercise simultaneous edges, writes
that fail to latch, cancellation and teardown after all 14 TM5 and
13 TM7 transfers. [Retuning tests](tests/retune.rs) cover a pending
edge in a newly masked direction, both owners' status bits, cancelled
clears and fresh events after a partial acknowledgement.
An external comparison with the above C routines
matched 458,752 conversions and 672,020 threshold codes, including
every in-range integer trip on the downstream scales.

The [mailbox tests](tests/mailbox.rs) drop a read after each of its eleven
transfers and an interrupt service after each of its six, and remove the
device at 106 accesses through the v8 arbiter. Futures over that adapter
measure 984 bytes for arm and 912 for the service.

## Known gaps

Hardware calibration only. No Gen3 battery and USB current transfers, no
Gen4 10 kΩ battery inputs. No software PBS calibration,
PMIC5 Lite, revision-2 scale, userspace buffered sampling or thermal
policy. No T4
measurements.
