# halos-qcom-bcl

## Scope

Qualcomm PMIC5 battery current monitor, comparator thresholds and
voltage alarm readout over SPMI. The conversion modes follow
[bcl_pmic5.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/thermal/qcom/bcl_pmic5.c).
The monitor returns milliamperes and millivolts. Callers can distinguish
fresh conversions, retained samples and a missing first sample.

`v5::Monitor` covers digital revision 5 in PMIH010x and PMH0101, after
`drivers/thermal/qcom/qti_bcl_pmic5.c` of the SM8850 vendor kernel. It is a
module of this crate: the levels, readings and enable are the same, while
the trips, ADC widths and scales differ per chip.

## Revision 5

Pick the `v5::Chip` row of the compatible. `start` saves the firmware trips
and enables the monitor and the peak capture. Build a `v5::Table` from
`bcl,dynamic_vbat_data` and pass the row for the battery temperature to
`set_voltages` whenever that changes. `set_current` sets a discharge trip.
`sample` reads levels, voltage and current. `peaks` collects the extremes
since the last call. `stop` returns the firmware trips. Repeat any of them
after an error or a dropped call.

## Integration

Pass the peripheral page and its calibration, optionally decoding
the range from NVMEM. Start captures the firmware state. Use the
SPMI controller for interrupt routing, masking and acknowledgement.
Forward the pending level bits to the worker. Keep the lines masked
during comparator updates and call restore after a failed update.
Stop hands the monitor enable and original trips back to firmware.

Use `set_limit` to change or release one comparator while keeping the
other hardware code unchanged. Use `set_limits` to replace the entire
pair. Update the pair together when a single change would invert the
order. `Input::from_id` selects current (0–1), voltage (2–4) or an
independently routed level (5–7). `measure` reads only that input.
`Level::status` retains the asserted bit's weight. Use rising triggers
on the three PMIC lines, clear each delivered latch through the
arbiter and group the bits per page for `on_irq`. The live status
can have fallen before a worker handles a latched interrupt.
Invalidate both cached measurements when replacing a battery.

The separate [battery depletion monitor](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/thermal/qcom/bcl_soc.c)
accepts capacity notifications in whole percent, including those from
a fuel gauge worker. Set a high depletion trip and sample immediately
when requested. Use `None` to disable notifications. Invalidate any
cached reading on battery removal.

## Verification

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Calibration and thresholds | Interrupt routing and limit changes | Signed samples and independent limits |

25 tests exercise voltage and current modes, missing readings,
two differently calibrated devices, rejected writes, recovery and
removal across 54 MMIO operations through the PMIC arbiter.
[Single-input tests](tests/inputs.rs) interrupt every one of 22 SPMI
operations. [Dual-bank tests](tests/irq.rs) cover six simultaneous
and short alarms and sweep removal at 398 MMIO operations. Six Kani
proofs cover current, voltage, revision 5 trips, capacity, independent updates and line
selection. An external comparison matched 440,832 outputs of the
linked C routines across 24 calibration combinations. Gauge tests
feed charge estimates into a configured depletion trip. WASI samples the
model. Criterion covers conversion. On x86-64 with the arbiter and
a zero MMIO window, Send futures occupy 760 bytes for start, 640 for
sample, 704 for limits, 696 for one limit, 624 for one input, 672
for events, 776 for restore and 800 for stop.

The [revision 5 tests](tests/v5.rs) use the tables of the OnePlus 15, drop
`peaks` and `stop` after each transfer and sweep removal through the v8
arbiter. They are model-only: nothing ran on the phone.

## Known gaps

Revision 5 currents are raw ADC words. The vendor kernel scales a reading
by 156.255 µA, but its trips imply 610.37 µA per step, and no source
settles which is right. Peaks are raw for the same reason. The cycle-count
compensation, delayed table restore and suspend masking of the vendor
driver are absent because the OnePlus 15 does not enable them.


Before revision 5 firmware controls the voltage comparators. Trip policy, thermal
zone registration and the mapping of level interrupts to platform
actions belong to the caller. Analog calibration and comparator
timing still need validation on silicon.
