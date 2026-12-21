# pure-qcom-bcl

## Scope

Qualcomm PMIC5 battery current monitor, comparator thresholds and
voltage alarm readout over SPMI. The conversion modes follow
[bcl_pmic5.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/thermal/qcom/bcl_pmic5.c).
The monitor returns milliamperes and millivolts. Callers can distinguish
fresh conversions, retained samples and a missing first sample.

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

17 tests exercise voltage and current modes, missing readings,
two differently calibrated devices, rejected writes, recovery and
removal across 54 MMIO operations through the PMIC arbiter.
[Single-input tests](tests/inputs.rs) interrupt every one of 22 SPMI
operations. [Dual-bank tests](tests/irq.rs) cover six simultaneous
and short alarms and sweep removal at 398 MMIO operations. Five Kani
proofs cover current, voltage, capacity, independent updates and line
selection. An external comparison matched 440,832 outputs of the
linked C routines across 24 calibration combinations. Gauge tests
feed charge estimates into a configured depletion trip. WASI samples the
model. Criterion covers conversion. On x86-64 with the arbiter and
a zero MMIO window, Send futures occupy 760 bytes for start, 640 for
sample, 704 for limits, 696 for one limit, 624 for one input, 672
for events, 776 for restore and 800 for stop.

## Known gaps

Firmware controls voltage comparator programming. Trip policy, thermal
zone registration and the mapping of level interrupts to platform
actions belong to the caller. Analog calibration and comparator
timing still need validation on silicon.
