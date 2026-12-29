# halos-ln8411

## Scope

LN8411 switched-capacitor converter over I²C. Supports wired and
wireless 2:1 and 4:1 direct charge and 1:2 reverse wireless power.
Register definitions and revision handling follow the [LineageOS
Google BMS sources](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/.bms)
in `ln8411_A1.h`, `ln8411_regs.h` and `ln8411_driver.c`.

## Layout

`wire` encodes exact battery trip points, decodes simultaneous ADC
samples and separates live faults from latched IRQ events. `ctrl`
checks ID, applies the A1 workaround or B0 trim sequence, programs
protection and controls the input gates, QB and CP. `direct` computes
input set points on the 20 mV PPS or 40 mV wireless grid with a power
ceiling and CC/CV taper. The chip has no hardware float voltage
set point. Input current regulation depends on the programmable source.

Use `prepare` after `start`. Pass the accepted contract to `enable`
and confirm each new request on the next `tick`. Call `monitor` in
reverse. `stop` checks CP_EN after the disable interval before dropping
QB and the input gates. If readback fails, retry after isolating power.
A pending reset or interrupt clear blocks status I/O. Shutdown and
startup finish any remaining interval, including the full interval after
a lost write acknowledgement.

The platform must isolate the supply on cancellation or loss of the bus,
enforce thermal and pack limits independently, and service the source
watchdog. For a new ratio or revised limits, stop and renegotiate.

`adapter::Converter` implements `charger::Pump`. Validate a nominal
preset before I/O. Preparation re-samples the actual pack and
successive commands require the exact point confirmed by the source.
The converter clips its envelope below its input trips. A normal
wireless handoff may use `reduce` to walk VOUT down in 40 mV steps.
The measured pack, selected ratio and configured floor bound the ramp.
Use `stop` directly for faults. The input current target is a software
value. Only the external receiver or adapter programs a current ceiling.

`Controller` also implements GPIO input and output for the active-high
`adapter::Reverse` line. Keep external power isolated before driving
this line. A repeated enable verifies live converter status. Disable
restores forward standby and never interrupts an active forward path.
The die thermal zone reads the last successful ADC capture. Invalidate
expired samples. Arm insertion IRQs after resetting and draining the
latches, before unmasking the parent.

## Verification

| [T1 properties](tests/converter.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Charge limits and register ranges | Converter startup and protection faults | Mode limits and orderly reduction |

Twenty-three tests and four Kani harnesses. Properties cover exact fields
and voltage, power and current envelopes. The model checks revision
trims, protected writes, ADC timing, QB sequencing, lost writes,
cancellation, CC/CV, reverse mode and shutdown. The Exynos USI adapter
audit covers fences, DMA sync and 2,925 removal points. Debug x86-64
future sizes over USI in bytes are 1328 for start, 1520 for prepare,
1392 for enable, 1456 for tick, 1328 for reverse and 1144 for stop.
The charge adapter measures 1656 for prepare and 1488 for reduction.
The reverse GPIO future measures 1400 bytes.
The WASI demo runs a charge tick. Criterion covers ADC and regulation.

## Known gaps

The platform selects the APDO, handles source changes, enforces cable
limits and decides whether to retry an undercurrent or low pack fault.
No automatic restart on a protection trip. The model accepts synthetic
ADC inputs and has no analog battery or converter dynamics. No physical
charging or silicon validation.
