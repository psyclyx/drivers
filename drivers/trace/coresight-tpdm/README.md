# halos-coresight-tpdm

CoreSight Trace, Profiling and Diagnostics Monitor. The
[LineageOS monitor](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-tpdm.c)
defines the register layout, data set features and programming order.

Pass an authorized, clocked register page and an `Integration`. When
PIDR0 encodes a variable data set mask, use the AMBA peripheral ID
from firmware for device matching. Feature detection always reads the
live PIDR0, PIDR2 and DEVID. Start the downstream aggregator first.
It owns the ATB source ID. No phone-specific signal numbers are needed.

A `Program` borrows its images for start. Select general-purpose writes,
basic counts, tenure counts, discrete signals and either continuous
or multi-lane continuous signals. `Discrete::lines` packs edge, mask
and selection fields across up to 256 signals. The driver preflights
the trigger limits, aliases, mode-specific register support and lane
settings. `Options` covers explicit clock control, late discrete MSRs
and absent single-lane MSRs. Clear and set masks describe the current
session. Idle counters may be initialized to any value including zero.

Read a live count with `counter`, or use `capture` then `shadow` for
APB retrieval. The split read retries once across rollover. Handle
overflow through the status words and optional acknowledgment. Any
external interrupt routing belongs to the host. Select one CMB word
with `sample` or emit a marker with `mark`. Stop before removing clocks.
A failed start may leave earlier data sets active. Retry stop before
releasing resources. Keep the program to restart after power loss.

## SM8850

`Part::Second` (peripheral ID 0xf0e00) has discrete and continuous data
sets only and no claim tags. Its MSR counts come from the firmware
(`qcom,dsb-msrs-num`, `qcom,cmb-msrs-num`), so use
`Controller::with_msrs`. `mark`, `sample` and the `Options` are refused.
The reference is `drivers/hwtracing/coresight/coresight-tpdm.c` in the
[SM8850 kernel](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850).

## Checks

Fourteen tests include T1 capability, edge and lane fields and T2
counter rollover, saturation, APB snapshots, clock and MSR sequencing,
partial launch, a 64-bit logical sample handed to a TPDA model and
removal audits of 510 accesses, 158 for the second part. The model accepts implementation-specific
tenure shadow images and live signal levels from the test. It does
not simulate the internal monitored hardware. Five T3 Kani harnesses
check selectors, signal fields and the parts. A comparison with compiled kernel
code matched 16,384 discrete and 262,144 continuous control and
timestamp register pairs. The WASI example compares shadow and live
counts. The tests passed under Miri before the SM8850 additions.
No control futures. Benchmarks compile without running.

## Known gaps

- Static monitors (`qcom,coresight-static-tpdm`) have no registers, only a
  trace ID. The host reserves it.
- Five nodes of the SM8850 have `qcom,hw-enable-check`. The host asks the
  secure firmware whether they may be used.
- The integration test registers are left out.
