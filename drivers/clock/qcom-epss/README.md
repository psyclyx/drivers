# halos-qcom-epss

## Scope

Four-byte EPSS CPU domain LUTs and CPUCP L3 bandwidth votes from
[qcom-cpufreq-hw.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/cpufreq/qcom-cpufreq-hw.c)
and [cpucp-l3.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/interconnect/qcom/cpucp-l3.c).
Firmware publishes the frequency and voltage tables. The same driver
handles different clusters and bins. Holi L3 binding IDs 1 through 9
address separate per-core and shared vote registers.

## Integration

Pass XO and undivided alternate PLL rates and the maximum core count.
`Controller::with_support` accepts an optional PDMEM index and SDPM
MHz mirrors. The Linux fast-switch path treats those as write-only.
A failed switch can be retried to reconcile them. `requested` reports
the software request, `observed` the actual rate in XO units.
The platform must authorize boost and respect the selected row's core
limit. Generic clock requests select only normal operating points.

On GT, keep the IRQ masked externally while calling `poll_limit` at
`Limit::POLL` intervals. A returned `Restored` releases the interrupt.
The driver verifies GT in the status register after clearing just that
source. A rejected clear or an immediate retrigger returns
`Fault::LimitPending`. Keep the line masked and retry polling or shutdown.
Read cycle counters frequently enough to avoid missing a full wrap.
The unsigned delta includes the transition from `u32::MAX` to zero.
The reference subtracts the previous reading from `UINT_MAX` on a wrap
and loses that cycle. On the alternate source the counters advance at
the undivided rate, twice per core cycle, so halve a delta taken there.
The L3 provider accepts peak rates in Hz and rejects oversized votes.
Each provider's stop path restores the initial selection.

## Verification

| [T1 properties](tests/control.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Cycle wrap and eligible states | Frequency transitions and mitigation | Vote slots and rate selection |

16 native tests cover table termination and selection, exact boot
restoration, PDMEM and SDPM order, cycle rollover, IRQ mitigation,
acknowledgement retries, clock sharing and removal at 24 CPU and 50 L3 access boundaries.
Kani covers L3 register separation, input bounds and wrapping
extension. A separate host comparison against the compiled rate and
counter formulas matched all nine L3 slots and 262,144 rates. Of 1,048,576
counter intervals, 524,486 wrapped and each gained the missing cycle.
Direct control is synchronous. The two clock provider
futures are 32 bytes each on debug x86-64. The WASI example
exercises throttle recovery. Criterion covers both hot calculations.

## Known gaps

On a Holi phone the table matched the vendor kernel's, and a timed loop
and the cycle counter confirmed switches between 300 and 1804.8 MHz with
the PDMEM mirror. Limit interrupts, SDPM mirrors and L3 votes still need
device validation. Older non-EPSS layouts and per-core performance
control are outside the shared-domain interface.
