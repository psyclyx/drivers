# halos-qcom-lpm

Qualcomm non-legacy LPM levels with several CPU groups under one parent,
extended PSCI state IDs, optional RIMPS timers and RPM-assisted system
sleep. Logical CPU masks, ordered states, transition budgets, PSCI fields
and timer mappings all come from the caller.

## Reference

* [lpm-levels.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/cpuidle/lpm-levels.c) and
  [lpm-levels-of.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/cpuidle/lpm-levels-of.c)
  for child votes, last-CPU entry, relative timers and firmware state IDs.
* [system_pm_rpm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/system_pm_rpm.c)
  for deferred sleep votes, eligibility, architectural compare and IRQ replay.

The caller owns idle prediction, broadcast entry and exit, CPU context,
WFI, interrupt routing and CPU hotplug. Its current global cap can inhibit
shared levels while the local cap limits one CPU. Use the earliest required
wake on each CPU. The countdown uses exact 19.2 MHz conversion with a
saturating upper bound. Pass the actual architected compare separately to
the wake endpoint. The reference's debug history, sysfs knobs and software
prediction timers are outside the hardware interface.

## Timer ownership

`start` snapshots all disabled timers before changing a threshold. If
any readback fails after handoff starts, call `stop` to restore the
original thresholds. A failed restore keeps the saved values available
for another attempt. The driver checks the enable bit before loading the
timer and again after arming or disabling it. It writes the countdown
without assuming that the running counter still holds its reload value.

Call `exit` for every CPU whose vote was accepted, including failed
entries. A failed timer release blocks the next entry. Retry `exit` for
that CPU. A peer may retrieve the shared wake snapshot in the meantime.
Replay the returned edges once. The [timer tests](tests/timer.rs) exercise
both completion orders. An [interrupted update](tests/recheck.rs)
invalidates the previously prepared timer compare. Repeat the full
`prepare_system` operation even if another worker has since drained
the vote queue. If the RPM transport has restarted, withdraw the vote
before recovering the endpoint.

The reference `us_to_ticks` divides the subsecond remainder by 52 ns
for waits of at least one second. For example, 1,999,999 µs produces
30,770 more ticks than the 19.2 MHz counter needs. [`ticks`](src/wire.rs)
uses the exact ratio over the whole interval, rounds down and saturates
at the maximum 32-bit countdown.

## Verification

| [T1 properties](tests/fields.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Mode layout and countdown | Sleep entry and wake handling | Timer range, state IDs and wake recovery |

* Property tests and Kani cover field collisions, affinity, reserved bits,
  the extended suspend encoding and timer boundaries.
* Kani also takes each call between start and stop from any state that use
  can bring about, over any register values: it leaves such a state, a failed
  wake keeps its vote and only a ready plan commits. Start and stop hand the
  timer back as it was found.
* A virtual-time device checks the disable, load and enable sequence.
  Tests exercise timer independence, the first wake, partial online masks,
  inherited ownership, expired deadlines, aborts and concurrent withdrawals.
  A host comparison using the compiled Linux selectors and PSCI packing
  functions with prediction disabled matched 866,618 CPU decisions in
  196,608 schedules. The comparison used the external level tables.
  The in-tree fixtures use synthetic timings.
* Integration uses the RPM, MPM and PSCI drivers with their firmware models.
  The removal sweeps cover all 16 relative timer and 70 wake RAM accesses.
  The WASI example exercises a last-CPU entry with offline siblings.
* `prepare_system` is Send and measures 704 bytes with the test adapters
  on x86-64. All other transitions are synchronous. The Criterion target
  covers last-voter selection. No benchmark or hardware measurements.

This implementation targets a single shared level of hierarchy. It does
not perform legacy SPM sequences or handle RPMh system sleep.
