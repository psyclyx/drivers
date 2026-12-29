# halos-pm8008

Seven-output Qualcomm PM8008 regulator and master enable. The caller
assigns two logical slave IDs on `halos-qcom-i2c-pmic`. The controller
adopts firmware votes, constrains and verifies setpoints, accounts for
shared upstream inputs, selects drive from total load and waits for
startup at the detected slew rate. It supports pull-down, OCP broadcast,
a software-serviced OCP option, suspend with retained state and recovery
of partial writes. The default hardware shutdown policy stays untouched
until the caller explicitly selects software reporting.

## Reference

- [LineageOS qcom_pm8008-regulator.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/regulator/qcom_pm8008-regulator.c) for votes, modes, headroom, ready and OCP.
- [LineageOS qpnp-revid.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/platform/msm/qpnp-revid.c) and
  [qpnp-revid.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/include/linux/qpnp/qpnp-revid.h) for identity.
- [Linux qcom-pm8008-regulator.c](https://github.com/torvalds/linux/blob/master/drivers/regulator/qcom-pm8008-regulator.c)
  for voltage ranges, supply groups and LDO pages.

`Config::linux` uses the downstream defaults, including 200 mV headroom
on L3–4 and 300 mV on L5–7. Mainline swaps those headrooms. Supply the
actual limits for each output before `new`. The caller must keep each
parent supply high enough across voltage changes and recovery. Stop
hands over the live outputs and chip vote. Release unwanted votes first.

## Shared supplies

The controller implements `regulator::demand::Provider`. Keep one
`regulator::demand::Manager` per PMIC. On handoff adopt a settled table
that accounts for live LDOs, including any firmware owners. Separate
slots for the same rail share an enable vote, intersect voltage ranges
and add specified loads before selecting drive. Absent fields retain
the programmed voltage or mode.

1. Quiesce users whose requests will fall. Check the proposed aggregate
   with `Manager::preview`, then call `planned_inputs` for the resulting
   parent floors. Provide at least the larger of those and `inputs`
   on each input throughout the update.
2. Use the consumer slot's `demand` with the manager bound to the
   controller and SPMI transport. Reconcile parent floors after success.
3. If interrupted, recover the transport. If the controller remains
   `Updating`, call `Controller::restore` to undo a partial register
   change. Next call `Bank::recover` to reapply the committed aggregate.
   Keep both parent requirements until recovery finishes.

## Interrupted transitions

Keep the adapter quiescent before attempting recovery. The controller
arms `regulator::Settle` before changing a live voltage or enabling an
output. A lost completion starts the full interval at recovery. An
interrupted wait keeps its original deadline even if VSET already
contains the intended code. A partially written low-byte-first VSET
can move farther than the requested step. Readback extends the wait
when necessary before a compensating write.

A failed readback of the voltage, master vote, LDO enable or another
static field leaves the controller in `Updating`. Retry `restore` with
the same clock and upstream supplies. Neither suspend nor handoff is
available until the previous settings and timing are confirmed.

## Verification

- T1 properties and T3 Kani cover selection, step timing, address and
  status fields. VSET is rounded up to an 8 mV boundary and checked
  against the maximum after rounding.
- T2 models both slaves, delayed readiness, stuck outputs, lost and
  rejected writes, current faults and cancellation. The GENI integration
  checks DMA audit findings and removal at each of 546 bus accesses. A WASI
  example programs a voltage and services a current fault.
- Three shared-supply scenarios cover load and voltage aggregation,
  input headroom, torn replacement and cancellation at all twelve
  transport boundaries of an enable. A Kani proof checks proposed
  voltage and drive settings.
- Nine additional recovery tests interrupt voltage and startup waits,
  lose write or verification responses, exercise torn compensation,
  and retry rejected master and LDO changes before shutdown.
- Debug x86-64 GENI futures measure 1512 B for start, 1688 B for enable,
  1328 B for set voltage, 1272 B for the IRQ worker, 1592 B for restore
  and 1928 B for a shared demand.
- No bench measurements or physical testing. The simulated ramp uses
  status-read counts. Parent supply sequencing, interrupts and decisions
  after an overcurrent report belong to the caller.
