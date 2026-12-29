# halos-bq25600

## Scope

TI BQ25600, BQ25600D and BQ25601D as parallel chargers over I²C. The host supplies CE wiring
and owns battery, thermal, input, primary charger and
termination policy. There are no default charge limits.

The [LineageOS charger driver and register definitions](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/power/oplus/charger_ic)
are `oplus_bq25600_slave.c` and `oplus_bq25600_reg.h`. The former
also reports the BQ25601D model name. Identify the actual silicon
before selecting a voltage table.

| Constructor | REG0B PN | VREG range | Code 15 | Source |
| --- | --- | --- | --- | --- |
| `Controller::new` | 0 or 1 | 3856–4624 mV | 4352 mV | [TI SLUSCJ4B §8.6](https://www.ti.com/lit/ds/symlink/bq25600.pdf) |
| `Controller::with_variant(cfg, Variant::Bq25601D)` | 2 | 3847–4615 mV | 4343 mV | [TI SLUSDA2B §9.7](https://www.ti.com/lit/ds/symlink/bq25601d.pdf) |

The [BQ25601](https://www.ti.com/lit/ds/symlink/bq25601.pdf) also
reports PN 2 and has a different VREG range. PN alone cannot select the
BQ25601D. Use `fields_for` and `parallel::plan_for` when preparing its
profile or budget separately. The driver rejects out-of-range
values before I/O and preserves the safety timer, JEITA and boost
fields. Check the data sheet and system limits before using the IC.

## Layout

`wire` validates limits and decodes status. `ctrl` programs the profile
with charging off and high impedance selected. It verifies every field
before allowing the charge path to open. Keep CE inactive until
`enable` succeeds. On a communication error, cancellation or watchdog
expiry, deassert CE, investigate the fault and restart with a fresh
profile. An interrupted `status` leaves the controller in `Sampling`
because REG09 can clear watchdog history before completion reaches the
host. A second clean sample cannot reauthorize charging. Schedule
watchdog service when selected.

`parallel::Parallel` implements `charger::secondary::Device`. Supply an
inactive `gpio::Line` on the primary bus and select readback only on
a readable pad. The adapter clamps both currents and the charge voltage
to the unused part of a grant. It checks VINDPM, OVP, supply status,
latched faults and the profile before driving CE. Input detection can
replace IINDPM as power good rises (SLUSDA2B §9.3.3.3). After a mismatch
requalify the input and restart with CE inactive. Check while running
to service the watchdog and catch drift. Stop retries the CE and IC
shutdowns independently. Call it on cancellation before reuse.

## Verification

Nineteen tests and three Kani harnesses. Voltage boundaries, packed fields and
fault decoding have T1 and T3 coverage. `halos-bq25600-model` covers all three
part IDs, power state transitions, lost writes, NAK, watchdog and the
two reads of REG09. T2 includes the GENI adapter, fence and sync audits
and removal across 751 standalone and 1,232 CE handoff accesses. Debug x86-64 futures over GENI
measure 1320 bytes for startup, 1296 for enable, 1208 for status and
1264 for stop. CE preparation, enable and monitoring measure 1472,
1480 and 1520 bytes. Criterion builds voltage and status benchmarks. The WASI
demo checks charging and shutdown.

## Known gaps

Buck charging only. No OTG supply, ship mode, adapter detection
policy or physical charging tests.
