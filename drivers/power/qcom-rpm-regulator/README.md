# halos-qcom-rpm-regulator

## Scope

RPM SMD vreg requests for LDOs, voltage switches, SMPS, railway
corners and levels, negative charge pumps and buck-boost regulators.
Follows the parameter table and aggregation rules in
[rpm-smd-regulator.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/regulator/rpm-smd-regulator.c).
Covers the 19 usable keys and both PMIC4 and PMIC5 mode encodings.

## Layout and ownership

Use one `Controller<N>` per resource. Give each of the N consumers a
slot. `Parameters` validates and combines votes. Load sums use mA and
round up for headroom. The vendor kernel truncates sub-mA loads. Out-of-range sums fail before any RPC. Pin masks combine by
OR, frequency takes the minimum supplied selector and other keys the
maximum. Use physical corner codes directly. `voltage` rounds up over
caller-supplied regulator ranges. Set the fields together to enable
and apply voltage or load in the same transaction.

Use `port` to lend a dedicated railway level slot to clients such as
remote processors, clocks and thermal controllers. Both LDO and SMPS
resources accept levels and corners. The firmware keys are selected
by [the runtime voltage index](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/regulator/rpm-smd-regulator.c#L1435-L1451).
For raw starting values, `with` accepts the original LDO and buck-boost
mode codes on either PMIC generation. Use `mode`, `load` or `bob_load`
to translate running modes to that generation’s hardware encoding.

`regulator::Standby` keeps a level or floor-level field with the
client enable vote cleared. A zero `Level` request withdraws both.

Use `preset` for devices that request a sequence of distinct supply
levels, including LDO voltage and mode. Pass a slice of `Parameters`
in increasing order of required performance. The driver checks every
entry for the configured regulator type before lending the slot. A
`Level` request of one selects the first entry and asserts software
enable in the same update. Level zero withdraws the slot. Other
consumers retain their own settings. Keep the same table for the
lifetime of each consumer. During recovery release the borrow,
restore the controller and borrow the same client slot again.

For physical regulator clients lend a `consumer` port with the shared
selector ranges and high-power load threshold. Each
`regulator::demand::Demand` replaces the client's complete enable,
voltage and load contribution. The controller preserves the maximum
allowed voltage of every physical client across all slot changes,
including raw and preset requests. It rejects disjoint ranges before
submitting a message. Active and sleep contexts aggregate independently.
The SMPS current uses each client's rounded-up mA. LDO ports add µA
before selecting a mode, combined with any explicit mode floor.
Always pass the same physical limits to each port of one rail. A vote
can set voltage and load before enabling. Explicit zero load keeps a
low-power request. `Demand::OFF` withdraws all fields.

When several supply names share one physical rail, bind each physical
controller once with `demand::Rail::new`. Pass the array and the common
RPM transport to `demand::Bank::new`. Assign distinct slots with
`consumers` in device order. Each slot implements
`regulator::demand::Consumer`, borrowing its physical controller only
during the update. Use `regulator::demand::Switch::array` for complete
on and off demands in an ordered supply sequence. Keep physical
selectors, thresholds, resource order and client assignments fixed.
If interrupted, release the borrow, reconcile the service and restore
the failed controller before rebinding.

`stage` prepares initial settings. `start` sends them. Use `set` for
replacement and `remove` to withdraw a client's contribution. Sleep
inherits active levels until contexts diverge. Sleep is explicit on
subsequent changes. Missing active-only contributions use zero in
sleep where the key supports it. An omitted PMIC5 sleep mode inherits
the active mode. Only an explicit initial setting supplies mode zero. Withdrawn fields use zero-length RPM
invalidation. After transport recovery call `restore` to replay the
committed requests, including cleanup of interrupted submissions.
The [recovery tests](tests/votes.rs) cover active and sleep failures.
The controller retains the initial settling deadline and the reverse
voltage change. Quiesce the transport before restoring. A lost reply
requires a full wait from that point. An interrupted wait keeps the
time already spent settling.

## Verification

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Rail constraints and aggregation | Shared requests and provider reset | Current votes and regulator modes |

Thirty tests including shared rail bindings, LDO railway recovery, initial PMIC5 modes, preset table validation, voltage ceilings, LDO
mode changes driven by total load, property checks, voltage settling,
failed and cancelled RPCs, and a removal sweep at 159 GLINK and IPCC
accesses. Six Kani proofs check independent slots, current sums,
LDO modes, level and corner bounds, constraint aggregation and one-based preset selection. Debug
x86-64 futures over the model measure 1112 bytes for start and restore,
1440 for set, 1376 for demand, 1448 through a bank and 1120 for stop. The WASI demo splits railway votes.
Criterion covers aggregation.

## Known gaps

Firmware owns actual voltage selection. The caller supplies topology,
load thresholds, physical limits and suspend flushes. No hardware
validation.
