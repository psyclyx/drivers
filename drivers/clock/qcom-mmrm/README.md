# halos-qcom-mmrm

## Scope

Qualcomm's multimedia resource manager: the budget for the peak current that
camera, video, vision and display clocks may draw from their common rail.
Follows [mmrm_clk_rsrc_mgr_sw.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850-modules/blob/68e2422e0ef71e3938f5b545256b53e4807093de/qcom/opensource/mmrm-driver/driver/src/mmrm_clk_rsrc_mgr_sw.c),
[mmrm_fixedpoint.h](https://github.com/LineageOS/android_kernel_oneplus_sm8850-modules/blob/68e2422e0ef71e3938f5b545256b53e4807093de/qcom/opensource/mmrm-driver/driver/src/mmrm_fixedpoint.h),
[mmrm_res_parse.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850-modules/blob/68e2422e0ef71e3938f5b545256b53e4807093de/qcom/opensource/mmrm-driver/driver/src/mmrm_res_parse.c) and
[mmrm_internal.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850-modules/blob/68e2422e0ef71e3938f5b545256b53e4807093de/qcom/opensource/mmrm-driver/driver/src/mmrm_internal.c). The figures are those of the
`qcom,canoe-mmrm` node of the OnePlus 15: 31 clocks, nine corners and a
limit of 10 A.

There is no hardware behind that node, so this crate has no registers, waits
or futures, and no device model. It is a driver crate because its figures
belong to one chip and board.

## Layout and ownership

`current` computes the draw of a clock at each pair of clock and rail corner
in the vendor's fixed point. `Ledger` holds who runs at what rate and adds
up. `canoe` is the phone's data. The clock provider keeps the clocks. The
ledger only says what may run.

## Integrating

`register` each clock with the rates its controller offers and the corner
each rate needs. For `halos-qcom-cc` these are the root's table and
`Limits::select`, see [common](tests/common/mod.rs). Then for each change:

- To raise a clock, call `propose`. If the answer names a clock in
  `throttle`, tell its owner and lower it. `commit`, then program the new
  rate if `program` is set.
- To lower or stop one, program it first and commit after, so that the
  ledger never counts less than what runs.
- After a commit call `relieved` until it returns nothing. Each clock it
  names was slowed down before and fits again. Its owner asks anew.

A proposal goes stale when anything else is committed in between. Dropping
one changes nothing. Serialize callers.

A clock of the clock and resource manager takes votes from its hardware
instances and power states beside the driver's, and is accounted at the
highest. `reserve` holds current for a clock without programming it.

Lowering a clock can fail too. The rail may drop with it, and at a lower
voltage all others draw more.

## Differences from the vendor driver

- The vendor keeps a running total and corrects it by estimates. After
  a slowdown it ignores the number of blocks and the lower rail. When the
  clock at the highest corner slows down it takes the last lower corner in
  its table instead of the highest. Here every sum is counted anew.
- The first clock in the vendor's order whose slowing brings the sum below
  the limit gives way. The vendor asks that it save more than the whole
  increase.
- When none can give way the vendor lets a high priority clock exceed the
  limit, against its own header. Such a proposal is marked `over`, and the
  caller decides.
- The vendor's stated return of an unused reservation after 100 ms is not in
  its code, nor here.

## Verification

| [T1 properties](tests/ledger.rs) | [T2 model tests](tests/ledger.rs) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| The books match a recount and stay below the limit | Throttling, reservations and votes on the phone's clocks | Fixed point cuts and rounding |

10 tests and two Kani proofs. The vendor manager was compiled against a small
kernel shim with one correction, the corner choice named above. It
gave the same 2511 currents and the same answer, total and corner after each
of 200,000 random requests of low priority clocks at a limit of 6 A, 5517 of
them refused. The slowdown path differs by design and was not compared. The
row numbers were resolved against the clock bindings: all 31 name a root
clock. The WASI demo fills the budget until a clock gives way. Criterion covers
one proposal.

## Known gaps

Model-only, and the milliwatt figures are the vendor's estimates. The
peak limiter driver of older chips, the debug and sysfs switches and
setting a value in a range are left out. The vendor implements the last as
a plain request.
