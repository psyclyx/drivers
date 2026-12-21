# pure-regulator

Use [`Settle`](src/lib.rs) across voltage and enable operations. Arm
it with the required wait before the write. Finish after receiving a
reply and before rollback, retry or restart. Quiesce the bus before
recovering an interrupted write. If no acknowledgement arrived, allow
the full interval from bus recovery. If only the wait was interrupted,
finish the original deadline. A selector readback alone cannot establish
that the output has settled. The [timing tests](tests/settle.rs) cover
both cases and independent overlapping intervals.

Shared voltage and status vocabulary for regulator drivers. Selectors are
16-bit raw codes. Voltages are µV. Slew rates are µV per µs. All operations
are allocation-free. Providers own hardware access.

`LinearRange::new(min_uv, min_sel, max_sel, step_uv)` uses Linux
`REGULATOR_LINEAR_RANGE` order. `min_uv` is the voltage at the first valid
selector. `list` decodes, `map` rounds up within an inclusive request and
`exact` rejects rounding. `restricted` narrows both selector endpoints
without changing their meaning. Zero step denotes fixed output.

Supply disjoint selector intervals to `list_ranges` and `map_ranges`.
Range order determines preference. `map_table` handles irregular output
tables, skipping zero slots and preferring the lowest matching voltage.
`ramp_time` rounds up to whole microseconds. `Faults` has Linux
`REGULATOR_ERROR_*` bit positions. `Status` represents off, on, bypass and
faulted outputs. The driver owns all bus and enable transitions.

`Level` and `Standby` express per-consumer minimum levels.
`Manager` consolidates concurrent supply users by maximum demand.
An interrupted vote blocks subsequent changes until `recover`
reapplies the last accepted level.

Use `demand::Consumer` for a client with independent µV, µA and
enable contributions. Submit one complete `Demand` on each change.
`relaxed` retains a supply's voltage ceiling and enable request while
clearing any voltage and load floors. `OFF` withdraws all three. Recover
the provider after a failed or cancelled change, then send the desired
constraints again. A scenario, property and Kani harness cover independent
fields and low-power transitions.

Use `demand::Manager` with direct `demand::Provider` implementations,
including PM8008 and SLG51002. A repeated physical ID binds several
logical consumers to a shared output. This table intersects inclusive
voltage ranges, adds every specified load with overflow checks and
retains the enable vote of any owner. Explicit voltage and load requests
remain active until changed even while the enable vote is clear.

1. Give `Manager::new` one physical ID per consumer, or `adopt` a live,
   settled table including any firmware votes. Obtain distinct slots
   with `consumers` and retain each slot for its assigned owner.
2. Use `preview` to plan required parent headroom. Bind provider and
   transport with `bind`, then send the slot a complete demand. The
   provider checks discrete selectors before I/O. Equal aggregates
   require no hardware change.
3. Quiesce loads before withdrawing their requirements. On transport
   error or cancellation, restore the bus and provider transaction,
   then call `Bank::recover` to reapply the previous aggregate. All
   outputs on this bank block replacements while one is pending.
   Unspecified voltage and load fields impose no hardware constraint.
   Keep parent power valid throughout recovery.

Three scenarios, a property and two Kani proofs cover replacement,
rejected and conflicting ranges, independent enables, load overflow,
interruption and recovery. Debug x86-64 futures with the test provider
measure 256 bytes for a demand and 168 bytes for recovery.

## Ordered voltage, load and enable changes

Use `demand::Group<N>` with one `Consumer` per logical vote when the
device needs several complete requests applied together. Start withdrawn
or adopt a checked set of contributions. `apply` validates each window
and a permutation of all indices before touching the first output.
Unchanged positions are skipped. An optional slot accepts withdrawal
only while absent. The caller checks wiring and keeps each slot tied
to the same provider.

The committed array changes only after every provider has settled.
Physical outputs can change earlier. Keep dependent devices quiescent.
After interruption recover the transport, interrupted providers and
any `Bank` before calling `rollback` in the order appropriate for the
previous operating mode. The failed position may already have changed.
A retry visits only the positions still in doubt. See
[SDCC](../../drivers/storage/sdhci/tests/supplies.rs) for RPM integration.
Four tests and one property cover validation, permutations, missing
clients, partial failures and nested cancellation. Kani checks three-slot
orders and pending state. With the timed test client, x86-64 debug
Send futures use 448 bytes for apply and 304 for rollback.

## Switched levels

`demand::Switch` selects a complete enabled demand at level one
and releases the entire client at level zero. `Switch::array` prepares
physical consumers for ordered sequences with per-rail requirements.
Three tests and a Kani harness check complete replacement, invalid
levels and withdrawal after an interrupted provider call. The x86-64
debug switch future is 32 bytes with the test consumer.

`sequence::Sequence` requests an ordered prefix of supplies with
optional provider-independent delays around every transition, following
`dsi_pwr_enable_regulator`. A shorter prefix withdraws requests in
reverse order. Adopt externally established votes with `adopt`. Keep
the provider order fixed. On interruption recover any upstream shared
managers, then request a smaller prefix to unwind the uncertain step.
Use one monotonic clock for the sequence. Withdrawal waits for the
remaining enable delay, or the full interval when the enable request
itself was interrupted.
Use `sequence::Either` for votes from different providers in the same
array. For example, a PMIC vote can share transport access with a
GPIO-switched supply on a local pin.
Repeated withdrawals must be safe. Tests exercise delayed transitions,
cancellation, upstream votes and retries. Two additional Kani harnesses
check maximum demand and prefix progress.

Linux references are `drivers/regulator/helpers.c` and
`include/linux/regulator/consumer.h`. Three scenarios, three properties
and five Kani harnesses cover selector limits, round trips, mixed ranges,
table holes, restricted outputs, arithmetic overflow and ramp delays.
