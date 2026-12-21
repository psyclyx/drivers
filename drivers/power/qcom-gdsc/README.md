# pure-qcom-gdsc

## Scope

Qualcomm directly mapped GDSCR power switches, shared votes and
hardware-triggered idle collapse. Based on
[gdsc-regulator.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/gdsc-regulator.c),
including takeover, retention, clock disable wait, flush and settling.

## Layout and ownership

`regs` names fields relative to one supplied control window.
`Controller` owns its vote and a checked client reference count. The
caller manages the parent supply and any root clock. A physical power
indication can differ from the software request in voted or automatic
mode. Shared domains check local release after a fixed settling time.
Direct domains poll for completion in both directions.

## Integrating

Use `start` to take over firmware state. Acquire clients before `sync`
drops the boot reference. Use `hardware` to allow automatic collapse
where supported. Reclaim software control before access requiring
continuous power. Call `restore` following an interrupted transition.
Stop after all explicit users release their references. Keep the same
monotonic clock for recovery. The controller remembers the end of each
settling interval. Even if recovery itself is interrupted, it waits the
remaining time before touching the register again. This includes the
100 µs shared-vote release interval in `Config::VOTED`.

For clients using `regulator::Level`, hold one `Vote` per owner.
A request for level one adds a reference just once. Level zero drops
only that reference. Bind it to the same controller until release.
Restore the controller after any error or cancelled transition before
repeating the request. The vote retains its previous state. Quiesce
clients before withdrawing their votes and stop only after all votes
have been returned. A later start samples firmware state anew.

## Verification

| [T1 properties](tests/domain.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Wait field conversion | Collapse and enable sequencing | Inherited state and vote preservation |

Thirteen tests including automatic collapse, stuck power status, ignored
writes, repeated cancellation during shared vote release and a 40-access
removal sweep. Three Kani proofs
for vote preservation, balanced ownership and wait fields. Debug x86-64 start, acquire,
release and hardware futures measure 512 bytes each. Restore takes
528 bytes and the level adapter takes 552 bytes. The WASI demo exercises hardware handoff. Criterion covers status reads.

## Known gaps

This covers the directly mapped and voted domains used by the Holi
peripherals. Separate QMP mailbox, clamp, external reset and alternate
status protocols are outside this register interface. No hardware
validation.
