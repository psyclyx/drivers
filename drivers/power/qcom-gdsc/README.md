# pure-qcom-gdsc

## Scope

Qualcomm directly mapped GDSCR power switches, shared votes and
hardware-triggered idle collapse. Based on
[gdsc-regulator.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/gdsc-regulator.c),
including takeover, retention, clock disable wait, flush and settling,
the graphics core's resets and isolation, and a separate status word.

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

## Graphics domains

`Config::HOLI_GPU_CX` and `Config::HOLI_GPU_GX` take the whole graphics
clock controller window at 0x5990000. They touch only the switches' own
registers. The clock controller owns the rest.

- GX on: hold the block, ACD and ACD misc resets for 100 us, pulse the
  memory reset for 1 us, release the clamp, vote, poll, settle for 2 us.
  GX off: hold the ACD misc reset, collapse, poll, clamp. The clamp is set
  even if the poll times out.
- CX on polls the status word at +0x1540 for up to the vendor's two times
  500 us. CX off returns after 101 us without looking, since others may
  hold it. `collapsed` then polls the control word for up to 200 ms.
  A timeout there leaves the controller usable.
- A running GX left by firmware is adopted without a reset. After an
  interrupted transition `restore` runs the complete sequence, so a core
  whose collapse had begun loses its contents. It never leaves GX powered
  behind a clamp or reset.
- `retain` is the only way to change the retained flip-flop bit in the GX
  control word. The graphics driver asks for it before it powers the
  shader block down. It is applied again at each power on.

Vote the GX parent supply to at least corner 0x10 for every GX transition,
including `start` and `restore`. Turn CX on first and off last. Stop the
core clock before collapsing GX.

Only the software vote and hardware control bits must read back as
written. The retention bit, wait count, override and companion registers
are flushed but not compared, like Linux.

## Verification

| [T1 properties](tests/domain.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Wait field conversion | Collapse and enable sequencing | Inherited state and vote preservation |

23 tests including automatic collapse, stuck power status, ignored
writes, repeated cancellation during shared vote release and a 40-access
removal sweep. The graphics model keeps its own offsets and records a
missing or short reset, a clamp or reset on a running core, a missing ACD
hold, CX switched under GX or back on too soon and a missing parent
supply. Its tests recover 44 transitions dropped at each wait and sweep 90
removal points. `pure-qcom-cc` tests both switches with the clocks. Four
Kani proofs for vote preservation, balanced ownership, wait fields and the
test for a running core. Debug x86-64 start, acquire,
release and hardware futures measure 776 bytes each. Restore takes
792 bytes, the level adapter 816 bytes and `collapsed` 376 bytes. The WASI demo exercises hardware handoff. Criterion covers status reads.

## Known gaps

This covers the directly mapped and voted domains used by the Holi
peripherals and its two graphics domains. QMP mailbox votes, separate
collapse vote registers and other chips' reset combinations are outside
this register interface. No hardware validation.
