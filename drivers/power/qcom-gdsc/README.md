# halos-qcom-gdsc

## Scope

Qualcomm directly mapped GDSCR power switches, shared votes and
hardware-triggered idle collapse. Based on
[gdsc-regulator.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/gdsc-regulator.c),
including takeover, retention, clock disable wait, flush and settling,
the graphics core's resets and isolation, and a separate status word.

The domains of the canoe (SM8850) clock controllers follow
[gdsc.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/clk/qcom/gdsc.c) and the rows in gcc-canoe.c, dispcc-canoe.c,
gpucc-canoe.c, videocc-canoe.c, camcc-canoe.c and evacc-canoe.c. The control
word is the one Holi has, so they are configurations of the same driver.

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

## Canoe domains

`canoe` lists 23 domains in the vendor's binding order, each with its
`Config`, parent supply and parent domain. The caller turns the supply and
the parent on first and off last.

- Transitions are polled in the word after the control word, which has
  separate flags for up and down, for up to 2 ms. The graphics domain has a
  status word and up to 4 ms.
- The two PCIe domains take the collapse vote in a word they share
  (`Layout::vote`). Serialize their controllers. A withdrawn vote rests for
  500 us, also across a dropped future.
- A domain found powered is taken over even if another master holds it, with
  a vote of its own (`Handoff::Power`).
- The display domains are never switched off (`Control::Sticky`). The last
  release keeps the switch and an armed hardware trigger as they are.
- The graphics core domain belongs to the management unit
  (`Control::Firmware`). `acquire` counts and `release` turns off what a
  crash left on.
- Linux lists the graphics CX switch three times, for the graphics, its SMMU
  and the management unit. Here they share one controller and hold a `Vote`
  each.
- The camera's top domain also needs a bandwidth vote to memory
  (`Domain::memory_path`).

When a domain in hardware control is released or requested, this driver
first takes it back. The vendor leaves such a switch alone.

## Verification

| [T1 properties](tests/domain.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Wait field conversion | Collapse and enable sequencing | Inherited state and vote preservation |

34 tests including automatic collapse, stuck power status, ignored
writes, repeated cancellation during shared vote release and a 40-access
removal sweep. The graphics model keeps its own offsets and records a
missing or short reset, a clamp or reset on a running core, a missing ACD
hold, CX switched under GX or back on too soon and a missing parent
supply. Its tests recover 44 transitions dropped at each wait and sweep 90
removal points. `halos-qcom-cc` tests both switches with the clocks.

The canoe rows were compared with the compiled vendor tables: offsets, vote
words, wait counts, flags, supplies and parents of all 23 were identical. The
canoe model keeps its own bits and records a domain moving under a dead
parent, a shared vote that returns too soon, missing wait counts and a
collapse without retention. Its tests cycle every domain, recover 131
transitions dropped at each wait with the recovery dropped as well, and sweep
616 removal points. Five
Kani proofs for vote preservation, balanced ownership, wait fields and the
test for a running core. Debug x86-64 start, acquire,
release and hardware futures measure 776 bytes each. Restore takes
792 bytes, the level adapter 816 bytes and `collapsed` 376 bytes. The WASI demo exercises hardware handoff. Criterion covers status reads.

## Known gaps

This covers the domains of the Holi peripherals and graphics and those of the
canoe clock controllers. QMP mailbox votes and other chips' reset combinations are outside
this register interface. No hardware validation.
