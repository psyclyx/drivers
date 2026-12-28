# Qualcomm Adreno 840 (gen8.2.1)

The GPU of the SM8850 ("canoe"), chip id `0x44050a01`. Unlike the A619 it
sits behind a GMU: a small processor whose firmware owns the core's power.
The driver loads that firmware, tells it what rails and buses each level
needs, sets the static registers, starts the command processor (CP), runs
submissions in per-process address spaces and recovers from hangs. Model-only:
it has never run on the phone.

This is a crate of its own beside [`pure-adreno`](../adreno). Power, the ring's
packets, protection, faults and completion all work differently, so the A619's
steps do not become rows of one table. What the two share (fences, blame,
timelines) is in `subsys/gpu`.

## Scope

"Vendor" is the phone's `graphics-kernel` module; "upstream" is
`drivers/gpu/drm/msm/adreno`.

| Covered | Source |
| --- | --- |
| Firmware image, start, message queues | vendor `adreno_gen8_gmu.c`, `adreno_gen8_hfi.c` |
| Votes per level | vendor `adreno_gen8_rpmh.c` |
| Static registers, slices, protection, restore lists, secure exit | vendor `adreno_gen8.c`, `adreno-gpulist.h`, `gen8_reg.h`; upstream `a8xx_gpu.c`, `a6xx_catalog.c` |
| Packets, submission, table switch | vendor `adreno_gen8_ringbuffer.c`, `adreno_iommu.c` |
| Collapse between frames, dropped write pointers | vendor `gen8_fenced_write()` |
| Way down, recovery order | vendor `gen8_gmu_power_off()`, `gen8_gmu_pwrctrl_suspend()`; upstream `a8xx_recover()` |
| Interrupts, page-fault decode | vendor `gen8_irq_handler()`, `gen8_iommu_fault_block()` |
| Hang policy | upstream `msm_gpu.c`, `a6xx_progress()` |

`chip::Chip` describes the chip in one row. `Config::for_chip` does not find
any other.

## Values and owners

| Value | Context | Holds |
| --- | --- | --- |
| `Controller<M>` | control | four register windows, `State`, `Config` |
| `Gmu<D, R>` | control | the firmware's memory, message queues, log, power tables |
| `Queue<D, N, S>` | data | ring, shared page, microcode, up to `N` submissions of `S` streams |
| `Doorbell<M>` | data | the write pointer register |
| `IrqHandle<M>` | interrupt | status and clear registers |
| `Watchdog` | control | deadline of the submission at the head |

`submit` and `poll` neither wait nor allocate. `N` submissions always fit in
the ring (checked at compile time), so `Invalid::Full` means `N` are in flight.

Two threads of the CP read the ring. BV sorts out what is visible, BR renders,
and each has caches of its own. At the end of a submission BV cleans and
stores its fence, BR waits for that, cleans, stores the fence that counts and
raises the interrupt. Ring packets write with privilege and stream packets
without, so no stream can forge a fence.

## What the embedder does

Power up:

1. If `Features::adaptive_clock` is set, tell the always-on processor:
   `{class: gpu, res: acd, val: 1}` over QMP (`gen8_gmu_aop_send_acd_state()`).
2. CX power switch, then the GMU's and hub's clocks. **Not** the GX switch: the
   GMU turns that on.
3. Start the GPU's SMMU: `Gmu::mappings` in the GMU's bank (stream 5),
   `kernel` in the streams' (stream 0), and no stalling on faults unless you
   handle it. `Config::canoe_gpu` in `pure-smmu-v2` has the unit's settings.
4. `Controller::start`. It asks your `Platform` for the rest at the right
   moments: the secure world's limiter registers, the system counter, a
   memory vote, the SMMU aperture, and the zap image after the microcode runs.
   The memory vote can go once `start` returns.

Submission: `Queue::submit`. If it returns `delivered: false` the core was
collapsed and dropped the write pointer: await `Queue::flush`. Skipping that
loses the wakeup, and the work waits for the next submission.

Interrupts: serve the SMMU first, then `take_irq`, then `Queue::poll` until
`None`. The GMU has two lines of its own; `take_gmu_irq` serves both.
`take_irq`, `progress` and `blame` keep the core awake with the same bit and
use the same aperture, so never run two of them at once.

Look at the `Watchdog` after each submission and each poll, and at the time it
returns. Poll before you look: that finds a completion whose interrupt was
lost.

Power down: `stop`, `slumber`, clocks, CX off, `power_lost`.

Recovery, also after a step that failed or was cancelled:

| | Who | Step |
| --- | --- | --- |
| 1 | driver | `abort`: mask, halt the CP, capture |
| 2 | SMMU | terminate a stalled transaction, and say so with `StallsTerminated` |
| 3 | driver | `suspend`: the GMU into reset, the bus closed |
| 4 | embedder | if `CorePower::is_on`, turn the GX switch off: the GMU no longer can |
| 5 | driver | `sleep`: the resource controller returns the GMU's votes |
| 6 | embedder | clocks, CX off, `power_lost` |
| 7 | driver | `Queue::settle`: finished ones are done, the running one failed |
| 8 | embedder | power up as above |
| 9 | driver | `Queue::replay(keep)`: the rest, in order, under their old numbers |

The caller keeps the buffers of `Queue` and `Gmu` until CX is off, and a space
as long as `Queue::holds` names its table.

## What a hostile stream can still do

It cannot complete someone's work, write the ring, the fences or the
microcode, or write a register in the protection table. It can:

* occupy the GPU for one second (`Patience::LINUX`) and cost those behind it a
  replay;
* within one address space, get an older submission blamed. BV may already be
  in the next one when it fails, and the driver blames the one BR is in. The
  younger one's visibility half can then run twice. A change of space
  synchronises the threads, so this never crosses into another space;
* read what the last stream left in on-chip memory and shader registers. Linux
  does not clear them either.

A page fault that does not stall blames nobody: the GPU has moved on, and the
table in the SMMU's record is only a hint.

## Differences from Linux

| Difference | From | Why |
| --- | --- | --- |
| The host writes the ring, not the GMU | vendor | the phone's kernel uses the hardware scheduler; this is the path of its `adreno_gen8_ringbuffer.c`, and upstream's |
| Each thread stores the number of a submission when it starts | both | without BV's, a fault in BV before BR arrives had no culprit, and replay repeated it for ever |
| Fences are the kernel's ring packets only, in one page | vendor | no per-context memstore for user space |
| `wake` reads the core's power before it sends `START` | vendor | says why the core is off, not that a message timed out |
| Adaptive clocking is off by default | vendor | needs a message the caller has to send |
| A part that times out in `suspend` is noted and passed over | upstream | the vendor's; the power goes in any case |

## Verification

| Check | Evidence |
| --- | --- |
| T1 | 26 unit and property tests in `src/` |
| T2 model | `ladder` 14, `recovery` 12, `hostile` 7, `hazards` 7, `random` 1, `audit` 4 |
| T3 Kani | 7 harnesses: header parity (both packet types), user streams never privileged, protection spans, a full queue fits in the ring, an answer names one request, firmware ranges do not wrap |
| Linux tables | `oracle` 5, with `GPU_REF_DIR` set: static registers, protection, filter weights and bus, restore lists, and every register number against the vendor's sources. They skip, and say so, without it |
| Surprise removal | each register access of a path with work, a hang and its recovery ends in `Gone` |
| Cancellation | every await of the ladder, the way down and recovery |
| Control futures | `Send`, each under 2 KiB in a debug build |
| Bench | `datapath` compiles; no timing is claimed |

The model is written from the same sources as the driver. Its head lists where
those are silent and it had to choose: timing, what survives a collapse, how
`CP_WAIT_TIMESTAMP` compares. A test that passes says nothing about these.

Each of these was taken out of the driver once, and at least one test failed:

| Remedy | Test |
| --- | --- |
| BV's own start mark | `a_forged_fence`, `whose_page_fault` |
| BR waits for BV's fence; BV cleans its caches | `the_fence_covers_both_threads` |
| Synchronisation after a table switch | `a_full_queue` |
| Synchronisation and wait before it | `a_switch_begins_by_waiting` only: in the model each covers for the other |
| A dropped write pointer is noticed | `a_core_that_stays_off` |
| Core kept on, and its power checked, while the host reads its registers | `an_interrupt_near_a_collapse` |
| Restore lists, privilege of the ring, register protection | all that start |
| Core held during bring-up and released after | all that start |
| Bus halt cleared; resource controller woken and put to sleep; message queues reset | all that start |
| Memory guard written again after secure mode | all that run a stream |
| Late answers dropped, by request and not by header bits | `levels`, `a_request_and_its_answer` |
| Firmware's state polled while waiting | `a_crash_of_the_gmu` |
| The guilty one is not replayed; nonsense start marks convict nobody | `a_forged_fence`, `start_marks_of_nonsense` |
| A space in use is not released | `a_table_goes_away` |
| Only the causes read are cleared | `an_interrupt_is_cleared_narrowly` |
| Fence after the answer queue's read index | `clean_path` |
| Privilege bit cut from a stream's length | `a_privileged_stream_cannot_be_encoded` |

Clearing the message interrupt could be left out unnoticed: the driver polls
the queue anyway. Linux clears it, and so does this.


## First run on silicon

Nothing below has been tried. Call the steps one at a time at the lowest level
with `Features::collapse` off, and stop at the first failure. After each one:
`abort`, the recovery steps up to `power_lost`, then try again.

| Step | Success | If it fails |
| --- | --- | --- |
| `prepare` | slices read, three expected | `Gone`: CX or a clock is off. `Slices`: wrong window |
| `load`, `start_gmu` | the firmware reports itself | the SMMU's fault registers first: the GMU runs from its own map (stream 5). Then the log in `Gmu` |
| `announce` | every message acknowledged | the refused message is in the error |
| `wake` | the core has power | `CoreOff`: the votes in the power tables |
| `configure`, `boot` | ring consumed | a fault on the ring: globals missing in the kernel's table |
| `leave_secure`, `first_fence` | value, then interrupt | zap image; then routing (SPI 300) |
| job in a second space | done | the aperture |
| `Features::collapse` on, jobs 100 ms apart | done | the restore lists |

## Known gaps

* **Hardware scheduling** (`adreno_gen8_hwsched*.c`), which is what the phone's
  own kernel uses: contexts, commands and fences as GMU messages. Without it
  the GMU cannot wait for or signal hardware fences.
* Preemption: one ring, one priority. A long job delays everyone for up to a
  second.
* Low-priority compute (LPAC) and ray tracing queues (AQE).
* Secure contexts and protected content.
* Counters for user space, crash dumps beyond `Capture`, coresight.
* Thermal and power limits that the host changes at run time. The settings
  sent at start stay.
* A stalled page fault can be terminated, not resolved and retried.
* The GPU's counter starts from `Platform::ticks` and is late by the time
  between reading and writing. Linux writes it the same way.
* What `CP_WAIT_TIMESTAMP` does when numbers wrap at 2^32 is not in the
  sources. The model compares with wrap.
