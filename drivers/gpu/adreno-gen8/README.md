# Qualcomm Adreno 840 (gen8.2.1)

The GPU of the SM8850 ("canoe"), chip id `0x44050a01`. Unlike the A619 it
sits behind a GMU: a small processor whose firmware owns the core's power.
The driver loads that firmware, tells it what rails and buses each level
needs, sets the static registers, starts the command processor (CP), runs
submissions in per-process address spaces and recovers from hangs. The
firmware can schedule the work, as on the phone, or the host writes the ring
itself, or several rings of which the urgent interrupt the others. Model-only: it has never run on the phone.

This is a crate of its own beside [`halos-adreno`](../adreno). Power, the ring's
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
| Scheduling by the firmware: contexts, dispatch, memory it asks for, preemption, reports of failures | vendor `adreno_gen8_hwsched.c`, `adreno_gen8_hwsched_hfi.c`, `adreno_hwsched.c`, `adreno_hfi.h` |
| Preemption without that scheduler | vendor `adreno_gen8_preempt.c`; upstream `a8xx_preempt.c` |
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
| `Rings<D, R, N, S>` | data | in place of `Queue`: `R` of them, one per level of urgency, and a record for each to be put aside in |
| `Switch<M>` | data | the registers that change rings |
| `Scheduler<D, C, N, S>` | data | in place of `Queue`: up to `C` contexts with a queue each, `N` submissions among them, and the memory the firmware asked for |
| `Bell<M>` | data | the register that wakes the firmware |
| `IrqHandle<M>` | interrupt | status and clear registers |
| `Watchdog` | control | deadline of the submission at the head |

`submit` and `poll` neither wait nor allocate. `N` submissions always fit in
the ring (checked at compile time), so `Invalid::Full` means `N` are in flight.

Two threads of the CP read the ring. BV sorts out what is visible, BR renders,
and each has caches of its own. At the end of a submission BV cleans and
stores its fence, BR waits for that, cleans, stores the fence that counts and
raises the interrupt. Ring packets write with privilege and stream packets
without, so no stream can forge a fence.

## Three ways to submit

| | `Queue` | `Rings` | `Scheduler` |
| --- | --- | --- | --- |
| Start | `Controller::start` | `Controller::start_rings` | `Controller::start_scheduled` |
| Who writes the ring and switches spaces | host | host | firmware |
| Submission | `submit`, then `flush` if it was not delivered | `submit`, then `drive` | `submit`: a message in the context's queue and a doorbell |
| Order | one after the other | in order per level; the urgent level first | in order per context; by priority, then as the firmware likes |
| Preemption | none | between `R` levels, by the host (`Preemption`) | between four levels of priority (`Config::scheduling`) |
| Core's interrupts | host | host | firmware, except bus and memory errors |
| Hangs | `Watchdog` | `Watchdog`, and `drive` for a change that does not end | the firmware reports them: `Event::Failed` |
| Completion | fence in memory | fence in memory, per level | number in memory, per context |
| Hardware fences | none | none | `submit_after`, `signal_at` |
| After recovery | `replay` | `replay`, then `drive` | `resume` |

Choose one per power-up: the steps do not mix. The scheduler and the others
refuse each other's (`Invalid::State`). In all, memory decides what is done.
The firmware's `TS_RETIRE` message is only a reason to look.

Setting up the scheduler:

1. `Scheduler::new` with its pages and the room behind the globals for what
   the firmware asks for. Map `Scheduler::mappings` for the GMU and
   `Scheduler::globals` in every space.
2. `start_scheduled` calls your `Provider` for each piece of memory the
   firmware wants at its first start. Later starts reuse them.
3. `open` a context in a space, then `register` it. The firmware forgets all
   contexts when it loses power: register again, or let `resume` do it.
4. On a GMU interrupt with `GmuIrq::has_messages`: `service` until `None`,
   then `poll` until `None`. Do the same after every controller call that
   waits for the firmware, which may have taken the interrupt's cause.
5. For hardware fences see below.
6. `close` a context and wait for `Event::Closed` before its space goes. If
   `is_overdue` says so, recover.

## Rings that interrupt each other

1. `Rings::new` with a ring, a page and a record (`Rings::record_bytes`, tens
   of megabytes) per level. Map `Rings::globals` in every space. Then
   `start_rings`.
2. After each `submit`, each interrupt of the core and at the time it last
   returned: `drive`. It finds the most urgent ring with work, has the GPU
   change to it, and wakes the core for that. Then `poll` until `None`. A lost
   interrupt costs the time up to the limit and nothing else.
3. Give `Rings::running` to the `Watchdog`. It is `None` during a change,
   which has a limit of its own: ten seconds in Linux
   (`Preemption::timeout_ms`), in which a stream that never reaches a place to
   stop holds up the urgent work. The core's hang detector works on.
4. Recovery is the table below, with `Capture::base` for `Rings::settle`.
   What was put aside when another ring failed runs again from its start.
5. A space is in use while `Rings::holds` says so, also by a ring that has run
   dry. Submit nothing with the kernel's table to that level to let go of it.

At `Preemption::level` 1 streams are interrupted between their bins. They have
to mark these and to restore the state they set, as Mesa and the vendor's user
space do. With streams that do not, use level 0: between submissions.

## Hardware fences
## Hardware fences

With a `Scheduler` the firmware can wait for fences of `qcom,hw-fence` and
signal them ([`halos-qcom-hw-fence`](../../platform/qcom-hw-fence)). The two
crates share numbers only, so the caller sits between them:

1. Register the GPU there, vote for the SoCCP before each start and take the
   vote back after `power_lost`. Give the region, the number of table entries
   and a page per context to `SchedulerPages::fences`, and map the region when
   the `Provider` is asked for `Source::Fences`. If the vote fails, leave
   `fences` out.
2. After the start `Scheduler::has_fences` says whether the firmware knows them
   (message protocol 7 and later).
3. To wait: tell the fence driver that the GPU waits for the fence, then
   `submit_after`. Keep the reference until the submission is done. Work of
   other contexts can be waited for directly (`Dependency::Point`).
4. To signal: `create` a fence whose number is the lower half of the point's,
   then `signal_at` right after `submit`. The fence driver's transmit queue
   (`room`) must have a place for each of `Scheduler::signalling`, and one more.
5. `Scheduler::signalled` returns each of these fences once. If `done`, the
   firmware has passed it on. If not (its work failed or was dropped, or the
   GPU lost its power first), signal it with the fence driver. Then release it.
6. Answer `Event::Asked` with `answer`.

## What the embedder does

Power up:

1. If `Features::adaptive_clock` is set, tell the always-on processor:
   `{class: gpu, res: acd, val: 1}` over QMP (`gen8_gmu_aop_send_acd_state()`).
2. CX power switch, then the GMU's and hub's clocks. **Not** the GX switch: the
   GMU turns that on.
3. Start the GPU's SMMU: `Gmu::mappings` in the GMU's bank (stream 5),
   `kernel` in the streams' (stream 0), and no stalling on faults unless you
   handle it. `Config::canoe_gpu` in `halos-smmu-v2` has the unit's settings.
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

With the scheduler the table is the same, with `Scheduler::settle` and
`Controller::resume`. `Settled::condemned` says that Linux would refuse the
context's work from here on (it ran too long or used a fused-off unit): refuse
it in `keep` and close the context. If nobody is named and nothing failed, all
of it runs again. Bound how often you allow that.

The caller keeps the buffers of `Queue`, `Rings`, `Scheduler` and `Gmu` until CX
is off, and a space as long as `Queue::holds` names its table.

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
| Three modes in one crate | vendor | the phone's kernel only uses the firmware's scheduler; the ring is the path of its `adreno_gen8_ringbuffer.c`, and upstream's; several rings are that of its `adreno_gen8_preempt.c` |
| `Rings`: no timer and no work item, one call that decides everything | both | the same steps, but a lost interrupt is found by looking, not after ten seconds |
| `Rings`: the wait for the firmware to finish waking is never left out | vendor | Linux skips it when it submits in atomic context |
| `Rings`: no record for protected work, none in the user's memory, no counters saved | vendor | there are no secure contexts and no counters here; upstream has neither. The user's record needs an ABI with user space |
| `Rings`: each record has room for on-chip memory | vendor | Linux leaves it out for the most urgent ring, which nobody interrupts |
| The firmware's scheduler starts cold each time | vendor | Linux can record the start messages and replay them (warm boot), and ask for a soft reset. Both only save time |
| All preemption records are allocated at the first start | vendor | Linux adds the part for on-chip memory when a second context appears |
| `settle` believes the number in memory before the firmware's report | vendor | work that has ended is done, even if the firmware names it |
| The firmware gets no performance counter | vendor | Linux reserves one of the ones user space shares; here there is no such pool |
| Fences that a dead firmware owes are the caller's to signal | vendor | Linux hands those of failed work to the new firmware with `SKIP_MEMSTORE`, and signals by itself only on the way to sleep. One way for both |
| At most 16 fences to signal at a time, and no throttle | vendor | Linux lets 20 go unanswered, then puts callers to sleep |
| A wait belongs to a submission and is replayed with it, unless it was over | vendor | Linux has it as a drawing object of its own |
| The work behind a wait that times out is the one that failed | vendor | Linux only logs which fence it was |
| A closed context's number is not reused while a wait names it | vendor | Linux keeps a reference |
| `close` does not wait | vendor | `Event::Closed` and a deadline of the same 30 seconds |
| Each thread stores the number of a submission when it starts | both | without BV's, a fault in BV before BR arrives had no culprit, and replay repeated it for ever |
| Fences are the kernel's ring packets only, in one page | vendor | no per-context memstore for user space |
| `wake` reads the core's power before it sends `START` | vendor | says why the core is off, not that a message timed out |
| Adaptive clocking is off by default | vendor | needs a message the caller has to send |
| A part that times out in `suspend` is noted and passed over | upstream | the vendor's; the power goes in any case |

## Verification

| Check | Evidence |
| --- | --- |
| T1 | 29 unit and property tests in `src/` |
| T2 model | `ladder` 14, `recovery` 12, `hostile` 7, `hazards` 7, `scheduler` 34, `rings` 18, `random` 2, `audit` 4 |
| T3 Kani | 12 harnesses: header parity (both packet types), user streams never privileged, protection spans, a full queue fits in the ring, an answer names one request, firmware ranges do not wrap, memory for the firmware is never smaller than asked, a doorbell names the ring of the context's priority, submissions fit a context's queue, counters of the firmware's are believed only up to the last number given out, the records of the rings lie apart and in their span |
| Linux tables | `oracle` 8, with `GPU_REF_DIR` set: static registers, protection, filter weights and bus, restore lists, every register number, and the scheduler's message, feature, memory and error numbers and message lengths, and the packets for changing rings, against the vendor's sources. They skip, and say so, without it |
| Surprise removal | in each mode, each register access of a path with work, a hang and its recovery ends in `Gone` |
| Cancellation | every await of the three ladders, of `drive`, of the way down and of recovery |
| Control futures | `Send`, each under 2 KiB in a debug build |
| Bench | `datapath` compiles; no timing is claimed |

The model is written from the same sources as the driver. Its head lists where
those are silent and it had to choose: timing, what survives a collapse, how
`CP_WAIT_TIMESTAMP` compares. The firmware's scheduler is the largest such
choice: only its messages are known, so the model's order of dispatch, its
moments of preemption, what it asks memory for and when it calls a stream too
long are made up. A test that passes says nothing about these. For `Rings` the
registers, the head of a record and the packets are known; when the microcode
leaves a ring, how long that takes and what it saves beyond the head are the
model's.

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
| Scheduler: message before its index, index before the doorbell; numbers read before what they vouch for | `the_order_in_memory`, `clean_path` |
| The restore list is fenced before the core may collapse | `clean_path` |
| Contexts unregistered, their queues emptied and cleared memory cleared again after a power loss | `random_contexts_match_the_oracle` and most of `scheduler` |
| Reports and goodbyes that come while another answer is awaited are kept; the first fatal report counts | `a_goodbye_in_between`, `a_bad_context` |
| Numbers never given out are not believed | `numbers_of_nonsense` |
| An old handle does not name a slot's next context; a closing context takes no work | `a_context_leaves` |
| Nothing is submitted before the rest is back, which keeps the old order; dropped numbers are stored | `the_firmware_names_the_culprit` |
| The doorbell of the context's level | `preemption` and most others |
| The fault goes to the most urgent one that had started in that space | `whose_fault_among_the_interrupted` |
| Fences: a wait before its work, with the doorbell that says so, and not again once it is over | `fences_in_and_out`, `a_wait_that_is_over` |
| Fences: in order, none for work that is done, none beyond the last number | `fences_that_are_refused` |
| Fences: owed ones come back when the context, the work or the power goes, and the rest is handed over again | `fences_that_stay`, `fences_after_a_reset`, `a_wait_without_end` |
| Fences: answers and questions that come while someone waits are kept; no answer is an error | `answers_about_fences`, `a_question` |
| Fences: a wait's number is not taken for a submission's | `a_wait_without_end` |
| Fences: a context's queue holds all its waits at once | `room_for_waits` |
| Fences: a number that others wait for is not given away | `a_number_is_not_used_again` |
| Fences: a place used again starts empty; a wait takes its turn; a finished point is signalled at once | `a_place_that_was_somebody_elses` |
| Rings: write pointer and table of the ring to come, in memory before the registers | `between_bins`, `a_hang_after_a_change`, `clean_path` |
| Rings: the core is kept on during a change and let go after it | `a_drive_that_is_dropped`, `out_of_a_collapse` |
| Rings: a dropped write is repeated; the firmware is given time to finish waking | `out_of_a_collapse` |
| Rings: no write pointer for a ring that is not in the core; it follows after the change | `work_that_comes_during_a_change`, `out_of_a_collapse` |
| Rings: only what was in the core can be at fault | `a_hang_after_a_change`, `a_page_fault_among_rings` |
| Rings: a change has a limit, and is not taken for a hang of the ring before | `a_change_that_does_not_end`, `a_hang_before_a_change` |
| Rings: records cleared, and the microcode told where they are, after each start | `records_of_an_earlier_life` |
| Rings: each stores the table it is in; counters are cleared after a change | `a_table_that_a_ring_was_left_in`, `between_bins` |
| Rings: a place to stop after each submission, for both threads | `between_submissions` |
| Rings: a change is not over before the host has seen it | `a_stop_during_a_change` |
| Rings and scheduler: on-chip memory is saved with the rest (`gen8_start()`) | `between_bins`, `preemption` |
| Rings: no two submissions share a number for the watchdog | `numbers_for_the_watchdog` |
| The same memory at later starts | `memory_for_the_firmware` and all that recover |

Clearing the message interrupt could be left out unnoticed: the driver polls
the queue anyway. Linux clears it, and so does this.
So could the check that the wait the firmware asks about is still under way: a
wait that is over gets the same answer, and it is true. So could the note that a
record has carried the write pointer: the driver would write it once more.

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

* Hardware fences: what the firmware does with the fence driver's memory is not
  in the sources, so the model has a set of numbers in its place, and the two
  crates have only been tested apart. If the firmware dies between passing a
  fence on and saying so, the caller signals it a second time, as in Linux.
  A fence cannot carry an error from the firmware (`hfi_hw_fence_info::error`).
* With the scheduler: warm boot, soft reset, clock scaling by the firmware
  (`gmu_based_dcvs`; levels come from `set_level`), changing the priority of an
  open context, a list of streams longer than a message (`big_ib`), profiling,
  statistics and the thermal feature. The firmware's trace buffer is there but
  nobody reads it.
* With firmware core 5.1.6 and later the GMU also takes the core's bus
  interrupts. The driver leaves them where older ones have them.
* With `Queue` there is one ring and one priority, and a long job delays
  everyone for up to a second. `Rings` is for that.
* `Rings`: the user's own record (`adreno_prepare_preib_preempt_scratch()`,
  `SET_PSEUDO_NON_PRIV_SAVE_ADDR`), which streams of the vendor's user space may
  want at level 1, and the performance counters of an interrupted ring.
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
