# halos-mali-csf

A pure, verified, `no_std` driver for Arm Mali GPUs with a command stream
frontend (CSF), architecture 11: the Mali-G715 (tTUx) of the Pixel 9 Pro (Zuma
Pro). It resets and powers the GPU, loads and runs its firmware, manages
address spaces, and schedules groups of command queues. No allocation, no
locks, no atomics, no `unsafe`.

**It has never run on hardware.** The evidence below comes from a device model,
from proofs, and from comparison with Linux code. See
[First run on silicon](#first-run-on-silicon) for what to do first and for the
list of what is unconfirmed.

Ownership, concurrency, interrupts, the lifecycle table and the wiring of a
control loop are in the crate documentation (`src/lib.rs`).

## Scope

| Implemented | Where |
|-------------|-------|
| Chip table (tTUx, lTUx) with errata by revision; counts read from registers | `chip.rs` |
| Soft reset, hard reset, "cycle the rails"; base configuration; L2 with the board's slice hash; the one cache-flush channel | `power.rs` |
| 16 address space slots with LRU reuse; map and unmap with the GPU2019_3901 sequence; 4 KiB pages only | `mmu/`, `slots.rs` |
| Firmware image parser, usable alone; loading; boot; interface discovery with every pointer checked; configuration, ping, halt | `wire/image.rs`, `fw/` |
| Groups and queues; strict classes with rotation; suspend, resume, terminate; cross-queue waits off the slot; progress timeout; faults with their `gpu::Scope` | `sched/` |
| Queues filled by user code, and optionally by the kernel, with completions | `sched/`, `jobs.rs` |
| Tiler heap and its out-of-memory answers | `heap/` |
| Power down and up with groups saved; recovery that keeps saved groups | `ctrl.rs` |

Refused on purpose: protected mode, GPU sleep (`SLEEP`), 2 MiB pages, other
architectures. The embedder's: rails, clocks, DVFS, SLC partitions, the stage-2
filter, and which user may do what.

### Linux files covered

* `drivers/gpu/drm/panthor/`: `panthor_gpu.c`, `panthor_mmu.c` (hardware part),
  `panthor_fw.c`, `panthor_sched.c`, `panthor_heap.c`, `panthor_device.c`
  (suspend, resume, reset), and the register headers.
* The Pixel vendor driver (kbase), for this chip's order and errata:
  `mali_kbase_pm_driver.c`, `mali_kbase_mmu_hw_direct.c`, `mali_kbase_mmu.c`,
  `mali_kbase_csf_firmware.c`, `mali_kbase_csf.c`, `mali_kbase_csf_scheduler.c`,
  `mali_kbase_csf_tiler_heap.c`, `mali_kbase_csf_reset_gpu.c`,
  `mali_kbase_hwconfig_issues.h`, `platform/pixel/pixel_gpu_power.c`.

Where the two disagree, the vendor's choice for this chip wins: L2 off before
the MCU, no `FLUSH_MEM`, a hard reset after a failed soft one, the L2 hash, the
firmware's eviction timer, a reset after an error the firmware reports in
itself.

### Groups that will not leave

The firmware kills what holds up a suspend after `Config::eviction` (4 s, the
vendor's), which costs one job: `CS_FAULT` with `CSF_RES_EVICTION_TIMEOUT`,
reported as `Report::Fault` with `gpu::Cause::Hang`. The group is saved and goes
on. The driver waits `Timeouts::group` longer than that before it asks for a
reset. In the recovery the firmware is pinged first. If it answers, whoever still
does not leave ends with `Cause::Hang`, and the others are saved. If it is
silent, everyone on a slot ends with `Cause::Collateral`, at once.

## Decisions that differ from Linux

* **One sync object per kernel job**, not per queue. An error stays with the job
  that had it, however late anyone looks.
* **Slot priorities are never shared, not even in transit.** panthor changes
  them all behind one doorbell. Here each new value is one nobody holds, which
  also makes a rotation one request instead of one per group.
* **Recovery always flushes**, even if the firmware is dead. Finished results
  and saved groups may still be in the GPU's caches.
* **A job is over when its addition has been read**, not when the words after
  it have. The firmware publishes `EXTRACT` when it likes, so the driver rings
  the queue's doorbell for it, as kbase does, and looks again. Ring space is
  reused only once it has been read. panthor goes by the sync object alone,
  which the streams can write.
* **An idle group keeps its slot between rotations** if a busy group is not
  waiting for it. panthor may swap it for an idle group of a higher class.
* **A duration of zero becomes one timer unit.** Zero means "off", and for the
  core power-off timer it would hand the shader cores to the host.
* **A lock region has bit 14 clear at the 32 KiB minimum**, as kbase does.
  panthor leaves the bit set where the address has it.

## Power

What must hold before `identify`, `start`, `recover` and `resume`, in this
order. It follows `gpu_pm_power_on_top_nolock()` and
`gpu_pm_power_off_top_nolock()` of the vendor's `pixel_gpu_power.c`.

| On | Off (after `suspend`) |
|----|-----|
| 1. TOP domain (`pd-g3d`) | 1. disable the three interrupt lines |
| 2. CORES domain (`pd-embedded_g3d`) | 2. stop DVFS updates |
| 3. resume the S2MPU, the stage-2 filter | 3. suspend the S2MPU |
| 4. allow DVFS updates | 4. CORES domain |
| 5. battery current limiter ratio | 5. SMC `0x82002010(0, 12, 0, 0)` |
| 6. SMC `0x82002010(0, 12, 1, 0)`; the vendor logs a failure and goes on | 6. TOP domain |
| 7. tell the driver: `Rails::Lost`, or `Rails::Kept` if TOP never went off | |
| 8. enable the interrupt lines | |

* The top clock never runs slower than the cores' clock: raise top first, lower
  cores first.
* With the rails off, no register may be read: the bus can hang. The driver
  returns `Invalid::Asleep`. The interrupt handles cannot know, hence step 1.
* If the rails go without `suspend`, call `power_lost`, then `recover`.
* `CycleRails` from `start`, `resume` or `recover` means: off, `power_lost`, on,
  `recover`. Asked for twice, the GPU is beyond repair. With the rails off,
  everything can still be taken back.
* Every page given to the GPU must be permitted in the S2MPU first.
* Memory is not coherent. A page must be mapped with the same cacheability by
  the CPU and by the GPU.
* The register page at `0x10000` (`LATEST_FLUSH`) is unreadable while the GPU
  is off. If user code maps it, put a page that holds 1 in its place, as Linux
  does. 0 always flushes.

## User-mode queues

Give user code the first page of `Queue`'s pages (`INSERT`), uncached and
writable, the second (`EXTRACT`) read-only, and the doorbell page at
`0x80000 + n * 0x10000` for `Group::doorbell()`. That page changes with the
slot, so take the mapping away when the group leaves it. Work queued off a slot
is heard through `kick`. A ring at someone else's doorbell only makes the
firmware look once more.

### What a hostile group can do

| It can | It cannot |
|--------|-----------|
| write any memory mapped writable in its space, sync objects included | reach another space, the firmware's memory, or its own suspend buffer and queue pages through the GPU |
| claim that a kernel job is free of error | claim that a job is done before the firmware has read its commands, or one that was never submitted |
| withhold its own completions: a job that matters needs a deadline, then `condemn` | hold back anyone else's |
| fault, hang, or run out of heap, and lose its group or its space for it | end a group in another space, unless it hangs the whole GPU: saved groups then survive the recovery |
| name any address as its heap | get a chunk for it: look the address up, `Heap::answer` decides |

`tests/hostile.rs` tests this with random hostile streams beside a bystander.

## Verification

Tiers as in `ARCHITECTURE.md`. T0 holds for the whole crate.

| Component | Tier | Evidence |
|-----------|------|----------|
| `mmu::encode` | T3 | Kani `lock_region_covers_and_is_smallest`, `attributes_stay_in_their_bits`, `transcfg_fields`; equal to kbase |
| `wire::image` | T3 | Kani `image_entry`; damaged images as proptest; 7 real images |
| `fw::layout` | T3 | Kani `interface_discovery` and `interface_lines`, for one group with one queue; proptest for 8 with 8 |
| `wire::instr`, `wire::timer` | T3 | Kani; equal to panthor's encoders and conversion |
| `slots`, `request`, `heap::oom`, `sched::wait` | T3 | Kani; proptest against a list; equal to panthor |
| `sched::plan` | T3 | Kani `priorities_never_meet`; proptests for soundness and against starvation; same picks as panthor's tick |
| `jobs` | T2 | unit tests of both witnesses, wrap, reuse, abandonment; scenarios with a late `EXTRACT` |
| `power`, `mmu`, `fw`, `sched`, `ctrl`, `irq` | T2 | scenarios below, against `halos-mali-csf-model` |

T4 (equivalence of register traces with Linux) is not claimed.

* **Scenarios**: 126 tests here, 96 of the model. Every scenario ends
  by checking that the model saw no violation.
* **Interruption** (`tests/recovery.rs`): start, tick, attach, detach, map,
  unmap, suspend, resume and recover, each dropped at every await and then
  continued. Start, suspend, resume and recover are also dropped at every await
  and followed by an attempt to take all memory back. A reset and a dead firmware at every step of a workload.
* **Removal** (`tests/audit.rs`): the device disappears at every access of a
  whole life. Every run ends in `Gone`, without a panic or a hang.
* **Audits** (`tests/audit.rs`): `probe::audit::{fences, sync}` find nothing.
  Reads of page tables are left out: only the CPU writes them.
* **Random** (`tests/random.rs`): groups, faults, waits, heaps, power cycles and
  resets at once. 64 cases per run; 5,000 were run once, and as many hostile streams.
* **Kani**: 17 harnesses, all successful (`scripts/kani.sh -p mali-csf`).
* **Miri**: the 39 unit tests are clean (`MIRIFLAGS=-Zmiri-disable-isolation
  PROPTEST_CASES=4 miri test -p halos-mali-csf --lib`). The scenarios were not run
  under it.
* **wasm**: `model/examples/mali_csf_wasm_demo.rs` runs under wasmtime, from
  `identify` to a job and through a power cycle.

### Hazards, seen failing

Each line was checked by removing the fix and watching a test fail
(74 mutations).

* Memory: firmware sections or interface words not cleaned; interface words or
  `EXTRACT` read from a stale CPU cache; slot 0 not enabled.
* Ownership: memory given back, or page tables changed, while a dropped or hung
  reset had not stopped the GPU.
* Caches: no flush on suspend, in recovery, on eviction or release; a
  flush skipped and believed; state believed saved without one; no flush once
  the firmware is dead; a stale flush id; pages reused before the edit is over.
* MMU: `FLUSH_MEM`; no lock; lock region of 4 KiB, or off by one; no flush on
  unmap; no invalidation on map; no wait for the cores; an interrupted edit
  forgotten; 2 MiB blocks; a retired slot given away while pinned; a faulted
  space not shut; a detached group's memory left mapped for the firmware; cached
  memory private to each core.
* Power: MCU off before L2; L2 hash not enabled, or written once only; reset
  interrupt masked; no hard reset; registers or interrupts handled without
  power; protected mode not refused.
* Requests: `JOB_IRQ` cleared after the read; `IRQ_ACK` after the queues, or
  never; toggles set to 1; `HALT` left set; group doorbell without queue bits;
  kernel doorbell without group bits; CPU signal without a doorbell; OOM
  acknowledged at once, or before its answer.
* Scheduling: equal priorities, also in transit; `EXTRACT_INIT` zero; `INSERT`
  wrapped; waits off the slot never looked at; suspended instead of terminated
  after a fault; old faults, statistics or bus faults given to the wrong owner.
* Units: timer unit, timer zero.
* Jobs: completion without `EXTRACT`, `EXTRACT` without completion; a sync object
  not cleared for its next job; a heap chunk lost by an undelivered answer; a
  finished job that waits for the end of its ring entry; nobody asking for
  `EXTRACT`, looking again, or saying that a group's is final; asking so often
  that it never comes, or that the GPU never rests.
* Recovery: eviction timer not programmed; the host less patient than the
  firmware; a group that forces resets not named; one hung address space slot
  costing every group; silent firmware given seconds to save groups; an internal
  error of the firmware taken for the group's; a group called over while it still
  runs; a flush while L2 goes off.

### Compared with Linux

Small pieces of panthor and kbase were extracted, compiled outside this
repository and run beside the driver's functions on random and boundary inputs.

| What | Inputs | Result |
|------|--------|--------|
| lock region | 21,045,938 | equal to kbase; panthor differs in bit 14 at the minimum size (925,176) |
| page-table entries, whole | every kind | Cached: panthor's, and the vendor's for memory shared between cores. Uncached: the vendor's; panthor adds "outer shareable", which means nothing for memory in no cache. panthor also sets nG and the privileged XN bit, the vendor and this driver do not. The vendor leaves cached memory private to a core unless the client or a heap asks otherwise, and firmware memory too, which only the MCU caches; here it is always shared, as in panthor |
| `MEMATTR` for those entries | both | equal to panthor; the vendor's default leaves allocation to the hardware (0x88, here 0x8f) |
| OOM decision | 411,600 | equal to panthor, 343,350 of them refusals |
| kernel job sequence | 504,000 | equal to panthor |
| timer conversion | 20,000,000 | equal, except zero durations (310,165), see above |
| heap chunk pointer | 5,000,000 | equal |
| sync waits | 20,000,000 | equal to panthor; kbase compares only 32 bits of 64-bit waits |
| choice of groups in a tick | 3,000,000 | same classes and idleness as panthor in every full tick. In partial ticks the busy groups are the same, idle ones differ as described above |
| registers, fields, interface offsets | about 270 | no difference among those found by name. 6 of 67 GPU registers and a few interface words have no counterpart of the same name and were not compared |

The entries were once called equal after a comparison of the `MEMATTR` byte alone.
That hid cached entries without their shareability, so whole entries are compared
now, and the model reports a shader core or tiler that writes through one.

## Sizes and speed

Futures in bytes (64-bit, test profile, 8 slots, 2 queues, 16 groups): start
1128, recover 1144, tick 1616, suspend 664, resume 856, attach 1048, detach 848,
map 648, unmap 680, release_space 688. `Controller` 3008, `Groups` 6080, `Space`
312. All futures are `Send` (`tests/send.rs`).

`cargo bench -p halos-mali-csf` on x86_64, no device: 14 ns to push a job.

## First run on silicon

Guidance, untested. Go one rung at a time instead of calling `start`, and log
the result of each. A `Hal` whose `Diag` prints events shows every wait with its
bound. Keep DVFS at a low fixed step and do not suspend until the end works.

| Rung | Do before | What it proves | If it fails |
|------|-----------|----------------|-------------|
| `identify` | rails and clocks, table above, steps 1 to 6 | the bus answers; architecture 11, plausible counts | bus hang or `Gone`: a rail, clock or the protection SMC. `Unsupported`: print `GPU_ID` |
| `reset` | nothing more | `RESET_COMPLETED` rises | `CycleRails`: clocks stopped, or the rails came up badly |
| `power_l2` | check `asn_hash` against this board's device tree | L2 answers | `L2On` timeout: the TOP rail or its clock. A wrong hash does not show here |
| `boot` | firmware memory and tables permitted in the S2MPU; the image that belongs to this chip | slot 0, page tables and firmware memory are right | `Boot` timeout. Read `MCU_STATUS`, `AS0` fault status and `GPU_FAULTSTATUS`. A translation fault: tables or their cleaning. A bus fault: S2MPU, or the hash. No fault: the wrong image, or its memory was not cleaned. `Interface`: the image speaks another version |
| `init_global` | set `Config::timer` from `CNTFRQ_EL0` | requests, doorbell 0 and answers work | `GlobalInit` or `Ping` timeout: cacheability of the shared section |
| a kernel group with an empty stream | enable the interrupt lines; one space with ring, sync objects and stream | scheduling, a group's space, completion | `GroupState` timeout: suspend buffer, or the S2MPU for the group's pages. A report with a fault: its `gpu::Cause` says which |
| the same without interrupts | mask the lines, call `tick` only | what is missing above is an interrupt line | works here only: interrupt numbers or trigger |
| `map` and `unmap` under load | fill a page from the GPU, unmap, read it | the edit sequence | `AsCommand` or `CoreTransition` timeout; stale data: flush |
| `suspend`, `resume(Rails::Kept)`, then `Rails::Lost` | rails stay on the first time | order of power down; saved state | `Halt`: a group still ran. A fatal group after resume: its state was not in memory |
| `give_up`, then `recover` with a saved group | | the reset ladder | |
| a user stream, then the tiler | a user-mode driver | everything. The first rung that needs shader cores, and so the CORES rail | no progress, or a translation fault |

### Unconfirmed

| What | What the driver does | Rung that tells |
|------|----------------------|------|
| revision, cores, slots, address bits of this part | reads them | `identify` |
| rate of the firmware's timer | takes it from the caller | `init_global`, then the time of a progress timeout |
| whether the public 11.8 firmware runs on Pixel silicon | takes the image from the caller | `boot` |
| interface version of the Pixel firmware | accepts major versions below 4, checks every pointer | `boot` |
| how a page denied by the S2MPU looks | treats it as a bus fault of one space if the GPU names it, else of the device | `boot`, user stream |
| how much of L2 `FLUSH_PT` flushes. The model assumes it does | does not rely on it: flushes L2 first | none needed |
| whether a queue stops until `CS_FAULT` is acknowledged | works either way | kernel group with a bad stream |
| how soon `EXTRACT` follows what was executed, and whether a doorbell always brings it | asks at once, then less and less often, at least once per `Config::period`; a completion waits for it | kernel group |
| that a job which outlives the eviction timer is a `CS_FAULT`, as the vendor's header lists it, and that the group is saved | works with a `CS_FATAL` too, which ends the group; if it never leaves, a reset | an endless shader, once shaders run |
| whether a successful `SYNC_ADD` clears the status beside the number | clears it itself before each job | kernel group, bad then good job |
| whether 2 MiB pages are safe here. The vendor forbids them | never uses them | |

## Known gaps

* The driver does not flush after a job. A finished job's results in memory that
  the GPU caches are visible to the CPU only if its stream flushed them.
* While a tick waits for a group that will not leave, up to 4.1 s with the
  vendor's timer, groups on slots run on, but nobody hears their news: tiler
  memory and completions wait. A shorter `Config::eviction` limits that.
* Protected mode, GPU sleep, utilisation counters (`IPA_CONTROL`), large pages.
* A heap chunk handed over just as its group leaves the slot may be forgotten by
  the firmware. It stays lent until the group is gone, as in Linux. Allow a few
  more than the streams need.
* If recovery cannot confirm its flush, groups saved since the last confirmed
  one end as `Collateral`, and results of finished jobs still in the caches may
  be lost.
* Page faults are only heard through the MMU interrupt. It is a level, so it is
  not lost, but if the line is dead the group runs into its progress timeout or
  the caller's deadline instead.
* A space whose slot was retired by a fault can get a second slot if a group in it
  runs again before the first is cleared. `Mmu::unmap` then flushes only the
  lower of the two, and the GPU may keep using the pages. Nothing stops this if the
  group was detached between the two halves of the interrupt: no report names the
  space then. Until it is fixed, do not attach a group to a space again after a
  page fault.
* Above 8 group slots in use, two groups can share a priority for a moment during
  a rotation, as in Linux.
