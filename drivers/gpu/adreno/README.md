# Qualcomm Adreno 619 "holi"

The GPU of the SM4350: an a6xx part without a GMU, with one ring, no
privileged command buffers and no split page tables. The driver powers the
shader core, starts the command processor (CP), runs submissions in
per-process address spaces and recovers from hangs. It has only ever run
against its model.

## Scope

| Covered | Linux |
| --- | --- |
| Bring-up, halt, recovery order | `drivers/gpu/drm/msm/adreno/a6xx_gpu.c`, `a6xx_gmu.c`, vendor `adreno_a6xx.c`, `adreno_a6xx_gmu.c` |
| Static registers, clock gating, protection | vendor `adreno-gpulist.h`, `adreno_a6xx.c`; `a6xx_catalog.c` |
| Packets, submission, table switch | `a6xx_gpu.c`, vendor `adreno_iommu.c`, `adreno_ringbuffer.c` |
| Progress and hang policy, replay | `msm_gpu.c`, `a6xx_progress()` |
| Page-fault decode | vendor `a6xx_iommu_fault_block()`, `kgsl_iommu.c` |
| Operating points, speed bins, busy counter | vendor device tree, `kgsl_pwrctrl.c` |

"Vendor" is the phone's own kernel (msm-5.4 `drivers/gpu/msm`). One row of
`chip::Chip` describes the chip. Other chips, and an a619 with a GMU, are not
found by `Config::for_chip`.

Not here, and refused rather than ignored: preemption, clock-only naps,
protected content, performance counters for user space
(`chip::require(Feature::..)`) and mappings that snoop the CPU caches
(`Space::map` with `Prot::CACHE`). An unknown speed bin is refused too; upstream
gives such a part the fastest table.

## Values and owners

| Value | Context | Holds |
| --- | --- | --- |
| `Controller<M>` | control | two register windows, `State`, `Config` |
| `Queue<D, N, S>` | data | ring, read-pointer shadow, fence page, microcode, up to `N` submissions of `S` streams |
| `Doorbell<M>` | data | the write pointer register |
| `Space<D, C>` | control | page table in up to `C` chunks, ASID, the kernel's buffers |
| `IrqHandle<M>` | interrupt | cause and clear registers |
| `Watchdog` | control | deadline of the submission at the head |

`submit` and `poll` neither wait nor allocate. `N` submissions always fit in
the ring (checked at compile time), so `Invalid::Full` means `N` are in
flight.

A submission is **done** when the fence page says so *and* the shadow of the
ring's read pointer has passed it. Streams can write the fence page, because
the CP's own packet writes are unprivileged on this chip. Only the microcode
can write the shadow.

## What the embedder does

Power up:

1. Core clock at the lowest level (253 MHz, PLL at twice that), `vdd_gx` at
   its corner. CX power switch on. GX rail, then the GX switch with its reset
   and clamp steps. Clocks. Then the bus vote.
2. Start or restart the GPU's SMMU with `kernel.table()` in context bank 0,
   and with **no stalling** on faults unless you handle it (below). The CP owns
   `TTBR0` and `CONTEXTIDR` of that bank from then on. Do this after every loss
   of CX.
3. `Controller::start`. It asks your `SecureWorld` for the two firmware calls
   at the right moments: the SMMU aperture (`APERTURE`) before the microcode
   runs, the zap image (`ZAP_PAS`) after.

Interrupts: serve the **SMMU first**, then `IrqHandle::take_irq`, then
`Queue::poll` until `None`. `take_irq` clears the causes before it returns, so
what arrives later raises the line again. A page fault that did not stall is
for your log only; the GPU carries on and so does the queue.

Look at the `Watchdog` after each submission and each poll, and at the time it
returns. Poll before you look, then too: a completion whose interrupt was lost
is found that way, and is not taken for a hang.

Memory: every space needs an ASID of its own, from 0, 1 and 9 to 255; the
SMMU's other banks own 2 to 8. An idle GPU still sits in the last space it
ran. To retire that space, first submit an empty job in the kernel's.
Unmapped memory is free when the SMMU has completed the returned request
(`Space::release` waits for it).

Caches: the driver writes back the shader cache after every submission. The
colour and depth caches are the stream's job, as in Linux. Lines it leaves
there are lost if the next submission is in the same space. If it is in
another, the table switch writes them back first, under the **old** table, so
possibly long after the job was reported done:

* a range unmapped by then gives a late page fault;
* a range mapped to something else by then is overwritten, which damages only
  the space that left the lines;
* no other space's memory can be reached, but if faults **stall**, the late
  one stalls during the next space's submission, and that one fails as
  collateral.

To use an address again for other memory within one space, the stream that uses
it next has to invalidate the shader cache (`CACHE_INVALIDATE`). The driver
does so only at a change of space.

Power down: `stop`, `halt`, set `RetainGx::BIT` in the GX switch's register
(its owner does this, not the GPU driver), `power_off`, then bus vote, clocks,
GX, CX, then `power_lost`.

Recovery, also after a failed or cancelled step:

| | Who | Step |
| --- | --- | --- |
| 1 | driver | `abort`: mask, stop the CP, capture |
| 2 | SMMU | terminate a stalled transaction (`terminate_stall`). Say so with `StallsTerminated`. Otherwise the bus never drains |
| 3 | driver | `halt`, `power_off`. After an `abort` their timeouts are noted and passed over |
| 4 | embedder | cut GX **and** CX, call `power_lost` |
| 5 | driver | `Queue::settle(cause, ttbr0)`: finished ones are done, the running one failed. Give `ttbr0` only for a fault that stalled |
| 6 | embedder | power up, SMMU, `start` |
| 7 | driver | `Queue::replay(keep)`: the rest, in order, under their old numbers. `keep` refuses those whose space has gone |

The caller has to keep the buffers of a `Queue` until the GPU is powered down
(`into_buffers`), and the kernel's `Space` as long as anything runs.

## What a hostile stream can still do

It cannot complete someone else's work, write the shadow, the ring or the
microcode, reach a register in the protection table, or run a buffer with
privilege. It can:

* occupy the GPU for one second (`Patience::LINUX`: 250 ms and three
  extensions), and cost the submissions behind it a replay;
* read the ring, the fence page and the microcode, so it sees the pace of
  others, their stream addresses, and the table addresses, ASIDs and tags of
  their spaces;
* leave dirty colour or depth lines behind, with the effects described under
  "Caches" above;
* spoil the fence word. That can delay the report of a finished submission
  until the next one ends or the watchdog acts. It cannot fail or fake it;
* raise fence interrupts at will. Limit the rate at the interrupt controller
  if that matters;
* write `CP_SCRATCH_REG`, so `Capture::announced` is a hint only;
* read what the previous stream left in on-chip memory (GMEM) and in shader
  registers. Linux does not clear them either.

A fault that does not stall has no known culprit. The SMMU's `ttbr0` and
`contextidr` are those of the moment the record is read, and the GPU may have
switched since, so they are a hint. The driver blames nobody: the job carries
on and completes. An embedder that wants certainty turns stalling on. The GPU
then stands still at the access until the recovery above.

## Differences from Linux

Register writes, tables and packets were compared with both kernels: tables
mechanically (`tests/oracle.rs`), the bring-up sequence and packets by
compiling the C functions on the host against recording register accessors.
That harness is not in the repository.

| Difference | From | Why |
| --- | --- | --- |
| Protected range empty, not 256 MiB at `0xec000000` | vendor | no protected content; upstream does the same |
| Halt cleared and protected range set first, not last | vendor | upstream's order |
| Interrupts unmasked at the first fence, not in the static setup | both | until then the ladder reads the causes itself |
| Causes cleared once before the start | both | leftovers of a warm start |
| Interrupt mask `0x13d0e2c2`, not `0x03d0e242` | upstream | the vendor's |
| `CLOCK_CNTL_CCU0` as the vendor has it, not `0x2020` | upstream | it is the phone's own table |
| Protection entry 9 from `0x8d0`, not `0x8de` | upstream | vendor table for this chip |
| `UCHE_CLIENT_PF` 1, not `0x81` | upstream | the vendor's |
| `UCHE_GBIF_GX_CONFIG` adjusted | upstream | the vendor does |
| No `RBBM_NC_MODE_CNTL`, CP counter select or GMU clock-gating writes | upstream | GMU parts and counters; the vendor has none of them here |
| A shader power timeout is an error | upstream | the writes that follow would be lost |
| `CONTEXTIDR` gets the caller's tag | upstream | the vendor does; the SMMU reports it with a fault |
| The live table is not stored in memory | both | a stream could overwrite it; the SMMU knows it |
| No counter snapshots around a submission | upstream | no users |
| Fence, idle, shadow, then the fence **again** with the interrupt | both | Linux interrupts before the shadow moves. A handler that wants both would find one missing and nothing would wake it again |
| `CP_WAIT_MEM_WRITES` before each fence, always | both | the vendor has it only when faults stall, upstream never. It also puts the interrupt after the shadow's write |
| Extra `CP_SET_PROTECTED_MODE 1` after leaving secure mode | upstream | streams in the kernel's own space never pass through a switch |
| No soft reset; a new start needs a power cut | upstream | the vendor's normal path |
| The second-level stream's queued words are not added in `progress` | upstream | register not in the map; it only makes a hang verdict slightly less generous |

## Verification

| Check | Evidence |
| --- | --- |
| T1 properties and unit tests | 27 in `src/`, including a list-based model of the queue and one submission word by word |
| T2 model | `ladder` 14, `hazards` 14, `hostile` 17, `recovery` 8, `random` 1, `audit` 4 |
| T2 with the real drivers around it | `platform` 6: clock controllers, power switches, SMMU and secure call are the repository's own drivers over their models, in one register window. Power cycles, every speed under load, unmapping, a fault with and without stalling, a hang. Eleven mistakes in the embedder's order each fail it |
| Miri | the 27 unit tests, four cases per property; the model tests are too slow for it |
| T3 Kani | 6 harnesses: header parity (both packet types), user streams never privileged, protection spans, speed bins, a full queue fits in the ring |
| Random work | 24 seeds of 150 steps over three spaces with maps, unmaps, new spaces, faults, hangs and dead processes, against an oracle of memory contents and completion order. Each stray write is reported exactly once and costs nobody a job |
| Recovery | a spurious one at 160 moments of a five-job chain: no job runs twice, at most one fails |
| Cancellation | every await of `start`, `stop`, `halt`, `power_off`; one of `release` |
| Surprise removal | every one of 512 register accesses of a path with work, a hang and its recovery ends in `Gone` |
| Audits | no missing fence, no missing cache maintenance on that path |
| Linux tables | `GPU_REF_DIR` set: clock gating and protection against the C sources |
| Real microcode | `GPU_FW_DIR` set: linux-firmware's `a630_sqe.fw` is accepted |
| Control futures | `Send`; debug sizes 536 B `start`, 248 B `stop`, 488 B `halt`, 120 B `release` |
| Bench | 59 ns for submit and poll, 78 ns with a change of space (host, mocked registers) |

The last two tests skip, and say so, without those variables.

Each remedy below was taken out of the driver once, and at least one test
failed:

| Hazard (number in the study notes) | Test that fails |
| --- | --- |
| Shader core not on, or not waited for (4) | `rungs_in_order` and most others |
| Either halt left asserted, wrong halt register (5) | `a_halt_that_outlives_the_reset`, `down_and_up_again` |
| Read pointer written by hardware; shadow not privileged; ring or fence privileged (8) | all that start |
| First microcode word kept, not executable, too old (9) | all that start; `old_microcode_is_refused` |
| Zap before the microcode, no exit from secure mode (10) | all that start |
| A global missing from the tables (11) | all that switch |
| Wrong ASID, no invalidation, space retired while in use (12) | `released_memory_is_out_of_reach`, `a_cancelled_release` |
| Privilege bit in a stream's size (13) | `a_privileged_stream_cannot_be_encoded` |
| Protected mode off, no table, not enabled, last span finite (14) | `protected_registers`, `a_stream_in_the_kernels_space` |
| Gating changed with the SP clock on (15) | all that start |
| Interrupt cleared late or too broadly (16) | `a_late_cause_is_reported_next`; with the embedder's order swapped `an_event_during_the_handler_is_not_lost` |
| Power switch register written (17) | `down_and_up_again` |
| Hang acted on during a stall (18) | `a_hang_during_a_stall_waits_for_the_fault` |
| Unknown bin taken as 0 (20) | `an_unknown_bin_is_refused` |
| Only the fence, only the shadow, implausible fence values | `forged_fences`, `a_spoiled_fence_does_not_fail_a_finished_submission` |
| Interrupt before the shadow | `an_event_during_the_handler_is_not_lost` |
| Shader cache not flushed or not invalidated | `an_ordinary_day` |
| Colour or depth cache kept, no idle before the shadow, no wait for memory writes before the fence | `a_submission_word_for_word` only: the model shows no effect of these |
| Guilty job replayed, finished job replayed, dead space replayed, new work ahead of old | `at_every_moment`, `a_space_that_is_gone`, `a_recovery_that_fails_at_first` |
| Blame for a fault that did not stall | `a_late_fault_convicts_nobody`, `a_late_write_back`, `writes_to_the_globals`, `random_work_matches_the_oracle` |
| Lost completion interrupt taken for a hang | `a_lost_interrupt_is_not_a_hang`, `a_spoiled_fence_is_not_forgotten` |
| Watchdog names a submission that is already settled | `a_settled_culprit_does_not_run` |
| Removal read from a register a stream can fill with ones | `an_address_of_all_ones_is_not_removal`; no check at all: `looking_at_nothing` |
| Shader power-off timeout fatal after an abort, or passed over without one | `shader_power_that_stays_on` |
| Any fence or cache maintenance missing | `clean_path`, `a_completion_is_fenced` |
| Settings checked by reading them back | `unimplemented_bits_are_tolerated` |

Hazards 1 (aperture) and 7 (SMMU not restarted) are the embedder's;
`a_closed_aperture_hangs_the_first_switch` and
`a_forgotten_smmu_stops_the_boot` show how they look. Hazards 2 and 3 are the
clock and power-switch drivers'. 19 and 21 cannot arise: there is no
preemption and no GMU path.

`cargo run -p halos-adreno-model --example adreno_wasm_demo` starts the GPU,
runs one job and shuts down; it also runs under `wasmtime`.

## First run on silicon

Nothing below has been tried. Call the steps one at a time, at 253 MHz, with CX
held on, and stop at the first failure. After each failure use `abort`, the
way down, and a power cut before the next attempt.

| Step | Before it | Success | If it fails |
| --- | --- | --- | --- |
| `identify` | rails, both power switches, all clocks, bus vote | the always-on counter runs at 19.2 MHz | `Gone`: reads give ones, so AHB clock or a power switch. `Fault::Counter` with 0 ticks: no timer clock, or GX still clamped. Other rates: wrong clock parent. A frozen bus: a power switch is off |
| `power_on` | `gmu` clock for the wrapper window | shader core reports power | `ShaderOn`: GMU clock or GX rail |
| `configure` | | nothing can fail except `Gone` | then call `mismatches`: a few missing bits are normal, whole blocks reading 0 mean the shader core or a clock is off |
| `open_aperture` | SMMU started | firmware accepts | does not show until the first switch |
| `boot` | SMMU with the kernel's table, clean microcode pages | ring consumed, GPU idle | `Boot`: look at the SMMU's fault registers first. A fault at `0xfc010000`: table or SMMU. No fault and `CP_RB_RPTR` at 0: microcode. A read pointer that moved but an idle shadow: the shadow's mapping. `Fault::Microcode`: the CP's error bits |
| `load_zap`, `leave_secure` | the phone's own `a615_zap` image | idle again | refused by firmware: wrong image or region. `Secure`, or faults on every ordinary buffer: still secure. Do not try the other `SecureExit` as a fallback |
| `first_fence` | interrupt line routed (SPI 177) | value in memory, then an interrupt | `Fence`: the fence page's mapping. Value but no interrupt: routing or mask |
| empty job in a second space | aperture | done | a hang with the CP in the switch: aperture, or context bank 0 is not the GPU's. A fault on the ring afterwards: globals missing in the new table |
| user stream that writes a value | | value in memory | the space's own mappings, or cache maintenance |
| two levels up and down | rail before clock | the same job still works | clock tree; the GPU has no part in it |

Confirmed in linux-firmware's microcode (`a630_sqe.fw`, by disassembly). The
version on the phone is unknown, so watch for them there too:

* `CP_WHERE_AM_I` stores the pointer of what was consumed, not of what was
  prefetched (user stream: a completion before the data). Upstream relies on
  it for ring space only; here it also proves completion.
* The table switch writes the colour and depth caches back under the old table.
* The table switch flushes the TLB. The driver does not rely on it:
  `Space::release` waits for an invalidation of its own.

UNCONFIRMED. The step in brackets would show it.

* `CP_WAIT_FOR_IDLE` also covers the memory write of a preceding
  `CACHE_FLUSH_TS`. If not, an honest completion waits for the
  fence as before, but a forged one could come before the caches are written
  (no simple test; `forged_fences` on silicon).
* The microcode writes the shadow with privilege while everything else in the
  ring is unprivileged (`boot`).
* `CP_INTERRUPT_STATUS` clears when it is read. Neither Linux driver clears it.
  If it does not, later error reports repeat old bits (any refused register).
* A bus halt survives a soft reset. The driver clears it at every start
  either way (`boot` after a recovery).
* No hang interrupt comes before `CP_ME_INIT` completes (`boot`). The driver
  has its own bound.
* Whether SMMU state survives a loss of CX. Assume it does not.
* The reason for the vendor's quirk to write the protected range only once
  per boot of the phone (second `configure`).
* Framebuffer compression settings (highest bank bit 14) against the display
  (a compressed surface on screen).
* The version of the phone's own microcode; the file tested is
  linux-firmware's (`Microcode::parse`).
* System cache slices are left alone.

## Known gaps

* One ring and one priority. A long job delays everyone for up to a second.
* The mapping of globals costs five table pages per space.
* A stalled page fault can only be terminated, not resolved and retried.
* No crash dump beyond `Capture`.
