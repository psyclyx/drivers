# GPU drivers: design

The contract for `drivers/gpu/*`, `subsys/gpu` and the page-table and ring
primitives under them. Read `ARCHITECTURE.md` first; this file only says what
GPUs add. Targets now: Adreno 619 "holi" (OnePlus Nord N200) and Mali-G715 CSF
(Pixel 9 Pro). Targets later: amdgpu, nova/nouveau, xe.

## 1. What the two targets teach

They sit at opposite ends, so whatever fits both is probably real.

|                      | Adreno 619 holi | Mali-G715 |
|----------------------|-----------------|-----------|
| Who fills the ring   | the driver      | the user, or an optional driver layer |
| Who picks work       | ring order      | the driver picks groups for slots, firmware runs the queues |
| Address space switch | a packet in the ring, any number of spaces | bind a space to one of a few slots, stealing if needed |
| TLB invalidate       | the SMMU's, by ASID | the GPU MMU's: lock, flush, unlock |
| Completion           | 32-bit seqno, interrupt | 64-bit seqno, "something changed" interrupt |
| Smallest reset       | the whole GPU, then replay | one queue group |
| Power                | the driver writes some registers, the caller does rails and clocks | firmware powers cores, the driver powers L2, the caller does rails |

## 2. What is shared, and what is deliberately not

The rule: **share a thing when two drivers in the tree use it today, and it
is arithmetic or a small state machine rather than control flow.** A missing
abstraction locks nobody in. A wrong one does.

| Shared | Where | Why there |
|--------|-------|-----------|
| Radix table over donated pages | `iommu::arm::tree` | Both MMUs walk Arm stage 1, 4 KiB. It sits beside the small DMA `Domain`, which is unchanged |
| Variable-length word ring | `hw::ring::WordRing` | Reserve, wrap or pad, commit. `DescRing` has fixed entries |
| `Timeline`, `Point`, `Status` | `gpu` | Wrap-safe completion, tolerant of forged and stale values |
| `Fault`, `Cause`, `Scope` | `gpu` | What an embedder must know to pick a victim, in one vocabulary |

| Not shared | Why | Revisit when |
|------------|-----|--------------|
| A `Gpu`/`Queue` trait | Two implementations written at the same time prove little. `subsys/gpu/tests` runs one client routine over both drivers through a *test-local* trait, so we learn whether the shape holds without publishing it (section 8) | a third driver fits the test trait unchanged |
| Scheduler | `pick -> ring`, `pick groups -> slots` and identity are different functions | never, probably |
| VA interval map (`drm_gpuvm`) | Neither driver needs one: the page table is the truth. The embedder keeps its own map of objects | a driver needs per-mapping state |
| Slot allocator with LRU | Only Mali uses it. Written as a standalone pure module there | amdgpu VMIDs |
| Page-table format trait | One geometry today. Drawn from it, a trait would miss 16-byte entries, dual tables and level tables chosen per mapping | the first desktop GPU |
| VRAM allocator, firmware channel, reset ladder, residency | No user, or no common signature | per driver |

`reference/gpu-notes/desktop.md` (local, not committed) has the survey behind
these verdicts.

## 3. Rules that keep desktop possible

Each is a trap that is natural on a phone. All apply to both drivers now.

1. **A mapping change is a value, not an event.** `map` and `unmap` return the
   invalidation they owe. Backing memory and table pages are reusable only
   after that value is handed back complete (`flushed`). Nothing invalidates
   behind the caller's back, and nothing waits inside `unmap`.
2. **Plan, then commit.** Everything that can fail (range, conflicts, table
   pages) is checked before the first entry changes.
3. **Leaf attributes are the driver's bits.** Shared code never names a memory
   type. PTE formats change between generations of one vendor.
4. **An interrupt is a hint.** `take_irq` returns what to look at. Completion
   is read from memory. Every wait for work also has a deadline, so a lost
   interrupt costs latency, not a hang.
5. **Order holds within one timeline only.** A dependency is a `Point`. A job
   may complete on several.
6. **User-visible memory is a claim, not a fact.** A user stream may write any
   page mapped in its space. A completion counts only if it was issued, and
   where hardware offers a privileged witness, only if that agrees.
7. **An address space is a caller-owned value.** ASIDs and AS slots are how
   hardware names it for a while, not what it is.
8. **Faults carry a `Scope`.** The driver says how far the damage reaches
   (queue, group, space, device). Policy above decides who is told. Shared
   code never replays; Adreno does, locally, because its ring makes it safe.
9. **The host may not be the ring's writer.** Queue memory plus doorbell is
   one layer. Emitting kernel instructions into it is another, optional one.
10. **Nothing in `subsys/gpu` is "the device".** No global instance: desktops
    have several engines, tiles and hubs.

## 4. Power and the embedder

Neither driver depends on a clock, rail or interconnect crate. Each documents
an ordered list of what must be true, and checks the part it can read. Powered
state is part of the lifecycle: any method that needs registers returns
`Invalid::Asleep` rather than touching a dead bus. `power_lost()` tells the
driver that its registers are gone while its memory is not.

**Bring-up is a ladder.** `start` is a convenience over public steps, each of
which ends in something observable, so a first run on silicon says which rung
broke. The steps appear in each driver's Lifecycle table and error labels.

| Adreno | Mali |
|--------|------|
| `identify`: chip id, counter advances at 19.2 MHz | `identify`: GPU_ID, feature registers |
| `power_on`: SPTPRAC acknowledged | `reset`: RESET_COMPLETED |
| `configure`: static registers, protection table | `power_l2`: L2_READY |
| `boot`: ME_INIT retired, ring idle | `boot`: MCU raised GLOBAL_IF, interface parsed |
| `leave_secure`: zap or trust register, ring idle | `init_global`: configuration acknowledged, ping |
| first fence from the kernel table | first sync object from a kernel group |
| table switch and a user stream | user stream |

## 5. Adreno: values and owners

| Value | Context | Holds |
|-------|---------|-------|
| `Controller<M>` | control | core and wrapper windows, `State`, `Config`, chip row |
| `Queue<D, N>` | data | ring, privileged read-pointer shadow, fence page, `Timeline<u32>`, up to `N` in-flight records |
| `Space<D, C>` | control | `Tree`, ASID, the globals mapped into it |
| `IrqHandle<M>` | irq | status and clear registers |

* Every `Space` maps the same `Globals` at the same addresses, as the vendor
  does. Holi has no split tables.
* The driver never sees the SMMU driver. Invalidation goes through
  `iommu::Invalidate`; the table switch goes through the ring.
* The microcode turns on both halves of the address space when it switches
  tables, so the SMMU driver must point the upper one at an empty table
  (`External::upper`). The adreno `platform` test runs both drivers together.
* A fault that did not stall names nobody: by the time it is read the ring may
  have moved on. Blame needs a stalled fault, which costs a reset. The
  embedder chooses, through the SMMU's policy.
* The GX GDSCR belongs to the GDSC owner. The driver returns the step that
  owner must do and does not write that register.
* Recovery order: mask, capture, release a stalled SMMU fault (caller, through
  the IOMMU), halt the bus, power cycle, start, fail the guilty submission,
  replay the later ones.

## 6. Mali: values and owners

| Value | Context | Holds |
|-------|---------|-------|
| `Controller<M, D, N, Q>` | control | the parts below, which only it can combine, and which group is on which slot; `tick` returns the next deadline |
| its `Gpu<M>` | control | reset, L2, the one cache-flush channel (submit/poll) |
| its `Mmu<M>` | control | AS registers and slots; the lock, edit, flush, unlock sequence |
| its `Firmware<M, D>` | control | MCU address space, sections, global interface |
| `Groups<D, Q, G>` of `Group<D, Q>` and `Queue<D>` | caller | suspend buffers, ring, input and output pages |
| `Jobs<D, J>` | caller, optional | the kernel's ring writer: call a stream, signal, `Timeline<u64>` |
| `Space<D, C>` | caller | `Tree`; holds a slot only while resident |
| `Heap<D, N>` | caller | tiler heap chunks |
| `IrqHandle<M>` x3 | irq | JOB, MMU, GPU |

* Chip facts come from a table keyed on GPU_ID, errata as a `flags!` set.
* 4 KiB leaves only. The vendor kernel refuses larger ones on this chip.
* Map: edit, LOCK, FLUSH_PT, also where nothing was mapped before.
* Unmap: LOCK, edit, L2 and LSC flush, wait for shader core transitions,
  FLUSH_PT. Never FLUSH_MEM. L2 goes off before the MCU is disabled.
* Protected mode and GPU sleep are out of the first version and refused
  explicitly.

## 7. How we get confidence without the hardware

In order of what they catch:

1. **Models that behave, not just respond.** The Adreno model runs the ring:
   it decodes PM4, checks parity, enforces protected mode and CP_PROTECT, and
   walks the real page tables through the SMMU model with a TLB that stays
   stale until invalidated. The Mali model runs a small MCU: it checks that
   the firmware image was mapped and *cleaned*, serves the request/ack
   interface, executes the instructions the driver emits, and loses suspend
   buffers that were not flushed. Memory in both is non-coherent.
2. **Order is checked by consequence.** Every ranked hazard in the study notes
   has a test that fails when the driver gets it wrong. A hazard test is only
   accepted once it has been seen to fail with the fix removed.
3. **An oracle we did not write.** Register sequences, tables, packets and
   lock-region encodings are compared with the Linux C, compiled or
   extracted mechanically. Real firmware images from linux-firmware go through
   the parsers (local only, skipped when absent).
4. **Interruption.** Cancellation at every await and removal at every access,
   for bring-up, submission, unmap, suspend and recovery.
5. **One client over both.** `subsys/gpu/tests/client` maps memory, runs work,
   faults, hangs, recovers, sleeps and checks that a bystander survives.
6. **A second reader.** A review pass by someone who has the study notes and
   the code but not the author's reasoning.

What stays unknown until silicon is listed in each README, with the rung of
the ladder that would show it.

## 8. What one client over both drivers taught us

The client in `subsys/gpu/tests/client` knows addresses, work, `Point`s and
`Fault`s. That was enough to write every routine once. What the two adapters
under it had to hide is what a common interface would have to decide:

| | Adreno | Mali |
|-|--------|------|
| Room for work | one ring for everybody: `Full` is somebody else's work too | each client's own |
| Who ends with a fault | one submission; the client's later work is replayed | the client's whole group |
| Who else notices | everybody, for the length of a reset | nobody |
| Results in the GPU's caches | the driver's fence flushes them | the stream flushes them |
| Letting go of a space | the idle GPU rests in it: move it off first | `release_space` evicts it |

None of these is arithmetic, and each is policy an embedder may want to see.
That is the argument for keeping `subsys/gpu` a vocabulary for now. `Point` and
`Fault` survived contact unchanged, and are what a desktop driver should
start from.
