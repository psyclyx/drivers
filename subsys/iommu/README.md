# pure-iommu

The IOMMU core every IOMMU driver in this workspace implements: the
contracts an embedder's DMA layer programs against, lifted from what
`pure-smmu-v3` (Arm SMMUv3) and `pure-intel-iommu` (Intel VT-d) share.
`#![no_std]`, no allocation, no `unsafe`, no `dyn`, depends only on
`pure-hw`. Every trait is generic over the caller's `Hal`/`Barrier` and
resolved at compile time; the drivers' impls are one-line forwards to
their inherent methods.

The IOMMU core of Linux (groups, default domains, the DMA API, IOVA
allocation, `iommu_ops` dispatch) is not here: it is the embedder's.

## Scope

| Implemented | Where | Linux |
|-------------|-------|-------|
| `Prot`: `IOMMU_READ`, `WRITE`, `CACHE`, `NOEXEC`, `MMIO`, `PRIV` with Linux's bits | `prot.rs` | `include/linux/iommu.h` |
| `Domain`: `map(b, iova, pa, len, prot) -> Option<Flush>`, `unmap(iova, len) -> Flush`, `flushed(Flush)`, `iova_to_phys`, `page_sizes`, `iova_bits`; `Flush` an associated type | `domain.rs` | `iommu_domain_ops::map_pages`/`unmap_pages`/`iotlb_sync_map`/`iotlb_sync`/`iova_to_phys`, `pgsize_bitmap`, `geometry` |
| `PageSizes` (`pgsize_bitmap`) with `pick` (`iommu_pgsize()`: the largest page no longer than the length and aligned to both addresses) and `granule` | `domain.rs` | `drivers/iommu/iommu.c` |
| `Invalidate<F>` (`async` apply a flush) and `InvalidationQueue<F>` (sync `submit` → `Ticket`, `poll` → `Poll<Result>`) | `inv.rs` | `iotlb_sync`, `flush_iotlb_all` |
| `Attach<Dom, Q>`: `attach_device(hal, q, dev, &dom)`, `detach_device(hal, q, dev)` (to blocked); `Device` an associated type | `attach.rs` | `iommu_ops::attach_dev`, the blocking domain |
| `Fault` (device, IOVA, `Access`, `Reason`, PASID, driver code) as plain data; each driver's record converts with `From` | `fault.rs` | `report_iommu_fault()`, `IOMMU_FAULT_READ`/`WRITE` |

### How each driver implements it

| Contract | `pure-smmu-v3` | `pure-intel-iommu` |
|----------|----------------|--------------------|
| `Domain` | `Domain<D, N>` and `S1Context<D, N>`; `map` owes nothing (`None`), `unmap` owes a TLBI `Flush` whose unlinked table pages return on `flushed` | `Domain<D>`; `map` owes a flush under caching mode or `RWBF`, `unmap` an IOTLB flush; `flushed` releases nothing |
| `Invalidate<Flush>` | `CmdQueue` | `Controller` (registers), `Queued` (controller + queue: `GCMD.WBF` by register, the rest queued), `InvQueue` (refuses a write-buffer flush) |
| `InvalidationQueue<Flush>` | `CmdQueue`: the TLBI plan + `CMD_SYNC` in one submission (the whole ASID when the plan exceeds the queue) | `InvQueue`: descriptors + wait descriptor |
| `Attach` | `StreamTable` with `S1Context` + `CmdQueue`: one hitless STE write; detach writes an abort STE. `Device = u32` (StreamID) | `RootTable` with `Domain` + any `Invalidate<Flush>`: context entry, then its flush; detach clears it. `Device = SourceId` |
| `Fault` | `From<Event>` | `From<FaultRecord>` |

`pure-amd-iommu` (added in wave 8) implements the same contracts:
`Domain<D>` (`map` owes a `PDE` flush only when the IOMMU caches
not-present entries, `unmap` an `INVALIDATE_IOMMU_PAGES`; `flushed`
releases nothing), `CmdBuffer` as `Invalidate` and `InvalidationQueue`
(the flush's commands and a `COMPLETION_WAIT` store), `DeviceTable` as
`Attach` (`Device = u16`, the requester id; detach writes Linux's blocking
entry), and `Event::fault()` for `Fault`.

### What stays per driver, and why

* **Page-table page supply.** SMMUv3 domains take up to 64 separate
  caller pages (`give`) and recycle unlinked tables through a free/stale
  bitmap; a VT-d domain takes one contiguous pool at construction and
  addresses its pages by offset. A provider trait would force one into the
  other's cost model (a slot search per table step for VT-d, or one
  contiguous region for the SMMU); both are construction-time concerns of
  the driver's own type anyway.
* **Bring-up, enable, disable, interrupts.** Different register
  sequences and different interrupt models (SMMU global errors + an event
  queue in memory, VT-d fault recording registers); the shared part is the
  `Fault` they report, which is lifted. The drivers keep the shared
  `Controller` / `IrqHandle` / `on_irq` shapes of every driver.
* **Bypass and pass-through.** `Ste::bypass` and
  `ContextEntry::pass_through` differ in what they need (stream options;
  an address width), and an identity domain is a per-unit policy.
* **The flush's contents.** An associated type: a range TLBI with stale
  pages is not a context/IOTLB/write-buffer set, and a common enum would
  only be translated back.

## Layout and ownership

Nothing here owns state. A domain value owns its tables; the invalidation
channel owns its ring; the attach table owns the device→domain entries.
They meet only through values passed by the caller: a domain's flush goes
to whoever owns the channel, and goes back to the domain once completed.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `PageSizes` | T3 | Kani `page_size_choice_is_the_largest_fitting` (every set, address pair and length: the pick is a member, fits, is aligned and no larger member does), `granule_is_the_smallest`; proptests against a brute-force model; Linux's cases |
| `Prot` | T1 | Linux's bit values |
| The contracts | T2 | `tests/both.rs`: one generic DMA-layer routine written only against these traits (attach, map, device DMA, unmap + flush, the device faults exactly on the unmapped page with the right `Fault`, detach blocks it) runs over the SMMUv3 model and over the VT-d model with register invalidation, with `Queued` in caching mode, over the AMD IOMMU model through its command buffer (with and without `NpCache`), and the sync `submit`/`poll` path over all three queues; the VT-d queue alone refuses a write-buffer flush |
| `Send` | T1 | the trait futures are in each driver's `tests/send.rs` |

`scripts/kani.sh -p pure-iommu`: 2 harnesses. 12 tests (4 unit and
property, 8 cross-driver).

## Known gaps

* No IOVA allocator, no identity/default domain policy, no groups.
* No SVA/PASID contract (neither driver has one).
* `Attach` covers paging domains and blocking only; bypass and nesting
  are driver-specific.
