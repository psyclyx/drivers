# halos-iommu

The IOMMU core every IOMMU driver in this workspace implements: the
contracts an embedder's DMA layer programs against, lifted from what
`halos-smmu-v3` (Arm SMMUv3) and `halos-intel-iommu` (Intel VT-d) share.
`#![no_std]`, no allocation, no `unsafe`, no `dyn`, depends only on
`halos-hw`. Every trait is generic over the caller's `Hal`/`Barrier` and
resolved at compile time; the drivers' impls are one-line forwards to
their inherent methods.

The IOMMU core of Linux (groups, default domains, the DMA API, IOVA
allocation, `iommu_ops` dispatch) is not here: it is the embedder's.

## Scope

| Implemented | Where | Linux |
|-------------|-------|-------|
| Arm stage-1 translations shared by SMMUv2 and SMMUv3, 4 KiB granule, mapping transactions, walk-cache retirement, TCR and MAIR | `arm/` | `drivers/iommu/io-pgtable-arm.c` |
| `arm::tree`: the same format for GPU-sized spaces. Table pages from donated chunks, extents checked whole, opaque leaf attributes, holes allowed on unmap | `arm/tree.rs` | `io-pgtable-arm.c` under `msm_iommu.c`, `panthor_mmu.c` |
| `Prot`: `IOMMU_READ`, `WRITE`, `CACHE`, `NOEXEC`, `MMIO`, `PRIV` with Linux's bits | `prot.rs` | `include/linux/iommu.h` |
| `Domain`: `map(b, iova, pa, len, prot) -> Option<Flush>`, `unmap(iova, len) -> Flush`, `flushed(Flush)`, `iova_to_phys`, `page_sizes`, `iova_bits`; `Flush` an associated type | `domain.rs` | `iommu_domain_ops::map_pages`/`unmap_pages`/`iotlb_sync_map`/`iotlb_sync`/`iova_to_phys`, `pgsize_bitmap`, `geometry` |
| `PageSizes` (`pgsize_bitmap`) with `pick` (`iommu_pgsize()`: the largest page no longer than the length and aligned to both addresses) and `granule` | `domain.rs` | `drivers/iommu/iommu.c` |
| `Invalidate<F>` (`async` apply a flush) and `InvalidationQueue<F>` (sync `submit` → `Ticket`, `poll` → `Poll<Result>`) | `inv.rs` | `iotlb_sync`, `flush_iotlb_all` |
| `Attach<Dom, Q>`: `attach_device(hal, q, dev, &dom)`, `detach_device(hal, q, dev)` (to blocked); `Device` an associated type | `attach.rs` | `iommu_ops::attach_dev`, the blocking domain |
| `Fault` (device, IOVA, `Access`, `Reason`, PASID, driver code) as plain data; each driver's record converts with `From` | `fault.rs` | `report_iommu_fault()`, `IOMMU_FAULT_READ`/`WRITE` |

### How each driver implements it

| Contract | `halos-smmu-v3` | `halos-intel-iommu` |
|----------|----------------|--------------------|
| `Domain` | `Domain<D, N>` and `S1Context<D, N>`; `map` owes nothing (`None`), `unmap` owes a TLBI `Flush` whose unlinked table pages return on `flushed` | `Domain<D>`; `map` owes a flush under caching mode or `RWBF`, `unmap` an IOTLB flush; `flushed` releases nothing |
| `Invalidate<Flush>` | `CmdQueue` | `Controller` (registers), `Queued` (controller + queue: `GCMD.WBF` by register, the rest queued), `InvQueue` (refuses a write-buffer flush) |
| `InvalidationQueue<Flush>` | `CmdQueue`: the TLBI plan + `CMD_SYNC` in one submission (the whole ASID when the plan exceeds the queue) | `InvQueue`: descriptors + wait descriptor |
| `Attach` | `StreamTable` with `S1Context` + `CmdQueue`: one hitless STE write; detach writes an abort STE. `Device = u32` (StreamID) | `RootTable` with `Domain` + any `Invalidate<Flush>`: context entry, then its flush; detach clears it. `Device = SourceId` |
| `Fault` | `From<Event>` | `From<FaultRecord>` |

`halos-amd-iommu` (added in wave 8) implements the same contracts:
`Domain<D>` (`map` owes a `PDE` flush only when the IOMMU caches
not-present entries, `unmap` an `INVALIDATE_IOMMU_PAGES`; `flushed`
releases nothing), `CmdBuffer` as `Invalidate` and `InvalidationQueue`
(the flush's commands and a `COMPLETION_WAIT` store), `DeviceTable` as
`Attach` (`Device = u16`, the requester id; detach writes Linux's blocking
entry), and `Event::fault()` for `Fault`.

### What stays per driver, and why

* **Page-table page supply.** Arm stage-1 domains take up to 64 separate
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

A domain value owns its tables, including the shared `arm::Domain` implementation. The invalidation
channel owns its ring; the attach table owns the device→domain entries.
They meet only through values passed by the caller: a domain's flush goes
to whoever owns the channel, and goes back to the domain once completed.

For clients that can be cancelled, keep each returned flush in an
`Option` beside the edited range and call `inv::complete`. It returns a
record to the domain exactly once on success. On error or cancellation,
retain the pending record and pin its pages until the same channel can
safely finish or repeat the invalidation. The Arm domain's `Invalid`
implements `hw::error::BusError` so clients can separate rejected edits
from transport faults.

If several IOMMUs observe the same root, pass an `inv::Group` of those
channels to `complete` or to the lease. Group construction rejects an
empty slice. The group visits every member in order and reports the
index of an interrupted channel. Keep the token, domain, membership and
backing intact on error or cancellation. Reconcile the member through
`interrupted_mut` before retrying. Each attempt starts at the first unit,
so completed invalidations must be repeatable. This adapter handles
synchronization only. Attach every unit before enabling the masters.

For a fixed list of extents use `lease::Lease::new(&domain, &plan)`.
`Lease::from_entries` also accepts a borrowed slice of caller records
with a stable conversion into `Mapping`. While retiring a range, `mapped`
tracks installed software entries. `owned` retains the range until the
hardware flush completes.
Each `Mapping` specifies the IOVA, contiguous physical base, length
and permissions. `Mapping::cover` rounds a byte interval outward when
the offsets match. Only request pages the host has reserved in full.
Keep backing storage, IOVAs, domain and channel stable until `is_clear`.
Other clients may use disjoint mappings between completed invalidations.

`activate` installs in slice order. Publish the addresses only on success.
A refused map leaves preceding entries owned. An interrupted invalidation
pins the associated range. After channel recovery, retry activation or
withdraw the successful prefix with `release`. Quiesce or isolate all DMA
masters before withdrawal. Release walks the prefix in reverse, checks
each physical translation, then unmaps and completes its flush. It never
withdraws a refused mapping. An interrupted release must finish before
reactivation. The lease tracks progress without editing tables on drop.

After activation, use `lease.remap(&domain, index, buffer)` for RAM
already backed by a contiguous physical allocation. Pass a `DmaBuffer`
whose bus address is the physical base. The adapter checks the entire
buffer lies within that entry and walks each intersected page in the
software domain. It returns the original buffer unchanged on failure.
An active `hw::dma::Remap` exposes the translated IOVA while preserving
the original cache maintenance. Keep the lease active through every
use. The caller still owns device attachment, granted directions and
isolation. The domain API cannot distinguish different domains with
identical geometry and translations or check hardware permissions.

`halos-iommu-model` supplies a software domain and delayed channel for
client tests. It checks overlapping translations and permissions, models
optional caching of invalid entries and retains stale device translations
until flush completion. It supports single outstanding invalidations and
requires unmap of a whole extent previously installed with one map call.

For device models on a separate bus, `iommu_model::dma_pages` captures
unprivileged RAM from the active lease into `sim::DmaPages`. The caller
maps each lease entry to the device's starting address and supplies a
walk from device addresses to physical targets. The walk receives the
expected IOVA at the IOMMU input so it can check intermediate aperture
translations. Both endpoints of each 4 KiB page must resolve to the
authorized physical page for every granted direction. A failed walk or
endpoint mismatch discards the complete snapshot. Quiesce device DMA
and recapture after every mapping or permission change.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `arm::pte` | T3 | Kani `page_table_indices`, `page_table_entries`, `page_sizes_fit` and proptests cover Arm stage-1 geometry, access bits and page size choices |
| `arm::tree` | T3 | Property test against a flat map read back by an independent walker: contents, exact page counts, refusal changes nothing, no page reused before its flush. Kani: chained pages never translate, spans tile a range |
| `PageSizes` | T3 | Kani `page_size_choice_is_the_largest_fitting` (every set, address pair and length: the pick is a member, fits, is aligned and no larger member does), `granule_is_the_smallest`; proptests against a brute-force model; Linux's cases |
| `Prot` | T1 | Linux's bit values |
| The contracts | T2 | `tests/both.rs`: one generic DMA-layer routine written only against these traits (attach, map, device DMA, unmap + flush, the device faults exactly on the unmapped page with the right `Fault`, detach blocks it) runs over the SMMUv3 model and over the VT-d model with register invalidation, with `Queued` in caching mode, over the AMD IOMMU model through its command buffer (with and without `NpCache`), and the sync `submit`/`poll` path over all three queues; the VT-d queue alone refuses a write-buffer flush |
| `lease` | T3 / T2 | Page rounding and overlap and DMA subrange properties and proofs, directional permissions, stale translation checks, rollback at pre-existing pages, failed edits, Send and cancellation at every map and unmap flush |
| `Send` | T1 | the trait futures are in each driver's `tests/send.rs` |

`scripts/kani.sh -p halos-iommu`: 10 harnesses. 43 tests (9 unit and
property, 2 table-pool checks, 5 table-tree checks, 8 cross-driver, 13 lease and 6 flush and error tests).

## Known gaps

* No IOVA allocator, no identity/default domain policy, no device-group discovery.
* No SVA/PASID contract (neither driver has one).
* `Attach` covers paging domains and blocking only; bypass and nesting
  are driver-specific.
* No Qualcomm system-cache mappings: `Prot` cannot ask for the outer-cacheable
  attribute of `IOMMU_SYS_CACHE` (index 3, in `arm::attrs`), the no-write-allocate
  ones (indices 4 and 5) are not in `MAIR`, and the table walker does not use
  the LLC (`IO_PGTABLE_QUIRK_QCOM_USE_LLC_NWA`). No contiguous-hint entries
  either. The SM8850 GPU and SMMU drivers use them for speed; mappings made
  without them are valid.
