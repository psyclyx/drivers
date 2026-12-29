# halos-intel-iommu

A pure, verified, `no_std` driver for Intel VT-d DMA remapping hardware:
the hardware knowledge of Linux `drivers/iommu/intel/` as values a caller
owns. Root and context tables, second-level page tables in caller-provided
pages, register-based and queued invalidation under Linux's caching-mode
rules, fault recording, and the ACPI DMAR table as a pure codec. No
allocation, no locks, no atomics, no `unsafe`, no dependencies beyond
`halos-hw`.

The crate builds for `wasm32-unknown-unknown`, `x86_64-unknown-none` and
`aarch64-unknown-none`; the same code drives the VT-d model under
`wasmtime` (`model/examples/intel_iommu_wasm_demo.rs`, `wasm32-wasip1`) and
QEMU's `-device intel-iommu` on q35
(`harness/scenarios/src/intel_iommu.rs`).

## Scope

| Implemented | Where |
|-------------|-------|
| Register map (`hw::regs!` map `DMAR`, Linux's `DMAR_*_REG` names) and `bitfield!` types for `VER`, `CAP`, `ECAP`, `GCMD`, `GSTS`, `RTADDR`, `CCMD`, `FSTS`, `FECTL`, `PMEN`, `IQA`, `IQER`, `IOTLB`, `IVA`; the unit-placed rows (`ECAP.IRO`, `CAP.FRO`) as `regs::unit_rows(caps)` for an embedder's trace map | `regs.rs` |
| `CAP`/`ECAP` decoding: domains, MGAW, SAGAW and Linux's AGAW choice (`iommu_calculate_agaw()`, the 57-bit default walking down), caching mode, RWBF, PSI/MAMV, large pages, fault-record and IOTLB offsets; `SourceId` | `wire/caps.rs` |
| Legacy root and context entries: translated (`domain_context_mapping_one()`), pass-through (`context_setup_pass_through()`, AW = max SAGAW), present-bit handling | `wire/entry.rs` |
| Second-level PTEs (`DMA_PTE_*`), level index math, the large-page chooser (`hardware_largepage_caps()`), table keys | `wire/pte.rs` |
| Invalidations as values: context-cache and IOTLB at every granularity, encoded as QI descriptors (`qi_flush_context()`, `qi_desc_iotlb()`) and register values (`__iommu_flush_context()`, `__iommu_flush_iotlb()`), the wait descriptor, `calculate_psi_aligned_address()`; `Flush`: what each table change owes under Linux's rules (`context_present_cache_flush()`, `intel_context_flush_no_pasid()`, `cache_tag_flush_range{,_np}()`, `iommu_set_root_entry()`), mergeable | `wire/inv.rs` |
| Primary fault records (decode/encode) and Linux's three reason tables with `dmar_fault_do_one()`'s line as `Display` | `wire/fault.rs` |
| ACPI DMAR table: header, checksum, width, every remapping structure type (DRHD, RMRR, ATSR, RHSA, ANDD, SATC, unknown), device scopes and path resolution through bridges; never panics, every walk ends (`parse_dmar_table()`, `dmar_walk_remapping_entries()`) | `wire/dmar.rs` |
| `Controller<M>`: attach, `handoff` (stale faults, QI off, TE off), `set_root_table` (WBF + SRTP), `enable_queue`/`disable_queue` (QIE, drain), `enable_translation` (+ PMR release), `disable_translation` (+ the gfx skip quirk), `flush_write_buffer`, register-based `invalidate`, `invalidate_queued`, the fault MSI; `IrqHandle::take_irq` (`dmar_fault()`) | `ctrl.rs` |
| `RootTable<D>`: root page plus on-demand context pages in one buffer; `attach`/`detach` returning the `Flush` | `table.rs` |
| `Domain<D>`: one second-level table in a page pool; all-or-nothing `map` (largest pages `CAP.SLLPS` allows), `unmap` (never splits a large page), `translate` | `domain.rs` |
| `InvQueue<M, D>`: queued invalidation as a `DescRing`, sync `submit`/`poll` with one status dword and sequence numbers, IQE drain and ITE/ICE handling (`qi_check_fault()`, `qi_drain_remaining_descs()`), `async invalidate`, `state`/`from_parts` | `qi.rs` |
| Platform quirks keyed on other functions' `PciKey`: `rwbf_quirk`, `disable_igfx_iommu`, `iommu_skip_te_disable` | `quirks.rs` |
| The shared IOMMU contracts (`halos-iommu`): `Domain` for `Domain`, `Invalidate` for `Controller` (registers), `Queued` (controller + queue) and `InvQueue`, `InvalidationQueue` for `InvQueue`, `Attach` for `RootTable`, `From<FaultRecord> for iommu::Fault`; `perms_for(Prot)` (`vtdss_pt_iommu_set_prot()`) | `subsys.rs` |

### Linux files covered

* `drivers/iommu/intel/iommu.h`: every register, bit and descriptor
  macro used; `struct root_entry`, `struct context_entry`, `struct
  dma_pte` and their helpers.
* `drivers/iommu/intel/iommu.c`: `iommu_calculate_agaw()`,
  `iommu_context_addr()`, `iommu_set_root_entry()`,
  `iommu_flush_write_buffer()`, `__iommu_flush_context()`,
  `__iommu_flush_iotlb()`, `iommu_disable_protect_mem_regions()`,
  `iommu_{enable,disable}_translation()`, `context_present_cache_flush()`,
  `domain_context_mapping_one()`, `domain_context_clear_one()`,
  `context_setup_pass_through()`, `intel_iommu_init_qi()`, `init_dmars()`
  and `intel_iommu_init()`'s ordering, `intel_iommu_shutdown()`, the
  `DECLARE_PCI_FIXUP_HEADER` quirks.
* `drivers/iommu/intel/dmar.c`: `qi_submit_sync()`, `qi_check_fault()`,
  `qi_drain_remaining_descs()`, `qi_flush_{context,iotlb}()`,
  `{__,}dmar_enable_qi()`, `dmar_disable_qi()`, `dmar_fault()`,
  `dmar_fault_do_one()`, `dmar_get_fault_reason()` and its tables,
  `dmar_msi_{write,mask,unmask}()`, `parse_dmar_table()`,
  `dmar_walk_remapping_entries()`, `dmar_parse_one_drhd()`.
* `drivers/iommu/intel/cache.c`: `calculate_psi_aligned_address()`,
  `cache_tag_flush_iotlb()`, `cache_tag_flush_range{,_np}()`.
* `drivers/iommu/intel/pasid.c`: `intel_context_flush_no_pasid()` (legacy half).
* `include/acpi/actbl1.h`: `struct acpi_table_dmar` and its subtables.

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, concurrency, waiting, interrupts, Lifecycle table, wiring
src/regs.rs       hw::regs! map DMAR, bitfield! types, iva_reg/iotlb_reg/frcd_reg, unit_rows
src/wire/         caps.rs entry.rs pte.rs inv.rs fault.rs dmar.rs: pure codecs and policy
src/ctrl.rs       Controller<M>, Config, Timeouts::LINUX, State, Unit, IrqHandle/Irq
src/table.rs      RootTable<D>
src/domain.rs     Domain<D>
src/qi.rs         InvQueue<M, D>
src/quirks.rs     Quirks (flags!), quirks_for, platform_quirks
src/subsys.rs     the halos-iommu impls, Queued
src/error.rs      hw::errors! vocabulary
src/proofs.rs     Kani harnesses
tests/            bringup.rs prop.rs audit.rs send.rs against halos-intel-iommu-model via halos-sim
benches/map.rs    map/unmap/translate and a queued submit against NopHal + HostDma + ArrayMmio
model/            halos-intel-iommu-model
```

| Value | Owns | Context |
|-------|------|---------|
| `Controller<M>` | register handle, decoded caps, persistent `GCMD` bits (Linux `iommu->gcmd`), `State` | control (one task; `register_lock` is the borrow) |
| `RootTable<D>` | root page + context pages | whoever attaches devices (Linux `iommu->lock`) |
| `Domain<D>` | a page pool, a domain id, the unit's `Unit` copy | the DMA API layer of that domain; sync, never waits, never touches a register |
| `InvQueue<M, D>` | the ring, the status dword, a register handle for `IQT`/`IQH`/`FSTS`/`IQER` | one owner; sync `submit`/`poll` for IPC-style embedders |
| `IrqHandle<M>` | a register handle + where the fault records are | irq (no `hal`) |

Nothing flushes behind the caller's back: every table change returns a
`Flush` (write buffer, context cache, IOTLB), chosen by Linux's rules for
`CAP.CM`, `CAP.RWBF`/`rwbf_quirk`, `CAP.PSI` and `CAP.MAMV`. The owner
applies it through `Controller::invalidate` (registers),
`Controller::invalidate_queued` / `InvQueue::invalidate`, or the sync
`InvQueue::submit` + `poll` pair, and may `merge` several first.

Decisions recorded here (not Linux's structure):

* **One status dword.** Linux keeps a status word per queue slot because
  any CPU may submit; here the queue is one value, so each wait descriptor
  writes an increasing sequence number to one dword and a ticket is done
  when the dword reaches it (wait descriptors complete in order).
* **Map is all or nothing.** A dry walk counts the tables a map needs and
  finds any existing mapping before anything is written; a pool too small
  or an overlap fails touching nothing. Linux's `iommu_map()` unwinds
  partial maps instead.
* **Tables are not freed on unmap.** Cleared leaves only; intermediate
  tables stay for later maps (freeing them safely needs the IOTLB flush to
  complete first, which is the caller's step). The pool comes back whole
  with `into_buffer`.
* **No partial large-page unmap.** Linux unmaps the whole large page and
  reports the larger size; here it is `Invalid::SplitLargePage`.
* **Attach refuses a present entry** (`Invalid::Attached`); Linux returns
  silently. Detach first.
* **Register invalidation is refused while QI is on** (the spec forbids
  mixing); the write-buffer flush, which has no descriptor, always goes by
  register.
* **Leaves never sit in the top-level table** (a 3-level domain maps at
  most 2 MiB pages).

## The shared IOMMU contracts

`subsys/iommu` (`halos-iommu`) states what this driver and `smmu-v3`
share; this crate implements it in `subsys.rs`:

| Contract | Here |
|----------|------|
| `iommu::Domain` (`Flush = wire::Flush`) | `Domain<D>`: `map` owes `Flush::mapped` (`Some` only under caching mode or `RWBF`), `unmap` owes `Flush::unmapped`; `flushed` releases nothing (tables stay until `into_buffer`); page sizes 4 KiB plus the `CAP.SLLPS` large pages below the top level; `Prot` → `Perms` by `perms_for` (read and write only, as `vtdss_pt_iommu_set_prot()`) |
| `iommu::Invalidate<Flush>` | `Controller` (register-based, `invalidate`), `Queued` (`ctrl.queued(&mut q)`: `invalidate_queued`, the write-buffer flush by `GCMD` and the rest through the queue), `InvQueue` (refuses a flush owing a write-buffer flush: `Invalid::WriteBufferFlush`) |
| `iommu::InvalidationQueue<Flush>` | `InvQueue`: `submit` → `Ticket`, `poll` → `Poll` (same refusal) |
| `iommu::Attach<Domain, Q>` (`Device = SourceId`), any `Q: Invalidate<Flush>` | `RootTable`: `attach(dom.unit(), sid, dom.context_entry())` then the flush; detach clears the entry (the unit blocks the device) then the flush |
| `iommu::Fault` | `From<FaultRecord>` (VT-d has no present bit: an unmapped page reports `Reason::Permission`) |

The write-buffer flush is why `InvQueue` alone is not a complete
invalidator: `GCMD.WBF` has no descriptor, and `GCMD` belongs to the
`Controller` (its persistent bits), so the pairing `Queued` borrows both
rather than giving the queue a second `GCMD` writer. Pass-through entries,
the page pool and the DMAR table stay this driver's.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::caps` | T3 | Kani: the AGAW Linux picks is supported, no deeper than asked and the deepest such, for every SAGAW and width (`agaw_is_the_deepest_supported`); `width_to_agaw` rounds up (`width_to_agaw_rounds_up`); every decoded number in range for every `CAP`/`ECAP`, `SourceId` round-trips (`caps_decode_in_range`); unit tests against QEMU's values |
| `wire::entry` | T3 | Kani: root and context entries decode to what built them (`entries_roundtrip`); unit test against Linux's `context_set_*` results |
| `wire::pte` | T3 | Kani: PTEs round-trip (`ptes_roundtrip`); per-level indices rebuild any 57-bit IOVA and table keys agree exactly on shared tables (`level_indices_rebuild_the_address`); the chunk level is allowed, fits and aligns (`chunk_level_is_valid`); proptest against brute force |
| `wire::inv` | T3 | Kani: `psi_aligned` is the minimal aligned cover for every `u64` range (`psi_range_is_minimal_cover`); every descriptor and register form carries its fields where the spec puts them, wait descriptors round-trip (`invalidations_encode_their_fields`); proptests: PSI vs brute force, merged flushes cover both; unit tests of the policy (CM, RWBF, PSI fallbacks) |
| `wire::fault` | T3 | Kani: decode reads each field from its bits and encode/decode round-trips for every record (`fault_records_roundtrip`); proptest; unit test of Linux's printed line |
| `wire::dmar` | T3 | Kani: the header check is total and accepts only tables that fit and sum to zero, for any 52 bytes (`dmar_header_is_total`); the structure walk (20 bytes) and the device-scope walk with path resolution (14 bytes) never panic and end within their bounds (`dmar_structure_walk_is_total`, `dmar_scope_walk_is_total`); proptest over arbitrary bodies behind a valid header; unit tests (QEMU's table, checksum, signature, truncation, bridge paths); doctest |
| `qi` arithmetic | T3 | Kani: queue size for any buffer length, sequence comparison under wrap (`queue_arithmetic`) |
| `Domain` | T2 | Proptest against a page map (all-or-nothing map/unmap, overlap and hole refusal, every translation, every unmap's flush covering its range, with and without caching mode); proptest of large-page maps; scenario tests: large pages, split refusal, pool exhaustion touching nothing, permissions, errors |
| `Controller`, `RootTable`, `InvQueue` | T2 | Scenario tests against the model with both invalidation interfaces: a translated device, a pass-through bystander, a blocked device, faults decoded and cleared, translation off; caching mode (the context and IOTLB flushes Linux issues are exactly what makes a device work), a stale IOTLB until the unmap flush, detach, several records and overflow, queue latency, a rejected descriptor (IQE drain and recovery), a full queue, a hung unit (`Timeout` naming the wait, `Failed`), a vanished unit, RWBF and PMR units, missing PT/QI |
| `probe` audits | T2 | `tests/audit.rs`: `audit::fences` and `audit::sync` clean over handoff → root → QI → map → attach → TE → device DMA → unmap → detach → TE off → QI off, with and without caching mode; surprise removal at every register access of bring-up (queued and register paths): `Gone` or `Ok` with no read lost, never a hang |
| `Send` | T1 | `tests/send.rs` over `NopHal` + `PresetMmio` + `HostDma` |
| Whole stack | T2+ | `intel_iommu_wasm_demo` under `wasmtime`; QEMU q35 `intel_iommu_translate_nvme` |

Counts: 13 unit tests, 19 scenario, 7 property, 5 audit and 1 `Send`
test, 1 doctest (the `halos-iommu` cross-driver tests also run this driver
through the shared traits, with register, `Queued` and sync queued
invalidation); 14 Kani harnesses (`scripts/kani.sh -p intel-iommu`, all successful, the slowest 16 s).

### The model

`halos-intel-iommu-model` is a VT-d unit with QEMU's register offsets and
capability defaults (`aw-bits=48`, `FRO` 0x22, `IRO` 0xf, one fault
record; `ModelConfig::caching_mode()` for `caching-mode=on`). Tests make
DMA on a device's behalf through it (`dma_read`, `dma_write`,
`translate`). It walks legacy tables independently of the driver, caches
context entries and translations until invalidated (and, under caching
mode, not-present results), so a missing flush shows up as a wrong
translation; it processes register and queued invalidations, records
faults with `PPF`/`FRI`/`PFO`/`FPD`, and can hang, reject a descriptor
type with `IQE`, delay the queue, or vanish.

## Control-future sizes

`size_of_val` in a debug build over `NopHal`/`PresetMmio`/`HostDma`
(`tests/send.rs`): `handoff` 736 B, `set_root_table` 512 B, `enable_queue`
528 B, `enable_translation` 472 B, `invalidate` 576 B, `invalidate_queued`
552 B, `InvQueue::invalidate` 384 B, `disable_queue` 472 B; through `halos-iommu`:
`Attach::attach_device` 480 B, `Queued`'s `invalidate` 584 B.

## Performance

Not measured (benchmarks compile with the gate; nobody runs them per
change). By construction: `map`/`unmap` of a page whose tables exist are
two walks (a dry one and the writing one) of at most five 8-byte reads
each and one 8-byte write plus its `sync_for_device`; no register access,
no allocation, no wait. A queued invalidation is two or three 16-byte
descriptor writes, one fence and one `IQT` store; completion is one 4-byte
read. `benches/map.rs::probe_map_unmap` is the `#[inline(never)]` entry
for `cargo asm`.

## Integrating

```text
dmar = wire::dmar::Dmar::parse(acpi_dmar_bytes)?            // RSDT/XSDT → "DMAR"
for unit in dmar.units():
  ctrl = Controller::new(map(unit.address, unit.register_bytes()), Config::for_platform(keys))?
  ctrl.handoff(hal).await?
  root = RootTable::new(pages(1 + buses))?
  q    = InvQueue::new(regs, ring_page, status, &ctrl.unit(), cfg.timeouts)?   // if caps().queued_invalidation()
  ctrl.enable_queue(hal, &mut q).await?
  f = ctrl.set_root_table(hal, &root).await?;  ctrl.invalidate_queued(hal, &mut q, f).await?
  per device: translated  dom = Domain::new(pool, did >= 2, &ctrl.unit())?
                          f = root.attach(hal, &unit, sid, dom.context_entry())?
              identity    f = root.attach(hal, &unit, sid, ContextEntry::pass_through(1, caps.max_agaw()?))?
              apply f;  RMRRs: dom.map(base, base, len, Perms::RW) for their devices
  ctrl.enable_translation(hal).await?
DMA API:   f = dom.map(hal, iova, pa, len, perms)?; apply f (nothing unless CM or RWBF); give the device iova
           f = dom.unmap(iova, len)?; apply f before reusing the pages
fault IRQ: for f in handle.take_irq().faults() { log f }        // Linux's line
shutdown:  ctrl.disable_translation(hal).await?; ctrl.disable_queue(hal).await?
```

The QEMU scenario does exactly this on q35 (`-device
intel-iommu,intremap=off,caching-mode=on`): it finds the DMAR table
through the RSDP, identity-maps the harness's DMA region for the NVMe
controller and puts two data buffers at IOVAs above RAM, gives the other
twelve functions pass-through entries, writes and reads a pattern through
the IOVAs, provokes a fault with a read into an unmapped IOVA and decodes
it (`[DMA Write NO_PASID] Request device [00:01.0] fault addr
0x2000000000 [fault reason 0x05] PTE Write access is not set`), then
unmaps, detaches and turns translation and the queue off, so every later
scenario runs untranslated on the same machine.

## Known gaps

* Scalable mode (PASID directories and tables, first-level tables,
  256-bit descriptors, `RTADDR.TTM = 01`), nested translation, dirty
  tracking, SVA and page requests: not implemented. The unit is programmed
  in legacy mode even when `ECAP.SMTS` is set (Linux's default with
  `CONFIG_INTEL_IOMMU_SCALABLE_MODE_DEFAULT_ON=n`).
* Interrupt remapping (IRTE tables, `SIRTP`, `IRE`, IEC invalidation):
  not implemented; the QEMU unit runs with `intremap=off`.
* Device-TLBs/ATS (`CONTEXT_TT_DEV_IOTLB`, device-TLB invalidation,
  `ITE` retry): not issued; `ITE` is reported as `Fault::InvalidationTimeout`.
* Copying a previous kernel's tables (kdump, `copy_translation_tables()`):
  `handoff` always turns translation off instead.
* Advanced fault logging, the perfmon unit, enhanced commands: not covered.
* `quirk_calpella_no_shadow_gtt` (reads the graphics function's `GGC`
  config register) and `check_tylersburg_isoch` (reads a chipset register)
  are not in the table; both are caller-side probes of other functions.
* DMAR device-scope resolution needs the caller's bridge lookups
  (`DeviceScope::resolve`); RMRR identity maps are the caller's `map` calls.
* Page-table pages are never returned to the pool before `into_buffer`.
