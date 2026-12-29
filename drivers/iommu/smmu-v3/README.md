# halos-smmu-v3

A pure, verified, `no_std` driver for the Arm System MMU version 3: the
hardware knowledge of Linux's `arm-smmu-v3` driver and the stage-1 half of
`io-pgtable-arm`, without the kernel. It brings the SMMU up, runs its
command and event queues, builds stream tables, context descriptors and
stage-1 page tables in memory the caller provides, invalidates what it
changes, and decodes the faults the SMMU reports. It has no `iommu_ops`,
no IOMMU groups, no domain allocator, no MSI or IRQ plumbing, no lock-free
multi-CPU command queue and no SVA.

Nothing else in the workspace depends on it, and it does not change
`hw::DmaBuffer`. The embedder composes it: it maps a buffer into a
`Domain` and gives the device the IOVA.

## Scope

* **Attach** (`arm_smmu_device_hw_probe()`): `IDR0/1/3/5` and `IIDR`
  decoded into `Caps`. Linux's refusals are kept (no translation stage,
  no AArch64 table format, wrong endianness, embedded implementations,
  `arm,instdata-override` without `ATTR_PERMS_OVR`). The `IIDR` errata
  (MMU-600/700/L1/S3) and the firmware options (DT properties, IORT model,
  Tegra264) are tables.
* **Bring-up and disable** (`arm_smmu_device_reset()`,
  `arm_smmu_device_disable()`, `arm_smmu_update_gbpa()`): GBPA abort when
  firmware left translation on, `CR0` cleared, `CR1`/`CR2`, the stream table
  base, the command queue, `CFGI_ALL`, `TLBI_EL2_ALL` (HYP), `TLBI_NSNH_ALL`,
  the event queue, `ATSCHK` (ATS), `IRQ_CTRL` (GERROR + EVTQ), then
  `SMMUEN`. Every `CR0` and `IRQ_CTRL` change waits for its ACK.
* **Command queue**: sync `submit`/`poll`, `CMD_SYNC` completion by polling
  `CMDQ_CONS`, command-error recovery (`__arm_smmu_cmdq_skip_err()`: an
  illegal command is rewritten as a `CMD_SYNC` and reported; a fetch abort
  is retried), waiting for space, the Tegra264 repeat erratum. `issue` and
  `invalidate` are the `async` wrappers.
* **Event queue**: records popped and decoded (`arm_smmu_decode_event()`,
  with Linux's `arm_smmu_dump_event()` text as `Display`), overflow
  detected and acknowledged.
* **Stream tables**: linear or two-level, with caller level-2 tables
  (`arm_smmu_init_l2_strtab()`). STEs are abort, bypass, stage-1 through
  a CD table, or stage-2 (encoded only; there is no stage-2 page table).
  An STE or CD is updated with Linux's hitless/disruptive planner
  (`arm_smmu_write_entry()`), with `CFGI_STE`/`CFGI_CD` + `CMD_SYNC`
  after each step and `PREFETCH_CFG` after an STE (unless the SMMU is a
  Hi161x).
* **Context descriptors**: a linear CD table, `arm_smmu_make_s1_cd()`.
* **Stage-1 page tables** (`io-pgtable-arm.c`, 4 KiB granule, up to 48-bit
  IOVA and PA): `map` in 4 KiB/2 MiB/1 GiB pages, `unmap` (also unlinking
  whole tables), `iova_to_phys`, `prot_to_pte` for read, write, cache,
  noexec, MMIO and priv. Table pages come from a fixed pool the caller
  fills.
* **TLB invalidation**: Linux's range invalidation (`IDR3.RIL`, at most two
  commands with `TTL` hints) or per-leaf commands, falling back to the
  whole ASID past 512 commands.
* **Global errors**: `take_irq` reads `GERROR`/`GERRORN` and writes
  nothing; `CmdQueue::acknowledge` skips a failed command and writes
  `GERRORN` once (the tail of `arm_smmu_gerror_handler()`), so `GERRORN`
  has a single writer. Service Failure Mode escalates to a disable.
* **The shared IOMMU contracts** (`halos-iommu`): `Domain` for `Domain`
  and `S1Context` (a stage-1 domain with its own one-descriptor CD
  table), `Invalidate`/`InvalidationQueue` for `CmdQueue`, `Attach` for
  `StreamTable`, `From<Event> for iommu::Fault`. Mapping permissions are
  `iommu::Prot`.

### Linux files covered

| File | What was taken |
|------|----------------|
| `drivers/iommu/arm/arm-smmu-v3/arm-smmu-v3.h` | every register, queue, STE, CD, command and event field; `arm_smmu_make_cmd_*()` |
| `drivers/iommu/arm/arm-smmu-v3/arm-smmu-v3.c` | `arm_smmu_device_hw_probe()`, `arm_smmu_device_iidr_probe()`, `parse_driver_options()`, `acpi_smmu_iort_probe_model()`, `arm_smmu_device_reset()`, `arm_smmu_write_reg_sync()`, `arm_smmu_update_gbpa()`, `arm_smmu_device_disable()`, `arm_smmu_setup_irqs()`, the `queue_*()` helpers, `__arm_smmu_cmdq_poll_until_consumed()`, `__arm_smmu_cmdq_skip_err()`, `arm_smmu_cmdq_issue_cmdlist()` (minus the lock-free protocol), `arm_smmu_init_one_queue()`, `arm_smmu_init_strtab_*()`, `arm_smmu_init_l2_strtab()`, `arm_smmu_make_{abort,bypass,cdtable,s2_domain}_ste()`, `arm_smmu_make_s1_cd()`, `arm_smmu_get_{ste,cd}_used()`, `arm_smmu_get_ste_update_safe()`, `arm_smmu_write_entry()`, `arm_smmu_write_ste()`, `arm_smmu_write_cd_entry()`, `arm_smmu_tlbi_calc_range()`, `arm_smmu_range_inv_*()`, `arm_smmu_tlbi_add_range_cmd()`, `arm_smmu_tlbi_calc_single()`, `arm_smmu_decode_event()`, `arm_smmu_dump_event()`, `arm_smmu_evtq_thread()`, `arm_smmu_gerror_handler()` |
| `drivers/iommu/io-pgtable-arm.c` | the stage-1 PTE format, `ARM_LPAE_LVL_*`, `arm_lpae_alloc_pgtable()` geometry, `arm_64_lpae_alloc_pgtable_s1()` TCR/MAIR, `arm_lpae_prot_to_pte()`, `__arm_lpae_map()`, `arm_lpae_install_table()`, `__arm_lpae_unmap()`, `__arm_lpae_free_pgtable()`, `arm_lpae_iova_to_phys()` |
| `drivers/iommu/iommu.c` | the page-size split of `iommu_map()`/`iommu_unmap()` (`iommu_pgsize()`) |

## Layout and ownership

| Value | Owns | Context | Methods |
|-------|------|---------|---------|
| `Controller<M>` | registers, `Caps`, `State` | control | `new`, `attach_with`, `enable`, `disable`, `set_gbpa`, `on_irq` |
| `CmdQueue<M, D>` | command ring memory, indices, the only `GERRORN` writes | whoever invalidates | `submit`, `poll`, `acknowledge` (sync); `issue`, `invalidate` (async) |
| `EventQueue<M, D>` | event ring memory, indices | the event interrupt | `pop`, `pop_raw`, `take_overflow` (sync) |
| `StreamTable<D, L2>` | linear/L1 table, up to `L2` level-2 tables | control | `add_l2`, `preset`, `plan_ste`/`store_step` (sync); `write_ste` (async) |
| `CdTable<D>` | one master's CDs | control | `plan_cd`/`store_step`; `write_cd`, `clear_cd` (async) |
| `Domain<D, N>` | root + up to `N - 1` table pages | the domain's owner | `map`, `unmap` → `Flush`, `flushed`, `iova_to_phys`, `cd` (all sync) |
| `S1Context<D, N>` | a `Domain` + its one-descriptor CD table | the domain's owner | `domain_mut`, `ste`; `iommu::Domain`, attached through `iommu::Attach` |
| `IrqHandle<M>` | a register handle | irq | `take_irq` (no `hal`, reads only) |

Modules: `regs` (the `SMMU` map), `wire/` (`queue`, `cmd`, `event`, `ste`,
`cd`, `pte`, `entry`, `tlbi`: pure codecs), `caps`, `quirks`, `queue`,
`strtab`, `cdtab`, `context`, `domain`, `ctrl`, `error`, `proofs`.

Every buffer comes back with `into_buffer(s)`/`into_parts`; the command
queue's indices are `state()`/`restore()`.

### The shared IOMMU contracts

`subsys/iommu` (`halos-iommu`) states what this driver and `intel-iommu`
share; this crate implements it:

| Contract | Here |
|----------|------|
| `iommu::Domain` (`Flush = domain::Flush`) | `Domain<D, N>`, `S1Context<D, N>`: `map` owes nothing (`None`: the SMMU never caches an invalid entry), `unmap` owes its TLBI request, `flushed` returns the unlinked table pages; page sizes 4 KiB, 2 MiB and (with a level-1 table) 1 GiB |
| `iommu::Invalidate<Flush>` | `CmdQueue`: `invalidate(&flush.request)` |
| `iommu::InvalidationQueue<Flush>` | `CmdQueue`: the TLBI plan and a `CMD_SYNC` in one submission, or `TLBI_NH_ASID` when the plan exceeds the queue; `poll` as above |
| `iommu::Attach<S1Context, CmdQueue>` (`Device = u32`, the StreamID) | `StreamTable`: `write_ste(sid, ctx.ste())`; detach writes an abort STE |
| `iommu::Fault` | `From<Event>` |

`S1Context` is the one structural addition: Linux writes a domain's CD into
every attached master's own CD table; without SubstreamIDs that table has
one descriptor, so here the domain carries it and every attached STE points
at it (`S1ContextPtr` may be shared). The CD never changes after
construction, so attaching is one STE write and no `CFGI_CD` is owed. A
master with substreams uses `CdTable` + `write_ste` directly. Bypass STEs,
page supply (`give`) and bring-up stay this driver's (see the subsys
README for why).

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::queue` | T3 | Kani `queue_positions` (every reachable prod/cons pair of 1..16-entry queues: length + space = entries, full/empty ends, `inc` keeps the overflow flag, `consumed` exactly for passed entries), `queue_fits_its_buffer`; proptests against a modular-arithmetic model |
| `wire::tlbi` | T3 | Kani `tlbi_ranges_cover_exactly` (every range up to 2^36 granules: two representable commands cover exactly the request), `tlbi_range_commands_are_legal` (TTL only where aligned, never the reserved `TG≠0, NUM=SCALE=TTL=0`, fields lossless); proptest of the coverage; Linux's 1-page and 33-page examples |
| `wire::pte` (shared in `iommu::arm`) | T3 | Kani `page_table_indices` (every IAS 25..48, every IOVA: indices in range and reassemble), `page_table_entries` (leaf/table round trip at every level, AP bits follow `Perms`), `page_sizes_fit`; proptests |
| `wire::ste`, `wire::cd` | T3 | Kani `stream_table_entries` (made STEs set only used bits, fields and L1 descriptors round-trip), `context_descriptors`; proptests incl. Linux's kunit "make functions only set used bits" check for every STE kind |
| `wire::entry` | T3 | Kani `stream_entry_updates_end_at_the_target`; proptests `ste_updates_are_never_torn` / `cd_updates_are_never_torn`: for random abort/bypass/S1/S2/invalid pairs, **every mixture** of each step's qword stores looks to the hardware like the old entry, the new one, or an invalid one |
| `wire::cmd`, `wire::event` | T3 | Kani `event_records_round_trip` (every code and field); proptests of command fields; Linux's layouts |
| `caps`, `quirks` | T3 | Kani `id_registers_decode` (any register values: no panic, Linux's invariants); QEMU's real ID registers; every refusal; every `IIDR` erratum row and firmware option |
| `CmdQueue`, `EventQueue` | T2 | bring-up's exact command sequence; wrap-around over 3× the queue; full queue (every slot usable) and `CmdqFull`; illegal command skipped, reported, queue recovered; fetch abort retried; event overflow detected and acknowledged; property test: arbitrary batches with and without syncs execute in order |
| `StreamTable`, `CdTable` | T2 | linear and two-level tables, missing level-2 table (`C_BAD_STREAMID`), bypass ↔ S1 ↔ bypass, CD retargeting with ASID invalidation, Cavium page-0 registers |
| `Domain` | T2 | device DMA through the model's independent table walker: reads/writes, read-only and privileged mappings (`F_PERMISSION`), unmapped access (`F_TRANSLATION` decoded), unmap without/with invalidation (the model's TLB proves the TLBI is needed and sufficient), unlinking a table (non-leaf TLBI, walk cache, page recycled), 2 MiB blocks, partial-block refusal, all-or-nothing on overlap and on running out of pages; property test over random map/unmap sequences against a page map **and** the model's walker, no leaked table page |
| `Controller` | T2 | Linux's register values (`CR1`, `CR2`, strtab, queues), HYP's `TLBI_EL2_ALL`, handoff behind `GBPA.ABORT`, disable → bypass, GBPA abort, stuck `CR0ACK` / stalled queue / stuck `GBPA` → `Timeout` with the right label, vanished → `Gone`, SFM → `Escalation::Disable`; `GERRORN` written only by `CmdQueue::acknowledge` (`take_irq` writes nothing; a stale `Irq` acknowledges only what is still active, never re-raising a command error `poll` already acknowledged; the interrupt's owner skipping a command error before any waiter polls) |
| Audits (`tests/audit.rs`) | T2 | `audit::fences` and `audit::sync` clean against `SMMU` over bring-up, attach, translated DMA, a fault, unmap + TLBI, detach, disable; surprise removal at every one of the 86 register accesses of attach + enable + CD/STE writes + invalidation: always `Gone` or a clean `Ok` |
| Whole stack | T2+ | `smmu_v3_wasm_demo` (wasm32-wasip1); `boot-qemu` `smmu_v3_translate_nvme` on QEMU 11.1.2 `-M virt,iommu=smmuv3` (below) |

QEMU (`scripts/qemu-run.sh`, `-M virt,...,iommu=smmuv3`): the scenario
brings the SMMU up with a two-level stream table of bypass STEs for every
bus, attaches the NVMe controller (StreamID `0x8`) to a stage-1 domain,
runs `halos-nvme` entirely on IOVAs at `0x1_0000_0000` (admin queues,
identify — serial `deadbeef` read back — an I/O pair, 8 KiB written and
read back equal), unmaps the identify buffer, invalidates, identifies
again and decodes QEMU's `F_TRANSLATION` records (StreamID and IOVA
checked), then restores bypass and disables the SMMU. Every other aarch64
scenario passes with the SMMU present.

`scripts/kani.sh -p halos-smmu-v3`: 9 local harnesses and 3 in `halos-iommu`.
60 local tests (26 unit and
property in the crate, 33 scenario/fault/property/audit/`Send`, 1 in the
model; proptest cases count once); the `halos-iommu` cross-driver
tests run this driver through the shared traits.

## Control-future sizes

`tests/send.rs` (`NopHal`, `ZeroMmio`, `HostDma<Vec<u8>>`), x86_64 debug:

| Future | Bytes |
|--------|------:|
| `Controller::enable` | 632 |
| `Controller::disable` | 376 |
| `Controller::set_gbpa` | 448 |
| `CmdQueue::issue` | 448 |
| `CmdQueue::invalidate` | 536 |
| `StreamTable::write_ste` | 736 |
| `CdTable::write_cd` | 752 |
| `iommu::Attach::attach_device` (`StreamTable`) | 840 |
| `iommu::Invalidate::invalidate` (`CmdQueue`) | 568 |

## Performance

`benches/datapath.rs` (`NopHal`, `ArrayMmio`, `HostDma`) covers a command
submit, a 4 KiB map + unmap, STE/CD encoding and a range-TLBI plan. Not
measured yet. The submit is a 16-byte copy per command, one fence and one
`CMDQ_PROD` store; `map` walks the existing tables (one linear search of
at most `N` pages per level), stores one leaf and fences once.

## Integrating

```text
cfg   = Config::for_firmware(&Firmware { coherent, properties, iort_model, .. })
smmu  = Controller::new(regs.clone(), cfg)?
caps  = *smmu.caps()
cmdq  = CmdQueue::new(regs.clone(), mem(2^n * 16, aligned), &caps, cfg.timeouts.sync)?
evtq  = EventQueue::new(regs.clone(), mem(2^n * 32, aligned), &caps)?
st    = StreamTable::<_, BUSES>::two_level(mem(l1), &caps, caps.sid_bits)?   // or ::linear
st.add_l2(&hal, bus, mem(16 KiB, 16 KiB aligned), &Ste::bypass(&caps.stream_opts()))?
smmu.enable(&hal, &mut cmdq, &mut evtq, &st).await?
dom   = Domain::<_, N>::new(page, DomainConfig::s1(&caps, asid)?)?; dom.give(page)…
cdt   = CdTable::new(mem(64), 0)?; cdt.write_cd(&hal, &mut cmdq, &[sid], 0, &dom.cd()).await?
st.write_ste(&hal, &mut cmdq, sid, &Ste::cdtable(cdt.ptr(), S1Dss::Ssid0, false, &caps.stream_opts())).await?
dom.map(&hal, iova, pa, len, Prot::READ | Prot::WRITE)?                    // iommu::Prot; no invalidation
f = dom.unmap(iova, len)?; cmdq.invalidate(&hal, &f.request).await?; dom.flushed(f)
irq:  i = irqh.take_irq(); smmu.on_irq(i); cmdq.acknowledge(&hal, i.gerror)?   // GERRORN: the cmdq owner only
or, through halos-iommu: ctx = S1Context::new(dom, mem(64), &caps)?; st.attach_device(&hal, &mut cmdq, sid, &ctx).await?
```

The caller's `DmaBuffer::write_u64_le` must be a single 64-bit store (the
SMMU reads entries with 64-bit atomicity). StreamIDs are the platform's:
QEMU's virt and Linux's IORT/DT `iommu-map` give a PCI function its
routing id (`bus << 8 | devfn`).

## Known gaps

* **No PRI queue**: devices with PRI enabled would get no responses; this
  driver never enables `PRIQEN` (Linux does when `IDR0.PRI`).
* **No MSIs**: interrupts are the caller's wired lines; `CMD_SYNC`
  completion is always polled (`CS = SEV`), never Linux's MSI write-back
  (`ARM_SMMU_OPT_MSIPOLL`).
* **One submitter at a time**: Linux's lock-free multi-producer command
  queue is replaced by `&mut self`; `CMDQ_FORCE_SYNC` and batch splitting
  do not apply (each `issue` is one batch).
* **Stage 1 with a 4 KiB granule only**: no 16/64 KiB granules, no 52-bit
  addresses (`DS`, `VAX`), no stage-2 page tables (the STE encoding
  exists), no nesting, no HTTU/dirty tracking, no contiguous-bit hints.
* **Linear CD tables only**, SubstreamID 0 in practice; no SVA/PASIDs, no
  ATS (`ATC_INV` is encoded, never issued), no stalls (`CMD_RESUME`
  encoded only).
* Where Linux replaces a table with a block on `map`, this driver maps the
  chunk in smaller pages inside the existing table.
* Global errors are acknowledged in the command queue's context
  (`CmdQueue::acknowledge`), not in the interrupt: an embedder with a
  level-triggered GERROR line (SMMUv3 lines are edge or MSI in practice)
  masks it until then.
* No Tegra241 CMDQV, no HiSilicon/Cavium hardware tested; the errata
  tables are Linux's, exercised against the model only.
* The model has no stage 2, substreams, PRI, MSIs or stalls.
