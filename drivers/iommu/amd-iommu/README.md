# halos-amd-iommu

A pure, verified, `no_std` driver for AMD I/O Virtualization Technology
(AMD-Vi) IOMMUs: the hardware knowledge of Linux `drivers/iommu/amd/`
and of the AMD v1 page-table format, without the kernel. `#![no_std]`,
`#![forbid(unsafe_code)]`, no allocation, no locks; depends on `halos-hw`
and the IOMMU core `halos-iommu`, whose `Domain`, `Invalidate`,
`InvalidationQueue`, `Attach` and `Fault` contracts it implements.

## Scope

| Implemented | Where | Linux |
|-------------|-------|-------|
| The ACPI IVRS table: header and checksum, IVHD types 10h/11h/40h (EFR image, `HATDis`), every IVHD device entry (all, select, ranges, aliases, extended, special, ACPI HID), IVMD unity/exclusion ranges, the target IVHD type, the last device id, ranges folded as Linux does | `wire/ivrs.rs` | `init.c`: `struct ivhd_header`/`ivhd_entry`/`ivmd_header`, `check_ivrs_checksum()`, `get_highest_supported_ivhd_type()`, `find_last_devid_from_ivhd()`, `ivhd_entry_length()`, `init_iommu_from_acpi()`, `init_unity_map_range()` |
| Extended features (`EFR`: IA, PPR, GT, GA, HATS → host levels and `amd_iommu_hpt_vasize`, ...), the PCI capability block (`NpCache`, `IOTLB`, `EFR`), IVHD EFR preferred with the mismatch reported | `wire/features.rs`, `ctrl.rs` | `late_iommu_features_init()`, `early_iommu_features_init()`, `iommu_init_pci()`, `early_amd_iommu_init()` |
| Device table entries: translated (v1), pass-through, blocked (`V` only), Linux's no-DMA default, IVHD DTE flags with erratum 63; interrupt and IVHD bits carried across DMA updates; the two 128-bit halves written in `update_dte256()`'s order with a fence between; the table sized as Linux sizes it | `wire/dte.rs`, `table.rs` | `amd_iommu_set_dte_v1()`, `set_dte_passthrough()`, `amd_iommu_make_clear_dte()`, `init_device_table_dma()`, `set_dev_entry_from_acpi_range()`, `update_dte256()`, `alloc_pci_segment()` |
| Commands: `COMPLETION_WAIT` with a store, `INVALIDATE_DEVTAB_ENTRY`, `INVALIDATE_IOMMU_PAGES` (range encoding, `PDE`), `INVALIDATE_IOTLB_PAGES`, `INVALIDATE_IOMMU_ALL`, `INVALIDATE_INTERRUPT_TABLE` | `wire/cmd.rs` | `build_completion_wait()`, `build_inv_dte()`, `build_inv_address()`, `build_inv_iommu_pages()`, `build_inv_iotlb_pages()`, `build_inv_all()`, `build_inv_irt()` |
| The command buffer: sync `submit`/`poll` (one semaphore, sequence numbers, Linux's slack of two entries, a stopped buffer told from a slow one by `CmdBufRun`), `async invalidate`/`issue` in batches, `flush_all` with and without `FEATURE_IA`, `state`/`from_parts` | `cmdbuf.rs` | `__iommu_queue_command_sync()`, `iommu_completion_wait()`, `wait_on_sem()`, `amd_iommu_flush_all_caches()` |
| The event log: `pop` (erratum 732: a record whose type is 0 is not yet written; records cleared after reading), `drain`; events decoded with Linux's printed line and turned into `iommu::Fault` | `evtlog.rs`, `wire/event.rs`, `subsys.rs` | `iommu_poll_events()`, `iommu_print_event()`, `amd_iommu_report_page_fault()` |
| AMD v1 page tables: every power-of-two page from 4 KiB to 2^51 but 512 GiB (next-level 0 at the level's own size, next-level 7 with the size in the address field and replicated entries otherwise), all-or-nothing map/unmap, software walk, `Flush` values under Linux's `NpCache` rules (maps owe a `PDE` flush, ranges split into aligned pieces) | `wire/pte.rs`, `domain.rs`, `wire/inv.rs` | `generic_pt/fmt/amdv1.h`, `amd_iommu_iotlb_sync_map()`, `amd_iommu_iotlb_sync()`, `amd_iommu_domain_flush_pages()` |
| Bring-up and teardown: attach (reads only), `init_pci` with errata 746 and the ATS write check, handoff, `iommu_init_flags()`, device table, command buffer reset, `IOMMU_EN`, cache flush, event log; disable (with `CmdBufRun`/`EventLogRun` waits); command buffer reset and event log restart for recovery; `take_irq` / `on_irq` | `ctrl.rs` | `early_enable_iommu()`, `iommu_enable_event_buffer()`, `iommu_disable()`, `amd_iommu_reset_cmd_buffer()`, `amd_iommu_restart_event_logging()`, `amd_iommu_handle_irq()` |
| Quirks: errata 746 and the ATS write check (family 15h), forced 2 MiB device table (families 17h-1Ah before Zen 6, CVE-2024-21963), RD890 | `quirks.rs` | `amd_iommu_erratum_746_workaround()`, `amd_iommu_ats_write_check_workaround()`, `amd_iommu_force_max_dev_table()`, `is_rd890_iommu()` |

Linux files covered: `drivers/iommu/amd/init.c` (IVRS, MMIO setup,
enable/disable, errata), `drivers/iommu/amd/iommu.c` (DTEs, commands,
completion wait, event log, domain flushes), `amd_iommu_types.h`,
`drivers/iommu/generic_pt/fmt/amdv1.h` (the v1 format, which replaced
`io_pgtable.c` in Linux 7.x).

## Layout and ownership

| Value | Owns | Context |
|-------|------|---------|
| `Controller<M>` | the register handle, configuration, features, state | control |
| `DeviceTable<D>` | the device table | whoever attaches devices |
| `Domain<D>` | one v1 table in a page pool | the DMA API owner of the domain |
| `CmdBuffer<M, D>` | the command ring, the semaphore | whoever applies flushes |
| `EventLog<M, D>` | the event log | the interrupt handler or a poller |
| `IrqHandle<M>` (`Clone`) | `STATUS` only | irq |

Changes return the `Flush` they owe; nothing flushes behind the caller's
back. Every register write that can make memory live follows a fence;
every DMA'd structure is synced (`tests/audit.rs` checks both).

## Integrating

`lib.rs`'s "Wiring it into a kernel" is the sequence;
`harness/scenarios/src/amd_iommu.rs` runs it on QEMU (find IVRS through
the RSDT, the IOMMU's PCI function and capability, enable, translate an
NVMe controller, decode a fault, disable). Run it with
`scripts/qemu-run-x86-amd-iommu.sh` (also run by `scripts/qemu-run-x86.sh`
after its own machine passes: QEMU allows one IOMMU per machine and that
one has `intel-iommu`).

The QEMU machine needs `-device amd-iommu,dma-remap=on`: without
`dma-remap` QEMU never walks the guest's tables. QEMU switches a device
to translation only when it sees `INVALIDATE_DEVTAB_ENTRY` for it, so
devices left at `V` = 0 keep working untranslated.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::ivrs` | T3 | Kani: the header check, the block walk (44 bytes) and the device-entry walk (24 bytes) never panic and end (Linux loops on a zero-length block or an unknown variable-length entry); proptests: arbitrary bytes and mutated tables never panic; QEMU's table and hand-built entry lists decode |
| `wire::cmd` (`inv_address`, `aligned_piece`, encodings) | T3 | Kani: the address field names the smallest naturally aligned cover (or every page past 2^51); NpCache pieces are maximal aligned blocks inside the range; command fields read back; proptests against a search model and a tiling check; the model's independent decoder agrees |
| `wire::pte` | T3 | Kani: every leaf size at its level roundtrips (size, address, permissions), table entries roundtrip, page sizes fit the mode, level indices rebuild the address, `mode_for` is minimal; proptest of the leaf roundtrip |
| `wire::dte`, `wire::event`, `wire::features`, `quirks` | T3 | Kani: DTE fields, carried bits and half order; IVHD flags set only their bits; event encode/decode; device table sizes; `host_va_bits` in range; `init_flags` touches only its fields; unit tests of Linux's values |
| `Domain` | T2 | proptest: random maps and unmaps against a page map, every page translating the same through the software walk and through the model's own walker; scenarios of 4 KiB, 64 KiB (next level 7), 2 MiB and 1 GiB pages, refusals changing nothing, out-of-pool |
| `DeviceTable`, `CmdBuffer`, `EventLog`, `Controller` | T2 | scenarios against the model (caches that hold until invalidated, NpCache, illegal command stop and reset, hang, lost store, latency with sync poll, overflow and restart, vanish, IVRS/PCI configuration); fence and sync audits clean; surprise removal at every access of bring-up ends `Gone` |
| QEMU | T2 | `amd_iommu_translate_nvme` PASS on QEMU 11.1 q35 `-device amd-iommu,dma-remap=on,intremap=off` |

Counts: 18 unit tests (plus 2 in the model), 30 integration tests (17
scenario, 4 audit, 8 property, 1 `Send`), 1 doctest, 18 Kani harnesses
(`scripts/kani.sh -p amd-iommu`). The model and driver build for
`wasm32-wasip1`; `model/examples/amd_iommu_wasm_demo.rs` runs under
wasmtime.

## Control-future sizes

From `tests/send.rs` over `NopHal`, `ZeroMmio` and `HostDma`: `handoff`
544 B, `disable` 512 B, `enable` 616 B, `CmdBuffer::invalidate` 520 B,
`CmdBuffer::issue` 416 B, `CmdBuffer::flush_all` 464 B,
`Attach::attach_device` 624 B, `Invalidate::invalidate` 552 B. All `Send`.

## Benchmarks

`benches/map.rs` (map/unmap of 4 KiB, 2 MiB and 64 KiB pages, a
translation, a command submission against `NopHal`/`HostDma`/`ArrayMmio`)
compiles in every gate; no numbers recorded yet.

## Known gaps

* Interrupt remapping (IRTEs, `INVALIDATE_INTERRUPT_TABLE` beyond the
  flush-all loop, the IVRS I/O APIC/HPET maps and their DMI quirks),
  guest (v2) page tables, PASIDs and GCR3 tables, PPR and GA logs,
  device IOTLBs/ATS beyond the command encoding, performance counters,
  SNP, kdump device-table reuse, suspend/resume (the RD890 quirk is
  detected, not acted on), multiple PCI segments in one table.
* The table depth is fixed per domain; Linux grows the top as IOVAs need
  (`amd_iommu_change_top()`).
* The command buffer reports a stopped buffer (`CmdBufRun` clear) rather
  than waiting for the completion store to time out as Linux does; the
  model stops on an illegal command as the specification says, QEMU does
  not.
* QEMU 11.1 deviations the scenario tolerates: event records lose their
  address (`amdvi_encode_event()`'s `MAKE_64BIT_MASK(64, 64)` folds to
  zero) and domain, page faults carry QEMU's permission bits and `I`
  rather than the specification's `RW`, each failed sub-access logs an
  event, and a full log sets `EventOverflow` only with the event
  interrupt enabled.
