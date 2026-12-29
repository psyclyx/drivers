# halos-ahci

A pure, verified, `no_std` AHCI (SATA host controller) driver. It is the
hardware knowledge of Linux `drivers/ata/ahci.c`, `libahci.c` and the libata
core (register map, initialisation ordering, link reset and debounce, device
identification and configuration, NCQ, error recovery policy, quirk tables)
expressed as a state machine over plain data, with every effect on the world
behind a trait the caller implements. No allocation, no locks, no atomics, no
`unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the HBA model under `wasmtime`
(`drivers/storage/ahci/model/examples/ahci_wasm_demo.rs`) and QEMU's `ich9-ahci`
with an `ide-hd` on bare-metal aarch64 (`harness/boot-qemu`, scenario
`ahci_ncq_roundtrip`).

## Scope

| Implemented | Where |
|-------------|-------|
| HBA registers `CAP GHC IS PI VS CCC_CTL CCC_PORTS EM_LOC EM_CTL CAP2 BOHC`, port registers `PxCLB(U) PxFB(U) PxIS PxIE PxCMD PxTFD PxSIG PxSSTS PxSCTL PxSERR PxSACT PxCI PxSNTF PxFBS PxDEVSLP` in one `hw::regs!` map `AHCI` with `ahci.h` names (port registers as 32-element arrays at `0x100 + 0x80 * n`; `IS`, `PxIS`, `PxIE`, `PxSERR`, `PxSNTF` marked `unordered` for the fence auditor), `bitfield!` types | `regs.rs` |
| Command header (32 B), command table layout (CFIS 64 B, ACMD 16 B, PRDT at 0x80), PRDT entries with the 4 MiB-1 / even-byte / word-aligned rules; Register H2D FIS (`ata_tf_to_fis`), D2H, PIO Setup and Set Device Bits FIS decoders; received-FIS area offsets; the ATA task file with LBA28/LBA48/NCQ encoding and status/error decoding; signature classification; ATA command builders (IDENTIFY (PACKET) DEVICE, READ/WRITE DMA (EXT), WRITE DMA FUA EXT, READ/WRITE FPDMA QUEUED with tag/FUA/priority, FLUSH CACHE (EXT), SET FEATURES incl. transfer mode and SATA features, READ LOG (DMA) EXT, DATA SET MANAGEMENT/TRIM with the range encoder, SMART READ DATA / RETURN STATUS, power commands); NCQ Command Error log (10h) codec; IDENTIFY DEVICE accessors over `ByteSource` (model/serial/firmware with the ATA byte swap, LBA48 capacity, logical/physical sector size, NCQ depth, every feature bit Linux reads, SATA generation) and a builder for models | `wire/` |
| `Port`: command list, received-FIS area and command tables as caller-owned `DmaBuffer`s; the slot set as an `hw::tags::TagSet` (`reserve`/`release`), `issue` (FIS + PRDT + header, fence, `PxSACT` then `PxCI`), one-register completion scan (`PxSACT` with NCQ in flight, else `PxCI`) with status from the SDB / D2H / PIO Setup FIS as the protocol dictates, NCQ/non-NCQ exclusivity (`ata_std_qc_defer`), `PRDBC`, `PxIS` read/ack, `on_irq` (the port's share of an `Irq`), `ErrorSnapshot`, freeze/thaw, interrupt mask, `into_buffers` | `port.rs` |
| `Controller::new` with `ahci_save_initial_config` (the CAP/CAP2 quirk overrides as the `CAP_MASKS` table, port map masking/forcing, fabrication below AHCI 1.3, saved port caps), `enable_ahci`, BIOS/OS handoff (`BOHC`, AHCI §10.6.3), HBA reset with the 1 s bound and `ahci_restore_initial_config`, `GHC.IE`; `IrqHandle::take_irq` (`ahci_single_level_irq_intr`: `IS` and every interrupting `PxIS` read and acknowledged, `IS` last, into a plain `Irq`); `Port::init` (`ahci_port_init` + `ahci_port_resume`), `stop_engine`/`start_engine` (500 ms `CR` wait, drops in-flight slots), `stop_fis_rx`/`start_fis_rx`, `power_up`/`power_down`, `kick_engine` with CLO, `softreset` (`ahci_do_softreset`), `hardreset` (`ahci_do_hardreset` → `sata_link_hardreset` → `sata_link_resume` → `sata_link_debounce` with the three `sata_deb_timing_*` tables, `ata_wait_ready`/`ahci_check_ready`, `0xff` handling, vt8251 follow-up softreset), `reset_link` (`ata_eh_reset`: 10/10/35/5 s budgets, 5 s cool-down, misclassification retry), `postreset`, `exec_internal` (`ata_exec_internal` with the per-command timeout tables and retry escalation), `identify` (`ata_dev_read_id`: ATA/ATAPI fallback, PUIS spin-up, invalid-type check), `configure` (`ata_dev_configure`: device quirks, LBA48, FLUSH EXT, NCQ depth, FPDMA AA, FUA, max sectors incl. bridge/SB600/MAX_SEC limits, TRIM, LPM allowance, SET FEATURES xfer mode), `set_write_cache`, `flush`, `read_log`, `recover_ncq` (`ata_eh_analyze_ncq_error` / `ata_eh_read_log_10h`), `recover_reset`, `Recovery::analyze` (`ahci_error_intr` + `ata_eh_analyze_serror` + `ata_eh_analyze_tf`), `set_lpm` (`ata_eh_set_lpm` → `ahci_set_lpm`, `sata_link_scr_lpm`, DIPM, `ahci_set_aggressive_devslp`), `read_devslp_timing` | `ctrl.rs` |
| `ahci_pci_tbl` (306 exact-id rows plus the 5 class/subsystem rows, keyed on `hw::PciKey`) → `ahci_port_info` boards → `AHCI_HFLAG_*` as `flags!` `Quirks`; `ahci_init_one` revision fixups; `ata_dev_quirks` (140 rows) with a pure `glob_match`; `ATA_QUIRK_*` as `flags!` `DevQuirks`; the chipset fixups of `ahci_init_one()` as data (see "Chipset quirks" below); `CAP_MASKS` (`ahci_save_initial_config`'s ten capability fixups as rows) and `mask_caps` | `quirks.rs` |

### Linux files covered

* `drivers/ata/ahci.h`: every register, bit and `AHCI_HFLAG_*`; `RX_FIS_*`; `struct ahci_cmd_hdr`, `struct ahci_sg`; `ahci_nr_ports`, `__ahci_port_base`.
* `drivers/ata/ahci.c`: `board_ids`, `ahci_port_info`, `ahci_pci_tbl`, `ahci_pci_save_initial_config` (JMB361 port map, Marvell PATA mask), `ahci_pci_reset_controller`/`ahci_intel_pcs_quirk` (`Controller::init_pci`), `ahci_pci_init_controller` (Marvell PATA port), `ahci_init_one` (revision fixups, `n_ports`, non-standard BARs, ICH6 combined mode, `ahci_mcp89_apple_enable`, `ahci_remap_check`), `ahci_vt8251_hardreset` (follow-up softreset).
* `drivers/ata/libahci.c`: `ahci_enable_ahci`, `ahci_save_initial_config`, `ahci_restore_initial_config`, `ahci_reset_controller`, `ahci_init_controller`, `ahci_port_init`/`ahci_deinit_port`, `ahci_port_clear_pending_irq`, `ahci_start_engine`, `ahci_stop_engine`, `ahci_start_fis_rx`, `ahci_stop_fis_rx`, `ahci_power_up`, `ahci_power_down`, `ahci_start_port`, `ahci_pmp_detach`, `ahci_set_lpm`, `ahci_set_aggressive_devslp`, `ahci_kick_engine`, `ahci_exec_polled_cmd`, `ahci_do_softreset`, `ahci_do_hardreset`, `ahci_postreset`, `ahci_check_ready`, `ahci_fill_sg`, `ahci_fill_cmd_slot`, `ahci_qc_prep`, `ahci_qc_issue`, `ahci_qc_fill_rtf`, `ahci_qc_ncq_fill_rtf`, `ahci_qc_complete`, `ahci_dev_classify`, `ahci_dev_config`, `ahci_freeze`, `ahci_thaw`, `ahci_error_intr`, `ahci_handle_port_interrupt`, `ahci_single_level_irq_intr` (the `IS` latch rule), `ahci_port_start` (memory layout).
* `drivers/ata/libata-sata.c`: `sata_deb_timing_*`, `sata_link_debounce`, `sata_link_resume`, `sata_link_hardreset`, `ata_tf_to_fis`, `ata_tf_from_fis`, `sata_link_scr_lpm`, `ata_eh_read_log_10h`, `ata_eh_analyze_ncq_error`.
* `drivers/ata/libata-core.c`: `__ata_dev_quirks`, `ata_dev_quirks`, `ata_dev_classify`, `ata_dev_read_id`, `ata_dev_configure` (ATA branch), `ata_dev_config_lba`, `ata_dev_config_ncq`, `ata_dev_config_fua`, `ata_dev_config_devslp`, `ata_dev_knobble`, `ata_dev_set_xfermode`, `ata_dev_set_feature`, `ata_dev_set_mode` (device-error tolerance), `ata_build_rw_tf`, `ata_wait_ready`, `ata_wait_after_reset`, `ata_read_log_page`, `ata_id_n_sectors`.
* `drivers/ata/libata-eh.c`: `ata_eh_reset_timeouts`, the `ata_eh_cmd_timeout_table` entries (identify, read log, flush, other), `ATA_EH_RESET_COOL_DOWN`, `ata_eh_reset` (prefer hardreset, cool-down, follow-up softreset, misclassification retry, freeze/thaw, LPM reset), `ata_eh_analyze_tf`, `ata_eh_analyze_serror`, `ata_eh_set_lpm` ordering.
* `drivers/ata/libata-scsi.c`: `ata_scsi_flush_xlat`, `ata_scsi_write_same_xlat` (non-NCQ TRIM form), `ata_format_dsm_trim_descr`.
* `include/linux/ahci-remap.h`: `AHCI_VSCAP`, `AHCI_REMAP_CAP`, `ahci_remap_dcc()`, `AHCI_MAX_REMAP`.
* `include/linux/ata.h`: `ATA_CMD_*`, `ATA_ID_*`, every `ata_id_*()` helper used, `SETFEATURES_*`, `SATA_*`, `XFER_*`, `ATA_LOG_*`, `ATA_MAX_TRIM_RNUM`, status/error bits, `lba_28_ok`/`lba_48_ok`.
* `include/linux/libata.h`: `enum ata_lpm_policy`, `ATA_LPM_*` hints, `enum ata_quirks`, `ATA_DEV_*`, `ATA_TMOUT_*`/`ATA_WAIT_AFTER_RESET`, `ATA_LINK_RESUME_TRIES`, `ata_check_ready`, `ata_sstatus_online`.

### Chipset quirks (`ahci.c`)

What `ahci_init_one()` and its helpers do per chipset, and where it lives
here (wave 9 audit; tests in `tests/chipset.rs`). Everything is decided
once at attach; nothing changes `Config::quirks` afterwards.

| Linux | Here |
|-------|------|
| `ahci_pci_tbl[]` → `ahci_port_info[]` (`AHCI_HFLAG_*`, link flags, port ops) | `quirks::PCI_ID_TABLE`, `board_for`, `board::*` → `Config::for_pci` |
| revision fixups (MCP65 A1/A2 `NO_MSI`, SB800 drops `IGN_SERR_INTERNAL`, Huawei 0xa235 `NO_SXS`) | `quirks::revision_fixups` |
| non-standard BARs (`AHCI_PCI_BAR_*`: STA2X11, Enmotus, Cavium, Cavium gen5, Loongson) | `quirks::abar_index(PciId)` (`ABAR_ROWS`) |
| `marvell_enable` (default on) | always on: the Marvell rows bind |
| `is_mcp89_apple()` + `ahci_mcp89_apple_enable()` | `quirks::mcp89_apple::{matches, enable}`, run by the caller before the ABAR is used |
| ICH6/ICH6M combined mode (`ICH_MAP & 3`): yield to `ata_piix` | `Config::for_pci_function` returns `None` (`quirks::ich6`) |
| `ahci_pci_save_initial_config()`: JMB361 one port, `MV_PATA` `mask_port_map` | `quirks::port_map_fixup` → `Config::for_pci` (`force_port_map`, `mask_port_map`) |
| `ahci_pci_init_controller()`: Marvell PATA port `PxIE`/`PxIS` | `Config::mv_pata_port`, applied in `Controller::reset` |
| `ahci_pci_reset_controller()` → `ahci_intel_pcs_quirk()` | `Controller::init_pci(&impl PciConfig)` over `quirks::intel_pcs::fixup` |
| `ahci_remap_check()` (Intel RST remapped NVMe → `NO_MSI`) | `Controller::detect(id, bar, bar_len) -> Detected` (`no_msi()` for the caller) |
| `ahci_configure_dma_masks()` (`32BIT_ONLY`, `43BIT_ONLY`) | flags reported; the DMA mask is the caller's |
| `ahci_mv_irq_handler` / ThunderX handler (`HOST_IRQ_STAT` ordering) | not implemented (Known gaps) |
| `ahci_avn_hardreset()` (Avoton PCS bounce) | `HardresetVariant::Avoton` reported, not performed (Known gaps) |
| `ahci_vt8251_hardreset()`, `ahci_p5wdh_hardreset()` | vt8251 implemented; p5wdh is DMI-keyed: not applicable |
| DMI-keyed: `ahci_sb600_enable_64bit`, `ahci_broken_system_poweroff`, `ahci_broken_suspend`, `ahci_broken_lpm`, `ahci_broken_online`, `ahci_gtf_filter_workaround`, `ahci_p5wdh_workaround`, `acer_sa5_271_workaround` | not applicable: no DMI here; a caller that has DMI adjusts `Config` before `Controller::new` |
| `mask_port_map`/`mask_port_ext`/`mobile_lpm_policy` module parameters | `Config::mask_port_map`; LPM policy is the caller's `set_lpm` argument |
| Promise PDC42819 notice, `remapped_nvme` sysfs | messages and sysfs only |

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, the concurrency contract, kernel wiring
src/regs.rs       register map (`hw::regs!` map `AHCI`, `bitfield!` types), port block arithmetic
src/wire/         taskfile.rs fis.rs cmd.rs ata.rs identify.rs (pure codec, usable alone)
src/error.rs      hw::errors! vocabulary (Wait, Invalid, Unsupported, Fault), IssueError
src/port.rs       Port, Completions, PortLayout, PortConfig, ErrorSnapshot (sync, #[inline]); Segment is hw::Segment
src/ctrl.rs       Controller, Config, Timeouts, Retries, Debounce(Timing), IrqHandle, Irq, the Port
                  control-path impl, DeviceConfig, Recovery, LpmPolicy (async)
src/quirks.rs     Quirks / DevQuirks (hw::flags!), ahci_pci_tbl (pci_row, board_for), boards, CAP_MASKS,
                  __ata_dev_quirks, glob_match
src/proofs.rs     Kani harnesses (cfg(kani))
tests/            scenario tests against halos-ahci-model through halos-sim
benches/          criterion data-path benchmark against hw::NopHal + ArrayMmio
```

Values the caller owns separately, each `&mut self` on mutation:

```text
Controller<M: Mmio>           one per HBA; owns the ABAR handle, CAP/CAP2/VS/PI as fixed up, saved regs, Config
  ├─ enable_ahci / bios_handoff / reset                     async, &self
  ├─ enable_interrupts / disable_interrupts                 GHC.IE
  ├─ irq_status                                            IS (a peek)
  ├─ irq_handle() -> IrqHandle<M>                           for the interrupt context
  └─ port_config(n) -> PortConfig                           what a Port must be built with

IrqHandle<M: Mmio>            Clone; the ABAR and the port map, no driver state, no hal
  └─ take_irq() -> Irq                                      IS + each PxIS, read and acknowledged

Port<M: Mmio, D: DmaBuffer>   one per port; owns the command list, FIS area, command tables, slot set
  data path (sync, B: Barrier):
  ├─ reserve / release / abort_all                          hw::tags::TagSet
  ├─ issue(&hal, slot, &Command, &[Segment])                FIS + PRDT + header, fence, PxSACT, PxCI
  ├─ has_completions / done_mask                            one 32-bit load
  ├─ completions(&hal)                                      iterator of Completion { slot, status, error }
  ├─ on_irq(PortIrq) -> Option<ErrorSnapshot>               the port's share of an Irq
  ├─ irq_status / ack_irq / error_snapshot / freeze / thaw
  └─ into_buffers() -> (cmd_list, rx_fis, cmd_tables)
  control path (async, &mut self, H: Hal or less):
  ├─ init / stop_engine / start_engine / kick_engine / power_up
  ├─ softreset / hardreset / reset_link / postreset
  ├─ exec_internal / identify / configure / flush / read_log / set_write_cache
  ├─ recover_ncq / recover_reset
  └─ set_lpm / read_devslp_timing

wire::*                       pure encode/decode usable without the driver
quirks::*                     const tables + lookup functions
Recovery::analyze             the EH decision as a pure function of an ErrorSnapshot
```

Concurrency: there is no shared state. Each `Port` is used by one context at a
time (its submitter and its completion reaper agree on exclusion); different
ports need no coordination; the `Controller` is read-only after construction
except for the idempotent `GHC.IE` and `IS` writes. Fences are the driver's:
`issue` fences before the `PxSACT`/`PxCI` stores, `completions` fences
between the register read and the FIS-area read. Full wiring in the crate docs
(`src/lib.rs`).

Slot allocation: the driver manages the slot set, an `hw::tags::TagSet`
(`reserve` hands out the lowest free slot, the completion iterator releases
it). The caller keeps its
tag → request table, as blk-mq does; the NCQ tag is the slot, written into
the FIS by `issue`.

## Verification

Tiers per `ARCHITECTURE.md`. T0 (forbid unsafe, pedantic clippy clean,
wasm32 and `*-unknown-none` builds) holds for the whole crate.

| Component | Tier | Evidence |
|-----------|------|----------|
| `regs` (layouts, port block arithmetic, the `AHCI` map) | T3 | unit tests against `ahci.h` values and `regmap::lookup` naming `PORT_CMD_ISSUE[2]`; Kani `port_base_and_slot_mask` (window base, array rows, `TagSet::with_count`) |
| `wire::taskfile` (LBA28/LBA48/NCQ encoding, status/error, signatures) | T3 | proptest round trips; Kani `taskfile_lba48_roundtrip`, `taskfile_lba28_roundtrip`, `taskfile_ncq_roundtrip`, `signature_classes` (exhaustive) |
| `wire::fis` (H2D/D2H/PIO Setup/SDB) | T3 | proptest; Kani `h2d_fis_roundtrip` (`ata_tf_to_fis`∘`ata_tf_from_fis` = id over all 13 bytes + aux), `d2h_fis_roundtrip`, `sdb_fis_roundtrip` |
| `wire::cmd` (header, PRDT rules) | T3 | proptest; Kani `cmd_header_roundtrip`, `prdt_entry_rules` (accept exactly even 2..=4 MiB on even addresses, DBC = len-1) |
| `wire::ata` (builders, TRIM ranges, NCQ error log) | T3 | proptest (range cover, builder decode); Kani `rw_dma_builder` (LBA28 chosen iff `lba_28_ok`), `trim_range_roundtrip`, `trim_pages_cover`, `ncq_error_log_roundtrip`, `log_checksum_finds_a_changed_byte` |
| `wire::identify` | T1 | proptest string/capacity round trips through the builder; unit tests per `ata_id_*` rule |
| `quirks` chipset fixups (`abar_index`, `port_map_fixup`, `ich6`, `mcp89_apple`, `remap`), `Controller::init_pci`/`detect` | T2 | `tests/chipset.rs` (7) against the model and its configuration space `ahci_model::HbaConfig` (PCS, ICH `MAP`, the MCP89 mode lock, a Marvell PATA port, Intel RST remap registers); Kani `abar_index_is_a_linux_bar`, `port_map_fixup_masks_out_the_pata_port`, `ich6_combined_mode_is_ich6_only` |
| `quirks` (tables, `glob_match`) | T3 | table lookups incl. revision fixups and class rows, 154-case glob semantics, proptest against a reference matcher; `CAP_MASKS` proptest and Kani `cap_masks_match_linux_chain` against Linux's if-chain for every `CAP`/`CAP2`/quirk set; Kani `glob_literal`, `glob_wildcards` |
| `port` (slots, issue, completion scan) | T1 | unit tests over `ArrayMmio`/`HostDma`: header/FIS/PRDT bytes, SACT-before-CI, out-of-order NCQ release, PIO Setup vs D2H status, protocol mix, freeze/thaw, `into_buffers`; the slot set is `hw::tags::TagSet` (Kani-proved in `hw`); Miri-compatible (no `unsafe`) |
| `ctrl` (bring-up, reset, identify, configure, recovery, LPM, IRQ handle) | T2 | 17 bring-up + 11 fault + 12 I/O scenario tests against the model: Linux register ordering (AE → HR → CAP/PI restore; FRE off → SERR → IS; CLBU/CLB/FBU/FB → FRE → ST; ST off → DET=1 → DET=0 → ST on), BIOS handoff variants, HBA reset timeout, vanished HBA, empty port, never-ready device through all four reset budgets, slow spin-up covered by the third budget, staggered spin-up, PUIS re-identify, device and HBA quirks reaching `DeviceConfig`, NCQ error → log 10h with the right tag and retry mask, interface/host-bus error → hard reset, disconnect → `LinkLost`, hotplug → re-probe, dropped completion → 5/10/30-style timeout escalation (one `Event::Waited` per attempt), device error on an internal command, softreset, LPM register programming and DIPM, DevSlp timing, the control futures `Send` over a `Sync` ABAR, an error interrupt through `IrqHandle::take_irq` → `Port::on_irq` → `Recovery::LinkLost` |
| `io` (data path) | T2 | DMA LBA28/LBA48/FUA round trips, PIO IDENTIFY via the data path, all 32 NCQ tags with reverse-order completion in one SDB FIS, FLUSH, TRIM zeroing, multi-segment PRDT + `PRDBC`, interrupt latching (`PxIS` → `IS`, `take_irq` acknowledging both, frozen ports), 4 KiB-sector and LBA28-only disks, SMART; plus `prop_io`: random NCQ/DMA write/read/TRIM/FLUSH sequences vs a shadow disk |
| whole stack | T2+ | runs under `wasmtime` (`ahci_wasm_demo`) and against QEMU's `ich9-ahci` + `ide-hd` on bare-metal aarch64 (`boot-qemu`, `ahci_ncq_roundtrip`) |

* Kani: `scripts/kani.sh -p halos-ahci` → 21 harnesses, 21 verified, 0 failures.
* Tests: 109 (54 unit, 17 + 12 + 12 scenario, 7 chipset, 3 audit, 1 property scenario, 3 model).
* Audit (`tests/audit.rs`): `probe::audit::{fences, sync}` over HBA
  handoff and reset, port init, link reset, IDENTIFY, configure, and a DMA
  and an NCQ write each read back, with the `AHCI` map: no findings in the
  driver.
* Surprise removal (`tests/audit.rs`): `probe::Faulty` with
  `probe::fault::Removal::after(k)` at every access of attach through
  configure (130), with Linux's timeouts: every run ends in `Error::Gone`
  (or `Ok` when no read was lost), no panic, no hang
  (`sim::Sim::run_within`). Found and fixed in pass 4 (Linux has no
  all-ones checks here and leaves removal to PCI error recovery):
  * `hardreset` took an all-ones `PxSSTS` (`DET = 0xf`) for an offline link
    and returned `DeviceClass::None`, so bring-up failed as
    `Unsupported(Class(None))`; it is now `Gone`.
  * `exec_internal` took an all-ones `PxIS` for a port error and returned
    `Device(PortError { .. })` (after acking all ones and kicking the
    engine); it is now `Gone`, and so is an all-ones `PxIS` read after a
    successful command (which used to be acked and reported `Ok`).
  * `Recovery::analyze` of an all-ones snapshot chose a reset; the new
    `Recovery::Gone` says the HBA left the bus
    (`faults.rs` `hba_vanishes_with_command_in_flight`: no completion is
    invented from all-ones `PxCI`, recovery reports `Gone`).
* T4 (register-trace equivalence with Linux) is not claimed. The scenario tests
  assert the Linux *ordering* of the sequences above, but no Linux trace was
  captured to diff against.

## Performance

Numbers predate cohesion pass 4 (not re-run; the data path did not change).

`cargo bench -p halos-ahci --bench datapath`, `NopHal` with `ArrayMmio` and
`Vec` DMA, release profile, x86_64 (one core, no device):

| Benchmark | Time | Meaning |
|-----------|------|---------|
| `build_ncq_command` | 6.9 ns | READ FPDMA QUEUED task file with tag, encoded as a 20-byte H2D FIS |
| `issue_only` | 10.6 ns | reserve a slot, write the FIS, one PRDT entry and the header, fence, `PxSACT` and `PxCI` stores |
| `issue_complete` | 11.9 ns | issue, a fake HBA posting the SDB FIS and clearing `PxSACT`, completion scan, slot release |
| `completion_scan_32` | 352 ns | issue 32 NCQ commands and drain one SDB FIS completing all of them (11 ns per command) |
| `poll_empty` | 0.42 ns | `completions()` on an idle port: the in-flight mask check, no register read |
| `poll_idle_with_in_flight` | 0.99 ns | `has_completions()` with a command outstanding: one `PxSACT` load and a mask |

`issue` monomorphised against the bench `Hal` is straight-line stores: the
20-byte FIS and 16-byte PRDT entry into the table, the 32-byte header, then
the two 32-bit register stores. The two bounds checks present belong to the
bench `Hal` (`Vec` indexing in `HostDma`, array indexing in `ArrayMmio`); a
kernel `Hal` over raw volatile pointers has none.

### Control futures

Sizes of the main control futures (`size_of_val`, x86_64, debug build, over
a `Sync` ABAR and `HostDma`), for an embedder that pins them in statics;
all are `Send` when `M: Sync` and `D: Send`:

| Future | Bytes |
|--------|-------|
| `Controller::reset` | 392 |
| `Port::init` | 456 |
| `Port::reset_link` | 1104 |
| `Port::identify` | 896 |
| `Port::recover_ncq` | 856 |

## Integrating

Implement `hw::Mmio` over ABAR (BAR5 on PCI; 32-bit volatile accesses),
`hw::DmaBuffer` over coherent memory with a known bus address, and
`hw::{Sleep, Barrier, Diag}` (monotonic clock, sleep, barriers, optional
logging and events). Then:

1. On an Apple MCP89 (`quirks::mcp89_apple::matches(key)`) run
   `quirks::mcp89_apple::enable(&pci_config)` first. Look up the board:
   `Config::for_pci_function(&pci_config)` (`quirks::board_for` is the
   table underneath, matching on id, class, subsystem and revision, plus
   the ICH6 `MAP` check and the port map fixups; `None` if Linux's `ahci`
   would not bind). Map BAR `quirks::abar_index(key.id)` as the ABAR.
   Shorten `cfg.timeouts` (`Timeouts::LINUX`) only in tests; the retry
   counts are `cfg.retries` (`Retries::LINUX`). Honour the quirks
   the driver only reports: `NO_MSI`/`MULTI_MSI` (interrupt setup),
   `BIT32_ONLY`/`BIT43_ONLY` (DMA mask), `NO_SUSPEND`/`SUSPEND_PHYS`
   (power management); and `Controller::detect(id, bar, bar_len).no_msi()`
   (Intel RST remapped NVMe: use INTx).
2. `Controller::new`, `bios_handoff`, `reset`, `init_pci(&pci_config)`
   (the Intel `PCS` port enables; again after every `reset`). For each implemented port
   allocate a 1 KiB-aligned 1 KiB command list, a 256-byte-aligned 256-byte
   FIS area and `PortLayout::cmd_tables_bytes()` of 128-byte-aligned tables
   (below 4 GiB unless `CAP.S64A`), `Port::new`, `init`. Then
   `enable_interrupts`.
3. Per port: `reset_link`, `identify` (512-byte buffer), `configure`; use
   `DeviceConfig` (`queue_depth`, `lba48`, `flush_ext`, `fua`, `max_sectors`,
   `trim*`) to shape the block layer's view.
4. Per I/O: `reserve`, build a `wire::ata` command, map the payload into
   `Segment`s (word aligned, even lengths, at most 4 MiB each, at most
   `max_segments()` of them), `issue`. In the interrupt handler call
   `IrqHandle::take_irq` (from `ctrl.irq_handle()`); give each port's owner
   `irq.port(n)` for `Port::on_irq` and drain `completions`, or poll
   `completions` in a loop.
5. Enforce `Timeouts::io` yourself (the data path never waits). On expiry
   take `error_snapshot` (on an error interrupt `on_irq` returns it), decide
   with `Recovery::analyze`,
   and run `stop_engine`/`start_engine`, `recover_ncq` or `recover_reset`
   from the control task; retry the slots those return.
6. LPM: `set_lpm` with the policy, `LpmHints { hipm }` and the device's
   `LpmDevice` (DIPM/DevSlp support and `read_devslp_timing`).

The caller owns: the tag → request table, all payload/identify/log memory,
interrupt vectors, PCI configuration space (handed to `init_pci` and the
MCP89 enable; the DMA mask and the Avoton port bounce are its own), and the
I/O timeout timer.

## Known gaps

* Port multipliers: `CAP.SPM` is reported, `PMP` in the header/FIS is
  encodable, but there is no PMP attach, fan-out link enumeration, FBS
  (`PxFBS`) or `ahci_pmp_retry_softreset`; a port multiplier signature is
  returned as `Unsupported::PortMultiplier`.
* ATAPI: classified, IDENTIFY PACKET DEVICE works, `Command::cdb` and the
  header's `A`/`P` bits are encoded, but no PACKET command builder, sense
  handling or `ATAPI_DMADIR`; `configure` refuses ATAPI devices.
* SATA speed limiting (`sata_set_spd`, `sata_down_spd_limit`,
  `ATA_QUIRK_1_5_GBPS`) and the error-rate speed-down policy
  (`ata_eh_speed_down`) are not implemented; `PxSCTL.SPD` is left as found.
* `ahci_avn_hardreset` (Avoton PCS bounce through PCI config 0x92) is
  reported as `HardresetVariant::Avoton`, not performed.
* The Marvell "Thor" (`ahci_mv_irq_handler`) and ThunderX interrupt
  handlers (`HOST_IRQ_STAT` cleared first / re-checked) are not
  implemented: `IrqHandle::take_irq` is `ahci_single_level_irq_intr()`.
* Enclosure management (`EM_LOC`/`EM_CTL`, LED messages), command completion
  coalescing (`CCC_CTL`), `SNotification`/asynchronous notification and the
  MSI/MSI-X vector mapping are registers only.
* Linux platform (`ahci_platform`, device tree) quirks and the DMI-keyed
  system quirks are not included (see "Chipset quirks").
* `configure` tolerates a device error on SET FEATURES - transfer mode
  without re-reading IDENTIFY to confirm the mode (Linux's `ata_dev_set_mode`
  checks word 88); NCQ priority / NCQ NON-DATA / NCQ SEND-RECEIVE logs are
  decoded as capability bits only (`read_devslp_timing` shows the log page
  path).
* Internal commands (`exec_internal`) poll at `Timeouts::cmd_poll` unless the
  caller's `Sleep::sleep` is woken by the port interrupt.
* No `hw::staged!` lifecycle state: the HBA has none the driver tracks,
  and a port's engine and freeze flags mirror `PxCMD.ST` and `PxIE`
  rather than a lifecycle, so no `Event::Entered` is reported.
* T4 trace equivalence against a captured Linux register trace is not done.
