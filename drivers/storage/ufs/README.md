# halos-ufs

A `no_std` UFS host controller driver for standard UFSHCI and PCI,
Qualcomm QUniPro with a QMP v3 or v4 PHY, and Samsung Exynos GS with its
embedded M-PHY. The control path covers UIC and DME, link training,
enumeration, power modes and recovery. The request path owns the legacy
or MCQ descriptors and doorbells. SCSI commands and sense data come
from `halos-scsi`. The driver uses no allocation, locks, atomics or
`unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`.
The [standard](model/examples/ufs_wasm_demo.rs) and
[platform](model/examples/ufs_platform_wasm_demo.rs) WASI examples run
the same driver against the register models. Bare-metal aarch64 QEMU
scenarios `ufs_legacy_roundtrip` and `ufs_mcq_roundtrip` exercise the
standard controller.

## Scope

| Implemented | Where |
|-------------|-------|
| Every UFSHCI register and field Linux names: `CAP`, `MCQCAP`, `VER` (with Linux's 1.x normalisation), `IS`/`IE` and the interrupt masks (`UFSHCD_UIC_MASK`, `INT_FATAL_ERRORS`, `UFSHCD_ENABLE_INTRS`, `INTERRUPT_MASK_ALL_VER_*`), `HCS` + `UPMCRS`, `HCE`, the five UIC error code registers, `UTRIACR`, UTRL/UTMRL base/doorbell/clear/run-stop, `UICCMD` + args, MCQ global config, per-queue config (`SQATTR`...`CQISAO`) and operation/runtime registers (`SQHP`...`MCQIACR`) | `regs.rs` |
| UPIU header, COMMAND, NOP OUT, QUERY REQUEST/RESPONSE, RESPONSE (residual, sense length, Linux's resid and sense-copy rules), TASK MANAGEMENT request/response; UTRD (dword and byte-granular offsets), request descriptor header, PRDT entry with the spec's limits, MCQ CQE, UTMRD, OCS names | `wire/upiu.rs`, `wire/utrd.rs` |
| UIC command encoding (`UIC_ARG_MIB_SEL`, attribute set type, result codes), UniPro/M-PHY attribute ids, `PA_PWRMODE` packing, `struct ufs_pa_layer_attr` and the DME_SET sequence of `ufshcd_dme_change_power_mode()` | `wire/uic.rs` |
| Query opcodes, functions, result codes, descriptor/flag/attribute IDNs; device, geometry, unit, interconnect and string descriptor parsers with `ufshcd_read_desc_param()`'s header checks | `wire/desc.rs` |
| Command descriptor (UCD) pool: layout, PRDT fill, UTRD build, response read, the UFSHCI 4.0 CQE→tag derivation | `ucd.rs` |
| Legacy data path: tag allocation (`hw::tags::TagSet`) with the reserved device-management tag, issue (fence + one doorbell store), one-load completion scan, `UTRLCLR` with `BROKEN_REQ_LIST_CLR` | `list.rs` |
| MCQ data path: per-queue SQ (`hw::DescRing`, byte-offset tail doorbell) and CQ, disjoint tag ranges, tag from CQE (4.1+) or UCD address (4.0), deferred completions for device management, SQ stop / cleanup (`SQCTI`, `SQ_ICU`) / start, `CQIS` ack, queue programming | `mcq.rs` |
| Task management list: issue, completion, `UTMRLCLR` | `tmf.rs` |
| Device-management slot (`DevCmdSlot`, Linux's `devman_ucd`): its own command descriptor, the sync `Queue::submit_dev`/`take_dev` pair the async queries wrap | `queue.rs` |
| Interrupt context: `IrqHandle::take_irq` reads and acknowledges `IS` and the UIC error codes and returns a `Copy` `Irq`; `Controller::on_irq` applies it (`ufshcd_intr()`, `ufshcd_check_errors()`) | `irq.rs` |
| Control path: HCE enable with retries (or `BROKEN_HCE` DME reset/enable), stop, UIC commands with `UCRDY`, DME get/set (peer retries), `DELAY_BEFORE_DME_CMDS`, power-control commands with `UPMCRS` and the broken-link rule, hibernate enter/exit, link startup with retries, double startup, host LCC disable (Intel) and `BROKEN_LCC`, lane validation, list start, MCQ config (`MAC`, `MCQ_MODE_SELECT`), NOP OUT (`NOP_OUT_RETRIES`), query flag/attribute/descriptor with Linux's retry policies, `fDeviceInit`, device info (geometry, device descriptor, product name, `fPowerOnWPEn`, device quirks), `ufshcd_get_max_pwr_mode()`, power mode change, task management, LU reset | `ctrl.rs` |
| Errors: `ufshcd_update_uic_error()` as a pure function, `ufshcd_check_errors()`, the scheduled state, `ufshcd_err_handler()` as an `async fn` that climbs the escalation ladder (`Recovery::Linux`) or takes one step and returns the next `Escalation` (`Recovery::Manual`) (DL NAC quirk check, LINERESET power-mode check and restore, `ufshcd_abort_all()` → `ufshcd_try_to_abort_task()` with QUERY TASK / ABORT TASK / clear, `ufshcd_reset_and_restore()` with `Retries::host_reset` attempts and the saved-error restore, `Retries::err_handler` rounds), completions and dropped requests delivered to a caller callback | `eh.rs` |
| `enum ufshcd_quirks`, `ufshcd_pci_tbl[]` (15 rows: QEMU, Samsung, Intel CNL/EHL/LKF/ADL/MTL, AMD) with each variant's decisions (quirks, NOP OUT timeout, MCQ register layout, MAC, LCC), `ufs_fixups[]` with `ufshcd_fixup_dev_quirks()` matching | `quirks.rs` |
| Shared platform hooks on every enable, link attempt, mode change and explicit Hibern8 transition. Symmetric link limits, clock attributes, peer activation timing and idle timer | `platform.rs`, `ctrl.rs` |
| Exclusive dirty-LU flush, automatic BKOPS and WriteBooster retention, START STOP UNIT, runtime Sleep/Hibern8, PowerDown/link-off and cold recovery | `pm.rs` |
| QUniPro v2–v4 revision fields, gated clocks, host and device reset, interconnect votes, reference clock control, AHIT and frequency scaling. QMP v3 calibration for series A/B with one or two lanes through HS-G3 | `qcom/` |
| SM8850: QUniPro v6 and later, QMP v4 (canoe) calibration through HS-G5, multi-queue with per-queue interrupts, shared inline-engine cores and the vendor kernel's device fixups | `qcom/`, `qcom/phy/canoe.rs`, `qcom/shared.rs` |
| Exynos GS vendor HCI, UniPro 1.8, PCS selector and PMA calibration. Connected and available lane validation, up to two lanes through HS-G4, explicit Hibern8, per-task nexus and both request-list revisions | `exynos/`, `tmf.rs` |
| Encrypted descriptor submission with externally provisioned slots. Qualcomm ICE uses standard UTRD fields, on the legacy list and on hardware queues. Exynos KDN uses extended PRDT entries. | `list.rs`, `mcq/ice.rs`, `ucd.rs`, `exynos/fmp.rs`, [`halos-qcom-ice`](../qcom-ice/README.md) |
| Query management including UFS 4 quad-word attributes, full-length descriptor validation and cancellation recovery | `ctrl.rs`, `queue.rs`, `mcq.rs` |
| Well-known units, REPORT LUNS, capacity, provisioning, checked ordinary reads and writes, exact UNMAP, cache flush, device power and RPMB | `service.rs`, `service/`, [SCSI](../../../spec/scsi/README.md), [RPMB](../../../spec/rpmb/README.md) |
| ICC selection, health, temperature, events, automatic background operations, WriteBooster, RTC and timestamp updates | `maintenance.rs`, `maintenance/`, `wire/power.rs` |
| Optional GS host-assisted collection and write-group hints | `exynos/maintenance.rs` |

### Linux files covered

* `drivers/ufs/core/ufshcd.c`: `ufshcd_hba_capabilities`, `ufshcd_get_ufs_version`,
  `ufshcd_get_intr_mask`, `ufshcd_enable_intr`/`disable_intr`, `ufshcd_hba_stop`,
  `ufshcd_hba_execute_hce`, `ufshcd_hba_enable`, `ufshcd_ready_for_uic_cmd`,
  `ufshcd_dispatch_uic_cmd`, `ufshcd_wait_for_uic_cmd`, `ufshcd_send_uic_cmd`,
  `ufshcd_add_delay_before_dme_cmd`, `ufshcd_dme_set_attr`, `ufshcd_dme_get_attr`,
  `ufshcd_uic_pwr_ctrl`, `ufshcd_uic_change_pwr_mode`, `ufshcd_uic_hibern8_enter`/`_exit`,
  `ufshcd_disable_tx_lcc`, `ufshcd_link_startup`, `ufshcd_validate_link_params`,
  `ufshcd_make_hba_operational`, `ufshcd_enable_run_stop_reg`, `ufshcd_config_intr_aggr`,
  `ufshcd_memory_alloc` (sizes, alignments), `ufshcd_host_memory_configure`,
  `ufshcd_prepare_req_desc_hdr`, `ufshcd_prepare_utp_scsi_cmd_upiu`,
  `ufshcd_prepare_utp_query_req_upiu`, `ufshcd_prepare_utp_nop_upiu`, `ufshcd_sgl_to_prdt`,
  `ufshcd_send_command`, `ufshcd_poll`, `ufshcd_transfer_rsp_status`,
  `ufshcd_scsi_cmd_status`, `ufshcd_copy_sense_data`, `ufshcd_copy_query_response`,
  `ufshcd_dev_cmd_completion`, `ufshcd_exec_dev_cmd`, `ufshcd_verify_dev_init`,
  `ufshcd_query_flag(_retry)`, `ufshcd_query_attr(_retry)`,
  `__ufshcd_query_descriptor`, `ufshcd_query_descriptor_retry`, `ufshcd_read_desc_param`,
  `ufshcd_read_string_desc`, `ufshcd_complete_dev_init`, `ufs_get_device_desc`,
  `ufshcd_device_geo_params_init`, `ufshcd_device_params_init`, `ufshcd_get_max_pwr_mode`,
  `ufshcd_dme_change_power_mode`, `ufshcd_config_pwr_mode`, `ufshcd_device_init`,
  `ufshcd_post_device_init`, `ufshcd_utrl_clear`, `ufshcd_utmrl_clear`, `ufshcd_clear_cmd`,
  `ufshcd_clear_tm_cmd`, `__ufshcd_issue_tm_cmd`, `ufshcd_issue_tm_cmd`,
  `ufshcd_try_to_abort_task`, `ufshcd_abort_all`, `ufshcd_update_uic_error`,
  `ufshcd_check_errors`, `ufshcd_schedule_eh_work`, `ufshcd_quirk_dl_nac_errors`,
  `ufshcd_is_saved_err_fatal`, `ufshcd_is_pwr_mode_restore_needed`, `ufshcd_err_handler`,
  `ufshcd_host_reset_and_restore`, `ufshcd_reset_and_restore`, `ufshcd_tmc_handler`,
  `ufs_fixups[]`, `ufshcd_fixup_dev_quirks`, `ufshcd_set_dev_pwr_mode`,
  `ufshcd_query_attr_qword`, `ufshcd_find_max_sup_active_icc_level`,
  `ufshcd_wb_probe`, `ufshcd_wb_need_flush`, `ufshcd_force_disable_wb`,
  `ufshcd_bkops_ctrl` and `ufshcd_update_rtc`.
* `drivers/ufs/core/ufs-rpmb.c` (`ufs_rpmb_route_frames`) and `ufs-hwmon.c`.
* `drivers/ufs/core/ufs-mcq.c`: `ufshcd_mcq_config_mac`, `ufshcd_mcq_queue_cfg_addr`,
  `ufshcd_get_hba_mac`, `ufshcd_mcq_get_tag`, `ufshcd_mcq_poll_cqe_lock`,
  `ufshcd_mcq_make_queues_operational`, `ufshcd_mcq_enable`, `ufshcd_mcq_sq_stop`/`_start`,
  `ufshcd_mcq_sq_cleanup`, `ufshcd_mcq_sqe_search`, `ufshcd_mcq_nullify_sqe`.
* `drivers/ufs/core/ufshcd-priv.h`: the SQ/CQ slot helpers.
* `drivers/ufs/host/ufshcd-pci.c`: `ufshcd_pci_tbl[]`, the QEMU and Intel variant
  ops (`get_hba_mac`, `mcq_config_resource`, `op_runtime_config`, `link_startup_notify`,
  the `init` quirks and NOP OUT timeouts).
* `include/ufs/{ufshci,ufs,unipro,ufshcd,ufs_quirks}.h`,
  `include/uapi/scsi/scsi_bsg_ufs.h`: every register, field, structure layout, opcode,
  IDN, result code and quirk bit used.

* Qualcomm kernel `drivers/scsi/ufs/ufs-qcom.c` and `ufs-qcom.h`,
  `ufshcd-crypto-qti.c` and `drivers/phy/qualcomm/phy-qcom-ufs.c`,
  `phy-qcom-ufs-qmp-v3.c` and their headers. Current
  `drivers/ufs/host/ufs-qcom.c` supplies the later timer definitions.
* SM8850 6.12 vendor kernel `drivers/ufs/host/ufs-qcom.c` and
  `ufs-qcom.h`, `drivers/phy/qualcomm/phy-qcom-ufs.c` and
  `phy-qcom-ufs-qmp-v4-canoe.{c,h}`.
* GS kernel modules `drivers/ufs/ufs-exynos.c`, `ufs-exynos-gs.h`,
  `ufs-vs-regs.h`, `ufs-vs-mmio.h`, `ufs-exynos-crypto.c`,
  `zuma/ufs-cal-if.c` and `zuma/ufs-cal.h`. The embedded EVT0 and EVT1
  trim tables have the same settings in the covered sequences.
  `ufs-pixel.c` and `ufs-pixel.h` define the optional protocol used by
  `pixel_ufs_prepare_command`, `manual_gc_store` and `set_gid_store`.

The boot fields follow `ufs-sysfs.c`, `ufs_qcom_query_ioctl`
and `PIXEL_ATTRIBUTE_RW` in `ufs-pixel.c`. The [UFS standalone
driver](https://xilinx-wiki.atlassian.net/wiki/spaces/A/pages/3104047144/UFS%2BStandalone%2Bdriver)
documents the distinction between device enablement, LU assignment
and activation. [U-Boot's active LU lookup](https://mail-archive.com/u-boot@lists.u-boot-project.org/msg10489.html)
illustrates the ordinary LU path. [AOSP boot control](https://android.googlesource.com/device/google/zuma/%2B/e55232fbacd5e2c46b3c41333178c679900f870a/interfaces/boot/aidl/BootControl.cpp)
uses the persistent selector independently of higher-level image policy.

## Layout and ownership

```text
src/lib.rs      crate docs: layers, ownership, concurrency, Lifecycle, kernel wiring
src/regs.rs     register map (hw::regs! map UFS, bitfield! types), MCQ blocks, version math
src/wire/       upiu.rs utrd.rs uic.rs desc.rs (pure codecs)
src/ucd.rs      UTP command descriptor pool
src/queue.rs    Tag, Tags, Completion, Outcome, the Queue trait, DevCmdSlot
src/list.rs     TransferList (legacy data path)
src/mcq.rs      HwQueue (MCQ data path)
src/tmf.rs      TaskList (task management)
src/irq.rs      IrqHandle, Irq (interrupt context)
src/ctrl.rs     Controller, Config, Timeouts, Retries, Recovery, Transport, McqQueues (async control path)
src/eh.rs       ErrorState, UicErrors, Escalation, Handled, err_handler / reset_and_restore
src/error.rs    hw::errors! vocabulary (Wait, Invalid, Unsupported, Fault), IssueError
src/quirks.rs   Quirks, Board, ufshcd_pci_tbl, DevQuirks, ufs_fixups
src/platform.rs host sequencing, link limits, resource provider and idle timer
src/supplies.rs UFS device supply votes, retention and recovery
src/qcom/       clocks, resources, QMP v3 and v4 PHYs, register maps and ICE integration
src/exynos/     vendor HCI, UniPro, embedded PCS and PMA calibration, FMP descriptors
src/proofs.rs   Kani harnesses (cfg(kani))
tests/          scenario and property tests against halos-ufs-model through halos-sim
benches/        criterion data-path benchmark against hw::NopHal + ArrayMmio
```

Values the caller owns separately, each `&mut self` on mutation, each
generic over only what it touches (`M: Mmio`, `D: DmaBuffer`; methods ask
for `B: Barrier` on the data path and `H: Hal` on the control path):

```text
Controller<M, P = Standard>    one per controller, with host and platform state, CAP/MCQCAP/VER,
  │                            ErrorState, power mode, device quirks
  ├─ enable / stop / link_startup / make_operational / bring_up         async
  ├─ uic_command / uic_pwr_ctrl / dme_get / dme_set / hibern8_*         async
  ├─ nop_out / query* / read_*_desc / read_string / complete_dev_init   async, borrow DevCmdSlot + Queue
  ├─ config_pwr_mode / get_max_pwr_mode / task_management / lu_reset    async
  ├─ irq_handle / irq_status / on_irq / force_reset                     sync
  └─ err_handler / abort_all / abort_task / reset_and_restore           async, borrow Transport + DevCmdSlot + TaskList

IrqHandle<M>                   Clone; take_irq(&self) -> Irq: reads and acks IS (not the UIC bits
                               the control path polls), reads the UIC error codes; no hal, no logs

TransferList<M, D>             legacy: UTRL + UCDs + tags 1..nutrs (tag 0: device management)
  ├─ reserve / issue / issue_upiu        fence + one UTRLDBR store        #[inline], sync
  ├─ issue_ice / issue_kdn                inline encryption metadata for an existing slot
  ├─ has_completions / completions        one UTRLDBR load per scan
  ├─ submit_dev / take_dev                the device-management request on tag 0
  └─ sense(tag) / into_buffers

HwQueue<M, D>                  MCQ: SQ + CQ + UCDs + tags base+1..base+depth (base: device management)
  ├─ reserve / issue                      fence + one SQTP store           #[inline], sync
  ├─ has_completions / completions        one CQTP load, one CQHP store per scan
  └─ make_operational / ack_cq_events / sense / submit_dev / take_dev / into_buffers

DevCmdSlot<D>                  the device-management command descriptor (Linux devman_ucd)
McqQueues<'a, M, D>            &mut [HwQueue] as one Transport for start-up and recovery
TaskList<M, D>                 UTMRL, up to 8 slots (hw::tags::TagSet<u8>)
wire::*                        pure encode/decode usable without the driver
quirks::*                      const tables + lookup functions
```

## Device services

Keep a `service::Slot` with its own DMA buffer alongside the query slot.
Pass a regular queue with a free data tag. A service waits only for its
own completion and preserves other completions for ordinary I/O. Read
`Slot::last` for the last consumed completion and decoded autosense.

* Use `report_luns` on the report LUNs W-LUN, then `read_unit_desc` and
  `probe_disk` on each normal unit. Allocate at least 260 bytes for the
  supported VPD directory. The capacity must agree with the UFS unit.
  Use `probe_io` for ordinary I/O. This requests Block Limits when
  advertised even without LBPME. `probe_disk` retains the discard-only
  path and skips VPD on a thick-provisioned LU.
  `unmap` checks media bounds, protection, limits and total block count
  before issuing one exact parameter list. A failed UNMAP may have
  changed media. Reprobe after reset or media or protection changes.
* Use `Controller::rpmb_regions` and select the region geometry from the
  RPMB W-LUN. Allocate enough DMA for the larger frame sequence. The
  owner holds exclusive access across `route_rpmb` and verification.
  It supplies fresh challenges and authenticated writes, then verifies
  replies with [`Plan::verify`](../../../spec/rpmb/README.md) before using
  data or counters. An ambiguous write needs reconciliation.
* Before `set_power`, drain **all** queues and `flush` the relevant LUs.
  Keep the link active through the device command. Enter Hibern8 and
  sequence resources separately. Deep sleep requires a reset on resume.

`Controller::maintenance` briefly borrows the query slot, queue and
enumeration result. The caller schedules work and supplies power budgets,
wall-clock readings and persistent policy state.

* Read power and health descriptors and select the highest ICC level
  within every rail budget. Treat an unsatisfiable budget as an error.
  Use `exceptions` and `set_events` for event delivery and `temperature`
  for sensor values. `service_bkops` tracks a device's urgency threshold
  and orders automatic mode changes to avoid losing urgent notifications.
* Discover a shared or dedicated WriteBooster with `write_booster`.
  The host's `Board::write_booster` gates explicit management. Check
  buffer status, configure flags with `set_booster`, then call
  `service_booster` for wear and idle flushing decisions. Recheck
  `resize_status` after a resize request, including uncertain delivery.
* Relative RTC updates advance a caller-held baseline on acknowledgement.
  Re-establish the baseline after ambiguous delivery. Absolute RTC uses
  the UFS epoch in 2010. `set_timestamp` sends an independent quad-word
  timestamp on supported devices.
* Select `exynos::maintenance::WriteGroup` and `Collection` only for devices using the
  optional GS protocol. The owner tracks dirty writes and schedules
  collection on an idle device.

### Normal I/O and boot logical units

Use `Maintenance::probe_io(&mut slot, lun)` to discover a normal LU
before issuing block transfers. It reads the unit descriptor, refreshes
`fPowerOnWPEn` for a protection-dependent LU, checks SCSI capacity and
discovers the transfer limits. An unavailable flag or reserved protection
code stops this probe before any SCSI traffic. Hold both the device command
slot and the service slot through cancellation. Check both for pending
work and retire the affected request before reusing its memory.

`Slot::probe_io` accepts existing descriptors and a protection snapshot.
Initial Linux-compatible enumeration treats an unavailable flag as
clear. Use the live probe when the snapshot cannot establish write
access. Exclude concurrent changes to the LU configuration and flags.
Refresh the disk after changes or reset.

`Disk::plan` preflights an entire extent against capacity, write
protection, the device's Block Limits maximum transfer length and the
supplied transport limit. It returns a [SCSI transfer plan](../../../spec/scsi/README.md)
for direct queue submission. Honor the command's byte count and
direction, map and synchronize the corresponding DMA region, then
check each completion. Ordinary staged I/O is also available through
`Slot::transfer`. Pass a `service::Transfer` with the starting LBA, FUA
policy and a `Data::Read` or `Data::Write` slice. This path copies
between host memory and the slot and automatically splits at the slot,
PRDT and target limits. It works on legacy and MCQ queues. Use at least
one logical block of staging. A short read leaves that chunk's
destination untouched. `Slot::confirmed` counts complete chunks in
bytes. Errors and cancellation never trigger an automatic write retry.

For a boot-enabled device, call `Maintenance::boot_luns` after discovery.
The resulting map resolves `bBootLunEn` to an enabled normal LU with
the matching `bBootLunID`, including noncontiguous assignments. Use
`BootLuns::active` or `unit(BootId::A)` and pass its `unit_index` to
`Maintenance::probe_io`. Check the returned unit against the original
descriptor before use. `None` from discovery denotes a
disabled boot feature. A valid map can have a disabled selector.
Duplicate or missing active assignments fail discovery.

To switch the persistent selector, serialize all configuration changes,
verify and flush the intended image, then drain all queues. Pass the
expected previous selector and provisioned target to `select_boot`.
The method rediscovers the units, compares the current selector and
writes only on a change. It reads back the result. A timeout, lost
acknowledgement or cancellation can leave the new selection active.
Recover the queue, rediscover the selection and reconcile image state.
Callers retain firmware verification, rollback and image management.
The driver leaves all LU descriptors intact.

## Cancellation and recovery

A dropped future may have published a descriptor. Keep its DMA memory
and tag live. Finish a query or call `clear_device_command` with the
original queue and slot. For service data, reap completion or call
`abort_task`, then `Slot::retire` before tag reuse. A failed clear retains
the pending tag. Complete, retry cleanup or reset the host before reuse.
A successful clear alone gives no evidence that a write reached media.

MCQ cancellation first stops the submission queue and searches for an
unfetched descriptor. It nullifies the matching SQE, synchronizes it and
restarts the queue. Already fetched commands take the cleanup path.
A subsequent query discards any stale cleanup CQE before reusing its
descriptor. Cached software LUNs let aborts identify active commands
without reading command data while the device still owns it.

## Embedded hosts

Keep the controller's input clocks and host power domain live while
accessing registers. Each platform stores a `Resources<Action>` provider.
It owns the external handles and completes one action at a time. A
synchronous `FnMut(Action) -> ufs::Result<()>` also works. An absent
optional clock is a successful provider action.

The platform records the action before every provider await and advances
its live gate prefix only after success. An error must leave the resource
unchanged or report `Resources::needs_recovery`. Implement
`Resources::recover` for an asynchronous provider with partial effects.
Restore the last committed state, including a submitted regulator change
that may still be settling, and keep ownership until recovery succeeds.
`platform().pending_resource()` reports the interrupted action even across
a second cancellation. Enable, reset, PM session transitions and shutdown
call `Controller::recover_resources` first. Use it explicitly before
other hardware access after a cancellation. Recovering the provider
alone does not restart a host, restore counters or retire command tags.

Both integrations run the common `Controller::bring_up` and recovery
path. Use the legacy `TransferList` and obtain dimensions and quirks from
`Controller::list_config`. Construct the normal `DevCmdSlot` and allocate
the task list using the controller's `nutmrs` and `quirks`. Stop new
submissions and reap outstanding commands before changing clocks or
calling `power_off`. Retire the lists or call `Transport::on_stop` before
reusing their memory. Powering on again runs the same startup sequence.

### Embedded suspend and resume

Use `pm::Session` for one explicit power cycle. Block submissions,
interrupt processing and external key changes. Retire issued tags and
release unused reservations. The session checks both lists, the two
command slots and outstanding key operations. Keep all DMA backing and
translation leases alive throughout.

```text
policy = host.maintenance(hal, dev, list, info)?.supply_policy().await?
ports = pm::Ports { host, list, dev, tasks, service, info }
cycle = pm::Session::new(ports, target, dirty_lus)?
report = cycle.suspend(hal).await?
supplies.suspend(bus, hal, policy, report).await?
    // Restore external host power and clocks before starting the host again.
supplies.activate(bus, hal).await?
cycle.resume(hal).await?
```

List each dirty normal LU once. The session issues SYNCHRONIZE CACHE
on each before the device power command. An empty list means the caller
has already synchronized all caches. Linux
[ufshcd_suspend and ufshcd_resume](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/scsi/ufs/ufshcd.c)
define the PM levels and retention rules.

* `Target::Sleep` requests level 3. Pass the current `Background` to
  allow urgent work, and a discovered `WriteBooster` when managing the
  buffer. Enable Hibern8 flushing first. The session uses
  `FLUSH_THRESHOLD` and disables an exhausted buffer. If either service
  needs time, the link still enters Hibern8 but the device remains active
  at level 1. Keep VCC on when `report.keep_vcc()`, then schedule a wake
  to recheck. `Target::SLEEP` temporarily disables BKOPS and skips buffer
  checks for systems without a flush requirement.
* During retained sleep keep the controller, PHY register context, key
  state and mappings powered. QUniPro disables the lane clocks and
  device reference, optionally collapses the analogue PHY and releases
  the bandwidth vote. Resume restores the vote, PHY, device reference
  and lane clocks before link exit. Exynos runs the
  PMA Hibern8 calibration and clock-stop sequence. A device that entered
  Sleep gets an explicit Active command on wake. The session restores the
  original automatic BKOPS flag and urgent-event mask.
* `Target::PowerDown` requests level 5. The session stops HCE, shuts
  down platform resources and retires the lists. Only a successful
  suspend permits removing external power and clocks. Restore them
  before resume. A cold start rereads descriptors, repeats calibration
  and restores the host's secure providers. If `cycle.restarted()`,
  restore volatile feature settings and reprogram managed ICE keys before
  I/O. KDN restoration requires the secure service to retain its keys.
  On loss of secure state call `invalidate_kdn` and reprovision.

Inspect `cycle.phase()` on error or cancellation. Keep resources live.
With no pending commands, retry suspend in Prepare or Park, or call
resume to abandon the request. Resume can continue in Unpark or Restore. Use
`cycle.recover(hal)` for a pending descriptor or Phase::Reset. It
confirms HCE stopped before reclaiming commands and starting the host
again. An interrupted device power command may have put the device
to sleep. Recovery issues link startup twice on hosts without
`PERFORM_LINK_STARTUP_ONCE` and never replays START STOP UNIT.
A failed suspend needs a fresh cycle with the original dirty LU
set. After removal, isolate the DMA master externally before reclamation.

### Device supplies

Use `supplies::Supplies` with [regulator consumers](../../../subsys/regulator/README.md)
for VCC, VCCQ and VCCQ2 in that order. Pass `None` for both the request
and the consumer on an unmanaged rail. Use separate slots even when
two requests share a physical supply. Specify the active voltage range
and load per rail, the I/O standby loads and the device delays.
`Timeouts::for_host` adds the slow VCC ramp delay when required.
`Io::new` uses the Linux 1 mA standby load. Set `idle_ua` explicitly
when using different provider constraints.

* Before cold device initialization call `activate` or adopt verified
  boot contributions. After discovery, `Config::icc_limits` converts
  the active loads to `Maintenance::set_active_icc` budgets. Supply
  capacities explicitly for fixed or unrated rails. Changing ICC is
  optional and requires a separate command.
* Query `Maintenance::supply_policy` on the awake device. It rereads
  `fPowerOnWPEn`. If set, it checks enabled unit descriptors, including
  boot LUs, against `bNumberLU`. A missing or ambiguous answer blocks a
  full withdrawal. Use `Policy::retain_io` to choose retention without
  a verified result. Recheck after a change of medium, flags, unit
  configuration or device initialization. No query here writes a flag.
* Apply the PM report after a successful suspend. Background work holds
  all active votes. Sleep and power-on protection retain the I/O rails
  at standby loads after VCC removal. A verified unprotected PowerDown
  releases all three contributions. Resume from retention restores I/O
  loads before VCC. Keep the platform's shared physical supplies and
  reset sequencing consistent with the requested retention.
* If `pending()`, quiesce the transport and call `prepare_recovery`
  before restoring interrupted regulator controllers. A controller
  restore can itself re-enable VCC. Then call `recover` with the same
  consumers and clocks. A partial group rolls back. An already committed
  group completes its settling delay. Check `state()` before retry or
  wake. Keep I/O blocked throughout.

The ordering follows Linux `ufshcd_setup_vreg`, `ufshcd_vreg_set_lpm` and
`ufshcd_vreg_set_hpm` in the
[downstream core](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/scsi/ufs/ufshcd.c)
and the
[upstream core](https://github.com/torvalds/linux/blob/master/drivers/ufs/core/ufshcd.c).

### Qualcomm QUniPro

Supply `qcom::Config::qmp_v3(rates, limits)` with the actual core and
UniPro clock rates in Hz, wired lane count, maximum gear and M-PHY
series. `Controller::new_qcom` reads the host revision from the HCI
window and takes an independent QMP register handle. The provider
implements reset lines, PHY supplies, reference and symbol clocks,
clock-rate changes and bandwidth votes. Set `reference_hz` when the
device's `bRefClkFreq` needs programming. `idle` selects the hardware
Auto-Hibern8 interval when supported. An unexpected UHES or UHXS
schedules fatal link recovery.

For a paired interconnect provider, build a sorted
`interconnect::Table<qcom::Speed, 2>` from the supported bandwidth
vectors. Each row contains host-to-memory and CPU-to-host requests
in that order. A caller can vote for `Speed::Max` before acquiring
the host clocks. Handle `Action::Bandwidth(mode)` by passing
`qcom::bandwidth(table, mode)?` to `interconnect::Path::request`.
An absent operating point fails before a vote. Shutdown withdraws
both slots. `tests/fabric.rs` uses [Holi GCC](../../clock/qcom-cc/README.md)
for core, UniPro and PHY clocks and [NoC](../../interconnect/qcom-icc/README.md)
for the pair. It drives the external reset via
[TLMM](../../platform/qcom-tlmm/README.md) and votes for device and PHY
supplies through [RPM regulators](../../power/qcom-rpm-regulator/README.md).
`Gate::supply` returns QMP v3 analogue, PLL and reference pad constraints
for caller-selected loads. The test shares one LDO between two consumers,
checks its active mode and withdraws both requests at shutdown. It also
cancels an analogue rail ramp and a TX clock release, repairs a lost
RPM acknowledgement and reverses an interrupted power transition.
Keep the committed votes until recovery completes and
restore them before returning an error from the provider. See Linux
[ufs-qcom.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/scsi/ufs/ufs-qcom.c)
for the mode keys and vote sequence.

Select the QMP v3 analogue policy after attach or with an active link,
before creating a PM session. The default `qcom::RuntimePhy::Retain`
keeps the PHY powered. Two opt-in modes follow the
[host clock callbacks](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/scsi/ufs/ufs-qcom.c#L2014-L2082),
[PHY regulator and clock sequence](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/phy/qualcomm/phy-qcom-ufs.c#L625-L704)
and [QMP power control](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/phy/qualcomm/phy-qcom-ufs-qmp-v3.c#L129-L149).

* Use `host.set_runtime_phy(qcom::RuntimePhy::Collapse)?` when
  `Gate::Pad` is absent or represents the PHY's local `vddp-ref-clk`.
  With the link in Hibern8, the driver clears `POWER_DOWN_CONTROL`,
  confirms the write and releases the pad, reference clocks, interface,
  PLL and analogue supply. On wake the analogue supply comes up first.
  Power control must read back as enabled before restoring the PLL.
* Use `host.set_runtime_phy(qcom::RuntimePhy::CollapseKeepPad)?` for a
  host-side `qcom,vddp-ref-clk` vote. Linux
  [retains it through Hibern8](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/scsi/ufs/ufs-qcom.c#L1164-L1213).
  A shared regulator needs independent PLL and pad votes. In
  `tests/fabric.rs` the PLL withdraws its load and the pad holds the
  LDO at 1.2 V in low-power mode. PowerDown releases both.

Both options require retained calibration, HCE, PHY register access
and ICE state when present. They apply only to explicit runtime sleep. Automatic Hibern8
and rate scaling leave the analogue block on. Wake uses the existing
[PCS-ready bound](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/phy/qualcomm/phy-qcom-ufs-qmp-v3.c#L190-L204)
as an extra guard before enabling the symbol clocks. It does not pulse
reset or start SERDES again. The model simulates a fresh lock delay.
If PCS cannot relock, retry resume or supply full power and use
`cycle.recover(hal)` in Unpark for a cold restart. Preserve DMA
allocations and any independent host votes until recovery completes.

`scale_clocks` holds the link in Hibern8. Both rates must move in the
same direction and `Action::Rates` must commit them together. Following
[ufs_qcom_clk_scale_notify](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/scsi/ufs/ufs-qcom.c#L3083-L3121),
upshifts program timers first. Downshifts update them after the
provider call. If the provider loses a reply, `needs_recovery` must
report the uncertainty. The driver reconciles the clocks before
writing counters or waking the link.

After cancellation or failed compensation, continue to exclude
submissions. If `platform().rate_pending()`, retry `scale_clocks`
with the intended rates or pass `platform().rates()` to restore the
previous point. Both keep the original Hibern8 interval until the
rates and counters agree. Direct Hibern8 exit is blocked. Use
`reset_and_restore` for an interrupted UIC timer command or an
ambiguous hibernation transition. `tests/fabric.rs` cancels a GCC
ramp and `tests/qcom/scale.rs` covers lost replies, interruption of
the repair itself and shutdown while a vote is pending.

Use `Controller::new_qcom_with_ice` only with an explicitly supplied,
powered [ICE engine](../qcom-ice/README.md) and working secure provider.
This opt-in path tests CAP.CS, reads host capabilities, runs engine BIST,
checks HCE.CGE and requests slot restoration after each host reset.
The base Qualcomm source flags systems lacking the crypto interface.
The extended path follows the separate QTI crypto implementation.
`issue_ice` checks the slot, supported data unit, byte count and full
64-bit DUN range. Drain affected I/O and force recovery on a nonzero
ICE stream error from the independent interrupt handle.

For a [hardware key manager](../../security/qcom-hwkm) use the host's
`platform().profile()` when attaching the storage slave. Start it with
the powered engine. Drain the list before `update_ice`. An install uses
the provider's checked opaque `Wrapped` handle. This selects managed
checks for exact slot and data-unit size. After cancellation or failure,
recover the provider then explicitly install or evict the
`ice_pending` slot. A host reset discards managed acknowledgements.
Re-establish bindings before issuing encrypted I/O. The caller handles
master and slave clocks, access policy, key lifetime and revocation.

### SM8850

Extended here rather than in a new crate, because host and PHY keep the
programming model and change offsets, trims, supplies and reset order.
`phy::Generation` holds that table. The Holi rows and tests are unchanged.

1. Map the host from `ufs_mem` through `mcq_sqd` (0x2_3000 bytes) as one
   window, the PHY (0x2000) and the ICE window as two more.
2. `qcom::sm8850_limits(&host, 2)` reads the fastest gear of the host and
   the boot loader's record of the device. A UFS 4 device gets HS-G5, an
   older or unrecorded one HS-G4, both at series B.
3. `qcom::Config::sm8850(rates, limits)` selects QMP v4, the queue
   registers and the core division of the phone's device tree. Both
   clocks run at 100 or 403 MHz.
4. The provider gets `Generation::supplies()` in order, with the voltages
   of `Gate::supply_canoe`. The host reset now spans PHY power-up, and
   the device reset spans both.
5. Select `RuntimePhy::CollapseKeepPad`, since the pad supply is a
   host-side vote. The PHY power domain must retain its registers.
6. For encryption attach an engine with
   [`Config::WRAPPED`](../qcom-ice/README.md#wrapped-keys), and change
   keys through `McqQueues::update_ice`. The slot table is shared, so
   every queue must be drained for a change.
7. Use `outstanding_queues` on the shared interrupt line, or give each
   queue its own vector with `enable_queue_interrupts` after bring-up.

The caller drains the hardware queues before clock scaling, Hibern8 and
power-off. The legacy doorbell shows outstanding work to the driver, the
queue registers do not.

### Exynos GS

Use `exynos::Config::embedded(mclk, reference, limits, fixed_prdt)`
with the MCLK rate in Hz, 26 or 38.4 MHz reference, local PHY limits
and the actual host's descriptor revision. Pass the standard UFSHCI
window and `exynos::Windows { hci, unipro, pma }` to
`Controller::new_exynos`. Give `TaskList::new_exynos` another handle to
the vendor HCI window for nexus selection. The provider controls PHY
isolation and system-controller coherence. The driver handles host
software reset, device reset, clock stops, link training, per-lane
calibration and power-mode transitions. A missing CAL_DONE stops startup.

Limit each DMA segment to 4096 bytes. Select `DescriptorMode::Kdn`
only if the provider can configure and verify the FMP and KDN and
restore slots from the security processor. This format uses 128-byte
entries, including for cleartext commands. `issue_kdn` requires one
4096-byte segment per data unit and emits the per-entry big-endian IV.
The non-KDN format uses 16-byte entries. The controller rejects lists
whose stride or length units disagree with the chosen configuration.

For the GS interface, compose `exynos::fmp::Provider` from the
[`gsa::kdn::Service`](../../../subsys/gsa/src/kdn.rs) implementation,
its HAL, a `smccc::Monitor`, the HSI2 `syscon::Syscon` and the usual
power and coherence provider. The [mailbox](../../security/google-gsa/README.md)
uses a dedicated DMA area. `ConfigureKdn` selects software per-file
derivation and PRDT IVs, verifies master mode and descriptor type,
then sets FMP descriptor type 3 and initializes the SMU. A power cycle
uses the SMU resume call. Each HCE restores retained firmware slots.
A malformed status or failed call stops startup. A cancelled or timed-out
mode or slot-restore request retains its exchange. The next host recovery
waits for the reply before allowing isolation or retry. Keep the mailbox
and its mappings live through that recovery. An independent slot update
uses its own completion rules below.

When IOCC shares HSI2 with KDN, pass `exynos::Iocc::new(reg, mask, enabled)`
to `Provider::with_iocc` after validating the platform field. The
provider performs a masked write and verifies it before secure setup.
On a recoverable failure it attempts to restore the previous bits.
The external provider now only handles PHY isolation. Keep the host
offline after an error until isolation and reconfiguration succeed.
Noncoherent operation clears the selected bits. See
[exynos_ufs_config_externals](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/ufs/ufs-exynos.c).

`tests/gs.rs` combines the [CMU](../../clock/exynos-cmu/README.md)
gate and MCLK readback with an [internal domain vote](../../clock/gs-dvfs/README.md)
and [PMU isolation](../../platform/exynos-pmu/README.md). It verifies
recovery after a partial IOCC update, then trains the link with the
measured rate and runs SCSI I/O over the KDN descriptor layout.
Retain the clock and domain votes through `power_off`.

Borrow `Controller::fmp_provider().keys()` between host operations.
Keep the mailbox awake and its DMA domain active when installing or
evicting. `TransferList::invalidate_kdn` selects managed mode with an
empty slot map. The first `update_kdn` also selects this mode. Drain
before updates. Only successfully programmed slots can be submitted in
managed mode. A failed or cancelled update blocks all data dispatch.
Consume any late KDN reply and explicitly install or evict the same
slot before proceeding. An external secure reset requires stopping the
host, resetting the service, calling `Provider::after_secure_reset`,
invalidating managed slots and restoring their keys on the next start.
The caller supplies wrapped values and the policy for their lifetime.
No raw storage keys enter the driver.

Linux `ufs-exynos-crypto.c`, `ufs-pixel-crypto.c`, `gsa_kdn.h`
and `exynos-smc.h` specify this interface. The platform WASI example
connects the real mailbox transport and host through independent models.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| whole crate | T0 | `#![no_std]`, `#![forbid(unsafe_code)]`, clippy pedantic clean with `-D warnings`, builds for `wasm32-unknown-unknown` and `x86_64-unknown-none` (and aarch64 bare metal in `boot-qemu`) |
| `wire::upiu` | T1, T3 | 4 proptests (header, query, task management, command round trips) + 4 unit tests; Kani: `upiu_header_roundtrip`, `query_and_task_roundtrip` |
| `wire::utrd` | T1, T3 | 4 proptests (request header, UTRD, PRDT rules against a model, CQE) + 4 unit tests; Kani: `request_header_roundtrip`, `utrd_roundtrip`, `prdt_entry_spec`, `cqe_roundtrip` |
| `wire::uic` | T1, T3 | 3 proptests + 1 unit test; Kani: `uic_packing` |
| `wire::desc` | T1, T3 | 5 proptests (device/unit/geometry/string round trips, parsers total on arbitrary bytes) + 4 unit tests; Kani: `descriptor_parsers_total` |
| `regs` | T1, T3 | 4 unit tests (masks equal Linux's literal values, the `hw::regs!` map names and orders rows); Kani: `cap_and_version` |
| `ucd` | T1, T3 | 2 unit tests; Kani: `ucd_size_bounds`, `ucd_index_of_is_exact`, `ucd_index_of_inverts` |
| `queue` (outcome, tag sets) | T1, T3 | 2 unit tests; Kani: `outcome_follows_linux`, `tag_set_iterates_members`; tag reservation is `hw::tags::TagSet` (Kani-proved in `hw`) |
| `irq` (classification) | T3 | Kani: `irq_classification` (error bits, control-path bits, all-ones) |
| `mcq::cqe_index` | T3 | Kani: `cqe_task_tag_in_range` |
| `eh` (UIC flags, record, escalation) | T1, T2, T3 | 3 unit tests, 15 fault scenarios (incl. `Recovery::Manual` stopping before a reset); Kani: `uic_error_flags`, `error_plan` |
| `list`, `mcq`, `tmf`, `ctrl` | T2 | 44 scenario tests against `halos-ufs-model` (15 bring-up incl. the `Send` check, 14 I/O incl. MCQ and a dedicated device-management queue, 15 faults) and 2 property tests (random write/read batches through the legacy list and three MCQ queues against a shadow disk) |
| `probe` audits | T2 | `tests/audit.rs`: `probe::audit::fences` and `audit::sync` clean against `regs::UFS` over legacy and MCQ bring-up, a block written and read back, a descriptor read, an LU reset (legacy) and stop; `probe::fault::Removal::after(k)` (`probe::Faulty`) for every `k` over attach, bring-up and device services including live protection probes and retention policy (713 accesses legacy, 861 MCQ) ends in `Error::Gone` (or `Ok` only when no read was lost), with a hang guard (`sim::Sim::run_within`), never a panic |
| Platform fields, timing, power-mode limits and KDN PRDT | T1, T3 | Fifteen properties in `tests/prop_platform.rs`, ten Kani proofs for idle fields, activation, limits, bandwidth keys, IOCC, clock fields, reset intervals, adaptation, nexus bits and PRDT encoding |
| QUniPro and Exynos GS | T2 | 21 Qualcomm and 12 Exynos controller scenarios including retries, partial power changes, calibration faults, clock-rate rollback, malformed metadata, provider failures and slot restoration |
| SM8850 | T1, T2 | `tests/canoe.rs`: HS-G5 on two queues, reset order, HS-G4 fallback, one lane on the legacy doorbell, core division, vectors, device fixups, scaling, power cycles, partial supplies, pairing checks, wrapped keys, `Send`, and removal at every register access with fence and sync audits. Model-only |
| Platform DMA and removal | T2 | Five audits covering plaintext, ICE and KDN, task management, reset, shutdown, fences and cache sync. Shared removal faults cover startup, services, QMP collapse, sleep and cold resume across 1975 accesses on QUniPro with ICE and 1659 on Exynos with KDN. |
| Service and cancellation | T2, T3 | Seventeen device service and four cancellation cases on legacy and MCQ. Kani checks command identity, RPMB region geometry, ordinary I/O authorization and staging bounds. |
| Maintenance | T1, T2, T3 | Thirteen management cases plus the Exynos collection scenario. Kani checks boot selection, ICC units, RTC intervals, quad-word placement, idle flushing and write-group eligibility. |
| Embedded PM | T1, T2, T3 | Dirty LU sets and retention proofs, fourteen dedicated scenarios, analogue collapse, interrupted power transitions, provider failures, real GCC and NoC voting, CMU, ACPM DVFS and PMU power cycling. |
| Device supplies | T1, T2, T3 | Twelve cases covering protection, missing indices, current budgets, optional slots, ordering, interrupted RPM requests and delays. Proofs cover write protection and the retention policy. |
| Secure KDN | T1, T2, T3 | Nine integration cases over GSA, SMCCC and HSI2, including late mode replies and interrupted restores. Proofs cover the mode fields and interrupted slot replacement. |
| QEMU | — | `ufs_legacy_roundtrip` and `ufs_mcq_roundtrip` pass against QEMU 11.1 `-device ufs` (UFSHCI 4.1) with `ufs-lu` |

There are 239 tests and 44 Kani harnesses. This includes 49 unit
tests, 162 scenarios, ten audit tests and eighteen additional properties.
The platform suites also run under Miri with four proptest cases,
excluding the exhaustive removal sweeps. Use
`PROPTEST_DISABLE_FAILURE_PERSISTENCE=1` and forward it and
`PROPTEST_CASES` via `-Zmiri-env-forward` to run proptest in isolation.

The single-lane test in `tests/mapped.rs` uses a 32-bit QUniPro
controller with every DMA allocation above 4 GiB. A live SMMU v500
maps the rings, task list, command descriptors and payloads. The test
checks an active boot read, a split transfer with managed HWKM keyslots,
64-bit data unit numbers and all translations through retained sleep and teardown.
`ufs_platform_wasm_demo` verifies a synthetic 12 KiB image on each
host, selects a simulated boot LU and resumes from retained sleep. The example uses only RAM disks.

Failure scenarios include `HCE` never setting, link
startup failing (recovered after retries, and exhausted), `fDeviceInit`
stuck, controller vanished, query response codes (`INVALID_IDN` not
retried), a NOP OUT never answered (timeout, `UTRLCLR`, tag reusable),
failed hibernate (link broken → fatal → reset), non-fatal UIC errors (NL,
TL), lane-only PA errors (ignored), LINERESET with and without a power mode
change, controller and system bus fatal errors with requests in flight
(reset, requeue, data intact), held requests aborted through QUERY TASK /
ABORT TASK / `UTRLCLR` and through MCQ SQ cleanup, resets that keep failing
(`Error` state, saved errors restored), OCS errors, CHECK CONDITION, UNIT
ATTENTION after link startup.

### Audit findings (cohesion pass 4)

The driver includes fixes for failures identified in the original `probe` audit and removal sweep.

* **MCQ CQ zeroing not fenced before the queue is enabled.**
  `HwQueue::make_operational` zeroed and synced the CQ, then wrote
  `CQIE`/`CQATTR`/`SQATTR` (enable) with no `Fence::DmaWrite` between:
  on a weakly ordered host the controller could post into a CQ whose
  zeroes were not yet visible. Linux gets the order from `writel()`
  (`ufshcd_mcq_make_queues_operational()`). It now takes a `Barrier` and
  fences (so does `Transport::on_operational`, and
  `Controller::make_operational` needs `H: Barrier`).
* **A removal during a device-management command was a timeout.** The
  command never completes, `exec_dev_cmd` cleared it and returned
  `Timeout`; the clear's all-ones `UTRLDBR`/`SQRTS` read already said
  `Gone`. NOP OUT retries stop at `Gone`. A failed SQ stop retains
  the device management tag to protect the descriptor from premature
  reuse.
* **All-ones UIC results read as device faults.** `ARG2` of all ones
  became `Fault::Uic { result: 0xff }`, and an all-ones `HCS` after a
  power mode change `Fault::PowerMode { upmcrs: 7 }`; both are `Gone`
  now (an all-ones `ARG3` is checked against `HCS`).
* **Bring-up succeeded with the device gone.** Linux tolerates a failed
  `fPowerOnWPEn` read and a failed `ufshcd_get_max_pwr_mode()`; the
  driver did too, so a removal there returned `Ok` with defaults. Those
  two still tolerate errors, but not `Gone`.

## Control futures

The main control futures are `Send` over `NopHal`, `HostDma`, the
`Sync` test register handles and synchronous resource providers.
The platform tests check this alongside the original PCI tests. A
custom async resource provider can change the size and `Send` bounds.
These sizes were measured on x86_64 in debug builds.

| Future | Bytes |
|--------|-------|
| `Controller::bring_up` (legacy list, including platform hosts) | 1616 |
| `Controller::bring_up` (MCQ) | 1848 |
| `Controller::err_handler` | 2032 |
| IOCC and KDN `Coherent` / `ConfigureKdn` / `RestoreSlots` with the GSA mailbox | 488 / 488 / 488 |
| `TransferList::update_kdn` with the GSA mailbox | 496 |
| QUniPro `scale_clocks` | 936 |
| QUniPro and Exynos `power_off` | 584 |
| `Controller::read_descriptor` | 824 |
| `Controller::task_management` | 744 |
| `Slot::probe_disk` / `Slot::probe_io` | 696 / 696 |
| `Slot::route_rpmb` | 632 |
| `Slot::transfer` | 648 |
| `Maintenance::boot_luns` / `select_boot` | 1240 / 1360 |
| `Controller::rpmb_regions` | 1128 |
| `Maintenance::set_active_icc` / `write_booster` | 1160 / 1208 |
| `Maintenance::supply_policy` / `probe_io` | 1168 / 1304 |
| `Supplies::activate` / `suspend` / `recover` with RPM regulators | 1864 / 1888 / 1728 |
| `Maintenance::service_bkops` | 976 |
| `Maintenance::update_rtc` / `set_timestamp` | 896 / 656 |

## Performance

These historical results predate the platform integrations and
cohesion pass 4. The new paths have no measured timings.

`cargo bench -p halos-ufs` (criterion, release, `NopHal` + `ArrayMmio` +
`HostDma`; the fake controller's writes are inside the measured loop):

| Benchmark | Time |
|-----------|------|
| `build_command_upiu` (READ (10) COMMAND UPIU) | 8.3 ns |
| `legacy_issue_complete_4k_read` (reserve, UPIU, response clear, 1 PRDT entry, UTRD, fence, doorbell; fake completion; one `UTRLDBR` load, OCS + 16-byte response read, outcome, release) | 19.6 ns |
| `mcq_issue_complete_4k_read` (same through an SQ/CQ pair: SQE, `SQTP`; CQE, `CQTP`/`CQHP`) | 27.9 ns |
| `poll_idle_legacy` (request in flight, nothing done) | 0.45 ns |
| `poll_idle_mcq` | 1.2 ns |

## Integrating

The sequence a kernel runs is in the crate docs ("Wiring it into a
kernel"). Points that matter:

* Every retry count is `Config.retries` (`Retries::LINUX` holds Linux's
  `QUERY_REQ_RETRIES`, `NOP_OUT_RETRIES`, `DME_LINKSTARTUP_RETRIES`, ...),
  every bound `Config.timeouts` (`hw::Bound`s); every wait reports
  `Event::Waited` to a caller whose `Diag` wants events, so the driver logs
  no timeouts of its own.
* Allocate the UTRL and UTMRL 1 KiB aligned, the command descriptors 128
  bytes aligned, MCQ SQs and CQs 1 KiB aligned. Sizes come from
  `ListConfig`, `McqConfig`, `utmrl_bytes` and `DevCmdSlot::BYTES` (128-byte
  aligned, for the device-management slot).
* The first tag of each list/queue is the device-management tag;
  `reserve()` never returns it. Give MCQ queues disjoint tag ranges
  (`mcq_queue_config(id, base, depth, ..)`), at most 64 tags each.
* The interrupt handler calls `IrqHandle::take_irq()` (sync, no `hal`, no
  logging; it acknowledges everything but `UCCS`/`UPMS`/`UHES`/`UHXS`,
  which the control path polls and acknowledges itself), drains
  completions, and hands the `Irq` to the control task; when
  `Controller::on_irq(irq)` returns true, run `Controller::err_handler`.
  With `Config.recovery = Recovery::Manual` each call takes one step of
  the ladder and returns the next (`Handled::next`): abort, then (if that
  fails) reset.
* Device-management requests (NOP OUT, queries) live in a `DevCmdSlot`.
  The async query methods borrow the slot and the queue for the whole
  query (up to 1.5 s per attempt); an embedder that must keep issuing I/O
  on that queue meanwhile drives `Queue::submit_dev` / `take_dev` itself,
  each of which borrows the queue for one call.
* After bring-up the device reports UNIT ATTENTION (29h/00h) once, as
  QEMU's does; the caller's SCSI layer (or a TEST UNIT READY loop, see the
  QEMU scenario) consumes it.

* `complete_dev_init`'s `fDeviceInit` poll (a query per look) runs under
  `hw::wait::Paced` (cohesion pass 4): it reports one `Event::Waited`
  (`Wait::DeviceInit`), still maps a timeout to `Fault::DeviceInitPending`,
  and stops at once on `Gone` (`bringup.rs` `stuck_fdeviceinit_is_reported`).

## Known gaps

* The device-management completion is observed through the queue that
  carries it (`UTRLDBR` and the UTRD's OCS in legacy mode, a CQ in MCQ
  mode), so the async queries borrow that queue. A dedicated MCQ queue
  for device management needs no driver support: create queue 0 with
  depth 1 (only the reserved tag) and pass it as the query queue (and
  first in `McqQueues`); `mcq_dedicated_device_management_queue` does
  this. It is not the default because Linux dropped it: 6.3–6.12 had
  `hba->dev_cmd_queue = &hba->uhq[0]`, current Linux (7.4) issues device
  commands on the reserved tag of a shared queue, as this driver does.
  The transfer list's and each queue's UCD pool still has an (unused)
  entry for the reserved tag.
* No interrupt aggregation, automatic system PM policy, HPB, early boot W-LUN (0xb0) transfers,
  BSG passthrough. MCQ ESI is implemented for QUniPro only. The caller owns authentication and key
  management. Advanced RPMB is unsupported. Outcomes expose exception bits for the caller.
* SM8850 omits the shared-ICE workaround around `vdd_hba` collapse that
  the vendor driver applies to hosts 5.0 and 6.0, the board tuning tables
  of `ufs_qcom_parse_*`, QoS and thermal policy, and the test bus. The
  caller sets the retention flags of the host's memories in its clock
  controller. SM8750 (host 6 with another QMP v4 table) has no row.
* The Exynos integration and Holi use the legacy doorbell. Only QUniPro has
  automatic Hibern8, optional QMP analogue collapse and live rate scaling.
  Runtime removal of the HCI or ICE power domain is unsupported.
  The Exynos embedded
  sequence uses explicit Hibern8 and a fixed MCLK. Removable UFS cards,
  other PHY families, eye scans and debug/test modes are outside scope.
* The caller controls platform clocks, supplies, pins, interconnect and
  secure service handles. Firmware owns actual derivation and
  cryptography. The models exercise metadata and use
  plaintext RAM disks. Vendor register sequences have model coverage
  only. Hardware validation remains open.
* Aggregated query reads (4 KiB response area) are not issued; every
  descriptor fits the 512-byte response area.
* Intel DSM device reset, LKF/MTL tuning and low-power device policy
  are outside scope. The platform hooks apply their own PA timing and
  activation fixups. Other advertised quirks may require caller policy.
* `ufshcd_eh_timed_out()` (per-command SCSI timeouts) is the caller's:
  `Timeouts::io` is Linux's SCSI default, the caller calls `abort_task` or
  `force_reset` + `err_handler`.
* The model supports multiple normal units, device power, report LUNs
  boot LU assignments, Block Limits and legacy RPMB regions. It uses volatile media, scripted descriptor
  values and an optional test-only authenticator. It does not model
  flash wear, actual collection latency, physical current or retention.
