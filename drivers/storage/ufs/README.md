# pure-ufs

A pure, verified, `no_std` UFS host controller driver (UFSHCI 3.1 and
4.x). It is the hardware knowledge of Linux `drivers/ufs/core/ufshcd.c`,
`ufs-mcq.c` and the PCI glue `drivers/ufs/host/ufshcd-pci.c` (register map,
UIC/DME sequences, list and queue programming, UPIU formats, timeouts,
quirk tables, the error handler's policy) expressed as state machines over
plain data, with every effect on the world behind a trait the caller
implements. No allocation, no locks, no atomics, no `unsafe`. SCSI CDBs and
sense data come from the shared `pure-scsi` crate.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`;
the same code drives the model under `wasmtime`
(`drivers/storage/ufs/model/examples/ufs_wasm_demo.rs`) and QEMU's `-device ufs`
on bare-metal aarch64 (`harness/boot-qemu`, scenarios `ufs_legacy_roundtrip`
and `ufs_mcq_roundtrip`).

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
  `ufs_fixups[]`, `ufshcd_fixup_dev_quirks`.
* `drivers/ufs/core/ufs-mcq.c`: `ufshcd_mcq_config_mac`, `ufshcd_mcq_queue_cfg_addr`,
  `ufshcd_get_hba_mac`, `ufshcd_mcq_get_tag`, `ufshcd_mcq_poll_cqe_lock`,
  `ufshcd_mcq_make_queues_operational`, `ufshcd_mcq_enable`, `ufshcd_mcq_sq_stop`/`_start`,
  `ufshcd_mcq_sq_cleanup`, `ufshcd_mcq_nullify_sqe` (the command type).
* `drivers/ufs/core/ufshcd-priv.h`: the SQ/CQ slot helpers.
* `drivers/ufs/host/ufshcd-pci.c`: `ufshcd_pci_tbl[]`, the QEMU and Intel variant
  ops (`get_hba_mac`, `mcq_config_resource`, `op_runtime_config`, `link_startup_notify`,
  the `init` quirks and NOP OUT timeouts).
* `include/ufs/{ufshci,ufs,unipro,ufshcd,ufs_quirks}.h`,
  `include/uapi/scsi/scsi_bsg_ufs.h`: every register, field, structure layout, opcode,
  IDN, result code and quirk bit used.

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
src/proofs.rs   Kani harnesses (cfg(kani))
tests/          scenario and property tests against pure-ufs-model through pure-sim
benches/        criterion data-path benchmark against hw::NopHal + ArrayMmio
```

Values the caller owns separately, each `&mut self` on mutation, each
generic over only what it touches (`M: Mmio`, `D: DmaBuffer`; methods ask
for `B: Barrier` on the data path and `H: Hal` on the control path):

```text
Controller<M: Mmio>            one per controller: BAR handle, CAP/MCQCAP/VER, State, LinkState,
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

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| whole crate | T0 | `#![no_std]`, `#![forbid(unsafe_code)]`, clippy pedantic clean with `-D warnings`, builds for `wasm32-unknown-unknown` and `x86_64-unknown-none` (and aarch64 bare metal in `boot-qemu`) |
| `wire::upiu` | T1, T3 | 4 proptests (header, query, task management, command round trips) + 4 unit tests; Kani: `upiu_header_roundtrip`, `query_and_task_roundtrip` |
| `wire::utrd` | T1, T3 | 4 proptests (request header, UTRD, PRDT rules against a model, CQE) + 4 unit tests; Kani: `request_header_roundtrip`, `utrd_roundtrip`, `prdt_entry_spec`, `cqe_roundtrip` |
| `wire::uic` | T1, T3 | 3 proptests + 1 unit test; Kani: `uic_packing` |
| `wire::desc` | T1, T3 | 5 proptests (device/unit/geometry/string round trips, parsers total on arbitrary bytes) + 4 unit tests; Kani: `descriptor_parsers_total` |
| `regs` | T1, T3 | 4 unit tests (masks equal Linux's literal values, the `hw::regs!` map names and orders rows); Kani: `cap_and_version` |
| `ucd` | T1, T3 | 2 unit tests; Kani: `ucd_size_bounds`, `ucd_index_of_inverts` |
| `queue` (outcome, tag sets) | T1, T3 | 2 unit tests; Kani: `outcome_follows_linux`, `tag_set_iterates_members`; tag reservation is `hw::tags::TagSet` (Kani-proved in `hw`) |
| `irq` (classification) | T3 | Kani: `irq_classification` (error bits, control-path bits, all-ones) |
| `mcq::cqe_index` | T3 | Kani: `cqe_task_tag_in_range` |
| `eh` (UIC flags, record, escalation) | T1, T2, T3 | 3 unit tests, 15 fault scenarios (incl. `Recovery::Manual` stopping before a reset); Kani: `uic_error_flags`, `error_plan` |
| `list`, `mcq`, `tmf`, `ctrl` | T2 | 44 scenario tests against `pure-ufs-model` (15 bring-up incl. the `Send` check, 14 I/O incl. MCQ and a dedicated device-management queue, 15 faults) and 2 property tests (random write/read batches through the legacy list and three MCQ queues against a shadow disk) |
| `probe` audits | T2 | `tests/audit.rs`: `probe::audit::fences` and `audit::sync` clean against `regs::UFS` over legacy and MCQ bring-up, a block written and read back, a descriptor read, an LU reset (legacy) and stop; `probe::fault::Removal::after(k)` (`probe::Faulty`) for every `k` over attach + bring-up (334 accesses legacy, 374 MCQ) ends in `Error::Gone` (or `Ok` only when no read was lost), with a hang guard (`sim::Sim::run_within`), never a panic |
| QEMU | — | `ufs_legacy_roundtrip` and `ufs_mcq_roundtrip` pass against QEMU 11.1 `-device ufs` (UFSHCI 4.1) with `ufs-lu` |

Totals: 92 tests (42 unit incl. 16 proptests, 44 scenario, 4 `probe`
audit and removal sweep, 2 property scenario), 17 Kani harnesses (`scripts/kani.sh -p ufs`; the slowest,
`ucd_index_of_inverts`, takes about 45 s, everything else under 12 s). Miri: the library unit
tests (`PROPTEST_CASES=4 MIRIFLAGS=-Zmiri-disable-isolation miri test -p
pure-ufs --lib`; isolation must be off for proptest's failure
persistence).

Fault injection covered by the scenarios: `HCE` never setting, link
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

The `probe` audit and the removal sweep found, and the driver now fixes:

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
  `Gone`. Now `Gone`. MCQ: a failed SQ stop also left the device
  management tag marked busy, so a retry got `TagBusy`; the queue now
  forgets it whatever the outcome, and NOP OUT retries stop at `Gone`.
* **All-ones UIC results read as device faults.** `ARG2` of all ones
  became `Fault::Uic { result: 0xff }`, and an all-ones `HCS` after a
  power mode change `Fault::PowerMode { upmcrs: 7 }`; both are `Gone`
  now (an all-ones `ARG3` is checked against `HCS`).
* **Bring-up succeeded with the device gone.** Linux tolerates a failed
  `fPowerOnWPEn` read and a failed `ufshcd_get_max_pwr_mode()`; the
  driver did too, so a removal there returned `Ok` with defaults. Those
  two still tolerate errors, but not `Gone`.

## Control futures

Every control future is `Send` when the caller's `M`, `D` and `H` are
(`tests/bringup.rs` `control_futures_are_send`, with a `Sync` BAR as
`hal-baremetal::VolatileMmio` is). Sizes on x86_64 (debug), for an
embedder that pins them in a static:

| Future | Bytes |
|--------|-------|
| `Controller::bring_up` (legacy list) | 1800 |
| `Controller::bring_up` (MCQ) | 2024 |
| `Controller::err_handler` | 2208 |
| `Controller::read_descriptor` | 1152 |
| `Controller::task_management` | 744 |

## Performance

These numbers predate cohesion pass 4 (not re-run; the data path did not
change in that pass beyond a fence in queue programming).

`cargo bench -p pure-ufs` (criterion, release, `NopHal` + `ArrayMmio` +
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
* No interrupt aggregation (PCI hosts do not set `UFSHCD_CAP_INTR_AGGR`),
  no auto-hibernate programming (`AHIT`) and so no auto-hibernate error
  handling, no clock gating/scaling, no runtime or system PM (device power
  modes via START STOP UNIT, link-off levels), no WriteBooster, no HPB, no
  RTC/timestamp attribute updates, no `bActiveICCLevel` selection from the
  power descriptor, no exception event handling (the outcome reports the
  exception bit), no crypto (inline encryption), no RPMB, no BSG
  passthrough, no MCQ ESI (event-specific interrupts).
* Aggregated query reads (4 KiB response area) are not issued; every
  descriptor fits the 512-byte response area.
* The vendor `vops` with real hardware effects (Intel DSM device reset,
  LKF/MTL power-change tuning, PA_TACTIVATE/HIBERN8TIME device quirks) are
  recorded as quirk flags but not applied; `ufs_fixups[]` quirks other than
  the DL NAC recovery do not change behaviour yet.
* `ufshcd_eh_timed_out()` (per-command SCSI timeouts) is the caller's:
  `Timeouts::io` is Linux's SCSI default, the caller calls `abort_task` or
  `force_reset` + `err_handler`.
* The model emulates one LU (LU0, a `pure-scsi-model` target) and the
  well-known LUs only in the device descriptor counts.
