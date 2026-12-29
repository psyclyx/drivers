# halos-mpt3sas

A pure, verified, `no_std` driver for LSI/Broadcom MPT Fusion SAS 2.0 and
3.0 host bus adapters (SAS2004/2008 through SAS3816/3916; MPI 2.0, 2.5
and 2.6): the hardware knowledge of Linux `drivers/scsi/mpt3sas/` (the
IOC state machine, the doorbell handshake, message unit and diagnostic
resets, IOC Init with its request/reply pools, the request and reply
descriptor queues, MPI and IEEE scatter gather lists, configuration pages,
SAS topology events, task management and the reset ladder) as state
machines over plain data, with every effect behind a trait the caller
implements. No allocation, no locks, no atomics, no `unsafe`. SCSI CDBs,
LUNs and status come from `halos-scsi`.

The crate builds for `wasm32-unknown-unknown` and the bare targets; the
same code drives the model under `wasmtime`
(`model/examples/mpt3sas_wasm_demo.rs`). There is no QEMU scenario: see
[Why no QEMU scenario](#why-no-qemu-scenario).

## Scope

| Implemented | Where |
|-------------|-------|
| `MPI2_SYSTEM_INTERFACE_REGS` as a `hw::regs!` map (`MPI2`) with the supplemental reply post host index bank; the doorbell (state, `USED`, data/fault code), `HostDiagnostic`, `HostInterruptStatus`/`Mask`, `ReplyPostHostIndex` fields; IOC states; the write-sequence keys | `regs.rs` |
| `mpt3sas_pci_table[]` with `_scsih_determine_hba_mpi_version()` and `_scsih_probe()`'s per-id flags (`is_warpdrive`, `is_mcpu_endpoint`, `is_gen35_ioc`, `is_aero_ioc`, `combined_reply_queue` by revision, the invalid/tampered Aero and Sea ids Linux rejects, the ATTO row) | `quirks.rs` |
| Request descriptors (SCSI IO, fast path, high priority, default), reply descriptors (success, address, unused), IOC Init and the MPI/IEEE element formats come from `halos-mpi2` (shared with MegaRAID Fusion); IOC Facts, Port Facts; SCSI IO request header, error reply and `_scsih_io_done()`'s decision; task management request/reply; MPI simple/chain and IEEE simple/chain SGLs laid out exactly as `_base_build_sg_scmd()`/`_ieee()` lay them out, and a walker that reads them back; config request/reply, IOC Page 8, SAS IO Unit Page 0, SAS Device Page 0 with `_config_request()`'s sanity checks; Event Notification, Event Ack, Port Enable, the event reply, SAS topology change lists with `_scsih_sas_topology_change_event()`'s decisions as `DeviceChange`s, discovery events, Linux's event masks | `wire/` |
| `_base_allocate_memory_pools()`'s arithmetic: request/reply frame sizes, chain segment size, frame and chain capacities, reply free and reply post queue depths (with the IOC's cap), SMID partitioning, the two buffers' layout, ring indices, the (supplemental) reply post host index register and value, 4 GiB windows | `queue.rs` |
| `MessageUnit`: reply free queue and reply post queues prepared for IOC Init and handed over; `scsih_qcmd()` + `_base_put_smid_scsi_io()` (SCSI IO frame, SGL, chains, sense buffer, fenced 64-bit descriptor); `_base_process_reply_queue()` over any of up to 32 MSI-X queues (success and address replies, reply frames returned to the free queue, descriptors marked unused, host index written); internal request slots with `_base_put_smid_default()`/`_hi_priority()`; `_base_async_event()`'s automatic Event Ack; sense buffers; outstanding commands per target/LUN; state/`from_parts` | `io.rs` |
| `mpt3sas_base_make_ioc_ready()` (RESET waited out; READY; doorbell in use, FAULT, COREDUMP → diagnostic reset; OPERATIONAL → message unit reset when `EVENT_REPLAY`, else diagnostic reset), `_base_send_ioc_reset()`, `_base_diag_reset()` (unlock sequence, `RESET_ADAPTER`, HCB restart, `HOLD_IOC_RESET`, lock, READY), `_base_handshake_req_reply_wait()` word by word, `_base_wait_for_iocstate()`, `_base_get_ioc_facts()`, `_base_get_port_facts()`, `_base_send_ioc_init()` with the retry after a reset, `_base_make_ioc_operational()`, `_base_event_notification()`, `_config_request()` and three page readers, `_base_send_port_enable()`, `mpt3sas_scsih_issue_tm()` + `scsih_tm_post_processing()`, the SCSI error handler ladder (`scsih_abort` → `scsih_dev_reset` → `scsih_target_reset` → `scsih_host_reset`) as `Recovery` + `Escalation`, `mpt3sas_base_hard_reset_handler()`, `mpt3sas_base_free_resources()`, interrupt mask/unmask, the watchdog's health look | `ctrl.rs` |

### Linux files covered

* `drivers/scsi/mpt3sas/mpt3sas_base.c`: `mpt3sas_base_get_iocstate`,
  `_base_wait_on_iocstate`, `_base_wait_for_doorbell_int`,
  `_base_spin_on_doorbell_int`, `_base_wait_for_doorbell_ack`,
  `_base_wait_for_doorbell_not_used`, `_base_send_ioc_reset`,
  `_base_handshake_req_reply_wait`, `_base_get_port_facts`,
  `_base_wait_for_iocstate`, `_base_get_ioc_facts`, `_base_send_ioc_init`,
  `_base_send_port_enable`, `_base_unmask_events`,
  `_base_event_notification`, `mpt3sas_base_unlock_and_get_host_diagnostic`,
  `mpt3sas_base_lock_host_diagnostic`, `_base_diag_reset`,
  `mpt3sas_base_make_ioc_ready`, `_base_make_ioc_operational`,
  `mpt3sas_base_free_resources`, `mpt3sas_base_attach` (event masks, SGL
  builder choice), `mpt3sas_base_hard_reset_handler`,
  `_base_allocate_memory_pools` (sizes), `mpt3sas_base_mask_interrupts`,
  `mpt3sas_base_unmask_interrupts`, `_base_process_reply_queue`,
  `_base_async_event`, `_base_put_smid_{scsi_io,fast_path,hi_priority,default}`,
  `_base_writeq`, `_base_build_zero_len_sge{,_ieee}`,
  `_base_add_sg_single_{64,ieee}`, `_base_build_sg_scmd{,_ieee}`,
  `_base_readl_aero`, `_base_readl_ext_retry`, `mpt3sas_base_map_resources`
  (supplemental reply post host index registers), `_base_fault_reset_work`
  (the health look).
* `drivers/scsi/mpt3sas/mpt3sas_scsih.c`: `mpt3sas_pci_table`,
  `_scsih_determine_hba_mpi_version`, `_scsih_probe` (per-id flags),
  `scsih_qcmd` (request build), `_scsih_io_done`, `mpt3sas_scsih_issue_tm`,
  `scsih_tm_post_processing`, `scsih_abort`, `scsih_dev_reset`,
  `scsih_target_reset`, `scsih_host_reset`,
  `_scsih_sas_topology_change_event`, `_scsih_add_device` (the device page
  checks), `_scsih_is_end_device`.
* `drivers/scsi/mpt3sas/mpt3sas_config.c`: `_config_request`,
  `mpt3sas_config_get_ioc_pg8`, `mpt3sas_config_get_sas_iounit_pg0`,
  `mpt3sas_config_get_sas_device_pg0`.
* `drivers/scsi/mpt3sas/mpi/mpi2.h`, `mpi2_ioc.h`, `mpi2_init.h`,
  `mpi2_cnfg.h`, `mpi2_sas.h`: every register, state, flag, function,
  status and structure layout used.

## Layout and ownership

```text
src/lib.rs      crate docs: layers, ownership, concurrency, Lifecycle, kernel wiring
src/regs.rs     MPI2 register map, Doorbell, HostDiagnostic, interrupt fields, IocState
src/quirks.rs   mpt3sas_pci_table as data: MpiVersion, Quirks, Board
src/wire/       IOC Facts/Port Facts, SCSI IO + TM, SGL layout, config pages, events
src/queue.rs    Geometry: SMIDs, depths, buffer layout, ring indices (pure)
src/io.rs       MessageUnit: the message unit's host memory, data path, reply scans
src/ctrl.rs     Controller: state machine, handshake, resets, IOC Init, requests, recovery
src/error.rs    the hw::errors! table
src/proofs.rs   Kani harnesses
model/          halos-mpt3sas-model (MPI 2.x IOC + scsi-model end devices)
```

* `Controller<M>` (control context) owns the register handle, the
  lifecycle state and `Detected` (IOC Facts, IOC Page 8, resets done). It
  owns no memory: before IOC Init every message goes through the doorbell
  handshake, after it through the message unit.
* `MessageUnit<M, D>` (data context) owns two caller buffers: `requests`
  (request frames by SMID, then each SCSI IO SMID's chain segments, then
  its 96-byte sense buffer) and `replies` (reply frames, the reply free
  queue, the reply descriptor post queues one after another), a
  `TagSet<u64>` of SCSI IO SMIDs, the per-queue host indices and the
  internal slots. `state()` + `into_buffers()` move it; `from_parts`
  rebuilds it without touching memory or registers.
* `IrqHandle<M>` (irq context): the register handle; `take_irq` reads
  `HostInterruptStatus`.

Decisions recorded here because Linux does it differently:

* **The request frame pool has one owner.** The IOC finds a request at
  `SystemRequestFrameBaseAddress + SMID * request_sz`, so SCSI IO frames
  and the control path's frames are one pool. It lives in the
  `MessageUnit`; the control path borrows the unit for a request and
  hands every completion it reaps that is not its own to the caller's
  `done` (Linux dispatches through callback indices from interrupt
  context). The sync pair (`submit_message` + `Completion::Reply`) is
  there for an embedder that cannot lend the unit.
* **Fixed internal SMIDs.** One task management SMID, one control SMID
  (config, event notification, port enable: the control path runs one at
  a time) and four event-ack SMIDs, after the SCSI IO SMIDs; Linux sizes
  `hi_priority_depth` and `internal_depth` from the credits. SCSI IO
  slots are the caller's choice, at most 64 and what `RequestCredit`
  leaves; the queue depths follow Linux's formula for that many frames.
* **Replies are copied out** (128 bytes) so each reply frame goes back to
  the free queue during the scan, as Linux returns it after its callback.
* **Event acks go out from the scan**, as `_base_async_event()` sends
  them from interrupt context; when the four ack slots are busy the event
  says `ack_pending` and the caller acks it later (Linux's
  `delayed_event_ack_list`).
* **A doorbell already in use before a handshake** takes a diagnostic
  reset and one more try; Linux returns the reset's result without a
  reply.
* **RESET at handoff is waited out, then the state decides** (Linux
  waits for READY specifically and gives up after ten seconds whatever
  else it sees).
* **Control requests watch the doorbell while they wait**: a FAULT,
  COREDUMP or vanished IOC ends the wait at once instead of after the
  request's timeout (Linux's watchdog thread notices it there).
* **A task management timeout goes straight to a host reset**, as
  `mpt3sas_check_cmd_timeout()` makes Linux do. An abort succeeds when the
  command is no longer outstanding (Linux checks that the request frame's
  `DevHandle` was cleared); LUN and target resets when nothing to the LUN
  or target is.
* **A hard reset checks the facts still fit the unit**
  (`_base_check_ioc_facts_changes()` reallocates; this driver reports
  `Invalid::Geometry`) and fails every outstanding SCSI IO with
  `DID_RESET` through `done`, as `_scsih_flush_running_cmds()` does.
* **64-bit request descriptors are one store** (`write64`); atomic
  descriptors and RDPQ array mode are not used (every MPI 2.x IOC takes
  the 64-bit form and contiguous post queues).

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| descriptors, IOC Init, SGE formats (`halos-mpi2`) | T3 | in `spec/mpi2`: Kani `request_descriptor_round_trip`, `reply_descriptor_rules` (moved from here), `request_word_round_trip`, `sge_round_trip`, `ioc_init_round_trip`; proptests and layout tests against `mpi2.h` |
| `wire::sgl` | T3 | Kani: `sgl_shape_fits` (every element of a valid shape lands inside its frame or segment); proptests: build → walk round trip over random shapes (MPI/IEEE, 128/256-byte frames, 64–512-byte chain segments, 0–4 chains) and 0–60 segments, the header's `ChainOffset` names the chain element, `walk` total over garbage; unit tests of Linux's capacities and both formats' first chain |
| `wire::ioc`, `scsi_io`, `config`, `event`, `wire` | T3 | Kani: `ioc_state_round_trip` (with `TopoReason`), `unmask_one_event`; proptests: IOC/Port Facts, SCSI IO header and reply, config reply, event header round trips, parsers total; `_scsih_io_done()` decisions unit-tested arm by arm with a proptest that a clean success is always good; topology decisions (vacant, handle zero, rate changes) |
| `queue` (depths, layout, indices) | T3 | Kani: `depths_invariants`, `next_in_ring`, `post_host_index_encoding` (plain and supplemental registers), `same_window_is_sound`; proptests: Linux's depth invariants, no region overlaps and 16-byte alignment over random facts and choices |
| `regs`, `quirks` | T1 | unit tests of every offset and bit against `mpi2.h`, every table row and the version classes |
| `io` (message unit) | T2 | model scenarios in both SGL formats: chained reads/writes up to the shape's maximum, autosense, underrun residual, no-connect, a full unit, the reply post queue wrapped three times with no overflow, four MSI-X queues and a 12-vector combined reply queue completing where asked, `from_parts` mid-I/O, hot-plug add/remove with acks; proptest of random READ/WRITE (10/16) over random segment splits against a shadow disk, both formats |
| `ctrl` | T2/T3 | Kani: `escalation_climbs`; model scenarios: SAS3 and SAS2 bring-up with discovery, each `make_ready` path (READY, RESET, MUR from OPERATIONAL, FAULT, COREDUMP, stuck doorbell, HCB restart), a mute handshake, IOC Init retried after a reset, RESET that never clears, config page errors, the ladder (abort works; failing task management climbs to a host reset that fails every outstanding command and rediscovers), manual recovery, faults and removal under a control request, interrupts and health; probe fence and sync audits clean over bring-up + chained I/O + sense + hot-plug (SAS3 and SAS2) and over a recovery to a host reset (a removed descriptor fence is caught); the surprise-removal sweep at every one of the 272 register accesses of bring-up + discovery + an I/O ends `Gone` or `Ok` with no lost reads |
| whole crate | T0/T1 | `forbid(unsafe_code)`, clippy pedantic clean, builds for wasm32 and the bare targets; the model demo runs under wasmtime; Miri clean over the lib tests (`MIRIFLAGS=-Zmiri-disable-isolation`, `PROPTEST_CASES=8`) |

Counts: 43 unit tests (lib) + 3 (model), 39 integration tests (audit 5,
bringup 19, io 8, prop_io 2, recovery 5), 8 Kani harnesses
(`scripts/kani.sh -p mpt3sas`). The descriptor codecs, IOC Init, the
element formats and their tests and two harnesses moved to `halos-mpi2`
(cohesion pass 5).

### Control future sizes

Over `ZeroMmio`, `HostDma<Vec<u8>>` and `NopHal` (`tests/audit.rs`,
`control_futures_are_send`; every one is `Send`):

| Future | Bytes |
|--------|-------|
| `make_ready` | 1760 |
| `ioc_facts` | 1440 |
| `init` | 1512 |
| `event_notification` | 432 |
| `sas_device_page0` | 800 |
| `port_enable` | 416 |
| `recover` | 1808 |
| `hard_reset` | 1688 |

### Benchmarks

`benches/datapath.rs` (`encode_scsi_io`, `submit_complete_4k_read`,
`poll_idle`) compiles in every gate; it has not been run for this README.

## Why no QEMU scenario

QEMU emulates `-device mptsas1068`, an LSI SAS1068: an MPI **1.5** IOC
(device 0x0054), which Linux drives with `drivers/message/fusion/mptsas`,
not `mpt3sas` (`mpt3sas_pci_table[]` does not list it, and
`quirks::board_for` returns `None`). The two interfaces share the doorbell,
the IOC state nibble, the handshake protocol and the diagnostic reset, but
not the message unit: MPI 1.5 posts a request by writing its frame address
to the request FIFO at 0x40 and pops replies from the reply FIFO at 0x44,
with no reply descriptor post queues, no reply free queue in host memory,
no `ReplyPostHostIndex`, and different IOC Facts, IOC Init, SCSI IO and SGE
layouts. Supporting it is a second message protocol (a separate crate,
`mptsas`), not a chip row; this crate is model-only, like the Fusion half
of `megaraid-sas`.

## Integrating

```text
cfg  = Config::for_pci(PciKey::read_from(&pci))?        // None: Linux would not bind
ctrl = Controller::new(bar0, cfg)?                      // reads the doorbell only
ctrl.make_ready(hal).await?
facts = ctrl.ioc_facts(hal).await?
geo  = ctrl.geometry(Choice { slots, msix_vectors, chains })?
mu   = MessageUnit::new(ctrl.mmio_handle(), requests, replies, &geo)?   // geo.requests_bytes(), geo.replies_bytes()
ctrl.init(hal, &mut mu, epoch_ms).await?
ctrl.event_notification(hal, &mut mu, |c| q.push(c)).await?
ctrl.port_enable(hal, &mut mu, |c| q.push(c)).await?   // topology events arrive meanwhile
Event::topology().changes(): Added { handle } → ctrl.sas_device_page0(handle) → usable()? → a SCSI target
mu.submit(hal, &Request { dev_handle, lun, command, data, queue })?
for c in mu.completions(hal, queue) { Scsi(done) | Event(ev) | Reply(_) }
```

The embedder programs the MSI-X table (`hw::pci::MsixTable`) and tells
`Choice::msix_vectors` how many vectors it gave the IOC; without MSI-X
there is one reply queue on the line interrupt (or none: poll
`completions`). `Controller::health` every `Timeouts::watchdog`, and a
`hard_reset` on FAULT or COREDUMP, is Linux's fault-reset work.

## Known gaps

* No QEMU scenario (above).
* RAID (Integrated RAID volumes, `RAID_SCSI_IO_PASSTHROUGH`, IR events),
  WarpDrive direct I/O, fast path, NVMe/PCIe devices (MPI 2.6 PCIe
  topology, NVMe encapsulation, PRP SGLs), expanders (expander pages, SMP,
  the SAS transport class), enclosures and SEP, SATA passthrough, EEDP/T10
  PI, 32-byte CDBs, diag buffers and triggers, the ctl ioctl interface,
  hwmon, coredump retrieval, the periodic firmware time sync, IOC Page 1
  performance modes, high-IOPS and io_uring poll queues.
* Atomic request descriptors and RDPQ array mode are not used.
* MPI 32-bit SGEs are not built (a 64-bit DMA mask is assumed; Linux uses
  them only under a 32-bit mask).
* `is_mcpu_endpoint` switches (frames cloned into BAR0) are refused.
* At most 64 SCSI IO slots per unit, 32 reply queues, 256-byte request
  frames.
* The SAS IO unit control shutdown (`scsih_shutdown`) is not sent; `stop`
  brings the IOC to READY.
* Device-missing delays, device blocking during task management and the
  SATL workaround are the caller's.
