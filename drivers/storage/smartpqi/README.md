# halos-smartpqi

A pure, verified, `no_std` driver for Microchip (Adaptec, Microsemi,
PMC-Sierra) SmartRAID and SmartHBA controllers that speak PQI, the PCIe
Queuing Interface: the hardware knowledge of Linux
`drivers/scsi/smartpqi/` (the SIS handshake into PQI mode, the admin queue
pair, operational inbound and outbound queues, RAID path and AIO path IUs,
BMIC/CISS discovery, the event queue, the configuration table and its
heartbeat, the LUN reset ladder) as state machines over plain data, with
every effect behind a trait the caller implements. No allocation, no
locks, no atomics, no `unsafe`. SCSI CDBs, status and sense come from
`halos-scsi`.

The crate builds for `wasm32-unknown-unknown` and the bare targets; the
same code drives the model under `wasmtime`
(`model/examples/smartpqi_wasm_demo.rs`). QEMU emulates no PQI controller,
so the test tier is the model (lane D of `docs/wave-9.md`).

## Scope

| Implemented | Where |
|-------------|-------|
| `struct pqi_ctrl_registers` (SIS doorbells, interrupt mask, driver scratch, product id, firmware status, shutdown reason, mailboxes) and `struct pqi_device_registers` at `0x4000` as a `hw::regs!` map (`PQI`); `SisStatus`, `SisDoorbell`, `AdminQueueParams`, `DeviceReset`; every SIS and PQI constant; `enum pqi_ctrl_shutdown_reason` | `regs.rs` |
| `pqi_pci_id_table[]`: device `0x028f` of `PCI_VENDOR_ID_ADAPTEC2` under its 275 subsystem rows (extracted from Linux) and the wildcard row, with `disable_device_id_wildcards` | `quirks.rs` |
| SIS: adapter properties and their checks, PQI capabilities, `struct sis_base_struct` | `wire/sis.rs` |
| General admin IUs (report device capability, create/delete IQ and OQ, change IQ property) and responses; `struct pqi_device_capability` with `pqi_validate_device_capability()`; `pqi_calculate_queue_resources()` and `pqi_calculate_io_resources()` | `wire/admin.rs` |
| RAID path and AIO path requests (the AIO path's inverted direction kept), `pqi_build_sg_list()` (spanning elements, chaining exactly when Linux does), task management request/response, REPORT/SET VENDOR EVENT CONFIG with `pqi_configure_events()`'s routing, event responses and acknowledgements, VENDOR GENERAL config table update, the 16-byte response shape | `wire/iu.rs` |
| `struct pqi_raid_error_info` / `pqi_aio_error_info` and `pqi_process_raid_io_error()` / `pqi_process_aio_io_error()` / `pqi_process_raid_io_error_synchronous()` as pure decisions (host byte, residual, the `LU_FAILURE` offline rule, AIO path disabled) | `wire/error_info.rs` |
| CISS addressing (`scsi3addr`, `MASKED_DEVICE`, `CISS_GET_DRIVE_NUMBER`), `pqi_build_raid_path_request()`'s CDBs (INQUIRY, REPORT LOGICAL/PHYSICAL LUNS, GET RAID MAP, BMIC read/write/flush), REPORT LUNS lists in extended formats 2 and 4, `pqi_update_scsi_devices()`'s filter with `pqi_assign_bus_target_lun()`, BMIC IDENTIFY CONTROLLER / PHYSICAL DEVICE, SENSE SUBSYSTEM INFORMATION | `wire/bmic.rs` |
| `struct pqi_config_table` and its sections, firmware feature bitmaps (`pqi_firmware_features[]` as a `flags!` set) | `wire/config_table.rs` |
| Inbound (producer) and outbound (consumer) queue machinery with the posting rule (`pqi_start_io()`, `pqi_num_elements_free()`), the controller and queue-group memory layouts | `queue.rs` |
| `pqi_force_sis_mode()` / `pqi_revert_to_sis_mode()`, `sis_wait_for_ctrl_ready()`, `sis_send_sync_cmd()`, `sis_set_doorbell_bit()`, `sis_init_base_struct_addr()`, `pqi_wait_for_pqi_mode_ready()`, `pqi_save_ctrl_mode()`, `pqi_create_admin_queues()`, admin requests, `pqi_create_event_queue()`, `pqi_create_queue_group()` (and DELETE), synchronous requests with `pqi_check_ctrl_health()`, `pqi_process_config_table()` + `pqi_process_firmware_features()`, `pqi_change_irq_mode()` (INTx/MSI-X), `pqi_configure_events()`, discovery, `pqi_process_event_intr()` + `pqi_event_worker()`'s acknowledgements, `pqi_heartbeat_timer_handler()`, `pqi_take_ctrl_offline()` + `sis_shutdown_ctrl()`, `pqi_device_reset()` / `pqi_lun_reset_with_retries()` / `pqi_device_wait_for_pending_io()`, `pqi_eh_abort_handler()`, `pqi_reset()`, `pqi_flush_cache()`, `pqi_shutdown()`; the `soft_reset` path of `reset_devices` | `ctrl.rs` |
| A queue group's data path: slots (`hw::TagSet<u64>`), `pqi_raid_submit_io()` / `pqi_aio_submit_io()` with chain buffers, `pqi_process_io_intr()` with its three protocol checks (producer out of range, invalid and unmatched request id, unexpected IU), the error buffer, state/`from_parts` | `io.rs` |

### Linux files covered

* `drivers/scsi/smartpqi/smartpqi_sis.c`: all of it except the kdump
  firmware triage and controller logging waits.
* `drivers/scsi/smartpqi/smartpqi_init.c`: `pqi_ctrl_init()` and every
  function it calls up to SCSI registration (the operational queue,
  admin, SIS, configuration table, event and heartbeat code), the I/O
  submission and completion path (without RAID bypass), error
  processing, LUN reset and abort, offline handling, shutdown, the PCI
  id table, `pqi_verify_structures()` (as offset tests).
* `drivers/scsi/smartpqi/smartpqi.h`: every register, IU, structure and
  constant used.

## Layout and ownership

```text
src/lib.rs      crate docs: layers, ownership, concurrency, Lifecycle, kernel wiring
src/regs.rs     PQI register map, SIS/PQI fields and constants
src/quirks.rs   pqi_pci_id_table as data
src/wire/       SIS, admin, operational IUs, error elements, BMIC/CISS, config table (pure codecs)
src/queue.rs    inbound/outbound queue machinery, memory layouts
src/ctrl.rs     Controller: SIS, PQI mode, queues, control channel, events, heartbeat, recovery
src/io.rs       IoQueue (one queue group), ErrorBuffer
src/error.rs    the hw::errors! table
src/proofs.rs   Kani harnesses
model/          halos-smartpqi-model (SIS + PQI firmware, scsi-model volumes and drives)
```

* `Controller<M, D>` (control context) owns the register handle and its
  memory (`CONTROLLER_MEMORY`, 4.4 KiB): the admin queue pair, the SIS
  base struct, a **control queue group** of its own (one inbound queue of
  8 elements, one outbound queue, request ids `0..CONTROL_IDS`) and the
  event queue. All synchronous requests, LUN reset TMFs and event
  acknowledgements go on the control group, so the control path never
  touches a data queue's memory.
* `IoQueue<M, D>` (data context) is one queue group: RAID and AIO inbound
  queues, its outbound queue on one MSI-X vector, a chain buffer and a
  16-byte record (CISS address, LUN, path, length) per slot, all in its
  own memory; request ids `first_id..first_id + slots`. `state()` (indices,
  outstanding slots, the created ids and index registers) with
  `into_buffer()` moves it; `from_parts` rebuilds it without touching
  memory or registers.
* `ErrorBuffer<E>`: the firmware writes failed commands' details into it
  by request id; every context reads it through `&`.
* `IrqHandle<M>` (irq context): register handle and interrupt mode.

Decisions recorded here because Linux does it differently:

* **A control queue group instead of sharing group 0.** Linux posts its
  synchronous requests on group 0's RAID queue under that queue's
  spinlock. Here the controller creates its own group (IQ id 1, OQ id 2;
  data groups get IQ ids from 2 and OQ ids from 3, the event queue is OQ
  1), which costs one IQ and one OQ of the firmware's budget
  (`QueueResources::max_data_groups` accounts for it).
* **Bounds where Linux waits forever.** A synchronous request, a LUN
  reset's TMF and the inbound drain before it wait without limit in Linux
  (checking the firmware every 10 s); here they are bounded by
  `Timeouts::request` (180 s), `lun_reset` (180 s) and `inbound_drain`
  (60 s), with the same 10 s health check. A timed-out control request
  keeps its id until a late answer frees it.
* **Firmware features requested.** Linux requests every row of its table;
  `Config::features` defaults to that minus online firmware activation,
  the soft reset handshake and controller logging, whose host side is not
  implemented (requesting them would invite events and handshakes the
  driver cannot answer). OFA events that arrive anyway are reported and
  left unacknowledged.
* **REPORT LUNS in one command.** Linux reads the header, allocates, and
  re-reads until the list stops growing; with a caller buffer the command
  asks for the whole buffer at once and `LunList::truncated` says when it
  was too small.
* **Inbound queue full is `Invalid::Busy`.** Linux parks the request on a
  software list and retries on the next interrupt; the data path here
  never queues, so the caller retries (Linux's IQ holds exactly one
  maximal IU plus one, so this is the common back-pressure signal under
  load).
* **The configuration table is walked in place** (Linux copies it out of
  the BAR and trusts every `next_section_offset`); the walk stops outside
  the table and after 16 sections.
* **`take_offline` returns `Gone`** when the status reads all ones (it
  still enters the offline state), and the heartbeat treats an all-ones
  counter with an all-ones status as a departed device.
* **Per-slot records live in queue memory** (host-private, synced like
  the rest), so the queue's movable state stays indices only.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::sis`, `wire::admin` | T3 | Kani: `queue_resources_within_caps`, `io_resources_bounds`; proptests: admin requests round-trip, base struct round-trips, queue resources within caps; Linux's numbers for a 1152-byte IU (10 IQ, 19 OQ elements, 68 SGs per IU) |
| `wire::iu` | T3 | Kani: `sg_list_shape`, `events_are_routed`; proptests: the SG list against a loop-for-loop transcription of `pqi_build_sg_list()`, chunked IUs equal at any chunk size and decode back, AIO head round trip, event routing; offsets against `pqi_verify_structures()` |
| `wire::error_info` | T3 | Kani: `aio_outcome_rules`; proptests: residual never exceeds the command, headers round-trip; unit tests of every Linux rule |
| `wire::bmic`, `wire::config_table` | T3 | Kani: `bus_target_lun_assignment`, `config_table_walk_is_bounded`; proptests: lists never read past the buffer, the walk terminates in bounds on any bytes; CDB bytes against Linux's builder |
| `queue` (index math, posting, layouts) | T3 | Kani: `free_elements_are_the_gap`, `advance_in_range`, `posting_never_overwrites_unconsumed_elements`, `group_layout_disjoint`, `chain_buffers_are_end_to_end`, `records_are_end_to_end`, `align_up_rounds`; proptest of `pqi_num_elements_free()` against a count and of the layout; unit tests of spanning, wrapping and a bad consumer index |
| `io` (submit, completions, state) | T3 | Kani: `queue_state_round_trips`; model scenarios on both paths, spanned and chained lists up to 100 segments, CHECK CONDITION sense, underflow residuals, AIO path disabled and retried, slot exhaustion with the OQ throttling the firmware, each protocol violation, mid-I/O `from_parts`, per-vector interrupts; proptest of random READ/WRITE (10/16) over random segment splits on both paths against a shadow disk; 40 bursts wrapping every ring |
| `ctrl` (SIS, PQI mode, queues, control channel, events, heartbeat, recovery) | T2/T3 | Kani: `heartbeat_and_reset_bound`; model scenarios: full bring-up with feature negotiation, discovery in formats 2 and 4, a controller left in PQI mode reverted, the kdump soft reset, not a PQI controller, firmware never up, panic at handoff, SIS and admin failures, a refused capability, a failed feature update, a second queue group and its deletion, events and acknowledgements, an event producer out of range, heartbeat lockup (Linux and manual), INTx/MSI-X, shutdown, revert and bring-up again, LUN reset aborting hung commands, abort, rejected resets retried then failed, wrong LUN not retried, manual recovery, panic and hang under a synchronous request, reset while offline, device gone; probe fence and sync audits clean over bring-up + discovery + I/O on both paths + chained lists + sense + events + LUN reset + shutdown (also RAID-only, and over a revert from PQI mode); the surprise-removal sweep at every register access of bring-up (160) ends `Gone` or `Ok` with no lost reads |
| whole crate | T0/T1 | `forbid(unsafe_code)`, clippy pedantic clean, builds for wasm32 and the bare targets; the model demo runs under wasmtime; Miri clean over the lib tests (`MIRIFLAGS=-Zmiri-disable-isolation`, `PROPTEST_CASES=8`) |

Counts: 33 unit tests (lib) + 2 (model), 49 integration tests (audit 5,
bringup 20, faults 9, io 13, prop_io 2), 16 Kani harnesses
(`scripts/kani.sh -p smartpqi`, all verified).

## Control future sizes

Measured with `NopHal`, `ZeroMmio` and `HostDma<Vec<u8>>` on x86_64
(`tests/audit.rs`, `control_futures_are_send`; all `Send`):

| Future | Bytes |
|--------|-------|
| `handoff` | 1048 |
| `enter_pqi_mode` | 1064 |
| `report_device_capability` | 464 |
| `create_control_queues` | 488 |
| `create_queue_group` | 552 |
| `process_config_table` | 480 |
| `start` | 792 |
| `enable_events` | 512 |
| `report_luns` | 608 |
| `acknowledge_events` | 416 |
| `reset_lun` | 992 |
| `shutdown` | 896 |
| `revert_to_sis` | 864 |

## Performance

A command is a 64-byte head built on the stack and copied, element by
element, into the inbound queue (one 128-byte element for up to three
descriptors), a 16-byte record, one `sync_for_device` per element, one
fence and one producer index store; a completion is one producer load, a
fence, a 16-byte response and the 16-byte record, and one consumer store
per scan. Error elements are read only for commands that failed.
`benches/datapath.rs` (`encode_raid_read`, `submit_complete_4k_read`,
`poll_idle`) compiles in the gate; no numbers were measured for this
README.

## Integrating

See the crate docs' "Wiring it into a kernel". Memory: `CONTROLLER_MEMORY`
for the controller, `ErrorBuffer` of `n × 276` bytes (`n` at most the
firmware's outstanding requests; every request id below it), and
`Geometry::layout(slots, chain_sgs).bytes()` per queue group, all 64-byte
aligned; PQI takes 64-bit addresses everywhere. `Config::window` is the
mapped BAR length; index registers the firmware places outside it are
refused. Give each queue group its own vector and a disjoint id block
starting at or above `CONTROL_IDS`; reap vector 0's queue and call
`Controller::on_irq` for the events. Call `Controller::heartbeat` when the
`Heartbeat::Alive { next }` it returned is due, with the sum of the queues'
`progress()`; when a queue reports a `fault()`, `take_offline` with it and
`abandon` every queue.

## Known gaps

* **RAID bypass** (`pqi_raid_bypass_submit_scsi_cmd()`, the RAID map and
  its RAID 0/1/5/6/10 arithmetic, `pqi_get_raid_map()`,
  `pqi_get_advanced_raid_bypass_config()`, write streams): logical volume
  I/O always takes the RAID path. The bypass write features are still
  negotiated, as Linux does, but never used.
* **Online firmware activation, the soft reset handshake, controller
  logging and kdump triage** (`pqi_ofa_*`, `pqi_process_soft_reset()`,
  host memory buffers, `sis_wait_for_fw_triage_completion()`): not
  requested from the firmware; OFA events are reported, not acknowledged.
* No suspend/resume (`pqi_ctrl_init_resume()`), no SAS transport
  (`smartpqi_sas_transport.c`, SMP pass-through), no ioctls, no host
  wellness writes (driver version, time), no per-device INQUIRY VPD
  decoding (volume status, RAID level, bypass status pages).
* Device-list diffing (`pqi_update_device_list()`) is the caller's: the
  driver returns the devices Linux would expose; rescans after events are
  the caller's to schedule (`Timeouts::event_rescan`).
* No QEMU device: the model is the integration test.
