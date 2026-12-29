# halos-megaraid-sas

A pure, verified, `no_std` driver for LSI/Broadcom MegaRAID SAS
controllers of both command interfaces: MFI frames (xscale, ppc, gen2,
skinny) and Fusion MPT descriptors (Thunderbolt, Invader/Fury/Intruder/
Cutlass, Ventura/Crusader/Harpoon/Tomcat, Aero). The hardware knowledge
of Linux `drivers/scsi/megaraid/megaraid_sas_base.c` and
`megaraid_sas_fusion.c` (register sets, firmware state machine and
doorbells, frame and descriptor formats, IOC INIT, the polled command
protocol, the reply queues, timeouts, the reset ladders) as state
machines over plain data, with every effect behind a trait the caller
implements. One `Controller<X: Transport>` runs the shared control
sequences over either interface.
No allocation, no locks, no atomics, no `unsafe`. SCSI CDBs and sense come
from `halos-scsi`.

The crate builds for `wasm32-unknown-unknown` and the bare targets; the
same code drives the model under `wasmtime`
(`model/examples/megaraid_sas_wasm_demo.rs`) and QEMU's `-device
megasas-gen2` with a `scsi-hd` on x86_64 q35 (`harness/boot-qemu-x86`,
scenario `megaraid_sas_roundtrip`).
QEMU emulates only MFI; the Fusion interface is exercised against the
model's Fusion mode (every generation) and in the wasm demo.

## Scope

| Implemented | Where |
|-------------|-------|
| `struct megasas_register_set` as a `hw::regs!` map (`MEGASAS`), the firmware status word (state, command and SGE counts, IEEE bit, fault code), `MFI_INIT_*` doorbells, interrupt bits of every chip, `host_diag` and the diagnostic write sequence | `regs.rs` |
| `megasas_pci_table[]` with `megasas_set_adapter_type()` and the template choice of `megasas_init_fw()`; the four MFI templates (xscale, ppc, gen2, skinny) as rows of a chip table: status register, init doorbell, post encoding (`fire_cmd`), interrupt enable/disable masks, `clear_intr` decoding and acknowledgement, reset method; id-keyed quirks (`pd_list_not_supported`, `MEGASAS_ADPRESET_INPROG_SIGN`) | `quirks.rs` |
| Frame header, INIT frame + queue info, DCMD, LD I/O, pass-through and abort frames; SGE32, SGE64 and IEEE (skinny) entries; `megasas_get_frame_count()`; `megasas_build_ldio()`'s CDB parsing; `megasas_complete_cmd()`'s status decision; MFI status names | `wire/frame.rs` |
| DCMD opcodes; `megasas_ctrl_info` (the fields Linux uses, the max-sectors arithmetic), `MR_LD_TARGETID_LIST`, `MR_LD_LIST`, `MR_PD_LIST` decoders | `wire/dcmd.rs` |
| `megasas_transition_to_ready()` (handshake, boot message and OPERATIONAL → READY doorbells, one labelled wait per state), `megasas_init_fw()`'s reset-and-retry, `megasas_issue_init_mfi()`, polled commands (`megasas_issue_polled()` + `wait_and_poll()` with its fault check) as a submit/poll pair, `megasas_get_ctrl_info()`, `megasas_get_pd_list()`, `megasas_ld_list_query()` → `megasas_get_ld_list()`, cache flush, shutdown, `enable_intr`/`disable_intr`, `megaraid_sas_kill_hba()`, `megasas_adp_reset_gen2()` (gen2 and skinny), `process_fw_state_change_wq()` + `megasas_issue_pending_cmds_again()`, `megasas_wait_for_outstanding()` as `Recovery` + `Escalation` | `ctrl.rs` |
| `IrqHandle::take_irq` (`clear_intr` per chip), `Controller::on_irq` (`megasas_deplete_reply_queue()`'s state-change arm) | `ctrl.rs` |
| The data path: tags (`hw::TagSet<u64>`), `megasas_build_ldio()`/`megasas_build_dcdb()` into per-tag frame slots, fenced post, `megasas_complete_cmd_dpc()` over the reply queue with stale contexts skipped and an out-of-range producer detected, sense buffers, reissue after a reset | `io.rs` |
| The transport split: `Transport` (registers, chip row, the control path's polled frame, INIT encoding and posting) with `Mfi` and `Fusion` impls; `Queues` (reap, reset, reissue or requeue, abandon) for the reset ladder | `transport.rs` |
| Fusion registers and constants: scratch pads 1-3 (`ScratchPad1`: reply queue counts, chain size, RDPQ, sync cache / atomic, 64-bit DMA, coalescing), `MFI_RESET_ADAPTER`, the doorbell busy bit, `MPI2_WRSEQ_*` keys, `reply_post_host_index` and the 16 combined `SUP_REPLY_POST_HOST_INDEX` registers | `regs.rs` |
| `megasas_instance_template_fusion` as a chip row (status in scratch pad 0, `doorbell`, `clear_intr_fusion`, enable/disable masks, `adp_reset_fusion`); one `FusionInfo` row per generation (reply queue field, combined threshold, RAID context v1/v2, the Invader-and-later SGL/flag rules, scratch pad 2 depth, 63-bit control memory, atomic descriptors); Aero 10E0/3/4/7 refused as Linux does | `quirks.rs` |
| MegaRAID request descriptor types (SCSI I/O, FP I/O, LD I/O, NO_LOCK, MFA) over `halos-mpi2`'s descriptor word and reply descriptor rules; `MPI2_RAID_SCSI_IO_REQUEST` for `megasas_build_ldio_fusion()` (firmware path), `megasas_build_ld_nonrw_fusion()`, `megasas_build_syspd_fusion()` (fast path); RAID context v1 (`RAID_CONTEXT`: CUDA type, nseg, region lock flags, `num_sge`/`num_sge_ext`) and v2 (`RAID_CONTEXT_G35`: `nseg_type`, routing flags, 12-bit `num_sge`); `megasas_make_sgl_fusion()` IEEE SGLs with END_OF_LIST and the chain element; `build_mpt_mfi_pass_thru()`; `megasas_ioc_init_fusion()`'s `MPI2_IOC_INIT_REQUEST` (encoded by `halos-mpi2`), the RDPQ array, the MFI capabilities of the INIT frame; `megasas_configure_queue_sizes()`, `megasas_fusion_update_can_queue()`, the reply post host index encodings; `map_cmd_status()` | `wire/mpt.rs` |
| The Fusion control path in the shared controller: handoff with the doorbell busy wait, `megasas_init_fw()`'s reset-if-`MFI_RESET_ADAPTER`, `megasas_ioc_init_fusion()` (RDPQ downgrade check, sync cache, MFA post, atomic descriptor support after INIT) with `megasas_init_adapter_fusion()`'s reset-and-retry, DCMDs by MFI pass-through at the control SMID (64-bit DCMD SGEs from Ventura), `megasas_adp_reset_fusion()`, `megasas_reset_fusion()` as `Recovery` + `Escalation` (interrupts masked, drain that stops at a FAULT, outstanding commands handed back as `Outcome::Requeue`, kill when OCR is disabled or the FAULT is not resettable, up to three reset attempts), `megasas_fault_detect_work()` as `Controller::health` | `ctrl.rs` |
| The Fusion data path: `FusionQueue` per reply queue (MSI-X vector) owning a run of SMIDs placed in the request pool, chain frames and sense buffers, the reply descriptor ring; `megasas_build_and_issue_cmd_fusion()` with 64-bit or atomic descriptor posts; `complete_cmd_fusion()` with stale/foreign SMIDs skipped, descriptors written back to all ones and the (combined) host index; `FusionQueues` for IOC INIT layout and the reset ladder; `megasas_queue_command()`'s SYNCHRONIZE CACHE rule | `fusion.rs` |

### Linux files covered

* `drivers/scsi/megaraid/megaraid_sas_base.c`: `megasas_pci_table`,
  `megasas_set_adapter_type`, the `megasas_instance_template_{xscale,ppc,gen2,skinny}`
  functions (`fire_cmd`, `enable_intr`, `disable_intr`, `clear_intr`,
  `read_fw_status_reg`, `adp_reset_gen2`), `megasas_transition_to_ready`,
  `megasas_init_fw` (MFI path), `megasas_init_adapter_mfi`,
  `megasas_create_frame_pool` (sizes, alignment), `megasas_issue_init_mfi`,
  `megasas_issue_polled`, `megasas_issue_dcmd`, `megasas_set_dma_settings`,
  `megasas_get_ctrl_info`, `megasas_get_pd_list`, `megasas_get_ld_list`,
  `megasas_ld_list_query`, `megasas_get_device_list`, `megasas_get_frame_count`,
  `megasas_make_sgl{32,64,_skinny}`, `megasas_build_dcdb`, `megasas_build_ldio`,
  `megasas_cmd_type`, `megasas_build_and_issue_cmd`, `megasas_complete_cmd`
  (SCSI arms), `megasas_complete_cmd_dpc`, `megasas_deplete_reply_queue`,
  `megaraid_sas_kill_hba`, `megasas_do_ocr`, `process_fw_state_change_wq`,
  `megasas_issue_pending_cmds_again`, `megasas_wait_for_outstanding`,
  `megasas_flush_cache`, `megasas_shutdown_controller`,
  `dcmd_timeout_ocr_possible`, `megasas_set_dma_mask` (the 32-bit coherent
  mask that puts control structures below 4 GiB).
* `drivers/scsi/megaraid/megaraid_sas_fusion.c`: `wait_and_poll`,
  `megasas_adp_reset_wait_for_ready`, `megasas_check_same_4gb_region`,
  `megasas_{enable,disable,clear}_intr_fusion`,
  `megasas_write_64bit_req_desc`, `megasas_fire_cmd_fusion`,
  `megasas_fusion_update_can_queue`, `megasas_alloc_reply_fusion` and
  `megasas_alloc_rdpq_fusion` (layout rules), `megasas_alloc_cmds_fusion`
  (SMID 0 reserved), `megasas_ioc_init_fusion`,
  `megasas_configure_queue_sizes`, `megasas_init_adapter_fusion` (queue
  sizes, chain size, SGE counts, reset-and-retry of IOC INIT),
  `map_cmd_status`, `megasas_make_sgl_fusion`, `megasas_make_sgl` (IEEE
  path), `megasas_build_ldio_fusion` / `megasas_build_ld_nonrw_fusion` /
  `megasas_build_syspd_fusion` (their paths without a RAID map),
  `megasas_build_io_fusion`, `megasas_get_request_descriptor`,
  `megasas_build_and_issue_cmd_fusion`, `complete_cmd_fusion`,
  `megasas_isr_fusion`, `build_mpt_mfi_pass_thru`, `build_mpt_cmd`,
  `megasas_issue_dcmd_fusion`, `megasas_read_fw_status_reg_fusion`,
  `megasas_adp_reset_fusion`, `megasas_wait_for_outstanding_fusion`,
  `megasas_reset_reply_desc`, `megasas_reset_fusion` (the reset loop),
  `megasas_fault_detect_work`.
* `drivers/scsi/megaraid/megaraid_sas_base.c` for Fusion: the adapter
  type and template choice, `megasas_init_fw()`'s MSI-X / RDPQ /
  combined-queue reads and Fusion reset path, `megasas_set_dma_mask()`'s
  63-bit coherent mask from Ventura, `megasas_set_dma_settings()`,
  `megasas_transition_to_ready()`'s `doorbell` and busy-bit wait,
  `megaraid_sas_kill_hba()`'s Fusion doorbell, `megasas_queue_command()`'s
  SYNCHRONIZE CACHE rule, `megasas_probe_one()`'s refusal of non-secure
  Aero ids.
* `drivers/scsi/megaraid/megaraid_sas.h`, `megaraid_sas_fusion.h`: every
  register, state, flag, opcode, status and structure layout used.

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, concurrency, Lifecycle, kernel wiring
src/regs.rs       MEGASAS register map, FwStatus, FwState, HostDiag, ScratchPad1, constants
src/quirks.rs     megasas_pci_table as data; the MFI and Fusion chip rows; Fusion generation rows
src/wire/         MFI frames, SGLs, DCMD structures, MPT descriptors/frames/IOC INIT (pure codecs)
src/transport.rs  Transport (Mfi, Fusion) and Queues
src/ctrl.rs       Controller<X: Transport>: handoff, INIT, polled DCMDs, interrupts, reset, recovery
src/io.rs         IoQueue: MFI frames, sense buffers, reply queue, tags
src/fusion.rs     FusionQueue (one per reply queue), FusionQueues, FusionGeometry
src/error.rs      the hw::errors! table
src/proofs.rs     Kani harnesses
model/            halos-megaraid-sas-model (gen2 MFI and Fusion firmware + scsi-model drives)
```

* `Controller<X: Transport>` (control context) owns the transport and the
  lifecycle state. `Mfi<M, D>` is the register handle and a 256-byte
  control frame; `Fusion<M, D>` is the register handle, the request pool's
  head (SMID 0, whose address is `SystemRequestFrameBaseAddress`, and SMID
  1, the control path's pass-through frame) and a control buffer (the MFI
  frame for INIT and DCMDs, the IOC INIT request, the RDPQ array). INIT
  and every DCMD are polled, so the control path never touches the data
  path's frames. It takes the queues by argument only where Linux's
  sequence needs them: INIT gets their addresses (`IoQueue::reset`,
  `FusionQueues::reset`), and the reset ladder drains, resets and reposts
  or requeues them through `Queues`.
* `IoQueue<M, D>` (MFI data context) owns the frame pool (one 1 KiB frame
  slot and one 128-byte sense buffer per tag, up to 64 tags), the reply
  queue with its producer and consumer indices (the consumer on its own
  cache line), a `TagSet<u64>` and a register handle for the queue port.
* `FusionQueue<M, D>` (Fusion data context, one per MSI-X vector) owns up
  to 64 SMIDs: their 256-byte request frames, which the caller places in
  the pool at `FusionGeometry::frames_at(first_smid)` (the queue derives
  its SMIDs from where its frames sit and refuses any other place), a
  1 KiB chain frame and a 128-byte sense slot per SMID, the reply
  descriptor ring (`reply_q_depth` entries of 8 bytes) and its index, a
  `TagSet<u64>` and a register handle. A request descriptor names the
  reply queue its completion goes to, so each queue submits and reaps
  only its own commands: queues share nothing but the BAR.
* Every queue moves between contexts as `state()` (indices and tags only)
  with `into_buffers()`, and `from_parts` rebuilds it without touching
  memory or registers.
* `IrqHandle<M>` (irq context): register handle and chip row (MFI, and
  Fusion over INTx).

Decisions recorded here because Linux does it differently:

* **A crate `Transport` trait with two implementations.** The firmware
  state machine, doorbells, DCMDs, interrupt masks, diagnostic resets and
  the reset ladder are one protocol (`megaraid_sas_base.c`); only how a
  command reaches the firmware differs. The register-level differences
  are chip rows (`ChipInfo`, as for the four MFI templates); the command
  interface (polled frame post, INIT encoding, whether a reset reposts or
  requeues, whether a failed reset is retried) is the `Transport`.
  `Controller::new` keeps its MFI signature; `Controller::fusion` attaches
  a Fusion board; either refuses the other interface's board
  (`Invalid::Interface`).
* **One control frame instead of a pool of internal commands.** Linux
  keeps `MEGASAS_INT_CMDS` (MFI) or `MEGASAS_FUSION_INTERNAL_CMDS` +
  `MEGASAS_FUSION_IOCTL_CMDS` (Fusion) of its command pool for internal
  use; here the control path has one frame (MFI) or one SMID (Fusion), and
  `Geometry::max_slots` / `FusionGeometry::max_scsi_cmds` keep Linux's
  reservation.
* **Fusion SMIDs are owned by placement.** Linux allocates one request
  pool and indexes it by SMID; here the controller owns SMIDs 0-1 at the
  pool base and each queue owns the SMIDs whose slots its frame buffer
  covers, checked at construction.
* **At most 16 reply queues** (`fusion::MAX_REPLY_QUEUES`, one RDPQ chunk;
  Linux allows 128, one per CPU plus one). Every queue then shares its
  upper address bits as Invader and later require; contiguous (non-RDPQ)
  pools are checked to be one 4 GiB-contained run in MSI-X order.
* **Fusion LD I/O always takes the firmware path.** Linux's fast path to
  an LD's member disks needs the RAID map (`MR_DCMD_LD_MAP_GET_INFO`,
  `megaraid_sas_fp.c`); without a valid map Linux itself sets
  `fast_path_io = 0` and builds LD read/write as `LD_IO` (Invader:
  `NO_LOCK`) descriptors, which is what this driver does. System PDs go by
  the MPI2 fast path with `DevHandle 0xFFFF`, Linux's path without the
  JBOD sequence map.
* **A Fusion reset hands outstanding commands back** (`Outcome::Requeue`
  through `recover`'s callback, Linux's `DID_REQUEUE`), where MFI reposts
  them; a failed Fusion reset attempt is retried up to `Retries::ocr`.
* **Atomic descriptors are switched on by the caller after INIT**
  (`FusionQueues::set_atomic(ctrl.atomic_descriptors())`); a queue reset
  goes back to 64-bit descriptors, which every Fusion firmware takes, so a
  queue never posts atomically to firmware that has not just said it may.
* **The IOC INIT time stamp is the HAL's clock** in ms (Linux: wall clock;
  the firmware only logs it).
* **Reply queue size is the firmware's command count** on MFI, as Linux's
  `max_fw_cmds + 1`: QEMU wraps its producer at its own command count
  whatever the host says.
* **Contexts the queue does not own are skipped.** QEMU ignores
  `MFI_FRAME_DONT_POST_IN_REPLY_QUEUE` and posts the control frame's
  context (`CONTROL_CONTEXT`); Fusion firmware posts every DCMD's
  completion on reply queue 0 at the control SMID. A producer index
  outside the MFI queue marks it desynced instead of indexing out of
  range.
* **Shutdown and cache flush are polled** (Linux issues them blocked on
  the interrupt); the control path has no reply queue of its own.
* **`transition_to_ready` follows at most `Retries::fw_transitions`
  (16) state changes**, each bounded by `Timeouts::fw_state`; Linux's loop
  has no bound on the number of states.
* **Interrupts must be on for the MFI data path**, because the firmware
  (QEMU at least) advances the producer only then. A polling embedder
  calls `start` and acknowledges with `take_irq`.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::frame` (frame count, CDB parsing, SGEs, frame encode, status decision) | T3 | Kani: `frame_count_bounds`, `ld_io_10`, `ld_io_6`, `outcome_rules`; proptests: SGE round trip in all three formats, frame count against a direct model for every count, LD I/O inverts `halos-scsi`'s builders, a pass-through frame decodes back to its inputs |
| `wire::mpt` (descriptor types, RAID context v1/v2, IEEE SGL with chain, IOC INIT values, queue arithmetic, `map_cmd_status`; the MPI 2 codecs underneath are `halos-mpi2`, T3 with its own proofs) | T3 | Kani: `reply_ring_index_in_range`, `host_index_encoding`, `descriptors_roundtrip`, `sgl_split_fits`, `fusion_outcome_rules`; proptests: every segment lands in frame or chain in order with END_OF_LIST only on the last (Invader+) and the RAID context's SGE count right, for every generation and 0..=64 segments; request descriptor round trip; unit tests of each generation's LD/PD/non-RW frames against Linux's field values, IOC INIT and pass-through layouts, `fusion_can_queue` |
| `wire::dcmd` (`CtrlInfo`, LD/PD lists, `TargetSet`) | T3 | Kani: `target_set`; unit tests of every offset and Linux's size; proptest of `TargetSet` against a `BTreeSet` |
| `regs`, `quirks` (status word, scratch pad 1, chip rows, post words, interrupt decoding, generation rows) | T3 | Kani: `fw_state_roundtrip`, `fire_words` (incl. Fusion's MFA word); unit tests of offsets against the Linux struct, table rows, encodings |
| `io` (MFI reply queue index math, submit, completions) | T3 | Kani: `next_index_in_range`, `queue_state_round_trips`; proptest of `QueueState::fits`/`restore_tags` against a bit model; `from_parts` mid-I/O round trip and a moved queue reissued after an adapter reset; scenario tests in each SGL format; proptest of random READ/WRITE over random segment splits against a shadow disk; reply queue wrap with no overflow |
| `fusion` (SMID placement, queue state, submit, completions, IOC INIT layout) | T3 | Kani: `smid_placement`, `fusion_queue_state_fits`; model scenarios on every generation: bring-up and write/read-back, chained SGLs (20 segments), sense, bad target, too many segments, PD fast path, several reply queues each on its own vector (RDPQ, contiguous, combined index registers), stale and foreign SMIDs skipped, IOC INIT layout and placement refused |
| `ctrl` (handoff, INIT, DCMDs, interrupts, reset ladders, health) | T2/T3 | Kani: `escalation_ladder` (with the resettable-FAULT rule); MFI model scenarios as before (each doorbell of the handoff, fault and timeout at handoff, reset-and-retry, DCMD fallbacks and failures, polled timeout, fault during a polled command, drain/OCR/reissue, OCR disabled, manual recovery, fault interrupt, device gone); Fusion: DCMD/flush/shutdown by pass-through, IOC INIT faulted → reset → retried, fault seen by `health` → OCR with requeue and the 7-key sequence → I/O again, unresettable fault → kill, manual ladder; probe fence and sync audits clean over MFI bring-up + I/O + sense + flush + shutdown (also QEMU mode, and an adapter reset) and over Fusion bring-up (Invader, Aero) + chained and multi-queue I/O + sense + flush + an OCR + shutdown; the surprise-removal sweep at every register access of MFI and of Fusion (Ventura) bring-up ends `Gone` or `Ok` with no lost reads |
| whole crate | T0/T1 | `forbid(unsafe_code)`, clippy pedantic clean, builds for wasm32 and the bare targets; the model demo (gen2 MFI, then Aero Fusion with two reply queues) runs under wasmtime; Miri clean over the lib tests (`MIRIFLAGS=-Zmiri-disable-isolation`, proptest cases reduced) |

Counts: 29 unit tests (lib) + 1 (model), 65 integration tests (audit 8,
bringup 16, faults 8, fusion 17, io 14, prop_io 2), 17 Kani harnesses
(`scripts/kani.sh -p megaraid-sas`). QEMU: `megaraid_sas_roundtrip`
passes on q35 (firmware READY, INIT, controller info "LSI MegaRAID SAS
9260-8i", 1 LD, INQUIRY "QEMU HARDDISK", READ CAPACITY, 8 KiB written over
two segments and read back). QEMU has no Fusion device.

## Control future sizes

Measured with `NopHal`, `ZeroMmio` and `HostDma<Vec<u8>>` on x86_64
(`tests/audit.rs`, `control_futures_are_send` and
`fusion_control_futures_are_send`; all `Send`):

| Future | MFI bytes | Fusion bytes |
|--------|-----------|--------------|
| `make_ready` | 856 | 856 |
| `init_firmware` | 920 | 1144 |
| `ctrl_info` | 920 | 920 |
| `ld_list` | 920 | — |
| `adapter_reset` | 880 | 960 |
| `recover` | 1344 | 1424 |

## Performance

MFI: a stack-built frame (header plus SGEs) copied once into its slot,
one `sync_for_device`, one fence and one queue port store per command; a
completion is one producer load, a fence, one context load and a 24-byte
header read, and one consumer store per scan. Fusion: a stack-built
256-byte request frame (and, past eight segments, the chain) copied once,
one fence and one 64-bit descriptor store (one 32-bit store with atomic
descriptors); a completion is one 8-byte descriptor load, a fence, the
frame's status, the descriptor written back, and one fence plus host
index store per scan. `benches/datapath.rs` (`encode_ld_read`,
`submit_complete_4k_read`, `poll_idle`, `fusion_encode_ld_read`,
`fusion_submit_complete_4k_read`) compiles in the gate; no numbers were
measured for this README.

## Integrating

See the crate docs' "Wiring it into a kernel" and
`harness/scenarios/src/megaraid_sas.rs` (MFI). MFI: the controller's
frame, the frame pool, the reply queue and DCMD buffers must be below
4 GiB (MFI's 32-bit coherent mask); payload segments may be anywhere with
64-bit or IEEE SGLs. `Config::sge` is `Sge64` (a 64-bit kernel's
`IS_DMA64`); firmware that reports IEEE support (QEMU with MSI-X present)
gets IEEE SGLs.

Fusion: allocate the control buffer, then the request pool head, then
each queue's frames at `geometry().frames_at(smid)` (one contiguous pool
carved into the controller's head and the queues' runs); chain/sense
buffers and reply rings anywhere (each queue's sense buffers share their
upper 32 bits, all queues the same; without RDPQ the reply rings are one
contiguous run in MSI-X order at `reply_at`). Before Ventura every
control and request structure must be below 4 GiB; from Ventura on
(63-bit coherent mask) anywhere. Route MSI-X vector `i` to queue `i`; on
INTx, `take_irq` and reap every queue. Poll `health()` every
`Timeouts::fault_watchdog`. Check `fusion::completed_by_driver(req,
ctrl.sync_cache())` before submitting a SYNCHRONIZE CACHE to an LD.

## Known gaps

* **Fusion fast path to LDs and the RAID map**: `MR_DCMD_LD_MAP_GET_INFO`
  / `megasas_sync_map_info()` and `megaraid_sas_fp.c`
  (`MR_BuildRaidContext`, span/arm math, region locks, R1 load balancing
  and peer commands, `megasas_set_pd_lba()`, T10 PI) are not
  implemented: LD I/O takes the firmware path Linux uses without a valid
  map. Likewise no JBOD sequence map (`MR_DCMD_SYSTEM_PD_MAP_GET_INFO`,
  `support_seqnum_jbod_fp`), so PD fast path I/O carries `DevHandle
  0xFFFF`; no NVMe PRPs (`megasas_make_prp_nvme()`); no stream detection
  (`megasas_stream_detect()`, Ventura+); no CPU affinity routing flags
  beyond CPU0; no high-IOPS/balanced performance mode (the latency mode
  Linux falls back to: `replyqueue_mask` 0); no `ldio_threshold`
  throttling at run time (the threshold caps the configured slots
  instead); the queue depth is not re-read after an OCR
  (`megasas_fusion_update_can_queue(OCR_CONTEXT)`).
* Fusion OCR does not re-read the controller info, the maps or the
  target properties (the caller calls `ctrl_info` after `recover` if it
  wants them refreshed), takes no crash dump or snap dump, and does not
  force a FAULT on I/O timeout (`MFI_STATE_FORCE_OCR`, crash dump
  application support).
* No Fusion task management (`megasas_issue_tm()`: task abort and target
  reset by `MPI2_FUNCTION_SCSI_TASK_MGMT`), no SR-IOV, no `secure_jbod` /
  TM-capable PD routing (non-read/write PD commands always go fast path),
  no 32-byte CDBs (variable-length T10 PI commands).
* xscale and ppc adapter resets go through configuration space
  (`megasas_adp_reset_xscale()`); `adp_reset` returns
  `Unsupported::AdapterReset` for them, so `make_ready` does not retry and
  the reset ladder kills instead of resetting.
* No AEN (`MR_DCMD_CTRL_EVENT_WAIT`), no ioctl pass-through, no
  `MR_DCMD_CTRL_DEVICE_LIST_GET` (`enable_fw_dev_list` is decoded but the
  PD/LD queries are always used), no crash dump, no PD info / target
  properties, no queue-depth throttling (`MEGASAS_FW_BUSY`).
* Task abort and target reset are not supported for MFI in Linux either
  (`megasas_task_abort()`: "TASK ABORT not supported"); the abort frame
  codec exists for AEN aborts.
* MFI's `megasas_queue_command()` SYNCHRONIZE CACHE rule applies there
  too (`fw_sync_cache_support` is never set on MFI):
  `fusion::completed_by_driver(req, false)`.
* The model emulates the gen2 MFI register set and the Fusion set; QEMU
  emulates MFI only, so the Fusion interface has no QEMU scenario.
