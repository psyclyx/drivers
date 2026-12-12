# pure-megaraid-sas

A pure, verified, `no_std` driver for LSI/Broadcom MegaRAID SAS
controllers that speak the MFI frame interface: the hardware knowledge of
Linux `drivers/scsi/megaraid/megaraid_sas_base.c` (register sets,
firmware state machine and doorbells, frame formats, the polled command
protocol, the reply queue, timeouts, the reset ladder) as state machines
over plain data, with every effect behind a trait the caller implements.
No allocation, no locks, no atomics, no `unsafe`. SCSI CDBs and sense come
from `pure-scsi`.

The crate builds for `wasm32-unknown-unknown` and the bare targets; the
same code drives the model under `wasmtime`
(`model/examples/megaraid_sas_wasm_demo.rs`) and QEMU's `-device
megasas-gen2` with a `scsi-hd` on x86_64 q35 (`harness/boot-qemu-x86`,
scenario `megaraid_sas_roundtrip`).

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
* `drivers/scsi/megaraid/megaraid_sas_fusion.c`: `wait_and_poll`.
* `drivers/scsi/megaraid/megaraid_sas.h`: every register, state, flag,
  opcode, status and structure layout used.

## Layout and ownership

```text
src/lib.rs      crate docs: layers, ownership, concurrency, Lifecycle, kernel wiring
src/regs.rs     MEGASAS register map, FwStatus, FwState, HostDiag, constants
src/quirks.rs   megasas_pci_table as data; the MFI chip table
src/wire/       frames, SGLs, DCMD structures (pure codecs)
src/ctrl.rs     Controller: handoff, INIT, polled DCMDs, interrupts, reset, recovery
src/io.rs       IoQueue: frames, sense buffers, reply queue, tags
src/error.rs    the hw::errors! table
src/proofs.rs   Kani harnesses
model/          pure-megaraid-sas-model (gen2 MFI firmware + scsi-model drives)
```

* `Controller<M, D>` (control context) owns the register handle and its
  own 128-byte frame: INIT and every DCMD are polled, as Linux runs them
  on MFI, so the control path never touches the data path's frames or the
  reply queue. It takes the queue by argument only where Linux's sequence
  needs it: `init_firmware` gets the reply queue's addresses from
  `IoQueue::reset`, and the reset ladder drains and reposts the queue.
* `IoQueue<M, D>` (data context) owns the frame pool (one 1 KiB frame slot
  and one 128-byte sense buffer per tag, up to 64 tags), the reply queue
  with its producer and consumer indices (the consumer on its own cache
  line), a `TagSet<u64>` and a register handle for the queue port.
  `state()` (consumer index, outstanding tags, desync flag) with
  `into_buffers()` moves it to another context, where `from_parts` rebuilds
  it without touching memory or registers; a reissued frame's count is
  read back from its header (`cmd`, `sge_count`), so the state is indices
  only.
* `IrqHandle<M>` (irq context): register handle and chip row.

Decisions recorded here because Linux does it differently:

* **One control frame instead of a pool of internal commands.** Linux
  keeps `MEGASAS_INT_CMDS` of its command pool for internal use; the
  queue's slots are therefore all for I/O, and `Geometry::max_slots` keeps
  one firmware command for the control frame (`fw_cmds - 2`).
* **Reply queue size is the firmware's command count**, as Linux's
  `max_fw_cmds + 1`, not the queue's slot count: QEMU wraps its producer
  at its own command count whatever the host says.
* **Contexts the queue does not own are skipped.** QEMU ignores
  `MFI_FRAME_DONT_POST_IN_REPLY_QUEUE` and posts the control frame's
  context (`CONTROL_CONTEXT`); Linux `BUG()`s only on a context above its
  command count. A producer index outside the queue marks the queue
  desynced instead of indexing out of range.
* **Shutdown and cache flush are polled** (Linux issues them blocked on
  the interrupt); the control path has no reply queue of its own.
* **`transition_to_ready` follows at most `Retries::fw_transitions`
  (16) state changes**, each bounded by `Timeouts::fw_state`; Linux's loop
  has no bound on the number of states.
* **Interrupts must be on for the data path**, because the firmware (QEMU
  at least) advances the producer only then. A polling embedder calls
  `start` and acknowledges with `take_irq`.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::frame` (frame count, CDB parsing, SGEs, frame encode, status decision) | T3 | Kani: `frame_count_bounds`, `ld_io_10`, `ld_io_6`, `outcome_rules`; proptests: SGE round trip in all three formats, frame count against a direct model for every count, LD I/O inverts `pure-scsi`'s builders, a pass-through frame decodes back to its inputs |
| `wire::dcmd` (`CtrlInfo`, LD/PD lists, `TargetSet`) | T3 | Kani: `target_set`; unit tests of every offset and Linux's size; proptest of `TargetSet` against a `BTreeSet` |
| `regs`, `quirks` (status word, chip table, post words, interrupt decoding) | T3 | Kani: `fw_state_roundtrip`, `fire_words`; unit tests of offsets against the Linux struct, table rows, encodings |
| `io` (reply queue index math, submit, completions) | T3 | Kani: `next_index_in_range`, `queue_state_round_trips`; proptest of `QueueState::fits`/`restore_tags` against a bit model; `from_parts` mid-I/O round trip (submitted before the move, reaped after) and a moved queue reissued after an adapter reset with the same frame counts; scenario tests over the model in each SGL format; proptest of random READ/WRITE (10/16) over random segment splits against a shadow disk; reply queue wrap with no overflow |
| `ctrl` (handoff, INIT, DCMDs, interrupts, reset ladder) | T2/T3 | Kani: `escalation_ladder`; model scenarios: each doorbell of the handoff, fault and timeout at handoff, the reset-and-retry, DCMD fallbacks and failures (kill), polled timeout (kill), fault during a polled command, drain/OCR/reissue, OCR disabled (kill), manual recovery, fault interrupt, device gone; probe fence and sync audits clean over bring-up + I/O + sense + flush + shutdown (also in QEMU mode, and over an adapter reset); the surprise-removal sweep at every register access of bring-up ends `Gone` or `Ok` with no lost reads |
| whole crate | T0/T1 | `forbid(unsafe_code)`, clippy pedantic clean, builds for wasm32 and the bare targets; the model demo runs under wasmtime; Miri clean over the lib tests (`MIRIFLAGS=-Zmiri-disable-isolation`, proptest cases reduced) |

Counts: 21 unit tests (lib) + 1 (model), 44 integration tests (audit 5,
bringup 16, faults 8, io 14, prop_io 2), 10 Kani harnesses
(`scripts/kani.sh -p megaraid-sas`). QEMU: `megaraid_sas_roundtrip`
passes on q35 (firmware READY, INIT, controller info "LSI MegaRAID SAS
9260-8i", 1 LD, INQUIRY "QEMU HARDDISK", READ CAPACITY, 8 KiB written over
two segments and read back).

## Control future sizes

Measured with `NopHal`, `ZeroMmio` and `HostDma<Vec<u8>>` on x86_64
(`tests/audit.rs`, `control_futures_are_send`; all `Send`):

| Future | Bytes |
|--------|-------|
| `make_ready` | 752 |
| `init_firmware` | 760 |
| `ctrl_info` | 824 |
| `ld_list` | 824 |
| `adapter_reset` | 864 |
| `recover` | 1192 |

## Performance

The data path is a stack-built frame (header plus SGEs) copied once into
its slot, one `sync_for_device`, one fence and one queue port store per
command; a completion is one producer load, a fence, one context load and
a 24-byte header read, and one consumer store per scan. `benches/datapath.rs`
(`encode_ld_read`, `submit_complete_4k_read`, `poll_idle`) compiles in the
gate; no numbers were measured for this README.

## Integrating

See the crate docs' "Wiring it into a kernel" and
`harness/scenarios/src/megaraid_sas.rs`. The controller's frame, the frame
pool, the reply queue and DCMD buffers must be below 4 GiB (MFI's 32-bit
coherent mask); payload segments may be anywhere with 64-bit or IEEE SGLs.
`Config::sge` is `Sge64` (a 64-bit kernel's `IS_DMA64`); firmware that
reports IEEE support (QEMU with MSI-X present) gets IEEE SGLs.

## Known gaps

* **Fusion (Thunderbolt, Invader, Ventura, Aero)**: the MPI2 request
  descriptor interface of `megaraid_sas_fusion.c` (IOC INIT, request and
  reply descriptor queues, RAID map fast path) is not implemented;
  `Controller::new` returns `Unsupported::Fusion`. It would be a second
  register interface behind a crate `Transport` trait under the same
  `Controller`; with one interface implemented the trait would have one
  impl, so it was not introduced.
* xscale and ppc adapter resets go through configuration space
  (`megasas_adp_reset_xscale()`); `adp_reset` returns
  `Unsupported::AdapterReset` for them, so `make_ready` does not retry and
  the reset ladder kills instead of resetting.
* No AEN (`MR_DCMD_CTRL_EVENT_WAIT`), no ioctl pass-through, no
  `MR_DCMD_CTRL_DEVICE_LIST_GET` (`enable_fw_dev_list` is decoded but the
  PD/LD queries are always used), no SR-IOV, no crash dump, no PD info /
  target properties, no queue-depth throttling (`MEGASAS_FW_BUSY`).
* Task abort and target reset are not supported for MFI in Linux either
  (`megasas_task_abort()`: "TASK ABORT not supported"); the abort frame
  codec exists for AEN aborts.
* The model emulates the gen2 register set only.
