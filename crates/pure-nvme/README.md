# pure-nvme

A pure, verified, `no_std` NVMe over PCIe host driver. It is the hardware
knowledge of Linux `drivers/nvme/host/pci.c` and `core.c` (register map,
initialisation ordering, timeouts, quirk tables, recovery policy) expressed
as a state machine over plain data, with every effect on the world behind a
trait the caller implements. No allocation, no locks, no atomics, no `unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the device model under `wasmtime`
(`crates/pure-nvme-model/examples/nvme_wasm_demo.rs`) and QEMU's NVMe controller
on bare-metal aarch64 (`crates/boot-qemu`).

## Scope

| Implemented | Where |
|-------------|-------|
| Controller registers: `CAP VS INTMS INTMC CC CSTS NSSR AQA ASQ ACQ CMBLOC CMBSZ BPINFO BPRSEL BPMBL CMBMSC CRTO PMR*`, doorbells with `CAP.DSTRD` stride | `regs.rs` |
| SQE (64 B) and CQE (16 B) encode/decode, status codes with Linux names, Identify Controller / Namespace / active NS list accessors (no 4 KiB copy), LBA formats, Set/Get Features payloads, admin commands (Identify, Create/Delete I/O CQ/SQ, Set/Get Features, Abort, AER, Get Log Page), NVM commands (Read, Write, Flush, Write Zeroes, Dataset Management), SGL descriptors | `wire/` |
| PRP1/PRP2/PRP-list construction with page-chaining, SGL construction (data block + last segment), Linux's PRP-vs-SGL heuristic | `prp.rs` |
| SQ/CQ ring state over `DmaBuffer`, phase-bit completion detection, `SQHD` reclaim, fenced doorbells | `queue.rs` |
| Enable (disable-first), ready waits from `CAP.TO`/`CRTO`, `DELAY_BEFORE_CHK_RDY`, `CC` programming (`MPS`, `CSS`, `AMS`, `IOSQES/IOCQES`), admin queue setup, Identify, Number-of-Queues negotiation, I/O queue pair create/delete with vector mapping, AEN configuration and AER handling, shutdown (`SHN` + `SHST` wait with `RTD3E`-derived timeout), NVM subsystem reset, `CFS`/`NSSRO` health, abort | `ctrl.rs` |
| Synchronous data path: submit (with batching), completion iterator `(cid, status, result)`, interrupt mask helpers | `io.rs` |
| `nvme_id_table` (83 rows), `core_quirks`, `check_vendor_combination_bug`, queue-depth and SQE-size quirk policy | `quirks.rs` |

### Linux files covered

* `drivers/nvme/host/pci.c`: `nvme_pci_enable`, `nvme_pci_configure_admin_queue`,
  `nvme_create_queue`/`adapter_alloc_cq`/`adapter_alloc_sq`/`adapter_delete_queue`,
  `nvme_delete_io_queues`, `nvme_setup_io_queues` (the negotiation part),
  `nvme_pci_setup_data_prp`, `nvme_pci_setup_data_sgl`, `nvme_pci_setup_data_simple`,
  `nvme_pci_use_sgls`, `nvme_sq_copy_cmd`, `nvme_write_sq_db`, `nvme_cqe_pending`,
  `nvme_poll_cq`, `nvme_update_cq_head`, `nvme_ring_cq_doorbell`, `nvme_handle_cqe`,
  `nvme_pci_submit_async_event`, `nvme_pci_subsystem_reset`, `nvme_should_reset`,
  `nvme_timeout` (the abort-then-reset policy), `check_vendor_combination_bug`,
  `nvme_id_table`.
* `drivers/nvme/host/core.c`: `nvme_wait_ready`, `nvme_enable_ctrl`, `nvme_disable_ctrl`,
  `nvme_set_queue_count`, `nvme_features`, `nvme_enable_aen`, `nvme_complete_async_event`,
  `nvme_init_identify` (fields kept, shutdown timeout, `core_quirks`),
  `nvme_setup_rw`, `nvme_setup_flush`, `nvme_setup_write_zeroes`, `nvme_setup_discard`,
  `nvme_decide_disposition` (retry/DNR semantics on `Status`).
* `drivers/nvme/host/nvme.h`: `enum nvme_quirks`, `NVME_QUIRK_DELAY_AMOUNT`, cid conventions.
* `include/linux/nvme.h`: every register, field, opcode, status and structure layout used.

## Layout and ownership

```text
src/lib.rs      crate docs: layers, ownership, the concurrency contract, kernel wiring
src/regs.rs     register map (`Reg` consts, `bitfield!` types), doorbell arithmetic
src/wire/       sqe.rs cqe.rs status.rs identify.rs features.rs admin.rs nvm.rs sgl.rs (pure codec)
src/prp.rs      PRP list / SGL construction from pure_hw::Segments, PRP-vs-SGL heuristic
src/queue.rs    SubmissionQueue (a pure_hw::DescRing), CompletionQueue (pure_hw::PhaseRing) over DmaBuffer
src/ctrl.rs     Controller, Config, Timeouts, State, Health (async)
src/io.rs       IoQueuePair, Completions (sync, #[inline])
src/quirks.rs   Quirks (pure_hw::flags!), nvme_id_table, core_quirks, DMI quirks, depth policy
src/proofs.rs   Kani harnesses (cfg(kani))
tests/          scenario tests against pure-nvme-model through pure-sim
benches/        criterion data-path benchmark against pure_hw::NopHal + ArrayMmio
```

Values the caller owns separately, each `&mut self` on mutation:

```text
Controller<H: Hal>            one per device; owns H::Mmio (BAR0), admin SQ/CQ memory, State
  ├─ enable / disable / shutdown / subsystem_reset        async, &mut self
  ├─ identify_controller / identify_namespace / ...       async, &mut self, caller's 4 KiB buffer
  ├─ set_io_queue_count / create_io_queue_pair / delete_io_queue_pair
  ├─ configure_async_events / submit_aer / poll_admin / take_event
  ├─ health / needs_reset / csts                          sync reads
  └─ geometry() -> QueueGeometry                          what pairs must be built with

IoQueuePair<H: Hal>           one per CPU (or per caller-defined domain); owns its SQ/CQ memory
  ├─ submit(&hal, &Sqe)        push + fence + one doorbell store          #[inline], sync
  ├─ push / ring_doorbell      batched submission
  ├─ has_completions()         one 16-bit load (IRQ check)
  └─ completions(&hal)         iterator of Completion { cid, status, result }; rings CQ doorbell on drop

wire::*                       pure encode/decode usable without the driver
prp::*                        PRP/SGL builders over a caller-provided list DmaBuffer
quirks::*                     const tables + lookup functions
```

`Controller` carries the one piece of lifecycle state the hardware does not
expose (`State`: admin commands are legal only when `Ready`); everything
else is read from `CSTS` when it matters.

Concurrency: there is no shared state. `Controller` is driven by one task
(its futures hold `&mut self`); each `IoQueuePair` is used by one context at
a time; different pairs need no coordination. The IRQ handler for a pair's
vector drains `pair.completions(&hal)`; the admin vector's handler calls
`ctrl.poll_admin(&hal)` and wakes whatever control-path future is sleeping.
Fences are the driver's: `submit` fences before the doorbell store,
`completions` fences between the phase check and the entry read. Full
wiring in the crate docs (`src/lib.rs`).

## Verification

Tiers per `ARCHITECTURE.md`. T0 (forbid unsafe, pedantic clippy clean,
wasm32 and `*-unknown-none` builds) holds for the whole crate.

| Component | Tier | Evidence |
|-----------|------|----------|
| `regs` (layouts, doorbell arithmetic) | T3 | unit tests against Linux values; Kani `doorbell_offsets` |
| `wire::sqe`, `wire::cqe`, `wire::status` | T3 | proptest round trips; Kani `sqe_cid_roundtrip_preserves_other_bytes`, `cqe_roundtrip`, `status_word_roundtrip` (exhaustive over all 16-bit words / 64 symbolic bytes) |
| `wire::admin`, `wire::nvm`, `wire::sgl`, `wire::features`, `wire::identify` | T3 | proptest encode∘decode = id; Kani `admin_encoders_roundtrip`, `rw_roundtrip`, `descriptor_roundtrips`, `number_of_queues_roundtrip` |
| `prp` (PRP list / SGL construction, format heuristic) | T3 | proptest against an independent spec walker (every page visited exactly once, chaining across list pages, random segment shapes and page sizes); Kani `prps_for_two_pages`, `prp_entry_count_bounds` |
| `queue` (SQ/CQ rings, phase detection) | T1 | proptest FIFO model with arbitrary producer/consumer interleaving over all depths 2..17; Miri clean |
| `quirks` | T1 | table lookups incl. duplicated ids (first match wins), string matching semantics, depth policy |
| `ctrl` (bring-up, reset, shutdown, queue create/delete, AER, timeouts, quirk sequencing) | T2 | 20 scenario tests + 9 fault-injection tests against the model: register ordering, `CAP.TO`/`CRTO` timeouts to the millisecond, 2300 ms quirk delay, medium-priority SQ, identify-keyed quirks, CFS detection and recovery, admin timeouts, stale completions, vanished device, subsystem reset |
| `io` (data path) | T2 | 9 scenario tests (page-boundary and >1-page PRP lists, SGLs, flush/zeroes/discard, queue full, 500 completions over a 5-deep ring, SQHD reclaim, desync detection, vector tracking, 16 KiB pages with DSTRD=2) + property test of random I/O sequences vs a shadow namespace |
| whole stack | T2+ | runs under `wasmtime` (`nvme_wasm_demo`) and against QEMU's controller on bare-metal aarch64 (`crates/boot-qemu`) |

* Kani: `scripts/kani.sh -p pure-nvme` → 10 harnesses, 10 verified, 0 failures.
* Miri: `miri test -p pure-nvme` → clean, 93 tests (about 30 minutes: the 2 MiB PRP-list transfer scenarios dominate; proptest case counts and one 60 s timeout are reduced under `cfg(miri)`).
* T4 (register-trace equivalence with Linux) is not claimed. The scenario tests
  assert the Linux *ordering* (EN=0 → AQA → ASQ → ACQ → CC → EN=1, CQ before
  SQ on create, SQ before CQ on delete, fence before every doorbell), but no
  Linux trace was captured to diff against.

## Performance

`cargo bench -p pure-nvme --bench io`, `Hal` with array MMIO and `Vec` DMA,
release profile, x86_64 (one core, no device):

| Benchmark | Time | Meaning |
|-----------|------|---------|
| `build_command` | 6.8 ns | encode a Read SQE with PRPs and cid |
| `submit_only` | 5.8 ns | 64-byte copy into the SQ, fence, doorbell store |
| `submit_complete` | 11.8 ns | submit, a fake device posting the CQE, phase check, 16-byte read, SQHD reclaim, CQ doorbell |
| `poll_empty` | 0.64 ns | `has_completions()` on an idle queue: one load and a compare |

The doorbell write is a single 32-bit store. `IoQueuePair::submit`
monomorphised against the bench `Hal` (`cargo rustc -p pure-nvme --release
--bench io -- --emit asm`, symbol `probe_submit`) is: the ring arithmetic
(`cmov` for the wrap), four `movups` for the 64-byte SQE copy, one
`movl %r9d, 104(%rdi,%rax,4)` doorbell store, and the `QueueFull` branch.
No calls on the hot path. The two bounds checks present belong to the bench
`Hal` itself (`Vec` slice indexing in `HostDma`, array indexing in
`ArrayMmio`); a kernel `Hal` over raw volatile pointers has none.

## Integrating

Implement `pure_hw::Mmio` over BAR0 (volatile 32/64-bit accesses),
`pure_hw::DmaBuffer` over coherent memory with a known bus address, and
`pure_hw::Hal` (monotonic clock, sleep, barriers, optional logging). Then:

1. Look up quirks: `Config::for_pci_config(&pci_config)` (or
   `Config::for_pci(PciId::new(vendor, device))`), optionally `|= quirks::vendor_combination_quirks(id,
   &dmi)`. Shorten `cfg.timeouts` (`Timeouts::LINUX`) only in tests. Honour
   the quirks the driver only reports: `DMA_ADDRESS_BITS_48` (DMA mask),
   `BROKEN_MSI` (use MSI-X/INTx), `SINGLE_VECTOR`,
   `NO_DEEPEST_PS`/`NO_APST` (power management, not implemented here),
   `DISABLE_WRITE_ZEROES`, `DEALLOCATE_ZEROES`, `NO_FUA`, `BOGUS_NID`,
   `IGNORE_DEV_SUBNQN`.
2. Allocate page-aligned admin SQ (32 × 64 B) and CQ (32 × 16 B), call
   `Controller::new`, then `enable`, `identify_controller`,
   `set_io_queue_count`, `configure_async_events`.
3. Allocate MSI-X vectors; for each queue pair allocate SQ/CQ memory per
   `ctrl.geometry()`, build `IoQueuePair::new(qid, sq, cq, ctrl.mmio_handle(), &geo)`
   and `create_io_queue_pair(&mut pair, Some(vector))`.
4. Per I/O: map the payload, build `Segment`s, pick a format with
   `prp::choose_format`, fill PRPs/SGL into a per-request list buffer
   (Linux: a DMA pool allocation), encode with `wire::nvm`, assign your
   cid, `pair.submit`. Completions come back through `pair.completions`
   from the vector's IRQ handler; map `cid` back to your request.
5. Enforce `Timeouts::io` yourself (the data path never waits); on
   expiry try `ctrl.abort`, then if `ctrl.needs_reset()` or the abort does
   not help, `pair.reset()` every pair and re-run step 2 onwards
   (Linux `nvme_timeout` → `nvme_reset_work`).
6. To stop: `delete_io_queue_pair` each pair, then `shutdown`.

The caller owns: the cid space, all payload/list/identify memory, interrupt
vectors, the PCI config space (including the FLR fallback Linux uses when
`CC.EN=0` does not produce `CSTS.RDY=0`), and the timeout timer.

## Known gaps

* No Controller Memory Buffer (`nvme_map_cmb`) or Host Memory Buffer
  (`nvme_setup_host_mem`): the registers are mapped, the features are not driven.
* No Doorbell Buffer Config (`nvme_dbbuf_*`), used by Linux for virtualised
  controllers; every doorbell write goes to the device.
* No power management: APST tables (`nvme_configure_apst`), power states,
  suspend/resume paths. The quirks are decoded and reported, not acted on.
* No metadata / protection information transfers (the SQE fields are encodable,
  `MPTR` and PI control bits are exposed, nothing validates them), no fused
  commands, no Compare/Verify/Reservations builders beyond the shared layout.
* SGL: builder emits a single Last Segment (as Linux); the model accepts
  chained segments and bit buckets but the driver never produces them.
* Admin commands are issued one at a time; Linux runs them concurrently from
  blk-mq. Admin completions are polled at `Timeouts::admin_poll` unless the
  caller's `Hal::sleep` is woken by the admin interrupt.
* Namespace scanning policy (`nvme_scan_work`, sequential fallback for
  `IDENTIFY_CNS` controllers) is left to the caller; the primitives are here.
* No keep-alive, firmware download/commit, format, sanitize, security, directives, ZNS.
* T4 trace equivalence against a captured Linux register trace is not done.
